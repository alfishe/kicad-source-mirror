/*
 * This program source code file is part of KiCad, a free EDA CAD application.
 *
 * pcb_route_oracle: whether a connection can be routed at all on the board as it is, decided apart from
 * the router. Two grids over the whole board bound the free space a track's centre (and a via's) may use
 * under KiCad's rules: in the optimistic one a cell is shut only when every point of it is too near
 * other copper, so no path there proves no route exists; in the pessimistic one a cell is open only
 * when every point of it is clear, so a path there is a route (its corners are cell centres).
 */

#include "kopenapi_pcb.h"

#include <api/pcb_context.h>
#include <base_units.h>
#include <board.h>
#include <string_utils.h>
#include <board_design_settings.h>
#include <connectivity/connectivity_algo.h>
#include <connectivity/connectivity_data.h>
#include <drc/drc_engine.h>
#include <drc/drc_rule.h>
#include <footprint.h>
#include <netclass.h>
#include <convert_basic_shapes_to_polygon.h>
#include <geometry/approximation.h>
#include <geometry/corner_strategy.h>
#include <geometry/shape_poly_set.h>
#include <geometry/shape_segment.h>
#include <kicadopenapi_jobs.h>
#include <kicadopenapi_keepalive.h>
#include <kicadopenapi_util.h>
#include <pad.h>
#include <ratsnest/ratsnest_data.h>
#include <pcb_track.h>
#include <project/net_settings.h>
#include <trigo.h>
#include <zone.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <deque>
#include <limits>
#include <map>
#include <mutex>
#include <optional>
#include <functional>
#include <queue>
#include <unordered_map>
#include <set>
#include <unordered_set>


/// the added copper of aNets left with a free end cut back to where the net joins it, else removed; the count
int KopenapiSweepStubs( PCB_CONTEXT& aContext, BOARD* aBoard, const std::set<int>& aNets,
                        const std::function<bool( PCB_TRACK* )>& aAdded );


namespace
{

/// A min-queue of (cost, state) that pops in the same order as a binary heap of the pairs. Entries go to
/// buckets by the leading bits of the cost (monotone in a non-negative float), and only the lowest bucket
/// in use is kept as a heap, so most pushes are appends.
class COST_QUEUE
{
public:
    using ENTRY = std::pair<float, uint32_t>;

    COST_QUEUE() : m_buckets( LAST + 1 ) {}

    bool empty() const { return m_size == 0; }

    void push( float aCost, uint32_t aState )
    {
        const uint32_t b = bucket( aCost );

        if( m_size == 0 )
            m_cur = m_hi = b;

        if( b <= m_cur )
        {
            m_heap.emplace_back( aCost, aState );
            std::push_heap( m_heap.begin(), m_heap.end(), std::greater<ENTRY>() );
        }
        else
        {
            m_buckets[b].emplace_back( aCost, aState );
            m_hi = std::max( m_hi, b );
        }

        m_size++;
    }

    ENTRY pop()
    {
        if( m_heap.empty() )
        {
            while( m_buckets[++m_cur].empty() )
                ;

            m_heap.swap( m_buckets[m_cur] );
            std::make_heap( m_heap.begin(), m_heap.end(), std::greater<ENTRY>() );
        }

        std::pop_heap( m_heap.begin(), m_heap.end(), std::greater<ENTRY>() );
        const ENTRY e = m_heap.back();
        m_heap.pop_back();
        m_size--;
        return e;
    }

    void clear()
    {
        if( m_size )
        {
            for( uint32_t b = m_cur + 1; b <= m_hi; ++b )
                m_buckets[b].clear();
        }

        m_heap.clear();
        m_size = 0;
    }

private:
    static constexpr int      SHIFT = 12;
    static constexpr uint32_t LAST = 0x7F800000u >> SHIFT;

    static uint32_t bucket( float aCost )
    {
        uint32_t bits;
        std::memcpy( &bits, &aCost, sizeof( bits ) );
        return std::min( bits >> SHIFT, LAST );
    }

    std::vector<std::vector<ENTRY>> m_buckets;
    std::vector<ENTRY>              m_heap;
    size_t                          m_size = 0;
    uint32_t                        m_cur = 0;
    uint32_t                        m_hi = 0;
};

enum : uint8_t
{
    OPT = 1,          ///< shut in the optimistic grid: every point of the cell is too near
    PES = 2,          ///< shut in the pessimistic grid: some point of the cell is too near
    START_OPT = 4,    ///< the ends' cells, per grid
    GOAL_OPT = 8,
    START_PES = 16,
    GOAL_PES = 32
};


struct ORACLE_GRID
{
    VECTOR2I origin;
    int      cell = 0;
    int      nx = 0, ny = 0;

    size_t   Cells() const { return (size_t) nx * ny; }
    VECTOR2I Centre( int aX, int aY ) const { return origin + VECTOR2I( aX * cell + cell / 2, aY * cell + cell / 2 ); }

    /// Calls aFn( index ) for each cell whose centre lies inside aPoly (even-odd per polygon of the set)
    template <typename FN>
    void Fill( const SHAPE_POLY_SET& aPoly, FN aFn ) const
    {
        for( int p = 0; p < aPoly.OutlineCount(); ++p )
        {
            const SHAPE_POLY_SET::POLYGON& poly = aPoly.CPolygon( p );
            const BOX2I                    box = poly[0].BBox();
            const int y0 = std::max( 0, ( box.GetTop() - origin.y ) / cell - 1 );
            const int y1 = std::min( ny - 1, ( box.GetBottom() - origin.y ) / cell + 1 );

            auto centreOf = [&]( int aY ) { return origin.y + (double) aY * cell + cell / 2.0; };

            // where the outline crosses the rows' centre lines: an edge looks at its own rows only
            std::vector<std::pair<int, double>> crossings;

            for( const SHAPE_LINE_CHAIN& chain : poly )
            {
                for( int i = 0; i < chain.PointCount(); ++i )
                {
                    const VECTOR2I a = chain.CPoint( i ), b = chain.CPoint( ( i + 1 ) % chain.PointCount() );
                    const int      from = std::max( y0, ( std::min( a.y, b.y ) - origin.y ) / cell - 1 );
                    const int      to = std::min( y1, ( std::max( a.y, b.y ) - origin.y ) / cell + 1 );

                    for( int y = from; y <= to; ++y )
                    {
                        const double cy = centreOf( y );

                        if( ( a.y <= cy ) != ( b.y <= cy ) )
                            crossings.emplace_back( y, a.x + ( cy - a.y ) * double( b.x - a.x ) / double( b.y - a.y ) );
                    }
                }
            }

            std::sort( crossings.begin(), crossings.end() );
            std::vector<double> xs;

            for( size_t c = 0; c < crossings.size(); )
            {
                const int y = crossings[c].first;
                xs.clear();

                for( ; c < crossings.size() && crossings[c].first == y; ++c )
                    xs.push_back( crossings[c].second );

                for( size_t i = 0; i + 1 < xs.size(); i += 2 )
                {
                    const int xa = std::max( 0, (int) std::ceil( ( xs[i] - origin.x - cell / 2.0 ) / cell ) );
                    const int xb = std::min( nx - 1, (int) std::floor( ( xs[i + 1] - origin.x - cell / 2.0 ) / cell ) );

                    for( int x = xa; x <= xb; ++x )
                        aFn( (size_t) y * nx + x );
                }
            }
        }
    }
};


std::string str( const wxString& aText )
{
    return std::string( aText.ToUTF8() );
}


std::string itemName( BOARD_ITEM* aItem )
{
    if( aItem->Type() == PCB_PAD_T )
    {
        PAD* pad = static_cast<PAD*>( aItem );
        return ( pad->GetParentFootprint() ? str( pad->GetParentFootprint()->GetReference() ) : std::string( "?" ) ) + "."
               + str( pad->GetNumber() );
    }

    if( aItem->Type() == PCB_VIA_T )
        return "via";

    if( aItem->Type() == PCB_ZONE_T )
        return "zone";

    if( aItem->Type() == PCB_FOOTPRINT_T )
        return "hole of " + str( static_cast<FOOTPRINT*>( aItem )->GetReference() );

    return "track";
}


struct OBSTACLE
{
    BOARD_ITEM*  item;
    PCB_LAYER_ID layer;     // UNDEFINED_LAYER: a hole (every layer)
    int          trackReach;
    int          viaReach;
    bool         anyNet = false;    // shuts every net, its own too
};


/// A track and a through via whose room the grids bound; the clearances are the ones KiCad's rules give
/// a probe of this net
struct ORACLE_PROBE
{
    int  net = 0;
    int  width = 0;
    int  viaDia = 0;
    int  viaDrill = 0;
    bool vias = false;
};


/// How much farther than aReach a cell's centre stays from an obstacle on the pessimistic grid: a path runs from
/// centre to centre, and the middle of a diagonal step comes nearer to a round or a corner than its ends do. Enough
/// also for a step to a centre exactly at the reach (beside a straight edge, see besideEdge)
static int stepRoom( int aReach, int aCell )
{
    return (int) std::ceil( (double) aCell * aCell / std::max( aReach, aCell ) ) + 1;
}


/// A shape's edges by where they lie: Near( p ) gives, in the shape's order, at least those within aNear of p (a
/// pour has tens of thousands, a cell on its rim a few beside it)
class EDGE_INDEX
{
public:
    EDGE_INDEX( const SHAPE_POLY_SET& aShape, int aNear )
    {
        auto boxOf = []( const SEG& aEdge )
        {
            BOX2I b( aEdge.A, aEdge.B - aEdge.A );
            return b.Normalize();
        };

        for( auto it = aShape.CIterateSegmentsWithHoles(); it; it++ )
            m_edges.push_back( *it );

        // few edges: all of them
        if( m_edges.size() <= 32 )
        {
            m_bins.resize( 1 );

            for( uint32_t i = 0; i < m_edges.size(); ++i )
                m_bins[0].push_back( i );

            return;
        }

        BOX2I box = boxOf( m_edges[0] );

        for( const SEG& edge : m_edges )
            box.Merge( boxOf( edge ) );

        box.Inflate( aNear + 1 );
        m_origin = box.GetOrigin();
        m_bin = std::max( 2 * aNear + 1, 1 );

        while( ( (int64_t) box.GetWidth() / m_bin + 1 ) * ( (int64_t) box.GetHeight() / m_bin + 1 ) > 1 << 18 )
            m_bin *= 2;

        m_nx = (int) ( box.GetWidth() / m_bin ) + 1;
        m_ny = (int) ( box.GetHeight() / m_bin ) + 1;
        m_bins.resize( (size_t) m_nx * m_ny );

        for( uint32_t i = 0; i < m_edges.size(); ++i )
        {
            BOX2I reach = boxOf( m_edges[i] );
            reach.Inflate( aNear + 1 );

            const int x0 = ( reach.GetLeft() - m_origin.x ) / m_bin, x1 = std::min( m_nx - 1, ( reach.GetRight() - m_origin.x ) / m_bin );
            const int y0 = ( reach.GetTop() - m_origin.y ) / m_bin, y1 = std::min( m_ny - 1, ( reach.GetBottom() - m_origin.y ) / m_bin );

            for( int y = std::max( 0, y0 ); y <= y1; ++y )
            {
                for( int x = std::max( 0, x0 ); x <= x1; ++x )
                    m_bins[(size_t) y * m_nx + x].push_back( i );
            }
        }
    }

    const SEG& Edge( uint32_t aIndex ) const { return m_edges[aIndex]; }

    const std::vector<uint32_t>& Near( const VECTOR2I& aAt ) const
    {
        static const std::vector<uint32_t> none;

        if( m_bins.size() == 1 && m_nx == 0 )
            return m_bins[0];

        if( aAt.x < m_origin.x || aAt.y < m_origin.y )
            return none;

        const int x = ( aAt.x - m_origin.x ) / m_bin, y = ( aAt.y - m_origin.y ) / m_bin;
        return x < m_nx && y < m_ny ? m_bins[(size_t) y * m_nx + x] : none;
    }

private:
    std::vector<SEG>                   m_edges;
    std::vector<std::vector<uint32_t>> m_bins;
    VECTOR2I                           m_origin;
    int                                m_bin = 1;
    int                                m_nx = 0, m_ny = 0;
};


/// The board's obstacles to aProbe's track centre and via centre, rasterised on aGrid in aModes (OPT: under
/// the true shape by the cell's reach; PES: a centre outside is legal, and so is a step between two such).
/// aMark( owner, layer, cell, mode ) per shut cell:
/// owner the net of the copper that shuts it (-1: shut for every net), layer an index in aLayers or -1 for
/// the via grid. Copper of aSkipNet is left out (hole to hole is not). aZonesYield: zone copper shuts no
/// via cell (a refill clears round a new via). Tracks and vias of aYieldTracks' nets are left out (their
/// pads are not). Returns the obstacles.
template <typename FN>
std::vector<OBSTACLE> rasteriseObstacles( BOARD* aBoard, const std::vector<PCB_LAYER_ID>& aLayers, const ORACLE_GRID& aGrid,
                                          const SHAPE_POLY_SET& aOutline, int aDiag, int aMaxError, const ORACLE_PROBE& aProbe,
                                          int aSkipNet, const std::vector<uint8_t>& aModes, bool aZonesYield, FN aMark,
                                          const std::set<int>* aYieldTracks = nullptr )
{
    const BOARD_DESIGN_SETTINGS& ds = aBoard->GetDesignSettings();
    std::shared_ptr<DRC_ENGINE>  drc = ds.m_DRCEngine;
    const int                    L = (int) aLayers.size();
    const size_t                 cells = aGrid.Cells();
    const int                    halfWidth = aProbe.width / 2, viaRadius = aProbe.viaDia / 2;
    const bool                   vias = aProbe.vias;
    const int                    fineError = std::clamp( aGrid.cell / 40, 1, aMaxError );

    std::vector<uint8_t>         inner( std::find( aModes.begin(), aModes.end(), PES ) != aModes.end() ? cells : 0, 0 );

    auto growBy = [&]( uint8_t aMode, int aReach, bool aVia )
    {
        return aMode == OPT ? aReach - aDiag : aReach + ( aVia ? -1 : std::min( stepRoom( aReach, aGrid.cell ), aDiag ) );
    };

    // a straight edge of the shape has aAt at aReach or more in front of its line and all of the shape within aNear
    // behind it: a step between two such centres of one edge keeps the reach, however little room there is
    auto besideEdge = [&]( const EDGE_INDEX& aEdges, const VECTOR2I& aAt, int aReach, int aNear )
    {
        std::vector<VECTOR2I> close;
        double                most = 0;
        VECTOR2D              normal;
        VECTOR2I              on;

        for( const uint32_t i : aEdges.Near( aAt ) )
        {
            const SEG&     edge = aEdges.Edge( i );
            const VECTOR2I at = edge.NearestPoint( aAt );

            if( ( VECTOR2D( aAt ) - VECTOR2D( at ) ).EuclideanNorm() > aNear )
                continue;

            close.push_back( at );
            const VECTOR2D along( edge.B - edge.A );
            const double   length = along.EuclideanNorm();

            if( length < 4.0 * aGrid.cell )
                continue;

            VECTOR2D     n( -along.y / length, along.x / length );
            const double d = n.Dot( VECTOR2D( aAt - edge.A ) );

            if( std::abs( d ) > most )
            {
                most = std::abs( d );
                normal = d < 0 ? n * -1.0 : n;
                on = edge.A;
            }
        }

        return most >= aReach - 1
               && std::all_of( close.begin(), close.end(), [&]( const VECTOR2I& aPoint )
                               { return normal.Dot( VECTOR2D( aPoint - on ) ) <= 1.5; } );
    };

    // the board edge: centres within the edge clearance (+ the half track / via) of the outline, or outside
    {
        const int edgeClr = std::max( ds.m_CopperEdgeClearance, 0 );

        for( const auto& [reach, isVia] : { std::pair( edgeClr + halfWidth, false ), std::pair( edgeClr + viaRadius, true ) } )
        {
            if( isVia && !vias )
                continue;

            for( const uint8_t mode : aModes )
            {
                SHAPE_POLY_SET inside = aOutline;
                const int      by = growBy( mode, reach, isVia );
                const int      error = mode == OPT ? aMaxError : fineError;

                if( by > 0 )
                    inside.Deflate( by, CORNER_STRATEGY::ROUND_ALL_CORNERS, error );
                else if( by < 0 )
                    inside.Inflate( -by, CORNER_STRATEGY::ROUND_ALL_CORNERS, error );

                std::vector<uint8_t> in( cells, 0 );
                aGrid.Fill( inside, [&]( size_t i ) { in[i] = 1; } );

                for( size_t i = 0; i < cells; ++i )
                {
                    if( in[i] )
                        continue;

                    if( isVia )
                    {
                        aMark( -1, -1, i, mode );
                    }
                    else
                    {
                        for( int l = 0; l < L; ++l )
                            aMark( -1, l, i, mode );
                    }
                }
            }
        }
    }

    PCB_TRACK probeTrack( aBoard );
    probeTrack.SetNetCode( aProbe.net );
    probeTrack.SetWidth( std::max( aProbe.width, 1 ) );

    PCB_VIA probeVia( aBoard );
    probeVia.SetNetCode( aProbe.net );
    probeVia.SetViaType( VIATYPE::THROUGH );
    probeVia.SetLayerPair( F_Cu, B_Cu );
    probeVia.SetWidth( PADSTACK::ALL_LAYERS, std::max( aProbe.viaDia, 1 ) );
    probeVia.SetDrill( std::max( aProbe.viaDrill, 1 ) );

    auto clearance = [&]( BOARD_ITEM* aProbeItem, BOARD_ITEM* aItem, PCB_LAYER_ID aLayer, DRC_CONSTRAINT_T aType, int aFloor )
    {
        int c = aFloor;

        if( drc )
        {
            const VECTOR2I at = aItem->GetBoundingBox().Centre();

            if( aProbeItem == &probeTrack )
            {
                probeTrack.SetStart( at );
                probeTrack.SetEnd( at );
                probeTrack.SetLayer( aLayer );
            }
            else
            {
                probeVia.SetPosition( at );
            }

            DRC_CONSTRAINT rule = drc->EvalRules( aType, aProbeItem, aItem, aLayer );

            if( rule.GetValue().HasMin() )
                c = std::max( c, rule.GetValue().Min() );
        }

        return c;
    };

    auto ownerOf = [&]( BOARD_ITEM* aItem )
    {
        BOARD_CONNECTED_ITEM* bci = dynamic_cast<BOARD_CONNECTED_ITEM*>( aItem );
        return bci && bci->GetNetCode() > 0 ? bci->GetNetCode() : -1;
    };

    // an item's copper on a layer, grown by aReach, under (OPT) or over (PES) the true shape
    auto mark = [&]( int aOwner, int aLayer, int aReach, const std::function<void( SHAPE_POLY_SET&, int, int, ERROR_LOC )>& aShape )
    {
        for( const uint8_t mode : aModes )
        {
            const int      grow = growBy( mode, aReach, aLayer < 0 );
            SHAPE_POLY_SET poly;
            aShape( poly, std::max( grow, 0 ), mode == OPT ? aMaxError : fineError, mode == OPT ? ERROR_INSIDE : ERROR_OUTSIDE );

            if( grow < 0 )
                poly.Deflate( -grow, CORNER_STRATEGY::ROUND_ALL_CORNERS, aMaxError );

            if( mode == OPT || aLayer < 0 )
            {
                aGrid.Fill( poly, [&]( size_t i ) { aMark( aOwner, aLayer, i, mode ); } );
                continue;
            }

            // the centres exactly at the reach of a straight edge stay open: tracks fill a gap of their exact width
            SHAPE_POLY_SET close, bare;
            aShape( close, std::max( aReach - 1, 0 ), fineError, ERROR_OUTSIDE );
            aShape( bare, 0, fineError, ERROR_OUTSIDE );
            const EDGE_INDEX edges( bare, grow + fineError );
            aGrid.Fill( close, [&]( size_t i ) { inner[i] = 1; } );
            aGrid.Fill( poly, [&]( size_t i )
            {
                if( inner[i] || !besideEdge( edges, aGrid.Centre( (int) ( i % aGrid.nx ), (int) ( i / aGrid.nx ) ), aReach, grow + fineError ) )
                    aMark( aOwner, aLayer, i, mode );
            } );
            aGrid.Fill( close, [&]( size_t i ) { inner[i] = 0; } );
        }
    };

    std::vector<OBSTACLE> obstacles;

    // an item farther from the grid than any reach marks no cell of it
    BOX2I reachBox( aGrid.origin, VECTOR2I( (int64_t) aGrid.nx * aGrid.cell, (int64_t) aGrid.ny * aGrid.cell ) );
    reachBox.Inflate( ds.GetBiggestClearanceValue() + std::max( halfWidth, viaRadius ) + aProbe.viaDrill + 2 * aDiag
                      + pcbIUScale.mmToIU( 0.1 ) );

    auto farSpot = [&]( BOARD_ITEM* aItem ) { return !aItem->GetBoundingBox().Intersects( reachBox ); };

    auto addCopper = [&]( BOARD_CONNECTED_ITEM* aItem )
    {
        if( ( aItem->GetNetCode() == aSkipNet && aSkipNet > 0 ) || farSpot( aItem ) )
            return;

        for( int l = 0; l < L; ++l )
        {
            const PCB_LAYER_ID layer = aLayers[l];

            if( !aItem->IsOnLayer( layer ) )
                continue;

            if( aItem->Type() == PCB_PAD_T && !static_cast<PAD*>( aItem )->FlashLayer( layer ) )
                continue;

            if( aItem->Type() == PCB_VIA_T && !static_cast<PCB_VIA*>( aItem )->FlashLayer( layer ) )
                continue;

            const int clr = clearance( &probeTrack, aItem, layer, CLEARANCE_CONSTRAINT, ds.m_MinClearance );
            int viaReach = 0;

            if( vias )
            {
                // the via's ring by copper clearance, its hole by hole clearance
                const int vclr = clearance( &probeVia, aItem, layer, CLEARANCE_CONSTRAINT, ds.m_MinClearance );
                const int hclr = clearance( &probeVia, aItem, layer, HOLE_CLEARANCE_CONSTRAINT, ds.m_HoleClearance );
                viaReach = std::max( vclr + viaRadius, hclr + aProbe.viaDrill / 2 );
            }

            obstacles.push_back( { aItem, layer, clr + halfWidth, viaReach } );
        }
    };

    for( FOOTPRINT* fp : aBoard->Footprints() )
    {
        for( PAD* pad : fp->Pads() )
        {
            addCopper( pad );

            // no via in a pad without a hole, of its own net neither
            if( vias && !pad->HasHole() && ( aSkipNet <= 0 || pad->GetNetCode() == aSkipNet ) )
            {
                for( const PCB_LAYER_ID layer : aLayers )
                {
                    if( pad->IsOnLayer( layer ) && pad->FlashLayer( layer ) )
                        obstacles.push_back( { pad, layer, -1, viaRadius, true } );
                }
            }

            if( pad->HasHole() && !farSpot( pad ) )
                obstacles.push_back( { pad, UNDEFINED_LAYER, 0, 0 } );
        }
    }

    for( PCB_TRACK* t : aBoard->Tracks() )
    {
        if( aYieldTracks && aYieldTracks->count( t->GetNetCode() ) )
            continue;

        addCopper( t );

        if( t->Type() == PCB_VIA_T && !farSpot( t ) )
            obstacles.push_back( { t, UNDEFINED_LAYER, 0, 0 } );
    }

    std::vector<ZONE*> zones( aBoard->Zones().begin(), aBoard->Zones().end() );

    for( FOOTPRINT* fp : aBoard->Footprints() )
        zones.insert( zones.end(), fp->Zones().begin(), fp->Zones().end() );

    for( ZONE* zone : zones )
    {
        if( zone->GetIsRuleArea() )
        {
            if( farSpot( zone ) )
                continue;

            for( int l = 0; l < L; ++l )
            {
                if( zone->IsOnLayer( aLayers[l] ) )
                    obstacles.push_back( { zone, aLayers[l], zone->GetDoNotAllowTracks() ? halfWidth : -1,
                                           zone->GetDoNotAllowVias() ? viaRadius : -1 } );
            }
        }
        else
        {
            addCopper( zone );
        }
    }

    for( OBSTACLE& o : obstacles )
    {
        if( o.layer == UNDEFINED_LAYER )
        {
            // a hole: the hole clearance to a track on every layer, hole to hole to a via
            std::shared_ptr<SHAPE_SEGMENT> hole = o.item->Type() == PCB_PAD_T
                                                          ? static_cast<PAD*>( o.item )->GetEffectiveHoleShape()
                                                          : static_cast<PCB_VIA*>( o.item )->GetEffectiveHoleShape();

            if( !hole )
                continue;

            auto shape = [&]( SHAPE_POLY_SET& aPoly, int aGrow, int aError, ERROR_LOC aLoc )
            {
                TransformOvalToPolygon( aPoly, hole->GetSeg().A, hole->GetSeg().B, hole->GetWidth() + 2 * aGrow, aError, aLoc );
            };

            const int owner = ownerOf( o.item );

            if( !( owner == aSkipNet && aSkipNet > 0 ) )
            {
                const int hc = clearance( &probeTrack, o.item, aLayers[0], HOLE_CLEARANCE_CONSTRAINT, ds.m_HoleClearance );
                o.trackReach = hc + halfWidth;

                for( int l = 0; l < L; ++l )
                    mark( owner, l, hc + halfWidth, shape );
            }

            if( vias )
            {
                // hole to hole for any net; another net's hole also keeps hole clearance from the via's ring
                const int h2h = clearance( &probeVia, o.item, aLayers[0], HOLE_TO_HOLE_CONSTRAINT, ds.m_HoleToHoleMin );
                o.viaReach = h2h + aProbe.viaDrill / 2;
                mark( -1, -1, h2h + aProbe.viaDrill / 2, shape );

                if( !( owner == aSkipNet && aSkipNet > 0 ) )
                {
                    const int hv = clearance( &probeVia, o.item, aLayers[0], HOLE_CLEARANCE_CONSTRAINT, ds.m_HoleClearance );
                    o.viaReach = std::max( o.viaReach, hv + aProbe.viaDia / 2 );
                    mark( owner, -1, hv + aProbe.viaDia / 2, shape );
                }
            }

            continue;
        }

        const int l = (int) ( std::find( aLayers.begin(), aLayers.end(), o.layer ) - aLayers.begin() );
        const bool ruleArea = o.item->Type() == PCB_ZONE_T && static_cast<ZONE*>( o.item )->GetIsRuleArea();

        auto shape = [&]( SHAPE_POLY_SET& aPoly, int aGrow, int aError, ERROR_LOC aLoc )
        {
            if( ruleArea )
            {
                aPoly = static_cast<ZONE*>( o.item )->GetBoardOutline();

                if( aGrow > 0 )
                    aPoly.Inflate( aGrow, CORNER_STRATEGY::ROUND_ALL_CORNERS, aError );

                return;
            }

            o.item->TransformShapeToPolygon( aPoly, o.layer, aGrow, aError, aLoc );
        };

        const int owner = ruleArea || o.anyNet ? -1 : ownerOf( o.item );

        if( o.trackReach >= 0 )
            mark( owner, l, o.trackReach, shape );

        if( vias && o.viaReach >= 0 && !( aZonesYield && !ruleArea && o.item->Type() == PCB_ZONE_T ) )
            mark( owner, -1, o.viaReach, shape );
    }

    return obstacles;
}

} // namespace


/// A finer search over a window of a connection the whole-board grids leave undecided: the coarse grid
/// and its pessimistic rooms of the start and of the goal (per state) seed the window's ends; path: the
/// window's path, corners and layer indices, when found
struct ORACLE_WINDOW
{
    BOX2I                                         box;
    int                                           cell = 0;
    ORACLE_GRID                                   coarse;
    const std::vector<uint8_t>*                   startRoom = nullptr;
    const std::vector<uint8_t>*                   goalRoom = nullptr;
    mutable std::vector<std::pair<VECTOR2I, int>> path;
};


static KOPENAPI_RESULT oracleRun( KOPENAPI_CONTEXT& aCtx, const nlohmann::json& aArgs, const ORACLE_WINDOW* aWindow )
{
    std::shared_ptr<PCB_CONTEXT> context = KopenapiPcbContext( aCtx );

    if( !context )
        return KopenapiNoBoard();

    BOARD* board = context->GetBoard();

    if( std::string rulesError; !KopenapiDesignRulesFromDisk( board, &rulesError ) )
        return KOPENAPI_RESULT::Error( 422, rulesError );

    const auto started = std::chrono::steady_clock::now();

    auto padOf = [&]( const std::string& aName ) -> PAD*
    {
        const size_t dot = aName.rfind( '.' );

        if( dot == std::string::npos )
            return nullptr;

        for( FOOTPRINT* fp : board->Footprints() )
        {
            if( str( fp->GetReference() ) != aName.substr( 0, dot ) )
                continue;

            for( PAD* pad : fp->Pads() )
            {
                if( str( pad->GetNumber() ) == aName.substr( dot + 1 ) )
                    return pad;
            }
        }

        return nullptr;
    };

    std::shared_ptr<CONNECTIVITY_DATA> conn = board->GetConnectivity();
    PAD* from = padOf( aArgs.value( "from", std::string() ) );
    PAD* to = aArgs.contains( "to" ) ? padOf( aArgs.value( "to", std::string() ) ) : nullptr;

    // a net alone: its first pad whose island is not the whole net
    if( !from && aArgs.contains( "net" ) && !aArgs.contains( "from" ) )
    {
        const NETINFO_ITEM* info = KopenapiFindNet( board, aArgs["net"].get<std::string>() );

        if( !info || info->GetNetCode() <= 0 )
            return KOPENAPI_RESULT::Error( 404, "no net " + aArgs["net"].get<std::string>() );

        const std::vector<BOARD_CONNECTED_ITEM*> netItems =
                conn->GetNetItems( info->GetNetCode(), { PCB_PAD_T, PCB_TRACE_T, PCB_ARC_T, PCB_VIA_T } );

        for( FOOTPRINT* fp : board->Footprints() )
        {
            for( PAD* pad : fp->Pads() )
            {
                if( from || pad->GetNetCode() != info->GetNetCode() )
                    continue;

                std::set<const BOARD_CONNECTED_ITEM*> island = { pad };

                for( BOARD_CONNECTED_ITEM* item : conn->GetConnectedItems( pad ) )
                    island.insert( item );

                for( BOARD_CONNECTED_ITEM* item : netItems )
                {
                    if( !island.count( item ) )
                    {
                        from = pad;
                        break;
                    }
                }
            }
        }

        if( !from )
            return KOPENAPI_RESULT::Ok( { { "verdict", "connected" }, { "reason", "the net is one island" } } );
    }

    if( !from || ( aArgs.contains( "to" ) && !to ) )
        return KOPENAPI_RESULT::Error( 404, "from / to: pads as REF.NUMBER (or net alone)" );

    if( from->GetNetCode() <= 0 || ( to && from->GetNetCode() != to->GetNetCode() ) )
        return KOPENAPI_RESULT::Error( 400, "from and to must be pads of the same net" );

    const int                    net = from->GetNetCode();
    const LSET                   copper = LSET::AllCuMask( board->GetCopperLayerCount() );
    const std::vector<PCB_LAYER_ID> layers = copper.Seq();
    const int                    L = (int) layers.size();
    // layers the path may use: the rest stay obstacles to a via, shut to a track
    std::vector<bool>            shutLayer( L, false );

    if( aArgs.contains( "layers" ) )
    {
        int open = 0;

        for( int l = 0; l < L; ++l )
        {
            bool asked = false;

            for( const nlohmann::json& name : aArgs["layers"] )
                asked |= name.is_string() && board->GetLayerID( wxString::FromUTF8( name.get<std::string>() ) ) == layers[l];

            shutLayer[l] = !asked;
            open += asked;
        }

        if( !open )
            return KOPENAPI_RESULT::Error( 400, "layers: copper layers of the board" );
    }

    const KOPENAPI_RULE_TRACK rt = KopenapiRuleTrack( board, net, from->GetPosition(), from->GetPrincipalLayer() );
    const KOPENAPI_RULE_VIA   rv = KopenapiRuleVia( board, net, from->GetPosition(), from->GetPrincipalLayer() );
    const int width = aArgs.contains( "width_mm" ) ? pcbIUScale.mmToIU( aArgs["width_mm"].get<double>() ) : rt.min;
    const int viaDia = aArgs.contains( "via_mm" ) ? pcbIUScale.mmToIU( aArgs["via_mm"].get<double>() ) : rv.dia;
    const int viaDrill = aArgs.contains( "drill_mm" ) ? pcbIUScale.mmToIU( aArgs["drill_mm"].get<double>() ) : rv.drill;
    const bool vias = aArgs.value( "vias", true ) && L > 1;

    if( width <= 0 )
        return KOPENAPI_RESULT::Error( 400, "width_mm > 0" );

    SHAPE_POLY_SET outline;

    if( !board->GetBoardPolygonOutlines( outline, true ) || outline.OutlineCount() == 0 )
        return KOPENAPI_RESULT::Error( 422, "the board has no outline" );

    // the grid over the whole board: the asked cell, coarser when it would pass the cell budget
    ORACLE_GRID grid;
    const BOX2I edges = aWindow ? aWindow->box : outline.BBox();
    grid.cell = aWindow ? aWindow->cell : pcbIUScale.mmToIU( std::max( 0.005, aArgs.value( "cell_mm", 0.025 ) ) );
    const double budget = aArgs.value( "max_cells_m", 20.0 ) * 1e6;

    while( (double) edges.GetWidth() / grid.cell * edges.GetHeight() / grid.cell > budget )
        grid.cell = grid.cell * 5 / 4 + 1;

    grid.origin = edges.GetOrigin();
    grid.nx = edges.GetWidth() / grid.cell + 1;
    grid.ny = edges.GetHeight() / grid.cell + 1;

    if( aWindow && grid.cell >= aWindow->coarse.cell )
        return KOPENAPI_RESULT::Ok( { { "verdict", "unknown" } } );

    const size_t cells = grid.Cells();
    const int    maxError = std::max( 1, grid.cell / 8 );
    // a cell's centre to its farthest point, and the polygons' error on top
    const int    diag = (int) std::ceil( grid.cell * M_SQRT1_2 ) + maxError + 1;

    std::vector<uint8_t> track( cells * L, 0 );   // per layer: a track's centre
    std::vector<uint8_t> via( cells, 0 );         // a through via's centre

    // the islands the connection joins, and the net's other copper: none of them is in the way
    std::set<const BOARD_ITEM*> islandA, islandB;

    islandA.insert( from );

    for( BOARD_CONNECTED_ITEM* item : conn->GetConnectedItems( from ) )
        islandA.insert( item );

    // copper of the net named by the caller: pieces a pour joins while its fill is out
    auto addItems = [&]( const char* aKey, std::set<const BOARD_ITEM*>& aIsland )
    {
        for( const nlohmann::json& id : aArgs.value( aKey, nlohmann::json::array() ) )
        {
            auto* item = id.is_string() ? dynamic_cast<BOARD_CONNECTED_ITEM*>( board->ResolveItem( KIID( id.get<std::string>() ), true ) )
                                        : nullptr;

            if( !item || item->GetNetCode() != net || aIsland.count( item ) )
                continue;

            aIsland.insert( item );

            for( BOARD_CONNECTED_ITEM* joined : conn->GetConnectedItems( item ) )
                aIsland.insert( joined );
        }
    };

    addItems( "start_items", islandA );
    addItems( "goal_items", islandB );

    if( std::any_of( islandB.begin(), islandB.end(), [&]( const BOARD_ITEM* aItem ) { return islandA.count( aItem ) > 0; } ) )
        return KOPENAPI_RESULT::Ok( { { "verdict", "connected" }, { "reason", "the start's copper and goal_items are joined already" } } );

    if( to )
    {
        islandB.insert( to );

        for( BOARD_CONNECTED_ITEM* item : conn->GetConnectedItems( to ) )
            islandB.insert( item );
    }
    else if( islandB.empty() )
    {
        // no target named: any copper of the net off the start's island
        for( BOARD_CONNECTED_ITEM* item : conn->GetNetItems( net, { PCB_PAD_T, PCB_TRACE_T, PCB_ARC_T, PCB_VIA_T } ) )
        {
            if( !islandA.count( item ) )
                islandB.insert( item );
        }

        if( islandB.empty() )
            return KOPENAPI_RESULT::Ok( { { "verdict", "connected" }, { "reason", "the net is one island" } } );
    }

    if( to && islandA.count( to ) )
        return KOPENAPI_RESULT::Ok( { { "verdict", "connected" }, { "reason", "from and to are joined already" } } );

    ORACLE_PROBE probe;
    probe.net = net;
    probe.width = width;
    probe.viaDia = viaDia;
    probe.viaDrill = viaDrill;
    probe.vias = vias;

    const std::vector<OBSTACLE> obstacles = rasteriseObstacles( board, layers, grid, outline, diag, maxError, probe, net, { OPT, PES },
                                                                aArgs.value( "zones_yield", true ),
            [&]( int, int aLayer, size_t aCell, uint8_t aMode )
            {
                if( aLayer < 0 )
                    via[aCell] |= aMode;
                else
                    track[(size_t) aLayer * cells + aCell] |= aMode;
            } );

    for( int l = 0; l < L; ++l )
    {
        if( shutLayer[l] )
            std::fill( track.begin() + (size_t) l * cells, track.begin() + (size_t) ( l + 1 ) * cells, (uint8_t) ( OPT | PES ) );
    }

    // boxes no via may overlap (a chip's ring of pins the router keeps for its pins' ways out)
    for( const nlohmann::json& b : aArgs.value( "no_via_mm", nlohmann::json::array() ) )
    {
        if( !b.is_array() || b.size() != 4 )
            continue;

        const VECTOR2I a( pcbIUScale.mmToIU( b[0].get<double>() ), pcbIUScale.mmToIU( b[1].get<double>() ) );
        const VECTOR2I c( pcbIUScale.mmToIU( b[2].get<double>() ), pcbIUScale.mmToIU( b[3].get<double>() ) );
        BOX2I          box( a, c - a );
        box.Normalize();

        for( const uint8_t mode : { OPT, PES } )
        {
            BOX2I grown = box;
            grown.Inflate( mode == PES ? viaDia / 2 + diag : std::max( viaDia / 2 - diag, 0 ) );
            SHAPE_POLY_SET poly;
            poly.NewOutline();
            poly.Append( grown.GetLeft(), grown.GetTop() );
            poly.Append( grown.GetRight(), grown.GetTop() );
            poly.Append( grown.GetRight(), grown.GetBottom() );
            poly.Append( grown.GetLeft(), grown.GetBottom() );
            grid.Fill( poly, [&]( size_t i ) { via[i] |= mode; } );
        }
    }

    // ways out kept open for other pads: segments [layer, a, b, width, clearance] no copper of this net comes near
    for( const nlohmann::json& w : aArgs.value( "kept_ways", nlohmann::json::array() ) )
    {
        if( !w.is_object() || !w.contains( "a" ) || !w.contains( "b" ) )
            continue;

        const int l = (int) ( std::find_if( layers.begin(), layers.end(),
                                            [&]( PCB_LAYER_ID aId ) { return str( board->GetLayerName( aId ) ) == w.value( "layer", std::string() ); } )
                              - layers.begin() );

        if( l >= L )
            continue;

        const VECTOR2I a( pcbIUScale.mmToIU( w["a"][0].get<double>() ), pcbIUScale.mmToIU( w["a"][1].get<double>() ) );
        const VECTOR2I b( pcbIUScale.mmToIU( w["b"][0].get<double>() ), pcbIUScale.mmToIU( w["b"][1].get<double>() ) );
        const int      half = pcbIUScale.mmToIU( w.value( "width_mm", 0.0 ) ) / 2;
        const int      clr = pcbIUScale.mmToIU( w.value( "clearance_mm", 0.0 ) );

        for( const uint8_t mode : { OPT, PES } )
        {
            const int by = mode == PES ? diag : -diag;

            for( const auto& [reach, isVia] : { std::pair( half + clr + width / 2, false ), std::pair( half + clr + viaDia / 2, true ) } )
            {
                if( isVia && !vias )
                    continue;

                SHAPE_POLY_SET poly;
                TransformOvalToPolygon( poly, a, b, 2 * std::max( reach + by, 1 ), maxError, mode == PES ? ERROR_OUTSIDE : ERROR_INSIDE );

                if( isVia )
                    grid.Fill( poly, [&]( size_t i ) { via[i] |= mode; } );
                else
                    grid.Fill( poly, [&]( size_t i ) { track[(size_t) l * cells + i] |= mode; } );
            }
        }
    }

    // the ends: cells whose centre lies on the island's copper on a layer (optimistic: within the cell's
    // reach of it; pessimistic: inside it by that reach, so a track from that centre touches it)
    auto seeds = [&]( const std::set<const BOARD_ITEM*>& aIsland, uint8_t aMode, uint8_t aBit )
    {
        for( const BOARD_ITEM* item : aIsland )
        {
            if( item->Type() != PCB_PAD_T && item->Type() != PCB_TRACE_T && item->Type() != PCB_ARC_T && item->Type() != PCB_VIA_T )
                continue;

            for( int l = 0; l < L; ++l )
            {
                if( !item->IsOnLayer( layers[l] ) )
                    continue;

                SHAPE_POLY_SET poly;
                item->TransformShapeToPolygon( poly, layers[l], aMode == OPT ? diag : 0, maxError, aMode == OPT ? ERROR_OUTSIDE : ERROR_INSIDE );

                if( aMode == PES )
                    poly.Deflate( diag, CORNER_STRATEGY::ROUND_ALL_CORNERS, maxError );

                grid.Fill( poly, [&]( size_t i ) { track[(size_t) l * cells + i] |= aBit; } );
            }
        }
    };

    // a search from aStart's cells to aGoal's: 8 neighbours on a layer, a via where its cell is open
    struct SEARCH
    {
        bool                 found = false;
        size_t               reached = 0;
        size_t               goalState = 0;
        std::vector<uint8_t> from;   // 0: not reached; 1..8 the step in; 10 a seed; 11 + layer: a via from that layer
    };

    const int DX[8] = { 1, -1, 0, 0, 1, 1, -1, -1 };
    const int DY[8] = { 0, 0, 1, -1, 1, -1, 1, -1 };

    // aFewestVias: in rounds, round k a breadth-first search on the layers from the states k vias reach,
    // so the path found has the fewest vias, the shortest way per round. aViaCost >= 0: the least cost,
    // a straight step 5, a diagonal 7, a via aViaCost (a bucket queue)
    std::vector<uint8_t> bound;   // non-empty: a cell 0 here is shut to a step (not to a seed)

    auto search = [&]( uint8_t aMode, uint8_t aStart, uint8_t aGoal, bool aFewestVias = false, int aViaCost = -1 )
    {
        SEARCH             s;
        std::deque<size_t> open;
        std::vector<std::pair<size_t, uint8_t>> next;   // a via's far state, its step in
        s.from.assign( cells * L, 0 );

        if( aViaCost >= 0 )
        {
            const uint32_t                   viaStep = (uint32_t) std::max( aViaCost, 1 );
            const size_t                     ring = std::max<size_t>( 7, viaStep ) + 1;
            std::vector<uint32_t>            dist( cells * L, UINT32_MAX );
            std::vector<std::vector<size_t>> buckets( ring );
            size_t                           pending = 0;

            for( size_t k = 0; k < cells * L; ++k )
            {
                if( ( track[k] & aStart ) && !( track[k] & aMode ) )
                {
                    dist[k] = 0;
                    s.from[k] = 10;
                    buckets[0].push_back( k );
                    pending++;
                }
            }

            auto relax = [&]( size_t aState, uint32_t aCost, uint8_t aStep )
            {
                if( aCost < dist[aState] && s.from[aState] != 10 )
                {
                    dist[aState] = aCost;
                    s.from[aState] = aStep;
                    buckets[aCost % ring].push_back( aState );
                    pending++;
                }
            };

            for( uint32_t cost = 0; pending; ++cost )
            {
                std::vector<size_t>& bucket = buckets[cost % ring];

                while( !bucket.empty() )
                {
                    const size_t k = bucket.back();
                    bucket.pop_back();
                    pending--;

                    if( dist[k] != cost )
                        continue;

                    s.reached++;

                    if( track[k] & aGoal )
                    {
                        s.found = true;
                        s.goalState = k;
                        return s;
                    }

                    const int    l = (int) ( k / cells );
                    const size_t i = k % cells;
                    const int    x = (int) ( i % grid.nx ), y = (int) ( i / grid.nx );

                    for( int d = 0; d < 8; ++d )
                    {
                        const int nx = x + DX[d], ny = y + DY[d];

                        if( nx < 0 || ny < 0 || nx >= grid.nx || ny >= grid.ny )
                            continue;

                        const size_t n = (size_t) l * cells + (size_t) ny * grid.nx + nx;

                        if( !( track[n] & aMode ) && ( bound.empty() || bound[n % cells] ) )
                            relax( n, cost + ( d < 4 ? 5 : 7 ), (uint8_t) ( d + 1 ) );
                    }

                    if( vias && !( via[i] & aMode ) )
                    {
                        for( int m = 0; m < L; ++m )
                        {
                            const size_t n = (size_t) m * cells + i;

                            if( m != l && !( track[n] & aMode ) )
                                relax( n, cost + viaStep, (uint8_t) ( 11 + l ) );
                        }
                    }
                }
            }

            return s;
        }

        for( size_t k = 0; k < cells * L; ++k )
        {
            if( ( track[k] & aStart ) && !( track[k] & aMode ) )
            {
                s.from[k] = 10;
                open.push_back( k );
            }
        }

        while( !open.empty() || !next.empty() )
        {
            if( open.empty() )
            {
                for( const auto& [n, step] : next )
                {
                    if( !s.from[n] )
                    {
                        s.from[n] = step;
                        open.push_back( n );
                    }
                }

                next.clear();
                continue;
            }

            const size_t k = open.front();
            open.pop_front();
            s.reached++;

            if( track[k] & aGoal )
            {
                s.found = true;
                s.goalState = k;
                return s;
            }

            const int    l = (int) ( k / cells );
            const size_t i = k % cells;
            const int    x = (int) ( i % grid.nx ), y = (int) ( i / grid.nx );

            for( int d = 0; d < 8; ++d )
            {
                const int nx = x + DX[d], ny = y + DY[d];

                if( nx < 0 || ny < 0 || nx >= grid.nx || ny >= grid.ny )
                    continue;

                const size_t n = (size_t) l * cells + (size_t) ny * grid.nx + nx;

                if( !s.from[n] && !( track[n] & aMode ) && ( bound.empty() || bound[n % cells] ) )
                {
                    s.from[n] = (uint8_t) ( d + 1 );
                    open.push_back( n );
                }
            }

            if( vias && !( via[i] & aMode ) )
            {
                for( int m = 0; m < L; ++m )
                {
                    const size_t n = (size_t) m * cells + i;

                    if( m != l && !s.from[n] && !( track[n] & aMode ) )
                    {
                        if( aFewestVias )
                        {
                            next.emplace_back( n, (uint8_t) ( 11 + l ) );
                        }
                        else
                        {
                            s.from[n] = (uint8_t) ( 11 + l );
                            open.push_back( n );
                        }
                    }
                }
            }
        }

        return s;
    };

    seeds( islandA, OPT, START_OPT );
    seeds( islandB, OPT, GOAL_OPT );
    seeds( islandA, PES, START_PES );
    seeds( islandB, PES, GOAL_PES );

    // a window: its cells inside the coarse grid's rooms are ends too (a coarse pessimistic cell is clear
    // at every point, so a fine cell in it is)
    if( aWindow )
    {
        const ORACLE_GRID& c = aWindow->coarse;
        const size_t       coarseCells = c.Cells();

        for( int l = 0; l < L; ++l )
        {
            for( int y = 0; y < grid.ny; ++y )
            {
                for( int x = 0; x < grid.nx; ++x )
                {
                    const VECTOR2I at = grid.Centre( x, y ) - c.origin;

                    if( at.x < 0 || at.y < 0 || at.x / c.cell >= c.nx || at.y / c.cell >= c.ny )
                        continue;

                    const size_t ck = (size_t) l * coarseCells + (size_t) ( at.y / c.cell ) * c.nx + at.x / c.cell;
                    const size_t k = (size_t) l * cells + (size_t) y * grid.nx + x;

                    if( ( *aWindow->startRoom )[ck] )
                        track[k] |= START_PES;

                    if( ( *aWindow->goalRoom )[ck] )
                        track[k] |= GOAL_PES;
                }
            }
        }
    }

    nlohmann::json out = { { "net", str( UnescapeString( from->GetNetname() ) ) },
                           { "from", itemName( from ) },
                           { "to", to ? nlohmann::json( itemName( to ) ) : nlohmann::json( "the net's other islands" ) },
                           { "width_mm", pcbIUScale.IUTomm( width ) },
                           { "rules_width_mm", { { "min", pcbIUScale.IUTomm( rt.min ) }, { "opt", pcbIUScale.IUTomm( rt.opt ) } } },
                           { "via_mm", vias ? nlohmann::json( { pcbIUScale.IUTomm( viaDia ), pcbIUScale.IUTomm( viaDrill ) } ) : nlohmann::json() },
                           { "cell_mm", pcbIUScale.IUTomm( grid.cell ) },
                           { "obstacles", obstacles.size() } };

    // where a path of the optimistic grid crosses cells the pessimistic one shuts: per stretch its narrowest gap,
    // and the items nearest it with their exact room there (distance less the reach the rules ask)
    auto edgeDistance = []( const SHAPE_POLY_SET& aPoly, const VECTOR2I& aAt )
    {
        if( !aPoly.Contains( aAt ) )
            return 0;

        SEG::ecoord best = VECTOR2I::ECOORD_MAX;

        for( auto it = aPoly.CIterateSegmentsWithHoles(); it; ++it )
            best = std::min( best, ( *it ).SquaredDistance( aAt ) );

        return (int) std::sqrt( (double) best );
    };

    // aFromStart / aFromGoal: the pessimistic grid's rooms of the start and of the goal; only the part of
    // the path from where it last leaves the start's room to where it first enters the goal's is a gap
    auto pinches = [&]( const SEARCH& aSearch, const SEARCH& aFromStart, const SEARCH& aFromGoal, std::optional<BOX2I>& aGap )
    {
        struct STEP { size_t state; bool via; bool shut; };
        struct ROOM { int room; std::string name; VECTOR2I toward; const BOARD_ITEM* item; };
        std::vector<STEP> walk;

        for( size_t k = aSearch.goalState;; )
        {
            const uint8_t step = aSearch.from[k];
            const size_t  i = k % cells;
            const bool    isVia = step >= 11;
            walk.push_back( { k, isVia, isVia ? ( via[i] & PES ) != 0 : ( track[k] & PES ) != 0 } );

            if( step == 10 )
                break;

            if( isVia )
            {
                k = (size_t) ( step - 11 ) * cells + i;
                continue;
            }

            const int d = step - 1, x = (int) ( i % grid.nx ), y = (int) ( i / grid.nx );
            k = ( k / cells ) * cells + (size_t) ( y - DY[d] ) * grid.nx + ( x - DX[d] );
        }

        std::reverse( walk.begin(), walk.end() );

        size_t leave = 0, enter = walk.size();

        for( size_t j = 0; j < walk.size(); ++j )
        {
            if( aFromStart.from[walk[j].state] )
                leave = j;
        }

        for( size_t j = leave; j < walk.size(); ++j )
        {
            if( aFromGoal.from[walk[j].state] )
            {
                enter = j;
                break;
            }
        }

        for( size_t j = 0; j < walk.size(); ++j )
        {
            walk[j].shut = walk[j].shut && j > leave && ( j < enter || ( j == enter && walk[j].via ) );

            if( j >= leave && j <= std::min( enter, walk.size() - 1 ) )
            {
                const size_t   i = walk[j].state % cells;
                const VECTOR2I at = grid.Centre( (int) ( i % grid.nx ), (int) ( i / grid.nx ) );

                if( aGap )
                    aGap->Merge( at );
                else
                    aGap = BOX2I( at, VECTOR2I( 0, 0 ) );
            }
        }

        const int edgeClr = std::max( board->GetDesignSettings().m_CopperEdgeClearance, 0 );
        const int halfWidth = width / 2, viaRadius = viaDia / 2;
        const bool zonesYield = aArgs.value( "zones_yield", true );
        nlohmann::json list = nlohmann::json::array();
        int stretches = 0;

        for( size_t a = 0; a < walk.size(); )
        {
            if( !walk[a].shut )
            {
                ++a;
                continue;
            }

            size_t b = a;

            while( b + 1 < walk.size() && walk[b + 1].shut && walk[b + 1].via == walk[a].via )
                ++b;

            ++stretches;

            if( list.size() < 8 )
            {
                // the items round a cell of the path and their room there, tightest first
                auto roomAt = [&]( const STEP& mid )
                {
                    const size_t   i = mid.state % cells;
                    const int      l = (int) ( mid.state / cells );
                    const VECTOR2I at = grid.Centre( (int) ( i % grid.nx ), (int) ( i / grid.nx ) );
                    std::vector<ROOM> room;

                    {
                        const int reach = edgeClr + ( mid.via ? viaRadius : halfWidth );
                        VECTOR2I  nearSpot = at;
                        SEG::ecoord best = VECTOR2I::ECOORD_MAX;

                        for( auto it = outline.CIterateSegmentsWithHoles(); it; ++it )
                        {
                            if( ( *it ).SquaredDistance( at ) < best )
                            {
                                best = ( *it ).SquaredDistance( at );
                                nearSpot = ( *it ).NearestPoint( at );
                            }
                        }

                        room.push_back( { edgeDistance( outline, at ) - reach, "board edge", nearSpot - at, nullptr } );
                    }

                    for( const OBSTACLE& o : obstacles )
                    {
                        const int reach = mid.via ? o.viaReach : o.trackReach;
                        const bool hole = o.layer == UNDEFINED_LAYER;

                        if( reach < 0 || ( !mid.via && !hole && o.layer != layers[l] ) )
                            continue;

                        const BOARD_CONNECTED_ITEM* bci = dynamic_cast<const BOARD_CONNECTED_ITEM*>( o.item );
                        const bool ruleArea = o.item->Type() == PCB_ZONE_T && static_cast<ZONE*>( o.item )->GetIsRuleArea();

                        if( !ruleArea && !o.anyNet && bci && bci->GetNetCode() == net && !( hole && mid.via ) )
                            continue;

                        if( mid.via && zonesYield && !ruleArea && o.item->Type() == PCB_ZONE_T )
                            continue;

                        BOX2I box = o.item->GetBoundingBox();
                        box.Inflate( reach + pcbIUScale.mmToIU( 1.0 ) );

                        if( !box.Contains( at ) )
                            continue;

                        int      dist = 0;
                        VECTOR2I nearSpot = at;

                        if( ruleArea )
                        {
                            const SHAPE_POLY_SET area = static_cast<ZONE*>( o.item )->GetBoardOutline();
                            dist = area.Contains( at ) ? 0 : (int) std::sqrt( (double) area.SquaredDistance( at, false, &nearSpot ) );
                        }
                        else if( hole )
                        {
                            std::shared_ptr<SHAPE_SEGMENT> h = o.item->Type() == PCB_PAD_T ? static_cast<PAD*>( o.item )->GetEffectiveHoleShape()
                                                                                           : static_cast<PCB_VIA*>( o.item )->GetEffectiveHoleShape();
                            if( !h )
                                continue;

                            h->Collide( at, std::numeric_limits<int>::max() / 2, &dist, &nearSpot );
                        }
                        else
                        {
                            const PCB_LAYER_ID layer = mid.via ? ( o.layer == UNDEFINED_LAYER ? layers[0] : o.layer ) : layers[l];
                            o.item->GetEffectiveShape( layer )->Collide( at, std::numeric_limits<int>::max() / 2, &dist, &nearSpot );
                        }

                        std::string name = itemName( o.item ) + ( hole ? " hole" : ruleArea ? " rule area" : "" ) + " ("
                                           + ( hole ? std::string( "all" ) : str( board->GetLayerName( o.layer ) ) ) + ")";

                        if( bci && !ruleArea )
                            name += " " + str( UnescapeString( bci->GetNetname() ) );

                        room.push_back( { dist - reach, name, nearSpot - at, o.item } );
                    }

                    std::sort( room.begin(), room.end(), []( const ROOM& x, const ROOM& y ) { return x.room < y.room; } );
                    return room;
                };

                // a gap: two items on opposite sides of the cell, its room the sum of theirs
                auto gapAt = [&]( const std::vector<ROOM>& aRoom ) -> std::optional<std::pair<size_t, size_t>>
                {
                    std::optional<std::pair<size_t, size_t>> best;

                    for( size_t x = 0; x < aRoom.size() && x < 24; ++x )
                    {
                        for( size_t y = x + 1; y < aRoom.size() && y < 24; ++y )
                        {
                            const VECTOR2L dx = VECTOR2L( aRoom[x].toward ), dy = VECTOR2L( aRoom[y].toward );

                            if( aRoom[x].item && aRoom[x].item == aRoom[y].item )
                                continue;

                            if( dx.Dot( dy ) >= 0 && dx != VECTOR2L( 0, 0 ) && dy != VECTOR2L( 0, 0 ) )
                                continue;

                            if( !best || aRoom[x].room + aRoom[y].room < aRoom[best->first].room + aRoom[best->second].room )
                                best = std::pair( x, y );
                        }
                    }

                    return best;
                };

                // the stretch's narrowest gap
                size_t pick = ( a + b ) / 2;
                int    best = std::numeric_limits<int>::max();
                const size_t stride = std::max<size_t>( 1, ( b - a + 1 ) / 200 );

                for( size_t j = a; j <= b; j += stride )
                {
                    const std::vector<ROOM> r = roomAt( walk[j] );

                    if( const auto g = gapAt( r ); g && r[g->first].room + r[g->second].room < best )
                    {
                        best = r[g->first].room + r[g->second].room;
                        pick = j;
                    }
                }

                const STEP&    mid = walk[pick];
                const size_t   i = mid.state % cells;
                const int      l = (int) ( mid.state / cells );
                const VECTOR2I at = grid.Centre( (int) ( i % grid.nx ), (int) ( i / grid.nx ) );
                const std::vector<ROOM> room = roomAt( mid );
                nlohmann::json nearest = nlohmann::json::array();

                for( size_t j = 0; j < room.size() && j < 4; ++j )
                    nearest.push_back( { { "item", room[j].name }, { "room_mm", pcbIUScale.IUTomm( room[j].room ) } } );

                nlohmann::json between;

                if( const auto g = gapAt( room ) )
                    between = { { "items", { room[g->first].name, room[g->second].name } },
                                { "room_mm", pcbIUScale.IUTomm( room[g->first].room + room[g->second].room ) } };

                list.push_back( { { "at", { pcbIUScale.IUTomm( at.x ), pcbIUScale.IUTomm( at.y ) } },
                                  { "layer", mid.via ? std::string( "via" ) : str( board->GetLayerName( layers[l] ) ) },
                                  { "cells", b - a + 1 }, { "nearest", nearest }, { "gap", between } } );
            }

            a = b + 1;
        }

        return nlohmann::json( { { "stretches", stretches }, { "first", list } } );
    };

    const int    viaCost = aArgs.contains( "via_cost_mm" )
                               ? (int) std::lround( aArgs["via_cost_mm"].get<double>() * pcbIUScale.mmToIU( 1 ) / grid.cell * 5 )
                               : -1;
    const SEARCH pes = search( PES, START_PES, GOAL_PES, aArgs.value( "fewest_vias", false ), viaCost );

    // the path from a seed to aState in aSearch's tree: corners where the step changes, a via where the
    // layer does
    auto trace = [&]( const SEARCH& aSearch, size_t aState )
    {
        std::vector<std::pair<VECTOR2I, int>> points;
        size_t k = aState;
        int    lastStep = -1;

        while( true )
        {
            const int     l = (int) ( k / cells );
            const size_t  i = k % cells;
            const int     x = (int) ( i % grid.nx ), y = (int) ( i / grid.nx );
            const uint8_t step = aSearch.from[k];

            if( step != lastStep || step >= 10 )
                points.emplace_back( grid.Centre( x, y ), l );

            if( step == 10 )
                break;

            if( step >= 11 )
            {
                const int prev = step - 11;
                k = (size_t) prev * cells + i;
                lastStep = step;
                points.emplace_back( grid.Centre( x, y ), prev );
                continue;
            }

            const int d = step - 1;
            k = (size_t) l * cells + (size_t) ( y - DY[d] ) * grid.nx + ( x - DX[d] );
            lastStep = step;
        }

        std::reverse( points.begin(), points.end() );
        return points;
    };

    auto pathJson = [&]( const std::vector<std::pair<VECTOR2I, int>>& aPoints )
    {
        nlohmann::json path = nlohmann::json::array();

        for( size_t j = 0; j < aPoints.size(); ++j )
        {
            if( j > 0 && aPoints[j] == aPoints[j - 1] )
                continue;

            path.push_back( { { "at", { pcbIUScale.IUTomm( aPoints[j].first.x ), pcbIUScale.IUTomm( aPoints[j].first.y ) } },
                              { "layer", str( board->GetLayerName( layers[aPoints[j].second] ) ) } } );
        }

        return path;
    };

    if( pes.found )
    {
        const std::vector<std::pair<VECTOR2I, int>> points = trace( pes, pes.goalState );

        if( aWindow )
            aWindow->path = points;

        out["verdict"] = "routable";
        out["path"] = pathJson( points );
        out["reached_cells"] = pes.reached;
    }
    else if( aWindow )
    {
        out["verdict"] = "unknown";
    }
    else
    {
        const SEARCH opt = search( OPT, START_OPT, GOAL_OPT );

        if( opt.found )
        {
            out["verdict"] = "unknown";
            out["reason"] = "a way exists in the optimistic grid only: a finer cell_mm decides";
            out["reached_cells"] = opt.reached;
            const SEARCH         back = search( PES, GOAL_PES, START_PES );
            std::optional<BOX2I> gap;
            out["pinches"] = pinches( opt, pes, back, gap );

            // the gap searched again on a finer grid over a window round it, its ends the coarse rooms; a
            // window with no way through has its uncertain cells shut in the optimistic grid and the next
            // optimistic way's gap is tried, a few at most. Only a path found decides
            SEARCH       way = opt;
            const int    ways = aArgs.value( "refine", true ) ? 6 : 0;
            int          tried = 0;
            nlohmann::json windows = nlohmann::json::array();

            for( ; gap && tried < ways; ++tried )
            {
                ORACLE_WINDOW window;
                window.coarse = grid;
                window.startRoom = &pes.from;
                window.goalRoom = &back.from;
                nlohmann::json tries = nlohmann::json::array();

                // a window 8 cells round the gap, then wider: a way round it may leave the first one
                for( const int round : { 8, 24, 56 } )
                {
                    window.box = *gap;
                    window.box.Inflate( grid.cell * round + viaDia );
                    window.box = window.box.Intersect( outline.BBox() );
                    window.cell = grid.cell / 4;

                    // finer by 4 each try while undecided, down to 0.001 mm or the cell budget
                    while( window.cell >= pcbIUScale.mmToIU( 0.001 ) )
                    {
                        const KOPENAPI_RESULT fine = oracleRun( aCtx, aArgs, &window );
                        const double          ran = fine.body.value( "cell_mm", 0.0 );
                        tries.push_back( { { "cell_mm", ran }, { "verdict", fine.body.value( "verdict", std::string() ) } } );

                        if( !window.path.empty() || ran <= 0 || pcbIUScale.mmToIU( ran ) > window.cell )
                            break;

                        window.cell /= 4;
                    }

                    if( !window.path.empty() )
                        break;
                }

                windows.push_back( { { "window_mm", { pcbIUScale.IUTomm( window.box.GetLeft() ), pcbIUScale.IUTomm( window.box.GetTop() ),
                                                      pcbIUScale.IUTomm( window.box.GetRight() ), pcbIUScale.IUTomm( window.box.GetBottom() ) } },
                                     { "tries", tries } } );

                if( !window.path.empty() )
                {
                    // the coarse way to the window's entry, the window's path, the coarse way on to the goal
                    auto coarseState = [&]( const std::pair<VECTOR2I, int>& aAt ) -> std::optional<size_t>
                    {
                        const VECTOR2I d = aAt.first - grid.origin;

                        if( d.x < 0 || d.y < 0 || d.x / grid.cell >= grid.nx || d.y / grid.cell >= grid.ny )
                            return std::nullopt;

                        return (size_t) aAt.second * cells + (size_t) ( d.y / grid.cell ) * grid.nx + d.x / grid.cell;
                    };

                    const std::optional<size_t> entry = coarseState( window.path.front() ), exit = coarseState( window.path.back() );
                    std::vector<std::pair<VECTOR2I, int>> points;

                    if( entry && pes.from[*entry] )
                        points = trace( pes, *entry );

                    points.insert( points.end(), window.path.begin(), window.path.end() );

                    if( exit && back.from[*exit] )
                    {
                        const std::vector<std::pair<VECTOR2I, int>> rest = trace( back, *exit );
                        points.insert( points.end(), rest.rbegin(), rest.rend() );
                    }

                    out["verdict"] = "routable";
                    out["reason"] = "decided on a finer grid over the gap";
                    out["path"] = pathJson( points );
                    break;
                }

                const int x0 = std::max( 0, ( window.box.GetLeft() - grid.origin.x ) / grid.cell );
                const int y0 = std::max( 0, ( window.box.GetTop() - grid.origin.y ) / grid.cell );
                const int x1 = std::min( grid.nx - 1, ( window.box.GetRight() - grid.origin.x ) / grid.cell );
                const int y1 = std::min( grid.ny - 1, ( window.box.GetBottom() - grid.origin.y ) / grid.cell );

                for( int y = y0; y <= y1; ++y )
                {
                    for( int x = x0; x <= x1; ++x )
                    {
                        const size_t i = (size_t) y * grid.nx + x;

                        if( via[i] & PES )
                            via[i] |= OPT;

                        for( int l = 0; l < L; ++l )
                        {
                            uint8_t& t = track[(size_t) l * cells + i];

                            if( ( t & PES ) && !( t & ( START_OPT | GOAL_OPT ) ) )
                                t |= OPT;
                        }
                    }
                }

                way = search( OPT, START_OPT, GOAL_OPT );
                gap.reset();

                if( way.found )
                    pinches( way, pes, back, gap );
            }

            if( !windows.empty() )
            {
                out["refined"] = windows.back();
                out["refined"]["gaps_tried"] = (int) windows.size();
            }
        }
        else
        {
            // no route: the room the start reaches and the one the target reaches, and what shuts the smaller
            const SEARCH back = search( OPT, GOAL_OPT, START_OPT );
            const bool   startSmaller = opt.reached <= back.reached;
            const SEARCH& room = startSmaller ? opt : back;

            out["verdict"] = "unroutable";
            out["reason"] = std::string( "no way in the free space even with every obstacle shrunk by a cell: the " )
                            + ( startSmaller ? "start" : "target" ) + " is shut in";
            out["start_room_cells"] = opt.reached;
            out["target_room_cells"] = back.reached;
            out["room_mm2"] = room.reached * pcbIUScale.IUTomm( grid.cell ) * pcbIUScale.IUTomm( grid.cell );

            // the shut cells round that room, and the obstacles over them
            std::vector<std::pair<int, size_t>> border;   // layer, cell

            for( size_t k = 0; k < cells * L; ++k )
            {
                if( !room.from[k] )
                    continue;

                const int    l = (int) ( k / cells );
                const size_t i = k % cells;
                const int    x = (int) ( i % grid.nx ), y = (int) ( i / grid.nx );

                for( int d = 0; d < 4; ++d )
                {
                    const int nx = x + DX[d], ny = y + DY[d];

                    if( nx < 0 || ny < 0 || nx >= grid.nx || ny >= grid.ny )
                        continue;

                    const size_t n = (size_t) l * cells + (size_t) ny * grid.nx + nx;

                    if( track[n] & OPT && !room.from[n] )
                        border.emplace_back( l, (size_t) ny * grid.nx + nx );
                }
            }

            std::map<std::string, int> by;
            std::map<std::string, std::string> byNet;
            BOX2I box;

            for( const auto& [l, i] : border )
                box.Merge( grid.Centre( (int) ( i % grid.nx ), (int) ( i / grid.nx ) ) );

            for( const OBSTACLE& o : obstacles )
            {
                if( o.layer == UNDEFINED_LAYER || o.trackReach < 0 )
                    continue;

                BOX2I ob = o.item->GetBoundingBox();
                ob.Inflate( o.trackReach + diag );

                if( !ob.Intersects( box ) )
                    continue;

                const int l = (int) ( std::find( layers.begin(), layers.end(), o.layer ) - layers.begin() );
                std::vector<uint8_t> mine( cells, 0 );
                SHAPE_POLY_SET poly;

                if( o.item->Type() == PCB_ZONE_T && static_cast<ZONE*>( o.item )->GetIsRuleArea() )
                    poly = static_cast<ZONE*>( o.item )->GetBoardOutline();
                else
                    o.item->TransformShapeToPolygon( poly, o.layer, std::max( o.trackReach - diag, 0 ), maxError, ERROR_INSIDE );

                int hits = 0;
                grid.Fill( poly, [&]( size_t i ) { mine[i] = 1; } );

                for( const auto& [bl, i] : border )
                {
                    if( bl == l && mine[i] )
                        hits++;
                }

                if( hits )
                {
                    const std::string key = itemName( o.item ) + " (" + str( board->GetLayerName( o.layer ) ) + ")";
                    by[key] += hits;

                    if( BOARD_CONNECTED_ITEM* bci = dynamic_cast<BOARD_CONNECTED_ITEM*>( o.item ) )
                        byNet[key] = str( UnescapeString( bci->GetNetname() ) );
                }
            }

            std::vector<std::pair<int, std::string>> ranked;

            for( const auto& [k, v] : by )
                ranked.emplace_back( -v, k );

            std::sort( ranked.begin(), ranked.end() );
            nlohmann::json shut = nlohmann::json::array();

            for( size_t j = 0; j < ranked.size() && j < 12; ++j )
                shut.push_back( { { "item", ranked[j].second }, { "net", byNet[ranked[j].second] }, { "border_cells", -ranked[j].first } } );

            out["shut_by"] = shut;
        }
    }

    // the quality limits, judged as the gate judges a laid way: from the island's nearest pad along its
    // copper to the path, the path, and on along the other island's copper to its nearest pad (vias and
    // length), against max_detour times the straight way between those two pads plus detour_slack_mm. A
    // path over them is searched again with the islands' ways as its ends' costs, fewest vias first, then
    // at a via cost; on bare pads, with none within, the optimistic grid inside the ellipse the length
    // bound draws round them proves that no path within the limits exists
    if( !aWindow && out.value( "verdict", std::string() ) == "routable" && out.contains( "path" )
        && ( aArgs.contains( "max_vias" ) || aArgs.contains( "max_detour" ) ) )
    {
        const int    maxVias = aArgs.value( "max_vias", std::numeric_limits<int>::max() );
        const double maxDetour = aArgs.value( "max_detour", 0.0 );
        const double slack = aArgs.value( "detour_slack_mm", 5.0 );
        const double cellMm = pcbIUScale.IUTomm( grid.cell );

        // per state of an island's cells: the way to its nearest pad along its copper (length in mm, vias,
        // which pad); a layer changes only at a via or a hole pad of the island
        struct FIELD
        {
            std::vector<double>   len;
            std::vector<uint8_t>  vias;
            std::vector<int16_t>  pad;
            std::vector<VECTOR2D> pads;   // mm
            bool                  bare = true;   // the island is its pad alone
        };

        auto fieldOf = [&]( const std::set<const BOARD_ITEM*>& aIsland, uint8_t aBit ) -> FIELD
        {
            FIELD                fd;
            std::vector<uint8_t> change( cells, 0 );
            using ENTRY = std::tuple<double, int, size_t>;
            std::priority_queue<ENTRY, std::vector<ENTRY>, std::greater<ENTRY>> open;

            fd.len.assign( cells * L, std::numeric_limits<double>::max() );
            fd.vias.assign( cells * L, 0 );
            fd.pad.assign( cells * L, -1 );

            auto cellOf = [&]( const VECTOR2I& aAt ) -> std::optional<size_t>
            {
                const VECTOR2I d = aAt - grid.origin;

                if( d.x < 0 || d.y < 0 || d.x / grid.cell >= grid.nx || d.y / grid.cell >= grid.ny )
                    return std::nullopt;

                return (size_t) ( d.y / grid.cell ) * grid.nx + d.x / grid.cell;
            };

            for( const BOARD_ITEM* item : aIsland )
            {
                const bool hole = item->Type() == PCB_PAD_T && static_cast<const PAD*>( item )->HasHole();

                if( item->Type() == PCB_VIA_T || hole )
                {
                    if( const auto c = cellOf( item->GetPosition() ) )
                        change[*c] = 1;
                }

                if( item->Type() == PCB_TRACE_T || item->Type() == PCB_ARC_T || item->Type() == PCB_VIA_T )
                    fd.bare = false;

                if( item->Type() != PCB_PAD_T )
                    continue;

                if( item != from && item != to )
                    fd.bare = false;

                const int16_t idx = (int16_t) fd.pads.size();
                fd.pads.emplace_back( pcbIUScale.IUTomm( item->GetPosition().x ), pcbIUScale.IUTomm( item->GetPosition().y ) );

                if( const auto c = cellOf( item->GetPosition() ) )
                {
                    for( int l = 0; l < L; ++l )
                    {
                        const size_t k = (size_t) l * cells + *c;

                        if( ( track[k] & aBit ) && fd.len[k] > 0 )
                        {
                            fd.len[k] = 0;
                            fd.pad[k] = idx;
                            open.emplace( 0.0, 0, k );
                        }
                    }
                }
            }

            while( !open.empty() )
            {
                const auto [d, v, k] = open.top();
                open.pop();

                if( d > fd.len[k] || ( d == fd.len[k] && v > fd.vias[k] ) )
                    continue;

                const int    l = (int) ( k / cells );
                const size_t i = k % cells;
                const int    x = (int) ( i % grid.nx ), y = (int) ( i / grid.nx );

                auto relax = [&]( size_t aN, double aD, int aV )
                {
                    if( aD < fd.len[aN] || ( aD == fd.len[aN] && aV < fd.vias[aN] ) )
                    {
                        fd.len[aN] = aD;
                        fd.vias[aN] = (uint8_t) std::min( aV, 255 );
                        fd.pad[aN] = fd.pad[k];
                        open.emplace( aD, aV, aN );
                    }
                };

                for( int dir = 0; dir < 8; ++dir )
                {
                    const int nx = x + DX[dir], ny = y + DY[dir];

                    if( nx < 0 || ny < 0 || nx >= grid.nx || ny >= grid.ny )
                        continue;

                    const size_t n = (size_t) l * cells + (size_t) ny * grid.nx + nx;

                    if( track[n] & aBit )
                        relax( n, d + ( dir < 4 ? cellMm : cellMm * M_SQRT2 ), v );
                }

                if( change[i] )
                {
                    for( int m = 0; m < L; ++m )
                    {
                        const size_t n = (size_t) m * cells + i;

                        if( m != l && ( track[n] & aBit ) )
                            relax( n, d, v + 1 );
                    }
                }
            }

            // an island cell its copper does not reach on the grid (a track narrower than a cell): the
            // straight way to its nearest pad, no via
            for( size_t k = 0; k < cells * L; ++k )
            {
                if( !( track[k] & aBit ) || fd.len[k] != std::numeric_limits<double>::max() )
                    continue;

                const size_t   i = k % cells;
                const VECTOR2I c = grid.Centre( (int) ( i % grid.nx ), (int) ( i / grid.nx ) );
                const VECTOR2D m( pcbIUScale.IUTomm( c.x ), pcbIUScale.IUTomm( c.y ) );

                for( size_t p = 0; p < fd.pads.size(); ++p )
                {
                    const double dist = ( m - fd.pads[p] ).EuclideanNorm();

                    if( dist < fd.len[k] )
                    {
                        fd.len[k] = dist;
                        fd.pad[k] = (int16_t) p;
                    }
                }
            }

            return fd;
        };

        const FIELD fa = fieldOf( islandA, START_PES );
        const FIELD fb = fieldOf( islandB, GOAL_PES );

        auto stateAt = [&]( const nlohmann::json& aP ) -> std::optional<size_t>
        {
            const VECTOR2I at( pcbIUScale.mmToIU( aP["at"][0].get<double>() ), pcbIUScale.mmToIU( aP["at"][1].get<double>() ) );
            const VECTOR2I d = at - grid.origin;
            const int      l = (int) ( std::find_if( layers.begin(), layers.end(), [&]( PCB_LAYER_ID aL )
                                                     { return str( board->GetLayerName( aL ) ) == aP["layer"].get<std::string>(); } )
                                       - layers.begin() );

            if( l >= L || d.x < 0 || d.y < 0 || d.x / grid.cell >= grid.nx || d.y / grid.cell >= grid.ny )
                return std::nullopt;

            return (size_t) l * cells + (size_t) ( d.y / grid.cell ) * grid.nx + d.x / grid.cell;
        };

        struct WAY
        {
            int    vias = 0;
            double length = 0, straight = 0, most = 0;
        };

        // the whole way of a path: its own vias and length plus both islands' ways to their nearest pads
        auto wayOf = [&]( const nlohmann::json& aPath ) -> WAY
        {
            WAY w;

            for( size_t j = 1; j < aPath.size(); ++j )
            {
                if( aPath[j]["layer"] != aPath[j - 1]["layer"] )
                    w.vias++;

                w.length += std::hypot( aPath[j]["at"][0].get<double>() - aPath[j - 1]["at"][0].get<double>(),
                                        aPath[j]["at"][1].get<double>() - aPath[j - 1]["at"][1].get<double>() );
            }

            VECTOR2D pa = fa.pads.empty() ? VECTOR2D() : fa.pads.front(), pb = fb.pads.empty() ? VECTOR2D() : fb.pads.front();
            const std::optional<size_t> s = aPath.empty() ? std::nullopt : stateAt( aPath.front() );
            const std::optional<size_t> e = aPath.empty() ? std::nullopt : stateAt( aPath.back() );

            if( s && fa.pad[*s] >= 0 )
            {
                w.length += fa.len[*s];
                w.vias += fa.vias[*s];
                pa = fa.pads[fa.pad[*s]];
            }

            if( e && fb.pad[*e] >= 0 )
            {
                w.length += fb.len[*e];
                w.vias += fb.vias[*e];
                pb = fb.pads[fb.pad[*e]];
            }

            if( fb.pads.empty() && !aPath.empty() )
                pb = VECTOR2D( aPath.back()["at"][0].get<double>(), aPath.back()["at"][1].get<double>() );

            w.straight = ( pb - pa ).EuclideanNorm();
            w.most = maxDetour > 0 ? maxDetour * w.straight + slack : std::numeric_limits<double>::max();
            return w;
        };

        auto withinOf = [&]( const WAY& aWay ) { return aWay.vias <= maxVias && aWay.length <= aWay.most + 1e-9; };

        // the least cost from the start island's ways to the goal island's: a step its length, a via aViaMm,
        // each end its island's way to its pad
        auto costed = [&]( uint8_t aMode, uint8_t aStart, uint8_t aGoal, double aViaMm ) -> SEARCH
        {
            SEARCH              s;
            std::vector<double> g( cells * L, std::numeric_limits<double>::max() );
            using ENTRY = std::pair<double, size_t>;
            std::priority_queue<ENTRY, std::vector<ENTRY>, std::greater<ENTRY>> open;
            double best = std::numeric_limits<double>::max();
            s.from.assign( cells * L, 0 );

            for( size_t k = 0; k < cells * L; ++k )
            {
                if( ( track[k] & aStart ) && !( track[k] & aMode ) )
                {
                    g[k] = ( fa.pad[k] >= 0 ? fa.len[k] + aViaMm * fa.vias[k] : 0.0 );
                    s.from[k] = 10;
                    open.emplace( g[k], k );
                }
            }

            while( !open.empty() )
            {
                const auto [d, k] = open.top();
                open.pop();

                if( d > g[k] )
                    continue;

                if( d >= best )
                    break;

                s.reached++;

                if( track[k] & aGoal )
                {
                    const double total = d + ( fb.pad[k] >= 0 ? fb.len[k] + aViaMm * fb.vias[k] : 0.0 );

                    if( total < best )
                    {
                        best = total;
                        s.found = true;
                        s.goalState = k;
                    }
                }

                const int    l = (int) ( k / cells );
                const size_t i = k % cells;
                const int    x = (int) ( i % grid.nx ), y = (int) ( i / grid.nx );

                for( int dir = 0; dir < 8; ++dir )
                {
                    const int nx = x + DX[dir], ny = y + DY[dir];

                    if( nx < 0 || ny < 0 || nx >= grid.nx || ny >= grid.ny )
                        continue;

                    const size_t n = (size_t) l * cells + (size_t) ny * grid.nx + nx;
                    const double nd = d + ( dir < 4 ? cellMm : cellMm * M_SQRT2 );

                    if( !( track[n] & aMode ) && ( bound.empty() || bound[n % cells] ) && nd < g[n] && s.from[n] != 10 )
                    {
                        g[n] = nd;
                        s.from[n] = (uint8_t) ( dir + 1 );
                        open.emplace( nd, n );
                    }
                }

                if( vias && !( via[i] & aMode ) )
                {
                    for( int m = 0; m < L; ++m )
                    {
                        const size_t n = (size_t) m * cells + i;

                        if( m != l && !( track[n] & aMode ) && d + aViaMm < g[n] && s.from[n] != 10 )
                        {
                            g[n] = d + aViaMm;
                            s.from[n] = (uint8_t) ( 11 + l );
                            open.emplace( g[n], n );
                        }
                    }
                }
            }

            return s;
        };

        WAY            way = wayOf( out["path"] );
        bool           within = withinOf( way );
        std::string    how = "first";
        nlohmann::json limits;

        if( !within )
        {
            const bool bare = fa.bare && fb.bare && to;

            // on bare pads every way within the length bound lies in the ellipse round them
            if( maxDetour > 0 && bare )
            {
                const double reach = way.most + 2 * pcbIUScale.IUTomm( diag );
                const VECTOR2D a = fa.pads.front(), b = fb.pads.front();
                bound.assign( cells, 0 );

                for( int y = 0; y < grid.ny; ++y )
                {
                    for( int x = 0; x < grid.nx; ++x )
                    {
                        const VECTOR2I c = grid.Centre( x, y );
                        const VECTOR2D m( pcbIUScale.IUTomm( c.x ), pcbIUScale.IUTomm( c.y ) );

                        if( ( m - a ).EuclideanNorm() + ( m - b ).EuclideanNorm() <= reach )
                            bound[(size_t) y * grid.nx + x] = 1;
                    }
                }
            }

            const std::pair<const char*, double> tries[] = { { "fewest_vias", 1e4 }, { "via_cost_10mm", 10 },
                                                             { "via_cost_3mm", 3 }, { "via_cost_1mm", 1 },
                                                             { "shortest", 0.01 } };

            for( const auto& [name, viaMm] : tries )
            {
                const SEARCH again = costed( PES, START_PES, GOAL_PES, viaMm );

                if( !again.found )
                    break;

                const nlohmann::json path = pathJson( trace( again, again.goalState ) );
                const WAY            w = wayOf( path );

                if( withinOf( w ) )
                {
                    out["path"] = path;
                    way = w;
                    within = true;
                    how = name;
                    break;
                }
            }

            if( !within )
            {
                limits["proven"] = false;

                if( bare )
                {
                    const SEARCH fewest = search( OPT, START_OPT, GOAL_OPT, true );
                    int          least = -1;

                    if( fewest.found )
                    {
                        const std::vector<std::pair<VECTOR2I, int>> pts = trace( fewest, fewest.goalState );
                        least = 0;

                        for( size_t j = 1; j < pts.size(); ++j )
                            least += pts[j].second != pts[j - 1].second && pts[j].first == pts[j - 1].first;
                    }

                    limits["proven"] = !fewest.found || least > maxVias;
                    limits["fewest_vias_in_bound"] = fewest.found ? nlohmann::json( least ) : nlohmann::json();
                    limits["why"] = !fewest.found ? "no way inside the length bound even on the optimistic grid"
                                    : least > maxVias ? "every way inside the length bound takes more vias than max_vias"
                                                      : "a way inside the bound with few enough vias exists on the optimistic grid; "
                                                        "none found on the pessimistic one within both limits";
                }
                else
                {
                    limits["why"] = "no path found within both limits counting the islands' copper; not proven (the "
                                    "islands are more than their pads)";
                }
            }

            bound.clear();
        }

        limits["max_vias"] = maxVias == std::numeric_limits<int>::max() ? nlohmann::json() : nlohmann::json( maxVias );
        limits["most_mm"] = maxDetour > 0 ? nlohmann::json( way.most ) : nlohmann::json();
        limits["straight_mm"] = way.straight;
        limits["within"] = within;
        limits["vias"] = way.vias;
        limits["length_mm"] = way.length;

        if( within )
            limits["path"] = how;

        out["limits"] = limits;
    }

    out["ms"] = std::chrono::duration<double, std::milli>( std::chrono::steady_clock::now() - started ).count();
    return KOPENAPI_RESULT::Ok( out );
}


static KOPENAPI_RESULT h_pcb_route_oracle( KOPENAPI_CONTEXT& aCtx, const nlohmann::json& aArgs )
{
    std::shared_ptr<PCB_CONTEXT> context = KopenapiPcbContext( aCtx );

    if( !context )
        return KopenapiNoBoard();

    // changed rules are read here, on the owner: what follows only reads the board
    if( std::string rulesError; !KopenapiDesignRulesFromDisk( context->GetBoard(), &rulesError ) )
        return KOPENAPI_RESULT::Error( 422, rulesError );

    KOPENAPI_RESULT result;
    KopenapiCompute( [&]() { result = oracleRun( aCtx, aArgs, nullptr ); } );
    return result;
}


KOPENAPI_REGISTER( "pcb_route_oracle",
                   "Whether a connection can be routed at all on the board as it is, decided apart from the router: "
                   "two grids over the whole board bound the free space under KiCad's rules (clearance, hole "
                   "clearance, hole to hole, edge clearance, rule areas) for a track of width_mm (default the rules' "
                   "narrowest for the net) and a through via (default the net's). verdict: routable (a path in the "
                   "pessimistic grid, every point of its cells clear: path [{at, layer}], corners at cell centres, a "
                   "layer change is a via), unroutable (no path even in the optimistic grid, every obstacle shrunk "
                   "by a cell: no route exists at that width and via; start / target room in cells, the room's "
                   "area, shut_by: the obstacles round the smaller room), unknown (the grids disagree: a finer "
                   "cell_mm decides; with refine (default) the gap is searched again over a window round it on a "
                   "grid 4x finer each try, down to 0.001 mm or the cell budget, the window 8, 24 then 56 cells round "
                   "the gap; a window with no way through has its "
                   "uncertain cells shut on the optimistic grid and the next optimistic way's gap is tried, 6 at most: "
                   "refined {window_mm, tries [{cell_mm, verdict}], gaps_tried} of the last, and a path found there is the routable verdict's path; pinches: where the optimistic path, between the pessimistic grid's room of the start and the "
                   "goal's, crosses cells the pessimistic grid shuts, "
                   "per stretch its narrowest gap: at, the nearest items with room_mm (their distance less the "
                   "reach the rules ask, negative: too near there) and gap {items on opposite sides, room_mm the "
                   "sum of theirs}), connected. Other copper of the net is no obstacle; with zones_yield (default) a zone fill shuts no "
                   "via, as a refill clears round it; "
                   "rules_width_mm: the rules' min and opt width for the net; with max_vias or max_detour a routable "
                   "verdict has limits {within, vias, length_mm, straight_mm, most_mm, path: which search found the "
                   "path within them; else proven, fewest_vias_in_bound, why}, the way judged as the quality gate "
                   "judges a laid one: from the start island's nearest pad along its copper to the path, the path, "
                   "and on along the target island's copper to its nearest pad, straight_mm between those two pads. "
                   "A path over them is searched again with the islands' ways as its ends' costs, fewest vias first, "
                   "then at a via cost of 10, 3, 1 mm and shortest; between bare pads inside the ellipse the length "
                   "bound draws round them, and proven: none there on the optimistic grid, or every one there takes "
                   "more vias (islands with copper are never proven)",
                   R"json({"type":"object","properties":{
                        "from":{"type":"string","description":"pad REF.NUMBER"},
                        "max_vias":{"type":"integer","minimum":0},
                        "max_detour":{"type":"number","exclusiveMinimum":0,"description":"length at most this times the straight way between the pads plus detour_slack_mm"},
                        "detour_slack_mm":{"type":"number","minimum":0,"default":5},
                        "to":{"type":"string","description":"pad REF.NUMBER of the same net; without it any copper of the net off from's island"},
                        "start_items":{"type":"array","items":{"type":"string"},"description":"uuids of copper of the net that counts as from's island too (joined to it by a pour whose fill is out)"},
                        "goal_items":{"type":"array","items":{"type":"string"},"description":"uuids of copper of the net: without to, the path ends on it (and what is joined to it), not on any copper of the net"},
                        "net":{"type":"string","description":"without from / to: the net's first pad whose island is not the whole net, to the rest"},
                        "width_mm":{"type":"number","exclusiveMinimum":0},
                        "via_mm":{"type":"number","exclusiveMinimum":0},
                        "drill_mm":{"type":"number","exclusiveMinimum":0},
                        "vias":{"type":"boolean","default":true},
                        "layers":{"type":"array","items":{"type":"string"},"description":"copper layers the path may use (default all)"},
                        "fewest_vias":{"type":"boolean","default":false,"description":"the path with the fewest vias (else the fewest cells, a via one)"},
                        "via_cost_mm":{"type":"number","minimum":0,"description":"the path of the least length plus this per via (a diagonal step its length); before fewest_vias"},
                        "no_via_mm":{"type":"array","items":{"type":"array","items":{"type":"number"},"minItems":4,"maxItems":4},"description":"boxes [x0, y0, x1, y1] no via may overlap"},
                        "kept_ways":{"type":"array","items":{"type":"object","properties":{"layer":{"type":"string"},"a":{"type":"array","items":{"type":"number"}},"b":{"type":"array","items":{"type":"number"}},"width_mm":{"type":"number"},"clearance_mm":{"type":"number"}}},"description":"ways out kept open for other pads: segments a to b of that width on that layer, which no copper of this net may come within clearance_mm of"},
                        "cell_mm":{"type":"number","default":0.025,"minimum":0.005},
                        "max_cells_m":{"type":"number","default":20,"description":"millions of cells per layer at most: the cell grows to fit"},
                        "zones_yield":{"type":"boolean","default":true,"description":"zone fills shut no via (a refill clears round it); tracks keep out of them"},
                        "refine":{"type":"boolean","default":true,"description":"an undecided gap searched again over a window round it, 4x finer each try"}},
                        "required":[]})json"_json,
                   false, h_pcb_route_oracle, 300 );


/*
 * pcb_route_oracle_joint: whether every connection still open on the board fits at once. Each net's open
 * islands are joined on the pessimistic grid (its own copper open to it), the nets negotiating for room:
 * a cell another net's new track or via keeps out costs more each round it stays shared, and its history
 * grows (PathFinder). When no cell is shared, the paths are a joint route: laid together they keep the
 * rules' clearances, each track and via kept out of the others by its own and the widest one's room.
 */
/// @brief An order of copper items that does not depend on where they lie in memory or on uuids made at
/// load (a file may hold none for pads): kind, then a pad's footprint reference and number, then place
/// and layers, the uuid last
static bool stableItemOrder( const BOARD_CONNECTED_ITEM* a, const BOARD_CONNECTED_ITEM* b )
{
    auto before = []( const VECTOR2I& p, const VECTOR2I& q )
    {
        return p.x != q.x ? p.x < q.x : p.y < q.y;
    };

    if( a->Type() != b->Type() )
        return a->Type() < b->Type();

    if( a->Type() == PCB_PAD_T )
    {
        const PAD*       pa = static_cast<const PAD*>( a );
        const PAD*       pb = static_cast<const PAD*>( b );
        const FOOTPRINT* fa = pa->GetParentFootprint();
        const FOOTPRINT* fb = pb->GetParentFootprint();
        const int        byRef = ( fa ? fa->GetReference() : wxString() ).Cmp( fb ? fb->GetReference() : wxString() );

        if( byRef != 0 )
            return byRef < 0;

        if( const int byNumber = pa->GetNumber().Cmp( pb->GetNumber() ); byNumber != 0 )
            return byNumber < 0;
    }

    if( const PCB_TRACK* ta = dynamic_cast<const PCB_TRACK*>( a ) )
    {
        const PCB_TRACK* tb = static_cast<const PCB_TRACK*>( b );

        if( ta->GetStart() != tb->GetStart() )
            return before( ta->GetStart(), tb->GetStart() );

        if( ta->GetEnd() != tb->GetEnd() )
            return before( ta->GetEnd(), tb->GetEnd() );
    }
    else if( a->GetPosition() != b->GetPosition() )
    {
        return before( a->GetPosition(), b->GetPosition() );
    }

    if( a->GetLayerSet() != b->GetLayerSet() )
        return a->GetLayerSet().FmtHex() < b->GetLayerSet().FmtHex();

    return a->m_Uuid < b->m_Uuid;
}


/// @brief The cell histories a joint solve ended with, kept under its caller's key for the next solve of
/// the same grid (warm): it starts where the last one left the negotiation, not from nothing
struct JOINT_WARM
{
    std::string        key;
    VECTOR2I           origin;
    int                cell = 0, nx = 0, ny = 0;
    int                layers = 0;
    std::vector<float> history, historyVia;
    float              present = 0.f;
};

static JOINT_WARM s_jointWarm;
static std::mutex s_jointWarmMutex;

static KOPENAPI_RESULT h_pcb_route_oracle_joint( KOPENAPI_CONTEXT& aCtx, const nlohmann::json& aArgs )
{
    std::shared_ptr<PCB_CONTEXT> context = KopenapiPcbContext( aCtx );

    if( !context )
        return KopenapiNoBoard();

    BOARD* board = context->GetBoard();

    if( std::string rulesError; !KopenapiDesignRulesFromDisk( board, &rulesError ) )
        return KOPENAPI_RESULT::Error( 422, rulesError );

    const auto                         started = std::chrono::steady_clock::now();
    std::shared_ptr<CONNECTIVITY_DATA> conn = board->GetConnectivity();
    const BOARD_DESIGN_SETTINGS&       ds = board->GetDesignSettings();
    const std::vector<PCB_LAYER_ID>    layers = LSET::AllCuMask( board->GetCopperLayerCount() ).Seq();
    const int                          L = (int) layers.size();
    const bool                         vias = aArgs.value( "vias", true ) && L > 1;

    std::set<int> only;

    if( aArgs.contains( "nets" ) )
    {
        for( const nlohmann::json& n : aArgs["nets"] )
        {
            const NETINFO_ITEM* info = KopenapiFindNet( board, n.get<std::string>() );

            if( !info || info->GetNetCode() <= 0 )
                return KOPENAPI_RESULT::Error( 404, "no net " + n.get<std::string>() );

            only.insert( info->GetNetCode() );
        }
    }

    SHAPE_POLY_SET outline;

    if( !board->GetBoardPolygonOutlines( outline, true ) || outline.OutlineCount() == 0 )
        return KOPENAPI_RESULT::Error( 422, "the board has no outline" );

    // nets whose tracks and vias are no obstacle (their pads are): a guide path through copper that may move
    std::set<int> yieldTracks;

    for( const nlohmann::json& n : aArgs.value( "yield_tracks", nlohmann::json::array() ) )
    {
        const NETINFO_ITEM* ni = n.is_string() ? KopenapiFindNet( board, n.get<std::string>() ) : nullptr;

        if( !ni )
            return KOPENAPI_RESULT::Error( 404, "yield_tracks: no net " + n.dump() );

        yieldTracks.insert( ni->GetNetCode() );
    }

    // region: the grid covers the boxes only; the copper outside is fixed, a net joins its islands that
    // reach a box, inside the boxes
    std::vector<BOX2I> region;

    for( const nlohmann::json& b : aArgs.value( "region", nlohmann::json::array() ) )
    {
        if( !b.is_array() || b.size() != 4 )
            return KOPENAPI_RESULT::Error( 400, "region: boxes as [x0, y0, x1, y1] in mm" );

        const VECTOR2I a( pcbIUScale.mmToIU( b[0].get<double>() ), pcbIUScale.mmToIU( b[1].get<double>() ) );
        const VECTOR2I c( pcbIUScale.mmToIU( b[2].get<double>() ), pcbIUScale.mmToIU( b[3].get<double>() ) );
        BOX2I          box( a, c - a );
        box.Normalize();
        box = box.Intersect( outline.BBox() );

        if( box.GetWidth() <= 0 || box.GetHeight() <= 0 )
            return KOPENAPI_RESULT::Error( 422, "region: a box " + b.dump() + " lies off the board" );

        region.push_back( box );
    }

    ORACLE_GRID grid;
    BOX2I       edges = outline.BBox();

    if( !region.empty() )
    {
        edges = region[0];

        for( const BOX2I& box : region )
            edges.Merge( box );
    }

    grid.cell = pcbIUScale.mmToIU( std::max( 0.005, aArgs.value( "cell_mm", 0.05 ) ) );
    const double cellBudget = aArgs.value( "max_cells_m", 6.0 ) * 1e6;

    while( (double) edges.GetWidth() / grid.cell * edges.GetHeight() / grid.cell > cellBudget )
        grid.cell = grid.cell * 5 / 4 + 1;

    if( !region.empty() )
    {
        // the region's cells are the whole board's cells: the same rasterising, the same answer where the
        // ways stay inside
        const VECTOR2I o = outline.BBox().GetOrigin();
        const VECTOR2I a( o.x + ( edges.GetLeft() - o.x ) / grid.cell * grid.cell, o.y + ( edges.GetTop() - o.y ) / grid.cell * grid.cell );
        edges.SetSize( edges.GetRight() - a.x, edges.GetBottom() - a.y );
        edges.SetOrigin( a );
    }

    const std::string gridAlign = aArgs.value( "grid_align", std::string( "board" ) );

    if( gridAlign != "board" && gridAlign != "pads" )
        return KOPENAPI_RESULT::Error( 400, "grid_align: board or pads" );

    if( gridAlign == "pads" )
    {
        // the cells shifted so that the pins with no room to spare have their centre on a cell centre: two
        // neighbours of other nets whose pitch leaves less than a cell over two tracks side by side (at the
        // width the nets are solved at). Their tracks then run on the pins' axes, with no jog to a cell centre
        // that takes from the neighbour's clearance; pins with room do not count
        const BOARD_DESIGN_SETTINGS& bds = board->GetDesignSettings();
        const std::shared_ptr<NETCLASS> nc = bds.m_NetSettings->GetDefaultNetclass();
        const int minWidth = bds.m_TrackMinWidth;
        const int width = aArgs.value( "width", std::string( "min" ) ) == "opt" ? std::max( minWidth, nc->GetTrackWidth() ) : minWidth;
        const int pair = width + std::max( bds.m_MinClearance, nc->GetClearance() );

        std::map<int, int> byX, byY;
        auto residue = [&]( int aAt, int aFrom ) { return ( ( aAt - aFrom - grid.cell / 2 ) % grid.cell + grid.cell ) % grid.cell; };
        std::vector<PAD*> pads;

        for( FOOTPRINT* fp : board->Footprints() )
        {
            for( PAD* pad : fp->Pads() )
            {
                if( edges.Contains( pad->GetPosition() ) )
                    pads.push_back( pad );
            }
        }

        std::sort( pads.begin(), pads.end(), []( PAD* a, PAD* b ) { return a->GetPosition().x < b->GetPosition().x; } );

        for( size_t i = 0; i < pads.size(); ++i )
        {
            const VECTOR2I a = pads[i]->GetPosition();

            for( size_t k = i + 1; k < pads.size() && pads[k]->GetPosition().x - a.x < pair + grid.cell; ++k )
            {
                const VECTOR2I b = pads[k]->GetPosition();

                if( pads[k]->GetNetCode() == pads[i]->GetNetCode() || !( pads[i]->GetLayerSet() & pads[k]->GetLayerSet() ).any() )
                    continue;

                const int dx = std::abs( b.x - a.x ), dy = std::abs( b.y - a.y );

                if( dy <= grid.cell / 2 && dx > 0 && dx < pair + grid.cell )
                {
                    byX[residue( a.x, edges.GetX() )]++;
                    byX[residue( b.x, edges.GetX() )]++;
                }
                else if( dx <= grid.cell / 2 && dy > 0 && dy < pair + grid.cell )
                {
                    byY[residue( a.y, edges.GetY() )]++;
                    byY[residue( b.y, edges.GetY() )]++;
                }
            }
        }

        // no such pins: a gap between two pads facing each other that a whole number of tracks fills with less than
        // half a cell to spare has the tracks' centre lines, counted from its edges, on cell centres; the fewer tracks, the
        // more it counts
        const int  clr = pair - width;
        const bool gapsX = byX.empty(), gapsY = byY.empty();

        auto fit = [&]( int aLow, int aHigh, int aFrom, std::map<int, int>& aCount )
        {
            const int n = ( aHigh - aLow - clr ) / pair;
            const int spare = aHigh - aLow - clr - n * pair;

            if( n >= 1 && n <= 8 && spare >= 0 && spare < grid.cell / 2 )
                aCount[residue( aLow + clr + width / 2 + spare / 2, aFrom )] += 9 - n;
        };

        for( size_t i = 0; i < pads.size(); ++i )
        {
            const BOX2I a = pads[i]->GetBoundingBox();

            for( size_t k = i + 1; k < pads.size(); ++k )
            {
                const BOX2I b = pads[k]->GetBoundingBox();

                if( !( pads[i]->GetLayerSet() & pads[k]->GetLayerSet() & LSET::AllCuMask() ).any() )
                    continue;

                if( gapsX && std::min( a.GetBottom(), b.GetBottom() ) - std::max( a.GetTop(), b.GetTop() ) > grid.cell )
                    fit( std::min( a.GetRight(), b.GetRight() ), std::max( a.GetLeft(), b.GetLeft() ), edges.GetX(), byX );

                if( gapsY && std::min( a.GetRight(), b.GetRight() ) - std::max( a.GetLeft(), b.GetLeft() ) > grid.cell )
                    fit( std::min( a.GetBottom(), b.GetBottom() ), std::max( a.GetTop(), b.GetTop() ), edges.GetY(), byY );
            }
        }

        auto most = []( const std::map<int, int>& aCount )
        {
            int best = 0, count = 0;

            for( const auto& [r, c] : aCount )
            {
                if( c > count )
                {
                    best = r;
                    count = c;
                }
            }

            return best;
        };

        const VECTOR2I shift( most( byX ), most( byY ) );
        edges.SetOrigin( edges.GetOrigin() + shift - VECTOR2I( shift.x ? grid.cell : 0, shift.y ? grid.cell : 0 ) );
        edges.SetSize( edges.GetWidth() + ( shift.x ? grid.cell : 0 ), edges.GetHeight() + ( shift.y ? grid.cell : 0 ) );
    }

    grid.origin = edges.GetOrigin();
    grid.nx = edges.GetWidth() / grid.cell + 1;
    grid.ny = edges.GetHeight() / grid.cell + 1;

    const size_t cells = grid.Cells();
    const int    maxError = std::max( 1, grid.cell / 8 );
    const int    diag = (int) std::ceil( grid.cell * M_SQRT1_2 ) + maxError + 1;

    // the nets with more than one island, each with the track and via the rules give it
    struct JOB
    {
        int                                             net = 0;
        int                                             cls = 0;
        ORACLE_PROBE                                    probe;
        int                                             clearance = 0;
        std::vector<std::vector<BOARD_CONNECTED_ITEM*>> islands;
        BOX2I                                           box;
        bool                                            wide = false;    // searched over the whole board
        bool                                            cut = false;     // its last search reached its window's edge inside the board
        std::vector<std::vector<size_t>>                paths;           // per joined island: layer * cells + cell
        std::vector<size_t>                             trackStates;
        std::vector<size_t>                             viaCells;
        int                                             joined = 0;
        int                                             outside = 0;     // islands that reach no box of the region
        std::vector<std::string>                        noCells;         // islands with no cell a track centre of the net may take
        std::map<size_t, std::pair<VECTOR2I, VECTOR2I>> exitEnds;       // island ends at an exact exit: state -> (pad, stub end)
        size_t                                          conflicts = 0;
        std::vector<int>                                islandVias;      // vias of an island with one pad (a cut piece): on its way
        std::vector<std::vector<VECTOR2I>>              islandPads;      // pad centres per island (the length bound's foci)
        float                                           viaPenalty = 1;  // grows each round a path is over max_vias
        int                                             over = 0;        // paths over the limits (max_vias, max_detour)
        bool                                            overVias = false;
        bool                                            overLength = false;
        nlohmann::json                                  overWorst;       // the path most over: vias, length_mm, most_mm
        int                                             wayViasMost = 0; // the most vias a path's way to its pads has

        /// a pad of the net and where its island's copper lies, with the fewest vias from the pad on the
        /// board's copper (off the window too): the gate's pairs are judged from these
        struct PAD_REACH
        {
            VECTOR2I                                at;
            int                                     island = 0;
            std::vector<std::pair<VECTOR2I, int>>   anchors;
        };

        std::vector<PAD_REACH>                          padReach;

        /// a point of an island's copper (a track's end, a via, a pad) and its nearest pad along the board's copper,
        /// off the window too: the length there, the vias on that way, the pad's place in islandPads read in a row
        struct COPPER_POINT
        {
            VECTOR2I at;
            int      island = 0;
            double   length = 0;
            int      vias = 0;
            int      pad = -1;
        };

        std::vector<COPPER_POINT>                       copper;
        bool                                            measured = false;
        bool                                            overAlways = false; // over the limits each time it was routed, alone first
        uint32_t                                        routedAt = 0;    // the step of its last route (0: none)
        std::vector<uint64_t>                           looked;          // a bit per cell its last route's searches went on from
    };

    std::vector<JOB>                                          jobs;
    // the track width each net is solved at: the rules' minimum, or their preferred width (opt) as pcb_track_add lays it
    const std::string widthMode = aArgs.value( "width", std::string( "min" ) );

    if( widthMode != "min" && widthMode != "opt" )
        return KOPENAPI_RESULT::Error( 400, "width: min or opt" );

    const bool optWidth = widthMode == "opt";
    // every net's width is its minimum one (opt asked, the rules' preferred widths no wider)
    bool widthsAsMin = true;
    std::map<std::tuple<std::string, int, int, int>, int>     classOf;
    std::vector<ORACLE_PROBE>                                 classes;

    for( NETINFO_ITEM* info : board->GetNetInfo() )
    {
        const int code = info->GetNetCode();

        if( code <= 0 || ( !only.empty() && !only.count( code ) ) )
            continue;

        std::vector<BOARD_CONNECTED_ITEM*> items =
                conn->GetNetItems( code, { PCB_PAD_T, PCB_TRACE_T, PCB_ARC_T, PCB_VIA_T, PCB_ZONE_T } );

        if( items.size() < 2 )
            continue;

        // the connectivity's order follows memory addresses: in a fixed order the islands and the order
        // they are joined in are the same on every load of the board
        std::sort( items.begin(), items.end(), stableItemOrder );

        JOB                                     job;
        std::map<const BOARD_CONNECTED_ITEM*, int> islandOf;

        for( BOARD_CONNECTED_ITEM* item : items )
        {
            if( islandOf.count( item ) )
                continue;

            const int k = (int) job.islands.size();
            job.islands.emplace_back();
            islandOf[item] = k;
            job.islands[k].push_back( item );

            for( BOARD_CONNECTED_ITEM* other : conn->GetConnectedItems( item ) )
            {
                if( other->GetNetCode() == code && !islandOf.count( other ) )
                {
                    islandOf[other] = k;
                    job.islands[k].push_back( other );
                }
            }
        }

        if( !region.empty() )
        {
            auto reaches = [&]( const std::vector<BOARD_CONNECTED_ITEM*>& aIsland )
            {
                return std::any_of( aIsland.begin(), aIsland.end(), [&]( BOARD_CONNECTED_ITEM* aItem )
                                    { return std::any_of( region.begin(), region.end(), [&]( const BOX2I& aBox )
                                                          { return aBox.Intersects( aItem->GetBoundingBox() ); } ); } );
            };

            const size_t had = job.islands.size();
            job.islands.erase( std::remove_if( job.islands.begin(), job.islands.end(),
                                               [&]( const auto& aIsland ) { return !reaches( aIsland ); } ),
                               job.islands.end() );
            job.outside = (int) ( had - job.islands.size() );
            items.clear();

            for( const std::vector<BOARD_CONNECTED_ITEM*>& island : job.islands )
                items.insert( items.end(), island.begin(), island.end() );
        }

        if( job.islands.size() < 2 )
            continue;

        for( std::vector<BOARD_CONNECTED_ITEM*>& island : job.islands )
        {
            std::sort( island.begin(), island.end(), stableItemOrder );

            std::vector<VECTOR2I> pads;
            int                   islandVias = 0;

            for( BOARD_CONNECTED_ITEM* item : island )
            {
                if( item->Type() == PCB_PAD_T )
                    pads.push_back( item->GetPosition() );
                else if( item->Type() == PCB_VIA_T )
                    islandVias++;
            }

            job.islandVias.push_back( pads.size() == 1 ? islandVias : 0 );
            job.islandPads.push_back( std::move( pads ) );
        }

        job.net = code;
        job.probe.net = code;
        job.probe.width = ds.m_TrackMinWidth;
        job.probe.vias = vias;
        bool viaSet = false;
        int  minWidth = ds.m_TrackMinWidth;

        for( BOARD_CONNECTED_ITEM* item : items )
        {
            job.box.Merge( item->GetBoundingBox() );

            if( item->Type() != PCB_PAD_T )
                continue;

            PAD* pad = static_cast<PAD*>( item );
            const KOPENAPI_RULE_TRACK rt = KopenapiRuleTrack( board, code, pad->GetPosition(), pad->GetPrincipalLayer() );
            job.probe.width = std::max( job.probe.width, optWidth ? std::max( rt.min, rt.opt ) : rt.min );
            minWidth = std::max( minWidth, rt.min );

            if( !viaSet )
            {
                const KOPENAPI_RULE_VIA rv = KopenapiRuleVia( board, code, pad->GetPosition(), pad->GetPrincipalLayer() );
                job.probe.viaDia = rv.dia;
                job.probe.viaDrill = rv.drill;
                viaSet = true;
            }
        }

        if( !viaSet )
        {
            const KOPENAPI_RULE_VIA rv = KopenapiRuleVia( board, code, job.box.Centre(), layers[0] );
            job.probe.viaDia = rv.dia;
            job.probe.viaDrill = rv.drill;
        }

        widthsAsMin &= job.probe.width == minWidth;

        const NETCLASS* nc = info->GetNetClass();
        job.clearance = std::max( ds.m_MinClearance, nc ? nc->GetClearance() : 0 );

        const auto key = std::make_tuple( nc ? str( nc->GetName() ) : std::string(), job.probe.width, job.probe.viaDia,
                                          job.probe.viaDrill );

        if( !classOf.count( key ) )
        {
            classOf[key] = (int) classes.size();
            classes.push_back( job.probe );
        }

        job.cls = classOf[key];
        jobs.push_back( std::move( job ) );
    }

    nlohmann::json out = { { "cell_mm", pcbIUScale.IUTomm( grid.cell ) }, { "nets", jobs.size() }, { "classes", classes.size() } };

    if( jobs.empty() )
    {
        out["converged"] = true;
        out["reason"] = "every net is one island";
        return KOPENAPI_RESULT::Ok( out );
    }

    // per class, the pessimistic grid: who may put a track centre (per layer) or a via centre in a cell.
    // 0 every net, a net code that net only (its own copper), 0xFFFF none
    std::vector<std::vector<uint16_t>> ownTrack( classes.size() ), ownVia( classes.size() );

    KopenapiCompute(
            [&]()
            {
                for( size_t c = 0; c < classes.size(); ++c )
                {
                    ownTrack[c].assign( cells * L, 0 );
                    ownVia[c].assign( vias ? cells : 0, 0 );

                    rasteriseObstacles( board, layers, grid, outline, diag, maxError, classes[c], 0, { PES }, aArgs.value( "zones_yield", true ),
                            [&]( int aOwner, int aLayer, size_t aCell, uint8_t )
                            {
                                uint16_t& o = aLayer < 0 ? ownVia[c][aCell] : ownTrack[c][(size_t) aLayer * cells + aCell];
                                const uint16_t v = aOwner > 0 && aOwner < 0xFFFF ? (uint16_t) aOwner : 0xFFFF;
                                o = o == 0 ? v : ( o == v ? o : 0xFFFF );
                            },
                            &yieldTracks );
                }
            } );

    if( region.size() > 1 )
    {
        std::vector<uint8_t> in( cells, 0 );

        for( size_t i = 0; i < cells; ++i )
        {
            const VECTOR2I at = grid.Centre( (int) ( i % grid.nx ), (int) ( i / grid.nx ) );
            in[i] = std::any_of( region.begin(), region.end(), [&]( const BOX2I& aBox ) { return aBox.Contains( at ); } );
        }

        for( size_t c = 0; c < classes.size(); ++c )
        {
            for( size_t i = 0; i < cells; ++i )
            {
                if( in[i] )
                    continue;

                for( int l = 0; l < L; ++l )
                    ownTrack[c][(size_t) l * cells + i] = 0xFFFF;

                if( vias )
                    ownVia[c][i] = 0xFFFF;
            }
        }
    }

    // layers the paths may use: the rest shut to a track, a via still passes them
    if( aArgs.contains( "layers" ) )
    {
        if( !aArgs["layers"].is_array() )
            return KOPENAPI_RESULT::Error( 400, "layers: copper layer names" );

        int open = 0;

        for( int l = 0; l < L; ++l )
        {
            bool asked = false;

            for( const nlohmann::json& name : aArgs["layers"] )
                asked |= name.is_string() && board->GetLayerID( wxString::FromUTF8( name.get<std::string>() ) ) == layers[l];

            open += asked;

            if( asked )
                continue;

            for( size_t c = 0; c < classes.size(); ++c )
                std::fill( ownTrack[c].begin() + (size_t) l * cells, ownTrack[c].begin() + (size_t) ( l + 1 ) * cells, (uint16_t) 0xFFFF );
        }

        if( !open )
            return KOPENAPI_RESULT::Error( 400, "layers: copper layers of the board" );
    }

    int                        keptGiven = 0;
    std::map<std::string, int> keptHeld;

    // ways out kept open for pads whose connections wait: a segment's free cells within reach go to the pad's net
    // alone (as its own copper would), so no other net's track shuts the way while that net may use it; a
    // track by its own pad still may (the pad's way out), a via of another net never
    for( const nlohmann::json& w : aArgs.value( "kept_ways", nlohmann::json::array() ) )
    {
        NETINFO_ITEM* owner = w.is_object() ? board->FindNet( wxString::FromUTF8( w.value( "net", std::string() ) ) ) : nullptr;

        if( !owner || owner->GetNetCode() <= 0 || !w.contains( "a" ) || !w.contains( "b" ) )
            continue;

        const int l = (int) ( std::find_if( layers.begin(), layers.end(),
                                            [&]( PCB_LAYER_ID aId ) { return str( board->GetLayerName( aId ) ) == w.value( "layer", std::string() ); } )
                              - layers.begin() );

        if( l >= L )
            continue;

        const SEG      seg( VECTOR2I( pcbIUScale.mmToIU( w["a"][0].get<double>() ), pcbIUScale.mmToIU( w["a"][1].get<double>() ) ),
                            VECTOR2I( pcbIUScale.mmToIU( w["b"][0].get<double>() ), pcbIUScale.mmToIU( w["b"][1].get<double>() ) ) );
        const int      half = pcbIUScale.mmToIU( w.value( "width_mm", 0.0 ) ) / 2;
        const int      clr = pcbIUScale.mmToIU( w.value( "clearance_mm", 0.0 ) );
        const uint16_t me = (uint16_t) owner->GetNetCode();

        for( size_t c = 0; c < classes.size(); ++c )
        {
            const int trackReach = half + clr + classes[c].width / 2 + diag;
            const int viaReach = half + clr + classes[c].viaDia / 2 + diag;
            BOX2I     box( seg.A, seg.B - seg.A );
            box.Normalize();
            box.Inflate( std::max( trackReach, viaReach ) );

            for( size_t i = 0; i < cells; ++i )
            {
                const VECTOR2I at = grid.Centre( (int) ( i % grid.nx ), (int) ( i / grid.nx ) );

                if( !box.Contains( at ) )
                    continue;

                const int d = seg.Distance( at );

                if( d < trackReach )
                {
                    uint16_t& o = ownTrack[c][(size_t) l * cells + i];

                    if( o == 0 )
                        o = me, keptGiven++;
                    else if( o != me )
                        keptHeld[o == 0xFFFF ? std::string( "(shut)" ) : str( UnescapeString( board->FindNet( o ) ? board->FindNet( o )->GetNetname() : wxString( "?" ) ) )]++;
                }

                // a via there shuts the way even by its own net's pad: none but the way's net's
                if( vias && d < viaReach && ownVia[c][i] != me )
                    ownVia[c][i] = ownVia[c][i] == 0 ? me : (uint16_t) 0xFFFF;
            }
        }
    }

    // exact pad exits: a fine-pitch pin may have no cell a track centre of its net may take on the
    // pessimistic grid while a track of the net's width enters it on its axis at exactly the clearance
    // (as the router does): a stub along each of the pad's axes, checked on the true shapes, to the first
    // cell the grid lets the net take is an end of its island there
    struct EXIT
    {
        size_t   state;
        int      island;
        VECTOR2I pad, on;
    };

    std::vector<std::vector<EXIT>> exitsOf( jobs.size() );

    KopenapiCompute( [&]()
    {
        const bool zonesYield = aArgs.value( "zones_yield", true );

        for( size_t j = 0; j < jobs.size(); ++j )
        {
            JOB&                         job = jobs[j];
            const std::vector<uint16_t>& own = ownTrack[job.cls];
            const uint16_t               me = (uint16_t) job.net;
            const int                    width = job.probe.width;

            for( size_t k = 0; k < job.islands.size(); ++k )
            {
                for( BOARD_CONNECTED_ITEM* item : job.islands[k] )
                {
                    if( item->Type() != PCB_PAD_T )
                        continue;

                    PAD*        pad = static_cast<PAD*>( item );
                    const int   reach = std::max( pad->GetSize( PADSTACK::ALL_LAYERS ).x, pad->GetSize( PADSTACK::ALL_LAYERS ).y ) / 2
                                      + pcbIUScale.mmToIU( 1.0 );
                    BOX2I       nearSpot = pad->GetBoundingBox();
                    nearSpot.Inflate( reach + width + job.clearance * 2 );

                    for( int l = 0; l < L; ++l )
                    {
                        const PCB_LAYER_ID layer = layers[l];

                        if( !pad->FlashLayer( layer ) )
                            continue;

                        std::vector<std::pair<std::shared_ptr<SHAPE>, int>> walls;

                        auto wall = [&]( BOARD_CONNECTED_ITEM* aItem )
                        {
                            if( aItem->GetNetCode() == job.net || !aItem->IsOnLayer( layer ) || !nearSpot.Intersects( aItem->GetBoundingBox() ) )
                                return;

                            if( aItem->Type() == PCB_PAD_T && !static_cast<PAD*>( aItem )->FlashLayer( layer ) )
                                return;

                            walls.emplace_back( aItem->GetEffectiveShape( layer ), std::max( job.clearance, aItem->GetOwnClearance( layer ) ) );
                        };

                        for( FOOTPRINT* fp : board->Footprints() )
                        {
                            if( !nearSpot.Intersects( fp->GetBoundingBox() ) )
                                continue;

                            for( PAD* other : fp->Pads() )
                                wall( other );
                        }

                        for( PCB_TRACK* t : board->Tracks() )
                            wall( t );

                        if( !zonesYield )
                        {
                            for( ZONE* zone : board->Zones() )
                            {
                                if( zone->GetIsRuleArea() || zone->GetNetCode() == job.net || !zone->IsOnLayer( layer )
                                    || !nearSpot.Intersects( zone->GetBoundingBox() ) || !zone->HasFilledPolysForLayer( layer ) )
                                {
                                    continue;
                                }

                                walls.emplace_back( std::make_shared<SHAPE_POLY_SET>( *zone->GetFilledPolysList( layer ) ),
                                                    std::max( job.clearance, zone->GetLocalClearance().value_or( 0 ) ) );
                            }
                        }

                        auto clear = [&]( const VECTOR2I& aA, const VECTOR2I& aB )
                        {
                            const SHAPE_SEGMENT seg( aA, aB, width );

                            return std::none_of( walls.begin(), walls.end(),
                                                 [&]( const auto& aWall ) { return aWall.first->Collide( &seg, aWall.second - 1 ); } );
                        };

                        const VECTOR2I c = pad->ShapePos( layer );

                        for( const VECTOR2I& unit : { VECTOR2I( 1000000, 0 ), VECTOR2I( -1000000, 0 ), VECTOR2I( 0, 1000000 ), VECTOR2I( 0, -1000000 ) } )
                        {
                            VECTOR2I dir = unit;
                            RotatePoint( dir, -pad->GetOrientation() );

                            for( int step = 0; step <= reach; step += std::max( 1, grid.cell / 2 ) )
                            {
                                const VECTOR2I at = c + VECTOR2I( dir ).Resize( step );
                                const int      x = ( at.x - grid.origin.x ) / grid.cell, y = ( at.y - grid.origin.y ) / grid.cell;

                                if( at.x < grid.origin.x || at.y < grid.origin.y || x >= grid.nx || y >= grid.ny || !clear( c, at ) )
                                    break;

                                const size_t   state = (size_t) l * cells + (size_t) y * grid.nx + x;
                                const uint16_t o = own[state];

                                if( o != 0 && o != me )
                                    continue;

                                if( clear( at, grid.Centre( x, y ) ) )
                                    exitsOf[j].push_back( { state, (int) k, c, at } );

                                break;
                            }
                        }
                    }
                }
            }
        }
    } );

    const double buildMs = std::chrono::duration<double, std::milli>( std::chrono::steady_clock::now() - started ).count();

    // per class: the largest clearance of its nets
    std::vector<int> classClearance( classes.size(), ds.m_MinClearance );

    for( const JOB& job : jobs )
        classClearance[job.cls] = std::max( classClearance[job.cls], job.clearance );

    const size_t C = classes.size();

    const int holeClr = std::max( ds.m_HoleClearance, 0 ), h2h = std::max( ds.m_HoleToHoleMin, 0 );
    // two centres a cell's half diagonal off each true line (claim_slack_mm: less, DRC of the laid paths
    // then decides)
    const int slack = aArgs.contains( "claim_slack_mm" ) ? pcbIUScale.mmToIU( aArgs["claim_slack_mm"].get<double>() )
                                                         : (int) std::ceil( grid.cell * M_SQRT2 ) + 1;

    std::map<int, std::vector<std::pair<int, int>>> discs;

    // the cells whose centre is nearer than aRadius: a centre at exactly the distance is legal (as in DRC)
    auto disc = [&]( int aRadius ) -> const std::vector<std::pair<int, int>>&
    {
        auto it = discs.find( aRadius );

        if( it != discs.end() )
            return it->second;

        std::vector<std::pair<int, int>>& d = discs[aRadius];
        const int     r = ( aRadius + grid.cell - 1 ) / grid.cell;
        const int64_t c = grid.cell, R = aRadius;

        for( int dy = -r; dy <= r; ++dy )
        {
            for( int dx = -r; dx <= r; ++dx )
            {
                if( ( (int64_t) dx * dx + (int64_t) dy * dy ) * c * c < R * R )
                    d.emplace_back( dx, dy );
            }
        }

        return d;
    };

    // per class: how many nets keep that class's track (via) centre out of a cell
    std::vector<std::vector<uint8_t>> claimTrack( C ), claimVia( C );

    for( size_t c = 0; c < C; ++c )
    {
        claimTrack[c].assign( cells * L, 0 );
        claimVia[c].assign( vias ? cells * L : 0, 0 );
    }

    std::vector<uint32_t> stamp( cells * L, 0 );
    std::vector<float>    history( cells * L, 0.f ), historyVia( vias ? cells : 0, 0.f );
    uint32_t              epoch = 0;
    const std::string     warmKey = aArgs.value( "warm", std::string() );
    bool                  warmUsed = false;
    float                 warmPresent = 0.f;

    if( !warmKey.empty() )
    {
        std::lock_guard<std::mutex> lock( s_jointWarmMutex );
        const JOINT_WARM&           w = s_jointWarm;

        if( w.key == warmKey && w.origin == grid.origin && w.cell == grid.cell && w.nx == grid.nx && w.ny == grid.ny
            && w.layers == L && w.history.size() == history.size() && w.historyVia.size() == historyVia.size() )
        {
            history = w.history;
            historyVia = w.historyVia;
            warmPresent = w.present;
            warmUsed = true;
        }
    }

    // adds (aDelta 1) or takes (-1) a net's claims: the room its new tracks and vias keep each class's
    // centres out of (both halves, the larger clearance, a cell's diagonal), each cell once per net
    auto claim = [&]( const JOB& aJob, int aDelta )
    {
        const int halfW = aJob.probe.width / 2, viaR = aJob.probe.viaDia / 2, drill = aJob.probe.viaDrill / 2;

        auto stampDisc = [&]( std::vector<uint8_t>& aClaim, std::vector<uint32_t>& aStamp, int aLayer, size_t aCell, int aRadius )
        {
            const int x = (int) ( aCell % grid.nx ), y = (int) ( aCell / grid.nx );

            for( const auto& [dx, dy] : disc( aRadius ) )
            {
                const int nx = x + dx, ny = y + dy;

                if( nx < 0 || ny < 0 || nx >= grid.nx || ny >= grid.ny )
                    continue;

                const size_t k = (size_t) aLayer * cells + (size_t) ny * grid.nx + nx;

                if( aStamp[k] == epoch )
                    continue;

                aStamp[k] = epoch;
                aClaim[k] = (uint8_t) std::clamp( (int) aClaim[k] + aDelta, 0, 255 );
            }
        };

        // a diagonal step's segment passes nearer the cells across its middle than its two ends do: those
        // cells (on the anti-diagonal through the middle, at |2m - 1| / sqrt 2 cells) are claimed too, so
        // tracks of nets that share no cell clear each other by the segments, not only by the centres
        std::vector<std::pair<size_t, int>> diagonals;   // (state, dy) of a step to (x + 1, y + dy)

        // the copper the paths lay: their new cells and the cells on the net's own copper they end in (a
        // track end inside a pad near its edge sticks out of it by up to half its width)
        std::vector<size_t> laid( aJob.trackStates );

        {
            std::unordered_set<size_t> on( aJob.trackStates.begin(), aJob.trackStates.end() );

            for( const std::vector<size_t>& p : aJob.paths )
            {
                for( size_t k : p )
                {
                    if( on.insert( k ).second )
                        laid.push_back( k );
                }
            }

            for( size_t k : laid )
            {
                const size_t i = k % cells;
                const int    x = (int) ( i % grid.nx ), y = (int) ( i / grid.nx );

                for( int sy : { 1, -1 } )
                {
                    if( x + 1 < grid.nx && y + sy >= 0 && y + sy < grid.ny && on.count( k + 1 + (int64_t) sy * grid.nx ) )
                        diagonals.emplace_back( k, sy );
                }
            }
        }

        auto stampAcross = [&]( std::vector<uint8_t>& aClaim, std::vector<uint32_t>& aStamp, int aRadius )
        {
            // |2m - 1| * cell / sqrt 2 < aRadius
            const double limit = aRadius * M_SQRT2 / grid.cell;
            const int    reach = (int) std::ceil( ( limit + 1 ) / 2 );

            for( const auto& [k, sy] : diagonals )
            {
                const int    l = (int) ( k / cells );
                const size_t i = k % cells;
                const int    x = (int) ( i % grid.nx ), y = (int) ( i / grid.nx );

                for( int m = 1 - reach; m <= reach; ++m )
                {
                    if( std::abs( 2 * m - 1 ) >= limit )
                        continue;

                    const int nx = x + m, ny = y + sy * ( 1 - m );

                    if( nx < 0 || ny < 0 || nx >= grid.nx || ny >= grid.ny )
                        continue;

                    const size_t s = (size_t) l * cells + (size_t) ny * grid.nx + nx;

                    if( aStamp[s] == epoch )
                        continue;

                    aStamp[s] = epoch;
                    aClaim[s] = (uint8_t) std::clamp( (int) aClaim[s] + aDelta, 0, 255 );
                }
            }
        };

        for( size_t c = 0; c < C; ++c )
        {
            const int oHalf = classes[c].width / 2, oVia = classes[c].viaDia / 2, oDrill = classes[c].viaDrill / 2;
            const int clr = std::max( classClearance[c], aJob.clearance );
            const int rTT = halfW + oHalf + clr + slack;
            const int rTV = std::max( halfW + oVia + clr, halfW + oDrill + holeClr ) + slack;
            const int rVT = std::max( viaR + oHalf + clr, drill + oHalf + holeClr ) + slack;
            const int rVV = std::max( { viaR + oVia + clr, drill + oDrill + h2h, drill + oVia + holeClr, viaR + oDrill + holeClr } ) + slack;

            ++epoch;

            for( size_t k : laid )
                stampDisc( claimTrack[c], stamp, (int) ( k / cells ), k % cells, rTT );

            stampAcross( claimTrack[c], stamp, rTT );

            for( size_t i : aJob.viaCells )
            {
                for( int l = 0; l < L; ++l )
                    stampDisc( claimTrack[c], stamp, l, i, rVT );
            }

            if( !vias )
                continue;

            ++epoch;

            for( size_t k : laid )
                stampDisc( claimVia[c], stamp, (int) ( k / cells ), k % cells, rTV );

            stampAcross( claimVia[c], stamp, rTV );

            for( size_t i : aJob.viaCells )
            {
                for( int l = 0; l < L; ++l )
                    stampDisc( claimVia[c], stamp, l, i, rVV );
            }
        }
    };

    // the cells where another net's claim lies on this net's track or via
    auto conflicts = [&]( const JOB& aJob, std::vector<size_t>* aTrack, std::vector<size_t>* aVia )
    {
        size_t n = 0;

        const std::vector<uint8_t>& ct = claimTrack[aJob.cls];
        const std::vector<uint8_t>& cv = claimVia[aJob.cls];

        for( size_t k : aJob.trackStates )
        {
            if( ct[k] >= 2 )
            {
                n++;

                if( aTrack )
                    aTrack->push_back( k );
            }
        }

        for( size_t i : aJob.viaCells )
        {
            for( int l = 0; l < L; ++l )
            {
                if( cv[(size_t) l * cells + i] >= 2 )
                {
                    n++;

                    if( aVia )
                        aVia->push_back( i );

                    break;
                }
            }
        }

        return n;
    };

    const int    DX[8] = { 1, -1, 0, 0, 1, 1, -1, -1 };
    constexpr int16_t NO_WAY = std::numeric_limits<int16_t>::max();
    const int    DY[8] = { 0, 0, 1, -1, 1, -1, 1, -1 };
    const float  STEP[8] = { 1.f, 1.f, 1.f, 1.f, (float) M_SQRT2, (float) M_SQRT2, (float) M_SQRT2, (float) M_SQRT2 };
    const float  viaCost = (float) ( pcbIUScale.mmToIU( aArgs.value( "via_cost_mm", 1.0 ) ) / (double) grid.cell );
    const float  viaShare = (float) aArgs.value( "via_share", 1.0 );
    // pcb_route's quality limits: a path with more vias on its way (its own, and a cut piece's it joins) or
    // longer than max_detour times the straight way between its ends plus the slack is over them
    const int    qMaxVias = aArgs.value( "max_vias", 0 );
    const float  qDetour = (float) aArgs.value( "max_detour", 0.0 );
    const float  qSlack = (float) ( pcbIUScale.mmToIU( aArgs.value( "detour_slack_mm", 5.0 ) ) / (double) grid.cell );
    const size_t qFociMax = 64;
    const int    margin = std::max( 1, (int) ( pcbIUScale.mmToIU( aArgs.value( "margin_mm", 3.0 ) ) / grid.cell ) );
    const double workCap = aArgs.value( "max_work_m", 20000.0 ) * 1e6;
    double       work = 0;
    bool         halted = false; // the job was asked to stop inside a net's search: the net keeps what it joined
    uint32_t     asked = 0;
    int          searches = 0;   // searches started (per join, again when a path's vias come too near or past the bound)

    // aJob.copper: every point of the islands' copper with its nearest pad along it
    auto measureCopper = [&]( JOB& aJob )
    {
        aJob.measured = true;
        std::shared_ptr<CN_CONNECTIVITY_ALGO> algo = conn->GetConnectivityAlgo();
        int                                   padBase = 0;

        for( size_t k = 0; algo && k < aJob.islands.size(); ++k )
        {
            const std::vector<BOARD_CONNECTED_ITEM*>&     items = aJob.islands[k];
            std::map<const BOARD_CONNECTED_ITEM*, size_t> idOf;
            std::vector<std::vector<size_t>>              pointsOf( items.size() );
            std::vector<JOB::COPPER_POINT>                points;
            std::vector<uint8_t>                          isVia;
            std::vector<std::vector<std::pair<size_t, double>>> next;

            auto addPoint = [&]( size_t aItem, const VECTOR2I& aAt )
            {
                pointsOf[aItem].push_back( points.size() );
                points.push_back( { aAt, (int) k, std::numeric_limits<double>::max(), 0, -1 } );
                isVia.push_back( items[aItem]->Type() == PCB_VIA_T );
                next.emplace_back();
            };

            auto link = [&]( size_t aA, size_t aB, double aLength )
            {
                next[aA].emplace_back( aB, aLength );
                next[aB].emplace_back( aA, aLength );
            };

            std::vector<std::pair<size_t, int>> pads;

            for( size_t i = 0; i < items.size(); ++i )
            {
                idOf[items[i]] = i;

                if( items[i]->Type() == PCB_TRACE_T || items[i]->Type() == PCB_ARC_T )
                {
                    const PCB_TRACK* track = static_cast<const PCB_TRACK*>( items[i] );
                    addPoint( i, track->GetStart() );
                    addPoint( i, track->GetEnd() );
                    link( points.size() - 2, points.size() - 1, track->GetLength() );
                }
                else if( items[i]->Type() != PCB_ZONE_T )
                {
                    addPoint( i, items[i]->GetPosition() );

                    if( items[i]->Type() == PCB_PAD_T )
                        pads.emplace_back( points.size() - 1, padBase + (int) pads.size() );
                }
            }

            for( size_t i = 0; i < items.size(); ++i )
            {
                if( pointsOf[i].empty() || !algo->ItemExists( items[i] ) )
                    continue;

                for( CN_ITEM* cn : algo->ItemEntry( items[i] ).GetItems() )
                {
                    for( CN_ITEM* other : cn->ConnectedItems() )
                    {
                        auto it = other->Valid() ? idOf.find( other->Parent() ) : idOf.end();

                        if( it == idOf.end() || it->second <= i || pointsOf[it->second].empty() )
                            continue;

                        // joined where their nearest points lie: an end on the middle of a track is as far from
                        // that track's ends as it is along it
                        std::tuple<double, size_t, size_t> least{ std::numeric_limits<double>::max(), 0, 0 };

                        for( size_t a : pointsOf[i] )
                        {
                            for( size_t b : pointsOf[it->second] )
                            {
                                const double d = ( VECTOR2D( points[a].at ) - VECTOR2D( points[b].at ) ).EuclideanNorm();
                                least = std::min( least, std::make_tuple( d, a, b ) );
                            }
                        }

                        link( std::get<1>( least ), std::get<2>( least ), std::get<0>( least ) );
                    }
                }
            }

            std::set<std::pair<double, size_t>> todo;

            for( const auto& [p, index] : pads )
            {
                points[p].length = 0;
                points[p].pad = index;
                todo.insert( { 0.0, p } );
            }

            while( !todo.empty() )
            {
                const auto [length, p] = *todo.begin();
                todo.erase( todo.begin() );

                if( length > points[p].length )
                    continue;

                for( const auto& [n, step] : next[p] )
                {
                    if( length + step < points[n].length )
                    {
                        points[n].length = length + step;
                        points[n].vias = points[p].vias + isVia[n];
                        points[n].pad = points[p].pad;
                        todo.insert( { length + step, n } );
                    }
                }
            }

            padBase += (int) pads.size();

            for( const JOB::COPPER_POINT& p : points )
            {
                if( p.pad >= 0 )
                    aJob.copper.push_back( p );
            }
        }
    };

    COST_QUEUE open;

    // joins a net's islands one by one, from the tree joined so far to the nearest island left
    auto route = [&]( JOB& aJob, float aPresent ) -> bool
    {
        const std::vector<uint16_t>& own = ownTrack[aJob.cls];
        const std::vector<uint16_t>& ownV = vias ? ownVia[aJob.cls] : own;
        const uint16_t               me = (uint16_t) aJob.net;
        const std::vector<uint8_t>&  claimT = claimTrack[aJob.cls];
        const std::vector<uint8_t>&  claimV = claimVia[aJob.cls];

        int x0 = 0, y0 = 0, x1 = grid.nx - 1, y1 = grid.ny - 1;

        aJob.cut = false;
        aJob.looked.assign( ( cells + 63 ) / 64, 0 );

        if( !aJob.wide )
        {
            x0 = std::max( 0, ( aJob.box.GetLeft() - grid.origin.x ) / grid.cell - margin );
            y0 = std::max( 0, ( aJob.box.GetTop() - grid.origin.y ) / grid.cell - margin );
            x1 = std::min( grid.nx - 1, ( aJob.box.GetRight() - grid.origin.x ) / grid.cell + margin );
            y1 = std::min( grid.ny - 1, ( aJob.box.GetBottom() - grid.origin.y ) / grid.cell + margin );
        }

        const int    wx = x1 - x0 + 1, wy = y1 - y0 + 1;
        const size_t wc = (size_t) wx * wy;

        auto local = [&]( size_t aGlobal ) -> size_t
        {
            const int    l = (int) ( aGlobal / cells );
            const size_t i = aGlobal % cells;
            return (size_t) l * wc + (size_t) ( (int) ( i / grid.nx ) - y0 ) * wx + ( (int) ( i % grid.nx ) - x0 );
        };

        auto global = [&]( size_t aLocal ) -> size_t
        {
            const int    l = (int) ( aLocal / wc );
            const size_t i = aLocal % wc;
            return (size_t) l * cells + (size_t) ( (int) ( i / wx ) + y0 ) * grid.nx + ( (int) ( i % wx ) + x0 );
        };

        // island cells: a centre on the island's copper
        std::vector<int16_t> island( wc * L, -1 );
        std::vector<BOX2I>   islandBox( aJob.islands.size() );
        std::vector<uint8_t> hasCells( aJob.islands.size(), 0 );

        for( size_t k = 0; k < aJob.islands.size(); ++k )
        {
            for( BOARD_CONNECTED_ITEM* item : aJob.islands[k] )
            {
                for( int l = 0; l < L; ++l )
                {
                    if( !item->IsOnLayer( layers[l] ) )
                        continue;

                    if( item->Type() == PCB_PAD_T && !static_cast<PAD*>( item )->FlashLayer( layers[l] ) )
                        continue;

                    SHAPE_POLY_SET poly;
                    item->TransformShapeToPolygon( poly, layers[l], 0, maxError, ERROR_INSIDE );
                    poly.Deflate( diag, CORNER_STRATEGY::ROUND_ALL_CORNERS, maxError );

                    grid.Fill( poly, [&]( size_t i )
                    {
                        const int x = (int) ( i % grid.nx ), y = (int) ( i / grid.nx );

                        if( x < x0 || x > x1 || y < y0 || y > y1 )
                            return;

                        // an end only where a track centre of this net may be
                        const uint16_t o = own[(size_t) l * cells + i];

                        if( o != 0 && o != me )
                            return;

                        island[(size_t) l * wc + (size_t) ( y - y0 ) * wx + ( x - x0 )] = (int16_t) k;

                        if( !hasCells[k] )
                            islandBox[k] = BOX2I( VECTOR2I( x - x0, y - y0 ), VECTOR2I( 0, 0 ) );
                        else
                            islandBox[k].Merge( VECTOR2I( x - x0, y - y0 ) );

                        hasCells[k] = 1;
                    } );
                }
            }
        }

        if( ( qMaxVias > 0 || qDetour > 0 ) && !aJob.measured )
            measureCopper( aJob );

        // the window's states of a measured point on its island
        auto statesOn = [&]( const JOB::COPPER_POINT& aPoint, auto&& aEach )
        {
            const int x = ( aPoint.at.x - grid.origin.x ) / grid.cell - x0, y = ( aPoint.at.y - grid.origin.y ) / grid.cell - y0;

            if( aPoint.at.x < grid.origin.x || aPoint.at.y < grid.origin.y || x < 0 || y < 0 || x >= wx || y >= wy )
                return;

            for( int l = 0; l < L; ++l )
            {
                if( const size_t st = (size_t) l * wc + (size_t) y * wx + x; island[st] == (int16_t) aPoint.island )
                    aEach( st );
            }
        };

        // with max_vias: where the net's copper changes layer (its vias, its pads with a hole) and its pads'
        // centres, to count the vias on its copper from a joint to the nearest pad as the gate does
        std::vector<uint8_t> layerChange;
        std::vector<size_t>  padStates;

        if( qMaxVias > 0 )
        {
            layerChange.assign( wc, 0 );

            auto localCell = [&]( const VECTOR2I& aAt ) -> int64_t
            {
                const int x = ( aAt.x - grid.origin.x ) / grid.cell - x0, y = ( aAt.y - grid.origin.y ) / grid.cell - y0;
                return x < 0 || y < 0 || x >= wx || y >= wy ? -1 : (int64_t) y * wx + x;
            };

            for( size_t k = 0; k < aJob.islands.size(); ++k )
            {
                for( BOARD_CONNECTED_ITEM* item : aJob.islands[k] )
                {
                    const int64_t c = localCell( item->GetPosition() );

                    if( c < 0 )
                        continue;

                    if( item->Type() == PCB_VIA_T || ( item->Type() == PCB_PAD_T && static_cast<PAD*>( item )->HasHole() ) )
                        layerChange[c] = 1;

                    if( item->Type() != PCB_PAD_T )
                        continue;

                    for( int l = 0; l < L; ++l )
                    {
                        if( island[(size_t) l * wc + c] == (int16_t) k )
                            padStates.push_back( (size_t) l * wc + c );
                    }
                }
            }
        }

        aJob.exitEnds.clear();

        for( const EXIT& e : exitsOf[(size_t) ( &aJob - jobs.data() )] )
        {
            const size_t i = e.state % cells;
            const int    l = (int) ( e.state / cells ), x = (int) ( i % grid.nx ), y = (int) ( i / grid.nx );

            if( x < x0 || x > x1 || y < y0 || y > y1 )
                continue;

            int16_t& at = island[(size_t) l * wc + (size_t) ( y - y0 ) * wx + ( x - x0 )];

            if( at != -1 )
                continue;

            at = (int16_t) e.island;

            if( !hasCells[e.island] )
                islandBox[e.island] = BOX2I( VECTOR2I( x - x0, y - y0 ), VECTOR2I( 0, 0 ) );
            else
                islandBox[e.island].Merge( VECTOR2I( x - x0, y - y0 ) );

            hasCells[e.island] = 1;
            aJob.exitEnds[e.state] = { e.pad, e.on };
        }

        aJob.noCells.clear();

        for( size_t k = 0; k < aJob.islands.size(); ++k )
        {
            if( hasCells[k] || aJob.islands[k].empty() )
                continue;

            auto pad = std::find_if( aJob.islands[k].begin(), aJob.islands[k].end(),
                                     []( BOARD_CONNECTED_ITEM* aItem ) { return aItem->Type() == PCB_PAD_T; } );
            aJob.noCells.push_back( itemName( pad != aJob.islands[k].end() ? *pad : aJob.islands[k].front() ) );
        }

        aJob.paths.clear();
        aJob.over = 0;
        aJob.overVias = false;
        aJob.overLength = false;
        aJob.overWorst = nlohmann::json();
        aJob.wayViasMost = 0;
        aJob.trackStates.clear();
        aJob.viaCells.clear();
        aJob.joined = 1;

        std::vector<uint8_t> joined( aJob.islands.size(), 0 ), tree( wc * L, 0 );
        // cells a new via of this net may not take: too near (hole to hole) one of its vias already placed
        std::vector<uint8_t> viaNear( wc, 0 );
        std::vector<float>   g( wc * L );
        std::vector<int32_t> prev( wc * L );
        joined[0] = 1;

        for( size_t s = 0; s < wc * L; ++s )
        {
            if( island[s] == 0 )
                tree[s] = 1;
        }

        bool all = true;

        for( size_t round = 1; round < aJob.islands.size(); ++round )
        {
            BOX2I target;
            bool  anyTarget = false;

            for( size_t k = 0; k < aJob.islands.size(); ++k )
            {
                if( joined[k] || !hasCells[k] )
                    continue;

                if( !anyTarget )
                    target = islandBox[k];
                else
                    target.Merge( islandBox[k] );

                anyTarget = true;
            }

            if( !anyTarget )
            {
                all = false;
                break;
            }

            // the length bound: a step only where a way from a pad of the tree to a pad of an island left
            // through it could stay within max_detour (none over qFociMax pairs)
            struct FOCUS
            {
                float ax, ay, bx, by, most;
                int   pad;   // the tree's pad
            };

            std::vector<FOCUS> foci;

            if( qDetour > 0 )
            {
                auto cellOf = [&]( const VECTOR2I& aAt ) -> std::pair<float, float>
                {
                    return { (float) ( aAt.x - grid.origin.x ) / grid.cell - x0, (float) ( aAt.y - grid.origin.y ) / grid.cell - y0 };
                };

                for( size_t a = 0; a < aJob.islands.size() && foci.size() <= qFociMax; ++a )
                {
                    if( !joined[a] )
                        continue;

                    int first = 0;

                    for( size_t i = 0; i < a; ++i )
                        first += (int) aJob.islandPads[i].size();

                    for( size_t b = 0; b < aJob.islands.size() && foci.size() <= qFociMax; ++b )
                    {
                        if( joined[b] || !hasCells[b] )
                            continue;

                        for( size_t p = 0; p < aJob.islandPads[a].size(); ++p )
                        {
                            for( const VECTOR2I& pb : aJob.islandPads[b] )
                            {
                                const auto [ax, ay] = cellOf( aJob.islandPads[a][p] );
                                const auto [bx, by] = cellOf( pb );
                                foci.push_back( { ax, ay, bx, by, qDetour * std::hypot( bx - ax, by - ay ) + qSlack + 2, first + (int) p } );
                            }
                        }
                    }
                }

                if( foci.size() > qFociMax )
                    foci.clear();
            }

            // per pad of the tree a way starts at (0: not known), per cell: the longest way that may reach the cell
            constexpr float                 NOT_JUDGED = std::numeric_limits<float>::lowest();
            std::vector<std::vector<float>> lengthTo( 1 );

            for( const std::vector<VECTOR2I>& pads : aJob.islandPads )
                lengthTo.resize( lengthTo.size() + pads.size() );

            // per cell of the window: 0 not judged yet, 1 inside, 2 outside (the search steps into a cell many times)
            std::vector<uint8_t> boundSeen( foci.empty() ? 0 : wc, 0 );

            auto inBound = [&]( int aX, int aY )
            {
                uint8_t& seen = boundSeen[(size_t) aY * wx + aX];

                if( seen )
                    return seen == 1;

                seen = 2;

                for( const FOCUS& f : foci )
                {
                    if( std::hypot( aX - f.ax, aY - f.ay ) + std::hypot( aX - f.bx, aY - f.by ) <= f.most )
                    {
                        seen = 1;
                        break;
                    }
                }

                return seen == 1;
            };

            // per state of the net's copper: the fewest vias on it to a pad (the tree and each island apart)
            constexpr int16_t NO_PAD = std::numeric_limits<int16_t>::max();
            std::vector<int16_t> padVias;

            if( qMaxVias > 0 )
            {
                padVias.assign( wc * L, NO_PAD );
                std::deque<size_t> todo;

                auto group = [&]( size_t aS ) -> int { return tree[aS] ? -2 : island[aS]; };

                for( size_t st : padStates )
                {
                    if( group( st ) != -1 && padVias[st] != 0 )
                    {
                        padVias[st] = 0;
                        todo.push_front( st );
                    }
                }

                // the copper off the window too
                for( const JOB::COPPER_POINT& p : aJob.copper )
                {
                    statesOn( p, [&]( size_t aS )
                              {
                                  if( padVias[aS] > p.vias )
                                  {
                                      padVias[aS] = (int16_t) p.vias;
                                      todo.push_back( aS );
                                  }
                              } );
                }

                while( !todo.empty() )
                {
                    const size_t st = todo.front();
                    todo.pop_front();
                    const int    gr = group( st ), l = (int) ( st / wc );
                    const size_t i = st % wc;
                    const int    x = (int) ( i % wx ), y = (int) ( i / wx );

                    for( int d = 0; d < 8; ++d )
                    {
                        const int nx = x + DX[d], ny = y + DY[d];

                        if( nx < 0 || ny < 0 || nx >= wx || ny >= wy )
                            continue;

                        const size_t n = (size_t) l * wc + (size_t) ny * wx + nx;

                        if( group( n ) == gr && padVias[n] > padVias[st] )
                        {
                            padVias[n] = padVias[st];
                            todo.push_front( n );
                        }
                    }

                    if( !layerChange[i] )
                        continue;

                    for( int m = 0; m < L; ++m )
                    {
                        const size_t n = (size_t) m * wc + i;

                        if( m != l && group( n ) == gr && padVias[n] > padVias[st] + 1 )
                        {
                            padVias[n] = padVias[st] + 1;
                            todo.push_back( n );
                        }
                    }
                }
            }

            auto viasToPad = [&]( size_t aS, int aIsland ) -> int
            {
                if( padVias.empty() )
                    return 0;

                return padVias[aS] != NO_PAD ? padVias[aS] : aJob.islandVias[aIsland];
            };

            // per state of the net's copper: its nearest pad along the copper and the length there (cells), the
            // window's copper from the points measured on the board's (a pad off the window too)
            std::vector<float>    padLen;
            std::vector<int16_t>  padOf;
            std::vector<VECTOR2I> padAt;

            if( qDetour > 0 )
            {
                for( const std::vector<VECTOR2I>& pads : aJob.islandPads )
                    padAt.insert( padAt.end(), pads.begin(), pads.end() );

                padLen.assign( wc * L, std::numeric_limits<float>::max() );
                padOf.assign( wc * L, -1 );
                std::set<std::pair<float, size_t>> todo;

                auto reach = [&]( size_t aS, float aLength, int16_t aPad )
                {
                    if( aLength < padLen[aS] )
                    {
                        padLen[aS] = aLength;
                        padOf[aS] = aPad;
                        todo.insert( { aLength, aS } );
                    }
                };

                for( const JOB::COPPER_POINT& p : aJob.copper )
                    statesOn( p, [&]( size_t aS ) { reach( aS, (float) ( p.length / grid.cell ), (int16_t) p.pad ); } );

                auto group = [&]( size_t aS ) -> int { return tree[aS] ? -2 : island[aS]; };

                while( !todo.empty() )
                {
                    const auto [length, st] = *todo.begin();
                    todo.erase( todo.begin() );

                    if( length > padLen[st] )
                        continue;

                    const int    gr = group( st ), l = (int) ( st / wc );
                    const size_t i = st % wc;
                    const int    x = (int) ( i % wx ), y = (int) ( i / wx );

                    for( int d = 0; d < 8; ++d )
                    {
                        const int nx = x + DX[d], ny = y + DY[d];

                        if( nx < 0 || ny < 0 || nx >= wx || ny >= wy )
                            continue;

                        const size_t n = (size_t) l * wc + (size_t) ny * wx + nx;

                        if( group( n ) == gr )
                            reach( n, length + STEP[d], padOf[st] );
                    }

                    for( int m = 0; m < L && !layerChange.empty() && layerChange[i]; ++m )
                    {
                        const size_t n = (size_t) m * wc + i;

                        if( m != l && group( n ) == gr )
                            reach( n, length, padOf[st] );
                    }
                }
            }

            auto copperTo = [&]( size_t aS ) -> float { return padOf.empty() || padOf[aS] < 0 ? 0.f : padLen[aS]; };

            // the most a way between the two pads may take, as the gate judges a leg
            auto mostBetween = [&]( int aPadA, int aPadB ) -> float
            {
                return aPadA < 0 || aPadB < 0 ? std::numeric_limits<float>::max()
                                              : qDetour * (float) ( ( VECTOR2D( padAt[aPadA] ) - VECTOR2D( padAt[aPadB] ) ).EuclideanNorm() / grid.cell ) + qSlack;
            };

            const float onCopperVia = viaCost * aJob.viaPenalty;

            // the first ways, on one layer: of those as long as each other the one from nearest a pad's centre (far less
            // than a step). With vias it is left out: such starts take the nets longer to settle
            auto offAxis = [&]( size_t aS ) -> float
            {
                const float x = (float) ( aS % wc % wx ), y = (float) ( aS % wc / wx );
                float       least = 40;

                for( size_t k = 0; k < aJob.islands.size(); ++k )
                {
                    for( const VECTOR2I& pad : aJob.islandPads[k] )
                    {
                        if( !joined[k] )
                            break;

                        least = std::min( least, std::hypot( (float) ( pad.x - grid.origin.x ) / grid.cell - x0 - 0.5f - x,
                                                             (float) ( pad.y - grid.origin.y ) / grid.cell - y0 - 0.5f - y ) );
                    }
                }

                return 0.001f * least;
            };

            // a path whose own vias come nearer each other than hole to hole is searched again with no
            // other via round the first of them
            const int           viaGap = ( aJob.probe.viaDrill + h2h + slack + grid.cell - 1 ) / grid.cell;
            std::vector<size_t> path;
            int64_t             reached = -1;

            // within the limits: each state keeps the length and the vias of the way that reached it, and a
            // step past either limit is not taken, so the net shares room it may stay within the limits by
            // instead of going round it; when no way within them is found, the search runs again without
            bool                 limited = ( qDetour > 0 && !foci.empty() ) || qMaxVias > 0;
            std::vector<float>   wayLen;
            std::vector<int16_t> wayVias, wayPad;

            for( int attempt = 0;; ++attempt )
            {
                if( halted || KopenapiJobCancelled() )
                {
                    halted = true;
                    reached = -1;
                    break;
                }

                std::fill( g.begin(), g.end(), std::numeric_limits<float>::max() );
                std::fill( prev.begin(), prev.end(), -1 );

                if( limited )
                {
                    wayLen.assign( wc * L, 0.f );
                    wayVias.assign( wc * L, 0 );
                    wayPad.assign( wc * L, -1 );
                }

                auto withinLength = [&]( float aLen, int aX, int aY, int aPad )
                {
                    if( qDetour <= 0 || foci.empty() )
                        return true;

                    std::vector<float>& kept = lengthTo[aPad + 1];

                    if( kept.empty() )
                        kept.assign( wc, NOT_JUDGED );

                    // a length within rounding of the longest is judged below
                    float& longest = kept[(size_t) aY * wx + aX];

                    if( longest == NOT_JUDGED )
                    {
                        for( const FOCUS& f : foci )
                        {
                            if( aPad < 0 || aPad == f.pad )
                                longest = std::max( longest, f.most - std::hypot( aX - f.bx, aY - f.by ) );
                        }
                    }

                    if( std::abs( aLen - longest ) > 0.05f )
                        return aLen < longest;

                    for( const FOCUS& f : foci )
                    {
                        if( ( aPad < 0 || aPad == f.pad ) && aLen + std::hypot( aX - f.bx, aY - f.by ) <= f.most )
                            return true;
                    }

                    return false;
                };

                open.clear();
                searches++;

                auto h = [&]( size_t s )
                {
                    const size_t i = s % wc;
                    const int    x = (int) ( i % wx ), y = (int) ( i / wx );
                    const int    dx = std::max( { 0, target.GetLeft() - x, x - target.GetRight() } );
                    const int    dy = std::max( { 0, target.GetTop() - y, y - target.GetBottom() } );
                    return (float) ( std::max( dx, dy ) + ( M_SQRT2 - 1 ) * std::min( dx, dy ) );
                };

                for( size_t s = 0; s < wc * L; ++s )
                {
                    if( tree[s] )
                    {
                        g[s] = onCopperVia * viasToPad( s, 0 ) + ( vias || aPresent > 0 ? 0.f : offAxis( s ) );
                        open.push( g[s] + h( s ), (uint32_t) s );

                        if( limited )
                        {
                            wayVias[s] = (int16_t) viasToPad( s, 0 );
                            wayLen[s] = copperTo( s );
                            wayPad[s] = padOf.empty() ? -1 : padOf[s];
                        }
                    }
                }

                reached = -1;

                // an end on an island whose copper still has vias to its pad: the search goes on while a
                // cheaper end may come
                float   endCost = std::numeric_limits<float>::max();
                int64_t endState = -1;

                while( !open.empty() )
                {
                    const auto [f, s] = open.pop();
                    work++;

                    if( ( ++asked & 0x3FFFF ) == 0 && KopenapiJobCancelled() )
                    {
                        halted = true;
                        endState = -1;
                        break;
                    }

                    if( endState >= 0 && f >= endCost )
                        break;

                    if( f - h( s ) > g[s] + 1e-3f )
                        continue;

                    if( island[s] >= 0 && !joined[island[s]]
                        && !( limited && qMaxVias > 0 && wayVias[s] + viasToPad( s, island[s] ) > qMaxVias )
                        && !( limited && qDetour > 0 && wayLen[s] + copperTo( s ) > mostBetween( wayPad[s], padOf[s] ) ) )
                    {
                        const float extra = onCopperVia * viasToPad( s, island[s] );

                        if( extra <= 0 && g[s] < endCost )
                        {
                            endState = s;
                            break;
                        }

                        if( g[s] + extra < endCost )
                        {
                            endCost = g[s] + extra;
                            endState = s;
                        }
                    }

                    const int    l = (int) ( s / wc );
                    const size_t i = s % wc;
                    const int    x = (int) ( i % wx ), y = (int) ( i / wx );

                    const size_t gi = (size_t) ( y + y0 ) * grid.nx + ( x + x0 );
                    aJob.looked[gi / 64] |= uint64_t( 1 ) << ( gi % 64 );

                    // a cell on the window's edge taken before the end: a way past the edge may cost less
                    if( ( x == 0 && x0 > 0 ) || ( y == 0 && y0 > 0 ) || ( x == wx - 1 && x1 < grid.nx - 1 )
                        || ( y == wy - 1 && y1 < grid.ny - 1 ) )
                    {
                        aJob.cut = true;
                    }

                    for( int d = 0; d < 8; ++d )
                    {
                        const int nx = x + DX[d], ny = y + DY[d];

                        if( nx < 0 || ny < 0 || nx >= wx || ny >= wy )
                            continue;

                        const size_t n = (size_t) l * wc + (size_t) ny * wx + nx;
                        const size_t k = global( n );

                        if( own[k] != 0 && own[k] != me )
                            continue;

                        if( !foci.empty() && island[n] < 0 && !inBound( nx, ny ) )
                            continue;

                        if( limited && island[n] < 0 && !withinLength( wayLen[s] + STEP[d], nx, ny, wayPad[s] ) )
                            continue;

                        const float c = g[s] + STEP[d] * ( 1.f + history[k] ) * ( 1.f + aPresent * claimT[k] );

                        if( c < g[n] )
                        {
                            g[n] = c;
                            prev[n] = (int32_t) s;
                            open.push( c + h( n ), (uint32_t) n );

                            if( limited )
                            {
                                wayLen[n] = wayLen[s] + STEP[d];
                                wayPad[n] = wayPad[s];
                                wayVias[n] = wayVias[s];
                            }
                        }
                    }

                    if( !vias )
                        continue;

                    if( ( ownV[gi] != 0 && ownV[gi] != me ) || viaNear[i] || ( limited && qMaxVias > 0 && wayVias[s] + 1 > qMaxVias ) )
                        continue;

                    int share = 0;

                    for( int m = 0; m < L; ++m )
                        share += claimV[(size_t) m * cells + gi];

                    for( int m = 0; m < L; ++m )
                    {
                        if( m == l )
                            continue;

                        const size_t n = (size_t) m * wc + i;
                        const size_t k = (size_t) m * cells + gi;

                        if( own[k] != 0 && own[k] != me )
                            continue;

                        const float c = g[s] + viaCost * aJob.viaPenalty * ( 1.f + historyVia[gi] ) * ( 1.f + viaShare * aPresent * share );

                        if( c < g[n] )
                        {
                            g[n] = c;
                            prev[n] = (int32_t) s;
                            open.push( c + h( n ), (uint32_t) n );

                            if( limited )
                            {
                                wayLen[n] = wayLen[s];
                                wayPad[n] = wayPad[s];
                                wayVias[n] = (int16_t) ( wayVias[s] + 1 );
                            }
                        }
                    }
                }

                reached = endState;

                if( halted )
                    break;

                if( reached < 0 && limited )
                {
                    limited = false;
                    continue;
                }

                if( reached < 0 )
                    break;

                // the path back to the tree, then the island it reached joins the tree
                path.clear();

                for( int64_t s = reached; s >= 0; s = prev[s] )
                {
                    path.push_back( global( (size_t) s ) );

                    if( tree[s] )
                        break;
                }

                std::reverse( path.begin(), path.end() );

                if( reached < 0 || !vias || attempt >= 8 )
                    break;

                std::vector<size_t> pv;

                for( size_t j = 1; j < path.size(); ++j )
                {
                    if( path[j] % cells == path[j - 1] % cells )
                        pv.push_back( local( path[j] ) % wc );
                }

                int64_t tooNear = -1;

                for( size_t u = 0; u < pv.size() && tooNear < 0; ++u )
                {
                    for( size_t v = u + 1; v < pv.size(); ++v )
                    {
                        const int ddx = (int) ( pv[u] % wx ) - (int) ( pv[v] % wx );
                        const int ddy = (int) ( pv[u] / wx ) - (int) ( pv[v] / wx );

                        if( pv[u] != pv[v] && (int64_t) ddx * ddx + (int64_t) ddy * ddy <= (int64_t) viaGap * viaGap )
                        {
                            tooNear = (int64_t) pv[u];
                            break;
                        }
                    }
                }

                if( tooNear < 0 )
                    break;

                const int     vx = (int) ( tooNear % wx ), vy = (int) ( tooNear / wx );
                const uint8_t keep = viaNear[tooNear];

                for( const auto& [dx, dy] : disc( aJob.probe.viaDrill + h2h + slack ) )
                {
                    if( vx + dx >= 0 && vy + dy >= 0 && vx + dx < wx && vy + dy < wy )
                        viaNear[(size_t) ( vy + dy ) * wx + vx + dx] = 1;
                }

                viaNear[tooNear] = keep;
            }

            if( reached < 0 )
            {
                all = false;
                break;
            }

            if( qMaxVias > 0 || qDetour > 0 )
            {
                int    pathVias = 0;
                double steps = 0;

                for( size_t j = 1; j < path.size(); ++j )
                {
                    const size_t a = path[j - 1] % cells, b = path[j] % cells;

                    if( a == b )
                        pathVias++;
                    else
                        steps += std::hypot( (double) (int) ( b % grid.nx ) - (int) ( a % grid.nx ),
                                             (double) (int) ( b / grid.nx ) - (int) ( a / grid.nx ) );
                }

                const int16_t from = island[local( path.front() )];
                const int     onWay = pathVias + viasToPad( local( path.front() ), from >= 0 ? from : 0 )
                                      + viasToPad( (size_t) reached, island[reached] );
                const size_t  a = path.front() % cells, b = path.back() % cells;
                const double  straight = std::hypot( (double) (int) ( b % grid.nx ) - (int) ( a % grid.nx ),
                                                     (double) (int) ( b / grid.nx ) - (int) ( a / grid.nx ) );
                const bool    viasOver = qMaxVias > 0 && onWay > qMaxVias;
                aJob.wayViasMost = std::max( aJob.wayViasMost, onWay );

                // with the copper between the path's ends and their pads, when those are known
                double most = qDetour * straight + qSlack;

                if( const size_t s = local( path.front() ); !padOf.empty() && padOf[s] >= 0 && padOf[reached] >= 0 )
                {
                    steps += copperTo( s ) + copperTo( (size_t) reached );
                    most = mostBetween( padOf[s], padOf[reached] );
                }

                const bool lengthOver = qDetour > 0 && steps > most;

                if( viasOver || lengthOver )
                {
                    aJob.over++;
                    aJob.overVias |= viasOver;
                    aJob.overLength |= lengthOver;

                    const double cellMm = pcbIUScale.IUTomm( grid.cell );
                    const double mostMm = qDetour > 0 ? most * cellMm : 0;

                    if( aJob.overWorst.is_null() || steps * cellMm - mostMm > aJob.overWorst.value( "length_mm", 0.0 ) - aJob.overWorst.value( "most_mm", 0.0 )
                        || onWay > aJob.overWorst.value( "vias", 0 ) )
                    {
                        aJob.overWorst = { { "vias", onWay }, { "length_mm", std::round( steps * cellMm * 100 ) / 100 },
                                           { "most_mm", qDetour > 0 ? nlohmann::json( std::round( mostMm * 100 ) / 100 ) : nlohmann::json() } };
                    }
                }
            }

            // new copper: the path off the islands' copper, and its vias
            for( size_t j = 0; j < path.size(); ++j )
            {
                tree[local( path[j] )] = 1;

                if( island[local( path[j] )] < 0 )
                    aJob.trackStates.push_back( path[j] );

                if( j > 0 && path[j] % cells == path[j - 1] % cells )
                {
                    aJob.viaCells.push_back( path[j] % cells );

                    const size_t li = local( path[j] ) % wc;

                    if( !layerChange.empty() )
                        layerChange[li] = 1;
                    const int    vx = (int) ( li % wx ), vy = (int) ( li / wx );

                    for( const auto& [dx, dy] : disc( aJob.probe.viaDrill + h2h + slack ) )
                    {
                        if( vx + dx >= 0 && vy + dy >= 0 && vx + dx < wx && vy + dy < wy )
                            viaNear[(size_t) ( vy + dy ) * wx + vx + dx] = 1;
                    }
                }
            }

            const int16_t reachedIsland = island[reached];
            joined[reachedIsland] = 1;
            aJob.joined++;

            for( size_t s = 0; s < wc * L; ++s )
            {
                if( island[s] == reachedIsland )
                    tree[s] = 1;
            }

            aJob.paths.push_back( std::move( path ) );

            if( work > workCap )
            {
                all = aJob.joined == (int) aJob.islands.size();
                break;
            }
        }

        // the net whole: its pads paired as the gate pairs them (a shortest tree over their places), each
        // pair of two islands judged by the fewest vias on the net's copper between them; a way through
        // several new paths is one way
        if( all && qMaxVias > 0 && aJob.joined == (int) aJob.islands.size() && aJob.islands.size() > 1 )
        {
            if( aJob.padReach.empty() )
            {
                std::shared_ptr<CN_CONNECTIVITY_ALGO> algo = conn->GetConnectivityAlgo();

                for( size_t k = 0; algo && k < aJob.islands.size(); ++k )
                {
                    const std::vector<BOARD_CONNECTED_ITEM*>& items = aJob.islands[k];
                    std::map<const BOARD_CONNECTED_ITEM*, size_t> idOf;

                    for( size_t i = 0; i < items.size(); ++i )
                        idOf[items[i]] = i;

                    std::vector<std::vector<size_t>> next( items.size() );

                    for( size_t i = 0; i < items.size(); ++i )
                    {
                        if( !algo->ItemExists( items[i] ) )
                            continue;

                        for( CN_ITEM* cn : algo->ItemEntry( items[i] ).GetItems() )
                        {
                            for( CN_ITEM* other : cn->ConnectedItems() )
                            {
                                auto it = other->Valid() ? idOf.find( other->Parent() ) : idOf.end();

                                if( it != idOf.end() && it->second != i )
                                    next[i].push_back( it->second );
                            }
                        }
                    }

                    for( size_t p = 0; p < items.size(); ++p )
                    {
                        if( items[p]->Type() != PCB_PAD_T )
                            continue;

                        std::vector<int>   vias( items.size(), std::numeric_limits<int>::max() );
                        std::deque<size_t> todo{ p };
                        vias[p] = 0;

                        while( !todo.empty() )
                        {
                            const size_t i = todo.front();
                            todo.pop_front();

                            // a way through another pad is two legs, each judged from its pad
                            if( i != p && items[i]->Type() == PCB_PAD_T )
                                continue;

                            for( size_t n : next[i] )
                            {
                                const int v = vias[i] + ( items[n]->Type() == PCB_VIA_T ? 1 : 0 );

                                if( v < vias[n] )
                                {
                                    vias[n] = v;

                                    if( v == vias[i] )
                                        todo.push_front( n );
                                    else
                                        todo.push_back( n );
                                }
                            }
                        }

                        JOB::PAD_REACH reach{ items[p]->GetPosition(), (int) k, {} };

                        for( size_t i = 0; i < items.size(); ++i )
                        {
                            if( vias[i] == std::numeric_limits<int>::max() )
                                continue;

                            if( items[i]->Type() == PCB_TRACE_T || items[i]->Type() == PCB_ARC_T )
                            {
                                reach.anchors.push_back( { static_cast<PCB_TRACK*>( items[i] )->GetStart(), vias[i] } );
                                reach.anchors.push_back( { static_cast<PCB_TRACK*>( items[i] )->GetEnd(), vias[i] } );
                            }
                            else if( items[i]->Type() != PCB_ZONE_T )
                            {
                                reach.anchors.push_back( { items[i]->GetPosition(), vias[i] } );
                            }
                        }

                        aJob.padReach.push_back( std::move( reach ) );
                    }
                }
            }

            // a point of an island's copper as the window's states of that island there
            auto statesAt = [&]( const VECTOR2I& aAt, int aIsland, auto&& aEach )
            {
                const int x = ( aAt.x - grid.origin.x ) / grid.cell - x0, y = ( aAt.y - grid.origin.y ) / grid.cell - y0;

                if( x < 0 || y < 0 || x >= wx || y >= wy )
                    return;

                for( int l = 0; l < L; ++l )
                {
                    const size_t st = (size_t) l * wc + (size_t) y * wx + x;

                    if( island[st] == (int16_t) aIsland && tree[st] )
                        aEach( st );
                }
            };

            const std::vector<JOB::PAD_REACH>& ends = aJob.padReach;
            std::vector<int16_t> dist( wc * L, NO_WAY );
            std::vector<size_t>  touched;
            std::vector<uint8_t> isPad( wc * L, 0 );

            for( size_t st : padStates )
                isPad[st] = 1;

            auto viasBetween = [&]( const JOB::PAD_REACH& aFrom, const JOB::PAD_REACH& aTo ) -> int
            {
                for( size_t st : touched )
                    dist[st] = NO_WAY;

                touched.clear();
                std::deque<size_t> todo;

                auto seed = [&]( size_t aS, int16_t aVias )
                {
                    if( tree[aS] && dist[aS] > aVias )
                    {
                        if( dist[aS] == NO_WAY )
                            touched.push_back( aS );

                        dist[aS] = aVias;
                        todo.push_back( aS );
                    }
                };

                for( const auto& [at, v] : aFrom.anchors )
                    statesAt( at, aFrom.island, [&]( size_t aS ) { seed( aS, (int16_t) v ); } );

                // the way ends at its pad: no new leg from there back into it
                std::vector<std::pair<size_t, uint8_t>> toPad;
                statesAt( aTo.at, aTo.island, [&]( size_t aS ) { toPad.emplace_back( aS, isPad[aS] ); } );

                for( const auto& [st, was] : toPad )
                    isPad[st] = 0;

                while( !todo.empty() )
                {
                    const size_t  st = todo.front();
                    todo.pop_front();
                    const int     l = (int) ( st / wc );
                    const size_t  i = st % wc;
                    const int     x = (int) ( i % wx ), y = (int) ( i / wx );
                    // past a pad the way is a new leg
                    const int16_t base = isPad[st] ? 0 : dist[st];

                    auto step = [&]( size_t aN, int16_t aVias, bool aFront )
                    {
                        if( !tree[aN] || dist[aN] <= aVias )
                            return;

                        if( dist[aN] == NO_WAY )
                            touched.push_back( aN );

                        dist[aN] = aVias;

                        if( aFront )
                            todo.push_front( aN );
                        else
                            todo.push_back( aN );
                    };

                    for( int d = 0; d < 8; ++d )
                    {
                        const int nx = x + DX[d], ny = y + DY[d];

                        if( nx >= 0 && ny >= 0 && nx < wx && ny < wy )
                            step( (size_t) l * wc + (size_t) ny * wx + nx, base, true );
                    }

                    if( layerChange[i] )
                    {
                        for( int m = 0; m < L; ++m )
                        {
                            if( m != l )
                                step( (size_t) m * wc + i, (int16_t) ( base + 1 ), false );
                        }
                    }
                }

                for( const auto& [st, was] : toPad )
                    isPad[st] = was;

                int most = NO_WAY;

                for( const auto& [at, v] : aTo.anchors )
                {
                    statesAt( at, aTo.island, [&]( size_t aS )
                              {
                                  if( dist[aS] != NO_WAY )
                                      most = std::min( most, dist[aS] + v );
                              } );
                }

                return most;
            };

            std::vector<bool>   in( ends.size(), false );
            std::vector<double> nearSpot( ends.size(), std::numeric_limits<double>::max() );
            std::vector<size_t> nearOf( ends.size(), 0 );

            if( !ends.empty() )
                nearSpot[0] = 0;

            for( size_t n = 0; n < ends.size(); ++n )
            {
                size_t u = SIZE_MAX;

                for( size_t i = 0; i < ends.size(); ++i )
                {
                    if( !in[i] && ( u == SIZE_MAX || nearSpot[i] < nearSpot[u] ) )
                        u = i;
                }

                in[u] = true;

                if( n > 0 && ends[u].island != ends[nearOf[u]].island )
                {
                    const int v = viasBetween( ends[nearOf[u]], ends[u] );

                    if( v != NO_WAY )
                    {
                        aJob.wayViasMost = std::max( aJob.wayViasMost, v );

                        if( v > qMaxVias )
                        {
                            aJob.over++;
                            aJob.overVias = true;

                            if( aJob.overWorst.is_null() || v > aJob.overWorst.value( "vias", 0 ) )
                                aJob.overWorst = { { "vias", v }, { "length_mm", nlohmann::json() }, { "most_mm", nlohmann::json() } };
                        }
                    }
                }

                for( size_t i = 0; i < ends.size(); ++i )
                {
                    const double d = ( VECTOR2D( ends[i].at ) - VECTOR2D( ends[u].at ) ).EuclideanNorm();

                    if( !in[i] && d < nearSpot[i] )
                        nearSpot[i] = d, nearOf[i] = u;
                }
            }
        }

        return all;
    };

    const int maxRounds = aArgs.value( "rounds", 40 );
    // rounds with no better solution than the best before they end (0: never)
    const int patience = aArgs.value( "patience", 0 );
    float     present = (float) aArgs.value( "present", 0.5 );
    const float presentGrowth = (float) aArgs.value( "present_growth", 1.6 );
    // capped: beyond it a cell step of 1 is lost in a float cost and the search stops telling ways apart
    const float presentMax = (float) aArgs.value( "present_max", 1000.0 );

    if( warmUsed )
        present = std::clamp( warmPresent, present, presentMax );
    const float historyStep = (float) aArgs.value( "history", 1.0 );
    // every net each round, so one in the way of another moves too; else only the nets that share
    const std::string rerouteMode = aArgs.value( "reroute", std::string( "all" ) );
    const bool  rerouteAll = rerouteMode != "sharing";
    // "all" passes a net by whose path costs no more than when it was routed and in whose search window
    // no copper was taken away since: its search would find the same way
    const bool  skipUnchanged = rerouteMode == "all";

    nlohmann::json rounds = nlohmann::json::array();
    bool           converged = false;
    bool           stopped = false;
    int            round = 0;
    size_t         lastShared = 0;

    // the best round seen (fewest nets unjoined, then fewest cells shared plus its paths' length, a millimetre
    // as one cell, so a long way round a neighbour's pads for a cell less loses): the answer when none converges
    struct KEPT
    {
        std::vector<std::vector<size_t>> paths;
        std::vector<size_t>              trackStates, viaCells;
        int                              joined = 0;
        bool                             wide = false;
    };

    std::vector<KEPT>             best;
    std::pair<size_t, double>     bestScore{ SIZE_MAX, 0.0 };

    auto lengthMm = [&]()
    {
        double cellSteps = 0;

        for( const JOB& job : jobs )
        {
            for( const std::vector<size_t>& p : job.paths )
            {
                for( size_t i = 1; i < p.size(); ++i )
                {
                    if( p[i] / cells != p[i - 1] / cells )
                        continue;

                    const size_t a = p[i - 1] % cells, b = p[i] % cells;
                    cellSteps += std::hypot( (double) (int) ( b % grid.nx ) - (int) ( a % grid.nx ),
                                             (double) (int) ( b / grid.nx ) - (int) ( a / grid.nx ) );
                }
            }
        }

        return pcbIUScale.IUTomm( grid.cell ) * cellSteps;
    };
    int                           bestRound = -1;
    bool                          stalled = false;
    bool                          impatient = false;

    // per route a step; where copper was taken away (a cell) and history raised (a state), the step it happened
    uint32_t              step = 0, lastRelease = 0, lastRaise = 0;
    std::vector<uint32_t> released( cells, 0 ), raised( history.size(), 0 ), raisedVia( historyVia.size(), 0 );
    int                   claimReach = 0;

    for( size_t c = 0; c < C; ++c )
        claimReach = std::max( { claimReach, classes[c].width, classes[c].viaDia, classes[c].viaDrill } );

    for( const JOB& job : jobs )
        claimReach = std::max( { claimReach, job.probe.width, job.probe.viaDia, job.probe.viaDrill } );

    claimReach = ( claimReach + *std::max_element( classClearance.begin(), classClearance.end() ) + std::max( holeClr, h2h )
                   + slack ) / grid.cell + 2;

    auto statesOf = [&]( const JOB& aJob )
    {
        std::vector<size_t> out( aJob.trackStates );

        for( const std::vector<size_t>& p : aJob.paths )
            out.insert( out.end(), p.begin(), p.end() );

        return out;
    };

    // the net's last searches went on from a cell a claim at this one reaches, or from one beside such a cell
    auto lookedNear = [&]( const JOB& aJob, int aX, int aY )
    {
        const int reach = claimReach + 1;
        const int xa = std::max( 0, aX - reach ), xb = std::min( grid.nx - 1, aX + reach );

        for( int y = std::max( 0, aY - reach ); y <= std::min( grid.ny - 1, aY + reach ); ++y )
        {
            const size_t from = (size_t) y * grid.nx + xa, to = (size_t) y * grid.nx + xb;

            for( size_t w = from / 64; w <= to / 64; ++w )
            {
                uint64_t bits = aJob.looked[w];

                if( w == from / 64 )
                    bits &= ~uint64_t( 0 ) << ( from % 64 );

                if( w == to / 64 )
                    bits &= ~uint64_t( 0 ) >> ( 63 - to % 64 );

                if( bits )
                    return true;
            }
        }

        return false;
    };

    auto unchanged = [&]( const JOB& aJob )
    {
        if( !aJob.routedAt || aJob.over || aJob.joined < (int) aJob.islands.size() || conflicts( aJob, nullptr, nullptr ) )
            return false;

        if( lastRaise > aJob.routedAt )
        {
            for( size_t k : statesOf( aJob ) )
            {
                if( raised[k] > aJob.routedAt )
                    return false;
            }

            for( size_t i : aJob.viaCells )
            {
                if( raisedVia[i] > aJob.routedAt )
                    return false;
            }
        }

        if( lastRelease <= aJob.routedAt )
            return true;

        int x0 = 0, y0 = 0, x1 = grid.nx - 1, y1 = grid.ny - 1;

        if( !aJob.wide )
        {
            x0 = std::max( 0, ( aJob.box.GetLeft() - grid.origin.x ) / grid.cell - margin - claimReach );
            y0 = std::max( 0, ( aJob.box.GetTop() - grid.origin.y ) / grid.cell - margin - claimReach );
            x1 = std::min( grid.nx - 1, ( aJob.box.GetRight() - grid.origin.x ) / grid.cell + margin + claimReach );
            y1 = std::min( grid.ny - 1, ( aJob.box.GetBottom() - grid.origin.y ) / grid.cell + margin + claimReach );
        }

        for( int y = y0; y <= y1; ++y )
        {
            const uint32_t* row = released.data() + (size_t) y * grid.nx;

            for( int x = x0; x <= x1; ++x )
            {
                // cheaper only where its searches never looked: they would go the same way
                if( row[x] > aJob.routedAt && lookedNear( aJob, x, y ) )
                    return false;
            }
        }

        return true;
    };

    int  routedLast = 0;
    double         slowestMs = 0;
    nlohmann::json slowest;
    auto roundStarted = std::chrono::steady_clock::now();

    // the first round: every net alone in its window, the whole board where the window is too small
    for( size_t j = 0; j < jobs.size() && !stopped; ++j )
    {
        JOB& job = jobs[j];

        if( !KopenapiJobStep( "round 0", (int) j, (int) jobs.size(), str( UnescapeString( board->FindNet( job.net )->GetNetname() ) ),
                              { { "work_m", work / 1e6 } } ) )
        {
            stopped = true;
            break;
        }

        KopenapiCompute(
                [&]()
                {
                    // a net with no way within the limits in its window looks past it before it takes one over them
                    if( ( !route( job, 0.f ) || job.over ) && !job.wide && work <= workCap && !halted )
                    {
                        job.wide = true;
                        route( job, 0.f );
                    }

                    claim( job, 1 );
                } );

        stopped = halted;
        job.overAlways = job.over > 0;
        job.routedAt = ++step;
        routedLast++;
    }

    // stop_blind: an island with no cell a track centre of its net may take is never joined at this width
    const bool blind = aArgs.value( "stop_blind", false )
                       && std::any_of( jobs.begin(), jobs.end(), []( const JOB& aJob ) { return !aJob.noCells.empty(); } );

    // stop_refused: a net not joined while no other net costs it anything is joined in no later round (the others
    // only make its ways dearer), one over the limits then and in every round until its vias are as dear as they
    // get stays over them
    const bool           stopRefused = aArgs.contains( "stop_refused" );
    const nlohmann::json refusal = aArgs.value( "stop_refused", nlohmann::json::object() );
    const NETINFO_ITEM*  refusalNet = stopRefused ? KopenapiFindNet( board, refusal.value( "net", std::string() ) ) : nullptr;
    const int            refusalOthers = refusal.value( "others", 0 );
    const bool           narrower = widthMode == "opt" && !widthsAsMin;   // the nets may still be solved narrower
    constexpr int        OVER_ROUNDS = 6;                                 // viaPenalty doubles each round, 64 at most

    auto refusedOver = [&]()
    {
        int  over = 0;
        bool own = false;

        for( const JOB& job : jobs )
        {
            over += job.overAlways;
            own |= job.overAlways && refusalNet && job.net == refusalNet->GetNetCode();
        }

        return own || over > ( narrower ? 0 : refusalOthers );
    };

    const bool    apart = stopRefused && !stopped && !blind && work <= workCap
                       && std::any_of( jobs.begin(), jobs.end(), []( const JOB& aJob ) { return aJob.joined < (int) aJob.islands.size(); } );
    bool          overRefused = false;

    for( ; round <= maxRounds && work <= workCap && !stopped && !blind && !apart; ++round )
    {
        size_t shared = 0, nets = 0, overNets = 0;

        // a net with a path over the limits looks again past its window (the length bound keeps the search
        // near), its vias dearer when they were the fault
        for( JOB& job : jobs )
        {
            // a net still sharing whose search reached its window's edge: the way round may lie past it
            if( job.conflicts && job.cut )
                job.wide = true;

            if( !job.over )
                continue;

            overNets++;
            job.wide = true;

            if( job.overVias )
                job.viaPenalty = std::min( job.viaPenalty * 2.f, 64.f );
        }

        for( JOB& job : jobs )
        {
            std::vector<size_t> t, v;
            job.conflicts = conflicts( job, &t, &v );

            if( !job.conflicts )
                continue;

            shared += job.conflicts;
            nets++;

            for( size_t k : t )
            {
                history[k] += historyStep;
                raised[k] = step + 1;
            }

            for( size_t i : v )
            {
                historyVia[i] += historyStep;
                raisedVia[i] = step + 1;
            }

            if( !t.empty() || !v.empty() )
                lastRaise = step + 1;
        }

        size_t unjoined = 0;

        for( const JOB& job : jobs )
            unjoined += job.joined < (int) job.islands.size();

        const double length = lengthMm();

        rounds.push_back( { { "round", round }, { "nets_sharing", nets }, { "cells_shared", shared }, { "nets_unjoined", unjoined },
                            { "nets_over_limits", overNets }, { "nets_routed", routedLast },
                            { "ms", std::round( std::chrono::duration<double, std::milli>( std::chrono::steady_clock::now() - roundStarted ).count() ) },
                            { "slowest", slowest },
                            { "length_mm", std::round( length * 1000 ) / 1000 }, { "work_m", work / 1e6 } } );
        routedLast = 0;
        slowestMs = 0;
        slowest = nlohmann::json();
        roundStarted = std::chrono::steady_clock::now();

        if( std::make_pair( unjoined + overNets, shared + length ) < bestScore )
        {
            bestScore = { unjoined + overNets, shared + length };
            bestRound = round;
            best.clear();

            for( const JOB& job : jobs )
                best.push_back( { job.paths, job.trackStates, job.viaCells, job.joined, job.wide } );
        }

        if( !nets && !overNets )
        {
            converged = unjoined == 0;
            break;
        }

        // nothing shared, the vias of every net over the limits as dear as they get, and no better for
        // a few rounds: the paths left over the limits stay so
        const bool escalating = std::any_of( jobs.begin(), jobs.end(), []( const JOB& aJob )
                                             { return aJob.over && aJob.overVias && aJob.viaPenalty < 64.f; } );

        if( !nets && !escalating && round - bestRound >= 3 )
        {
            stalled = true;
            break;
        }

        if( stopRefused && round >= OVER_ROUNDS && refusedOver() )
        {
            overRefused = true;
            break;
        }

        if( patience > 0 && bestRound >= 0 && round - bestRound >= patience )
        {
            impatient = true;
            break;
        }

        if( round == maxRounds )
            break;

        lastShared = shared;
        int done = 0;
        const int todo = rerouteAll ? (int) jobs.size() : (int) nets;

        for( JOB& job : jobs )
        {
            if( !job.conflicts && !job.over && !rerouteAll )
                continue;

            if( skipUnchanged && unchanged( job ) )
                continue;

            if( !KopenapiJobStep( "round " + std::to_string( round + 1 ), done++, todo,
                                  str( UnescapeString( board->FindNet( job.net )->GetNetname() ) ),
                                  { { "cells_shared", lastShared }, { "work_m", work / 1e6 } } ) )
            {
                stopped = true;
                break;
            }

            std::vector<size_t> before = statesOf( job ), viasBefore = job.viaCells;
            double       netMs = 0;
            const double workBefore = work;
            const int    searchesBefore = searches;

            KopenapiCompute(
                    [&]()
                    {
                        claim( job, -1 );
                        const auto netStarted = std::chrono::steady_clock::now();
                        route( job, present );
                        netMs = std::chrono::duration<double, std::milli>( std::chrono::steady_clock::now() - netStarted ).count();
                        claim( job, 1 );
                    } );

            stopped = halted;
            job.overAlways = job.overAlways && job.over > 0;

            if( netMs > slowestMs )
            {
                slowestMs = netMs;
                slowest = { { "net", str( UnescapeString( board->FindNet( job.net )->GetNetname() ) ) }, { "ms", std::round( netMs ) },
                            { "work_m", std::round( ( work - workBefore ) / 1e3 ) / 1e3 }, { "wide", job.wide }, { "over", job.over },
                            { "islands", job.islands.size() }, { "searches", searches - searchesBefore },
                            { "sharing", job.conflicts } };
            }

            job.routedAt = ++step;
            routedLast++;

            // the cells this net's copper left: other nets' searches there may find a better way now
            const std::vector<size_t>        after = statesOf( job );
            const std::unordered_set<size_t> now( after.begin(), after.end() ), nowVias( job.viaCells.begin(), job.viaCells.end() );

            for( size_t k : before )
            {
                if( !now.count( k ) )
                {
                    released[k % cells] = step;
                    lastRelease = step;
                }
            }

            for( size_t i : viasBefore )
            {
                if( !nowVias.count( i ) )
                {
                    released[i] = step;
                    lastRelease = step;
                }
            }
        }

        // finite: an infinite factor times a free cell's zero claim is NaN, and no step would be taken
        present = std::min( present * presentGrowth, presentMax );
    }

    const int lastRound = rounds.empty() ? -1 : rounds.back().value( "round", -1 );

    if( !warmKey.empty() )
    {
        std::lock_guard<std::mutex> lock( s_jointWarmMutex );
        s_jointWarm = { warmKey, grid.origin, grid.cell, grid.nx, grid.ny, L, history, historyVia, present };
    }

    if( !converged && bestRound >= 0 && bestRound != lastRound && best.size() == jobs.size() )
    {
        for( size_t j = 0; j < jobs.size(); ++j )
        {
            claim( jobs[j], -1 );
            jobs[j].paths = std::move( best[j].paths );
            jobs[j].trackStates = std::move( best[j].trackStates );
            jobs[j].viaCells = std::move( best[j].viaCells );
            jobs[j].joined = best[j].joined;
            jobs[j].wide = best[j].wide;
            claim( jobs[j], 1 );
        }
    }

    // a net no other net shares with: each staircase of a path on one layer pulled into one straight and
    // one diagonal leg, over cells the net may take and no other net's claim keeps it out of (the legs
    // run through cell centres, so the claims stay exact)
    auto pull = [&]( JOB& aJob )
    {
        const std::vector<uint16_t>& own = ownTrack[aJob.cls];
        const std::vector<uint8_t>&  claimT = claimTrack[aJob.cls];
        const uint16_t               me = (uint16_t) aJob.net;
        const std::set<size_t>       before( aJob.trackStates.begin(), aJob.trackStates.end() );
        std::set<size_t>             onPath;

        for( const std::vector<size_t>& p : aJob.paths )
            onPath.insert( p.begin(), p.end() );

        auto free = [&]( size_t k ) { return onPath.count( k ) || ( ( own[k] == 0 || own[k] == me ) && claimT[k] == 0 ); };

        auto legs = [&]( size_t aFrom, size_t aTo, bool aDiagonalFirst, std::vector<size_t>& aOut )
        {
            const size_t base = aFrom / cells * cells;
            int          x = (int) ( aFrom % cells % grid.nx ), y = (int) ( aFrom % cells / grid.nx );
            const int    tx = (int) ( aTo % cells % grid.nx ), ty = (int) ( aTo % cells / grid.nx );
            const int    ax = std::abs( tx - x ), ay = std::abs( ty - y );
            const int    sx = tx > x ? 1 : tx < x ? -1 : 0, sy = ty > y ? 1 : ty < y ? -1 : 0;
            const int    diagonal = std::min( ax, ay ), straight = std::max( ax, ay ) - diagonal;
            const int    lx = ax > ay ? sx : 0, ly = ax > ay ? 0 : sy;

            aOut.clear();

            auto run = [&]( int aSteps, int aDx, int aDy )
            {
                for( int s = 0; s < aSteps; ++s )
                {
                    x += aDx;
                    y += aDy;
                    const size_t k = base + (size_t) y * grid.nx + x;

                    if( !free( k ) )
                        return false;

                    aOut.push_back( k );
                }

                return true;
            };

            return aDiagonalFirst ? run( diagonal, sx, sy ) && run( straight, lx, ly ) : run( straight, lx, ly ) && run( diagonal, sx, sy );
        };

        constexpr int       misses = 16;
        std::vector<size_t> leg, best;

        // the points other paths of the net start or end on: a path pulled tight still runs through them
        std::set<size_t> anchors;

        for( const std::vector<size_t>& p : aJob.paths )
        {
            if( !p.empty() )
                anchors.insert( { p.front(), p.back() } );
        }

        for( int pass = 0; pass < 2; ++pass )
        for( std::vector<size_t>& p : aJob.paths )
        {
            if( p.size() < 3 )
                continue;

            std::vector<size_t> out = { p[0] };

            for( size_t a = 0; a + 1 < p.size(); )
            {
                size_t end = a;

                while( end + 1 < p.size() && p[end + 1] / cells == p[a] / cells )
                {
                    ++end;

                    if( anchors.count( p[end] ) )
                        break;
                }

                size_t to = a + 1;
                best = { p[a + 1] };

                for( size_t b = a + 2, miss = 0; b <= end && (int) miss < misses; ++b )
                {
                    if( legs( p[a], p[b], true, leg ) || legs( p[a], p[b], false, leg ) )
                        to = b, best = leg, miss = 0;
                    else
                        miss++;
                }

                out.insert( out.end(), best.begin(), best.end() );
                a = to;
            }

            p = std::move( out );
        }

        aJob.trackStates.clear();

        for( const std::vector<size_t>& p : aJob.paths )
        {
            for( size_t k : p )
            {
                if( before.count( k ) || !onPath.count( k ) )
                    aJob.trackStates.push_back( k );
            }
        }
    };

    if( aArgs.value( "pull", true ) )
    {
        for( JOB& job : jobs )
        {
            if( conflicts( job, nullptr, nullptr ) )
                continue;

            claim( job, -1 );
            pull( job );
            claim( job, 1 );
        }
    }

    // the paths as the single oracle gives them: corners where the step changes, a via where the layer does
    auto points = [&]( const JOB& aJob, const std::vector<size_t>& aPath )
    {
        nlohmann::json pts = nlohmann::json::array();
        int64_t        lastDx = 9, lastDy = 9;

        // an end at an exact exit: the stub to the pad's centre along its axis
        auto stub = [&]( size_t aState, bool aFirst )
        {
            auto it = aJob.exitEnds.find( aState );

            if( it == aJob.exitEnds.end() )
                return;

            const std::string layer = str( board->GetLayerName( layers[(int) ( aState / cells )] ) );
            const VECTOR2I    order[2] = { aFirst ? it->second.first : it->second.second, aFirst ? it->second.second : it->second.first };

            for( const VECTOR2I& at : order )
            {
                if( pts.size() && pts.back()["at"] == nlohmann::json( { pcbIUScale.IUTomm( at.x ), pcbIUScale.IUTomm( at.y ) } ) )
                    continue;

                pts.push_back( { { "at", { pcbIUScale.IUTomm( at.x ), pcbIUScale.IUTomm( at.y ) } }, { "layer", layer } } );
            }
        };

        if( !aPath.empty() )
            stub( aPath.front(), true );

        for( size_t j = 0; j < aPath.size(); ++j )
        {
            const size_t i = aPath[j] % cells;
            const int    l = (int) ( aPath[j] / cells );
            const VECTOR2I at = grid.Centre( (int) ( i % grid.nx ), (int) ( i / grid.nx ) );
            bool         keep = j == 0 || j + 1 == aPath.size();

            if( j > 0 && j + 1 < aPath.size() )
            {
                const size_t a = aPath[j - 1], b = aPath[j + 1];
                const int64_t dx = (int64_t) ( b % cells % grid.nx ) - (int64_t) ( i % grid.nx );
                const int64_t dy = (int64_t) ( b % cells / grid.nx ) - (int64_t) ( i / grid.nx );
                keep = dx != lastDx || dy != lastDy || a / cells != aPath[j] / cells || b / cells != aPath[j] / cells;
                lastDx = dx;
                lastDy = dy;
            }

            if( keep )
            {
                pts.push_back( { { "at", { pcbIUScale.IUTomm( at.x ), pcbIUScale.IUTomm( at.y ) } },
                                 { "layer", str( board->GetLayerName( layers[l] ) ) } } );
            }
        }

        if( !aPath.empty() )
            stub( aPath.back(), false );

        return pts;
    };

    const double   negotiateMs = std::chrono::duration<double, std::milli>( std::chrono::steady_clock::now() - started ).count() - buildMs;
    nlohmann::json nets = nlohmann::json::array();
    size_t         unjoined = 0, sharing = 0, overLimits = 0;

    for( JOB& job : jobs )
    {
        job.conflicts = conflicts( job, nullptr, nullptr );
        const bool whole = job.joined == (int) job.islands.size();
        unjoined += !whole;
        sharing += job.conflicts > 0;
        overLimits += job.over > 0;

        nlohmann::json n = { { "net", str( UnescapeString( board->FindNet( job.net )->GetNetname() ) ) },
                             { "islands", job.islands.size() },
                             { "joined", whole },
                             { "cells_shared", job.conflicts },
                             { "islands_outside", job.outside },
                             { "islands_without_cells", job.noCells },
                             { "paths_over_limits", job.over },
                             { "over_by", job.over ? nlohmann::json( job.overVias && job.overLength ? "both" : job.overVias ? "vias" : "length" ) : nlohmann::json() },
                             { "over_worst", job.overWorst },
                             { "way_vias_most", job.wayViasMost },
                             { "width_mm", pcbIUScale.IUTomm( job.probe.width ) },
                             { "via_mm", vias ? nlohmann::json( { pcbIUScale.IUTomm( job.probe.viaDia ), pcbIUScale.IUTomm( job.probe.viaDrill ) } )
                                              : nlohmann::json() } };

        if( ( apart && !whole ) || ( overRefused && job.overAlways ) )
            n["refused_alone"] = apart ? "unjoined" : "over_limits";

        if( aArgs.value( "paths", true ) )
        {
            nlohmann::json paths = nlohmann::json::array();

            for( const std::vector<size_t>& p : job.paths )
                paths.push_back( points( job, p ) );

            n["paths"] = paths;
        }

        nets.push_back( n );
    }

    // where nets still share: 1 mm squares by shared cells, with the nets there
    std::vector<VECTOR2I> hotAt;

    {
        std::map<std::pair<int, int>, std::pair<size_t, std::set<int>>> spots;
        const int bin = pcbIUScale.mmToIU( 1.0 );

        for( const JOB& job : jobs )
        {
            std::vector<size_t> t, v;
            conflicts( job, &t, &v );

            for( size_t k : t )
                v.push_back( k % cells );

            for( size_t i : v )
            {
                const VECTOR2I at = grid.Centre( (int) ( i % grid.nx ), (int) ( i / grid.nx ) );
                auto& spot = spots[{ at.x / bin, at.y / bin }];
                spot.first++;
                spot.second.insert( job.net );
            }
        }

        std::vector<std::pair<size_t, std::pair<int, int>>> ranked;

        for( const auto& [key, spot] : spots )
            ranked.emplace_back( spot.first, key );

        std::sort( ranked.rbegin(), ranked.rend() );
        nlohmann::json hot = nlohmann::json::array();

        for( size_t j = 0; j < ranked.size() && j < 25; ++j )
        {
            nlohmann::json netsThere = nlohmann::json::array();

            for( int n : spots[ranked[j].second].second )
                netsThere.push_back( str( UnescapeString( board->FindNet( n )->GetNetname() ) ) );

            std::sort( netsThere.begin(), netsThere.end() );   // by name: net codes follow the file
            hotAt.emplace_back( ranked[j].second.first * bin + bin / 2, ranked[j].second.second * bin + bin / 2 );
            hot.push_back( { { "at_mm", { ranked[j].second.first + 0.5, ranked[j].second.second + 0.5 } },
                             { "cells", ranked[j].first }, { "nets", netsThere } } );
        }

        out["hot"] = hot;
        out["hot_squares"] = spots.size();
    }

    out["converged"] = converged && !unjoined && !sharing && !overLimits;
    out["nets_over_limits"] = overLimits;

    if( blind )
        out["stopped_blind"] = true;

    if( apart || overRefused )
        out["stopped_refused"] = true;

    out["best_round"] = bestRound;
    out["widths_as_min"] = widthsAsMin;

    if( !warmKey.empty() )
        out["warm"] = warmUsed;

    // a proof that not all fit: a rectangle round a hot square whose boundary more nets must cross (copper
    // inside and outside, none of it on the boundary) than tracks fit along it. The room is an upper
    // bound: the optimistic grid for the narrowest track of these nets, crossings at least that track and
    // the board's least clearance apart along the boundary (on every copper layer, planes as filled)
    if( !out["converged"].get<bool>() && aArgs.value( "cuts", true ) && !hotAt.empty() )
    {
        ORACLE_PROBE thin;
        thin.width = std::numeric_limits<int>::max();

        for( const JOB& job : jobs )
            thin.width = std::min( thin.width, job.probe.width );

        const int pitch = thin.width + std::max( ds.m_MinClearance, 0 );
        std::vector<uint8_t> shut( cells * L, 0 );

        rasteriseObstacles( board, layers, grid, outline, diag, maxError, thin, 0, { OPT }, true,
                [&]( int, int aLayer, size_t aCell, uint8_t )
                {
                    if( aLayer >= 0 )
                        shut[(size_t) aLayer * cells + aCell] = 1;
                } );

        std::vector<std::vector<BOX2I>> islandBoxes( jobs.size() );

        for( size_t j = 0; j < jobs.size(); ++j )
        {
            for( const auto& isl : jobs[j].islands )
            {
                BOX2I b = isl.front()->GetBoundingBox();

                for( BOARD_CONNECTED_ITEM* item : isl )
                    b.Merge( item->GetBoundingBox() );

                islandBoxes[j].push_back( b );
            }
        }

        struct CUT
        {
            BOX2I            box;
            int              demand = 0;
            int              room = 0;
            std::vector<int> perLayer;
            std::vector<int> nets;
        };

        CUT       best;
        bool      have = false;
        const int step = pcbIUScale.mmToIU( 0.5 );
        const int maxHalf = pcbIUScale.mmToIU( aArgs.value( "cut_max_mm", 15.0 ) );

        for( const VECTOR2I& c : hotAt )
        {
            const int cx = std::clamp( ( c.x - grid.origin.x ) / grid.cell, 0, grid.nx - 1 );
            const int cy = std::clamp( ( c.y - grid.origin.y ) / grid.cell, 0, grid.ny - 1 );

            for( int hx = step; hx <= maxHalf; hx += step )
            {
                for( int hy = step; hy <= maxHalf; hy += step )
                {
                    const int x0 = std::max( 0, cx - hx / grid.cell ), x1 = std::min( grid.nx - 1, cx + hx / grid.cell );
                    const int y0 = std::max( 0, cy - hy / grid.cell ), y1 = std::min( grid.ny - 1, cy + hy / grid.cell );

                    if( x1 - x0 < 2 || y1 - y0 < 2 )
                        continue;

                    const VECTOR2I a = grid.Centre( x0, y0 ), b = grid.Centre( x1, y1 );
                    const BOX2I    box( a, VECTOR2I( b.x - a.x, b.y - a.y ) );
                    CUT            cut;
                    cut.box = box;

                    for( size_t j = 0; j < jobs.size(); ++j )
                    {
                        bool in = false, outside = false, across = false;

                        for( const BOX2I& ib : islandBoxes[j] )
                        {
                            if( ib.GetLeft() > box.GetLeft() && ib.GetRight() < box.GetRight() && ib.GetTop() > box.GetTop()
                                && ib.GetBottom() < box.GetBottom() )
                                in = true;
                            else if( !ib.Intersects( box ) )
                                outside = true;
                            else
                                across = true;
                        }

                        if( in && outside && !across )
                        {
                            cut.demand++;
                            cut.nets.push_back( (int) j );
                        }
                    }

                    if( cut.demand == 0 )
                        continue;

                    // the boundary as one ring of cells; per layer the open runs, each fitting len / pitch + 1
                    std::vector<size_t> ring;

                    for( int x = x0; x < x1; ++x )
                        ring.push_back( (size_t) y0 * grid.nx + x );

                    for( int y = y0; y < y1; ++y )
                        ring.push_back( (size_t) y * grid.nx + x1 );

                    for( int x = x1; x > x0; --x )
                        ring.push_back( (size_t) y1 * grid.nx + x );

                    for( int y = y1; y > y0; --y )
                        ring.push_back( (size_t) y * grid.nx + x0 );

                    for( int l = 0; l < L; ++l )
                    {
                        const uint8_t* sh = shut.data() + (size_t) l * cells;
                        size_t         first = 0;

                        while( first < ring.size() && !sh[ring[first]] )
                            first++;

                        int fit = 0;

                        if( first == ring.size() )
                        {
                            fit = (int) ( (int64_t) ring.size() * grid.cell / pitch );
                        }
                        else
                        {
                            size_t run = 0;

                            for( size_t k = 1; k <= ring.size(); ++k )
                            {
                                const size_t i = ring[( first + k ) % ring.size()];

                                if( !sh[i] && k < ring.size() )
                                {
                                    run++;
                                    continue;
                                }

                                if( run )
                                    fit += (int) ( (int64_t) run * grid.cell / pitch ) + 1;

                                run = 0;
                            }
                        }

                        cut.perLayer.push_back( fit );
                        cut.room += fit;
                    }

                    if( !have || cut.demand - cut.room > best.demand - best.room )
                    {
                        best = cut;
                        have = true;
                    }
                }
            }
        }

        if( have )
        {
            nlohmann::json perLayer = nlohmann::json::object(), demanded = nlohmann::json::array();

            for( int l = 0; l < L; ++l )
                perLayer[str( board->GetLayerName( layers[l] ) )] = best.perLayer[l];

            for( int j : best.nets )
                demanded.push_back( str( UnescapeString( board->FindNet( jobs[j].net )->GetNetname() ) ) );

            out["cut"] = { { "box_mm", { pcbIUScale.IUTomm( best.box.GetLeft() ), pcbIUScale.IUTomm( best.box.GetTop() ),
                                         pcbIUScale.IUTomm( best.box.GetRight() ), pcbIUScale.IUTomm( best.box.GetBottom() ) } },
                           { "must_cross", best.demand },
                           { "room", best.room },
                           { "room_per_layer", perLayer },
                           { "pitch_mm", pcbIUScale.IUTomm( pitch ) },
                           { "proves_impossible", best.demand > best.room },
                           { "nets", demanded } };
        }
    }
    out["nets_unjoined"] = unjoined;
    out["nets_sharing"] = sharing;
    out["rounds"] = rounds;
    out["stopped"] = stopped;

    if( stalled )
        out["stalled"] = true;

    if( impatient )
        out["stopped_no_better"] = true;
    out["work_m"] = work / 1e6;
    out["result"] = nets;
    out["ms"] = std::chrono::duration<double, std::milli>( std::chrono::steady_clock::now() - started ).count();
    out["build_ms"] = buildMs;
    out["negotiate_ms"] = negotiateMs;

    if( aArgs.contains( "kept_ways" ) )
        out["kept_ways"] = { { "cells_given", keptGiven }, { "cells_held", keptHeld } };

    if( !region.empty() )
        out["region"] = { { "boxes", region.size() }, { "cells", cells } };

    return KOPENAPI_RESULT::Ok( out );
}


/// pcb_route_bus: a bus laid as a river. The bus's way is planned as one wire as wide as its members side by
/// side (each member's track and the clearance between them); the members are that way's parallel lanes in
/// the order their pins lie at both ends, each joined to its pins by a short fan-in, and laid through
/// pcb_track_add's guard
void refillPours( PCB_CONTEXT& aContext, BOARD* aBoard );   // methods_pcb_route.cpp


static KOPENAPI_RESULT h_pcb_route_bus( KOPENAPI_CONTEXT& aCtx, const nlohmann::json& aArgs )
{
    std::shared_ptr<PCB_CONTEXT> context = KopenapiPcbContext( aCtx );

    if( !context )
        return KopenapiNoBoard();

    BOARD* board = context->GetBoard();

    if( std::string rulesError; !KopenapiDesignRulesFromDisk( board, &rulesError ) )
        return KOPENAPI_RESULT::Error( 422, rulesError );

    const auto                   started = std::chrono::steady_clock::now();
    auto                         toMm = []( double aIU ) { return std::round( pcbIUScale.IUTomm( aIU ) * 1e4 ) / 1e4; };
    const BOARD_DESIGN_SETTINGS& ds = board->GetDesignSettings();
    const PCB_LAYER_ID           layer = board->GetLayerID( wxString::FromUTF8( aArgs.value( "layer", std::string( "F.Cu" ) ) ) );

    if( !IsCopperLayer( layer ) )
        return KOPENAPI_RESULT::Error( 400, "layer: a copper layer" );

    const double maxDetour = aArgs.value( "quality_max_detour", 2.0 );
    const double detourSlack = pcbIUScale.mmToIU( aArgs.value( "quality_detour_slack_mm", 5.0 ) );
    const std::string secondName = aArgs.value( "second_layer", std::string( layer == F_Cu ? "B.Cu" : "F.Cu" ) );
    const PCB_LAYER_ID second = secondName.empty() ? UNDEFINED_LAYER : board->GetLayerID( wxString::FromUTF8( secondName ) );

    if( !secondName.empty() && ( !IsCopperLayer( second ) || second == layer || !board->IsLayerEnabled( second ) ) )
        return KOPENAPI_RESULT::Error( 400, "second_layer: another enabled copper layer, or \"\" for one layer" );

    // the members: each net with exactly two pads, one on each of the bus's two parts
    struct MEMBER
    {
        int      net = 0;
        PAD*     nearSpot = nullptr;
        PAD*     farSpot = nullptr;
        double   side = 0;    // across the way at its start
        double   sideFar = 0; // across the way at its end
        int      lane = 0;
        std::vector<VECTOR2D> points;   // the lane, start to end
    };

    std::vector<MEMBER> members;
    FOOTPRINT*          partA = nullptr;
    FOOTPRINT*          partB = nullptr;

    for( const nlohmann::json& n : aArgs.value( "nets", nlohmann::json::array() ) )
    {
        const NETINFO_ITEM* info = n.is_string() ? KopenapiFindNet( board, n.get<std::string>() ) : nullptr;

        if( !info || info->GetNetCode() <= 0 )
            return KOPENAPI_RESULT::Error( 404, "no net " + n.dump() );

        std::vector<PAD*> pads;

        for( FOOTPRINT* fp : board->Footprints() )
        {
            for( PAD* pad : fp->Pads() )
            {
                if( pad->GetNetCode() == info->GetNetCode() )
                    pads.push_back( pad );
            }
        }

        if( pads.size() != 2 || pads[0]->GetParentFootprint() == pads[1]->GetParentFootprint() )
            return KOPENAPI_RESULT::Error( 422, str( info->GetNetname() ) + ": a bus member joins two pads on two parts" );

        if( !partA )
        {
            partA = pads[0]->GetParentFootprint();
            partB = pads[1]->GetParentFootprint();
        }

        if( pads[0]->GetParentFootprint() == partB )
            std::swap( pads[0], pads[1] );

        if( pads[0]->GetParentFootprint() != partA || pads[1]->GetParentFootprint() != partB )
            return KOPENAPI_RESULT::Error( 422, str( info->GetNetname() ) + ": every member runs between the same two parts" );

        members.push_back( { info->GetNetCode(), pads[0], pads[1] } );
    }

    if( members.size() < 2 )
        return KOPENAPI_RESULT::Error( 400, "nets: two or more" );

    int       width = 0, clearance = 0;

    // as wide as the rules ask at either end: a fan-in leaves its pin as wide as the rule there says (a fine-pitch
    // part's courtyard rule) and must fit beside its neighbours' lanes
    for( const MEMBER& m : members )
    {
        for( const PAD* p : { m.nearSpot, m.farSpot } )
        {
            const KOPENAPI_RULE_TRACK rt = KopenapiRuleTrack( board, m.net, p->GetPosition(), layer );
            width = std::max( width, std::max( rt.min, rt.opt ) );
        }

        const NETCLASS* nc = board->FindNet( m.net )->GetNetClass();
        clearance = std::max( clearance, std::max( ds.m_MinClearance, nc ? nc->GetClearance() : 0 ) );
    }

    // a lane's corners land off the nanometre grid: a few microns over the clearance keep the guard's
    // rounding on the right side
    const int pitch = width + clearance + pcbIUScale.mmToIU( 0.005 );

    // the ways out of other nets' open pads on a part's outer row: fine-pitch ones (as pcb_route keeps them open)
    // as far as their escape reaches, any other surface one on the bus's own parts to a via past it, as wide as
    // its net's track. No river runs across one but a held passenger's (its via is the obstacle)
    // the way out of a part for pins on one side of it: straight out from that side; a part of one pad, from
    // its pad towards aOther
    auto outOf = []( const PAD* aPad, const VECTOR2D& aFrom, const VECTOR2D& aOther ) -> VECTOR2D
    {
        if( aPad->GetParentFootprint() && aPad->GetParentFootprint()->Pads().size() > 1 )
        {
            static const VECTOR2D SIDES[4] = { { 0, -1 }, { 1, 0 }, { 0, 1 }, { -1, 0 } };
            return SIDES[KopenapiPadSide( aPad )];
        }

        return ( aOther - aFrom ).Resize( 1.0 );
    };

    struct WAY_OUT
    {
        PAD*        pad;
        SEG         seg;
        int         width;
        std::string at;
    };

    std::vector<WAY_OUT>                    waysOut;
    std::map<const PAD*, std::vector<KIID>> held;   // passengers' pads: the via holding each one's way out
    std::vector<SEG>                        cuts;   // other nets' open connections (a net with a pour joins through it)
    const double                            viaCostMm = KopenapiViaCostMm( board, aArgs, members[0].net );
    {
        std::set<int>              busNets;
        std::set<const FOOTPRINT*> busParts;

        for( const MEMBER& m : members )
        {
            busNets.insert( m.net );
            busParts.insert( m.nearSpot->GetParentFootprint() );
            busParts.insert( m.farSpot->GetParentFootprint() );
        }

        board->BuildConnectivity();
        std::shared_ptr<CONNECTIVITY_DATA> c = board->GetConnectivity();
        c->RecalculateRatsnest();

        std::set<int> poured;

        for( const ZONE* z : board->Zones() )
        {
            if( !z->GetIsRuleArea() && z->GetNetCode() > 0 )
                poured.insert( z->GetNetCode() );
        }

        for( const NETINFO_ITEM* info : board->GetNetInfo() )
        {
            const int net = info->GetNetCode();
            RN_NET*   rn = net > 0 && !busNets.count( net ) && !poured.count( net ) ? c->GetRatsnestForNet( net ) : nullptr;

            if( !rn )
                continue;

            for( const CN_EDGE& e : rn->GetEdges() )
                cuts.emplace_back( e.GetSourcePos(), e.GetTargetPos() );
        }

        for( FOOTPRINT* fp : board->Footprints() )
        {
            if( fp->Pads().empty() )
                continue;

            BOX2I ring = fp->Pads().front()->GetBoundingBox();

            for( PAD* q : fp->Pads() )
                ring.Merge( q->GetBoundingBox() );

            for( PAD* pad : fp->Pads() )
            {
                const int net = pad->GetNetCode();
                RN_NET*   rn = net > 0 && !busNets.count( net ) ? c->GetRatsnestForNet( net ) : nullptr;

                if( !rn || rn->GetEdges().empty() )
                    continue;

                const bool fine = KopenapiPadFinePitch( board, pad );

                // a through-hole pin leaves on any layer: no via to keep room for
                if( !fine && ( !busParts.count( fp ) || pad->GetAttribute() == PAD_ATTRIB::PTH ) )
                    continue;

                const BOX2I    box = pad->GetBoundingBox();
                const int      side = KopenapiPadSide( pad );
                const bool     horizontal = side % 2 == 1;
                const VECTOR2I dir = horizontal ? VECTOR2I( side == 1 ? 1 : -1, 0 ) : VECTOR2I( 0, side == 2 ? 1 : -1 );
                const int      half = horizontal ? box.GetWidth() / 2 : box.GetHeight() / 2;
                const int      across = horizontal ? box.GetHeight() : box.GetWidth();
                const int      toEdge = horizontal ? ( dir.x > 0 ? ring.GetRight() - box.GetRight() : box.GetLeft() - ring.GetLeft() )
                                                   : ( dir.y > 0 ? ring.GetBottom() - box.GetBottom() : box.GetTop() - ring.GetTop() );
                const int      depth = fine ? KopenapiPadEscapeDepth( board, pad ) : ds.GetCurrentViaSize() + clearance;

                if( toEdge > across || depth <= across )
                    continue;

                const VECTOR2I tip = box.Centre() + dir * half;
                const int      w = std::min( across, KopenapiRuleTrack( board, net, tip, pad->GetPrincipalLayer() ).opt );
                waysOut.push_back( { pad, SEG( tip + dir * ( w / 2 ), tip + dir * std::max( w / 2, depth - w / 2 ) ), w,
                                     str( fp->GetReference() ) + "." + str( pad->GetNumber() ) } );
            }
        }
    }

    // one river: the members' way planned as one wire on aLayer, each member's lane; false with out's reason
    auto planRiver = [&]( std::vector<MEMBER>& members, PCB_LAYER_ID layer, nlohmann::json& out ) -> bool
    {
        const int n = (int) members.size();

        // the wire: the members side by side
        const int wire = width + ( n - 1 ) * pitch;

        // the ends of the way: in front of each part's pins, far enough out for the fan-in to the lanes
        auto endOf = [&]( bool aNear, VECTOR2D& aDir, int aCell ) -> VECTOR2D
        {
            VECTOR2D c( 0, 0 ), other( 0, 0 );
            double   reach = 0;

            for( const MEMBER& m : members )
            {
                PAD* p = aNear ? m.nearSpot : m.farSpot;
                c += VECTOR2D( p->GetPosition() ) / n;
                other += VECTOR2D( ( aNear ? m.farSpot : m.nearSpot )->GetPosition() ) / n;
                reach = std::max( reach, (double) std::max( p->GetBoundingBox().GetWidth(), p->GetBoundingBox().GetHeight() ) / 2 );
            }

            aDir = outOf( aNear ? members[0].nearSpot : members[0].farSpot, c, other );

            // each pin's sideways way to its lane (pins and lanes paired in order across the bus): a fan-in at
            // 45 degrees needs as much room out of the pins, and a pitch more to pass its neighbours' pads
            const VECTOR2D      side( -aDir.y, aDir.x );
            std::vector<double> across;

            for( const MEMBER& m : members )
                across.push_back( ( VECTOR2D( ( aNear ? m.nearSpot : m.farSpot )->GetPosition() ) - c ).Dot( side ) );

            std::sort( across.begin(), across.end() );
            double shift = 0;

            for( int k = 0; k < n; ++k )
                shift = std::max( shift, std::abs( across[k] - ( k - ( n - 1 ) / 2.0 ) * pitch ) );

            // the wire's end clear of the pins; the router joins each pin to its lane's end
            return c + aDir * ( reach + clearance + std::max( wire / 2.0, shift + pitch ) + 2.0 * aCell );
        };

        SHAPE_POLY_SET outline;

        if( !board->GetBoardPolygonOutlines( outline, true ) || outline.OutlineCount() == 0 )
        {
            out["reason"] = "the board has no outline";
            return false;
        }

        ORACLE_GRID grid;
        BOX2I       edges = outline.BBox();
        grid.cell = pcbIUScale.mmToIU( std::max( 0.01, aArgs.value( "cell_mm", 0.05 ) ) );

        while( (double) edges.GetWidth() / grid.cell * edges.GetHeight() / grid.cell > 4e6 )
            grid.cell = grid.cell * 5 / 4 + 1;

        grid.origin = edges.GetOrigin();
        grid.nx = edges.GetWidth() / grid.cell + 1;
        grid.ny = edges.GetHeight() / grid.cell + 1;

        const size_t cells = grid.Cells();
        const int    maxError = std::max( 1, grid.cell / 8 );
        const int    diag = (int) std::ceil( grid.cell * M_SQRT1_2 ) + maxError + 1;

        VECTOR2D       dirA, dirB;
        const VECTOR2D startAt = endOf( true, dirA, grid.cell );
        const VECTOR2D endAt = endOf( false, dirB, grid.cell );

        ORACLE_PROBE probe;
        probe.net = members[0].net;
        probe.width = wire;
        probe.vias = false;

        std::vector<uint8_t> shut( cells, 0 );
        const std::vector<PCB_LAYER_ID> layers = { layer };
        rasteriseObstacles( board, layers, grid, outline, diag, maxError, probe, 0, { PES }, true,
                            [&]( int, int aLayer, size_t aCell, uint8_t )
                            {
                                if( aLayer == 0 )
                                    shut[aCell] = 1;
                            } );

        for( const WAY_OUT& w : waysOut )
        {
            if( !w.pad->IsOnLayer( layer ) || !w.pad->FlashLayer( layer ) || held.count( w.pad ) )
                continue;

            const double reach = wire / 2.0 + clearance + w.width / 2.0;
            const int    x0 = std::max( 0, (int) ( ( std::min( w.seg.A.x, w.seg.B.x ) - reach - grid.origin.x ) / grid.cell ) - 1 );
            const int    x1 = std::min( grid.nx - 1, (int) ( ( std::max( w.seg.A.x, w.seg.B.x ) + reach - grid.origin.x ) / grid.cell ) + 1 );
            const int    y0 = std::max( 0, (int) ( ( std::min( w.seg.A.y, w.seg.B.y ) - reach - grid.origin.y ) / grid.cell ) - 1 );
            const int    y1 = std::min( grid.ny - 1, (int) ( ( std::max( w.seg.A.y, w.seg.B.y ) + reach - grid.origin.y ) / grid.cell ) + 1 );

            for( int y = y0; y <= y1; ++y )
            {
                for( int x = x0; x <= x1; ++x )
                {
                    if( w.seg.Distance( grid.Centre( x, y ) ) < reach )
                        shut[(size_t) y * grid.nx + x] = 1;
                }
            }
        }

        // every other connection the way cuts takes two vias under it (or a detour as long): a band three cells
        // wide along each, so a way across it pays that once
        std::vector<float> cut( cells, 0.f );
        {
            const float         perCell = (float) ( 2.0 * viaCostMm / pcbIUScale.IUTomm( grid.cell ) / 3.0 );
            std::vector<int>    mark( cells, -1 );

            for( size_t k = 0; k < cuts.size(); ++k )
            {
                const SEG& s = cuts[k];
                const int  steps = std::max( 1, (int) std::ceil( s.Length() / ( grid.cell / 2.0 ) ) );

                for( int i = 0; i <= steps; ++i )
                {
                    const VECTOR2D at = VECTOR2D( s.A ) + VECTOR2D( s.B - s.A ) * ( (double) i / steps );
                    const int      x0 = (int) std::floor( ( at.x - grid.origin.x ) / grid.cell );
                    const int      y0 = (int) std::floor( ( at.y - grid.origin.y ) / grid.cell );

                    for( int y = std::max( 0, y0 - 1 ); y <= std::min( grid.ny - 1, y0 + 1 ); ++y )
                    {
                        for( int x = std::max( 0, x0 - 1 ); x <= std::min( grid.nx - 1, x0 + 1 ); ++x )
                        {
                            const size_t c = (size_t) y * grid.nx + x;

                            if( mark[c] != (int) k )
                            {
                                mark[c] = (int) k;
                                cut[c] += perCell;
                            }
                        }
                    }
                }
            }
        }

        // the way leaves each part straight out from its pins and arrives straight in, over a run long enough
        // that the lanes turn without folding back (an inner lane at a 45-degree corner gives up its offset
        // times tan 22.5 on each side)
        auto heading = [&]( const VECTOR2D& aDir )
        {
            const double a = std::atan2( aDir.y, aDir.x );
            return ( (int) std::lround( a / ( M_PI / 4 ) ) + 8 ) % 8;
        };

        const int   DX[8] = { 1, 1, 0, -1, -1, -1, 0, 1 };
        const int   DY[8] = { 0, 1, 1, 1, 0, -1, -1, -1 };
        const int   leave = heading( dirA ), arrive = heading( -dirB );
        auto        unit = [&]( int aHeading ) { return VECTOR2D( DX[aHeading], DY[aHeading] ).Resize( 1.0 ); };
        const double run = std::tan( M_PI / 8 ) * ( n - 1 ) * pitch / 2.0 + 2.0 * grid.cell;

        auto cellOf = [&]( const VECTOR2D& aAt ) -> long
        {
            const long x = std::lround( ( aAt.x - grid.origin.x - grid.cell / 2.0 ) / grid.cell );
            const long y = std::lround( ( aAt.y - grid.origin.y - grid.cell / 2.0 ) / grid.cell );
            return x < 0 || y < 0 || x >= grid.nx || y >= grid.ny ? -1 : y * grid.nx + x;
        };

        // a straight run of the wire: every cell along it open
        auto clear = [&]( const VECTOR2D& aA, const VECTOR2D& aB )
        {
            const double length = ( aB - aA ).EuclideanNorm();
            const int    steps = std::max( 1, (int) std::ceil( length / ( grid.cell / 2.0 ) ) );

            for( int k = 0; k <= steps; ++k )
            {
                const long c = cellOf( aA + ( aB - aA ) * ( (double) k / steps ) );

                if( c < 0 || shut[c] )
                    return false;
            }

            return true;
        };

        out = { { "nets", n }, { "width_mm", toMm( width ) }, { "pitch_mm", toMm( pitch ) },
                               { "wire_mm", toMm( wire ) }, { "cell_mm", toMm( grid.cell ) } };

        // the wire's seats at each end: its tip within `reachMore` of the spot straight out of the pins, heading
        // straight out, its first run open. The pins fan in to wherever it sits; every mm the tip lies
        // off the spot costs `seatCost` mm of way
        const double reachMore = std::max( (double) pcbIUScale.mmToIU( 2.0 ), 2.0 * wire );
        const float  seatCost = 2.f;

        struct SEAT
        {
            size_t   state;   // cell * 8 + heading at the run's inner end
            VECTOR2D tip;
            float    cost;
        };

        auto seatsAt = [&]( const VECTOR2D& aSpot, int aHeading, bool aStart )
        {
            std::vector<SEAT> seats;
            const int         r = (int) std::ceil( ( reachMore + run ) / grid.cell ) + 1;
            const int         x0 = (int) std::lround( ( aSpot.x - grid.origin.x - grid.cell / 2.0 ) / grid.cell );
            const int         y0 = (int) std::lround( ( aSpot.y - grid.origin.y - grid.cell / 2.0 ) / grid.cell );

            for( int y = std::max( 0, y0 - r ); y <= std::min( grid.ny - 1, y0 + r ); ++y )
            {
                for( int x = std::max( 0, x0 - r ); x <= std::min( grid.nx - 1, x0 + r ); ++x )
                {
                    const size_t c = (size_t) y * grid.nx + x;

                    if( shut[c] )
                        continue;

                    const VECTOR2D at( grid.Centre( x, y ) );

                    {
                        const int      d = aHeading;
                        const VECTOR2D tip = aStart ? at - unit( d ) * run : at + unit( d ) * run;
                        const double   off = ( tip - aSpot ).EuclideanNorm();

                        // the tip no nearer the pins than the spot: the fan-in needs that room
                        if( off > reachMore || ( tip - aSpot ).Dot( aStart ? dirA : dirB ) < -grid.cell )
                            continue;

                        if( aStart ? clear( tip, at ) : clear( at, tip ) )
                            seats.push_back( { c * 8 + d, tip, seatCost * (float) ( off / grid.cell ) } );
                    }
                }
            }

            return seats;
        };

        const std::vector<SEAT> starts = seatsAt( startAt, leave, true );
        const std::vector<SEAT> ends = seatsAt( endAt, arrive, false );

        if( starts.empty() || ends.empty() )
        {
            out["laid"] = false;
            out["reason"] = cellOf( startAt ) < 0 || cellOf( endAt ) < 0 ? "an end of the way lies off the board"
                                                                         : "no room for the bus's wire in front of its pins";
            out["start"] = { toMm( startAt.x ), toMm( startAt.y ) };
            out["end"] = { toMm( endAt.x ), toMm( endAt.y ) };
            out["no_room_at"] = nlohmann::json::array();

            if( starts.empty() )
                out["no_room_at"].push_back( str( partA->GetReference() ) );

            if( ends.empty() )
                out["no_room_at"].push_back( str( partB->GetReference() ) );

            return false;
        }

        // the wire's way: cells and eight headings, a turn of 45 degrees at most per step, a turn costs
        const float turnCost = 4.f;
        const int   turnRun = std::max( 1, (int) std::ceil( 2 * std::tan( M_PI / 8 ) * ( n - 1 ) * pitch / 2.0 / grid.cell ) + 1 );
        std::vector<float>   g( cells * 8, std::numeric_limits<float>::max() );
        std::vector<int32_t> prev( cells * 8, -1 );
        std::unordered_map<size_t, size_t> endSeat;   // state -> index in ends
        using OPEN = std::pair<float, size_t>;
        std::priority_queue<OPEN, std::vector<OPEN>, std::greater<OPEN>> open;

        for( size_t k = 0; k < ends.size(); ++k )
        {
            auto [it, fresh] = endSeat.emplace( ends[k].state, k );

            if( !fresh && ends[k].cost < ends[it->second].cost )
                it->second = k;
        }

        const double endRing = std::max( 0.0, reachMore / grid.cell - 1 );

        auto h = [&]( size_t aCell )
        {
            const VECTOR2D at( grid.Centre( (int) ( aCell % grid.nx ), (int) ( aCell / grid.nx ) ) );
            return (float) std::max( 0.0, ( at - endAt ).EuclideanNorm() / grid.cell - endRing - run / grid.cell );
        };

        for( const SEAT& seat : starts )
        {
            if( seat.cost < g[seat.state] )
            {
                g[seat.state] = seat.cost;
                open.emplace( seat.cost + h( seat.state / 8 ), seat.state );
            }
        }

        size_t reached = SIZE_MAX;
        float  best = std::numeric_limits<float>::max();

        auto atEnd = [&]( size_t aState, float aG )
        {
            auto it = endSeat.find( aState );

            if( it != endSeat.end() && aG + ends[it->second].cost < best )
            {
                best = aG + ends[it->second].cost;
                reached = aState;
            }
        };

        while( !open.empty() )
        {
            const auto [f, s] = open.top();
            open.pop();

            if( f >= best )
                break;

            const size_t c = s / 8;
            const int    d = (int) ( s % 8 );

            if( f - h( c ) > g[s] + 1e-3f )
                continue;

            atEnd( s, g[s] );
            const int x = (int) ( c % grid.nx ), y = (int) ( c / grid.nx );

            // straight on one cell, or a turn of 45 degrees followed by a run of `turnRun` cells: every run
            // between two corners is long enough for the lanes to turn
            for( int t = -1; t <= 1; ++t )
            {
                const int nd = ( d + t + 8 ) % 8;
                const int steps = t ? turnRun : 1;
                int       nx = x, ny = y;
                bool      open1 = true;
                float     step = t ? turnCost : 0.f;

                for( int k = 0; k < steps && open1; ++k )
                {
                    nx += DX[nd];
                    ny += DY[nd];
                    step += nd % 2 ? (float) M_SQRT2 : 1.f;

                    if( nx < 0 || ny < 0 || nx >= grid.nx || ny >= grid.ny || shut[(size_t) ny * grid.nx + nx] )
                    {
                        open1 = false;
                        continue;
                    }

                    step += cut[(size_t) ny * grid.nx + nx];

                    if( k + 1 < steps )
                    {
                        // the run after a seat continues the turn's run: a seat met on the way ends it
                        const size_t ms = ( (size_t) ny * grid.nx + nx ) * 8 + nd;

                        if( endSeat.count( ms ) && g[s] + step < g[ms] )
                        {
                            g[ms] = g[s] + step;
                            prev[ms] = (int32_t) s;
                            atEnd( ms, g[ms] );
                        }
                    }
                }

                if( !open1 )
                    continue;

                const size_t nc = (size_t) ny * grid.nx + nx;
                const size_t ns = nc * 8 + nd;

                if( g[s] + step < g[ns] )
                {
                    g[ns] = g[s] + step;
                    prev[ns] = (int32_t) s;
                    open.emplace( g[ns] + h( nc ), ns );
                }
            }
        }

        out["plan_ms"] = std::round( std::chrono::duration<double, std::milli>( std::chrono::steady_clock::now() - started ).count() );

        if( reached == SIZE_MAX )
        {
            out["laid"] = false;
            out["reason"] = "no way for the bus's wire between its parts";
            return false;
        }

        // the way's corners, the exact ends before and after the runs
        std::vector<size_t> states;

        for( size_t s = reached; s != SIZE_MAX; s = prev[s] < 0 ? SIZE_MAX : (size_t) prev[s] )
            states.push_back( s );

        std::reverse( states.begin(), states.end() );

        auto centreOf = [&]( size_t aState )
        {
            const size_t c = aState / 8;
            return VECTOR2D( grid.Centre( (int) ( c % grid.nx ), (int) ( c / grid.nx ) ) );
        };

        const VECTOR2D firstAt = centreOf( states.front() ), lastAt = centreOf( states.back() );
        const VECTOR2D wayStart = firstAt - unit( (int) ( states.front() % 8 ) ) * run;
        const VECTOR2D wayEnd = lastAt + unit( (int) ( states.back() % 8 ) ) * run;
        out["start"] = { toMm( wayStart.x ), toMm( wayStart.y ) };
        out["end"] = { toMm( wayEnd.x ), toMm( wayEnd.y ) };
        std::vector<VECTOR2D> way = { wayStart, firstAt };

        for( size_t k = 0; k + 1 < states.size(); ++k )
        {
            if( states[k] % 8 != states[k + 1] % 8 && k > 0 )
                way.push_back( centreOf( states[k] ) );
        }

        way.push_back( lastAt );
        way.push_back( wayEnd );

        // the turn at a corner of the way (radians)
        auto turnAt = [&]( const std::vector<VECTOR2D>& aWay, size_t aK )
        {
            if( aK == 0 || aK + 1 >= aWay.size() )
                return 0.0;

            const VECTOR2D a = ( aWay[aK] - aWay[aK - 1] ).Resize( 1.0 ), b = ( aWay[aK + 1] - aWay[aK] ).Resize( 1.0 );
            return std::acos( std::clamp( a.Dot( b ), -1.0, 1.0 ) );
        };

        // corners closer than the run merged, while the wire's straight between them stays open and no turn
        // grows past 45 degrees
        for( bool merged = true; merged && way.size() > 4; )
        {
            merged = false;

            for( size_t k = 2; k + 2 < way.size() && !merged; ++k )
            {
                if( ( way[k] - way[k - 1] ).EuclideanNorm() >= run && ( way[k + 1] - way[k] ).EuclideanNorm() >= run )
                    continue;

                std::vector<VECTOR2D> shorter = way;
                shorter.erase( shorter.begin() + k );

                if( turnAt( shorter, k - 1 ) <= M_PI / 4 + 1e-3 && turnAt( shorter, k ) <= M_PI / 4 + 1e-3 && clear( way[k - 1], way[k + 1] ) )
                {
                    way = std::move( shorter );
                    merged = true;
                }
            }
        }

        // straight runs one after another are one
        for( size_t k = 1; k + 1 < way.size(); )
        {
            const VECTOR2D a = ( way[k] - way[k - 1] ).Resize( 1.0 ), b = ( way[k + 1] - way[k] ).Resize( 1.0 );

            if( a.Dot( b ) > 0.99999 )
                way.erase( way.begin() + k );
            else
                ++k;
        }

        out["way"] = nlohmann::json::array();

        for( const VECTOR2D& p : way )
            out["way"].push_back( { toMm( p.x ), toMm( p.y ) } );

        // the outer lanes give up their offset times tan(turn / 2) at each end of a run: a run shorter than that
        // folds a lane back on itself
        const double offsetMost = ( n - 1 ) * pitch / 2.0;

        for( size_t k = 0; k + 1 < way.size(); ++k )
        {
            const double need = offsetMost * ( std::tan( turnAt( way, k ) / 2 ) + std::tan( turnAt( way, k + 1 ) / 2 ) );

            if( ( way[k + 1] - way[k] ).EuclideanNorm() + 1 < need )
            {
                out["laid"] = false;
                out["reason"] = "a run of the way is too short for the lanes to turn";
                out["short_run"] = { { "at", { toMm( way[k].x ), toMm( way[k].y ) } }, { "length_mm", toMm( ( way[k + 1] - way[k] ).EuclideanNorm() ) },
                                     { "need_mm", toMm( need ) } };
                return false;
            }
        }

        // a lane: the way offset by aBy (left of its heading positive), mitred at the corners
        auto normalOf = [&]( size_t aSeg )
        {
            const VECTOR2D d = ( way[aSeg + 1] - way[aSeg] ).Resize( 1.0 );
            return VECTOR2D( d.y, -d.x );
        };

        auto lane = [&]( double aBy )
        {
            std::vector<VECTOR2D> pts;
            pts.push_back( way.front() + normalOf( 0 ) * aBy );

            for( size_t k = 1; k + 1 < way.size(); ++k )
            {
                const VECTOR2D a = normalOf( k - 1 ), b = normalOf( k );
                pts.push_back( way[k] + ( a + b ) * ( aBy / ( 1 + a.Dot( b ) ) ) );
            }

            pts.push_back( way.back() + normalOf( way.size() - 2 ) * aBy );
            return pts;
        };

        // the lanes in the pins' order across the way, the same at both ends (else the members cross)
        const VECTOR2D n0 = normalOf( 0 ), n1 = normalOf( way.size() - 2 );

        for( MEMBER& m : members )
        {
            m.side = ( VECTOR2D( m.nearSpot->GetPosition() ) - way.front() ).Dot( n0 );
            m.sideFar = ( VECTOR2D( m.farSpot->GetPosition() ) - way.back() ).Dot( n1 );
        }

        std::vector<int> byNear( n ), byFar( n );

        for( int i = 0; i < n; ++i )
            byNear[i] = byFar[i] = i;

        std::sort( byNear.begin(), byNear.end(), [&]( int a, int b ) { return members[a].side < members[b].side; } );
        std::sort( byFar.begin(), byFar.end(), [&]( int a, int b ) { return members[a].sideFar < members[b].sideFar; } );

        if( byNear != byFar )
        {
            out["laid"] = false;
            out["reason"] = "the members' order across the bus changes between its ends: they cross on one layer";
            return false;
        }

        for( int i = 0; i < n; ++i )
            members[byNear[i]].lane = i;

        for( MEMBER& m : members )
            m.points = lane( ( m.lane - ( n - 1 ) / 2.0 ) * pitch );

        // the route quality gate on each member's whole way (fan-in, lane, fan-in)
        for( const MEMBER& m : members )
        {
            const VECTOR2D a( m.nearSpot->GetPosition() ), b( m.farSpot->GetPosition() );
            double         length = ( m.points.front() - a ).EuclideanNorm() + ( b - m.points.back() ).EuclideanNorm();

            for( size_t k = 1; k < m.points.size(); ++k )
                length += ( m.points[k] - m.points[k - 1] ).EuclideanNorm();

            const double straight = ( b - a ).EuclideanNorm();

            if( length > maxDetour * straight + detourSlack )
            {
                out["laid"] = false;
                out["reason"] = "the way is over the route quality gate: " + str( board->FindNet( m.net )->GetNetname() ) + " "
                                + std::to_string( (int) std::lround( toMm( length ) ) ) + " mm against "
                                + std::to_string( (int) std::lround( toMm( straight ) ) ) + " mm straight";
                return false;
            }
        }

        return true;
    };

    // the rivers: the members grouped by the sides of the two parts their pins leave from (an end with two rows
    // of pins is two groups); in each group the longest run of members in the same order at both ends on the
    // first layer, the longest of the rest on the second (a via at each end); a member in no river of two or
    // more is left to the router. Each member's place across the way at each end in its group's frame
    auto frame = [&]( const std::vector<int>& aIdx )
    {
        VECTOR2D cA( 0, 0 ), cB( 0, 0 );

        for( int i : aIdx )
        {
            cA += VECTOR2D( members[i].nearSpot->GetPosition() ) / (double) aIdx.size();
            cB += VECTOR2D( members[i].farSpot->GetPosition() ) / (double) aIdx.size();
        }

        const VECTOR2D outA = outOf( members[aIdx[0]].nearSpot, cA, cB ), outB = outOf( members[aIdx[0]].farSpot, cB, cA );
        const VECTOR2D nA( outA.y, -outA.x ), nB( -outB.y, outB.x );

        for( int i : aIdx )
        {
            members[i].side = VECTOR2D( members[i].nearSpot->GetPosition() ).Dot( nA.Resize( 1.0 ) );
            members[i].sideFar = VECTOR2D( members[i].farSpot->GetPosition() ).Dot( nB.Resize( 1.0 ) );
        }
    };

    // the longest subsequence of aIdx (in near order) whose far order rises
    auto longestInOrder = [&]( std::vector<int> aIdx )
    {
        std::sort( aIdx.begin(), aIdx.end(), [&]( int a, int b ) { return members[a].side < members[b].side; } );
        const size_t     k = aIdx.size();
        std::vector<int> len( k, 1 ), from( k, -1 );

        for( size_t i = 0; i < k; ++i )
        {
            for( size_t j = 0; j < i; ++j )
            {
                if( members[aIdx[j]].sideFar < members[aIdx[i]].sideFar && len[j] + 1 > len[i] )
                {
                    len[i] = len[j] + 1;
                    from[i] = (int) j;
                }
            }
        }

        std::vector<int> run;

        for( int i = k ? (int) ( std::max_element( len.begin(), len.end() ) - len.begin() ) : -1; i >= 0; i = from[i] )
            run.push_back( aIdx[i] );

        std::reverse( run.begin(), run.end() );
        return run;
    };

    struct RIVER
    {
        PCB_LAYER_ID        layer;
        std::vector<MEMBER> members;
        nlohmann::json      plan;
        bool                planned = false;
        bool                laid = false;
        std::string         reason;
    };

    std::vector<RIVER> rivers;
    {
        std::map<std::pair<int, int>, std::vector<int>> groups;

        for( size_t i = 0; i < members.size(); ++i )
            groups[{ KopenapiPadSide( members[i].nearSpot ), KopenapiPadSide( members[i].farSpot ) }].push_back( (int) i );

        std::vector<std::vector<int>> bySize;

        for( auto& [sides, idx] : groups )
            bySize.push_back( idx );

        std::stable_sort( bySize.begin(), bySize.end(), []( const auto& a, const auto& b ) { return a.size() > b.size(); } );

        for( std::vector<int>& left : bySize )
        {
            frame( left );

            for( PCB_LAYER_ID l : { layer, second } )
            {
                if( l == UNDEFINED_LAYER || left.size() < 2 )
                    break;

                const std::vector<int> run = longestInOrder( left );

                if( run.size() < 2 )
                    break;

                RIVER r{ l };

                for( int i : run )
                    r.members.push_back( members[i] );

                std::erase_if( left, [&]( int i ) { return std::find( run.begin(), run.end(), i ) != run.end(); } );
                rivers.push_back( std::move( r ) );
            }
        }
    }

    nlohmann::json out;

    auto riverJson = [&]( const RIVER& aRiver )
    {
        nlohmann::json nets = nlohmann::json::array();

        for( const MEMBER& m : aRiver.members )
            nets.push_back( str( board->FindNet( m.net )->GetNetname() ) );

        nlohmann::json j = { { "layer", str( board->GetLayerName( aRiver.layer ) ) }, { "nets", nets }, { "laid", aRiver.laid } };

        if( !aRiver.reason.empty() )
            j["reason"] = aRiver.reason;

        for( const char* key : { "way", "start", "end", "short_run", "wire_mm", "no_room_at" } )
        {
            if( aRiver.plan.contains( key ) )
                j[key] = aRiver.plan[key];
        }

        return j;
    };

    auto answer = [&]( bool aLaid, const std::string& aReason )
    {
        nlohmann::json list = nlohmann::json::array();
        nlohmann::json left = nlohmann::json::array();
        std::set<int>  inRiver;

        for( const RIVER& r : rivers )
        {
            list.push_back( riverJson( r ) );

            if( r.laid )
            {
                for( const MEMBER& m : r.members )
                    inRiver.insert( m.net );
            }
        }

        for( const MEMBER& m : members )
        {
            if( !inRiver.count( m.net ) )
                left.push_back( str( board->FindNet( m.net )->GetNetname() ) );
        }

        // the first river's plan as the answer's own (way, start, end, width_mm, ...)
        if( !rivers.empty() )
        {
            for( auto it = rivers[0].plan.begin(); it != rivers[0].plan.end(); ++it )
            {
                if( !out.contains( it.key() ) )
                    out[it.key()] = it.value();
            }
        }

        out["rivers"] = list;
        out["left"] = left;
        out["laid"] = aLaid;

        if( !aLaid )
            out["reason"] = aReason;
        else
            out.erase( "reason" );

        out["ms"] = std::round( std::chrono::duration<double, std::milli>( std::chrono::steady_clock::now() - started ).count() );
        return KOPENAPI_RESULT::Ok( out );
    };

    if( rivers.empty() )
    {
        out["nets"] = members.size();
        return answer( false, "the members' order across the bus changes between its ends: they cross on one layer" );
    }

    // what the call answers when not every member was laid: the first river's reason, else the members left over
    auto why = [&]()
    {
        for( const RIVER& r : rivers )
        {
            if( !r.laid && !r.reason.empty() )
                return r.reason;
        }

        return std::string( "members in no river of two or more: left to the router" );
    };

    auto allLaid = [&]()
    {
        size_t in = 0;

        for( const RIVER& r : rivers )
        {
            if( !r.laid )
                return false;

            in += r.members.size();
        }

        return in == members.size();
    };

    if( aArgs.value( "dry_run", false ) )
    {
        for( RIVER& r : rivers )
        {
            r.planned = planRiver( r.members, r.layer, r.plan );

            if( !r.planned )
                r.reason = r.plan.value( "reason", std::string( "not planned" ) );
        }

        return answer( false, rivers[0].planned ? "dry run" : rivers[0].reason );
    }

    std::optional<KOPENAPI_METHOD> lay = KOPENAPI_REGISTRY::Get().Find( "pcb_track_add" );
    std::optional<KOPENAPI_METHOD> drop = KOPENAPI_REGISTRY::Get().Find( "pcb_tracks_delete" );
    std::optional<KOPENAPI_METHOD> route = KOPENAPI_REGISTRY::Get().Find( "pcb_route" );
    std::set<KIID>                 before;

    for( PCB_TRACK* t : board->Tracks() )
        before.insert( t->m_Uuid );

    // what this call laid for a river's nets taken up again
    auto takeUp = [&]( const RIVER& aRiver )
    {
        std::set<int> nets;

        for( const MEMBER& m : aRiver.members )
            nets.insert( m.net );

        nlohmann::json added = nlohmann::json::array();

        for( PCB_TRACK* t : board->Tracks() )
        {
            if( nets.count( t->GetNetCode() ) && !before.count( t->m_Uuid ) )
                added.push_back( str( t->m_Uuid.AsString() ) );
        }

        if( !added.empty() && drop )
            drop->handler( aCtx, { { "uuids", added } } );
    };

    auto openOf = [&]( const RIVER& aRiver )
    {
        board->BuildConnectivity();
        std::shared_ptr<CONNECTIVITY_DATA> c = board->GetConnectivity();
        c->RecalculateRatsnest();
        nlohmann::json names = nlohmann::json::array();

        for( const MEMBER& m : aRiver.members )
        {
            RN_NET* rn = c->GetRatsnestForNet( m.net );

            if( rn && !rn->GetEdges().empty() )
                names.push_back( str( board->FindNet( m.net )->GetNetname() ) );
        }

        return names;
    };

    // passengers: the open pins among a river's pins at its ends that are not its members (another net's, or a
    // member of the bus in another river or in none). Each holds a via's room straight out of its pad (a via of
    // its net, the next one out where two would touch) while the rivers are planned and laid; the hold is taken
    // out before the passenger's own river and at the end, the router finding it its way out there. One with no
    // room for a hold is left to the cut-off check
    std::optional<KOPENAPI_METHOD>          viaAdd = KOPENAPI_REGISTRY::Get().Find( "pcb_via_add" );
    std::optional<KOPENAPI_METHOD>          fanout = KOPENAPI_REGISTRY::Get().Find( "pcb_fanout" );
    std::set<KIID>                          known;
    nlohmann::json                          passengers = nlohmann::json::array();

    auto release = [&]( const std::function<bool( const PAD* )>& aWhich )
    {
        nlohmann::json uuids = nlohmann::json::array();

        for( auto it = held.begin(); it != held.end(); )
        {
            if( !aWhich( it->first ) )
            {
                ++it;
                continue;
            }

            for( const KIID& id : it->second )
            {
                if( board->ResolveItem( id, true ) )
                    uuids.push_back( str( id.AsString() ) );
            }

            it = held.erase( it );
        }

        if( !uuids.empty() && drop )
            drop->handler( aCtx, { { "uuids", uuids } } );
    };

    auto hold = [&]( const RIVER& aRiver, std::string& aWhy )
    {
        board->BuildConnectivity();
        std::shared_ptr<CONNECTIVITY_DATA> c = board->GetConnectivity();
        c->RecalculateRatsnest();
        std::set<int> own;

        for( const MEMBER& m : aRiver.members )
            own.insert( m.net );

        const int via = ds.GetCurrentViaSize();
        auto      along = []( const PAD* aPad, int aSide ) { return aSide % 2 == 0 ? aPad->GetPosition().x : aPad->GetPosition().y; };

        for( bool nearEnd : { true, false } )
        {
            FOOTPRINT*                         fp = nearEnd ? partA : partB;
            std::map<int, std::pair<int, int>> span;   // per side of the part: the members' pins from, to
            std::vector<VECTOR2I>              placed;
            std::vector<const PAD*>            stuck;
            std::map<const PAD*, nlohmann::json> tries;

            for( const MEMBER& m : aRiver.members )
            {
                const PAD* p = nearEnd ? m.nearSpot : m.farSpot;
                const int  side = KopenapiPadSide( p );
                const int  a = along( p, side );
                auto       it = span.find( side );

                if( it == span.end() )
                    span[side] = { a, a };
                else
                    it->second = { std::min( it->second.first, a ), std::max( it->second.second, a ) };
            }

            for( PAD* pad : fp->Pads() )
            {
                const int net = pad->GetNetCode();
                const int side = KopenapiPadSide( pad );
                auto      it = span.find( side );

                if( net <= 0 || own.count( net ) || held.count( pad ) || pad->GetAttribute() == PAD_ATTRIB::PTH || it == span.end()
                    || along( pad, side ) <= it->second.first
                    || along( pad, side ) >= it->second.second )
                {
                    continue;
                }

                RN_NET* rn = c->GetRatsnestForNet( net );

                if( !rn || rn->GetEdges().empty() )
                    continue;

                const VECTOR2I dir = side == 0 ? VECTOR2I( 0, -1 ) : side == 1 ? VECTOR2I( 1, 0 ) : side == 2 ? VECTOR2I( 0, 1 ) : VECTOR2I( -1, 0 );
                const BOX2I    box = pad->GetBoundingBox();
                const VECTOR2I tip = box.Centre() + dir * ( side % 2 == 0 ? box.GetHeight() / 2 : box.GetWidth() / 2 );
                const std::string at = str( fp->GetReference() ) + "." + str( pad->GetNumber() );
                bool           done = false;
                nlohmann::json tried = nlohmann::json::array();

                // a straight via that leaves a member's pin beside it no track's room straight out is no hold
                const bool walls = std::any_of( aRiver.members.begin(), aRiver.members.end(),
                                                [&]( const MEMBER& m )
                                                {
                                                    const PAD* q = nearEnd ? m.nearSpot : m.farSpot;
                                                    return KopenapiPadSide( q ) == side
                                                           && std::abs( along( q, side ) - along( pad, side ) ) < via / 2 + clearance + width / 2;
                                                } );

                for( int k = 0; k < 3 && !done && viaAdd && !walls; ++k )
                {
                    const VECTOR2I spot = tip + dir * ( via / 2 + clearance + k * ( via + clearance ) );

                    if( std::any_of( placed.begin(), placed.end(), [&]( const VECTOR2I& p ) { return ( p - spot ).EuclideanNorm() < via + clearance; } ) )
                        continue;

                    for( PCB_TRACK* t : board->Tracks() )
                        known.insert( t->m_Uuid );

                    const KOPENAPI_RESULT v = viaAdd->handler( aCtx, { { "at_mm", { toMm( spot.x ), toMm( spot.y ) } }, { "from", at },
                                                                       { "layer", str( board->GetLayerName( pad->GetPrincipalLayer() ) ) },
                                                                       { "zones", "defer" } } );

                    if( v.status != 200 )
                    {
                        tried.push_back( v.body.value( "error", nlohmann::json() ).value( "message", std::string() ) );
                        continue;
                    }

                    done = true;
                    placed.push_back( spot );

                    for( PCB_TRACK* t : board->Tracks() )
                    {
                        if( known.insert( t->m_Uuid ).second )
                            held[pad].push_back( t->m_Uuid );
                    }
                }

                if( !done )
                {
                    stuck.push_back( pad );
                    tries[pad] = tried;
                }
                else
                    passengers.push_back( { { "pad", at }, { "net", str( pad->GetNetname() ) }, { "held", true } } );
            }

            // the ones a straight via does not fit (neighbours on fine pitch): pcb_fanout's fan of the part's side,
            // staggered vias with the stubs bent round each other
            if( stuck.empty() )
                continue;

            nlohmann::json nets = nlohmann::json::array();

            for( const PAD* pad : stuck )
                nets.push_back( str( pad->GetNetname() ) );

            for( PCB_TRACK* t : board->Tracks() )
                known.insert( t->m_Uuid );

            nlohmann::json fanned;

            if( fanout )
            {
                const KOPENAPI_RESULT f = fanout->handler( aCtx, { { "ref", str( fp->GetReference() ) }, { "nets", nets } } );
                fanned = f.status == 200 ? f.body.value( "skipped", nlohmann::json() ) : f.body.value( "error", nlohmann::json() );
            }

            std::set<int> got;

            for( PCB_TRACK* t : board->Tracks() )
            {
                if( !known.insert( t->m_Uuid ).second )
                    continue;

                // held under the first stuck pad of its net (all taken out together)
                for( const PAD* pad : stuck )
                {
                    if( pad->GetNetCode() == t->GetNetCode() )
                    {
                        held[pad].push_back( t->m_Uuid );
                        got.insert( t->GetNetCode() );
                        break;
                    }
                }
            }

            for( const PAD* pad : stuck )
            {
                const std::string at = str( fp->GetReference() ) + "." + str( pad->GetNumber() );
                const bool        ok = got.count( pad->GetNetCode() ) > 0;
                passengers.push_back( { { "pad", at }, { "net", str( pad->GetNetname() ) }, { "held", ok }, { "by", "fanout" },
                                        { "via_tries", tries[pad] }, { "fanout", fanned } } );

                // one left unheld is judged by the cut-off check with the rest
                if( !ok && !aArgs.value( "guard_others", true ) )
                {
                    aWhy = "no room to hold a via's way out of " + at + " among its pins";
                    return false;
                }
            }
        }

        return true;
    };

    // a connection of another net the river may cut off: its pads, checked by the oracle at the quality gate
    struct CUT_CHECK
    {
        std::string net, from, to;
    };

    const bool          guardOthers = aArgs.value( "guard_others", true );
    std::set<std::string> guardNets;

    for( const nlohmann::json& n : aArgs.value( "guard_nets", nlohmann::json::array() ) )
    {
        if( n.is_string() )
            guardNets.insert( n.get<std::string>() );
    }

    nlohmann::json      checked = nlohmann::json::array();

    // the nets that fit together: pcb_route_oracle_joint over them, each joined, sharing no cell, within the
    // route quality gate (a lone connection's verdict misses pins that compete for one gap)
    std::optional<KOPENAPI_METHOD> joint = KOPENAPI_REGISTRY::Get().Find( "pcb_route_oracle_joint" );

    // aWarm: a key the solve keeps its cell histories under, a later solve with it starting from them (the same
    // nets on the same grid); a new key starts from none
    auto clean = [&]( const std::set<std::string>& aNets, const std::string& aWarm, int aRounds, nlohmann::json* aStats )
    {
        std::set<std::string> out;

        if( aNets.empty() || !joint )
            return out;

        nlohmann::json args = { { "nets", aNets }, { "max_vias", 4 }, { "max_detour", maxDetour },
                                { "detour_slack_mm", toMm( detourSlack ) }, { "paths", false }, { "cuts", false },
                                { "patience", 5 }, { "rounds", aRounds },
                                { "reroute", aArgs.value( "guard_reroute", std::string( "sharing" ) ) } };

        if( !aWarm.empty() )
            args["warm"] = aWarm;

        const KOPENAPI_RESULT v = joint->handler( aCtx, args );

        if( aStats )
        {
            for( const char* k : { "ms", "build_ms", "negotiate_ms", "rounds", "converged", "nets_sharing", "work_m", "stopped_no_better", "region" } )
            {
                if( v.body.contains( k ) )
                    ( *aStats )[k] = v.body[k];
            }
        }

        for( const nlohmann::json& n : v.body.value( "result", nlohmann::json::array() ) )
        {
            if( n.value( "joined", false ) && n.value( "cells_shared", 0 ) == 0
                && n.value( "over_by", nlohmann::json() ).is_null() )
                out.insert( n.value( "net", std::string() ) );
            else if( aStats && n.value( "cells_shared", 0 ) > 0 )
                ( *aStats )["sharing"].push_back( n.value( "net", std::string() ) );
        }

        return out;
    };

    auto crossingOf = [&]( const RIVER& aRiver )
    {
        std::vector<CUT_CHECK> out;
        std::vector<SEG>       way;
        const nlohmann::json   w = aRiver.plan.value( "way", nlohmann::json::array() );

        for( size_t i = 1; i < w.size(); ++i )
        {
            way.emplace_back( VECTOR2I( pcbIUScale.mmToIU( w[i - 1][0].get<double>() ), pcbIUScale.mmToIU( w[i - 1][1].get<double>() ) ),
                              VECTOR2I( pcbIUScale.mmToIU( w[i][0].get<double>() ), pcbIUScale.mmToIU( w[i][1].get<double>() ) ) );
        }

        const int     reach = pcbIUScale.mmToIU( aRiver.plan.value( "wire_mm", 0.0 ) ) / 2 + clearance;
        std::set<int> bus;

        // the fan-in zones: at each end the box over the members' pins and the wire's tip there; a pin inside one
        // (a passenger, a neighbour) may be shut in by the fan-ins without its connection crossing the way
        std::vector<BOX2I> zones;

        if( !way.empty() )
        {
            for( bool nearEnd : { true, false } )
            {
                BOX2I box;
                VECTOR2D centre;

                for( const MEMBER& m : aRiver.members )
                {
                    const PAD* pad = nearEnd ? m.nearSpot : m.farSpot;
                    box.Merge( pad->GetBoundingBox() );
                    centre += VECTOR2D( pad->GetPosition() ) / (double) aRiver.members.size();
                }

                const VECTOR2I a = way.front().A, b = way.back().B;
                box.Merge( ( VECTOR2D( a ) - centre ).EuclideanNorm() <= ( VECTOR2D( b ) - centre ).EuclideanNorm() ? a : b );
                box.Inflate( reach );
                zones.push_back( box );
            }
        }

        for( const MEMBER& m : members )
            bus.insert( m.net );

        board->BuildConnectivity();
        std::shared_ptr<CONNECTIVITY_DATA> c = board->GetConnectivity();
        c->RecalculateRatsnest();
        std::map<std::pair<int, VECTOR2I>, const PAD*> padAt;

        for( FOOTPRINT* fp : board->Footprints() )
        {
            for( PAD* pad : fp->Pads() )
                padAt[{ pad->GetNetCode(), pad->GetPosition() }] = pad;
        }

        auto name = [&]( const PAD* aPad ) { return str( aPad->GetParentFootprint()->GetReference() ) + "." + str( aPad->GetNumber() ); };

        for( NETINFO_ITEM* net : board->GetNetInfo() )
        {
            const int code = net->GetNetCode();
            RN_NET*   rn = code > 0 && !bus.count( code ) && ( guardNets.empty() || guardNets.count( str( net->GetNetname() ) ) )
                                   ? c->GetRatsnestForNet( code ) : nullptr;

            if( !rn )
                continue;

            for( const CN_EDGE& e : rn->GetEdges() )
            {
                const SEG line( e.GetSourcePos(), e.GetTargetPos() );

                if( std::none_of( way.begin(), way.end(), [&]( const SEG& s ) { return s.Distance( line ) < reach; } )
                    && std::none_of( zones.begin(), zones.end(), [&]( const BOX2I& z ) { return z.Contains( line.A ) || z.Contains( line.B ); } ) )
                {
                    continue;
                }

                auto a = padAt.find( { code, e.GetSourcePos() } );
                auto b = padAt.find( { code, e.GetTargetPos() } );

                if( a == padAt.end() )
                    std::swap( a, b );

                if( a == padAt.end() )
                    continue;

                out.push_back( { str( net->GetNetname() ), name( a->second ), b == padAt.end() ? std::string() : name( b->second ) } );
            }
        }

        return out;
    };

    nlohmann::json rows = nlohmann::json::array();
    nlohmann::json fanIn = nlohmann::json::array();

    // a river's lanes laid through the guard, each pin joined to its lane's end by the router (a river on the
    // call's layer on that layer, another through a via at each end; a second pass for the nets the first left
    // open), and its copper held to the route quality gate; one that fails is taken up
    auto layRiver = [&]( RIVER& r )
    {
        r.laid = true;

        for( const MEMBER& m : r.members )
        {
            nlohmann::json points = nlohmann::json::array();

            for( const VECTOR2D& p : m.points )
                points.push_back( { toMm( p.x ), toMm( p.y ) } );

            const std::string name = str( board->FindNet( m.net )->GetNetname() );
            KOPENAPI_RESULT   laid = lay->handler( aCtx, { { "net", name }, { "layer", str( board->GetLayerName( r.layer ) ) },
                                                           { "points", points }, { "width_mm", toMm( width ) }, { "zones", "keep" } } );
            nlohmann::json row = { { "net", name }, { "layer", str( board->GetLayerName( r.layer ) ) }, { "lane", m.lane },
                                   { "laid", laid.status == 200 }, { "points", points } };

            if( laid.status != 200 )
            {
                r.laid = false;
                r.reason = "the guard refuses a lane";
                row["refused"] = laid.body.value( "error", nlohmann::json::object() ).value( "message", laid.body.dump().substr( 0, 300 ) );
                row["violations"] = laid.body.value( "violations", nlohmann::json::array() );
                rows.push_back( row );
                break;
            }

            rows.push_back( row );
        }

        // the lanes laid keep clear of the ways out kept open
        for( PCB_TRACK* t : board->Tracks() )
        {
            if( !r.laid || before.count( t->m_Uuid ) || t->Type() == PCB_VIA_T || t->GetLayer() != r.layer
                || std::none_of( r.members.begin(), r.members.end(), [&]( const MEMBER& m ) { return m.net == t->GetNetCode(); } ) )
            {
                continue;
            }

            for( const WAY_OUT& w : waysOut )
            {
                if( w.pad->IsOnLayer( r.layer ) && w.pad->FlashLayer( r.layer ) && !held.count( w.pad )
                    && SEG( t->GetStart(), t->GetEnd() ).Distance( w.seg ) < ( t->GetWidth() + w.width ) / 2 + clearance )
                {
                    r.laid = false;
                    r.reason = "a lane would wall in the way out of " + w.at;
                    break;
                }
            }
        }

        if( !r.laid )
        {
            takeUp( r );
            return false;
        }

        const bool     own = r.layer == layer;
        nlohmann::json layers = { str( board->GetLayerName( layer ) ) };

        if( !own )
            layers.push_back( str( board->GetLayerName( r.layer ) ) );

        nlohmann::json passes = nlohmann::json::array();
        nlohmann::json left = openOf( r );
        // the copper before the fan-ins (lanes, what the board had): a fan-in is what a member has besides
        std::set<KIID> lanesAt;

        for( PCB_TRACK* t : board->Tracks() )
            lanesAt.insert( t->m_Uuid );

        // a member's name as the router reports it, to its name as it is asked for
        std::map<std::string, std::string> memberOf;

        for( const MEMBER& m : r.members )
            memberOf[str( UnescapeString( board->FindNet( m.net )->GetNetname() ) )] = str( board->FindNet( m.net )->GetNetname() );

        nlohmann::json first = nlohmann::json::array();
        bool           boxedRetry = false;

        for( int pass = 0; pass < ( boxedRetry ? 4 : 2 ) && !left.empty(); ++pass )
        {
            const nlohmann::json nets = first.empty() ? left : first;
            KOPENAPI_RESULT fan = route->handler( aCtx, { { "nets", nets }, { "rip_up", 0 }, { "vias", !own }, { "rivers", false },
                                                          { "layers", layers } } );
            nlohmann::json        failed = nlohmann::json::array();
            std::set<std::string> boxed, by;

            for( const nlohmann::json& x : fan.body.value( "results", nlohmann::json::array() ) )
            {
                if( !x.value( "routed", true ) )
                {
                    const std::string net = x.value( "net", std::string() );
                    failed.push_back( { { "net", net }, { "from", x.value( "from", nlohmann::json() ) },
                                        { "to", x.value( "to", nlohmann::json() ) }, { "reason", x.value( "reason", std::string() ) } } );
                    boxed.insert( net );

                    const nlohmann::json boxedIn = x.value( "boxed_in", nlohmann::json::object() );

                    for( const nlohmann::json* list : { &x, &boxedIn } )
                    {
                        const char* key = list == &x ? "blocked_by" : "by";

                        for( const nlohmann::json& b : list->value( key, nlohmann::json::array() ) )
                        {
                            const std::string other = b.value( "net", std::string() );

                            if( other != net && memberOf.count( other ) )
                                by.insert( other );
                        }
                    }
                }
            }

            passes.push_back( { { "nets", nets.size() }, { "status", fan.status }, { "routed", fan.body.value( "routed", 0 ) },
                                { "connections", fan.body.value( "connections", 0 ) }, { "failed", failed } } );
            first = nlohmann::json::array();

            // a fan-in shut off its lane by other members' fan-ins on the retry too: theirs taken up, it laid
            // first, they after it
            for( const std::string& net : boxed )
                by.erase( net );

            if( pass == 1 && !boxed.empty() && !by.empty() && drop )
            {
                nlohmann::json ids = nlohmann::json::array();
                nlohmann::json names = nlohmann::json::array();

                for( PCB_TRACK* t : board->Tracks() )
                {
                    const std::string net = str( UnescapeString( t->GetNetname() ) );

                    if( by.count( net ) && !lanesAt.count( t->m_Uuid ) )
                        ids.push_back( str( t->m_Uuid.AsString() ) );
                }

                for( const std::string& net : by )
                    names.push_back( net );

                if( !ids.empty() && drop->handler( aCtx, { { "uuids", ids } } ).status < 400 )
                {
                    for( const std::string& net : boxed )
                    {
                        if( memberOf.count( net ) )
                            first.push_back( memberOf[net] );
                    }

                    boxedRetry = true;
                    passes.back()["taken_up_for_the_boxed"] = names;
                }
            }

            left = openOf( r );
        }

        // a fan-in may join its lane short of the lane's end: the lane past that joint leads nowhere
        int deadEnds = 0;

        if( left.empty() && aArgs.value( "dead_ends", true ) )
        {
            std::set<int> nets;

            for( const MEMBER& m : r.members )
                nets.insert( m.net );

            deadEnds = KopenapiSweepStubs( *context, board, nets, [&]( PCB_TRACK* t ) { return !before.count( t->m_Uuid ); } );
            left = openOf( r );
        }

        fanIn.push_back( { { "layer", str( board->GetLayerName( r.layer ) ) }, { "passes", passes }, { "open", left },
                           { "dead_ends", deadEnds } } );

        std::string over;

        for( const MEMBER& m : r.members )
        {
            double length = 0;
            int    vias = 0;

            for( PCB_TRACK* t : board->Tracks() )
            {
                if( t->GetNetCode() != m.net || before.count( t->m_Uuid ) )
                    continue;

                if( t->Type() == PCB_VIA_T )
                    ++vias;
                else
                    length += t->GetLength();
            }

            const double straight = ( VECTOR2D( m.farSpot->GetPosition() ) - VECTOR2D( m.nearSpot->GetPosition() ) ).EuclideanNorm();

            if( over.empty() && left.empty() && ( vias > 4 || length > maxDetour * straight + detourSlack ) )
            {
                over = "the laid way is over the route quality gate: " + str( board->FindNet( m.net )->GetNetname() ) + " "
                       + std::to_string( (int) std::lround( toMm( length ) ) ) + " mm, " + std::to_string( vias )
                       + " vias against " + std::to_string( (int) std::lround( toMm( straight ) ) ) + " mm straight";
            }
        }

        if( !left.empty() || !over.empty() )
        {
            r.laid = false;
            r.reason = over.empty() ? "a pin's fan-in to its lane did not route" : over;
            takeUp( r );
            return false;
        }

        return true;
    };

    // each river in turn planned round what the ones before it laid, its lanes laid through the guard, each pin
    // joined to its lane's end by the router (a river on the call's layer on that layer, another through a via
    // at each end; a second pass for the nets the first left open), and its copper held to the route quality
    // gate; a river that fails is taken up alone
    for( RIVER& r : rivers )
    {
        if( KopenapiJobCancelled() )
        {
            r.reason = "stopped";
            continue;
        }

        std::set<int> riverNets;

        for( const MEMBER& m : r.members )
            riverNets.insert( m.net );

        release( [&]( const PAD* aPad ) { return riverNets.count( aPad->GetNetCode() ) > 0; } );

        if( std::string why; !hold( r, why ) )
        {
            r.reason = why;
            continue;
        }

        r.planned = planRiver( r.members, r.layer, r.plan );

        if( !r.planned )
        {
            r.reason = r.plan.value( "reason", std::string( "not planned" ) );
            continue;
        }

        layRiver( r );
    }

    // the other nets' open connections across the laid rivers' ways or from pins where their fan-ins run, judged
    // with no hold on the board (a held via is a passenger's way out only while the rivers are laid): the rivers
    // stay when every one of them that fitted the route quality gate without them fits with them. Fitting with
    // them settles it at one solve; else they are taken up, and laid again when none of those fitted before
    // a stopped call keeps none of the bus
    if( KopenapiJobCancelled() )
    {
        for( RIVER& r : rivers )
        {
            if( r.laid )
                takeUp( r );

            r.laid = false;
            r.reason = "stopped";
        }
    }

    if( guardOthers && std::any_of( rivers.begin(), rivers.end(), []( const RIVER& r ) { return r.laid; } )
        && !( aArgs.value( "whole", false ) && std::any_of( rivers.begin(), rivers.end(), []( const RIVER& r ) { return !r.laid; } ) ) )
    {
        release( []( const PAD* ) { return true; } );
        std::map<std::string, std::vector<RIVER*>> byNet;

        for( RIVER& r : rivers )
        {
            if( !r.laid )
                continue;

            for( const CUT_CHECK& k : crossingOf( r ) )
            {
                if( byNet[k.net].empty() || byNet[k.net].back() != &r )
                    byNet[k.net].push_back( &r );
            }
        }

        std::set<std::string> crossing;

        for( const auto& [net, rs] : byNet )
            crossing.insert( net );

        static std::atomic<uint64_t> s_checks{ 0 };
        const std::string             warm = aArgs.value( "guard_warm", true ) ? "pcb_route_bus " + std::to_string( ++s_checks ) : "";
        // a solve that does not settle (cells still shared when it stops improving or at guard_rounds) proves
        // nothing: no river stays on it
        const int      rounds = aArgs.value( "guard_rounds", 80 );
        nlohmann::json row = { { "nets", crossing.size() } };
        nlohmann::json stats;
        const std::set<std::string> after = crossing.empty() ? crossing : clean( crossing, warm, rounds, &stats );
        auto           settled = []( const nlohmann::json& aStats ) { return aStats.value( "nets_sharing", 1 ) == 0; };
        auto           whyNot = [&]( const nlohmann::json& aStats, const char* aWith )
        {
            const std::string how = aStats.value( "stopped_no_better", false )
                                            ? "it stopped getting better"
                                            : "within " + std::to_string( rounds ) + " rounds";
            return std::string( "the nets round it did not settle " ) + aWith + " it: " + how;
        };
        const bool     settledAfter = crossing.empty() || settled( stats );
        row["fit_after"] = after.size();
        row["settled_after"] = settledAfter;

        if( aArgs.value( "guard_stats", false ) )
        {
            row["after"] = stats;
            row["crossing"] = crossing;
        }

        if( !settledAfter || after.size() < crossing.size() )
        {
            for( RIVER& r : rivers )
            {
                if( r.laid )
                    takeUp( r );
            }

            std::map<RIVER*, std::string> cut;
            std::string                   unproven;

            if( !settledAfter )
            {
                unproven = whyNot( stats, "with" );

                // a probe's answer: whether the nets round it settle without it either
                if( aArgs.value( "guard_stats", false ) )
                {
                    nlohmann::json beforeStats;
                    row["fit_before"] = clean( crossing, warm, rounds, &beforeStats ).size();
                    row["settled_before"] = settled( beforeStats );
                    row["before"] = beforeStats;
                }
            }
            else
            {
                nlohmann::json              beforeStats;
                const std::set<std::string> fitted = clean( crossing, warm, rounds, &beforeStats );
                row["fit_before"] = fitted.size();
                row["settled_before"] = settled( beforeStats );

                if( aArgs.value( "guard_stats", false ) )
                    row["before"] = beforeStats;

                if( !settled( beforeStats ) )
                    unproven = whyNot( beforeStats, "without" );

                for( const std::string& net : fitted )
                {
                    if( !unproven.empty() || after.count( net ) )
                        continue;

                    for( RIVER* r : byNet[net] )
                        cut[r] += ( cut[r].empty() ? "" : ", " ) + net;
                }
            }

            for( RIVER& r : rivers )
            {
                if( !r.laid )
                    continue;

                if( KopenapiJobCancelled() )
                {
                    r.laid = false;
                    r.reason = "stopped";
                    continue;
                }

                if( !unproven.empty() )
                {
                    r.laid = false;
                    r.reason = "not proven to cut nothing off: " + unproven;
                    continue;
                }

                if( auto it = cut.find( &r ); it != cut.end() )
                {
                    r.laid = false;
                    r.reason = "it would cut off " + it->second + ": fitting with the nets round it within the route "
                               "quality gate before it, not after";
                    continue;
                }

                if( aArgs.value( "whole", false ) && !cut.empty() )
                    continue;

                release( []( const PAD* ) { return true; } );

                if( std::string why; !hold( r, why ) )
                {
                    r.laid = false;
                    r.reason = why;
                    continue;
                }

                layRiver( r );
            }

            row["relaid"] = unproven.empty() && cut.empty();
        }

        checked.push_back( row );
    }

    release( []( const PAD* ) { return true; } );

    // a held via cut the pours it pierced (they gave way, as to the router's vias): filled again without it
    if( std::any_of( board->Zones().begin(), board->Zones().end(), []( ZONE* z ) { return z->NeedRefill(); } ) )
        refillPours( *context, board );
    out["passengers"] = passengers;
    out["checked_across"] = checked;
    out["members"] = rows;
    out["fan_in"] = fanIn.size() ? fanIn[0] : nlohmann::json();
    out["fan_ins"] = fanIn;
    const bool laid = allLaid();

    // whole: a river that failed leaves its members walled in by the others' copper; then none of the bus stays
    // (members in no river are the router's anyway)
    if( !laid && aArgs.value( "whole", false )
        && std::any_of( rivers.begin(), rivers.end(), []( const RIVER& r ) { return !r.laid; } ) )
    {
        const std::string reason = why();

        for( RIVER& r : rivers )
        {
            if( r.laid )
            {
                takeUp( r );
                r.laid = false;
                r.reason = "taken up with the bus: another of its rivers failed";
            }
        }

        return answer( false, reason );
    }

    return answer( laid, laid ? std::string() : why() );
}


KOPENAPI_REGISTER( "pcb_route_bus",
                   "A bus laid as rivers: the members grouped by the sides of the two parts their pins leave from; in "
                   "each river's ends the open pins among its pins that are not its members (passengers: other nets', the "
                   "bus's in other rivers or none) hold a via's room straight out of their pads while the rivers are laid, "
                   "taken out after (answer passengers: pad, net, held; a via that would leave a member's pin beside it "
                   "no track's room is no hold: then pcb_fanout's staggered fan, else held false and the cut-off check "
                   "judges it, or with guard_others false the river is not laid); in "
                   "each group the longest run of members in the same order at both ends on layer, the longest of the "
                   "rest on second_layer (a via at each end of each). Each river in turn: its way planned as one wire as "
                   "wide as its members side by side (track width and clearance from the rules) round what the rivers "
                   "before it laid, each other net's open connection it cuts costing it two vias (via_cost_mm, as pcb_route's; a "
                   "net with a pour joins through it), the members on its parallel lanes in the order their pins lie at both ends, each "
                   "joined to its pins by a short fan-in, laid through pcb_track_add's guard and held to the route "
                   "quality gate, and taken up when it cuts off another net's connection (across its way, or from a pin where its fan-ins run) that fitted the gate before it; a river that fails is taken up alone (laid: every member in a laid river). Every net joins two pads, one on each of the "
                   "same two parts. Answer: laid, reason, way [[x, y]] (the wire's corners), start, end, width_mm, "
                   "pitch_mm, wire_mm (the first river's), rivers [{layer, nets, laid, reason, way, no_room_at: the parts with no seat for the wire in front of their pins}], left (members no "
                   "river laid: the router's), members [{net, layer, lane, laid, points (the lane, mm), refused}], fan_ins [{layer, passes [{nets, status, routed, connections, failed [{net, from, to, reason}]}], open, dead_ends: copper of the members a fan-in left leading nowhere (the lane past where it joins), cut back}], plan_ms, ms",
                   R"json({"type":"object","properties":{
                        "nets":{"type":"array","items":{"type":"string"},"minItems":2},
                        "layer":{"type":"string","default":"F.Cu"},
                        "via_cost_mm":{"type":"number","minimum":0,"description":"mm of track a via costs; each other net's open connection the way cuts costs two (default from the rules, as pcb_route's)"},
                        "second_layer":{"type":"string","description":"the layer of a second river (default the other outer layer; \"\" none): members whose order changes between the ends go there, a via at each end"},
                        "guard_others":{"type":"boolean","default":true,"description":"when the rivers are laid (all of them with whole), the other nets' open connections across their ways or from a pin in their fan-in zones (the box over a river's members' pins and the wire's tip at each end) solved together by pcb_route_oracle_joint within the route quality gate (max 4 vias, quality_max_detour) with the rivers; when some do not fit, again without them: a river that one of those fitting without it crosses is taken up, the rest laid again (answer checked_across: nets, fit_after, fit_before, relaid)"},
                        "guard_nets":{"type":"array","items":{"type":"string"},"description":"the nets the cut-off check judges (default every net; pcb_route's river pass gives its call's nets)"},
                        "guard_rounds":{"type":"integer","minimum":1,"default":80,"description":"the cut-off check's solve cap: a solve with no cell shared before it stops getting better (5 rounds with no better solution) or reaches these rounds settles; one that does not proves nothing and the rivers are taken up (not proven to cut nothing off)"},
                        "guard_warm":{"type":"boolean","default":true,"description":"the solve without the rivers starts from the cell histories of the one with them"},
                        "dead_ends":{"type":"boolean","default":true,"description":"after a river's fan-ins, the members' copper this call laid that leads nowhere (the lane past where a fan-in joins it) is cut back to where the net joins it, else removed (fan_ins dead_ends); false leaves it (pcb_route's river pass: it cuts back after its routing)"},
                        "guard_reroute":{"type":"string","enum":["all","sharing"],"default":"sharing","description":"the cut-off check's solves: pcb_route_oracle_joint's reroute (sharing: only the nets still sharing a cell each round; all: every net, passing those whose way could not change)"},
                        "guard_stats":{"type":"boolean","default":false,"description":"checked_across also gives the crossing nets, each solve's ms, build_ms, negotiate_ms, rounds, converged, work_m, stopped_no_better, region, sharing (the nets left on a shared cell) (after, before), and the solve without the river when the one with it did not settle"},
                        "whole":{"type":"boolean","default":false,"description":"laid whole or not at all: when a river fails, what the others laid is taken up too (pcb_route's river pass)"},
                        "quality_max_detour":{"type":"number","default":2,"description":"the route quality gate: a river whose member's way (fan-ins and lane) is longer than this times its straight distance plus quality_detour_slack_mm is not laid"},
                        "quality_detour_slack_mm":{"type":"number","default":5},
                        "cell_mm":{"type":"number","default":0.05,"minimum":0.01},
                        "dry_run":{"type":"boolean","default":false,"description":"plan the way and the lanes, lay nothing"}
                   },"required":["nets"],"additionalProperties":false})json"_json,
                   false, h_pcb_route_bus, 600 );

KOPENAPI_REGISTER( "pcb_route_oracle_joint",
                   "Whether every connection still open on the board fits at once, decided apart from the router: "
                   "each net's islands are joined on the pessimistic grid of pcb_route_oracle (a track of the "
                   "rules' narrowest width for the net, its via), all nets negotiating for room round by round "
                   "(a cell another net's new track or via keeps out costs more each round it stays shared). "
                   "converged: every net joined and no cell shared, so the paths laid together keep the rules' "
                   "clearances (lay them and run DRC to prove it). Otherwise per net: joined, cells_shared. "
                   "result[]: net, islands, joined, cells_shared, islands_without_cells (an island with no cell a track centre of the net may take on the pessimistic grid, named by its pad: never joined at this cell), width_mm, via_mm, paths (per joined island: "
                   "[{at, layer}], a layer change is a via), paths_over_limits (max_vias / max_detour), over_by (vias, length or both), over_worst {vias, length_mm, most_mm} of the path most over; rounds[]: nets_sharing, cells_shared, nets_unjoined, nets_over_limits, nets_routed, ms and slowest {net, ms, work_m, wide, over, sharing} (of the round before), length_mm; "
                   "nets_over_limits: converged needs none; stopped_blind (stop_blind); widths_as_min (every net solved at its minimum width); stalled (no net shares, those over the "
                   "limits no better for 3 rounds with their vias as dear as they get: the rounds end); "
                   "build_ms (the grids), negotiate_ms",
                   R"json({"type":"object","properties":{
                        "nets":{"type":"array","items":{"type":"string"},"description":"only these nets (default every net with more than one island)"},
                        "region":{"type":"array","items":{"type":"array","items":{"type":"number"},"minItems":4,"maxItems":4},"description":"boxes [x0, y0, x1, y1] mm: the grid covers them only, the copper outside stays fixed; a net joins its islands that reach a box (result islands_outside: those that do not), its paths inside the boxes; answer region {boxes, cells}"},
                        "vias":{"type":"boolean","default":true},
                        "layers":{"type":"array","items":{"type":"string"},"description":"copper layers the paths may run on (default all); a via still passes the others"},
                        "zones_yield":{"type":"boolean","default":true,"description":"zone fills shut no via (a refill clears round it); tracks keep out of them"},
                        "cell_mm":{"type":"number","default":0.05,"minimum":0.005},
                        "grid_align":{"type":"string","enum":["board","pads"],"default":"board","description":"board: the cells anchored at the board outline (a region's cells are the board's); pads: shifted so the pins with no room to spare (neighbours of other nets whose pitch leaves less than a cell over two tracks side by side) have their centre on a cell centre: their tracks run on the pins' axes"},
                        "width":{"type":"string","enum":["min","opt"],"default":"min","description":"the track width each net is solved at: the rules' minimum, or their preferred width (as pcb_track_add lays a track without width_mm)"},
                        "max_cells_m":{"type":"number","default":6,"description":"millions of cells per layer at most: the cell grows to fit"},
                        "margin_mm":{"type":"number","default":3,"description":"a net's search window round its copper (the whole board when it fails, and for a net still sharing whose search took a cell on the window's edge: a way round may lie past it)"},
                        "via_cost_mm":{"type":"number","default":1},
                        "rounds":{"type":"integer","default":40},
                        "present":{"type":"number","default":0.5,"description":"what sharing a cell costs in the first negotiated round, in steps"},
                        "present_growth":{"type":"number","default":1.6},
                        "via_share":{"type":"number","default":1,"minimum":0,"description":"the present factor's weight on a via in shared room, against a track cell's; 0.25 with present 5 and present_max 100 settles some boxes full of crossing nets sooner"},
                        "present_max":{"type":"number","default":1000,"description":"the present factor grows to this at most"},
                        "max_vias":{"type":"integer","default":0,"description":"pcb_route's quality limit: a path with more vias on its way (its own and those of a one-pad island it joins, a cut piece) is over the limits; its net looks again each round with its vias twice as dear (64x at most). 0: no limit"},
                        "max_detour":{"type":"number","default":0,"description":"pcb_route's quality limit: a path longer than this times the straight way between its ends plus detour_slack_mm is over the limits, and a search steps only where a way from a pad joined to a pad left could stay within it (not over 64 such pad pairs). 0: no limit"},
                        "detour_slack_mm":{"type":"number","default":5},
                        "patience":{"type":"integer","minimum":0,"default":0,"description":"end the rounds after this many with no solution better than the best (fewer unjoined or over the limits, then less shared and length): answer stopped_no_better; 0 never"},
                        "stop_blind":{"type":"boolean","default":false,"description":"stop after the first round when an island has no cell a track of its net may take (it is never joined at this width): answer stopped_blind"},
                        "stop_refused":{"type":"object","properties":{"net":{"type":"string"},"others":{"type":"integer","minimum":0,"default":0}},"description":"stop as soon as the refusal is certain: a net is not joined when routed alone, or nets are over max_vias / max_detour alone and in each of the rounds that make their vias dearer: net itself, more than others of them, or any while width opt is wider than the minimum (answer stopped_refused, result refused_alone unjoined / over_limits)"},
                        "history":{"type":"number","default":1},
                        "warm":{"type":"string","description":"a key: the cell histories this solve ends with are kept under it, and a later solve with the same key on the same grid starts from them and from its last price of a shared cell (answer warm true) instead of from none; one key is kept at a time"},
                        "reroute":{"type":"string","enum":["all","every","sharing"],"default":"all","description":"each round reroute every net (all: passing a net whose path costs no more than when it was routed and in whose search window no copper was taken away since, its search would find the same way; every: none passed), or only those that share"},
                        "max_work_m":{"type":"number","default":20000,"description":"millions of search steps at most"},
                        "paths":{"type":"boolean","default":true},
                        "kept_ways":{"type":"array","items":{"type":"object","properties":{"net":{"type":"string"},"layer":{"type":"string"},"a":{"type":"array","items":{"type":"number"}},"b":{"type":"array","items":{"type":"number"}},"width_mm":{"type":"number"},"clearance_mm":{"type":"number"}}},"description":"ways out kept open for pads whose connections wait: segments a to b of that width on that layer, whose free cells within clearance_mm go to that net alone (as its own copper would): no other net's track there, no other net's via even by its own pad (answer kept_ways: cells_given, cells_held by net)"},
                        "pull":{"type":"boolean","default":true,"description":"a path of a net no other net shares with: its staircases pulled into a straight and a diagonal leg over cells it may take"},
                        "claim_slack_mm":{"type":"number","minimum":0,"description":"the margin on each claim for centres off the true line (default a cell's diagonal: converged paths then keep the clearances; less: only DRC of the laid paths proves it)"},
                        "yield_tracks":{"type":"array","items":{"type":"string"},"description":"nets whose tracks and vias are no obstacle (their pads are): a guide path through copper that may move; such paths are not legal"},
                        "cuts":{"type":"boolean","default":true,"description":"when not converged: the rectangle round a hot square whose boundary most outnumbers the tracks that fit (cut.proves_impossible)"},
                        "cut_max_mm":{"type":"number","default":15}},
                        "required":[]})json"_json,
                   false, h_pcb_route_oracle_joint, 1800 );
