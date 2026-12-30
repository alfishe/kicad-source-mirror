#include "route_grid.h"
#include "route_raster.h"
#include "route_timeline.h"
#include "kopenapi_pcb.h"

#include <kicadopenapi_memory.h>

#include <base_units.h>
#include <board.h>
#include <board_design_settings.h>
#include <drc/drc_engine.h>
#include <footprint.h>
#include <geometry/shape_circle.h>
#include <geometry/shape_segment.h>
#include <netclass.h>
#include <pad.h>
#include <pcb_shape.h>
#include <pcb_track.h>
#include <zone.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <climits>
#include <cstdio>
#include <functional>
#include <future>
#include <limits>
#include <map>
#include <numeric>
#include <optional>
#include <deque>
#include <queue>
#include <set>
#include <thread>
#include <tuple>
#include <unordered_map>
#include <unordered_set>

namespace
{

using CLOCK = std::chrono::steady_clock;

double msSince( CLOCK::time_point aFrom )
{
    return std::chrono::duration<double, std::milli>( CLOCK::now() - aFrom ).count();
}

constexpr int DX[8] = { 1, 1, 0, -1, -1, -1, 0, 1 };
constexpr int DY[8] = { 0, 1, 1, 1, 0, -1, -1, -1 };
constexpr int NO_DIR = 8;

// a cell fought over in a round costs this much more for good
constexpr float HIST_STEP = 1.0f;

// rounds with no fewer nets crowded than before them: negotiation is over
constexpr size_t STALL_ROUNDS = 12;
constexpr int    STALL_AFTER = 12;   ///< before that sharing is still cheap: nobody had to move yet

// the guide: tiles of about this size, open to a class of track when this share of their cells is
// free; nets reaching more than GUIDE_SPAN tiles are searched toward the tiles' distance
constexpr double TILE_MM = 1.0;
constexpr float  GUIDE_OPEN = 0.05f;
constexpr int    GUIDE_SPAN = 4;

// a search toward more ends than this finds the nearest through buckets of cells
constexpr size_t END_BUCKETS_FROM = 256;

// more legs than this to bound a search by (an end left x a pad of the tree): unbounded
constexpr size_t BOUND_FOCI_MAX = 64;

// the guides one variant keeps (recomputed when dropped: the same values)
constexpr size_t GUIDE_CACHE_BYTES = 128u << 20;

// an end whose free cells run out within this many states is in a pocket of fixed copper
constexpr size_t POCKET_STATES = 20000;

/// @brief Sizes shared by nets: one obstacle map each
struct SIZES
{
    int halfWidth = 0;
    int clearance = 0;
    int viaRadius = 0;
    int viaDrill = 0;

    auto Key() const { return std::make_tuple( halfWidth, clearance, viaRadius, viaDrill ); }
};

/// @brief Cells within a radius of a centre, as a half width per row
struct DISK
{
    int              r = 0;
    std::vector<int> half;   ///< per dy + r: the farthest dx inside, -1 none

    /// aSlack (cells squared) widens the test: a diagonal step between two cells just outside
    /// passes as close as sqrt( d * d - 0.5 ) to the centre
    explicit DISK( double aRadiusCells, double aSlack = 0.0 )
    {
        r = std::max( 0, (int) std::ceil( std::sqrt( aRadiusCells * aRadiusCells + aSlack ) ) );
        const double rr = aRadiusCells * aRadiusCells + aSlack;
        half.assign( 2 * r + 1, -1 );

        for( int dy = -r; dy <= r; ++dy )
        {
            for( int dx = r; dx >= 0; --dx )
            {
                if( (double) dx * dx + (double) dy * dy < rr )
                {
                    half[dy + r] = dx;
                    break;
                }
            }
        }
    }
};

/// @brief A shape a map was made of: copper of an owner (-1 none may pass) and how far its cells reach
struct MARK
{
    std::shared_ptr<const SHAPE> shape;
    int                          inflate;
    int32_t                      owner;
};

/// @brief The board as the search sees it: read once, shared by every variant, never written
struct WORLD
{
    PLAN_GRID grid;
    int       L = 0;
    size_t    cells = 0;
    int       h2h = 0;
    int       holeClearance = 0;

    std::vector<SIZES>                sizes;
    std::vector<std::vector<int32_t>> track;   ///< per sizes: L * cells; 0 free, net: only that net, -1 none
    std::vector<std::vector<int32_t>> via;     ///< per sizes: cells
    std::vector<uint8_t>              fine;    ///< cells near a fine-pitch package
    std::vector<uint8_t>              rows;    ///< cells between the two pin rows of a connector
    std::vector<uint8_t>              body;    ///< cells inside a fine-pitch package's ring of pins
    std::vector<uint32_t>             keep;    ///< cells around chips (a bit each) where only their own nets' vias go
    std::vector<uint16_t>             away;    ///< cells: distance in cells to the nearest chip pad, up to viaAway; empty none
    std::vector<int32_t>              endOf;   ///< states a net's track there stays inside its end copper: that net

    /// @brief Deep inside its own end's copper a path crowds nobody: the end's copper is there anyway
    bool InOwnEnd( uint32_t aState, int aNet ) const { return endOf[aState] == aNet; }

    /// @brief While the world is built: the shapes of each map (sizes x plane: the track layers, then
    /// the vias), their reach over the exact distance (slack) and the board's outline
    std::vector<std::vector<MARK>> marks;
    int                            planes = 0;
    int                            slack = 0;
    SHAPE_POLY_SET                 outline;

    using EXIT = GRID_EXIT;

    struct NET
    {
        int                                code = 0;
        int                                sizes = 0;
        bool                               vias = false;
        std::vector<std::vector<uint32_t>> ends;      ///< states of each end
        std::vector<std::array<int, 4>>    endBox;    ///< cells: x0 y0 x1 y1
        double                             span = 0;  ///< half perimeter of the ends' box, cells
        bool                               finePitch = false;
        std::vector<bool>                  walled;    ///< per end: fixed copper parts it from the other ends
        std::vector<GRID_WALL>             walls;     ///< the walled ends: room and what closes it
        uint32_t                           chips = 0; ///< the chips (keep bits) it has a pad on
        std::vector<std::pair<int, int>>   holes;     ///< cells of its through-hole ends (on every layer already)
        int                                group = -1;
        int                                rank = 0;
        std::vector<EXIT>                  exits;
        std::vector<uint8_t>               corridor;  ///< per layer * tile: 1 on its coarse route (GRID_PARAMS::corridorCost)
    };

    std::vector<NET> nets;

    // the coarse grid for the guide: tiles of tile x tile cells
    int                               tile = 0;
    int                               tnx = 0, tny = 0;
    std::vector<std::vector<float>>   tileFree;   ///< per sizes: L * tiles: share of cells any net's track may use
    std::vector<std::vector<uint8_t>> tileVia;    ///< per sizes: tiles: a via fits somewhere inside

    int TileOf( int aCell ) const { return ( aCell / grid.nx / tile ) * tnx + aCell % grid.nx / tile; }

    bool TrackOk( int aSizes, uint32_t aState, int aNet ) const
    {
        const int32_t id = track[aSizes][aState];
        return id == 0 || id == aNet;
    }

    bool ViaOk( int aSizes, uint32_t aCell, int aNet ) const
    {
        const int32_t id = via[aSizes][aCell];
        return id == 0 || id == aNet;
    }
};


/// @brief Each end's free cells flooded a little way: an end that runs out of room before it meets
/// all the other ends is walled in by fixed copper, and no search needs to find that out again
void findPockets( WORLD& aWorld )
{
    const PLAN_GRID& g = aWorld.grid;
    const size_t     cells = aWorld.cells;

    auto check = [&]( WORLD::NET& aNet )
    {
        const int k = aNet.sizes;
        aNet.walled.assign( aNet.ends.size(), false );
        aNet.walls.clear();

        auto open = [&]( uint32_t s ) { return aWorld.TrackOk( k, s, aNet.code ) || aWorld.InOwnEnd( s, aNet.code ); };

        for( size_t e = 0; e < aNet.ends.size(); ++e )
        {
            if( aNet.ends[e].size() > POCKET_STATES )
                continue;

            std::unordered_set<uint32_t> seen( aNet.ends[e].begin(), aNet.ends[e].end() );
            std::vector<uint32_t>        todo( aNet.ends[e].begin(), aNet.ends[e].end() );
            // (owner, plane, octant round the end) -> nearest closed state, count: overlapping halos
            // of several nets leave no owner (-1), the octants still part what closes it
            std::map<std::tuple<int32_t, bool, int>, std::pair<uint32_t, int>> closedBy;
            std::unordered_set<uint64_t>                                       closedCells;

            VECTOR2I centre( 0, 0 );

            for( uint32_t s : aNet.ends[e] )
                centre += g.Centre( (int) ( s % cells ) ) / (int) aNet.ends[e].size();

            auto closed = [&]( uint32_t n, bool aVia )
            {
                const int32_t  owner = aVia ? aWorld.via[k][n % cells] : aWorld.track[k][n];
                const VECTOR2I d = g.Centre( (int) ( n % cells ) ) - centre;
                const int      octant = (int) std::floor( ( std::atan2( (double) d.y, (double) d.x ) + M_PI ) / ( M_PI / 4 ) ) % 8;
                auto [it, fresh] = closedBy.try_emplace( { owner, aVia, octant }, n | ( aVia ? 0x80000000u : 0 ), 0 );

                if( closedCells.size() < 1024 )
                    closedCells.insert( ( (uint64_t) aVia << 32 ) | ( aVia ? n % cells : n ) );
                it->second.second++;

                if( !fresh )
                {
                    const uint32_t was = it->second.first & 0x7fffffffu;

                    if( ( g.Centre( (int) ( n % cells ) ) - centre ).SquaredEuclideanNorm()
                        < ( g.Centre( (int) ( was % cells ) ) - centre ).SquaredEuclideanNorm() )
                    {
                        it->second.first = n | ( aVia ? 0x80000000u : 0 );
                    }
                }
            };

            while( !todo.empty() && seen.size() <= POCKET_STATES )
            {
                const uint32_t s = todo.back();
                todo.pop_back();
                const int l = (int) ( s / cells ), i = (int) ( s % cells );
                const int x = i % g.nx, y = i / g.nx;

                auto visit = [&]( uint32_t n )
                {
                    if( !open( n ) )
                        closed( n, false );
                    else if( seen.insert( n ).second )
                        todo.push_back( n );
                };

                for( int d = 0; d < 8; ++d )
                {
                    const int nx = x + DX[d], ny = y + DY[d];

                    if( nx < 0 || ny < 0 || nx >= g.nx || ny >= g.ny )
                        continue;

                    if( ( d & 1 ) && !open( (uint32_t) ( (size_t) l * cells + g.Index( nx, y ) ) )
                        && !open( (uint32_t) ( (size_t) l * cells + g.Index( x, ny ) ) ) )
                    {
                        continue;
                    }

                    visit( (uint32_t) ( (size_t) l * cells + g.Index( nx, ny ) ) );
                }

                if( aNet.vias && aWorld.L > 1 )
                {
                    if( aWorld.ViaOk( k, (uint32_t) i, aNet.code ) )
                    {
                        for( int to = 0; to < aWorld.L; ++to )
                            visit( (uint32_t) ( (size_t) to * cells + i ) );
                    }
                    else
                    {
                        closed( (uint32_t) i, true );
                    }
                }
            }

            if( seen.size() > POCKET_STATES )
                continue;

            for( size_t o = 0; o < aNet.ends.size() && !aNet.walled[e]; ++o )
            {
                aNet.walled[e] = o != e && !aNet.ends[o].empty()
                                 && std::none_of( aNet.ends[o].begin(), aNet.ends[o].end(),
                                                  [&]( uint32_t s ) { return seen.count( s ) > 0; } );
            }

            if( !aNet.walled[e] )
                continue;

            GRID_WALL wall;
            wall.end = (int) e;
            wall.room = seen.size();
            std::set<int> layers;

            for( uint32_t s : aNet.ends[e] )
                layers.insert( (int) ( s / cells ) );

            wall.layers = (int) layers.size();

            for( const auto& [key, nearby] : closedBy )
            {
                const int32_t  owner = std::get<0>( key );
                const bool     via = nearby.first & 0x80000000u;
                const uint32_t n = nearby.first & 0x7fffffffu;
                wall.by.push_back( { owner, g.Centre( (int) ( n % cells ) ), via ? -1 : (int) ( n / cells ), nearby.second } );
            }

            for( uint64_t c : closedCells )
            {
                const bool     via = c >> 32;
                const uint32_t n = (uint32_t) c;
                wall.closed.emplace_back( g.Centre( (int) ( n % cells ) ), via ? -1 : (int) ( n / cells ) );
            }

            // the nearest first
            std::sort( wall.by.begin(), wall.by.end(),
                       [&]( const GRID_WALL::BY& a, const GRID_WALL::BY& b )
                       { return ( a.at - centre ).SquaredEuclideanNorm() < ( b.at - centre ).SquaredEuclideanNorm(); } );
            aNet.walls.push_back( std::move( wall ) );
        }
    };

    const size_t threads = std::max( 1u, std::thread::hardware_concurrency() );
    std::vector<std::future<void>> jobs;

    for( size_t t = 0; t < threads; ++t )
    {
        jobs.push_back( std::async( std::launch::async,
                                    [&, t]
                                    {
                                        for( size_t n = t; n < aWorld.nets.size(); n += threads )
                                            check( aWorld.nets[n] );
                                    } ) );
    }

    for( auto& job : jobs )
        job.get();
}


inline void own( int32_t& aCell, int32_t aOwner );


/// @brief A second lattice half a cell off the first, for fine-pitch pads the first walls in: a
/// pad whose way out runs between the cell centres (its part off the grid's phase) leaves along
/// it.  The copper from inside the pad to a free cell of the grid is fixed before the search (an
/// exit) and the end starts on that cell; other nets keep their clearance from it.  Only walled ends
/// at fine-pitch parts are tried, each in a window round its pad, so the cost stays local; the
/// distances there are exact (the shapes the maps were made of, without their slack)
std::pair<int, int> halfCellExits( WORLD& aWorld, const std::vector<GRID_NET>& aNets, const GRID_PARAMS& aParams )
{
    int tried = 0, won = 0;

    const PLAN_GRID& g = aWorld.grid;
    const size_t     cells = aWorld.cells;
    const int        half = g.cell / 2;
    const bool       outlined = aWorld.outline.OutlineCount() > 0;

    for( size_t n = 0; n < aWorld.nets.size() && n < aNets.size(); ++n )
    {
        WORLD::NET& net = aWorld.nets[n];
        const int   k = net.sizes;
        const int   hw = aWorld.sizes[k].halfWidth;

        for( size_t e = 0; e < net.ends.size() && e < aNets[n].ends.size(); ++e )
        {
            PAD* pad = dynamic_cast<PAD*>( aNets[n].ends[e] );
            int  cx = 0, cy = 0;

            if( !net.walled[e] || !pad || !g.CellOf( pad->GetPosition(), cx, cy ) || !aWorld.fine[g.Index( cx, cy )] )
                continue;

            tried++;

            const VECTOR2I size = pad->GetBoundingBox().GetSize();
            const int      R = std::min( 40, (int) std::ceil( ( std::max( size.x, size.y ) / 2.0 + pcbIUScale.mmToIU( 1.0 ) ) / g.cell ) );
            const int      W = 2 * R + 1;
            const BOX2I    window( g.Centre( cx - R, cy - R ) - VECTOR2I( g.cell, g.cell ),
                                   VECTOR2I( ( W + 1 ) * g.cell, ( W + 1 ) * g.cell ) );

            std::set<uint32_t> others;

            for( size_t o = 0; o < net.ends.size(); ++o )
            {
                if( o != e )
                    others.insert( net.ends[o].begin(), net.ends[o].end() );
            }

            // a cell of the grid with room: it meets another end, or the room is too big to be a pocket
            std::map<uint32_t, bool> roomy;

            auto hasRoom = [&]( uint32_t aStart )
            {
                auto [it, fresh] = roomy.try_emplace( aStart, false );

                if( !fresh )
                    return it->second;

                auto open = [&]( uint32_t s ) { return aWorld.TrackOk( k, s, net.code ) || aWorld.InOwnEnd( s, net.code ); };
                std::unordered_set<uint32_t> seen = { aStart };
                std::vector<uint32_t>        todo = { aStart };

                while( !todo.empty() && !it->second )
                {
                    const uint32_t s = todo.back();
                    todo.pop_back();

                    if( others.count( s ) || seen.size() > POCKET_STATES )
                    {
                        it->second = true;
                        break;
                    }

                    const int l = (int) ( s / cells ), i = (int) ( s % cells );
                    const int x = i % g.nx, y = i / g.nx;

                    for( int d = 0; d < 8; ++d )
                    {
                        const int nx = x + DX[d], ny = y + DY[d];

                        if( nx < 0 || ny < 0 || nx >= g.nx || ny >= g.ny )
                            continue;

                        if( ( d & 1 ) && !open( (uint32_t) ( (size_t) l * cells + g.Index( nx, y ) ) )
                            && !open( (uint32_t) ( (size_t) l * cells + g.Index( x, ny ) ) ) )
                        {
                            continue;
                        }

                        const uint32_t to = (uint32_t) ( (size_t) l * cells + g.Index( nx, ny ) );

                        if( open( to ) && seen.insert( to ).second )
                            todo.push_back( to );
                    }

                    if( net.vias && aWorld.L > 1 && aWorld.ViaOk( k, (uint32_t) i, net.code ) )
                    {
                        for( int to = 0; to < aWorld.L; ++to )
                        {
                            const uint32_t t = (uint32_t) ( (size_t) to * cells + i );

                            if( open( t ) && seen.insert( t ).second )
                                todo.push_back( t );
                        }
                    }
                }

                return it->second;
            };

            std::optional<WORLD::EXIT> found;

            for( int l = 0; l < aWorld.L && !found; ++l )
            {
                const PCB_LAYER_ID layer = aParams.layers[l];

                if( std::none_of( net.ends[e].begin(), net.ends[e].end(), [&]( uint32_t s ) { return (int) ( s / cells ) == l; } )
                    || !pad->FlashLayer( layer ) )
                {
                    continue;
                }

                const std::shared_ptr<SHAPE> copper = pad->GetEffectiveShape( layer );
                std::vector<const MARK*>     nearby;

                for( const MARK& m : aWorld.marks[(size_t) k * aWorld.planes + l] )
                {
                    BOX2I bb = m.shape->BBox();
                    bb.Inflate( m.inflate );

                    if( m.owner != net.code && bb.Intersects( window ) )
                        nearby.push_back( &m );
                }

                auto freeAt = [&]( const VECTOR2I& p )
                {
                    if( outlined && !aWorld.outline.Contains( p ) )
                        return false;

                    return std::none_of( nearby.begin(), nearby.end(),
                                         [&]( const MARK* m ) { return m->shape->Collide( p, m->inflate - aWorld.slack ); } );
                };

                auto freeSeg = [&]( const VECTOR2I& a, const VECTOR2I& b )
                {
                    if( outlined && ( !aWorld.outline.Contains( a ) || !aWorld.outline.Contains( b ) ) )
                        return false;

                    const SEG sg( a, b );
                    return std::none_of( nearby.begin(), nearby.end(),
                                         [&]( const MARK* m ) { return m->shape->Collide( sg, m->inflate - aWorld.slack ); } );
                };

                for( const VECTOR2I& phase : { VECTOR2I( half, half ), VECTOR2I( half, 0 ), VECTOR2I( 0, half ) } )
                {
                    if( found )
                        break;

                    auto at = [&]( int aCell ) { return g.Centre( cx - R + aCell % W, cy - R + aCell / W ) + phase; };

                    std::vector<int> parent( (size_t) W * W, -2 );   // -2 not seen, -1 a start inside the pad
                    std::deque<int>  todo;

                    for( int c = 0; c < W * W; ++c )
                    {
                        if( copper && copper->Collide( at( c ), 0 ) && freeAt( at( c ) ) )
                        {
                            parent[c] = -1;
                            todo.push_back( c );
                        }
                    }

                    while( !todo.empty() && !found )
                    {
                        const int      c = todo.front();
                        const VECTOR2I p = at( c );
                        const int      bx = cx - R + c % W, by = cy - R + c / W;
                        todo.pop_front();

                        // onto the grid: the cells half a cell away
                        for( int hy = 0; hy <= ( phase.y ? 1 : 0 ) && !found; ++hy )
                        {
                            for( int hx = 0; hx <= ( phase.x ? 1 : 0 ) && !found; ++hx )
                            {
                                const int x = bx + hx, y = by + hy;

                                if( x < 0 || y < 0 || x >= g.nx || y >= g.ny )
                                    continue;

                                const uint32_t state = (uint32_t) ( (size_t) l * cells + g.Index( x, y ) );

                                if( !aWorld.TrackOk( k, state, net.code ) || !freeSeg( p, g.Centre( x, y ) ) || !hasRoom( state ) )
                                    continue;

                                WORLD::EXIT exit;
                                exit.end = (int) e;
                                exit.state = state;
                                exit.track.layer = layer;
                                exit.track.points.push_back( g.Centre( x, y ) );

                                for( int q = c; q >= 0; q = parent[q] )
                                    exit.track.points.push_back( at( q ) );

                                std::reverse( exit.track.points.begin(), exit.track.points.end() );

                                // corners only where the direction changes
                                std::vector<VECTOR2I> corners;

                                for( const VECTOR2I& pt : exit.track.points )
                                {
                                    if( corners.size() >= 2 )
                                    {
                                        const VECTOR2I d1 = corners.back() - corners[corners.size() - 2], d2 = pt - corners.back();

                                        if( (int64_t) d1.x * d2.y == (int64_t) d1.y * d2.x && (int64_t) d1.x * d2.x + (int64_t) d1.y * d2.y > 0 )
                                        {
                                            corners.back() = pt;
                                            continue;
                                        }
                                    }

                                    corners.push_back( pt );
                                }

                                exit.track.points = std::move( corners );
                                found = std::move( exit );
                            }
                        }

                        for( int d = 0; d < 8 && !found; ++d )
                        {
                            const int nx = c % W + DX[d], ny = c / W + DY[d];

                            if( nx < 0 || ny < 0 || nx >= W || ny >= W || parent[ny * W + nx] != -2 )
                                continue;

                            if( freeSeg( p, at( ny * W + nx ) ) )
                            {
                                parent[ny * W + nx] = c;
                                todo.push_back( ny * W + nx );
                            }
                        }
                    }
                }
            }

            if( !found )
                continue;

            const int i = (int) ( found->state % cells );
            net.ends[e] = { found->state };
            net.endBox[e] = { i % g.nx, i / g.nx, i % g.nx, i / g.nx };
            net.walled[e] = false;
            net.walls.erase( std::remove_if( net.walls.begin(), net.walls.end(), [&]( const GRID_WALL& w ) { return w.end == (int) e; } ),
                             net.walls.end() );

            // the exit's copper: the other nets keep their clearance from it
            const int    l = (int) ( found->state / cells );
            const size_t offset = (size_t) l * cells;

            for( size_t z = 0; z < aWorld.sizes.size(); ++z )
            {
                const SIZES& sz = aWorld.sizes[z];
                const int    clearance = std::max( sz.clearance, aWorld.sizes[k].clearance );

                for( size_t q = 1; q < found->track.points.size(); ++q )
                {
                    const SHAPE_SEGMENT seg( found->track.points[q - 1], found->track.points[q], 2 * hw );
                    std::vector<int32_t>& map = aWorld.track[z];
                    g.Each( seg, clearance + sz.halfWidth + aWorld.slack, offset, [&]( size_t c ) { return map[c] < 0; },
                            [&]( size_t c ) { own( map[c], net.code ); } );

                    if( sz.viaRadius > 0 )
                    {
                        std::vector<int32_t>& vias = aWorld.via[z];
                        g.Each( seg, clearance + sz.viaRadius + aWorld.slack, 0, [&]( size_t c ) { return vias[c] < 0; },
                                [&]( size_t c ) { own( vias[c], net.code ); } );
                    }
                }
            }

            net.exits.push_back( std::move( *found ) );
            won++;
        }
    }

    return { tried, won };
}


/// @brief The coarse grid: how open each tile is to each class of track, where a via fits
void buildTiles( WORLD& aWorld )
{
    const PLAN_GRID& g = aWorld.grid;
    aWorld.tile = std::max( 4, (int) std::lround( pcbIUScale.mmToIU( TILE_MM ) / g.cell ) );
    aWorld.tnx = ( g.nx + aWorld.tile - 1 ) / aWorld.tile;
    aWorld.tny = ( g.ny + aWorld.tile - 1 ) / aWorld.tile;

    const size_t tiles = (size_t) aWorld.tnx * aWorld.tny;
    const size_t K = aWorld.sizes.size();
    aWorld.tileFree.assign( K, std::vector<float>( tiles * aWorld.L, 0.0f ) );
    aWorld.tileVia.assign( K, std::vector<uint8_t>( tiles, 0 ) );

    std::vector<std::future<void>> jobs;

    for( size_t k = 0; k < K; ++k )
    {
        jobs.push_back( std::async( std::launch::async,
                                    [&aWorld, k, tiles]
                                    {
                                        std::vector<int> count( tiles * aWorld.L, 0 ), area( tiles, 0 );

                                        for( int i = 0; i < (int) aWorld.cells; ++i )
                                        {
                                            const int t = aWorld.TileOf( i );
                                            area[t]++;

                                            for( int l = 0; l < aWorld.L; ++l )
                                                count[l * tiles + t] += aWorld.track[k][(size_t) l * aWorld.cells + i] == 0;

                                            if( aWorld.via[k][i] >= 0 )
                                                aWorld.tileVia[k][t] = 1;
                                        }

                                        for( size_t t = 0; t < tiles * aWorld.L; ++t )
                                            aWorld.tileFree[k][t] = area[t % tiles] ? (float) count[t] / area[t % tiles] : 0.0f;
                                    } ) );
    }

    for( auto& job : jobs )
        job.get();
}


/// @brief Put an owner on a cell: a second owner closes it to every net
inline void own( int32_t& aCell, int32_t aOwner )
{
    if( aCell == 0 )
        aCell = aOwner;
    else if( aCell != aOwner )
        aCell = -1;
}


/// @brief A chip by its reference: not a passive, a connector, a module or a test point
bool isPackage( const FOOTPRINT* aFp )
{
    static const std::set<std::string> others = { "R", "RN", "RA", "RP", "C", "CN", "L", "FB", "D", "LED", "Y", "X",
                                                  "J", "P", "A", "SW", "TP", "F", "BT", "H", "MH", "JP" };
    std::string prefix;

    for( wxUniChar c : aFp->GetReference() )
    {
        if( !wxIsalpha( c ) )
            break;

        prefix += (char) wxToupper( c );
    }

    return !prefix.empty() && !others.count( prefix );
}


/// @brief Pads in rows on the outline and four or more inside it (a ball or land array)
bool isArray( const std::vector<BOX2I>& aPads )
{
    BOX2I               box = aPads[0];
    std::vector<double> areas;

    for( const BOX2I& b : aPads )
    {
        box.Merge( b );
        areas.push_back( (double) b.GetArea() );
    }

    std::nth_element( areas.begin(), areas.begin() + areas.size() / 2, areas.end() );
    const double median = areas[areas.size() / 2];
    int          inner = 0;

    for( const BOX2I& b : aPads )
    {
        const int edge = std::min( b.GetWidth(), b.GetHeight() );

        if( (double) b.GetArea() <= 4 * median && b.GetLeft() - box.GetLeft() > edge && box.GetRight() - b.GetRight() > edge
            && b.GetTop() - box.GetTop() > edge && box.GetBottom() - b.GetBottom() > edge )
        {
            inner++;
        }
    }

    return inner >= 4;
}


void buildWorld( BOARD* aBoard, const std::vector<GRID_NET>& aNets, const GRID_PARAMS& aParams, WORLD& aWorld )
{
    const BOARD_DESIGN_SETTINGS& ds = aBoard->GetDesignSettings();
    std::shared_ptr<DRC_ENGINE>  drc = ds.m_DRCEngine;
    const int                    L = (int) aParams.layers.size();
    const LSET                   copper = LSET::AllCuMask( aBoard->GetCopperLayerCount() );

    aWorld.L = L;
    aWorld.h2h = std::max( ds.m_HoleToHoleMin, 0 );
    aWorld.holeClearance = std::max( ds.m_HoleClearance, 0 );

    std::map<std::tuple<int, int, int, int>, int> sizesOf;
    std::vector<int>                              sample;   // a net of each sizes for the board's rules

    for( const GRID_NET& n : aNets )
    {
        SIZES s{ n.width / 2, std::max( n.clearance, ds.m_MinClearance ), n.viaDiameter / 2, n.viaDrill };

        if( !sizesOf.count( s.Key() ) )
        {
            sizesOf[s.Key()] = (int) aWorld.sizes.size();
            aWorld.sizes.push_back( s );
            sample.push_back( n.netCode );
        }
    }

    // a cell of a third of the finest pitch of track and clearance (coarse: half of it), on a 0.025 mm step
    const int step = pcbIUScale.mmToIU( 0.025 );
    int       cell = aParams.cell;

    if( cell <= 0 )
    {
        int finest = INT_MAX;

        for( const SIZES& s : aWorld.sizes )
            finest = std::min( finest, 2 * s.halfWidth + s.clearance );

        cell = aParams.coarse ? std::clamp( ( finest / 2 + step - 1 ) / step * step, step, 8 * step )
                              : std::clamp( finest / 3 / step * step, step, 4 * step );
    }

    BOX2I region = aBoard->GetBoardEdgesBoundingBox();

    if( region.GetWidth() <= 0 || region.GetHeight() <= 0 )
        region = aBoard->ComputeBoundingBox( false );

    while( (double) region.GetWidth() / cell * region.GetHeight() / cell * L > 3e7 )
        cell += step;

    // the grid's phase: on the most pad centres, so a track can end on a pad's centre line
    std::map<int, int> phaseX, phaseY;

    for( FOOTPRINT* fp : aBoard->Footprints() )
    {
        for( PAD* pad : fp->Pads() )
        {
            phaseX[( ( pad->GetPosition().x - region.GetX() ) % cell + cell ) % cell]++;
            phaseY[( ( pad->GetPosition().y - region.GetY() ) % cell + cell ) % cell]++;
        }
    }

    auto mode = []( const std::map<int, int>& aCount )
    {
        auto best = std::max_element( aCount.begin(), aCount.end(), []( const auto& a, const auto& b ) { return a.second < b.second; } );
        return best == aCount.end() ? 0 : best->first;
    };

    region.SetOrigin( region.GetOrigin() + VECTOR2I( mode( phaseX ), mode( phaseY ) ) - VECTOR2I( cell, cell ) );
    region.SetSize( region.GetSize() + VECTOR2I( cell, cell ) );

    PLAN_GRID& grid = aWorld.grid;
    grid.origin = region.GetOrigin();
    grid.cell = cell;
    grid.nx = region.GetWidth() / cell + 1;
    grid.ny = region.GetHeight() / cell + 1;
    aWorld.cells = (size_t) grid.nx * grid.ny;

    const size_t cells = aWorld.cells;
    // a step between two free centres comes at most ~0.06 cell closer to a corner than its ends
    const int    slack = cell / 8;

    aWorld.track.assign( aWorld.sizes.size(), std::vector<int32_t>( cells * L, 0 ) );
    aWorld.via.assign( aWorld.sizes.size(), std::vector<int32_t>( cells, 0 ) );

    // The board is read here, on the calling thread: each shape with its reach per map; the cells
    // are filled afterwards, one map plane (sizes x layer, or the via plane) per worker
    const int                      planes = L + 1;   // the track layers, then the vias
    std::vector<std::vector<MARK>> marks( aWorld.sizes.size() * planes );
    size_t                         k = 0;

    auto mark = [&]( std::shared_ptr<const SHAPE> aShape, int aInflate, int aPlane, int32_t aOwner )
    {
        marks[k * planes + aPlane].push_back( { std::move( aShape ), aInflate, aOwner } );
    };

    for( k = 0; k < aWorld.sizes.size(); ++k )
    {
        const SIZES& sz = aWorld.sizes[k];
        const bool   vias = sz.viaRadius > 0;

        PCB_TRACK probeTrack( aBoard );
        probeTrack.SetFlags( ROUTER_TRANSIENT );
        probeTrack.SetNetCode( sample[k] );
        probeTrack.SetWidth( 2 * sz.halfWidth );

        PCB_VIA probeVia( aBoard );
        probeVia.SetFlags( ROUTER_TRANSIENT );
        probeVia.SetNetCode( sample[k] );
        probeVia.SetViaType( VIATYPE::THROUGH );
        probeVia.SetLayerPair( F_Cu, B_Cu );
        probeVia.SetWidth( PADSTACK::ALL_LAYERS, std::max( 2 * sz.viaRadius, 1 ) );
        probeVia.SetDrill( std::max( sz.viaDrill, 1 ) );

        // the probe stands at the item: rules conditioned on a place (inside a courtyard) apply
        // where the item is; a custom rule may go below the class clearance, not below the board's
        auto rule = [&]( DRC_CONSTRAINT_T aType, BOARD_ITEM* aProbe, BOARD_ITEM* aItem, PCB_LAYER_ID aLayer, int aFloor )
        {
            if( drc )
            {
                const VECTOR2I at = aItem->GetPosition();

                if( aProbe == &probeTrack )
                {
                    probeTrack.SetStart( at );
                    probeTrack.SetEnd( at );
                }
                else if( aProbe == &probeVia )
                {
                    probeVia.SetPosition( at );
                }

                DRC_CONSTRAINT c = drc->EvalRules( aType, aProbe, aItem, aLayer );

                if( c.GetValue().HasMin() )
                {
                    const bool custom = c.GetParentRule() && !c.GetParentRule()->IsImplicit();

                    if( custom && aType == CLEARANCE_CONSTRAINT )
                        return std::max( c.GetValue().Min(), std::max( ds.m_MinClearance, 0 ) );

                    return std::max( c.GetValue().Min(), aFloor );
                }
            }

            return aFloor;
        };

        auto floorOf = [&]( BOARD_ITEM* aItem )
        {
            int floor = sz.clearance;

            if( BOARD_CONNECTED_ITEM* bci = dynamic_cast<BOARD_CONNECTED_ITEM*>( aItem ) )
            {
                if( NETCLASS* nc = bci->GetEffectiveNetClass(); nc && nc->HasClearance() )
                    floor = std::max( floor, nc->GetClearance() );
            }

            return floor;
        };

        // copper: its net may pass, no other
        auto copperItem = [&]( BOARD_ITEM* aItem, int32_t aOwner, bool aViaHard,
                               const std::function<std::shared_ptr<SHAPE>( PCB_LAYER_ID )>& aShape )
        {
            const int floor = floorOf( aItem );

            for( int l = 0; l < L; ++l )
            {
                const PCB_LAYER_ID layer = aParams.layers[l];

                if( !aItem->IsOnLayer( layer ) )
                    continue;

                if( std::shared_ptr<SHAPE> s = aShape( layer ) )
                {
                    probeTrack.SetLayer( layer );
                    mark( s, rule( CLEARANCE_CONSTRAINT, &probeTrack, aItem, layer, floor ) + sz.halfWidth + slack, l,
                          aOwner );
                }
            }

            if( !vias )
                return;

            for( PCB_LAYER_ID layer : copper.Seq() )
            {
                if( !aItem->IsOnLayer( layer ) )
                    continue;

                if( std::shared_ptr<SHAPE> s = aShape( layer ) )
                {
                    // the via's copper keeps the clearance, its hole the hole clearance
                    const int reach = std::max( rule( CLEARANCE_CONSTRAINT, &probeVia, aItem, layer, floor ) + sz.viaRadius,
                                                rule( HOLE_CLEARANCE_CONSTRAINT, &probeVia, aItem, layer, ds.m_HoleClearance )
                                                        + sz.viaDrill / 2 );
                    mark( s, reach + slack, L, aViaHard ? -1 : aOwner );
                }
            }
        };

        // another net's copper keeps the hole clearance from a hole, plated or not
        auto hole = [&]( BOARD_ITEM* aItem, std::shared_ptr<const SHAPE> aHole, int32_t aOwner )
        {
            for( int l = 0; l < L; ++l )
            {
                probeTrack.SetLayer( aParams.layers[l] );
                mark( aHole, rule( HOLE_CLEARANCE_CONSTRAINT, &probeTrack, aItem, aParams.layers[l], ds.m_HoleClearance )
                                     + sz.halfWidth + slack,
                      l, aOwner );
            }

            if( vias )
            {
                mark( aHole, rule( HOLE_TO_HOLE_CONSTRAINT, &probeVia, aItem, F_Cu, aWorld.h2h ) + sz.viaDrill / 2 + slack,
                      L, -1 );
                mark( aHole, rule( HOLE_CLEARANCE_CONSTRAINT, &probeVia, aItem, F_Cu, ds.m_HoleClearance ) + sz.viaRadius + slack,
                      L, aOwner );
            }
        };

        auto ownerOf = []( BOARD_CONNECTED_ITEM* aItem ) { return aItem->GetNetCode() > 0 ? aItem->GetNetCode() : -1; };

        for( FOOTPRINT* fp : aBoard->Footprints() )
        {
            for( PAD* pad : fp->Pads() )
            {
                // no via in a pad, whoever's
                copperItem( pad, ownerOf( pad ), true,
                            [&]( PCB_LAYER_ID aLayer ) -> std::shared_ptr<SHAPE>
                            {
                                if( !pad->FlashLayer( aLayer ) )
                                    return nullptr;

                                return pad->GetEffectiveShape( aLayer );
                            } );

                if( pad->HasHole() )
                    hole( pad, pad->GetEffectiveHoleShape(), pad->GetAttribute() == PAD_ATTRIB::NPTH ? -1 : ownerOf( pad ) );
            }

            for( BOARD_ITEM* item : fp->GraphicalItems() )
            {
                if( item->Type() == PCB_SHAPE_T && ( item->GetLayerSet() & copper ).any() )
                {
                    const int32_t o = ownerOf( static_cast<PCB_SHAPE*>( item ) );
                    copperItem( item, o, false, [&]( PCB_LAYER_ID aLayer ) { return item->GetEffectiveShape( aLayer ); } );
                }
            }
        }

        for( const GRID_PARAMS::KEEP_OPEN& open : aParams.keepOpen )
        {
            auto shape = std::make_shared<SHAPE_SEGMENT>( open.shape );

            for( int l = 0; l < L; ++l )
            {
                if( aParams.layers[l] == open.layer )
                    mark( shape, sz.clearance + sz.halfWidth + slack, l, open.netCode );
            }

            if( vias )
                mark( shape, sz.clearance + sz.viaRadius + slack, L, open.netCode );
        }

        for( PCB_TRACK* t : aBoard->Tracks() )
        {
            copperItem( t, ownerOf( t ), false,
                        [&]( PCB_LAYER_ID aLayer ) -> std::shared_ptr<SHAPE>
                        {
                            if( t->Type() == PCB_VIA_T && !static_cast<PCB_VIA*>( t )->FlashLayer( aLayer ) )
                                return nullptr;

                            return t->GetEffectiveShape( aLayer );
                        } );

            if( t->Type() == PCB_VIA_T )
            {
                std::shared_ptr<SHAPE_SEGMENT> h = static_cast<PCB_VIA*>( t )->GetEffectiveHoleShape();

                for( int l = 0; l < L; ++l )
                {
                    probeTrack.SetLayer( aParams.layers[l] );
                    mark( h, rule( HOLE_CLEARANCE_CONSTRAINT, &probeTrack, t, aParams.layers[l], ds.m_HoleClearance )
                                     + sz.halfWidth + slack,
                          l, ownerOf( t ) );
                }

                if( vias )
                {
                    mark( h, aWorld.h2h + sz.viaDrill / 2 + slack, L, -1 );
                    mark( h, rule( HOLE_CLEARANCE_CONSTRAINT, &probeVia, t, F_Cu, ds.m_HoleClearance ) + sz.viaRadius + slack, L,
                          ownerOf( t ) );
                }
            }
        }

        auto edgeItem = [&]( const BOARD_ITEM* aItem )
        {
            const std::shared_ptr<SHAPE> s = aItem->GetEffectiveShape( Edge_Cuts );
            const int                    edge = std::max( ds.m_CopperEdgeClearance, 0 );

            for( int l = 0; l < L; ++l )
                mark( s, edge + sz.halfWidth + slack, l, -1 );

            if( vias )
                mark( s, edge + sz.viaRadius + slack, L, -1 );
        };

        // slots and cut-outs a footprint draws
        for( FOOTPRINT* fp : aBoard->Footprints() )
        {
            for( BOARD_ITEM* item : fp->GraphicalItems() )
            {
                if( item->Type() == PCB_SHAPE_T && item->IsOnLayer( Edge_Cuts ) )
                    edgeItem( item );
            }
        }

        for( BOARD_ITEM* item : aBoard->Drawings() )
        {
            if( item->Type() != PCB_SHAPE_T )
                continue;

            if( item->IsOnLayer( Edge_Cuts ) )
            {
                edgeItem( item );
            }
            else if( ( item->GetLayerSet() & copper ).any() )
            {
                const int32_t o = ownerOf( static_cast<PCB_SHAPE*>( item ) );
                copperItem( item, o, false, [&]( PCB_LAYER_ID aLayer ) { return item->GetEffectiveShape( aLayer ); } );
            }
        }

        std::vector<ZONE*> zones( aBoard->Zones().begin(), aBoard->Zones().end() );

        for( FOOTPRINT* fp : aBoard->Footprints() )
            zones.insert( zones.end(), fp->Zones().begin(), fp->Zones().end() );

        for( ZONE* zone : zones )
        {
            if( zone->GetIsRuleArea() )
            {
                // a footprint's zone keeps its outline in the footprint's own coordinates
                auto area = std::make_shared<const SHAPE_POLY_SET>( zone->GetBoardOutline() );

                for( int l = 0; l < L; ++l )
                {
                    if( zone->GetDoNotAllowTracks() && zone->IsOnLayer( aParams.layers[l] ) )
                        mark( area, sz.halfWidth + slack, l, -1 );
                }

                if( vias && zone->GetDoNotAllowVias() && ( zone->GetLayerSet() & copper ).any() )
                    mark( area, sz.viaRadius + slack, L, -1 );

                continue;
            }

            if( aParams.fillsOut && !zone->IsTeardropArea() )
                continue;

            copperItem( zone, ownerOf( zone ), false,
                        [&]( PCB_LAYER_ID aLayer ) -> std::shared_ptr<SHAPE>
                        {
                            std::shared_ptr<SHAPE_POLY_SET> fill = zone->GetFilledPolysList( aLayer );

                            if( !fill || fill->IsEmpty() )
                                return nullptr;

                            return std::make_shared<SHAPE_POLY_SET>( *fill );
                        } );
        }
    }

    {
        std::vector<std::future<void>> fill;

        for( size_t p = 0; p < marks.size(); ++p )
        {
            fill.push_back( std::async( std::launch::async,
                                        [&, p]()
                                        {
                                            const size_t          sizes = p / planes;
                                            const int             plane = (int) ( p % planes );
                                            std::vector<int32_t>& map = plane < L ? aWorld.track[sizes] : aWorld.via[sizes];
                                            const size_t          offset = plane < L ? (size_t) plane * cells : 0;

                                            for( const MARK& m : marks[p] )
                                            {
                                                grid.Each( *m.shape, m.inflate, offset, [&]( size_t i ) { return map[i] < 0; },
                                                           [&]( size_t i ) { own( map[i], m.owner ); } );
                                            }
                                        } ) );
        }

        for( std::future<void>& f : fill )
            f.get();
    }

    aWorld.marks = std::move( marks );
    aWorld.planes = planes;
    aWorld.slack = slack;

    // outside the outline
    SHAPE_POLY_SET& outline = aWorld.outline;

    if( !aBoard->GetBoardPolygonOutlines( outline, true ) )
        outline.RemoveAllContours();

    if( outline.OutlineCount() > 0 )
    {
        std::vector<uint8_t> inside( cells, 0 );
        grid.Mark( outline, 0, inside );

        for( size_t z = 0; z < aWorld.sizes.size(); ++z )
        {
            for( size_t i = 0; i < cells; ++i )
            {
                if( inside[i] )
                    continue;

                for( int l = 0; l < L; ++l )
                    aWorld.track[z][(size_t) l * cells + i] = -1;

                aWorld.via[z][i] = -1;
            }
        }
    }

    // around a chip (pads on all four sides, or an array) only its own nets' vias while the board
    // routes: the way out of its pads stays open; an array keeps the vias between its balls
    aWorld.keep.assign( cells, 0 );
    std::map<FOOTPRINT*, uint32_t> chipBit;

    auto markChip = [&]( FOOTPRINT* aFp, const BOX2I& aBox, double aPitch )
    {
        if( aParams.viaKeepOut <= 0 || aPitch > pcbIUScale.mmToIU( 1.0 ) )
            return;

        std::vector<double> areas;

        for( PAD* pad : aFp->Pads() )
            areas.push_back( (double) pad->GetBoundingBox().GetArea() );

        std::nth_element( areas.begin(), areas.begin() + areas.size() / 2, areas.end() );
        const double median = areas[areas.size() / 2];
        const int    edge = (int) ( aPitch / 2 );
        int          sides[4] = { 0, 0, 0, 0 };
        int          inner = 0;

        for( PAD* pad : aFp->Pads() )
        {
            const BOX2I pb = pad->GetBoundingBox();

            if( (double) pb.GetArea() > 4 * median )
                continue;

            const bool l = pb.GetLeft() - aBox.GetLeft() <= edge, r = aBox.GetRight() - pb.GetRight() <= edge;
            const bool t = pb.GetTop() - aBox.GetTop() <= edge, b = aBox.GetBottom() - pb.GetBottom() <= edge;
            sides[0] += l, sides[1] += r, sides[2] += t, sides[3] += b;
            inner += !( l || r || t || b );
        }

        const bool array = inner >= 4;

        if( !array && std::count_if( sides, sides + 4, []( int n ) { return n >= 2; } ) < 4 )
            return;

        if( chipBit.size() >= 32 )
            return;

        const uint32_t bit = 1u << chipBit.size();
        chipBit[aFp] = bit;

        BOX2I out = aBox;
        out.Inflate( aParams.viaKeepOut );
        int x0, y0, x1, y1, ix0, iy0, ix1, iy1;
        grid.CellOf( out.GetOrigin(), x0, y0 );
        grid.CellOf( out.GetEnd(), x1, y1 );
        grid.CellOf( aBox.GetOrigin(), ix0, iy0 );
        grid.CellOf( aBox.GetEnd(), ix1, iy1 );

        for( int y = std::max( 0, y0 ); y <= std::min( grid.ny - 1, y1 ); ++y )
        {
            for( int x = std::max( 0, x0 ); x <= std::min( grid.nx - 1, x1 ); ++x )
            {
                if( !array || x <= ix0 || x >= ix1 || y <= iy0 || y >= iy1 )
                    aWorld.keep[grid.Index( x, y )] |= bit;
            }
        }
    };

    // around fine-pitch packages a via takes the room of the package's ways out
    aWorld.fine.assign( cells, 0 );
    const int fineAround = pcbIUScale.mmToIU( 0.8 );
    std::map<FOOTPRINT*, bool> finePart;

    for( FOOTPRINT* fp : aBoard->Footprints() )
    {
        if( fp->Pads().size() < 8 )
            continue;

        double pitch = std::numeric_limits<double>::max();
        BOX2I  box;
        bool   first = true;

        for( PAD* a : fp->Pads() )
        {
            box = first ? a->GetBoundingBox() : box.Merge( a->GetBoundingBox() );
            first = false;

            for( PAD* b : fp->Pads() )
            {
                if( KopenapiPadNeighbours( a, b ) )
                    pitch = std::min( pitch, (double) ( a->GetPosition() - b->GetPosition() ).EuclideanNorm() );
            }
        }

        markChip( fp, box, pitch );

        if( pitch > pcbIUScale.mmToIU( 0.65 ) )
            continue;

        finePart[fp] = true;

        // inside the ring of pins (pins on four sides, not an array): the room of the pins' ways in
        // and their fan-out vias
        if( aParams.bodyCost > 1.0f )
        {
            if( const std::optional<BOX2I> inside = KopenapiPadRingInside( fp, (int) pitch / 2 ) )
            {
                const int left = inside->GetLeft(), right = inside->GetRight(), top = inside->GetTop(),
                          bottom = inside->GetBottom();

                if( aWorld.body.empty() )
                    aWorld.body.assign( aWorld.cells, 0 );

                int x0, y0, x1, y1;
                grid.CellOf( VECTOR2I( left, top ), x0, y0 );
                grid.CellOf( VECTOR2I( right, bottom ), x1, y1 );

                for( int y = std::max( 0, y0 ); y <= std::min( grid.ny - 1, y1 ); ++y )
                {
                    for( int x = std::max( 0, x0 ); x <= std::min( grid.nx - 1, x1 ); ++x )
                    {
                        const VECTOR2I c = grid.Centre( x, y );

                        if( c.x > left && c.x < right && c.y > top && c.y < bottom )
                            aWorld.body[grid.Index( x, y )] = 1;
                    }
                }
            }
        }

        box.Inflate( fineAround );
        int x0, y0, x1, y1;
        grid.CellOf( box.GetOrigin(), x0, y0 );
        grid.CellOf( box.GetEnd(), x1, y1 );

        for( int y = std::max( 0, y0 ); y <= std::min( grid.ny - 1, y1 ); ++y )
        {
            for( int x = std::max( 0, x0 ); x <= std::min( grid.nx - 1, x1 ); ++x )
                aWorld.fine[grid.Index( x, y )] = 1;
        }
    }

    // between the two pin rows of a connector (a 2-row header): a way out for its pins, not a channel
    if( aParams.rowsCost > 1.0f )
    {
        aWorld.rows.assign( cells, 0 );

        for( FOOTPRINT* fp : aBoard->Footprints() )
        {
            if( isPackage( fp ) )
                continue;

            std::vector<VECTOR2I> at;

            for( PAD* pad : fp->Pads() )
            {
                if( pad->HasHole() && pad->GetAttribute() == PAD_ATTRIB::PTH )
                    at.push_back( pad->GetPosition() );
            }

            if( at.size() < 6 )
                continue;

            for( int axis = 0; axis < 2; ++axis )
            {
                const int                 tol = pcbIUScale.mmToIU( 0.05 );
                std::map<int, int>        lines;   // row coordinate across the rows -> pins
                int                       lo = INT_MAX, hi = INT_MIN;

                for( const VECTOR2I& p : at )
                {
                    const int across = axis == 0 ? p.x : p.y;
                    const int along = axis == 0 ? p.y : p.x;
                    auto      it = std::find_if( lines.begin(), lines.end(), [&]( const auto& l ) { return std::abs( l.first - across ) <= tol; } );

                    if( it == lines.end() )
                        lines[across] = 1;
                    else
                        it->second++;

                    lo = std::min( lo, along );
                    hi = std::max( hi, along );
                }

                if( lines.size() != 2 || lines.begin()->second < 3 || lines.rbegin()->second < 3 )
                    continue;

                const int a = lines.begin()->first, b = lines.rbegin()->first;

                for( int y = 0; y < grid.ny; ++y )
                {
                    for( int x = 0; x < grid.nx; ++x )
                    {
                        const VECTOR2I c = grid.Centre( x, y );
                        const int      across = axis == 0 ? c.x : c.y;
                        const int      along = axis == 0 ? c.y : c.x;

                        if( across > a && across < b && along >= lo && along <= hi )
                            aWorld.rows[grid.Index( x, y )] = 1;
                    }
                }
            }
        }
    }

    // around packages (not arrays, whose vias sit between the balls): how far each cell is from
    // the nearest pad, for the price of a via there
    if( aParams.viaAway > 0 && L > 1 )
    {
        aWorld.away.assign( cells, UINT16_MAX );

        for( FOOTPRINT* fp : aBoard->Footprints() )
        {
            if( fp->Pads().size() < 8 || !isPackage( fp ) )
                continue;

            std::vector<BOX2I> pads;

            for( PAD* pad : fp->Pads() )
            {
                if( pad->GetAttribute() != PAD_ATTRIB::NPTH )
                    pads.push_back( pad->GetBoundingBox() );
            }

            if( pads.empty() || isArray( pads ) )
                continue;

            BOX2I box = pads[0];

            for( const BOX2I& b : pads )
                box.Merge( b );

            box.Inflate( aParams.viaAway );
            int x0, y0, x1, y1;
            grid.CellOf( box.GetOrigin(), x0, y0 );
            grid.CellOf( box.GetEnd(), x1, y1 );

            for( int y = std::max( 0, y0 ); y <= std::min( grid.ny - 1, y1 ); ++y )
            {
                for( int x = std::max( 0, x0 ); x <= std::min( grid.nx - 1, x1 ); ++x )
                {
                    const VECTOR2I c = grid.Centre( grid.Index( x, y ) );
                    double         d = std::numeric_limits<double>::max();

                    for( const BOX2I& b : pads )
                    {
                        const double dx = std::max( { (double) b.GetLeft() - c.x, 0.0, (double) c.x - b.GetRight() } );
                        const double dy = std::max( { (double) b.GetTop() - c.y, 0.0, (double) c.y - b.GetBottom() } );
                        d = std::min( d, std::hypot( dx, dy ) );
                    }

                    uint16_t& at = aWorld.away[grid.Index( x, y )];
                    at = std::min<uint16_t>( at, (uint16_t) std::min( d / cell, 65534.0 ) );
                }
            }
        }
    }

    // the nets' ends: the cells inside each end's copper on the routing layers
    aWorld.endOf.assign( cells * L, 0 );

    for( const GRID_NET& n : aNets )
    {
        WORLD::NET net;
        net.code = n.netCode;
        net.sizes = sizesOf[SIZES{ n.width / 2, std::max( n.clearance, ds.m_MinClearance ), n.viaDiameter / 2, n.viaDrill }.Key()];
        net.vias = n.viaDiameter > 0 && L > 1;
        net.group = n.group;
        net.rank = n.rank;

        int                   bx0 = INT_MAX, by0 = INT_MAX, bx1 = INT_MIN, by1 = INT_MIN;
        const int             hw = n.width / 2;
        std::vector<uint32_t> deep;   // where the net's track adds no copper to its ends'

        for( size_t e = 0; e < n.ends.size(); ++e )
        {
            BOARD_CONNECTED_ITEM*         end = n.ends[e];
            const std::optional<VECTOR2I> endAt = e < n.endAt.size() ? n.endAt[e] : std::nullopt;
            const VECTOR2I                endPos = endAt ? *endAt : end->GetPosition();
            std::vector<uint32_t>         states;
            std::array<int, 4>            box = { INT_MAX, INT_MAX, INT_MIN, INT_MIN };

            if( PAD* pad = dynamic_cast<PAD*>( end ); pad && pad->GetParentFootprint()
                                                      && finePart.count( pad->GetParentFootprint() ) )
            {
                net.finePitch = true;
            }

            if( PAD* pad = dynamic_cast<PAD*>( end ); pad && chipBit.count( pad->GetParentFootprint() ) )
                net.chips |= chipBit[pad->GetParentFootprint()];

            if( PAD* pad = dynamic_cast<PAD*>( end ); ( pad && pad->HasHole() && pad->GetAttribute() == PAD_ATTRIB::PTH )
                                                      || end->Type() == PCB_VIA_T )
            {
                int hx = 0, hy = 0;

                if( grid.CellOf( end->GetPosition(), hx, hy ) )
                    net.holes.emplace_back( hx, hy );
            }

            for( int l = 0; l < L; ++l )
            {
                const PCB_LAYER_ID layer = aParams.layers[l];

                if( !end->IsOnLayer( layer ) )
                    continue;

                if( end->Type() == PCB_PAD_T && !static_cast<PAD*>( end )->FlashLayer( layer ) )
                    continue;

                const size_t offset = (size_t) l * cells;
                size_t       before = states.size();
                const size_t deepBefore = deep.size();

                // a pour: its whole outline, as its fill is redone around the routes
                if( end->Type() == PCB_ZONE_T )
                {
                    grid.EachInPoly( static_cast<ZONE*>( end )->GetBoardOutline(), 0, offset, []( size_t ) { return false; },
                                     [&]( size_t i )
                                     {
                                         if( aWorld.TrackOk( net.sizes, (uint32_t) i, n.netCode ) )
                                             states.push_back( (uint32_t) i );
                                     } );
                    continue;
                }

                std::shared_ptr<SHAPE> s = end->GetEffectiveShape( layer );

                if( endAt && end->Type() == PCB_TRACE_T )
                    s = std::make_shared<SHAPE_CIRCLE>( *endAt, static_cast<PCB_TRACK*>( end )->GetWidth() / 2 );

                if( !s )
                    continue;

                grid.Each( *s, 0, offset, []( size_t ) { return false; },
                           [&]( size_t i )
                           {
                               if( !aWorld.TrackOk( net.sizes, (uint32_t) i, n.netCode ) )
                                   return;

                               states.push_back( (uint32_t) i );

                               // a track centred here stays inside the end's copper all round
                               const VECTOR2I c = grid.Centre( (int) ( i - offset ) );
                               bool           inside = true;

                               for( int k = 0; k < 12 && inside; ++k )
                               {
                                   const double a = k * M_PI / 6;
                                   inside = s->Collide( c + VECTOR2I( KiROUND( hw * std::cos( a ) ), KiROUND( hw * std::sin( a ) ) ), 0 );
                               }

                               if( inside )
                                   deep.push_back( (uint32_t) i );
                           } );

                // no free cell inside (a small pad off the cell centres): the cell at its centre
                if( states.size() == before )
                {
                    int cx, cy;

                    if( grid.CellOf( endPos, cx, cy ) )
                        states.push_back( (uint32_t) ( offset + grid.Index( cx, cy ) ) );
                }

                // none deep enough (a pad hardly wider than the track): its centre cell
                if( deep.size() == deepBefore && states.size() > before )
                {
                    int cx, cy;

                    if( grid.CellOf( endPos, cx, cy )
                        && std::count( states.begin() + before, states.end(), offset + grid.Index( cx, cy ) ) )
                    {
                        deep.push_back( (uint32_t) ( offset + grid.Index( cx, cy ) ) );
                    }
                }
            }

            for( uint32_t s : states )
            {
                const int i = (int) ( s % cells );
                box[0] = std::min( box[0], i % grid.nx );
                box[1] = std::min( box[1], i / grid.nx );
                box[2] = std::max( box[2], i % grid.nx );
                box[3] = std::max( box[3], i / grid.nx );
            }

            if( !states.empty() )
            {
                bx0 = std::min( bx0, box[0] );
                by0 = std::min( by0, box[1] );
                bx1 = std::max( bx1, box[2] );
                by1 = std::max( by1, box[3] );
            }

            net.ends.push_back( std::move( states ) );
            net.endBox.push_back( box );
        }

        net.span = bx0 <= bx1 ? (double) ( bx1 - bx0 ) + ( by1 - by0 ) : 0;
        for( uint32_t s : deep )
            aWorld.endOf[s] = n.netCode;

        aWorld.nets.push_back( std::move( net ) );
    }
}


/// @brief How a variant routes: the order of the nets and a direction per layer
struct VARIANT
{
    std::string      name;
    std::vector<int> order;
    std::vector<int> direction;   ///< per layer: 0 any, 1 horizontal, 2 vertical
    GRID_STRATEGY    strategy;
};


/// @brief One variant's routing: its own congestion and search state over the shared world
class NEGOTIATION
{
public:
    NEGOTIATION( const WORLD& aWorld, const VARIANT& aVariant, const GRID_PARAMS& aParams, std::atomic<bool>& aStop ) :
            m_w( aWorld ), m_v( aVariant ), m_params( aParams ), m_stop( aStop )
    {
        const size_t S = (size_t) m_w.L * m_w.cells;
        const size_t K = m_w.sizes.size();

        m_occTrack.assign( K, std::vector<uint16_t>( S, 0 ) );
        m_occVia.assign( K, std::vector<uint16_t>( m_w.cells, 0 ) );
        m_hist.assign( S, 0.0f );
        m_histVia.assign( m_w.cells, 0.0f );
        m_node.assign( S, NODE() );
        m_dir.assign( S, NO_DIR );
        m_targetEnd.assign( S, -1 );
        m_nets.resize( m_w.nets.size() );

        for( const WORLD::NET& n : m_w.nets )
        {
            m_dead.emplace_back( n.ends.size(), false );
            m_keepDead.emplace_back( n.ends.size(), false );
        }

        m_expandedBy.assign( m_w.nets.size(), 0 );

        const double c = m_w.grid.cell;

        // the reach of one net's copper into another's: centres closer than this crowd each other
        // (exactly at it is legal: parallel runs at the minimum pitch)
        m_trackDisk.resize( K );
        m_viaDisk.resize( K );

        for( size_t a = 0; a < K; ++a )
        {
            for( size_t b = 0; b < K; ++b )
            {
                const SIZES& x = m_w.sizes[a];
                const SIZES& y = m_w.sizes[b];
                const int    clr = std::max( x.clearance, y.clearance );
                const double viaVia = std::max( { x.viaRadius + y.viaRadius + clr, ( x.viaDrill + y.viaDrill ) / 2 + m_w.h2h,
                                                  x.viaRadius + y.viaDrill / 2 + m_w.holeClearance,
                                                  y.viaRadius + x.viaDrill / 2 + m_w.holeClearance } );
                // a via's reach to another net's track: its copper's clearance or its hole's
                const double xVia = std::max( x.viaRadius + clr, x.viaDrill / 2 + m_w.holeClearance );
                const double yVia = std::max( y.viaRadius + clr, y.viaDrill / 2 + m_w.holeClearance );

                // a's track / via onto b's track map and b's via map
                // a via against a track: room for the track's diagonal steps past it (track against
                // track stays exact, parallel runs at the minimum pitch)
                m_trackDisk[a].push_back( { DISK( ( x.halfWidth + clr + y.halfWidth ) / c ),
                                            DISK( ( xVia + y.halfWidth ) / c, 0.5 ) } );
                m_viaDisk[a].push_back( { DISK( ( x.halfWidth + yVia ) / c, 0.5 ), DISK( viaVia / c ) } );
            }
        }

        m_viaCost = 10.0f * (float) ( ( m_params.viaCost > 0 ? m_params.viaCost : pcbIUScale.mmToIU( 2.0 ) ) / c );
        m_fineCost = 10.0f * (float) ( pcbIUScale.mmToIU( 3.0 ) / c );
        m_awayCells = (float) ( m_params.viaAway / c );
        m_awayCost = 10.0f * (float) ( m_params.viaAwayCost / c );
        m_nearHoleCells = (float) ( m_params.viaNearHole / c );
        m_nearHoleCost = 10.0f * (float) ( m_params.viaNearHoleCost / c );

        if( m_params.hug < 1.0f && std::any_of( m_w.nets.begin(), m_w.nets.end(), []( const WORLD::NET& n ) { return n.group >= 0; } ) )
        {
            m_band.assign( S, 0 );
            m_bandGroup.assign( S, 0 );

            for( size_t a = 0; a < K; ++a )
            {
                const SIZES& x = m_w.sizes[a];
                m_bandDisk.emplace_back( ( 2.0 * x.halfWidth + x.clearance ) / c + std::max( 2.0, pcbIUScale.mmToIU( 0.1 ) / c ) );
            }
        }
    }

    /// @brief The crowded nets' line fitted over the later half of this run's rounds reaches none within
    /// max_rounds
    bool convergesInTime( size_t aBase ) const
    {
        const size_t done = m_byRound.size() - aBase;
        const size_t from = aBase + done / 2;
        const double k = (double) ( m_byRound.size() - from );
        double       sx = 0, sy = 0, sxx = 0, sxy = 0;

        for( size_t i = from; i < m_byRound.size(); ++i )
        {
            const double x = (double) ( i - from ), y = m_byRound[i];
            sx += x;
            sy += y;
            sxx += x * x;
            sxy += x * y;
        }

        const double slope = ( k * sxy - sx * sy ) / ( k * sxx - sx * sx );

        if( !( slope < 0 ) )
            return false;

        return (double) done + m_byRound.back() / -slope <= (double) m_params.maxRounds;
    }

    void Run()
    {
        m_roundsStop = "max_rounds";

        if( !m_warm )
            m_pf = m_v.strategy.pfStart;

        float&       pf = m_pf;
        const size_t base = m_byRound.size();

        for( m_round = m_firstRound; m_round < m_firstRound + m_params.maxRounds && !stopped(); ++m_round )
        {
            // the crowded nets, and the nets through places fought over before: a net that crowds
            // nobody may still have to make room
            std::vector<int> todo;

            if( m_round == m_firstRound && !m_firstTodo.empty() )
            {
                todo = m_firstTodo;
            }
            else
            {
                for( int n : m_v.order )
                {
                    if( ( m_round == 1 && !m_warm ) || conflicts( n ) > 0
                        || ( m_v.strategy.recent > 0 ? throughRecentHistory( n ) : throughHistory( n ) ) )
                        todo.push_back( n );
                }
            }

            int                     taken = 0;
            const int64_t           roundFrom = m_expanded;
            const CLOCK::time_point roundAt = CLOCK::now();

            for( int n : todo )
            {
                if( stopped() )
                    return;

                at( STAGE_ROUNDS, taken++, (int) todo.size() );
                unmark( n );
                route( n, pf, false );
                markNet( n );
            }

            m_stats.todoByRound.push_back( (int) todo.size() );
            m_stats.expandedByRound.push_back( m_expanded - roundFrom );
            m_stats.msByRound.push_back( std::chrono::duration<double, std::milli>( CLOCK::now() - roundAt ).count() );

            // places fought over cost more from now on
            int          left = 0;
            const size_t S = (size_t) m_w.L * m_w.cells;

            for( size_t n = 0; n < m_nets.size(); ++n )
            {
                const int k = m_w.nets[n].sizes;
                bool      any = false;

                for( const auto& path : m_nets[n].paths )
                {
                    for( uint32_t s : path )
                    {
                        if( m_occTrack[k][s] >= 2 && !m_w.InOwnEnd( s, m_w.nets[n].code ) )
                        {
                            m_hist[s] += histStep( s );
                            any = true;

                            if( m_lane )
                                m_histTaken.push_back( s );
                        }
                    }
                }

                for( uint32_t i : m_nets[n].vias )
                {
                    if( m_occVia[k][i] >= 2 )
                    {
                        m_histVia[i] += histStep( S + i );
                        any = true;

                        if( m_lane )
                            m_histTaken.push_back( i | GRID_LANE::VIA );
                    }
                }

                left += any;
            }

            if( m_v.strategy.histDecay < 1.0f )
                decayHistory();

            m_conflicting = left;
            m_byRound.push_back( left );
            recordRound();
            pf = std::min( pf * growth(), 1e4f );

            if( left == 0 )
            {
                m_roundsStop = "converged";
                break;
            }

            if( m_round - m_firstRound + 1 <= STALL_AFTER )
                continue;

            // the trend of the crowding cannot reach none within the rounds allowed: the rest is left to
            // the legalisation
            if( !convergesInTime( base ) )
            {
                m_roundsStop = "trend";
                break;
            }

            // no fewer for a while
            const size_t r = m_byRound.size();

            if( r - base > STALL_ROUNDS
                && *std::min_element( m_byRound.end() - STALL_ROUNDS, m_byRound.end() )
                           >= *std::min_element( m_byRound.begin() + (long) base, m_byRound.end() - STALL_ROUNDS ) )
            {
                m_roundsStop = "stalled";
                break;
            }
        }

        // stopped after a round's last net: the run ends here, not as done
        if( stopped() )
            return;

        m_byStage.push_back( m_expanded );

        for( size_t n = 0; n < m_nets.size(); ++n )
        {
            if( conflicts( (int) n ) > 0 )
                m_crowded.push_back( describeCrowding( (int) n ) );
        }

        // still crowded: the worst net routed again where nobody is, until no two nets crowd each other
        int legalised = 0;

        for( std::vector<bool> redone( m_nets.size(), false ); !stopped(); )
        {
            at( STAGE_LEGALISE, legalised++, (int) m_nets.size() );

            int worst = -1, most = 0;

            for( size_t n = 0; n < m_nets.size(); ++n )
            {
                const int c = conflicts( (int) n );

                if( c > most || ( c == most && c > 0 && redone[worst] && !redone[n] ) )
                    most = c, worst = (int) n;
            }

            if( worst < 0 )
                break;

            if( redone[worst] )
            {
                // routed apart once and still crowded (an end inside another's reach): it goes
                unmark( worst );
                m_nets[worst] = NET_STATE();
                m_nets[worst].reached.assign( m_w.nets[worst].ends.size(), false );
                m_dropped++;
                record( worst, (int) std::size( GRID_TIMELINE::STAGES ) - 1 );
                continue;
            }

            redone[worst] = true;
            unmark( worst );
            route( worst, 0, true );
            markNet( worst );
        }

        m_conflicting = 0;
        m_byStage.push_back( m_expanded );

        // the nets left short: once more where nobody is, now that the rest has settled, with vias
        // allowed around the chips
        m_keepOut = false;
        int taken = 0;

        for( int n : m_v.order )
        {
            if( stopped() )
                break;

            at( STAGE_SHORT_AGAIN, taken++, (int) m_v.order.size() );
            NET_STATE& net = m_nets[n];

            if( std::find( net.reached.begin(), net.reached.end(), false ) == net.reached.end() )
                continue;

            NET_STATE  old = net;
            const long oldReached = std::count( old.reached.begin(), old.reached.end(), true );

            unmark( n );
            route( n, 0, true );

            if( std::count( net.reached.begin(), net.reached.end(), true ) < oldReached )
            {
                net.paths = std::move( old.paths );
                net.vias = std::move( old.vias );
                net.reached = std::move( old.reached );
            }

            markNet( n );
        }

        m_byStage.push_back( m_expanded );

        // Fewer vias: each net with vias routed again among the others with vias dear; kept when it
        // joins as much with fewer vias and no more than 8 mm longer per via saved.  Vias move near
        // the chips only once every net is joined
        const double perVia = pcbIUScale.mmToIU( 8.0 ) / m_w.grid.cell;

        m_keepOut = std::any_of( m_nets.begin(), m_nets.end(),
                                 []( const NET_STATE& aNet )
                                 { return std::find( aNet.reached.begin(), aNet.reached.end(), false ) != aNet.reached.end(); } );

        taken = 0;

        for( int n : m_v.order )
        {
            if( stopped() )
                break;

            at( STAGE_FEWER_VIAS, taken++, (int) m_v.order.size() );

            if( m_nets[n].vias.empty() )
                continue;

            NET_STATE    old = m_nets[n];
            const double oldLength = length( old );
            const long   oldReached = std::count( old.reached.begin(), old.reached.end(), true );

            const int64_t redoFrom = m_expanded;

            // the rest only adds vias and length: dropped for sure once no via is saved, or once longer
            // than the vias it may still save allow
            auto giveUp = [&]( const NET_STATE& aNow )
            {
                if( aNow.vias.size() >= old.vias.size() )
                    return true;

                return length( aNow ) - oldLength > perVia * (double) ( old.vias.size() - aNow.vias.size() );
            };

            unmark( n );
            m_viaScale = 6.0f;
            m_oneWindow = true;
            route( n, 0, true, giveUp );
            m_oneWindow = false;
            m_viaScale = 1.0f;

            const NET_STATE& now = m_nets[n];
            const size_t     saved = old.vias.size() > now.vias.size() ? old.vias.size() - now.vias.size() : 0;
            const bool       joinedLess = std::count( now.reached.begin(), now.reached.end(), true ) < oldReached;
            const bool       tooLong = length( now ) - oldLength > perVia * saved;

            const bool       drop = saved == 0 || joinedLess || tooLong;

            counts().redone++;
            counts().noneSaved += saved == 0;
            counts().joinedLess += saved > 0 && joinedLess;
            counts().tooLong += saved > 0 && !joinedLess && tooLong;
            counts().kept += !drop;
            ( drop ? counts().droppedStates : counts().keptStates ) += m_expanded - redoFrom;

            if( drop )
            {
                m_nets[n].paths = std::move( old.paths );
                m_nets[n].vias = std::move( old.vias );
                m_nets[n].reached = std::move( old.reached );
            }

            markNet( n );
        }

        m_byStage.push_back( m_expanded );
        taken = 0;

        for( int n : m_v.order )
        {
            if( stopped() )
                break;

            at( STAGE_PULL_TIGHT, taken++, (int) m_v.order.size() );
            unmark( n );

            if( replaying() )
            {
                takeRecorded( n );
            }
            else
            {
                // where the net's paths branch off one another: kept on the copper
                std::unordered_set<uint32_t> branches;

                for( const auto& path : m_nets[n].paths )
                {
                    if( !path.empty() )
                        branches.insert( path.front() );
                }

                for( auto& path : m_nets[n].paths )
                    pullTight( n, path, branches );
            }

            markNet( n );
        }

        for( size_t k = m_byStage.size() - 1; k > 0; --k )
            m_byStage[k] -= m_byStage[k - 1];

        if( !stopped() )
            at( STAGE_DONE, (int) m_v.order.size(), (int) m_v.order.size() );
    }

    /// @brief Keep the steps in aLane (before Run); a branch's lane already holds its parent's
    void Record( const GRID_TIMELINE& aTimeline, GRID_LANE& aLane, CLOCK::time_point aStarted, bool aFresh = true )
    {
        m_timeline = &aTimeline;
        m_lane = &aLane;
        m_started = aStarted;

        if( aFresh )
            aLane.Start( m_nets.size() );
    }

    /// @brief A branch (before Run): up to aStep of aFrom the run takes each net's recorded copper
    /// instead of searching, so it reaches that step's state exactly, then goes on searching
    void Replay( const GRID_LANE& aFrom, size_t aStep )
    {
        m_replay = &aFrom;
        m_replayEnd = aStep + 1;
        m_replayAt = 0;
        m_replayDead = 0;
        m_replayStarted = CLOCK::now();
    }

    /// @brief A warm branch (before Run): the state after aStep of aFrom taken as it is over this
    /// world (each net's copper, the history of the finished rounds, the present factor); the nets
    /// whose copper the world no longer allows, or that are not joined, lose it and go first in a new
    /// round
    void WarmStart( const GRID_LANE& aFrom, size_t aStep, GRID_PARAMS::WARM_HISTORY aHistory,
                    const std::vector<bool>& aEdited )
    {
        const auto                            started = CLOCK::now();
        std::lock_guard<std::recursive_mutex> lock( aFrom.Mutex() );
        const GRID_STEP&                      at = aFrom.steps[aStep];
        const size_t rounds = std::min( at.stage == 0 ? (size_t) at.round - 1 : aFrom.histByRound.size(), aFrom.histByRound.size() );
        const size_t S = (size_t) m_w.L * m_w.cells;

        // nets crowded after each finished round: what the steps of the next one saw
        std::vector<int> byRound;

        for( size_t k = 0; k <= aStep && byRound.size() < rounds; ++k )
        {
            const GRID_STEP& st = aFrom.steps[k];
            const size_t     done = st.stage == 0 ? (size_t) st.round - 1 : rounds;

            while( byRound.size() < std::min( done, rounds ) )
                byRound.push_back( st.crowded );
        }

        byRound.resize( rounds, at.crowded );
        m_warm = true;
        m_pf = m_v.strategy.pfStart;

        for( size_t r = 0; r < rounds; ++r )
        {
            m_round = (int) r + 1;

            for( uint32_t v : aHistory != GRID_PARAMS::CLEAR ? aFrom.histByRound[r] : std::vector<uint32_t>() )
            {
                if( v & GRID_LANE::VIA )
                    m_histVia[v & ~GRID_LANE::VIA] += histStep( S + ( v & ~GRID_LANE::VIA ) );
                else
                    m_hist[v] += histStep( v );
            }

            if( aHistory != GRID_PARAMS::CLEAR && m_v.strategy.histDecay < 1.0f )
                decayHistory();

            m_byRound.push_back( byRound[r] );
            m_pf = std::min( m_pf * growth(), 1e4f );
        }

        if( aHistory == GRID_PARAMS::CLEAR_EDITED && m_timeline )
        {
            for( size_t c = 0; c < m_w.cells; ++c )
            {
                const auto [x, y] = tileOf( (uint32_t) c );

                if( !aEdited[(size_t) y * m_timeline->tnx + x] )
                    continue;

                for( int l = 0; l < m_w.L; ++l )
                {
                    const size_t s = (size_t) l * m_w.cells + c;
                    m_hist[s] = 0;

                    if( !m_fought.empty() )
                        m_fought[s] = 0, m_streak[s] = 0;
                }

                m_histVia[c] = 0;

                if( !m_fought.empty() )
                    m_fought[S + c] = 0, m_streak[S + c] = 0;
            }
        }

        std::vector<uint32_t> table;
        aFrom.TableAt( aStep, table );
        m_restoring = true;

        for( int n : m_v.order )
        {
            const uint32_t id = n < (int) table.size() ? table[n] : GRID_STEP::NONE;
            NET_STATE&     net = m_nets[n];
            std::string    why = "not joined";

            if( id < aFrom.paths.size() )
            {
                net.paths = aFrom.paths[id].paths;
                net.reached = aFrom.paths[id].reached;
                net.vias.clear();

                for( const auto& path : net.paths )
                {
                    for( size_t k = 1; k < path.size(); ++k )
                    {
                        if( path[k] % m_w.cells == path[k - 1] % m_w.cells )
                            net.vias.push_back( (uint32_t) ( path[k] % m_w.cells ) );
                    }
                }

                why = brokenBy( n );
            }

            if( why.empty() )
            {
                markNet( n );
                continue;
            }

            net = NET_STATE();
            net.reached.assign( m_w.nets[n].ends.size(), false );
            m_firstTodo.push_back( n );
            m_affected.emplace_back( n, why );
        }

        m_restoring = false;

        if( m_lane )
        {
            m_netConflicts.assign( m_nets.size(), {} );
            m_conflictNets.clear();

            for( size_t n = 0; n < m_nets.size(); ++n )
            {
                crowdedTiles( (int) n, m_netConflicts[n] );

                if( !m_netConflicts[n].empty() )
                    m_conflictNets.push_back( (int) n );
            }

            m_changed = { INT_MAX, INT_MAX, INT_MIN, INT_MIN };
        }

        m_firstRound = (int) rounds + 1;
        m_round = m_firstRound;
        m_conflicting = byRound.empty() ? 0 : byRound.back();
        m_expanded = at.expanded;
        m_restoreMs = msSince( started );
    }

    /// @brief A warm branch: the nets that lost their copper at the step, and why
    const std::vector<std::pair<int, std::string>>& Affected() const { return m_affected; }
    int                                             FirstRound() const { return m_firstRound; }

    /// @brief The replay met a net other than the recorded one: the board or the router differ
    bool   Diverged() const { return m_diverged; }
    size_t ReplayedSteps() const { return m_replayAt; }
    double RestoreMs() const { return m_restoreMs; }

    /// @brief Another variant has joined everything while this one still negotiates (or, aAny,
    /// this one is too far behind the first finished): it stops
    void Abandon( bool aAny = false )
    {
        if( aAny || m_stage == STAGE_ROUNDS )
            m_abandoned = true;
    }

    /// @brief The race by work: past aCap states in all, or (not all joined) past aRoundsCap in its
    /// rounds, the variant is out; caps only come down
    void CapWork( int64_t aCap, int64_t aRoundsCap )
    {
        for( auto [cap, to] : { std::pair{ &m_workCap, aCap }, std::pair{ &m_roundsCap, aRoundsCap } } )
        {
            int64_t had = cap->load();

            while( to < had && !cap->compare_exchange_weak( had, to ) )
                ;
        }
    }

    bool OverCap() const
    {
        const int64_t rounds = m_roundsWork >= 0 ? m_roundsWork : m_expanded;
        return m_expanded > m_workCap.load( std::memory_order_relaxed )
               || ( rounds > m_roundsCap.load( std::memory_order_relaxed ) && !( m_dropped == 0 && allReached() ) );
    }

    bool Abandoned() const { return m_abandoned || OverCap(); }

    /// @brief Run ended before its stages did, not by another variant's win (a cancelled job)
    bool Halted() const { return m_stage != STAGE_DONE && !Abandoned(); }

    /// @brief After Run: every end joined, no net dropped
    bool Complete() const
    {
        if( Abandoned() || m_dropped > 0 )
            return false;

        return allReached();
    }

    GRID_VARIANT_PROGRESS Progress() const
    {
        static const char* const names[] = { "rounds", "legalise", "short_again", "fewer_vias", "pull_tight", "done" };
        GRID_VARIANT_PROGRESS    p;
        p.name = m_v.name;
        p.stage = m_abandoned ? "abandoned" : names[m_stage.load()];
        p.round = std::min<int>( m_round, m_firstRound - 1 + m_params.maxRounds );
        p.crowded = m_conflicting;
        p.net = m_taken;
        p.nets = m_takenOf;
        p.expanded = m_expandedShown;
        p.held = m_held;
        p.step = m_stepSeen;
        return p;
    }

    struct NET_STATE
    {
        std::vector<std::vector<uint32_t>> paths;   ///< each from the tree to an end, in order
        std::vector<uint32_t>              vias;    ///< cells
        std::vector<bool>                  reached;
        std::vector<std::vector<uint32_t>> markedTrack;   ///< per sizes
        std::vector<std::vector<uint32_t>> markedVia;     ///< per sizes
        std::vector<uint32_t>              markedBand;    ///< beside its copper, for its bundle
    };

    const std::vector<NET_STATE>& Nets() const { return m_nets; }

    /// @brief The net's states shared with another net: 0 legal
    int Conflicts( int aNet ) const { return conflicts( aNet ); }
    int                           Round() const { return m_round; }
    int                           Conflicting() const { return m_conflicting; }
    int                           Dropped() const { return m_dropped; }
    int64_t                       Expanded() const { return m_expanded; }
    const std::vector<int64_t>&   ExpandedBy() const { return m_expandedBy; }
    const std::vector<int64_t>&   ExpandedByStage() const { return m_byStage; }
    const std::vector<int>&       ByRound() const { return m_byRound; }
    const std::string&            RoundsStop() const { return m_roundsStop; }
    const GRID_RESULT::SEARCH_STATS& SearchStats() const { return m_stats; }
    GRID_RESULT::SEARCH_STATS::COUNTS& counts() { return m_stats.byStage[std::min( (int) m_stage, 4 )]; }
    const std::vector<CROWDING>&  Crowded() const { return m_crowded; }

private:
    enum STAGE { STAGE_ROUNDS, STAGE_LEGALISE, STAGE_SHORT_AGAIN, STAGE_FEWER_VIAS, STAGE_PULL_TIGHT, STAGE_DONE };

    bool allReached() const
    {
        return std::all_of( m_nets.begin(), m_nets.end(),
                            []( const NET_STATE& aNet )
                            { return std::find( aNet.reached.begin(), aNet.reached.end(), false ) == aNet.reached.end(); } );
    }

    void at( STAGE aStage, int aTaken, int aOf )
    {
        if( aStage != STAGE_ROUNDS && m_roundsWork < 0 )
            m_roundsWork = m_expanded;

        m_stage = aStage;
        m_taken = aTaken;
        m_takenOf = aOf;
        m_expandedShown = m_expanded;
    }

    /// @brief The net was taken (routed, kept, pulled tight or dropped): one step; a paused job
    /// waits here
    void record( int aNet, int aStage )
    {
        if( m_restoring )
            return;

        if( replaying() )
        {
            if( m_replay->steps[m_replayAt].net != aNet )
            {
                m_diverged = true;
                return;
            }

            if( m_lane )
                recordConflicts( aNet );

            if( ++m_replayAt == m_replayEnd )
                m_restoreMs = msSince( m_replayStarted );

            return;
        }

        recordStep( aNet, aStage );
        gate();
    }

    /// @brief While the job is paused: wait, or go on as far as its last job_step allows (n nets,
    /// or to the n-th round from here; after the rounds to the next stage)
    void gate()
    {
        if( !m_params.held )
            return;

        for( ;; )
        {
            uint64_t    serial = 0;
            std::string by;
            int         n = 0;

            if( stopped() || !m_params.held( serial, by, n ) )
            {
                m_held = false;
                return;
            }

            if( serial != m_stepSeen )
            {
                m_stepSeen = serial;
                m_stepLeft = by == "round" ? 0 : std::max( n, 1 );
                m_stepRound = by == "round" ? m_round + std::max( n, 1 ) : -1;
                m_stepStage = m_stage;
            }

            if( m_stepLeft > 0 )
            {
                --m_stepLeft;
                m_held = false;
                return;
            }

            if( m_stepRound >= 0 && m_stage == m_stepStage && ( m_stage != STAGE_ROUNDS || m_round < m_stepRound ) )
            {
                m_held = false;
                return;
            }

            m_held = true;
            std::this_thread::sleep_for( std::chrono::milliseconds( 2 ) );
        }
    }

    void recordStep( int aNet, int aStage )
    {
        if( !m_lane )
            return;

        GRID_STEP st;
        st.stage = (uint8_t) aStage;
        st.round = (uint16_t) std::min( m_round.load(), 65535 );
        st.net = aNet;
        st.crowded = m_conflicting;
        st.expanded = m_expanded;
        std::copy( m_box.begin(), m_box.end(), st.box );
        st.ms = (float) msSince( m_started );
        st.conflicts = recordConflicts( aNet );

        const NET_STATE& net = m_nets[aNet];
        GRID_PATH        path{ net.paths, net.reached };
        m_lane->Add( st, &path );
    }

    /// @brief A tile of the timeline (x, y) holding a cell
    std::pair<int, int> tileOf( uint32_t aCell ) const
    {
        return { (int) ( aCell % m_w.grid.nx ) / m_timeline->tile, (int) ( aCell / m_w.grid.nx ) / m_timeline->tile };
    }

    /// @brief Widens the tiles changed since the last step by a net's copper (and a tile around it)
    void touchChanged( int aNet )
    {
        auto add = [&]( uint32_t aCell )
        {
            const auto [x, y] = tileOf( aCell );
            m_changed = { std::min( m_changed[0], x - 1 ), std::min( m_changed[1], y - 1 ), std::max( m_changed[2], x + 1 ),
                          std::max( m_changed[3], y + 1 ) };
        };

        for( const auto& path : m_nets[aNet].paths )
        {
            for( uint32_t s : path )
                add( (uint32_t) ( s % m_w.cells ) );
        }

        for( uint32_t i : m_nets[aNet].vias )
            add( i );
    }

    /// @brief The tiles where a net crowds another now, one entry per crowded state
    void crowdedTiles( int aNet, std::vector<uint32_t>& aOut ) const
    {
        aOut.clear();
        const int k = m_w.nets[aNet].sizes;

        auto add = [&]( uint32_t aCell )
        {
            const auto [x, y] = tileOf( aCell );
            aOut.push_back( (uint32_t) ( y * m_timeline->tnx + x ) );
        };

        for( const auto& path : m_nets[aNet].paths )
        {
            for( uint32_t s : path )
            {
                if( m_occTrack[k][s] >= 2 && !m_w.InOwnEnd( s, m_w.nets[aNet].code ) )
                    add( (uint32_t) ( s % m_w.cells ) );
            }
        }

        for( uint32_t i : m_nets[aNet].vias )
        {
            if( m_occVia[k][i] >= 2 )
                add( i );
        }
    }

    /// @brief The places crowded after a net was taken: the net's own, and again those of the nets
    /// crowded before where the copper changed; returns the set's id in the lane
    uint32_t recordConflicts( int aNet )
    {
        if( m_netConflicts.empty() )
            m_netConflicts.resize( m_nets.size() );

        touchChanged( aNet );
        crowdedTiles( aNet, m_netConflicts[aNet] );

        std::vector<int> still;

        for( int n : m_conflictNets )
        {
            if( n == aNet )
                continue;

            for( uint32_t t : m_netConflicts[n] )
            {
                const int x = (int) ( t % m_timeline->tnx ), y = (int) ( t / m_timeline->tnx );

                if( x >= m_changed[0] && x <= m_changed[2] && y >= m_changed[1] && y <= m_changed[3] )
                {
                    crowdedTiles( n, m_netConflicts[n] );
                    break;
                }
            }

            if( !m_netConflicts[n].empty() )
                still.push_back( n );
        }

        if( !m_netConflicts[aNet].empty() )
            still.push_back( aNet );

        m_conflictNets.swap( still );
        m_changed = { INT_MAX, INT_MAX, INT_MIN, INT_MIN };

        std::vector<uint32_t> all;

        for( int n : m_conflictNets )
            all.insert( all.end(), m_netConflicts[n].begin(), m_netConflicts[n].end() );

        std::sort( all.begin(), all.end() );
        std::vector<uint32_t> set;

        for( size_t i = 0; i < all.size(); )
        {
            size_t j = i;

            while( j < all.size() && all[j] == all[i] )
                ++j;

            set.push_back( all[i] << 8 | (uint32_t) std::min<size_t>( j - i, 255 ) );
            i = j;
        }

        return m_lane->AddConflicts( set );
    }

    /// @brief The present factor's growth after this round: fixed, or slow while the crowded nets
    /// fall (by a tenth over two rounds) and fast when they stall
    float growth() const
    {
        if( m_v.strategy.schedule == 0 )
            return m_v.strategy.pfGrowth;

        const size_t r = m_byRound.size();

        if( r < 3 )
            return 1.3f;

        return m_byRound[r - 1] <= 0.9 * m_byRound[r - 3] ? 1.3f : 2.0f;
    }

    /// @brief History added to a state (track states, then S + via cell) fought over this round:
    /// twice the step once it was fought over in three rounds running (schedule 2)
    float histStep( size_t aState )
    {
        if( !stampsFought() )
            return HIST_STEP;

        if( m_fought.empty() )
        {
            const size_t S = (size_t) m_w.L * m_w.cells;
            m_fought.assign( S + m_w.cells, 0 );
            m_streak.assign( S + m_w.cells, 0 );
        }

        const uint16_t round = (uint16_t) m_round.load();

        if( m_fought[aState] != round )
        {
            m_streak[aState] = m_fought[aState] + 1 == round ? (uint8_t) std::min( 255, m_streak[aState] + 1 ) : 1;
            m_fought[aState] = round;
        }

        return m_v.strategy.schedule >= 2 && m_streak[aState] >= 3 ? 2.0f * HIST_STEP : HIST_STEP;
    }

    /// @brief Whether the round each state was last fought over is kept
    bool stampsFought() const
    {
        const GRID_STRATEGY& st = m_v.strategy;
        return st.schedule >= 2 || st.histDecay < 1.0f || st.recent > 0;
    }

    /// @brief History of the places not fought over this round fades; what is left under a tenth of
    /// a step is gone
    void decayHistory()
    {
        const float  d = m_v.strategy.histDecay;
        const size_t S = (size_t) m_w.L * m_w.cells;
        const uint16_t round = (uint16_t) m_round.load();

        auto fade = [&]( float& aHist, size_t aState )
        {
            if( aHist > 0 && ( m_fought.empty() || m_fought[aState] != round ) )
            {
                aHist *= d;

                if( aHist < 0.1f * HIST_STEP )
                    aHist = 0;
            }
        };

        for( size_t s = 0; s < S; ++s )
            fade( m_hist[s], s );

        for( size_t i = 0; i < m_histVia.size(); ++i )
            fade( m_histVia[i], S + i );
    }

    /// @brief Whether the net passes where nets were fought over in the last rounds (strategy recent)
    bool throughRecentHistory( int aNet ) const
    {
        if( m_fought.empty() )
            return false;

        const size_t S = (size_t) m_w.L * m_w.cells;
        const int    since = m_round - m_v.strategy.recent;

        auto recent = [&]( size_t aState ) { return m_fought[aState] && (int) m_fought[aState] >= since; };

        for( const auto& path : m_nets[aNet].paths )
        {
            for( uint32_t s : path )
            {
                if( recent( s ) )
                    return true;
            }
        }

        for( uint32_t i : m_nets[aNet].vias )
        {
            if( recent( S + i ) )
                return true;
        }

        return false;
    }

    /// @brief After a round: its history increments and the heat per tile
    void recordRound()
    {
        if( !m_lane )
            return;

        // in a replay the round is the parent's, already in the lane
        if( replaying() )
        {
            m_histTaken.clear();
            return;
        }

        const GRID_TIMELINE& t = *m_timeline;
        const PLAN_GRID&     g = m_w.grid;
        std::vector<uint16_t> heat( (size_t) t.tnx * t.tny, 0 );

        for( int l = 0; l < m_w.L; ++l )
        {
            const float* hist = m_hist.data() + (size_t) l * m_w.cells;

            for( int y = 0; y < g.ny; ++y )
            {
                uint16_t* row = heat.data() + (size_t) ( y / t.tile ) * t.tnx;

                for( int x = 0; x < g.nx; ++x )
                {
                    const float v = hist[(size_t) y * g.nx + x];

                    if( v > 0 )
                    {
                        uint16_t& h = row[x / t.tile];
                        h = std::max<uint16_t>( h, (uint16_t) std::min( v, 65535.0f ) );
                    }
                }
            }
        }

        std::lock_guard<std::recursive_mutex> lock( m_lane->Mutex() );
        m_lane->histByRound.push_back( std::move( m_histTaken ) );
        m_histTaken.clear();
        m_lane->heatByRound.push_back( std::move( heat ) );
    }

    bool replaying() const { return m_replay && m_replayAt < m_replayEnd; }

    /// @brief Why a net's copper does not hold in this world (empty: it holds): over copper or a
    /// keep-out not its own, its ends moved, or ends left open
    std::string brokenBy( int aNet ) const
    {
        const WORLD::NET& wn = m_w.nets[aNet];
        const NET_STATE&  net = m_nets[aNet];

        if( net.reached.size() != wn.ends.size() )
            return "its pads changed";

        std::unordered_map<uint32_t, int> endAt;

        for( size_t e = 0; e < wn.ends.size(); ++e )
        {
            for( uint32_t s : wn.ends[e] )
                endAt.emplace( s, (int) e );
        }

        size_t first = 0;

        while( first < wn.ends.size() && ( wn.ends[first].empty() || wn.walled[first] ) )
            first++;

        if( first == wn.ends.size() || !net.reached[first] )
            return "its pads changed";

        std::unordered_set<uint32_t> tree( wn.ends[first].begin(), wn.ends[first].end() );
        std::vector<bool>            reached( wn.ends.size(), false );
        reached[first] = true;

        for( const auto& path : net.paths )
        {
            if( path.empty() )
                continue;

            auto end = endAt.find( path.back() );

            if( !tree.count( path.front() ) || end == endAt.end() )
                return "its pads moved";

            for( size_t k = 0; k < path.size(); ++k )
            {
                const uint32_t s = path[k];

                if( !m_w.TrackOk( wn.sizes, s, wn.code ) && !m_w.InOwnEnd( s, wn.code ) )
                    return "crosses copper or a keep-out";

                if( k > 0 && s % m_w.cells == path[k - 1] % m_w.cells && !m_w.ViaOk( wn.sizes, (uint32_t) ( s % m_w.cells ), wn.code ) )
                    return "a via over copper or a keep-out";
            }

            reached[end->second] = true;
            tree.insert( path.begin(), path.end() );
            tree.insert( wn.ends[end->second].begin(), wn.ends[end->second].end() );
        }

        for( size_t e = 0; e < wn.ends.size(); ++e )
        {
            if( !reached[e] && !wn.ends[e].empty() && !wn.walled[e] )
                return "not joined";
        }

        return std::string();
    }

    /// @brief In a replay: the recorded copper of the step it is at, for aNet
    void takeRecorded( int aNet )
    {
        const GRID_STEP& st = m_replay->steps[m_replayAt];

        if( st.net != aNet )
        {
            m_diverged = true;
            return;
        }

        for( ; m_replayDead < m_replay->dead.size() && m_replay->dead[m_replayDead].step <= m_replayAt; ++m_replayDead )
        {
            const GRID_LANE::DEAD& d = m_replay->dead[m_replayDead];
            ( d.keepOut ? m_keepDead : m_dead )[d.net][d.end] = true;
        }

        const WORLD::NET& wn = m_w.nets[aNet];
        NET_STATE&        net = m_nets[aNet];

        if( st.path != GRID_STEP::NONE )
        {
            net.paths = m_replay->paths[st.path].paths;
            net.reached = m_replay->paths[st.path].reached;
        }
        else
        {
            // no copper: the first end alone, as the search leaves it
            net.paths.clear();
            net.reached.assign( wn.ends.size(), false );

            for( size_t e = 0; e < wn.ends.size(); ++e )
            {
                if( !wn.ends[e].empty() && !wn.walled[e] )
                {
                    net.reached[e] = true;
                    break;
                }
            }
        }

        // pulled tight a net keeps its vias
        if( st.stage != STAGE_PULL_TIGHT )
        {
            net.vias.clear();

            for( const auto& path : net.paths )
            {
                for( size_t k = 1; k < path.size(); ++k )
                {
                    if( path[k] % m_w.cells == path[k - 1] % m_w.cells )
                        net.vias.push_back( (uint32_t) ( path[k] % m_w.cells ) );
                }
            }
        }

        m_expanded = st.expanded;
        std::copy( std::begin( st.box ), std::end( st.box ), m_box.begin() );
    }

    bool stopped() const
    {
        return m_stop.load( std::memory_order_relaxed ) || m_abandoned.load( std::memory_order_relaxed )
               || m_diverged.load( std::memory_order_relaxed ) || OverCap()
               || ( m_params.cancel && m_params.cancel->load( std::memory_order_relaxed ) );
    }

    bool throughHistory( int aNet ) const
    {
        for( const auto& path : m_nets[aNet].paths )
        {
            for( uint32_t s : path )
            {
                if( m_hist[s] > 0 )
                    return true;
            }
        }

        for( uint32_t i : m_nets[aNet].vias )
        {
            if( m_histVia[i] > 0 )
                return true;
        }

        return false;
    }

    /// @brief Where a crowded net is crowded and by whom (the first place), for the report
    CROWDING describeCrowding( int aNet ) const
    {
        CROWDING  out;
        const int k = m_w.nets[aNet].sizes;
        out.net = m_w.nets[aNet].code;

        auto by = [&]( uint32_t aState, bool aVia )
        {
            for( size_t o = 0; o < m_nets.size(); ++o )
            {
                if( (int) o == aNet || m_nets[o].markedTrack.empty() )
                    continue;

                const std::vector<uint32_t>& marked = aVia ? m_nets[o].markedVia[k] : m_nets[o].markedTrack[k];

                if( std::binary_search( marked.begin(), marked.end(), aState ) )
                    out.by.push_back( m_w.nets[o].code );
            }
        };

        for( const auto& path : m_nets[aNet].paths )
        {
            for( uint32_t s : path )
            {
                if( out.by.empty() && m_occTrack[k][s] >= 2 && !m_w.InOwnEnd( s, out.net ) )
                {
                    out.at = m_w.grid.Centre( (int) ( s % m_w.cells ) );
                    out.layer = (int) ( s / m_w.cells );
                    by( s, false );
                }
            }
        }

        for( uint32_t i : m_nets[aNet].vias )
        {
            if( out.by.empty() && m_occVia[k][i] >= 2 )
            {
                out.at = m_w.grid.Centre( (int) i );
                out.layer = -1;
                by( i, true );
            }
        }

        return out;
    }

    /// @brief Cells along the paths (a diagonal step counts 1.41)
    double length( const NET_STATE& aNet ) const
    {
        double len = 0;

        for( const auto& path : aNet.paths )
        {
            for( size_t k = 1; k < path.size(); ++k )
            {
                const int a = (int) ( path[k - 1] % m_w.cells ), b = (int) ( path[k] % m_w.cells );

                if( a != b )
                    len += ( a % m_w.grid.nx != b % m_w.grid.nx && a / m_w.grid.nx != b / m_w.grid.nx ) ? 1.41421 : 1.0;
            }
        }

        return len;
    }

    /// @brief A path drawn tight: each run on a layer as few straight or two-leg (45 / 90 degree)
    /// pieces as stay clear of the fixed copper and of the other nets, turns of 90 degrees at most;
    /// a piece ends at each of aBranches it passes
    void pullTight( int aNet, std::vector<uint32_t>& aPath, const std::unordered_set<uint32_t>& aBranches ) const
    {
        const WORLD::NET& wn = m_w.nets[aNet];
        const PLAN_GRID&  g = m_w.grid;
        const size_t      cells = m_w.cells;
        const int         k = wn.sizes;

        // between a connector's pin rows only where the path went already
        std::unordered_set<uint32_t> inRows;

        if( !m_w.rows.empty() )
        {
            for( uint32_t s : aPath )
            {
                if( m_w.rows[s % cells] )
                    inRows.insert( s );
            }
        }

        auto free = [&]( uint32_t s )
        {
            if( m_w.InOwnEnd( s, wn.code ) )
                return true;

            if( !m_w.rows.empty() && m_w.rows[s % cells] && !inRows.count( s ) )
                return false;

            return m_w.TrackOk( k, s, wn.code ) && m_occTrack[k][s] == 0;
        };

        auto dirOf = []( int dx, int dy )
        {
            for( int d = 0; d < 8; ++d )
            {
                if( DX[d] == dx && DY[d] == dy )
                    return d;
            }

            return (int) NO_DIR;
        };

        auto sgn = []( int v ) { return ( v > 0 ) - ( v < 0 ); };

        // the cells after aFrom up to aTo on layer aLayer, straight leg first or diagonal leg first;
        // empty when a cell is taken, a diagonal cuts a closed corner or a turn is sharper than 90
        auto legs = [&]( uint32_t aFrom, uint32_t aTo, bool aStraightFirst, int aLastDir, std::vector<uint32_t>& aOut, int& aEndDir )
        {
            aOut.clear();
            const size_t off = aFrom / cells * cells;
            int          x = (int) ( aFrom % cells % g.nx ), y = (int) ( aFrom % cells / g.nx );
            const int    tx = (int) ( aTo % cells % g.nx ), ty = (int) ( aTo % cells / g.nx );
            const int    adx = std::abs( tx - x ), ady = std::abs( ty - y );
            const int    diag = std::min( adx, ady );
            const int    sx = sgn( tx - x ), sy = sgn( ty - y );
            const int    dDiag = dirOf( sx, sy );
            const int    dStraight = adx > ady ? dirOf( sx, 0 ) : dirOf( 0, sy );
            const int    nStraight = std::max( adx, ady ) - diag;
            int          last = aLastDir;

            for( int leg = 0; leg < 2; ++leg )
            {
                const bool straight = ( leg == 0 ) == aStraightFirst;
                const int  d = straight ? dStraight : dDiag;
                const int  count = straight ? nStraight : diag;

                if( count == 0 )
                    continue;

                if( last != NO_DIR )
                {
                    int turn = std::abs( d - last );

                    if( std::min( turn, 8 - turn ) > 2 )
                        return false;
                }

                for( int c = 0; c < count; ++c )
                {
                    if( d & 1 )
                    {
                        const uint32_t a = (uint32_t) ( off + g.Index( x + DX[d], y ) );
                        const uint32_t b = (uint32_t) ( off + g.Index( x, y + DY[d] ) );

                        if( !m_w.TrackOk( k, a, wn.code ) && !m_w.TrackOk( k, b, wn.code ) )
                            return false;
                    }

                    x += DX[d];
                    y += DY[d];
                    const uint32_t s = (uint32_t) ( off + g.Index( x, y ) );

                    if( !free( s ) )
                        return false;

                    aOut.push_back( s );
                }

                last = d;
            }

            aEndDir = last;
            return true;
        };

        std::vector<uint32_t> out;
        std::vector<uint32_t> piece, best;
        int                   lastDir = NO_DIR;
        size_t                i = 0;

        if( !aPath.empty() )
            out.push_back( aPath[0] );

        while( i + 1 < aPath.size() )
        {
            // a via: kept where it is
            if( aPath[i + 1] / cells != aPath[i] / cells )
            {
                out.push_back( aPath[++i] );
                lastDir = NO_DIR;
                continue;
            }

            size_t j = i + 1, bestJ = i;
            int    bestDir = NO_DIR;

            for( ; j < aPath.size() && aPath[j] / cells == aPath[i] / cells; ++j )
            {
                int  endDir = NO_DIR;
                bool ok = legs( aPath[i], aPath[j], true, lastDir, piece, endDir )
                          || legs( aPath[i], aPath[j], false, lastDir, piece, endDir );

                if( ok )
                {
                    bestJ = j;
                    bestDir = endDir;
                    best.swap( piece );
                }
                else if( j > bestJ + 8 )
                {
                    break;
                }

                if( aBranches.count( aPath[j] ) )
                    break;
            }

            if( bestJ == i )
            {
                // not even the next cell by the rules: the path as it was from here
                out.insert( out.end(), aPath.begin() + i + 1, aPath.end() );
                break;
            }

            out.insert( out.end(), best.begin(), best.end() );
            lastDir = bestDir;
            i = bestJ;
        }

        aPath.swap( out );
    }

    int conflicts( int aNet ) const
    {
        const int k = m_w.nets[aNet].sizes;
        int       c = 0;

        for( const auto& path : m_nets[aNet].paths )
        {
            for( uint32_t s : path )
                c += m_occTrack[k][s] >= 2 && !m_w.InOwnEnd( s, m_w.nets[aNet].code );
        }

        for( uint32_t i : m_nets[aNet].vias )
            c += m_occVia[k][i] >= 2;

        return c;
    }

    /// @brief The cells within the disks around the centres, each once
    void dilate( const std::vector<std::pair<const std::vector<uint32_t>*, const DISK*>>& aGroups, size_t aOffset,
                 std::vector<uint32_t>& aOut )
    {
        const PLAN_GRID& g = m_w.grid;
        m_spans.clear();

        for( const auto& [centres, disk] : aGroups )
        {
            for( uint32_t i : *centres )
            {
                const int cx = (int) ( i % g.nx ), cy = (int) ( i / g.nx );

                for( int dy = -disk->r; dy <= disk->r; ++dy )
                {
                    const int h = disk->half[dy + disk->r];
                    const int y = cy + dy;

                    if( h < 0 || y < 0 || y >= g.ny )
                        continue;

                    m_spans.push_back( { y, std::max( 0, cx - h ), std::min( g.nx - 1, cx + h ) } );
                }
            }
        }

        std::sort( m_spans.begin(), m_spans.end() );

        for( size_t k = 0; k < m_spans.size(); )
        {
            const int y = m_spans[k][0];
            int       x0 = m_spans[k][1], x1 = m_spans[k][2];

            for( ++k; k < m_spans.size() && m_spans[k][0] == y && m_spans[k][1] <= x1 + 1; ++k )
                x1 = std::max( x1, m_spans[k][2] );

            for( int x = x0; x <= x1; ++x )
                aOut.push_back( (uint32_t) ( aOffset + g.Index( x, y ) ) );
        }
    }

    void markNet( int aNet )
    {
        NET_STATE&   net = m_nets[aNet];
        const int    a = m_w.nets[aNet].sizes;
        const size_t K = m_w.sizes.size();
        const size_t cells = m_w.cells;

        std::vector<std::vector<uint32_t>> onLayer( m_w.L );
        std::vector<uint32_t>              all;

        for( const auto& path : net.paths )
        {
            for( uint32_t s : path )
            {
                if( m_w.InOwnEnd( s, m_w.nets[aNet].code ) )
                    continue;

                onLayer[s / cells].push_back( (uint32_t) ( s % cells ) );
                all.push_back( (uint32_t) ( s % cells ) );
            }
        }

        for( auto& l : onLayer )
        {
            std::sort( l.begin(), l.end() );
            l.erase( std::unique( l.begin(), l.end() ), l.end() );
        }

        std::sort( all.begin(), all.end() );
        all.erase( std::unique( all.begin(), all.end() ), all.end() );

        net.markedTrack.assign( K, {} );
        net.markedVia.assign( K, {} );

        for( size_t b = 0; b < K; ++b )
        {
            for( int l = 0; l < m_w.L; ++l )
            {
                dilate( { { &onLayer[l], &m_trackDisk[a][b][0] }, { &net.vias, &m_trackDisk[a][b][1] } }, (size_t) l * cells,
                        net.markedTrack[b] );
            }

            dilate( { { &all, &m_viaDisk[a][b][0] }, { &net.vias, &m_viaDisk[a][b][1] } }, 0, net.markedVia[b] );

            for( uint32_t s : net.markedTrack[b] )
                m_occTrack[b][s]++;

            for( uint32_t i : net.markedVia[b] )
                m_occVia[b][i]++;
        }

        if( !m_band.empty() && m_w.nets[aNet].group >= 0 )
        {
            net.markedBand.clear();

            for( int l = 0; l < m_w.L; ++l )
                dilate( { { &onLayer[l], &m_bandDisk[a] } }, (size_t) l * cells, net.markedBand );

            const uint16_t g = (uint16_t) ( m_w.nets[aNet].group + 1 );

            for( uint32_t s : net.markedBand )
            {
                m_band[s]++;
                m_bandGroup[s] = g;
            }
        }

        record( aNet, m_stage );
    }

    void unmark( int aNet )
    {
        NET_STATE& net = m_nets[aNet];

        for( size_t b = 0; b < net.markedTrack.size(); ++b )
        {
            for( uint32_t s : net.markedTrack[b] )
                m_occTrack[b][s]--;

            for( uint32_t i : net.markedVia[b] )
                m_occVia[b][i]--;
        }

        for( uint32_t s : net.markedBand )
        {
            if( --m_band[s] == 0 )
                m_bandGroup[s] = 0;
        }

        net.markedTrack.clear();
        net.markedVia.clear();
        net.markedBand.clear();
        m_box = { -1, -1, -1, -1 };

        if( m_lane )
            touchChanged( aNet );
    }

    /// @param aGiveUp asked after each connection: true stops the net there (its copper is not wanted)
    void route( int aNet, float aPf, bool aHard, const std::function<bool( const NET_STATE& )>& aGiveUp = {} )
    {
        const int64_t before = m_expanded;

        if( replaying() )
            takeRecorded( aNet );
        else
            routeTree( aNet, aPf, aHard, aGiveUp );

        m_expandedBy[aNet] += m_expanded - before;
    }

    /// @brief The net as a tree: from its first end, each time to the nearest end left
    void routeTree( int aNet, float aPf, bool aHard, const std::function<bool( const NET_STATE& )>& aGiveUp )
    {
        const WORLD::NET& wn = m_w.nets[aNet];
        NET_STATE&        net = m_nets[aNet];
        net.paths.clear();
        net.vias.clear();
        net.reached.assign( wn.ends.size(), false );

        size_t first = 0;

        while( first < wn.ends.size() && ( wn.ends[first].empty() || wn.walled[first] ) )
            first++;

        if( first == wn.ends.size() )
            return;

        std::vector<uint32_t> tree = wn.ends[first];
        net.reached[first] = true;

        std::vector<int> left;

        for( size_t e = 0; e < wn.ends.size(); ++e )
        {
            if( e != first && !wn.ends[e].empty() && !wn.walled[e] && !m_dead[aNet][e]
                && !( m_keepOut && m_keepDead[aNet][e] ) )
                left.push_back( (int) e );
        }

        while( !left.empty() && !stopped() )
        {
            std::vector<uint32_t> path;
            const int             end = search( aNet, tree, left, aPf, aHard, path );

            if( end < 0 )
            {
                // nothing but fixed copper in the way: no round will reach them
                if( m_walledIn || m_keepWalledIn )
                {
                    for( int e : left )
                    {
                        ( m_walledIn ? m_dead : m_keepDead )[aNet][e] = true;

                        if( m_lane )
                            m_lane->AddDead( aNet, e, !m_walledIn );
                    }
                }

                break;
            }

            net.reached[end] = true;
            std::erase( left, end );

            for( size_t k = 1; k < path.size(); ++k )
            {
                if( path[k] % m_w.cells == path[k - 1] % m_w.cells )
                    net.vias.push_back( (uint32_t) ( path[k] % m_w.cells ) );
            }

            tree.insert( tree.end(), path.begin(), path.end() );
            tree.insert( tree.end(), wn.ends[end].begin(), wn.ends[end].end() );
            net.paths.push_back( std::move( path ) );

            if( aGiveUp && !left.empty() && aGiveUp( net ) )
                break;
        }
    }

    struct OPEN
    {
        float    f;
        float    g;
        uint32_t s;

        // a total order: the cheapest first, then the deepest, then the lowest state
        bool operator<( const OPEN& o ) const
        {
            if( f != o.f )
                return f > o.f;

            if( g != o.g )
                return g < o.g;

            return s > o.s;
        }
    };

    /// @brief A* from the tree to the nearest of the ends left, in a window that grows when it fails
    int search( int aNet, const std::vector<uint32_t>& aTree, const std::vector<int>& aLeft, float aPf, bool aHard,
                std::vector<uint32_t>& aPath )
    {
        const WORLD::NET& wn = m_w.nets[aNet];
        const PLAN_GRID&  g = m_w.grid;
        const size_t      cells = m_w.cells;

        m_stamp++;
        counts().searches++;

        for( int e : aLeft )
        {
            for( uint32_t s : wn.ends[e] )
            {
                m_node[s].target = m_stamp;
                m_targetEnd[s] = e;
            }
        }

        int bx0 = INT_MAX, by0 = INT_MAX, bx1 = INT_MIN, by1 = INT_MIN;

        auto grow = [&]( int x, int y )
        {
            bx0 = std::min( bx0, x );
            by0 = std::min( by0, y );
            bx1 = std::max( bx1, x );
            by1 = std::max( by1, y );
        };

        for( uint32_t s : aTree )
            grow( (int) ( s % cells % g.nx ), (int) ( s % cells / g.nx ) );

        for( int e : aLeft )
        {
            grow( wn.endBox[e][0], wn.endBox[e][1] );
            grow( wn.endBox[e][2], wn.endBox[e][3] );
        }

        const int span = std::max( bx1 - bx0, by1 - by0 );
        m_walledIn = false;
        m_keepWalledIn = false;
        m_keepRefused = false;
        int                   bestEnd = -1;
        float                 bestCost = std::numeric_limits<float>::max();
        std::vector<uint32_t> best;
        bool                  widened = false;
        bool                  flooded = false;
        int64_t               bestStates = 0;
        int       margin = std::max( (int) ( pcbIUScale.mmToIU( 2.0 ) / g.cell ), m_oneWindow ? span : span * 3 / 10 );

        // far apart: the tiles' distance to the ends guides the search round what is in the way
        m_guide = span > GUIDE_SPAN * m_w.tile ? &guide( aNet, aLeft ) : nullptr;

        for( ;; )
        {
            const int  x0 = std::max( 0, bx0 - margin ), y0 = std::max( 0, by0 - margin );
            const int  x1 = std::min( g.nx - 1, bx1 + margin ), y1 = std::min( g.ny - 1, by1 + margin );
            const bool whole = x0 == 0 && y0 == 0 && x1 == g.nx - 1 && y1 == g.ny - 1;

            const int64_t windowFrom = m_expanded;
            const int     end = searchIn( aNet, aTree, aLeft, aPf, aHard, x0, y0, x1, y1, aPath );
            const int64_t windowStates = m_expanded - windowFrom;

            counts().windows++;
            counts().expanded += windowStates;
            counts().wholeBoard += whole;
            counts().overBudget += m_overBudget;

            counts().detours += widened;

            if( end >= 0 && m_lastCost < bestCost )
            {
                counts().detoursWon += widened;
                counts().expandedLost += bestStates;
                bestStates = windowStates;
                bestEnd = end;
                bestCost = m_lastCost;
                best = aPath;
            }
            else
            {
                counts().expandedLost += windowStates;
            }

            // a path through vias may only be the window's: a detour around it is tried once (not
            // when the search never met the window's edge: a wider one finds the same).  In the rounds
            // only in the last: each round before routes the net again anyway
            const bool detour = m_stage != STAGE_ROUNDS || m_round >= m_firstRound + m_params.maxRounds - 1;
            bool       through = false;

            for( size_t k = 1; detour && end >= 0 && k < aPath.size() && !through; ++k )
                through = aPath[k] % cells == aPath[k - 1] % cells;

            // a path through room another net holds may only be the window's: the way round it within the
            // quality bound is looked for once, the window as wide as the bound
            bool crowded = false;

            for( size_t k = 0; m_boundReach > 0 && !aHard && end >= 0 && k < aPath.size() && !crowded; ++k )
                crowded = m_occTrack[wn.sizes][aPath[k]] > 0;

            through = through || crowded;

            // a search that never reached the window's edge is the whole board's
            const bool closed = !m_hitEdge && !m_overBudget;

            if( ( end >= 0 && ( !through || widened || !m_hitEdge ) ) || whole || closed || m_oneWindow || stopped() )
            {
                if( bestEnd >= 0 )
                {
                    aPath = std::move( best );
                    return bestEnd;
                }

                counts().failed++;

                // a via the keep-out refused is no fixed copper: the stage without it tries again
                m_walledIn = ( whole || closed ) && !aHard && !m_overBudget && !m_keepRefused && !stopped();

                // only the keep-out in the way: no search reaches them while it holds
                m_keepWalledIn = ( whole || closed ) && !aHard && !m_overBudget && m_keepRefused && m_keepOut && !stopped();
                return -1;
            }

            // a wider window helps only if the ends can be reached at all: a flood over the board's
            // open states says when they cannot (each wider window would search all it holds)
            if( bestEnd < 0 && !flooded )
            {
                flooded = true;
                bool keepRefused = false;

                const int64_t floodFrom = m_expanded;
                const bool    reached = reachable( aNet, aTree, aLeft, aHard, keepRefused );

                counts().floods++;
                counts().floodVisited += m_expanded - floodFrom;

                if( !reached )
                {
                    counts().floodsShut++;
                    counts().failed++;
                    // as the whole board's search would have found it: fixed copper alone, or with the keep-out
                    m_walledIn = !aHard && !keepRefused;
                    m_keepWalledIn = !aHard && keepRefused && m_keepOut;
                    return -1;
                }
            }

            ( end >= 0 ? counts().widenedThrough : counts().widenedEmpty ) += windowStates;
            widened = widened || end >= 0;

            margin = crowded ? std::max( margin * 2 + 1, m_boundReach ) : margin * 2 + 1;
            m_stamp++;   // the window's search marks out; targets marked again

            for( int e : aLeft )
            {
                for( uint32_t s : wn.ends[e] )
                {
                    m_node[s].target = m_stamp;
                    m_targetEnd[s] = e;
                }
            }
        }
    }

    /// @brief Each tile's distance to the nearest end left (per layer, over open tiles, vias where one
    /// fits): a lower bound with what is in the way; kept per net and end set, the tiles never change
    const std::vector<uint16_t>& guide( int aNet, const std::vector<int>& aLeft )
    {
        std::vector<int> key = aLeft;
        std::sort( key.begin(), key.end() );
        key.push_back( (int) m_viaScale );
        key.push_back( aNet );

        if( auto it = m_guides.find( key ); it != m_guides.end() )
            return it->second;

        const WORLD::NET& wn = m_w.nets[aNet];
        const size_t      cells = m_w.cells;
        const int         T = m_w.tile, tnx = m_w.tnx, tny = m_w.tny, L = m_w.L, k = wn.sizes;
        const size_t      tiles = (size_t) tnx * tny;
        std::vector<float> dist( tiles * L, std::numeric_limits<float>::max() );
        std::vector<uint8_t> own( tiles * L, 0 );
        std::priority_queue<OPEN> open;

        for( int e = 0; e < (int) wn.ends.size(); ++e )
        {
            const bool target = std::find( aLeft.begin(), aLeft.end(), e ) != aLeft.end();

            for( uint32_t s : wn.ends[e] )
            {
                const uint32_t n = (uint32_t) ( ( s / cells ) * tiles + m_w.TileOf( (int) ( s % cells ) ) );
                own[n] = 1;

                if( target && dist[n] > 0 )
                {
                    dist[n] = 0;
                    open.push( { 0, 0, n } );
                }
            }
        }

        while( !open.empty() )
        {
            const OPEN top = open.top();
            open.pop();

            if( top.g > dist[top.s] )
                continue;

            const int l = (int) ( top.s / tiles ), t = (int) ( top.s % tiles );
            const int x = t % tnx, y = t / tnx;

            auto relax = [&]( uint32_t n, float cost )
            {
                if( top.g + cost < dist[n] )
                {
                    dist[n] = top.g + cost;
                    open.push( { dist[n], dist[n], n } );
                }
            };

            for( int d = 0; d < 8; ++d )
            {
                const int nx = x + DX[d], ny = y + DY[d];

                if( nx < 0 || ny < 0 || nx >= tnx || ny >= tny )
                    continue;

                const uint32_t n = (uint32_t) ( (size_t) l * tiles + ny * tnx + nx );

                if( own[n] || m_w.tileFree[k][n] >= GUIDE_OPEN )
                    relax( n, ( ( d & 1 ) ? 14.0f : 10.0f ) * T );
            }

            if( wn.vias && L > 1 && m_w.tileVia[k][t] )
            {
                for( int to = 0; to < L; ++to )
                {
                    if( to != l )
                        relax( (uint32_t) ( (size_t) to * tiles + t ), m_viaCost * m_viaScale );
                }
            }
        }

        // in tile units, less a tile's diagonal: a cell may sit anywhere in its tile
        std::vector<uint16_t> out( tiles * L );

        for( size_t n = 0; n < out.size(); ++n )
        {
            const float d = dist[n] == std::numeric_limits<float>::max() ? 0.0f : std::max( 0.0f, dist[n] / T - 14.0f );
            out[n] = (uint16_t) std::min( d, 65535.0f );
        }

        // a net of hundreds of ends makes a guide per search: the cache stays within its budget
        if( m_guideBytes + out.size() * sizeof( uint16_t ) > GUIDE_CACHE_BYTES )
        {
            m_guides.clear();
            m_guideBytes = 0;
        }

        m_guideBytes += out.size() * sizeof( uint16_t );
        return m_guides.emplace( std::move( key ), std::move( out ) ).first->second;
    }

    /// @brief reachable() with other nets' copper closed, flooded from the tree and from the ends at
    /// once, a state from the side with less waiting each time: the side that runs out first decides,
    /// so an end walled in a pocket costs the pocket, not the board.  The steps from the ends are the
    /// tree's steps reversed (a state is entered only if open, the corner and via rules are symmetric)
    bool reachableBoth( int aNet, const std::vector<uint32_t>& aTree, const std::vector<int>& aLeft )
    {
        const WORLD::NET& wn = m_w.nets[aNet];
        const PLAN_GRID&  g = m_w.grid;
        const size_t      cells = m_w.cells;
        const int         k = wn.sizes;
        const int         L = m_w.L;
        const uint32_t    stamp = m_stamp;
        const size_t      states = (size_t) L * cells;

        m_flooded.assign( states, false );
        m_floodedBack.assign( states, false );
        m_floodTree.assign( states, false );
        m_floodQueue.clear();
        m_floodBackQueue.clear();

        auto target = [&]( uint32_t n ) { return m_node[n].target == stamp; };

        auto open = [&]( uint32_t n )
        {
            if( target( n ) )
                return true;

            if( !m_w.TrackOk( k, n, wn.code ) )
                return false;

            return m_w.InOwnEnd( n, wn.code ) || !m_occTrack[k][n];
        };

        auto viaPasses = [&]( int i )
        {
            return wn.vias && L > 1 && m_w.ViaOk( k, (uint32_t) i, wn.code )
                   && !( m_keepOut && ( m_w.keep[i] & ~wn.chips ) ) && !m_occVia[k][i];
        };

        for( uint32_t s : aTree )
        {
            if( target( s ) )
                return true;

            m_floodTree[s] = true;

            if( !m_flooded[s] )
            {
                m_flooded[s] = true;
                m_floodQueue.push_back( s );
            }
        }

        for( int e : aLeft )
        {
            for( uint32_t s : wn.ends[e] )
            {
                if( target( s ) && !m_floodedBack[s] )
                {
                    m_floodedBack[s] = true;
                    m_floodBackQueue.push_back( s );
                }
            }
        }

        // aBack: a step from the ends, to a state the tree may step from
        auto steps = [&]( uint32_t s, bool aBack, auto&& aTo )
        {
            const int l = (int) ( s / cells );
            const int i = (int) ( s % cells );
            const int x = i % g.nx, y = i / g.nx;

            for( int d = 0; d < 8; ++d )
            {
                const int nx = x + DX[d], ny = y + DY[d];

                if( nx < 0 || ny < 0 || nx >= g.nx || ny >= g.ny )
                    continue;

                const uint32_t n = (uint32_t) ( (size_t) l * cells + g.Index( nx, ny ) );

                if( d & 1 )
                {
                    const uint32_t a = (uint32_t) ( (size_t) l * cells + g.Index( nx, y ) );
                    const uint32_t b = (uint32_t) ( (size_t) l * cells + g.Index( x, ny ) );

                    if( !m_w.TrackOk( k, a, wn.code ) && !m_w.TrackOk( k, b, wn.code ) )
                        continue;
                }

                if( aBack ? ( m_floodTree[n] || open( n ) ) : open( n ) )
                {
                    if( aTo( n ) )
                        return true;
                }
            }

            if( viaPasses( i ) )
            {
                for( int to = 0; to < L; ++to )
                {
                    const uint32_t n = (uint32_t) ( (size_t) to * cells + i );

                    if( to != l && ( aBack ? ( m_floodTree[n] || open( n ) ) : open( n ) ) && aTo( n ) )
                        return true;
                }
            }

            return false;
        };

        int64_t visited = 0;

        for( size_t qf = 0, qb = 0; qf < m_floodQueue.size() && qb < m_floodBackQueue.size(); )
        {
            if( ( ++visited & 65535 ) == 0 && stopped() )
                break;

            const bool back = m_floodBackQueue.size() - qb < m_floodQueue.size() - qf;
            bool       met = false;

            if( back )
            {
                met = steps( m_floodBackQueue[qb++], true,
                             [&]( uint32_t n )
                             {
                                 if( m_flooded[n] || m_floodTree[n] )
                                     return true;

                                 if( !m_floodedBack[n] )
                                 {
                                     m_floodedBack[n] = true;
                                     m_floodBackQueue.push_back( n );
                                 }

                                 return false;
                             } );
            }
            else
            {
                met = steps( m_floodQueue[qf++], false,
                             [&]( uint32_t n )
                             {
                                 if( m_floodedBack[n] )
                                     return true;

                                 if( !m_flooded[n] )
                                 {
                                     m_flooded[n] = true;
                                     m_floodQueue.push_back( n );
                                 }

                                 return false;
                             } );
            }

            if( met )
            {
                m_expanded += visited;
                return true;
            }
        }

        m_expanded += visited;

        // stopped: as if reachable, the search itself stops
        return stopped();
    }

    /// @brief Whether any end marked as a target of the current search can be reached from aTree over
    /// the whole board (aHard: other nets' copper closed).  Its moves are a superset of the A*'s (the
    /// same cells, corners and vias, no turn rule), so false means no window of the search reaches one.  aKeepRefused: it met
    /// a via spot only the chips' keep-out closed
    bool reachable( int aNet, const std::vector<uint32_t>& aTree, const std::vector<int>& aLeft, bool aHard,
                    bool& aKeepRefused )
    {
        // with others' copper closed only the answer counts (no keep-out verdict): from both sides
        if( aHard )
            return reachableBoth( aNet, aTree, aLeft );

        const WORLD::NET& wn = m_w.nets[aNet];
        const PLAN_GRID&  g = m_w.grid;
        const size_t      cells = m_w.cells;
        const int         k = wn.sizes;
        const int         L = m_w.L;
        const uint32_t    stamp = m_stamp;

        m_flooded.assign( (size_t) L * cells, false );
        m_floodQueue.clear();

        auto open = [&]( uint32_t n )
        {
            if( m_node[n].target == stamp )
                return true;

            if( !m_w.TrackOk( k, n, wn.code ) )
                return false;

            return !aHard || m_w.InOwnEnd( n, wn.code ) || !m_occTrack[k][n];
        };

        for( uint32_t s : aTree )
        {
            if( !m_flooded[s] )
            {
                m_flooded[s] = true;
                m_floodQueue.push_back( s );
            }
        }

        int64_t visited = 0;

        for( size_t q = 0; q < m_floodQueue.size(); ++q )
        {
            const uint32_t s = m_floodQueue[q];

            if( m_node[s].target == stamp )
            {
                m_expanded += visited;
                return true;
            }

            if( ( ++visited & 65535 ) == 0 && stopped() )
                break;

            const int l = (int) ( s / cells );
            const int i = (int) ( s % cells );
            const int x = i % g.nx, y = i / g.nx;

            for( int d = 0; d < 8; ++d )
            {
                const int nx = x + DX[d], ny = y + DY[d];

                if( nx < 0 || ny < 0 || nx >= g.nx || ny >= g.ny )
                    continue;

                const uint32_t n = (uint32_t) ( (size_t) l * cells + g.Index( nx, ny ) );

                if( m_flooded[n] )
                    continue;

                // as the search: a diagonal step may not cut the corner between two closed cells
                if( d & 1 )
                {
                    const uint32_t a = (uint32_t) ( (size_t) l * cells + g.Index( nx, y ) );
                    const uint32_t b = (uint32_t) ( (size_t) l * cells + g.Index( x, ny ) );

                    if( !m_w.TrackOk( k, a, wn.code ) && !m_w.TrackOk( k, b, wn.code ) )
                        continue;
                }

                if( open( n ) )
                {
                    m_flooded[n] = true;
                    m_floodQueue.push_back( n );
                }
            }

            if( !wn.vias || L < 2 || !m_w.ViaOk( k, (uint32_t) i, wn.code ) )
                continue;

            if( m_keepOut && ( m_w.keep[i] & ~wn.chips ) )
            {
                aKeepRefused = true;
                continue;
            }

            if( aHard && m_occVia[k][i] )
                continue;

            for( int to = 0; to < L; ++to )
            {
                const uint32_t n = (uint32_t) ( (size_t) to * cells + i );

                if( to != l && !m_flooded[n] && open( n ) )
                {
                    m_flooded[n] = true;
                    m_floodQueue.push_back( n );
                }
            }
        }

        m_expanded += visited;

        // stopped: as if reachable, the search itself stops
        return stopped();
    }

    int searchIn( int aNet, const std::vector<uint32_t>& aTree, const std::vector<int>& aLeft, float aPf, bool aHard,
                  int x0, int y0, int x1, int y1, std::vector<uint32_t>& aPath )
    {
        const WORLD::NET& wn = m_w.nets[aNet];
        const PLAN_GRID&  g = m_w.grid;
        const size_t      cells = m_w.cells;
        const int         k = wn.sizes;
        const int         L = m_w.L;
        const uint32_t    stamp = m_stamp;

        // OPEN's order is total: any queue pops the same
        std::vector<OPEN>& open = m_open;
        open.clear();

        auto push = [&]( const OPEN& aOpen )
        {
            open.push_back( aOpen );
            std::push_heap( open.begin(), open.end() );
        };

        const size_t tiles = (size_t) m_w.tnx * m_w.tny;

        if( m_lane )
        {
            if( m_box[0] < 0 )
                m_box = { x0, y0, x1, y1 };
            else
                m_box = { std::min( m_box[0], x0 ), std::min( m_box[1], y0 ), std::max( m_box[2], x1 ), std::max( m_box[3], y1 ) };
        }

        auto boxDistance = [&]( int e, int x, int y )
        {
            const auto& b = wn.endBox[e];
            const int   dx = std::max( { b[0] - x, 0, x - b[2] } );
            const int   dy = std::max( { b[1] - y, 0, y - b[3] } );
            return 10 * std::max( dx, dy ) + 4 * std::min( dx, dy );
        };

        // the quality gate's bound: a step leads to the end only if some leg (an end left to a pad of the tree)
        // through it can stay within the limit, the straight distances as the least ways (cells, x10)
        struct FOCI
        {
            float ex, ey, px, py, most;
        };

        std::vector<FOCI> foci;

        if( m_params.boundDetour > 0 )
        {
            std::vector<bool> left( wn.ends.size(), false );

            for( int e : aLeft )
                left[e] = true;

            const float slack = (float) m_params.boundSlack / (float) g.cell;

            for( int e : aLeft )
            {
                const auto& a = wn.endBox[e];

                for( size_t p = 0; p < wn.ends.size() && foci.size() <= BOUND_FOCI_MAX; ++p )
                {
                    if( left[p] )
                        continue;

                    const auto& b = wn.endBox[p];
                    const float ex = ( a[0] + a[2] ) / 2.0f, ey = ( a[1] + a[3] ) / 2.0f;
                    const float px = ( b[0] + b[2] ) / 2.0f, py = ( b[1] + b[3] ) / 2.0f;
                    // a pad's size: a way may leave or reach it anywhere on it
                    const float sizes = std::hypot( a[2] - a[0], a[3] - a[1] ) + std::hypot( b[2] - b[0], b[3] - b[1] );
                    foci.push_back( { ex, ey, px, py,
                                      m_params.boundDetour * std::hypot( ex - px, ey - py ) + slack + sizes + 2.0f } );
                }
            }

            if( foci.size() > BOUND_FOCI_MAX || aLeft.empty() )
                foci.clear();
        }

        m_boundReach = 0;

        for( const FOCI& f : foci )
            m_boundReach = std::max( m_boundReach, (int) std::ceil( f.most / 2.0f ) );

        auto inBound = [&]( int x, int y )
        {
            for( const FOCI& f : foci )
            {
                if( std::hypot( x - f.ex, y - f.ey ) + std::hypot( x - f.px, y - f.py ) <= f.most )
                    return true;
            }

            return false;
        };

        const bool bounded = !foci.empty();

        // many ends: looked up by buckets of cells, nearest rings first (the same minimum)
        const bool bucketed = aLeft.size() > END_BUCKETS_FROM;

        if( bucketed )
            m_endIndex.Build( wn.endBox, aLeft, g.nx, g.ny );

        auto h = [&]( int x, int y, int l )
        {
            int best = INT_MAX;

            if( bucketed )
            {
                const END_INDEX& ix = m_endIndex;
                const int        bx = x / ix.B, by = y / ix.B;
                const int        rings = std::max( ix.nx, ix.ny );

                for( int r = 0; r <= rings; ++r )
                {
                    // a box in ring r is at least (r - 1) * B + 1 cells away on one axis
                    if( r > 0 && best <= 10 * ( ( r - 1 ) * ix.B + 1 ) )
                        break;

                    for( int cy = by - r; cy <= by + r; ++cy )
                    {
                        if( cy < 0 || cy >= ix.ny )
                            continue;

                        const bool edgeRow = cy == by - r || cy == by + r;

                        for( int cx = bx - r; cx <= bx + r; cx += ( edgeRow || r == 0 ) ? 1 : 2 * r )
                        {
                            if( cx < 0 || cx >= ix.nx )
                                continue;

                            const size_t c = (size_t) cy * ix.nx + cx;

                            for( int q = ix.start[c]; q < ix.start[c + 1]; ++q )
                                best = std::min( best, boxDistance( ix.items[q], x, y ) );
                        }
                    }
                }
            }
            else
            {
                for( int e : aLeft )
                    best = std::min( best, boxDistance( e, x, y ) );
            }

            if( m_guide )
                best = std::max( best, (int) ( *m_guide )[(size_t) l * tiles + ( y / m_w.tile ) * m_w.tnx + x / m_w.tile] * m_w.tile );

            return m_v.strategy.astar * (float) best;
        };

        for( uint32_t s : aTree )
        {
            if( m_node[s].seen == stamp && m_node[s].g == 0 )
                continue;

            const int i = (int) ( s % cells );
            const int x = i % g.nx, y = i / g.nx;

            if( x < x0 || x > x1 || y < y0 || y > y1 )
                continue;

            m_node[s].seen = stamp;
            m_node[s].g = 0;
            m_node[s].parent = -1;
            m_dir[s] = NO_DIR;
            push( { h( x, y, (int) ( s / cells ) ), 0, s } );
            counts().seeds++;
        }

        const int64_t budget = 4LL * ( x1 - x0 + 1 ) * ( y1 - y0 + 1 ) * L;
        int64_t       taken = 0;
        m_overBudget = false;
        m_hitEdge = false;

        const int32_t*  track = m_w.track[k].data();
        const int32_t*  endOf = m_w.endOf.data();
        const uint16_t* occTrack = m_occTrack[k].data();
        const float*    hist = m_hist.data();
        const uint8_t*  rowsAt = m_w.rows.empty() ? nullptr : m_w.rows.data();
        const uint8_t*  bodyAt = m_w.body.empty() ? nullptr : m_w.body.data();
        const bool      band = wn.group >= 0 && !m_band.empty();
        const int32_t   code = wn.code;
        const uint8_t*  corridor = wn.corridor.empty() ? nullptr : wn.corridor.data();
        NODE*           node = m_node.data();
        uint8_t*        dirs = m_dir.data();

        auto trackOk = [&]( uint32_t aState )
        {
            const int32_t id = track[aState];
            return id == 0 || id == code;
        };

        // aCell: the state's cell
        auto cellCost = [&]( uint32_t s, uint32_t aCell ) -> float
        {
            if( endOf[s] == code )
                return 1.0f;

            const uint16_t occ = occTrack[s];
            const float    hug = !occ && band && m_band[s] && m_bandGroup[s] == wn.group + 1 ? m_params.hug : 1.0f;

            float rows = ( rowsAt && rowsAt[aCell] ? m_params.rowsCost : 1.0f )
                         * ( bodyAt && bodyAt[aCell] ? m_params.bodyCost : 1.0f );

            if( corridor )
            {
                const size_t t = ( aCell / g.nx / m_w.tile ) * m_w.tnx + ( aCell % g.nx ) / m_w.tile;

                if( !corridor[( s / cells ) * tiles + t] )
                    rows *= m_params.corridorCost;
            }

            if( aHard )
                return occ ? -1.0f : hug * rows;

            return ( 1.0f + hist[s] ) * ( 1.0f + aPf * occ ) * hug * rows;
        };

        while( !open.empty() )
        {
            const OPEN top = open.front();
            std::pop_heap( open.begin(), open.end() );
            open.pop_back();

            if( top.g > node[top.s].g )
                continue;

            if( node[top.s].target == stamp )
            {
                aPath.clear();

                for( int64_t s = top.s; s >= 0; s = node[s].parent )
                    aPath.push_back( (uint32_t) s );

                std::reverse( aPath.begin(), aPath.end() );
                m_lastCost = top.g;
                m_expanded += taken;
                return m_targetEnd[top.s];
            }

            if( ++taken > budget || ( ( taken & 4095 ) == 0 && stopped() ) )
            {
                m_overBudget = taken > budget;
                break;
            }

            const uint32_t s = top.s;
            const int      l = (int) ( s / cells );
            const int      i = (int) ( s % cells );
            const int      x = i % g.nx, y = i / g.nx;
            const int      dir = dirs[s];
            const size_t   layerAt = (size_t) l * cells;
            const int      pref = m_v.direction.empty() ? 0 : m_v.direction[l];

            auto relax = [&]( uint32_t n, float cost, int nd, int nx, int ny, int nl )
            {
                const float ng = top.g + cost;

                NODE& to = node[n];

                if( to.seen == stamp && ng >= to.g )
                    return;

                to.seen = stamp;
                to.g = ng;
                to.parent = (int32_t) s;
                dirs[n] = (uint8_t) nd;
                push( { ng + h( nx, ny, nl ), ng, n } );
            };

            for( int d = 0; d < 8; ++d )
            {
                const int nx = x + DX[d], ny = y + DY[d];

                if( nx < x0 || nx > x1 || ny < y0 || ny > y1 )
                {
                    m_hitEdge = m_hitEdge || ( nx >= 0 && ny >= 0 && nx < g.nx && ny < g.ny );
                    continue;
                }

                // no sharp turns
                int turn = 0;

                if( dir != NO_DIR )
                {
                    turn = std::abs( d - dir );
                    turn = std::min( turn, 8 - turn );

                    if( turn > 2 )
                        continue;
                }

                const uint32_t cell = (uint32_t) g.Index( nx, ny );
                const uint32_t n = (uint32_t) ( layerAt + cell );
                const bool     target = node[n].target == stamp;

                if( !target && !trackOk( n ) )
                    continue;

                if( bounded && !target && !inBound( nx, ny ) )
                    continue;

                // a diagonal step may not cut the corner between two closed cells
                if( d & 1 )
                {
                    const uint32_t a = (uint32_t) ( layerAt + g.Index( x + DX[d], y ) );
                    const uint32_t b = (uint32_t) ( layerAt + g.Index( x, y + DY[d] ) );

                    if( !trackOk( a ) && !trackOk( b ) )
                        continue;
                }

                const float c = target ? 1.0f : cellCost( n, cell );

                if( c < 0 )
                    continue;

                float step = ( d & 1 ) ? 14.0f : 10.0f;

                if( pref == 1 && ( d & 3 ) != 0 )
                    step *= ( d & 1 ) ? 1.3f : 1.6f;
                else if( pref == 2 && d != 2 && d != 6 )
                    step *= ( d & 1 ) ? 1.3f : 1.6f;

                relax( n, step * c + ( turn == 1 ? 3.0f : turn == 2 ? 8.0f : 0.0f ), d, nx, ny, l );
            }

            if( wn.vias && L > 1 && m_keepOut && ( m_w.keep[i] & ~wn.chips ) )
            {
                m_keepRefused = m_keepRefused || m_w.ViaOk( k, (uint32_t) i, wn.code );
            }
            else if( wn.vias && L > 1 && m_w.ViaOk( k, (uint32_t) i, wn.code ) )
            {
                const uint16_t occ = m_occVia[k][i];

                if( aHard && occ )
                    continue;

                const float base = m_viaCost * m_viaScale * ( aHard ? 1.0f : ( 1.0f + m_histVia[i] ) * ( 1.0f + aPf * occ ) )
                                   + ( m_w.fine[i] ? m_fineCost : 0.0f )
                                   + ( !m_w.away.empty() && m_w.away[i] < m_awayCells ? m_awayCost * ( 1.0f - m_w.away[i] / m_awayCells ) : 0.0f )
                                   + nearHole( wn, x, y );

                for( int to = 0; to < L; ++to )
                {
                    if( to == l )
                        continue;

                    const uint32_t n = (uint32_t) ( (size_t) to * cells + i );

                    const bool target = node[n].target == stamp;

                    if( !target && !trackOk( n ) )
                        continue;

                    const float c = target ? 1.0f : cellCost( n, (uint32_t) i );

                    if( c < 0 )
                        continue;

                    relax( n, base * c, NO_DIR, x, y, to );
                }
            }
        }

        m_expanded += taken;
        return -1;
    }

    const WORLD&       m_w;
    const VARIANT&     m_v;
    const GRID_PARAMS& m_params;
    std::atomic<bool>& m_stop;

    std::vector<std::vector<uint16_t>> m_occTrack;
    std::vector<std::vector<uint16_t>> m_occVia;
    std::vector<float>                 m_hist;
    std::vector<float>                 m_histVia;

    /// @brief A state's search data, together: one cache line holds four states' worth
    struct NODE
    {
        uint32_t seen = 0;     ///< stamp of the search that reached it
        uint32_t target = 0;   ///< stamp of the search it is an end of
        float    g = 0;
        int32_t  parent = -1;
    };

    /// @brief The ends left of a search by buckets of B x B cells (each end in every bucket its box meets)
    struct END_INDEX
    {
        static constexpr int B = 32;

        int              nx = 0, ny = 0;
        std::vector<int> start;   ///< per bucket: its first item; one more at the end
        std::vector<int> items;

        void Build( const std::vector<std::array<int, 4>>& aBoxes, const std::vector<int>& aEnds, int aCellsX, int aCellsY )
        {
            nx = ( aCellsX + B - 1 ) / B;
            ny = ( aCellsY + B - 1 ) / B;
            start.assign( (size_t) nx * ny + 1, 0 );

            auto each = [&]( int aEnd, auto&& aFn )
            {
                const auto& b = aBoxes[aEnd];

                for( int cy = std::max( 0, b[1] / B ); cy <= std::min( ny - 1, b[3] / B ); ++cy )
                {
                    for( int cx = std::max( 0, b[0] / B ); cx <= std::min( nx - 1, b[2] / B ); ++cx )
                        aFn( (size_t) cy * nx + cx );
                }
            };

            for( int e : aEnds )
                each( e, [&]( size_t c ) { start[c + 1]++; } );

            for( size_t c = 0; c + 1 < start.size(); ++c )
                start[c + 1] += start[c];

            items.assign( start.back(), 0 );
            std::vector<int> fill( start.begin(), start.end() - 1 );

            for( int e : aEnds )
                each( e, [&]( size_t c ) { items[fill[c]++] = e; } );
        }
    };

    END_INDEX             m_endIndex;
    std::vector<NODE>     m_node;
    std::vector<OPEN>     m_open;   ///< searchIn's heap
    std::vector<bool>     m_flooded;      ///< reachable(): states reached
    std::vector<uint32_t> m_floodQueue;
    std::vector<bool>     m_floodedBack;     ///< reachableBoth(): states reached from the ends
    std::vector<bool>     m_floodTree;       ///< reachableBoth(): the tree's states
    std::vector<uint32_t> m_floodBackQueue;
    std::vector<uint8_t>  m_dir;
    std::vector<int>      m_targetEnd;
    uint32_t              m_stamp = 0;
    bool                  m_overBudget = false;
    bool                  m_hitEdge = false;    ///< the last window's search tried to step out of it
    int                   m_boundReach = 0;     ///< the last search's quality bound: half its longest leg, cells (0: unbounded)
    float                 m_lastCost = 0;
    bool                  m_walledIn = false;   ///< the last search failed over the whole board on fixed copper alone
    bool                  m_keepRefused = false;   ///< the last search met a via spot only the chips' keep-out closed
    bool                  m_keepWalledIn = false;  ///< the last search failed over the whole board on fixed copper and the keep-out

    std::vector<std::vector<bool>> m_dead;   ///< per net, per end: walled in by fixed copper
    std::vector<std::vector<bool>> m_keepDead;   ///< per net, per end: walled in while the chips' via keep-out holds

    std::vector<std::vector<std::array<DISK, 2>>> m_trackDisk;   ///< [from sizes][onto sizes]: track, via
    std::vector<std::vector<std::array<DISK, 2>>> m_viaDisk;
    std::vector<std::array<int, 3>>               m_spans;

    float m_viaCost = 0;
    float m_viaScale = 1.0f;
    bool  m_keepOut = true;   ///< no vias around the chips but their own nets'
    bool  m_oneWindow = false;   ///< the first window only: no detour around it
    float m_fineCost = 0;
    float m_awayCells = 0;
    float m_awayCost = 0;
    float m_nearHoleCells = 0;
    float m_nearHoleCost = 0;

    /// @brief A via beside a through hole of its own net: the hole is on every layer already
    float nearHole( const WORLD::NET& aNet, int aX, int aY ) const
    {
        float worst = 0;

        for( const auto& [hx, hy] : aNet.holes )
        {
            const float d = std::hypot( (float) ( aX - hx ), (float) ( aY - hy ) );

            if( d < m_nearHoleCells )
                worst = std::max( worst, m_nearHoleCost * ( 1.0f - d / m_nearHoleCells ) );
        }

        return worst;
    }

    std::vector<uint16_t> m_band;        ///< states beside bundle copper: how many members' copper
    std::vector<uint16_t> m_bandGroup;   ///< and of which bundle (+1)
    std::vector<DISK>     m_bandDisk;    ///< per sizes: a member's track and the place beside it

    std::vector<NET_STATE> m_nets;
    std::atomic<int>       m_round{ 0 };
    std::atomic<int>       m_conflicting{ 0 };
    std::atomic<int>       m_stage{ STAGE_ROUNDS };
    std::atomic<uint64_t>  m_stepSeen = 0;    ///< the job_step this variant went on for
    std::atomic<bool>      m_held = false;    ///< waiting in gate() for the next job_step
    int                    m_stepLeft = 0;
    int                    m_stepRound = -1;
    int                    m_stepStage = -1;
    std::atomic<bool>      m_abandoned{ false };
    std::atomic<int64_t>   m_workCap{ INT64_MAX }, m_roundsCap{ INT64_MAX };
    int64_t                m_roundsWork = -1;   // states expanded when its rounds ended
    std::atomic<int>       m_taken{ 0 };
    std::atomic<int>       m_takenOf{ 0 };
    std::atomic<int64_t>   m_expandedShown{ 0 };
    int                    m_dropped = 0;
    std::vector<int>       m_byRound;   ///< nets still crowded after each round
    std::vector<int64_t>   m_expandedBy;   ///< search states per net, all rounds
    std::map<std::vector<int>, std::vector<uint16_t>> m_guides;   ///< per end set, via scale, net
    size_t                                            m_guideBytes = 0;
    const std::vector<uint16_t>*                      m_guide = nullptr;
    std::vector<int64_t>   m_byStage;      ///< search states: rounds, legalising, the short again, fewer vias
    std::vector<CROWDING>  m_crowded;   ///< nets still crowded when the rounds ended
    int64_t                m_expanded = 0;
    GRID_RESULT::SEARCH_STATS m_stats;

    const GRID_TIMELINE*   m_timeline = nullptr;
    GRID_LANE*             m_lane = nullptr;
    const GRID_LANE*       m_replay = nullptr;   ///< a branch's parent, taken up to m_replayEnd steps
    size_t                 m_replayEnd = 0;
    size_t                 m_replayAt = 0;
    size_t                 m_replayDead = 0;
    std::atomic<bool>      m_diverged{ false };
    CLOCK::time_point      m_replayStarted;
    double                 m_restoreMs = 0;
    bool                   m_restoring = false;   ///< a warm start marks the copper it took: no steps
    bool                   m_warm = false;
    std::string            m_roundsStop;   ///< why the rounds ended: converged, trend, stalled, max_rounds
    int                    m_firstRound = 1;
    float                  m_pf = 1.0f;           ///< the present factor of the round
    std::vector<int>       m_firstTodo;           ///< a warm start's first round: the nets it broke
    std::vector<std::pair<int, std::string>> m_affected;
    CLOCK::time_point      m_started;
    std::array<int, 4>     m_box{ -1, -1, -1, -1 };   ///< cells searched in since the net was taken
    std::vector<uint32_t>  m_histTaken;   ///< this round's history increments
    std::array<int, 4>     m_changed{ INT_MAX, INT_MAX, INT_MIN, INT_MIN };   ///< tiles changed since the last step
    std::vector<std::vector<uint32_t>> m_netConflicts;   ///< per net: the tiles of its crowded states
    std::vector<int>       m_conflictNets;   ///< the nets crowded at the last step
    std::vector<uint16_t>  m_fought;      ///< per state: the last round it was fought over
    std::vector<uint8_t>   m_streak;      ///< and in how many rounds running
};


GRID_NET_RESULT toGeometry( const WORLD& aWorld, const GRID_PARAMS& aParams, const NEGOTIATION::NET_STATE& aNet, size_t aIndex )
{
    GRID_NET_RESULT out = GridPathGeometry( aWorld.grid, aWorld.cells, aParams.layers, aNet.paths, aNet.reached );

    if( aIndex < aWorld.nets.size() )
        GridAddExits( out, aWorld.nets[aIndex].exits, aNet.paths );

    return out;
}

} // namespace


std::optional<BOX2I> KopenapiPadRingInside( const FOOTPRINT* aFp, int aTolerance )
{
    if( aFp->Pads().size() < 8 || !isPackage( aFp ) )
        return std::nullopt;

    std::vector<BOX2I> pads;
    BOX2I              centres;

    for( PAD* pad : aFp->Pads() )
    {
        pads.push_back( pad->GetBoundingBox() );
        centres = pads.size() == 1 ? BOX2I( pad->GetPosition(), VECTOR2I( 0, 0 ) ) : centres.Merge( pad->GetPosition() );
    }

    int left = INT_MIN, right = INT_MAX, top = INT_MIN, bottom = INT_MAX;
    int sides[4] = { 0, 0, 0, 0 };

    for( PAD* pad : aFp->Pads() )
    {
        const VECTOR2I c = pad->GetPosition();
        const BOX2I    b = pad->GetBoundingBox();

        if( std::abs( c.x - centres.GetLeft() ) <= aTolerance )
            left = std::max( left, b.GetRight() ), sides[0]++;

        if( std::abs( c.x - centres.GetRight() ) <= aTolerance )
            right = std::min( right, b.GetLeft() ), sides[1]++;

        if( std::abs( c.y - centres.GetTop() ) <= aTolerance )
            top = std::max( top, b.GetBottom() ), sides[2]++;

        if( std::abs( c.y - centres.GetBottom() ) <= aTolerance )
            bottom = std::min( bottom, b.GetTop() ), sides[3]++;
    }

    if( sides[0] < 3 || sides[1] < 3 || sides[2] < 3 || sides[3] < 3 || left >= right || top >= bottom || isArray( pads ) )
        return std::nullopt;

    return BOX2I( VECTOR2I( left, top ), VECTOR2I( right - left, bottom - top ) );
}


/// @brief The board as the search sees it, hashed: a branch must route over the same. Nets by name:
/// a board read again numbers them anew
uint64_t worldPrint( const WORLD& aWorld, const BOARD* aBoard )
{
    uint64_t h = 1469598103934665603ull;

    std::unordered_map<int32_t, uint64_t> byCode;

    auto net = [&]( int32_t aCode ) -> uint64_t
    {
        if( aCode <= 0 )
            return (uint64_t) (int64_t) aCode;

        auto [it, added] = byCode.try_emplace( aCode, 0 );

        if( added )
        {
            const NETINFO_ITEM* info = aBoard->FindNet( aCode );
            it->second = std::hash<std::string>()( info ? info->GetNetname().ToStdString() : std::string() ) | 1ull << 63;
        }

        return it->second;
    };

    auto mix = [&]( uint64_t v )
    {
        h ^= v;
        h *= 1099511628211ull;
    };

    auto mixAll = [&]( const auto& aValues )
    {
        mix( aValues.size() );

        for( const auto& v : aValues )
            mix( (uint64_t) v );
    };

    mix( (uint64_t) aWorld.grid.origin.x );
    mix( (uint64_t) aWorld.grid.origin.y );
    mix( (uint64_t) aWorld.grid.cell );
    mix( (uint64_t) aWorld.grid.nx );
    mix( (uint64_t) aWorld.grid.ny );
    mix( (uint64_t) aWorld.L );
    mix( (uint64_t) aWorld.h2h );
    mix( (uint64_t) aWorld.holeClearance );

    for( const SIZES& sz : aWorld.sizes )
    {
        mix( (uint64_t) sz.halfWidth );
        mix( (uint64_t) sz.clearance );
        mix( (uint64_t) sz.viaRadius );
        mix( (uint64_t) sz.viaDrill );
    }

    auto mixNets = [&]( const std::vector<int32_t>& aOwners )
    {
        mix( aOwners.size() );

        for( int32_t v : aOwners )
            mix( net( v ) );
    };

    for( const auto& t : aWorld.track )
        mixNets( t );

    for( const auto& v : aWorld.via )
        mixNets( v );

    mixAll( aWorld.fine );
    mixAll( aWorld.keep );
    mixAll( aWorld.away );
    mixNets( aWorld.endOf );

    for( const WORLD::NET& n : aWorld.nets )
    {
        mix( net( n.code ) );
        mix( (uint64_t) n.sizes );
        mix( (uint64_t) n.group );
        mix( (uint64_t) n.rank );
        mixAll( n.walled );

        for( const auto& e : n.ends )
            mixAll( e );
    }

    return h;
}


/// @brief Per tile of aTile cells (aTnx across): what the search sees there hashed, nets by name, so
/// two worlds on the same grid tell where they differ
std::vector<uint64_t> tilePrints( const WORLD& aWorld, const BOARD* aBoard, int aTile, int aTnx, int aTny )
{
    std::vector<uint64_t> h( (size_t) aTnx * aTny, 1469598103934665603ull );
    std::unordered_map<int32_t, uint64_t> byCode;

    auto net = [&]( int32_t aCode ) -> uint64_t
    {
        if( aCode <= 0 )
            return (uint64_t) (int64_t) aCode;

        auto [it, added] = byCode.try_emplace( aCode, 0 );

        if( added )
        {
            const NETINFO_ITEM* info = aBoard->FindNet( aCode );
            it->second = std::hash<std::string>()( info ? info->GetNetname().ToStdString() : std::string() ) | 1ull << 63;
        }

        return it->second;
    };

    const PLAN_GRID& g = aWorld.grid;

    for( int y = 0; y < g.ny; ++y )
    {
        for( int x = 0; x < g.nx; ++x )
        {
            const size_t c = (size_t) y * g.nx + x;
            uint64_t&    t = h[(size_t) ( y / aTile ) * aTnx + x / aTile];

            auto mix = [&]( uint64_t v )
            {
                t ^= v;
                t *= 1099511628211ull;
            };

            for( size_t k = 0; k < aWorld.sizes.size(); ++k )
            {
                for( int l = 0; l < aWorld.L; ++l )
                    mix( net( aWorld.track[k][(size_t) l * aWorld.cells + c] ) );

                mix( net( aWorld.via[k][c] ) );
            }

            for( int l = 0; l < aWorld.L; ++l )
                mix( net( aWorld.endOf[(size_t) l * aWorld.cells + c] ) );

            mix( aWorld.keep.empty() ? 0 : aWorld.keep[c] );
            mix( aWorld.fine.empty() ? 0 : aWorld.fine[c] );
            mix( aWorld.away.empty() ? 0 : aWorld.away[c] );
        }
    }

    return h;
}


/// @brief What a warm branch needs to be the same: the grid, layers and sizes (aNets false), or the
/// nets routed by name in order (aNets true)
uint64_t rulesPrint( const WORLD& aWorld, const BOARD* aBoard, bool aNets )
{
    uint64_t h = 1469598103934665603ull;

    auto mix = [&]( uint64_t v )
    {
        h ^= v;
        h *= 1099511628211ull;
    };

    if( aNets )
    {
        for( const WORLD::NET& n : aWorld.nets )
        {
            const NETINFO_ITEM* info = aBoard->FindNet( n.code );
            mix( std::hash<std::string>()( info ? info->GetNetname().ToStdString() : std::string() ) );
        }

        return h;
    }

    mix( (uint64_t) aWorld.grid.origin.x );
    mix( (uint64_t) aWorld.grid.origin.y );
    mix( (uint64_t) aWorld.grid.cell );
    mix( (uint64_t) aWorld.grid.nx );
    mix( (uint64_t) aWorld.grid.ny );
    mix( (uint64_t) aWorld.L );
    mix( (uint64_t) aWorld.h2h );
    mix( (uint64_t) aWorld.holeClearance );

    for( const SIZES& sz : aWorld.sizes )
    {
        mix( (uint64_t) sz.halfWidth );
        mix( (uint64_t) sz.clearance );
        mix( (uint64_t) sz.viaRadius );
        mix( (uint64_t) sz.viaDrill );
    }

    return h;
}


namespace
{
GRID_CAPACITY capacityOn( const WORLD& world, const GRID_PARAMS& aParams, int aT, int aRounds, int aViaCost,
                          CLOCK::time_point started );

/// @brief Each net's corridor: the tiles of its coarse routes (GridCapacity on the map) and the tiles next to
/// them on the same layer; a via tile on both layers
void buildCorridors( WORLD& aWorld, const GRID_PARAMS& aParams, GRID_RESULT& aResult )
{
    const auto          from = CLOCK::now();
    const int           viaCost = aParams.viaCost > 0 ? aParams.viaCost : pcbIUScale.mmToIU( 2.0 );
    const GRID_CAPACITY cap = capacityOn( aWorld, aParams, aWorld.tile, aParams.corridorRounds, viaCost, from );
    const size_t        tiles = (size_t) aWorld.tnx * aWorld.tny;

    for( WORLD::NET& net : aWorld.nets )
        net.corridor.assign( (size_t) aWorld.L * tiles, 0 );

    for( const GRID_CAPACITY::LINK& link : cap.links )
    {
        std::vector<uint8_t>& c = aWorld.nets[link.net].corridor;

        for( uint32_t n : link.nodes )
        {
            const size_t l = n / tiles, t = n % tiles;
            const int    x = (int) ( t % aWorld.tnx ), y = (int) ( t / aWorld.tnx );

            for( int dy = -1; dy <= 1; ++dy )
            {
                for( int dx = -1; dx <= 1; ++dx )
                {
                    if( x + dx >= 0 && x + dx < aWorld.tnx && y + dy >= 0 && y + dy < aWorld.tny )
                        c[l * tiles + (size_t) ( y + dy ) * aWorld.tnx + x + dx] = 1;
                }
            }
        }
    }

    // a net with an end the coarse routes missed (walled off there) routes free
    for( WORLD::NET& net : aWorld.nets )
    {
        for( const std::vector<uint32_t>& e : net.ends )
        {
            for( uint32_t st : e )
            {
                const size_t cell = st % aWorld.cells;
                const size_t t = ( cell / aWorld.grid.nx / aWorld.tile ) * aWorld.tnx + ( cell % aWorld.grid.nx ) / aWorld.tile;

                if( !net.corridor[( st / aWorld.cells ) * tiles + t] )
                {
                    net.corridor.clear();
                    break;
                }
            }

            if( net.corridor.empty() )
                break;
        }
    }

    aResult.corridorOver = cap.bestRound >= 0 ? cap.overByRound[cap.bestRound] : 0;
    aResult.corridorMs = msSince( from );
}
} // namespace


GRID_RESULT RouteOnGrid( BOARD* aBoard, const std::vector<GRID_NET>& aNets, const GRID_PARAMS& aParams )
{
    GRID_RESULT result;
    const auto  started = CLOCK::now();

    if( aNets.empty() || aParams.layers.empty() )
    {
        if( aParams.branchOf )
            result.error = "the board is not the one run " + std::to_string( aParams.branchOf->run )
                           + " started from (none of its nets is left to route)";

        return result;
    }

    // a warm branch routes the nets in the run's order (paths and lanes go by net index): the request
    // may list them otherwise once parts moved
    std::vector<GRID_NET> runOrder;
    std::vector<size_t>   asAsked;   ///< world net -> request net

    if( aParams.warm && aParams.branchOf && aParams.branchOf->netKeys.size() == aNets.size() )
    {
        std::unordered_map<std::string, size_t> byName;

        for( size_t k = 0; k < aNets.size(); ++k )
        {
            const NETINFO_ITEM* info = aBoard->FindNet( aNets[k].netCode );
            byName.emplace( info ? info->GetNetname().ToStdString() : std::string(), k );
        }

        for( const std::string& name : aParams.branchOf->netKeys )
        {
            auto it = byName.find( name );

            if( it == byName.end() )
                break;

            runOrder.push_back( aNets[it->second] );
            asAsked.push_back( it->second );
            byName.erase( it );
        }

        if( runOrder.size() != aNets.size() )
        {
            runOrder.clear();
            asAsked.clear();
        }
    }

    const std::vector<GRID_NET>& nets = runOrder.empty() ? aNets : runOrder;

    WORLD world;
    buildWorld( aBoard, nets, aParams, world );
    findPockets( world );
    const auto halfFrom = CLOCK::now();
    std::tie( result.halfCellTried, result.halfCellWon ) = halfCellExits( world, nets, aParams );
    result.halfCellMs = msSince( halfFrom );
    std::vector<std::vector<MARK>>().swap( world.marks );
    buildTiles( world );

    if( aParams.corridorCost > 1.0f )
        buildCorridors( world, aParams, result );

    result.buildMs = msSince( started );
    result.cell = world.grid.cell;

    std::shared_ptr<GRID_TIMELINE> branchOf = aParams.branchOf;
    const auto                     printFrom = CLOCK::now();
    const uint64_t                 print = aParams.record || branchOf ? worldPrint( world, aBoard ) : 0;
    const uint64_t                 rules = rulesPrint( world, aBoard, false );
    const uint64_t                 netsPrint = rulesPrint( world, aBoard, true );
    const int                      tile = std::max( 1, (int) std::lround( pcbIUScale.mmToIU( 1.0 ) / (double) world.grid.cell ) );
    const int                      tnx = ( world.grid.nx + tile - 1 ) / tile, tny = ( world.grid.ny + tile - 1 ) / tile;
    const std::vector<uint64_t>    tiles = aParams.record || branchOf ? tilePrints( world, aBoard, tile, tnx, tny )
                                                                     : std::vector<uint64_t>();
    result.printMs = msSince( printFrom );

    if( branchOf )
    {
        if( aParams.branchLane < 0 || aParams.branchLane >= (int) branchOf->LaneCount()
            || aParams.branchStep >= branchOf->Lane( aParams.branchLane ).steps.size() )
        {
            result.error = "no such lane or step";
            return result;
        }

        const GRID_LANE& from = branchOf->Lane( aParams.branchLane );

        if( aParams.warm )
        {
            const PLAN_GRID& g = branchOf->grid;

            if( g.origin != world.grid.origin || g.cell != world.grid.cell || g.nx != world.grid.nx || g.ny != world.grid.ny
                || branchOf->layers != aParams.layers )
                result.cold = "the board's outline, layers or grid cell changed";
            else if( netsPrint != branchOf->nets )
                result.cold = "the nets to route changed";
            else if( rules != branchOf->rules )
                result.cold = "track or via sizes or clearances changed";

            // cold: a new run over the board as it is
            if( !result.cold.empty() )
                branchOf = nullptr;
        }
        else if( print != ( from.world ? from.world : branchOf->world ) || from.world )
        {
            result.error = from.world ? "lane " + from.name + " went on over an edited board: branch it with warm: true"
                                      : "the board is not the one run " + std::to_string( branchOf->run )
                                                + " started from (its copper, parts, rules or nets changed)";
            return result;
        }
    }

    const auto routing = CLOCK::now();

    // variants: net orders and layer directions
    const int N = (int) world.nets.size();

    auto order = [&]( auto aLess )
    {
        std::vector<int> o( N );
        std::iota( o.begin(), o.end(), 0 );
        std::stable_sort( o.begin(), o.end(), aLess );
        return o;
    };

    const auto shortFirst = order( [&]( int a, int b ) { return world.nets[a].span < world.nets[b].span; } );
    const auto longFirst = order( [&]( int a, int b ) { return world.nets[a].span > world.nets[b].span; } );
    const auto fineFirst = order( [&]( int a, int b )
                                  {
                                      if( world.nets[a].finePitch != world.nets[b].finePitch )
                                          return world.nets[a].finePitch;

                                      return world.nets[a].span < world.nets[b].span;
                                  } );

    // bundles first, the largest first, each member by member; the rest in the variant's order
    std::map<int, int> groupSize;

    for( const WORLD::NET& n : world.nets )
    {
        if( n.group >= 0 )
            groupSize[n.group]++;
    }

    auto bundlesFirst = [&]( std::vector<int> aOrder )
    {
        std::stable_sort( aOrder.begin(), aOrder.end(),
                          [&]( int a, int b )
                          {
                              const WORLD::NET& x = world.nets[a];
                              const WORLD::NET& y = world.nets[b];

                              if( ( x.group >= 0 ) != ( y.group >= 0 ) )
                                  return x.group >= 0;

                              if( x.group < 0 )
                                  return false;

                              if( x.group != y.group )
                              {
                                  const int sx = groupSize[x.group], sy = groupSize[y.group];
                                  return sx != sy ? sx > sy : x.group < y.group;
                              }

                              return x.rank < y.rank;
                          } );
        return aOrder;
    };

    std::vector<int> hv( world.L, 0 ), vh( world.L, 0 );

    for( int l = 0; l < world.L; ++l )
    {
        hv[l] = l % 2 ? 2 : 1;
        vh[l] = l % 2 ? 1 : 2;
    }

    std::vector<GRID_STRATEGY> strategies = aParams.strategies;

    // one lane's search state per state: occupancy per sizes, history, node, direction, end, fights,
    // bundle band, the reach flood's queue; per cell: via occupancy per sizes, via history, fights
    const int64_t states = (int64_t) world.L * world.cells;
    const int64_t K = (int64_t) world.sizes.size();
    result.laneBytes = states * ( 2 * K + 4 + 16 + 1 + 4 + 3 + 4 + 4 ) + (int64_t) world.cells * ( 2 * K + 4 + 3 );

    int64_t budget = aParams.memoryBudget;

    if( budget <= 0 )
    {
        const int64_t available = KOPENAPI_MEMORY::SystemAvailable();
        budget = available > 0 ? available / 2 : std::max<int64_t>( KOPENAPI_MEMORY::SystemTotal() / 4, 1LL << 30 );
    }

    result.lanesMemoryAllows = (int) std::clamp<int64_t>( budget / std::max<int64_t>( result.laneBytes, 1 ), 1, 64 );

    if( strategies.empty() )
    {
        strategies = GridBuiltinStrategies( aParams );
        int count = aParams.variants;

        if( count <= 0 )
            count = std::min( (int) std::thread::hardware_concurrency() / 2, result.lanesMemoryAllows );

        strategies.resize( (size_t) std::clamp( count, 1, (int) strategies.size() ) );
    }

    std::vector<VARIANT> variants;

    if( branchOf )
    {
        const GRID_LANE& from = branchOf->Lane( aParams.branchLane );
        strategies = { from.strategy };
        variants.push_back( { from.name, from.order, from.direction, from.strategy } );
    }

    for( const GRID_STRATEGY& st : branchOf ? std::vector<GRID_STRATEGY>() : strategies )
    {
        VARIANT v;
        v.order = st.order == "long_first" ? longFirst : st.order == "fine_first" ? fineFirst : shortFirst;
        v.direction = st.directions == "hv" ? hv : st.directions == "vh" ? vh : std::vector<int>();
        v.strategy = st;
        v.name = st.Name();

        if( !groupSize.empty() )
            v.order = bundlesFirst( v.order );

        variants.push_back( std::move( v ) );
    }

    // the same order and directions route the same: run once
    for( size_t k = variants.size(); k-- > 1; )
    {
        for( size_t j = 0; j < k; ++j )
        {
            const GRID_STRATEGY& a = variants[j].strategy;
            const GRID_STRATEGY& b = variants[k].strategy;

            if( variants[j].order == variants[k].order && variants[j].direction == variants[k].direction
                && a.pfStart == b.pfStart && a.pfGrowth == b.pfGrowth && a.astar == b.astar && a.schedule == b.schedule
                && a.histDecay == b.histDecay && a.recent == b.recent )
            {
                variants.erase( variants.begin() + (long) k );
                break;
            }
        }
    }

    std::atomic<bool>                        stop{ false };
    std::vector<std::unique_ptr<NEGOTIATION>> runs;

    for( const VARIANT& v : variants )
        runs.push_back( std::make_unique<NEGOTIATION>( world, v, aParams, stop ) );

    if( branchOf )
    {
        const GRID_LANE& from = branchOf->Lane( aParams.branchLane );
        const size_t     k = branchOf->AddLane();
        GRID_LANE&       lane = branchOf->Lane( k );

        lane.ForkFrom( from, aParams.branchStep );

        for( size_t n = 0; n < world.nets.size() && n < branchOf->netCodes.size(); ++n )
            branchOf->netCodes[n] = world.nets[n].code;

        lane.name = from.name + ( aParams.warm ? "/w" : "/b" ) + std::to_string( k );
        lane.parent = aParams.branchLane;
        lane.parentStep = aParams.branchStep;
        lane.running = true;
        variants[0].name = lane.name;

        const auto since = std::chrono::duration_cast<CLOCK::duration>(
                std::chrono::duration<double, std::milli>( from.steps[aParams.branchStep].ms ) );
        runs[0]->Record( *branchOf, lane, routing - since, false );

        if( aParams.warm )
        {
            lane.world = print;

            for( const WORLD::NET& n : world.nets )
                lane.exits.push_back( n.exits );

            // the tiles the edit changed, and one around each
            const std::vector<uint64_t>& now = tiles;
            std::vector<bool>           edited( now.size(), false );

            for( int ty = 0; ty < branchOf->tny; ++ty )
            {
                for( int tx = 0; tx < branchOf->tnx; ++tx )
                {
                    const size_t t = (size_t) ty * branchOf->tnx + tx;

                    if( t >= branchOf->tilePrints.size() || now[t] == branchOf->tilePrints[t] )
                        continue;

                    result.warmEditedTiles++;

                    for( int dy = -1; dy <= 1; ++dy )
                    {
                        for( int dx = -1; dx <= 1; ++dx )
                        {
                            const int x = tx + dx, y = ty + dy;

                            if( x >= 0 && y >= 0 && x < branchOf->tnx && y < branchOf->tny )
                                edited[(size_t) y * branchOf->tnx + x] = true;
                        }
                    }
                }
            }

            runs[0]->WarmStart( from, aParams.branchStep, aParams.warmHistory, edited );
            result.warmRound = runs[0]->FirstRound();

            for( const auto& [n, why] : runs[0]->Affected() )
                result.warmAffected.emplace_back( world.nets[n].code, why );
        }
        else
        {
            runs[0]->Replay( from, aParams.branchStep );
        }

        result.timeline = branchOf;
        result.branchLane = (int) k;
        branchOf->live = true;

        if( aParams.timelineStarted )
            aParams.timelineStarted( branchOf );
    }
    else if( aParams.record || aParams.branchOf )
    {
        auto tl = std::make_shared<GRID_TIMELINE>();
        tl->grid = world.grid;
        tl->cells = world.cells;
        tl->layers = aParams.layers;
        tl->tile = tile;
        tl->tnx = tnx;
        tl->tny = tny;
        tl->lanes.resize( runs.size() );

        for( const WORLD::NET& n : world.nets )
        {
            tl->netCodes.push_back( n.code );
            tl->exits.push_back( n.exits );
        }

        tl->world = print;
        tl->rules = rules;
        tl->nets = netsPrint;
        tl->tilePrints = tiles;

        for( const WORLD::NET& n : world.nets )
        {
            const NETINFO_ITEM* info = aBoard->FindNet( n.code );
            tl->netKeys.push_back( info ? info->GetNetname().ToStdString() : std::string() );
        }

        for( size_t k = 0; k < runs.size(); ++k )
        {
            GRID_LANE& lane = tl->lanes[k];
            lane.name = variants[k].name;
            lane.strategy = variants[k].strategy;
            lane.order = variants[k].order;
            lane.direction = variants[k].direction;
            lane.running = true;
            runs[k]->Record( *tl, lane, routing );
        }

        result.timeline = tl;
        tl->live = true;

        if( aParams.timelineStarted )
            aParams.timelineStarted( tl );
    }

    std::vector<std::future<void>> done;

    struct LIVE
    {
        const GRID_PARAMS& params;
        ~LIVE()
        {
            if( params.live )
                params.live( nullptr );
        }
    } live{ aParams };

    if( aParams.live )
    {
        aParams.live( [&runs]()
                      {
                          std::vector<GRID_VARIANT_PROGRESS> states;

                          for( auto& run : runs )
                              states.push_back( run->Progress() );

                          return states;
                      } );
    }

    for( auto& run : runs )
        done.push_back( std::async( std::launch::async, [r = run.get()]() { r->Run(); } ) );

    // once one variant has joined everything, the variants still negotiating stop: those past
    // their rounds finish (they may still need fewer vias or less length).  Once the first has
    // finished at all, the others get a share of its time again (raceWait, raceWaitMinS at least)
    std::vector<bool>   finished( runs.size(), false );
    std::vector<double> finishedMs( runs.size(), 0 );
    bool                complete = false;
    double              firstMs = -1;

    // the race between variants counts routing time only: not while a paused job waits
    double     heldMs = 0;
    auto       tick = CLOCK::now();
    const auto activeMs = [&]() { return msSince( routing ) - heldMs; };

    for( size_t left = runs.size(); left > 0; )
    {
        std::this_thread::sleep_for( std::chrono::milliseconds( 50 ) );

        {
            uint64_t    serial = 0;
            std::string by;
            int         n = 0;
            const double slice = msSince( tick );

            tick = CLOCK::now();

            if( aParams.held && aParams.held( serial, by, n ) )
                heldMs += slice;
        }

        for( size_t k = 0; k < runs.size(); ++k )
        {
            if( finished[k] || done[k].wait_for( std::chrono::seconds( 0 ) ) != std::future_status::ready )
                continue;

            done[k].get();
            finished[k] = true;
            finishedMs[k] = activeMs();
            --left;

            if( aParams.raceByWork )
            {
                // the others' share counted from its work; one that joined everything caps the
                // others' rounds at its work: both by work alone, so the winner is the same under any load
                if( !runs[k]->Halted() && !runs[k]->Abandoned() )
                {
                    const int64_t w = runs[k]->Expanded();
                    const int64_t cap = std::max( (int64_t) ( w * ( 1.0 + aParams.raceWait ) ),
                                                  w + (int64_t) ( aParams.raceWaitMinS * aParams.raceWorkPerS ) );
                    const int64_t roundsCap = runs[k]->Complete() ? w : INT64_MAX;

                    for( auto& run : runs )
                        run->CapWork( cap, roundsCap );
                }

                continue;
            }

            if( firstMs < 0 && !runs[k]->Halted() )
                firstMs = finishedMs[k];

            if( !complete && !runs[k]->Halted() && runs[k]->Complete() )
            {
                complete = true;

                for( size_t j = 0; j < runs.size(); ++j )
                {
                    if( !finished[j] )
                        runs[j]->Abandon();
                }
            }
        }

        if( !aParams.raceByWork && firstMs >= 0 && left > 0 && activeMs() > firstMs + std::max( 1000.0 * aParams.raceWaitMinS, firstMs * aParams.raceWait ) )
        {
            for( size_t j = 0; j < runs.size(); ++j )
            {
                if( !finished[j] )
                    runs[j]->Abandon( true );
            }
        }

        if( aParams.progress && left > 0 )
        {
            std::vector<GRID_VARIANT_PROGRESS> states;

            for( auto& run : runs )
                states.push_back( run->Progress() );

            if( !aParams.progress( states ) )
                stop = true;
        }
    }

    // the best: most ends joined by legal nets (a variant stopped in its rounds still has crowded
    // ones), then fewest vias, then shortest; ties to the earlier variant
    int    best = -1;
    long   bestReached = -1, bestVias = 0;
    double bestLength = 0;

    for( size_t k = 0; k < runs.size(); ++k )
    {
        long   reached = 0, vias = 0;
        double length = 0;

        for( size_t n = 0; n < runs[k]->Nets().size(); ++n )
        {
            const auto& net = runs[k]->Nets()[n];

            if( runs[k]->Halted() && runs[k]->Conflicts( (int) n ) > 0 )
                continue;

            reached += std::count( net.reached.begin(), net.reached.end(), true );
            vias += (long) net.vias.size();

            for( const auto& path : net.paths )
                length += (double) path.size();
        }

        result.variantsTried.push_back( variants[k].name );
        result.expanded += runs[k]->Expanded();
        result.variantStats.push_back( { variants[k].name, finishedMs[k], runs[k]->ExpandedByStage(), reached, vias,
                                         runs[k]->Abandoned() } );

        if( runs[k]->Abandoned() )
        {
            result.variantsAbandoned.push_back( variants[k].name );
            continue;
        }

        if( reached > bestReached || ( reached == bestReached && ( vias < bestVias || ( vias == bestVias && length < bestLength ) ) ) )
        {
            best = (int) k;
            bestReached = reached;
            bestVias = vias;
            bestLength = length;
        }
    }

    if( branchOf )
    {
        GRID_LANE& lane = branchOf->Lane( result.branchLane );
        lane.running = false;
        lane.stopped = runs[0]->Halted();
        result.restoreMs = runs[0]->RestoreMs();

        if( runs[0]->Diverged() )
        {
            result.error = "the replay of " + branchOf->Lane( aParams.branchLane ).name + " went another way at step "
                           + std::to_string( runs[0]->ReplayedSteps() ) + ": the router differs from the one that recorded it";
            lane.abandoned = true;
            return result;
        }
    }
    else if( result.timeline )
    {
        result.timeline->winner = best;

        for( size_t k = 0; k < runs.size(); ++k )
        {
            result.timeline->lanes[k].abandoned = runs[k]->Abandoned();
            result.timeline->lanes[k].running = false;
            result.timeline->lanes[k].stopped = runs[k]->Halted();
        }
    }

    if( best < 0 )
    {
        result.error = "stopped";
        return result;
    }

    const NEGOTIATION& win = *runs[best];
    result.variant = variants[best].name;

    result.rounds = win.Round();
    result.conflictsLeft = win.Dropped();
    result.crowdedByRound = win.ByRound();
    result.roundsStop = win.RoundsStop();
    result.crowdedAtEnd = win.Crowded();

    result.expandedByStage = win.ExpandedByStage();
    result.searchStats = win.SearchStats();

    for( size_t n = 0; n < world.nets.size(); ++n )
        result.costliest.emplace_back( world.nets[n].code, win.ExpandedBy()[n] );

    std::stable_sort( result.costliest.begin(), result.costliest.end(),
                      []( const auto& a, const auto& b ) { return a.second > b.second; } );
    result.costliest.resize( std::min<size_t>( result.costliest.size(), 10 ) );

    for( size_t n = 0; n < win.Nets().size(); ++n )
    {
        // stopped in its rounds: a crowded net is left out, the rest is legal
        if( win.Halted() && win.Conflicts( (int) n ) > 0 )
        {
            GRID_NET_RESULT out;
            out.reached.assign( win.Nets()[n].reached.size(), false );
            result.nets.push_back( std::move( out ) );
            result.crowdedLeftOut++;
        }
        else
        {
            result.nets.push_back( toGeometry( world, aParams, win.Nets()[n], n ) );
        }

        if( n < world.nets.size() )
            result.nets.back().walls = world.nets[n].walls;
    }

    if( aParams.space )
    {
        auto space = std::make_shared<GRID_SPACE>();
        space->origin = world.grid.origin;
        space->cell = world.grid.cell;
        space->nx = world.grid.nx;
        space->ny = world.grid.ny;
        space->layers = aParams.layers;
        space->taken = std::vector<std::vector<int32_t>>( world.track.begin(), world.track.end() );
        space->sizesOf.assign( world.nets.size(), 0 );
        space->codeOf.assign( world.nets.size(), 0 );

        for( size_t n = 0; n < world.nets.size(); ++n )
        {
            const size_t asked = asAsked.empty() ? n : asAsked[n];
            space->sizesOf[asked] = world.nets[n].sizes;
            space->codeOf[asked] = world.nets[n].code;
        }

        for( size_t n = 0; n < win.Nets().size() && n < world.nets.size(); ++n )
        {
            if( win.Halted() && win.Conflicts( (int) n ) > 0 )
                continue;

            const int32_t code = world.nets[n].code;

            for( size_t k = 0; k < win.Nets()[n].markedTrack.size() && k < space->taken.size(); ++k )
            {
                for( uint32_t st : win.Nets()[n].markedTrack[k] )
                {
                    int32_t& t = space->taken[k][st];
                    t = t == 0 || t == code ? code : -1;
                }
            }
        }

        result.space = std::move( space );
    }

    if( !asAsked.empty() )
    {
        std::vector<GRID_NET_RESULT> asked( result.nets.size() );

        for( size_t k = 0; k < asAsked.size(); ++k )
            asked[asAsked[k]] = std::move( result.nets[k] );

        result.nets = std::move( asked );
    }

    result.routeMs = msSince( routing );
    return result;
}


std::vector<GRID_STRATEGY> GridBuiltinStrategies( const GRID_PARAMS& aParams )
{
    std::vector<GRID_STRATEGY> out;

    for( const auto& [o, d, start] : std::vector<std::tuple<const char*, const char*, float>>{ { "short_first", "hv", 1.0f },
                                                                                              { "fine_first", "hv", 1.0f },
                                                                                              { "short_first", "", 1.0f },
                                                                                              { "short_first", "hv", 2.0f },
                                                                                              { "fine_first", "hv", 2.0f },
                                                                                              { "short_first", "hv", 0.75f } } )
    {
        GRID_STRATEGY st;
        st.order = o;
        st.directions = d;
        st.pfStart = std::clamp( aParams.pfStart * start, 0.01f, 100.0f );
        st.pfGrowth = aParams.pfGrowth;
        st.astar = aParams.astar;
        st.schedule = aParams.schedule;
        st.histDecay = aParams.histDecay;
        st.recent = aParams.recent;
        out.push_back( st );
    }

    return out;
}


std::string GRID_STRATEGY::Name() const
{
    auto num = []( float v )
    {
        char buf[16];
        snprintf( buf, sizeof( buf ), "%g", v );
        return std::string( buf );
    };

    std::string n = order + ( directions.empty() ? "" : "_" + directions );

    if( schedule == 0 )
        n += "@" + num( pfStart ) + "x" + num( pfGrowth );
    else
        n += schedule == 1 ? "@adaptive" : "@adaptive_hist";

    if( astar != 1.2f )
        n += "/a" + num( astar );

    if( histDecay != 1.0f )
        n += "/d" + num( histDecay );

    if( recent > 0 )
        n += "/r" + std::to_string( recent );

    return n;
}


namespace
{

/// @brief A net's grid copper as a graph: nodes at the runs' corners and ends and at each via on
/// every layer (UNDEFINED_LAYER: one of the net's ends, joined to the copper it touches)
struct NET_GRAPH
{
    std::vector<std::pair<PCB_LAYER_ID, VECTOR2I>>   nodes;
    std::vector<std::vector<std::pair<int, double>>> next;
    size_t                                           copperNodes = 0;
    std::vector<const BOARD_CONNECTED_ITEM*>         endOf;   ///< node copperNodes + i: endOf[i]

    int EndNode( const BOARD_CONNECTED_ITEM* aItem ) const
    {
        auto it = std::find( endOf.begin(), endOf.end(), aItem );
        return it == endOf.end() ? -1 : (int) ( copperNodes + ( it - endOf.begin() ) );
    }
};


NET_GRAPH netGraph( const GRID_NET& aNet, const GRID_NET_RESULT& aCopper, std::vector<const BOARD_CONNECTED_ITEM*> aMore,
                    int aTolerance )
{
    NET_GRAPH g;

    struct SEGMENT
    {
        PCB_LAYER_ID layer;
        VECTOR2I     a, b;
    };

    std::vector<SEGMENT>   segments;
    std::set<PCB_LAYER_ID> layers;

    for( const GRID_TRACK& t : aCopper.tracks )
    {
        layers.insert( t.layer );

        for( size_t p = 1; p < t.points.size(); ++p )
        {
            if( t.points[p - 1] != t.points[p] )
                segments.push_back( { t.layer, t.points[p - 1], t.points[p] } );
        }
    }

    std::map<std::tuple<int, int, int>, int> index;

    auto node = [&]( PCB_LAYER_ID aLayer, const VECTOR2I& aAt )
    {
        auto [it, fresh] = index.try_emplace( std::make_tuple( (int) aLayer, aAt.x, aAt.y ), (int) g.nodes.size() );

        if( fresh )
            g.nodes.emplace_back( aLayer, aAt );

        return it->second;
    };

    for( const SEGMENT& s : segments )
    {
        node( s.layer, s.a );
        node( s.layer, s.b );
    }

    // a via's node on each layer it has a run on
    auto viaLayers = [&]( const VECTOR2I& aAt )
    {
        std::vector<PCB_LAYER_ID> on;

        for( PCB_LAYER_ID layer : layers )
        {
            for( const SEGMENT& s : segments )
            {
                if( s.layer == layer && SEG( s.a, s.b ).Distance( aAt ) <= 1 )
                {
                    on.push_back( layer );
                    break;
                }
            }
        }

        return on;
    };

    for( const VECTOR2I& v : aCopper.vias )
    {
        for( PCB_LAYER_ID layer : viaLayers( v ) )
            node( layer, v );
    }

    g.next.resize( g.nodes.size() );

    auto join = [&]( int a, int b, double aCost )
    {
        g.next[a].emplace_back( b, aCost );
        g.next[b].emplace_back( a, aCost );
    };

    // each segment split at the nodes of its layer that lie on it
    for( const SEGMENT& s : segments )
    {
        const SEG                           seg( s.a, s.b );
        std::vector<std::pair<double, int>> along;

        for( size_t k = 0; k < g.nodes.size(); ++k )
        {
            if( g.nodes[k].first == s.layer && seg.Distance( g.nodes[k].second ) <= 1 )
                along.emplace_back( ( g.nodes[k].second - s.a ).EuclideanNorm(), (int) k );
        }

        std::sort( along.begin(), along.end() );

        for( size_t k = 1; k < along.size(); ++k )
            join( along[k - 1].second, along[k].second, along[k].first - along[k - 1].first );
    }

    for( const VECTOR2I& v : aCopper.vias )
    {
        std::vector<int> at;

        for( PCB_LAYER_ID layer : viaLayers( v ) )
            at.push_back( node( layer, v ) );

        for( size_t a = 0; a < at.size(); ++a )
        {
            for( size_t b = a + 1; b < at.size(); ++b )
                join( at[a], at[b], 1 );
        }
    }

    g.copperNodes = g.nodes.size();

    // each end a node of its own joined to the copper it touches: a pad joins the runs that end on it
    // anywhere
    std::vector<const BOARD_CONNECTED_ITEM*> ends( aNet.ends.begin(), aNet.ends.end() );
    ends.insert( ends.end(), aMore.begin(), aMore.end() );

    for( const BOARD_CONNECTED_ITEM* end : ends )
    {
        if( !end || g.EndNode( end ) >= 0 )
            continue;

        const int at = (int) g.nodes.size();
        g.nodes.emplace_back( UNDEFINED_LAYER, end->GetPosition() );
        g.endOf.push_back( end );
        g.next.emplace_back();

        for( size_t k = 0; k < g.copperNodes; ++k )
        {
            if( end->IsOnLayer( g.nodes[k].first ) && end->HitTest( g.nodes[k].second, aTolerance ) )
                join( at, (int) k, 0 );
        }
    }

    return g;
}


/// @brief A path of graph nodes as runs per layer; through an end (a pad) the way goes on, on another
/// layer too, without a via
GRID_CORRIDOR toCorridor( const NET_GRAPH& aGraph, const std::vector<int>& aPath, double aLength )
{
    GRID_CORRIDOR out;
    out.found = true;
    out.length = aLength;
    bool padBetween = false;

    for( int k : aPath )
    {
        const auto& [layer, at] = aGraph.nodes[k];

        if( layer == UNDEFINED_LAYER )
        {
            padBetween = !out.runs.empty();
            continue;
        }

        if( out.runs.empty() || out.runs.back().layer != layer )
        {
            if( !out.runs.empty() && !padBetween )
                out.vias.push_back( at );

            out.runs.push_back( { layer, {} } );
        }

        padBetween = false;

        if( out.runs.back().points.empty() || out.runs.back().points.back() != at )
            out.runs.back().points.push_back( at );
    }

    // corners only: a point in line with its neighbours goes
    for( GRID_CORRIDOR::RUN& run : out.runs )
    {
        std::vector<VECTOR2I> kept;

        for( size_t k = 0; k < run.points.size(); ++k )
        {
            if( k > 0 && k + 1 < run.points.size() )
            {
                const VECTOR2I u = run.points[k] - kept.back();
                const VECTOR2I v = run.points[k + 1] - run.points[k];

                if( (int64_t) u.x * v.y == (int64_t) u.y * v.x && (int64_t) u.x * v.x + (int64_t) u.y * v.y >= 0 )
                    continue;
            }

            kept.push_back( run.points[k] );
        }

        run.points = std::move( kept );
    }

    return out;
}

} // namespace


GRID_CORRIDOR GridCorridor( const GRID_NET& aNet, const GRID_NET_RESULT& aCopper, const BOARD_CONNECTED_ITEM* aFrom,
                            const BOARD_CONNECTED_ITEM* aTo, int aTolerance )
{
    if( !aFrom || !aTo )
        return GRID_CORRIDOR();

    const NET_GRAPH g = netGraph( aNet, aCopper, { aFrom, aTo }, aTolerance );
    const int       source = g.EndNode( aFrom ), target = g.EndNode( aTo );

    std::vector<double> dist( g.nodes.size(), std::numeric_limits<double>::max() );
    std::vector<int>    from( g.nodes.size(), -1 );
    using ITEM = std::pair<double, int>;
    std::priority_queue<ITEM, std::vector<ITEM>, std::greater<ITEM>> open;
    dist[source] = 0;
    open.push( { 0.0, source } );

    while( !open.empty() )
    {
        auto [d, k] = open.top();
        open.pop();

        if( d > dist[k] )
            continue;

        if( k == target )
        {
            std::vector<int> path;

            for( int n = target; n >= 0; n = from[n] )
                path.push_back( n );

            std::reverse( path.begin(), path.end() );
            return toCorridor( g, path, dist[target] );
        }

        for( const auto& [n, cost] : g.next[k] )
        {
            if( d + cost < dist[n] )
            {
                dist[n] = d + cost;
                from[n] = k;
                open.push( { dist[n], n } );
            }
        }
    }

    return GRID_CORRIDOR();
}


std::vector<GRID_BRANCH> GridBranches( const GRID_NET& aNet, const GRID_NET_RESULT& aCopper, int aTolerance )
{
    std::vector<GRID_BRANCH> out;
    const NET_GRAPH          g = netGraph( aNet, aCopper, {}, aTolerance );
    const int                copper = (int) g.copperNodes;

    // the end whose copper a node is in (-1 none): the copper on a pad is part of the pad
    std::vector<int> owner( copper, -1 );

    for( int k = 0; k < copper; ++k )
    {
        for( const auto& [n, cost] : g.next[k] )
        {
            if( n >= copper )
            {
                owner[k] = n;
                break;
            }
        }
    }

    // the ways on from a node: copper neighbours not in the same end's copper
    auto ways = [&]( int k )
    {
        std::vector<std::pair<int, double>> on;

        for( const auto& [n, cost] : g.next[k] )
        {
            if( n < copper && !( owner[k] >= 0 && owner[n] == owner[k] ) )
                on.emplace_back( n, cost );
        }

        return on;
    };

    auto junction = [&]( int k ) { return owner[k] >= 0 || ways( k ).size() >= 3; };

    auto endIndex = [&]( int k ) -> int
    {
        if( owner[k] < 0 )
            return -1;

        auto it = std::find( aNet.ends.begin(), aNet.ends.end(), g.endOf[owner[k] - copper] );
        return it == aNet.ends.end() ? -1 : (int) ( it - aNet.ends.begin() );
    };

    std::set<std::pair<int, int>> walked;   // a branch's first step out of its junction, each way

    for( int j = 0; j < copper; ++j )
    {
        if( !junction( j ) )
            continue;

        for( const auto& [first, firstCost] : ways( j ) )
        {
            if( walked.count( { j, first } ) )
                continue;

            std::vector<int> path = { j };
            double           length = 0;
            int              prev = j, at = first;
            double           step = firstCost;
            bool             dead = false;

            while( true )
            {
                path.push_back( at );
                length += step;

                if( junction( at ) )
                    break;

                int    onto = -1;
                double cost = 0;

                for( const auto& [n, c] : ways( at ) )
                {
                    if( n != prev )
                    {
                        onto = n;
                        cost = c;
                        break;
                    }
                }

                if( onto < 0 || std::find( path.begin(), path.end(), onto ) != path.end() )
                {
                    dead = true;
                    break;
                }

                prev = at;
                at = onto;
                step = cost;
            }

            walked.insert( { j, first } );
            walked.insert( { at, path[path.size() - 2] } );

            if( dead || at == j || ( owner[j] >= 0 && owner[at] == owner[j] ) )
                continue;

            GRID_BRANCH b;
            b.a = endIndex( path.front() );
            b.b = endIndex( path.back() );

            if( b.a < 0 && b.b >= 0 )
            {
                std::reverse( path.begin(), path.end() );
                std::swap( b.a, b.b );
            }

            b.way = toCorridor( g, path, length );
            b.bAt = g.nodes[path.back()].second;
            b.bLayer = g.nodes[path.back()].first;
            out.push_back( std::move( b ) );
        }
    }

    return out;
}


bool GRID_SPACE::Free( int aNet, int aLayer, int aX, int aY ) const
{
    if( aNet < 0 || aNet >= (int) sizesOf.size() || aLayer < 0 || aLayer >= (int) layers.size() || aX < 0 || aY < 0
        || aX >= nx || aY >= ny )
    {
        return false;
    }

    const int32_t t = taken[sizesOf[aNet]][( (size_t) aLayer * ny + aY ) * nx + aX];
    return t == 0 || t == codeOf[aNet];
}


GRID_ROOMS::GRID_ROOMS( std::shared_ptr<const GRID_SPACE> aSpace, const std::vector<GRID_NET_RESULT>& aWays ) :
        m_space( std::move( aSpace ) )
{
    if( !m_space )
        return;

    const GRID_SPACE& g = *m_space;
    const size_t      plane = (size_t) g.nx * g.ny;

    m_claimed.assign( g.layers.size() * plane, 0 );
    m_owner.assign( g.layers.size() * plane, 0 );

    std::deque<size_t> open;

    auto own = [&]( int aNet, int aLayer, int aX, int aY )
    {
        if( aX < 0 || aY < 0 || aX >= g.nx || aY >= g.ny )
            return;

        const size_t i = (size_t) aLayer * plane + (size_t) aY * g.nx + aX;

        if( m_owner[i] == 0 )
        {
            m_owner[i] = aNet + 1;
            open.push_back( i );
        }
    };

    auto cellOf = [&]( const VECTOR2I& aP )
    {
        return std::make_pair( (int) std::lround( (double) ( aP.x - g.origin.x ) / g.cell ),
                               (int) std::lround( (double) ( aP.y - g.origin.y ) / g.cell ) );
    };

    for( size_t k = 0; k < aWays.size(); ++k )
    {
        for( const GRID_TRACK& track : aWays[k].tracks )
        {
            const auto layerIt = std::find( g.layers.begin(), g.layers.end(), track.layer );

            if( layerIt == g.layers.end() )
                continue;

            const int l = (int) ( layerIt - g.layers.begin() );

            for( size_t p = 0; p < track.points.size(); ++p )
            {
                const auto [x1, y1] = cellOf( track.points[p] );
                const auto [x0, y0] = p > 0 ? cellOf( track.points[p - 1] ) : std::make_pair( x1, y1 );
                const int  steps = std::max( { std::abs( x1 - x0 ), std::abs( y1 - y0 ), 1 } );

                for( int t = 0; t <= steps; ++t )
                {
                    own( (int) k, l, x0 + (int) std::lround( (double) ( x1 - x0 ) * t / steps ),
                         y0 + (int) std::lround( (double) ( y1 - y0 ) * t / steps ) );
                }
            }
        }

        for( const VECTOR2I& via : aWays[k].vias )
        {
            const auto [x, y] = cellOf( via );

            for( int l = 0; l < (int) g.layers.size(); ++l )
                own( (int) k, l, x, y );
        }
    }

    while( !open.empty() )
    {
        const size_t i = open.front();
        open.pop_front();

        const int net = m_owner[i] - 1;
        const int l = (int) ( i / plane );
        const int x = (int) ( i % plane ) % g.nx;
        const int y = (int) ( i % plane ) / g.nx;

        for( const auto& [dx, dy] : { std::pair{ 1, 0 }, std::pair{ -1, 0 }, std::pair{ 0, 1 }, std::pair{ 0, -1 } } )
        {
            if( g.Free( net, l, x + dx, y + dy ) )
                own( net, l, x + dx, y + dy );
        }
    }
}


std::optional<BOX2I> GRID_ROOMS::SpaceAt( int aNet, PCB_LAYER_ID aLayer, const VECTOR2I& aAt ) const
{
    if( !m_space )
        return std::nullopt;

    const GRID_SPACE& g = *m_space;
    const auto        layerIt = std::find( g.layers.begin(), g.layers.end(), aLayer );

    if( layerIt == g.layers.end() )
        return std::nullopt;

    const size_t plane = (size_t) ( layerIt - g.layers.begin() ) * g.nx * g.ny;
    const int    x = (int) std::lround( (double) ( aAt.x - g.origin.x ) / g.cell );
    const int    y = (int) std::lround( (double) ( aAt.y - g.origin.y ) / g.cell );

    auto mine = [&]( int aX, int aY )
    {
        return aX >= 0 && aY >= 0 && aX < g.nx && aY < g.ny && m_owner[plane + (size_t) aY * g.nx + aX] == aNet + 1;
    };

    if( !mine( x, y ) )
        return std::nullopt;

    std::array<int, 4> box = { x, y, x, y };

    for( bool grew = true; grew; )
    {
        grew = false;

        for( int side = 0; side < 4; ++side )
        {
            const bool alongX = side < 2;
            const int  at = side == 0 ? box[0] - 1 : side == 1 ? box[2] + 1 : side == 2 ? box[1] - 1 : box[3] + 1;
            bool       ok = true;

            for( int u = alongX ? box[1] : box[0]; ok && u <= ( alongX ? box[3] : box[2] ); ++u )
                ok = alongX ? mine( at, u ) : mine( u, at );

            if( ok )
            {
                ( side == 0 ? box[0] : side == 1 ? box[2] : side == 2 ? box[1] : box[3] ) = at;
                grew = true;
            }
        }
    }

    const VECTOR2I half( g.cell / 2, g.cell / 2 );
    const VECTOR2I p0 = g.origin + VECTOR2I( box[0] * g.cell, box[1] * g.cell ) - half;
    const VECTOR2I p1 = g.origin + VECTOR2I( box[2] * g.cell, box[3] * g.cell ) + half;
    return BOX2I( p0, p1 - p0 );
}


std::vector<BOX2I> GRID_ROOMS::Rooms( int aNet, PCB_LAYER_ID aLayer, const VECTOR2I& aFrom, const VECTOR2I& aTo )
{
    std::vector<BOX2I> out;

    if( !m_space )
        return out;

    const GRID_SPACE& g = *m_space;
    const auto        layerIt = std::find( g.layers.begin(), g.layers.end(), aLayer );

    if( layerIt == g.layers.end() )
        return out;

    const int    l = (int) ( layerIt - g.layers.begin() );
    const size_t plane = (size_t) l * g.nx * g.ny;

    auto cellOf = [&]( const VECTOR2I& aP )
    {
        return std::make_pair( std::clamp( (int) std::lround( (double) ( aP.x - g.origin.x ) / g.cell ), 0, g.nx - 1 ),
                               std::clamp( (int) std::lround( (double) ( aP.y - g.origin.y ) / g.cell ), 0, g.ny - 1 ) );
    };

    auto open = [&]( int aX, int aY )
    {
        const int32_t c = m_claimed[plane + (size_t) aY * g.nx + aX];
        return m_owner[plane + (size_t) aY * g.nx + aX] == aNet + 1 && ( c == 0 || c == aNet + 1 );
    };

    // a box of cells x0 y0 x1 y1 grown a row at a time on the sides given while the new row is open
    auto grow = [&]( std::array<int, 4> aBox, bool aAcrossX, bool aAcrossY )
    {
        for( bool grew = true; grew; )
        {
            grew = false;

            for( int side = 0; side < 4; ++side )
            {
                const bool alongX = side < 2;   // the new row is a column: the box widens in x

                if( ( alongX && !aAcrossX ) || ( !alongX && !aAcrossY ) )
                    continue;

                const int at = side == 0 ? aBox[0] - 1 : side == 1 ? aBox[2] + 1 : side == 2 ? aBox[1] - 1 : aBox[3] + 1;

                if( at < 0 || at >= ( alongX ? g.nx : g.ny ) )
                    continue;

                bool ok = true;

                for( int u = alongX ? aBox[1] : aBox[0]; ok && u <= ( alongX ? aBox[3] : aBox[2] ); ++u )
                    ok = alongX ? open( at, u ) : open( u, at );

                if( !ok )
                    continue;

                ( side == 0 ? aBox[0] : side == 1 ? aBox[2] : side == 2 ? aBox[1] : aBox[3] ) = at;
                grew = true;
            }
        }

        for( int y = aBox[1]; y <= aBox[3]; ++y )
        {
            for( int x = aBox[0]; x <= aBox[2]; ++x )
            {
                int32_t& c = m_claimed[plane + (size_t) y * g.nx + x];

                if( c == 0 )
                    c = aNet + 1;
            }
        }

        const VECTOR2I half( g.cell / 2, g.cell / 2 );
        const VECTOR2I p0 = g.origin + VECTOR2I( aBox[0] * g.cell, aBox[1] * g.cell ) - half;
        const VECTOR2I p1 = g.origin + VECTOR2I( aBox[2] * g.cell, aBox[3] * g.cell ) + half;
        out.push_back( BOX2I( p0, p1 - p0 ) );
    };

    const auto [x0, y0] = cellOf( aFrom );
    const auto [x1, y1] = cellOf( aTo );

    if( x0 == x1 || y0 == y1 )
    {
        grow( { std::min( x0, x1 ), std::min( y0, y1 ), std::max( x0, x1 ), std::max( y0, y1 ) }, x0 == x1, y0 == y1 );
        return out;
    }

    const int steps = std::max( std::abs( x1 - x0 ), std::abs( y1 - y0 ) );

    for( int t = 0; t <= steps; ++t )
    {
        const int x = x0 + (int) std::lround( (double) ( x1 - x0 ) * t / steps );
        const int y = y0 + (int) std::lround( (double) ( y1 - y0 ) * t / steps );
        grow( { x, y, x, y }, true, true );
    }

    return out;
}


namespace
{
/// @brief GridCapacity over a map already built; aT: tile side in cells
GRID_CAPACITY capacityOn( const WORLD& world, const GRID_PARAMS& aParams, int aT, int aRounds, int aViaCost,
                          CLOCK::time_point started )
{
    GRID_CAPACITY out;

    // use and room are sums of track weights: over means past the room by more than rounding
    constexpr float OVER = 1e-3f;

    const PLAN_GRID& g = world.grid;
    const int        L = world.L;
    const int        T = aT;
    const int        tnx = ( g.nx + T - 1 ) / T, tny = ( g.ny + T - 1 ) / T;
    const size_t     tiles = (size_t) tnx * tny;

    out.origin = g.origin;
    out.tileSize = T * g.cell;
    out.cell = g.cell;
    out.tnx = tnx;
    out.tny = tny;
    out.layers = aParams.layers;

    std::vector<int> classUse( world.sizes.size(), 0 );

    for( const WORLD::NET& n : world.nets )
        classUse[n.sizes]++;

    const int     k = (int) ( std::max_element( classUse.begin(), classUse.end() ) - classUse.begin() );
    const SIZES&  ref = world.sizes[k];
    out.refClass = k;
    out.refPitch = 2 * ref.halfWidth + ref.clearance;

    // room per track class c, counted in its own tracks: a side's runs of cells free on both sides of it in the
    // class's map; a run of n cells holds (n - 1) * cell / pitch + 1 tracks. In reference tracks: times w[c]
    const int          C = (int) world.sizes.size();
    std::vector<float> classW( C, 1.0f );
    std::vector<int>   pitch( C, out.refPitch );

    for( int c = 0; c < C; ++c )
    {
        pitch[c] = std::max( 1, 2 * world.sizes[c].halfWidth + world.sizes[c].clearance );
        classW[c] = (float) pitch[c] / out.refPitch;
    }

    // per class: the room, and for each net whose own copper (pads, ends) lies on a side, its room there: its
    // own cells count too. ownE / ownS: the most any owner has (a side no owner passes either is a wall)
    using OWNS = std::vector<std::pair<int32_t, float>>;

    struct ROOM
    {
        std::vector<float>   capE, capS, ownE, ownS, via, viaOwn;
        std::vector<OWNS>    ownsE, ownsS;
        std::vector<int32_t> viaOwner;
    };

    std::vector<ROOM> room( C );

    auto ownRoom = []( const OWNS& aOwns, int32_t aCode )
    {
        for( const auto& [code, r] : aOwns )
        {
            if( code == aCode )
                return r;
        }

        return -1.0f;
    };

    auto sideRoom = [&]( int c, int aLayer, bool aEast, int aFixed, int aFrom, int aTo, float& aCap, float& aOwn, OWNS& aOwns )
    {
        auto at = [&]( int aX, int aY ) { return world.track[c][(size_t) aLayer * world.cells + g.Index( aX, aY )]; };
        auto runTracks = [&]( int aCells ) { return aCells <= 0 ? 0.0f : (float) ( (int64_t) ( aCells - 1 ) * g.cell / pitch[c] + 1 ); };
        auto cellPair = [&]( int v ) { return aEast ? std::make_pair( at( aFixed - 1, v ), at( aFixed, v ) ) : std::make_pair( at( v, aFixed - 1 ), at( v, aFixed ) ); };

        // the runs of cells that are free or the given net's (0: free only)
        auto runs = [&]( int32_t aNet )
        {
            int   run = 0;
            float sum = 0;

            for( int v = aFrom; v < aTo; ++v )
            {
                const auto [p, q] = cellPair( v );

                if( ( p == 0 || ( aNet > 0 && p == aNet ) ) && ( q == 0 || ( aNet > 0 && q == aNet ) ) )
                    run++;
                else
                {
                    sum += runTracks( run );
                    run = 0;
                }
            }

            return sum + runTracks( run );
        };

        aOwns.clear();

        for( int v = aFrom; v < aTo; ++v )
        {
            const auto [p, q] = cellPair( v );

            for( int32_t o : { p, q } )
            {
                if( o > 0 && ownRoom( aOwns, o ) < 0 )
                    aOwns.push_back( { o, 0.0f } );
            }
        }

        aCap = runs( 0 );
        aOwn = aCap;

        for( auto& [code, r] : aOwns )
        {
            r = runs( code );
            aOwn = std::max( aOwn, r );
        }
    };

    // vias of class c: the free via cells over the area one via takes with its room (sqrt(3)/2 pitch squared,
    // the densest packing); for the one net whose own copper covers the rest of the tile, its cells count too
    std::vector<double> viaArea( C, 1.0 );
    double              viaPitchRef = 0;

    for( int c = 0; c < C; ++c )
    {
        const SIZES& sz = world.sizes[c];
        const double viaPitch = std::max( 2.0 * sz.viaRadius + sz.clearance, (double) sz.viaDrill + world.h2h );
        viaArea[c] = std::max( 1.0, std::sqrt( 3.0 ) / 2.0 * viaPitch * viaPitch / ( (double) g.cell * g.cell ) );
        ROOM& r = room[c];
        r.capE.assign( L * tiles, 0.0f );
        r.capS.assign( L * tiles, 0.0f );
        r.ownE.assign( L * tiles, 0.0f );
        r.ownS.assign( L * tiles, 0.0f );
        r.ownsE.assign( L * tiles, {} );
        r.ownsS.assign( L * tiles, {} );

        for( int l = 0; l < L; ++l )
        {
            for( int ty = 0; ty < tny; ++ty )
            {
                for( int tx = 0; tx < tnx; ++tx )
                {
                    const size_t i = l * tiles + (size_t) ty * tnx + tx;

                    if( tx + 1 < tnx && ( tx + 1 ) * T < g.nx )
                        sideRoom( c, l, true, ( tx + 1 ) * T, ty * T, std::min( g.ny, ( ty + 1 ) * T ), r.capE[i], r.ownE[i], r.ownsE[i] );

                    if( ty + 1 < tny && ( ty + 1 ) * T < g.ny )
                        sideRoom( c, l, false, ( ty + 1 ) * T, tx * T, std::min( g.nx, ( tx + 1 ) * T ), r.capS[i], r.ownS[i], r.ownsS[i] );
                }
            }
        }

        std::vector<int> freeCells( tiles, 0 ), ownCells( tiles, 0 );
        r.viaOwner.assign( tiles, 0 );

        if( sz.viaRadius > 0 )
        {
            for( size_t i = 0; i < world.cells; ++i )
            {
                const size_t  t = (size_t) ( i / g.nx / T ) * tnx + ( i % g.nx ) / T;
                const int32_t v = world.via[c][i];

                if( v == 0 )
                    freeCells[t]++;
                else if( v > 0 )
                {
                    r.viaOwner[t] = r.viaOwner[t] == 0 || r.viaOwner[t] == v ? v : -1;
                    ownCells[t]++;
                }
            }
        }

        r.via.assign( tiles, 0.0f );
        r.viaOwn.assign( tiles, 0.0f );

        for( size_t t = 0; t < tiles; ++t )
        {
            // vias packed densest, summed over tiles as a share of the area each takes; one legal via place holds
            // a via however small the free area is
            auto vias = [&]( int aCells ) { return aCells > 0 ? std::max( 1.0f, (float) ( aCells / viaArea[c] ) ) : 0.0f; };
            r.via[t] = vias( freeCells[t] );
            r.viaOwn[t] = r.viaOwner[t] > 0 ? vias( freeCells[t] + ownCells[t] ) : r.via[t];
        }
    }

    viaPitchRef = std::max( 2.0 * ref.viaRadius + ref.clearance, (double) ref.viaDrill + world.h2h );
    const ROOM& refRoom = room[k];
    // a side reported cell by cell, for analysis
    if( const auto& pr = aParams.capacityProbe; pr[0] >= 0 && pr[0] < L && pr[1] >= 0 && pr[1] < tnx && pr[2] >= 0 && pr[2] < tny )
    {
        const bool   east = pr[3] != 0;
        const size_t i = (size_t) pr[0] * tiles + (size_t) pr[2] * tnx + pr[1];
        const int    fixed = east ? ( pr[1] + 1 ) * T : ( pr[2] + 1 ) * T;
        const int    from = east ? pr[2] * T : pr[1] * T, to = std::min( east ? g.ny : g.nx, from + T );

        for( int c = 0; c < C; ++c )
        {
            std::vector<std::array<int32_t, 2>> cells;

            if( fixed < ( east ? g.nx : g.ny ) )
            {
                for( int v = from; v < to; ++v )
                {
                    auto at = [&]( int aX, int aY ) { return world.track[c][(size_t) pr[0] * world.cells + g.Index( aX, aY )]; };
                    cells.push_back( { east ? at( fixed - 1, v ) : at( v, fixed - 1 ), east ? at( fixed, v ) : at( v, fixed ) } );
                }
            }

            out.probeCells.push_back( std::move( cells ) );
            std::vector<int32_t> viaCells;

            for( int y = pr[2] * T; y < std::min( g.ny, ( pr[2] + 1 ) * T ); ++y )
            {
                for( int x = pr[1] * T; x < std::min( g.nx, ( pr[1] + 1 ) * T ); ++x )
                    viaCells.push_back( world.sizes[c].viaRadius > 0 ? world.via[c][g.Index( x, y )] : -1 );
            }

            out.probeVia.push_back( std::move( viaCells ) );
            out.probeViaRoom.push_back( room[c].via[(size_t) pr[2] * tnx + pr[1]] );
            out.probeRoom.push_back( east ? room[c].capE[i] : room[c].capS[i] );
            const OWNS& owns = east ? room[c].ownsE[i] : room[c].ownsS[i];
            out.probeOwn.push_back( east ? room[c].ownE[i] : room[c].ownS[i] );
            out.probeOwner.push_back( owns.empty() ? 0 : owns.size() == 1 ? owns[0].first : -1 );
        }
    }

    out.capE = refRoom.capE;
    out.capS = refRoom.capS;
    out.viaCap = refRoom.via;
    out.viaArea = (float) viaArea[k];

    // a side no class's track passes (a wall)
    std::vector<uint8_t> wallE( L * tiles, 1 ), wallS( L * tiles, 1 );

    for( const ROOM& r : room )
    {
        for( size_t i = 0; i < L * tiles; ++i )
        {
            wallE[i] &= r.capE[i] <= 0 && r.ownE[i] <= 0;
            wallS[i] &= r.capS[i] <= 0 && r.ownS[i] <= 0;
        }
    }

    out.buildMs = std::chrono::duration<double, std::milli>( CLOCK::now() - started ).count();

    // the links: each net's ends joined by a spanning tree (tile distance)
    auto endNode = [&]( const std::vector<uint32_t>& aStates )
    {
        std::vector<uint32_t> nodes;

        for( uint32_t s : aStates )
        {
            const size_t cellI = s % world.cells;
            const int    l = (int) ( s / world.cells );
            const uint32_t n = (uint32_t) ( l * tiles + ( cellI / g.nx / T ) * tnx + ( cellI % g.nx ) / T );

            if( std::find( nodes.begin(), nodes.end(), n ) == nodes.end() )
                nodes.push_back( n );
        }

        return nodes;
    };

    std::vector<std::vector<std::vector<uint32_t>>> endNodes( world.nets.size() );
    std::vector<float>                              weight( world.nets.size(), 1.0f );

    for( size_t n = 0; n < world.nets.size(); ++n )
    {
        const WORLD::NET& wn = world.nets[n];
        const SIZES&      s = world.sizes[wn.sizes];
        weight[n] = (float) ( 2 * s.halfWidth + s.clearance ) / out.refPitch;

        for( const std::vector<uint32_t>& e : wn.ends )
            endNodes[n].push_back( endNode( e ) );

        const size_t E = endNodes[n].size();

        if( E < 2 )
            continue;

        auto at = [&]( size_t aEnd )
        {
            const uint32_t t = endNodes[n][aEnd].empty() ? 0 : endNodes[n][aEnd][0] % tiles;
            return std::make_pair( (int) ( t % tnx ), (int) ( t / tnx ) );
        };

        std::vector<bool> in( E, false );
        std::vector<int>  best( E, INT_MAX ), from( E, 0 );
        in[0] = true;

        for( size_t j = 1; j < E; ++j )
        {
            best[j] = std::abs( at( j ).first - at( 0 ).first ) + std::abs( at( j ).second - at( 0 ).second );
        }

        for( size_t step = 1; step < E; ++step )
        {
            size_t pick = 0;
            int    d = INT_MAX;

            for( size_t j = 0; j < E; ++j )
            {
                if( !in[j] && best[j] < d )
                {
                    d = best[j];
                    pick = j;
                }
            }

            in[pick] = true;
            out.links.push_back( { (int) n, wn.code, from[pick], (int) pick, {}, false } );

            for( size_t j = 0; j < E; ++j )
            {
                const int dj = std::abs( at( j ).first - at( pick ).first ) + std::abs( at( j ).second - at( pick ).second );

                if( !in[j] && dj < best[j] )
                {
                    best[j] = dj;
                    from[j] = (int) pick;
                }
            }
        }
    }

    // given routes (the copper of a routed board) are measured, not searched: no ends, so no end steps
    const bool given = !aParams.capacityPaths.empty();

    if( given )
    {
        out.links.clear();
        std::unordered_map<int, int> netOf;

        for( size_t n = 0; n < world.nets.size(); ++n )
            netOf[world.nets[n].code] = (int) n;

        for( const auto& [code, tilesOf] : aParams.capacityPaths )
        {
            auto it = netOf.find( code );

            if( it == netOf.end() || tilesOf.empty() )
                continue;

            GRID_CAPACITY::LINK link{ it->second, code, -1, -1, {}, false };
            bool                ok = true;

            for( const std::array<int, 3>& v : tilesOf )
            {
                ok = ok && v[0] >= 0 && v[0] < L && v[1] >= 0 && v[1] < tnx && v[2] >= 0 && v[2] < tny;

                if( !ok )
                    break;

                const uint32_t node = (uint32_t) ( v[0] * tiles + (size_t) v[2] * tnx + v[1] );

                if( !link.nodes.empty() )
                {
                    const uint32_t p = link.nodes.back();
                    const int      d = std::abs( (int) ( p % tiles % tnx ) - v[1] ) + std::abs( (int) ( p % tiles / tnx ) - v[2] );

                    if( p == node )
                        continue;

                    // one step: to a side neighbour on the layer, or a via in the tile
                    ok = ( p / tiles == node / tiles && d == 1 ) || ( p / tiles != node / tiles && d == 0 );
                }

                if( !ok )
                    break;

                link.nodes.push_back( node );
            }

            if( !ok )
            {
                out.error = "a given route of net " + std::to_string( code ) + " leaves the tiles or skips a tile";
                return out;
            }

            out.links.push_back( std::move( link ) );
        }
    }

    // negotiated congestion over the tiles: sides per layer, vias per tile, and crossings: one net through a
    // tile west to east and another north to south on the same layer must cross there, which needs a via
    const size_t       N = (size_t) L * tiles;
    std::vector<float> useE( N, 0 ), useS( N, 0 ), useV( tiles, 0 ), thrH( N, 0 ), thrV( N, 0 );
    std::vector<float> histE( N, 0 ), histS( N, 0 ), histV( tiles, 0 ), histX( N, 0 );
    const float        viaStep = std::max( 1.0f, (float) aViaCost / out.tileSize );

    // a via closes a lane through its tile on every layer: half a via pitch of room on each side of it
    const float viaLoad = (float) ( 0.5 * viaPitchRef / out.refPitch );
    // a side no track passes (a wall) has no lane a via could close; a via on a track of its net that crosses
    // the side closes none of it either: it sits on that track, anywhere along it in its tile, whichever link
    // of the net brought the via and the track
    using COUNTS = std::vector<std::pair<int, int>>;
    std::vector<COUNTS> netVias( tiles ), netCrossE( N ), netCrossS( N );

    auto bump = []( COUNTS& aCounts, int aNet, int aBy )
    {
        for( size_t k = 0; k < aCounts.size(); ++k )
        {
            if( aCounts[k].first == aNet )
            {
                if( ( aCounts[k].second += aBy ) <= 0 )
                    aCounts.erase( aCounts.begin() + k );

                return;
            }
        }

        if( aBy > 0 )
            aCounts.push_back( { aNet, aBy } );
    };

    auto countOf = []( const COUNTS& aCounts, int aNet )
    {
        for( const auto& [net, n] : aCounts )
        {
            if( net == aNet )
                return n;
        }

        return 0;
    };

    auto viaOwn = [&]( size_t i, bool aEast, bool aNext )
    {
        const size_t t = i % tiles;
        float        own = 0;

        for( const auto& [net, n] : aEast ? netCrossE[i] : netCrossS[i] )
            own += countOf( netVias[t], net ) + ( aNext ? countOf( netVias[t + ( aEast ? 1 : tnx )], net ) : 0 );

        return own;
    };

    // a side's share of the vias of its two tiles, as if each via sat in the middle of its tile
    auto baseLoad = [&]( size_t i, bool aEast )
    {
        const size_t t = i % tiles;
        const bool   next = aEast ? (int) ( t % tnx ) + 1 < tnx : t + tnx < tiles;

        if( aEast ? wallE[i] : wallS[i] )
            return 0.0f;

        return viaLoad * std::max( 0.0f, useV[t] + ( next ? useV[t + ( aEast ? 1 : tnx )] : 0.0f ) - viaOwn( i, aEast, next ) );
    };

    // a via sits anywhere in its tile: it moves away from a side its load would put over, toward the opposite
    // side of its tile, as far as that side's slack allows; a side's slack goes first to the side before it
    auto sideUse = [&]( size_t i, bool aEast ) { return aEast ? useE[i] : useS[i]; };
    auto sideCap = [&]( size_t i, bool aEast ) { return aEast ? refRoom.capE[i] : refRoom.capS[i]; };

    auto slack = [&]( size_t i, bool aEast )
    {
        return std::max( 0.0f, sideCap( i, aEast ) - sideUse( i, aEast ) - baseLoad( i, aEast ) );
    };

    auto overOf = [&]( size_t i, bool aEast )
    {
        if( sideUse( i, aEast ) <= 0 )
            return 0.0f;

        const float base = baseLoad( i, aEast );
        return std::max( 0.0f, std::min( base, sideUse( i, aEast ) + base - sideCap( i, aEast ) ) );
    };

    // the load side i (at pos along its axis) sends through its second tile to the side after it
    auto sentAfter = [&]( size_t i, bool aEast, int aPos, int aSpan )
    {
        const size_t step = aEast ? 1 : tnx;

        if( aPos + 2 >= aSpan || useV[i % tiles + step] <= 0 )
            return 0.0f;

        const float over = overOf( i, aEast );
        return over > 0 ? std::min( { over, viaLoad * useV[i % tiles + step], slack( i + step, aEast ) } ) : 0.0f;
    };

    // the load side i sends through its first tile to the side before it, after what it sent after it
    auto sentBefore = [&]( size_t i, bool aEast, int aPos, int aSpan, float aOver, float aAfter )
    {
        const size_t step = aEast ? 1 : tnx;

        if( aPos < 1 || aOver <= aAfter || useV[i % tiles] <= 0 )
            return 0.0f;

        const float room = slack( i - step, aEast ) - ( aPos >= 2 ? sentAfter( i - 2 * step, aEast, aPos - 2, aSpan ) : 0.0f );
        return std::max( 0.0f, std::min( { aOver - aAfter, viaLoad * useV[i % tiles], room } ) );
    };

    auto load = [&]( size_t i, bool aEast )
    {
        const size_t t = i % tiles;
        const size_t step = aEast ? 1 : tnx;
        const int    pos = aEast ? (int) ( t % tnx ) : (int) ( t / tnx );
        const int    span = aEast ? tnx : tny;

        // only the vias of its own two tiles load a side, wherever they sit in them
        if( ( aEast ? wallE[i] : wallS[i] ) || ( useV[t] <= 0 && ( pos + 1 >= span || useV[t + step] <= 0 ) ) )
            return 0.0f;

        float out = baseLoad( i, aEast );

        if( pos + 1 < span )
        {
            // what it sends away
            if( const float over = overOf( i, aEast ); over > 0 )
            {
                const float after = sentAfter( i, aEast, pos, span );
                out -= after + sentBefore( i, aEast, pos, span, over, after );
            }

            // what the side after it sends through their shared tile
            if( pos + 2 < span && useV[t + step] > 0 )
            {
                if( const float over = overOf( i + step, aEast ); over > 0 )
                    out += sentBefore( i + step, aEast, pos + 1, span, over, sentAfter( i + step, aEast, pos + 1, span ) );
            }
        }

        // what the side before it sends through their shared tile
        if( pos >= 1 && useV[t] > 0 )
            out += sentAfter( i - step, aEast, pos - 1, span );

        return std::max( 0.0f, out );
    };

    // the loads asked for, kept until a via or track within reach of the side changes
    std::vector<float>   loadKept( 2 * N, 0.0f );
    std::vector<uint8_t> loadValid( 2 * N, 0 );

    auto loadE = [&]( size_t i )
    {
        if( !loadValid[i] )
        {
            loadKept[i] = load( i, true );
            loadValid[i] = 1;
        }

        return loadKept[i];
    };
    auto loadS = [&]( size_t i )
    {
        if( !loadValid[N + i] )
        {
            loadKept[N + i] = load( i, false );
            loadValid[N + i] = 1;
        }

        return loadKept[N + i];
    };

    // a change in tile t reaches the loads of the sides three tiles along its row and column
    auto loadsChanged = [&]( size_t t )
    {
        const int x = (int) ( t % tnx ), y = (int) ( t / tnx );

        for( int d = -3; d <= 3; ++d )
        {
            for( int k = 0; k < 2; ++k )
            {
                const int tx = k ? x : x + d, ty = k ? y + d : y;

                if( tx < 0 || tx >= tnx || ty < 0 || ty >= tny )
                    continue;

                for( int l = 0; l < L; ++l )
                {
                    const size_t i = (size_t) l * tiles + (size_t) ty * tnx + tx;
                    loadValid[i] = loadValid[N + i] = 0;
                }
            }
        }
    };
    float              pf = 0.5f;

    auto price = [&]( float aUse, float aCap, float aHist, float aW, float aBase )
    {
        const float over = std::max( 0.0f, aUse + aW - aCap );
        return aBase * ( 1.0f + aHist ) * ( 1.0f + pf * over );
    };

    // a layer's direction: 1 west-east, 2 north-south, 0 any
    std::vector<int> dirOf( L, 0 );

    for( int l = 0; l < L; ++l )
    {
        if( aParams.capacityDirections == "hv" )
            dirOf[l] = l % 2 ? 2 : 1;
        else if( aParams.capacityDirections == "vh" )
            dirOf[l] = l % 2 ? 1 : 2;
    }

    // a crossing costs at least the two vias that would take one of the nets around it, never more than three:
    // two vias always resolve it, so a crossing's price may not grow into a wall
    const float crossCap = 3.0f * viaStep;

    auto crossPrice = [&]( float aOther, float aHist )
    {
        return aOther > 0 ? std::min( crossCap, 2.0f * viaStep * ( 1.0f + aHist ) * ( 1.0f + pf * aOther ) ) : 0.0f;
    };

    auto isEnd = [&]( const GRID_CAPACITY::LINK& aLink, uint32_t aNode )
    {
        // a given route has no ends of its own: any end of its net counts
        for( size_t e = 0; e < endNodes[aLink.net].size(); ++e )
        {
            if( aLink.a >= 0 && (int) e != aLink.a && (int) e != aLink.b )
                continue;

            const std::vector<uint32_t>& nodes = endNodes[aLink.net][e];

            if( std::find( nodes.begin(), nodes.end(), aNode ) != nodes.end() )
                return true;
        }

        return false;
    };

    auto netEnd = [&]( int aNet, uint32_t aNode )
    {
        for( const std::vector<uint32_t>& nodes : endNodes[aNet] )
        {
            if( std::find( nodes.begin(), nodes.end(), aNode ) != nodes.end() )
                return true;
        }

        return false;
    };

    // a side no track passes on its layer
    auto wallBetween = [&]( uint32_t a, uint32_t b )
    {
        const uint32_t lo = std::min( a, b );
        return a / tiles == b / tiles && ( std::max( a, b ) == lo + 1 ? wallE[lo] : wallS[lo] );
    };

    // a step from or into one of the link's own end tiles leaves a pad: the fan-out's room, not a passage, unless
    // a wall closes the side. A tree's link starts and ends at any pad of its net's parts, as the search takes them
    auto endStep = [&]( const GRID_CAPACITY::LINK& aLink, size_t aStep )
    {
        const std::vector<uint32_t>& p = aLink.nodes;

        if( wallBetween( p[aStep - 1], p[aStep] ) )
            return false;

        return isEnd( aLink, p[aStep - 1] ) || isEnd( aLink, p[aStep] ) || ( aStep == 1 && netEnd( aLink.net, p[0] ) )
               || ( aStep + 1 == p.size() && netEnd( aLink.net, p.back() ) );
    };

    auto horizontal = [&]( uint32_t a, uint32_t b ) { return a / tiles == b / tiles && ( a == b + 1 || b == a + 1 ); };
    auto vertical = [&]( uint32_t a, uint32_t b ) { return a / tiles == b / tiles && ( a == b + tnx || b == a + tnx ); };

    // exact crossings on one layer: two nets that share a stretch of tiles (or touch one tile) and leave it on
    // the other sides than they came in must cross there. Each net's arms at the stretch are compared by angle
    // round the tile: a neighbour tile's arm points at its side; at a pad end the arm points at the pad's place
    // inside the tile. A stretch that starts or ends at a via (placed anywhere in its tile) or at a pad in the
    // tile's middle forces nothing
    auto angleTo = [&]( uint32_t aFrom, uint32_t aTo )
    {
        return aTo == aFrom + 1 ? 0.0f : aTo == aFrom + tnx ? 90.0f : aTo + 1 == aFrom ? 180.0f : 270.0f; // y down
    };

    // the arm of a link's end in its end tile: towards the end's cells there, NaN in the tile's middle. A given
    // route has no ends of its own: the one end of its net in that tile, if there is exactly one
    auto endAngle = [&]( const GRID_CAPACITY::LINK& aLink, int aEnd, uint32_t aNode )
    {
        const int    l = (int) ( aNode / tiles );
        const size_t t = aNode % tiles;
        double       sx = 0, sy = 0;
        int          n = 0;

        if( aEnd >= 0 && std::find( endNodes[aLink.net][aEnd].begin(), endNodes[aLink.net][aEnd].end(), aNode )
                                 == endNodes[aLink.net][aEnd].end() )
        {
            aEnd = -1;
        }

        if( aEnd < 0 )
        {
            for( size_t e = 0; e < endNodes[aLink.net].size(); ++e )
            {
                const std::vector<uint32_t>& nodes = endNodes[aLink.net][e];

                if( std::find( nodes.begin(), nodes.end(), aNode ) != nodes.end() )
                {
                    if( aEnd >= 0 )
                        return std::numeric_limits<float>::quiet_NaN();

                    aEnd = (int) e;
                }
            }
        }

        if( aEnd < 0 )
            return std::numeric_limits<float>::quiet_NaN();

        for( uint32_t st : world.nets[aLink.net].ends[aEnd] )
        {
            const size_t cell = st % world.cells;

            if( (int) ( st / world.cells ) != l || ( cell / g.nx / T ) * tnx + ( cell % g.nx ) / T != t )
                continue;

            sx += (double) ( cell % g.nx ) + 0.5;
            sy += (double) ( cell / g.nx ) + 0.5;
            n++;
        }

        if( n == 0 )
            return std::numeric_limits<float>::quiet_NaN();

        const double dx = sx / n - ( ( t % tnx ) * T + T / 2.0 ), dy = sy / n - ( ( t / tnx ) * T + T / 2.0 );

        if( std::hypot( dx, dy ) < 0.15 * T )
            return std::numeric_limits<float>::quiet_NaN();

        float a = (float) ( std::atan2( dy, dx ) * 57.29577951308232 );
        return a < 0 ? a + 360.0f : a;
    };

    // each link's arms in each tile it passes, angles round the tile in tenths of a degree (-1: none): what the
    // search prices its own crossings by, with the same rule findCrossings judges them by
    struct ARM
    {
        int     net;
        int16_t in, out;
    };

    std::vector<std::vector<ARM>> arms( N );
    auto tenths = []( float aAngle ) { return std::isnan( aAngle ) ? (int16_t) -1 : (int16_t) std::lround( aAngle * 10.0f ) % 3600; };

    // two passes through one tile cross when the arms of one lie on both sides of the other's
    auto interleave = []( int16_t aIn, int16_t aOut, int16_t bIn, int16_t bOut )
    {
        if( aIn < 0 || aOut < 0 || bIn < 0 || bOut < 0 || bIn == aIn || bIn == aOut || bOut == aIn || bOut == aOut )
            return false;

        auto between = [&]( int x ) { return ( x - aIn + 3600 ) % 3600 < ( aOut - aIn + 3600 ) % 3600; };
        return between( bIn ) != between( bOut );
    };

    auto apply = [&]( const GRID_CAPACITY::LINK& aLink, float aSign )
    {
        const float w = aSign * weight[aLink.net];
        const std::vector<uint32_t>& p = aLink.nodes;

        for( uint32_t n : p )
            loadsChanged( n % tiles );

        for( size_t j = 1; j < p.size(); ++j )
        {
            const uint32_t a = p[j - 1], b = p[j];

            if( a / tiles != b / tiles )
                useV[a % tiles] += aSign;
            else if( endStep( aLink, j ) )
                continue;
            else if( horizontal( a, b ) )
                useE[std::min( a, b )] += w;
            else
                useS[std::min( a, b )] += w;
        }

        // the net's vias per tile and its tracks across each side
        const int by = aSign > 0 ? 1 : -1;

        for( size_t j = 1; j < p.size(); ++j )
        {
            const uint32_t a = p[j - 1], b = p[j];

            if( a / tiles != b / tiles )
                bump( netVias[a % tiles], aLink.net, by );
            else if( horizontal( a, b ) )
                bump( netCrossE[std::min( a, b )], aLink.net, by );
            else if( vertical( a, b ) )
                bump( netCrossS[std::min( a, b )], aLink.net, by );
        }

        for( size_t j = 0; j < p.size(); ++j )
        {
            const bool    inLayer = j > 0 && p[j - 1] / tiles == p[j] / tiles;
            const bool    outLayer = j + 1 < p.size() && p[j + 1] / tiles == p[j] / tiles;
            const int16_t in = inLayer ? tenths( angleTo( p[j], p[j - 1] ) ) : j == 0 ? tenths( endAngle( aLink, aLink.a, p[j] ) ) : (int16_t) -1;
            const int16_t out = outLayer ? tenths( angleTo( p[j], p[j + 1] ) )
                                : j + 1 == p.size()     ? tenths( endAngle( aLink, aLink.b, p[j] ) ) : (int16_t) -1;
            std::vector<ARM>& at = arms[p[j]];

            if( aSign > 0 )
            {
                at.push_back( { aLink.net, in, out } );
                continue;
            }

            for( size_t q = 0; q < at.size(); ++q )
            {
                if( at[q].net == aLink.net && at[q].in == in && at[q].out == out )
                {
                    at[q] = at.back();
                    at.pop_back();
                    break;
                }
            }
        }

        for( size_t j = 1; j + 1 < p.size(); ++j )
        {
            if( horizontal( p[j - 1], p[j] ) && horizontal( p[j], p[j + 1] ) )
                thrH[p[j]] += w;
            else if( vertical( p[j - 1], p[j] ) && vertical( p[j], p[j + 1] ) )
                thrV[p[j]] += w;
        }
    };

    // aLink routed from its end a to its end b, or from any node of aFrom to any of aTo (its net's routed parts);
    // never through a node of aClosed
    auto route = [&]( GRID_CAPACITY::LINK& aLink, const std::vector<uint32_t>* aFrom = nullptr,
                      const std::vector<uint32_t>* aTo = nullptr, const std::vector<uint8_t>* aClosed = nullptr )
    {
        const std::vector<uint32_t>& src = aFrom ? *aFrom : endNodes[aLink.net][aLink.a];
        const std::vector<uint32_t>& dst = aTo ? *aTo : endNodes[aLink.net][aLink.b];
        const float                  w = weight[aLink.net];
        const int32_t                code = world.nets[aLink.net].code;

        // a state: tile node * 5 + the side it was entered from (0 at an end or after a via, 1 east, 2 south,
        // 3 west, 4 north)
        std::vector<float>    cost( 5 * N, std::numeric_limits<float>::infinity() );
        std::vector<int32_t>  prev( 5 * N, -1 );
        std::vector<uint8_t>  goal( N, 0 ), start( N, 0 ), pad( N, 0 );

        using ITEM = std::pair<float, uint32_t>;
        std::priority_queue<ITEM, std::vector<ITEM>, std::greater<ITEM>> open;

        for( const std::vector<uint32_t>& e : endNodes[aLink.net] )
        {
            for( uint32_t n : e )
                pad[n] = 1;
        }

        for( uint32_t d : dst )
            goal[d] = 1;

        for( uint32_t s : src )
        {
            if( aClosed && ( *aClosed )[s] )
                continue;

            start[s] = 1;
            cost[5 * s] = 0;
            open.push( { 0.0f, 5 * s } );
        }

        uint32_t reached = UINT32_MAX;

        const int   cls = world.nets[aLink.net].sizes;
        const ROOM& r = room[cls];
        auto capE = [&]( uint32_t i ) { return std::max( r.capE[i], ownRoom( r.ownsE[i], code ) ) * classW[cls]; };
        auto capS = [&]( uint32_t i ) { return std::max( r.capS[i], ownRoom( r.ownsS[i], code ) ) * classW[cls]; };
        auto viaCap = [&]( size_t t ) { return r.viaOwner[t] == code ? r.viaOwn[t] : r.via[t]; };

        // a via also takes room from its tile's sides on every layer: priced by the fullest of them
        auto viaPrice = [&]( size_t t )
        {
            const int x = (int) ( t % tnx ), y = (int) ( t / tnx );
            float     worst = 0;

            for( int m = 0; m < L; ++m )
            {
                const size_t i = (size_t) m * tiles + t;
                auto         past = [&]( float aUse, float aCap )
                {
                    if( aCap > 0 )
                        worst = std::max( worst, aUse + viaLoad - aCap );
                };

                if( x + 1 < tnx )
                    past( useE[i] + loadE( i ), capE( (uint32_t) i ) );

                if( x > 0 )
                    past( useE[i - 1] + loadE( i - 1 ), capE( (uint32_t) ( i - 1 ) ) );

                if( y + 1 < tny )
                    past( useS[i] + loadS( i ), capS( (uint32_t) i ) );

                if( y > 0 )
                    past( useS[i - tnx] + loadS( i - tnx ), capS( (uint32_t) ( i - tnx ) ) );
            }

            return price( useV[t], viaCap( t ), histV[t], 1.0f, viaStep ) * ( 1.0f + pf * std::max( 0.0f, worst ) );
        };

        while( !open.empty() )
        {
            const auto [c, st] = open.top();
            open.pop();

            if( c > cost[st] )
                continue;

            const uint32_t u = st / 5;
            const int      in = (int) ( st % 5 );

            if( goal[u] )
            {
                reached = st;
                break;
            }

            const int    l = (int) ( u / tiles );
            const size_t t = u % tiles;
            const int    x = (int) ( t % tnx ), y = (int) ( t / tnx );

            auto relax = [&]( uint32_t v, int aIn, float aStep )
            {
                const uint32_t s = 5 * v + aIn;

                // never straight back to the node it came from: a step out and back (or a via there and back)
                // only dodges the crossing price of the way it came in
                if( !std::isfinite( aStep ) || ( prev[st] >= 0 && (uint32_t) prev[st] / 5 == v ) || ( aClosed && ( *aClosed )[v] ) )
                    return;

                if( c + aStep < cost[s] )
                {
                    cost[s] = c + aStep;
                    prev[s] = (int32_t) st;
                    open.push( { cost[s], s } );
                }
            };

            // the arm it came in by: towards the tile it came from, at a start pad towards the pad, else none
            const int16_t inArm = in > 0 ? (int16_t) ( ( in - 1 ) * 900 )
                                  : prev[st] < 0 && pad[u] ? tenths( endAngle( aLink, aFrom ? -1 : aLink.a, u ) ) : (int16_t) -1;

            // the passes of other nets its own pass in a tile crosses there
            auto crossings = [&]( uint32_t aNode, int16_t aIn, int16_t aOut )
            {
                float n = 0;

                for( const ARM& o : arms[aNode] )
                {
                    if( o.net != aLink.net && interleave( aIn, aOut, o.in, o.out ) )
                        n += weight[o.net];
                }

                return n > 0 ? crossPrice( n, histX[aNode] ) : 0.0f;
            };

            // leaving the tile towards v; a goal pad tile also priced as passed into its pad
            auto leave = [&]( uint32_t v, int16_t aOut )
            {
                float c = crossings( u, inArm, aOut );

                if( goal[v] && pad[v] )
                    c += crossings( v, (int16_t) ( ( aOut + 1800 ) % 3600 ), tenths( endAngle( aLink, aTo ? -1 : aLink.b, v ) ) );

                return c;
            };

            auto side = [&]( uint32_t v, float aUse, float aCap, float aHist )
            {
                const float crossed = histX[v] > 0 ? std::min( crossCap, viaStep * histX[v] * pf ) : 0.0f;

                // a step out of or into the net's end tiles it joins is their fan-out: no room counted, yet the
                // crossings found there before still cost; a wall closes it
                if( wallBetween( u, v ) )
                    return std::numeric_limits<float>::infinity();

                if( ( start[u] && pad[u] ) || ( goal[v] && pad[v] ) )
                    return 1.0f + crossed;

                // a step across the layer's direction costs as the grid engine's does
                const int   axis = v == u + 1 || v + 1 == u ? 1 : 2;
                const float base = dirOf[l] != 0 && dirOf[l] != axis ? 1.6f : 1.0f;

                // no track of the reference class passes: a wall, not a price
                return aCap <= 0 ? std::numeric_limits<float>::infinity() : crossed + price( aUse, aCap, aHist, w, base );
            };

            if( x + 1 < tnx )
                relax( u + 1, 3, leave( u + 1, 0 ) + side( u + 1, useE[u] + loadE( u ), capE( u ), histE[u] ) );

            if( x > 0 )
                relax( u - 1, 1, leave( u - 1, 1800 ) + side( u - 1, useE[u - 1] + loadE( u - 1 ), capE( u - 1 ), histE[u - 1] ) );

            if( y + 1 < tny )
                relax( u + tnx, 4, leave( u + tnx, 900 ) + side( u + tnx, useS[u] + loadS( u ), capS( u ), histS[u] ) );

            if( y > 0 )
                relax( u - tnx, 2, leave( u - tnx, 2700 ) + side( u - tnx, useS[u - tnx] + loadS( u - tnx ), capS( u - tnx ), histS[u - tnx] ) );

            if( world.nets[aLink.net].vias )
            {
                for( int m = 0; m < L; ++m )
                {
                    if( m != l && viaCap( t ) > 0 )
                        relax( (uint32_t) ( m * tiles + t ), 0, viaPrice( t ) );
                }
            }
        }

        aLink.nodes.clear();

        for( int32_t s = reached == UINT32_MAX ? -1 : (int32_t) reached; s >= 0; s = prev[s] )
            aLink.nodes.push_back( (uint32_t) s / 5 );

        std::reverse( aLink.nodes.begin(), aLink.nodes.end() );
    };

    // the room of a side as its users see it: of each class among them, its room (its owner's own room when
    // the owner is among them) in reference tracks; the least of those. A side nobody uses: the reference room
    std::vector<uint64_t> classesE( N, 0 ), classesS( N, 0 );
    std::vector<float>    ownSeenE( (size_t) C * N, -1.0f ), ownSeenS( (size_t) C * N, -1.0f );
    std::vector<uint64_t> classesV( tiles, 0 ), ownedV( tiles, 0 );
    auto bit = []( int c ) { return c < 64 ? uint64_t( 1 ) << c : 0; };

    auto seen = [&]( size_t i, const std::vector<uint64_t>& aClasses, const std::vector<float>& aOwnSeen, bool aEast )
    {
        if( !aClasses[i] )
            return aEast ? room[k].capE[i] : room[k].capS[i];

        float least = std::numeric_limits<float>::infinity();

        for( int c = 0; c < std::min( C, 64 ); ++c )
        {
            if( aClasses[i] & bit( c ) )
            {
                const ROOM& r = room[c];
                const float v = std::max( aEast ? r.capE[i] : r.capS[i], aOwnSeen[(size_t) c * N + i] );
                least = std::min( least, v * classW[c] );
            }
        }

        return least;
    };

    auto roomE = [&]( size_t i ) { return seen( i, classesE, ownSeenE, true ); };
    auto roomS = [&]( size_t i ) { return seen( i, classesS, ownSeenS, false ); };

    auto roomV = [&]( size_t t )
    {
        if( !classesV[t] )
            return room[k].via[t];

        float least = std::numeric_limits<float>::infinity();

        for( int c = 0; c < std::min( C, 64 ); ++c )
        {
            if( classesV[t] & bit( c ) )
                least = std::min( least, ownedV[t] & bit( c ) ? room[c].viaOwn[t] : room[c].via[t] );
        }

        return least;
    };

    // a link's classes and own room on the sides and via tiles it uses; only those of tiles in aIn when given
    auto markLink = [&]( const GRID_CAPACITY::LINK& link, const std::vector<uint8_t>* aIn )
    {
        const int32_t  code = world.nets[link.net].code;
        const int      c = world.nets[link.net].sizes;
        const ROOM&    r = room[c];
        const uint64_t b = bit( c );

        for( size_t j = 1; j < link.nodes.size(); ++j )
        {
            const uint32_t a = link.nodes[j - 1], q = link.nodes[j], lo = std::min( a, q );

            if( aIn && !( *aIn )[( a / tiles != q / tiles ? a : lo ) % tiles] )
                continue;

            if( a / tiles != q / tiles )
            {
                const size_t t = a % tiles;
                classesV[t] |= b;

                if( r.viaOwner[t] == code )
                    ownedV[t] |= b;
            }
            else if( horizontal( a, q ) )
            {
                classesE[lo] |= b;
                float& o = ownSeenE[(size_t) c * N + lo];
                o = std::max( o, ownRoom( r.ownsE[lo], code ) );
            }
            else
            {
                classesS[lo] |= b;
                float& o = ownSeenS[(size_t) c * N + lo];
                o = std::max( o, ownRoom( r.ownsS[lo], code ) );
            }
        }
    };

    auto markOwners = [&]()
    {
        for( auto* v : { &classesE, &classesS } )
            std::fill( v->begin(), v->end(), 0 );

        std::fill( ownSeenE.begin(), ownSeenE.end(), -1.0f );
        std::fill( ownSeenS.begin(), ownSeenS.end(), -1.0f );

        std::fill( classesV.begin(), classesV.end(), 0 );
        std::fill( ownedV.begin(), ownedV.end(), 0 );

        for( const GRID_CAPACITY::LINK& link : out.links )
            markLink( link, nullptr );
    };

    std::vector<float>            crossAt( N, 0 );
    std::vector<std::vector<int>> crossNets( N );

    // aLinks given: those links only, the crossings in tiles of aIn summed into aSum, crossAt untouched
    auto findCrossings = [&]( bool aNames, const std::vector<int>* aLinks = nullptr, const std::vector<uint8_t>* aIn = nullptr,
                              double* aSum = nullptr )
    {
        if( !aSum )
            std::fill( crossAt.begin(), crossAt.end(), 0.0f );

        if( aNames )
            crossNets.assign( N, {} );

        // same-layer stretches of every link, with the arm angle at a pad end (NaN at a via)
        struct SEG
        {
            int                   link;
            std::vector<uint32_t> nodes;
            float                 first, last;
        };

        const float                                                    none = std::numeric_limits<float>::quiet_NaN();
        std::vector<SEG>                                               segs;
        std::unordered_map<uint32_t, std::vector<std::pair<int, int>>> at; // node -> (segment, index)

        for( size_t n = 0; n < ( aLinks ? aLinks->size() : out.links.size() ); ++n )
        {
            const size_t                 li = aLinks ? (size_t) ( *aLinks )[n] : n;
            const GRID_CAPACITY::LINK&   link = out.links[li];
            const std::vector<uint32_t>& p = link.nodes;
            size_t                       from = 0;

            for( size_t j = 1; j <= p.size(); ++j )
            {
                if( j == p.size() || p[j] / tiles != p[j - 1] / tiles )
                {
                    SEG seg{ (int) li, std::vector<uint32_t>( p.begin() + from, p.begin() + j ),
                             from == 0 ? endAngle( link, link.a, p[0] ) : none,
                             j == p.size() ? endAngle( link, link.b, p.back() ) : none };

                    for( size_t q = from; q < j; ++q )
                        at[p[q]].push_back( { (int) segs.size(), (int) ( q - from ) } );

                    segs.push_back( std::move( seg ) );
                    from = j;
                }
            }
        }

        // signed turn from aRef to aArm, clockwise positive, in (-180, 180]
        auto turn = []( float aRef, float aArm )
        {
            float d = std::fmod( aArm - aRef + 540.0f, 360.0f ) - 180.0f;
            return d <= -180.0f ? d + 360.0f : d;
        };

        for( size_t a = 0; a < segs.size(); ++a )
        {
            const SEG& P = segs[a];
            const int  netA = out.links[P.link].net;

            for( int i = 0; i < (int) P.nodes.size(); ++i )
            {
                for( const auto& [b, j] : at[P.nodes[i]] )
                {
                    const SEG& Q = segs[b];

                    if( b <= (int) a || out.links[Q.link].net == netA )
                        continue;

                    auto pAt = [&]( int k ) { return k >= 0 && k < (int) P.nodes.size() ? (int64_t) P.nodes[k] : -1; };
                    auto qAt = [&]( int k ) { return k >= 0 && k < (int) Q.nodes.size() ? (int64_t) Q.nodes[k] : -1; };

                    // only at the start of a common stretch
                    if( pAt( i - 1 ) >= 0 && ( pAt( i - 1 ) == qAt( j - 1 ) || pAt( i - 1 ) == qAt( j + 1 ) ) )
                        continue;

                    const int d = pAt( i + 1 ) >= 0 && pAt( i + 1 ) == qAt( j + 1 ) ? 1
                                  : pAt( i + 1 ) >= 0 && pAt( i + 1 ) == qAt( j - 1 ) ? -1 : 0;
                    int m = 0;

                    while( d != 0 && pAt( i + m + 1 ) >= 0 && pAt( i + m + 1 ) == qAt( j + d * ( m + 1 ) ) )
                        m++;

                    const int      s = d == 0 ? 1 : d;
                    const uint32_t c0 = P.nodes[i], c1 = P.nodes[i + m];

                    // an arm: towards the neighbour tile, else the pad end's angle, else NaN
                    auto arm = [&]( int64_t aNode, uint32_t aAt, float aEnd ) { return aNode >= 0 ? angleTo( aAt, (uint32_t) aNode ) : aEnd; };
                    auto qEnd = [&]( int k ) { return k < 0 ? Q.first : k >= (int) Q.nodes.size() ? Q.last : none; };

                    const float pIn = arm( pAt( i - 1 ), c0, i == 0 ? P.first : none );
                    const float pOut = arm( pAt( i + m + 1 ), c1, i + m + 1 == (int) P.nodes.size() ? P.last : none );
                    const float qIn = arm( qAt( j - s ), c0, qEnd( j - s ) );
                    const float qOut = arm( qAt( j + s * ( m + 1 ) ), c1, qEnd( j + s * ( m + 1 ) ) );

                    if( std::isnan( pIn ) || std::isnan( pOut ) || std::isnan( qIn ) || std::isnan( qOut ) )
                        continue;

                    bool cross = false;

                    if( m == 0 )
                    {
                        // one tile: the four arms interleave round it
                        auto between = [&]( float x ) { return std::fmod( x - pIn + 360.0f, 360.0f ) < std::fmod( pOut - pIn + 360.0f, 360.0f ); };

                        if( qIn == pIn || qIn == pOut || qOut == pIn || qOut == pOut )
                            continue;

                        cross = between( qIn ) != between( qOut );
                    }
                    else
                    {
                        // along the stretch: which of the two is on the left at its start and at its end
                        const float r0 = angleTo( P.nodes[i], P.nodes[i + 1] );
                        const float rL = angleTo( P.nodes[i + m - 1], P.nodes[i + m] );
                        auto        behind = [&]( float aArm ) { return std::fmod( aArm - r0 + 360.0f, 360.0f ); }; // larger: more left

                        if( behind( pIn ) == behind( qIn ) || turn( rL, pOut ) == turn( rL, qOut ) )
                            continue;

                        const bool leftIn = behind( pIn ) > behind( qIn );
                        const bool leftOut = turn( rL, pOut ) < turn( rL, qOut );
                        cross = leftIn != leftOut;
                    }

                    if( !cross )
                        continue;

                    const uint32_t c = P.nodes[i + m / 2];

                    if( aSum )
                    {
                        if( ( *aIn )[c % tiles] )
                            *aSum += 1.0;

                        continue;
                    }

                    crossAt[c] += 1.0f;

                    if( aNames )
                    {
                        for( int code : { world.nets[netA].code, world.nets[out.links[Q.link].net].code } )
                        {
                            if( std::find( crossNets[c].begin(), crossNets[c].end(), code ) == crossNets[c].end() )
                                crossNets[c].push_back( code );
                        }

                        out.links[P.link].over = true;
                        out.links[Q.link].over = true;
                    }
                }
            }
        }
    };

    // vias only close lanes tracks would use: a side no track crosses is never over
    auto sideOver = [&]( float aUse, float aLoad, float aRoom ) { return aUse > 0 ? std::max( 0.0f, aUse + aLoad - aRoom - OVER ) : 0.0f; };

    auto overNow = [&]()
    {
        std::array<double, 3> kinds{ 0, 0, 0 };
        markOwners();
        findCrossings( false );

        for( size_t i = 0; i < N; ++i )
        {
            kinds[0] += sideOver( useE[i], loadE( i ), roomE( i ) ) + sideOver( useS[i], loadS( i ), roomS( i ) );
            kinds[2] += crossAt[i];
        }

        for( size_t t = 0; t < tiles; ++t )
            kinds[1] += std::max( 0.0f, useV[t] - roomV( t ) );

        out.overKindsByRound.push_back( kinds );
        return kinds[0] + kinds[1] + kinds[2];
    };

    double                             bestOver = std::numeric_limits<double>::infinity();
    std::vector<std::vector<uint32_t>> bestNodes;
    std::vector<float>                 bestE, bestS, bestV, bestH, bestVt;

    for( int round = 0; round < std::max( 1, aRounds ); ++round )
    {
        // a net is routed whole as a growing tree: its first link from end to end, each next one from any node
        // of the net routed so far to its own end
        for( size_t li = 0; li < out.links.size(); )
        {
            if( given )
            {
                apply( out.links[li++], 1.0f );
                continue;
            }

            size_t lj = li;

            while( lj < out.links.size() && out.links[lj].net == out.links[li].net )
                lj++;

            if( round > 0 )
            {
                for( size_t q = li; q < lj; ++q )
                    apply( out.links[q], -1.0f );
            }

            std::vector<uint32_t> tree = endNodes[out.links[li].net][out.links[li].a];

            for( size_t q = li; q < lj; ++q )
            {
                GRID_CAPACITY::LINK& link = out.links[q];
                route( link, &tree );
                apply( link, 1.0f );

                if( link.nodes.empty() )
                    continue;

                const std::vector<uint32_t>& b = endNodes[link.net][link.b];
                tree.insert( tree.end(), b.begin(), b.end() );
                tree.insert( tree.end(), link.nodes.begin(), link.nodes.end() );
            }

            li = lj;
        }

        const double over = overNow();
        out.overByRound.push_back( over );

        if( over < bestOver || ( aParams.capacityLast && round + 1 == std::max( 1, aRounds ) ) )
        {
            bestOver = over;
            out.bestRound = round;
            bestNodes.clear();

            for( const GRID_CAPACITY::LINK& link : out.links )
                bestNodes.push_back( link.nodes );

            bestE = useE;
            bestS = useS;

            for( size_t i = 0; i < N; ++i )
            {
                bestE[i] += loadE( i );
                bestS[i] += loadS( i );
            }
            bestV = useV;
            bestH = thrH;
            bestVt = thrV;
        }

        if( over <= 0 || given || ( aParams.cancel && aParams.cancel->load() ) )
            break;

        for( size_t i = 0; i < N; ++i )
        {
            histE[i] += sideOver( useE[i], loadE( i ), roomE( i ) ) > 0 ? 1.0f : 0.0f;
            histS[i] += sideOver( useS[i], loadS( i ), roomS( i ) ) > 0 ? 1.0f : 0.0f;
            histX[i] += crossAt[i];
        }

        for( size_t t = 0; t < tiles; ++t )
            histV[t] += useV[t] > roomV( t ) ? 1.0f : 0.0f;

        pf = std::min( pf * 1.5f, 1000.0f );
    }

    for( size_t j = 0; j < out.links.size(); ++j )
        out.links[j].nodes = bestNodes[j];

    // the state of the best round, rebuilt from its routes
    for( auto* v : { &useE, &useS, &useV, &thrH, &thrV } )
        std::fill( v->begin(), v->end(), 0.0f );

    for( auto* v : { &netVias, &netCrossE, &netCrossS } )
    {
        for( COUNTS& counts : *v )
            counts.clear();
    }

    for( std::vector<ARM>& at : arms )
        at.clear();

    std::fill( loadValid.begin(), loadValid.end(), 0 );

    for( const GRID_CAPACITY::LINK& link : out.links )
        apply( link, 1.0f );

    // the exact total the negotiation is judged by: passes, vias and crossings over
    auto total = [&]()
    {
        markOwners();
        findCrossings( false );
        double sum = 0;

        for( size_t i = 0; i < N; ++i )
            sum += sideOver( useE[i], loadE( i ), roomE( i ) ) + sideOver( useS[i], loadS( i ), roomS( i ) ) + crossAt[i];

        for( size_t t = 0; t < tiles; ++t )
            sum += std::max( 0.0f, useV[t] - roomV( t ) );

        return sum;
    };

    // a link's part over a conflict on another layer: two vias, its tiles between them on layer aLayer. Why it
    // cannot be: 0 it can, 2 no via room (or no vias for the net), 3 a side there is a wall on that layer
    constexpr int HOP = 3;

    // a route made simple: a node passed again drops the loop since then; three layers in one tile, one via
    auto simplify = [&]( std::vector<uint32_t>& aNodes )
    {
        std::vector<uint32_t> clean;

        for( uint32_t n : aNodes )
        {
            if( auto it = std::find( clean.begin(), clean.end(), n ); it != clean.end() )
            {
                clean.erase( it + 1, clean.end() );
                continue;
            }

            if( clean.size() >= 2 && clean.back() % tiles == n % tiles && clean[clean.size() - 2] % tiles == n % tiles )
            {
                clean.back() = n;
                continue;
            }

            clean.push_back( n );
        }

        aNodes = std::move( clean );
    };

    auto hop = [&]( const GRID_CAPACITY::LINK& aLink, int aFrom, int aTo, int aLayer, std::vector<uint32_t>* aOut )
    {
        const std::vector<uint32_t>& p = aLink.nodes;
        const int                    cls = world.nets[aLink.net].sizes;
        const ROOM&                  r = room[cls];
        const int32_t                code = world.nets[aLink.net].code;
        const uint32_t               onL = (uint32_t) aLayer * tiles;

        auto viaThere = [&]( int aAt, int aNext ) { return aNext >= 0 && aNext < (int) p.size() && p[aNext] == onL + p[aAt] % tiles; };
        auto viaRoom = [&]( size_t t ) { return world.nets[aLink.net].vias && ( r.viaOwner[t] == code ? r.viaOwn[t] : r.via[t] ) - useV[t] >= 1.0f; };

        if( ( !viaThere( aFrom, aFrom - 1 ) && !viaRoom( p[aFrom] % tiles ) ) || ( !viaThere( aTo, aTo + 1 ) && !viaRoom( p[aTo] % tiles ) ) )
            return 2;

        for( int q = aFrom; q < aTo; ++q )
        {
            const uint32_t a = onL + p[q] % tiles, b = onL + p[q + 1] % tiles, lo = std::min( a, b );
            const float    cap = horizontal( a, b ) ? std::max( r.capE[lo], ownRoom( r.ownsE[lo], code ) )
                                                    : std::max( r.capS[lo], ownRoom( r.ownsS[lo], code ) );

            if( cap <= 0 )
                return 3;
        }

        if( aOut )
        {
            aOut->assign( p.begin(), p.begin() + aFrom + 1 );

            for( int q = aFrom; q <= aTo; ++q )
                aOut->push_back( onL + p[q] % tiles );

            aOut->insert( aOut->end(), p.begin() + aTo, p.end() );

            simplify( *aOut );
        }

        return 0;
    };

    // the windows round node index aK of a link on its layer's stretch: each other layer, up to HOP tiles each way,
    // two tiles at least (a via in the conflict's tile ends the stretch there)
    auto windows = [&]( const GRID_CAPACITY::LINK& aLink, int aK, auto&& aEach )
    {
        const std::vector<uint32_t>& p = aLink.nodes;
        const int                    l = (int) ( p[aK] / tiles );
        int                          s = aK, e = aK;

        while( s > 0 && (int) ( p[s - 1] / tiles ) == l )
            s--;

        while( e + 1 < (int) p.size() && (int) ( p[e + 1] / tiles ) == l )
            e++;

        for( int m = 0; m < L; ++m )
        {
            if( m == l )
                continue;

            for( int i = aK; i >= std::max( s, aK - HOP ); --i )
            {
                for( int j = std::max( aK, i + 1 ); j <= std::min( e, aK + HOP ); ++j )
                    aEach( i, j, m );
            }
        }
    };

    // links through a conflict: their node indices there
    auto hotNodes = [&]()
    {
        std::vector<uint8_t> hot( N, 0 );
        markOwners();
        findCrossings( false );

        for( size_t i = 0; i < N; ++i )
        {
            const size_t t = i % tiles;

            if( crossAt[i] > 0 )
                hot[i] = 1;

            if( sideOver( useE[i], loadE( i ), roomE( i ) ) > 0 )
                hot[i] = hot[std::min( N - 1, i + 1 )] = 1;

            if( sideOver( useS[i], loadS( i ), roomS( i ) ) > 0 )
                hot[i] = hot[std::min( N - 1, i + tnx )] = 1;

            if( useV[t] > roomV( t ) )
                hot[i] = 1;
        }

        return hot;
    };

    // the total is local: a link's move changes only the tiles along its old and new route and their neighbours.
    // A move is judged by the total there before and after it, over the links through those tiles
    std::vector<std::vector<int>> tileLinks( tiles );

    auto enlist = [&]( int aLi, bool aIn )
    {
        for( uint32_t n : out.links[aLi].nodes )
        {
            std::vector<int>& v = tileLinks[n % tiles];

            if( !aIn )
                v.erase( std::remove( v.begin(), v.end(), aLi ), v.end() );
            else if( std::find( v.begin(), v.end(), aLi ) == v.end() )
                v.push_back( aLi );
        }
    };

    std::vector<uint8_t> inRegion( tiles, 0 );
    std::vector<int>     linkStamp( out.links.size(), -1 );
    int                  stamp = 0;

    auto localTotal = [&]( const std::vector<uint32_t>& aTiles, const std::vector<int>& aLinks )
    {
        for( uint32_t t : aTiles )
        {
            classesV[t] = 0;
            ownedV[t] = 0;

            for( int l = 0; l < L; ++l )
            {
                const size_t i = (size_t) l * tiles + t;
                classesE[i] = classesS[i] = 0;

                for( int c = 0; c < C; ++c )
                    ownSeenE[(size_t) c * N + i] = ownSeenS[(size_t) c * N + i] = -1.0f;
            }
        }

        for( int li : aLinks )
            markLink( out.links[li], &inRegion );

        double sum = 0;
        findCrossings( false, &aLinks, &inRegion, &sum );

        for( uint32_t t : aTiles )
        {
            for( int l = 0; l < L; ++l )
            {
                const size_t i = (size_t) l * tiles + t;
                sum += sideOver( useE[i], loadE( i ), roomE( i ) ) + sideOver( useS[i], loadS( i ), roomS( i ) );
            }

            sum += std::max( 0.0f, useV[t] - roomV( t ) );
        }

        return sum;
    };

    // the change of the total if aLink took aNodes
    auto delta = [&]( GRID_CAPACITY::LINK& aLink, const std::vector<uint32_t>& aNodes )
    {
        std::vector<uint32_t> region;

        auto add = [&]( const std::vector<uint32_t>& aPath )
        {
            for( uint32_t n : aPath )
            {
                const int x = (int) ( n % tiles % tnx ), y = (int) ( n % tiles / tnx );

                // the tiles round the path, and along its row and column as far as a via's load moves
                for( int dy = -3; dy <= 3; ++dy )
                {
                    for( int dx = -3; dx <= 3; ++dx )
                    {
                        if( ( std::abs( dx ) > 1 || std::abs( dy ) > 1 ) && dx != 0 && dy != 0 )
                            continue;

                        if( x + dx < 0 || x + dx >= tnx || y + dy < 0 || y + dy >= tny )
                            continue;

                        const uint32_t t = (uint32_t) ( ( y + dy ) * tnx + x + dx );

                        if( !inRegion[t] )
                        {
                            inRegion[t] = 1;
                            region.push_back( t );
                        }
                    }
                }
            }
        };

        add( aLink.nodes );
        add( aNodes );
        stamp++;
        std::vector<int> links;

        auto take = [&]( int aLi )
        {
            if( linkStamp[aLi] != stamp )
            {
                linkStamp[aLi] = stamp;
                links.push_back( aLi );
            }
        };

        take( (int) ( &aLink - out.links.data() ) );

        for( uint32_t t : region )
        {
            for( int li : tileLinks[t] )
                take( li );
        }

        // the order the whole total takes them in
        std::sort( links.begin(), links.end() );

        const double          before = localTotal( region, links );
        std::vector<uint32_t> old = aLink.nodes;
        apply( aLink, -1.0f );
        aLink.nodes = aNodes;
        apply( aLink, 1.0f );
        const double after = localTotal( region, links );
        apply( aLink, -1.0f );
        aLink.nodes = std::move( old );
        apply( aLink, 1.0f );

        for( uint32_t t : region )
            inRegion[t] = 0;

        return after - before;
    };

    // aLink takes aNodes for good
    auto adopt = [&]( GRID_CAPACITY::LINK& aLink, std::vector<uint32_t>&& aNodes )
    {
        const int li = (int) ( &aLink - out.links.data() );
        enlist( li, false );
        apply( aLink, -1.0f );
        aLink.nodes = std::move( aNodes );
        apply( aLink, 1.0f );
        enlist( li, true );
    };

    // a link's part from node index aFrom to aTo routed afresh round the other nets through its node aK (never
    // entering their nodes) inside the box of those tiles and two more round them, on any layer: the fewest steps (across a layer's direction 1.6, into a tile another net
    // uses on that layer four more) and vias (viaStep each, in any tile with via room for the net). Without
    // aViaRoom a via may stand in any tile. False when there is no such way
    auto detour = [&]( const GRID_CAPACITY::LINK& aLink, int aFrom, int aTo, int aK, bool aViaRoom, std::vector<uint32_t>* aOut )
    {
        const std::vector<uint32_t>& p = aLink.nodes;
        const int                    cls = world.nets[aLink.net].sizes;
        const ROOM&                  r = room[cls];
        const int32_t                code = world.nets[aLink.net].code;
        const uint32_t               from = p[aFrom], to = p[aTo];
        int                          x0 = tnx, y0 = tny, x1 = -1, y1 = -1;

        if( aK <= aFrom || aK >= aTo )
            return false;

        for( int q = aFrom; q <= aTo; ++q )
        {
            const int x = (int) ( p[q] % tiles % tnx ), y = (int) ( p[q] % tiles / tnx );
            x0 = std::min( x0, x );
            x1 = std::max( x1, x );
            y0 = std::min( y0, y );
            y1 = std::max( y1, y );
        }

        x0 = std::max( 0, x0 - 2 );
        y0 = std::max( 0, y0 - 2 );
        x1 = std::min( tnx - 1, x1 + 2 );
        y1 = std::min( tny - 1, y1 + 2 );
        const int    bw = x1 - x0 + 1, bh = y1 - y0 + 1;
        const size_t area = (size_t) bw * bh;

        auto inBox = [&]( uint32_t t ) { const int x = (int) ( t % tnx ), y = (int) ( t / tnx ); return x >= x0 && x <= x1 && y >= y0 && y <= y1; };
        auto at = [&]( uint32_t n ) { const uint32_t t = n % tiles; return (size_t) ( n / tiles ) * area + (size_t) ( (int) ( t / tnx ) - y0 ) * bw + (size_t) ( (int) ( t % tnx ) - x0 ); };
        auto viaOk = [&]( uint32_t t )
        {
            return world.nets[aLink.net].vias && ( !aViaRoom || ( r.viaOwner[t] == code ? r.viaOwn[t] : r.via[t] ) - useV[t] >= 1.0f );
        };

        // tiles other nets use (1), and the nodes of the other nets through node aK, which a way round never enters (2)
        std::vector<uint8_t> other( (size_t) L * area, 0 );

        for( int y = y0; y <= y1; ++y )
        {
            for( int x = x0; x <= x1; ++x )
            {
                for( int li : tileLinks[(size_t) y * tnx + x] )
                {
                    const std::vector<uint32_t>& q = out.links[li].nodes;

                    if( out.links[li].net == aLink.net )
                        continue;

                    const uint8_t mark = std::find( q.begin(), q.end(), p[aK] ) != q.end() ? 2 : 1;

                    for( uint32_t n : q )
                    {
                        if( inBox( n % tiles ) )
                            other[at( n )] = std::max( other[at( n )], mark );
                    }
                }
            }
        }

        other[at( p[aK] )] = 2;

        // a way round starts and ends off the other nets
        if( other[at( from )] == 2 || other[at( to )] == 2 )
            return false;

        std::vector<float>    cost( (size_t) L * area, std::numeric_limits<float>::infinity() );
        std::vector<int64_t>  prev( (size_t) L * area, -1 );
        using ITEM = std::pair<float, uint32_t>;
        std::priority_queue<ITEM, std::vector<ITEM>, std::greater<ITEM>> open;
        cost[at( from )] = 0;
        open.push( { 0.0f, from } );

        auto relax = [&]( uint32_t u, uint32_t v, float c )
        {
            if( other[at( v )] == 2 || c >= cost[at( v )] )
                return;

            cost[at( v )] = c;
            prev[at( v )] = u;
            open.push( { c, v } );
        };

        while( !open.empty() )
        {
            const auto [c, u] = open.top();
            open.pop();

            if( c > cost[at( u )] )
                continue;

            if( u == to )
                break;

            const uint32_t t = u % tiles, onL = u - t;
            const int      l = (int) ( u / tiles ), x = (int) ( t % tnx ), y = (int) ( t / tnx );

            for( const auto& [dx, dy] : { std::pair{ 1, 0 }, std::pair{ -1, 0 }, std::pair{ 0, 1 }, std::pair{ 0, -1 } } )
            {
                if( x + dx < x0 || x + dx > x1 || y + dy < y0 || y + dy > y1 )
                    continue;

                const uint32_t v = onL + (uint32_t) ( ( y + dy ) * tnx + x + dx ), lo = std::min( u, v );
                const float    cap = dx ? std::max( r.capE[lo], ownRoom( r.ownsE[lo], code ) ) : std::max( r.capS[lo], ownRoom( r.ownsS[lo], code ) );

                if( cap <= 0 )
                    continue;

                relax( u, v, c + ( dirOf[l] != 0 && dirOf[l] != ( dx ? 1 : 2 ) ? 1.6f : 1.0f ) + ( v != to && other[at( v )] ? 4.0f : 0.0f ) );
            }

            if( viaOk( t ) )
            {
                for( int m = 0; m < L; ++m )
                {
                    if( m != l )
                        relax( u, (uint32_t) m * tiles + t, c + viaStep );
                }
            }
        }

        if( !std::isfinite( cost[at( to )] ) )
            return false;

        if( !aOut )
            return true;

        std::vector<uint32_t> way;

        for( int64_t n = (int64_t) to; n >= 0; n = prev[at( (uint32_t) n )] )
            way.push_back( (uint32_t) n );

        std::reverse( way.begin(), way.end() );
        aOut->assign( p.begin(), p.begin() + aFrom );
        aOut->insert( aOut->end(), way.begin(), way.end() );
        aOut->insert( aOut->end(), p.begin() + aTo + 1, p.end() );
        simplify( *aOut );
        return *aOut != p;
    };

    // each net's links (contiguous, a net's tree in order) and how its ends and links join through shared
    // nodes: aSkip left out, aSwap's nodes replaced by aNodes. Elements: the ends, then the links; each
    // element's root
    std::vector<int> firstLink( world.nets.size(), -1 ), endLink( world.nets.size(), -1 );

    for( int li = 0; li < (int) out.links.size(); ++li )
    {
        const int n = out.links[li].net;

        if( firstLink[n] < 0 )
            firstLink[n] = li;

        endLink[n] = li + 1;
    }

    auto joins = [&]( int aNet, int aSkip, int aSwap, const std::vector<uint32_t>* aNodes )
    {
        const int        E = (int) endNodes[aNet].size(), f = firstLink[aNet], K = f < 0 ? 0 : endLink[aNet] - f;
        std::vector<int> up( (size_t) ( E + K ) );

        for( int i = 0; i < E + K; ++i )
            up[i] = i;

        auto find = [&]( int x )
        {
            while( up[x] != x )
                x = up[x] = up[up[x]];

            return x;
        };

        std::unordered_map<uint32_t, int> at;

        auto put = [&]( uint32_t aNode, int aEl )
        {
            auto [it, fresh] = at.emplace( aNode, aEl );

            if( !fresh )
                up[find( aEl )] = find( it->second );
        };

        for( int e = 0; e < E; ++e )
        {
            for( uint32_t n : endNodes[aNet][e] )
                put( n, e );
        }

        for( int q = 0; q < K; ++q )
        {
            if( f + q == aSkip )
                continue;

            for( uint32_t n : f + q == aSwap ? *aNodes : out.links[f + q].nodes )
                put( n, E + q );
        }

        for( int i = 0; i < E + K; ++i )
            up[i] = find( i );

        return up;
    };

    // the parts a net's ends fall into
    auto parts = [&]( int aNet, const std::vector<int>& aUp )
    {
        std::vector<int> roots;

        for( size_t e = 0; e < endNodes[aNet].size(); ++e )
        {
            if( std::find( roots.begin(), roots.end(), aUp[e] ) == roots.end() )
                roots.push_back( aUp[e] );
        }

        return roots.size();
    };

    // the link left out, its net's two parts its ends fall into: their nodes (ends and other links); false when
    // other links join its ends anyway
    auto partsApart = [&]( const GRID_CAPACITY::LINK& aLink, int aLi, std::vector<uint32_t>& aFrom, std::vector<uint32_t>& aTo )
    {
        const std::vector<int> up = joins( aLink.net, aLi, -1, nullptr );
        const int              E = (int) endNodes[aLink.net].size(), f = firstLink[aLink.net];

        aFrom.clear();
        aTo.clear();

        if( up[aLink.a] == up[aLink.b] )
            return false;

        for( int e = 0; e < E; ++e )
        {
            std::vector<uint32_t>* side = up[e] == up[aLink.a] ? &aFrom : up[e] == up[aLink.b] ? &aTo : nullptr;

            if( side )
                side->insert( side->end(), endNodes[aLink.net][e].begin(), endNodes[aLink.net][e].end() );
        }

        for( int q = f; q < endLink[aLink.net]; ++q )
        {
            const int              r = up[E + q - f];
            std::vector<uint32_t>* side = q == aLi ? nullptr : r == up[aLink.a] ? &aFrom : r == up[aLink.b] ? &aTo : nullptr;

            if( side )
                side->insert( side->end(), out.links[q].nodes.begin(), out.links[q].nodes.end() );
        }

        return true;
    };

    // the moves tried for a link through conflicts aAt its node indices aAt
    auto candidatesOf = [&]( GRID_CAPACITY::LINK& aLink, const std::vector<int>& aAt )
    {
        std::vector<std::vector<uint32_t>> cands;

        for( int k : aAt )
        {
            windows( aLink, k,
                     [&]( int i, int j, int m )
                     {
                         std::vector<uint32_t> c;

                         if( hop( aLink, i, j, m, &c ) == 0 && c != aLink.nodes
                             && std::find( cands.begin(), cands.end(), c ) == cands.end() )
                         {
                             cands.push_back( std::move( c ) );
                         }
                     } );
        }

        // detours round each conflict: the route one, two and three nodes each way of it
        for( int k : aAt )
        {
            for( int w = 1; w <= HOP; ++w )
            {
                const int i = std::max( 0, k - w ), j = std::min( (int) aLink.nodes.size() - 1, k + w );
                std::vector<uint32_t> c;

                if( detour( aLink, i, j, k, true, &c ) && std::find( cands.begin(), cands.end(), c ) == cands.end() )
                    cands.push_back( std::move( c ) );
            }
        }

        if( aLink.a >= 0 )
        {
            apply( aLink, -1.0f );

            // the aLink routed afresh end to end and joined afresh from any node of its net's part on one
            // side to any of the other; each also with its conflict tiles closed: the search prices a
            // crossing only within a tile, not two passes swapping sides along a shared stretch
            std::vector<uint32_t> from, to;
            const bool            apart = partsApart( aLink, (int) ( &aLink - out.links.data() ), from, to );
            std::vector<uint8_t>  closed( N, 0 );

            for( int k : aAt )
                closed[aLink.nodes[k]] = 1;

            for( const std::vector<uint8_t>* shut : { (const std::vector<uint8_t>*) nullptr, (const std::vector<uint8_t>*) &closed } )
            {
                for( bool rejoin : { false, true } )
                {
                    if( rejoin && !apart )
                        continue;

                    GRID_CAPACITY::LINK fresh = aLink;
                    route( fresh, rejoin ? &from : nullptr, rejoin ? &to : nullptr, shut );

                    if( !fresh.nodes.empty() && fresh.nodes != aLink.nodes
                        && std::find( cands.begin(), cands.end(), fresh.nodes ) == cands.end() )
                    {
                        cands.push_back( std::move( fresh.nodes ) );
                    }
                }
            }

            apply( aLink, 1.0f );
        }

        return cands;
    };

    // two moves at once: a link through a conflict takes one of its three least worsening moves (it may only move
    // the conflict onto another net's links), then a link near its new route through a conflict takes its best;
    // both kept when together they lower the total
    auto pairMove = [&]()
    {
        const std::vector<uint8_t> hot = hotNodes();
        std::vector<uint8_t>       seen( out.links.size(), 0 );

        auto conflictsOf = [&]( const GRID_CAPACITY::LINK& aLink, const std::vector<uint8_t>& aHot )
        {
            std::vector<int> at;

            for( int k = 0; k < (int) aLink.nodes.size() && at.size() < 6; ++k )
            {
                if( aHot[aLink.nodes[k]] )
                    at.push_back( k );
            }

            return at;
        };

        for( GRID_CAPACITY::LINK& link : out.links )
        {
            const std::vector<int> at = conflictsOf( link, hot );

            if( at.empty() )
                continue;

            const int                          li = (int) ( &link - out.links.data() );
            const size_t                       partsNow = link.a >= 0 ? parts( link.net, joins( link.net, -1, -1, nullptr ) ) : 0;
            std::vector<std::vector<uint32_t>> cands = candidatesOf( link, at );
            std::vector<std::pair<double, int>> firsts;

            for( int ci = 0; ci < (int) cands.size(); ++ci )
            {
                if( link.a < 0 || parts( link.net, joins( link.net, -1, li, &cands[ci] ) ) <= partsNow )
                    firsts.emplace_back( delta( link, cands[ci] ), ci );
            }

            std::sort( firsts.begin(), firsts.end() );
            firsts.resize( std::min<size_t>( firsts.size(), 3 ) );

            for( const auto& [v, ci] : firsts )
            {
                std::vector<uint32_t> old = link.nodes;
                adopt( link, std::vector<uint32_t>( cands[ci] ) );

                const std::vector<uint8_t> hot2 = hotNodes();
                std::vector<int>           nearSpot;

                for( uint32_t n : link.nodes )
                {
                    const int x = (int) ( n % tiles % tnx ), y = (int) ( n % tiles / tnx );

                    for( int dy = -2; dy <= 2; ++dy )
                    {
                        for( int dx = -2; dx <= 2; ++dx )
                        {
                            if( x + dx < 0 || x + dx >= tnx || y + dy < 0 || y + dy >= tny )
                                continue;

                            for( int oi : tileLinks[(size_t) ( ( y + dy ) * tnx + x + dx )] )
                            {
                                if( oi != li && !seen[oi] )
                                {
                                    seen[oi] = 1;
                                    nearSpot.push_back( oi );
                                }
                            }
                        }
                    }
                }

                std::sort( nearSpot.begin(), nearSpot.end() );

                for( int oi : nearSpot )
                    seen[oi] = 0;

                double                best = -v - 1e-3;
                int                   pickO = -1;
                std::vector<uint32_t> pick;

                for( int oi : nearSpot )
                {
                    GRID_CAPACITY::LINK&   o = out.links[oi];
                    const std::vector<int> oat = conflictsOf( o, hot2 );

                    if( oat.empty() )
                        continue;

                    const size_t oParts = o.a >= 0 ? parts( o.net, joins( o.net, -1, -1, nullptr ) ) : 0;

                    for( std::vector<uint32_t>& c : candidatesOf( o, oat ) )
                    {
                        const double w = delta( o, c );

                        if( w < best && ( o.a < 0 || parts( o.net, joins( o.net, -1, oi, &c ) ) <= oParts ) )
                        {
                            best = w;
                            pickO = oi;
                            pick = std::move( c );
                        }
                    }
                }

                if( pickO >= 0 )
                {
                    adopt( out.links[pickO], std::move( pick ) );
                    out.repairKept += 2;
                    return true;
                }

                adopt( link, std::move( old ) );
            }
        }

        return false;
    };

    const auto repairStart = CLOCK::now();

    if( aParams.capacityRepair )
    {
        for( int li = 0; li < (int) out.links.size(); ++li )
            enlist( li, true );

        for( int pass = 0; pass < 8 && total() > 0 && !( aParams.cancel && aParams.cancel->load() ); ++pass )
        {
            const std::vector<uint8_t> hot = hotNodes();
            bool                       kept = false;

            for( GRID_CAPACITY::LINK& link : out.links )
            {
                std::vector<int> at;

                for( int k = 0; k < (int) link.nodes.size() && at.size() < 6; ++k )
                {
                    if( hot[link.nodes[k]] )
                        at.push_back( k );
                }

                if( at.empty() )
                    continue;

                std::vector<std::vector<uint32_t>> cands = candidatesOf( link, at );
                const int                          li = (int) ( &link - out.links.data() );
                const size_t                       partsNow = link.a >= 0 ? parts( link.net, joins( link.net, -1, -1, nullptr ) ) : 0;

                double best = -1e-3;
                int    pick = -1;

                for( size_t ci = 0; ci < cands.size(); ++ci )
                {
                    const double v = delta( link, cands[ci] );

                    // a move never parts the net: other links may join this one's route
                    if( v < best && ( link.a < 0 || parts( link.net, joins( link.net, -1, li, &cands[ci] ) ) <= partsNow ) )
                    {
                        best = v;
                        pick = (int) ci;
                    }
                }

                if( pick >= 0 )
                {
                    adopt( link, std::move( cands[pick] ) );
                    kept = true;
                    out.repairKept++;
                }
            }

            if( !kept )
                kept = pairMove();

            if( !kept )
                break;
        }

        // a link's cost with no congestion, as the search counts it: steps, steps across a layer's direction, vias
        auto baseCost = [&]( const GRID_CAPACITY::LINK& aLink, const std::vector<uint32_t>& aNodes )
        {
            double sum = 0;

            for( size_t j = 1; j < aNodes.size(); ++j )
            {
                const uint32_t a = aNodes[j - 1], b = aNodes[j];
                const int      l = (int) ( a / tiles );

                if( l != (int) ( b / tiles ) )
                    sum += viaStep;
                else if( isEnd( aLink, a ) || isEnd( aLink, b ) || dirOf[l] == 0 || dirOf[l] == ( horizontal( a, b ) ? 1 : 2 ) )
                    sum += 1.0;
                else
                    sum += 1.6;
            }

            return sum;
        };

        // vias that buy nothing: a stretch between two vias put on the layer before or after it, kept when the
        // link costs less with no congestion and the total does not grow
        for( int pass = 0; pass < 4 && !( aParams.cancel && aParams.cancel->load() ); ++pass )
        {
            bool kept = false;

            for( GRID_CAPACITY::LINK& link : out.links )
            {
                for( int a = 1; a + 1 < (int) link.nodes.size(); ++a )
                {
                    const std::vector<uint32_t>& p = link.nodes;

                    if( p[a] / tiles == p[a - 1] / tiles )
                        continue;

                    int b = a;

                    while( b + 1 < (int) p.size() && p[b + 1] / tiles == p[a] / tiles )
                        b++;

                    if( b + 1 >= (int) p.size() )
                        break;

                    const double          before = baseCost( link, p ) - 1e-4;
                    std::vector<uint32_t> pick;

                    for( int m : { (int) ( p[a - 1] / tiles ), (int) ( p[b + 1] / tiles ) } )
                    {
                        std::vector<uint32_t> c;

                        if( !pick.empty() || hop( link, a, b, m, &c ) != 0 || baseCost( link, c ) >= before )
                            continue;

                        const int li = (int) ( &link - out.links.data() );

                        if( link.a >= 0
                            && parts( link.net, joins( link.net, -1, li, &c ) ) > parts( link.net, joins( link.net, -1, -1, nullptr ) ) )
                        {
                            continue;
                        }

                        if( delta( link, c ) <= 1e-6 )
                            pick = std::move( c );
                    }

                    if( pick.empty() )
                        continue;

                    adopt( link, std::move( pick ) );
                    kept = true;
                    out.viasDropped++;
                    a = 0;
                }
            }

            if( !kept )
                break;
        }
    }

    out.repairMs = std::chrono::duration<double, std::milli>( CLOCK::now() - repairStart ).count();

    // the state answered: use with the via load, crossing passes
    bestE = useE;
    bestS = useS;

    for( size_t i = 0; i < N; ++i )
    {
        bestE[i] += loadE( i );
        bestS[i] += loadS( i );
    }

    bestV = useV;
    bestH = thrH;
    bestVt = thrV;

    // why each crossing left stays: the most hopeful reason among the links there (1 a way round exists by room
    // yet makes new conflicts, 2 a way round needs a via where there is no via room, 3 walls on every way round)
    out.crossVerdict.assign( N, 0 );
    findCrossings( false );

    if( !given || aParams.capacityRepair )
    {
        for( const GRID_CAPACITY::LINK& link : out.links )
        {
            for( int k = 0; k < (int) link.nodes.size(); ++k )
            {
                const uint32_t n = link.nodes[k];

                if( crossAt[n] <= 0 )
                    continue;

                int why = 3;
                windows( link, k,
                         [&]( int i, int j, int m )
                         {
                             const int w = hop( link, i, j, m, nullptr );
                             why = std::min( why, w == 0 ? 1 : w );
                         } );

                for( int w = 1; w <= HOP && why > 1; ++w )
                {
                    const int i = std::max( 0, k - w ), j = std::min( (int) link.nodes.size() - 1, k + w );

                    if( detour( link, i, j, k, true, nullptr ) )
                        why = 1;
                    else if( detour( link, i, j, k, false, nullptr ) )
                        why = std::min( why, 2 );
                }

                // the link joined afresh by room, as a detour: inside the box of its tiles and two more round them,
                // never entering the nodes of the other nets through the crossing
                if( why > 1 && link.a >= 0 )
                {
                    std::vector<uint32_t> from, to;
                    const int             li = (int) ( &link - out.links.data() );

                    if( partsApart( link, li, from, to ) )
                    {
                        int x0 = tnx, y0 = tny, x1 = -1, y1 = -1;

                        for( uint32_t q : link.nodes )
                        {
                            const int x = (int) ( q % tiles % tnx ), y = (int) ( q % tiles / tnx );
                            x0 = std::min( x0, x - 2 );
                            x1 = std::max( x1, x + 2 );
                            y0 = std::min( y0, y - 2 );
                            y1 = std::max( y1, y + 2 );
                        }

                        std::vector<uint8_t> closed( N, 0 );

                        for( size_t q = 0; q < N; ++q )
                        {
                            const int x = (int) ( q % tiles % tnx ), y = (int) ( q % tiles / tnx );
                            closed[q] = x < x0 || x > x1 || y < y0 || y > y1;
                        }

                        closed[n] = 1;

                        for( const GRID_CAPACITY::LINK& o : out.links )
                        {
                            if( o.net != link.net && std::find( o.nodes.begin(), o.nodes.end(), n ) != o.nodes.end() )
                            {
                                for( uint32_t q : o.nodes )
                                    closed[q] = 1;
                            }
                        }
                        GRID_CAPACITY::LINK fresh = link;
                        route( fresh, &from, &to, &closed );

                        if( !fresh.nodes.empty() )
                            why = 1;
                    }
                }

                out.crossVerdict[n] = out.crossVerdict[n] == 0 ? (uint8_t) why : std::min( out.crossVerdict[n], (uint8_t) why );
            }
        }
    }

    useE = bestE;
    useS = bestS;
    std::fill( loadValid.begin(), loadValid.end(), 0 );
    markOwners();

    for( size_t i = 0; i < N; ++i )
    {
        out.capE[i] = roomE( i );
        out.capS[i] = roomS( i );
    }

    for( size_t t = 0; t < tiles; ++t )
        out.viaCap[t] = roomV( t );

    out.useE = std::move( bestE );
    out.useS = std::move( bestS );
    out.viaUse = std::move( bestV );
    out.crossH = std::move( bestH );
    out.crossV = std::move( bestVt );
    findCrossings( true );
    out.crossings = crossAt;
    out.netsE.assign( N, {} );
    out.netsS.assign( N, {} );
    out.netsVia.assign( tiles, {} );
    out.netsCross = crossNets;

    auto note = [&]( GRID_CAPACITY::LINK& aLink, std::vector<int>& aAt )
    {
        const int code = world.nets[aLink.net].code;
        aLink.over = true;

        if( std::find( aAt.begin(), aAt.end(), code ) == aAt.end() )
            aAt.push_back( code );
    };

    for( GRID_CAPACITY::LINK& link : out.links )
    {
        const std::vector<uint32_t>& p = link.nodes;

        for( size_t j = 1; j < p.size(); ++j )
        {
            const uint32_t a = p[j - 1], b = p[j], lo = std::min( a, b );

            if( a / tiles != b / tiles )
            {
                if( out.viaUse[a % tiles] > out.viaCap[a % tiles] )
                    note( link, out.netsVia[a % tiles] );
            }
            else if( endStep( link, j ) )
                continue;
            else if( horizontal( a, b ) ? out.useE[lo] > out.capE[lo] + OVER : out.useS[lo] > out.capS[lo] + OVER )
                note( link, horizontal( a, b ) ? out.netsE[lo] : out.netsS[lo] );
        }

    }

    out.routeMs = std::chrono::duration<double, std::milli>( CLOCK::now() - started ).count() - out.buildMs;
    return out;
}
} // namespace


GRID_CAPACITY GridCapacity( BOARD* aBoard, const std::vector<GRID_NET>& aNets, const GRID_PARAMS& aParams, int aTileSize,
                            int aRounds, int aViaCost )
{
    const auto started = CLOCK::now();

    if( aNets.empty() || aParams.layers.empty() )
    {
        GRID_CAPACITY out;
        out.error = "no nets or no routing layers";
        return out;
    }

    WORLD world;
    buildWorld( aBoard, aNets, aParams, world );
    const int T = std::max( 2, (int) std::lround( (double) aTileSize / world.grid.cell ) );
    return capacityOn( world, aParams, T, aRounds, aViaCost, started );
}
