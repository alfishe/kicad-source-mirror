/// @file methods_pcb_render.cpp
/// @brief kicadopenapi board rendering: pcb_render (layers plotted to PNG) and pcb_render_3d (the 3D
/// raytracer).  Both run KiCad's own jobs — the code behind `kicad-cli pcb export png` and
/// `kicad-cli pcb render` — on the live board (unsaved edits included) through
/// PCBNEW_JOBS_HANDLER::SetBoardOverride, in the GUI and headless.  Over MCP the result is an
/// image.
#include "kopenapi_pcb.h"

#include <api/pcb_context.h>
#include <board.h>
#include <board_design_settings.h>
#include <connectivity/connectivity_data.h>
#include <ratsnest/ratsnest_data.h>
#include <footprint.h>
#include <pcb_track.h>
#include <page_info.h>
#include <zone.h>
#include <lset.h>
#include <jobs/job_export_pcb_png.h>
#include <jobs/job_pcb_render.h>
#include <kicadopenapi_image.h>
#include <kicadopenapi_util.h>
#include <pad.h>
#include <pcbnew_settings.h>
#include <settings/color_settings.h>
#include <settings/settings_manager.h>
#include <string_utils.h>
#include <kiway.h>
#include <pcbnew_jobs_handler.h>
#include <reporter.h>

#include <wx/filename.h>
#include <wx/image.h>

#include <algorithm>
#include <climits>
#include <cstdlib>
#include <cmath>
#include <functional>
#include <limits>
#include <map>
#include <optional>
#include <set>


namespace
{

/// @brief Board jobs on the live board for the duration of a call
struct BOARD_OVERRIDE
{
    explicit BOARD_OVERRIDE( BOARD* aBoard ) { PCBNEW_JOBS_HANDLER::SetBoardOverride( aBoard ); }
    ~BOARD_OVERRIDE() { PCBNEW_JOBS_HANDLER::SetBoardOverride( nullptr ); }
};


/// @brief The plot page as a window on the board for the duration of a call: the plotter's image
/// covers this box only, at any resolution (the drawing sheet is not drawn then)
struct PAGE_WINDOW
{
    PAGE_WINDOW( BOARD* aBoard, const BOX2I& aBox ) :
            board( aBoard ),
            page( aBoard->GetPageSettings() ),
            origin( aBoard->GetDesignSettings().GetAuxOrigin() )
    {
        PAGE_INFO window( PAGE_SIZE_TYPE::User );
        window.SetWidthMils( aBox.GetWidth() / pcbIUScale.IU_PER_MILS );
        window.SetHeightMils( aBox.GetHeight() / pcbIUScale.IU_PER_MILS );
        board->SetPageSettings( window );
        board->GetDesignSettings().SetAuxOrigin( aBox.GetOrigin() );
    }

    ~PAGE_WINDOW()
    {
        board->SetPageSettings( page );
        board->GetDesignSettings().SetAuxOrigin( origin );
    }

    BOARD*    board;
    PAGE_INFO page;
    VECTOR2I  origin;
};


/// @brief What one plotted image costs: the plotter draws into a surface of the window, the
/// image is read back and encoded
struct RENDER_COST
{
    int    width = 0;    ///< the plotter's surface, pixels
    int    height = 0;
    double megapixels = 0;
    double memoryMb = 0;
    double cpuS = 0;

    nlohmann::json Json() const
    {
        return { { "surface_px", { width, height } },
                 { "megapixels", std::round( megapixels * 10 ) / 10 },
                 { "memory_mb", std::lround( memoryMb ) },
                 { "cpu_s", std::round( cpuS * 10 ) / 10 },
                 { "cpu_reference", "one core of an Apple M1 Ultra; the wall time grows with the machine's load" } };
    }
};

// CPU seconds of one core of an M1 Ultra (TC-13, vme-wren): plotting, the image read back, cut and
// encoded; memory: the plotter's ARGB surface, then the image read back and its cut-out, 4 bytes a
// pixel each
constexpr double RENDER_BYTES_PER_PIXEL = 8.0;
constexpr double RENDER_S_PER_MEGAPIXEL = 0.06;
constexpr double RENDER_S_PER_KILO_ITEM = 0.002;
constexpr double RENDER_MAX_MEGAPIXELS = 64.0;
constexpr int    RENDER_MAX_SIDE = 32767;   // Cairo's image surface
constexpr int    RENDER_MAX_DPI = 25400;    // a micrometre a pixel


RENDER_COST renderCost( const BOARD* aBoard, const BOX2I& aWindow, int aDpi, int aLayers )
{
    const double inchIU = pcbIUScale.IU_PER_MILS * 1000.0;
    RENDER_COST  cost;

    cost.width = std::max( 1, KiROUND( aWindow.GetWidth() / inchIU * aDpi ) );
    cost.height = std::max( 1, KiROUND( aWindow.GetHeight() / inchIU * aDpi ) );
    cost.megapixels = (double) cost.width * cost.height / 1e6;

    const size_t items = aBoard->Tracks().size() + aBoard->Drawings().size() + aBoard->Zones().size()
                         + aBoard->Footprints().size() * 20;

    cost.memoryMb = cost.megapixels * RENDER_BYTES_PER_PIXEL;
    cost.cpuS = aLayers * ( cost.megapixels * RENDER_S_PER_MEGAPIXEL + items / 1000.0 * RENDER_S_PER_KILO_ITEM );
    return cost;
}


/// @brief A 422 for a render over the limits: what it would cost, and what fits
KOPENAPI_RESULT tooBig( const RENDER_COST& aCost, const BOX2I& aWindow, int aDpi )
{
    const double inchIU = pcbIUScale.IU_PER_MILS * 1000.0;
    const double wIn = aWindow.GetWidth() / inchIU;
    const double hIn = aWindow.GetHeight() / inchIU;
    const int    maxDpi = (int) std::min( { std::sqrt( RENDER_MAX_MEGAPIXELS * 1e6 / ( wIn * hIn ) ),
                                            RENDER_MAX_SIDE / wIn, RENDER_MAX_SIDE / hIn } );
    const double fitMm = std::sqrt( RENDER_MAX_MEGAPIXELS * 1e6 ) / aDpi * 25.4;

    KOPENAPI_RESULT result = KOPENAPI_RESULT::Error( 422, "the image would be too large: render a smaller region "
                                                          "or at a lower dpi (estimate: what it would cost)" );
    nlohmann::json& error = result.body["error"];
    error["estimate"] = aCost.Json();
    error["limits"] = { { "megapixels", RENDER_MAX_MEGAPIXELS }, { "side_px", RENDER_MAX_SIDE } };
    error["max_dpi_for_this_window"] = maxDpi;
    error["max_square_region_mm_at_this_dpi"] = std::round( std::min( fitMm, RENDER_MAX_SIDE * 25.4 / aDpi ) * 10 ) / 10;
    return result;
}


/// @brief The box of what these layers draw: items on other layers (a fab note, a part parked
/// off the board) do not widen the image
BOX2I drawnBox( const BOARD* aBoard, const LSET& aLayers )
{
    BOX2I box;

    auto take = [&]( BOARD_ITEM* aItem )
    {
        const EDA_TEXT* text = dynamic_cast<const EDA_TEXT*>( aItem );

        if( ( aItem->GetLayerSet() & aLayers ).any() && !( text && !text->IsVisible() ) )
            box.Merge( aItem->GetBoundingBox() );
    };

    for( BOARD_ITEM* item : aBoard->Drawings() )
        take( item );

    for( PCB_TRACK* track : aBoard->Tracks() )
        take( track );

    for( ZONE* zone : aBoard->Zones() )
        take( zone );

    for( FOOTPRINT* fp : aBoard->Footprints() )
        fp->RunOnChildren( [&]( BOARD_ITEM* aChild ) { take( aChild ); }, RECURSE_MODE::RECURSE );

    return box;
}


/// @brief Layers named in a comma-separated list (unknown names left to the plot job)
LSET layersOf( const std::string& aList )
{
    LSET     set;
    wxString rest = wxString::FromUTF8( aList );

    while( !rest.IsEmpty() )
    {
        const int id = LSET::NameToLayer( rest.BeforeFirst( ',' ).Trim().Trim( false ) );

        if( id >= 0 )
            set.set( id );

        rest = rest.AfterFirst( ',' );
    }

    return set;
}


wxString tempPng()
{
    wxFileName fn( wxFileName::CreateTempFileName( wxS( "kopenapi-pcb" ) ) );
    wxRemoveFile( fn.GetFullPath() );
    fn.SetExt( wxS( "png" ) );
    return fn.GetFullPath();
}


KOPENAPI_RESULT readImage( const wxString& aFile, int aStatus, const wxString& aMessages, bool aCrop, int aMargin,
                           wxImage& aImage )
{
    if( !wxImage::FindHandler( wxBITMAP_TYPE_PNG ) )
        wxImage::AddHandler( new wxPNGHandler );

    const bool ok = aStatus == 0 && wxFileName::FileExists( aFile ) && aImage.LoadFile( aFile, wxBITMAP_TYPE_PNG );
    wxRemoveFile( aFile );

    if( !ok )
        return KOPENAPI_RESULT::Error( 500, "KiCad's job failed: " + aMessages.ToStdString( wxConvUTF8 ) );

    if( aCrop )
        aImage = KopenapiCropToContent( aImage, aMargin );

    return KOPENAPI_RESULT::Ok( nlohmann::json::object() );
}

} // namespace


/// @brief Draws the board's open connections (ratsnest) over a render whose top-left pixel is
/// aWindow's origin; returns how many were drawn
static int drawRatsnest( BOARD* aBoard, wxImage& aImage, const BOX2I& aWindow, double aPxPerIU, bool aMirror,
                  bool aBlackAndWhite, int aDpi )
{
    aBoard->BuildConnectivity();
    std::shared_ptr<CONNECTIVITY_DATA> connectivity = aBoard->GetConnectivity();
    connectivity->RecalculateRatsnest();

    const int           radius = std::max( 1, aDpi / 150 );
    const unsigned char r = aBlackAndWhite ? 0 : 245, g = aBlackAndWhite ? 0 : 255, b = aBlackAndWhite ? 0 : 213;
    const int           w = aImage.GetWidth(), h = aImage.GetHeight();
    unsigned char*      px = aImage.GetData();

    auto toPx = [&]( const VECTOR2I& aAt )
    {
        const double x = aMirror ? aWindow.GetRight() - aAt.x : aAt.x - aWindow.GetLeft();
        return VECTOR2D( x * aPxPerIU, ( aAt.y - aWindow.GetTop() ) * aPxPerIU );
    };

    auto dot = [&]( const VECTOR2D& aAt )
    {
        const int cx = KiROUND( aAt.x ), cy = KiROUND( aAt.y );

        for( int y = std::max( 0, cy - radius ); y <= std::min( h - 1, cy + radius ); ++y )
        {
            for( int x = std::max( 0, cx - radius ); x <= std::min( w - 1, cx + radius ); ++x )
            {
                if( ( x - cx ) * ( x - cx ) + ( y - cy ) * ( y - cy ) > radius * radius )
                    continue;

                unsigned char* p = px + 3 * ( (size_t) y * w + x );
                p[0] = r;
                p[1] = g;
                p[2] = b;
            }
        }
    };

    int drawn = 0;

    // the codes have gaps after a netlist update: the highest one may lie past the number of nets
    for( const NETINFO_ITEM* net : aBoard->GetNetInfo() )
    {
        RN_NET* rn = net->GetNetCode() > 0 ? connectivity->GetRatsnestForNet( net->GetNetCode() ) : nullptr;

        if( !rn )
            continue;

        for( const CN_EDGE& edge : rn->GetEdges() )
        {
            if( !edge.GetSourceNode() || !edge.GetTargetNode() )
                continue;

            const VECTOR2D a = toPx( edge.GetSourcePos() ), c = toPx( edge.GetTargetPos() );
            const int      steps = std::max( 1, KiROUND( ( c - a ).EuclideanNorm() * 2 ) );

            for( int i = 0; i <= steps; ++i )
                dot( a + ( c - a ) * ( double( i ) / steps ) );

            drawn++;
        }
    }

    return drawn;
}


/// @brief Pixels covered by a polygon set (outlines with their holes, even-odd per polygon) are set
/// in aMask; aToPx maps board units to pixel coordinates
static void fillMask( const SHAPE_POLY_SET& aShape, std::vector<uint8_t>& aMask, int aW, int aH,
                      const std::function<VECTOR2D( const VECTOR2I& )>& aToPx )
{
    struct EDGE
    {
        double x0, y0, x1, y1;
    };

    for( int o = 0; o < aShape.OutlineCount(); ++o )
    {
        std::vector<EDGE> edges;
        double            top = std::numeric_limits<double>::max(), bottom = -top;

        for( int c = -1; c < aShape.HoleCount( o ); ++c )
        {
            const SHAPE_LINE_CHAIN& chain = c < 0 ? aShape.COutline( o ) : aShape.CHole( o, c );
            const int               n = chain.PointCount();

            for( int i = 0; i < n; ++i )
            {
                const VECTOR2D a = aToPx( chain.CPoint( i ) ), b = aToPx( chain.CPoint( ( i + 1 ) % n ) );

                if( a.y == b.y )
                    continue;

                edges.push_back( { a.x, a.y, b.x, b.y } );
                top = std::min( { top, a.y, b.y } );
                bottom = std::max( { bottom, a.y, b.y } );
            }
        }

        if( edges.empty() )
            continue;

        // rows by pixel centre; edges sorted by their upper end and swept
        std::sort( edges.begin(), edges.end(),
                   []( const EDGE& a, const EDGE& b ) { return std::min( a.y0, a.y1 ) < std::min( b.y0, b.y1 ); } );

        const int           y0 = std::max( 0, (int) std::floor( top ) ), y1 = std::min( aH - 1, (int) std::ceil( bottom ) );
        size_t              next = 0;
        std::vector<size_t> active;
        std::vector<double> xs;

        for( int y = y0; y <= y1; ++y )
        {
            const double cy = y + 0.5;

            while( next < edges.size() && std::min( edges[next].y0, edges[next].y1 ) <= cy )
                active.push_back( next++ );

            std::erase_if( active, [&]( size_t e ) { return std::max( edges[e].y0, edges[e].y1 ) <= cy; } );
            xs.clear();

            for( size_t e : active )
            {
                const EDGE& g = edges[e];

                if( std::min( g.y0, g.y1 ) <= cy && cy < std::max( g.y0, g.y1 ) )
                    xs.push_back( g.x0 + ( cy - g.y0 ) * ( g.x1 - g.x0 ) / ( g.y1 - g.y0 ) );
            }

            std::sort( xs.begin(), xs.end() );

            for( size_t k = 0; k + 1 < xs.size(); k += 2 )
            {
                const int xa = std::max( 0, (int) std::ceil( xs[k] - 0.5 ) );
                const int xb = std::min( aW - 1, (int) std::floor( xs[k + 1] - 0.5 ) );

                for( int x = xa; x <= xb; ++x )
                    aMask[(size_t) y * aW + x] = 1;
            }
        }
    }
}


/// @brief highlight_nets: the copper of these nets (tracks, vias, pads, zone fills on the drawn
/// copper layers) stays as drawn, the rest of the image fades toward the background by aDim.
/// Returns {nets, items}
static nlohmann::json highlightNets( BOARD* aBoard, const std::set<int>& aNets, const LSET& aLayers, wxImage& aImage,
                                     const BOX2I& aWindow, double aPxPerIU, bool aMirror, const KIGFX::COLOR4D& aBackground,
                                     double aDim )
{
    const int            w = aImage.GetWidth(), h = aImage.GetHeight();
    std::vector<uint8_t> mask( (size_t) w * h, 0 );
    const int            maxError = std::max( 1, KiROUND( 0.25 / aPxPerIU ) );
    BOX2I                window = aWindow;
    int                  items = 0;

    window.Inflate( maxError );

    auto toPx = [&]( const VECTOR2I& aAt )
    {
        const double x = aMirror ? aWindow.GetRight() - aAt.x : aAt.x - aWindow.GetLeft();
        return VECTOR2D( x * aPxPerIU, ( aAt.y - aWindow.GetTop() ) * aPxPerIU );
    };

    auto take = [&]( BOARD_ITEM* aItem )
    {
        if( !window.Intersects( aItem->GetBoundingBox() ) )
            return;

        bool counted = false;

        for( PCB_LAYER_ID layer : LSET( aItem->GetLayerSet() & aLayers & LSET::AllCuMask() ).Seq() )
        {
            SHAPE_POLY_SET poly;

            if( aItem->Type() == PCB_ZONE_T )
            {
                ZONE* zone = static_cast<ZONE*>( aItem );

                if( !zone->HasFilledPolysForLayer( layer ) )
                    continue;

                poly = *zone->GetFilledPolysList( layer );
            }
            else
            {
                aItem->TransformShapeToPolygon( poly, layer, 0, maxError, ERROR_OUTSIDE );
            }

            fillMask( poly, mask, w, h, toPx );
            counted = true;
        }

        items += counted ? 1 : 0;
    };

    for( PCB_TRACK* track : aBoard->Tracks() )
    {
        if( aNets.count( track->GetNetCode() ) )
            take( track );
    }

    for( FOOTPRINT* fp : aBoard->Footprints() )
    {
        for( PAD* pad : fp->Pads() )
        {
            if( aNets.count( pad->GetNetCode() ) )
                take( pad );
        }
    }

    for( ZONE* zone : aBoard->Zones() )
    {
        if( !zone->GetIsRuleArea() && aNets.count( zone->GetNetCode() ) )
            take( zone );
    }

    const double   keep = 1.0 - std::clamp( aDim, 0.0, 1.0 );
    const double   bg[3] = { aBackground.r * 255.0, aBackground.g * 255.0, aBackground.b * 255.0 };
    unsigned char* px = aImage.GetData();

    for( size_t i = 0; i < mask.size(); ++i )
    {
        if( mask[i] )
            continue;

        for( int c = 0; c < 3; ++c )
            px[3 * i + c] = (unsigned char) KiROUND( bg[c] + ( px[3 * i + c] - bg[c] ) * keep );
    }

    return { { "items", items } };
}


static KOPENAPI_RESULT h_pcb_render( KOPENAPI_CONTEXT& aCtx, const nlohmann::json& aArgs )
{
    std::shared_ptr<PCB_CONTEXT> context = KopenapiPcbContext( aCtx );

    if( !context )
        return KopenapiNoBoard();

    static const std::map<std::string, std::string> presets = {
        { "front", "F.Cu,F.Mask,F.SilkS,Edge.Cuts" },
        { "back", "B.Cu,B.Mask,B.SilkS,Edge.Cuts" },
        { "copper", "F.Cu,B.Cu,Edge.Cuts" },
        { "assembly", "F.Fab,F.SilkS,Edge.Cuts" } };

    // a preset, a comma list or an array of layer names (as the other methods take them)
    std::string layers = "front";

    if( aArgs.contains( "layers" ) && aArgs["layers"].is_array() )
    {
        layers.clear();

        for( const nlohmann::json& l : aArgs["layers"] )
        {
            if( !l.is_string() )
                return KOPENAPI_RESULT::Error( 400, "layers: a preset, \"F.Cu,B.Cu\" or [\"F.Cu\", \"B.Cu\"]" );

            layers += ( layers.empty() ? "" : "," ) + l.get<std::string>();
        }
    }
    else if( aArgs.contains( "layers" ) && aArgs["layers"].is_string() )
    {
        layers = aArgs["layers"].get<std::string>();
    }
    else if( aArgs.contains( "layers" ) && !aArgs["layers"].is_null() )
    {
        return KOPENAPI_RESULT::Error( 400, "layers: a preset, \"F.Cu,B.Cu\" or [\"F.Cu\", \"B.Cu\"]" );
    }

    if( auto preset = presets.find( layers ); preset != presets.end() )
        layers = preset->second;

    const int dpi = aArgs.value( "dpi", 150 );
    BOARD*    board = context->GetBoard();

    // highlight_nets: names or globs ("USB_*"); every one must match a net
    std::set<int>  highlight;
    nlohmann::json highlighted = nlohmann::json::array();
    const nlohmann::json highlightArg = aArgs.value( "highlight_nets", nlohmann::json() );

    if( !highlightArg.is_null() )
    {
        if( !highlightArg.is_array() && !highlightArg.is_string() )
            return KOPENAPI_RESULT::Error( 400, "highlight_nets: net names or globs, e.g. [\"GND\", \"USB_*\"]" );

        const nlohmann::json list = highlightArg.is_string() ? nlohmann::json::array( { highlightArg } ) : highlightArg;

        for( const nlohmann::json& n : list )
        {
            if( !n.is_string() )
                return KOPENAPI_RESULT::Error( 400, "highlight_nets: net names or globs, e.g. [\"GND\", \"USB_*\"]" );

            const std::string name = n.get<std::string>();
            bool              found = false;

            if( name.find_first_of( "*?{" ) != std::string::npos )
            {
                for( NETINFO_ITEM* net : board->GetNetInfo() )
                {
                    const std::string netName = UnescapeString( net->GetNetname() ).ToStdString( wxConvUTF8 );

                    if( net->GetNetCode() > 0 && KopenapiGlob( name, netName ) )
                    {
                        found = true;

                        if( highlight.insert( net->GetNetCode() ).second )
                            highlighted.push_back( netName );
                    }
                }
            }
            else if( NETINFO_ITEM* net = KopenapiFindNet( board, name ); net && net->GetNetCode() > 0 )
            {
                found = true;

                if( highlight.insert( net->GetNetCode() ).second )
                    highlighted.push_back( UnescapeString( net->GetNetname() ).ToStdString( wxConvUTF8 ) );
            }

            if( !found )
                return KopenapiNoSuchNet( board, name, "highlight_nets: " );
        }
    }

    const double dim = aArgs.value( "highlight_dim", 0.75 );

    if( dim < 0 || dim > 1 )
        return KOPENAPI_RESULT::Error( 400, "highlight_dim: 0 (no fading) to 1 (the rest is background)" );

    if( dpi < 30 || dpi > RENDER_MAX_DPI )
        return KOPENAPI_RESULT::Error( 400, "dpi: 30 to " + std::to_string( RENDER_MAX_DPI ) );

    // what is drawn: a region of the board, else the board with a margin, else (drawing sheet) the page
    const nlohmann::json region = aArgs.value( "region", nlohmann::json() );
    const bool           byRegion = region.is_array() && region.size() == 4
                                    && std::all_of( region.begin(), region.end(), []( const nlohmann::json& v ) { return v.is_number(); } );
    const bool           sheet = aArgs.value( "drawing_sheet", false );

    if( !region.is_null() && !byRegion )
        return KOPENAPI_RESULT::Error( 400, "region: [x0_mm, y0_mm, x1_mm, y1_mm]" );

    if( byRegion && sheet )
        return KOPENAPI_RESULT::Error( 400, "region draws no drawing sheet: drawing_sheet false" );

    BOX2I window;

    if( byRegion )
    {
        const VECTOR2I a( pcbIUScale.mmToIU( region[0].get<double>() ), pcbIUScale.mmToIU( region[1].get<double>() ) );
        const VECTOR2I b( pcbIUScale.mmToIU( region[2].get<double>() ), pcbIUScale.mmToIU( region[3].get<double>() ) );
        window = BOX2I( a, b - a );
        window.Normalize();

        if( window.GetWidth() <= 0 || window.GetHeight() <= 0 )
            return KOPENAPI_RESULT::Error( 400, "region: an empty box" );
    }
    else if( !sheet )
    {
        window = drawnBox( board, layersOf( layers ) );
        window.Inflate( pcbIUScale.mmToIU( 25.4 / 6 ) );   // the crop's margin (a sixth of an inch)
    }

    if( sheet || window.GetWidth() <= 0 || window.GetHeight() <= 0 )
    {
        const PAGE_INFO& page = board->GetPageSettings();
        window = BOX2I( VECTOR2I( 0, 0 ), VECTOR2I( page.GetWidthIU( pcbIUScale.IU_PER_MILS ),
                                                     page.GetHeightIU( pcbIUScale.IU_PER_MILS ) ) );
    }

    const RENDER_COST cost = renderCost( board, window, dpi, 1 );

    if( cost.megapixels > RENDER_MAX_MEGAPIXELS || cost.width > RENDER_MAX_SIDE || cost.height > RENDER_MAX_SIDE )
        return tooBig( cost, window, dpi );

    if( aArgs.value( "estimate_only", false ) )
        return KOPENAPI_RESULT::Ok( { { "estimate", cost.Json() }, { "dpi", dpi } } );

    JOB_EXPORT_PCB_PNG job;
    job.m_filename = board->GetFileName();
    job.m_genMode = JOB_EXPORT_PCB_PNG::GEN_MODE::SINGLE;
    job.m_dpi = dpi;
    job.m_antialias = true;
    job.m_useBackgroundColor = true;
    job.m_argLayers = wxString::FromUTF8( layers );
    job.m_plotDrawingSheet = aArgs.value( "drawing_sheet", false );
    job.m_blackAndWhite = aArgs.value( "black_and_white", false );
    job.m_mirror = aArgs.value( "mirror", false );
    job.m_checkZonesBeforePlot = false;

    if( aArgs.contains( "theme" ) )
        job.m_colorTheme = wxString::FromUTF8( aArgs["theme"].get<std::string>() );

    const wxString out = tempPng();
    job.SetConfiguredOutputPath( out );

    // zones: filled (as plotted), outline (each fill drawn as its edge: what is under a pour shows),
    // hidden; the fills are swapped for the render only and put back
    // (true / false as the other methods' flags: filled / hidden)
    const nlohmann::json zonesArg = aArgs.value( "zones", nlohmann::json( "filled" ) );
    const std::string    zoneMode = zonesArg.is_boolean() ? ( zonesArg.get<bool>() ? "filled" : "hidden" )
                                    : zonesArg.is_string() ? zonesArg.get<std::string>()
                                                           : std::string();

    if( zoneMode != "filled" && zoneMode != "outline" && zoneMode != "hidden" )
        return KOPENAPI_RESULT::Error( 400, "zones: filled, outline or hidden" );

    std::vector<std::tuple<ZONE*, PCB_LAYER_ID, SHAPE_POLY_SET>> saved;

    if( zoneMode != "filled" )
    {
        const int edge = std::max( pcbIUScale.mmToIU( 0.1 ), KiROUND( 2.0 * 25.4 / dpi * pcbIUScale.IU_PER_MM ) );

        for( ZONE* zone : board->Zones() )
        {
            for( PCB_LAYER_ID layer : zone->GetLayerSet().Seq() )
            {
                if( !zone->HasFilledPolysForLayer( layer ) )
                    continue;

                const SHAPE_POLY_SET fill = *zone->GetFilledPolysList( layer );
                SHAPE_POLY_SET       shown;

                if( zoneMode == "outline" )
                {
                    // fills are stored fractured (holes joined to the outline): deflate the real shape
                    SHAPE_POLY_SET whole = fill;
                    whole.Unfracture();
                    SHAPE_POLY_SET inner = whole;
                    inner.Deflate( edge, CORNER_STRATEGY::ROUND_ALL_CORNERS, ARC_HIGH_DEF );
                    shown = whole;
                    shown.BooleanSubtract( inner );
                    shown.Fracture();
                }

                saved.emplace_back( zone, layer, fill );
                zone->SetFilledPolysList( layer, shown );
            }
        }
    }

    WX_STRING_REPORTER reporter;
    int                status;

    {
        BOARD_OVERRIDE live( board );
        std::optional<PAGE_WINDOW> page;

        if( !sheet )
        {
            page.emplace( board, window );
            job.m_useDrillOrigin = true;
        }

        status = aCtx.kiway->ProcessJob( KIWAY::FACE_PCB, &job, &reporter );
    }

    for( auto& [zone, layer, fill] : saved )
        zone->SetFilledPolysList( layer, fill );

    wxImage         image;
    nlohmann::json  highlightInfo;
    KOPENAPI_RESULT read = readImage( out, status, reporter.GetMessages(), false, 0, image );

    if( read.status != 200 )
        return read;

    // the window is the image (rounded to whole pixels)
    const double pxPerIU = dpi / ( pcbIUScale.IU_PER_MILS * 1000.0 );
    wxRect       want( 0, 0, KiROUND( window.GetWidth() * pxPerIU ), KiROUND( window.GetHeight() * pxPerIU ) );
    want.Intersect( wxRect( 0, 0, image.GetWidth(), image.GetHeight() ) );

    if( !sheet && !want.IsEmpty() && want.GetSize() != image.GetSize() )
        image = image.GetSubImage( want );

    if( !highlight.empty() )
    {
        wxString theme = job.m_colorTheme;

        if( theme.IsEmpty() )
        {
            if( PCBNEW_SETTINGS* settings = GetAppSettings<PCBNEW_SETTINGS>( "pcbnew" ) )
                theme = settings->m_ColorTheme;
        }

        const KIGFX::COLOR4D background = job.m_blackAndWhite ? KIGFX::COLOR4D::WHITE
                                                              : ::GetColorSettings( theme )->GetColor( LAYER_PCB_BACKGROUND );
        nlohmann::json       info = highlightNets( board, highlight, layersOf( layers ), image, window, pxPerIU,
                                                   job.m_mirror, background, dim );
        info["nets"] = highlighted;
        info["dim"] = dim;
        highlightInfo = info;
    }

    int ratsnest = -1;

    if( aArgs.value( "ratsnest", false ) )
        ratsnest = drawRatsnest( board, image, window, pxPerIU, job.m_mirror, job.m_blackAndWhite, dpi );

    if( !byRegion && aArgs.value( "crop", true ) )
        image = KopenapiCropToContent( image, dpi / 6 );

    nlohmann::json result = KopenapiImageResult( image );
    result["layers"] = layers;
    result["dpi"] = dpi;
    result["estimate"] = cost.Json();

    if( ratsnest >= 0 )
        result["ratsnest_drawn"] = ratsnest;

    if( !highlightInfo.is_null() )
        result["highlighted"] = highlightInfo;

    if( byRegion )
        result["region_mm"] = region;

    return KOPENAPI_RESULT::Ok( result );
}


static KOPENAPI_RESULT h_pcb_render_3d( KOPENAPI_CONTEXT& aCtx, const nlohmann::json& aArgs )
{
    std::shared_ptr<PCB_CONTEXT> context = KopenapiPcbContext( aCtx );

    if( !context )
        return KopenapiNoBoard();

    static const std::map<std::string, JOB_PCB_RENDER::SIDE> sides = {
        { "top", JOB_PCB_RENDER::SIDE::TOP },     { "bottom", JOB_PCB_RENDER::SIDE::BOTTOM },
        { "left", JOB_PCB_RENDER::SIDE::LEFT },   { "right", JOB_PCB_RENDER::SIDE::RIGHT },
        { "front", JOB_PCB_RENDER::SIDE::FRONT }, { "back", JOB_PCB_RENDER::SIDE::BACK } };

    std::string sideName = aArgs.value( "side", std::string( "top" ) );
    const bool  iso = sideName == "iso";

    // "iso": the top view tilted and turned, the usual look at a populated board
    auto side = sides.find( iso ? std::string( "top" ) : sideName );

    if( side == sides.end() )
        return KOPENAPI_RESULT::Error( 400, "side must be top, bottom, left, right, front, back or iso" );

    BOARD*         board = context->GetBoard();
    JOB_PCB_RENDER job;
    job.m_filename = board->GetFileName();
    job.m_format = JOB_PCB_RENDER::FORMAT::PNG;
    job.m_quality = aArgs.value( "quality", std::string( "basic" ) ) == "high" ? JOB_PCB_RENDER::QUALITY::HIGH
                                                                             : JOB_PCB_RENDER::QUALITY::BASIC;
    job.m_bgStyle = JOB_PCB_RENDER::BG_STYLE::OPAQUE;
    job.m_width = std::clamp( aArgs.value( "width", 1600 ), 64, 6000 );
    job.m_height = std::clamp( aArgs.value( "height", 1000 ), 64, 6000 );
    job.m_side = side->second;
    job.m_zoom = std::clamp( aArgs.value( "zoom", 1.0 ), 0.1, 20.0 );
    job.m_perspective = aArgs.value( "perspective", false );   // like kicad-cli: tall parts do not fill the view
    job.m_floor = aArgs.value( "floor", false );

    if( iso )
        job.m_rotation = VECTOR3D( -45.0, 0.0, 45.0 );

    if( aArgs.contains( "rotate" ) && aArgs["rotate"].is_array() && aArgs["rotate"].size() == 3 )
        job.m_rotation = VECTOR3D( aArgs["rotate"][0].get<double>(), aArgs["rotate"][1].get<double>(), aArgs["rotate"][2].get<double>() );

    const wxString out = tempPng();
    job.SetConfiguredOutputPath( out );

    WX_STRING_REPORTER reporter;
    int                status;

    {
        BOARD_OVERRIDE live( board );
        status = aCtx.kiway->ProcessJob( KIWAY::FACE_PCB, &job, &reporter );
    }

    wxImage         image;
    KOPENAPI_RESULT read = readImage( out, status, reporter.GetMessages(), false, 0, image );

    if( read.status != 200 )
        return read;

    nlohmann::json result = KopenapiImageResult( image );
    result["side"] = sideName;
    return KOPENAPI_RESULT::Ok( result );
}


namespace
{

const char* layerKind( PCB_LAYER_ID aLayer, LAYER_T aType )
{
    if( IsCopperLayer( aLayer ) )
        return aType == LT_POWER ? "copper_plane" : "copper";

    switch( aLayer )
    {
    case F_Mask: case B_Mask:     return "solder_mask";
    case F_Paste: case B_Paste:   return "paste";
    case F_SilkS: case B_SilkS:   return "silkscreen";
    case F_Fab: case B_Fab:       return "fabrication";
    case F_CrtYd: case B_CrtYd:   return "courtyard";
    case F_Adhes: case B_Adhes:   return "adhesive";
    case Edge_Cuts:               return "board_outline";
    case Margin:                  return "margin";
    case Dwgs_User: case Cmts_User:
    case Eco1_User: case Eco2_User: return "drawing";
    default:                      return "user";
    }
}

} // namespace


static KOPENAPI_RESULT h_pcb_layer_list( KOPENAPI_CONTEXT& aCtx, const nlohmann::json& )
{
    std::shared_ptr<PCB_CONTEXT> context = KopenapiPcbContext( aCtx );

    if( !context )
        return KopenapiNoBoard();

    BOARD*         board = context->GetBoard();
    nlohmann::json layers = nlohmann::json::array();

    for( PCB_LAYER_ID layer : board->GetEnabledLayers().UIOrder() )
    {
        layers.push_back( { { "name", LSET::Name( layer ).ToStdString( wxConvUTF8 ) },
                            { "user_name", board->GetLayerName( layer ).ToStdString( wxConvUTF8 ) },
                            { "kind", layerKind( layer, board->GetLayerType( layer ) ) },
                            { "side", IsFrontLayer( layer ) ? "front" : IsBackLayer( layer ) ? "back" : "none" },
                            { "visible", board->IsLayerVisible( layer ) } } );
    }

    return KOPENAPI_RESULT::Ok( { { "copper_layers", board->GetCopperLayerCount() }, { "layers", layers } } );
}


static KOPENAPI_RESULT h_pcb_render_layers( KOPENAPI_CONTEXT& aCtx, const nlohmann::json& aArgs )
{
    std::shared_ptr<PCB_CONTEXT> context = KopenapiPcbContext( aCtx );

    if( !context )
        return KopenapiNoBoard();

    BOARD* board = context->GetBoard();

    // Which layers: names, or "all" / "copper" (enabled ones)
    std::vector<PCB_LAYER_ID> wanted;
    const nlohmann::json      spec = aArgs.value( "layers", nlohmann::json( "copper" ) );

    if( spec.is_string() && ( spec == "all" || spec == "copper" ) )
    {
        for( PCB_LAYER_ID layer : board->GetEnabledLayers().UIOrder() )
        {
            if( spec == "all" || IsCopperLayer( layer ) )
                wanted.push_back( layer );
        }
    }
    else if( spec.is_array() )
    {
        for( const nlohmann::json& name : spec )
        {
            wxString  layerName = name.is_string() ? wxString::FromUTF8( name.get<std::string>() ) : wxString();
            const int id = layerName.IsEmpty() ? -1 : LSET::NameToLayer( layerName );

            if( id < 0 || !board->IsLayerEnabled( (PCB_LAYER_ID) id ) )
                return KOPENAPI_RESULT::Error( 400, "unknown or disabled layer: " + name.dump() + " (see pcb_layer_list)" );

            wanted.push_back( (PCB_LAYER_ID) id );
        }
    }
    else
    {
        return KOPENAPI_RESULT::Error( 400, "layers: \"all\", \"copper\" or a list of layer names" );
    }

    if( wanted.empty() || wanted.size() > 64 )
        return KOPENAPI_RESULT::Error( 400, "no layers to render" );

    const int  dpi = std::clamp( aArgs.value( "dpi", 100 ), 30, 600 );
    const bool outline = aArgs.value( "outline", true );

    // what the layers draw with the crop's margin, not the page
    LSET drawn;

    for( PCB_LAYER_ID layer : wanted )
        drawn.set( layer );

    if( outline )
        drawn.set( Edge_Cuts );

    BOX2I window = drawnBox( board, drawn );
    window.Inflate( pcbIUScale.mmToIU( 25.4 / 6 ) );

    if( window.GetWidth() <= 0 || window.GetHeight() <= 0 )
    {
        const PAGE_INFO& page = board->GetPageSettings();
        window = BOX2I( VECTOR2I( 0, 0 ), VECTOR2I( page.GetWidthIU( pcbIUScale.IU_PER_MILS ),
                                                     page.GetHeightIU( pcbIUScale.IU_PER_MILS ) ) );
    }

    const RENDER_COST cost = renderCost( board, window, dpi, (int) wanted.size() );

    if( cost.width > RENDER_MAX_SIDE || cost.height > RENDER_MAX_SIDE
        || cost.megapixels * wanted.size() > RENDER_MAX_MEGAPIXELS * 4 )
    {
        return tooBig( cost, window, dpi );
    }

    if( aArgs.value( "estimate_only", false ) )
        return KOPENAPI_RESULT::Ok( { { "estimate", cost.Json() }, { "dpi", dpi } } );

    const double pxPerIU = dpi / ( pcbIUScale.IU_PER_MILS * 1000.0 );

    std::vector<wxImage>     images;
    std::vector<std::string> names;

    for( PCB_LAYER_ID layer : wanted )
    {
        JOB_EXPORT_PCB_PNG job;
        job.m_filename = board->GetFileName();
        job.m_genMode = JOB_EXPORT_PCB_PNG::GEN_MODE::SINGLE;
        job.m_dpi = dpi;
        job.m_antialias = true;
        job.m_useBackgroundColor = true;
        job.m_argLayers = LSET::Name( layer );

        if( outline && layer != Edge_Cuts )
            job.m_argCommonLayers = wxS( "Edge.Cuts" );

        job.m_plotDrawingSheet = false;
        job.m_checkZonesBeforePlot = false;

        const wxString out = tempPng();
        job.SetConfiguredOutputPath( out );

        WX_STRING_REPORTER reporter;
        int                status;

        {
            BOARD_OVERRIDE live( board );
            PAGE_WINDOW    page( board, window );
            job.m_useDrillOrigin = true;
            status = aCtx.kiway->ProcessJob( KIWAY::FACE_PCB, &job, &reporter );
        }

        wxImage         image;
        KOPENAPI_RESULT read = readImage( out, status, reporter.GetMessages(), false, 0, image );

        if( read.status != 200 )
            return read;

        wxRect want( 0, 0, KiROUND( window.GetWidth() * pxPerIU ), KiROUND( window.GetHeight() * pxPerIU ) );
        want.Intersect( wxRect( 0, 0, image.GetWidth(), image.GetHeight() ) );

        if( !want.IsEmpty() && want.GetSize() != image.GetSize() )
            image = image.GetSubImage( want );

        images.push_back( image );
        names.push_back( LSET::Name( layer ).ToStdString( wxConvUTF8 ) );
    }

    // One crop for all, so the images lie exactly on top of each other
    if( aArgs.value( "crop", true ) )
    {
        // Union of the content boxes of all layers
        int left = INT_MAX, top = INT_MAX, right = -1, bottom = -1;

        for( const wxImage& image : images )
        {
            const unsigned char* data = image.GetData();
            const int            w = image.GetWidth(), h = image.GetHeight();

            for( int y = 0; y < h; ++y )
            {
                for( int x = 0; x < w; ++x )
                {
                    const unsigned char* px = data + 3 * ( (size_t) y * w + x );

                    if( std::abs( px[0] - data[0] ) + std::abs( px[1] - data[1] ) + std::abs( px[2] - data[2] ) > 24 )
                    {
                        left = std::min( left, x );
                        right = std::max( right, x );
                        top = std::min( top, y );
                        bottom = std::max( bottom, y );
                    }
                }
            }
        }

        if( right >= 0 )
        {
            const int margin = dpi / 6;
            left = std::max( 0, left - margin );
            top = std::max( 0, top - margin );
            right = std::min( images.front().GetWidth() - 1, right + margin );
            bottom = std::min( images.front().GetHeight() - 1, bottom + margin );

            for( wxImage& image : images )
                image = image.GetSubImage( wxRect( left, top, right - left + 1, bottom - top + 1 ) );
        }
    }

    nlohmann::json items = nlohmann::json::array();

    for( size_t i = 0; i < images.size(); ++i )
    {
        nlohmann::json item = KopenapiImageResult( images[i] );
        item["layer"] = names[i];
        items.push_back( std::move( item ) );
    }

    return KOPENAPI_RESULT::Ok( { { "dpi", dpi }, { "outline", outline }, { "images", items }, { "estimate", cost.Json() } } );
}


KOPENAPI_REGISTER( "pcb_layer_list",
                   "List the board's enabled layers in display order: KiCad name (F.Cu), user name, kind "
                   "(copper / solder_mask / silkscreen / board_outline / courtyard / fabrication / ...), side, "
                   "visibility; copper layer count",
                   R"json({"type":"object","properties":{}})json"_json, false, h_pcb_layer_list );

KOPENAPI_REGISTER( "pcb_render_layers",
                   "Render board layers one by one to PNG images (one image per layer, the board outline "
                   "drawn on each for orientation, all cropped alike so they overlay exactly): \"copper\", "
                   "\"all\" or a list of layer names from pcb_layer_list; unsaved edits included; over MCP "
                   "several images",
                   R"json({"type":"object","properties":{
                        "layers":{"description":"\"copper\" (default), \"all\" or [\"F.Cu\",\"In1.Cu\",...]"},
                        "dpi":{"type":"integer","default":100,"minimum":30,"maximum":600},
                        "outline":{"type":"boolean","default":true},
                        "crop":{"type":"boolean","default":true},
                        "estimate_only":{"type":"boolean","default":false,"description":"render nothing: the surface, memory and CPU it would take"}}})json"_json,
                   false, h_pcb_render_layers, 600 );

KOPENAPI_REGISTER( "pcb_render",
                   "Render the open board (unsaved edits included) to a PNG image with KiCad's own plotter, "
                   "like `kicad-cli pcb export png`: layers as a list (F.Cu,F.SilkS,Edge.Cuts...) or a preset "
                   "(front, back, copper, assembly), the ratsnest over it on request, nets highlighted (highlight_nets: the "
                   "rest dimmed); the whole board cropped to the drawing, or a region drawn "
                   "alone at a high dpi for detail; an image over 64 megapixels is refused (422) with what it "
                   "would cost (memory, CPU) and the dpi / region that fit; GUI and headless; over MCP an image",
                   R"json({"type":"object","properties":{
                        "layers":{"type":["string","array"],"items":{"type":"string"},"default":"front","description":"preset front/back/copper/assembly, a comma list \"F.Cu,B.Cu\" or an array [\"F.Cu\", \"B.Cu\"]"},
                        "dpi":{"type":"integer","default":150,"minimum":30,"maximum":25400,"description":"the whole board: keep it low (150); a region: as high as the detail needs (only the region is drawn)"},
                        "crop":{"type":"boolean","default":true},
                        "region":{"type":"array","items":{"type":"number"},"description":"[x0_mm, y0_mm, x1_mm, y1_mm]: only this part of the board is drawn (memory and time follow the region's size at this dpi)"},
                        "estimate_only":{"type":"boolean","default":false,"description":"render nothing: the surface, memory and CPU it would take"},
                        "drawing_sheet":{"type":"boolean","default":false,"description":"the whole page with its drawing sheet (not with region)"},
                        "mirror":{"type":"boolean","default":false},
                        "black_and_white":{"type":"boolean","default":false},
                        "theme":{"type":"string"},
                        "zones":{"type":["string","boolean"],"enum":["filled","outline","hidden",true,false],"default":"filled","description":"outline: each pour drawn as its edge (the tracks and pads under it show); hidden: no pours; true / false: filled / hidden"},
                        "ratsnest":{"type":"boolean","default":false,"description":"draw the open connections (ratsnest) over the image; the answer counts them (ratsnest_drawn)"},
                        "highlight_nets":{"type":["string","array"],"items":{"type":"string"},"description":"net names or globs (\"USB_*\", \"{GND,+3V3}\"): their copper on the drawn copper layers (tracks, vias, pads, pours) stays as drawn, everything else fades toward the background; the answer's highlighted {nets, items, dim}; a name matching no net is a 404 with did_you_mean"},
                        "highlight_dim":{"type":"number","default":0.75,"minimum":0,"maximum":1,"description":"how far the rest fades: 0 not at all, 1 to the background"}}})json"_json,
                   false, h_pcb_render, 300 );

KOPENAPI_REGISTER( "pcb_render_3d",
                   "Render the open board in 3D (raytraced, with component models), like `kicad-cli pcb "
                   "render`: side top/bottom/left/right/front/back or iso (tilted), size, zoom, rotation, perspective, "
                   "quality basic/high; unsaved edits included; GUI and headless; over MCP an image",
                   R"json({"type":"object","properties":{
                        "side":{"type":"string","enum":["top","bottom","left","right","front","back","iso"],"default":"top"},
                        "width":{"type":"integer","default":1600},"height":{"type":"integer","default":1000},
                        "zoom":{"type":"number","default":1.0},
                        "rotate":{"type":"array","items":{"type":"number"},"description":"[x, y, z] degrees"},
                        "perspective":{"type":"boolean","default":false},
                        "floor":{"type":"boolean","default":false},
                        "quality":{"type":"string","enum":["basic","high"],"default":"basic"}}})json"_json,
                   false, h_pcb_render_3d, 600 );

KOPENAPI_MARK_CONCURRENT_READS( "pcb_layer_list" );
