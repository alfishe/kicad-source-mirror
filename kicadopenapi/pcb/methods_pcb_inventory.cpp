/// @file methods_pcb_inventory.cpp
/// @brief kicadopenapi PCB inventories and cards (docs/api/design-analysis-api.md §3–§4):
/// pcb_footprint_list, pcb_net_list, pcb_net_get, pcb_footprint_get.
///
/// All values in mm (KiCad coordinates: origin top-left, y grows downwards).  Lists are
/// filtered and paginated; cards carry facts, plus heuristic `inferred` data with its basis.
#include "kopenapi_pcb.h"

#include <api/pcb_context.h>
#include <base_units.h>
#include <board.h>
#include <board_design_settings.h>
#include <connectivity/connectivity_algo.h>
#include <connectivity/connectivity_data.h>
#include <footprint.h>
#include <kicadopenapi_registry.h>
#include <kicadopenapi_util.h>
#include <model_thread.h>
#include <netclass.h>
#include <netinfo.h>
#include <pad.h>
#include <pcb_field.h>
#include <pcb_track.h>
#include <ratsnest/ratsnest_data.h>
#include <string_utils.h>
#include <zone.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <optional>
#include <set>


static double mm( double aIU )
{
    return std::round( aIU / pcbIUScale.IU_PER_MM * 1e6 ) / 1e6;
}


static std::string str( const wxString& aText )
{
    return aText.ToStdString( wxConvUTF8 );
}


/// @brief Net names are stored escaped ("RESET{slash}"); agents see and type them unescaped
static std::string netName( const wxString& aName )
{
    return str( UnescapeString( aName ) );
}


NETINFO_ITEM* KopenapiFindNet( BOARD* aBoard, const std::string& aName )
{
    const wxString name = wxString::FromUTF8( aName );

    if( NETINFO_ITEM* net = aBoard->FindNet( EscapeString( name, CTX_NETNAME ) ) )
        return net;

    return aBoard->FindNet( name );
}


nlohmann::json KopenapiNetNames( BOARD* aBoard, const nlohmann::json& aNets )
{
    if( !aNets.is_array() )
        return aNets;

    nlohmann::json        out = nlohmann::json::array();
    std::set<std::string> seen;

    for( const nlohmann::json& n : aNets )
    {
        const std::string name = n.is_string() ? n.get<std::string>() : std::string();

        if( name.find_first_of( "*?{" ) == std::string::npos || KopenapiFindNet( aBoard, name ) )
        {
            if( !n.is_string() || seen.insert( name ).second )
                out.push_back( n );

            continue;
        }

        bool matched = false;

        for( NETINFO_ITEM* net : aBoard->GetNetInfo() )
        {
            const std::string candidate = netName( net->GetNetname() );

            if( net->GetNetCode() <= 0 || !KopenapiGlob( name, candidate ) )
                continue;

            matched = true;

            if( seen.insert( candidate ).second )
                out.push_back( candidate );
        }

        if( !matched )
            out.push_back( n );
    }

    return out;
}


std::vector<std::string> KopenapiNetSuggestions( BOARD* aBoard, const std::string& aName )
{
    std::vector<std::string> names;

    for( NETINFO_ITEM* net : aBoard->GetNetInfo() )
    {
        if( net->GetNetCode() > 0 )
            names.push_back( std::string( UnescapeString( net->GetNetname() ).ToUTF8() ) );
    }

    return KopenapiDidYouMean( names, aName );
}


int KopenapiPadSide( const PAD* aPad )
{
    const FOOTPRINT* fp = aPad->GetParentFootprint();
    BOX2I            box = aPad->GetBoundingBox();

    if( fp )
    {
        for( const PAD* p : fp->Pads() )
        {
            if( ( p->GetLayerSet() & LSET::AllCuMask() ).any() )
                box.Merge( p->GetBoundingBox() );
        }
    }

    const VECTOR2I d = aPad->GetPosition() - box.Centre();
    const double   hw = std::max( 1.0, box.GetWidth() / 2.0 ), hh = std::max( 1.0, box.GetHeight() / 2.0 );
    const BOX2I    land = aPad->GetBoundingBox();

    if( land.GetWidth() > 1.2 * land.GetHeight() && std::abs( d.x ) > hw / 2 )
        return d.x > 0 ? 1 : 3;

    if( land.GetHeight() > 1.2 * land.GetWidth() && std::abs( d.y ) > hh / 2 )
        return d.y > 0 ? 2 : 0;

    // one row of pads (a pin header, a card edge's fingers): the pin leaves across the row, into the board
    static const std::deque<PAD*> NO_PADS;
    const BOARD*                  board = fp ? fp->GetBoard() : nullptr;
    int                           copper = 0;
    int64_t                       padMax = 0;

    for( const PAD* p : fp ? fp->Pads() : NO_PADS )
    {
        if( board && ( p->GetLayerSet() & LSET::AllCuMask() ).any() )
        {
            ++copper;
            padMax = std::max<int64_t>( { padMax, p->GetBoundingBox().GetWidth(), p->GetBoundingBox().GetHeight() } );
        }
    }

    if( copper >= 3 )
    {
        const VECTOR2I inside = board->GetBoardEdgesBoundingBox().Centre() - aPad->GetPosition();

        if( box.GetHeight() < 1.5 * padMax && box.GetWidth() > box.GetHeight() )
            return inside.y > 0 ? 2 : 0;

        if( box.GetWidth() < 1.5 * padMax && box.GetHeight() > box.GetWidth() )
            return inside.x > 0 ? 1 : 3;
    }

    if( std::abs( d.x ) / hw >= std::abs( d.y ) / hh )
        return d.x > 0 ? 1 : 3;

    return d.y > 0 ? 2 : 0;
}


bool KopenapiPadNeighbours( const PAD* aA, const PAD* aB )
{
    return aA != aB && ( aA->GetLayerSet() & aB->GetLayerSet() & LSET::AllCuMask() ).any() && aA->GetPosition() != aB->GetPosition();
}


KOPENAPI_RESULT KopenapiNoSuchNet( BOARD* aBoard, const std::string& aName, const std::string& aWhat )
{
    const std::vector<std::string> close = KopenapiNetSuggestions( aBoard, aName );
    std::string                    message = aWhat + "no net '" + aName + "' on the board";

    if( !close.empty() )
        message += "; did you mean '" + close.front() + "'?";
    else
        message += " (pcb_net_list)";

    KOPENAPI_RESULT result = KOPENAPI_RESULT::Error( 404, message );
    result.body["error"]["net"] = aName;
    result.body["error"]["did_you_mean"] = close;
    return result;
}


static const char* footprintType( const FOOTPRINT* aFp )
{
    if( aFp->GetAttributes() & FP_THROUGH_HOLE )
        return "tht";

    if( aFp->GetAttributes() & FP_SMD )
        return "smd";

    return "unspecified";
}


static const char* padAttribute( const PAD* aPad )
{
    switch( aPad->GetAttribute() )
    {
    case PAD_ATTRIB::PTH:  return "pth";
    case PAD_ATTRIB::SMD:  return "smd";
    case PAD_ATTRIB::CONN: return "connector";
    case PAD_ATTRIB::NPTH: return "npth";
    default:               return "unknown";
    }
}


static nlohmann::json naturalSorted( const std::set<std::string>& aItems )
{
    std::vector<std::string> v( aItems.begin(), aItems.end() );
    std::sort( v.begin(), v.end(), KopenapiNaturalLess );
    return v;
}


static std::string upper( std::string aText )
{
    for( char& c : aText )
        c = static_cast<char>( std::toupper( static_cast<unsigned char>( c ) ) );

    return aText;
}


/// @brief Per-net aggregates computed in one pass over the board
struct NET_INFO_AGG
{
    double                         length = 0.0;
    std::map<std::string, double>  lengthByLayer;
    int                            segments = 0;
    int                            vias = 0;
    int                            pads = 0;
    std::set<std::string>          footprints;
    std::vector<const ZONE*>       zones;
};


static std::map<int, NET_INFO_AGG> aggregate( BOARD* aBoard )
{
    std::map<int, NET_INFO_AGG> agg;

    for( PCB_TRACK* track : aBoard->Tracks() )
    {
        NET_INFO_AGG& a = agg[track->GetNetCode()];

        if( track->Type() == PCB_VIA_T )
        {
            a.vias++;
            continue;
        }

        a.segments++;
        a.length += track->GetLength();
        a.lengthByLayer[str( aBoard->GetLayerName( track->GetLayer() ) )] += track->GetLength();
    }

    for( FOOTPRINT* fp : aBoard->Footprints() )
    {
        for( PAD* pad : fp->Pads() )
        {
            NET_INFO_AGG& a = agg[pad->GetNetCode()];
            a.pads++;
            a.footprints.insert( str( fp->GetReference() ) );
        }
    }

    for( ZONE* zone : aBoard->Zones() )
    {
        if( !zone->GetIsRuleArea() )
            agg[zone->GetNetCode()].zones.push_back( zone );
    }

    return agg;
}


std::string KopenapiZoneFillState( BOARD* aBoard, nlohmann::json* aStale )
{
    bool any = false, unfilled = false, stale = false;

    auto visit = [&]( ZONE* aZone )
    {
        if( aZone->GetIsRuleArea() || aZone->IsTeardropArea() || !aZone->IsOnCopperLayer() )
            return;

        any = true;
        const bool none = !aZone->IsFilled();
        const bool old = aZone->NeedRefill();
        unfilled |= none;
        stale |= old;

        if( aStale && ( none || old ) )
        {
            aStale->push_back( { { "uuid", aZone->m_Uuid.AsStdString() },
                                 { "name", aZone->GetZoneName().ToStdString( wxConvUTF8 ) },
                                 { "net", UnescapeString( aZone->GetNetname() ).ToStdString( wxConvUTF8 ) },
                                 { "state", none ? "unfilled" : "stale" } } );
        }
    };

    for( ZONE* zone : aBoard->Zones() )
        visit( zone );

    for( FOOTPRINT* fp : aBoard->Footprints() )
    {
        for( ZONE* zone : fp->Zones() )
            visit( zone );
    }

    return !any ? "none" : unfilled ? "unfilled" : stale ? "stale" : "filled";
}


bool KopenapiConnectivityCurrent( CONNECTIVITY_DATA& aConn )
{
    const std::shared_ptr<CN_CONNECTIVITY_ALGO> algo = aConn.GetConnectivityAlgo();

    for( int net = 0; net < aConn.GetNetCount(); ++net )
    {
        if( algo && net < algo->NetCount() && algo->IsNetDirty( net ) )
            return false;

        // as CONNECTIVITY_DATA::updateRatsnest: net 0 and nets without nodes are never computed
        RN_NET* rn = net > 0 ? aConn.GetRatsnestForNet( net ) : nullptr;

        if( rn && rn->IsDirty() && rn->GetNodeCount() > 0 )
            return false;
    }

    return true;
}


KOPENAPI_UNROUTED KopenapiUnrouted( BOARD* aBoard, bool aRebuild )
{
    KOPENAPI_UNROUTED out;
    out.zoneFills = KopenapiZoneFillState( aBoard );

    std::shared_ptr<CONNECTIVITY_DATA> conn = aBoard->GetConnectivity();

    if( aRebuild && MODEL_THREAD::MayWrite() )
    {
        aBoard->BuildConnectivity();
        aBoard->GetConnectivity()->RecalculateRatsnest();
        conn = aBoard->GetConnectivity();
    }
    else if( aRebuild && conn && !KopenapiConnectivityCurrent( *conn ) )
    {
        // a reader never rebuilds: the owner, which keeps connectivity current, answers
        throw KOPENAPI_RETRY_LATER( "board connectivity is being updated", 1 );
    }

    if( !conn )
        return out;

    // as CONNECTIVITY_DATA::GetUnconnectedCount: every net's ratsnest edges
    for( int net = 0; net < conn->GetNetCount(); ++net )
    {
        if( RN_NET* rn = conn->GetRatsnestForNet( net ) )
        {
            const int edges = (int) rn->GetEdges().size();
            out.connections += edges;
            out.nets += edges > 0;
        }
    }

    return out;
}


nlohmann::json KopenapiUnroutedJson( BOARD* aBoard, bool aRebuild )
{
    const KOPENAPI_UNROUTED u = KopenapiUnrouted( aBoard, aRebuild );
    return { { "unrouted_connections", u.connections },
             { "unrouted_nets", u.nets },
             { "zone_fills", u.zoneFills },
             { "unrouted_left", u.connections } };
}


static int unrouted( BOARD* aBoard, int aNetCode )
{
    std::shared_ptr<CONNECTIVITY_DATA> conn = aBoard->GetConnectivity();
    RN_NET*                            rn = conn ? conn->GetRatsnestForNet( aNetCode ) : nullptr;
    return rn ? static_cast<int>( rn->GetEdges().size() ) : 0;
}


static std::string netClassName( const NETINFO_ITEM* aNet )
{
    const NETCLASS* nc = aNet->GetNetClass();
    return nc ? str( nc->GetHumanReadableName() ) : std::string( "Default" );
}


/// @brief Heuristic role of a net; every conclusion carries its basis
static nlohmann::json inferRole( BOARD* aBoard, const NETINFO_ITEM* aNet, const NET_INFO_AGG& aAgg,
                                 const std::vector<const PAD*>& aPads )
{
    nlohmann::json byName = KopenapiNetRoleFromName( netName( aNet->GetNetname() ) );
    std::string    role = byName["role"];
    nlohmann::json basis = byName["basis"];

    for( const PAD* pad : aPads )
    {
        const std::string type = str( pad->GetPinType() );

        if( type.rfind( "power", 0 ) == 0 )
        {
            basis.push_back( "pin " + str( pad->GetParentFootprint()->GetReference() ) + "." + str( pad->GetNumber() )
                             + " is " + type );

            if( role == "signal" )
                role = "power";

            break;
        }
    }

    if( !aAgg.zones.empty() )
        basis.push_back( "has " + std::to_string( aAgg.zones.size() ) + " copper zone(s)" );

    nlohmann::json out = { { "role", role }, { "basis", basis } };

    // Differential pair: NAME_P/NAME_N or NAME+/NAME-
    for( const auto& [suffix, other] : std::vector<std::pair<std::string, std::string>>{
                 { "_P", "_N" }, { "_N", "_P" }, { "+", "-" }, { "-", "+" } } )
    {
        const std::string full = netName( aNet->GetNetname() );

        if( full.size() > suffix.size() && upper( full ).compare( full.size() - suffix.size(), suffix.size(), suffix ) == 0 )
        {
            const std::string candidate = full.substr( 0, full.size() - suffix.size() ) + other;

            if( KopenapiFindNet( aBoard, candidate ) )
            {
                out["role"] = "diff_pair";
                out["counterpart"] = candidate;
                out["basis"].push_back( "counterpart net " + candidate + " exists" );
                break;
            }
        }
    }

    std::set<std::string> connectorSet;

    for( const std::string& ref : aAgg.footprints )
    {
        if( KopenapiIsConnectorRef( ref ) )
            connectorSet.insert( ref );
    }

    nlohmann::json connectors = naturalSorted( connectorSet );

    if( !connectors.empty() )
    {
        out["interface"] = connectors;
        out["basis"].push_back( "reaches connector(s)" );
    }

    return out;
}


static nlohmann::json padJson( const PAD* aPad, bool aWithFootprint )
{
    nlohmann::json pad = { { "number", str( aPad->GetNumber() ) },
                           { "net", netName( aPad->GetNetname() ) },
                           { "function", str( aPad->GetPinFunction() ) },
                           { "pin_type", str( aPad->GetPinType() ) },
                           { "attribute", padAttribute( aPad ) },
                           { "x_mm", mm( aPad->GetPosition().x ) },
                           { "y_mm", mm( aPad->GetPosition().y ) } };

    const PCB_LAYER_ID layer = aPad->GetPrincipalLayer();
    pad["size_mm"] = { mm( aPad->GetSize( layer ).x ), mm( aPad->GetSize( layer ).y ) };

    if( aPad->HasHole() )
        pad["drill_mm"] = { mm( aPad->GetDrillSize().x ), mm( aPad->GetDrillSize().y ) };

    if( aPad->GetAttribute() == PAD_ATTRIB::PTH )
        pad["unused_layers"] = KopenapiUnusedLayersMode( aPad->Padstack() );

    if( aWithFootprint )
    {
        const FOOTPRINT*  fp = aPad->GetParentFootprint();
        const std::string ref = str( fp->GetReference() );
        pad["ref"] = ref;
        pad["value"] = str( fp->GetValue() );
        pad["footprint_uuid"] = str( fp->m_Uuid.AsString() );

        // Board-only footprints often have no reference: no REF.PAD handle for them
        const std::string number = str( aPad->GetNumber() );
        pad["pin"] = ( ref.empty() || number.empty() ) ? nlohmann::json() : nlohmann::json( ref + "." + number );
    }

    return pad;
}


/// @brief Brief row for lists and the footprint card header
static nlohmann::json footprintRow( const FOOTPRINT* aFp )
{
    // occupied area: the courtyard on the footprint's side, else the footprint's own box
    const SHAPE_POLY_SET& cy = aFp->GetCourtyard( aFp->GetSide() == B_Cu ? B_CrtYd : F_CrtYd );
    const BOX2I           box = cy.OutlineCount() ? cy.BBox() : aFp->GetBoundingBox( false );

    return { { "ref", str( aFp->GetReference() ) },
             { "courtyard_mm", { mm( box.GetLeft() ), mm( box.GetTop() ), mm( box.GetRight() ), mm( box.GetBottom() ) } },
             { "value", str( aFp->GetValue() ) },
             { "footprint", str( aFp->GetFPIDAsString() ) },
             { "side", aFp->GetSide() == B_Cu ? "back" : "front" },
             { "x_mm", mm( aFp->GetPosition().x ) },
             { "y_mm", mm( aFp->GetPosition().y ) },
             { "rotation_deg", aFp->GetOrientationDegrees() },
             { "type", footprintType( aFp ) },
             { "pads", aFp->Pads().size() },
             { "dnp", aFp->IsDNP() },
             { "locked", aFp->IsLocked() },
             { "uuid", str( aFp->m_Uuid.AsString() ) } };
}


/// @brief Footprints with this reference (references are not guaranteed unique, may be empty)
static std::vector<FOOTPRINT*> footprintsByRef( BOARD* aBoard, const std::string& aRef )
{
    std::vector<FOOTPRINT*> found;

    for( FOOTPRINT* fp : aBoard->Footprints() )
    {
        if( str( fp->GetReference() ) == aRef )
            found.push_back( fp );
    }

    return found;
}


static KOPENAPI_RESULT h_pcb_footprint_list( KOPENAPI_CONTEXT& aCtx, const nlohmann::json& aArgs )
{
    std::shared_ptr<PCB_CONTEXT> context = KopenapiPcbContext( aCtx );

    if( !context )
        return KopenapiNoBoard();

    BOARD*              board = context->GetBoard();
    KOPENAPI_REF_FILTER refs( aArgs );

    if( !refs.Error().empty() )
        return KOPENAPI_RESULT::Error( 400, refs.Error() );

    const std::string valueGlob = aArgs.value( "value", std::string() );
    const std::string fpGlob = aArgs.value( "footprint", std::string() );
    const std::string side = aArgs.value( "side", std::string() );
    const std::string type = aArgs.value( "type", std::string() );

    std::optional<std::array<double, 4>> region;

    if( aArgs.contains( "region" ) )
    {
        const nlohmann::json& box = aArgs["region"];

        if( !box.is_array() || box.size() != 4
            || !std::all_of( box.begin(), box.end(), []( const nlohmann::json& v ) { return v.is_number(); } ) )
        {
            return KOPENAPI_RESULT::Error( 400, "'region' is [x0_mm, y0_mm, x1_mm, y1_mm]" );
        }

        const std::array<double, 4> v = box.get<std::array<double, 4>>();
        region = { std::min( v[0], v[2] ), std::min( v[1], v[3] ), std::max( v[0], v[2] ), std::max( v[1], v[3] ) };
    }

    auto inRegion = [&]( const nlohmann::json& aBox )
    {
        return !region
               || ( aBox[0].get<double>() <= ( *region )[2] && aBox[2].get<double>() >= ( *region )[0]
                    && aBox[1].get<double>() <= ( *region )[3] && aBox[3].get<double>() >= ( *region )[1] );
    };

    std::vector<nlohmann::json> rows;

    for( FOOTPRINT* fp : board->Footprints() )
    {
        nlohmann::json row = footprintRow( fp );

        if( !KopenapiGlob( valueGlob, row["value"] ) || !KopenapiGlob( fpGlob, row["footprint"] )
            || ( !side.empty() && row["side"] != side ) || ( !type.empty() && row["type"] != type )
            || !inRegion( row["courtyard_mm"] ) || !refs.Match( row["ref"] ) )
        {
            continue;
        }

        rows.push_back( std::move( row ) );
    }

    std::sort( rows.begin(), rows.end(),
               []( const nlohmann::json& a, const nlohmann::json& b )
               { return KopenapiNaturalLess( a["ref"], b["ref"] ); } );

    nlohmann::json page = KopenapiPage( rows, aArgs );

    if( !refs.Empty() )
        page["unmatched"] = refs.Unmatched();

    return KOPENAPI_RESULT::Ok( page );
}


static KOPENAPI_RESULT h_pcb_net_list( KOPENAPI_CONTEXT& aCtx, const nlohmann::json& aRawArgs )
{
    std::string          aliasError;
    const nlohmann::json aArgs = KopenapiArgAlias( aRawArgs, "net", "name", aliasError );

    if( !aliasError.empty() )
        return KOPENAPI_RESULT::Error( 400, aliasError );

    std::shared_ptr<PCB_CONTEXT> context = KopenapiPcbContext( aCtx );

    if( !context )
        return KopenapiNoBoard();

    BOARD*                      board = context->GetBoard();
    const KOPENAPI_UNROUTED     boardOpen = KopenapiUnrouted( board );
    std::map<int, NET_INFO_AGG> agg = aggregate( board );
    const std::string           nameGlob = aArgs.value( "name", std::string() );
    const std::string           classGlob = aArgs.value( "class", std::string() );
    const int                   minPads = aArgs.value( "min_pads", 0 );
    const bool                  unroutedOnly = aArgs.value( "unrouted_only", false );

    std::vector<nlohmann::json> rows;

    for( NETINFO_ITEM* net : board->GetNetInfo() )
    {
        if( net->GetNetCode() <= 0 )
            continue;

        const NET_INFO_AGG& a = agg[net->GetNetCode()];
        const std::string   name = netName( net->GetNetname() );
        const std::string   cls = netClassName( net );
        const int           open = unrouted( board, net->GetNetCode() );

        if( !KopenapiGlob( nameGlob, name ) || !KopenapiGlob( classGlob, cls ) || a.pads < minPads
            || ( unroutedOnly && open == 0 ) )
        {
            continue;
        }

        rows.push_back( { { "name", name },
                          { "code", net->GetNetCode() },
                          { "class", cls },
                          { "pads", a.pads },
                          { "footprints", a.footprints.size() },
                          { "length_mm", mm( a.length ) },
                          { "vias", a.vias },
                          { "zones", a.zones.size() },
                          { "unrouted", open } } );
    }

    std::sort( rows.begin(), rows.end(),
               []( const nlohmann::json& a, const nlohmann::json& b )
               { return KopenapiNaturalLess( a["name"], b["name"] ); } );

    nlohmann::json page = KopenapiPage( rows, aArgs );
    page["unrouted_connections"] = boardOpen.connections;
    page["unrouted_nets"] = boardOpen.nets;
    page["zone_fills"] = boardOpen.zoneFills;
    return KOPENAPI_RESULT::Ok( page );
}


static KOPENAPI_RESULT h_pcb_net_get( KOPENAPI_CONTEXT& aCtx, const nlohmann::json& aRawArgs )
{
    std::string          aliasError;
    const nlohmann::json aArgs = KopenapiArgAlias( aRawArgs, "net", "name", aliasError );

    if( !aliasError.empty() )
        return KOPENAPI_RESULT::Error( 400, aliasError );

    std::shared_ptr<PCB_CONTEXT> context = KopenapiPcbContext( aCtx );

    if( !context )
        return KopenapiNoBoard();

    BOARD*        board = context->GetBoard();
    NETINFO_ITEM* net = nullptr;
    KopenapiUnrouted( board );

    if( aArgs.contains( "code" ) && aArgs["code"].is_number_integer() )
        net = board->FindNet( aArgs["code"].get<int>() );
    else if( aArgs.contains( "name" ) && aArgs["name"].is_string() )
        net = KopenapiFindNet( board, aArgs["name"].get<std::string>() );
    else if( aArgs.contains( "pin" ) && aArgs["pin"].is_string() )
    {
        // "REF.PAD"
        const std::string pin = aArgs["pin"].get<std::string>();
        const size_t      dot = pin.rfind( '.' );

        if( dot != std::string::npos && dot > 0 )
        {
            for( FOOTPRINT* fp : footprintsByRef( board, pin.substr( 0, dot ) ) )
            {
                if( PAD* pad = fp->FindPadByNumber( wxString::FromUTF8( pin.substr( dot + 1 ) ) ) )
                {
                    net = pad->GetNet();
                    break;
                }
            }
        }
    }
    else
    {
        return KOPENAPI_RESULT::Error( 400, "give 'name', 'code' or 'pin' (REF.PAD)" );
    }

    if( !net || net->GetNetCode() <= 0 )
        return aArgs.contains( "name" ) && aArgs["name"].is_string()
                       ? KopenapiNoSuchNet( board, aArgs["name"].get<std::string>() )
                       : KOPENAPI_RESULT::Error( 404, "net not found" );

    std::map<int, NET_INFO_AGG> agg = aggregate( board );
    const NET_INFO_AGG&         a = agg[net->GetNetCode()];

    std::vector<const PAD*> pads;

    for( FOOTPRINT* fp : board->Footprints() )
    {
        for( PAD* pad : fp->Pads() )
        {
            if( pad->GetNetCode() == net->GetNetCode() )
                pads.push_back( pad );
        }
    }

    std::sort( pads.begin(), pads.end(),
               []( const PAD* x, const PAD* y )
               {
                   const std::string rx = str( x->GetParentFootprint()->GetReference() );
                   const std::string ry = str( y->GetParentFootprint()->GetReference() );

                   if( rx != ry )
                       return KopenapiNaturalLess( rx, ry );

                   return KopenapiNaturalLess( str( x->GetNumber() ), str( y->GetNumber() ) );
               } );

    const KOPENAPI_LIST_CAP cap( aArgs, 100 );
    nlohmann::json          padList = nlohmann::json::array();

    for( const PAD* pad : pads )
    {
        if( cap.Full() || padList.size() < cap.Limit() )
            padList.push_back( padJson( pad, true ) );
    }

    // the airwires: each a pair of ends (REF.PAD, or a track / via end) and its length
    nlohmann::json airwires = nlohmann::json::array();

    if( std::shared_ptr<CONNECTIVITY_DATA> conn = board->GetConnectivity() )
    {
        if( RN_NET* rn = conn->GetRatsnestForNet( net->GetNetCode() ) )
        {
            std::vector<std::pair<double, nlohmann::json>> rows;

            for( const CN_EDGE& edge : rn->GetEdges() )
            {
                nlohmann::json ends = nlohmann::json::array();

                for( const std::shared_ptr<const CN_ANCHOR>& node : { edge.GetSourceNode(), edge.GetTargetNode() } )
                {
                    BOARD_CONNECTED_ITEM* parent = node ? node->Parent() : nullptr;
                    const VECTOR2I        at = node ? node->Pos() : VECTOR2I();
                    nlohmann::json        end = { { "at_mm", { mm( at.x ), mm( at.y ) } } };

                    if( parent && parent->Type() == PCB_PAD_T )
                        end["pin"] = str( static_cast<PAD*>( parent )->GetParentFootprint()->GetReference() ) + "."
                                     + str( static_cast<PAD*>( parent )->GetNumber() );
                    else if( parent )
                        end["kind"] = parent->Type() == PCB_VIA_T ? "via" : parent->Type() == PCB_ZONE_T ? "zone" : "track";

                    ends.push_back( end );
                }

                const double length = edge.GetSourceNode() && edge.GetTargetNode()
                                              ? ( edge.GetSourceNode()->Pos() - edge.GetTargetNode()->Pos() ).EuclideanNorm()
                                              : 0.0;
                rows.emplace_back( length, nlohmann::json{ { "from", ends[0] }, { "to", ends[1] }, { "length_mm", mm( length ) } } );
            }

            std::stable_sort( rows.begin(), rows.end(), []( const auto& x, const auto& y ) { return x.first < y.first; } );

            for( auto& [length, row] : rows )
                airwires.push_back( std::move( row ) );
        }
    }

    nlohmann::json byLayer = nlohmann::json::object();

    for( const auto& [layer, length] : a.lengthByLayer )
        byLayer[layer] = mm( length );

    nlohmann::json zones = nlohmann::json::array();

    for( const ZONE* zone : a.zones )
    {
        nlohmann::json layers = nlohmann::json::array();

        for( PCB_LAYER_ID layer : zone->GetLayerSet().Seq() )
            layers.push_back( str( board->GetLayerName( layer ) ) );

        zones.push_back( { { "layers", layers }, { "filled", zone->IsFilled() }, { "name", str( zone->GetZoneName() ) } } );
    }

    const NETCLASS* nc = net->GetNetClass();
    nlohmann::json  netClass = { { "name", netClassName( net ) } };

    if( nc )
    {
        if( nc->GetClearance() > 0 )
            netClass["clearance_mm"] = mm( nc->GetClearance() );

        if( nc->GetTrackWidth() > 0 )
            netClass["track_width_mm"] = mm( nc->GetTrackWidth() );

        if( nc->GetViaDiameter() > 0 )
            netClass["via_diameter_mm"] = mm( nc->GetViaDiameter() );
    }

    nlohmann::json answer = { { "name", netName( net->GetNetname() ) },
                              { "code", net->GetNetCode() },
                              { "class", netClass },
                              { "pads", pads.size() },
                              { "pad_list", padList },
                              { "footprints", naturalSorted( a.footprints ) },
                                  { "routing",
                                    { { "length_mm", mm( a.length ) },
                                      { "length_by_layer_mm", byLayer },
                                      { "segments", a.segments },
                                      { "vias", a.vias },
                                      { "unrouted", unrouted( board, net->GetNetCode() ) } } },
                              { "zones", zones },
                              { "inferred", inferRole( board, net, a, pads ) } };

    if( !cap.Full() && pads.size() > padList.size() )
    {
        answer["pad_list_total"] = pads.size();
        answer["truncated"] = { "pad_list" };
    }

    cap.Put( answer["routing"], "unrouted_list", airwires );
    return KOPENAPI_RESULT::Ok( answer );
}


static KOPENAPI_RESULT h_pcb_footprint_get( KOPENAPI_CONTEXT& aCtx, const nlohmann::json& aArgs )
{
    std::shared_ptr<PCB_CONTEXT> context = KopenapiPcbContext( aCtx );

    if( !context )
        return KopenapiNoBoard();

    BOARD* board = context->GetBoard();

    FOOTPRINT* fp = nullptr;

    if( aArgs.contains( "uuid" ) && aArgs["uuid"].is_string() )
    {
        const std::vector<BOARD_ITEM*> footprints( board->Footprints().begin(), board->Footprints().end() );
        std::string                    error;

        fp = static_cast<FOOTPRINT*>( KopenapiMatchUuid( footprints, aArgs["uuid"].get<std::string>(), error ) );

        if( !fp && error.find( "ambiguous" ) != std::string::npos )
            return KOPENAPI_RESULT::Error( 400, error );
    }
    else if( aArgs.contains( "ref" ) && aArgs["ref"].is_string() && !aArgs["ref"].get<std::string>().empty() )
    {
        std::vector<FOOTPRINT*> found = footprintsByRef( board, aArgs["ref"].get<std::string>() );

        if( found.size() > 1 )
        {
            nlohmann::json uuids = nlohmann::json::array();

            for( FOOTPRINT* candidate : found )
                uuids.push_back( str( candidate->m_Uuid.AsString() ) );

            KOPENAPI_RESULT ambiguous = KOPENAPI_RESULT::Error( 409, "reference is not unique; use uuid" );
            ambiguous.body["candidates"] = uuids;
            return ambiguous;
        }

        fp = found.empty() ? nullptr : found.front();
    }
    else
    {
        return KOPENAPI_RESULT::Error( 400, "give 'ref' (non-empty) or 'uuid'" );
    }

    if( !fp )
        return KOPENAPI_RESULT::Error( 404, "footprint not found" );

    nlohmann::json card = footprintRow( fp );

    nlohmann::json fields = nlohmann::json::object();

    for( const PCB_FIELD* field : fp->GetFields() )
        fields[str( field->GetName() )] = str( field->GetText() );

    card["fields"] = fields;
    card["description"] = str( fp->GetLibDescription() );
    card["attributes"] = { { "excluded_from_bom", fp->IsExcludedFromBOM() },
                           { "excluded_from_pos", ( fp->GetAttributes() & FP_EXCLUDE_FROM_POS_FILES ) != 0 },
                           { "board_only", fp->IsBoardOnly() } };

    const BOX2I bbox = fp->GetBoundingBox( false );
    card["bbox_mm"] = { { "x", mm( bbox.GetX() ) }, { "y", mm( bbox.GetY() ) },
                        { "width", mm( bbox.GetWidth() ) }, { "height", mm( bbox.GetHeight() ) } };

    std::vector<const PAD*> pads( fp->Pads().begin(), fp->Pads().end() );
    std::sort( pads.begin(), pads.end(),
               []( const PAD* x, const PAD* y ) { return KopenapiNaturalLess( str( x->GetNumber() ), str( y->GetNumber() ) ); } );

    nlohmann::json padList = nlohmann::json::array();
    std::set<std::string> nets;

    std::vector<std::string> padGlobs;

    if( aArgs.contains( "pads" ) )
    {
        const nlohmann::json list = aArgs["pads"].is_array() ? aArgs["pads"] : nlohmann::json::array( { aArgs["pads"] } );

        for( const nlohmann::json& glob : list )
        {
            if( !glob.is_string() )
                return KOPENAPI_RESULT::Error( 400, "'pads' is a list of pad numbers or globs (texts)" );

            padGlobs.push_back( glob.get<std::string>() );
        }
    }

    const std::string netGlob = aArgs.value( "net", std::string() );

    auto listed = [&]( const PAD* aPad )
    {
        const std::string number = str( aPad->GetNumber() );

        return ( !aArgs.contains( "pads" )
                 || std::any_of( padGlobs.begin(), padGlobs.end(),
                                 [&]( const std::string& g ) { return KopenapiGlob( g, number ); } ) )
               && KopenapiGlob( netGlob, netName( aPad->GetNetname() ) );
    };

    // which side of the part each pad is on, as placed (after rotation and flip): from the centre of
    // the pads' extent; west / east / north / south (north is up on the board), centre for a pad
    // near the middle (an exposed pad)
    BOX2I padExtent;

    for( const PAD* pad : pads )
        padExtent.Merge( pad->GetPosition() );

    const VECTOR2I padCentre = padExtent.Centre();

    for( const PAD* pad : pads )
    {
        nlohmann::json  row = padJson( pad, false );
        const VECTOR2I  d = pad->GetPosition() - padCentre;
        const double    rx = padExtent.GetWidth() > 0 ? double( d.x ) / padExtent.GetWidth() : 0;
        const double    ry = padExtent.GetHeight() > 0 ? double( d.y ) / padExtent.GetHeight() : 0;

        if( pads.size() > 1 )
        {
            row["side"] = std::abs( rx ) < 0.2 && std::abs( ry ) < 0.2 ? "centre"
                          : std::abs( rx ) >= std::abs( ry )          ? ( rx < 0 ? "west" : "east" )
                                                                       : ( ry < 0 ? "north" : "south" );
        }

        if( listed( pad ) )
            padList.push_back( row );

        if( pad->GetNetCode() > 0 )
            nets.insert( netName( pad->GetNetname() ) );
    }

    KOPENAPI_LIST_CAP( aArgs, pads.size() ).Put( card, "pad_list", padList );
    card["nets"] = naturalSorted( nets );

    nlohmann::json models = nlohmann::json::array();

    for( const FP_3DMODEL& model : fp->Models() )
        models.push_back( { { "file", str( model.m_Filename ) },
                            { "offset_mm", { model.m_Offset.x, model.m_Offset.y, model.m_Offset.z } },
                            { "rotation_deg", { model.m_Rotation.x, model.m_Rotation.y, model.m_Rotation.z } },
                            { "scale", { model.m_Scale.x, model.m_Scale.y, model.m_Scale.z } },
                            { "opacity", model.m_Opacity },
                            { "show", model.m_Show } } );

    card["panel_edge"] = KopenapiPanelEdgeJson( fp );
    card["models"] = models;
    return KOPENAPI_RESULT::Ok( card );
}


static KOPENAPI_RESULT h_pcb_netlist( KOPENAPI_CONTEXT& aCtx, const nlohmann::json& )
{
    std::shared_ptr<PCB_CONTEXT> context = KopenapiPcbContext( aCtx );

    if( !context )
        return KopenapiNoBoard();

    BOARD* board = context->GetBoard();

    // Pads addressed as REF.PAD; pads without a reference or number cannot be matched to a
    // schematic pin and are only counted
    std::map<int, std::vector<std::string>> padsByNet;
    std::map<int, int>                      anonymousByNet;
    nlohmann::json                          withoutNet = nlohmann::json::array();
    nlohmann::json                          footprints = nlohmann::json::array();

    for( FOOTPRINT* fp : board->Footprints() )
    {
        const std::string ref = str( fp->GetReference() );

        footprints.push_back( { { "ref", ref },
                                { "value", str( fp->GetValue() ) },
                                { "footprint", str( fp->GetFPIDAsString() ) },
                                { "board_only", fp->IsBoardOnly() },
                                { "dnp", fp->IsDNP() },
                                { "locked", fp->IsLocked() },
                                { "uuid", str( fp->m_Uuid.AsString() ) } } );

        for( PAD* pad : fp->Pads() )
        {
            const std::string number = str( pad->GetNumber() );
            const int         code = pad->GetNetCode();

            if( ref.empty() || number.empty() )
            {
                if( code > 0 )
                    anonymousByNet[code]++;

                continue;
            }

            if( code > 0 )
                padsByNet[code].push_back( ref + "." + number );
            else
                withoutNet.push_back( ref + "." + number );
        }
    }

    nlohmann::json nets = nlohmann::json::array();

    for( NETINFO_ITEM* net : board->GetNetInfo() )
    {
        const int code = net->GetNetCode();

        if( code <= 0 )
            continue;

        std::vector<std::string>& pads = padsByNet[code];
        std::sort( pads.begin(), pads.end(), KopenapiNaturalLess );
        pads.erase( std::unique( pads.begin(), pads.end() ), pads.end() );

        nets.push_back( { { "name", netName( net->GetNetname() ) },
                          { "code", code },
                          { "pads", pads },
                          { "anonymous_pads", anonymousByNet[code] } } );
    }

    return KOPENAPI_RESULT::Ok( { { "nets", nets },
                                  { "pads_without_net", withoutNet },
                                  { "footprints", footprints } } );
}


KOPENAPI_REGISTER( "pcb_footprint_list",
                   "List board footprints/components (ref, value, footprint, side, position, occupied box "
                   "courtyard_mm [x0, y0, x1, y1], THT/SMD, DNP, uuid); "
                   "filter by ref/value/footprint glob, side, type; ref '?*' skips unnamed board-only "
                   "items; several parts: ref '{J8,U37,R86}' or refs [...]; region: the parts in a box; patterns that matched nothing "
                   "in unmatched; paginated, natural ref order",
                   KopenapiPagedSchema( R"json({
                        "ref":{"type":"string","description":"glob, e.g. U* or R1?; alternatives in braces: {J8,U37,R8?}"},
                        "refs":{"type":"array","items":{"type":"string"},"description":"references or globs (any matches); with ref: either"},
                        "value":{"type":"string","description":"glob"},
                        "footprint":{"type":"string","description":"library id glob"},
                        "side":{"type":"string","enum":["front","back"]},
                        "region":{"type":"array","items":{"type":"number"},"description":"[x0_mm, y0_mm, x1_mm, y1_mm]: only parts whose courtyard_mm touches it"},
                        "type":{"type":"string","enum":["tht","smd","unspecified"]}})json"_json ),
                   false, h_pcb_footprint_list );

KOPENAPI_REGISTER( "pcb_net_list",
                   "List board nets with pad/footprint counts, routed length, vias, zones, unrouted "
                   "connections, net class; filter by name/class glob, min_pads, unrouted_only; paginated",
                   KopenapiPagedSchema( R"json({
                        "name":{"type":"string","description":"glob, e.g. *CLK* or /CPU/D?"},
                        "net":{"type":"string","description":"the same as name"},
                        "class":{"type":"string","description":"net class glob"},
                        "min_pads":{"type":"integer","default":0},
                        "unrouted_only":{"type":"boolean","default":false}})json"_json ),
                   false, h_pcb_net_list );

KOPENAPI_REGISTER( "pcb_net_get",
                   "Net card: its pads in pad_list (ref.pin, function, pin type; pads is their count, as in "
                   "pcb_footprint_get; the first list_limit, default 100, full: true for all), footprints, net "
                   "class rules, routed length per layer, vias, zones, unrouted connections with routing."
                   "unrouted_list (each airwire: from / to as pin REF.PAD or kind track / via / zone, at_mm, "
                   "length_mm; shortest first, cut to list_limit), inferred role (power/ground/clock/"
                   "reset/diff_pair/interface) with basis; look up by name (or net), code or pin REF.PAD",
                   KOPENAPI_LIST_CAP::Schema( R"json({"type":"object","properties":{
                        "name":{"type":"string"},"net":{"type":"string","description":"the same as name"},
                        "code":{"type":"integer"},
                        "pin":{"type":"string","description":"REF.PAD, e.g. U3.14"}}})json"_json, 100 ),
                   false, h_pcb_net_get );

KOPENAPI_REGISTER( "pcb_footprint_get",
                   "Footprint card: fields, library description, position/side/rotation, attributes, "
                   "bounding box, every pad with its net/function/size/drill and side (west / east / north / south of "
                   "the part as placed, after rotation and flip; centre for a middle pad), nets, 3D models. Answer: "
                   "the pcb_footprint_list row (pads = the pad count) plus fields, description, attributes, bbox_mm, "
                   "pad_list (one entry per pad: number, net, at_mm, side, ...), nets, models (file, offset_mm, "
                   "rotation_deg, scale, opacity, show: as pcb_footprint_model_set takes them), panel_edge. A part with "
                   "many pads: pads / net list only those pads, list_limit 0 none (pads and nets stay whole)",
                   R"json({"type":"object","properties":{
                        "ref":{"type":"string","description":"reference designator, e.g. U3 (must be unique)"},
                        "uuid":{"type":"string","description":"footprint uuid from pcb_footprint_list"},
                        "pads":{"type":"array","items":{"type":"string"},"description":"pad_list: only these pad numbers or globs, e.g. [\"A1\", \"K*\"]"},
                        "net":{"type":"string","description":"pad_list: only pads on nets matching this glob"},
                        "list_limit":{"type":"integer","minimum":0,"description":"pad_list: at most so many (default all, 0 none); a cut list has pad_list_total"}}})json"_json,
                   false, h_pcb_footprint_get );

KOPENAPI_REGISTER( "pcb_netlist",
                   "Board netlist in one call, compact: every net with its pads as REF.PAD (pads without "
                   "reference/number counted as anonymous), pads without a net, footprints (ref, value, "
                   "footprint, board_only, dnp); input for schematic/board comparison",
                   R"json({"type":"object","properties":{}})json"_json, false, h_pcb_netlist );

KOPENAPI_MARK_CONCURRENT_READS( "pcb_footprint_get", "pcb_footprint_list", "pcb_net_get", "pcb_net_list",
                                "pcb_netlist" );
