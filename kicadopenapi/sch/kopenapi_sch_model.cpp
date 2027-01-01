#include "kopenapi_sch_model.h"
#include <model_thread.h>

#include <advanced_config.h>
#include <connection_graph.h>
#include <connectivity/conn_facade.h>
#include <kicadopenapi_libraries.h>
#include <kicadopenapi_registry.h>
#include <kicadopenapi_util.h>
#include <kiface_base.h>
#include <kiface_services.h>
#include <kiway.h>
#include <lib_id.h>
#include <sch_label.h>
#include <sch_pin.h>
#include <sch_screen.h>
#include <sch_sheet.h>
#include <sch_sheet_pin.h>
#include <sch_symbol.h>
#include <schematic.h>
#include <string_utils.h>

#include <algorithm>
#include <map>
#include <set>

namespace kopenapi_sch
{

std::string str( const wxString& aText )
{
    return aText.ToStdString( wxConvUTF8 );
}


const char* labelKind( KICAD_T aType )
{
    switch( aType )
    {
    case SCH_LABEL_T:           return "local";
    case SCH_GLOBAL_LABEL_T:    return "global";
    case SCH_HIER_LABEL_T:      return "hierarchical";
    case SCH_DIRECTIVE_LABEL_T: return "directive";
    default:                    return nullptr;
    }
}


const char* portDirection( const SCH_SHEET_PIN* aPin )
{
    switch( aPin->GetShape() )
    {
    case LABEL_FLAG_SHAPE::L_INPUT:    return "input";
    case LABEL_FLAG_SHAPE::L_OUTPUT:   return "output";
    case LABEL_FLAG_SHAPE::L_BIDI:     return "bidirectional";
    case LABEL_FLAG_SHAPE::L_TRISTATE: return "tri_state";
    default:                           return "passive";
    }
}


std::string sheetPath( const SCH_SHEET_PATH& aPath )
{
    return str( aPath.PathHumanReadable( false, true ) );
}


/// @brief A sheet path between slashes: "Power", "/Power" and "/Power/" are "/Power/"
static std::string slashed( const std::string& aPath )
{
    std::string path = aPath.starts_with( '/' ) ? aPath : "/" + aPath;
    return path.ends_with( '/' ) ? path : path + "/";
}


std::optional<SCH_SHEET_PATH> findSheet( const SCH_SHEET_LIST& aHierarchy, const std::string& aWanted )
{
    if( aWanted.empty() )
        return std::nullopt;

    for( const SCH_SHEET_PATH& path : aHierarchy )
    {
        if( sheetPath( path ) == aWanted )
            return path;
    }

    for( const SCH_SHEET_PATH& path : aHierarchy )
    {
        if( slashed( str( path.PathHumanReadable() ) ) == slashed( aWanted ) )
            return path;
    }

    return std::nullopt;
}


bool sheetMatches( const std::string& aGlob, const SCH_SHEET_PATH& aPath )
{
    if( KopenapiGlob( aGlob, sheetPath( aPath ) ) )
        return true;

    const std::string slashes = slashed( str( aPath.PathHumanReadable() ) );
    return KopenapiGlob( aGlob, slashes ) || ( slashes.size() > 1 && KopenapiGlob( aGlob, slashes.substr( 0, slashes.size() - 1 ) ) );
}


SCH_SYMBOL* pinSymbol( const SCH_PIN* aPin )
{
    return dynamic_cast<SCH_SYMBOL*>( const_cast<SCH_PIN*>( aPin )->GetParentSymbol() );
}


/// @brief One pin of a net as seen on a given sheet instance
nlohmann::json pinJson( const SCH_PIN* aPin, const SCH_SHEET_PATH& aPath, PAD_RESOLVER* aPads )
{
    SCH_SYMBOL*       sym = pinSymbol( aPin );
    const std::string ref = sym ? str( sym->GetRef( &aPath, false ) ) : std::string();

    nlohmann::json pin = { { "pin", ref + "." + str( aPin->GetNumber() ) },
                           { "ref", ref },
                           { "number", str( aPin->GetNumber() ) },
                           { "name", str( aPin->GetShownName() ) },
                           { "type", str( aPin->GetElectricalTypeName() ) },
                           { "value", sym ? str( sym->GetValue( &aPath, FOR_GUI ) ) : std::string() },
                           { "power_symbol", sym && sym->IsPower() },
                           { "sheet", sheetPath( aPath ) } };

    if( aPads && !( sym && sym->IsPower() ) )
    {
        std::string status;
        pin["pads"] = aPads->Resolve( aPin, aPath, status );
        pin["pad_status"] = status;
    }

    return pin;
}


std::vector<std::string> PAD_RESOLVER::Resolve( const SCH_PIN* aPin, const SCH_SHEET_PATH& aPath, std::string& aStatus )
{
    auto toStrings = []( const std::vector<wxString>& aPads )
    {
        std::vector<std::string> out;

        for( const wxString& pad : aPads )
            out.push_back( str( pad ) );

        return out;
    };

    const SCH_SYMBOL* symbol = pinSymbol( aPin );
    wxString          fpText = symbol ? symbol->GetFootprintFieldText( &aPath, RESOLVED ) : wxString();
    LIB_ID            fpId;

    if( fpText.IsEmpty() || fpId.Parse( fpText, true ) >= 0 )
    {
        aStatus = "no_footprint";
        return toStrings( ExpandStackedPinNotation( aPin->GetEffectivePadNumber( aPath ) ) );
    }

    const std::set<wxString>& pads = FootprintPads( fpId.GetUniStringLibId() );

    if( pads.empty() && FootprintExists( fpId.GetUniStringLibId() ) )
    {
        aStatus = "unmapped";
        return {};
    }

    if( pads.empty() )
    {
        aStatus = "footprint_not_found";
        return toStrings( ExpandStackedPinNotation( aPin->GetEffectivePadNumber( aPath ) ) );
    }

    SCH_PIN::PAD_RESOLUTION state = SCH_PIN::PAD_RESOLUTION::MAPPED;
    wxString pad = aPin->GetEffectivePadNumber( aPath, wxEmptyString, fpId, &pads, &state );

    if( state == SCH_PIN::PAD_RESOLUTION::UNMAPPED )
    {
        aStatus = "unmapped";
        return {};
    }

    aStatus = "mapped";
    return toStrings( ExpandStackedPinNotation( pad ) );
}


const std::set<wxString>& PAD_RESOLVER::FootprintPads( const wxString& aFootprintId )
{
    auto it = m_cache.find( aFootprintId );

    if( it != m_cache.end() )
        return it->second;

    std::set<wxString>& pads = m_cache[aFootprintId];

    if( m_kiway && m_project )
    {
        // a name without its library is looked up in all of them
        if( !aFootprintId.Contains( wxS( ":" ) ) )
            KopenapiEnsureFootprintLibraries( m_kiway );
        else if( m_cache.size() == 1 )
            KopenapiEnsureFootprintAdapter( m_kiway );   // first lookup of this call

        if( KIFACE* cvpcb = m_kiway->KiFACE( KIWAY::FACE_CVPCB ) )
        {
            typedef void ( *PAD_NUMBERS_FN )( const wxString&, PROJECT*, std::set<wxString>& );

            if( auto fetch = (PAD_NUMBERS_FN) cvpcb->IfaceOrAddress( KIFACE_FOOTPRINT_PAD_NUMBERS ) )
                fetch( aFootprintId, m_project, pads );
        }
    }

    return pads;
}


bool PAD_RESOLVER::FootprintExists( const wxString& aFootprintId )
{
    // loads the library, which the link test expects
    if( !FootprintPads( aFootprintId ).empty() )
        return true;

    KIFACE* cvpcb = m_kiway && m_project ? m_kiway->KiFACE( KIWAY::FACE_CVPCB ) : nullptr;

    if( !cvpcb )
        return false;

    KIFACE_TEST_FOOTPRINT_LINK_SERVICE::Type test = GetKifaceService<KIFACE_TEST_FOOTPRINT_LINK_SERVICE>( cvpcb );
    return test && test( aFootprintId, m_project ) == 0;
}


std::vector<std::string> staleConnectivitySheets( SCHEMATIC* aSchematic )
{
    std::vector<std::string> stale;

    if( !ADVANCED_CFG::GetCfg().m_ConnectivityEngine )
        return stale;

    const SCH_CONNECTIVITY::FACADE& connectivity = aSchematic->Connectivity();
    const auto&                     revisions = connectivity.Published().Auxiliary().ScreenRevisions();

    // The facade hides every instance whose screen revision differs from the published one
    for( const SCH_SHEET_PATH& path : aSchematic->Hierarchy() )
    {
        const SCH_SCREEN* screen = path.LastScreen();

        if( !screen )
            continue;

        const auto revision = revisions.find( screen->ConnectivityId() );

        if( revision == revisions.end() || revision->second != screen->ConnectivityRevision()
            || !connectivity.Keys().FindInstance( path.Path() ) )
        {
            stale.push_back( sheetPath( path ) );
        }
    }

    return stale;
}


void ensureConnectivity( SCHEMATIC* aSchematic )
{
    std::vector<std::string> before = staleConnectivitySheets( aSchematic );

    if( before.empty() )
        return;

    // A leased reader never rebuilds: the document's owner keeps connectivity current after
    // every edit, so a stale sheet here means the owner has not got to it yet
    if( !MODEL_THREAD::MayWrite() )
    {
        throw KOPENAPI_RETRY_LATER( "connectivity is being rebuilt; retry", CONNECTIVITY_RETRY_AFTER_S,
                                    { { "stale_sheets", before } } );
    }

    std::string cause;

    try
    {
        aSchematic->RebuildConnectivity();
    }
    catch( const std::exception& e )
    {
        cause = e.what();
    }

    const std::vector<std::string> stale = staleConnectivitySheets( aSchematic );

    if( stale.empty() )
        return;

    nlohmann::json detail = { { "stale_sheets", stale } };

    if( !cause.empty() )
        detail["cause"] = cause;

    throw KOPENAPI_RETRY_LATER( "connectivity is being rebuilt; retry", CONNECTIVITY_RETRY_AFTER_S, detail );
}


std::vector<NET_ENTRY> collectNets( SCHEMATIC* aSchematic )
{
    ensureConnectivity( aSchematic );

    std::vector<NET_ENTRY> nets;

    if( ADVANCED_CFG::GetCfg().m_ConnectivityEngine )
    {
        std::map<KIID_PATH, SCH_SHEET_PATH> paths;

        for( const SCH_SHEET_PATH& path : aSchematic->Hierarchy() )
            paths.emplace( path.Path(), path );

        for( const SCH_CONNECTIVITY::NET_GROUP& group : aSchematic->Connectivity().GetNetMap() )
        {
            NET_ENTRY entry;
            entry.name = str( UnescapeString( group.name ) );

            for( const SCH_CONNECTIVITY::NET_VIEW& view : group.instances )
            {
                if( !view.IsNet() )
                    continue;

                auto path = paths.find( view.Instance() );

                if( path == paths.end() )
                    continue;

                entry.instances.push_back( { path->second, view.Items(), str( UnescapeString( view.Name( true ) ) ) } );
            }

            nets.push_back( std::move( entry ) );
        }
    }
    else
    {
        for( const auto& [key, subgraphs] : aSchematic->ConnectionGraph()->GetNetMap() )
        {
            NET_ENTRY entry;
            entry.name = str( UnescapeString( key.Name ) );

            for( const CONNECTION_SUBGRAPH* subgraph : subgraphs )
            {
                std::vector<SCH_ITEM*> items( subgraph->GetItems().begin(), subgraph->GetItems().end() );
                entry.instances.push_back( { subgraph->GetSheet(), items, str( UnescapeString( subgraph->GetNetName() ) ) } );
            }

            nets.push_back( std::move( entry ) );
        }
    }

    std::sort( nets.begin(), nets.end(),
               []( const NET_ENTRY& a, const NET_ENTRY& b ) { return KopenapiNaturalLess( a.name, b.name ); } );

    for( size_t i = 0; i < nets.size(); ++i )
        nets[i].code = static_cast<int>( i + 1 );

    return nets;
}


bool isRailSymbol( const SCH_SYMBOL* aSymbol )
{
    return aSymbol && aSymbol->IsPower()
           && aSymbol->GetLibId().GetLibItemName().wx_str().CmpNoCase( wxS( "PWR_FLAG" ) ) != 0;
}


std::string pinId( const SCH_PIN* aPin, const SCH_SHEET_PATH& aPath )
{
    SCH_SYMBOL* sym = pinSymbol( aPin );
    return ( sym ? str( sym->GetRef( &aPath, false ) ) : std::string() ) + "." + str( aPin->GetNumber() );
}


/// @brief Pins of a net across all its instances, one per REF.PIN: multi-unit symbols repeat shared
/// (e.g. power) pins in every unit; the netlist exporter lists them once as well.
std::vector<std::pair<const SCH_PIN*, SCH_SHEET_PATH>> netPins( const NET_ENTRY& aNet )
{
    std::vector<std::pair<const SCH_PIN*, SCH_SHEET_PATH>> pins;
    std::set<std::string>                                  seen;

    for( const NET_INSTANCE& inst : aNet.instances )
    {
        for( SCH_ITEM* item : inst.items )
        {
            if( item->Type() == SCH_PIN_T && seen.insert( pinId( static_cast<SCH_PIN*>( item ), inst.path ) ).second )
                pins.emplace_back( static_cast<SCH_PIN*>( item ), inst.path );
        }
    }

    return pins;
}


std::string netRole( const NET_ENTRY& aNet )
{
    std::string role = KopenapiNetRoleFromName( aNet.name )["role"];

    if( role == "signal" )
    {
        for( const auto& [pin, path] : netPins( aNet ) )
        {
            if( isRailSymbol( pinSymbol( pin ) ) )
                return "power";
        }
    }

    return role;
}

} // namespace kopenapi_sch
