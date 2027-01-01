/// @file methods_sch_inventory.cpp
/// @brief kicadopenapi schematic statistics, inventories and net cards (docs/api/design-analysis-api.md):
/// sch_stats, sch_sheet_list, sch_symbol_list, sch_net_list, sch_net_get.
///
/// Symbols and nets are reported per sheet *instance* (a reused sheet yields distinct
/// references and net members per instance), using the same connection graph KiCad's
/// netlist exporter uses.  Drawing items (wires, labels, ...) are counted per file.
#include "kopenapi_sch.h"
#include "kopenapi_sch_model.h"

#include <advanced_config.h>
#include <api/sch_context.h>
#include <connectivity/conn_facade.h>
#include <connection_graph.h>
#include <kicadopenapi_util.h>
#include <netclass.h>
#include <project.h>
#include <project/net_settings.h>
#include <project/project_file.h>
#include <sch_label.h>
#include <sch_line.h>
#include <sch_pin.h>
#include <sch_screen.h>
#include <sch_sheet.h>
#include <sch_sheet_path.h>
#include <sch_sheet_pin.h>
#include <sch_symbol.h>
#include <schematic.h>
#include <string_utils.h>

#include <algorithm>
#include <fstream>
#include <map>
#include <set>
#include <sstream>


using namespace kopenapi_sch;


/// @brief Count the drawing items of a .kicad_sch file as written on disk (top-level S-expression
/// nodes), named like the model counts.  KiCad's loader normalises older files (merges
/// colinear wire/bus segments, adds implied junctions), so the model and the file can differ.
/// Returns false for unreadable or non-S-expression files.
static bool countFileItems( const std::string& aPath, std::map<std::string, int>& aItems )
{
    std::ifstream in( aPath, std::ios::binary );

    if( !in )
        return false;

    std::stringstream buffer;
    buffer << in.rdbuf();
    const std::string text = buffer.str();

    if( text.find( "(kicad_sch" ) == std::string::npos )
        return false;

    static const std::map<std::string, std::string> names = {
        { "wire", "wires" },             { "bus", "buses" },
        { "bus_entry", "bus_wire_entries" }, { "junction", "junctions" },
        { "no_connect", "no_connects" }, { "text", "texts" },
        { "text_box", "text_boxes" },    { "table", "tables" },
        { "image", "images" },           { "label", "labels_local" },
        { "global_label", "labels_global" }, { "hierarchical_label", "labels_hierarchical" },
        { "directive_label", "labels_directive" }, { "netclass_flag", "labels_directive" },
        { "rectangle", "shapes" },       { "circle", "shapes" },
        { "arc", "shapes" },             { "bezier", "shapes" },
        { "rule_area", "shapes" },       { "sheet", "sheet_symbols" } };

    int         depth = 0;
    std::string parent;   ///< head of the current depth-2 node
    int         points = 0;
    bool        inString = false;

    for( size_t i = 0; i < text.size(); ++i )
    {
        const char c = text[i];

        if( inString )
        {
            if( c == '\\' )
                ++i;
            else if( c == '"' )
                inString = false;

            continue;
        }

        if( c == '"' )
        {
            inString = true;
        }
        else if( c == '(' )
        {
            ++depth;
            size_t end = i + 1;

            while( end < text.size() && ( std::isalnum( static_cast<unsigned char>( text[end] ) ) || text[end] == '_' ) )
                ++end;

            const std::string head = text.substr( i + 1, end - i - 1 );

            if( depth == 2 )
            {
                parent = head;
                points = 0;
            }
            else if( depth == 3 && parent == "sheet" && head == "pin" )
            {
                aItems["sheet_pins"]++;
            }
            else if( depth == 4 && parent == "polyline" && head == "xy" )
            {
                ++points;
            }
        }
        else if( c == ')' )
        {
            if( depth == 2 )
            {
                // (polyline) with two points is a graphic line, otherwise a shape
                if( parent == "polyline" )
                    aItems[points == 2 ? "graphic_lines" : "shapes"]++;
                else if( auto it = names.find( parent ); it != names.end() )
                    aItems[it->second]++;

                parent.clear();
            }

            --depth;
        }
    }

    return true;
}


static KOPENAPI_RESULT h_sch_stats( KOPENAPI_CONTEXT& aCtx, const nlohmann::json& aArgs )
{
    std::shared_ptr<SCH_CONTEXT> context = KopenapiSchContext( aCtx );

    if( !context )
        return KopenapiNoSchematic();

    SCHEMATIC*           schematic = context->GetSchematic();
    const SCH_SHEET_LIST hierarchy = schematic->Hierarchy();

    // ---- drawing items, per file: unique screens of the real hierarchy (the virtual root
    // that holds top-level sheets has no content of its own) ----
    std::map<std::string, int> items;
    std::vector<SCH_SCREEN*>   screens;

    for( const SCH_SHEET_PATH& path : hierarchy )
    {
        if( std::find( screens.begin(), screens.end(), path.LastScreen() ) == screens.end() )
            screens.push_back( path.LastScreen() );
    }

    for( SCH_SCREEN* screen : screens )
    {
        for( SCH_ITEM* item : screen->Items() )
        {
            switch( item->Type() )
            {
            case SCH_LINE_T:
            {
                SCH_LINE* line = static_cast<SCH_LINE*>( item );
                items[line->IsWire() ? "wires" : line->IsBus() ? "buses" : "graphic_lines"]++;
                break;
            }
            case SCH_BUS_WIRE_ENTRY_T: items["bus_wire_entries"]++; break;
            case SCH_BUS_BUS_ENTRY_T:  items["bus_bus_entries"]++;  break;
            case SCH_JUNCTION_T:       items["junctions"]++;        break;
            case SCH_NO_CONNECT_T:     items["no_connects"]++;      break;
            case SCH_TEXT_T:           items["texts"]++;            break;
            case SCH_TEXTBOX_T:        items["text_boxes"]++;       break;
            case SCH_TABLE_T:          items["tables"]++;           break;
            case SCH_BITMAP_T:         items["images"]++;           break;
            case SCH_SHAPE_T:          items["shapes"]++;           break;
            case SCH_SHEET_T:
                items["sheet_symbols"]++;
                items["sheet_pins"] += static_cast<int>( static_cast<SCH_SHEET*>( item )->GetPins().size() );
                break;
            default:
                if( const char* kind = labelKind( item->Type() ) )
                    items[std::string( "labels_" ) + kind]++;
                break;
            }
        }
    }

    // ---- symbols, per instance ----
    int                        instances = 0, power = 0, unannotated = 0, dnp = 0, notInBom = 0, notOnBoard = 0;
    int                        multiUnit = 0, pinsTotal = 0;
    std::set<std::string>      components;
    std::map<std::string, int> libraries;
    size_t                     depth = 0;

    for( const SCH_SHEET_PATH& path : hierarchy )
    {
        depth = std::max( depth, path.size() );

        for( SCH_ITEM* item : path.LastScreen()->Items().OfType( SCH_SYMBOL_T ) )
        {
            SCH_SYMBOL* sym = static_cast<SCH_SYMBOL*>( item );
            instances++;

            if( sym->IsPower() )
            {
                power++;
                continue;
            }

            const std::string ref = str( sym->GetRef( &path, false ) );
            components.insert( ref );
            unannotated += ( !ref.empty() && ref.back() == '?' ) ? 1 : 0;
            dnp += sym->GetDNP( &path ) ? 1 : 0;
            notInBom += sym->GetExcludedFromBOM( &path ) ? 1 : 0;
            notOnBoard += sym->GetExcludedFromBoard( &path ) ? 1 : 0;
            multiUnit += sym->IsMultiUnit() ? 1 : 0;
            pinsTotal += static_cast<int>( sym->GetPins( &path ).size() );
            libraries[str( sym->GetLibId().GetLibNickname() )]++;
        }
    }

    // ---- nets, from the connection graph ----
    int netsTotal = 0, withPins = 0, singlePin = 0, noPins = 0, inNetlist = 0;
    std::map<std::string, int> roles, padStatus;
    PAD_RESOLVER               pads( aCtx.kiway, &schematic->Project() );
    const bool                 resolvePads = aArgs.value( "resolve_pads", false );

    for( const NET_ENTRY& net : collectNets( schematic ) )
    {
        netsTotal++;
        auto pins = netPins( net );
        int  realPins = 0;
        bool exported = false;

        for( const auto& [pin, path] : pins )
        {
            SCH_SYMBOL* sym = pinSymbol( pin );

            if( sym && sym->IsPower() )
                continue;

            if( resolvePads )
            {
                std::string status;
                exported |= !pads.Resolve( pin, path, status ).empty();
                padStatus[status]++;
            }

            realPins++;
        }

        inNetlist += exported ? 1 : 0;

        roles[netRole( net )]++;

        // "with pins" = at least one component pin (power symbols alone do not count): the nets
        // the netlist exporter writes
        if( realPins == 0 )
            noPins++;
        else
            withPins++;

        singlePin += realPins == 1 ? 1 : 0;
    }

    // ---- the same items as written on disk, when asked ----
    const std::string source = aArgs.value( "source", std::string( "model" ) );

    if( source != "model" && source != "file" && source != "both" )
        return KOPENAPI_RESULT::Error( 400, "source must be model, file or both" );

    std::map<std::string, int> onDisk;
    nlohmann::json             unreadable = nlohmann::json::array();

    if( source != "model" )
    {
        for( SCH_SCREEN* screen : screens )
        {
            if( !countFileItems( str( screen->GetFileName() ), onDisk ) )
                unreadable.push_back( str( screen->GetFileName() ) );
        }
    }

    nlohmann::json roleCounts = nlohmann::json::object();

    for( const auto& [role, count] : roles )
        roleCounts[role] = count;

    nlohmann::json libs = nlohmann::json::object();

    for( const auto& [lib, count] : libraries )
        libs[lib.empty() ? "(none)" : lib] = count;

    nlohmann::json result = {
              { "document", str( context->GetCurrentFileName() ) },
              { "sheets",
                { { "files", screens.size() },
                  { "instances", hierarchy.size() },
                  { "top_level", schematic->GetTopLevelSheets().size() },
                  { "depth", depth } } },
              { "symbols",
                { { "instances", instances },
                  { "power", power },
                  { "components", components.size() },
                  { "pins", pinsTotal },
                  { "multi_unit", multiUnit },
                  { "unannotated", unannotated },
                  { "dnp", dnp },
                  { "excluded_from_bom", notInBom },
                  { "excluded_from_board", notOnBoard },
                  { "by_library", libs } } },
              { "items_per_file", items },
              { "nets",
                { { "total", netsTotal },
                  { "with_pins", withPins },
                  { "without_pins", noPins },
                  { "single_pin", singlePin },
                  { "power", roles["power"] },
                  { "ground", roles["ground"] },
                  { "by_role", roleCounts } } } };

    if( resolvePads )
    {
        result["nets"]["in_netlist"] = inNetlist;
        result["pins_by_pad_status"] = padStatus;
    }

    if( source == "file" )
    {
        result["items_per_file"] = onDisk;
        result["items_source"] = "file";
    }
    else if( source == "both" )
    {
        // What KiCad's loader changed (or the user since the last save): model minus disk
        nlohmann::json delta = nlohmann::json::object();
        std::set<std::string> keys;

        for( const auto& [k, v] : items )
            keys.insert( k );

        for( const auto& [k, v] : onDisk )
            keys.insert( k );

        for( const std::string& k : keys )
        {
            const int m = items.count( k ) ? items.at( k ) : 0;
            const int d = onDisk.count( k ) ? onDisk.at( k ) : 0;

            if( m != d )
                delta[k] = m - d;
        }

        result["items_on_disk"] = onDisk;
        result["model_minus_disk"] = delta;
    }

    if( !unreadable.empty() )
        result["unreadable_files"] = unreadable;

    return KOPENAPI_RESULT::Ok( result );
}


static KOPENAPI_RESULT h_sch_sheet_list( KOPENAPI_CONTEXT& aCtx, const nlohmann::json& aArgs )
{
    std::shared_ptr<SCH_CONTEXT> context = KopenapiSchContext( aCtx );

    if( !context )
        return KopenapiNoSchematic();

    const std::string                   glob = aArgs.value( "path", std::string() );
    const std::optional<SCH_SHEET_PATH> shown = context->GetCurrentSheet();
    std::vector<nlohmann::json>         rows;

    for( const SCH_SHEET_PATH& path : context->GetSchematic()->Hierarchy() )
    {
        const std::string human = sheetPath( path );

        if( !sheetMatches( glob, path ) )
            continue;

        int symbols = 0;

        for( SCH_ITEM* item : path.LastScreen()->Items().OfType( SCH_SYMBOL_T ) )
            symbols += static_cast<SCH_SYMBOL*>( item )->IsPower() ? 0 : 1;

        nlohmann::json ports = nlohmann::json::array();
        const SCH_SHEET* sheet = path.Last();

        if( path.size() > 1 )
        {
            for( const SCH_SHEET_PIN* pin : sheet->GetPins() )
                ports.push_back( { { "name", str( UnescapeString( pin->GetText() ) ) }, { "direction", portDirection( pin ) } } );
        }

        rows.push_back( { { "path", human },
                          { "name", path.size() > 1 ? str( sheet->GetName() ) : std::string( "/" ) },
                          { "file", str( path.LastScreen()->GetFileName() ) },
                          { "page", str( path.GetPageNumber() ) },
                          { "symbols", symbols },
                          { "ports", ports },
                          { "shown", shown && *shown == path },
                          { "uuid_path", str( path.Path().AsString() ) } } );
    }

    return KOPENAPI_RESULT::Ok( KopenapiPage( rows, aArgs ) );
}


static KOPENAPI_RESULT h_sch_symbol_list( KOPENAPI_CONTEXT& aCtx, const nlohmann::json& aArgs )
{
    std::shared_ptr<SCH_CONTEXT> context = KopenapiSchContext( aCtx );

    if( !context )
        return KopenapiNoSchematic();

    KOPENAPI_REF_FILTER refs( aArgs );

    if( !refs.Error().empty() )
        return KOPENAPI_RESULT::Error( 400, refs.Error() );

    const std::string valueGlob = aArgs.value( "value", std::string() );
    const std::string libGlob = aArgs.value( "lib_id", std::string() );
    const std::string sheetGlob = aArgs.value( "sheet", std::string() );
    const bool        includePower = aArgs.value( "include_power", false );
    const bool        withFields = aArgs.value( "fields", false );

    std::vector<nlohmann::json> rows;

    for( const SCH_SHEET_PATH& path : context->GetSchematic()->Hierarchy() )
    {
        const std::string sheet = sheetPath( path );

        if( !sheetMatches( sheetGlob, path ) )
            continue;

        for( SCH_ITEM* item : path.LastScreen()->Items().OfType( SCH_SYMBOL_T ) )
        {
            SCH_SYMBOL* sym = static_cast<SCH_SYMBOL*>( item );

            if( sym->IsPower() && !includePower )
                continue;

            nlohmann::json row = { { "ref", str( sym->GetRef( &path, false ) ) },
                                   { "value", str( sym->GetValue( &path, FOR_GUI ) ) },
                                   { "lib_id", str( sym->GetLibId().Format() ) },
                                   { "footprint", str( sym->GetFootprintFieldText( &path, FOR_GUI ) ) },
                                   { "unit", sym->GetUnit() },
                                   { "units", sym->GetUnitCount() },
                                   { "sheet", sheet },
                                   { "power", sym->IsPower() },
                                   { "dnp", sym->GetDNP( &path ) },
                                   { "in_bom", !sym->GetExcludedFromBOM( &path ) },
                                   { "on_board", !sym->GetExcludedFromBoard( &path ) },
                                   { "in_pos", !sym->GetExcludedFromPosFiles( &path ) },
                                   { "locked", sym->IsLocked() },
                                   { "x_mm", sym->GetPosition().x / schIUScale.IU_PER_MM },
                                   { "y_mm", sym->GetPosition().y / schIUScale.IU_PER_MM },
                                   { "uuid", str( sym->m_Uuid.AsString() ) } };

            if( !KopenapiGlob( valueGlob, row["value"] ) || !KopenapiGlob( libGlob, row["lib_id"] )
                || !refs.Match( row["ref"] ) )
            {
                continue;
            }

            if( withFields )
            {
                nlohmann::json fields = nlohmann::json::object();

                for( const SCH_FIELD& field : sym->GetFields() )
                    fields[str( field.GetName() )] = str( field.GetShownText( &path, FOR_GUI ) );

                row["fields"] = fields;
            }

            rows.push_back( std::move( row ) );
        }
    }

    std::sort( rows.begin(), rows.end(),
               []( const nlohmann::json& a, const nlohmann::json& b )
               {
                   if( a["ref"] != b["ref"] )
                       return KopenapiNaturalLess( a["ref"], b["ref"] );

                   return a["unit"].get<int>() < b["unit"].get<int>();
               } );

    nlohmann::json page = KopenapiPage( rows, aArgs );

    if( !refs.Empty() )
        page["unmatched"] = refs.Unmatched();

    return KOPENAPI_RESULT::Ok( page );
}


/// @brief Summary of one net for lists
static nlohmann::json netRow( const NET_ENTRY& aNet, PAD_RESOLVER* aPads, NET_SETTINGS* aNetSettings )
{
    int                   pins = 0, labels = 0;
    std::set<std::string> sheets;
    const std::string     role = netRole( aNet );
    bool                  exported = false;

    for( const auto& [pin, path] : netPins( aNet ) )
    {
        SCH_SYMBOL* sym = pinSymbol( pin );

        if( sym && sym->IsPower() )
            continue;

        if( aPads )
        {
            std::string status;
            exported |= !aPads->Resolve( pin, path, status ).empty();
        }

        pins++;
    }

    for( const NET_INSTANCE& inst : aNet.instances )
    {
        sheets.insert( sheetPath( inst.path ) );

        for( SCH_ITEM* item : inst.items )
            labels += labelKind( item->Type() ) ? 1 : 0;
    }

    nlohmann::json row = { { "name", aNet.name },
                           { "code", aNet.code },
                           { "pins", pins },
                           { "sheets", sheets.size() },
                           { "labels", labels },
                           { "role", role },
                           { "power", role == "power" || role == "ground" } };

    if( aPads )
        row["in_netlist"] = exported;

    // the net class when not Default (patterns, directive labels)
    if( aNetSettings )
    {
        const wxString cls = aNetSettings->GetEffectiveNetClass( wxString::FromUTF8( aNet.name ) )->GetName();

        if( cls != NETCLASS::Default )
            row["net_class"] = str( cls );
    }

    return row;
}


static KOPENAPI_RESULT h_sch_net_list( KOPENAPI_CONTEXT& aCtx, const nlohmann::json& aRawArgs )
{
    std::string          aliasError;
    const nlohmann::json aArgs = KopenapiArgAlias( aRawArgs, "net", "name", aliasError );

    if( !aliasError.empty() )
        return KOPENAPI_RESULT::Error( 400, aliasError );

    std::shared_ptr<SCH_CONTEXT> context = KopenapiSchContext( aCtx );

    if( !context )
        return KopenapiNoSchematic();

    const std::string glob = aArgs.value( "name", std::string() );
    const int         minPins = aArgs.value( "min_pins", 0 );
    const bool        hasPower = aArgs.contains( "power" ) && aArgs["power"].is_boolean();

    std::vector<nlohmann::json> rows;

    PAD_RESOLVER pads( aCtx.kiway, &context->GetSchematic()->Project() );

    for( const NET_ENTRY& net : collectNets( context->GetSchematic() ) )
    {
        nlohmann::json row = netRow( net, aArgs.value( "resolve_pads", false ) ? &pads : nullptr,
                                     context->GetSchematic()->Project().GetProjectFile().NetSettings().get() );

        if( !KopenapiGlob( glob, row["name"] ) || row["pins"].get<int>() < minPins
            || ( hasPower && row["power"] != aArgs["power"] ) )
        {
            continue;
        }

        rows.push_back( std::move( row ) );
    }

    std::sort( rows.begin(), rows.end(),
               []( const nlohmann::json& a, const nlohmann::json& b )
               { return KopenapiNaturalLess( a["name"], b["name"] ); } );

    return KOPENAPI_RESULT::Ok( KopenapiPage( rows, aArgs ) );
}


/// pins listed per list of a net card
constexpr size_t NET_PINS_LIST_CAP = 100;


static KOPENAPI_RESULT h_sch_net_get( KOPENAPI_CONTEXT& aCtx, const nlohmann::json& aRawArgs )
{
    std::string          aliasError;
    const nlohmann::json aArgs = KopenapiArgAlias( aRawArgs, "net", "name", aliasError );

    if( !aliasError.empty() )
        return KOPENAPI_RESULT::Error( 400, aliasError );

    std::shared_ptr<SCH_CONTEXT> context = KopenapiSchContext( aCtx );

    if( !context )
        return KopenapiNoSchematic();

    const std::vector<NET_ENTRY> nets = collectNets( context->GetSchematic() );
    const NET_ENTRY*             found = nullptr;

    const std::string name = aArgs.value( "name", std::string() );
    const int         code = aArgs.value( "code", -1 );
    const std::string pin = aArgs.value( "pin", std::string() );

    if( name.empty() && code < 0 && pin.empty() )
        return KOPENAPI_RESULT::Error( 400, "give 'name', 'code' or 'pin' (REF.PIN)" );

    for( const NET_ENTRY& entry : nets )
    {
        if( ( !name.empty() && ( entry.name == name || entry.name == str( UnescapeString( name ) ) ) )
            || ( code >= 0 && entry.code == code ) )
        {
            found = &entry;
            break;
        }

        if( !pin.empty() )
        {
            for( const auto& [p, path] : netPins( entry ) )
            {
                SCH_SYMBOL* sym = pinSymbol( p );

                if( sym && str( sym->GetRef( &path, false ) ) + "." + str( p->GetNumber() ) == pin )
                {
                    found = &entry;
                    break;
                }
            }

            if( found )
                break;
        }
    }

    if( !found )
    {
        std::vector<std::string> names;

        for( const NET_ENTRY& entry : nets )
            names.push_back( entry.name );

        const std::vector<std::string> close = name.empty() ? std::vector<std::string>()
                                                            : KopenapiDidYouMean( names, str( UnescapeString( name ) ) );
        KOPENAPI_RESULT result = KOPENAPI_RESULT::Error(
                404, close.empty() ? std::string( "net not found" ) : std::string( "net not found" ) + "; did you mean '" + close.front() + "'?" );

        if( !name.empty() )
            result.body["error"]["did_you_mean"] = close;

        return result;
    }

    nlohmann::json        sheets = nlohmann::json::array();
    nlohmann::json        allPins = nlohmann::json::array();
    std::set<std::string> names = { found->name };
    std::map<std::string, nlohmann::json> byType;
    bool                  powerSymbol = false;
    std::set<std::string> seenPins;
    PAD_RESOLVER          pads( aCtx.kiway, &context->GetSchematic()->Project() );
    bool                  exported = false;

    for( const NET_INSTANCE& inst : found->instances )
    {
        const SCH_SHEET_PATH& path = inst.path;
        nlohmann::json        pins = nlohmann::json::array();
        nlohmann::json        labels = nlohmann::json::array();
        nlohmann::json        ports = nlohmann::json::array();
        int                   wires = 0, junctions = 0;

        for( SCH_ITEM* item : inst.items )
        {
            if( item->Type() == SCH_PIN_T )
            {
                // Shared pins of multi-unit symbols appear once per unit: list them once
                if( !seenPins.insert( pinId( static_cast<SCH_PIN*>( item ), path ) ).second )
                    continue;

                nlohmann::json p = pinJson( static_cast<SCH_PIN*>( item ), path, &pads );
                powerSymbol |= isRailSymbol( pinSymbol( static_cast<SCH_PIN*>( item ) ) );
                exported |= p.contains( "pads" ) && !p["pads"].empty();

                if( !p["power_symbol"].get<bool>() )
                {
                    byType[p["type"].get<std::string>()].push_back( p["pin"] );
                    allPins.push_back( p );
                }

                pins.push_back( p["pin"] );
            }
            else if( const char* kind = labelKind( item->Type() ) )
            {
                const std::string text = str( UnescapeString( static_cast<SCH_LABEL_BASE*>( item )->GetText() ) );
                nlohmann::json    entry = { { "kind", kind }, { "text", text } };

                if( item->Type() == SCH_DIRECTIVE_LABEL_T )
                {
                    for( const SCH_FIELD& field : static_cast<SCH_LABEL_BASE*>( item )->GetFields() )
                    {
                        if( field.GetUntranslatedName() == wxT( "Netclass" ) && !field.GetText().IsEmpty() )
                            entry["netclass"] = str( field.GetText() );
                        else if( field.GetUntranslatedName() == wxT( "Component Class" ) && !field.GetText().IsEmpty() )
                            entry["component_class"] = str( field.GetText() );
                    }
                }
                else
                {
                    names.insert( text );
                }

                labels.push_back( entry );
            }
            else if( item->Type() == SCH_SHEET_PIN_T )
            {
                SCH_SHEET_PIN* sp = static_cast<SCH_SHEET_PIN*>( item );
                ports.push_back( { { "sheet", str( sp->GetParent() ? static_cast<SCH_SHEET*>( sp->GetParent() )->GetName() : wxString() ) },
                                   { "port", str( UnescapeString( sp->GetText() ) ) } } );
            }
            else if( item->Type() == SCH_LINE_T )
            {
                wires++;
            }
            else if( item->Type() == SCH_JUNCTION_T )
            {
                junctions++;
            }
        }

        if( !inst.localName.empty() )
            names.insert( inst.localName );

        sheets.push_back( { { "sheet", sheetPath( path ) },
                            { "local_name", inst.localName },
                            { "pins", pins },
                            { "labels", labels },
                            { "sheet_ports", ports },
                            { "wires", wires },
                            { "junctions", junctions } } );
    }

    std::sort( allPins.begin(), allPins.end(),
               []( const nlohmann::json& a, const nlohmann::json& b )
               { return KopenapiNaturalLess( a["pin"], b["pin"] ); } );

    // Role: name heuristics + facts from the graph
    nlohmann::json inferred = KopenapiNetRoleFromName( found->name );

    if( powerSymbol )
    {
        if( inferred["role"] == "signal" )
            inferred["role"] = "power";

        inferred["basis"].push_back( "driven by a power symbol" );
    }

    if( byType.count( "Power output" ) && inferred["role"] == "signal" )
    {
        inferred["role"] = "power";
        inferred["basis"].push_back( "has power output pins" );
    }

    // Drivers vs loads by electrical type
    nlohmann::json drivers = nlohmann::json::array(), loads = nlohmann::json::array(), passive = nlohmann::json::array();

    for( const auto& [type, list] : byType )
    {
        for( const nlohmann::json& p : list )
        {
            if( type == "Output" || type == "Power output" || type == "Open collector" || type == "Open emitter"
                || type == "Bidirectional" || type == "Tri-state" )
                drivers.push_back( p );
            else if( type == "Input" || type == "Power input" )
                loads.push_back( p );
            else
                passive.push_back( p );
        }
    }

    nlohmann::json nameList = nlohmann::json::array();

    for( const std::string& n : names )
    {
        if( !n.empty() )
            nameList.push_back( n );
    }

    const KOPENAPI_LIST_CAP cap( aArgs, NET_PINS_LIST_CAP );

    for( nlohmann::json& sheet : sheets )
        cap.Put( sheet, "pins", sheet["pins"] );

    nlohmann::json card = { { "name", found->name },
                            { "code", found->code },
                            { "names", nameList },
                            { "net_class", str( context->GetSchematic()->Project().GetProjectFile().NetSettings()
                                                        ->GetEffectiveNetClass( wxString::FromUTF8( found->name ) )->GetName() ) },
                            { "in_netlist", exported },
                            { "sheets", sheets },
                            { "inferred", inferred } };

    cap.Put( card, "pins", allPins );
    cap.Put( card, "drivers", drivers );
    cap.Put( card, "loads", loads );
    cap.Put( card, "other_pins", passive );
    return KOPENAPI_RESULT::Ok( card );
}


static KOPENAPI_RESULT h_sch_netlist( KOPENAPI_CONTEXT& aCtx, const nlohmann::json& )
{
    std::shared_ptr<SCH_CONTEXT> context = KopenapiSchContext( aCtx );

    if( !context )
        return KopenapiNoSchematic();

    SCHEMATIC*   schematic = context->GetSchematic();
    PAD_RESOLVER resolver( aCtx.kiway, &schematic->Project() );

    // Components: one per reference (units merged), like the netlist exporter
    std::map<std::string, nlohmann::json> components;

    for( const SCH_SHEET_PATH& path : schematic->Hierarchy() )
    {
        for( SCH_ITEM* item : path.LastScreen()->Items().OfType( SCH_SYMBOL_T ) )
        {
            SCH_SYMBOL* sym = static_cast<SCH_SYMBOL*>( item );

            if( sym->IsPower() )
                continue;

            const std::string ref = str( sym->GetRef( &path, false ) );

            if( components.count( ref ) )
                continue;

            components[ref] = { { "ref", ref },
                                { "value", str( sym->GetValue( &path, FOR_GUI ) ) },
                                { "footprint", str( sym->GetFootprintFieldText( &path, FOR_GUI ) ) },
                                { "on_board", !sym->GetExcludedFromBoard( &path ) },
                                { "dnp", sym->GetDNP( &path ) } };
        }
    }

    nlohmann::json nets = nlohmann::json::array();
    nlohmann::json unmapped = nlohmann::json::array();

    for( const NET_ENTRY& net : collectNets( schematic ) )
    {
        std::vector<std::string> pads;

        for( const auto& [pin, path] : netPins( net ) )
        {
            SCH_SYMBOL* sym = pinSymbol( pin );

            if( !sym || sym->IsPower() )
                continue;

            std::string status;
            const std::string ref = str( sym->GetRef( &path, false ) );

            for( const std::string& pad : resolver.Resolve( pin, path, status ) )
                pads.push_back( ref + "." + pad );

            if( status == "unmapped" )
                unmapped.push_back( { { "pin", pinId( pin, path ) }, { "net", net.name } } );
        }

        std::sort( pads.begin(), pads.end(), KopenapiNaturalLess );
        pads.erase( std::unique( pads.begin(), pads.end() ), pads.end() );
        nets.push_back( { { "name", net.name }, { "code", net.code }, { "role", netRole( net ) }, { "pads", pads } } );
    }

    nlohmann::json componentList = nlohmann::json::array();

    for( auto& [ref, row] : components )
        componentList.push_back( std::move( row ) );

    return KOPENAPI_RESULT::Ok( { { "nets", nets }, { "unmapped_pins", unmapped }, { "components", componentList } } );
}


KOPENAPI_REGISTER( "sch_stats",
                   "Schematic statistics in one call: sheets (files, instances, depth), symbols (instances, "
                   "components, power, pins, DNP, unannotated, by library), wires, buses, bus entries, "
                   "junctions, labels/ports per kind, nets (total, with pins, single-pin, by role); "
                   "source=file|both counts items as written on disk (KiCad merges segments and adds "
                   "junctions when loading older files)",
                   R"json({"type":"object","properties":{
                        "source":{"type":"string","enum":["model","file","both"],"default":"model",
                                  "description":"items from the loaded model, the files on disk, or both with the difference"},
                        "resolve_pads":{"type":"boolean","default":false,
                                  "description":"resolve every pin to its footprint pads like the netlist exporter: nets.in_netlist, pins_by_pad_status (loads footprints; slower)"}}})json"_json,
                   false, h_sch_stats );

KOPENAPI_REGISTER( "sch_sheet_list",
                   "List sheet instances of the hierarchy: path, name, file, page, symbol count, ports "
                   "(sheet pins with direction), shown (the one on the editor's canvas; GUI); filter by path glob; paginated",
                   KopenapiPagedSchema( R"json({"path":{"type":"string","description":"glob on the human path, e.g. /CPU*"}})json"_json ),
                   false, h_sch_sheet_list );

KOPENAPI_REGISTER( "sch_symbol_list",
                   "List schematic symbols per sheet instance: ref, value, lib_id, footprint, unit, sheet, "
                   "DNP/BOM/board/position-file flags, with fields: true every field (name -> text as shown, e.g. LCSC, "
                   "Manufacturer_Part_Number); filter by ref/value/lib_id/sheet glob, include_power; several "
                   "parts: ref '{U1,R1?}' or refs [...], patterns that matched nothing in unmatched; paginated",
                   KopenapiPagedSchema( R"json({
                        "ref":{"type":"string","description":"glob; alternatives in braces: {U1,R1?}"},
                        "refs":{"type":"array","items":{"type":"string"},"description":"references or globs (any matches)"},
                        "value":{"type":"string"},"lib_id":{"type":"string"},
                        "sheet":{"type":"string","description":"glob on the sheet path"},
                        "include_power":{"type":"boolean","default":false},
                        "fields":{"type":"boolean","default":false,"description":"every field of each symbol (name -> shown text)"}})json"_json ),
                   false, h_sch_symbol_list );

KOPENAPI_REGISTER( "sch_net_list",
                   "List schematic nets: name, code, pin count (without power symbols), sheets spanned, "
                   "labels, role (power/ground/clock/reset/signal/unconnected), power flag, net_class (when "
                   "not Default), optional "
                   "in_netlist (has a pin with a footprint pad); filter by name glob, "
                   "min_pins, power; paginated",
                   KopenapiPagedSchema( R"json({
                        "name":{"type":"string","description":"glob, e.g. /CPU/* or *CLK*"},
                        "net":{"type":"string","description":"the same as name"},
                        "min_pins":{"type":"integer","default":0},
                        "power":{"type":"boolean"},
                        "resolve_pads":{"type":"boolean","default":false,"description":"add in_netlist per net (loads footprints; slower)"}})json"_json ),
                   false, h_sch_net_list );

KOPENAPI_REGISTER( "sch_net_get",
                   "Schematic net card: every pin (REF.PIN, pin name, electrical type, value, sheet, footprint "
                   "pads and pad_status mapped/unmapped/no_footprint like the netlist exporter), drivers "
                   "vs loads, all names along the hierarchy, per sheet instance the labels, sheet ports, wires "
                   "and junctions, inferred role with basis; the lists of pins cut to list_limit, full: true for all; "
                   "look up by name (or net), code or pin REF.PIN",
                   KOPENAPI_LIST_CAP::Schema( R"json({"type":"object","properties":{
                        "name":{"type":"string"},"net":{"type":"string","description":"the same as name"},"code":{"type":"integer"},
                        "pin":{"type":"string","description":"REF.PIN, e.g. U3.14"}}})json"_json, NET_PINS_LIST_CAP ),
                   false, h_sch_net_get );

KOPENAPI_REGISTER( "sch_netlist",
                   "Schematic netlist in one call, compact, pads resolved like KiCad's netlist exporter: "
                   "every net with role and its pads as REF.PAD, pins without a footprint pad, components "
                   "(ref, value, footprint, on_board, dnp); input for schematic/board comparison",
                   R"json({"type":"object","properties":{}})json"_json, false, h_sch_netlist );

KOPENAPI_MARK_CONCURRENT_READS( "sch_sheet_list", "sch_symbol_list" );
