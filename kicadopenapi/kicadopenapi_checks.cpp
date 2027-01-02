#include "kicadopenapi_checks.h"

#include <kicadopenapi_util.h>
#include <widgets/report_severity.h>

#include <algorithm>
#include <map>
#include <set>
#include <string>
#include <vector>


// violations a page of a check lists at most; full: true lists all
static constexpr int CHECK_PAGE_MAX = 100000;


bool KopenapiSeverityMask( const nlohmann::json& aArgs, int& aMask )
{
    aMask = RPT_SEVERITY_ERROR | RPT_SEVERITY_WARNING;

    if( !aArgs.contains( "severity" ) )
        return true;

    if( !aArgs["severity"].is_array() )
        return false;

    aMask = 0;

    for( const nlohmann::json& name : aArgs["severity"] )
    {
        if( name == "error" )
            aMask |= RPT_SEVERITY_ERROR;
        else if( name == "warning" )
            aMask |= RPT_SEVERITY_WARNING;
        else if( name == "exclusion" )
            aMask |= RPT_SEVERITY_EXCLUSION;
        else
            return false;
    }

    return aMask != 0;
}


nlohmann::json KopenapiCheckSchema( nlohmann::json aExtra )
{
    nlohmann::json properties = R"json({
        "severity":{"type":"array","items":{"type":"string","enum":["error","warning","exclusion"]},
                    "default":["error","warning"]},
        "type":{"oneOf":[{"type":"string"},{"type":"array","items":{"type":"string"}}],"description":"glob on the violation type, e.g. pin_not_connected, clearance, {shorting_items,clearance}; or a list of globs; !glob leaves those types out (\"!track_dangling\", alone: every other type); globs that matched no violation in type_unmatched"},
        "group":{"type":"boolean","default":false,"description":"one row per type, severity and description: count, example (the first violation), items (names of what it is about, the first 20; items_total)"},
        "unconnected_limit":{"type":"integer","default":50,"description":"unconnected items listed"}})json"_json;

    for( const auto& [key, value] : aExtra.items() )
        properties[key] = value;

    return KopenapiPagedSchema( properties, 100, CHECK_PAGE_MAX );
}


static std::vector<nlohmann::json> groupViolations( const std::vector<nlohmann::json>& aRows )
{
    constexpr size_t NAMES = 20;

    std::vector<nlohmann::json>                  groups;
    std::vector<std::set<std::string>>           names;
    std::map<std::vector<nlohmann::json>, size_t> groupOf;

    for( const nlohmann::json& v : aRows )
    {
        const std::vector<nlohmann::json> key = { v.value( "type", std::string() ), v.value( "severity", std::string() ),
                                                  v.value( "description", std::string() ), v.value( "excluded", false ) };
        const auto [it, added] = groupOf.try_emplace( key, groups.size() );

        if( added )
        {
            groups.push_back( { { "type", key[0] }, { "severity", key[1] }, { "description", key[2] }, { "count", 0 },
                                { "items", nlohmann::json::array() }, { "example", v } } );

            if( key[3] )
                groups.back()["excluded"] = true;

            for( const char* same : { "type", "severity", "description", "excluded" } )
                groups.back()["example"].erase( same );

            names.emplace_back();
        }

        nlohmann::json& group = groups[it->second];
        group["count"] = group["count"].get<int>() + 1;

        for( const nlohmann::json& item : v.value( "items", nlohmann::json::array() ) )
        {
            const std::string name = item.value( "description", std::string() );

            if( names[it->second].insert( name ).second && group["items"].size() < NAMES )
                group["items"].push_back( name );
        }
    }

    for( size_t i = 0; i < groups.size(); ++i )
        groups[i]["items_total"] = names[i].size();

    return groups;
}


nlohmann::json KopenapiCheckResult( const std::vector<nlohmann::json>& aViolations,
                                    const std::vector<nlohmann::json>& aUnconnected,
                                    const nlohmann::json& aIgnoredChecks, const nlohmann::json& aArgs )
{
    int                        errors = 0, warnings = 0, excluded = 0;
    std::map<std::string, int> byType;
    nlohmann::json             typeArgs = nlohmann::json::object();

    if( aArgs.contains( "type" ) )
        typeArgs[aArgs["type"].is_array() ? "types" : "type"] = aArgs["type"];

    KOPENAPI_REF_FILTER         typeFilter( typeArgs, "type", "types" );
    std::vector<nlohmann::json> rows;

    for( const nlohmann::json& v : aViolations )
    {
        const std::string type = v.value( "type", std::string() );

        if( v.value( "excluded", false ) )
            excluded++;
        else if( v.value( "severity", std::string() ) == "error" )
            errors++;
        else
            warnings++;

        byType[type]++;

        if( typeFilter.Match( type ) )
            rows.push_back( v );
    }

    if( aArgs.value( "group", false ) )
        rows = groupViolations( rows );

    nlohmann::json types = nlohmann::json::object();

    for( const auto& [type, count] : byType )
        types[type] = count;

    const size_t   limit = (size_t) std::clamp( aArgs.value( "unconnected_limit", 50 ), 0, 100000 );
    nlohmann::json unconnected = nlohmann::json::array();

    for( size_t i = 0; i < aUnconnected.size() && i < limit; ++i )
        unconnected.push_back( aUnconnected[i] );

    nlohmann::json result = KopenapiPage( rows, aArgs, 100, CHECK_PAGE_MAX );
    result["summary"] = { { "errors", errors },
                          { "warnings", warnings },
                          { "excluded", excluded },
                          { "by_type", types },
                          { "unconnected_items", aUnconnected.size() } };
    result["unconnected"] = unconnected;

    if( !typeFilter.Empty() )
        result["type_unmatched"] = typeFilter.Unmatched();

    result["ignored_checks"] = aIgnoredChecks;
    return result;
}
