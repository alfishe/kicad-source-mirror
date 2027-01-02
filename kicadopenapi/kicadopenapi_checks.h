/// @file kicadopenapi_checks.h
/// @brief kicadopenapi helpers shared by the check methods (sch_erc, pcb_drc): severity selection,
/// input schema, and the agent-facing result (summary + filtered, paginated violations).
#ifndef KICADOPENAPI_CHECKS_H
#define KICADOPENAPI_CHECKS_H

#include <json_common.h>
#include <kicommon.h>

#include <map>
#include <string>
#include <vector>


/// @brief Severity mask (RPT_SEVERITY_*) from args["severity"] (list of "error", "warning",
/// "exclusion"); default error + warning.  False on an unknown name.
KICOMMON_API bool KopenapiSeverityMask( const nlohmann::json& aArgs, int& aMask );

/// @brief Rows with a "ref"; with aGroup those equal but for it are one row, the parts in "refs"
class KOPENAPI_PART_ROWS
{
public:
    explicit KOPENAPI_PART_ROWS( bool aGroup ) : m_group( aGroup ) {}

    void Add( nlohmann::json aRow )
    {
        if( m_group )
        {
            const nlohmann::json ref = aRow["ref"];
            aRow.erase( "ref" );

            const auto [it, added] = m_rowOf.try_emplace( aRow.dump(), m_rows.size() );

            if( !added )
            {
                m_rows[it->second]["refs"].push_back( ref );
                return;
            }

            aRow["refs"] = nlohmann::json::array( { ref } );
        }

        m_rows.push_back( std::move( aRow ) );
    }

    const nlohmann::json& Rows() const { return m_rows; }

private:
    bool                          m_group;
    nlohmann::json                m_rows = nlohmann::json::array();
    std::map<std::string, size_t> m_rowOf;
};


/// @brief Input schema of a check method: severity, type glob, list limits, plus aExtra properties
KICOMMON_API nlohmann::json KopenapiCheckSchema( nlohmann::json aExtra = nlohmann::json::object() );

/// @brief { summary: {errors, warnings, excluded, by_type, unconnected_items}, violations: page,
///   unconnected: first items, ignored_checks }.  Violations are KiCad's report entries
/// (type, severity, description, items, excluded); filtered by args "type" glob, paginated.
/// group: one row per type, severity and description: count, the first one's place, the items' names.
KICOMMON_API nlohmann::json KopenapiCheckResult( const std::vector<nlohmann::json>& aViolations,
                                                 const std::vector<nlohmann::json>& aUnconnected,
                                                 const nlohmann::json& aIgnoredChecks, const nlohmann::json& aArgs );

#endif
