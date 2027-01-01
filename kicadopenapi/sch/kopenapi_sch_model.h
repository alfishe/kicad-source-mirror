/// @file kopenapi_sch_model.h
/// @brief kicadopenapi schematic model helpers shared by the sch_* methods (eeschema kiface):
/// nets from the same source KiCad's netlist exporter uses, pins per sheet instance.
#ifndef KOPENAPI_SCH_MODEL_H
#define KOPENAPI_SCH_MODEL_H

#include <map>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include <json_common.h>
#include <core/typeinfo.h>
#include <sch_sheet_path.h>
#include <wx/string.h>

class KIWAY;
class PROJECT;
class SCHEMATIC;
class SCH_ITEM;
class SCH_PIN;
class SCH_SHEET_PIN;
class SCH_SYMBOL;

namespace kopenapi_sch
{

/// @brief One sheet instance of a net
struct NET_INSTANCE
{
    SCH_SHEET_PATH         path;
    std::vector<SCH_ITEM*> items;
    std::string            localName;
};


/// @brief A net with its instances, from the same source KiCad's netlist exporter uses
struct NET_ENTRY
{
    std::string               name;
    int                       code = 0;   ///< 1-based, in name order; valid for this model state
    std::vector<NET_INSTANCE> instances;
};


std::string str( const wxString& aText );

/// @brief "local" / "global" / "hierarchical" / "directive", or nullptr for non-labels
const char* labelKind( KICAD_T aType );

const char* portDirection( const SCH_SHEET_PIN* aPin );

std::string sheetPath( const SCH_SHEET_PATH& aPath );

/// @brief The sheet instance named aWanted: its path as sch_sheet_list gives it, or as ERC and nets
/// write it ("/" the root, "/Power/", the outer slashes optional); nothing when there is none
std::optional<SCH_SHEET_PATH> findSheet( const SCH_SHEET_LIST& aHierarchy, const std::string& aWanted );

/// @brief aGlob matches the sheet's path in either of these forms (an empty glob: every sheet)
bool sheetMatches( const std::string& aGlob, const SCH_SHEET_PATH& aPath );

SCH_SYMBOL* pinSymbol( const SCH_PIN* aPin );

/// @brief A power symbol that names a rail (+5V, GND); PWR_FLAG is a power symbol only marking a net for ERC
bool isRailSymbol( const SCH_SYMBOL* aSymbol );

/// @brief REF.PIN of a pin on a sheet instance
std::string pinId( const SCH_PIN* aPin, const SCH_SHEET_PATH& aPath );

/// @brief Footprint pads of symbol pins, resolved exactly like KiCad's netlist exporter
/// (NETLIST_EXPORTER_BASE::resolvePadNumbers): the symbol's footprint is looked up through the
/// cvpcb kiface and the pin's pad map applied.  A pin without a pad in its footprint is
/// "unmapped" and the exporter leaves it out of the netlist.  One instance per call (caches
/// footprint pad sets).
class PAD_RESOLVER
{
public:
    PAD_RESOLVER( KIWAY* aKiway, PROJECT* aProject ) : m_kiway( aKiway ), m_project( aProject ) {}

    /// @brief aStatus: mapped | unmapped | no_footprint | footprint_not_found
    std::vector<std::string> Resolve( const SCH_PIN* aPin, const SCH_SHEET_PATH& aPath, std::string& aStatus );

    /// @brief Numbered pads of a library footprint (LIB:NAME); empty when not found or when it has none
    const std::set<wxString>& FootprintPads( const wxString& aFootprintId );

    /// @brief True when the libraries have the footprint, with numbered pads or without (a plain hole, a logo)
    bool FootprintExists( const wxString& aFootprintId );

private:

    KIWAY*                                  m_kiway;
    PROJECT*                                m_project;
    std::map<wxString, std::set<wxString>> m_cache;
};

/// @brief Pin card; with a resolver also its footprint pads and pad_status
nlohmann::json pinJson( const SCH_PIN* aPin, const SCH_SHEET_PATH& aPath, PAD_RESOLVER* aPads = nullptr );

constexpr int CONNECTIVITY_RETRY_AFTER_S = 2;

/// @brief Sheet instances the published connectivity does not cover at their screen's current
/// revision (the engine leaves them out of every net query); empty when it is complete
std::vector<std::string> staleConnectivitySheets( SCHEMATIC* aSchematic );

/// @brief Every connectivity read goes through this first: an edit not yet published is
/// published now (synchronous rebuild on the main thread).  Throws KOPENAPI_RETRY_LATER (503
/// "connectivity is being rebuilt; retry", retry_after_s, error.detail.stale_sheets) when the
/// connectivity still cannot be complete, so no reader answers with partial nets.
void ensureConnectivity( SCHEMATIC* aSchematic );

/// @brief All nets, natural name order, code = 1-based position (ensureConnectivity first)
std::vector<NET_ENTRY> collectNets( SCHEMATIC* aSchematic );

/// @brief Role of a net: name heuristics (KopenapiNetRoleFromName) plus graph facts — a power symbol on
/// a net with a signal-like name makes it "power".  Hidden power_in pins alone do not (designs
/// converted from other tools put them on every package).
std::string netRole( const NET_ENTRY& aNet );

/// @brief Pins of a net, one per REF.PIN (multi-unit symbols repeat shared pins per unit)
std::vector<std::pair<const SCH_PIN*, SCH_SHEET_PATH>> netPins( const NET_ENTRY& aNet );

} // namespace kopenapi_sch

#endif
