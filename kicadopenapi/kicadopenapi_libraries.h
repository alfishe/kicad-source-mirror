/// @file kicadopenapi_libraries.h
/// @brief kicadopenapi helpers shared by the library methods (sch_lib_list, pcb_lib_list).
#ifndef KICADOPENAPI_LIBRARIES_H
#define KICADOPENAPI_LIBRARIES_H

#include <functional>

#include <json_common.h>
#include <kicommon.h>
#include <wx/string.h>

class KIWAY;
class LIBRARY_MANAGER_ADAPTER;
class PROJECT;
struct KOPENAPI_RESULT;


/// @brief The library tables behind an adapter — global and project — with their path, whether they
/// loaded, the error if not, and nested "Table" rows with their own status.  A broken table
/// otherwise only shows as "no libraries".  aErrors is incremented per broken table / row.
KICOMMON_API nlohmann::json KopenapiLibraryTables( const LIBRARY_MANAGER_ADAPTER& aAdapter, int& aErrors );

/// @brief Warn (wxLogWarning -> the error journal) when KiCad's global symbol / footprint library
/// tables would leave this process without libraries: table file missing, unreadable or empty,
/// a nested "Table" row naming a missing file, or library paths (e.g. ${KICAD10_SYMBOL_DIR})
/// resolving to a missing directory.  Seen with development builds sharing one settings
/// directory: a table pointing into another build's bundle that no longer exists.
KICOMMON_API void KopenapiCheckGlobalLibraryTables();

/// @brief Loads a library now (LoadLibraryEntry); a failure is logged as the error the libraries'
/// status bar shows, so the call that loaded it answers it (load_errors)
KICOMMON_API void KopenapiLoadLibraryLogged( LIBRARY_MANAGER_ADAPTER& aAdapter, const wxString& aNickname );

/// @brief Make sure the footprint libraries of the current project are loaded (from any kiface; the
/// adapter lives in the shared library manager).  A project switch aborts running loads but
/// leaves a per-library status behind, and cvpcb's lookups (ERC footprint links, netlist pad
/// resolution) then skip loading: every footprint looks missing (seen: 161 vs 3 ERC
/// footprint_link_issues after a DRC in the previous project).
///
/// aKiway: see KopenapiEnsureFootprintAdapter
KICOMMON_API void KopenapiEnsureFootprintLibraries( KIWAY* aKiway = nullptr );

/// @brief The footprint adapter without loading any library: enough for lookups that load the one library
/// they need (cvpcb's pad numbers).  A load already running is waited for.
///
/// With aKiway, the adapter is created by pcbnew if nobody has created it yet: it is one object per
/// process, made by whichever kiface asks first, and its footprint cache lives in statics of that
/// kiface's copy of pcbcommon.  Made by cvpcb (ERC), pcbnew's library search would see empty libraries.
KICOMMON_API LIBRARY_MANAGER_ADAPTER* KopenapiEnsureFootprintAdapter( KIWAY* aKiway = nullptr );

/// @brief pcbnew names the function that creates its footprint adapter (at static initialisation)
KICOMMON_API bool KopenapiSetFootprintAdapterFactory( void ( *aFactory )( KIWAY& ) );


/// @brief One kind of library table for the *_lib_table_add / _remove / _set methods
struct KOPENAPI_LIB_TABLE_KIND
{
    LIBRARY_MANAGER_ADAPTER*                       adapter = nullptr;
    std::function<wxString( const wxString& )>     guessType;      ///< plugin type of a library path
    std::function<bool( const wxString& )>         isType;         ///< a plugin type name of this kind
    std::function<wxString( const wxString& )>     nicknameOf;     ///< the Add Library nickname of a path
};

/// @brief Library Tables dialog edits through EditLibraryTable: add a row, remove one, change one
KICOMMON_API KOPENAPI_RESULT KopenapiLibTableAdd( PROJECT& aProject, const KOPENAPI_LIB_TABLE_KIND& aKind,
                                                  const nlohmann::json& aArgs );
KICOMMON_API KOPENAPI_RESULT KopenapiLibTableRemove( PROJECT& aProject, const KOPENAPI_LIB_TABLE_KIND& aKind,
                                                     const nlohmann::json& aArgs );
KICOMMON_API KOPENAPI_RESULT KopenapiLibTableSet( PROJECT& aProject, const KOPENAPI_LIB_TABLE_KIND& aKind,
                                                  const nlohmann::json& aArgs );

/// @brief The argument schema of KopenapiLibTableAdd / Remove / Set ("add", "remove", "set")
KICOMMON_API nlohmann::json KopenapiLibTableSchema( const std::string& aOperation );

#endif
