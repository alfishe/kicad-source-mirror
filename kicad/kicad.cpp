/*
 * This program source code file is part of KiCad, a free EDA CAD application.
 *
 * Copyright (C) 2004-2015 Jean-Pierre Charras, jp.charras at wanadoo.fr
 * Copyright The KiCad Developers, see AUTHORS.txt for contributors.
 *
 * This program is free software; you can redistribute it and/or
 * modify it under the terms of the GNU General Public License
 * as published by the Free Software Foundation; either version 2
 * of the License, or (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <https://www.gnu.org/licenses/>.
 */

/**
 * @file kicad.cpp
 * Main KiCad project manager file.
 */


#include <wx/filename.h>
#include <wx/log.h>
#include <wx/app.h>
#include <wx/stdpaths.h>
#include <wx/msgdlg.h>
#include <wx/cmdline.h>

#include <api/api_server.h>
#include <common.h>
#include <env_vars.h>
#include <file_history.h>
#include <hotkeys_basic.h>
#include <kiway.h>
#include <macros.h>
#include <paths.h>
#include <richio.h>
#include <settings/settings_manager.h>
#include <settings/kicad_settings.h>
#include <settings/common_settings.h>
#include <systemdirsappend.h>
#include <thread_pool.h>
#include <trace_helpers.h>
#include <wildcards_and_files_ext.h>
#include <confirm.h>
#if defined( KICAD_NATIVE_MODEL_PREVIEW ) && defined( __WINDOWS__ )
#include <model_preview_manager.h>
#endif

#include <git/git_backend.h>
#include <git/libgit_backend.h>
#include <cstdlib>

#include "pgm_kicad.h"
#include <kicadopenapi_journal.h>
#include <kicadopenapi_memory.h>
#include <kicadopenapi_service.h>
#include "kicad_manager_frame.h"
#include "mergetool_frame.h"

#include <wx/crt.h>
#include <wx/evtloop.h>
#include <wx/weakref.h>

#include <kiplatform/app.h>
#include <kiplatform/environment.h>

// a dummy to quiet linking with EDA_BASE_FRAME::config();
#include <kiface_base.h>

#include <libraries/library_manager.h>


KIFACE_BASE& Kiface()
{
    // This function should never be called. It is only referenced from
    // EDA_BASE_FRAME::config() and this is only provided to satisfy the
    // linker, not to be actually called. Print the diagnostic to stderr
    // and abort — throwing here lets wxApp's top-level exception handler
    // pop a second modal dialog, which defeats the point of moving the
    // diagnostic to the terminal in the first place.
    wxFprintf( stderr,
               wxT( "Unexpected call to Kiface() in kicad/kicad.cpp — a "
                    "project-manager-process code path is reaching into a "
                    "kiface stub. Re-run with KICAD_TRACE=KICAD for a "
                    "backtrace.\n" ) );
    std::abort();
}


static PGM_KICAD program;

PGM_KICAD& PgmTop()
{
    return program;
}


bool PGM_KICAD::OnPgmInit()
{
    // First: errors/warnings go to the journal (API + log file), never to dialogs
    KOPENAPI_JOURNAL::Install( "kicad" );

    App().SetAppDisplayName( wxT( "KiCad" ) );

#if defined(DEBUG)
    wxString absoluteArgv0 = wxStandardPaths::Get().GetExecutablePath();

    if( !wxIsAbsolutePath( absoluteArgv0 ) )
    {
        wxLogError( wxT( "No meaningful argv[0]" ) );
        return false;
    }
#endif

    // Initialize the git backend before trying to initialize individual programs
    SetGitBackend( new LIBGIT_BACKEND() );
    GetGitBackend()->Init();

    static const wxCmdLineEntryDesc desc[] = {
        { wxCMD_LINE_OPTION, "f", "frame", "Frame to load", wxCMD_LINE_VAL_STRING, 0 },
        { wxCMD_LINE_SWITCH, "n", "new", "New instance of KiCad, does not attempt to load previously open files",
          wxCMD_LINE_VAL_NONE, 0 },
        { wxCMD_LINE_SWITCH, nullptr, "mergetool",
          "Launch the 3-way merge tool. Expects four positional args: "
          "ANCESTOR OURS THEIRS MERGED. Intended as a `git mergetool` driver.",
          wxCMD_LINE_VAL_NONE, 0 },
        { wxCMD_LINE_OPTION, nullptr, "manager",
          "Project manager window: show or hide (overrides the setting and KICAD_PROJECT_MANAGER)",
          wxCMD_LINE_VAL_STRING, 0 },
        { wxCMD_LINE_OPTION, nullptr, "editors",
          "Open exactly the files given and these editors (comma separated: sch, pcb, 3d, symbol_editor, "
          "footprint_editor, or none); no session restore",
          wxCMD_LINE_VAL_STRING, 0 },
#ifndef __WXOSX__
        { wxCMD_LINE_SWITCH, nullptr, "software-rendering", "Use software rendering instead of OpenGL",
          wxCMD_LINE_VAL_NONE, 0 },
#endif
        { wxCMD_LINE_PARAM, nullptr, nullptr, "File to load", wxCMD_LINE_VAL_STRING,
          wxCMD_LINE_PARAM_MULTIPLE | wxCMD_LINE_PARAM_OPTIONAL },
        { wxCMD_LINE_NONE, nullptr, nullptr, nullptr, wxCMD_LINE_VAL_NONE, 0 }
    };

    wxCmdLineParser parser( App().argc, App().argv );
    parser.SetDesc( desc );
    parser.Parse( false );

    bool mergetoolMode = parser.FoundSwitch( "mergetool" ) == wxCMD_SWITCH_ON;

    if( mergetoolMode && parser.GetParamCount() != 4 )
    {
        wxFprintf( stderr,
                   wxT( "kicad --mergetool expects four positional arguments: "
                        "ANCESTOR OURS THEIRS MERGED\n" ) );
        return false;
    }

    FRAME_T appType = mergetoolMode ? FRAME_MERGETOOL : KICAD_MAIN_FRAME_T;

    const struct
    {
        wxString name;
        FRAME_T  type;
        // clang-format off
    } frameTypes[] = { { wxT( "pcb" ), FRAME_PCB_EDITOR },
                       { wxT( "fpedit" ), FRAME_FOOTPRINT_EDITOR },
                       { wxT( "sch" ), FRAME_SCH },
                       { wxT( "calc" ), FRAME_CALC },
                       { wxT( "ds" ), FRAME_PL_EDITOR },
                       { wxT( "gerb" ), FRAME_GERBER },
                       { wxT( "" ), FRAME_T_COUNT } };
    // clang-format on

    wxString frameName;

    if( parser.Found( "frame", &frameName ) )
    {
        appType = FRAME_T_COUNT;

        for( const auto& it : frameTypes )
        {
            if( it.name == frameName )
                appType = it.type;
        }

        if( appType == FRAME_T_COUNT )
        {
            wxLogError( wxT( "Unknown frame: %s" ), frameName );
            return false;
        }
    }

    if( appType == KICAD_MAIN_FRAME_T )
    {
        Kiway.SetCtlBits( KFCTL_CPP_PROJECT_SUITE );
    }
    else
    {
        Kiway.SetCtlBits( KFCTL_STANDALONE );
    }

#ifndef __WXMAC__
    if( parser.Found( "software-rendering" ) )
    {
        wxSetEnv( "KICAD_SOFTWARE_RENDERING", "1" );
    }
#endif

    if( !InitPgm( false ) )
        return false;


    m_bm.InitSettings( new KICAD_SETTINGS );
    GetSettingsManager().RegisterSettings( PgmSettings() );
    GetSettingsManager().SetKiway( &Kiway );
    m_bm.Init();

    if( const COMMON_SETTINGS* cfg = Pgm().GetCommonSettings() )
    {
        if( cfg->m_Appearance.app_theme == APP_THEME::DARK )
            KIPLATFORM::APP::EnableDarkMode( true );
        else if( cfg->m_Appearance.app_theme == APP_THEME::AUTO )
            KIPLATFORM::APP::EnableDarkMode( false );
    }

    // Add search paths to feed the PGM_KICAD::SysSearch() function,
    // currently limited in support to only look for project templates
    {
        SEARCH_STACK bases;

        SystemDirsAppend( &bases );

        for( unsigned i = 0; i < bases.GetCount(); ++i )
        {
            wxFileName fn( bases[i], wxEmptyString );

            // Add KiCad template file path to search path list.
            fn.AppendDir( wxT( "template" ) );

            // Only add path if exists and can be read by the user.
            if( fn.DirExists() && fn.IsDirReadable() )
                m_bm.m_search.AddPaths( fn.GetPath() );
        }

        auto insertExpanded = [&]( const wxString& aValue )
        {
            wxString resolved = ExpandEnvVarSubstitutions( aValue, nullptr );

            // Skip values that still contain unresolved variable references so we don't
            // pollute the search stack with paths like "${MISSING}/templates".
            if( resolved.Contains( wxT( "${" ) ) || resolved.Contains( wxT( "$(" ) ) )
                return;

            m_bm.m_search.Insert( resolved, 0 );
        };

        // The versioned TEMPLATE_DIR takes precedence over the search stack template path.
        if( std::optional<wxString> v = ENV_VAR::GetVersionedEnvVarValue( GetLocalEnvVariables(),
                                                                          wxT( "TEMPLATE_DIR" ) ) )
        {
            if( !v->IsEmpty() )
                insertExpanded( *v );
        }

        // We've been adding system (installed default) search paths so far, now for user paths
        // The default user search path is inside KIPLATFORM::ENV::GetDocumentsPath()
        m_bm.m_search.Insert( PATHS::GetUserTemplatesPath(), 0 );

        // ...but the user can override that default with the KICAD_USER_TEMPLATE_DIR env var.
        // The value may itself reference other KiCad path variables, so expand them here.
        ENV_VAR_MAP_CITER it = GetLocalEnvVariables().find( "KICAD_USER_TEMPLATE_DIR" );

        if( it != GetLocalEnvVariables().end() && it->second.GetValue() != wxEmptyString )
            insertExpanded( it->second.GetValue() );
    }

    wxFrame*              frame         = nullptr;
    KIWAY_PLAYER*         playerFrame   = nullptr;
    KICAD_MANAGER_FRAME*  managerFrame  = nullptr;
    MERGETOOL_FRAME*      mergetoolFrame = nullptr;

    // Editor frames register their API handlers in their constructors, so the API server must
    // be live before any frame is built.  The short-lived --mergetool driver skips it to avoid
    // contending for the singleton IPC socket.
    if( appType != FRAME_MERGETOOL )
    {
        m_api_server = std::make_unique<KICAD_API_SERVER>();
        m_api_common_handler = std::make_unique<API_HANDLER_COMMON>();
        m_api_server->RegisterHandler( m_api_common_handler.get() );
        m_api_libraries_handler = std::make_unique<API_HANDLER_LIBRARIES>(
                LIBRARY_TABLE_TYPE::DESIGN_BLOCK );
        m_api_server->RegisterHandler( m_api_libraries_handler.get() );

        m_openapi = std::make_unique<KICAD_OPENAPI_SERVICE>( &Kiway, false );
        m_openapi->Start();

        // The workspace framework owns backend processes, so it lives at the
        // application level to survive editor frame recreation
        HostMdwFramework();
    }

    if( appType == FRAME_MERGETOOL )
    {
        // A later project load can change the working directory, so resolve git's relative paths now
        auto absolute = [&]( size_t aIndex )
        {
            wxFileName fn( parser.GetParam( aIndex ) );
            fn.MakeAbsolute();
            return fn.GetFullPath();
        };

        MERGETOOL_PATHS paths{ absolute( 0 ), absolute( 1 ), absolute( 2 ), absolute( 3 ) };
        mergetoolFrame = new MERGETOOL_FRAME( &Kiway, nullptr, paths );
        frame          = mergetoolFrame;
    }
    else if( appType == KICAD_MAIN_FRAME_T )
    {
        managerFrame = new KICAD_MANAGER_FRAME( nullptr, wxT( "KiCad" ), wxDefaultPosition,
                                                wxWindow::FromDIP( wxSize( 775, -1 ), NULL ) );
        frame = managerFrame;

        // No first-run wizard: an agent-driven KiCad must never stop on a modal UI;
        // missing setup is reported through the error journal instead
    }
    else
    {
        // Use KIWAY to create a top window, which registers its existence also.
        // "TOP_FRAME" is a macro that is passed on compiler command line from CMake,
        // and is one of the types in FRAME_T.
        playerFrame = Kiway.Player( appType, true );
        frame = playerFrame;

        if( frame == nullptr )
        {
            return false;
        }
    }

    App().SetTopWindow( frame );

    if( playerFrame )
        App().SetAppDisplayName( playerFrame->GetAboutTitle() );

    Kiway.SetTop( frame );

    KIPLATFORM::ENV::SetAppDetailsForWindow( frame, '"' + wxStandardPaths::Get().GetExecutablePath() + '"' + " -n",
                                             frame->GetTitle() );

    KICAD_SETTINGS* settings = static_cast<KICAD_SETTINGS*>( PgmSettings() );

    GetLibraryManager().LoadGlobalTables();

    KICAD_MANAGER_FRAME::OPEN_PLAN startupPlan;
    bool                           showManager = true;
    bool                           explicitManager = false;

    HideSplash();

    if( playerFrame && parser.GetParamCount() )
    {
        // Now after the frame processing, the rest of the positional args are files
        std::vector<wxString> fileArgs;
        /*
            gerbview handles multiple project data files, i.e. gerber files on
            cmd line. Others currently do not, they handle only one. For common
            code simplicity we simply pass all the arguments in however, each
            program module can do with them what they want, ignore, complain
            whatever.  We don't establish policy here, as this is a multi-purpose
            launcher.
        */

        for( size_t i = 0; i < parser.GetParamCount(); i++ )
            fileArgs.push_back( parser.GetParam( i ) );

        // special attention to a single argument: argv[1] (==argSet[0])
        if( fileArgs.size() == 1 )
        {
            wxFileName argv1( fileArgs[0] );

#if defined( PGM_DATA_FILE_EXT )
            // PGM_DATA_FILE_EXT, if present, may be different for each compile,
            // it may come from CMake on the compiler command line, but often does not.
            // This facility is mostly useful for those program footprints
            // supporting a single argv[1].
            if( !argv1.GetExt() )
                argv1.SetExt( wxT( PGM_DATA_FILE_EXT ) );
#endif
            argv1.MakeAbsolute();

            fileArgs[0] = argv1.GetFullPath();
        }

        // Use the KIWAY_PLAYER::OpenProjectFiles() API function:
        if( !playerFrame->OpenProjectFiles( fileArgs ) )
        {
            // OpenProjectFiles() API asks that it report failure to the UI.
            // Nothing further to say here.

            // Fail the process startup if the file could not be opened,
            // although this is an optional choice, one that can be reversed
            // also in the KIFACE specific OpenProjectFiles() return value.
            return false;
        }
    }
    else if( managerFrame )
    {
        std::vector<wxString> files;
        std::vector<wxString> editors;
        wxString              editorList;
        const bool            exact = parser.Found( "editors", &editorList );

        for( size_t i = 0; i < parser.GetParamCount(); i++ )
            files.push_back( parser.GetParam( i ) );

        for( const wxString& name : wxSplit( editorList, ',' ) )
            editors.push_back( name.Strip( wxString::both ) );

        // Without arguments the project open at the last exit comes back
        if( files.empty() && !exact && settings->m_OpenProjects.size() && !parser.FoundSwitch( "new" ) )
        {
            wxString last_pro = settings->m_OpenProjects.front();
            settings->m_OpenProjects.erase( settings->m_OpenProjects.begin() );

            if( wxFileExists( last_pro ) )
                files.push_back( last_pro );
        }

        startupPlan = KICAD_MANAGER_FRAME::PlanOpen( files, editors, exact );

        // Window visibility: --manager, else KICAD_PROJECT_MANAGER, else the setting
        PM_SHOW_ON_START showMode = settings->m_ProjectManager.show_on_start;
        wxString         override;

        if( parser.Found( "manager", &override ) )
            explicitManager = true;
        else
            wxGetEnv( wxS( "KICAD_PROJECT_MANAGER" ), &override );

        if( override == wxS( "show" ) )
            showMode = PM_SHOW_ON_START::ALWAYS;
        else if( override == wxS( "hide" ) )
            showMode = PM_SHOW_ON_START::NEVER;
        else if( !override.IsEmpty() )
            wxLogWarning( wxT( "Project manager override '%s' ignored (show or hide)" ), override );

        showManager = KICAD_MANAGER_FRAME::ShowOnStart( showMode, settings->m_ProjectManager.open_project_shows,
                                                        startupPlan );

        bool loaded = false;

        if( !startupPlan.project.IsEmpty() )
            loaded = managerFrame->LoadProject( wxFileName( startupPlan.project ) );

        if( !loaded )
            managerFrame->PreloadAllLibraries();
    }

    if( mergetoolFrame )
    {
        // Closing the host frame must not replace the merge result with an exit code of zero.
        App().SetExitOnFrameDelete( false );

        // Stay hidden; the merge dialog is its own modal. The frame just needs
        // to be the wxApp top window so the modal has a parent and the wxApp
        // loop has something to drive. Defer the run via CallAfter so the
        // event loop is up before ShowModal spins its nested loop. The
        // wxWeakRef guards against the frame being destroyed (window-manager
        // close, fatal init) before the callback fires.
        wxWeakRef<MERGETOOL_FRAME> mergeToolFrameRef( mergetoolFrame );

        mergetoolFrame->CallAfter(
                [mergeToolFrameRef]() mutable
                {
                    if( !mergeToolFrameRef || mergeToolFrameRef->IsBeingDeleted() )
                        return;

                    int exitCode = mergeToolFrameRef->RunMerge();

                    // Propagate the merge JOB's exit code to the kicad
                    // process exit status so `git mergetool` sees a non-zero
                    // status on unresolved conflicts.
                    if( wxEventLoopBase* loop = wxTheApp->GetMainLoop() )
                        loop->ScheduleExit( exitCode );

                    mergeToolFrameRef->Close( true );
                } );
    }
    else if( managerFrame )
    {
        if( showManager )
        {
            frame->Show( true );
            frame->Raise();
        }

        // Editors open once the event loop runs; nothing on screen afterwards shows this window
        // unless --manager hide asked for none
        KICAD_OPENAPI_SERVICE* openapi = m_openapi.get();

        managerFrame->CallAfter(
                [managerFrame, openapi, plan = startupPlan, explicitHide = explicitManager && !showManager]()
                {
                    managerFrame->OpenPlanned( plan );

                    if( !managerFrame->IsShown() && !managerFrame->OtherWindowShown() )
                    {
                        if( explicitHide )
                        {
                            wxLogWarning( wxT( "Nothing opened and the project manager is hidden (--manager hide); "
                                               "app_project_manager shows it" ) );
                        }
                        else
                        {
                            managerFrame->Show( true );
                            managerFrame->Raise();
                        }
                    }

                    managerFrame->SetStartupDone();

                    if( openapi )
                        openapi->StartupOpened();
                } );

#if defined( KICAD_NATIVE_MODEL_PREVIEW ) && defined( __WINDOWS__ )
        frame->CallAfter( [frame] { MaybeShowModelPreviewSetupPrompt( frame ); } );
#endif
    }
    else
    {
        frame->Show( true );
        frame->Raise();

#if defined( KICAD_NATIVE_MODEL_PREVIEW ) && defined( __WINDOWS__ )
        frame->CallAfter( [frame] { MaybeShowModelPreviewSetupPrompt( frame ); } );
#endif
    }

    if( m_api_server )
        m_api_server->SetReadyToReply();

    return true;
}


int PGM_KICAD::OnPgmRun()
{
    return 0;
}


void PGM_KICAD::OnPgmExit()
{
    // Signal all background library preloads to abort before waiting for the thread pool.
    // The design block preload runs on the global thread pool and checks this flag; without
    // setting it here the pool wait below can block for up to 120 seconds.
    m_libraryPreloadAbort.store( true );

    // Abort and wait on any background jobs, if InitPgm() got far enough to start the pool
    if( m_singleton.m_ThreadPool )
    {
        GetKiCadThreadPool().purge();
        GetKiCadThreadPool().wait();
    }

    // Web API goes first: no request may reach frames that are about to be destroyed
    m_openapi.reset();

    Kiway.OnKiwayEnd();

    // Tear the backends down before the API server so their event channels close
    // against a live host
    DestroyMdwFramework();
    m_api_server.reset();

    if( m_settings_manager && m_settings_manager->IsOK() )
    {
        SaveCommonSettings();
        m_settings_manager->Save();
    }

    // Projects go now, not in static destruction: their settings' nested objects store
    // themselves on release through serializers whose static tables may be gone by then
    if( m_settings_manager )
        m_settings_manager->UnloadAllProjects();

    // Destroy PGM_KICAD earlier than wxApp and static destruction would
    Destroy();

    if( GIT_BACKEND* backend = GetGitBackend() )
    {
        // A worker that wakes during the rest of teardown still finds the backend
        if( backend->Shutdown() )
        {
            delete backend;
            SetGitBackend( nullptr );
        }
        else
        {
            m_git_abandoned = true;
        }
    }
}


void PGM_KICAD::MacOpenFile( const wxString& aFileName )
{
    if( KICAD_MANAGER_FRAME* frame = dynamic_cast<KICAD_MANAGER_FRAME*>( App().GetTopWindow() ) )
        frame->OpenFiles( { aFileName } );
}


void PGM_KICAD::ReopenApp()
{
    if( KICAD_MANAGER_FRAME* frame = dynamic_cast<KICAD_MANAGER_FRAME*>( App().GetTopWindow() ) )
        frame->ShowIfNothingShown();
}


void PGM_KICAD::Destroy()
{
    // unlike a normal destructor, this is designed to be called more
    // than once safely:

    m_bm.End();

    PGM_BASE::Destroy();
}


KIWAY  Kiway( KFCTL_CPP_PROJECT_SUITE );

#ifdef NDEBUG
// Define a custom assertion handler
void CustomAssertHandler(const wxString& file,
                         int line,
                         const wxString& func,
                         const wxString& cond,
                         const wxString& msg)
{
    Pgm().HandleAssert( file, line, func, cond, msg );
}
#endif

/**
 * Not publicly visible because most of the action is in #PGM_KICAD these days.
 */
struct APP_KICAD : public wxApp
{
    APP_KICAD() : wxApp()
    {
        // First of all: it may start the program again
        KOPENAPI_MEMORY::AvoidFaultyAllocator();

        SetPgm( &program );

        // Init the environment each platform wants
        KIPLATFORM::ENV::Init();
    }


    bool OnInit()           override
    {
#ifdef NDEBUG
        // These checks generate extra assert noise
        wxSizerFlags::DisableConsistencyChecks();
        wxDISABLE_DEBUG_SUPPORT();
        wxSetAssertHandler( CustomAssertHandler );
#endif

        // Perform platform-specific init tasks
        if( !KIPLATFORM::APP::Init() )
            return false;

        // Full screen only on explicit user action, never restored at startup
        KIPLATFORM::APP::DisableAutomaticFullScreen();

#ifndef DEBUG
        // Enable logging traces to the console in release build.
        // This is usually disabled, but it can be useful for users to run to help
        // debug issues and other problems.
        if( wxGetEnv( wxS( "KICAD_ENABLE_WXTRACE" ), nullptr ) )
        {
            wxLog::EnableLogging( true );
            wxLog::SetLogLevel( wxLOG_Trace );
        }
#endif

        // An escaping exception would skip OnPgmExit() and crash the static teardown
        try
        {
            if( program.OnPgmInit() )
                return true;
        }
        catch( ... )
        {
            Pgm().HandleException( std::current_exception() );
        }

        program.OnPgmExit();
        return false;
    }

    int OnExit() override
    {
        // Drain wxPendingDelete (frames deferred via Destroy()) before tearing down
        // PGM_BASE singletons. On macOS the dock-quit path leaves frames in this
        // queue at OnExit() time, and their canvas destructors call into
        // Pgm().GetGLContextManager(). Running OnPgmExit() first would null that
        // pointer out from under them. See https://gitlab.com/kicad/code/kicad/-/issues/23373
        int ret = wxApp::OnExit();

        // Avoid wxLog crashing when used in destructors invoked from OnPgmExit().
        wxLog::EnableLogging( false );

        program.OnPgmExit();
        program.ExitIfTeardownUnsafe();

        return ret;
    }


    int OnRun() override
    {
        int ret = -1;

        try
        {
            ret = wxApp::OnRun();
        }
        catch(...)
        {
            Pgm().HandleException( std::current_exception() );
        }

        program.SetRunResult( ret );

        return ret;
    }


    void OnUnhandledException() override
    {
        Pgm().HandleException( std::current_exception(), true );
    }


    int FilterEvent( wxEvent& aEvent ) override
    {
        const wxEventType type = aEvent.GetEventType();

        if( type == wxEVT_SHOW || type == wxEVT_CLOSE_WINDOW )
        {
            if( KICAD_MANAGER_FRAME* manager = dynamic_cast<KICAD_MANAGER_FRAME*>( GetTopWindow() ) )
                manager->TopLevelWindowEvent( aEvent );
        }

        return Pgm().FilterAppEvent( aEvent );
    }

#if defined( DEBUG )
    /**
     * Process any unhandled events at the application level.
     */
    bool ProcessEvent( wxEvent& aEvent ) override
    {
        if( aEvent.GetEventType() == wxEVT_CHAR || aEvent.GetEventType() == wxEVT_CHAR_HOOK )
        {
            wxKeyEvent* keyEvent = static_cast<wxKeyEvent*>( &aEvent );

            if( keyEvent )
            {
                wxLogTrace( kicadTraceKeyEvent, "APP_KICAD::ProcessEvent %s", dump( *keyEvent ) );
            }
        }

        return wxApp::ProcessEvent( aEvent );
    }

    /**
     * Override main loop exception handling on debug builds.
     *
     * It can be painfully difficult to debug exceptions that happen in wxUpdateUIEvent
     * handlers.  The override provides a bit more useful information about the exception
     * and a breakpoint can be set to pin point the event where the exception was thrown.
     */
    bool OnExceptionInMainLoop() override
    {
        try
        {
            throw;
        }
        catch(...)
        {
            Pgm().HandleException( std::current_exception() );
        }

        return false;   // continue on. Return false to abort program
    }
#else
    bool OnExceptionInMainLoop() override
    {
        // An agent drives the process: no Abort / Retry / Ignore box, the error goes to the journal
        if( KICAD_OPENAPI_SERVICE::NoModalUi() )
        {
            Pgm().HandleException( std::current_exception(), true );
            return true;
        }

        return wxApp::OnExceptionInMainLoop();
    }
#endif

    /**
     * Set MacOS file associations.
     *
     * @see http://wiki.wxwidgets.org/WxMac-specific_topics
     */
#if defined( __WXMAC__ )
    void MacOpenFile( const wxString& aFileName ) override
    {
        Pgm().MacOpenFile( aFileName );
    }

    /// Dock icon clicked: the project manager when no window is on screen
    void MacReopenApp() override
    {
        program.ReopenApp();
    }
#endif
};

IMPLEMENT_APP( APP_KICAD )


// The C++ project manager supports one open PROJECT, so Prj() calls within
// this link image need this function.
PROJECT& Prj()
{
    return Kiway.Prj();
}
