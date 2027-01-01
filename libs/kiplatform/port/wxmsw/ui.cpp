/*
 * This program source code file is part of KiCad, a free EDA CAD application.
 *
 * Copyright (C) 2020 Ian McInerney <Ian.S.McInerney at ieee.org>
 * Copyright The KiCad Developers, see AUTHORS.txt for contributors.
 *
 * This program is free software: you can redistribute it and/or modify it
 * under the terms of the GNU General Public License as published by the
 * Free Software Foundation, either version 3 of the License, or (at your
 * option) any later version.
 *
 * This program is distributed in the hope that it will be useful, but
 * WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
 * General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <https://www.gnu.org/licenses/>.
 */

#include <windows.h>

#include <vector>

#include <kiplatform/ui.h>

#include <wx/frame.h>
#include <wx/glcanvas.h>
#include <wx/cursor.h>
#include <wx/dataview.h>
#include <wx/dialog.h>
#include <wx/image.h>
#include <wx/display.h>
#include <wx/nonownedwnd.h>
#include <wx/settings.h>
#include <wx/window.h>
#include <wx/msw/registry.h>


bool KIPLATFORM::UI::IsDarkTheme()
{
#if wxCHECK_VERSION( 3, 3, 0 )
    wxSystemAppearance appearance = wxSystemSettings::GetAppearance();
    return appearance.IsDark();
#else
    wxColour bg = wxSystemSettings::GetColour( wxSYS_COLOUR_WINDOW );

    // Weighted W3C formula
    double brightness = ( bg.Red() / 255.0 ) * 0.299 +
        ( bg.Green() / 255.0 ) * 0.587 +
        ( bg.Blue() / 255.0 ) * 0.117;

    return brightness < 0.5;
#endif
}


wxColour KIPLATFORM::UI::GetDialogBGColour()
{
    return wxSystemSettings::GetColour( wxSYS_COLOUR_BTNFACE );
}


void KIPLATFORM::UI::GetInfoBarColours( wxColour& aFGColour, wxColour& aBGColour )
{
    aBGColour = wxSystemSettings::GetColour( wxSYS_COLOUR_INFOBK );
    aFGColour = wxSystemSettings::GetColour( wxSYS_COLOUR_INFOTEXT );
}


wxWindow* KIPLATFORM::UI::CreateCanvasOverlay( wxWindow* aCanvas )
{
    return nullptr;
}


void KIPLATFORM::UI::ForceFocus( wxWindow* aWindow )
{
    aWindow->SetFocus();
}


bool KIPLATFORM::UI::IsWindowActive( wxWindow* aWindow )
{
    if(! aWindow )
    {
	    return false;
    }

    return ( aWindow->GetHWND() == GetForegroundWindow() );
}


void KIPLATFORM::UI::RunWhenActive( wxWindow* aWindow, std::function<void()> aFunction )
{
    aFunction();
}


void KIPLATFORM::UI::SetFocusWhenActive( wxWindow* aWindow )
{
    aWindow->SetFocus();
}


bool KIPLATFORM::UI::ActivateWithoutPresenting( wxWindow* aWindow )
{
    return false;
}


void KIPLATFORM::UI::StabilizeWindowPosition( wxWindow* aWindow )
{
    // Not needed on this platform
}


wxPoint KIPLATFORM::UI::GetRestorablePosition( wxWindow* aWindow )
{
    return aWindow->GetPosition();
}


void KIPLATFORM::UI::ReparentModal( wxNonOwnedWindow* aWindow )
{
    // Not needed on this platform
}


void KIPLATFORM::UI::ReparentWindow( wxNonOwnedWindow* aWindow, wxTopLevelWindow* aParent )
{
    // Not needed on this platform (used only on macOS for child window ordering)
}


void KIPLATFORM::UI::AttachChildWindow( wxNonOwnedWindow* aWindow, wxTopLevelWindow* aParent )
{
    // Not needed on this platform: wxFRAME_FLOAT_ON_PARENT keeps it above its owner and the
    // parent's move events place it
}


void KIPLATFORM::UI::DetachChildWindow( wxNonOwnedWindow* aWindow )
{
    // Not needed on this platform (see ReparentWindow)
}


bool KIPLATFORM::UI::IsChildWindow( wxNonOwnedWindow* aWindow )
{
    return false;
}


long KIPLATFORM::UI::DecorationWindowStyle()
{
    return wxFRAME_FLOAT_ON_PARENT | wxFRAME_NO_TASKBAR | wxBORDER_NONE | wxFRAME_TOOL_WINDOW;
}


bool KIPLATFORM::UI::GetWindowStacking( wxNonOwnedWindow* aWindow, int& aOrder, int& aLevel )
{
    return false;
}


void KIPLATFORM::UI::FixupCancelButtonCmdKeyCollision( wxWindow *aWindow )
{
    // Not needed on this platform
}


bool KIPLATFORM::UI::IsStockCursorOk( wxStockCursor aCursor )
{
    switch( aCursor )
    {
    case wxCURSOR_BULLSEYE:
    case wxCURSOR_HAND:
    case wxCURSOR_ARROW:
        return true;
    default:
        return false;
    }
}


void KIPLATFORM::UI::LargeChoiceBoxHack( wxChoice* aChoice )
{
    // Not implemented
}


void KIPLATFORM::UI::EllipsizeChoiceBox( wxChoice* aChoice )
{
    // Not implemented
}


double KIPLATFORM::UI::GetPixelScaleFactor( const wxWindow* aWindow )
{
    return aWindow->GetContentScaleFactor();
}


double KIPLATFORM::UI::GetContentScaleFactor( const wxWindow* aWindow )
{
    return aWindow->GetDPIScaleFactor();
}


double KIPLATFORM::UI::GetDisplayRefreshRate( const wxWindow* aWindow )
{
    // wx reports the hardware's default rate as 0
    return wxDisplay( aWindow ).GetCurrentMode().refresh;
}


wxSize KIPLATFORM::UI::GetUnobscuredSize( const wxWindow* aWindow )
{
    return aWindow->GetClientSize();
}


void KIPLATFORM::UI::SetOverlayScrolling( const wxWindow* aWindow, bool overlay )
{
    // Not implemented
}


bool KIPLATFORM::UI::AllowIconsInMenus()
{
    return true;
}


bool KIPLATFORM::UI::SupportsKeyState()
{
    return true;
}


int KIPLATFORM::UI::GetDragThreshold( bool aVertical )
{
    return wxSystemSettings::GetMetric( aVertical ? wxSYS_DRAG_Y : wxSYS_DRAG_X );
}


wxKeyEvent KIPLATFORM::UI::GetNativePopupDismissalEvent()
{
    return wxKeyEvent();
}


bool KIPLATFORM::UI::PrepareChoicePopup( wxWindow* )
{
    return true;
}


wxPoint KIPLATFORM::UI::GetMousePosition()
{
    if( const INJECTED_POINTER* injected = GetInjectedPointer() )
        return injected->screenPosition;

    return wxGetMousePosition();
}


bool KIPLATFORM::UI::WarpPointer( wxWindow* aWindow, int aX, int aY )
{
    aWindow->WarpPointer( aX, aY );
    return true;
}


void KIPLATFORM::UI::ImmControl( wxWindow* aWindow, bool aEnable )
{
    if ( !aEnable )
    {
        ImmAssociateContext( aWindow->GetHWND(), NULL );
    }
    else
    {
        ImmAssociateContextEx( aWindow->GetHWND(), 0, IACE_DEFAULT );
    }
}


void KIPLATFORM::UI::ImeNotifyCancelComposition( wxWindow* aWindow )
{
    const HIMC himc = ImmGetContext( aWindow->GetHWND() );
    ImmNotifyIME( himc, NI_COMPOSITIONSTR, CPS_CANCEL, 0 );
    ImmReleaseContext( aWindow->GetHWND(), himc );
}


bool KIPLATFORM::UI::InfiniteDragPrepareWindow( wxWindow* aWindow )
{
    return true;
}


void KIPLATFORM::UI::InfiniteDragReleaseWindow()
{
    // Not needed on this platform
}


void KIPLATFORM::UI::SetFloatLevel( wxWindow* aWindow )
{
}

void KIPLATFORM::UI::ReleaseChildWindow( wxNonOwnedWindow* aWindow )
{
    // Not needed on this platform
}


void KIPLATFORM::UI::AllowNetworkFileSystems( wxDialog* aDialog )
{
    // Not needed on Windows - file dialogs show network filesystems by default
}


int KIPLATFORM::UI::GetColumnWidth( const wxDataViewColumn* aColumn )
{
    return aColumn->WXGetSpecifiedWidth();
}


void KIPLATFORM::UI::CancelPendingScroll( wxDataViewCtrl* aCtrl )
{
    // Not needed on this platform; the native control does not race on model resets.
}


void KIPLATFORM::UI::SetWMClass( wxWindow* aWindow, const wxString& aClass )
{
    // WM_CLASS is an X11/Wayland concept; taskbar identity on Windows is driven by the
    // AppUserModelID (see KIPLATFORM::ENV::SetAppDetailsForWindow).
}


bool KIPLATFORM::UI::CaptureWindow( wxWindow* aWindow, wxImage& aImage )
{
    if( !aWindow )
        return false;

    HWND hwnd = (HWND) aWindow->GetHandle();
    RECT rect;

    if( !hwnd || !GetClientRect( hwnd, &rect ) )
        return false;

    const int w = rect.right - rect.left;
    const int h = rect.bottom - rect.top;

    if( w <= 0 || h <= 0 )
        return false;

    HDC     screen = GetDC( nullptr );
    HDC     mem = CreateCompatibleDC( screen );
    HBITMAP bitmap = CreateCompatibleBitmap( screen, w, h );
    HGDIOBJ old = SelectObject( mem, bitmap );

    // PW_CLIENTONLY | PW_RENDERFULLCONTENT: the client area, including DirectComposition content
    const BOOL ok = PrintWindow( hwnd, mem, 0x1 | 0x2 );

    BITMAPINFO info = {};
    info.bmiHeader.biSize = sizeof( BITMAPINFOHEADER );
    info.bmiHeader.biWidth = w;
    info.bmiHeader.biHeight = -h;   // top-down
    info.bmiHeader.biPlanes = 1;
    info.bmiHeader.biBitCount = 32;
    info.bmiHeader.biCompression = BI_RGB;

    std::vector<unsigned char> bgra( (size_t) w * h * 4 );
    SelectObject( mem, old );
    const int lines = ok ? GetDIBits( mem, bitmap, 0, h, bgra.data(), &info, DIB_RGB_COLORS ) : 0;

    DeleteObject( bitmap );
    DeleteDC( mem );
    ReleaseDC( nullptr, screen );

    if( lines != h )
        return false;

    unsigned char* rgb = (unsigned char*) malloc( (size_t) w * h * 3 );

    for( size_t i = 0; i < (size_t) w * h; ++i )
    {
        rgb[i * 3 + 0] = bgra[i * 4 + 2];
        rgb[i * 3 + 1] = bgra[i * 4 + 1];
        rgb[i * 3 + 2] = bgra[i * 4 + 0];
    }

    aImage.SetData( rgb, w, h, false );
    return aImage.IsOk();
}


bool KIPLATFORM::UI::GLContextBound( wxGLCanvas* aCanvas, wxGLContext* aContext )
{
    return wglGetCurrentContext() == aContext->GetGLRC() && wglGetCurrentDC() == aCanvas->GetHDC();
}


void KIPLATFORM::UI::GetNativeWindowHandles( wxWindow* aWindow, void** aHandle, void** aDisplay,
                                              int* aDisplayType )
{
    *aHandle = nullptr;
    *aDisplay = nullptr;

    if( aDisplayType )
        *aDisplayType = NATIVE_DISPLAY_TYPE::DISPLAY_WIN32;

    if( aWindow )
        *aHandle = static_cast<void*>( aWindow->GetHWND() );
}


void KIPLATFORM::UI::PrepareForExternalRendering( wxWindow* aWindow )
{
    // The GPU API owns Win32 surfaces natively
}


void KIPLATFORM::UI::KeepAboveExternalRendering( wxWindow* aChild )
{
    // Child windows are native and clip their parent's surface
}


bool KIPLATFORM::UI::IsScreenLocked()
{
    return false;
}


void KIPLATFORM::UI::RebindOnRealize( wxWindow* aWindow )
{
    // Win32 windows keep their HWND when reparented
}
