/*
 * This program source code file is part of KiCad, a free EDA CAD application.
 *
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

#ifndef KICAD_KINNG_URL_H
#define KICAD_KINNG_URL_H

#include <string>


/**
 * The URL to hand nng for an API socket URL. KiCad names its sockets ipc://<path> on every platform, as
 * nng 1.x did, where ipc:// on Windows was a named pipe (\\.\pipe\<path>). nng 2 names that pipe
 * winpipe://<path> and means AF_UNIX by ipc:// there, so on Windows ipc:// becomes winpipe:// and clients
 * built with nng 1.x keep reaching the same pipe.
 *
 * Header only, for programs that link nng but neither kinng nor wxWidgets.
 */
inline std::string KinngTransportUrl( const std::string& aSocketUrl )
{
#ifdef _WIN32
    static const std::string ipc = "ipc://";

    if( aSocketUrl.compare( 0, ipc.size(), ipc ) == 0 )
        return "winpipe://" + aSocketUrl.substr( ipc.size() );
#endif

    return aSocketUrl;
}

#endif // KICAD_KINNG_URL_H
