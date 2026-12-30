/*
 * This program source code file is part of KiCad, a free EDA CAD application.
 *
 * Copyright (C) 2007 Jean-Pierre Charras, jp.charras at wanadoo.fr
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

#ifndef UNSAVED_CHANGES_H_
#define UNSAVED_CHANGES_H_

#include <import_export.h>
#include <kicommon.h>
#include <wx/string.h>

/**
 * The question HandleUnsavedChanges() could not ask since the last call of this function, because modal
 * questions are off (KICAD_OPENAPI_SERVICE::NoModalUi()); empty if there was none.
 */
KICOMMON_API wxString TakeUnaskedUnsavedChanges();

/**
 * Answers the unsaved changes question that has this very text while the object lives, instead of asking.
 */
class KICOMMON_API UNSAVED_CHANGES_ANSWER
{
public:
    /// @param aAnswer wxID_YES (save) or wxID_NO (discard)
    UNSAVED_CHANGES_ANSWER( const wxString& aMessage, int aAnswer );
    ~UNSAVED_CHANGES_ANSWER();

    UNSAVED_CHANGES_ANSWER( const UNSAVED_CHANGES_ANSWER& ) = delete;
    UNSAVED_CHANGES_ANSWER& operator=( const UNSAVED_CHANGES_ANSWER& ) = delete;
};

#endif // UNSAVED_CHANGES_H_
