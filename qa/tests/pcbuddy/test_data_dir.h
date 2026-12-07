/*
 * This program source code file is part of PCBuddy, a fork of KiCad.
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
 * You should have received a copy of the GNU General Public License along
 * with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

#ifndef PCBUDDY_TEST_DATA_DIR_H
#define PCBUDDY_TEST_DATA_DIR_H

#include <wx/filename.h>
#include <wx/utils.h>

namespace PCBUDDY_TEST
{

/// The benchmark board is the team's own design and is kept outside the repo.
inline wxString AkiraDir()
{
    wxString dir;

    if( wxGetEnv( wxS( "PCBUDDY_AKIRA_DIR" ), &dir ) )
        return dir;

    return wxFileName::GetHomeDir() + wxS( "/workspace/trace-test/akira" );
}

/// The schematic fixture: the team's EarPetal design, kept outside the repo.
inline wxString EarPetalDir()
{
    wxString dir;

    if( wxGetEnv( wxS( "PCBUDDY_EARPETAL_DIR" ), &dir ) )
        return dir;

    return wxFileName::GetHomeDir() + wxS( "/workspace/trace-test/earpetal" );
}

} // namespace PCBUDDY_TEST

#endif
