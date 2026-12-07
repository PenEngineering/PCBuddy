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

#ifndef PCBUDDY_TOOL_PROGRESS_H
#define PCBUDDY_TOOL_PROGRESS_H

#include "tool_registry.h"

#include <progress_reporter.h>

#include <functional>


/**
 * Keeps the editor alive while a tool runs long on its thread.  The editor sets the source for the
 * length of each tool call; with none set (tests, no editor) everything here is a no-op.
 */
namespace TOOL_PROGRESS
{

/// Gives the run's progress dialog, opening it when \a aNow is true or the run is past a second;
/// null until then.
inline std::function<PROGRESS_REPORTER*( bool aNow )>& Source()
{
    static std::function<PROGRESS_REPORTER*( bool )> source;
    return source;
}

/// The run's progress dialog, opened now, for KiCad work that takes a reporter; null without an editor.
inline PROGRESS_REPORTER* Reporter()
{
    return Source() ? Source()( true ) : nullptr;
}

/// Long loops call this now and then: it repaints the editor and throws TOOL_ERROR on Cancel.
inline void Tick()
{
    PROGRESS_REPORTER* reporter = Source() ? Source()( false ) : nullptr;

    if( reporter && !reporter->KeepRefreshing() )
        throw TOOL_ERROR( "cancelled by the user" );
}

} // namespace TOOL_PROGRESS

#endif
