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

#ifndef PCBUDDY_FRAME_DISPATCHER_H
#define PCBUDDY_FRAME_DISPATCHER_H

#include <pcbuddy/agent/gated_dispatcher.h>

class EDA_DRAW_FRAME;


/**
 * The wx side of GATED_DISPATCHER: tasks go to the frame's thread with CallAfter, delays use
 * wxTimer-backed CallLater, and the editor is busy while an interactive tool other than selection
 * runs, a modal dialog has focus, or the mouse is captured.  The gating logic is tested through
 * GATED_DISPATCHER; the wx glue is checked by hand with the editor hook (Task 8).
 */
class FRAME_DISPATCHER : public GATED_DISPATCHER
{
public:
    explicit FRAME_DISPATCHER( EDA_DRAW_FRAME* aFrame );

    /// Runs \a aFn with TOOL_PROGRESS set to a progress dialog over the frame, so a long tool keeps
    /// the editor painting (and locked) and can be cancelled.
    nlohmann::json Run( std::function<nlohmann::json()> aFn, std::chrono::seconds aTimeout ) override;

private:
    EDA_DRAW_FRAME* m_frame;
};

#endif
