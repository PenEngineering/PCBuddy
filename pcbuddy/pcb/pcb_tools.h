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

#ifndef PCBUDDY_PCB_TOOLS_H
#define PCBUDDY_PCB_TOOLS_H

#include <math/box2.h>

#include <functional>

class BOARD;
class BOARD_COMMIT;
class PROPOSAL;
class SETTINGS_CHECKPOINT;
class TOOL_REGISTRY;


/// What the board tools need from the editor.
struct PCB_EDIT_SESSION
{
    BOARD*                         board = nullptr;
    PROPOSAL*                      proposal = nullptr; ///< null in Auto: edits are not recorded
    std::function<BOARD_COMMIT&()> commit;             ///< the call's commit; edit tools stage into it
    std::function<void()>          push;               ///< applies the commit
    std::function<void( const BOX2I& )> zoom;          ///< null without a frame; zoom_to then fails

    /// Where changes to board settings (net classes, design rules, stackup) are recorded so they
    /// can be put back: the proposal's in Manual, the run's checkpoint in Auto.  Null: not recorded.
    SETTINGS_CHECKPOINT*  settings = nullptr;
    std::function<void()> modified; ///< marks the design modified after a settings change; null without a frame
};


/**
 * Register the board tools as TOOL_DOMAIN::PCB tools: get_board_summary, list_footprints,
 * get_footprint, list_nets, get_net, move_footprint, delete_tracks, run_drc and zoom_to.
 * Lengths are mm and footprints are named by designator.  aSession must outlive aTools.
 */
void RegisterPcbTools( TOOL_REGISTRY& aTools, PCB_EDIT_SESSION& aSession );

#endif
