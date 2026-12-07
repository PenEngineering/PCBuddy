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

#ifndef PCBUDDY_PLACEMENT_TOOLS_H
#define PCBUDDY_PLACEMENT_TOOLS_H

#include <pcbuddy/pcb/pcb_tools.h>

class TOOL_REGISTRY;


/**
 * Register the placement tools as TOOL_DOMAIN::PCB tools: place_decoupling, arrange_footprints,
 * align_footprints and placement_report.  Moves go through MoveFootprintRecorded, so tracks and the
 * Manual proposal are handled as move_footprint handles them.  A footprint's keep-out is its
 * courtyard, or its pads and graphics plus a small margin when it has none.  aSession must outlive
 * aTools.
 */
void RegisterPlacementTools( TOOL_REGISTRY& aTools, PCB_EDIT_SESSION& aSession );

#endif
