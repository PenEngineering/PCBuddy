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


#ifndef PCBUDDY_VIEW_TOOLS_H
#define PCBUDDY_VIEW_TOOLS_H

#include <pcbuddy/pcb/pcb_tools.h>

class TOOL_REGISTRY;


/**
 * Register view_board as a TOOL_DOMAIN::PCB tool: a PNG of the board, or of a region, a footprint or a net,
 * rendered in process with the plot pipeline (no canvas needed).  The result carries the picture under
 * "_image" ({media_type, data base64}) plus a JSON summary of what is in the frame; the agent loop turns
 * "_image" into an image block, or drops it for a backend that cannot read pictures.  Lengths are mm.
 * aSession must outlive aTools.
 */
void RegisterViewTools( TOOL_REGISTRY& aTools, PCB_EDIT_SESSION& aSession );

#endif
