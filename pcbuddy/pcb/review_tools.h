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

#ifndef PCBUDDY_REVIEW_TOOLS_H
#define PCBUDDY_REVIEW_TOOLS_H

#include <pcbuddy/pcb/routing_tools.h>

class TOOL_REGISTRY;


/**
 * Register review_design (TOOL_DOMAIN::PCB, read-only): the session's rule engine over every track,
 * via and pad of the board, or of some nets, with findings grouped by severity.  aSession must
 * outlive aTools.
 */
void RegisterReviewTools( TOOL_REGISTRY& aTools, ROUTING_SESSION& aSession );

#endif
