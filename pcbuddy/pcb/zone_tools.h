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

#ifndef PCBUDDY_ZONE_TOOLS_H
#define PCBUDDY_ZONE_TOOLS_H

#include <pcbuddy/pcb/pcb_tools.h>

class TOOL_REGISTRY;


/**
 * Register the copper zone and rule area tools as TOOL_DOMAIN::PCB tools: list_zones, add_zone, edit_zone,
 * delete_zone, refill_zones and add_rule_area.  Lengths are mm.  aSession must outlive aTools.
 */
void RegisterZoneTools( TOOL_REGISTRY& aTools, PCB_EDIT_SESSION& aSession );

#endif
