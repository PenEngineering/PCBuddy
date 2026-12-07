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

#ifndef PCBUDDY_SCH_PART_TOOLS_H
#define PCBUDDY_SCH_PART_TOOLS_H

#include <pcbuddy/sch/sch_tools.h>

class TOOL_REGISTRY;


/**
 * Register set_part_fields as a TOOL_DOMAIN::SCH edit tool: write sourcing fields (MPN, Manufacturer,
 * LCSC, ...) onto a symbol by reference in one change.  aSession must outlive aTools.
 */
void RegisterSchPartTools( TOOL_REGISTRY& aTools, SCH_EDIT_SESSION& aSession );

#endif
