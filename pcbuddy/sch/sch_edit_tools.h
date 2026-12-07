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


#ifndef PCBUDDY_SCH_EDIT_TOOLS_H
#define PCBUDDY_SCH_EDIT_TOOLS_H

#include <pcbuddy/sch/sch_tools.h>

class TOOL_REGISTRY;


/**
 * Register the schematic editing tools as TOOL_DOMAIN::SCH tools: delete_symbol, move_symbol,
 * set_symbol_field, set_symbol_flags, annotate, list_labels, edit_label, delete_label, add_power_symbol,
 * add_no_connect, list_wires, move_wire and delete_wire.  Lengths are mm; symbols are named by reference and
 * labels and wires by id.  aSession must outlive aTools.
 */
void RegisterSchEditTools( TOOL_REGISTRY& aTools, SCH_EDIT_SESSION& aSession );

#endif
