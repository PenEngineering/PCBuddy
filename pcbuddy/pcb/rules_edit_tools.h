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

#ifndef PCBUDDY_RULES_EDIT_TOOLS_H
#define PCBUDDY_RULES_EDIT_TOOLS_H

#include <pcbuddy/pcb/pcb_tools.h>

class TOOL_REGISTRY;


/**
 * Register the design rule, net class and stackup tools as TOOL_DOMAIN::PCB tools: list_net_classes,
 * set_net_class, assign_net_class, get_design_rules, set_design_rules, get_stackup, set_stackup_layer
 * and calc_impedance.  Lengths are mm.  These settings are not board items, so the proposal cannot
 * record them: a Manual-mode Reject does not restore them, and every edit result carries "previous"
 * so the change can be reverted by a further call.  aSession must outlive aTools.
 */
void RegisterRulesEditTools( TOOL_REGISTRY& aTools, PCB_EDIT_SESSION& aSession );

#endif
