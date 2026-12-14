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


#ifndef PCBUDDY_ROUTING_TOOLS_H
#define PCBUDDY_ROUTING_TOOLS_H

#include <pcbuddy/pcb/finding_store.h>
#include <pcbuddy/pcb/rule_engine.h>

#include <functional>

class BOARD;
class BOARD_ITEM;
class BOARD_COMMIT;
class TOOL_REGISTRY;
struct COPPER_SIM_RESULT;
struct HEAT_SIM_RESULT;


/// What the routing tools need from the editor: the board, the current call's commit and a way to push it.
struct ROUTING_SESSION
{
    BOARD*                         board = nullptr;
    std::function<BOARD_COMMIT&()> commit; ///< the call's commit; edit tools stage into it
    std::function<void()>          push;   ///< applies the commit, so connectivity is current after it
    std::function<void( BOARD_ITEM* )> willModify; ///< called with an item just before the tools Modify() it; null when unused
    std::function<void( const COPPER_SIM_RESULT& )>       showCopper; ///< draws a copper simulation on the board; null when unused
    std::function<void( const HEAT_SIM_RESULT&, double )> showHeat;   ///< the same for heat, with the air temperature
    std::function<void()>                                  hideSim;    ///< takes the simulation off the board
    FINDING_STORE                  findings;
    RULE_ENGINE                    engine;
};


/// Register the fifteen routing tools as TOOL_DOMAIN::PCB tools; aSession must outlive aTools.
void RegisterRoutingTools( TOOL_REGISTRY& aTools, ROUTING_SESSION& aSession );

#endif
