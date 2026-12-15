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


#ifndef PCBUDDY_HEAT_SIM_H
#define PCBUDDY_HEAT_SIM_H

#include <layer_ids.h>
#include <math/vector2d.h>

#include <string>
#include <vector>

class BOARD;
class TOOL_REGISTRY;
struct ROUTING_SESSION;


struct HEAT_PART
{
    std::string ref;
    double      watts = 0;
    double      rthJb = -1;         ///< junction to board, C/W; negative when unknown
    double      rthJt = -1;         ///< junction to the air through the package top, C/W; negative: the top loses
                                    ///< no heat.  Needs rthJb, which then carries only the rest of the heat.
    double      boardC[2] = {};     ///< under the part, cool and warm end (result)
    double      junctionC[2] = {};  ///< the same at the junction, when rthJb >= 0 (result)
};


struct HEAT_SIM_INPUT
{
    double                 ambientC = 25;
    std::vector<HEAT_PART> parts;
    double                 gridMm = 0; ///< cell size; 0 picks one from the board size
};


/// A square of one copper layer at the middle air figure.
struct HEAT_CELL
{
    PCB_LAYER_ID layer;
    VECTOR2I     pos;
    int          side;
    double       tempC;
};


/// The board some time after the parts switch on; tempC follows HEAT_SIM_RESULT::cells.
struct HEAT_FRAME
{
    double             seconds;
    std::vector<float> tempC;
};


struct HEAT_SIM_RESULT
{
    std::vector<HEAT_PART>   parts;
    std::vector<HEAT_CELL>   cells;
    std::vector<HEAT_CELL>   hottest; ///< worst 5, at least 1 mm apart
    std::vector<HEAT_FRAME>  warmup;  ///< from switch-on, the last one near the steady state
    double                   gridMm = 0;  ///< the cell size used
    /// coupling[q][p]: C of rise under part q per watt in part p, at the middle air figure, in the order of
    /// parts.  The rise under q for any watts is the sum of watts[p] * coupling[q][p].
    std::vector<std::vector<double>> coupling;
    double                   timeConstantS = 0;
    double                   outW = 0; ///< heat leaving to the air, which must equal the watts put in
    std::vector<std::string> assumed;
};


/**
 * Steady temperature of the board and of the parts that give off heat.  Each copper layer is a sheet of
 * cells, joined through the laminate and via barrels, losing heat from both faces.  Throws TOOL_ERROR.
 */
HEAT_SIM_RESULT SimulateHeat( BOARD& aBoard, const HEAT_SIM_INPUT& aInput );

/// Registers simulate_heat.
void RegisterHeatSimTools( TOOL_REGISTRY& aTools, ROUTING_SESSION& aSession );

#endif
