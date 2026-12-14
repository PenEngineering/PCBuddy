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


#ifndef PCBUDDY_POWER_SIM_H
#define PCBUDDY_POWER_SIM_H

#include <string>
#include <vector>

class TOOL_REGISTRY;


struct POWER_LOAD
{
    std::string name;
    double      amps = 0;        ///< running current
    double      standingAmps = 0; ///< current drawn while idle
};


struct POWER_BUDGET
{
    double                  drawW = 0;     ///< all loads running
    double                  standingW = 0; ///< all loads idle
    std::vector<double>     loadW;         ///< each load's share of drawW
};


/// Power drawn from a supply of aVolts by aLoads. Throws TOOL_ERROR on a negative or non-finite value.
POWER_BUDGET PowerBudget( double aVolts, const std::vector<POWER_LOAD>& aLoads );


struct SERIES_PART
{
    std::string name;
    double      ohms = 0;
    double      dropV = 0;   ///< result
    double      powerW = 0;  ///< result
    double      voltsAfter = 0; ///< result: the rail after this part
};


/// DC drop of aAmps through parts in series from a rail of aVolts. Fills each part's results.
void SeriesDrop( double aVolts, double aAmps, std::vector<SERIES_PART>& aParts );

void RegisterPowerSimTools( TOOL_REGISTRY& aTools );

#endif
