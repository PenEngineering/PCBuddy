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


#ifndef PCBUDDY_COPPER_SIM_H
#define PCBUDDY_COPPER_SIM_H

#include <layer_ids.h>
#include <math/vector2d.h>

#include <string>
#include <vector>

class BOARD;
class TOOL_REGISTRY;
struct ROUTING_SESSION;


struct COPPER_LOAD
{
    std::string pad; ///< "U1.8"
    double      amps = 0;
    double      drop = 0; ///< volts lost between the source and this pad (result)
};


struct COPPER_SIM_INPUT
{
    std::string              net;
    std::string              source; ///< "J1.1"
    std::vector<COPPER_LOAD> loads;
    double                   gridMm = 0; ///< zone cell size; 0 picks one from the copper area
};


/// A piece of copper as solved: a zone cell (a == b, width is the cell's side) or a length of track.
struct COPPER_PIECE
{
    PCB_LAYER_ID layer;
    VECTOR2I     a, b;
    int          width;
    double       drop;    ///< volts
    double       density; ///< A/mm2; negative where it was not calculated (under a pad or via)
    double       amps = 0;  ///< a track's current; 0 for a zone cell
    double       rated = 0; ///< a track's IPC-2221 rating for a 10 C rise; 0 for a zone cell
    std::string  id;        ///< the track's id for edit_track; empty for a zone cell
};


struct COPPER_VIA
{
    VECTOR2I pos;
    double   amps; ///< the most any part of the barrel carries
    double   rated = 0; ///< the barrel's IPC-2221 rating for a 10 C rise
};


/// IPC-2221 current for a rise of aRiseC in a conductor of aAreaMm2 cross-section: an inner one, or an outer one
double IpcRatedAmps( double aAreaMm2, bool aOuter, double aRiseC = 10 );


struct COPPER_SIM_RESULT
{
    std::vector<COPPER_LOAD>  loads;
    double                    lossW = 0;
    double                    gridMm = 0;
    std::vector<COPPER_PIECE> pieces;
    std::vector<COPPER_PIECE> hottest; ///< worst 5, at least 1 mm apart
    std::vector<COPPER_VIA>   vias;    ///< most current first
    std::vector<std::string>  assumed;
    std::vector<std::string>  skipped;
};


/**
 * DC voltage drop and current density on one routed net.  Tracks and via barrels are exact resistors,
 * zones are a grid of cells, and each pad is a single voltage.  Throws TOOL_ERROR.
 */
COPPER_SIM_RESULT SimulateCopper( BOARD& aBoard, const COPPER_SIM_INPUT& aInput );

void RegisterCopperSimTools( TOOL_REGISTRY& aTools, ROUTING_SESSION& aSession );

#endif
