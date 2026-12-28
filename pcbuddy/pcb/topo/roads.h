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

#ifndef PCBUDDY_TOPO_ROADS_H
#define PCBUDDY_TOPO_ROADS_H

#include <pcbuddy/pcb/topo/plan.h>

/// A stretch where a lane is drawn as a copy of another one, moved sideways.
struct ROAD_RUN
{
    size_t leader;   ///< the link whose lane is copied
    size_t first;    ///< the stretch, as steps of the leader's plan
    size_t last;
    size_t ownFirst; ///< the steps of its own plan at those two; above ownLast when it goes the other way
    size_t ownLast;
    int    place;    ///< lanes away from the leader, on its left (cross product positive) when above 0
};

/// Where a planned link crosses the edge of one of its steps.
VECTOR2D StepPoint( const TOPO_MESH& aMesh, const TOPO_PLAN::STEP& aStep );

/**
 * The links that go the same way for a while, side by side with no pad between them, make one road: one of
 * them leads and the others are drawn as copies of it.  The leader that keeps most lanes together is taken
 * first.  No lane follows one that follows it, and a place is kept free for every lane that joins between.
 * @param aLinks single-net links, each with its plan of the same index, made by RouteSketch.
 * @return for each link the stretches it follows another on.
 */
std::vector<std::vector<ROAD_RUN>> FindRoads( const TOPO_MESH& aMesh, const std::vector<BUNDLE>& aLinks,
                                              const std::vector<TOPO_PLAN>& aPlans, int aPitch );

/// From the end of a road to pins that its lanes run straight into (nm)
constexpr double PINS_AHEAD = 3000000;

/// How far apart the lanes of a road lie: a via on one of them leaves the next one free.
inline int LanePitch( int aWidth, int aClearance, int aVia )
{
    return ( aVia + aWidth ) / 2 + aClearance;
}

/// How far lane aLane of aCount lies from the line of its road: they lie evenly about it.
inline int LaneAside( int aLane, int aCount, int aPitch )
{
    return aPitch * ( 2 * aLane + 1 - aCount ) / 2;
}

/// The line moved sideways by aBy, to the side where the cross product with its way is positive.  Its pieces
/// keep their direction; one that would turn round is left out.
std::vector<VECTOR2I> OffsetLine( std::vector<VECTOR2I> aLine, int aBy );

#endif // PCBUDDY_TOPO_ROADS_H
