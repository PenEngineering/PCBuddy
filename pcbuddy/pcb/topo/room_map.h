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

#ifndef PCBUDDY_TOPO_ROOM_MAP_H
#define PCBUDDY_TOPO_ROOM_MAP_H

#include <pcbuddy/pcb/topo/plan.h>
#include <pcbuddy/pcb/topo/sketch.h>

#include <map>
#include <set>

class TOPO_MESH;

/**
 * How full the board gets, known before any link is planned: every bus takes a rough road through the mesh,
 * as wide as all its nets, and a road with no room left for it counts as longer.
 */
class ROOM_MAP
{
public:
    /// @param aPlane per layer of the copper stack: a plane, which no road runs on
    /// @param aGiven for nets with a road given to them, any other way counts as longer
    ROOM_MAP( const TOPO_MESH& aMesh, int aClearance, int aWidth, const std::vector<bool>& aPlane,
              const std::vector<GIVEN_ROAD>& aGiven = {} );

    /// Every bus on its road; what lay there before is taken up.
    void Lay( const std::vector<BUNDLE>& aBuses );

    /// How long the road is from any of aFrom to the nearest pin of each group of aTo, for nets aNets side by
    /// side, with their own roads taken up.
    std::vector<double> Lengths( const std::vector<int>& aNets, const std::vector<VECTOR2I>& aFrom,
                                 const std::vector<std::vector<VECTOR2I>>& aTo );

private:
    using PLACE = int; ///< an edge crossed on a layer: edge * layers + layer

    /// What a search found
    struct WAYS
    {
        std::vector<double> length;  ///< per place, the road to it
        std::vector<PLACE>  before;  ///< per place reached, the one before it
        std::vector<PLACE>  reached;
    };

    /// Road length to the places, and the place before each on the way, from the pins at aFrom until the nearest pin
    /// of aTo is reached; what lies farther is not looked at
    /// @param aAll until each of them is, not only the nearest
    /// @param aByRoad ways beside the roads given to the nets count as longer
    void search( const std::vector<VECTOR2I>& aFrom, const std::vector<VECTOR2I>& aTo, bool aAll, const std::vector<int>& aNets,
                 const std::vector<int>& aUsed, WAYS& aWays, bool aByRoad = true ) const;

    /// The places a pin's track can leave by
    std::vector<PLACE> exits( const VECTOR2I& aPin ) const;

    /// How far a pin is from the nearest road given to any of the nets, 0 when they have none
    double toRoad( const std::vector<int>& aNets, const VECTOR2I& aPin ) const;

    double   toPin( PLACE aPlace, const VECTOR2I& aPin ) const;
    VECTOR2D middle( int aEdge ) const;

    const TOPO_MESH&                   m_mesh;
    int                                m_layers;
    std::vector<int>                   m_room;  ///< per place, the lanes that fit
    std::vector<std::vector<int>>      m_beside; ///< per edge, the edges it shares a triangle with
    std::map<std::pair<int, int>, int> m_nodeAt;
    std::map<std::pair<int, int>, int> m_edgeOf;
    std::vector<std::vector<int>>      m_around; ///< per node, the edges across from it in its triangles

    struct ROAD
    {
        std::set<int>      nets;
        std::vector<PLACE> places;
        std::vector<SEG>   line; ///< of a given road
    };

    std::vector<ROAD> m_roads;
    std::vector<ROAD> m_given;
    WAYS              m_ways;   ///< kept from one search to the next: clearing it all costs more than most searches
    WAYS              m_direct; ///< with no road to keep to
};

#endif
