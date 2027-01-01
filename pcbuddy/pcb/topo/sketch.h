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

#ifndef PCBUDDY_TOPO_SKETCH_H
#define PCBUDDY_TOPO_SKETCH_H

#include <map>
#include <optional>
#include <geometry/shape_line_chain.h>
#include <layer_ids.h>
#include <lset.h>
#include <pcbuddy/pcb/topo/plan.h>

class BOARD;
class PAD;


/// Where some nets are to run: a rough way, which their links keep to between their pins.
struct GIVEN_ROAD
{
    struct LEG
    {
        PCB_LAYER_ID     layer;
        SHAPE_LINE_CHAIN line;
        std::map<int, int> lanes; ///< by net, the lane it has for good, counted from the side of the first; empty while they are not given
        /// Nets of roads that were drawn beside each other and are one here: the first lies on the side of the first lane
        std::vector<std::pair<int, int>> sides;
        /// By net of a road drawn beside only a part of this one, from where to where; nothing beside another leg.  The other
        /// nets go all along
        std::map<int, std::optional<SEG>> parts;

        /// The leg as far as it is the road of a net; no line where it is not
        LEG PartOf( int aNet ) const;

        /// Whether crossing aEdge of the mesh, on the leg's layer, is on the road
        bool Crosses( const SEG& aEdge, double aReach ) const;
    };

    std::vector<int> nets;
    std::vector<LEG> legs;

    /// The nets of each road this one was joined from; none for a road as drawn
    std::vector<std::vector<int>> drawn;

    /// The nets that were drawn as one road
    std::vector<std::vector<int>> Drawn() const { return drawn.empty() ? std::vector<std::vector<int>>( 1, nets ) : drawn; }

    /// How far to each side of its line the road goes: its nets side by side and some room to spare
    double Reach( int aWidth, int aClearance ) const;
};


/// Roads that run side by side on one layer are one road there: its nets then get their lanes together, in one order.
/// aPitch: from lane to lane.
void JoinRoads( std::vector<GIVEN_ROAD>& aRoads, int aPitch );


/// Draws the roads at multiples of 45 degrees, as tracks run, with few corners.  What is drawn is a rough hand's: its
/// points move aside to where the lanes are clear of parts, of the edge and of the other roads, and roads that meet
/// move together.
/// aPitch: from lane to lane.
void SquareRoads( std::vector<GIVEN_ROAD>& aRoads, BOARD& aBoard, int aWidth, int aClearance, int aPitch );


/// Moves the last stretch of a road aside, by half a lane at most, so that its lanes run straight into the pins of its nets
/// ahead of it.  An end where another road takes the nets on stays where it is.
/// aPitch: from lane to lane.
void AlignRoads( std::vector<GIVEN_ROAD>& aRoads, const BOARD& aBoard, int aPitch );


/// Where two roads of different nets cross on one layer, the smaller one may pass on the other side of the board.
void BridgeRoads( std::vector<GIVEN_ROAD>& aRoads, int aWidth, int aClearance );


/**
 * The corners that lanes on their roads turn round, and the layer of each: where the roads that share nets,
 * taken together, bend inwards.  A lane drawn as short as it goes would cut them.  A corner on a road
 * of other nets is left out: it would stand in the way of the lanes there.  So is a gentle one with pins of the
 * road's own links in the bend, which join the road past it.
 */
std::vector<std::pair<VECTOR2I, PCB_LAYER_ID>> RoadTurns( const std::vector<GIVEN_ROAD>& aRoads, const std::vector<BUNDLE>& aLinks, int aWidth, int aClearance );


/// The lanes that the nets of the roads got.
struct LANES_GIVEN
{
    struct LINE
    {
        int              net;
        PCB_LAYER_ID     layer;
        SHAPE_LINE_CHAIN way;
    };

    std::vector<std::array<LSET, 2>>             pins;      ///< given: by link and end, the layers of the pin there, which may have its via beside it
    std::vector<std::array<const PAD*, 2>>       pads;      ///< given: by link and end, the pad there, if any
    bool                                         draft = false; ///< given: only lay the links and let each ask once for room, as for finding out where they leave their pins; no more tidying
    bool                                         last = true;   ///< given: no round follows, so take links up in groups to make the whole cheaper
    std::vector<std::vector<std::map<int, int>>> lanes;     ///< by road, leg and net, as GIVEN_ROAD::LEG::lanes
    std::vector<std::vector<VECTOR2I>>           junctions; ///< by link, where it changes from a lane to one on another layer: they cross there
    std::vector<std::array<SHAPE_LINE_CHAIN, 2>> entries;   ///< by link and end, the lane it gets on to from a pin on another layer beside it; empty for others
    std::vector<LINE>                            lines;     ///< every lane given
};


/**
 * The topological plan of a board: every link threaded through the mesh between the links already
 * planned, never crossing one of another net on its layer, so each mesh edge holds its nets in an
 * order that is true from end to end.  Running beside a planned link costs less than running alone,
 * which is what forms buses.  A layer is changed on a mesh edge, where the via takes a place in the
 * order of both layers, so vias sit in rows beside passing tracks.
 *
 * @param aLinks one net each, from .from[0] to .to[0]
 * @param aVia the via diameter; 0 allows no layer change
 * @param aPlane per layer of the copper stack: a plane, which no link runs on
 * @param aRows links that start at neighbouring pins of a part's side: they leave as one group, on one layer,
 *              and each turns off it near where it goes
 * @param aRoads a link of a net with a road runs on that road only, but for getting to it from its pins
 * @param aFound takes the lanes the nets got on the roads, if given
 * @param aCrew how many threads plan; the plan is the same with any number.  0 takes as many as the machine has
 * @return one plan per link, in the order given; .found is false where no way exists
 */
std::vector<TOPO_PLAN> RouteSketch( const TOPO_MESH& aMesh, const std::vector<BUNDLE>& aLinks, int aClearance,
                                    int aVia, const std::vector<bool>& aPlane = {},
                                    const std::vector<std::vector<size_t>>& aRows = {},
                                    const std::vector<GIVEN_ROAD>& aRoads = {}, LANES_GIVEN* aFound = nullptr,
                                    int aCrew = 0 );

#endif
