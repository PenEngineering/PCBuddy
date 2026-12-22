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

#ifndef PCBUDDY_TOPO_PLAN_H
#define PCBUDDY_TOPO_PLAN_H

#include <math/vector2d.h>

#include <cstdint>
#include <vector>

class BOARD;
class TOPO_MESH;


/// Nets that run side by side between two parts, in pin order.
struct BUNDLE
{
    std::vector<int>      nets;  ///< ordered by place along the start end, right to left of the way to the finish
    std::vector<VECTOR2I> from;  ///< each net's pin at the start end
    std::vector<VECTOR2I> to;    ///< each net's pin at the finish end
    std::vector<int>      width; ///< track width of each net
};


/// The plan of one bundle: the mesh edges it crosses, in order, and the nets in order on each.
struct TOPO_PLAN
{
    struct STEP
    {
        int              edge;
        int              layer;
        std::vector<int> nets; ///< in order along the edge, from its first node to its second
        int              slotLo = 0; ///< the bundle's stretch of an edge it shares, from its first node; none when
        int              slotHi = 0; ///< slotHi is not above slotLo
    };

    /// Two neighbouring nets trade places in a triangle.
    struct VIA_AT
    {
        int              triangle;
        int              fromLayer;
        int              toLayer;
        std::vector<int> nets;
    };

    std::vector<STEP>   steps;
    std::vector<VIA_AT> vias;
    std::vector<VIA_AT> changes; ///< a net alone changes layer in a triangle; .nets is empty
    std::vector<size_t> changeAt; ///< steps before each change
};


/**
 * Groups of aMinGroup or more nets whose links (a net's pads joined by a spanning tree, at least aMinLink long)
 * have both ends within aReach of the longest link's ends, at most aMaxGroup to a group; with aFar set, the
 * far ends may lie up to aFar apart where the links head within 45 degrees of each other: a fan out of one
 * part.  Nets that have a zone
 * are left out: a plane
 * connects them.
 */
std::vector<BUNDLE> FindBundles( BOARD& aBoard, int aReach = 4000000, int aMinLink = 3000000, size_t aMinGroup = 3,
                                size_t aMaxGroup = SIZE_MAX, int aFar = 0 );

/**
 * One plan per bundle: a path of mesh edges with room for the whole bundle, found by a negotiated
 * search so bundles do not fill the same edge, then the ordered nets for each edge it crosses.
 * A bundle with no path gets an empty plan.
 */
/// aVia, when positive, is the via diameter: a bundle of one net may then change layer where a triangle has room for it.
std::vector<TOPO_PLAN> PlanBundles( const TOPO_MESH& aMesh, const std::vector<BUNDLE>& aBundles, int aClearance, int aVia = 0 );

#endif
