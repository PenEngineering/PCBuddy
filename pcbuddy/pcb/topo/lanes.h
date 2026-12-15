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

#ifndef PCBUDDY_TOPO_LANES_H
#define PCBUDDY_TOPO_LANES_H

#include <pcbuddy/pcb/topo/plan.h>

#include <geometry/seg.h>

#include <map>
#include <vector>

/**
 * The lanes of a planned bundle, as polylines (chains of segments) per net.  The bundle's centreline
 * runs through the middles of the mesh edges its plan crosses, simplified so that it does not zigzag
 * across the triangles; lane k of n is that line moved sideways by (k - (n - 1) / 2) times aPitch
 * (k its place in the order at that point).  Each lane starts at its net's first pin and ends at its
 * last.  A net in several bundles has a polyline per bundle.  For a plan with layer changes (one net)
 * the lane passes through the via points in order, and aVias, if given, receives them.
 */
std::map<int, std::vector<std::vector<SEG>>> BuildLanes( const TOPO_MESH& aMesh, const TOPO_PLAN& aPlan,
                                                         const BUNDLE& aBundle, int aPitch,
                                                         std::vector<VECTOR2I>* aVias = nullptr );

#endif
