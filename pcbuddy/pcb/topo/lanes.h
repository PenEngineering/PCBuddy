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

#include <optional>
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

/// The corner that turns the leg from aFrom to aTo into a 45 degree piece and a straight one, or none
/// when the leg already runs at a multiple of 45 degrees.  The piece running on the way aBefore (the
/// leg before) runs goes first.
std::optional<VECTOR2D> OctilinearCorner( const VECTOR2D& aFrom, const VECTOR2D& aTo,
                                          const VECTOR2D& aBefore = VECTOR2D() );

/// Splits each leg of a polyline that is not at a multiple of 45 degrees, as a person draws a track.
void Octilinear( std::vector<VECTOR2I>& aPts );

#endif
