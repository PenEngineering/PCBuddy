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

#ifndef PCBUDDY_TOPO_BALL_VIAS_H
#define PCBUDDY_TOPO_BALL_VIAS_H

#include <pcbuddy/pcb/topo/pin_rows.h>

#include <array>
#include <map>
#include <utility>

#include <board_design_settings.h>

class BOARD;
class FOOTPRINT;

/// The balls of a part whose pads fill a grid (BGA), by how far in they are: 1 for the outermost row.  Empty for any other part.
std::map<PAD*, int> BallRings( const FOOTPRINT& aPart );

using LINK_END = std::pair<size_t, int>; ///< a link and which of its ends

/**
 * The links that leave a part side by side, the largest group first: those of each side of its pins.  The balls of a
 * side go all ways and stand in no order, so theirs go by the pins at the other end; between two ball grids the links
 * from one to the other are a group.
 *
 * @param aPins the pins at both ends of every link, null for one on a small part
 * @param aBalls the balls among them, as BallRings has them
 */
std::vector<std::vector<LINK_END>> LinkRows( const std::vector<std::array<PAD*, 2>>& aPins, const std::map<PAD*, int>& aBalls );

/**
 * A via for each of these balls of one part, each in the middle of four balls and on a short diagonal from its own.
 * They point away from the middle of the part, which leaves a free cross there and straight aisles to the edge; one
 * whose place is taken or does not fit turns another way, and those beside it with it where that makes room.
 *
 * @param aBalls the balls that want a via, the most important first
 * @param aFits whether this exit can be laid on the board as it is
 * @return the exits of the balls that have a place, .way filled in
 */
std::vector<PIN_EXIT> PlanBallVias( const FOOTPRINT& aPart, const std::vector<PAD*>& aBalls,
                                    const std::function<bool( const PIN_EXIT& )>& aFits );

/// Where the usual via of a board does not fit between four balls, and the one that does.
struct BALL_VIA
{
    BOX2I         field; ///< the balls and the places around the outermost
    VIA_DIMENSION via;
};

/// The parts whose balls stand too close for the usual via, each with the smallest via that the rules allow there.  A part
/// where that one does not fit either is not among them.
std::vector<BALL_VIA> BallVias( BOARD& aBoard );

/// The via for a place: aUsual, unless one of aBallVias is for there.
VIA_DIMENSION ViaAt( const std::vector<BALL_VIA>& aBallVias, const VECTOR2I& aAt, const VIA_DIMENSION& aUsual );

#endif
