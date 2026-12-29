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

#ifndef PCBUDDY_TOPO_PIN_ROWS_H
#define PCBUDDY_TOPO_PIN_ROWS_H

#include <math/vector2d.h>

#include <functional>
#include <set>
#include <vector>

class BOARD;
class PAD;

/// A pin that leaves its layer: straight off its side of the part, closing up to its via at 45 degrees.
struct PIN_EXIT
{
    PAD*                  pad;
    VECTOR2I              wish; ///< where a plan for this pin alone would change layer
    std::vector<VECTOR2I> way;  ///< from the pad to the via
    int                   road = -1; ///< pins of one road take the same side of their row; -1 for a pin on none
};

/**
 * Pins next to each other on one side of a part change layer together: their vias stand on one straight
 * line, in pin order, on the side of the pins where the copper is shortest.  Pins of different roads choose
 * their side apart, and so do pins on no road that would go opposite ways.  A row with no room for all
 * its vias is split at its widest gap.  Pins of parts with few pads are left out.
 * Where the pins stand closer than vias can, the row leaves room for a track between them and it, if there is any.
 * The pins between and beside them that stay on their layer keep room for a track past the vias, among
 * what stands there already too: a row that would shut one in moves along its side.
 *
 * @param aPins one entry per pin that wants to change layer, .way not used
 * @param aPassing the pins that have links and stay on their layer
 * @param aPitch least distance between two vias of a row
 * @param aTrackPitch least distance between two tracks
 * @param aStart least distance from a pad's edge to the middle of a via
 * @param aFits whether these exits can be laid; the exits of a row for which it is true are laid by the
 *              caller before the next row is asked for
 * @param aFree whether a track that way has room on the board as it is
 * @return the exits with room, .way filled in
 */
std::vector<PIN_EXIT> PlanPinRows( BOARD& aBoard, const std::vector<PIN_EXIT>& aPins, const std::set<PAD*>& aPassing, int aPitch,
                                   int aTrackPitch, int aStart, const std::function<bool( const std::vector<PIN_EXIT>& )>& aFits,
                                   const std::function<bool( const PIN_EXIT& )>& aFree );

/// The side of its part a pin belongs to, 0 to 3: the edge of the part's pins it lies nearest to.
int PinSide( const PAD& aPad );

/// The way off its part from a pin's side, of length one.
VECTOR2D PinOutward( const PAD& aPad );

#endif
