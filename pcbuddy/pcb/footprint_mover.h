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

#ifndef PCBUDDY_FOOTPRINT_MOVER_H
#define PCBUDDY_FOOTPRINT_MOVER_H

#include <geometry/eda_angle.h>
#include <geometry/shape_poly_set.h>
#include <math/vector2d.h>
#include <wx/string.h>

#include <vector>

class BOARD;
class BOARD_COMMIT;
class FOOTPRINT;
struct PCB_EDIT_SESSION;


/// The area aFp claims on its side: its courtyard, else its pads and graphics plus a small margin.
SHAPE_POLY_SET FootprintKeepout( const FOOTPRINT& aFp );


/// Where a move will put a footprint.
struct PLACEMENT
{
    FOOTPRINT* fp;
    VECTOR2I   pos;
    EDA_ANGLE  angle;
};


/**
 * Why the footprints of \a aPlan may not all go where it says: a keep-out that would overlap another
 * footprint's on the same side (other footprints of the plan at their new spots), or pads that would
 * leave the board outline when there is one.  Names the colliding refs and the nearest free position
 * of each blocked footprint.  Empty when the plan is clear.
 */
wxString CheckPlacement( BOARD& aBoard, const std::vector<PLACEMENT>& aPlan );


enum class MOVE_OUTCOME
{
    DRAGGED,           ///< The router moved the footprint and kept its tracks connected
    FALLBACK_UNROUTED, ///< The footprint moved; tracks that no longer reach it were removed
    FAILED
};


struct MOVE_RESULT
{
    MOVE_OUTCOME outcome = MOVE_OUTCOME::FAILED;
    int          removedTracks = 0;
    wxString     message;
};


/**
 * Move a footprint without a mouse or a view.
 *
 * Tries a router component drag first, which keeps the attached tracks.  A rotation, or a
 * drag the router cannot complete, falls back to moving the footprint and removing the tracks
 * left dangling from its old pad positions; those connections are left unrouted.
 *
 * All changes are staged in \a aCommit; the caller pushes it.
 */
MOVE_RESULT MoveFootprint( BOARD& aBoard, FOOTPRINT& aFp, const VECTOR2I& aNewPos,
                           const EDA_ANGLE& aNewAngle, BOARD_COMMIT& aCommit );

/**
 * MoveFootprint into the session's commit, then push it.  With a proposal (Manual) the footprint and
 * the copper of its nets are recorded first so Reject restores them.  A failed move releases what it
 * recorded and pushes nothing.
 */
MOVE_RESULT MoveFootprintRecorded( PCB_EDIT_SESSION& aSession, FOOTPRINT& aFp, const VECTOR2I& aNewPos,
                                   const EDA_ANGLE& aNewAngle );

/// Flip a footprint to the other side in place, recorded as a move is; tracks on its pads are removed.
MOVE_RESULT FlipFootprintRecorded( PCB_EDIT_SESSION& aSession, FOOTPRINT& aFp );

#endif
