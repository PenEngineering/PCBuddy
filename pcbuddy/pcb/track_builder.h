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


#ifndef PCBUDDY_TRACK_BUILDER_H
#define PCBUDDY_TRACK_BUILDER_H

#include <layer_ids.h>
#include <math/vector2d.h>
#include <wx/string.h>

#include <memory>
#include <optional>
#include <vector>

class BOARD;
class BOARD_CONNECTED_ITEM;


struct TRACK_REQUEST
{
    wxString              net;
    PCB_LAYER_ID          layer = F_Cu;
    std::optional<double> widthMm;
    std::vector<VECTOR2I> points;
    bool                  snap45 = true;
    std::optional<bool>   arcCorners; ///< unset = DEFAULTS::arcCorners for the net
};


/// A point the builder moved or a joint it added, so the report never hides it from the AI.
struct ADJUSTMENT
{
    wxString what; ///< snap_45, snap_pad, snap_via or snap_track
    VECTOR2I from;
    VECTOR2I to;
};


struct BUILT
{
    std::vector<std::unique_ptr<BOARD_CONNECTED_ITEM>> items;
    std::vector<ADJUSTMENT>                            adjusted;
};


/**
 * Turn a polyline into PCB_TRACK and PCB_ARC items.  Items are parented to aBoard but not added;
 * the caller releases them into a commit.  Throws TOOL_ERROR for an unknown net, a layer that is
 * not an enabled copper layer, or fewer than two distinct points.
 */
BUILT BuildTrack( BOARD& aBoard, const TRACK_REQUEST& aReq );

/**
 * One via.  Outer-to-outer is a through via, outer-to-inner blind, inner-to-inner buried.  This
 * KiCad has no per-board via type switch, so any pair of distinct enabled copper layers is
 * accepted.  Throws TOOL_ERROR otherwise.
 */
BUILT BuildVia( BOARD& aBoard, const wxString& aNet, const VECTOR2I& aAt, PCB_LAYER_ID aFrom, PCB_LAYER_ID aTo,
                std::optional<double> aSizeMm, std::optional<double> aDrillMm );

#endif
