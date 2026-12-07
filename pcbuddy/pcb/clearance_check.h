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

#ifndef PCBUDDY_CLEARANCE_CHECK_H
#define PCBUDDY_CLEARANCE_CHECK_H

#include <kiid.h>
#include <math/vector2d.h>
#include <wx/string.h>

#include <string>
#include <vector>

class BOARD;
class BOARD_ITEM;


/// A rule or item the engine could not measure.
struct UNCHECKED
{
    std::string       rule;
    std::vector<KIID> items;
    wxString          reason;
};


/// One measured violation, in board units.
struct DRC_HIT
{
    /// "clearance" | "short" | "crossing" | "hole_clearance" | "min_width" | "annular"
    /// | "hole_to_hole" | "edge" | "keepout" | "clearance_margin" | "hole_to_hole_margin" | "edge_margin"
    wxString          kind;
    std::vector<KIID> items;
    VECTOR2I          at;
    int               actual = 0;
    int               required = 0;
};


/// Extra gaps to report on top of the board's own rules: a hit with kind "<kind>_margin" is
/// above the rule but below the margin.  Zero leaves the kind off.
struct CHECK_MARGINS
{
    int clearance = 0;
    int edge = 0;
    int holeToHole = 0;
};


/**
 * Measure aItems against the rest of the board with the board's own constraints.
 *
 * Mirrors the DRC providers for copper clearance, track width, via annular ring, hole to hole and
 * edge clearance, using DRC_ENGINE::EvalRules for the required value. Other-net zone fills are
 * not measured; each item near one is appended to aUnchecked.
 */
std::vector<DRC_HIT> CheckItems( BOARD& aBoard, const std::vector<BOARD_ITEM*>& aItems,
                                 std::vector<UNCHECKED>& aUnchecked, const CHECK_MARGINS& aMargins = {} );

#endif
