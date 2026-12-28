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

#ifndef PCBUDDY_TOPO_DRAW_PLAN_H
#define PCBUDDY_TOPO_DRAW_PLAN_H

#include <pcbuddy/pcb/topo/plan.h>

/// A planned link as it is drawn: one polyline per stretch between pins, vias and branches.  A stretch it shares
/// with an earlier link of its net is that one's, so it may have none of its own.
struct DRAWN_LINK
{
    struct RUN
    {
        int                   layer; ///< index into the copper stack
        std::vector<VECTOR2I> points;
    };

    std::vector<RUN>      runs;
    std::vector<VECTOR2I> vias; ///< at the ends of its runs; links of one net that meet there each have it
    bool                  drawn = false;
    int                   missing = 0; ///< the most room it lacks beside a pad or another lane, in nm
};

/**
 * Draws a plan made by RouteSketch in straight and 45 degree pieces.  The plan decides on which side of
 * every pad and of every other lane a link runs, on which layer, and where its vias are; the drawing only
 * finds the shortest line with the fewest corners that does so, and leaves room for the lanes planned
 * between it and the next pad.  Lanes that turn round the same pad therefore run side by side, one via and its
 * clearance apart where there is room, so that a via in one moves none of the others.
 * Links of one net planned side by side are one track with branches.
 * @param aLinks single-net links, each with its plan of the same index.
 * @param aVia the via diameter.
 */
std::vector<DRAWN_LINK> DrawPlan( const TOPO_MESH& aMesh, const std::vector<BUNDLE>& aLinks,
                                  const std::vector<TOPO_PLAN>& aPlans, int aClearance, int aVia );

#endif // PCBUDDY_TOPO_DRAW_PLAN_H
