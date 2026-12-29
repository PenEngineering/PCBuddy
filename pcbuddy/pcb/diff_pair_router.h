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

#ifndef PCBUDDY_DIFF_PAIR_ROUTER_H
#define PCBUDDY_DIFF_PAIR_ROUTER_H

#include <pcbuddy/pcb/routing_tools.h>

#include <memory>
#include <vector>

class BOARD_CONNECTED_ITEM;
class PAD;


/**
 * Register route_diff_pair (TOOL_DOMAIN::PCB): routes both nets of a differential pair together with
 * KiCad's interactive diff pair router (walkaround mode, so other copper is not moved), through the
 * agent's waypoints, staged in the session's commit.  aSession must outlive aTools.
 */
void RegisterDiffPairTools( TOOL_REGISTRY& aTools, ROUTING_SESSION& aSession );

/// Where two nets go together: the pads of both on each part that has both, or on two like two-pad parts side
/// by side (series resistors), one on each net.  Parts to ground, as a crystal's load capacitors, are no such place
std::vector<std::vector<PAD*>> PairPlaces( BOARD& aBoard, int aNet, int aPartner );

/// The coupled copper of the differential pair from aFrom to aTo, two pads of one of its nets, not on the board
/// yet; empty when no coupled way is found
std::vector<std::unique_ptr<BOARD_CONNECTED_ITEM>> LayPair( BOARD& aBoard, ROUTING_SESSION& aSession, PAD& aFrom, PAD& aTo,
                                                            bool aArcs );

#endif
