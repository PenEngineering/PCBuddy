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

#ifndef PCBUDDY_BOARD_ROUTER_H
#define PCBUDDY_BOARD_ROUTER_H

#include <nlohmann/json.hpp>

#include <functional>
#include <vector>

class BOARD;
class BOARD_ITEM;
class PCB_TRACK;
struct ROUTING_SESSION;


/**
 * route_board: route the whole board with NET_ROUTER.
 *
 * mode from_scratch first takes up every unlocked track and via; complete routes what the ratsnest
 * still shows; improve also reroutes existing copper.  Power and ground nets go first, then the
 * shortest nets.  Connections that find no free path are routed again over rippable copper
 * (unlocked, not in keep, not a differential pair) with PathFinder-style negotiated congestion:
 * the nets they cross are ripped up and routed again, with a history cost growing where nets
 * keep competing.  Improvement passes then reroute each net against the rest and keep the result
 * when the cost (unrouted, vias, length, segments) drops, until no gain or time_s runs out.
 * Everything is staged in the session's commit and pushed once.
 */
nlohmann::json RouteBoard( ROUTING_SESSION& aSession, const nlohmann::json& aArgs );

/**
 * Push and shove, limited: move each victim, a straight track or a via that aMovable allows,
 * sideways by the smallest offset (0.05 mm steps up to 1 mm, either way) that clears it and aPath.
 * A track's neighbours keep their direction, its shared ends sliding along them; a via moves along
 * its tracks, which must lie on one line.  Pads never move.  Returns false, with every victim back
 * where it was, when one cannot be cleared.
 */
bool ShoveAside( BOARD& aBoard, const std::vector<BOARD_ITEM*>& aPath, const std::vector<PCB_TRACK*>& aVictims,
                 const std::function<bool( BOARD_ITEM* )>& aMovable );

#endif
