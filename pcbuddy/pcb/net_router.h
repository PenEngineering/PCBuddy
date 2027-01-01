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

#ifndef PCBUDDY_NET_ROUTER_H
#define PCBUDDY_NET_ROUTER_H

#include <pcbuddy/pcb/topo/sketch.h>
#include <pcbuddy/pcb/track_builder.h>

#include <kiid.h>
#include <math/box2.h>

#include <limits>
#include <memory>
#include <optional>
#include <geometry/seg.h>
#include <geometry/shape_rect.h>
#include <set>
#include <string>
#include <unordered_map>

class BOARD_ITEM;
class NETINFO_ITEM;
class SHAPE;
class ZONE;


/// A routed connection, or the reason there is none (then built is empty).
struct NET_ROUTE
{
    BUILT             built;
    std::string       failure;
    std::vector<KIID> victims; ///< rippable items of other nets the path runs over (rip-up only)
    bool              strip = false; ///< the path runs over a cap-to-IC return strip
};


/// History cost of contested places, PathFinder style: per copper layer index and 0.2 mm cell.
using CONGESTION = std::unordered_map<int64_t, float>;

/// Grid cells rastered and searched by all routing so far: a clock that ignores the machine load
size_t SearchSteps();

/// Raise the history cost along aItem (a track or via), on the copper layers of aLayers it is on.
void AddCongestion( CONGESTION& aCongestion, const std::vector<PCB_LAYER_ID>& aLayers, const BOARD_ITEM& aItem );


/// Per layer of the copper stack: an inner layer poured over most of the board.
std::vector<bool> PlaneLayers( BOARD& aBoard );

/// A copper zone on outer layers only, under half the board: it carries a part's current, but it
/// is not a plane that pads anywhere can reach with a via
bool IsLocalPour( const BOARD& aBoard, const ZONE& aZone );


/**
 * Routes connections of one net.  The other nets' copper, holes, the board edge and rule-area
 * keepouts are collected once with their clearances to the net, then rasterized for each
 * connection into a 0.025 mm grid over a window round its two ends, which grows when no path is
 * found.  An A* search over the enabled copper layers, with through vias to change layer, prefers
 * few bends, short paths, the layer's preferred direction and room left near other nets' pads.
 * The path is cut into the fewest 45 degree segments, built with BuildTrack and BuildVia at the
 * net's widths (narrowed near the end pads only where the full width has no way out), then checked
 * with CheckItems; a path that would short or cross another net is never returned.  Nothing is
 * added to the board.
 */
class NET_ROUTER
{
public:
    /// aRippable: other nets' tracks and vias a rip-up search may run over.  On an inner plane layer
    /// a signal takes no track and power takes none under a fast net, unless aUsePlaneLayers.
    NET_ROUTER( BOARD& aBoard, NETINFO_ITEM& aNet, std::optional<bool> aArcCorners,
                const std::set<KIID>& aRippable = {}, bool aUsePlaneLayers = false );

    /**
     * Connect the copper of aFrom, starting at aFromPos, to the copper of aTo near aToPos (the
     * ratsnest anchors; a pad or via is entered at its centre).  With aCongestion the search may
     * cross rippable copper at a cost (plus the history cost there); the items it would then
     * conflict with are returned as victims, for the caller to rip up before adding the path.
     */
    NET_ROUTE Route( BOARD_CONNECTED_ITEM& aFrom, const VECTOR2I& aFromPos, BOARD_CONNECTED_ITEM& aTo,
                     const VECTOR2I& aToPos, const CONGESTION* aCongestion = nullptr );

    /// Multiplies what a via costs in the search; above 1 the path detours to save vias
    void SetViaScale( float aScale ) { m_viaScale = aScale; }

    /// A connection whose path hops layers is searched again over the whole board for a way round
    void SetWide( bool aWide ) { m_wide = aWide; }

    /// Everything the searches so far looked at: copper outside it had no say in what they found
    const BOX2I& Searched() const { return m_searched; }

    /// A route may end anywhere on the net's filled pours that aFrom is not joined to, by a via into them too
    void SetIntoPour( bool aInto ) { m_intoPour = aInto; }

    /// Polylines of a planned bundle: the connection whose ends match one of them is kept near it
    /// With aOn, the planned layer of each segment of the only lane, the search also pays for running on another;
    /// a segment marked in aHold is a line to stay on, not only to run near
    void SetLanes( std::vector<std::vector<SEG>> aLanes, std::vector<PCB_LAYER_ID> aOn = {}, std::vector<char> aHold = {} )
    {
        m_lanes = std::move( aLanes );
        m_laneLayers = std::move( aOn );
        m_laneHold = std::move( aHold );
    }

    /// The roads given to nets: a net with one runs along it only, and round the two ends as far as the road is
    /// away.  With aMayLeave a connection that finds no way there is routed anywhere
    void SetRoads( const std::vector<GIVEN_ROAD>& aRoads, bool aMayLeave );

    /// A line planned for another net but not laid yet: a track, or a via on each layer when it has no length
    struct RESERVED
    {
        SEG          line;
        PCB_LAYER_ID layer;
        int          width;
        float        cost = 0; ///< not 0: a spot lanes fought over, paid per cell whether taken now or not
        bool         drawn = false; ///< a track as it will be laid: worth running beside
    };

    /// What a cell across the way out of another net's fine-pitch pin costs, for a search into the pour
    void SetWayOutCost( float aCost ) { m_wayOutCost = aCost; }

    /// The search pays aCost per cell to come within aClearance of one of aLines.  With aGather it also
    /// pays a little to run anywhere but right beside one, so that lanes drawn together form buses.
    void SetReserved( std::vector<RESERVED> aLines, int aClearance, float aCost = 30, bool aGather = false )
    {
        m_reserved = std::move( aLines );
        m_reservedClearance = aClearance;
        m_reservedCost = aCost;
        m_gather = aGather;
    }

    /// One item's copper, hole or keepout on one layer, with the clearance the net keeps to it.
    struct OBSTACLE
    {
        std::shared_ptr<SHAPE> shape;
        BOX2I                  box;
        int                    layer; ///< index into the copper stack; -1 blocks vias only
        int                    track; ///< clearance for tracks, -1: tracks may cross
        int                    via;   ///< clearance for vias, -1: vias may sit on it
        bool                   pad;   ///< another net's pad: vias keep some extra room
        bool                   soft;  ///< rippable copper
        bool                   copper; ///< another net's copper: tracks keep some extra room
        bool                   under;  ///< another net's non-ground copper: tracks on other layers keep from under it
    };

private:
    /// Route in wider and wider windows, with aOnRoad on the net's roads only
    NET_ROUTE route( BOARD_CONNECTED_ITEM& aFrom, const VECTOR2I& aFromPos, BOARD_CONNECTED_ITEM& aTo,
                     const VECTOR2I& aToPos, const CONGESTION* aCongestion, bool aOnRoad );

    /// One search in aWindow; aRetry is set when a larger window might find a path.  A path found
    /// sets aCost to its search cost and aStrip when it runs over a cap-to-IC return strip.
    NET_ROUTE routeIn( BOARD_CONNECTED_ITEM& aFrom, const VECTOR2I& aFromPos, BOARD_CONNECTED_ITEM& aTo,
                       const VECTOR2I& aToPos, const BOX2I& aWindow, int aNeck, const CONGESTION* aCongestion,
                       bool aOnRoad, bool& aRetry, float& aCost, bool& aStrip,
                       float aMost = std::numeric_limits<float>::max() ); ///< paths no cheaper than aMost are not looked for

    BOARD&                    m_board;
    NETINFO_ITEM&             m_net;
    /// Some 8 cells lie across a way out: the two vias that pin then has to take
    static constexpr float    WAY_OUT_COST = 750;

    BOX2I                     m_searched;
    std::optional<bool>       m_arcCorners;
    std::vector<PCB_LAYER_ID> m_layers;
    int                       m_width;
    int                       m_minWidth; ///< the rules' minimum track width
    int                       m_via;
    float                     m_returnCost; ///< per cell over a cap-to-IC return strip
    float                     m_viaScale = 1;
    bool                      m_wide = false;
    bool                      m_intoPour = false;
    float                     m_wayOutCost = WAY_OUT_COST;
    std::vector<std::vector<SEG>> m_lanes; ///< see SetLanes
    std::vector<PCB_LAYER_ID>     m_laneLayers; ///< see SetLanes
    std::vector<char>             m_laneHold;   ///< see SetLanes
    std::vector<RESERVED>         m_reserved; ///< see SetReserved
    int                           m_reservedClearance = 0;
    float                         m_reservedCost = 0;
    bool                          m_gather = false;
    std::vector<std::pair<GIVEN_ROAD::LEG, int>> m_roads; ///< the net's, with how far each reaches; see SetRoads
    bool                          m_mayLeave = false;
    std::vector<OBSTACLE>     m_obstacles;
    std::vector<std::pair<SEG, size_t>> m_waysOut; ///< straight out from other nets' fine-pitch pins, with the layer

    /// Area of another net's copper that tracks pay to cross: level 1 over a plane that is not on
    /// the parts' side, 2 a local pour, 3 that plane under a multi-pin part, 4 between a
    /// decoupling cap's plane pad and its IC's
    struct PLANE_AREA
    {
        size_t                 layer;
        std::shared_ptr<SHAPE> area;
        uint8_t    level;
    };

    std::vector<PLANE_AREA>   m_planeAreas;
    std::vector<bool>         m_plane;  ///< per layer: an inner plane to keep whole under fast nets
    bool                      m_fast = false;
    bool                      m_switching = false;
    bool                      m_signal = false; ///< neither power nor ground
    int                       m_stubScale = 1;
    std::vector<std::shared_ptr<SHAPE>> m_fastCopper; ///< other fast nets' tracks and pads

    std::vector<VECTOR2I>     m_snaps;    ///< the net's pad centres and track ends
    std::set<KIID>            m_rippable;
};

#endif
