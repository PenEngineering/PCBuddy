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


#include <pcbuddy/pcb/routing_tools.h>

#include <board.h>
#include <board_commit.h>
#include <connectivity/connectivity_algo.h>
#include <connectivity/connectivity_data.h>
#include <footprint.h>
#include <pad.h>
#include <pcb_track.h>
#include <ratsnest/ratsnest_data.h>
#include <zone.h>

#include <pcbuddy/agent/tool_registry.h>
#include <pcbuddy/pcb/board_router.h>
#include <pcbuddy/pcb/clearance_check.h>
#include <pcbuddy/pcb/length_tuner.h>
#include <pcbuddy/pcb/net_router.h>
#include <pcbuddy/pcb/report.h>
#include <pcbuddy/pcb/rules_table.h>
#include <pcbuddy/pcb/track_builder.h>

#include <algorithm>
#include <map>
#include <set>

using json = nlohmann::json;


namespace
{

const int REVIEW_PER_RULE = 5; ///< Open findings of one rule a whole-board review lists

int iu( double aMm )
{
    return pcbIUScale.mmToIU( aMm );
}


double mmOf( int aIU )
{
    return pcbIUScale.IUTomm( aIU );
}


VECTOR2I parsePoint( const json& aJson )
{
    return { iu( aJson.at( "x_mm" ).get<double>() ), iu( aJson.at( "y_mm" ).get<double>() ) };
}


json pointJson( const VECTOR2I& aAt )
{
    return { { "x_mm", mmOf( aAt.x ) }, { "y_mm", mmOf( aAt.y ) } };
}


PCB_LAYER_ID parseLayer( BOARD& aBoard, const std::string& aName )
{
    PCB_LAYER_ID layer = aBoard.GetLayerID( wxString::FromUTF8( aName ) );

    if( layer == UNDEFINED_LAYER )
        throw TOOL_ERROR( "unknown layer " + aName );

    return layer;
}


/// The board item with aId.  A deleted item or one removed by the user's undo is an error naming the id.
BOARD_ITEM* resolve( BOARD& aBoard, const std::string& aId )
{
    BOARD_ITEM* item = nullptr;

    try
    {
        item = aBoard.ResolveItem( KIID( aId ), true );
    }
    catch( const std::exception& )
    {
    }

    if( !item )
        throw TOOL_ERROR( "no item with id " + aId + " (deleted, or removed by undo)" );

    return item;
}


PCB_TRACK* resolveTrack( BOARD& aBoard, const std::string& aId )
{
    BOARD_ITEM* item = resolve( aBoard, aId );

    if( item->Type() != PCB_TRACE_T && item->Type() != PCB_ARC_T )
        throw TOOL_ERROR( "item " + aId + " is not a track or arc" );

    return static_cast<PCB_TRACK*>( item );
}


TRACK_REQUEST parseRequest( BOARD& aBoard, const json& aArgs )
{
    TRACK_REQUEST req;

    req.net = wxString::FromUTF8( aArgs.at( "net" ).get<std::string>() );
    req.layer = aArgs.contains( "layer" ) ? parseLayer( aBoard, aArgs["layer"].get<std::string>() ) : F_Cu;
    req.snap45 = aArgs.value( "snap_45", true );

    if( aArgs.contains( "width_mm" ) )
        req.widthMm = aArgs["width_mm"].get<double>();

    if( aArgs.contains( "arc_corners" ) )
        req.arcCorners = aArgs["arc_corners"].get<bool>();

    for( const json& p : aArgs.at( "points" ) )
        req.points.push_back( parsePoint( p ) );

    return req;
}


std::vector<ACK_REQUEST> parseAcks( const json& aArgs )
{
    std::vector<ACK_REQUEST> acks;

    for( const json& a : aArgs.value( "acknowledge", json::array() ) )
        acks.push_back( { a.at( "rule" ).get<std::string>(), wxString::FromUTF8( a.at( "reason" ).get<std::string>() ) } );

    return acks;
}


std::vector<BOARD_CONNECTED_ITEM*> asConnected( const std::vector<std::unique_ptr<BOARD_CONNECTED_ITEM>>& aItems )
{
    std::vector<BOARD_CONNECTED_ITEM*> out;

    for( const auto& item : aItems )
        out.push_back( item.get() );

    return out;
}


/// Push what the session's commit holds, then report on aItems with the ratsnest change since aBefore.
json pushAndReport( ROUTING_SESSION& aS, const std::vector<BOARD_CONNECTED_ITEM*>& aItems,
                    const std::vector<ADJUSTMENT>& aAdjusted, const std::vector<ACK_REQUEST>& aAcks,
                    const RATSNEST_SNAPSHOT& aBefore )
{
    aS.push();
    return BuildReport( *aS.board, aItems, aAdjusted, aS.engine, aS.findings, aAcks, aBefore );
}


/// Stage a built item set into the call's commit, push and return the short report: ids, the
/// violation count with the first three, the rule finding count, connects and newly_connected.
json stageBuilt( ROUTING_SESSION& aS, BUILT& aBuilt, const std::vector<ACK_REQUEST>& aAcks )
{
    std::vector<BOARD_CONNECTED_ITEM*> items = asConnected( aBuilt.items );
    std::set<int>                      nets;

    for( BOARD_CONNECTED_ITEM* item : items )
        nets.insert( item->GetNetCode() );

    RATSNEST_SNAPSHOT before = SnapshotRatsnest( *aS.board, nets );

    for( auto& item : aBuilt.items )
        aS.commit().Add( item.release() );

    json full = pushAndReport( aS, items, aBuilt.adjusted, aAcks, before );
    json out = { { "ids", full["ids"] },
                 { "violations_count", full["violations"].size() },
                 { "violations", json::array() },
                 { "rule_findings_count", full["rule_findings"].size() },
                 { "connects", full["connects"] },
                 { "newly_connected", full["newly_connected"] } };

    for( size_t i = 0; i < full["violations"].size() && i < 3; ++i )
    {
        json& v = full["violations"][i];
        json  brief = { { "id", v["id"] },
                        { "rule", v["rule"] },
                        { "kind", v["kind"] },
                        { "severity", v["severity"] },
                        { "at", v["at"] },
                        { "actual_mm", v["actual_mm"] },
                        { "required_mm", v["required_mm"] } };

        if( v.contains( "acknowledged" ) )
            brief["acknowledged"] = v["acknowledged"];

        out["violations"].push_back( brief );
    }

    return out;
}


/// The other net aItems would short to or cross, or nullopt.
std::optional<std::string> shortedNet( BOARD& aBoard, const std::vector<std::unique_ptr<BOARD_CONNECTED_ITEM>>& aItems )
{
    std::vector<BOARD_ITEM*> items( aItems.size() );
    std::vector<UNCHECKED>   unchecked;

    std::transform( aItems.begin(), aItems.end(), items.begin(), []( const auto& i ) { return i.get(); } );

    for( const DRC_HIT& hit : CheckItems( aBoard, items, unchecked ) )
    {
        if( hit.kind != wxS( "short" ) && hit.kind != wxS( "crossing" ) )
            continue;

        for( const KIID& id : hit.items )
        {
            auto* other = dynamic_cast<BOARD_CONNECTED_ITEM*>( aBoard.ResolveItem( id, true ) );

            if( other && other->GetNetCode() != aItems.front()->GetNetCode() )
                return other->GetNetname().ToStdString();
        }

        return std::string( "another net" );
    }

    return std::nullopt;
}


PAD& padByName( BOARD& aBoard, const std::string& aName )
{
    size_t     dot = aName.rfind( '.' );
    FOOTPRINT* fp = dot == std::string::npos ? nullptr
                                             : aBoard.FindFootprintByReference( wxString::FromUTF8( aName.substr( 0, dot ) ) );
    PAD*       pad = fp ? fp->FindPadByNumber( wxString::FromUTF8( aName.substr( dot + 1 ) ) ) : nullptr;

    if( !pad )
        throw TOOL_ERROR( "no pad " + aName );

    return *pad;
}


json trackJson( const PCB_TRACK& aTrack )
{
    json j = { { "id", aTrack.m_Uuid.AsStdString() },
               { "net", aTrack.GetNetname().ToStdString() },
               { "layer", aTrack.GetLayerName().ToStdString() } };

    if( aTrack.Type() == PCB_VIA_T )
    {
        const PCB_VIA& via = static_cast<const PCB_VIA&>( aTrack );

        j["type"] = "via";
        j["at"] = pointJson( via.GetPosition() );
        j["size_mm"] = mmOf( via.GetWidth( PADSTACK::ALL_LAYERS ) );
        j["drill_mm"] = mmOf( via.GetDrillValue() );
    }
    else
    {
        j["type"] = aTrack.Type() == PCB_ARC_T ? "arc" : "track";
        j["width_mm"] = mmOf( aTrack.GetWidth() );
        j["start"] = pointJson( aTrack.GetStart() );
        j["end"] = pointJson( aTrack.GetEnd() );
    }

    return j;
}


std::string padName( const PAD& aPad )
{
    return ( aPad.GetParentFootprint()->GetReference() + wxS( "." ) + aPad.GetNumber() ).ToStdString();
}


/// The net of the first track, arc or via a finding id names; nullptr when it names none.
const NETINFO_ITEM* netOfFinding( BOARD& aBoard, const std::string& aId )
{
    size_t from = aId.find( ':' );

    while( from != std::string::npos )
    {
        size_t      next = aId.find( ':', from + 1 );
        std::string id = aId.substr( from + 1, next == std::string::npos ? next : next - from - 1 );

        try
        {
            if( auto* item = dynamic_cast<PCB_TRACK*>( aBoard.ResolveItem( KIID( id ), true ) ) )
            {
                if( item->GetNet() && item->GetNetCode() > 0 )
                    return item->GetNet();
            }
        }
        catch( const std::exception& )
        {
        }

        from = next;
    }

    return nullptr;
}


const char* roleName( NET_ROLE aRole )
{
    switch( aRole )
    {
    case NET_ROLE::POWER: return "power";
    case NET_ROLE::GROUND: return "ground";
    case NET_ROLE::RF: return "rf";
    case NET_ROLE::USB: return "usb";
    case NET_ROLE::CLOCK: return "clock";
    case NET_ROLE::SDIO: return "sdio";
    case NET_ROLE::QSPI: return "qspi";
    case NET_ROLE::UART: return "uart";
    case NET_ROLE::ANALOG: return "analog";
    case NET_ROLE::PROTECTED_IO: return "protected_io";
    default: return "general";
    }
}


const NETINFO_ITEM& requireNet( BOARD& aBoard, const std::string& aName )
{
    NETINFO_ITEM* net = aBoard.FindNet( wxString::FromUTF8( aName ) );

    if( !net )
        throw TOOL_ERROR( "no net " + aName );

    return *net;
}


void add( TOOL_REGISTRY& aTools, const std::string& aName, const std::string& aDescription,
          const std::string& aSchema, bool aEdits, std::function<json( const json& )> aRun )
{
    PCBUDDY_TOOL tool;

    tool.name = aName;
    tool.description = aDescription;
    tool.inputSchema = json::parse( aSchema );
    tool.edits = aEdits;
    tool.domain = TOOL_DOMAIN::PCB;
    tool.run = [aName, aRun]( const json& aArgs )
    {
        try
        {
            return aRun( aArgs );
        }
        catch( const json::exception& e )
        {
            throw TOOL_ERROR( aName + ": bad arguments: " + e.what() );
        }
    };

    aTools.Register( std::move( tool ) );
}


const char* POINT_SCHEMA = R"({"type":"object","properties":{"x_mm":{"type":"number"},"y_mm":{"type":"number"}},"required":["x_mm","y_mm"]})";

const char* ACK_SCHEMA = R"({"type":"array","description":"Acknowledge this call's findings of a rule, with the reason.","items":{"type":"object","properties":{"rule":{"type":"string"},"reason":{"type":"string"}},"required":["rule","reason"]}})";


std::string trackSchema()
{
    return std::string( R"({"type":"object","properties":{
        "net":{"type":"string","description":"Net name, e.g. /MCU/SD_CS"},
        "layer":{"type":"string","description":"Copper layer name, default F.Cu"},
        "width_mm":{"type":"number","description":"Default: the net's width"},
        "points":{"type":"array","minItems":2,"items":)" ) + POINT_SCHEMA + R"(},
        "snap_45":{"type":"boolean","description":"Insert 45 degree joints, default true"},
        "arc_corners":{"type":"boolean","description":"Round the corners with tangent arcs"},
        "acknowledge":)" + ACK_SCHEMA + R"(},
        "required":["net","points"]})";
}


/// route_net for one net or one pad pair: every connection or nothing.
json routeNet( ROUTING_SESSION& aS, const json& a )
{
    BOARD& b = *aS.board;

    struct CONNECTION
    {
        BOARD_CONNECTED_ITEM* from;
        VECTOR2I              at;
        BOARD_CONNECTED_ITEM* to;
        VECTOR2I              toAt;
    };

    std::vector<CONNECTION> todo;
    std::optional<bool>     arcs;

    if( a.contains( "arc_corners" ) )
        arcs = a["arc_corners"].get<bool>();

    if( a.contains( "from" ) || a.contains( "to" ) )
    {
        PAD& from = padByName( b, a.at( "from" ).get<std::string>() );
        PAD& to = padByName( b, a.at( "to" ).get<std::string>() );

        if( from.GetNetCode() <= 0 || from.GetNetCode() != to.GetNetCode() )
            throw TOOL_ERROR( "route_net: from and to must be pads of the same net" );

        todo.push_back( { &from, from.GetPosition(), &to, to.GetPosition() } );
    }
    else
    {
        const NETINFO_ITEM& net = requireNet( b, a.at( "net" ).get<std::string>() );

        for( ZONE* zone : b.Zones() )
        {
            if( !zone->GetIsRuleArea() && !IsLocalPour( b, *zone ) && zone->GetNetCode() == net.GetNetCode() )
            {
                json args = a;
                args["only_plane_net"] = a["net"];
                return RouteBoard( aS, args );
            }
        }

        if( RN_NET* rn = b.GetConnectivity()->GetRatsnestForNet( net.GetNetCode() ) )
        {
            for( const CN_EDGE& e : rn->GetEdges() )
            {
                BOARD_CONNECTED_ITEM* one = e.GetSourceNode()->Parent();
                BOARD_CONNECTED_ITEM* two = e.GetTargetNode()->Parent();

                if( one && two )
                    todo.push_back( { one, e.GetSourcePos(), two, e.GetTargetPos() } );
            }
        }
    }

    auto name = []( BOARD_CONNECTED_ITEM* aItem )
    {
        return aItem->Type() == PCB_PAD_T ? padName( *static_cast<PAD*>( aItem ) ) : aItem->m_Uuid.AsStdString();
    };

    // Shortest first, as a layout engineer would; all or nothing: every connection is
    // found before any copper is staged
    auto length = []( const CONNECTION& c ) { return ( c.toAt - c.at ).EuclideanNorm(); };

    std::sort( todo.begin(), todo.end(),
               [&]( const CONNECTION& x, const CONNECTION& y ) { return length( x ) < length( y ); } );

    BUILT all;
    std::optional<NET_ROUTER> router;

    for( const CONNECTION& c : todo )
    {
        if( !router )
        {
            router.emplace( b, *c.from->GetNet(), arcs, std::set<KIID>(), a.value( "use_plane_layers", false ) );
            router->SetViaScale( float( a.value( "via_scale", 1.0 ) ) );
        }

        NET_ROUTE route = router->Route( *c.from, c.at, *c.to, c.toAt );

        if( !route.failure.empty() )
        {
            return json( { { "completed", false },
                           { "failed", name( c.from ) + " -> " + name( c.to ) },
                           { "reason", route.failure } } );
        }

        for( auto& item : route.built.items )
            all.items.push_back( std::move( item ) );
    }

    // Length matching: meanders on the new copper until the net reaches the target
    json tuned;

    if( a.contains( "target_length_mm" ) || a.contains( "match_to" ) )
    {
        auto netLength = [&]( int aNet )
        {
            double length = 0;

            for( PCB_TRACK* t : b.Tracks() )
            {
                if( t->GetNetCode() == aNet && t->Type() != PCB_VIA_T )
                    length += t->GetLength();
            }

            return length;
        };

        if( all.items.empty() )
            throw TOOL_ERROR( "route_net: length matching tunes the copper it routes, and this net has nothing left to route" );

        double target = a.contains( "match_to" )
                                ? netLength( requireNet( b, a["match_to"].get<std::string>() ).GetNetCode() )
                                : pcbIUScale.mmToIU( a["target_length_mm"].get<double>() );
        double tolerance = pcbIUScale.mmToIU( a.value( "tolerance_mm", 0.1 ) );
        double length = netLength( all.items.front()->GetNetCode() );

        for( const auto& item : all.items )
        {
            if( item->Type() != PCB_VIA_T )
                length += static_cast<PCB_TRACK*>( item.get() )->GetLength();
        }

        if( target - length > tolerance )
            length += AddMeanders( b, all, int( target - length ) );

        auto mm = []( double aIU ) { return std::round( pcbIUScale.IUTomm( aIU ) * 1000 ) / 1000; };

        tuned = { { "length_mm", mm( length ) }, { "target_mm", mm( target ) }, { "delta_mm", mm( length - target ) } };

        if( std::abs( target - length ) > tolerance )
        {
            json fail = { { "completed", false },
                          { "failed", "length" },
                          { "reason", length > target ? "the shortest path found is already longer than the target; "
                                                        "nothing was drawn"
                                                      : "no room for meanders to reach the target; nothing was drawn. "
                                                        "Free room beside the track or route it elsewhere" } };
            fail.update( tuned );
            return fail;
        }
    }

    json report = all.items.empty() ? json( { { "ids", json::array() } } ) : stageBuilt( aS, all, {} );
    report["completed"] = true;
    report["routed"] = todo.size();

    if( !tuned.is_null() )
        report.update( tuned );

    return report;
}

} // namespace


void RegisterRoutingTools( TOOL_REGISTRY& aTools, ROUTING_SESSION& aS )
{
    const std::string reportNote = " Returns ids, violations_count, the first 3 violations, rule_findings_count, "
                                   "connects and newly_connected; review_routing lists every finding.";
    const std::string fullNote = " Returns the report: ids, adjusted, violations (drawn anyway), rule_findings, "
                                 "unchecked, connects, newly_connected, length_mm.";

    add( aTools, "draw_track",
         "Draw a polyline track, for short manual fixes only: connect pads with route_net. A track that would "
         "short to or cross another net is refused; a clearance violation is drawn and reported, you decide "
         "whether to fix it." + reportNote,
         trackSchema(), true,
         [&aS]( const json& a )
         {
             BUILT built = BuildTrack( *aS.board, parseRequest( *aS.board, a ) );

             if( std::optional<std::string> other = shortedNet( *aS.board, built.items ) )
             {
                 throw TOOL_ERROR( "draw_track: that track would short to " + *other + "; nothing was drawn. "
                                   "Connect pads with route_net, which finds a clear path." );
             }

             return stageBuilt( aS, built, parseAcks( a ) );
         } );

    add( aTools, "route_net",
         "Autoroute: connect every unconnected pad of a net, of several nets, or one from -> to pad pair (REF.PIN). A grid "
         "search over the copper layers keeps every other net's clearance, the board edge and keepouts, adds "
         "vias to change layer and draws 45 degree tracks at the net's width; it never shorts. If a connection "
         "On an inner plane layer signals take no track and power nets none under a "
         "fast net (use_plane_layers lifts this). If a connection "
         "has no path, completed is false with the reason and nothing is drawn: move parts or clear room, "
         "then call again. A net with a copper zone is left to its pour: only plane vias and short stubs are "
         "added, returning completed, unreached and stitch_vias." + reportNote + " Plus completed and routed (connections made). With nets: completed "
         "and, per net, completed, routed or failed and reason, violations_count. With target_length_mm or match_to: "
         "length_mm, target_mm, delta_mm.",
         R"({"type":"object","properties":{"net":{"type":"string"},
            "nets":{"type":"array","items":{"type":"string"},"description":"Several nets, routed shortest first; instead of net"},
            "from":{"type":"string","description":"Start pad, e.g. U1.3; with to, instead of net"},
            "to":{"type":"string","description":"End pad of the same net"},
            "arc_corners":{"type":"boolean","description":"Round the corners with tangent arcs"},
            "via_scale":{"type":"number","description":"What a via costs against track, 1 by default; below 1 a short hop through another layer beats a detour"},
            "use_plane_layers":{"type":"boolean","description":"Lift the plane-layer limits; cuts the planes"},
            "target_length_mm":{"type":"number","description":"Add meanders until the net is this long"},
            "match_to":{"type":"string","description":"Add meanders until the net is as long as this net"},
            "tolerance_mm":{"type":"number","description":"For target_length_mm or match_to, default 0.1"}}})",
         true,
         [&aS]( const json& a )
         {
             if( !a.contains( "nets" ) )
                 return routeNet( aS, a );

             // Several nets: the shortest first, so local connections take the direct paths
             BOARD&                                  b = *aS.board;
             std::vector<std::pair<double, std::string>> order;

             for( const json& n : a["nets"] )
             {
                 const NETINFO_ITEM& net = requireNet( b, n.get<std::string>() );
                 double              length = 0;

                 if( RN_NET* rn = b.GetConnectivity()->GetRatsnestForNet( net.GetNetCode() ) )
                 {
                     for( const CN_EDGE& e : rn->GetEdges() )
                         length += ( e.GetTargetPos() - e.GetSourcePos() ).EuclideanNorm();
                 }

                 order.emplace_back( length, n.get<std::string>() );
             }

             std::sort( order.begin(), order.end() );

             json out = { { "completed", true }, { "nets", json::array() } };

             for( const auto& [length, name] : order )
             {
                 json one = a;
                 one.erase( "nets" );
                 one["net"] = name;

                 json r = routeNet( aS, one );
                 json brief = { { "net", name }, { "completed", r["completed"] } };

                 for( const char* key : { "failed", "reason", "routed", "violations_count" } )
                 {
                     if( r.contains( key ) )
                         brief[key] = r[key];
                 }

                 out["completed"] = out["completed"].get<bool>() && r["completed"].get<bool>();
                 out["nets"].push_back( brief );
             }

             return out;
         } );

    add( aTools, "route_board",
         "Autoroute the whole board in one undoable step. mode from_scratch takes up every unlocked track and "
         "via first, complete (default) routes what is unconnected, improve also reroutes existing copper. "
         "Unlocked copper of nets not in keep may be ripped up and rerouted. Differential pairs (P/N, +/-, "
         "DP/DM) are laid side by side first and then left alone, as are pairs already side by side; one that finds no "
         "such way is routed as two single nets and listed in pairs_apart. Inner plane layers stay whole under fast nets. Nets with a copper zone are left to the pour, never tracked "
         "(listed in plane_nets; fill zones after). A filled zone never blocks routing, so never delete a pour to "
         "route; to route before a pour exists, name its nets in plane_nets. Ground nets are always left to a pour: "
         "add_zone for the ones listed in pour_needed (route_ground=true tracks them instead). A big ground pad under "
         "a chip gets a grid of vias 1 mm apart, unless it has a hole or via in it already; when the datasheet asks for "
         "another pattern, change it afterwards. Power and short nets go first; congestion is negotiated, then nets "
         "are rerouted while that cuts unrouted connections, vias and length, for up to time_s (default 60). "
         "roads says where the buses go: the router keeps each named net on its road and only settles the details, "
         "so plan them before a from_scratch run (see the routing rule on roads). "
         "The best result is committed even when incomplete. Returns completion_pct, unrouted_count, unrouted "
         "(first 10, with reasons), vias, length_mm, time_s, pairs_apart, plane_nets.",
         R"({"type":"object","properties":{
            "mode":{"type":"string","enum":["from_scratch","complete","improve"]},
            "keep":{"type":"array","items":{"type":"string"},"description":"Nets whose copper is never ripped up"},
            "plane_nets":{"type":"array","items":{"type":"string"},"description":"Nets left to a pour you will add, routed with no tracks"},
            "route_ground":{"type":"boolean","description":"Track ground nets; only for a board that will have no ground pour"},
            "roads":{"type":"array","description":"One entry per bus: nets that run side by side, and the rough way they take",
              "items":{"type":"object","properties":{
                "nets":{"type":"array","items":{"type":"string"}},
                "path":{"type":"array","description":"Stretches of the way, each on one layer; a new stretch where the bus changes layer",
                  "items":{"type":"object","properties":{
                    "layer":{"type":"string"},
                    "points":{"type":"array","items":{"type":"array","items":{"type":"number"}},"description":"[x_mm, y_mm] of the middle of the bus, a few points are enough"}},
                    "required":["layer","points"]}}},
                "required":["nets","path"]}},
            "time_s":{"type":"number"},
            "arc_corners":{"type":"boolean"},
            "use_plane_layers":{"type":"boolean","description":"Lift the plane-layer limits; cuts the planes"}}})",
         true, [&aS]( const json& a ) { return RouteBoard( aS, a ); } );

    add( aTools, "place_via", "Place one via." + reportNote,
         R"({"type":"object","properties":{"net":{"type":"string"},"x_mm":{"type":"number"},"y_mm":{"type":"number"},
            "from_layer":{"type":"string"},"to_layer":{"type":"string"},"size_mm":{"type":"number"},
            "drill_mm":{"type":"number"},"acknowledge":)" + std::string( ACK_SCHEMA ) + R"(},
            "required":["net","x_mm","y_mm"]})",
         true,
         [&aS]( const json& a )
         {
             BOARD&       b = *aS.board;
             PCB_LAYER_ID from = a.contains( "from_layer" ) ? parseLayer( b, a["from_layer"] ) : F_Cu;
             PCB_LAYER_ID to = a.contains( "to_layer" ) ? parseLayer( b, a["to_layer"] ) : B_Cu;

             std::optional<double> size, drill;

             if( a.contains( "size_mm" ) )
                 size = a["size_mm"].get<double>();

             if( a.contains( "drill_mm" ) )
                 drill = a["drill_mm"].get<double>();

             BUILT built = BuildVia( b, wxString::FromUTF8( a.at( "net" ).get<std::string>() ),
                                     { iu( a.at( "x_mm" ).get<double>() ), iu( a.at( "y_mm" ).get<double>() ) }, from,
                                     to, size, drill );

             // A via on another net's copper is never wanted; refuse it instead of drawing the short
             std::vector<UNCHECKED> unchecked;

             for( const DRC_HIT& hit : CheckItems( b, { built.items.front().get() }, unchecked ) )
             {
                 if( hit.kind == wxS( "short" ) )
                     throw TOOL_ERROR( "place_via: that spot is on another net's copper; nothing was placed. "
                                       "Pick a point clear of other nets (get_copper_near)." );
             }

             return stageBuilt( aS, built, parseAcks( a ) );
         } );

    add( aTools, "edit_track",
         "Change one track or arc: width_mm, layer, or points (a straight segment's two ends)." + fullNote
                 + " Acknowledgements on the item are dropped.",
         R"({"type":"object","properties":{"id":{"type":"string"},"width_mm":{"type":"number"},"layer":{"type":"string"},
            "points":{"type":"array","minItems":2,"maxItems":2,"items":)" + std::string( POINT_SCHEMA )
                 + R"(},"acknowledge":)" + ACK_SCHEMA + R"(},"required":["id"]})",
         true,
         [&aS]( const json& a )
         {
             BOARD&      b = *aS.board;
             PCB_TRACK*  track = resolveTrack( b, a.at( "id" ).get<std::string>() );
             std::vector<VECTOR2I> points;

             if( !( a.contains( "width_mm" ) || a.contains( "layer" ) || a.contains( "points" ) ) )
                 throw TOOL_ERROR( "edit_track: give width_mm, layer or points" );

             PCB_LAYER_ID layer = track->GetLayer();

             if( a.contains( "layer" ) )
             {
                 layer = parseLayer( b, a["layer"] );

                 if( !IsCopperLayer( layer ) || !b.GetEnabledLayers().test( layer ) )
                     throw TOOL_ERROR( "edit_track: " + a["layer"].get<std::string>() + " is not an enabled copper layer" );
             }

             if( a.contains( "points" ) )
             {
                 if( track->Type() != PCB_TRACE_T )
                     throw TOOL_ERROR( "edit_track: points only apply to straight segments" );

                 for( const json& p : a["points"] )
                     points.push_back( parsePoint( p ) );

                 if( points.size() != 2 || points[0] == points[1] )
                     throw TOOL_ERROR( "edit_track: points must be two distinct points" );
             }

             int width = track->GetWidth();

             if( a.contains( "width_mm" ) )
             {
                 if( a["width_mm"].get<double>() <= 0 )
                     throw TOOL_ERROR( "edit_track: width_mm must be above zero" );

                 width = iu( a["width_mm"].get<double>() );
             }

             // Everything is checked before the first change, a throw leaves the board as it was
             std::vector<ACK_REQUEST> acks = parseAcks( a );

             RATSNEST_SNAPSHOT before = SnapshotRatsnest( b, { track->GetNetCode() } );

             if( aS.willModify )
                 aS.willModify( track );

             aS.commit().Modify( track );
             track->SetWidth( width );

             track->SetLayer( layer );

             if( !points.empty() )
             {
                 track->SetStart( points[0] );
                 track->SetEnd( points[1] );
             }

             aS.findings.ForgetItems( { track->m_Uuid } );
             return pushAndReport( aS, { track }, {}, acks, before );
         } );

    add( aTools, "delete_track", "Delete a track, arc or via by id.",
         R"({"type":"object","properties":{"id":{"type":"string"}},"required":["id"]})", true,
         [&aS]( const json& a )
         {
             std::string id = a.at( "id" ).get<std::string>();
             BOARD_ITEM* item = resolve( *aS.board, id );

             if( item->Type() != PCB_TRACE_T && item->Type() != PCB_ARC_T && item->Type() != PCB_VIA_T )
                 throw TOOL_ERROR( "item " + id + " is not a track, arc or via" );

             aS.findings.ForgetItems( { item->m_Uuid } );
             aS.commit().Remove( item );
             aS.push();
             return json( { { "deleted", id } } );
         } );

    add( aTools, "split_track",
         "Split a straight track at the nearest point of it to `at`. The first part keeps the id; the second gets a "
         "new one." + fullNote,
         R"({"type":"object","properties":{"id":{"type":"string"},"at":)" + std::string( POINT_SCHEMA )
                 + R"(,"acknowledge":)" + ACK_SCHEMA + R"(},"required":["id","at"]})",
         true,
         [&aS]( const json& a )
         {
             BOARD&      b = *aS.board;
             std::string id = a.at( "id" ).get<std::string>();
             PCB_TRACK*  track = resolveTrack( b, id );

             if( track->Type() != PCB_TRACE_T )
                 throw TOOL_ERROR( "split_track: " + id + " is an arc; only straight segments split" );

             VECTOR2I at = SEG( track->GetStart(), track->GetEnd() ).NearestPoint( parsePoint( a.at( "at" ) ) );

             if( at == track->GetStart() || at == track->GetEnd() )
                 throw TOOL_ERROR( "split_track: the split point must be inside the segment" );

             std::vector<ACK_REQUEST> acks = parseAcks( a );

             RATSNEST_SNAPSHOT before = SnapshotRatsnest( b, { track->GetNetCode() } );

             if( aS.willModify )
                 aS.willModify( track );

             aS.commit().Modify( track );

             PCB_TRACK* second = static_cast<PCB_TRACK*>( track->Clone() );
             second->ResetUuid();
             second->SetStart( at );
             track->SetEnd( at );
             aS.commit().Add( second );

             aS.findings.ForgetItems( { track->m_Uuid } );
             return pushAndReport( aS, { track, second }, {}, acks, before );
         } );

    add( aTools, "acknowledge",
         "Acknowledge open findings on existing items (ids from review_routing) with a reason. The "
         "acknowledgement is dropped if any item it names is edited.",
         R"({"type":"object","properties":{"findings":{"type":"array","items":{"type":"object","properties":
            {"id":{"type":"string"},"reason":{"type":"string"}},"required":["id","reason"]}}},"required":["findings"]})",
         true,
         [&aS]( const json& a )
         {
             std::map<int, EVALUATION> byNet; // nets reviewed so far
             struct PENDING { std::string id; wxString reason; std::vector<KIID> items; };
             std::vector<PENDING> pending;

             for( const json& f : a.at( "findings" ) )
             {
                 std::string         id = f.at( "id" ).get<std::string>();
                 const NETINFO_ITEM* net = netOfFinding( *aS.board, id );

                 // A finding that names a track or via is found by reviewing its net. One that names
                 // only footprints, zones or edges needs the whole board (key 0, no net has that code)
                 int code = net ? net->GetNetCode() : 0;

                 if( !byNet.count( code ) )
                     byNet[code] = aS.engine.ReviewAll( *aS.board, net );

                 const EVALUATION&   eval = byNet[code];
                 const FINDING*      found = nullptr;

                 for( const VIOLATION& v : eval.violations )
                     found = v.finding.id == id ? &v.finding : found;

                 for( const FINDING& r : eval.ruleFindings )
                     found = r.id == id ? &r : found;

                 // A finding between two nets only shows when both are reviewed: fall back to the board
                 if( !found && code != 0 )
                 {
                     if( !byNet.count( 0 ) )
                         byNet[0] = aS.engine.ReviewAll( *aS.board, nullptr );

                     for( const VIOLATION& v : byNet[0].violations )
                         found = v.finding.id == id ? &v.finding : found;

                     for( const FINDING& r : byNet[0].ruleFindings )
                         found = r.id == id ? &r : found;
                 }

                 if( !found )
                     throw TOOL_ERROR( "no open finding with id " + id );

                 pending.push_back( { id, wxString::FromUTF8( f.at( "reason" ).get<std::string>() ), found->items } );
             }

             for( const PENDING& p : pending )
                 aS.findings.Acknowledge( p.id, p.reason, p.items );

             return json( { { "acknowledged", pending.size() } } );
         } );

    add( aTools, "get_copper_near",
         "Tracks, arcs, vias, pads and zones within radius_mm of a point, nearest first, with ids (pads: ref_pin), "
         "nets, distance and the clearance the net requires. Use it to plan a route.",
         R"({"type":"object","properties":{"x_mm":{"type":"number"},"y_mm":{"type":"number"},"radius_mm":{"type":"number"},
            "layer":{"type":"string","description":"Only copper on this layer"}},"required":["x_mm","y_mm","radius_mm"]})",
         false,
         [&aS]( const json& a )
         {
             BOARD&   b = *aS.board;
             VECTOR2I c( iu( a.at( "x_mm" ).get<double>() ), iu( a.at( "y_mm" ).get<double>() ) );
             int      radius = iu( a.at( "radius_mm" ).get<double>() );

             std::optional<PCB_LAYER_ID> layer;

             if( a.contains( "layer" ) )
                 layer = parseLayer( b, a["layer"] );

             std::vector<std::pair<int, json>> found;

             auto consider = [&]( BOARD_CONNECTED_ITEM* aItem, json aEntry, PCB_LAYER_ID aShapeLayer )
             {
                 if( layer && !aItem->IsOnLayer( *layer ) )
                     return;

                 int actual = 0;

                 if( !BOX2I( aItem->GetBoundingBox() ).Inflate( radius ).Contains( c ) )
                     return;

                 if( !aItem->GetEffectiveShape( layer ? *layer : aShapeLayer )->Collide( c, radius, &actual ) )
                     return;

                 aEntry["net"] = aItem->GetNetname().ToStdString();

                 // No tool takes a pad by id: pads go by ref_pin
                 if( aItem->Type() != PCB_PAD_T )
                     aEntry["id"] = aItem->m_Uuid.AsStdString();

                 aEntry["distance_mm"] = mmOf( actual );
                 aEntry["clearance_mm"] = mmOf( aItem->GetOwnClearance( layer ? *layer : aShapeLayer ) );
                 found.push_back( { actual, aEntry } );
             };

             for( PCB_TRACK* t : b.Tracks() )
                 consider( t, trackJson( *t ), t->GetLayer() );

             for( FOOTPRINT* fp : b.Footprints() )
             {
                 for( PAD* pad : fp->Pads() )
                 {
                     json e = { { "type", "pad" }, { "ref_pin", padName( *pad ) }, { "at", pointJson( pad->GetPosition() ) } };
                     consider( pad, e, pad->GetPrincipalLayer() );
                 }
             }

             auto zones = [&]( const ZONES& aZones )
             {
                 for( ZONE* z : aZones )
                 {
                     int actual = 0;

                     if( ( layer && !z->IsOnLayer( *layer ) ) || !z->GetBoardOutline().Collide( c, radius, &actual ) )
                         continue;

                     found.push_back( { actual,
                                        { { "type", z->GetIsRuleArea() ? "rule_area" : "zone" },
                                          { "id", z->m_Uuid.AsStdString() },
                                          { "net", z->GetNetname().ToStdString() },
                                          { "name", z->GetZoneName().ToStdString() },
                                          { "distance_mm", mmOf( actual ) },
                                          { "clearance_mm", mmOf( z->GetOwnClearance( z->GetFirstLayer() ) ) } } } );
                 }
             };

             zones( b.Zones() );

             for( FOOTPRINT* fp : b.Footprints() )
                 zones( fp->Zones() );

             std::sort( found.begin(), found.end(), []( const auto& l, const auto& r ) { return l.first < r.first; } );

             const size_t cap = 200;
             json         out = { { "items", json::array() }, { "truncated", found.size() > cap } };

             for( size_t i = 0; i < found.size() && i < cap; i++ )
                 out["items"].push_back( found[i].second );

             return out;
         } );

    add( aTools, "get_ratsnest",
         "Unrouted connections as pairs of pads (REF.PIN), for one net or every net that has any.",
         R"({"type":"object","properties":{"net":{"type":"string"}}})", false,
         [&aS]( const json& a )
         {
             BOARD& b = *aS.board;
             json   nets = json::array();

             for( NETINFO_ITEM* net : b.GetNetInfo() )
             {
                 if( net->GetNetCode() <= 0 )
                     continue;

                 if( a.contains( "net" ) && net->GetNetname() != wxString::FromUTF8( a["net"].get<std::string>() ) )
                     continue;

                 json pairs = json::array();

                 for( const auto& [one, two] : SnapshotRatsnest( b, { net->GetNetCode() } ).edges )
                     pairs.push_back( { one.ToStdString(), two.ToStdString() } );

                 if( !pairs.empty() )
                     nets.push_back( { { "net", net->GetNetname().ToStdString() }, { "pairs", pairs } } );
             }

             if( a.contains( "net" ) )
                 requireNet( b, a["net"].get<std::string>() );

             return json( { { "nets", nets } } );
         } );

    add( aTools, "get_net_tracks", "Every track, arc and via of a net, with ids.",
         R"({"type":"object","properties":{"net":{"type":"string"}},"required":["net"]})", false,
         [&aS]( const json& a )
         {
             const NETINFO_ITEM& net = requireNet( *aS.board, a.at( "net" ).get<std::string>() );
             json                items = json::array();

             for( PCB_TRACK* t : aS.board->Tracks() )
             {
                 if( t->GetNetCode() == net.GetNetCode() )
                     items.push_back( trackJson( *t ) );
             }

             return json( { { "items", items } } );
         } );

    add( aTools, "routing_report",
         "Per routed net: track length on each layer, thinnest width and via count, longest first. Use it after "
         "routing to find signals on plane layers, power or gate tracks that got thin, and nets with one via.",
         R"({"type":"object","properties":{"filter":{"type":"string","description":"substring of the net name"}}})",
         false,
         [&aS]( const json& a )
         {
             struct NET_STATS
             {
                 std::map<std::string, double> mm;
                 double                        total = 0;
                 int                           thinnest = 0;
                 int                           vias = 0;
             };

             wxString                      filter = wxString::FromUTF8( a.value( "filter", "" ) ).Lower();
             std::map<wxString, NET_STATS> stats;

             for( PCB_TRACK* t : aS.board->Tracks() )
             {
                 if( !t->GetNetname().Lower().Contains( filter ) )
                     continue;

                 NET_STATS& s = stats[t->GetNetname()];

                 if( t->Type() == PCB_VIA_T )
                 {
                     s.vias++;
                     continue;
                 }

                 double mm = pcbIUScale.IUTomm( t->GetLength() );
                 s.mm[std::string( aS.board->GetLayerName( t->GetLayer() ).ToUTF8() )] += mm;
                 s.total += mm;
                 s.thinnest = s.thinnest ? std::min( s.thinnest, t->GetWidth() ) : t->GetWidth();
             }

             std::vector<std::pair<wxString, NET_STATS>> sorted( stats.begin(), stats.end() );
             std::stable_sort( sorted.begin(), sorted.end(),
                               []( const auto& l, const auto& r ) { return l.second.total > r.second.total; } );

             auto round = []( double v ) { return std::round( v * 1000 ) / 1000; };
             json nets = json::array();

             for( const auto& [name, s] : sorted )
             {
                 if( nets.size() == 100 )
                     break;

                 json layers = json::object();

                 for( const auto& [layer, mm] : s.mm )
                     layers[layer] = round( mm );

                 nets.push_back( { { "net", std::string( name.ToUTF8() ) }, { "mm_by_layer", layers },
                                   { "min_width_mm", round( pcbIUScale.IUTomm( s.thinnest ) ) },
                                   { "vias", s.vias } } );
             }

             return json{ { "nets", nets }, { "truncated", sorted.size() > nets.size() } };
         } );

    add( aTools, "get_pad", "One pad by REF.PIN: id, net, position, size, layers and the copper touching it.",
         R"({"type":"object","properties":{"pad":{"type":"string","description":"e.g. U1.3"}},"required":["pad"]})", false,
         [&aS]( const json& a )
         {
             BOARD&      b = *aS.board;
             std::string name = a.at( "pad" ).get<std::string>();
             size_t      dot = name.rfind( '.' );
             FOOTPRINT*  fp = dot == std::string::npos
                                      ? nullptr
                                      : b.FindFootprintByReference( wxString::FromUTF8( name.substr( 0, dot ) ) );
             PAD* pad = fp ? fp->FindPadByNumber( wxString::FromUTF8( name.substr( dot + 1 ) ) ) : nullptr;

             if( !pad )
                 throw TOOL_ERROR( "no pad " + name );

             json layers = json::array();

             for( PCB_LAYER_ID l : pad->GetLayerSet().Seq() )
                 layers.push_back( b.GetLayerName( l ).ToStdString() );

             json touching = json::array();

             for( BOARD_CONNECTED_ITEM* item : b.GetConnectivity()->GetConnectedItems( pad, EXCLUDE_ZONES ) )
             {
                 if( item->Type() != PCB_PAD_T )
                     touching.push_back( item->m_Uuid.AsStdString() );
             }

             VECTOR2I size = pad->GetSize( PADSTACK::ALL_LAYERS );

             return json( { { "pad", name },
                            { "id", pad->m_Uuid.AsStdString() },
                            { "net", pad->GetNetname().ToStdString() },
                            { "at", pointJson( pad->GetPosition() ) },
                            { "size_mm", { { "w", mmOf( size.x ) }, { "h", mmOf( size.y ) } } },
                            { "drill_mm", mmOf( pad->GetDrillSize().x ) },
                            { "layers", layers },
                            { "touching", touching },
                            { "clearance_mm", mmOf( pad->GetOwnClearance( pad->GetPrincipalLayer() ) ) } } );
         } );

    add( aTools, "check_track", "Dry run of draw_track: the same report, nothing is drawn or changed.", trackSchema(),
         false,
         [&aS]( const json& a )
         {
             BUILT built = BuildTrack( *aS.board, parseRequest( *aS.board, a ) );

             return BuildReport( *aS.board, asConnected( built.items ), built.adjusted, aS.engine, aS.findings, {},
                                 std::nullopt );
         } );

    add( aTools, "review_routing",
         "Open findings with suggested fixes. For one net: every finding. For the whole board: the first 5 of "
         "each rule, `more` counting the rest per rule (review a net to see them), and `unchecked` as counts "
         "per rule and reason. Acknowledged findings are "
         "listed apart with their reasons; `unchecked` is what the engine could not measure; `dangling` "
         "is tracks and vias with a free end (dead copper unless still being routed).",
         R"({"type":"object","properties":{"net":{"type":"string"}}})", false,
         [&aS]( const json& a )
         {
             const NETINFO_ITEM* net = a.contains( "net" ) ? &requireNet( *aS.board, a["net"].get<std::string>() ) : nullptr;
             EVALUATION          eval = aS.engine.ReviewAll( *aS.board, net );
             json                out = { { "open", json::array() }, { "acknowledged", json::array() },
                                         { "unchecked", json::array() } };

             auto place = [&]( json aEntry )
             {
                 out[aEntry.contains( "acknowledged" ) ? "acknowledged" : "open"].push_back( aEntry );
             };

             for( const VIOLATION& v : eval.violations )
                 place( ViolationToJson( v, aS.findings ) );

             for( const FINDING& f : eval.ruleFindings )
                 place( FindingToJson( f, aS.findings ) );

             // The whole board can hold hundreds of findings, one per segment, and as many unchecked
             // items for the same reason: show a few of each rule and count the rest
             if( !net )
             {
                 std::map<std::string, int> shown;
                 json                       open = json::array();
                 json                       more = json::object();

                 for( json& f : out["open"] )
                 {
                     std::string rule = f.value( "rule", "" );

                     if( ++shown[rule] <= REVIEW_PER_RULE )
                         open.push_back( std::move( f ) );
                     else
                         more[rule] = shown[rule] - REVIEW_PER_RULE;
                 }

                 out["open"] = std::move( open );

                 if( !more.empty() )
                     out["more"] = std::move( more );

                 std::map<std::pair<std::string, std::string>, int> reasons;

                 for( const UNCHECKED& u : eval.unchecked )
                 {
                     json j = UncheckedToJson( u );
                     reasons[{ j.value( "rule", "" ), j.value( "reason", "" ) }]++;
                 }

                 for( const auto& [key, count] : reasons )
                     out["unchecked"].push_back( { { "rule", key.first }, { "reason", key.second }, { "count", count } } );
             }
             else
             {
                 for( const UNCHECKED& u : eval.unchecked )
                     out["unchecked"].push_back( UncheckedToJson( u ) );
             }

             // Free ends: stubs and vias that lead nowhere, e.g. left behind by a move or a reroute
             out["dangling"] = json::array();
             std::shared_ptr<CONNECTIVITY_DATA> conn = aS.board->GetConnectivity();

             for( PCB_TRACK* t : aS.board->Tracks() )
             {
                 VECTOR2I at;

                 if( ( net && t->GetNetCode() != net->GetNetCode() ) || !conn->TestTrackEndpointDangling( t, true, &at ) )
                     continue;

                 out["dangling"].push_back( { { "id", t->m_Uuid.AsStdString() },
                                              { "kind", t->Type() == PCB_VIA_T ? "via" : "track" },
                                              { "net", t->GetNetname().ToStdString() },
                                              { "x_mm", pcbIUScale.IUTomm( at.x ) },
                                              { "y_mm", pcbIUScale.IUTomm( at.y ) } } );
             }

             return out;
         } );

    add( aTools, "get_routing_rules", "The rules the engine enforces, with severity and thresholds (mm, deg or factor).",
         R"({"type":"object","properties":{}})", false,
         []( const json& )
         {
             json rules = json::array();

             for( const RULE_ENTRY& r : FirstEngineSet() )
             {
                 json byRole = json::object();
                 json thresholds = json::object();

                 for( const auto& [role, severity] : r.severityByRole )
                     byRole[roleName( role )] = SeverityName( severity );

                 for( const auto& [key, t] : r.thresholds )
                     thresholds[key] = { { "value", t.value }, { "unverified", t.unverified } };

                 rules.push_back( { { "id", r.id },
                                    { "title", r.title },
                                    { "severity", SeverityName( r.severity ) },
                                    { "severity_by_role", byRole },
                                    { "thresholds", thresholds } } );
             }

             return json( { { "rules", rules } } );
         } );
}
