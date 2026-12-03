/*
 * This program source code file is part of Trace, a fork of KiCad.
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

#include <trace/pcb/board_router.h>

#include <board.h>
#include <board_commit.h>
#include <connectivity/connectivity_data.h>
#include <footprint.h>
#include <math/util.h>
#include <pad.h>
#include <pcb_track.h>
#include <zone.h>
#include <ratsnest/ratsnest_data.h>

#include <trace/agent/tool_registry.h>
#include <trace/pcb/clearance_check.h>
#include <trace/pcb/net_roles.h>
#include <trace/pcb/net_router.h>
#include <trace/pcb/routing_tools.h>

#include <algorithm>
#include <chrono>
#include <functional>
#include <map>
#include <set>
#include <tuple>


using json = nlohmann::json;


namespace
{

constexpr int    MAX_ROUNDS = 30;     ///< negotiated congestion rounds
constexpr size_t MAX_LISTED = 10;     ///< unrouted connections named in the report
constexpr size_t MAX_VICTIMS = 3;     ///< nets one rip-up path may displace


/// Temporary edits to the board while it is routed; Stage() undoes them and stages their net
/// effect in a commit instead, so one undo restores the board.
class SCRATCH
{
public:
    explicit SCRATCH( BOARD& aBoard ) : m_board( aBoard ) {}

    ~SCRATCH()
    {
        restore();

        for( BOARD_ITEM* item : m_created )
            delete item;
    }

    void Add( std::unique_ptr<BOARD_CONNECTED_ITEM> aItem )
    {
        BOARD_ITEM* item = aItem.release();
        m_created.insert( item );
        Put( item );
    }

    /// Put back an item taken off earlier.
    void Put( BOARD_ITEM* aItem )
    {
        m_board.Add( aItem, ADD_MODE::BULK_APPEND );

        if( m_created.count( aItem ) )
            m_live.insert( aItem );
        else
            m_taken.erase( aItem );
    }

    void Take( BOARD_ITEM* aItem )
    {
        m_board.Remove( aItem, REMOVE_MODE::BULK );

        if( m_created.count( aItem ) )
            m_live.erase( aItem );
        else
            m_taken.insert( aItem );
    }

    bool Created( BOARD_ITEM* aItem ) const { return m_created.count( aItem ) > 0; }

    void Stage( BOARD_COMMIT& aCommit )
    {
        std::set<BOARD_ITEM*> live = m_live;
        std::set<BOARD_ITEM*> taken = m_taken;

        restore();

        for( BOARD_ITEM* item : taken )
            aCommit.Remove( item );

        for( BOARD_ITEM* item : m_created )
        {
            if( live.count( item ) )
                aCommit.Add( item );
            else
                delete item;
        }

        m_created.clear();
    }

private:
    void restore()
    {
        for( BOARD_ITEM* item : m_live )
            m_board.Remove( item, REMOVE_MODE::BULK );

        for( BOARD_ITEM* item : m_taken )
            m_board.Add( item, ADD_MODE::BULK_APPEND );

        m_live.clear();
        m_taken.clear();
        m_board.GetConnectivity()->RecalculateRatsnest();
    }

    BOARD&                m_board;
    std::set<BOARD_ITEM*> m_created; ///< made by this call, owned until staged
    std::set<BOARD_ITEM*> m_live;    ///< made by this call and on the board now
    std::set<BOARD_ITEM*> m_taken;   ///< the board's own items taken off it
};


/// The other net of a differential pair (names ending in P/N or +/-), or nullptr.
NETINFO_ITEM* partnerOf( BOARD& aBoard, const NETINFO_ITEM& aNet )
{
    wxString name = aNet.GetNetname();

    if( name.IsEmpty() )
        return nullptr;

    static const std::map<wxChar, wxChar> SWAP = { { 'P', 'N' }, { 'N', 'P' }, { '+', '-' }, { '-', '+' } };
    auto it = SWAP.find( name.Last() );

    return it == SWAP.end() ? nullptr : aBoard.FindNet( name.Left( name.length() - 1 ) + it->second );
}


std::string itemName( BOARD_CONNECTED_ITEM* aItem )
{
    if( aItem->Type() == PCB_PAD_T )
    {
        PAD* pad = static_cast<PAD*>( aItem );
        return ( pad->GetParentFootprint()->GetReference() + wxS( "." ) + pad->GetNumber() ).ToStdString();
    }

    return aItem->GetTypeDesc().ToStdString();
}


/// What a net's copper costs: unrouted connections first, then vias, length and segments.
using COST = std::tuple<int, int, double, int>;


/// True when none of aItems breaks a clearance (margins aside).
bool clear( BOARD& aBoard, const std::vector<BOARD_ITEM*>& aItems )
{
    std::vector<UNCHECKED> unchecked;

    for( const DRC_HIT& hit : CheckItems( aBoard, aItems, unchecked ) )
    {
        if( !hit.kind.EndsWith( wxS( "_margin" ) ) )
            return false;
    }

    return true;
}

} // namespace


bool ShoveAside( BOARD& aBoard, const std::vector<BOARD_ITEM*>& aPath, const std::vector<PCB_TRACK*>& aVictims,
                 const std::function<bool( BOARD_ITEM* )>& aMovable )
{
    constexpr int STEP = 50000;
    constexpr int REACH = 1000000;

    std::vector<std::pair<PCB_TRACK*, std::pair<VECTOR2I, VECTOR2I>>> undo;

    auto save = [&]( PCB_TRACK* aTrack ) { undo.push_back( { aTrack, { aTrack->GetStart(), aTrack->GetEnd() } } ); };

    auto restore = [&]( size_t aMark )
    {
        while( undo.size() > aMark )
        {
            undo.back().first->SetStart( undo.back().second.first );
            undo.back().first->SetEnd( undo.back().second.second );
            aBoard.GetConnectivity()->Update( undo.back().first );
            undo.pop_back();
        }
    };

    // Tracks of aNet other than aSelf with an end at aAt (on aLayer, or any layer for a via)
    auto attached = [&]( PCB_TRACK* aSelf, const VECTOR2I& aAt, std::optional<PCB_LAYER_ID> aLayer )
    {
        std::vector<PCB_TRACK*> out;

        for( PCB_TRACK* t : aBoard.Tracks() )
        {
            if( t != aSelf && t->GetNetCode() == aSelf->GetNetCode() && ( !aLayer || t->IsOnLayer( *aLayer ) )
                && ( t->GetStart() == aAt || t->GetEnd() == aAt ) )
            {
                out.push_back( t );
            }
        }

        return out;
    };

    auto onPad = [&]( PCB_TRACK* aSelf, const VECTOR2I& aAt )
    {
        for( PAD* pad : aBoard.GetPads() )
        {
            if( pad->GetNetCode() == aSelf->GetNetCode() && pad->HitTest( aAt ) )
                return true;
        }

        return false;
    };

    auto fail = [&]()
    {
        restore( 0 );
        return false;
    };

    auto moveEnd = [&]( PCB_TRACK* aTrack, const VECTOR2I& aFrom, const VECTOR2I& aTo )
    {
        if( aTrack->GetStart() == aFrom )
            aTrack->SetStart( aTo );

        if( aTrack->GetEnd() == aFrom )
            aTrack->SetEnd( aTo );
    };

    for( PCB_TRACK* victim : aVictims )
    {
        // The offset direction, the items that move with it and how
        VECTOR2D                dir;
        std::vector<PCB_TRACK*> moved{ victim };
        std::function<bool( double )> apply;

        if( victim->Type() == PCB_VIA_T )
        {
            VECTOR2I                at = victim->GetPosition();
            std::vector<PCB_TRACK*> legs = attached( victim, at, std::nullopt );

            if( legs.empty() || onPad( victim, at ) )
                return fail();

            auto farEnd = [&]( PCB_TRACK* aLeg ) { return aLeg->GetStart() == at ? aLeg->GetEnd() : aLeg->GetStart(); };

            dir = VECTOR2D( farEnd( legs[0] ) - at ).Resize( 1.0 );

            for( PCB_TRACK* leg : legs )
            {
                if( leg->Type() != PCB_TRACE_T || !aMovable( leg )
                    || std::abs( VECTOR2D( farEnd( leg ) - at ).Resize( 1.0 ).Cross( dir ) ) > 1e-6 )
                {
                    return fail();
                }
            }

            moved.insert( moved.end(), legs.begin(), legs.end() );

            apply = [=, &moveEnd]( double aOffset )
            {
                VECTOR2I to = at + VECTOR2I( KiROUND( dir.x * aOffset ), KiROUND( dir.y * aOffset ) );

                // Every leg keeps its direction and some length
                for( PCB_TRACK* leg : legs )
                {
                    VECTOR2I far = farEnd( leg );

                    if( ( far - to ).Dot( far - at ) <= 0 || ( far - to ).EuclideanNorm() < STEP )
                        return false;
                }

                for( PCB_TRACK* leg : legs )
                    moveEnd( leg, at, to );

                victim->SetPosition( to );
                return true;
            };
        }
        else
        {
            VECTOR2I a = victim->GetStart();
            VECTOR2I b = victim->GetEnd();
            VECTOR2D u = VECTOR2D( b - a ).Resize( 1.0 );

            dir = VECTOR2D( -u.y, u.x );

            // Each end slides along its one neighbour track, or moves freely when it has none
            std::vector<std::pair<VECTOR2I, PCB_TRACK*>> ends;

            for( const VECTOR2I& end : { a, b } )
            {
                std::vector<PCB_TRACK*> next = attached( victim, end, victim->GetLayer() );

                if( onPad( victim, end ) || next.size() > 1
                    || ( next.size() == 1 && ( next[0]->Type() != PCB_TRACE_T || !aMovable( next[0] ) ) ) )
                {
                    return fail();
                }

                ends.push_back( { end, next.empty() ? nullptr : next[0] } );

                if( !next.empty() )
                    moved.push_back( next[0] );
            }

            apply = [=, &moveEnd]( double aOffset )
            {
                for( const auto& [end, next] : ends )
                {
                    VECTOR2D target = VECTOR2D( end ) + dir * aOffset;
                    VECTOR2I to( KiROUND( target.x ), KiROUND( target.y ) );

                    if( next )
                    {
                        // Where the neighbour's line meets the shifted track
                        VECTOR2I far = next->GetStart() == end ? next->GetEnd() : next->GetStart();
                        VECTOR2D w = VECTOR2D( end - far );
                        double   det = w.x * -u.y - w.y * -u.x;

                        if( std::abs( det ) < 1e-9 )
                            return false;

                        VECTOR2D rhs = target - VECTOR2D( far );
                        double   t = ( rhs.x * -u.y - rhs.y * -u.x ) / det;

                        if( t <= 0.05 )
                            return false;

                        VECTOR2D hit = VECTOR2D( far ) + w * t;
                        to = VECTOR2I( KiROUND( hit.x ), KiROUND( hit.y ) );
                        moveEnd( next, end, to );
                    }

                    moveEnd( victim, end, to );
                }

                return true;
            };
        }

        if( !aMovable( victim ) )
            return fail();

        size_t mark = undo.size();
        bool   done = false;

        for( int offset = STEP; offset <= REACH && !done; offset += STEP )
        {
            for( int side : { 1, -1 } )
            {
                for( PCB_TRACK* t : moved )
                    save( t );

                bool ok = apply( double( offset * side ) );

                for( PCB_TRACK* t : moved )
                    aBoard.GetConnectivity()->Update( t );

                if( ok && clear( aBoard, std::vector<BOARD_ITEM*>( moved.begin(), moved.end() ) )
                    && clear( aBoard, aPath ) )
                {
                    done = true;
                    break;
                }

                restore( mark );
            }
        }

        if( !done )
            return fail();
    }

    return true;
}


json RouteBoard( ROUTING_SESSION& aS, const json& aArgs )
{
    using CLOCK = std::chrono::steady_clock;

    BOARD&                    b = *aS.board;
    CLOCK::time_point         start = CLOCK::now();
    std::string               mode = aArgs.value( "mode", "complete" );
    double                    timeCap = aArgs.value( "time_s", 60.0 );
    std::optional<bool>       arcs;
    std::set<wxString>        keep;
    std::vector<PCB_LAYER_ID> layers = b.GetEnabledLayers().CuStack();

    if( mode != "from_scratch" && mode != "complete" && mode != "improve" )
        throw TOOL_ERROR( "route_board: mode is from_scratch, complete or improve" );

    if( aArgs.contains( "arc_corners" ) )
        arcs = aArgs["arc_corners"].get<bool>();

    for( const json& n : aArgs.value( "keep", json::array() ) )
        keep.insert( wxString::FromUTF8( n.get<std::string>() ) );

    auto elapsed = [&]() { return std::chrono::duration<double>( CLOCK::now() - start ).count(); };
    auto paired = [&]( NETINFO_ITEM* aNet ) { return partnerOf( b, *aNet ) != nullptr; };
    auto kept = [&]( NETINFO_ITEM* aNet ) { return keep.count( aNet->GetNetname() ) || paired( aNet ); };

    // Copper this call may take up: unlocked tracks and vias of nets not kept
    auto rippable = [&]( PCB_TRACK* aTrack )
    {
        return !aTrack->IsLocked() && aTrack->GetNetCode() > 0 && !kept( aTrack->GetNet() );
    };

    auto tracksOf = [&]( int aNet, bool aRippableOnly )
    {
        std::vector<PCB_TRACK*> out;

        for( PCB_TRACK* t : b.Tracks() )
        {
            if( ( aNet < 0 || t->GetNetCode() == aNet ) && ( !aRippableOnly || rippable( t ) ) )
                out.push_back( t );
        }

        return out;
    };

    auto edgesOf = [&]( int aNet ) -> std::vector<CN_EDGE>
    {
        RN_NET* rn = b.GetConnectivity()->GetRatsnestForNet( aNet );
        return rn ? rn->GetEdges() : std::vector<CN_EDGE>();
    };

    SCRATCH scratch( b );

    if( mode == "from_scratch" )
    {
        for( PCB_TRACK* t : tracksOf( -1, true ) )
            scratch.Take( t );
    }

    b.GetConnectivity()->RecalculateRatsnest();

    // The nets to route: power and ground first, then the shortest; pairs are left to route_diff_pair
    std::vector<NETINFO_ITEM*> nets;
    std::map<int, double>      length;
    std::map<int, int>         wanted; ///< connections of each net if nothing were routed
    json                       skipped = json::array();
    json                       planeNets = json::array();

    // A net with a copper zone is joined by its pour, filled or not; tracks would only waste copper
    std::set<int> poured;

    for( ZONE* zone : b.Zones() )
    {
        if( !zone->GetIsRuleArea() && zone->GetNetCode() > 0 )
            poured.insert( zone->GetNetCode() );
    }

    for( NETINFO_ITEM* net : b.GetNetInfo() )
    {
        int code = net->GetNetCode();

        if( code <= 0 )
            continue;

        if( poured.count( code ) )
        {
            planeNets.push_back( net->GetNetname().ToStdString() );
            continue;
        }

        for( const CN_EDGE& e : edgesOf( code ) )
            length[code] += ( e.GetTargetPos() - e.GetSourcePos() ).EuclideanNorm();

        bool hasCopper = !tracksOf( code, true ).empty();

        if( !length.count( code ) && !( mode == "improve" && hasCopper ) )
            continue;

        if( paired( net ) )
        {
            if( !edgesOf( code ).empty() )
                skipped.push_back( net->GetNetname().ToStdString() );

            continue;
        }

        nets.push_back( net );
    }

    auto want = [&]( NETINFO_ITEM* aNet )
    {
        int pads = 0;

        for( PAD* pad : b.GetPads() )
            pads += pad->GetNetCode() == aNet->GetNetCode();

        wanted[aNet->GetNetCode()] = std::max( 1, pads - 1 );
    };

    for( NETINFO_ITEM* net : nets )
        want( net );

    auto power = [&]( NETINFO_ITEM* aNet )
    {
        std::optional<NET_ROLE> role = NetRole( b, *aNet );
        return role == NET_ROLE::POWER || role == NET_ROLE::GROUND;
    };

    std::stable_sort( nets.begin(), nets.end(),
                      [&]( NETINFO_ITEM* x, NETINFO_ITEM* y )
                      {
                          return std::make_tuple( !power( x ), length[x->GetNetCode()] )
                                 < std::make_tuple( !power( y ), length[y->GetNetCode()] );
                      } );

    // Route the unrouted connections of one net; with aRipUp, over rippable copper of other
    // nets, which is then taken up and its nets returned in aRipped
    CONGESTION                                           congestion;
    size_t                                               shoved = 0;
    std::map<int, std::map<std::string, std::string>>    failures; ///< net -> "from -> to" -> reason

    auto routeNet = [&]( NETINFO_ITEM* aNet, bool aRipUp, std::set<NETINFO_ITEM*>& aRipped )
    {
        int code = aNet->GetNetCode();
        failures[code].clear();
        b.GetConnectivity()->RecalculateRatsnest();

        std::vector<CN_EDGE> edges = edgesOf( code );

        std::sort( edges.begin(), edges.end(),
                   []( const CN_EDGE& x, const CN_EDGE& y )
                   {
                       return ( x.GetTargetPos() - x.GetSourcePos() ).SquaredEuclideanNorm()
                              < ( y.GetTargetPos() - y.GetSourcePos() ).SquaredEuclideanNorm();
                   } );

        std::unique_ptr<NET_ROUTER> router;

        for( const CN_EDGE& e : edges )
        {
            BOARD_CONNECTED_ITEM* from = e.GetSourceNode()->Parent();
            BOARD_CONNECTED_ITEM* to = e.GetTargetNode()->Parent();

            if( !from || !to )
                continue;

            if( !router )
            {
                std::set<KIID> soft;

                for( PCB_TRACK* t : tracksOf( -1, true ) )
                {
                    if( aRipUp && t->GetNetCode() != code )
                        soft.insert( t->m_Uuid );
                }

                router = std::make_unique<NET_ROUTER>( b, *aNet, arcs, soft );
            }

            NET_ROUTE route = router->Route( *from, e.GetSourcePos(), *to, e.GetTargetPos(),
                                             aRipUp ? &congestion : nullptr );

            if( !route.failure.empty() )
            {
                failures[code][itemName( from ) + " -> " + itemName( to )] = route.failure;
                continue;
            }

            // The path goes on the board, then the copper it runs over is shoved aside if it is
            // a few tracks or vias laid by this call; else every rippable track of those nets is
            // taken up, and they compete again later
            std::vector<BOARD_ITEM*> path;
            std::vector<PCB_TRACK*>  victims;
            std::set<int>            victimNets;
            bool                     movable = true;

            for( auto& item : route.built.items )
            {
                path.push_back( item.get() );
                scratch.Add( std::move( item ) );
            }

            for( const KIID& id : route.victims )
            {
                auto* item = dynamic_cast<PCB_TRACK*>( b.ResolveItem( id, true ) );

                if( !item )
                    continue;

                victimNets.insert( item->GetNetCode() );
                movable &= item->Type() != PCB_ARC_T && scratch.Created( item );

                if( std::find( victims.begin(), victims.end(), item ) == victims.end() )
                    victims.push_back( item );
            }

            if( victimNets.size() > MAX_VICTIMS )
            {
                for( BOARD_ITEM* item : path )
                    scratch.Take( item );

                failures[code][itemName( from ) + " -> " + itemName( to )] =
                        "no path keeps the clearances without displacing many other nets; move parts apart";
                continue;
            }

            if( !victims.empty() && movable
                && ShoveAside( b, path, victims, [&]( BOARD_ITEM* aItem ) { return scratch.Created( aItem ); } ) )
            {
                shoved += victims.size();
                continue;
            }

            for( int victim : victimNets )
            {
                for( PCB_TRACK* t : tracksOf( victim, true ) )
                {
                    AddCongestion( congestion, layers, *t );
                    scratch.Take( t );
                }

                aRipped.insert( b.FindNet( victim ) );
            }

            if( !victimNets.empty() )
                router.reset(); // its obstacles still hold the ripped copper
        }

        b.GetConnectivity()->RecalculateRatsnest();
    };

    auto costOf = [&]( int aNet )
    {
        COST cost{ int( edgesOf( aNet ).size() ), 0, 0.0, 0 };

        for( PCB_TRACK* t : tracksOf( aNet, false ) )
        {
            if( t->Type() == PCB_VIA_T )
            {
                std::get<1>( cost )++;
            }
            else
            {
                std::get<2>( cost ) += t->GetLength();
                std::get<3>( cost )++;
            }
        }

        return cost;
    };

    std::set<NETINFO_ITEM*> ripped;

    for( NETINFO_ITEM* net : nets )
        routeNet( net, false, ripped );

    // Negotiated congestion: failed nets push through rippable copper, the nets they displace route
    // again; it and the improvement passes share time_s after the first pass
    double deadline = elapsed() + timeCap;
    int    rounds = 0;

    for( ; rounds < MAX_ROUNDS && elapsed() < deadline; ++rounds )
    {
        ripped.clear();
        bool progress = false;

        for( NETINFO_ITEM* net : nets )
        {
            // Only a blocked path can gain from rip-up; a pad with no exit or in a keepout cannot
            const auto& failed = failures[net->GetNetCode()];

            if( std::none_of( failed.begin(), failed.end(),
                              []( const auto& f ) { return f.second.rfind( "no path", 0 ) == 0; } ) )
            {
                continue;
            }

            size_t before = failures[net->GetNetCode()].size();
            routeNet( net, true, ripped );
            progress |= failures[net->GetNetCode()].size() < before;
        }

        for( NETINFO_ITEM* net : ripped )
        {
            std::set<NETINFO_ITEM*> more;
            routeNet( net, false, more );

            if( std::find( nets.begin(), nets.end(), net ) == nets.end() )
            {
                nets.push_back( net ); // a routed net this call took up: it counts from now on
                want( net );
            }
        }

        if( !progress && ripped.empty() )
            break;
    }

    // Improvement: reroute each net against the rest, keep it only when its cost drops
    for( bool gain = true; gain && elapsed() < deadline; )
    {
        gain = false;

        for( NETINFO_ITEM* net : nets )
        {
            if( elapsed() >= deadline )
                break;

            int                     code = net->GetNetCode();
            std::vector<PCB_TRACK*> old = tracksOf( code, true );

            if( old.empty() || ( mode == "complete" && !scratch.Created( old.front() ) ) )
                continue;

            COST before = costOf( code );

            for( PCB_TRACK* t : old )
                scratch.Take( t );

            std::set<NETINFO_ITEM*> none;
            std::map<std::string, std::string> had = failures[code];
            routeNet( net, false, none );

            if( costOf( code ) < before )
            {
                gain = true;
                continue;
            }

            for( PCB_TRACK* t : tracksOf( code, true ) )
                scratch.Take( t );

            for( PCB_TRACK* t : old )
                scratch.Put( t );

            failures[code] = had;
            b.GetConnectivity()->RecalculateRatsnest();
        }
    }

    // Report on the board as it will be committed
    int    total = 0, unrouted = 0, vias = 0;
    double trackLength = 0;
    json   list = json::array();

    for( NETINFO_ITEM* net : nets )
    {
        int code = net->GetNetCode();
        total += wanted[code];

        for( const CN_EDGE& e : edgesOf( code ) )
        {
            unrouted++;

            if( list.size() >= MAX_LISTED )
                continue;

            std::string name = itemName( e.GetSourceNode()->Parent() ) + " -> " + itemName( e.GetTargetNode()->Parent() );
            auto        it = failures[code].find( name );

            list.push_back( { { "net", net->GetNetname().ToStdString() },
                              { "connection", name },
                              { "reason", it == failures[code].end() ? "not routed" : it->second } } );
        }
    }

    for( PCB_TRACK* t : tracksOf( -1, false ) )
    {
        if( t->Type() == PCB_VIA_T )
            vias++;
        else
            trackLength += t->GetLength();
    }

    double completion = total ? 100.0 * std::max( 0, total - unrouted ) / total : 100.0;

    json report = { { "completion_pct", std::round( completion * 10 ) / 10 },
                    { "unrouted_count", unrouted },
                    { "unrouted", list },
                    { "vias", vias },
                    { "length_mm", std::round( pcbIUScale.IUTomm( trackLength ) ) },
                    { "rounds", rounds },
                    { "shoved", shoved },
                    { "time_s", std::round( elapsed() * 10 ) / 10 } };

    if( !skipped.empty() )
        report["skipped_pairs"] = skipped; // route them with route_diff_pair

    if( !planeNets.empty() )
        report["plane_nets"] = planeNets; // left to their zones

    report["note"] = unrouted ? "Committed the best result; the unrouted connections need room (move parts) "
                                "or another layer."
                              : "Every connection is routed.";

    scratch.Stage( aS.commit() );
    aS.push();
    return report;
}
