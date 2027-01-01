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

#include <pcbuddy/pcb/diff_pair_router.h>

#include <board.h>
#include <board_commit.h>
#include <footprint.h>
#include <pad.h>
#include <pcbuddy/pcb/length_tuner.h>
#include <pcbuddy/pcb/net_roles.h>
#include <pcb_track.h>
#include <connectivity/connectivity_data.h>
#include <ratsnest/ratsnest_data.h>
#include <router/pns_kicad_iface.h>
#include <router/pns_router.h>
#include <router/pns_routing_settings.h>
#include <router/pns_sizes_settings.h>

#include <pcbuddy/agent/tool_registry.h>
#include <pcbuddy/pcb/report.h>

#include <nlohmann/json.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>

using json = nlohmann::json;


namespace
{

/**
 * Router interface that stages the routed copper in the call's commit and needs no view.  Keeps the
 * board items it adds so the report can describe them.
 */
class DP_COMMIT_IFACE : public PNS_KICAD_IFACE
{
public:
    /// A dry interface keeps the copper it routes out of the commit and the board, and deletes it when done
    DP_COMMIT_IFACE( BOARD_COMMIT& aCommit, const std::function<void( BOARD_ITEM* )>& aWillModify, bool aDry ) :
            m_target( aCommit ),
            m_willModify( aWillModify ),
            m_dry( aDry )
    {
    }

    ~DP_COMMIT_IFACE() override
    {
        if( m_dry )
        {
            for( BOARD_ITEM* item : added )
                delete item;
        }
    }

    void EraseView() override {}
    bool IsAnyLayerVisible( const PNS_LAYER_RANGE& aLayer ) const override { return true; }
    bool IsItemVisible( const PNS::ITEM* aItem ) const override { return true; }
    void HideItem( PNS::ITEM* aItem ) override {}
    void DisplayItem( const PNS::ITEM* aItem, int aClearance, bool aEdit = false, int aFlags = 0 ) override {}
    void DisplayPathLine( const SHAPE_LINE_CHAIN& aLine, int aImportance ) override {}
    void DisplayRatline( const SHAPE_LINE_CHAIN& aRatline, PNS::NET_HANDLE aNet ) override {}
    EDA_UNITS GetUnits() const override { return EDA_UNITS::MM; }
    void Commit() override {}

    void AddItem( PNS::ITEM* aItem ) override
    {
        if( BOARD_CONNECTED_ITEM* boardItem = createBoardItem( aItem ) )
        {
            aItem->SetParent( boardItem );
            boardItem->ClearFlags();
            if( !m_dry )
                m_target.Add( boardItem );

            added.push_back( boardItem );
        }
    }

    void UpdateItem( PNS::ITEM* aItem ) override
    {
        if( m_dry )
            return;

        if( m_willModify && aItem->Parent() )
            m_willModify( aItem->Parent() );

        modifyBoardItem( aItem, m_target );
    }

    void RemoveItem( PNS::ITEM* aItem ) override
    {
        BOARD_ITEM* parent = aItem->Parent();

        // Pads are never removed by routing
        if( !parent || parent->Type() == PCB_PAD_T )
            return;

        bool own = std::erase( added, parent ) > 0;

        if( !m_dry )
            m_target.Remove( parent );
        else if( own )
            delete parent;
    }

    std::vector<BOARD_ITEM*> added;

private:
    BOARD_COMMIT&                            m_target;
    const std::function<void( BOARD_ITEM* )>& m_willModify;
    bool                                     m_dry;
};


/// One run of the router: its interface, settings and the router itself, in the order they must be destroyed
struct DP_RUN
{
    DP_RUN( BOARD& aBoard, ROUTING_SESSION& aS, const json& aArgs, bool aDry ) :
            iface( aS.commit(), aS.willModify, aDry ),
            settings( nullptr, "" )
    {
        settings.SetMode( PNS::RM_Walkaround );

        // Rounded 45 degree corners, as a pair is drawn by hand, unless arc_corners is false
        settings.SetCornerMode( aArgs.value( "arc_corners", true ) ? DIRECTION_45::ROUNDED_45 : DIRECTION_45::MITERED_45 );
        settings.SetFixAllSegments( true ); // keep every segment up to each waypoint
        iface.SetBoard( &aBoard );
        router.SetInterface( &iface );
        router.LoadSettings( &settings );
        router.ClearWorld();
        router.SyncWorld();
        router.SetMode( PNS::PNS_MODE_ROUTE_DIFF_PAIR );
    }

    DP_COMMIT_IFACE       iface;
    PNS::ROUTING_SETTINGS settings;
    PNS::ROUTER           router;
};


/// What a via costs, against track, where a pad of the pair joins it: a hop under the pads between beats going round
constexpr double JOIN_VIA_SCALE = 0.02;


int iu( double aMm )
{
    return pcbIUScale.mmToIU( aMm );
}


double mmOf( long long aIU )
{
    return std::round( pcbIUScale.IUTomm( static_cast<double>( aIU ) ) * 1000.0 ) / 1000.0;
}


PAD& padArg( BOARD& aBoard, const json& aArgs, const char* aKey )
{
    std::string name = aArgs.at( aKey ).get<std::string>();
    size_t      dot = name.rfind( '.' );
    FOOTPRINT*  fp = dot == std::string::npos ? nullptr
                                              : aBoard.FindFootprintByReference( wxString::FromUTF8( name.substr( 0, dot ) ) );
    PAD*        pad = fp ? fp->FindPadByNumber( wxString::FromUTF8( name.substr( dot + 1 ) ) ) : nullptr;

    if( !pad )
        throw TOOL_ERROR( "route_diff_pair: no pad " + name );

    if( pad->GetNetCode() <= 0 )
        throw TOOL_ERROR( "route_diff_pair: pad " + name + " has no net" );

    return *pad;
}


PNS::ITEM* solidOf( PNS::ROUTER& aRouter, PAD& aPad )
{
    std::vector<PNS::ITEM*> items = aRouter.GetWorld()->FindItemsByParent( &aPad );
    return items.empty() ? nullptr : items.front();
}


/// The router's reason for the last failure, or what an empty reason means here.
std::string failure( PNS::ROUTER& aRouter )
{
    if( !aRouter.FailureReason().IsEmpty() )
        return aRouter.FailureReason().ToStdString();

    return "no coupled path at the pair's width and gap reaches this point; add waypoints that steer around "
           "the obstacles, or remove copper in the way";
}


/// Two parts are side by side when no farther apart than this many times the span of their own pads
constexpr int SIDE_BY_SIDE_SPANS = 2;


/// Picks the pads the pair of from's net starts and ends at, and tries the pair out between them
struct PAIR_ROUTE
{
    PAIR_ROUTE( BOARD& aBoard, ROUTING_SESSION& aSession, const json& aToolArgs, PAD& aFrom, PAD& aTo, PCB_LAYER_ID aLayer ) :
            board( aBoard ),
            aS( aSession ),
            aArgs( aToolArgs ),
            from( aFrom ),
            to( aTo ),
            layer( aLayer )
    {
        // A dry run only reads the board: it picks the pads and the partner net
        DP_RUN       probeRun( board, aS, aArgs, true );
        PNS::ROUTER& probe = probeRun.router;

        partnerNet = static_cast<NETINFO_ITEM*>(
                probe.GetRuleResolver()->DpCoupledNet( solidOf( probe, from ) ? solidOf( probe, from )->Net() : nullptr ) );

        if( partnerNet )
            places = PairPlaces( board, from.GetNetCode(), partnerNet->GetNetCode() );

        // The router couples a pad with the partner pad nearest it, and of two as near (USB-C: A6 between B7 and
        // A7) the one nearer the point it is handed. Each nearest partner makes an end, aimed at that partner, and
        // the pair starts and ends at pads in the same order across the way at both ends.
        struct END
        {
            PAD*     own;  ///< of from's net
            PAD*     mate; ///< of the partner net
            PAD*     pick; ///< the one handed to the router
            VECTOR2I aim;  ///< the point handed with it
        };

        auto ends = [&]( PAD& aPad ) -> std::vector<END>
        {
            std::vector<END> out;

            if( !partnerNet || !aPad.GetParentFootprint() )
                return out;

            const std::vector<PAD*> pads = padsBeside( aPad );

            for( PAD* p : pads )
            {
                if( p->GetNetCode() != from.GetNetCode() && p->GetNetCode() != partnerNet->GetNetCode() )
                    continue;

                PAD*   best = nullptr;
                double first = std::numeric_limits<double>::max(), second = first;

                for( PAD* q : pads )
                {
                    if( q->GetNetCode() <= 0 || q->GetNetCode() == p->GetNetCode()
                        || ( q->GetNetCode() != from.GetNetCode() && q->GetNetCode() != partnerNet->GetNetCode() )
                        || !( q->GetLayerSet() & p->GetLayerSet() ).any() )
                        continue;

                    double d = ( q->GetPosition() - p->GetPosition() ).EuclideanNorm();

                    if( d < first )
                    {
                        second = first;
                        first = d;
                        best = q;
                    }
                    else if( d < second )
                    {
                        second = d;
                    }
                }

                for( PAD* q : pads )
                {
                    if( best && q->GetNetCode() == best->GetNetCode() && ( q->GetLayerSet() & p->GetLayerSet() ).any()
                        && ( q->GetPosition() - p->GetPosition() ).EuclideanNorm() <= first + 10000 )
                    {
                        bool own = p->GetNetCode() == from.GetNetCode();
                        VECTOR2I aim = p->GetPosition();

                        if( second - first <= 10000 )
                            aim += ( q->GetPosition() - p->GetPosition() ).Resize( 100000 );

                        out.push_back( { own ? p : q, own ? q : p, p, aim } );
                    }
                }
            }

            return out;
        };

        // Two ends are in the same order when each has the same net on the same side of the way between them. An
        // end whose pads lie along the way (an ESD array's row met end on) has no side yet: the pair takes the
        // order it needs by passing its far pad on one side or the other
        auto inOrder = []( const END& a, const END& b )
        {
            VECTOR2D way = VECTOR2D( b.own->GetPosition() + b.mate->GetPosition() ) / 2
                           - VECTOR2D( a.own->GetPosition() + a.mate->GetPosition() ) / 2;
            double   side[2];
            int      i = 0;

            for( const END* x : { &a, &b } )
            {
                VECTOR2D across( x->own->GetPosition() - x->mate->GetPosition() );
                side[i] = way.Cross( across );

                if( std::abs( side[i++] ) < 0.34 * way.EuclideanNorm() * across.EuclideanNorm() )
                    return true;
            }

            return side[0] * side[1] >= 0;
        };

        // The pair goes on to the parts it has not reached yet (past an ESD array, the chip); on one layer it
        // keeps its order all the way, so it starts in the order one of their ends needs
        std::vector<std::vector<END>> onward;

        for( FOOTPRINT* fp : board.Footprints() )
        {
            PAD* pad = nullptr;
            bool reached = false;

            for( PAD* p : fp->Pads() )
            {
                if( p->GetNetCode() == from.GetNetCode() )
                    pad = p;

                if( p->GetNetCode() == from.GetNetCode() || ( partnerNet && p->GetNetCode() == partnerNet->GetNetCode() ) )
                {
                    for( BOARD_CONNECTED_ITEM* q : board.GetConnectivity()->GetConnectedItems( p, EXCLUDE_ZONES ) )
                        reached |= q->Type() == PCB_PAD_T
                                   && ( q->GetParentFootprint() == from.GetParentFootprint()
                                        || q->GetParentFootprint() == to.GetParentFootprint() );
                }
            }

            if( pad && !reached && fp != from.GetParentFootprint() && fp != to.GetParentFootprint() )
                onward.push_back( ends( *pad ) );
        }

        startPad = &from;
        startAt = from.GetPosition();
        endPad = &to;
        endAt = to.GetPosition();
        int      bestScore = std::numeric_limits<int>::max();

        for( const END& s : ends( from ) )
        {
            for( const END& e : ends( to ) )
            {
                if( !inOrder( s, e ) )
                    continue;

                // The nearest ends win, as the pair then runs straight on rather than round the far row of
                // pads; the pads asked for decide a tie
                VECTOR2D way = VECTOR2D( e.own->GetPosition() + e.mate->GetPosition() ) / 2
                               - VECTOR2D( s.own->GetPosition() + s.mate->GetPosition() ) / 2;
                int      score = int( way.EuclideanNorm() / 1000 ) * 4 + ( s.own != &from ) + ( e.own != &to );

                for( const std::vector<END>& part : onward )
                {
                    if( !part.empty()
                        && std::none_of( part.begin(), part.end(), [&]( const END& c ) { return inOrder( s, c ); } ) )
                        score += 1000000;
                }

                if( score < bestScore )
                {
                    bestScore = score;
                    startPad = s.pick;
                    startAt = s.aim;
                    endPad = e.pick;
                    endAt = e.aim;
                    onPair = { s.own, s.mate, e.own, e.mate };
                }
            }
        }
    }

    // What one run of the router came to; a dry run keeps the numbers and none of the copper
    struct TRIAL
    {
        std::vector<std::unique_ptr<BOARD_CONNECTED_ITEM>> laid; ///< what a dry run routed
        bool                               completed;
        json                               failedAt;
        std::vector<BOARD_CONNECTED_ITEM*> items;
        std::map<int, long long>           length;
        PNS::SIZES_SETTINGS                sizes;
        RATSNEST_SNAPSHOT                  before;
    };

    TRIAL attempt( const std::vector<VECTOR2I>& aWps, bool aDry )
    {
        DP_RUN               run( board, aS, aArgs, aDry );
        PNS::ROUTER&         router = run.router;
        DP_COMMIT_IFACE&     iface = run.iface;
        PNS::ITEM* startItem = solidOf( router, *startPad );
        PNS::ITEM* endItem = solidOf( router, *endPad );

        if( !startItem || !endItem )
            throw TOOL_ERROR( "route_diff_pair: the router does not see the pads" );

        NETINFO_ITEM* partner = partnerNet;

        if( !partner )
            throw TOOL_ERROR( "route_diff_pair: net " + from.GetNetname().ToStdString()
                              + " has no partner net (pair names end in P/N or +/-)" );

        iface.SetStartLayerFromPCBNew( layer );

        PNS::SIZES_SETTINGS sizes( router.Sizes() );
        iface.ImportSizes( sizes, startItem, nullptr, startPad->GetPosition() );

        if( aArgs.contains( "width_mm" ) )
            sizes.SetDiffPairWidth( iu( aArgs["width_mm"].get<double>() ) );

        if( aArgs.contains( "gap_mm" ) )
            sizes.SetDiffPairGap( iu( aArgs["gap_mm"].get<double>() ) );

        router.UpdateSizes( sizes );

        std::set<int>     nets = { from.GetNetCode(), partner->GetNetCode() };
        RATSNEST_SNAPSHOT before = SnapshotRatsnest( board, nets );

        if( !router.StartRouting( startAt, startItem, iface.GetPNSLayerFromBoardLayer( layer ) ) )
            throw TOOL_ERROR( "route_diff_pair: cannot start: " + router.FailureReason().ToStdString() );

        // Each waypoint fixes the pair up to it; nothing fixed means the router could not get there
        json failedAt;

        for( size_t i = 0; i < aWps.size() && failedAt.is_null(); ++i )
        {
            size_t had = iface.added.size();

            router.Move( aWps[i], nullptr );
            router.FixRoute( aWps[i], nullptr, false, false );

            if( iface.added.size() == had )
                failedAt = { { "waypoint", i }, { "reason", failure( router ) } };
        }

        bool completed = false;

        if( failedAt.is_null() )
        {
            router.Move( endAt, endItem );
            completed = router.FixRoute( endAt, endItem, false, false );

            if( !completed )
                failedAt = { { "waypoint", "to" }, { "reason", failure( router ) } };
        }

        if( router.RoutingInProgress() )
            router.StopRouting();

        // The router hands its items over in no fixed order, and what is routed later must not depend on it
        std::ranges::sort( iface.added, {}, []( const BOARD_ITEM* aItem )
        {
            const PCB_TRACK* track = static_cast<const PCB_TRACK*>( aItem );
            const VECTOR2I   from = track->GetStart(), to = track->GetEnd();

            return std::make_tuple( track->GetNetCode(), track->GetLayer(), from.x, from.y, to.x, to.y );
        } );

        std::vector<BOARD_CONNECTED_ITEM*> items;
        std::map<int, long long>           length;

        for( BOARD_ITEM* item : iface.added )
        {
            auto* connected = static_cast<BOARD_CONNECTED_ITEM*>( item );
            items.push_back( connected );

            if( item->Type() == PCB_TRACE_T || item->Type() == PCB_ARC_T )
                length[connected->GetNetCode()] += static_cast<PCB_TRACK*>( item )->GetLength();
        }

        // A pair that crosses itself or parts round other copper away from its pads is not a coupled pair
        if( completed )
        {
            std::vector<SEG> own, mate;
            std::vector<VECTOR2I> padsAt;

            for( BOARD_CONNECTED_ITEM* item : items )
            {
                if( item->Type() == PCB_TRACE_T || item->Type() == PCB_ARC_T )
                {
                    auto* t = static_cast<PCB_TRACK*>( item );
                    auto& side = t->GetNetCode() == from.GetNetCode() ? own : mate;

                    if( item->Type() == PCB_ARC_T )
                    {
                        auto*             arc = static_cast<PCB_ARC*>( t );
                        SHAPE_LINE_CHAIN  chain = SHAPE_ARC( arc->GetStart(), arc->GetMid(), arc->GetEnd(), 0 )
                                                          .ConvertToPolyline( 10000 );

                        for( int i = 0; i < chain.SegmentCount(); ++i )
                            side.push_back( chain.CSegment( i ) );
                    }
                    else
                    {
                        side.emplace_back( t->GetStart(), t->GetEnd() );
                    }
                }
            }

            for( PAD* p : { startPad, endPad } )
            {
                for( PAD* q : padsBeside( *p ) )
                {
                    if( q->GetNetCode() == from.GetNetCode() || q->GetNetCode() == partner->GetNetCode() )
                        padsAt.push_back( q->GetPosition() );
                }
            }

            const int pitch = sizes.DiffPairGap() + sizes.DiffPairWidth();
            std::optional<VECTOR2I> bad;
            double apart = 0;

            for( const SEG& a : own )
            {
                for( const SEG& b : mate )
                {
                    if( OPT_VECTOR2I x = a.Intersect( b ) )
                        bad = *x;
                }

                int steps = std::max( 1, int( a.Length() / 100000 ) );

                for( int k = 0; k <= steps && !mate.empty(); ++k )
                {
                    VECTOR2I p = a.A + ( a.B - a.A ) * k / steps;

                    if( std::any_of( padsAt.begin(), padsAt.end(),
                                     [&]( const VECTOR2I& q ) { return ( p - q ).EuclideanNorm() < 2000000; } ) )
                        continue;

                    int nearest = std::numeric_limits<int>::max();

                    for( const SEG& b : mate )
                        nearest = std::min( nearest, b.Distance( p ) );

                    if( nearest > 2 * pitch )
                    {
                        apart += a.Length() / double( steps );

                        if( !bad && apart > 600000 )
                            bad = p;
                    }
                }
            }

            if( bad )
            {
                completed = false;
                failedAt = { { "at", { { "x_mm", mmOf( bad->x ) }, { "y_mm", mmOf( bad->y ) } } },
                             { "reason", "the two nets cross or part round other copper here, so the pair is not "
                                         "coupled; delete this copper and route again with waypoints that keep "
                                         "the pair on one side of the obstacles" } };
            }
        }

        std::vector<std::unique_ptr<BOARD_CONNECTED_ITEM>> laid;

        if( aDry )
        {
            for( BOARD_CONNECTED_ITEM* item : items )
                laid.emplace_back( item );

            items.clear();
            iface.added.clear();
        }

        return TRIAL{ std::move( laid ), completed, failedAt, items, length, sizes, before };
    }

    /// The pads of aPad's part, or of its place where that is two parts side by side
    std::vector<PAD*> padsBeside( PAD& aPad ) const
    {
        for( const std::vector<PAD*>& place : places )
        {
            if( std::find( place.begin(), place.end(), &aPad ) != place.end() )
                return place;
        }

        const auto& pads = aPad.GetParentFootprint()->Pads();
        return { pads.begin(), pads.end() };
    }

    BOARD&           board;
    ROUTING_SESSION& aS;
    const json&      aArgs;
    PAD&             from;
    PAD&             to;
    PCB_LAYER_ID     layer;
    NETINFO_ITEM*    partnerNet = nullptr;
    PAD*             startPad = nullptr;
    VECTOR2I         startAt;
    PAD*             endPad = nullptr;
    VECTOR2I         endAt;
    std::vector<std::vector<PAD*>> places; ///< where both nets have pads
    std::set<PAD*>   onPair; ///< the four pads the pair starts and ends at
};


} // namespace


std::vector<std::vector<PAD*>> PairPlaces( BOARD& aBoard, int aNet, int aPartner )
{
    std::vector<std::vector<PAD*>> places;
    std::vector<PAD*>              own, mates; ///< of two-pad parts that have one of the nets only

    auto across = []( const PAD& aPad ) // the other pad of a two-pad part
    {
        const auto& pads = aPad.GetParentFootprint()->Pads();
        return pads.front() == &aPad ? pads.back() : pads.front();
    };

    for( FOOTPRINT* fp : aBoard.Footprints() )
    {
        std::vector<PAD*> pads;

        for( PAD* pad : fp->Pads() )
        {
            if( pad->GetNetCode() == aNet || pad->GetNetCode() == aPartner )
                pads.push_back( pad );
        }

        if( std::any_of( pads.begin(), pads.end(), [&]( PAD* p ) { return p->GetNetCode() != pads.front()->GetNetCode(); } ) )
            places.push_back( pads );
        else if( pads.size() == 1 && fp->Pads().size() == 2
                 && NetRole( aBoard, *across( *pads.front() )->GetNet() ) != NET_ROLE::GROUND )
            ( pads.front()->GetNetCode() == aNet ? own : mates ).push_back( pads.front() );
    }

    for( PAD* pad : own )
    {
        const FOOTPRINT* fp = pad->GetParentFootprint();
        double           reach = SIDE_BY_SIDE_SPANS * ( across( *pad )->GetPosition() - pad->GetPosition() ).EuclideanNorm();
        auto             best = mates.end();

        for( auto it = mates.begin(); it != mates.end(); ++it )
        {
            const FOOTPRINT* other = ( *it )->GetParentFootprint();
            double           apart = ( ( *it )->GetPosition() - pad->GetPosition() ).EuclideanNorm();

            if( other->GetFPID() == fp->GetFPID() && other->IsFlipped() == fp->IsFlipped() && apart <= reach )
            {
                reach = apart;
                best = it;
            }
        }

        if( best != mates.end() )
        {
            places.push_back( { pad, *best } );
            mates.erase( best );
        }
    }

    return places;
}


std::vector<std::unique_ptr<BOARD_CONNECTED_ITEM>> LayPair( BOARD& aBoard, ROUTING_SESSION& aSession, PAD& aFrom, PAD& aTo,
                                                            bool aArcs )
{
    const json args = { { "arc_corners", aArcs } };

    try
    {
        PCB_LAYER_ID      layer = aFrom.GetLayerSet().Contains( F_Cu ) ? F_Cu : aFrom.GetLayerSet().Seq().front();
        PAIR_ROUTE        route( aBoard, aSession, args, aFrom, aTo, layer );
        PAIR_ROUTE::TRIAL trial = route.attempt( {}, true );

        if( trial.completed )
            return std::move( trial.laid );
    }
    catch( const TOOL_ERROR& )
    {
        // No way to start the pair at these pads: its nets route on their own
    }

    return {};
}


void RegisterDiffPairTools( TOOL_REGISTRY& aTools, ROUTING_SESSION& aS )
{
    PCBUDDY_TOOL tool;

    tool.name = "route_diff_pair";
    tool.description =
            "Route both nets of a differential pair together (USB D+/D-, LVDS...) with KiCad's diff pair router: "
            "it keeps the two tracks coupled at the pair's width and gap and walks around other copper without "
            "moving it. from and to are the pads (REF.PIN) of one net of the pair at each end; the partner pads "
            "of the other net are found by name (nets ending in P/N or +/-). waypoints are points of the pair's "
            "centre line in order, each a hard bend: one the route does not need is dropped when the pair completes "
            "without it and comes out shorter, and listed in pruned_waypoints; layer defaults to the start pad's layer. width_mm and gap_mm override the net "
            "class's diff pair width and gap; corners are arcs unless arc_corners is false. Returns the usual "
            "report plus completed, length_mm per net and "
            "skew_mm. When completed is false, the copper up to failed_at was still drawn: delete it or route on "
            "from there; a pair whose nets cross or part round another pad is not completed either. Where a part "
            "has the pair's pads twice (USB-C A/B rows, an ESD array's pins in and out) the pads used are the ones "
            "whose partner is unambiguous and in the order the far end needs, given back as start_pads; the other "
            "pads stay to be joined. Through an ESD array, route the connector to the pin row facing away from the "
            "far part, then from the row facing it on. Route pairs before other nets. Never route a pair as two "
            "draw_track calls.";
    tool.inputSchema = json::parse( R"({"type":"object","properties":{
        "from":{"type":"string","description":"Start pad of one net of the pair, e.g. U1.14"},
        "to":{"type":"string","description":"End pad of the same net, e.g. U21.8"},
        "waypoints":{"type":"array","items":{"type":"object","properties":{"x_mm":{"type":"number"},"y_mm":{"type":"number"}},"required":["x_mm","y_mm"]}},
        "layer":{"type":"string"},"width_mm":{"type":"number"},"gap_mm":{"type":"number"},
        "arc_corners":{"type":"boolean","description":"Round the pair's corners with arcs, default true"}},
        "required":["from","to"]})" );
    tool.edits = true;
    tool.domain = TOOL_DOMAIN::PCB;
    tool.run = [&aS, &aTools]( const json& aArgs )
    {
        try
        {
            BOARD& board = *aS.board;
            PAD&   from = padArg( board, aArgs, "from" );
            PAD&   to = padArg( board, aArgs, "to" );

            if( from.GetNetCode() != to.GetNetCode() )
                throw TOOL_ERROR( "route_diff_pair: from and to must be pads of the same net" );

            PCB_LAYER_ID layer = from.GetLayerSet().Contains( F_Cu ) ? F_Cu : from.GetLayerSet().Seq().front();

            if( aArgs.contains( "layer" ) )
            {
                layer = board.GetLayerID( wxString::FromUTF8( aArgs["layer"].get<std::string>() ) );

                if( !IsCopperLayer( layer ) )
                    throw TOOL_ERROR( "route_diff_pair: layer must be a copper layer" );
            }

            std::vector<VECTOR2I> waypoints;

            for( const json& p : aArgs.value( "waypoints", json::array() ) )
                waypoints.emplace_back( iu( p.at( "x_mm" ).get<double>() ), iu( p.at( "y_mm" ).get<double>() ) );

            PAIR_ROUTE      route( board, aS, aArgs, from, to, layer );
            NETINFO_ITEM*   partnerNet = route.partnerNet;
            PAD*            startPad = route.startPad;
            PAD*            endPad = route.endPad;
            std::set<PAD*>& onPair = route.onPair;

            auto total = []( const PAIR_ROUTE::TRIAL& aTrial )
            {
                long long sum = 0;

                for( const auto& [net, len] : aTrial.length )
                    sum += len;

                return sum;
            };

            // A waypoint is a hard bend. One the router does not need only adds a bend, so each is tried out in a
            // dry run: when the pair still completes without it and comes out shorter, it goes
            json pruned = json::array();

            if( !waypoints.empty() )
            {
                PAIR_ROUTE::TRIAL kept = route.attempt( waypoints, true );

                for( size_t i = 0; kept.completed && i < waypoints.size(); )
                {
                    std::vector<VECTOR2I> fewer = waypoints;
                    fewer.erase( fewer.begin() + i );

                    PAIR_ROUTE::TRIAL without = route.attempt( fewer, true );

                    if( without.completed && total( without ) < total( kept ) - 100000 )
                    {
                        pruned.push_back( { { "x_mm", mmOf( waypoints[i].x ) }, { "y_mm", mmOf( waypoints[i].y ) } } );
                        waypoints = fewer;
                        kept = std::move( without );
                    }
                    else
                    {
                        ++i;
                    }
                }
            }

            PAIR_ROUTE::TRIAL                              final = route.attempt( waypoints, false );
            bool                               completed = final.completed;
            json                               failedAt = final.failedAt;
            std::vector<BOARD_CONNECTED_ITEM*> items = final.items;
            std::map<int, long long>           length = final.length;
            PNS::SIZES_SETTINGS                sizes = final.sizes;
            RATSNEST_SNAPSHOT                  before = final.before;
            NETINFO_ITEM*                      partner = partnerNet;

            aS.push();

            json report = BuildReport( board, items, {}, aS.engine, aS.findings, {}, before );
            report["start_pads"] = { startPad->GetParentAsString().ToStdString() + "." + startPad->GetNumber().ToStdString(),
                                     endPad->GetParentAsString().ToStdString() + "." + endPad->GetNumber().ToStdString() };
            long long lenP = length[from.GetNetCode()];
            long long lenN = length[partner->GetNetCode()];

            report["completed"] = completed;
            report["nets"] = { from.GetNetname().ToStdString(), partner->GetNetname().ToStdString() };
            report["length_mm"] = { { from.GetNetname().ToStdString(), mmOf( lenP ) },
                                    { partner->GetNetname().ToStdString(), mmOf( lenN ) } };
            report["skew_mm"] = mmOf( std::llabs( lenP - lenN ) );
            report["width_mm"] = mmOf( sizes.DiffPairWidth() );
            report["gap_mm"] = mmOf( sizes.DiffPairGap() );

            if( !failedAt.is_null() )
                report["failed_at"] = failedAt;

            if( !pruned.empty() )
                report["pruned_waypoints"] = pruned;

            // The pair's other pads at its ends (a USB-C plug's second row, an ESD array's other pins) join the
            // pair by the shortest way, a hop through another layer rather than a detour round the pads between
            if( completed )
            {
                board.GetConnectivity()->RecalculateRatsnest();

                std::set<const PAD*> loose; ///< pads of the pair with a connection still to make

                for( NETINFO_ITEM* net : { from.GetNet(), partner } )
                {
                    if( RN_NET* rn = board.GetConnectivity()->GetRatsnestForNet( net->GetNetCode() ) )
                    {
                        for( const CN_EDGE& e : rn->GetEdges() )
                        {
                            for( BOARD_CONNECTED_ITEM* end : { e.GetSourceNode()->Parent(), e.GetTargetNode()->Parent() } )
                            {
                                if( end && end->Type() == PCB_PAD_T )
                                    loose.insert( static_cast<PAD*>( end ) );
                            }
                        }
                    }
                }

                auto name = []( const PAD& aPad )
                { return aPad.GetParentAsString().ToStdString() + "." + aPad.GetNumber().ToStdString(); };

                // Two pads of a net with another net's pad between them, round by a semicircle out of the row: the
                // nearest one that clears, drawn as two legs and one arc. Null when none clears or the circle
                // would be tighter than the track is wide
                auto strapAround = [&]( const PAD& aA, const PAD& aB ) -> json
                {
                    VECTOR2D a( mmOf( aA.GetPosition().x ), mmOf( aA.GetPosition().y ) );
                    VECTOR2D b( mmOf( aB.GetPosition().x ), mmOf( aB.GetPosition().y ) );
                    double   radius = ( b - a ).EuclideanNorm() / 2;
                    double   width = mmOf( sizes.DiffPairWidth() );
                    json     track = { { "net", aA.GetNetname().ToStdString() },
                                       { "layer", board.GetLayerName( layer ).ToStdString() },
                                       { "width_mm", width } };

                    if( radius < width )
                        return json();

                    auto pt = []( const VECTOR2D& aP ) { return json{ { "x_mm", aP.x }, { "y_mm", aP.y } }; };
                    VECTOR2D axis = ( b - a ) / ( 2 * radius );
                    double   bestDepth = 0;
                    VECTOR2D bestNormal;

                    for( double sign : { 1.0, -1.0 } )
                    {
                        VECTOR2D normal( -axis.y * sign, axis.x * sign );

                        for( double depth = radius; depth < radius + 3.0 && ( bestDepth == 0 || depth < bestDepth );
                             depth += 0.05 )
                        {
                            track["points"] = { pt( a ), pt( a + normal * depth ), pt( b + normal * depth ), pt( b ) };

                            if( aTools.Find( "check_track" )->run( track )["violations"].empty() )
                            {
                                bestDepth = depth;
                                bestNormal = normal;
                                break;
                            }
                        }
                    }

                    if( bestDepth == 0 )
                        return json();

                    double   leg = bestDepth - radius;
                    VECTOR2D a2 = a + bestNormal * leg;
                    VECTOR2D b2 = b + bestNormal * leg;

                    json ids = json::array();

                    try
                    {
                        if( leg > 0.001 )
                        {
                            for( auto [legStart, legEnd] : { std::pair{ a, a2 }, std::pair{ b2, b } } )
                            {
                                track["points"] = { pt( legStart ), pt( legEnd ) };
                                json drawn = aTools.Find( "draw_track" )->run( track );

                                for( const json& id : drawn["ids"] )
                                    ids.push_back( id );
                            }
                        }

                        PCB_ARC* arc = new PCB_ARC( &board );
                        VECTOR2D top = ( a + b ) / 2 + bestNormal * bestDepth;

                        arc->SetStart( VECTOR2I( iu( a2.x ), iu( a2.y ) ) );
                        arc->SetMid( VECTOR2I( iu( top.x ), iu( top.y ) ) );
                        arc->SetEnd( VECTOR2I( iu( b2.x ), iu( b2.y ) ) );
                        arc->SetWidth( sizes.DiffPairWidth() );
                        arc->SetLayer( layer );
                        arc->SetNet( aA.GetNet() );
                        aS.commit().Add( arc );
                        ids.push_back( arc->m_Uuid.AsStdString() );
                    }
                    catch( const TOOL_ERROR& )
                    {
                        return json();
                    }

                    return json{ { "completed", true }, { "ids", ids } };
                };

                for( PAD* used : { startPad, endPad } )
                {
                    for( PAD* p : used->GetParentFootprint()->Pads() )
                    {
                        if( !loose.count( p ) || onPair.count( p )
                            || ( p->GetNetCode() != from.GetNetCode() && p->GetNetCode() != partner->GetNetCode() ) )
                            continue;

                        // To the nearest pad of its net on the part that the pair reached
                        PAD* to = nullptr;

                        for( PAD* q : used->GetParentFootprint()->Pads() )
                        {
                            if( q != p && q->GetNetCode() == p->GetNetCode() && ( !loose.count( q ) || onPair.count( q ) )
                                && ( !to || ( q->GetPosition() - p->GetPosition() ).EuclideanNorm()
                                                    < ( to->GetPosition() - p->GetPosition() ).EuclideanNorm() ) )
                                to = q;
                        }

                        if( !to )
                            continue;

                        // Straight from pin to pin where nothing is in the way, as across an ESD array's body
                        json straight = { { "net", p->GetNetname().ToStdString() },
                                          { "layer", board.GetLayerName( layer ).ToStdString() },
                                          { "width_mm", mmOf( sizes.DiffPairWidth() ) },
                                          { "points", { { { "x_mm", mmOf( p->GetPosition().x ) }, { "y_mm", mmOf( p->GetPosition().y ) } },
                                                        { { "x_mm", mmOf( to->GetPosition().x ) }, { "y_mm", mmOf( to->GetPosition().y ) } } } } };
                        json joined;

                        if( p->IsOnLayer( layer ) && to->IsOnLayer( layer )
                            && aTools.Find( "check_track" )->run( straight )["violations"].empty() )
                        {
                            try
                            {
                                joined = aTools.Find( "draw_track" )->run( straight );
                                joined["completed"] = true;
                            }
                            catch( const TOOL_ERROR& )
                            {
                                joined = json();
                            }
                        }

                        if( joined.is_null() && p->IsOnLayer( layer ) && to->IsOnLayer( layer ) )
                            joined = strapAround( *p, *to );

                        if( joined.is_null() )
                        {
                            joined = aTools.Find( "route_net" )->run(
                                    { { "from", name( *p ) }, { "to", name( *to ) }, { "via_scale", JOIN_VIA_SCALE } } );
                        }

                        report["joined"].push_back( { { "pad", name( *p ) }, { "to", name( *to ) },
                                                      { "completed", joined.value( "completed", false ) } } );

                        if( joined.contains( "reason" ) )
                            report["joined"].back()["reason"] = joined["reason"];

                        if( joined.contains( "ids" ) )
                        {
                            for( const json& id : joined["ids"] )
                                report["ids"].push_back( id );
                        }
                    }
                }
            }

            // Straps and joins change the lengths: measure the pair from everything drawn, then meander the short
            // net's longest straight copper up to the long one's length
            {
                std::vector<PCB_TRACK*>  tracks;
                std::map<int, long long> drawn;

                for( const json& id : report["ids"] )
                {
                    BOARD_ITEM* it = board.ResolveItem( KIID( id.get<std::string>() ) );

                    if( it && ( it->Type() == PCB_TRACE_T || it->Type() == PCB_ARC_T ) )
                    {
                        tracks.push_back( static_cast<PCB_TRACK*>( it ) );
                        drawn[tracks.back()->GetNetCode()] += tracks.back()->GetLength();
                    }
                }

                long long skew = std::llabs( drawn[from.GetNetCode()] - drawn[partner->GetNetCode()] );

                if( skew > 100000 )
                {
                    int shortNet = drawn[from.GetNetCode()] < drawn[partner->GetNetCode()] ? from.GetNetCode()
                                                                                          : partner->GetNetCode();
                    BUILT                      built;
                    std::map<KIID, PCB_TRACK*> replaced;

                    for( PCB_TRACK* t : tracks )
                    {
                        if( t->Type() == PCB_TRACE_T && t->GetNetCode() == shortNet )
                        {
                            replaced[t->m_Uuid] = t;
                            built.items.emplace_back( static_cast<BOARD_CONNECTED_ITEM*>( t->Clone() ) );
                        }
                    }

                    // Meanders replace segments of the copy in place; originals whose copy is gone were replaced
                    int added = AddMeanders( board, built, int( skew ) );

                    if( added > 0 )
                    {
                        for( auto& b : built.items )
                        {
                            if( replaced.erase( b->m_Uuid ) == 0 )
                            {
                                report["ids"].push_back( b->m_Uuid.AsStdString() );
                                aS.commit().Add( b.release() );
                            }
                        }

                        for( const auto& [uuid, old] : replaced )
                        {
                            aS.commit().Remove( old );
                            report["ids"].erase( std::find( report["ids"].begin(), report["ids"].end(),
                                                            uuid.AsStdString() ) );
                        }

                        aS.push();
                        drawn[shortNet] += added;
                        report["tuned_mm"] = mmOf( added );
                    }
                }

                for( const auto& [netCode, len] : drawn )
                    report["length_mm"][board.FindNet( netCode )->GetNetname().ToStdString()] = mmOf( len );

                report["skew_mm"] = mmOf( std::llabs( drawn[from.GetNetCode()] - drawn[partner->GetNetCode()] ) );
            }

            if( report["skew_mm"].get<double>() > 0.5 )
            {
                report["skew_warning"] = "the pair's lengths differ by more than 0.5 mm, usually because a doubled pad "
                                         "was joined by a longer strap on one net; lengthen the short net or move "
                                         "the joins before treating this pair as matched";
            }

            return report;
        }
        catch( const json::exception& e )
        {
            throw TOOL_ERROR( std::string( "route_diff_pair: bad arguments: " ) + e.what() );
        }
    };

    aTools.Register( std::move( tool ) );
}
