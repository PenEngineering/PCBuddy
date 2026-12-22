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

#include <pcbuddy/pcb/board_router.h>

#include <board.h>
#include <board_commit.h>
#include <board_design_settings.h>
#include <connectivity/connectivity_data.h>
#include <footprint.h>
#include <math/util.h>
#include <netclass.h>
#include <pad.h>
#include <pcb_track.h>
#include <project/net_settings.h>
#include <zone.h>
#include <cleanup_item.h>
#include <tool/tool_manager.h>
#include <tracks_cleaner.h>
#include <zone_filler.h>
#include <ratsnest/ratsnest_data.h>

#include <pcbuddy/agent/tool_registry.h>
#include <pcbuddy/pcb/clearance_check.h>
#include <pcbuddy/pcb/net_roles.h>
#include <pcbuddy/pcb/net_router.h>
#include <pcbuddy/pcb/routing_tools.h>
#include <pcbuddy/pcb/topo/lanes.h>
#include <pcbuddy/pcb/topo/plan.h>
#include <pcbuddy/pcb/topo/topo_mesh.h>

#include <algorithm>
#include <chrono>
#include <functional>
#include <limits>
#include <map>
#include <set>
#include <tuple>

// Windows headers define these as empty macros
#undef near
#undef far

using json = nlohmann::json;


namespace
{

/// Nets in net code order: a set of pointers would iterate in heap order, which differs from run to run
struct NET_ORDER
{
    bool operator()( const NETINFO_ITEM* aA, const NETINFO_ITEM* aB ) const { return aA->GetNetCode() < aB->GetNetCode(); }
};

using NET_SET = std::set<NETINFO_ITEM*, NET_ORDER>;


constexpr int    MAX_ROUNDS = 30;     ///< negotiated congestion rounds
constexpr double IMPROVE_SHARE = 0.3; ///< of time_s, kept from the rounds for rerouting routed nets
constexpr float  FAILED_VIA_SCALE = 0.25;  ///< a net that finds no way pays less for vias, to get through
constexpr float  IMPROVE_VIA_SCALE = 1.5; ///< a via costs this many times as much while rerouting to improve
constexpr float  PUSH_VIA_SCALE = 4.0;    ///< and this many times while pushing other nets aside to save one
constexpr int    LONG_SLANT = 4000000; ///< a longer 45 degree run cuts off the channels beside it (nm)
constexpr int    CHAMFER = 750000;     ///< each side of the 45 degree cut at a squared corner (nm)
constexpr int    MAX_PASSES = 6;      ///< whole-board passes, each with the troubled nets earlier
constexpr size_t MAX_LISTED = 10;     ///< unrouted connections named in the report
constexpr size_t MAX_VICTIMS = 3;     ///< nets one rip-up path may displace
constexpr int    STITCH_REACH = 6000000; ///< a hemmed-in plane pad is routed to a via of its net this near (nm)
constexpr int    TIGHT_REACH = 1000000;  ///< a fast-return ground pad has its via this near its copper (nm)
constexpr int    LOOSE_REACH = 4000000;  ///< any other plane pad has a via this near on its patch of pour
constexpr int    COPY_SLACK = 50000;   ///< a segment whose ends lie this near another's is a copy (nm)
constexpr int    STUB_MAX = 2000000;     ///< a plane pad's via stub is at most this long
constexpr int    STUB_STEP = 50000;      ///< spots tried for a via, this far apart
constexpr int    MAX_JOINS = 12;         ///< via spots a hemmed-in pad tries to route to
constexpr int    ISLAND_SLACK = 50000;   ///< beyond the thermal gap, copper still counts as on a patch
constexpr int    MIN_SPOKES = 2;         ///< KiCad's default minimum; fewer and DRC calls a thermal starved
constexpr int    CAP_REACH = 5000000;    ///< a supply pin's decoupling cap is at most this far (nm)
constexpr size_t IC_PADS = 8;           ///< a part with more pads is an IC: its plane pins get their own via
constexpr int    RIBBON_REACH = 6000000;   ///< pins of a ribbon lie this near each other at an end it shares (nm)
constexpr int    FAN_REACH = 25000000;     ///< and at the end a fan spreads to, this near (nm)
constexpr int    LANE_MIN = 3000000;       ///< shorter links get no lane (nm)
constexpr size_t RIBBON_NETS = 3;          ///< nets side by side in a ribbon
constexpr double NET_DETOUR = 1.3;         ///< a longer lane, for its pins' distance, wanders: one net alone
constexpr double RIBBON_DETOUR = 2.0;      ///< and a ribbon, which goes round to stay together
constexpr int    DETOUR_SLACK = 3000000;   ///< on top of either (nm)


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

    /// Forget created items that something else took off the board.
    void Sync()
    {
        std::set<BOARD_ITEM*> on( m_board.Tracks().begin(), m_board.Tracks().end() );

        for( auto it = m_live.begin(); it != m_live.end(); )
            it = on.count( *it ) ? std::next( it ) : m_live.erase( it );
    }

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


/// The other net of a differential pair (names ending in P/N or +/-, both nets reaching the same
/// footprints), or nullptr. A crystal's two nets end on different load capacitors, so never pair.
NETINFO_ITEM* partnerOf( BOARD& aBoard, const NETINFO_ITEM& aNet )
{
    wxString name = aNet.GetNetname();

    if( name.IsEmpty() )
        return nullptr;

    static const std::map<wxChar, wxChar> SWAP = { { 'P', 'N' }, { 'N', 'P' }, { '+', '-' }, { '-', '+' } };
    auto          it = SWAP.find( name.Last() );
    NETINFO_ITEM* other = it == SWAP.end() ? nullptr : aBoard.FindNet( name.Left( name.length() - 1 ) + it->second );

    if( !other )
        return nullptr;

    std::set<FOOTPRINT*> mine, theirs;

    for( FOOTPRINT* fp : aBoard.Footprints() )
    {
        for( PAD* pad : fp->Pads() )
        {
            if( pad->GetNetCode() == aNet.GetNetCode() )
                mine.insert( fp );
            else if( pad->GetNetCode() == other->GetNetCode() )
                theirs.insert( fp );
        }
    }

    return mine == theirs ? other : nullptr;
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


void TidyTracks( BOARD& b, const TIDY_EDITS& aEdits )
{
    std::vector<bool> plane = PlaneLayers( b );
    auto onPlane = [&]( PCB_LAYER_ID l ) { size_t i = CopperLayerToOrdinal( l ); return i < plane.size() && plane[i]; };

    auto eligible = [&]( PCB_TRACK* t )
    { return t->Type() == PCB_TRACE_T && aEdits.movable( t ) && !onPlane( t->GetLayer() ); };

    // Something else of the net joins at aAt, so the copper there must stay
    auto anchored = [&]( int aNet, PCB_LAYER_ID aLayer, const VECTOR2I& aAt, const std::set<PCB_TRACK*>& aOwn )
    {
        for( FOOTPRINT* fp : b.Footprints() )
        {
            for( PAD* p : fp->Pads() )
            {
                if( p->GetNetCode() == aNet && p->IsOnLayer( aLayer ) && p->HitTest( aAt ) )
                    return true;
            }
        }

        for( PCB_TRACK* t : b.Tracks() )
        {
            if( t->GetNetCode() == aNet && !aOwn.count( t ) && t->IsOnLayer( aLayer ) && t->HitTest( aAt, 1000 ) )
                return true;
        }

        return false;
    };

    // The 45 degree paths from aA to aB: diagonal first, or straight first
    auto doglegs = []( VECTOR2I aA, VECTOR2I aB )
    {
        VECTOR2I d = aB - aA;
        int      m = std::min( std::abs( d.x ), std::abs( d.y ) );
        VECTOR2I diag( d.x < 0 ? -m : m, d.y < 0 ? -m : m );

        if( m == 0 || std::abs( d.x ) == std::abs( d.y ) )
            return std::vector<std::vector<VECTOR2I>>{ { aA, aB } };

        return std::vector<std::vector<VECTOR2I>>{ { aA, aA + diag, aB }, { aA, aB - diag, aB } };
    };

    // The two ways from aA to aB along the axes, the corner cut at 45 degrees
    auto squared = []( VECTOR2I aA, VECTOR2I aB )
    {
        std::vector<std::vector<VECTOR2I>> paths;

        for( VECTOR2I k : { VECTOR2I( aB.x, aA.y ), VECTOR2I( aA.x, aB.y ) } )
        {
            auto cut = [&]( VECTOR2I aEnd )
            {
                return k + VECTOR2I( std::clamp( aEnd.x - k.x, -CHAMFER, CHAMFER ),
                                     std::clamp( aEnd.y - k.y, -CHAMFER, CHAMFER ) );
            };

            paths.push_back( { aA, cut( aA ), cut( aB ), aB } );
        }

        return paths;
    };

    // Under a crystal only its own nets and ground may run, and another net's thermal pad needs
    // room round it for the spokes: clearance alone allows both
    auto keepsOut = [&]( const SEG& seg, const PCB_TRACK& aLike, PCB_LAYER_ID aLayer )
    {
        int  net = aLike.GetNetCode();
        bool ground = NetRole( b, *aLike.GetNet() ) == NET_ROLE::GROUND;

        for( FOOTPRINT* fp : b.Footprints() )
        {
            if( !ground && IsCrystal( *fp )
                && std::none_of( fp->Pads().begin(), fp->Pads().end(),
                                 [&]( const PAD* p ) { return p->GetNetCode() == net; } )
                && SHAPE_RECT( fp->GetBoundingBox( false ) ).Collide( seg, aLike.GetWidth() / 2 ) )
                return false;

            for( PAD* p : fp->Pads() )
            {
                if( p->GetNetCode() == net || !p->IsOnLayer( aLayer ) )
                    continue;

                for( ZONE* z : b.Zones() )
                {
                    if( z->GetIsRuleArea() || z->GetNetCode() != p->GetNetCode() || !z->IsOnLayer( aLayer )
                        || ( z->GetPadConnection() != ZONE_CONNECTION::THERMAL
                             && z->GetPadConnection() != ZONE_CONNECTION::THT_THERMAL )
                        || !z->GetBoundingBox().Intersects( p->GetBoundingBox() ) )
                        continue;

                    int room = z->GetThermalReliefGap() + z->GetMinThickness() + aLike.GetWidth() / 2;

                    if( SHAPE_RECT( p->GetBoundingBox() ).Collide( seg, room ) )
                        return false;
                }
            }
        }

        return true;
    };

    // The net's connections still missing
    auto missing = [&]( int aNet )
    {
        b.GetConnectivity()->RecalculateRatsnest();
        RN_NET* rn = b.GetConnectivity()->GetRatsnestForNet( aNet );
        return rn ? rn->GetEdges().size() : size_t( 0 );
    };

    // The net's tracks and vias with an end joined to nothing
    auto loose = [&]( int aNet )
    {
        return std::count_if( b.Tracks().begin(), b.Tracks().end(),
                              [&]( PCB_TRACK* t ) {
                                  return t->GetNetCode() == aNet
                                         && b.GetConnectivity()->TestTrackEndpointDangling( t, false );
                              } );
    };

    // The tracks outside aOwn that a leg from aAt towards aTo meets at 90 degrees or tighter
    auto sharp = [&]( const std::vector<PCB_TRACK*>& aOwn, VECTOR2I aAt, VECTOR2I aTo, PCB_LAYER_ID aLayer )
    {
        return std::count_if( b.Tracks().begin(), b.Tracks().end(),
                              [&]( PCB_TRACK* t )
                              {
                                  if( t->Type() == PCB_VIA_T || t->GetNetCode() != aOwn.front()->GetNetCode()
                                      || t->GetLayer() != aLayer || ( t->GetStart() != aAt && t->GetEnd() != aAt )
                                      || std::find( aOwn.begin(), aOwn.end(), t ) != aOwn.end() )
                                      return false;

                                  VECTOR2D u( aTo - aAt );
                                  VECTOR2D v( ( t->GetStart() == aAt ? t->GetEnd() : t->GetStart() ) - aAt );
                                  return u.Dot( v ) > -0.1 * u.EuclideanNorm() * v.EuclideanNorm();
                              } );
    };

    std::set<BOARD_ITEM*> gone;

    // Replaces aOld by one of the doglegs if it is clear and better; with aSquare, by one of the
    // squared paths if it is clear
    auto tryPath = [&]( const std::vector<PCB_TRACK*>& aOld, const std::vector<PCB_TRACK*>& aVias,
                        VECTOR2I aA, VECTOR2I aB, PCB_LAYER_ID aLayer, bool aSquare = false )
    {
        double was = 0;

        for( PCB_TRACK* t : aOld )
            was += t->GetLength();

        for( const std::vector<VECTOR2I>& pts : aSquare ? squared( aA, aB ) : doglegs( aA, aB ) )
        {
            double now = 0;

            for( size_t i = 1; i < pts.size(); ++i )
                now += ( pts[i] - pts[i - 1] ).EuclideanNorm();

            if( !aSquare && aVias.empty() && !( now < was - 10000 || ( now < was + 1000 && pts.size() - 1 < aOld.size() ) ) )
                continue;

            if( !aVias.empty() && now > was + 100000 )
                continue;

            // No corner against the neighbouring tracks that the old path did not have
            auto worse = [&]( VECTOR2I aAt, VECTOR2I aTo )
            {
                if( !aVias.empty() ) // the tracks met a via here, so any corner is a new one
                    return sharp( aOld, aAt, aTo, aLayer ) > 0;

                for( PCB_TRACK* t : aOld )
                {
                    if( t->GetStart() == aAt || t->GetEnd() == aAt )
                    {
                        VECTOR2I was = t->GetStart() == aAt ? t->GetEnd() : t->GetStart();
                        return sharp( aOld, aAt, aTo, aLayer ) > sharp( aOld, aAt, was, aLayer );
                    }
                }

                return false;
            };

            if( worse( aA, pts[1] ) || worse( aB, pts[pts.size() - 2] ) )
                continue;

            bool out = true;

            for( size_t i = 1; i < pts.size(); ++i )
                out &= keepsOut( SEG( pts[i - 1], pts[i] ), *aOld.front(), aLayer );

            if( !out || aA == aB )
                continue;

            TRACK_REQUEST req;
            req.net = aOld.front()->GetNetname();
            req.layer = aLayer;
            req.widthMm = pcbIUScale.IUTomm( aOld.front()->GetWidth() );
            req.points = pts;
            req.snap45 = false; // already 45 degrees
            req.arcCorners = aEdits.arcCorners;

            BUILT                    made = BuildTrack( b, req );
            std::vector<BOARD_ITEM*> check;

            for( auto& t : made.items )
                check.push_back( t.get() );

            if( !clear( b, check ) )
                continue;

            int                     net = aOld.front()->GetNetCode();
            size_t                  before = missing( net );
            auto                    stubs = loose( net );
            std::vector<BOARD_ITEM*> old( aOld.begin(), aOld.end() );
            old.insert( old.end(), aVias.begin(), aVias.end() );

            for( BOARD_ITEM* item : old )
                aEdits.take( item );

            for( auto& t : made.items )
                aEdits.add( std::move( t ) );

            // Something joined the old copper part way along: put it all back
            if( missing( net ) > before || loose( net ) > stubs )
            {
                for( BOARD_ITEM* item : check )
                    aEdits.take( item );

                for( BOARD_ITEM* item : old )
                    aEdits.put( item );

                continue;
            }

            gone.insert( old.begin(), old.end() );
            return true;
        }

        return false;
    };

    // The run of eligible segments from aFirst's aFrom end, up to the next anchor
    auto walk = [&]( PCB_TRACK* aFirst, VECTOR2I aFrom, std::vector<PCB_TRACK*>& aSegs,
                     std::vector<VECTOR2I>& aPts )
    {
        std::set<PCB_TRACK*> own;
        aPts = { aFrom };

        for( PCB_TRACK* t = aFirst; t; )
        {
            aSegs.push_back( t );
            own.insert( t );
            VECTOR2I at = t->GetStart() == aPts.back() ? t->GetEnd() : t->GetStart();
            aPts.push_back( at );

            std::vector<PCB_TRACK*> next;
            bool                    other = false;

            for( PCB_TRACK* o : b.Tracks() )
            {
                if( o == t || o->GetNetCode() != t->GetNetCode() || !o->IsOnLayer( t->GetLayer() )
                    || !o->HitTest( at, 1000 ) )
                    continue;

                if( eligible( o ) && !own.count( o ) && o->GetWidth() == t->GetWidth()
                    && ( o->GetStart() == at || o->GetEnd() == at ) )
                    next.push_back( o );
                else
                    other = true;
            }

            own.insert( next.begin(), next.end() );
            t = next.size() == 1 && !other && !anchored( t->GetNetCode(), t->GetLayer(), at, own ) ? next.front()
                                                                                                : nullptr;
        }
    };

    // Passes over the tracks until one changes nothing; new tracks are looked at in the next
    for( bool again = true; again; )
    {
        again = false;

        for( PCB_TRACK* t : std::vector<PCB_TRACK*>( b.Tracks().begin(), b.Tracks().end() ) )
        {
            if( aEdits.expired() )
            {
                again = false;
                break;
            }

            if( gone.count( t ) || !eligible( t ) )
                continue;

            bool changed = false;

            // Start from an end that is an anchor
            for( VECTOR2I from : { t->GetStart(), t->GetEnd() } )
            {
                if( !anchored( t->GetNetCode(), t->GetLayer(), from, { t } ) )
                    continue;

                std::vector<PCB_TRACK*> segs;
                std::vector<VECTOR2I>   pts;
                walk( t, from, segs, pts );

                for( size_t i = 0; i + 2 <= segs.size() && !changed; ++i )
                {
                    for( size_t j = segs.size(); j >= i + 2 && !changed; --j )
                    {
                        std::vector<PCB_TRACK*> part( segs.begin() + i, segs.begin() + j );

                        changed = tryPath( part, {}, pts[i], pts[j], t->GetLayer() );
                    }
                }

                // A hop: this run goes via to via, and each via leads on only along one other layer
                auto viaAt = [&]( VECTOR2I aAt ) -> PCB_TRACK*
                {
                    for( PCB_TRACK* v : b.Tracks() )
                    {
                        if( v->Type() == PCB_VIA_T && v->GetNetCode() == t->GetNetCode() && v->GetPosition() == aAt
                            && aEdits.movable( v ) )
                            return v;
                    }

                    return nullptr;
                };

                PCB_TRACK* v1 = changed ? nullptr : viaAt( pts.front() );
                PCB_TRACK* v2 = changed ? nullptr : viaAt( pts.back() );

                if( v1 && v2 )
                {
                    std::set<PCB_LAYER_ID> outer;
                    int                    joins = 0;
                    bool                   padded = false;

                    // A wider net changes layer through two vias, joined by a stub on both layers:
                    // the second via and its stubs are part of the hop
                    std::vector<PCB_TRACK*> run = segs, vias = { v1, v2 };

                    for( PCB_TRACK* v : { v1, v2 } )
                    {
                        for( PCB_TRACK* s : b.Tracks() )
                        {
                            if( s->Type() == PCB_VIA_T || s->GetNetCode() != t->GetNetCode() )
                                continue;

                            if( s->GetStart() != v->GetPosition() && s->GetEnd() != v->GetPosition() )
                                continue;

                            VECTOR2I   far = s->GetStart() == v->GetPosition() ? s->GetEnd() : s->GetStart();
                            PCB_TRACK* twin = viaAt( far );

                            if( !twin || twin == v1 || twin == v2 || !aEdits.movable( s ) )
                                continue;

                            if( std::find( vias.begin(), vias.end(), twin ) == vias.end() )
                                vias.push_back( twin );

                            if( std::find( run.begin(), run.end(), s ) == run.end() )
                                run.push_back( s );
                        }
                    }

                    for( PCB_TRACK* o : b.Tracks() )
                    {
                        if( o->Type() != PCB_VIA_T && o->GetNetCode() == t->GetNetCode()
                            && o->GetLayer() != t->GetLayer()
                            && std::find( run.begin(), run.end(), o ) == run.end()
                            && ( o->HitTest( pts.front(), 1000 ) || o->HitTest( pts.back(), 1000 ) ) )
                        {
                            outer.insert( o->GetLayer() );
                            joins++;
                        }
                    }

                    for( FOOTPRINT* fp : b.Footprints() )
                    {
                        for( PAD* p : fp->Pads() )
                            padded |= p->GetNetCode() == t->GetNetCode()
                                      && ( p->HitTest( pts.front() ) || p->HitTest( pts.back() ) );
                    }

                    if( !padded && joins == 2 && outer.size() == 1 && !onPlane( *outer.begin() ) )
                        changed = tryPath( run, vias, pts.front(), pts.back(), *outer.begin() );
                }

                if( changed )
                    break;
            }

            again |= changed;
        }
    }

    // A long 45 degree run goes along the axes instead where there is room; crystal, RF and timed
    // nets stay direct
    for( PCB_TRACK* t : std::vector<PCB_TRACK*>( b.Tracks().begin(), b.Tracks().end() ) )
    {
        if( aEdits.expired() )
            break;

        if( gone.count( t ) || !eligible( t ) || t->GetLength() <= LONG_SLANT )
            continue;

        VECTOR2I                d = t->GetEnd() - t->GetStart();
        std::optional<NET_ROLE> role = NetRole( b, *t->GetNet() );

        if( std::abs( std::abs( d.x ) - std::abs( d.y ) ) > 10000 || role == NET_ROLE::CLOCK
            || role == NET_ROLE::RF || role == NET_ROLE::USB || role == NET_ROLE::SDIO || role == NET_ROLE::QSPI )
        {
            continue;
        }

        tryPath( { t }, {}, t->GetStart(), t->GetEnd(), t->GetLayer(), true );
    }

    // A long segment with a parallel segment of another net a few mm off slides across to run beside
    // it at clearance, its corners moving along the segments either side, so tracks run as buses
    constexpr int HUG_REACH = 6000000;
    constexpr int HUG_MIN = 2000000;
    constexpr int HUG_NEAR = 2500000; ///< a parallel track this close already makes a bus

    // The one segment of the net that ends at aAt on aLayer, if nothing else of the net is there
    auto sideAt = [&]( PCB_TRACK* aSeg, const VECTOR2I& aAt ) -> PCB_TRACK*
    {
        PCB_TRACK* found = nullptr;
        int        count = 0;

        for( PCB_TRACK* o : b.Tracks() )
        {
            if( o != aSeg && o->GetNetCode() == aSeg->GetNetCode() && o->HitTest( aAt, 1000 ) )
            {
                found = o;
                ++count;
            }
        }

        for( FOOTPRINT* fp : b.Footprints() )
        {
            for( PAD* p : fp->Pads() )
                count += p->GetNetCode() == aSeg->GetNetCode() && p->HitTest( aAt );
        }

        if( count != 1 || !found || gone.count( found ) || !eligible( found ) || found->GetLayer() != aSeg->GetLayer()
            || ( found->GetStart() != aAt && found->GetEnd() != aAt ) )
        {
            return nullptr;
        }

        return found;
    };

    // Where the line from aFar through aCorner meets the line through aOn along aDir
    auto meet = []( const VECTOR2I& aFar, const VECTOR2I& aCorner, const VECTOR2D& aOn, const VECTOR2D& aDir )
            -> std::optional<VECTOR2I>
    {
        VECTOR2D d = VECTOR2D( aCorner - aFar );
        double   cross = d.x * aDir.y - d.y * aDir.x;

        if( std::abs( cross ) < 1e-6 * d.EuclideanNorm() )
            return std::nullopt;

        double s = ( ( aOn.x - aFar.x ) * aDir.y - ( aOn.y - aFar.y ) * aDir.x ) / cross;

        if( s * d.EuclideanNorm() < 100000 ) // the side segment would vanish or turn back
            return std::nullopt;

        return VECTOR2I( aFar ) + KiROUND( d * s );
    };

    for( PCB_TRACK* t : std::vector<PCB_TRACK*>( b.Tracks().begin(), b.Tracks().end() ) )
    {
        if( aEdits.expired() )
            break;

        if( gone.count( t ) || !eligible( t ) || t->Type() != PCB_TRACE_T || t->GetLength() == 0 )
            continue;

        std::optional<NET_ROLE> role = NetRole( b, *t->GetNet() );

        if( role == NET_ROLE::CLOCK || role == NET_ROLE::RF || role == NET_ROLE::USB || role == NET_ROLE::SDIO
            || role == NET_ROLE::QSPI )
        {
            continue;
        }

        // The straight run t is part of, which may be split in pieces, and the segment either side of it
        std::vector<PCB_TRACK*> run = { t };
        VECTOR2I                ends[2] = { t->GetStart(), t->GetEnd() };
        PCB_TRACK*              sides[2] = { nullptr, nullptr };
        VECTOR2D                dir = VECTOR2D( t->GetEnd() - t->GetStart() ) / t->GetLength();

        for( int e : { 0, 1 } )
        {
            PCB_TRACK* last = t;

            while( PCB_TRACK* s = sideAt( last, ends[e] ) )
            {
                VECTOR2I far = s->GetStart() == ends[e] ? s->GetEnd() : s->GetStart();
                VECTOR2D d = VECTOR2D( far - ends[e] );

                if( s->Type() != PCB_TRACE_T || std::abs( d.x * dir.y - d.y * dir.x ) > 1000
                    || std::find( run.begin(), run.end(), s ) != run.end() )
                {
                    sides[e] = s;
                    break;
                }

                run.push_back( s );
                ends[e] = far;
                last = s;
            }
        }

        PCB_TRACK* sideA = sides[0];
        PCB_TRACK* sideB = sides[1];
        double     len = ( ends[1] - ends[0] ).EuclideanNorm();

        if( ( !sideA && !sideB ) || ( sideA && sideA == sideB ) || std::find( run.begin(), run.end(), sideA ) != run.end()
            || std::find( run.begin(), run.end(), sideB ) != run.end() || len < HUG_MIN )
        {
            continue;
        }
        VECTOR2D normal( -dir.y, dir.x );
        double   shift = 0;
        double   best = HUG_REACH + 1;
        bool     hugged = false;

        for( PCB_TRACK* o : b.Tracks() )
        {
            if( o->Type() != PCB_TRACE_T || o->GetNetCode() == t->GetNetCode() || o->GetLayer() != t->GetLayer()
                || o->GetLength() == 0 )
            {
                continue;
            }

            VECTOR2D od = VECTOR2D( o->GetEnd() - o->GetStart() ) / o->GetLength();

            if( std::abs( dir.x * od.y - dir.y * od.x ) > 0.01 )
                continue;

            VECTOR2D rel = VECTOR2D( o->GetStart() - ends[0] );
            double   offset = rel.Dot( normal );
            double   s0 = rel.Dot( dir ), s1 = VECTOR2D( o->GetEnd() - ends[0] ).Dot( dir );

            if( std::min( std::max( s0, s1 ), len ) - std::max( std::min( s0, s1 ), 0.0 ) < len / 2 )
                continue;

            double want = ( t->GetWidth() + o->GetWidth() ) / 2.0
                          + std::max( t->GetOwnClearance( t->GetLayer() ), o->GetOwnClearance( t->GetLayer() ) ) + 10000;

            hugged |= std::abs( offset ) <= HUG_NEAR;

            if( std::abs( offset ) > want + 100000 && std::abs( offset ) < best )
            {
                best = std::abs( offset );
                shift = ( offset > 0 ? 1 : -1 ) * ( best - want );
            }
        }

        // Already beside a track of its bus: sliding to a farther one would only leave it
        if( shift == 0 || hugged )
            continue;

        VECTOR2I farA = !sideA ? ends[0] : sideA->GetStart() == ends[0] ? sideA->GetEnd() : sideA->GetStart();
        VECTOR2I farB = !sideB ? ends[1] : sideB->GetStart() == ends[1] ? sideB->GetEnd() : sideB->GetStart();
        double   was = ( sideA ? sideA->GetLength() : 0 ) + len + ( sideB ? sideB->GetLength() : 0 );

        // A side segment heading the way of the slide shortens as the corner runs down it: the slide
        // stops before it is gone
        double room = std::abs( shift );

        for( const auto& [far, corner] : { std::pair( farA, ends[0] ), std::pair( farB, ends[1] ) } )
        {
            VECTOR2D d = VECTOR2D( corner - far );
            double   across = d.Dot( normal );

            if( far != corner && across * shift < 0 )
                room = std::min( room, std::abs( across ) * ( 1 - 100000 / d.EuclideanNorm() ) - 1000 );
        }

        // The full slide first, then shorter ones that stop short of something in between; a slide
        // that leaves it out of reach of the neighbour is no use
        for( double step : { 0.0, 250000.0, 500000.0 } )
        {
            double by = ( shift > 0 ? 1 : -1 ) * ( std::min( std::abs( shift ), room ) - step );

            if( by * shift <= 0 || best - std::abs( by ) > HUG_NEAR )
                break;

            VECTOR2D                on = VECTOR2D( ends[0] ) + normal * by;
            // An end with no side segment to run along (a via, a pad, a junction) stays put, and the run
            // leaves it at 45 degrees
            VECTOR2D                jog = normal * by + dir * std::abs( by );
            std::optional<VECTOR2I> c0 = sideA ? meet( farA, ends[0], on, dir )
                                               : std::optional<VECTOR2I>( ends[0] + VECTOR2I( KiROUND( jog ) ) );
            std::optional<VECTOR2I> c1 =
                    sideB ? meet( farB, ends[1], on, dir )
                          : std::optional<VECTOR2I>( ends[1] + VECTOR2I( KiROUND( normal * by - dir * std::abs( by ) ) ) );

            if( !c0 || !c1 || VECTOR2D( *c1 - *c0 ).Dot( dir ) < 100000 )
                continue;

            std::vector<VECTOR2I> pts = { farA, *c0, *c1, farB };
            double                now = 0;

            for( size_t i = 1; i < pts.size(); ++i )
                now += ( pts[i] - pts[i - 1] ).EuclideanNorm();

            if( now > was + 2 * std::abs( by ) )
                continue;

            bool out = true;

            for( size_t i = 1; i < pts.size(); ++i )
                out &= keepsOut( SEG( pts[i - 1], pts[i] ), *t, t->GetLayer() );

            if( !out )
                continue;

            TRACK_REQUEST req;
            req.net = t->GetNetname();
            req.layer = t->GetLayer();
            req.widthMm = pcbIUScale.IUTomm( t->GetWidth() );
            req.points = pts;
            req.snap45 = false;
            req.arcCorners = aEdits.arcCorners;

            BUILT                    built = BuildTrack( b, req );
            std::vector<BOARD_ITEM*> check;

            for( auto& m : built.items )
                check.push_back( m.get() );

            if( !clear( b, check ) )
                continue;

            int                      net = t->GetNetCode();
            size_t                   before = missing( net );
            auto                     stubs = loose( net );
            std::vector<BOARD_ITEM*> old( run.begin(), run.end() );

            if( sideA )
                old.push_back( sideA );

            if( sideB )
                old.push_back( sideB );

            for( BOARD_ITEM* item : old )
                aEdits.take( item );

            for( auto& m : built.items )
                aEdits.add( std::move( m ) );

            if( missing( net ) > before || loose( net ) > stubs )
            {
                for( BOARD_ITEM* item : check )
                    aEdits.take( item );

                for( BOARD_ITEM* item : old )
                    aEdits.put( item );

                continue;
            }

            gone.insert( old.begin(), old.end() );
            break;
        }
    }

    // A via with a neighbour of another net in reach slides onto a 0, 45 or 90 degree line from it,
    // the tracks into it re-laid, so vias stand in rows
    constexpr int VIA_REACH = 2500000;
    constexpr int VIA_SLIDE = 1500000;

    auto onLine = []( VECTOR2I aA, VECTOR2I aB )
    {
        double deg = std::fmod( std::atan2( double( aB.y - aA.y ), double( aB.x - aA.x ) ) * 180 / M_PI + 360, 45 );
        return std::min( deg, 45 - deg ) < 1;
    };

    // Rows are of signal vias: a supply via is a stitch to its plane, not part of a bus
    std::set<int> supplies;

    for( NETINFO_ITEM* net : b.GetNetInfo() )
    {
        std::optional<NET_ROLE> role = NetRole( b, *net );

        if( role == NET_ROLE::POWER || role == NET_ROLE::GROUND )
            supplies.insert( net->GetNetCode() );
    }

    auto supply = [&]( PCB_TRACK* aVia ) { return supplies.count( aVia->GetNetCode() ) > 0; };

    for( PCB_TRACK* v : std::vector<PCB_TRACK*>( b.Tracks().begin(), b.Tracks().end() ) )
    {
        if( aEdits.expired() )
            break;

        if( v->Type() != PCB_VIA_T || gone.count( v ) || !aEdits.movable( v ) || supply( v ) )
            continue;

        VECTOR2I                at = v->GetPosition();
        std::vector<PCB_TRACK*> own;
        std::vector<VECTOR2I>   near;
        bool                    free = true;
        bool                    lined = false;

        for( PCB_TRACK* o : b.Tracks() )
        {
            if( o == v )
                continue;

            if( o->Type() == PCB_VIA_T && o->GetNetCode() != v->GetNetCode()
                && ( o->GetPosition() - at ).EuclideanNorm() <= VIA_REACH && !supply( o ) )
            {
                near.push_back( o->GetPosition() );
                lined |= onLine( at, o->GetPosition() );
            }

            if( o->GetNetCode() != v->GetNetCode() || !o->HitTest( at, 1000 ) )
                continue;

            if( o->Type() == PCB_TRACE_T && ( o->GetStart() == at || o->GetEnd() == at ) && eligible( o ) )
                own.push_back( o );
            else
                free = false;
        }

        for( FOOTPRINT* fp : b.Footprints() )
        {
            for( PAD* p : fp->Pads() )
                free &= p->GetNetCode() != v->GetNetCode() || !p->HitTest( at );
        }

        if( lined || !free || own.size() < 2 || near.empty() )
            continue;

        // Points on a line through a neighbour, nearest the via first: the foot on the line and a
        // few steps along it, since the foot often lands on the neighbour or a track between
        std::vector<VECTOR2I> spots;
        int pitch = static_cast<PCB_VIA*>( v )->GetWidth( PADSTACK::ALL_LAYERS ) + b.GetDesignSettings().m_MinClearance;

        for( const VECTOR2I& w : near )
        {
            VECTOR2D d = VECTOR2D( at - w );

            for( VECTOR2D axis : { VECTOR2D( 1, 0 ), VECTOR2D( 0, 1 ), VECTOR2D( 1, 1 ), VECTOR2D( 1, -1 ) } )
            {
                VECTOR2D foot = axis * ( d.Dot( axis ) / axis.Dot( axis ) );
                VECTOR2D unit = axis / axis.EuclideanNorm();

                for( double step : { 0.0, 250000.0, -250000.0, 500000.0, -500000.0, 750000.0, -750000.0, 1000000.0, -1000000.0 } )
                {
                    VECTOR2I p = w + KiROUND( foot + unit * step );
                    int      slide = ( p - at ).EuclideanNorm();
                    int      gap = ( p - w ).EuclideanNorm();

                    if( slide > 0 && slide <= VIA_SLIDE && gap >= pitch && gap <= VIA_REACH )
                        spots.push_back( p );
                }
            }
        }

        std::sort( spots.begin(), spots.end(), [&]( const VECTOR2I& a, const VECTOR2I& b2 )
                   { return ( a - at ).SquaredEuclideanNorm() < ( b2 - at ).SquaredEuclideanNorm(); } );

        PCB_VIA* via = static_cast<PCB_VIA*>( v );

        for( const VECTOR2I& p : spots )
        {
            if( aEdits.expired() )
                break;

            BUILT hole = BuildVia( b, v->GetNetname(), p, via->TopLayer(), via->BottomLayer(),
                                   pcbIUScale.IUTomm( via->GetWidth( PADSTACK::ALL_LAYERS ) ),
                                   pcbIUScale.IUTomm( via->GetDrillValue() ) );

            // A spot the via itself does not fit is not worth laying tracks to; its old hole is
            // leaving, so a hit on it does not count
            std::vector<UNCHECKED> unchecked;
            std::vector<DRC_HIT>   hits = CheckItems( b, { hole.items[0].get() }, unchecked );

            if( std::any_of( hits.begin(), hits.end(), [&]( const DRC_HIT& h )
                             { return !h.kind.EndsWith( wxS( "_margin" ) )
                                      && std::find( h.items.begin(), h.items.end(), v->m_Uuid ) == h.items.end(); } ) )
                continue;

            std::vector<std::unique_ptr<BOARD_CONNECTED_ITEM>> made;
            double                                             was = 0, now = 0;
            bool                                               ok = true;

            for( PCB_TRACK* t : own )
            {
                VECTOR2I far = t->GetStart() == at ? t->GetEnd() : t->GetStart();
                was += t->GetLength();
                ok &= far != p;

                bool laid = false;

                for( const std::vector<VECTOR2I>& pts : ok ? doglegs( far, p ) : std::vector<std::vector<VECTOR2I>>() )
                {
                    bool out = true;

                    for( size_t i = 1; i < pts.size(); ++i )
                    {
                        out &= keepsOut( SEG( pts[i - 1], pts[i] ), *t, t->GetLayer() );
                        out &= ( pts[i] - pts[i - 1] ).EuclideanNorm() > 100000; // no stub under 0.1 mm
                    }

                    if( !out )
                        continue;

                    TRACK_REQUEST req;
                    req.net = t->GetNetname();
                    req.layer = t->GetLayer();
                    req.widthMm = pcbIUScale.IUTomm( t->GetWidth() );
                    req.points = pts;
                    req.snap45 = false;
                    req.arcCorners = aEdits.arcCorners;

                    BUILT                    built = BuildTrack( b, req );
                    std::vector<BOARD_ITEM*> check;

                    for( auto& m : built.items )
                        check.push_back( m.get() );

                    if( !clear( b, check ) )
                        continue;

                    for( size_t i = 1; i < pts.size(); ++i )
                        now += ( pts[i] - pts[i - 1] ).EuclideanNorm();

                    for( auto& m : built.items )
                        made.push_back( std::move( m ) );

                    laid = true;
                    break;
                }

                ok &= laid;

                if( !ok )
                    break;
            }

            if( !ok || now > was + 1000000 )
                continue;

            std::vector<BOARD_ITEM*> check;

            for( auto& m : hole.items )
                check.push_back( m.get() );

            for( auto& m : made )
                check.push_back( m.get() );

            int                      net = v->GetNetCode();
            size_t                   before = missing( net );
            auto                     stubs = loose( net );
            std::vector<BOARD_ITEM*> old( own.begin(), own.end() );
            old.push_back( v );

            for( BOARD_ITEM* item : old )
                aEdits.take( item );

            for( auto& m : hole.items )
                aEdits.add( std::move( m ) );

            for( auto& m : made )
                aEdits.add( std::move( m ) );

            // The old via is off the board for this check: a short slide would hit its own hole
            if( !clear( b, check ) || missing( net ) > before || loose( net ) > stubs )
            {
                for( BOARD_ITEM* item : check )
                    aEdits.take( item );

                for( BOARD_ITEM* item : old )
                    aEdits.put( item );

                continue;
            }

            gone.insert( old.begin(), old.end() );
            break;
        }
    }

    b.BuildConnectivity();
}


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

                        // A near-parallel neighbour meets the shifted line far off the board
                        if( std::abs( hit.x ) > 1e9 || std::abs( hit.y ) > 1e9 )
                            return false;

                        to =VECTOR2I( KiROUND( hit.x ), KiROUND( hit.y ) );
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
    bool                      planeLayers = aArgs.value( "use_plane_layers", false );

    if( mode != "from_scratch" && mode != "complete" && mode != "improve" )
        throw TOOL_ERROR( "route_board: mode is from_scratch, complete or improve" );

    if( aArgs.contains( "arc_corners" ) )
        arcs = aArgs["arc_corners"].get<bool>();

    for( const json& n : aArgs.value( "keep", json::array() ) )
        keep.insert( wxString::FromUTF8( n.get<std::string>() ) );

    // PCBUDDY_LAB_STEPS_PER_S=<n>, a lab switch: the clock counts search steps, n to the second,
    // instead of wall time, so a run gives the same board whatever else loads the machine
    const char* labSteps = std::getenv( "PCBUDDY_LAB_STEPS_PER_S" );
    double      stepsPerS = labSteps ? atof( labSteps ) : 0;
    size_t      steps0 = SearchSteps();

    auto elapsed = [&]()
    {
        return stepsPerS > 0 ? ( SearchSteps() - steps0 ) / stepsPerS
                             : std::chrono::duration<double>( CLOCK::now() - start ).count();
    };
    auto paired = [&]( NETINFO_ITEM* aNet ) { return partnerOf( b, *aNet ) != nullptr; };
    auto kept = [&]( NETINFO_ITEM* aNet ) { return keep.count( aNet->GetNetname() ) || paired( aNet ); };

    // A net with a copper zone is joined by its pour, filled or not; tracks would only waste copper
    std::set<int> poured;

    // Copper this call may take up: unlocked tracks and vias of nets not kept; crystal and RF
    // feeds stay, as they were laid first for being short and direct, and so do plane vias
    auto rippable = [&]( PCB_TRACK* aTrack )
    {
        if( aTrack->IsLocked() || aTrack->GetNetCode() <= 0 || kept( aTrack->GetNet() )
            || poured.count( aTrack->GetNetCode() ) )
            return false;

        std::optional<NET_ROLE> role = NetRole( b, *aTrack->GetNet() );
        return role != NET_ROLE::CLOCK && role != NET_ROLE::RF;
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

    // Starting over takes up crystal, RF and plane copper too: what an earlier run left of them
    // would otherwise stay, and new routes would join onto it
    if( mode == "from_scratch" )
    {
        for( PCB_TRACK* t : tracksOf( -1, false ) )
        {
            if( !t->IsLocked() && t->GetNetCode() > 0 && !kept( t->GetNet() ) )
                scratch.Take( t );
        }

        // A big local pour's saved fill dates from the old tracks: the pads it seems to join may be cut
        // apart by the new ones, so they are routed as if the pour were not there. Small pours keep
        // theirs: unfilling those cost AkiraConsole 3 more open connections
        for( ZONE* zone : b.Zones() )
        {
            BOX2I box = zone->GetBoundingBox();

            if( IsLocalPour( b, *zone ) && double( box.GetWidth() ) * box.GetHeight() > 250.0 * pcbIUScale.IU_PER_MM * pcbIUScale.IU_PER_MM )
                zone->UnFill();
        }

        b.BuildConnectivity();
    }

    b.GetConnectivity()->RecalculateRatsnest();

    // Where each net's planned lanes run: the bundles of nets that travel together, spread side by side
    std::map<int, std::vector<std::vector<SEG>>> plannedLanes;

    int lanesPlaced = 0, lanesFallback = 0;
    std::set<int> planeNetCodes; ///< nets the caller pours: a plane joins them

    for( const json& n : aArgs.value( "plane_nets", json::array() ) )
    {
        if( NETINFO_ITEM* net = b.FindNet( wxString::FromUTF8( n.get<std::string>() ) ) )
            planeNetCodes.insert( net->GetNetCode() );
    }

    // Ground is left to a pour, so no lane is laid for it
    if( !aArgs.value( "route_ground", false ) )
    {
        for( NETINFO_ITEM* net : b.GetNetInfo() )
        {
            if( net->GetNetCode() > 0 && NetRole( b, *net ) == NET_ROLE::GROUND )
                planeNetCodes.insert( net->GetNetCode() );
        }
    }

    if( aArgs.value( "plan_lanes", false ) || aArgs.value( "place_lanes", true ) )
    {
        TOPO_MESH           mesh( b );
        // Ribbons of a few nets, their pins close at both ends or fanning out at one: wider
        // ribbons are laid badly or not at all, and choke later nets
        std::vector<BUNDLE> bundles = FindBundles( b, RIBBON_REACH, LANE_MIN, 1, RIBBON_NETS, FAN_REACH );
        int                 clearance = b.GetDesignSettings().m_MinClearance;
        auto                plans = PlanBundles( mesh, bundles, clearance, b.GetDesignSettings().GetCurrentViaSize() );
        bool                place = aArgs.value( "place_lanes", true );

        auto pitchFor = [&]( const TOPO_PLAN& aPlan )
        {
            int track = b.GetDesignSettings().m_NetSettings->GetDefaultNetclass()->GetTrackWidth();

            // Lanes that swap by a via are spaced for it: the via and the track beside it need their clearance
            if( !aPlan.vias.empty() )
                return std::max( track + clearance, b.GetDesignSettings().GetCurrentViaSize() / 2 + clearance + track / 2 );

            return track + clearance;
        };

        // A ribbon that finds no way through, or none its lanes fit, loses its last net and is planned
        // again: two nets pass where three do not, and one where two do not
        for( size_t round = 1; round < RIBBON_NETS; ++round )
        {
            std::vector<BUNDLE> split;

            for( size_t i = 0; i < bundles.size(); ++i )
            {
                const BUNDLE& bundle = bundles[i];
                size_t        cut = bundle.nets.size() - 1;

                if( cut == 0 || BuildLanes( mesh, plans[i], bundle, pitchFor( plans[i] ) ).size() == bundle.nets.size() )
                {
                    split.push_back( bundle );
                    continue;
                }

                for( auto [lo, hi] : { std::pair<size_t, size_t>( 0, cut ), std::pair<size_t, size_t>( cut, cut + 1 ) } )
                {
                    BUNDLE part;

                    for( size_t k = lo; k < hi; ++k )
                    {
                        part.nets.push_back( bundle.nets[k] );
                        part.from.push_back( bundle.from[k] );
                        part.to.push_back( bundle.to[k] );
                        part.width.push_back( bundle.width[k] );
                    }

                    split.push_back( part );
                }
            }

            if( split.size() == bundles.size() )
                break;

            bundles = std::move( split );
            plans = PlanBundles( mesh, bundles, clearance, b.GetDesignSettings().GetCurrentViaSize() );
        }

        for( size_t i = 0; i < bundles.size(); ++i )
        {
            int                   pitch = pitchFor( plans[i] );
            std::vector<VECTOR2I> viaPts;
            auto                  lanes = BuildLanes( mesh, plans[i], bundles[i], pitch, &viaPts );

            // A lane far longer than its pins are apart wanders round obstacles: its nets are routed like any other
            const double detour = bundles[i].nets.size() > 1 ? RIBBON_DETOUR : NET_DETOUR;

            for( const auto& [net, list] : lanes )
            {
                for( const std::vector<SEG>& line : list )
                {
                    double length = 0;

                    for( const SEG& s : line )
                        length += s.Length();

                    if( !line.empty() && length > detour * ( line.back().B - line.front().A ).EuclideanNorm() + DETOUR_SLACK )
                    {
                        lanes.clear();
                        break;
                    }
                }

                if( lanes.empty() )
                    break;
            }

            // A net whose lane is not laid is routed along it
            for( auto& [net, list] : lanes )
                plannedLanes[net].insert( plannedLanes[net].end(), list.begin(), list.end() );

            if( !place )
                continue;

            // The lanes become tracks only when the whole plan stays on one layer (a bundle that has to
            // swap two nets is laid as far as its lanes stay clear); the pins at both
            // ends must have copper there. A lane whose tracks break a clearance is not laid: its net
            // is routed like any other.
            // A net alone may change layer where its plan does
            bool viaPlan = bundles[i].nets.size() == 1 && !plans[i].changes.empty();
            bool oneLayer = !plans[i].steps.empty();

            for( const auto& s : plans[i].steps )
                oneLayer &= viaPlan || s.layer == plans[i].steps.front().layer;

            bool         early = viaPlan && plans[i].changeAt.front() == 0;
            PCB_LAYER_ID layer = oneLayer ? mesh.LayerId( early ? plans[i].changes.front().fromLayer : plans[i].steps.front().layer ) : UNDEFINED_LAYER;
            PCB_LAYER_ID endLayer = viaPlan ? mesh.LayerId( plans[i].changes.back().toLayer ) : layer;

            auto padAt = [&]( int aNet, const VECTOR2I& aAt, PCB_LAYER_ID aLayer )
            {
                for( PAD* pad : b.GetPads() )
                {
                    if( pad->GetNetCode() == aNet && pad->GetPosition() == aAt && pad->IsOnLayer( aLayer ) )
                        return true;
                }

                return false;
            };

            // A bundle that swaps nets keeps the nets that would cross on the other layer between its
            // two ends: its nets in start order carry their finish place, and two runs each rising in it
            // cross nobody on their own layer
            std::set<int> hopped;
            PCB_LAYER_ID  otherLayer = UNDEFINED_LAYER;

            if( oneLayer && !plans[i].vias.empty() )
            {
                const std::vector<int>& finishOrder = plans[i].vias.front().nets;
                std::vector<int>        tails[2];
                bool                    possible = true;

                for( int net : plans[i].steps.front().nets )
                {
                    int place = int( std::find( finishOrder.begin(), finishOrder.end(), net ) - finishOrder.begin() );
                    int run = !tails[0].empty() && place < tails[0].back() ? 1 : 0;

                    if( run == 1 && !tails[1].empty() && place < tails[1].back() )
                        possible = false;

                    tails[run].push_back( place );

                    if( run == 1 )
                        hopped.insert( net );
                }

                otherLayer = mesh.LayerId( plans[i].vias.front().toLayer );

                if( !possible || otherLayer == layer )
                    hopped.clear();
            }

            std::vector<BOARD_ITEM*> bundleItems;
            int                      bundleFallback = 0;
            int                      bundlePlaced = 0;

            for( size_t k = 0; k < bundles[i].nets.size(); ++k )
            {
                int  net = bundles[i].nets[k];
                auto at = lanes.find( net );

                if( at == lanes.end() || planeNetCodes.count( net ) )
                    continue;

                if( !oneLayer || !padAt( net, bundles[i].from[k], layer ) || !padAt( net, bundles[i].to[k], endLayer ) )
                {
                    ++lanesFallback;
                    continue;
                }

                for( const std::vector<SEG>& lane : at->second )
                {
                    std::vector<VECTOR2I> pts = { lane.front().A };

                    for( const SEG& s : lane )
                        pts.push_back( s.B );

                    // Lay the lane, and while it breaks a clearance or touches a pad, move the bend nearest
                    // the break away from it (or add a bend there) and look again
                    bool                     hasHop = hopped.count( net ) && pts.size() >= 6;
                    VECTOR2I                 hopIn = hasHop ? pts[2] : VECTOR2I();
                    VECTOR2I                 hopOut = hasHop ? pts[pts.size() - 3] : VECTOR2I();
                    bool                     laid = false;
                    std::vector<BOARD_ITEM*> items;

                    for( int pass = 0; pass < 24 && !laid; ++pass )
                    {
                        items.clear();
                        Octilinear( pts );

                        // A hopping net changes layer at the ends of its two stubs and runs between there
                        bool     hop = hasHop;
                        bool     inside = false;

                        if( hop )
                        {
                            for( const VECTOR2I& at : { hopIn, hopOut } )
                            {
                                auto via = std::make_unique<PCB_VIA>( &b );

                                via->SetPosition( at );
                                via->SetViaType( VIATYPE::THROUGH );
                                via->SetLayerPair( F_Cu, B_Cu );
                                via->SetWidth( PADSTACK::ALL_LAYERS, b.GetDesignSettings().GetCurrentViaSize() );
                                via->SetDrill( b.GetDesignSettings().GetCurrentViaDrill() );
                                via->SetNetCode( net );
                                items.push_back( via.get() );
                                scratch.Add( std::move( via ) );
                            }
                        }

                        PCB_LAYER_ID current = layer;

                        for( const VECTOR2I& at : viaPts )
                        {
                            if( !viaPlan )
                                break;

                            auto via = std::make_unique<PCB_VIA>( &b );

                            via->SetPosition( at );
                            via->SetViaType( VIATYPE::THROUGH );
                            via->SetLayerPair( F_Cu, B_Cu );
                            via->SetWidth( PADSTACK::ALL_LAYERS, b.GetDesignSettings().GetCurrentViaSize() );
                            via->SetDrill( b.GetDesignSettings().GetCurrentViaDrill() );
                            via->SetNetCode( net );
                            items.push_back( via.get() );
                            scratch.Add( std::move( via ) );
                        }

                        for( size_t v = 0; v + 1 < pts.size(); ++v )
                        {
                            auto t = std::make_unique<PCB_TRACK>( &b );

                            inside |= hop && pts[v] == hopIn;
                            t->SetStart( pts[v] );
                            t->SetEnd( pts[v + 1] );
                            t->SetWidth( bundles[i].width[k] );
                            t->SetLayer( viaPlan ? current : inside ? otherLayer : layer );
                            auto crossed = std::find( viaPts.begin(), viaPts.end(), pts[v + 1] );

                            if( viaPlan && crossed != viaPts.end() )
                                current = mesh.LayerId( plans[i].changes[crossed - viaPts.begin()].toLayer );

                            inside &= !( hop && pts[v + 1] == hopOut );
                            t->SetNetCode( net );
                            items.push_back( t.get() );
                            scratch.Add( std::move( t ) );
                        }

                        std::vector<UNCHECKED> unchecked;
                        const DRC_HIT*         hit = nullptr;
                        std::vector<DRC_HIT>   hits = CheckItems( b, items, unchecked );

                        for( const DRC_HIT& h : hits )
                        {
                            if( !h.kind.EndsWith( wxS( "_margin" ) ) )
                            {
                                hit = &h;
                                break;
                            }
                        }

                        if( !hit )
                        {
                            laid = true;
                            break;
                        }

                        for( BOARD_ITEM* item : items )
                            scratch.Take( item );

                        items.clear();

                        // A lane across another net's track is not for a nudge to fix
                        if( hit->kind == wxS( "crossing" ) )
                            break;

                        double best = std::numeric_limits<double>::max();
                        size_t seg = 0;

                        for( size_t v = 0; v + 1 < pts.size(); ++v )
                        {
                            double d = ( SEG( pts[v], pts[v + 1] ).NearestPoint( hit->at ) - hit->at ).EuclideanNorm();

                            if( d < best )
                            {
                                best = d;
                                seg = v;
                            }
                        }

                        VECTOR2I q = SEG( pts[seg], pts[seg + 1] ).NearestPoint( hit->at );
                        VECTOR2D away( q - hit->at );

                        if( away.EuclideanNorm() < 1 )
                        {
                            VECTOR2D d( pts[seg + 1] - pts[seg] );

                            away = VECTOR2D( -d.y, d.x );
                        }

                        away = away.Resize( 1.0 );

                        // Along one of the eight ways a track runs, so the lane stays at multiples of 45 degrees
                        double turn = std::round( std::atan2( away.y, away.x ) / ( M_PI / 4 ) ) * ( M_PI / 4 );

                        away = VECTOR2D( std::cos( turn ), std::sin( turn ) );

                        int amount = std::min( 400000, 3 * std::max( hit->required - hit->actual, 0 ) + 50000 );

                        // The nearest bend takes the move when it is close; the pins at the ends stay put
                        size_t at = seg;
                        bool   bend = false;

                        for( size_t v : { seg, seg + 1 } )
                        {
                            if( v > 0 && v + 1 < pts.size() && !( hasHop && ( pts[v] == hopIn || pts[v] == hopOut ) )
                                && ( pts[v] - q ).EuclideanNorm() < 500000
                                && ( !bend || ( pts[v] - q ).EuclideanNorm() < ( pts[at] - q ).EuclideanNorm() ) )
                            {
                                at = v;
                                bend = true;
                            }
                        }

                        if( !bend )
                        {
                            pts.insert( pts.begin() + seg + 1, q );
                            at = seg + 1;
                        }

                        // The top of a pad's exit stub slides along the stub: moved sideways it would leave
                        // the pad's column for its neighbour's
                        if( bend && ( at == 1 || at + 2 == pts.size() ) )
                        {
                            VECTOR2I pin = at == 1 ? pts.front() : pts.back();
                            VECTOR2D axis( pts[at] - pin );

                            if( ( axis.x == 0 || axis.y == 0 ) && axis.EuclideanNorm() > 0 )
                            {
                                axis = axis.Resize( 1.0 );
                                away = axis * away.Dot( axis );
                            }
                        }

                        auto movedVia = std::find( viaPts.begin(), viaPts.end(), pts[at] );

                        pts[at] += VECTOR2I( away * amount );

                        if( viaPlan && movedVia != viaPts.end() )
                            *movedVia = pts[at];
                    }

                    if( laid )
                    {
                        bundleItems.insert( bundleItems.end(), items.begin(), items.end() );
                        ++bundlePlaced;
                        ++lanesPlaced;
                    }
                    else
                    {
                        for( BOARD_ITEM* item : items )
                            scratch.Take( item );

                        ++lanesFallback;
                        ++bundleFallback;
                    }
                }
            }

            // A ribbon with a lane missing leaves the net that fell back no way in: all or none
            if( bundleFallback && bundlePlaced )
            {
                for( BOARD_ITEM* item : bundleItems )
                    scratch.Take( item );

                lanesPlaced -= bundlePlaced;
                lanesFallback += bundlePlaced;
            }
        }

        if( lanesPlaced )
            b.BuildConnectivity();
    }

    // The nets to route: power and ground first, then the shortest; pairs are left to route_diff_pair
    std::vector<NETINFO_ITEM*> nets;
    std::map<int, double>      length;
    std::map<int, int>         wanted; ///< connections of each net if nothing were routed
    json                       skipped = json::array();
    json                       planeNets = json::array();

    // route_net on a poured net: that net's plane vias only, every other net left as it is
    wxString only = wxString::FromUTF8( aArgs.value( "only_plane_net", "" ) );
    json     unreached = json::array();

    for( ZONE* zone : b.Zones() )
    {
        if( !zone->GetIsRuleArea() && !IsLocalPour( b, *zone ) && zone->GetNetCode() > 0
            && ( only.empty() || zone->GetNetname() == only ) )
            poured.insert( zone->GetNetCode() );
    }

    // Nets the caller will pour later count as poured now
    for( const json& n : aArgs.value( "plane_nets", json::array() ) )
    {
        if( NETINFO_ITEM* net = b.FindNet( wxString::FromUTF8( n.get<std::string>() ) ) )
            poured.insert( net->GetNetCode() );
    }

    // Ground gets a plane even when the zone is not drawn yet; tracks would chain its pads together
    json pourNeeded = json::array();

    if( only.empty() && !aArgs.value( "route_ground", false ) )
    {
        std::set<int> padded;

        for( PAD* pad : b.GetPads() )
            padded.insert( pad->GetNetCode() );

        for( NETINFO_ITEM* net : b.GetNetInfo() )
        {
            if( net->GetNetCode() > 0 && padded.count( net->GetNetCode() ) && NetRole( b, *net ) == NET_ROLE::GROUND
                && poured.insert( net->GetNetCode() ).second )
            {
                pourNeeded.push_back( net->GetNetname().ToStdString() );
            }
        }
    }

    // Nets that already cut a plane under a fast signal are taken up whole and routed again
    json replaned = json::array();

    if( !planeLayers && only.empty() && mode != "from_scratch" )
    {
        std::vector<bool>       plane = PlaneLayers( b );
        NET_SET broken;

        for( PCB_TRACK* t : tracksOf( -1, true ) )
        {
            size_t l = std::find( layers.begin(), layers.end(), t->GetLayer() ) - layers.begin();

            if( t->Type() == PCB_VIA_T || l >= plane.size() || !plane[l] )
                continue;

            bool bad = IsFastNet( b, *t->GetNet() );

            for( PCB_TRACK* f : b.Tracks() )
            {
                bad = bad || ( f->Type() != PCB_VIA_T && f->GetNetCode() != t->GetNetCode() && f->GetNetCode() > 0
                               && IsFastNet( b, *f->GetNet() )
                               && t->GetEffectiveShape( t->GetLayer() )->Collide( f->GetEffectiveShape( f->GetLayer() ).get() ) );
            }

            if( bad )
                broken.insert( t->GetNet() );
        }

        for( NETINFO_ITEM* net : broken )
        {
            for( PCB_TRACK* t : tracksOf( net->GetNetCode(), true ) )
                scratch.Take( t );

            replaned.push_back( net->GetNetname().ToStdString() );
        }

        b.GetConnectivity()->RecalculateRatsnest();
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

        if( !only.empty() )
            continue;

        for( const CN_EDGE& e : edgesOf( code ) )
            length[code] += ( e.GetTargetPos() - e.GetSourcePos() ).EuclideanNorm();

        bool hasCopper = !tracksOf( code, true ).empty();

        if( !length.count( code ) && !( mode == "improve" && hasCopper ) )
            continue;

        // A pair is laid by route_diff_pair; once it is, its leftover connections (a USB-C
        // receptacle's second row of pins) route here as single tracks
        if( paired( net ) && tracksOf( code, false ).empty() )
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

    // Plane pads: each needs a via of its net within reach, into the pour on the other layers.
    // Fast return current flows through the ground pins of a decoupling capacitor, crystal, RF
    // part or IC: their via sits at the pad, laid before the routing so tracks go round it.
    // Other pads may share a via further off on their patch of pour
    int               stitched = 0;
    std::vector<PAD*> boxed;
    std::set<PAD*>    spoked; // boxed pads short of thermal spokes: their track is a spoke, short and on their layer
    std::vector<SEG>  lanes; ///< unrouted connections a via laid before the routing stays off
    std::vector<VECTOR2I> dead; ///< spots where a stitch via joined nothing

    auto planePad = [&]( PAD* aPad )
    {
        return poured.count( aPad->GetNetCode() ) && !aPad->HasHole() && IsCopperLayer( aPad->GetPrincipalLayer() );
    };

    auto tight = [&]( PAD* aPad )
    {
        const FOOTPRINT* fp = aPad->GetParentFootprint();

        if( !fp )
            return false;

        if( IsDecouplingCap( *fp ) || IsCrystal( *fp ) || fp->Pads().size() > 2 )
            return true;

        for( PAD* p : fp->Pads() )
        {
            if( p->GetNet() && p->GetNetCode() > 0 && NetRole( b, *p->GetNet() ) == NET_ROLE::RF )
                return true;
        }

        return false;
    };

    // aPad's patch of filled pour on its layer, and the zone's thermal gap; none when unfilled
    using ISLAND = std::optional<std::pair<SHAPE_POLY_SET, int>>;

    auto islandOf = [&]( PAD* aPad ) -> ISLAND
    {
        PCB_LAYER_ID layer = aPad->GetPrincipalLayer();

        for( ZONE* zone : b.Zones() )
        {
            if( zone->GetIsRuleArea() || zone->GetNetCode() != aPad->GetNetCode() || !zone->IsOnLayer( layer )
                || !zone->IsFilled() )
            {
                continue;
            }

            std::shared_ptr<SHAPE_POLY_SET> fill = zone->GetFilledPolysList( layer );
            int                             gap = zone->GetThermalReliefGap() + ISLAND_SLACK;

            for( int i = 0; i < fill->OutlineCount(); ++i )
            {
                SHAPE_POLY_SET one( fill->CPolygon( i ) );

                if( one.Collide( aPad->GetEffectiveShape( layer ).get(), gap ) )
                    return std::make_pair( one, gap );
            }
        }

        return std::nullopt;
    };

    // The fill must cover the via's centre: a via merely near the patch, across a thermal gap or
    // a sliver, is not joined to it
    auto onIsland = [&]( PCB_TRACK* aVia, const ISLAND& aIsland )
    {
        return aIsland->first.Collide( aVia->GetPosition() );
    };

    // Thermal spokes the pour gives aPad, counted as KiCad's DRC counts them: crossings of the fill
    // outline over the pad grown by half the thermal gap. A solid connection counts as enough
    auto spokes = [&]( PAD* aPad )
    {
        PCB_LAYER_ID layer = aPad->GetPrincipalLayer();
        int          count = 0;

        for( ZONE* zone : b.Zones() )
        {
            if( zone->GetIsRuleArea() || zone->GetNetCode() != aPad->GetNetCode() || !zone->IsOnLayer( layer )
                || !zone->IsFilled() || !zone->Outline()->Collide( aPad->GetPosition() ) )
            {
                continue;
            }

            if( zone->GetPadConnection() != ZONE_CONNECTION::THERMAL )
                return MIN_SPOKES;

            SHAPE_POLY_SET grown;
            aPad->TransformShapeToPolygon( grown, layer, zone->GetThermalReliefGap() / 2, ARC_LOW_DEF, ERROR_OUTSIDE );
            std::shared_ptr<SHAPE_POLY_SET> fill = zone->GetFilledPolysList( layer );

            for( int i = 0; i < fill->OutlineCount(); ++i )
            {
                std::vector<SHAPE_LINE_CHAIN::INTERSECTION> hits;
                fill->Outline( i ).Intersect( grown.Outline( 0 ), hits, true );
                count += int( hits.size() ) / 2;
            }
        }

        return count;
    };

    // A via of aPad's net joined to it by track
    auto joined = [&]( PAD* aPad )
    {
        for( BOARD_CONNECTED_ITEM* item : b.GetConnectivity()->GetConnectedItems( aPad, EXCLUDE_ZONES ) )
        {
            if( item->Type() == PCB_VIA_T )
                return true;
        }

        return false;
    };

    // A via of aPad's net on its own stub, or one within reach on its patch of pour (any within
    // reach when aFilled is false: no pour to judge by yet)
    auto covered = [&]( PAD* aPad, bool aFilled, const ISLAND& aIsland )
    {
        if( joined( aPad ) )
            return true;

        int                    reach = tight( aPad ) ? TIGHT_REACH : LOOSE_REACH;
        std::shared_ptr<SHAPE> shape = aPad->GetEffectiveShape( aPad->GetPrincipalLayer() );

        for( PCB_TRACK* t : b.Tracks() )
        {
            if( t->Type() == PCB_VIA_T && t->GetNetCode() == aPad->GetNetCode()
                && shape->Collide( t->GetPosition(), reach ) && ( !aFilled || ( aIsland && onIsland( t, aIsland ) ) ) )
            {
                return true;
            }
        }

        return false;
    };

    // A via at the nearest clear spot along aPad's axes and diagonals; a pad wide enough takes it in
    // its centre. aSide 1 keeps it off the side facing the rest of its part, where the part's other
    // pads are fed from; -1 keeps it on that side, under an IC's body; 0 takes either. With aStub a short straight track joins it to the pad; without, the pour
    // does, so the via must sit on aIsland, the pad's patch of pour, when that is known
    // With aJoin the via may sit up to aMax off and aJoin routes the pad to it, saying whether it could
    auto stitch = [&]( PAD* aPad, int aSide, bool aStub, const ISLAND& aIsland, int aMax = STUB_MAX,
                       const std::function<bool( PCB_TRACK& )>& aJoin = {} )
    {
        int joins = 0;
        VECTOR2I away = aPad->GetPosition() - aPad->GetParentFootprint()->GetBoundingBox( false ).GetCenter();

        int      minWidth = b.GetDesignSettings().m_TrackMinWidth;
        double   widthMm = pcbIUScale.IUTomm( std::max( minWidth, StubWidth( *aPad ) ) );
        VECTOR2I size = aPad->GetSize( aPad->GetPrincipalLayer() );

        for( int dist = 0; dist <= aMax && joins < MAX_JOINS; dist += aJoin ? 10 * STUB_STEP : STUB_STEP )
        {
            for( int d = 0; d < 8; ++d )
            {
                VECTOR2I off( KiROUND( dist * std::cos( d * M_PI / 4 ) ), KiROUND( dist * std::sin( d * M_PI / 4 ) ) );
                RotatePoint( off, aPad->GetOrientation() );

                if( aSide && dist > 0 && aSide * ( (int64_t) off.x * away.x + (int64_t) off.y * away.y ) < 0 )
                    continue;

                VECTOR2I at = aPad->GetPosition() + off;
                BUILT    via = BuildVia( b, aPad->GetNetname(), at, F_Cu, B_Cu, std::nullopt, std::nullopt );
                int      viaR = via.items.front()->GetBoundingBox().GetWidth() / 2;

                // Inside the pad only when the whole via fits within it; else clear of it
                if( dist == 0 && std::min( size.x, size.y ) < 4 * viaR )
                    break;

                if( dist > 0 && aPad->HitTest( at, viaR ) )
                    continue;

                int lane = viaR + b.GetDesignSettings().m_MinClearance + minWidth / 2;

                // Routed to once the signals are down, a via need not keep off their ratsnest lines
                if( !aJoin
                    && std::any_of( lanes.begin(), lanes.end(), [&]( const SEG& l ) { return l.Distance( at ) < lane; } ) )
                {
                    continue;
                }

                if( !aStub && aIsland && !onIsland( static_cast<PCB_TRACK*>( via.items.front().get() ), aIsland ) )
                    continue;

                // Same-net vias pass the clearance check, so a neighbouring pad's via could be stacked on
                int holes = 2 * viaR + b.GetDesignSettings().m_HoleToHoleMin;

                if( std::any_of( b.Tracks().begin(), b.Tracks().end(),
                                 [&]( PCB_TRACK* t )
                                 {
                                     return t->Type() == PCB_VIA_T && ( t->GetPosition() - at ).EuclideanNorm() < holes;
                                 } ) )
                {
                    continue;
                }

                if( std::any_of( dead.begin(), dead.end(), [&]( const VECTOR2I& d ) { return ( d - at ).EuclideanNorm() < holes; } ) )
                    continue;

                BUILT stub;

                if( dist > 0 && aStub )
                {
                    TRACK_REQUEST req;
                    req.net = aPad->GetNetname();
                    req.layer = aPad->GetPrincipalLayer();
                    req.widthMm = widthMm;
                    req.points = { aPad->GetPosition(), at };
                    req.snap45 = false;
                    req.arcCorners = false;
                    stub = BuildTrack( b, req );
                }

                std::vector<BOARD_ITEM*> items{ via.items.front().get() };
                std::vector<UNCHECKED>   unchecked;
                bool                     clean = true;

                for( auto& item : stub.items )
                    items.push_back( item.get() );

                for( const DRC_HIT& hit : CheckItems( b, items, unchecked ) )
                    clean &= hit.kind.EndsWith( wxS( "_margin" ) );

                if( !clean && dist == 0 )
                    break;

                if( !clean )
                    continue;

                for( auto& item : stub.items )
                    scratch.Add( std::move( item ) );

                PCB_TRACK* placed = static_cast<PCB_TRACK*>( via.items.front().get() );
                scratch.Add( std::move( via.items.front() ) );

                if( aJoin && !aJoin( *placed ) )
                {
                    scratch.Take( placed );

                    if( ++joins == MAX_JOINS )
                        return false;

                    continue;
                }

                stitched++;
                return true;
            }
        }

        return false;
    };

    b.GetConnectivity()->RecalculateRatsnest();

    for( NETINFO_ITEM* net : nets )
    {
        for( const CN_EDGE& e : edgesOf( net->GetNetCode() ) )
            lanes.emplace_back( e.GetSourcePos(), e.GetTargetPos() );
    }

    // No pour of its net on its own layer (an outer pad of an inner plane): only a stub joins it
    auto dry = [&]( PAD* aPad )
    {
        bool zones = false;

        for( ZONE* zone : b.Zones() )
        {
            if( zone->GetIsRuleArea() || zone->GetNetCode() != aPad->GetNetCode() )
                continue;

            if( zone->IsOnLayer( aPad->GetPrincipalLayer() ) )
                return false;

            zones = true;
        }

        return zones;
    };

    for( PAD* pad : b.GetPads() )
    {
        if( !planePad( pad ) || ( !tight( pad ) && !dry( pad ) ) )
            continue;

        // An IC's plane pin sits between signal pins the pour will not get between: its via is on a
        // stub, under the body where no signal fans out, outside when there is no room there
        bool ic = pad->GetParentFootprint()->Pads().size() > IC_PADS;

        if( dry( pad ) ? joined( pad ) : covered( pad, false, std::nullopt ) )
            continue;

        if( ic )
        {
            if( !stitch( pad, -1, true, std::nullopt ) )
                stitch( pad, 1, true, std::nullopt );
        }
        else if( !stitch( pad, 1, dry( pad ), std::nullopt ) && dry( pad ) )
        {
            stitch( pad, -1, true, std::nullopt );
        }
    }

    lanes.clear();

    // Crystal and RF feeds first, as short and direct as the parts allow; then the supplies,
    // which fan out to many pins; then the rest
    auto rank = [&]( NETINFO_ITEM* aNet )
    {
        std::optional<NET_ROLE> role = NetRole( b, *aNet );

        if( role == NET_ROLE::CLOCK || role == NET_ROLE::RF )
            return 0;

        if( role == NET_ROLE::POWER || role == NET_ROLE::GROUND )
            return 1;

        // Fast signals before slow ones, so slow tracks on a plane layer can keep from under them
        return IsFastNet( b, *aNet ) ? 2 : 3;
    };

    // A supply that feeds no IC pin goes after the signals: it needs no escape room in a pin field
    std::set<int> icNets;

    for( PAD* pad : b.GetPads() )
    {
        if( pad->GetParentFootprint()->Pads().size() > IC_PADS )
            icNets.insert( pad->GetNetCode() );
    }

    auto order = [&]( NETINFO_ITEM* aNet )
    {
        int r = rank( aNet );
        return r == 1 && !icNets.count( aNet->GetNetCode() ) ? 4 : r;
    };

    std::stable_sort( nets.begin(), nets.end(),
                      [&]( NETINFO_ITEM* x, NETINFO_ITEM* y )
                      {
                          return std::make_tuple( order( x ), length[x->GetNetCode()] )
                                 < std::make_tuple( order( y ), length[y->GetNetCode()] );
                      } );

    // Route the unrouted connections of one net; with aRipUp, over rippable copper of other
    // nets, which is then taken up and its nets returned in aRipped
    CONGESTION                                           congestion;
    size_t                                               shoved = 0;
    std::map<int, std::map<std::string, std::string>>    failures; ///< net -> "from -> to" -> reason

    float viaScale = 1; ///< what a via costs, against the usual: raised while improving
    bool  wideSearch = false; ///< a hopping path is searched again over the whole board

    auto routeNet = [&]( NETINFO_ITEM* aNet, bool aRipUp, NET_SET& aRipped )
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

        // Route one connection; false when it found no path.  With aStrip, a path over a cap-to-IC
        // return strip is not laid: aStrip is set instead
        auto routeOne = [&]( BOARD_CONNECTED_ITEM* from, const VECTOR2I& aFromPos, BOARD_CONNECTED_ITEM* to,
                             const VECTOR2I& aToPos, bool* aStrip = nullptr )
        {
            if( !router )
            {
                std::set<KIID> soft;

                for( PCB_TRACK* t : tracksOf( -1, true ) )
                {
                    if( aRipUp && t->GetNetCode() != code )
                        soft.insert( t->m_Uuid );
                }

                router = std::make_unique<NET_ROUTER>( b, *aNet, arcs, soft, planeLayers );
                router->SetViaScale( viaScale );
                router->SetWide( wideSearch );

                if( auto at = plannedLanes.find( code ); at != plannedLanes.end() )
                    router->SetLanes( at->second );
            }

            NET_ROUTE route = router->Route( *from, aFromPos, *to, aToPos, aRipUp ? &congestion : nullptr );

            if( aStrip && route.strip && route.failure.empty() )
            {
                *aStrip = true;
                return false;
            }

            if( !route.failure.empty() )
            {
                failures[code][itemName( from ) + " -> " + itemName( to )] = route.failure;
                return false;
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
                return false;
            }

            if( !victims.empty() && movable
                && ShoveAside( b, path, victims, [&]( BOARD_ITEM* aItem ) { return scratch.Created( aItem ); } ) )
            {
                shoved += victims.size();
                router.reset(); // its obstacles still hold the copper before the shove
                return true;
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

            return true;
        };

        // Two pins of one part with another net's pin between them: a track joining them would
        // wrap that pin and wall it in. Each such pair is left for last, and then a pin of it not
        // yet joined to the rest goes outward to the net's nearest copper off the part.
        std::vector<std::pair<PAD*, PAD*>> across;

        auto straddles = []( PAD* aA, PAD* aB )
        {
            if( !aA || !aB || aA->GetParentFootprint() != aB->GetParentFootprint() )
                return false;

            SEG link( aA->GetPosition(), aB->GetPosition() );

            for( PAD* pad : aA->GetParentFootprint()->Pads() )
            {
                VECTOR2I size = pad->GetSize( PADSTACK::ALL_LAYERS );

                if( pad->GetNetCode() != aA->GetNetCode()
                    && link.Distance( pad->GetPosition() ) < std::min( size.x, size.y ) / 2 )
                {
                    return true;
                }
            }

            return false;
        };

        // A supply pin of a part goes to its nearest decoupling cap first, and the supply then
        // reaches that cap, not the pin: no pin-to-pin links and no supply vias at the pins
        std::map<BOARD_CONNECTED_ITEM*, PAD*> capOf;

        if( NetRole( b, *aNet ) == NET_ROLE::POWER )
        {
            std::vector<PAD*>                  caps;
            std::vector<std::pair<PAD*, PAD*>> links;

            for( PAD* pad : b.GetPads() )
            {
                if( pad->GetNetCode() == code && IsDecouplingCap( *pad->GetParentFootprint() ) )
                    caps.push_back( pad );
            }

            for( PAD* pad : b.GetPads() )
            {
                if( pad->GetNetCode() != code || pad->GetParentFootprint()->Pads().size() <= 2 )
                    continue;

                PAD*    near = nullptr;
                int64_t best = int64_t( CAP_REACH ) * CAP_REACH;

                for( PAD* cap : caps )
                {
                    int64_t d = ( cap->GetPosition() - pad->GetPosition() ).SquaredEuclideanNorm();

                    if( d < best )
                    {
                        best = d;
                        near = cap;
                    }
                }

                if( near )
                    links.emplace_back( pad, near );
            }

            std::sort( links.begin(), links.end(),
                       []( const auto& x, const auto& y )
                       {
                           return ( x.first->GetPosition() - x.second->GetPosition() ).SquaredEuclideanNorm()
                                  < ( y.first->GetPosition() - y.second->GetPosition() ).SquaredEuclideanNorm();
                       } );

            for( auto [pin, cap] : links )
            {
                b.BuildConnectivity();
                std::vector<BOARD_CONNECTED_ITEM*> joined = b.GetConnectivity()->GetConnectedItems( pin, EXCLUDE_ZONES );

                if( std::find( joined.begin(), joined.end(), cap ) != joined.end()
                    || routeOne( pin, pin->GetPosition(), cap, cap->GetPosition() ) )
                {
                    capOf[pin] = cap;
                }
            }

            if( !links.empty() )
            {
                b.GetConnectivity()->RecalculateRatsnest();
                edges = edgesOf( code );
            }
        }

        // One connection at a time, the ratsnest read again after each: a stale edge would run from
        // its pad alongside copper already laid there, a parallel copy, instead of joining it
        using EDGE_KEY = std::tuple<BOARD_CONNECTED_ITEM*, int, int, BOARD_CONNECTED_ITEM*, int, int>;
        std::set<EDGE_KEY> tried;

        // A connection whose path crosses a cap-to-IC return strip waits till the others are laid:
        // by then its two sides are often joined round the strip, as a designer feeds a cap group
        // from outside the cap row rather than across the plane between it and the IC
        std::set<EDGE_KEY> deferred;
        bool               defer = true;

        for( size_t guard = 0; guard < 8 * edges.size() + 8; ++guard )
        {
            b.BuildConnectivity();
            EDGE_KEY next{};
            int64_t  shortest = std::numeric_limits<int64_t>::max();

            for( const CN_EDGE& e : edgesOf( code ) )
            {
                VECTOR2I s = e.GetSourcePos();
                VECTOR2I t = e.GetTargetPos();
                EDGE_KEY key{ e.GetSourceNode()->Parent(), s.x, s.y, e.GetTargetNode()->Parent(), t.x, t.y };
                int64_t  len = ( t - s ).SquaredEuclideanNorm();

                if( std::get<0>( key ) && std::get<3>( key ) && !tried.count( key ) && len < shortest )
                {
                    shortest = len;
                    next = key;
                }
            }

            if( !std::get<0>( next ) && defer && !deferred.empty() )
            {
                defer = false;

                for( const EDGE_KEY& key : deferred )
                    tried.erase( key );

                continue;
            }

            if( !std::get<0>( next ) )
                break;

            tried.insert( next );
            BOARD_CONNECTED_ITEM* from = std::get<0>( next );
            BOARD_CONNECTED_ITEM* to = std::get<3>( next );
            VECTOR2I              fromPos( std::get<1>( next ), std::get<2>( next ) );
            VECTOR2I              toPos( std::get<4>( next ), std::get<5>( next ) );

            // An end on copper joined to a supply pin moves to that copper's cap nearest the other end
            auto toCap = [&]( BOARD_CONNECTED_ITEM*& aEnd, VECTOR2I& aPos, const VECTOR2I& aOther )
            {
                if( capOf.empty() )
                    return;

                b.BuildConnectivity();
                std::vector<BOARD_CONNECTED_ITEM*> joined = b.GetConnectivity()->GetConnectedItems( aEnd, EXCLUDE_ZONES );
                joined.push_back( aEnd );
                int64_t best = std::numeric_limits<int64_t>::max();

                for( const auto& [pin, cap] : capOf )
                {
                    int64_t d = ( cap->GetPosition() - aOther ).SquaredEuclideanNorm();

                    // The cap must be on this end's copper too, or the move would jump to another island
                    if( d < best && std::find( joined.begin(), joined.end(), pin ) != joined.end()
                        && std::find( joined.begin(), joined.end(), cap ) != joined.end() )
                    {
                        best = d;
                        aEnd = cap;
                        aPos = cap->GetPosition();
                    }
                }
            };

            toCap( from, fromPos, toPos );
            toCap( to, toPos, fromPos );

            // Two supply pins redirected to caps already joined: routing them again is a copy
            std::vector<BOARD_CONNECTED_ITEM*> joined = b.GetConnectivity()->GetConnectedItems( from, EXCLUDE_ZONES );

            if( from == to || std::find( joined.begin(), joined.end(), to ) != joined.end() )
                continue;

            if( straddles( dynamic_cast<PAD*>( from ), dynamic_cast<PAD*>( to ) ) )
                across.emplace_back( static_cast<PAD*>( from ), static_cast<PAD*>( to ) );
            else
            {
                bool strip = false;

                if( !routeOne( from, fromPos, to, toPos, defer ? &strip : nullptr ) && strip )
                    deferred.insert( next );
            }
        }

        // The copper a pin reaches for may be a third island, not its partner's: so each pair goes
        // again until it is joined
        std::vector<std::pair<PAD*, PAD*>> tries;

        for( int go = 0; go < 4; ++go )
            tries.insert( tries.end(), across.begin(), across.end() );

        for( auto [a, z] : tries )
        {
            b.BuildConnectivity();
            std::vector<BOARD_CONNECTED_ITEM*> joined = b.GetConnectivity()->GetConnectedItems( a, EXCLUDE_ZONES );

            if( std::find( joined.begin(), joined.end(), z ) != joined.end() )
                continue;

            // The pin with no copper yet goes out; its partner already reaches the rest
            bool aBare = std::none_of( joined.begin(), joined.end(),
                                       []( BOARD_CONNECTED_ITEM* i ) { return dynamic_cast<PCB_TRACK*>( i ); } );
            PAD* end = aBare ? a : z;

            if( !aBare )
                joined = b.GetConnectivity()->GetConnectedItems( z, EXCLUDE_ZONES );

            BOARD_CONNECTED_ITEM* target = nullptr;
            VECTOR2I              at;
            int64_t               best = std::numeric_limits<int64_t>::max();

            auto consider = [&]( BOARD_CONNECTED_ITEM* aItem, const VECTOR2I& aAt )
            {
                int64_t d = ( aAt - end->GetPosition() ).SquaredEuclideanNorm();

                if( d < best && std::find( joined.begin(), joined.end(), aItem ) == joined.end() )
                {
                    best = d;
                    target = aItem;
                    at = aAt;
                }
            };

            for( PAD* pad : b.GetPads() )
            {
                if( pad->GetNetCode() == code && pad->GetParentFootprint() != end->GetParentFootprint() )
                    consider( pad, pad->GetPosition() );
            }

            for( PCB_TRACK* t : tracksOf( code, false ) )
            {
                if( t->Type() == PCB_VIA_T )
                    consider( t, t->GetPosition() );
                else
                    consider( t, SEG( t->GetStart(), t->GetEnd() ).NearestPoint( end->GetPosition() ) );
            }

            if( target )
                routeOne( end, end->GetPosition(), target, at );
            else
                routeOne( a, a->GetPosition(), z, z->GetPosition() );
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

    // A routed state of the board: each rippable track with its ends, as shoving may move them
    using SNAPSHOT = std::vector<std::tuple<PCB_TRACK*, VECTOR2I, VECTOR2I>>;

    auto snapshot = [&]()
    {
        SNAPSHOT out;

        for( PCB_TRACK* t : tracksOf( -1, true ) )
            out.emplace_back( t, t->GetStart(), t->GetEnd() );

        return out;
    };

    auto restore = [&]( const SNAPSHOT& aSnap )
    {
        std::set<PCB_TRACK*> wanted, live;

        for( const auto& [t, from, to] : aSnap )
            wanted.insert( t );

        for( PCB_TRACK* t : tracksOf( -1, true ) )
        {
            if( wanted.count( t ) )
                live.insert( t );
            else
                scratch.Take( t );
        }

        for( const auto& [t, from, to] : aSnap )
        {
            t->SetStart( from );
            t->SetEnd( to );

            if( live.count( t ) )
                b.GetConnectivity()->Update( t );
            else
                scratch.Put( t );
        }

        b.GetConnectivity()->RecalculateRatsnest();
    };

    auto boardCost = [&]()
    {
        COST total{ 0, 0, 0.0, 0 };

        for( NETINFO_ITEM* net : nets )
        {
            COST c = costOf( net->GetNetCode() );
            std::get<0>( total ) += std::get<0>( c );
            std::get<1>( total ) += std::get<1>( c );
            std::get<2>( total ) += std::get<2>( c );
            std::get<3>( total ) += std::get<3>( c );
        }

        return total;
    };

    // Passes: route every net in order, then negotiate the failures. A net that failed or needed
    // vias goes earlier in the next pass, so the nets that were in its way route around it; the
    // best pass is kept. Passes and the improvement below share time_s after the first pass.
    double   deadline = -1;
    int      rounds = 0;
    SNAPSHOT initial = snapshot();
    SNAPSHOT best;
    COST     bestCost;
    std::map<int, std::map<std::string, std::string>> bestFailures;
    std::vector<NETINFO_ITEM*>                        bestNets;

    for( int pass = 0; pass < MAX_PASSES; ++pass )
    {
        if( pass > 0 )
        {
            if( elapsed() >= deadline - timeCap / 2 )
                break;

            std::map<int, int> trouble;

            for( NETINFO_ITEM* net : nets )
            {
                int code = net->GetNetCode();
                trouble[code] = !failures[code].empty() ? 0 : std::get<1>( costOf( code ) ) > 0 ? 1 : 2;
            }

            std::stable_sort( nets.begin(), nets.end(),
                              [&]( NETINFO_ITEM* x, NETINFO_ITEM* y )
                              {
                                  // Crystal and RF feeds keep the first pick of the room
                                  return std::make_tuple( rank( x ) > 0, trouble[x->GetNetCode()] )
                                         < std::make_tuple( rank( y ) > 0, trouble[y->GetNetCode()] );
                              } );

            restore( initial );
            failures.clear();
        }

        NET_SET ripped;

        for( NETINFO_ITEM* net : nets )
            routeNet( net, false, ripped );

        if( deadline < 0 )
            deadline = elapsed() + timeCap;

        // Negotiated congestion: failed nets push through rippable copper, the nets they displace
        // route again
        // They stop short of the deadline: nets that never get through would otherwise leave the
        // improvement below no time at all
        // Failed nets pay full price for vias until the rounds are nearly out or stop helping: only then
        // the discount, so what a cheap via lays has to be bought back by few nets
        bool   cheap = false;

        for( int round = 0; round < MAX_ROUNDS && elapsed() < deadline - timeCap * IMPROVE_SHARE; ++round, ++rounds )
        {
            double began = elapsed();
            // from half the rounds' time on
            cheap |= round == MAX_ROUNDS - 1 || began > deadline - timeCap * ( 1 + IMPROVE_SHARE ) / 2;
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
                viaScale = cheap ? FAILED_VIA_SCALE : 1;
                routeNet( net, true, ripped );
                viaScale = 1;
                progress |= failures[net->GetNetCode()].size() < before;
            }

            // In net code order, not pointer order, so the same board routes the same way each run
            std::vector<NETINFO_ITEM*> again( ripped.begin(), ripped.end() );
            std::sort( again.begin(), again.end(),
                       []( NETINFO_ITEM* x, NETINFO_ITEM* y ) { return x->GetNetCode() < y->GetNetCode(); } );

            for( NETINFO_ITEM* net : again )
            {
                NET_SET more;
                routeNet( net, false, more );

                if( std::find( nets.begin(), nets.end(), net ) == nets.end() )
                {
                    nets.push_back( net ); // a routed net this call took up: it counts from now on
                    want( net );
                }
            }

            if( !progress && ripped.empty() && std::exchange( cheap, true ) )
                break;
        }

        COST cost = boardCost();

        if( best.empty() || cost < bestCost )
        {
            best = snapshot();
            bestCost = cost;
            bestFailures = failures;
            bestNets = nets;
        }

        if( std::get<0>( cost ) == 0 && std::get<1>( cost ) == 0 )
            break;
    }

    if( bestNets != nets || snapshot() != best )
    {
        restore( best );
        failures = bestFailures;
        nets = bestNets;
    }

    // Improvement: reroute each net against the rest, keep it only when its cost drops, fewer vias
    // first: so a via is priced high here and a longer way round is taken to save one
    viaScale = IMPROVE_VIA_SCALE;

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

            NET_SET none;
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

        // The plain sweeps are spent: hopping nets look over the whole board for a way round
        if( !gain && !wideSearch )
            gain = wideSearch = true;
    }

    wideSearch = false;

    // A net that hops layers may push through other nets' copper to stop hopping; they route
    // again, and the whole is kept only when the board has fewer vias and nothing opened
    viaScale = PUSH_VIA_SCALE;

    for( bool gain = true; gain && elapsed() < deadline + timeCap * IMPROVE_SHARE; )
    {
        gain = false;

        for( NETINFO_ITEM* net : nets )
        {
            int                     code = net->GetNetCode();
            std::vector<PCB_TRACK*> old = tracksOf( code, true );

            if( elapsed() >= deadline + timeCap * IMPROVE_SHARE || mode == "complete" || poured.count( code )
                || std::get<1>( costOf( code ) ) < 2 )
            {
                continue;
            }

            COST     before = boardCost();
            SNAPSHOT was = snapshot();
            auto     had = failures;

            for( PCB_TRACK* t : old )
                scratch.Take( t );

            NET_SET pushed;
            routeNet( net, true, pushed );

            if( !edgesOf( code ).empty() ) // no path at the push price: finish at the plain one
            {
                viaScale = FAILED_VIA_SCALE;
                routeNet( net, true, pushed );
                viaScale = PUSH_VIA_SCALE;
            }

            std::vector<NETINFO_ITEM*> again( pushed.begin(), pushed.end() );
            std::sort( again.begin(), again.end(),
                       []( NETINFO_ITEM* x, NETINFO_ITEM* y ) { return x->GetNetCode() < y->GetNetCode(); } );

            for( NETINFO_ITEM* other : again )
            {
                NET_SET none;
                routeNet( other, false, none );
            }

            COST after = boardCost();

            // A poured or uncounted net's lost copper does not show in the cost: not pushed
            bool unseen = std::any_of( again.begin(), again.end(),
                                       [&]( NETINFO_ITEM* other )
                                       {
                                           return poured.count( other->GetNetCode() )
                                                  || std::find( nets.begin(), nets.end(), other ) == nets.end();
                                       } );

            if( !unseen && std::make_pair( std::get<0>( after ), std::get<1>( after ) )
                < std::make_pair( std::get<0>( before ), std::get<1>( before ) ) )
            {
                gain = true;
                continue;
            }

            restore( was );
            failures = had;
        }

        if( !gain && !wideSearch )
            gain = wideSearch = true;
    }

    wideSearch = false;

    viaScale = 1;

    auto taken = [&]( PCB_TRACK* t ) { return mode != "complete" || scratch.Created( t ); };

    auto openOf = [&]( const std::map<int, NETINFO_ITEM*>& aNets )
    {
        size_t out = 0;

        for( const auto& [code, net] : aNets )
            out += edgesOf( code ).size();

        return out;
    };

    // Takes up the nets of aBeside, runs aFirst for net aOwn and routes them again; everything is put
    // back unless aFirst succeeds and aKeep likes the result
    auto elbowRoom = [&]( const std::map<int, NETINFO_ITEM*>& aBeside, int aOwn,
                          const std::function<bool()>& aFirst, const std::function<bool()>& aKeep )
    {
        SNAPSHOT                before = snapshot();
        auto                    had = failures;
        std::vector<PCB_TRACK*> own = tracksOf( aOwn, false );

        for( const auto& [code, net] : aBeside )
        {
            for( PCB_TRACK* t : tracksOf( code, true ) )
            {
                if( taken( t ) )
                    scratch.Take( t );
            }
        }

        bool ok = aFirst();

        for( const auto& [code, net] : aBeside )
        {
            NET_SET none;

            if( ok )
                routeNet( net, false, none );
        }

        b.GetConnectivity()->RecalculateRatsnest();

        if( ok && aKeep() )
            return true;

        for( PCB_TRACK* t : tracksOf( aOwn, false ) )
        {
            if( std::find( own.begin(), own.end(), t ) == own.end() )
                scratch.Take( t );
        }

        restore( before );
        failures = had;
        b.GetConnectivity()->RecalculateRatsnest();
        return false;
    };

    // A connection still open: the signals crowding its two ends come up and it is routed first
    for( NETINFO_ITEM* net : nets )
    {
        int code = net->GetNetCode();
        b.GetConnectivity()->RecalculateRatsnest();

        for( const CN_EDGE& edge : edgesOf( code ) )
        {
            if( elapsed() >= deadline + timeCap * IMPROVE_SHARE )
                break;

            std::map<int, NETINFO_ITEM*> beside;

            for( PCB_TRACK* t : tracksOf( -1, true ) )
            {
                SEG seg( t->GetStart(), t->GetEnd() );

                if( t->GetNetCode() != code && taken( t )
                    && ( seg.Distance( edge.GetSourcePos() ) <= TIGHT_REACH
                         || seg.Distance( edge.GetTargetPos() ) <= TIGHT_REACH ) )
                {
                    beside[t->GetNetCode()] = t->GetNet();
                }
            }

            std::map<int, NETINFO_ITEM*> all = beside;
            all[code] = net;
            size_t open = openOf( all );

            // Plane stubs and vias laid by this call come up too: the stitching below puts them back
            std::vector<PCB_TRACK*> stubs;

            for( PCB_TRACK* t : tracksOf( -1, false ) )
            {
                SEG seg( t->GetStart(), t->GetEnd() );

                if( scratch.Created( t ) && poured.count( t->GetNetCode() )
                    && ( seg.Distance( edge.GetSourcePos() ) <= TIGHT_REACH
                         || seg.Distance( edge.GetTargetPos() ) <= TIGHT_REACH ) )
                {
                    stubs.push_back( t );
                }
            }

            for( PCB_TRACK* t : stubs )
                scratch.Take( t );

            if( elbowRoom(
                        beside, code,
                        [&]()
                        {
                            NET_SET none;
                            routeNet( net, false, none );
                            return true;
                        },
                        [&]() { return openOf( all ) < open; } ) )
            {
                break; // its edges are no longer the ones being walked
            }

            for( PCB_TRACK* t : stubs )
                scratch.Put( t );
        }
    }

    // Each connection was routed on its own: duplicate, zero-length and dangling segments are
    // taken out of what this call laid, and collinear runs merged, by KiCad's track cleaner
    {
        TOOL_MANAGER                               mgr;
        mgr.SetEnvironment( &b, nullptr, nullptr, nullptr, nullptr );
        BOARD_COMMIT                               throwaway( &mgr, false, false );
        TRACKS_CLEANER                             cleaner( &b, throwaway );
        std::vector<std::shared_ptr<CLEANUP_ITEM>> cleaned;

        // The cleaner drops only exact duplicates: a routed segment whose two ends lie on another
        // segment of its net and layer, no narrower, within two grid cells, is a near copy of it.
        // Taken off first, so the cleaner then drops any spur it leaves
        std::vector<PCB_TRACK*> segs;
        std::set<PCB_TRACK*>    copies;

        for( PCB_TRACK* t : b.Tracks() )
        {
            if( t->Type() == PCB_TRACE_T && scratch.Created( t ) )
                segs.push_back( t );
        }

        for( PCB_TRACK* a : segs )
        {
            for( PCB_TRACK* o : segs )
            {
                if( a == o || copies.count( o ) || a->GetNetCode() != o->GetNetCode()
                    || a->GetLayer() != o->GetLayer() || a->GetWidth() > o->GetWidth() )
                    continue;

                SEG s( o->GetStart(), o->GetEnd() );

                if( s.Distance( a->GetStart() ) <= COPY_SLACK && s.Distance( a->GetEnd() ) <= COPY_SLACK )
                {
                    copies.insert( a );
                    break;
                }
            }
        }

        for( PCB_TRACK* t : copies )
            scratch.Take( t );

        b.BuildConnectivity();
        cleaner.SetFilter( [&]( BOARD_CONNECTED_ITEM* aItem ) { return !scratch.Created( aItem ); } );
        cleaner.CleanupBoard( false, &cleaned, false, true, true, true, true, false );
        scratch.Sync();
        b.BuildConnectivity();
    }

    // Each track was shaped round copper that may since have moved: straighten what now has room,
    // for at most a quarter of the routing time again
    auto tidy = [&]()
    {
        double     end = elapsed() + timeCap / 4;
        TIDY_EDITS edits;

        edits.movable = [&]( BOARD_ITEM* aItem )
        { return scratch.Created( aItem ) && rippable( static_cast<PCB_TRACK*>( aItem ) ); };
        edits.take = [&]( BOARD_ITEM* aItem ) { scratch.Take( aItem ); };
        edits.put = [&]( BOARD_ITEM* aItem ) { scratch.Put( aItem ); };
        edits.add = [&]( std::unique_ptr<BOARD_CONNECTED_ITEM> aItem ) { scratch.Add( std::move( aItem ) ); };
        edits.expired = [&]() { return elapsed() >= end; };
        edits.arcCorners = arcs;

        TidyTracks( b, edits );
    };

    tidy();

    // The pour is filled for a moment to see which patch each plane pad sits on; a pad with no via
    // in reach on its patch gets one, as does a patch with no via at all
    std::vector<ZONE*>                                                 fillable;
    std::vector<std::tuple<ZONE*, PCB_LAYER_ID, SHAPE_POLY_SET, bool>> saved;

    for( ZONE* zone : b.Zones() )
    {
        if( zone->GetIsRuleArea() || !poured.count( zone->GetNetCode() ) || zone->GetNumCorners() < 3 )
            continue;

        fillable.push_back( zone );

        for( PCB_LAYER_ID layer : zone->GetLayerSet().CuStack() )
            saved.emplace_back( zone, layer, *zone->GetFilledPolysList( layer ), zone->IsFilled() );
    }

    bool filled = !fillable.empty() && ZONE_FILLER( &b, nullptr ).Fill( fillable, false, nullptr );

    b.GetConnectivity()->RecalculateRatsnest();

    // A plane via the fill reaches on one layer only joins nothing: off it comes, with the stub
    // that led to it, and its spot is not tried again. True when any came off
    auto pruneDead = [&]()
    {
        ZONE_FILLER( &b, nullptr ).Fill( fillable, false, nullptr );
        b.BuildConnectivity();

        size_t                  before = dead.size();
        std::vector<PCB_TRACK*> gone;

        for( PCB_TRACK* t : b.Tracks() )
        {
            if( t->Type() == PCB_VIA_T && scratch.Created( t ) && poured.count( t->GetNetCode() )
                && b.GetConnectivity()->TestTrackEndpointDangling( t, false ) )
            {
                gone.push_back( t );
            }
        }

        for( bool more = !gone.empty(); more; )
        {
            for( PCB_TRACK* t : gone )
            {
                if( t->Type() == PCB_VIA_T )
                    dead.push_back( t->GetPosition() );

                scratch.Take( t );
            }

            gone.clear();
            b.BuildConnectivity();

            for( PCB_TRACK* t : b.Tracks() )
            {
                if( t->Type() != PCB_VIA_T && scratch.Created( t ) && poured.count( t->GetNetCode() )
                    && b.GetConnectivity()->TestTrackEndpointDangling( t, false ) )
                {
                    gone.push_back( t );
                }
            }

            more = !gone.empty();
        }

        return dead.size() > before;
    };

    // Twice at most: the pads whose vias came off get another go, clear of the spots that failed
    for( int round = 0; round < 2; ++round )
    {
        boxed.clear();
        spoked.clear();

        for( PAD* pad : b.GetPads() )
        {
            if( !planePad( pad ) )
                continue;

            bool   zoned = filled && std::any_of( fillable.begin(), fillable.end(),
                                                  [&]( ZONE* z ) { return z->GetNetCode() == pad->GetNetCode(); } );
            ISLAND island = zoned ? islandOf( pad ) : std::nullopt;

            // A bare via where the pour joins it to the pad well. A pad short of thermal spokes needs a
            // track to a via, which DRC counts as a spoke: to the nearest one, else on a new stub
            bool starved = island && spokes( pad ) < MIN_SPOKES;

            if( starved ? joined( pad ) : ( covered( pad, zoned, island ) || ( island && stitch( pad, 0, false, island ) ) ) )
                continue;

            if( starved )
            {
                boxed.push_back( pad );
                spoked.insert( pad );
                continue;
            }

            if( stitch( pad, 0, true, island ) )
                continue;

            bool linked = false;

            for( PCB_TRACK* t : b.Tracks() )
            {
                linked |= island && t->Type() == PCB_VIA_T && t->GetNetCode() == pad->GetNetCode()
                          && onIsland( t, island );
            }

            if( !linked )
                boxed.push_back( pad );
        }

        if( !filled || !pruneDead() || round == 1 )
            break;
    }

    for( auto& [zone, layer, polys, was] : saved )
    {
        zone->SetFilledPolysList( layer, polys );
        zone->SetIsFilled( was );
    }

    b.BuildConnectivity();

    // Takes up the signals beside aPad, gives it its via first and routes them again round it; all is
    // put back unless each of them still gets through
    bool madeRoom = false;
    auto makeRoom = [&]( PAD* aPad, const SHAPE& aShape )
    {
        std::map<int, NETINFO_ITEM*> beside; // by net code, so the same board routes the same way each run

        for( PCB_TRACK* t : tracksOf( -1, true ) )
        {
            if( taken( t ) && t->IsOnLayer( aPad->GetPrincipalLayer() )
                && aShape.Collide( SEG( t->GetStart(), t->GetEnd() ), TIGHT_REACH ) )
            {
                beside[t->GetNetCode()] = t->GetNet();
            }
        }

        if( beside.empty() )
            return false;

        auto had = failures;
        int  count = stitched;
        bool ok = elbowRoom(
                beside, aPad->GetNetCode(), [&]() { return stitch( aPad, 0, true, std::nullopt ); },
                [&]()
                {
                    return std::all_of( beside.begin(), beside.end(),
                                        [&]( const auto& n ) { return failures[n.first].size() <= had[n.first].size(); } );
                } );

        if( !ok )
            stitched = count;

        madeRoom |= ok;
        return ok;
    };

    // A pad hemmed in by other copper is routed to the nearest via of its net instead
    std::vector<PAD*> done;

    for( PAD* pad : boxed )
    {
        // Stacked pads (USB-C A1/B12) share one track
        if( std::any_of( done.begin(), done.end(),
                         [&]( PAD* d ) { return d->GetPosition() == pad->GetPosition() && d->GetNetCode() == pad->GetNetCode(); } ) )
        {
            continue;
        }

        done.push_back( pad );

        bool                    spoke = spoked.count( pad );
        int                     reach = !spoke ? STITCH_REACH : tight( pad ) ? TIGHT_REACH : LOOSE_REACH;
        std::shared_ptr<SHAPE>  shape = pad->GetEffectiveShape( pad->GetPrincipalLayer() );
        std::vector<PCB_TRACK*> near;

        for( PCB_TRACK* t : b.Tracks() )
        {
            if( t->Type() == PCB_VIA_T && t->GetNetCode() == pad->GetNetCode() && shape->Collide( t->GetPosition(), reach ) )
            {
                near.push_back( t );
            }
        }

        std::sort( near.begin(), near.end(),
                   [&]( PCB_TRACK* a, PCB_TRACK* c )
                   {
                       return ( a->GetPosition() - pad->GetPosition() ).EuclideanNorm()
                              < ( c->GetPosition() - pad->GetPosition() ).EuclideanNorm();
                   } );

        NET_ROUTER router( b, *pad->GetNet(), arcs, {}, planeLayers );
        bool       routed = false;

        auto join = [&]( PCB_TRACK& aVia )
        {
            NET_ROUTE route = router.Route( *pad, pad->GetPosition(), aVia, aVia.GetPosition() );

            // A spoke that changes layer is no spoke
            if( route.built.items.empty()
                || ( spoke && std::any_of( route.built.items.begin(), route.built.items.end(),
                                           []( const auto& item ) { return item->Type() == PCB_VIA_T; } ) ) )
            {
                return false;
            }

            for( auto& item : route.built.items )
                scratch.Add( std::move( item ) );

            return true;
        };

        for( size_t i = 0; i < std::min<size_t>( near.size(), 3 ) && !routed; ++i )
        {
            routed = join( *near[i] );
            stitched += routed;
        }

        // No via of its own in reach: a new one on a stub, else one farther off, routed to
        if( !routed && !( spoke && stitch( pad, 0, true, std::nullopt ) )
            && !stitch( pad, 0, false, std::nullopt, reach, join ) && !makeRoom( pad, *shape ) )
        {
            unreached.push_back( itemName( pad ) );
        }
    }

    // The signals routed again to make room have not been straightened yet
    if( madeRoom )
        tidy();

    // A track that ended in a pour dangles once the fill is redone round the new copper: off it
    // comes. Poured nets were seen to above, and a plane still to be poured joins nothing yet
    using FILLS = std::vector<std::tuple<ZONE*, PCB_LAYER_ID, SHAPE_POLY_SET, bool>>;

    // Every pour filled for a moment, round the copper now on the board; unfill puts the old fills back
    auto fillAll = [&]()
    {
        std::vector<ZONE*> all;
        FILLS              was;

        for( ZONE* zone : b.Zones() )
        {
            if( zone->GetIsRuleArea() || zone->GetNumCorners() < 3 )
                continue;

            all.push_back( zone );

            for( PCB_LAYER_ID layer : zone->GetLayerSet().CuStack() )
                was.emplace_back( zone, layer, *zone->GetFilledPolysList( layer ), zone->IsFilled() );
        }

        if( !all.empty() )
            ZONE_FILLER( &b, nullptr ).Fill( all, false, nullptr );

        return was;
    };

    auto unfill = [&]( const FILLS& aWas )
    {
        for( auto& [zone, layer, polys, filledBefore] : aWas )
        {
            zone->SetFilledPolysList( layer, polys );
            zone->SetIsFilled( filledBefore );
        }

        b.BuildConnectivity();
    };

    {
        FILLS was = fillAll();

        for( bool more = true; more; )
        {
            b.BuildConnectivity();
            std::vector<PCB_TRACK*> gone;

            for( PCB_TRACK* t : b.Tracks() )
            {
                if( scratch.Created( t ) && !poured.count( t->GetNetCode() )
                    && b.GetConnectivity()->TestTrackEndpointDangling( t, false ) )
                {
                    gone.push_back( t );
                }
            }

            for( PCB_TRACK* t : gone )
                scratch.Take( t );

            more = !gone.empty();
        }

        unfill( was );
    }

    // PWR-012: a power route changes layer on two vias; the second goes beside the first, joined on
    // the same layers, wherever it clears
    {
        std::vector<PCB_VIA*> singles;

        for( PCB_TRACK* t : b.Tracks() )
        {
            if( t->Type() == PCB_VIA_T && scratch.Created( t ) && NetRole( b, *t->GetNet() ) == NET_ROLE::POWER )
                singles.push_back( static_cast<PCB_VIA*>( t ) );
        }

        for( PCB_VIA* via : singles )
        {
            int                         size = via->GetWidth( PADSTACK::ALL_LAYERS );
            std::map<PCB_LAYER_ID, int> joined;     // layer -> narrowest track meeting the via
            bool                        paired = false;

            for( PCB_TRACK* t : b.Tracks() )
            {
                if( t == via || t->GetNetCode() != via->GetNetCode() )
                    continue;

                if( t->Type() == PCB_VIA_T )
                {
                    paired |= ( t->GetPosition() - via->GetPosition() ).EuclideanNorm() <= size * 3;
                }
                else if( t->GetStart() == via->GetPosition() || t->GetEnd() == via->GetPosition() )
                {
                    auto [it, fresh] = joined.emplace( t->GetLayer(), t->GetWidth() );
                    it->second = std::min( it->second, t->GetWidth() );
                }
            }

            if( paired || joined.size() < 2 )
                continue;

            int step = std::max( size, via->GetDrillValue() + b.GetDesignSettings().m_HoleToHoleMin ) + COPY_SLACK; // a hair over the gap

            for( const VECTOR2I& dir : { VECTOR2I( 1, 0 ), VECTOR2I( -1, 0 ), VECTOR2I( 0, 1 ), VECTOR2I( 0, -1 ) } )
            {
                VECTOR2I at = via->GetPosition() + dir * step;

                // Not in a pad: solder would run down the hole
                auto pads = b.GetPads(); // by value: begin and end must come from one copy
                bool onPad = std::any_of( pads.begin(), pads.end(),
                                          [&]( PAD* p ) { return p->HitTest( at, size / 2 ); } );

                if( onPad )
                    continue;

                std::vector<std::unique_ptr<BOARD_CONNECTED_ITEM>> add;
                auto twin = std::make_unique<PCB_VIA>( *via );
                twin->ResetUuid();
                twin->SetPosition( at );
                add.push_back( std::move( twin ) );

                for( auto [layer, width] : joined )
                {
                    auto track = std::make_unique<PCB_TRACK>( &b );
                    track->SetNet( via->GetNet() );
                    track->SetLayer( layer );
                    track->SetWidth( width );
                    track->SetStart( via->GetPosition() );
                    track->SetEnd( at );
                    add.push_back( std::move( track ) );
                }

                std::vector<BOARD_ITEM*> items;

                for( auto& item : add )
                    items.push_back( item.get() );

                std::vector<UNCHECKED> unchecked;
                std::vector<DRC_HIT>   hits = CheckItems( b, items, unchecked );

                if( std::any_of( hits.begin(), hits.end(),
                                 []( const DRC_HIT& h ) { return !h.kind.EndsWith( wxS( "_margin" ) ); } ) )
                {
                    continue;
                }

                for( auto& item : add )
                    scratch.Add( std::move( item ) );

                break;
            }
        }
    }

    if( !only.empty() )
    {
        scratch.Stage( aS.commit() );
        aS.push();
        return { { "completed", unreached.empty() },
                 { "unreached", unreached },
                 { "stitch_vias", stitched },
                 { "note", "This net has a copper zone: its pour joins the pads, so no pad-to-pad tracks "
                           "were drawn. Run refill_zones, then run_drc." } };
    }

    // Report on the board as it will be committed
    int    total = 0, unrouted = 0, vias = 0;
    double trackLength = 0;
    json   list = json::array();

    // An old fill is cut round copper that is gone, leaving islands no refill would have
    FILLS stale = fillAll();
    b.BuildConnectivity();
    b.GetConnectivity()->RecalculateRatsnest();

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

    unfill( stale );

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
                    { "length_mm", std::round( trackLength / pcbIUScale.IU_PER_MM ) },
                    { "rounds", rounds },
                    { "shoved", shoved },
                    { "time_s", std::round( elapsed() * 10 ) / 10 } };

    if( !skipped.empty() )
        report["skipped_pairs"] = skipped; // route them with route_diff_pair

    if( !planeNets.empty() )
    {
        report["plane_nets"] = planeNets; // left to their zones
        report["stitch_vias"] = stitched;  // of those, at their pads
    }

    if( lanesPlaced + lanesFallback )
        report["lanes"] = { { "placed", lanesPlaced }, { "fallback", lanesFallback } };

    if( !pourNeeded.empty() )
        report["pour_needed"] = pourNeeded; // add_zone for these, then refill

    if( !replaned.empty() )
        report["rerouted_off_planes"] = replaned;

    if( !unreached.empty() )
        report["unreached_plane_pads"] = unreached; // not on their net's pour

    report["note"] = unrouted ? "Committed the best result; the unrouted connections need room (move parts) "
                                "or another layer."
                     : !unreached.empty() ? "Signals are routed but unreached_plane_pads got no via to their "
                                            "plane: move parts to make room."
                                          : "Every connection is routed.";

    scratch.Stage( aS.commit() );
    aS.push();
    return report;
}
