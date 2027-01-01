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
#include <drc/drc_engine.h>
#include <footprint.h>
#include <geometry/circle.h>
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
#include <pcbuddy/pcb/diff_pair_router.h>
#include <pcbuddy/pcb/net_roles.h>
#include <pcbuddy/pcb/net_router.h>
#include <pcbuddy/pcb/routing_tools.h>
#include <pcbuddy/pcb/topo/draw_plan.h>
#include <pcbuddy/pcb/topo/lanes.h>
#include <pcbuddy/pcb/topo/ball_vias.h>
#include <pcbuddy/pcb/topo/pin_rows.h>
#include <pcbuddy/pcb/topo/plan.h>
#include <pcbuddy/pcb/topo/roads.h>
#include <pcbuddy/pcb/topo/room_map.h>
#include <pcbuddy/pcb/topo/sketch.h>
#include <pcbuddy/pcb/topo/topo_mesh.h>

#include <algorithm>
#include <chrono>
#include <functional>
#include <hash.h>
#include <limits>
#include <map>
#include <numeric>
#include <set>
#include <tuple>

// Windows headers define these as empty macros
#undef near
#undef far

using json = nlohmann::json;


namespace
{
constexpr int LANE_PASSES = 48;      ///< tries at laying one planned lane
constexpr int LANE_MIN_LEG = 600000; ///< a leg of a planned line longer than this is halved before it is moved, nm
constexpr int LANE_ROOM_SLACK = 2000; ///< a drawn lane lacking less room than this has it all: rounding, in nm


/// Nets in net code order: a set of pointers would iterate in heap order, which differs from run to run
struct NET_ORDER
{
    bool operator()( const NETINFO_ITEM* aA, const NETINFO_ITEM* aB ) const { return aA->GetNetCode() < aB->GetNetCode(); }
};

using NET_SET = std::set<NETINFO_ITEM*, NET_ORDER>;


constexpr int    MAX_ROUNDS = 30;     ///< negotiated congestion rounds
constexpr double IMPROVE_SHARE = 0.3; ///< of time_s, kept from the rounds for rerouting routed nets
constexpr double GROUP_SHARE = 1.0;   ///< of time_s, at most, for routing the nets about each IC again together
constexpr int    GROUP_TRIES = 4;     ///< orders the nets about an IC are routed in, whole nets giving way and again with stretches
constexpr int    GROUP_IDLE = 2;            ///< tries in a row that gain nothing before a group is left as it is
constexpr int    GROUP_ROUNDS = 30;    ///< times those that gave way are routed again in one of them
constexpr float  FAILED_VIA_SCALE = 0.25; ///< a net that finds no way pays less for vias, to get through
constexpr float  IMPROVE_VIA_SCALE = 1.5; ///< a via costs this many times as much while rerouting to improve
constexpr float  PUSH_VIA_SCALE = 4.0;    ///< and this many times while pushing other nets aside to save one
constexpr int    LONG_SLANT = 4000000; ///< a longer 45 degree run cuts off the channels beside it (nm)
constexpr int    CHAMFER = 750000;     ///< each side of the 45 degree cut at a squared corner (nm)
constexpr int    CHAMFER_MIN = 150000; ///< a smaller cut than this is no use (nm)
constexpr double SQUARE_SLACK = 0.02;  ///< cosine: two tracks this near to 90 degrees meet square
constexpr int    MAX_PASSES = 6;      ///< whole-board passes, each with the troubled nets earlier
constexpr size_t MAX_LISTED = 10;     ///< unrouted connections named in the report
constexpr size_t MAX_VICTIMS = 3;     ///< nets one rip-up path may displace
constexpr int    STITCH_REACH = 6000000; ///< a hemmed-in plane pad is routed to a via of its net this near (nm)
constexpr int    TIGHT_REACH = 1000000;  ///< a fast-return ground pad has its via this near its copper (nm)
constexpr int    LOOSE_REACH = 4000000;  ///< any other plane pad has a via this near on its patch of pour
constexpr int    COPY_SLACK = 50000;   ///< a segment whose ends lie this near another's is a copy (nm)
constexpr int    PAD_VIA_PITCH = 1000000; ///< between the vias under a chip's big ground pad (nm; TI SLUA271, thermal.md)
constexpr int    STUB_MAX = 2000000;     ///< a plane pad's via stub is at most this long
constexpr int    STUB_STEP = 50000;      ///< spots tried for a via, this far apart
constexpr int    ALONG_STEP = 250000;    ///< and the points of a long pad they are off, that far apart
constexpr int    MAX_JOINS = 12;         ///< via spots a hemmed-in pad tries to route to
constexpr int    JOIN_ROUNDS = 4;        ///< times the pieces the finished tracks cut off are joined and the pours filled anew
constexpr size_t JOIN_TRIES = 6;         ///< nearest item pairs a cut-off piece tries to route between
constexpr int    PAIR_STEP = 250000;   ///< nm between the spots where a pair is looked at for running side by side
constexpr int    PAIR_REACH = 4;       ///< track widths from middle to middle within which a pair is side by side
constexpr int    ON_TRACK = 1000;       ///< nm: no farther from a track's middle is on it
constexpr size_t MAKEWAY_MOVES = 24;    ///< nets routed again, at most, to let one cut-off piece through
constexpr int    CUT_REACH = 2000000;    ///< of a track in the way this much more is taken out either side, room to lead it round (nm)
constexpr int    CUT_SAMPLE = 100000;    ///< steps along a track in which what comes too near is looked for (nm)
constexpr float  POUR_VIA_SCALE = 0.05f;  ///< a via that joins a net to its own pour is its proper way, dear only to signals
constexpr double VIA_LENGTH = 8e6;       ///< nm of track a via is worth, as in the plan: a longer way round to save one is no gain
constexpr float  PLAN_VIA_SCALE = 8.0f / 75; ///< leading a planned lane round a spot, a via costs the 8 mm of track it does in the plan, so its vias stay
constexpr int    ISLAND_SLACK = 50000;   ///< beyond the thermal gap, copper still counts as on a patch
constexpr int    MIN_SPOKES = 2;         ///< KiCad's default minimum; fewer and DRC calls a thermal starved
constexpr int    BALL_ROWS_OUT = 2;      ///< rows of balls that get out on their part's own layer, past or between the outermost
constexpr int    PIN_ROW_ROUNDS = 6;     ///< times the board is planned while pins join the via rows of their sides, but for pins closed in at the last one
constexpr int    PLANE_VIA_ROUND = 1;     ///< of those, the one after which the vias of the plane pads are laid: the first plan with rows of vias
constexpr int    JUNCTION_ROUND = 3;     ///< and the one after which the vias from road to road are laid: the nets have found their lanes
constexpr int    TREE_ROUNDS = 3;        ///< times the trees of the nets are picked again by the room there is
constexpr double PLAN_MARGIN = 0.5;      ///< how far round the pins to join the plan reaches, in parts of how far they spread
constexpr int    ENTRY_ASIDE = 2000000;  ///< a pin's via in its lane is at most this far along the lane from beside the pin (nm)
constexpr int    JUNCTION_STEP = 25000;  ///< places tried round where a net changes from lane to lane (nm)
constexpr int    ENTRY_STEP = 50000;     ///< places tried for it along the lane (nm)
constexpr int    LANE_SLACK = 1000;      ///< lanes side by side may be that much closer than they should, from rounding (nm)
constexpr size_t PIN_ROW_PADS = 4;       ///< a part with no more pads than this has no pin rows
constexpr int    CAP_REACH = 5000000;    ///< a supply pin's decoupling cap is at most this far (nm)
constexpr size_t TWO_PADS = 2;           ///< a part with no more pads than this has no supply pins to decouple
constexpr double CAP_DETOUR = 2.0;        ///< and the track to it at most this many times as long as the way straight there
constexpr float  SUPPLY_VIA_SCALE = 0.05f; ///< a supply between pins of its IC stays short: its via costs 4 mm of track, not 75
constexpr float  LANE_CROSS_COST = 1e5f; ///< per cell in a lane still free: dearer than any way round, so it is cut only when there is none
constexpr size_t IC_PADS = 8;           ///< a part with more pads is an IC: its plane pins get their own via
constexpr int    RIBBON_REACH = 6000000;   ///< pins of a ribbon lie this near each other at an end it shares (nm)
constexpr int    FAN_REACH = 25000000;     ///< and at the end a fan spreads to, this near (nm)
constexpr int    LANE_MIN = 3000000;       ///< shorter links get no lane (nm)
constexpr size_t RIBBON_NETS = 3;          ///< nets side by side in a ribbon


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

    /// Add an item that stays as it is: for Created() it is one of the board's own.
    void AddFixed( std::unique_ptr<BOARD_CONNECTED_ITEM> aItem )
    {
        m_fixed.insert( aItem.get() );
        Add( std::move( aItem ) );
    }

    bool Created( BOARD_ITEM* aItem ) const { return m_created.count( aItem ) > 0 && !m_fixed.count( aItem ); }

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
    std::set<BOARD_ITEM*> m_fixed;   ///< of those, the ones no later step may change
    std::set<BOARD_ITEM*> m_live;    ///< made by this call and on the board now
    std::set<BOARD_ITEM*> m_taken;   ///< the board's own items taken off it
};


/// A differential pair and the places both its nets go
struct NET_PAIR
{
    NETINFO_ITEM*                  p;
    NETINFO_ITEM*                  n;
    std::vector<std::vector<PAD*>> places;
};


/// The board's differential pairs: names ending in P/N, +/- or DP/DM, both nets going together from one place to
/// another. Supplies (+5/-5) and a crystal's two nets are no pair.
std::vector<NET_PAIR> pairsOf( BOARD& aBoard )
{
    std::vector<NET_PAIR> pairs;

    for( NETINFO_ITEM* net : aBoard.GetNetInfo() )
    {
        wxString      name;
        NETINFO_ITEM* other = net->GetNetCode() > 0 && aBoard.MatchDpSuffix( net->GetNetname(), name ) > 0 ? aBoard.FindNet( name )
                                                                                                          : nullptr;

        if( !other || NetRole( aBoard, *net ) == NET_ROLE::POWER || NetRole( aBoard, *net ) == NET_ROLE::GROUND )
            continue;

        NET_PAIR pair{ net, other, PairPlaces( aBoard, net->GetNetCode(), other->GetNetCode() ) };

        if( pair.places.size() > 1
            && std::ranges::none_of( pair.places, []( const std::vector<PAD*>& at ) { return IsCrystal( *at[0]->GetParentFootprint() ); } ) )
            pairs.push_back( std::move( pair ) );
    }

    return pairs;
}


/// True when both nets of aPair run beside each other on one layer for half of their track or more
bool coupled( BOARD& aBoard, const NET_PAIR& aPair )
{
    std::array<std::vector<PCB_TRACK*>, 2> tracks;

    for( PCB_TRACK* t : aBoard.Tracks() )
    {
        if( t->Type() != PCB_VIA_T && ( t->GetNetCode() == aPair.p->GetNetCode() || t->GetNetCode() == aPair.n->GetNetCode() ) )
            tracks[t->GetNetCode() == aPair.n->GetNetCode()].push_back( t );
    }

    for( int net : { 0, 1 } )
    {
        double length = 0, beside = 0;

        for( PCB_TRACK* t : tracks[net] )
        {
            const VECTOR2I way = t->GetEnd() - t->GetStart();
            const int      steps = 1 + int( way.EuclideanNorm() / PAIR_STEP );

            for( int k = 0; k < steps; ++k )
            {
                const VECTOR2I at = t->GetStart() + way * ( 2 * k + 1 ) / ( 2 * steps );
                const double   piece = way.EuclideanNorm() / steps;

                length += piece;

                if( std::ranges::any_of( tracks[1 - net], [&]( PCB_TRACK* o )
                                         {
                                             return o->GetLayer() == t->GetLayer()
                                                    && SEG( o->GetStart(), o->GetEnd() ).Distance( at ) <= PAIR_REACH * t->GetWidth();
                                         } ) )
                    beside += piece;
            }
        }

        if( length == 0 || beside < length / 2 )
            return false;
    }

    return true;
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


/// What a net's copper costs: unrouted connections, vias, length and segments.
using COST = std::tuple<int, int, double, int>;


/// True when aOne beats aOther: fewer unrouted connections, else less track with each via counted as the track it is worth
bool cheaper( const COST& aOne, const COST& aOther )
{
    auto key = []( const COST& aCost )
    {
        return std::make_tuple( std::get<0>( aCost ), std::get<1>( aCost ) * VIA_LENGTH + std::get<2>( aCost ), std::get<3>( aCost ) );
    };

    return key( aOne ) < key( aOther );
}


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

// What is left of a straight aTail once its loose end is cut back to where its net joins it first;
// nothing when that is only at its other end
std::unique_ptr<PCB_TRACK> CutBack( BOARD& b, PCB_TRACK* aTail, const VECTOR2I& aLoose )
{
    if( aTail->Type() != PCB_TRACE_T )
        return nullptr;

    const VECTOR2I& start = aTail->GetStart();
    const VECTOR2I& end = aTail->GetEnd();
    const VECTOR2I  far = ( start - aLoose ).EuclideanNorm() <= ( end - aLoose ).EuclideanNorm() ? end : start;
    const SEG       line( aLoose, far );
    VECTOR2I        joint = far;

    auto joins = [&]( const VECTOR2I& aAt )
    {
        if( ( aAt - aLoose ).EuclideanNorm() < ( joint - aLoose ).EuclideanNorm() )
            joint = aAt;
    };

    for( PCB_TRACK* t : b.Tracks() )
    {
        if( t == aTail || t->GetNetCode() != aTail->GetNetCode() || !( t->GetLayerSet() & aTail->GetLayerSet() ).any() )
            continue;

        for( const VECTOR2I& at : { t->GetStart(), t->GetEnd() } )
        {
            if( aTail->HitTest( at, ON_TRACK ) )
                joins( line.NearestPoint( at ) );
        }
    }

    for( PAD* pad : b.GetPads() )
    {
        const VECTOR2I at = line.NearestPoint( pad->GetPosition() );

        if( pad->GetNetCode() == aTail->GetNetCode() && pad->IsOnLayer( aTail->GetLayer() ) && pad->HitTest( at ) )
            joins( at );
    }

    if( ( joint - far ).EuclideanNorm() <= ON_TRACK )
        return nullptr;

    std::unique_ptr<PCB_TRACK> rest( static_cast<PCB_TRACK*>( aTail->Duplicate( false ) ) );
    rest->SetStart( joint );
    rest->SetEnd( far );
    return rest;
}
} // namespace


void TakeLooseEnds( BOARD& b, const TIDY_EDITS& aEdits )
{
    for( bool more = true; more; )
    {
        std::vector<std::pair<PCB_TRACK*, VECTOR2I>> loose;
        VECTOR2I                                     at;

        b.BuildConnectivity();

        for( PCB_TRACK* t : b.Tracks() )
        {
            if( aEdits.movable( t ) && b.GetConnectivity()->TestTrackEndpointDangling( t, false, &at ) )
                loose.emplace_back( t, at );
        }

        for( const auto& [t, end] : loose )
        {
            std::unique_ptr<PCB_TRACK> rest = CutBack( b, t, end );
            aEdits.take( t );

            if( rest && rest->GetLength() < t->GetLength() )
            {
                if( aEdits.planned && aEdits.planned( t ) )
                    aEdits.plan( rest.get() );

                aEdits.add( std::move( rest ) );
            }
        }

        more = !loose.empty();
    }
}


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

    // Replaces aOld by one of the doglegs if it is clear and better, or by the first of aPaths that is clear
    auto tryPath = [&]( const std::vector<PCB_TRACK*>& aOld, const std::vector<PCB_TRACK*>& aVias,
                        VECTOR2I aA, VECTOR2I aB, PCB_LAYER_ID aLayer, const std::vector<std::vector<VECTOR2I>>& aPaths = {} )
    {
        double was = 0;

        for( PCB_TRACK* t : aOld )
            was += t->GetLength();

        for( const std::vector<VECTOR2I>& pts : aPaths.empty() ? doglegs( aA, aB ) : aPaths )
        {
            double now = 0;

            for( size_t i = 1; i < pts.size(); ++i )
                now += ( pts[i] - pts[i - 1] ).EuclideanNorm();

            if( aPaths.empty() && aVias.empty() && !( now < was - 10000 || ( now < was + 1000 && pts.size() - 1 < aOld.size() ) ) )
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

            // What stands in for a planned track is planned too
            if( aEdits.plan && aEdits.planned && std::ranges::any_of( old, aEdits.planned ) )
                std::ranges::for_each( check, aEdits.plan );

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

    constexpr int HUG_NEAR = 2500000; ///< a parallel track this close already makes a bus

    // No other net runs beside at least half of the track
    auto alone = [&]( PCB_TRACK* t )
    {
        const VECTOR2D dir = VECTOR2D( t->GetEnd() - t->GetStart() ) / t->GetLength();

        return std::none_of( b.Tracks().begin(), b.Tracks().end(),
                             [&]( PCB_TRACK* o )
                             {
                                 if( o->Type() != PCB_TRACE_T || o->GetNetCode() == t->GetNetCode()
                                     || o->GetLayer() != t->GetLayer() || o->GetLength() == 0 )
                                 {
                                     return false;
                                 }

                                 const VECTOR2D from( o->GetStart() - t->GetStart() ), to( o->GetEnd() - t->GetStart() );
                                 const double   s0 = from.Dot( dir ), s1 = to.Dot( dir );

                                 return std::abs( from.Cross( dir ) ) <= HUG_NEAR && std::abs( to.Cross( dir ) ) <= HUG_NEAR
                                        && std::min( std::max( s0, s1 ), t->GetLength() )
                                                           - std::max( std::min( s0, s1 ), 0.0 )
                                                   >= t->GetLength() / 2;
                             } );
    };

    // A long 45 degree run goes along the axes instead where there is room; crystal, RF and timed
    // nets stay direct, and so does a track that others run beside
    for( PCB_TRACK* t : std::vector<PCB_TRACK*>( b.Tracks().begin(), b.Tracks().end() ) )
    {
        if( aEdits.expired() )
            break;

        const bool planned = t->Type() == PCB_TRACE_T && aEdits.planned && aEdits.planned( t );

        if( gone.count( t ) || !( planned || eligible( t ) ) || t->GetLength() <= LONG_SLANT || !alone( t ) )
            continue;

        VECTOR2I                d = t->GetEnd() - t->GetStart();
        std::optional<NET_ROLE> role = NetRole( b, *t->GetNet() );

        if( std::abs( std::abs( d.x ) - std::abs( d.y ) ) > 10000 || role == NET_ROLE::CLOCK
            || role == NET_ROLE::RF || role == NET_ROLE::USB || role == NET_ROLE::SDIO || role == NET_ROLE::QSPI )
        {
            continue;
        }

        tryPath( { t }, {}, t->GetStart(), t->GetEnd(), t->GetLayer(), squared( t->GetStart(), t->GetEnd() ) );
    }

    // A long segment with a parallel segment of another net a few mm off slides across to run beside
    // it at clearance, its corners moving along the segments either side, so tracks run as buses
    constexpr int HUG_REACH = 6000000;
    constexpr int HUG_MIN = 2000000;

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

    // The vias of a net at a place on a layer that join it to nothing on another one
    auto idleVias = [&]( int aNet, PCB_LAYER_ID aLayer, const VECTOR2I& aAt )
    {
        std::vector<PCB_TRACK*> vias;

        if( std::ranges::any_of( b.Zones(), [&]( const ZONE* z ) { return z->GetNetCode() == aNet; } ) )
            return vias;

        for( PCB_TRACK* t : b.Tracks() )
        {
            if( t->GetNetCode() != aNet || !t->HitTest( aAt ) )
                continue;

            if( t->Type() == PCB_VIA_T && t->GetPosition() == aAt && ( aEdits.movable( t ) || ( aEdits.planned && aEdits.planned( t ) ) ) )
                vias.push_back( t );
            else if( !t->IsOnLayer( aLayer ) )
                return std::vector<PCB_TRACK*>();
        }

        return vias;
    };

    // No track turns square between two pads or vias: the corner is cut, as wide as there is room for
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

            auto mayGo = [&]( PCB_TRACK* aTrack )
            {
                return !gone.count( aTrack ) && aTrack->GetLength() > 0
                       && ( eligible( aTrack ) || ( aTrack->Type() == PCB_TRACE_T && aEdits.planned && aEdits.planned( aTrack ) ) );
            };

            for( const VECTOR2I& at : { t->GetStart(), t->GetEnd() } )
            {
                if( !mayGo( t ) )
                    break;

                for( PCB_TRACK* o : std::vector<PCB_TRACK*>( b.Tracks().begin(), b.Tracks().end() ) )
                {
                    if( o == t || o->GetNetCode() != t->GetNetCode() || o->GetLayer() != t->GetLayer()
                        || ( o->GetStart() != at && o->GetEnd() != at ) || !mayGo( o ) || o->GetWidth() != t->GetWidth() )
                    {
                        continue;
                    }

                    const VECTOR2I a = t->GetStart() == at ? t->GetEnd() : t->GetStart();
                    const VECTOR2I c = o->GetStart() == at ? o->GetEnd() : o->GetStart();
                    const VECTOR2D u( a - at ), v( c - at );

                    const std::vector<PCB_TRACK*> idle = idleVias( t->GetNetCode(), t->GetLayer(), at );
                    std::set<PCB_TRACK*>          own( idle.begin(), idle.end() );
                    own.insert( { t, o } );

                    if( std::abs( u.Dot( v ) ) > SQUARE_SLACK * u.EuclideanNorm() * v.EuclideanNorm()
                        || anchored( t->GetNetCode(), t->GetLayer(), at, own ) )
                    {
                        continue;
                    }

                    std::vector<std::vector<VECTOR2I>> cuts;

                    for( int side = CHAMFER; side >= CHAMFER_MIN; side /= 2 )
                    {
                        if( side < std::min( u.EuclideanNorm(), v.EuclideanNorm() ) )
                            cuts.push_back( { a, at + VECTOR2I( u.Resize( side ) ), at + VECTOR2I( v.Resize( side ) ), c } );
                    }

                    again |= !cuts.empty() && tryPath( { t, o }, idle, a, c, t->GetLayer(), cuts );

                    break;
                }
            }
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

    std::vector<GIVEN_ROAD> roads;

    for( const json& r : aArgs.value( "roads", json::array() ) )
    {
        GIVEN_ROAD road;

        for( const json& n : r.at( "nets" ) )
        {
            const NETINFO_ITEM* net = b.FindNet( wxString::FromUTF8( n.get<std::string>() ) );

            if( !net )
                throw TOOL_ERROR( "route_board: roads: no net " + n.get<std::string>() );

            road.nets.push_back( net->GetNetCode() );
        }

        for( const json& l : r.at( "path" ) )
        {
            GIVEN_ROAD::LEG leg;
            leg.layer = b.GetLayerID( wxString::FromUTF8( l.at( "layer" ).get<std::string>() ) );

            if( !IsCopperLayer( leg.layer ) )
                throw TOOL_ERROR( "route_board: roads: no copper layer " + l.at( "layer" ).get<std::string>() );

            for( const json& p : l.at( "points" ) )
                leg.line.Append( pcbIUScale.mmToIU( p.at( 0 ).get<double>() ), pcbIUScale.mmToIU( p.at( 1 ).get<double>() ) );

            road.legs.push_back( std::move( leg ) );
        }

        roads.push_back( std::move( road ) );
    }

    const NETCLASS& usual = *b.GetDesignSettings().m_NetSettings->GetDefaultNetclass();

    JoinRoads( roads, LanePitch( usual.GetTrackWidth(), usual.GetClearance(), usual.GetViaDiameter() ) );
    SquareRoads( roads, b, usual.GetTrackWidth(), usual.GetClearance(), usual.GetViaDiameter() + usual.GetClearance() );
    AlignRoads( roads, b, LanePitch( usual.GetTrackWidth(), usual.GetClearance(), usual.GetViaDiameter() ) );

    BridgeRoads( roads, usual.GetTrackWidth(), usual.GetClearance() );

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
    auto kept = [&]( NETINFO_ITEM* aNet ) { return keep.count( aNet->GetNetname() ) > 0; };

    // The copper of the pairs that run side by side is never taken up; one whose nets went apart is routed again
    const std::vector<NET_PAIR> pairs = pairsOf( b );
    std::set<KIID>              pairCopper;

    for( const NET_PAIR& pair : pairs )
    {
        if( !coupled( b, pair ) )
            continue;

        for( PCB_TRACK* t : b.Tracks() )
        {
            if( t->GetNetCode() == pair.p->GetNetCode() || t->GetNetCode() == pair.n->GetNetCode() )
                pairCopper.insert( t->m_Uuid );
        }
    }

    // A net with a copper zone is joined by its pour, filled or not; tracks would only waste copper
    std::set<int> poured;

    // Lanes laid as planned: what is still missing is routed round them, or the plan's buses would come
    // apart net by net.  Only a connection that finds no other way makes a stretch of them move, at the end
    std::set<KIID> held;

    // Plane vias and their stubs a link with no way may push aside; else they stay
    std::set<KIID> pushable;

    // Copper this call may take up: unlocked tracks and vias of nets not kept; crystal and RF
    // feeds stay, as they were laid first for being short and direct, and so do plane vias
    auto rippable = [&]( PCB_TRACK* aTrack )
    {
        if( aTrack->IsLocked() || held.count( aTrack->m_Uuid ) || pairCopper.count( aTrack->m_Uuid ) || aTrack->GetNetCode() <= 0
            || kept( aTrack->GetNet() ) || ( poured.count( aTrack->GetNetCode() ) && !pushable.count( aTrack->m_Uuid ) ) )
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

    // One way of a net from a pin or junction to the next, as a line: items[k] runs from points[k] to points[k + 1],
    // a via on the spot.  The ends are what it runs into, none where it just stops
    struct CHAIN
    {
        std::vector<PCB_TRACK*>              items;
        std::vector<VECTOR2I>                points;
        std::array<BOARD_CONNECTED_ITEM*, 2> ends{ nullptr, nullptr };
    };

    // Of aOwn, what aTrack runs into at aAt.  One only overlapping counts where nothing is joined there along its
    // middle, as next to a piece shorter than its width the one after it overlaps too, and that is no junction
    auto touching = []( const std::vector<PCB_TRACK*>& aOwn, PCB_TRACK* aTrack, const VECTOR2I& aAt )
    {
        std::vector<PCB_TRACK*> next;

        for( bool middle : { true, false } )
        {
            std::copy_if( aOwn.begin(), aOwn.end(), std::back_inserter( next ),
                          [&]( PCB_TRACK* t )
                          {
                              return t != aTrack && ( t->GetLayerSet() & aTrack->GetLayerSet() ).any()
                                     && ( middle ? SEG( t->GetStart(), t->GetEnd() ).Distance( aAt ) <= ON_TRACK : t->HitTest( aAt ) );
                          } );

            if( !next.empty() )
                break;
        }

        return next;
    };

    // A pad of aTrack's net that takes it in at aAt, or a pour of it there
    auto landsAt = [&]( PCB_TRACK* aTrack, const VECTOR2I& aAt ) -> BOARD_CONNECTED_ITEM*
    {
        for( PAD* pad : b.GetPads() )
        {
            if( pad->GetNetCode() == aTrack->GetNetCode() && ( pad->GetLayerSet() & aTrack->GetLayerSet() ).any() && pad->HitTest( aAt ) )
                return pad;
        }

        for( ZONE* zone : b.Zones() )
        {
            if( !zone->GetIsRuleArea() && zone->GetNetCode() == aTrack->GetNetCode()
                && ( zone->GetLayerSet() & aTrack->GetLayerSet() ).any() && zone->Outline()->Contains( aAt ) )
                return zone;
        }

        return nullptr;
    };

    auto chainOf = [&]( PCB_TRACK* aTrack )
    {
        const std::vector<PCB_TRACK*> own = tracksOf( aTrack->GetNetCode(), false );
        CHAIN                         chain{ { aTrack }, { aTrack->GetStart(), aTrack->GetEnd() } };

        for( int way : { 0, 1 } )
        {
            for( ;; )
            {
                PCB_TRACK*              last = way ? chain.items.back() : chain.items.front();
                const VECTOR2I          at = way ? chain.points.back() : chain.points.front();
                std::vector<PCB_TRACK*> next = touching( own, last, at );

                std::erase_if( next, [&]( PCB_TRACK* t ) { return std::ranges::count( chain.items, t ) > 0; } );

                // Walked from a via two ways meet at, each way takes one of them: that is no junction
                if( chain.items.size() == 1 && last->Type() == PCB_VIA_T && next.size() == 2 )
                    next = { next[way] };

                if( ( chain.ends[way] = landsAt( last, at ) ) || next.empty() )
                    break;

                PCB_TRACK*     to = next.front();
                const bool     fromStart = ( to->GetStart() - at ).EuclideanNorm() <= ON_TRACK;
                const VECTOR2I far = fromStart ? to->GetEnd() : to->GetStart();

                // A via more than two ways meet at is a junction too
                if( next.size() > 1 || to->IsLocked() || held.count( to->m_Uuid ) || to->Type() == PCB_ARC_T
                    || ( !fromStart && ( to->GetEnd() - at ).EuclideanNorm() > ON_TRACK )
                    || ( to->Type() == PCB_VIA_T && touching( own, to, at ).size() > 2 ) )
                {
                    chain.ends[way] = to;
                    break;
                }

                chain.items.insert( way ? chain.items.end() : chain.items.begin(), to );
                chain.points.insert( way ? chain.points.end() : chain.points.begin(), far );
            }
        }

        return chain;
    };

    // A chain to be cut open between two lengths along it
    struct CUT
    {
        CHAIN  chain;
        double from;
        double to;
    };

    // The two ends of a cut
    struct GAP
    {
        NETINFO_ITEM*                        net;
        std::array<BOARD_CONNECTED_ITEM*, 2> ends;
        std::array<VECTOR2I, 2>              at;
    };

    // The first cut that takes out of aChain what comes too near to one of aItems, and CUT_REACH either side
    auto cutAt = [&]( const CHAIN& aChain, const std::vector<BOARD_ITEM*>& aItems ) -> std::optional<CUT>
    {
        DRC_ENGINE& rules = *b.GetDesignSettings().m_DRCEngine;
        const int   usual = TrackClearance( b );
        double    from = -1;
        double    to = -1;
        double    before = 0;

        for( size_t k = 0; k < aChain.items.size(); ++k )
        {
            PCB_TRACK*                                       t = aChain.items[k];
            const VECTOR2I                                   along = aChain.points[k + 1] - aChain.points[k];
            const double                                     length = along.EuclideanNorm();
            const int                                        half = ( t->Type() == PCB_VIA_T ? t->GetBoundingBox().GetWidth() : t->GetWidth() ) / 2;
            const int                                        steps = int( length / CUT_SAMPLE ) + 1;
            std::vector<std::pair<std::shared_ptr<SHAPE>, int>> near;

            if( t->Type() == PCB_ARC_T )
                return std::nullopt;

            for( BOARD_ITEM* item : aItems )
            {
                const std::vector<PCB_LAYER_ID> shared = LSET( item->GetLayerSet() & t->GetLayerSet() ).CuStack();

                if( shared.empty() )
                    continue;

                std::shared_ptr<SHAPE> shape = item->GetEffectiveShape( shared.front() );
                const int              gap = std::max( usual, rules.EvalRules( CLEARANCE_CONSTRAINT, item, t, shared.front() ).GetValue().Min() );

                // A shape of several parts, as a pad is, leaves the clearance out of its box
                if( BOX2I( shape->BBox() ).Inflate( gap ).Intersects( t->GetBoundingBox() ) )
                    near.emplace_back( std::move( shape ), gap );
            }

            for( int i = 0; i <= steps; ++i )
            {
                const double   part = double( i ) / steps;
                const VECTOR2I at = aChain.points[k] + along * part;

                if( !std::ranges::any_of( near, [&]( const auto& aNear ) { return aNear.first->Collide( at, aNear.second + half ); } ) )
                    continue;

                const double here = before + part * length;

                if( to >= 0 && here - to > 2 * CUT_REACH )
                    return CUT{ aChain, from - CUT_REACH, to + CUT_REACH };

                from = to < 0 ? here : from;
                to = here;
            }

            before += length;
        }

        return to < 0 ? std::nullopt : std::optional<CUT>( CUT{ aChain, from - CUT_REACH, to + CUT_REACH } );
    };

    auto cutOpen = [&]( const CUT& aCut, CONGESTION* aFought )
    {
        const CHAIN& chain = aCut.chain;
        GAP          gap{ chain.items.front()->GetNet(), chain.ends, { chain.points.front(), chain.points.back() } };
        double       before = 0;

        // The part of aTrack between two of its points, laid or only as a place fought over
        auto piece = [&]( PCB_TRACK* aTrack, const VECTOR2I& aFrom, const VECTOR2I& aTo )
        {
            std::unique_ptr<PCB_TRACK> part( static_cast<PCB_TRACK*>( aTrack->Duplicate( false ) ) );
            part->SetStart( aFrom );
            part->SetEnd( aTo );
            return part;
        };

        auto lay = [&]( std::unique_ptr<PCB_TRACK> aPart, PCB_TRACK* aOf ) -> BOARD_CONNECTED_ITEM*
        {
            PCB_TRACK* part = aPart.get();

            if( held.count( aOf->m_Uuid ) )
                held.insert( part->m_Uuid );

            scratch.Add( std::move( aPart ) );
            return part;
        };

        for( size_t k = 0; k < chain.items.size(); ++k )
        {
            PCB_TRACK*      t = chain.items[k];
            const VECTOR2I& a = chain.points[k];
            const VECTOR2I& z = chain.points[k + 1];
            const double    length = ( z - a ).EuclideanNorm();
            double          from = aCut.from - before;
            double          to = aCut.to - before;

            before += length;

            if( to <= 0 )
                break;

            if( from >= length && ( length > 0 || from > 0 ) )
            {
                gap.ends[0] = t;
                gap.at[0] = z;
                continue;
            }

            // Pieces shorter than they are wide are no use
            const bool     line = t->Type() != PCB_VIA_T;
            const bool     head = line && from > t->GetWidth();
            const bool     tail = line && length - to > t->GetWidth();
            const VECTOR2I out = head ? a + ( z - a ).Resize( KiROUND( from ) ) : a;
            const VECTOR2I in = tail ? a + ( z - a ).Resize( KiROUND( to ) ) : z;

            if( aFought )
                AddCongestion( *aFought, layers, *piece( t, out, in ) );

            scratch.Take( t );

            if( head )
            {
                gap.ends[0] = lay( piece( t, a, out ), t );
                gap.at[0] = out;
            }

            if( tail )
                gap.ends[1] = lay( piece( t, in, z ), t );
            else if( k + 1 < chain.items.size() )
                gap.ends[1] = chain.items[k + 1];

            gap.at[1] = in;
        }

        if( gap.at[1] == chain.points.back() )
            gap.ends[1] = chain.ends[1];

        return gap;
    };

    // Cuts the chain of aTrack open wherever it comes too near to one of aItems; false when it does nowhere
    auto cutClear = [&]( PCB_TRACK* aTrack, const std::vector<BOARD_ITEM*>& aItems, CONGESTION* aFought, std::vector<GAP>& aGaps )
    {
        const size_t had = aGaps.size();

        while( aTrack )
        {
            std::optional<CUT> cut = cutAt( chainOf( aTrack ), aItems );

            if( !cut )
                break;

            aGaps.push_back( cutOpen( *cut, aFought ) );
            aTrack = dynamic_cast<PCB_TRACK*>( aGaps.back().ends[1] );
        }

        return aGaps.size() > had;
    };

    // What is at an end of aGap now, as the piece left there may have been cut again; none where the net just stopped
    auto endOf = [&]( const GAP& aGap, int aEnd ) -> BOARD_CONNECTED_ITEM*
    {
        BOARD_CONNECTED_ITEM* was = aGap.ends[aEnd];

        if( !was || was->Type() == PCB_PAD_T || was->Type() == PCB_ZONE_T )
            return was;

        BOARD_CONNECTED_ITEM* now = nullptr;

        for( PCB_TRACK* t : tracksOf( aGap.net->GetNetCode(), false ) )
        {
            if( t == was )
                return was;

            if( t->HitTest( aGap.at[aEnd] ) )
                now = t;
        }

        return now;
    };

    // Takes up what hangs loose at aAt, back to where the rest of the net joins it
    auto trimTail = [&]( int aNet, VECTOR2I aAt )
    {
        for( ;; )
        {
            const std::vector<PCB_TRACK*> own = tracksOf( aNet, false );
            PCB_TRACK*                    tail = nullptr;
            PCB_TRACK*                    via = nullptr;
            int                           ways = 0;

            for( PCB_TRACK* t : own )
            {
                if( t->Type() == PCB_VIA_T && t->HitTest( aAt ) )
                    via = t;
            }

            // What ends in the via beside aAt goes on from there too
            for( PCB_TRACK* t : own )
            {
                if( t->Type() != PCB_VIA_T && ( t->HitTest( aAt ) || ( via && ( via->HitTest( t->GetStart() ) || via->HitTest( t->GetEnd() ) ) ) ) )
                {
                    tail = t;
                    ++ways;
                }
            }

            if( ways != 1 || tail->Type() == PCB_ARC_T || tail->IsLocked() || landsAt( via ? via : tail, aAt ) )
                return;

            const bool     atStart = ( tail->GetStart() - aAt ).EuclideanNorm() <= ON_TRACK;
            const VECTOR2I far = atStart ? tail->GetEnd() : tail->GetStart();

            if( !atStart && ( tail->GetEnd() - aAt ).EuclideanNorm() > ON_TRACK )
                return;

            if( via )
                scratch.Take( via );

            std::unique_ptr<PCB_TRACK> rest = CutBack( b, tail, aAt );
            scratch.Take( tail );

            if( rest )
            {
                if( held.count( tail->m_Uuid ) )
                    held.insert( rest->m_Uuid );

                scratch.Add( std::move( rest ) );
                return;
            }

            aAt = far;
        }
    };

    // Starting over takes up crystal, RF and plane copper too: what an earlier run left of them
    // would otherwise stay, and new routes would join onto it
    if( mode == "from_scratch" )
    {
        for( PCB_TRACK* t : tracksOf( -1, false ) )
        {
            if( !t->IsLocked() && t->GetNetCode() > 0 && !kept( t->GetNet() ) && !pairCopper.count( t->m_Uuid ) )
                scratch.Take( t );
        }

        // A big local pour's saved fill dates from the old tracks: the pads it seems to join may be cut
        // apart by the new ones, so they are routed as if the pour were not there. Small pours keep
        // theirs: without those fills some of their pads find no way and stay open
        for( ZONE* zone : b.Zones() )
        {
            BOX2I box = zone->GetBoundingBox();

            if( IsLocalPour( b, *zone ) && double( box.GetWidth() ) * box.GetHeight() > 250.0 * pcbIUScale.IU_PER_MM * pcbIUScale.IU_PER_MM )
                zone->UnFill();

            // Nor is that of a big one on the outside: what it joins has a via of its own
            for( PCB_LAYER_ID layer : LSET( { F_Cu, B_Cu } ).CuStack() )
            {
                if( !zone->GetIsRuleArea() && !IsLocalPour( b, *zone ) && zone->IsOnLayer( layer ) )
                    zone->SetFilledPolysList( layer, SHAPE_POLY_SET() );
            }
        }

        b.BuildConnectivity();
    }

    b.GetConnectivity()->RecalculateRatsnest();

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

    // Differential pairs first, side by side from each place they go to the nearest one: they need a straight way
    // of their own.  What that leaves, as a USB-C plug's second row of pins, routes as single tracks
    json apartPairs = json::array();

    for( const NET_PAIR& pair : pairs )
    {
        const int p = pair.p->GetNetCode(), n = pair.n->GetNetCode();

        if( !only.empty() || poured.count( p ) || poured.count( n ) || !tracksOf( p, false ).empty() || !tracksOf( n, false ).empty() )
            continue;

        std::vector<PAD*> ends; ///< a pad of p at each place

        for( const std::vector<PAD*>& place : pair.places )
            ends.push_back( *std::ranges::find_if( place, [&]( PAD* pad ) { return pad->GetNetCode() == p; } ) );

        bool laid = false;

        for( size_t k = 1; k < ends.size(); ++k )
        {
            // The nearest place not reached yet goes next, from the one it is nearest to
            size_t from = 0;
            double best = std::numeric_limits<double>::max();

            for( size_t i = 0; i < k; ++i )
            {
                for( size_t j = k; j < ends.size(); ++j )
                {
                    if( double d = ( ends[j]->GetPosition() - ends[i]->GetPosition() ).EuclideanNorm(); d < best )
                    {
                        best = d;
                        from = i;
                        std::swap( ends[k], ends[j] );
                    }
                }
            }

            auto                     copper = LayPair( b, aS, *ends[from], *ends[k], arcs.value_or( true ) );
            std::vector<BOARD_ITEM*> items;

            for( const auto& item : copper )
                items.push_back( item.get() );

            if( items.empty() || !clear( b, items ) )
                continue;

            for( auto& item : copper )
            {
                pairCopper.insert( item->m_Uuid );
                scratch.AddFixed( std::move( item ) );
            }

            b.BuildConnectivity();
            laid = true;
        }

        if( !laid )
            apartPairs.push_back( { pair.p->GetNetname().ToStdString(), pair.n->GetNetname().ToStdString() } );
    }

    b.GetConnectivity()->RecalculateRatsnest();

    // Ground gets a plane even when the zone is not drawn yet; tracks would chain its pads together
    json pourNeeded = json::array();
    std::set<std::string> noBallVias; ///< parts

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

    // Under the chip is between its pins; the tab of a connector or regulator is at the edge
    auto underChip = []( const PAD* aPad )
    {
        BOX2I pins;

        for( PAD* other : aPad->GetParentFootprint()->Pads() )
        {
            if( other->GetNumber() != aPad->GetNumber() )
                pins.Merge( other->GetPosition() );
        }

        return pins.Contains( aPad->GetPosition() );
    };

    // The big ground pad under a chip gets its grid of vias before the signals, which would take the room below it.
    // One with a hole in it already has its pattern, from the footprint, the user or an earlier run
    for( PAD* pad : b.GetPads() )
    {
        if( !poured.count( pad->GetNetCode() ) || NetRole( b, *pad->GetNet() ) != NET_ROLE::GROUND || pad->HasHole()
            || !IsCopperLayer( pad->GetPrincipalLayer() ) )
        {
            continue;
        }

        bool holed = false;

        for( PAD* other : pad->GetParentFootprint()->Pads() )
            holed |= other->HasHole() && pad->HitTest( other->GetPosition() );

        for( PCB_TRACK* t : b.Tracks() )
            holed |= t->Type() == PCB_VIA_T && pad->HitTest( t->GetPosition() );

        if( !underChip( pad ) )
            continue;

        const VECTOR2I size = pad->GetSize( pad->GetPrincipalLayer() );
        const int viaSize = BuildVia( b, pad->GetNetname(), pad->GetPosition(), F_Cu, B_Cu, std::nullopt, std::nullopt )
                                    .items.front()->GetBoundingBox().GetWidth();

        if( std::min( size.x, size.y ) < 2 * viaSize )
            continue;

        // The chip's ground pins go straight in to it: the pour may reach them by a single thermal spoke, or none
        for( PAD* pin : pad->GetParentFootprint()->Pads() )
        {
            const PCB_LAYER_ID on = pad->GetPrincipalLayer();

            auto ties = [&]( PCB_TRACK* t )
            {
                return t->IsOnLayer( on )
                       && ( ( pin->HitTest( t->GetStart() ) && pad->HitTest( t->GetEnd() ) )
                            || ( pin->HitTest( t->GetEnd() ) && pad->HitTest( t->GetStart() ) ) );
            };

            if( pin->GetNumber() == pad->GetNumber() || pin->GetNetCode() != pad->GetNetCode() || pin->HasHole()
                || !pin->IsOnLayer( on ) || std::ranges::any_of( b.Tracks(), ties ) )
            {
                continue;
            }

            const VECTOR2D in = -PinOutward( *pin );
            const int      width = std::max( b.GetDesignSettings().m_TrackMinWidth, StubWidth( *pin ) );
            int            dist = 0;

            while( dist <= STUB_MAX && !pad->HitTest( pin->GetPosition() + KiROUND( in * dist ) ) )
                dist += STUB_STEP;

            if( dist > STUB_MAX )
                continue;

            TRACK_REQUEST req;
            req.net = pad->GetNetname();
            req.layer = on;
            req.widthMm = pcbIUScale.IUTomm( width );
            req.points = { pin->GetPosition(), pin->GetPosition() + KiROUND( in * ( dist + width ) ) };
            req.snap45 = false;
            req.arcCorners = false;

            BUILT                    track = BuildTrack( b, req );
            std::vector<BOARD_ITEM*> items;
            std::vector<UNCHECKED>   unchecked;

            for( auto& item : track.items )
                items.push_back( item.get() );

            if( std::ranges::all_of( CheckItems( b, items, unchecked ),
                                     []( const DRC_HIT& aHit ) { return aHit.kind.EndsWith( wxS( "_margin" ) ); } ) )
            {
                for( auto& item : track.items )
                    scratch.Add( std::move( item ) );
            }
        }

        if( holed )
            continue;

        const int cols = ( size.x - viaSize ) / PAD_VIA_PITCH, rows = ( size.y - viaSize ) / PAD_VIA_PITCH; // one less than the vias

        for( int i = -cols; i <= cols; i += 2 )
        {
            for( int j = -rows; j <= rows; j += 2 )
            {
                VECTOR2I off( i * ( PAD_VIA_PITCH / 2 ), j * ( PAD_VIA_PITCH / 2 ) );
                RotatePoint( off, pad->GetOrientation() );

                BUILT                  via = BuildVia( b, pad->GetNetname(), pad->GetPosition() + off, F_Cu, B_Cu,
                                                       std::nullopt, std::nullopt );
                std::vector<UNCHECKED> unchecked;

                // Covered on the far side, or the solder of the pad runs out through it
                PCB_VIA* made = static_cast<PCB_VIA*>( via.items.front().get() );
                pad->IsOnLayer( F_Cu ) ? made->SetBackTentingMode( TENTING_MODE::TENTED )
                                       : made->SetFrontTentingMode( TENTING_MODE::TENTED );

                if( std::ranges::all_of( CheckItems( b, { made }, unchecked ),
                                         []( const DRC_HIT& aHit ) { return aHit.kind.EndsWith( wxS( "_margin" ) ); } ) )
                {
                    scratch.Add( std::move( via.items.front() ) );
                }
            }
        }
    }

    b.BuildConnectivity();

    // Plane pads: each needs a via of its net within reach, into the pour on the other layers.
    // Fast return current flows through the ground pins of a decoupling capacitor, crystal, RF
    // part or IC: their via sits at the pad, laid before the routing so tracks go round it.
    // Other pads may share a via further off on their patch of pour
    int               stitched = 0;
    std::vector<PAD*> boxed;
    std::set<PAD*>    spoked; // boxed pads without a thermal spoke: their track is one, short and on their layer
    std::vector<SEG>  lanes; ///< unrouted connections a via laid before the routing stays off
    std::vector<std::pair<SEG, PCB_LAYER_ID>> planLines; ///< ways of the plan the stub to such a via does not cut
    int               laneRoom = b.GetDesignSettings().m_MinClearance + b.GetDesignSettings().m_TrackMinWidth / 2; ///< from one of lanes to a via's edge
    std::vector<std::pair<VECTOR2I, int>> laneEnds; ///< where nets go from road to road, and the room from there to a via's edge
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

    std::set<PAD*>       sharing; ///< joined by a short track to a pad beside them that has the via
    std::map<PAD*, PAD*> atCap;   ///< supply pins of ICs led to their decoupling cap, which gets the via for both

    // A via of aPad's net joined to it by track
    auto joined = [&]( PAD* aPad )
    {
        if( sharing.count( aPad ) )
            return true;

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

    // Solder runs down a via in a pin, so none goes on a pad of its net, on either side of the board; only the heat
    // pad under a chip takes one, all of it inside
    auto onPin = [&]( const VECTOR2I& aAt, int aRadius )
    {
        return std::ranges::any_of( b.GetPads(), [&]( PAD* p )
        {
            if( p->HasHole() || !p->HitTest( aAt, aRadius ) )
                return false;

            const SHAPE_LINE_CHAIN& edge = p->GetEffectivePolygon( p->GetPrincipalLayer() )->COutline( 0 );
            return !p->HitTest( aAt ) || edge.Distance( aAt, true ) < aRadius || !underChip( p );
        } );
    };

    // A via at the nearest clear spot along aPad's axes and diagonals, off the pads, from its centre or else from points
    // along it; when there is none a pad wide
    // enough takes it in its centre, under a chip at once. aSide 1 keeps it off the side facing the rest of its part, where the part's other
    // pads are fed from; -1 keeps it on that side, under an IC's body; 0 takes either. With aStub a short straight track joins it to the pad; without, the pour
    // does, so the via must sit on aIsland, the pad's patch of pour, when that is known
    // With aJoin the via may sit up to aMax off and aJoin routes the pad to it, saying whether it could
    // With aBent the stub goes straight in under the body and ends in a slant
    auto stitch = [&]( PAD* aPad, int aSide, bool aStub, const ISLAND& aIsland, int aMax = STUB_MAX,
                       const std::function<bool( PCB_TRACK& )>& aJoin = {}, bool aBent = false )
    {
        const VECTOR2D in = aBent ? -PinOutward( *aPad ) : VECTOR2D();
        const VECTOR2D across( -in.y, in.x );
        int joins = 0;
        VECTOR2I away = aPad->GetPosition() - aPad->GetParentFootprint()->GetBoundingBox( false ).GetCenter();

        int      minWidth = b.GetDesignSettings().m_TrackMinWidth;
        double   widthMm = pcbIUScale.IUTomm( std::max( minWidth, StubWidth( *aPad ) ) );
        VECTOR2I size = aPad->GetSize( aPad->GetPrincipalLayer() );

        // The areas its net is poured in; none when the pour comes after the routing
        std::vector<const ZONE*> areas;

        for( const ZONE* zone : b.Zones() )
        {
            if( !zone->GetIsRuleArea() && zone->GetNetCode() == aPad->GetNetCode() )
                areas.push_back( zone );
        }

        const int        step = aJoin ? 10 * STUB_STEP : STUB_STEP;
        const int        along = aBent || aJoin ? 0 : std::abs( size.x - size.y ) / 2 / ALONG_STEP;
        std::vector<std::pair<int, int>> spots; ///< how far along the pad from its centre, and off it

        for( int dist = step; dist <= aMax; dist += step )
            spots.push_back( { 0, dist } );

        for( int k = 1; k <= along; ++k )
        {
            for( int dist = step; dist <= aMax; dist += step )
            {
                spots.push_back( { k * ALONG_STEP, dist } );
                spots.push_back( { -k * ALONG_STEP, dist } );
            }
        }

        spots.insert( underChip( aPad ) ? spots.begin() : spots.end(), { 0, 0 } );

        for( const auto& [shift, dist] : spots )
        {
            VECTOR2I from = size.x > size.y ? VECTOR2I( shift, 0 ) : VECTOR2I( 0, shift );
            RotatePoint( from, aPad->GetOrientation() );
            from += aPad->GetPosition();

            if( joins >= MAX_JOINS )
                break;

            for( int d = 0; d < ( aBent ? 2 * ( dist / STUB_STEP - 1 ) : 8 ); ++d )
            {
                VECTOR2I off( KiROUND( dist * std::cos( d * M_PI / 4 ) ), KiROUND( dist * std::sin( d * M_PI / 4 ) ) );
                VECTOR2I bend( 0, 0 );
                RotatePoint( off, aPad->GetOrientation() );

                if( aBent )
                {
                    const int slant = ( d / 2 + 1 ) * STUB_STEP;
                    bend = KiROUND( in * ( dist - slant ) );
                    off = bend + KiROUND( ( in + across * ( d % 2 ? -1 : 1 ) ) * slant );
                }

                if( aSide && dist > 0 && aSide * ( (int64_t) off.x * away.x + (int64_t) off.y * away.y ) < 0 )
                    continue;

                VECTOR2I at = from + off;

                // Past the edge of the pour a via would reach nothing
                if( !areas.empty()
                    && std::none_of( areas.begin(), areas.end(), [&]( const ZONE* z ) { return z->Outline()->Contains( at ); } ) )
                {
                    continue;
                }

                BUILT    via = BuildVia( b, aPad->GetNetname(), at, F_Cu, B_Cu, std::nullopt, std::nullopt );
                int      viaR = via.items.front()->GetBoundingBox().GetWidth() / 2;

                // Inside the pad only when the whole via fits within it; else clear of it
                if( dist == 0 && std::min( size.x, size.y ) < 4 * viaR )
                    break;

                if( dist > 0 && ( aPad->HitTest( at, viaR ) || onPin( at, viaR ) ) )
                    continue;

                int lane = viaR + laneRoom;

                // Routed to once the signals are down, a via need not keep off their ratsnest lines
                if( !aJoin
                    && std::any_of( lanes.begin(), lanes.end(), [&]( const SEG& l ) { return l.Distance( at ) < lane; } ) )
                {
                    continue;
                }

                if( !aJoin
                    && std::any_of( laneEnds.begin(), laneEnds.end(),
                                    [&]( const auto& e ) { return ( e.first - at ).EuclideanNorm() < viaR + e.second; } ) )
                {
                    continue;
                }

                if( !aStub && aIsland && !onIsland( static_cast<PCB_TRACK*>( via.items.front().get() ), aIsland ) )
                    continue;

                // Farther off it would not serve the pad, which would get another one
                if( !aStub && !aJoin && tight( aPad ) && !aPad->GetEffectiveShape( aPad->GetPrincipalLayer() )->Collide( at, TIGHT_REACH ) )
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
                    const PCB_LAYER_ID on = aPad->GetPrincipalLayer();
                    SHAPE_LINE_CHAIN   way( { from, at } );

                    if( aBent )
                        way.Insert( 1, from + bend );

                    if( std::any_of( planLines.begin(), planLines.end(),
                                     [&]( const auto& p ) { return p.second == on && way.Intersects( p.first ); } )
                        || std::any_of( laneEnds.begin(), laneEnds.end(),
                                        [&]( const auto& e ) { return way.Distance( e.first ) < KiROUND( widthMm * 1e6 / 2 ) + e.second; } ) )
                    {
                        continue;
                    }

                    TRACK_REQUEST req;
                    req.net = aPad->GetNetname();
                    req.layer = aPad->GetPrincipalLayer();
                    req.widthMm = widthMm;
                    req.points = way.CPoints();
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

    // A plane pad that still has to get its via
    auto needsVia = [&]( PAD* aPad )
    {
        return planePad( aPad ) && !atCap.count( aPad ) && ( tight( aPad ) || dry( aPad ) )
               && !( dry( aPad ) ? joined( aPad ) : covered( aPad, false, std::nullopt ) );
    };

    // The vias of all plane pads that have none yet
    auto stitchPads = [&]( int aMax = STUB_MAX )
    {
        for( PAD* pad : b.GetPads() )
        {
            if( !needsVia( pad ) )
                continue;

            // An IC's plane pin sits between signal pins the pour will not get between: its via is on a
            // stub, under the body where no signal fans out, outside when there is no room there
            bool ic = pad->GetParentFootprint()->Pads().size() > IC_PADS;

            if( ic )
            {
                if( !stitch( pad, -1, true, std::nullopt, aMax ) && !stitch( pad, -1, true, std::nullopt, STUB_MAX, {}, true ) )
                    stitch( pad, 1, true, std::nullopt, aMax );
            }
            else if( const bool stub = dry( pad ) || aMax > STUB_MAX; !stitch( pad, 1, stub, std::nullopt, aMax ) && stub )
            {
                stitch( pad, -1, true, std::nullopt, aMax );
            }
        }
    };

    // Pads with no spot for a via of their own near by share that of a pad beside them, by a short track that cuts no
    // line of the plan
    auto shareBeside = [&]()
    {
        for( PAD* pad : b.GetPads() )
        {
            if( !needsVia( pad ) )
                continue;

            const PCB_LAYER_ID on = pad->GetPrincipalLayer();
            std::vector<PAD*>  near;

            auto away = [&]( PAD* aOther ) { return ( aOther->GetPosition() - pad->GetPosition() ).EuclideanNorm(); };

            for( PAD* other : b.GetPads() )
            {
                if( other != pad && other->GetNetCode() == pad->GetNetCode() && other->IsOnLayer( on )
                    && away( other ) <= STUB_MAX && planePad( other ) && !needsVia( other ) )
                {
                    near.push_back( other );
                }
            }

            std::ranges::sort( near, {}, away );

            auto join = [&]( PAD* aFrom, PAD* aTo )
            {
                TRACK_REQUEST req;
                req.net = pad->GetNetname();
                req.layer = on;
                req.widthMm = pcbIUScale.IUTomm( std::max( b.GetDesignSettings().m_TrackMinWidth, StubWidth( *pad ) ) );
                req.points = { aFrom->GetPosition(), aTo->GetPosition() };
                req.arcCorners = false;

                BUILT                    track = BuildTrack( b, req );
                std::vector<BOARD_ITEM*> items;
                std::vector<UNCHECKED>   unchecked;

                for( auto& item : track.items )
                {
                    const PCB_TRACK* t = static_cast<PCB_TRACK*>( item.get() );
                    const SEG        way( t->GetStart(), t->GetEnd() );

                    if( std::ranges::any_of( planLines, [&]( const auto& p ) { return p.second == on && p.first.Intersects( way ); } ) )
                        return false;

                    items.push_back( item.get() );
                }

                for( const DRC_HIT& hit : CheckItems( b, items, unchecked ) )
                {
                    if( !hit.kind.EndsWith( wxS( "_margin" ) ) )
                        return false;
                }

                for( auto& item : track.items )
                    scratch.Add( std::move( item ) );

                return true;
            };

            for( PAD* other : near )
            {
                if( join( pad, other ) || join( other, pad ) )
                {
                    sharing.insert( pad );
                    break;
                }
            }
        }
    };

    // A pad that got one that way serves the next one, as along a row of supply pins
    auto shareVias = [&]()
    {
        size_t before;

        do
        {
            before = sharing.size();
            shareBeside();
        } while( sharing.size() > before );
    };

    // Where each net's planned lanes run: the bundles of nets that travel together, spread side by side
    std::map<int, std::vector<std::vector<SEG>>> plannedLanes;

    int lanesPlaced = 0, lanesFallback = 0, lanesSearched = 0;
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

    if( !aArgs.contains( "only_plane_net" ) && ( aArgs.value( "plan_lanes", false ) || aArgs.value( "place_lanes", true ) ) )
    {
        // Every signal link, planned together: none crosses another on its layer, so each can be laid
        // along its own plan
        std::vector<BUNDLE> bundles;
        int                 clearance = TrackClearance( b );
        bool                place = aArgs.value( "place_lanes", true );

        // The supplies that feed one IC and stay beside it, with a small pour of their own or none
        std::set<int> chipSupplies;

        if( place )
        {
            std::set<int>                       apart; ///< nets with a plane or a road
            std::map<int, std::set<FOOTPRINT*>> fed;

            for( ZONE* zone : b.Zones() )
            {
                if( !IsLocalPour( b, *zone ) )
                    apart.insert( zone->GetNetCode() );
            }

            for( const GIVEN_ROAD& road : roads )
                apart.insert( road.nets.begin(), road.nets.end() );

            for( PAD* pad : b.GetPads() )
            {
                if( pad->GetNetCode() > 0 && pad->GetParentFootprint()->Pads().size() > IC_PADS )
                    fed[pad->GetNetCode()].insert( pad->GetParentFootprint() );
            }

            for( const auto& [code, ics] : fed )
            {
                NETINFO_ITEM* net = b.FindNet( code );

                if( ics.size() != 1 || apart.count( code ) || planeNetCodes.count( code ) || kept( net ) || NetRole( b, *net ) != NET_ROLE::POWER )
                    continue;

                // One that goes farther than the IC is across is a rail
                const double               across = ( *ics.begin() )->GetBoundingBox( false ).GetSize().EuclideanNorm();
                const std::vector<CN_EDGE> links = edgesOf( code );

                if( std::ranges::all_of( links, [&]( const CN_EDGE& e ) { return ( e.GetTargetPos() - e.GetSourcePos() ).EuclideanNorm() <= across; } ) )
                {
                    chipSupplies.insert( code );
                }
            }
        }

        // Which pins a net joins depends on where there is room: every bus takes a rough road, and the trees
        // are picked again by how long the roads are
        // Only the part of the board round the pins still to be joined matters
        std::optional<BOX2I> window;

        for( const PAD* pad : b.GetPads() )
        {
            if( planeNetCodes.count( pad->GetNetCode() ) || edgesOf( pad->GetNetCode() ).empty() )
                continue;

            window = window.value_or( pad->GetBoundingBox() ).Merge( pad->GetBoundingBox() );
        }

        if( window )
            window->Inflate( KiROUND( PLAN_MARGIN * std::max( window->GetWidth(), window->GetHeight() ) ) );

        std::vector<BUNDLE> buses = FindBuses( b, {}, window );
        const TOPO_MESH     bare( b, {}, TOPO_MESH::SAMPLE, window );
        ROOM_MAP            room( bare, clearance, b.GetDesignSettings().m_NetSettings->GetDefaultNetclass()->GetTrackWidth(), PlaneLayers( b ), roads );

        for( int round = 0; round < TREE_ROUNDS; ++round )
        {
            std::erase_if( buses, [&]( const BUNDLE& bus ) { return planeNetCodes.count( bus.nets[0] ) || chipSupplies.count( bus.nets[0] ); } );
            room.Lay( buses );
            buses = FindBuses( b, [&]( const std::vector<int>& aNets, const std::vector<VECTOR2I>& aFrom, const std::vector<std::vector<VECTOR2I>>& aTo )
                                  { return room.Lengths( aNets, aFrom, aTo ); }, window );
        }

        // Whether the pads of aNet at both spots are joined, as the laid part of a pair is
        auto joined = [&]( int aNet, const VECTOR2I& aFrom, const VECTOR2I& aTo )
        {
            std::vector<BOARD_CONNECTED_ITEM*> open;

            for( PAD* pad : b.GetPads() )
            {
                if( pad->GetNetCode() == aNet && pad->GetPosition() == aFrom )
                    open.push_back( pad );
            }

            std::set<BOARD_CONNECTED_ITEM*> seen( open.begin(), open.end() );

            while( !open.empty() )
            {
                BOARD_CONNECTED_ITEM* item = open.back();
                open.pop_back();

                if( item->Type() == PCB_PAD_T && item->GetPosition() == aTo )
                    return true;

                for( BOARD_CONNECTED_ITEM* next : b.GetConnectivity()->GetConnectedItems( item ) )
                {
                    if( seen.insert( next ).second )
                        open.push_back( next );
                }
            }

            return false;
        };

        for( const BUNDLE& bus : buses )
        {
            for( size_t k = 0; k < bus.nets.size(); ++k )
            {
                // A kept or fully joined net has its tracks
                if( !planeNetCodes.count( bus.nets[k] ) && !chipSupplies.count( bus.nets[k] ) && !kept( b.FindNet( bus.nets[k] ) ) && !edgesOf( bus.nets[k] ).empty()
                    && !joined( bus.nets[k], bus.from[k], bus.to[k] ) )
                    bundles.push_back( { { bus.nets[k] }, { bus.from[k] }, { bus.to[k] }, { bus.width[k] } } );
            }
        }

        const int viaSize = b.GetDesignSettings().GetCurrentViaSize();
        const std::vector<BALL_VIA> smallVias = BallVias( b );

        // The pins of one side of a part that change layer do so together, in one straight row of vias, and
        // the links start there.  Where a plan changes layer on the way, the pin nearest to that joins the
        // row of its side, and the board is planned again
        std::map<LINK_END, VECTOR2I>           wishes; ///< link ends that change layer, and where they would alone
        std::set<LINK_END>                     stay;   ///< ends whose via was no use: the link went on where the pin is
        std::set<LINK_END>                     sealed; ///< ends at a pin closed in by the vias beside it: they start at its own via
        std::vector<BOARD_ITEM*>               rowItems;
        std::vector<std::array<PAD*, 2>>       chipPins( bundles.size(), { nullptr, nullptr } );
        std::map<PAD*, int>                    balls;    ///< of the ball grids, by how far in they are
        std::map<PAD*, PIN_EXIT>               ballVias; ///< the place each of them has for a via
        std::unique_ptr<TOPO_MESH>             meshed;
        std::vector<GIVEN_ROAD>                laned = roads; ///< with the lanes the nets got, once their junctions are laid
        std::vector<TOPO_PLAN>                 plans;
        const int                              trackWidth = bundles.empty() ? usual.GetTrackWidth() : UsualWidth( bundles );
        const auto                             turns = RoadTurns( roads, bundles, trackWidth, clearance );

        for( size_t i = 0; i < bundles.size(); ++i )
        {
            for( PAD* pad : b.GetPads() )
            {
                if( pad->GetNetCode() != bundles[i].nets[0] || pad->GetAttribute() == PAD_ATTRIB::PTH
                    || pad->GetParentFootprint()->Pads().size() <= PIN_ROW_PADS )
                    continue;

                if( pad->GetPosition() == bundles[i].from[0] )
                    chipPins[i][0] = pad;

                if( pad->GetPosition() == bundles[i].to[0] )
                    chipPins[i][1] = pad;
            }
        }

        for( const FOOTPRINT* part : b.Footprints() )
            balls.merge( BallRings( *part ) );

        // The links of each row of pins, the larger row where a link has one at both ends; they start there
        std::vector<std::vector<size_t>> pinRows;
        std::set<size_t>                 inRow;

        for( const std::vector<LINK_END>& links : LinkRows( chipPins, balls ) )
        {
            pinRows.emplace_back();

            for( auto [i, end] : links )
            {
                if( !inRow.insert( i ).second )
                    continue;

                pinRows.back().push_back( i );

                if( end )
                {
                    std::swap( bundles[i].from, bundles[i].to );
                    std::swap( chipPins[i][0], chipPins[i][1] );
                }
            }
        }

        std::vector<BUNDLE> pinLinks = bundles;

        auto addTrack = [&]( const VECTOR2I& aFrom, const VECTOR2I& aTo, PCB_LAYER_ID aLayer, int aWidth, NETINFO_ITEM* aNet ) -> BOARD_ITEM*
        {
            auto track = std::make_unique<PCB_TRACK>( &b );
            track->SetStart( aFrom );
            track->SetEnd( aTo );
            track->SetLayer( aLayer );
            track->SetWidth( aWidth );
            track->SetNet( aNet );

            BOARD_ITEM* item = track.get();
            scratch.Add( std::move( track ) );
            return item;
        };

        auto addVia = [&]( const VECTOR2I& aAt, NETINFO_ITEM* aNet ) -> BOARD_ITEM*
        {
            auto via = std::make_unique<PCB_VIA>( &b );
            via->SetPosition( aAt );
            const VIA_DIMENSION size = ViaAt( smallVias, aAt, { viaSize, b.GetDesignSettings().GetCurrentViaDrill() } );
            via->SetWidth( PADSTACK::ALL_LAYERS, size.m_Diameter );
            via->SetDrill( size.m_Drill );
            via->SetNet( aNet );

            BOARD_ITEM* item = via.get();
            scratch.Add( std::move( via ) );
            return item;
        };

        // A track is no wider than the pin it leaves, so pins side by side can all have theirs
        auto neckAt = [&]( const PAD& aPad )
        {
            const VECTOR2I size = aPad.GetSize( aPad.GetPrincipalLayer() );
            const int      width = NetWidth( b, aPad.GetNetCode() );
            return std::min( width, std::max( trackWidth, std::min( size.x, size.y ) ) );
        };

        auto addExit = [&]( const PIN_EXIT& aExit, std::vector<BOARD_ITEM*>& aItems )
        {
            for( size_t k = 1; k < aExit.way.size(); ++k )
                aItems.push_back( addTrack( aExit.way[k - 1], aExit.way[k], aExit.pad->IsOnLayer( F_Cu ) ? F_Cu : B_Cu, neckAt( *aExit.pad ), aExit.pad->GetNet() ) );
        };

        // A straight track of aWidth, as wide as their pins only within STUB_REACH of aNecks
        auto addNecked = [&]( const VECTOR2I& aFrom, const VECTOR2I& aTo, PCB_LAYER_ID aLayer, int aWidth, NETINFO_ITEM* aNet,
                              const std::vector<PAD*>& aNecks, std::vector<BOARD_ITEM*>& aItems )
        {
            std::vector<VECTOR2I> cuts = { aFrom, aTo };

            for( const PAD* pad : aNecks )
            {
                for( const VECTOR2I& at : CIRCLE( pad->GetPosition(), STUB_REACH ).Intersect( SEG( aFrom, aTo ) ) )
                    cuts.push_back( at );
            }

            std::ranges::sort( cuts, {}, [&]( const VECTOR2I& aAt ) { return ( aAt - aFrom ).SquaredEuclideanNorm(); } );

            for( size_t k = 1; k < cuts.size(); ++k )
            {
                if( cuts[k] == cuts[k - 1] )
                    continue;

                int width = aWidth;

                for( const PAD* pad : aNecks )
                {
                    if( pad->IsOnLayer( aLayer ) && ( ( cuts[k - 1] + cuts[k] ) / 2 - pad->GetPosition() ).EuclideanNorm() < STUB_REACH )
                        width = std::min( width, neckAt( *pad ) );
                }

                aItems.push_back( addTrack( cuts[k - 1], cuts[k], aLayer, width, aNet ) );
            }
        };

        auto freeWay = [&]( const PIN_EXIT& aExit )
        {
            std::vector<BOARD_ITEM*> items;
            addExit( aExit, items );
            const bool free = clear( b, items );

            for( BOARD_ITEM* item : items )
                scratch.Take( item );

            return free;
        };

        std::set<std::tuple<PAD*, int, int>> blocked; ///< pins and the spots their vias do not fit at; more rows do not free them

        auto fitsAlone = [&]( const PIN_EXIT& aExit )
        {
            const std::tuple spot( aExit.pad, aExit.way.back().x, aExit.way.back().y );

            if( blocked.count( spot ) )
                return false;

            std::vector<BOARD_ITEM*> items;
            addExit( aExit, items );
            items.push_back( addVia( aExit.way.back(), aExit.pad->GetNet() ) );
            const bool free = clear( b, items );

            for( BOARD_ITEM* item : items )
                scratch.Take( item );

            if( !free )
                blocked.insert( spot );

            return free;
        };

        auto layRow = [&]( const std::vector<PIN_EXIT>& aRow )
        {
            if( !std::ranges::all_of( aRow, fitsAlone ) )
                return false;

            std::vector<BOARD_ITEM*> items;

            for( const PIN_EXIT& exit : aRow )
            {
                addExit( exit, items );
                items.push_back( addVia( exit.way.back(), exit.pad->GetNet() ) );
            }

            if( clear( b, items ) )
            {
                rowItems.insert( rowItems.end(), items.begin(), items.end() );
                return true;
            }

            for( BOARD_ITEM* item : items )
                scratch.Take( item );

            return false;
        };

        // The road of the pad's net that comes nearest to it
        auto roadAt = [&]( const PAD& aPad )
        {
            int    nearest = -1;
            double off = std::numeric_limits<double>::max();

            for( size_t r = 0; r < roads.size(); ++r )
            {
                if( !std::ranges::count( roads[r].nets, aPad.GetNetCode() ) )
                    continue;

                for( const GIVEN_ROAD::LEG& leg : roads[r].legs )
                {
                    if( const double d = leg.line.Distance( aPad.GetPosition() ); d < off )
                    {
                        off = d;
                        nearest = int( r );
                    }
                }
            }

            return nearest;
        };

        // Whether a link leaves its pin for a road that runs there on another layer: its via belongs at the pin, on the side of the road
        auto hopAtPin = [&]( const LINK_END& aEnd ) -> std::optional<VECTOR2I>
        {
            const PAD*    pad = chipPins[aEnd.first][aEnd.second];
            const BUNDLE& link = pinLinks[aEnd.first];
            std::optional<VECTOR2I> hop;

            for( const GIVEN_ROAD& road : roads )
            {
                const int reach = road.Reach( trackWidth, clearance );

                if( !pad || !std::ranges::count( road.nets, link.nets[0] ) || ( link.to[0] - link.from[0] ).EuclideanNorm() < 2.0 * reach )
                    continue;

                for( const GIVEN_ROAD::LEG& leg : road.legs )
                {
                    if( leg.line.Distance( pad->GetPosition() ) > reach )
                        continue;

                    if( pad->IsOnLayer( leg.layer ) )
                        return {};

                    hop = leg.line.NearestPoint( pad->GetPosition() );
                }
            }

            return hop;
        };

        // A link that changes from one road to another on the other layer has its via where its two lanes cross, laid
        // before the next plan: the links run from via to via, each along one lane.  Links of a net that share a
        // stretch have it once
        std::vector<BOARD_ITEM*> junctions;

        auto padOf = [&]( int aNet, const VECTOR2I& aAt ) -> const PAD*
        {
            for( const PAD* pad : b.GetPads() )
            {
                if( pad->GetNetCode() == aNet && pad->GetPosition() == aAt )
                    return pad;
            }

            return nullptr;
        };

        // Where a lane passes a pin: straight off its part, or straight behind it, for a pin in a row,
        // and which way that is, else, or where it does not, nearest to it
        auto beside = [&]( const PAD& aPad, const SHAPE_LINE_CHAIN& aLane ) -> std::pair<VECTOR2I, std::optional<VECTOR2D>>
        {
            const VECTOR2I pin = aPad.GetPosition();
            const VECTOR2I near = aLane.NearestPoint( pin );

            if( aPad.GetParentFootprint()->Pads().size() > PIN_ROW_PADS )
            {
                const VECTOR2D outward = PinOutward( aPad );

                for( const VECTOR2D& out : { outward, -outward } )
                {
                    std::vector<SHAPE_LINE_CHAIN::INTERSECTION> hits;
                    aLane.Intersect( SEG( pin, pin + KiROUND( out * ( ( near - pin ).EuclideanNorm() + ENTRY_ASIDE ) ) ), hits );

                    // A lane over the pin itself does not lie behind it
                    if( out != outward )
                        std::erase_if( hits, [&]( const auto& aHit ) { return aPad.GetEffectiveShape()->Collide( aHit.p, viaSize / 2 + clearance ); } );

                    if( !hits.empty() )
                        return { std::ranges::min_element( hits, {}, [&]( const auto& aHit ) { return ( aHit.p - pin ).SquaredEuclideanNorm(); } )->p, out };
                }
            }

            return { near, std::nullopt };
        };

        // The way from a pin to its lane and the via there: straight off its part where the pin stands in a row, for the
        // others of the row are beside it, else square to the lane; at 45 degrees where it has to move along, by the
        // lane or by the pin.
        // The via goes through all layers, so it stands off the lanes of other nets on any of them, and the way
        // crosses none on its own: it would wall that road off
        auto layEntry = [&]( const PAD& aPad, const SHAPE_LINE_CHAIN& aLane, const LANES_GIVEN& aFound ) -> std::optional<VECTOR2I>
        {
            const VECTOR2I pin = aPad.GetPosition();
            const VECTOR2I near = aLane.NearestPoint( pin );
            const int      nearest = aLane.PathLength( near );
            const int      off = ( near - pin ).EuclideanNorm();
            const int      apart = viaSize / 2 + clearance + trackWidth / 2 - LANE_SLACK;

            auto inLanes = [&]( const SHAPE_LINE_CHAIN& aWay )
            {
                return std::ranges::any_of( aFound.lines,
                                            [&]( const LANES_GIVEN::LINE& aLine )
                                            {
                                                return aLine.net != aPad.GetNetCode()
                                                       && ( aLine.way.Distance( aWay.CLastPoint() ) < apart
                                                            || ( aLine.layer == aPad.GetPrincipalLayer() && aLine.way.Intersects( aWay ) ) );
                                            } );
            };

            auto lay = [&]( const SHAPE_LINE_CHAIN& aWay )
            {
                if( aPad.GetEffectiveShape()->Collide( aWay.CLastPoint(), viaSize / 2 + clearance ) || inLanes( aWay ) )
                    return false;

                std::vector<BOARD_ITEM*> items = { addVia( aWay.CLastPoint(), aPad.GetNet() ) };

                for( int i = 0; i < aWay.SegmentCount(); ++i )
                    items.push_back( addTrack( aWay.CSegment( i ).A, aWay.CSegment( i ).B, aPad.GetPrincipalLayer(), trackWidth, aPad.GetNet() ) );

                if( clear( b, items ) )
                {
                    junctions.insert( junctions.end(), items.begin(), items.end() );
                    return true;
                }

                for( BOARD_ITEM* item : items )
                    scratch.Take( item );

                return false;
            };

            if( const auto [foot, outward] = beside( aPad, aLane ); outward )
            {
                const VECTOR2D out = *outward;
                const BOX2I    box = aPad.GetBoundingBox();
                const double   tip = ( std::abs( out.x ) * box.GetWidth() + std::abs( out.y ) * box.GetHeight() ) / 2;
                const int      along = aLane.PathLength( foot );

                for( int aside = 0; aside <= ENTRY_ASIDE; aside += ENTRY_STEP )
                {
                    for( int place : { along + aside, along - aside } )
                    {
                        const VECTOR2I at = aLane.PointAlong( std::clamp<int>( place, 0, aLane.Length() ) );
                        const VECTOR2D way( at - pin );
                        const double   straight = way.Dot( out ) - std::abs( way.Cross( out ) );

                        for( const double before : { straight, std::min( tip, straight ) } )
                        {
                            const VECTOR2I bend = pin + KiROUND( out * before );
                            const VECTOR2I after = at - KiROUND( out * ( straight - before ) );

                            if( straight >= 0 && lay( SHAPE_LINE_CHAIN( { pin, bend, after, at } ) ) )
                                return at;
                        }
                    }
                }
            }

            if( nearest == 0 || nearest >= aLane.Length() )
                return std::nullopt;

            // The lane turns away ahead of a pin in a row: out past the tip, over at 45 degrees and square down onto it
            if( aPad.GetParentFootprint()->Pads().size() > PIN_ROW_PADS )
            {
                const VECTOR2D out = PinOutward( aPad );
                const BOX2I    box = aPad.GetBoundingBox();
                const double   tip = ( std::abs( out.x ) * box.GetWidth() + std::abs( out.y ) * box.GetHeight() ) / 2;

                for( int aside = 0; aside <= ENTRY_ASIDE; aside += ENTRY_STEP )
                {
                    for( int place : { nearest + aside, nearest - aside } )
                    {
                        const VECTOR2I at = aLane.PointAlong( std::clamp<int>( place, 0, aLane.Length() ) );
                        const VECTOR2D way( at - pin );
                        const double   ahead = way.Dot( out );
                        const VECTOR2D across = way - out * ahead;

                        if( ahead < tip || across.EuclideanNorm() < ahead - tip )
                            continue;

                        const VECTOR2I bend = pin + KiROUND( out * tip );
                        const VECTOR2I after = pin + KiROUND( out * ahead + across.Resize( ahead - tip ) );

                        if( lay( SHAPE_LINE_CHAIN( { pin, bend, after, at } ) ) )
                            return at;
                    }
                }
            }

            for( int aside = 0; aside <= ENTRY_ASIDE; aside += ENTRY_STEP )
            {
                for( int way : { 1, -1 } )
                {
                    const VECTOR2I at = aLane.PointAlong( nearest + way * aside );
                    const VECTOR2I bend = aside > off ? pin + ( at - near ).Resize( aside - off ) : near + ( pin - near ).Resize( aside );

                    if( lay( SHAPE_LINE_CHAIN( { pin, bend, at } ) ) )
                        return at;
                }
            }

            return std::nullopt;
        };

        // A net's via where it changes from lane to lane, moved aside to the nearest place where it fits, but not as far as
        // halfway to the next lane
        auto layJunction = [&]( const VECTOR2I& aAt, NETINFO_ITEM* aNet ) -> std::optional<VECTOR2I>
        {
            const int reach = LanePitch( trackWidth, clearance, viaSize ) / 2;

            for( int off = 0; off < reach; off += JUNCTION_STEP )
            {
                for( const VECTOR2I& way : { VECTOR2I( 0, -1 ), VECTOR2I( 1, 0 ), VECTOR2I( 0, 1 ), VECTOR2I( -1, 0 ),
                                             VECTOR2I( 1, -1 ), VECTOR2I( 1, 1 ), VECTOR2I( -1, 1 ), VECTOR2I( -1, -1 ) } )
                {
                    const VECTOR2I at = aAt + KiROUND( VECTOR2D( way ).Resize( off ) );
                    BOARD_ITEM*    via = addVia( at, aNet );

                    if( clear( b, { via } ) )
                    {
                        junctions.push_back( via );
                        return at;
                    }

                    scratch.Take( via );

                    if( off == 0 )
                        break;
                }
            }

            return std::nullopt;
        };

        auto cutAtJunctions = [&]( const LANES_GIVEN& aFound )
        {
            using SPOT = std::pair<int, VECTOR2I>; ///< a net and a place

            std::vector<BUNDLE>              pieces;
            std::vector<std::array<PAD*, 2>> pins;
            std::map<LINK_END, LINK_END>     endNow; ///< the ends at pins, by what they were
            std::map<SPOT, std::optional<VECTOR2I>> laid; ///< where its via stands, if it fits
            std::map<SPOT, SPOT>             group;  ///< another spot it is joined to

            auto rootOf = [&]( SPOT aSpot )
            {
                while( group.contains( aSpot ) )
                    aSpot = group[aSpot];

                return aSpot;
            };

            for( BOARD_ITEM* item : rowItems ) // the rows are laid anew round the junctions
                scratch.Take( item );

            for( size_t i = 0; i < pinLinks.size(); ++i )
            {
                const int net = pinLinks[i].nets[0];

                for( const VECTOR2I& at : aFound.junctions[i] )
                {
                    const auto [spot, isNew] = laid.try_emplace( { net, at } );

                    if( isNew )
                    {
                        spot->second = layJunction( at, b.FindNet( net ) );
                    }
                }
            }

            // A pin beside its lane, on another layer, goes straight under the road and has its via in the lane.  The
            // one with the farthest lane first: it passes the vias of the others, which can stand farther aside
            std::map<SPOT, VECTOR2I>                                          entered; ///< by pin, that via
            std::vector<std::tuple<int, const PAD*, const SHAPE_LINE_CHAIN*>> entries; ///< how far the lane is, the pin, the lane

            for( size_t i = 0; i < pinLinks.size(); ++i )
            {
                for( int end : { 0, 1 } )
                {
                    const VECTOR2I&         pin = end ? pinLinks[i].to[0] : pinLinks[i].from[0];
                    const SHAPE_LINE_CHAIN& lane = aFound.entries[i][end];

                    if( const PAD* pad = padOf( pinLinks[i].nets[0], pin ); pad && lane.PointCount() )
                        entries.push_back( { ( beside( *pad, lane ).first - pin ).EuclideanNorm(), pad, &lane } );
                }
            }

            std::ranges::stable_sort( entries, std::greater<>(), []( const auto& aEntry ) { return std::get<0>( aEntry ); } );

            for( const auto& [far, pad, lane] : entries )
            {
                const SPOT pin{ pad->GetNetCode(), pad->GetPosition() };

                if( entered.contains( pin ) )
                    continue;

                if( const auto via = layEntry( *pad, *lane, aFound ) )
                    entered[pin] = *via;
            }

            for( const auto& [pin, via] : entered )
                group[pin] = { pin.first, via };

            for( size_t i = 0; i < pinLinks.size(); ++i )
            {
                const BUNDLE&         link = pinLinks[i];
                const int             net = link.nets[0];
                std::vector<VECTOR2I> stops;

                // A link that goes elsewhere from there goes on from the via too, unless it ends before the via or away from it, as
                // for a capacitor at the pin
                auto startOf = [&]( int aEnd )
                {
                    const VECTOR2I& pin = aEnd ? link.to[0] : link.from[0];
                    const VECTOR2I& other = aEnd ? link.from[0] : link.to[0];
                    const auto      via = entered.find( { net, pin } );

                    if( via == entered.end() )
                        return pin;

                    const VECTOR2D off( via->second - pin );
                    const VECTOR2D way( other - pin );
                    const bool     beyond = way.SquaredEuclideanNorm() > off.SquaredEuclideanNorm() && way.Dot( off ) > 0;
                    return beyond || aFound.entries[i][aEnd].PointCount() ? via->second : pin;
                };

                stops.push_back( startOf( 0 ) );

                for( const VECTOR2I& at : aFound.junctions[i] )
                {
                    if( const auto& via = laid[{ net, at }] )
                        stops.push_back( *via );
                }

                stops.push_back( startOf( 1 ) );

                for( size_t k = 1; k < stops.size(); ++k )
                {
                    const bool ends[2] = { k == 1 && stops.front() == link.from[0], k + 1 == stops.size() && stops.back() == link.to[0] };
                    const auto one = rootOf( { net, stops[k - 1] } );
                    const auto two = rootOf( { net, stops[k] } );

                    if( one != two )
                    {
                        group[one] = two;
                        pieces.push_back( { { net }, { stops[k - 1] }, { stops[k] }, { link.width[0] } } );
                        pins.push_back( { ends[0] ? chipPins[i][0] : nullptr, ends[1] ? chipPins[i][1] : nullptr } );
                    }

                    for( int end : { 0, 1 } )
                    {
                        const VECTOR2I& pin = stops[end ? k : k - 1];

                        // The piece with the pin may be another link's
                        for( size_t p = 0; ends[end] && p < pieces.size(); ++p )
                        {
                            if( pieces[p].nets[0] == net && ( pieces[p].from[0] == pin || pieces[p].to[0] == pin ) )
                                endNow[{ i, end }] = { p, pieces[p].to[0] == pin };
                        }
                    }
                }
            }

            for( BOARD_ITEM* item : rowItems )
                scratch.Put( item );

            for( std::vector<size_t>& row : pinRows )
            {
                std::vector<size_t> now;

                for( size_t link : row )
                {
                    const auto at = endNow.find( { link, 0 } );

                    if( at != endNow.end() && at->second.second == 0 && !std::ranges::count( now, at->second.first ) )
                        now.push_back( at->second.first );
                }

                row = now;
            }

            std::map<LINK_END, VECTOR2I> wished;

            for( const auto& [end, wish] : wishes )
            {
                if( const auto at = endNow.find( end ); at != endNow.end() )
                    wished.emplace( at->second, wish );
            }

            for( std::set<LINK_END>* ends : { &stay, &sealed } )
            {
                std::set<LINK_END> now;

                for( const LINK_END& end : *ends )
                {
                    if( const auto at = endNow.find( end ); at != endNow.end() )
                        now.insert( at->second );
                }

                *ends = now;
            }

            wishes = wished;
            pinLinks = pieces;
            chipPins = pins;

            for( size_t r = 0; r < laned.size(); ++r )
            {
                for( size_t l = 0; l < laned[r].legs.size(); ++l )
                    laned[r].legs[l].lanes = aFound.lanes[r][l];
            }
        };

        // All lanes of a road, or a net that has not found its lane yet finds a via in it for good
        std::vector<NET_ROUTER::RESERVED> roadLanes;

        for( const GIVEN_ROAD& road : roads )
        {
            for( const GIVEN_ROAD::LEG& leg : road.legs )
            {
                for( size_t k = 0; k < road.nets.size(); ++k )
                {
                    const int              aside = LaneAside( int( k ), int( road.nets.size() ), LanePitch( trackWidth, clearance, viaSize ) );
                    const SHAPE_LINE_CHAIN lane( OffsetLine( leg.line.CPoints(), aside ) );

                    for( int s = 0; s < lane.SegmentCount(); ++s )
                        roadLanes.push_back( { lane.CSegment( s ), leg.layer, trackWidth } );
                }
            }
        }

        // A ball with others between it and the edge of its part has no way straight out
        auto inside = [&]( PAD* aPad )
        {
            const auto ball = balls.find( aPad );
            return ball != balls.end() && ball->second > 1;
        };

        // Straight out from a pin as far as aFar past its edge, on its layer
        auto wayOut = []( PAD* aPad, double aFar )
        {
            const VECTOR2I size = aPad->GetSize( aPad->GetPrincipalLayer() );
            const VECTOR2D ahead = PinOutward( *aPad ) * ( std::max( size.x, size.y ) / 2 + aFar );
            return NET_ROUTER::RESERVED{ SEG( aPad->GetPosition(), aPad->GetPosition() + KiROUND( ahead ) ), aPad->GetPrincipalLayer(), 0 };
        };

        // The ways out of the signal pins of the parts, on their layers
        auto signalWays = [&]()
        {
            std::vector<NET_ROUTER::RESERVED> ways;

            for( PAD* pad : b.GetPads() )
            {
                const int code = pad->GetNetCode();

                if( pad->GetParentFootprint()->Pads().size() <= TWO_PADS || pad->HasHole() || poured.count( code ) || chipSupplies.count( code )
                    || edgesOf( code ).empty() || inside( pad ) )
                {
                    continue;
                }

                ways.push_back( wayOut( pad, PINS_AHEAD ) );
            }

            return ways;
        };

        // The links short enough to go straight from pad to pad, on the layers both have
        auto shortLinks = [&]()
        {
            std::vector<NET_ROUTER::RESERVED> links;

            for( NETINFO_ITEM* net : b.GetNetInfo() )
            {
                if( net->GetNetCode() <= 0 || poured.count( net->GetNetCode() ) )
                    continue;

                for( const CN_EDGE& e : edgesOf( net->GetNetCode() ) )
                {
                    if( ( e.GetTargetPos() - e.GetSourcePos() ).EuclideanNorm() > CAP_REACH )
                        continue;

                    for( PCB_LAYER_ID layer : { F_Cu, B_Cu } )
                    {
                        if( e.GetSourceNode()->Parent()->IsOnLayer( layer ) && e.GetTargetNode()->Parent()->IsOnLayer( layer ) )
                            links.push_back( { SEG( e.GetSourcePos(), e.GetTargetPos() ), layer, 0 } );
                    }
                }
            }

            return links;
        };

        // The supplies of a single IC are in no plan: the shortest first, they are joined
        // off the roads before anything is planned: a plane pad has many spots for its via and a lane many ways, the
        // supply between the pins of its IC has few.  Past a signal pin they go on another layer: round it they would shut it in
        auto joinSupplies = [&]()
        {
            std::vector<NET_ROUTER::RESERVED> reserved = signalWays();

            // And on from there to where the pin is linked: a loop round the end of its way out shuts it in as well
            for( NET_ROUTER::RESERVED& way : std::vector( reserved ) )
            {
                const PAD* pin = nullptr;

                for( PAD* pad : b.GetPads() )
                {
                    if( pad->GetPosition() == way.line.A && pad->IsOnLayer( way.layer ) )
                        pin = pad;
                }

                for( const CN_EDGE& e : edgesOf( pin->GetNetCode() ) )
                {
                    if( e.GetSourceNode()->Parent() != pin && e.GetTargetNode()->Parent() != pin )
                        continue;

                    const VECTOR2I to = e.GetSourceNode()->Parent() == pin ? e.GetTargetPos() : e.GetSourcePos();

                    if( ( to - way.line.B ).Dot( way.line.B - way.line.A ) > 0 )
                        reserved.push_back( { SEG( way.line.B, to ), way.layer, 0 } );
                }
            }

            reserved.insert( reserved.end(), roadLanes.begin(), roadLanes.end() );

            struct SUPPLY_LINK
            {
                BOARD_CONNECTED_ITEM* from;
                BOARD_CONNECTED_ITEM* to;
                VECTOR2I              fromPos;
                VECTOR2I              toPos;

                double Length() const { return ( toPos - fromPos ).EuclideanNorm(); }
            };

            std::vector<SUPPLY_LINK> links;

            for( const int code : chipSupplies )
            {
                for( const CN_EDGE& e : edgesOf( code ) )
                    links.push_back( { e.GetSourceNode()->Parent(), e.GetTargetNode()->Parent(), e.GetSourcePos(), e.GetTargetPos() } );
            }

            // A pin to its cap first, the way on from there after those of all supplies
            std::ranges::stable_sort( links, {}, &SUPPLY_LINK::Length );

            std::vector<BOARD_ITEM*> laid;

            // Lays them in turn: how many found no way, and the first of these
            auto lay = [&]()
            {
                std::pair<size_t, size_t> stuck{ 0, links.size() };

                for( size_t k = 0; k < links.size(); ++k )
                {
                    const auto& [from, to, fromPos, toPos] = links[k];
                    NET_ROUTER  search( b, *from->GetNet(), arcs, {}, planeLayers );

                    search.SetReserved( reserved, clearance, LANE_CROSS_COST );
                    search.SetViaScale( SUPPLY_VIA_SCALE );
                    search.SetIntoPour( true );
                    search.SetWayOutCost( LANE_CROSS_COST ); // no via fits on the way out of a pin shut in here
                    NET_ROUTE route = search.Route( *from, fromPos, *to, toPos );

                    if( !route.failure.empty() )
                    {
                        ++stuck.first;
                        stuck.second = std::min( stuck.second, k );
                    }

                    for( auto& item : route.built.items )
                    {
                        laid.push_back( item.get() );
                        scratch.Add( std::move( item ) );
                    }
                }

                return stuck;
            };

            auto   best = links;
            size_t fewest = std::numeric_limits<size_t>::max();

            // One that finds no way past those before it goes first the next time; the order that joins most is kept
            for( size_t tries = 0; tries <= links.size(); ++tries )
            {
                const auto [missing, stuck] = lay();

                if( missing < fewest )
                {
                    fewest = missing;
                    best = links;
                }

                if( !missing )
                    return;

                for( BOARD_ITEM* item : laid )
                    scratch.Take( item );

                laid.clear();
                b.GetConnectivity()->RecalculateRatsnest();
                std::rotate( links.begin(), links.begin() + stuck, links.begin() + stuck + 1 );
            }

            links = best;
            lay();
        };

        // A supply pin whose net has a plane goes to its decoupling cap by a short track on its layer, and the
        // via down to the plane is at the cap: the current passes the cap, and the room at the pins stays free.  Each pin
        // takes a cap of its own while there is one, and no track shuts in a pin beside it or cuts a short link
        auto joinCaps = [&]()
        {
            std::vector<std::pair<PAD*, PAD*>> links;

            auto apart = []( const std::pair<PAD*, PAD*>& aLink ) { return ( aLink.first->GetPosition() - aLink.second->GetPosition() ).EuclideanNorm(); };

            for( PAD* pin : b.GetPads() )
            {
                if( pin->GetParentFootprint()->Pads().size() <= TWO_PADS || !needsVia( pin ) || NetRole( b, *pin->GetNet() ) != NET_ROLE::POWER )
                    continue;

                for( PAD* cap : b.GetPads() )
                {
                    if( cap->GetNetCode() == pin->GetNetCode() && cap->IsOnLayer( pin->GetPrincipalLayer() ) && planePad( cap )
                        && IsDecouplingCap( *cap->GetParentFootprint() ) && apart( { pin, cap } ) <= CAP_REACH )
                    {
                        links.emplace_back( pin, cap );
                    }
                }
            }

            std::ranges::stable_sort( links, {}, apart );

            std::vector<NET_ROUTER::RESERVED> others = signalWays();
            std::ranges::move( shortLinks(), std::back_inserter( others ) );

            // A plane pin beside it needs the room in front of it for a via of its own
            std::vector<PAD*> planePins;

            for( PAD* pad : b.GetPads() )
            {
                const VECTOR2I size = pad->GetSize( pad->GetPrincipalLayer() );

                // One wide enough takes its vias itself
                if( pad->GetParentFootprint()->Pads().size() > TWO_PADS && needsVia( pad ) && std::min( size.x, size.y ) < 2 * viaSize && !inside( pad ) )
                    planePins.push_back( pad );
            }

            auto shutsIn = [&]( const PCB_TRACK& aTrack )
            {
                const SEG way( aTrack.GetStart(), aTrack.GetEnd() );
                auto      crosses = [&]( const NET_ROUTER::RESERVED& aOther ) { return aTrack.IsOnLayer( aOther.layer ) && aOther.line.Intersects( way ); };

                return std::ranges::any_of( others, crosses )
                       || std::ranges::any_of( planePins, [&]( PAD* p ) { return p->GetNetCode() != aTrack.GetNetCode() && crosses( wayOut( p, viaSize + clearance ) ); } );
            };

            std::set<PAD*> taken;

            auto join = [&]( PAD* pin, PAD* cap )
            {
                NET_ROUTER search( b, *pin->GetNet(), arcs, {}, planeLayers );
                search.SetReserved( roadLanes, clearance, LANE_CROSS_COST );
                search.SetWayOutCost( LANE_CROSS_COST );
                NET_ROUTE route = search.Route( *pin, pin->GetPosition(), *cap, cap->GetPosition() );
                double    length = 0;
                bool      flat = route.failure.empty();

                for( const auto& item : route.built.items )
                {
                    const PCB_TRACK* track = static_cast<const PCB_TRACK*>( item.get() );

                    flat &= track->Type() != PCB_VIA_T && !shutsIn( *track );
                    length += track->GetLength();
                }

                if( !flat || length > CAP_DETOUR * apart( { pin, cap } ) )
                    return;

                for( auto& item : route.built.items )
                    scratch.Add( std::move( item ) );

                atCap[pin] = cap;
                taken.insert( cap );
                b.GetConnectivity()->RecalculateRatsnest();
            };

            for( const bool shared : { false, true } )
            {
                for( const auto& [pin, cap] : links )
                {
                    if( !atCap.count( pin ) && ( shared || !taken.count( cap ) ) )
                        join( pin, cap );
                }
            }
        };

        bool powered = false; ///< the plane pads have their vias
        bool shut = false;    ///< the last plan left out a link at a closed-in pin: the next one starts it at its via

        for( size_t i = 0; i < pinLinks.size(); ++i )
        {
            for( int end : { 0, 1 } )
            {
                if( const auto hop = hopAtPin( { i, end } ) )
                    wishes.emplace( LINK_END( i, end ), *hop );
            }
        }

        // The balls of a grid share out the places for vias between them before anything else takes one.  Those of the
        // planes have theirs for good, a signal's is laid when the plan leads it to another layer
        auto shareBallVias = [&]()
        {
            for( const FOOTPRINT* part : b.Footprints() )
            {
                std::vector<PAD*> asking;

                for( PAD* pad : part->Pads() )
                {
                    if( balls.count( pad ) && ( planePad( pad ) ? needsVia( pad ) : !edgesOf( pad->GetNetCode() ).empty() ) )
                        asking.push_back( pad );
                }

                std::ranges::stable_sort( asking, std::greater(), [&]( PAD* p ) { return std::pair( !planePad( p ), balls.at( p ) ); } );

                const std::vector<PIN_EXIT> exits = PlanBallVias( *part, asking, fitsAlone );

                if( !asking.empty() && exits.empty() )
                    noBallVias.insert( part->GetReference().ToStdString() );

                for( const PIN_EXIT& exit : exits )
                {
                    if( !planePad( exit.pad ) )
                    {
                        ballVias.emplace( exit.pad, exit );
                        continue;
                    }

                    std::vector<BOARD_ITEM*> items;
                    addExit( exit, items );
                    addVia( exit.way.back(), exit.pad->GetNet() );
                    sharing.insert( exit.pad );
                }
            }

            for( size_t i = 0; i < pinLinks.size(); ++i )
            {
                for( int end : { 0, 1 } )
                {
                    if( const auto exit = ballVias.find( chipPins[i][end] ); exit != ballVias.end() && balls.at( exit->first ) > BALL_ROWS_OUT )
                        wishes.emplace( LINK_END( i, end ), exit->second.way.back() );
                }
            }
        };

        if( place )
        {
            b.GetConnectivity()->RecalculateRatsnest();
            shareBallVias();
            joinSupplies();
            b.GetConnectivity()->RecalculateRatsnest();
            joinCaps();
        }

        // Among balls the vias have their places before the plan, and a full one takes long: drafts find out which links use them
        const bool balled = !balls.empty();
        bool       draft = balled;
        bool       last = balled; // of a board without balls: the rounds before only settle where links leave their pins

        for( int round = 0; round < PIN_ROW_ROUNDS || shut; ++round )
        {
            shut = false;
            draft &= round + 1 < PIN_ROW_ROUNDS;
            last |= round + 1 >= PIN_ROW_ROUNDS;

            for( BOARD_ITEM* item : rowItems )
                scratch.Take( item );

            rowItems.clear();
            blocked.clear();
            bundles = pinLinks;

            std::vector<PIN_EXIT>    pins;
            std::map<PAD*, VECTOR2I> starts;

            std::set<PAD*>           asked;

            for( const auto& [end, wish] : wishes )
            {
                if( PAD* pad = chipPins[end.first][end.second]; asked.insert( pad ).second )
                {
                    if( !balls.count( pad ) )
                        pins.push_back( { pad, wish, {}, roadAt( *pad ) } );
                    else if( const auto exit = ballVias.find( pad ); exit != ballVias.end() && layRow( { exit->second } ) )
                        starts[pad] = exit->second.way.back();
                }
            }

            std::set<PAD*> passing;

            for( const std::array<PAD*, 2>& ends : chipPins )
            {
                for( PAD* pad : ends )
                {
                    if( pad && !asked.count( pad ) && !balls.count( pad ) )
                        passing.insert( pad );
                }
            }

            for( const PIN_EXIT& exit : PlanPinRows( b, pins, passing, viaSize + clearance, trackWidth + clearance, viaSize / 2 + clearance, layRow, freeWay ) )
            {
                starts[exit.pad] = exit.way.back();
            }

            for( size_t i = 0; i < bundles.size(); ++i )
            {
                for( int end : { 0, 1 } )
                {
                    const auto      at = starts.find( chipPins[i][end] );
                    VECTOR2I&       near = end ? bundles[i].to[0] : bundles[i].from[0];
                    const VECTOR2I& far = end ? bundles[i].from[0] : bundles[i].to[0];

                    // Out past the vias beside it every link starts at the pin's own via; one that stays on its
                    // layer and does not go that way, to a capacitor at the pin say, starts at the pin
                    if( at != starts.end() && ( wishes.count( { i, end } ) || ( far - at->second ).EuclideanNorm() < ( far - near ).EuclideanNorm() ) )
                        near = at->second;
                }
            }

            LANES_GIVEN found;
            found.draft = draft;
            found.last = last;

            for( const BUNDLE& link : pinLinks )
            {
                const PAD* ends[2] = { padOf( link.nets[0], link.from[0] ), padOf( link.nets[0], link.to[0] ) };
                found.pins.push_back( { ends[0] ? ends[0]->GetLayerSet() : LSET::AllCuMask(), ends[1] ? ends[1]->GetLayerSet() : LSET::AllCuMask() } );
                found.pads.push_back( { ends[0], ends[1] } );
            }

            meshed = std::make_unique<TOPO_MESH>( b, turns, TOPO_MESH::SAMPLE, window );
            plans = RouteSketch( *meshed, bundles, clearance, viaSize, PlaneLayers( b ), pinRows, laned, &found );

            bool               changed = false;
            std::set<LINK_END> laid, used;

            for( size_t i = 0; place && i < bundles.size(); ++i )
            {
                const TOPO_PLAN&      plan = plans[i];
                std::vector<VECTOR2I> spots;
                BuildLanes( *meshed, plan, bundles[i], trackWidth + clearance, &spots );

                for( int end : { 0, 1 } )
                {
                    PAD* pad = chipPins[i][end];

                    if( !draft && !plan.found && starts.count( pad ) && wishes.emplace( LINK_END( i, end ), starts[pad] ).second )
                    {
                        sealed.insert( { i, end } );
                        changed = shut = true;
                    }

                    if( !plan.found || !starts.count( pad ) || !wishes.count( { i, end } ) )
                        continue;

                    if( plan.steps.empty() )
                    {
                        // Side by side with the other end: the via is of use when that is another via, to pass under
                        // what lies between them, or a pad on another layer
                        const VECTOR2I at = end ? bundles[i].from[0] : bundles[i].to[0];
                        const auto     other = std::ranges::find( meshed->Nodes(), at, &TOPO_NODE::pos );
                        const auto     hop = starts.find( chipPins[i][1 - end] );

                        laid.insert( { i, end } );

                        if( ( hop != starts.end() && hop->second == at )
                            || ( other != meshed->Nodes().end() && !( other->layers & pad->GetLayerSet() ).any() ) )
                            used.insert( { i, end } );

                        continue;
                    }

                    if( sealed.count( { i, end } ) )
                        continue;

                    laid.insert( { i, end } );

                    int layer = end ? plan.steps.back().layer : plan.steps.front().layer;

                    if( !end && !plan.changes.empty() && plan.changeAt.front() == 0 )
                        layer = plan.changes.front().fromLayer;

                    if( end && !plan.changes.empty() && plan.changeAt.back() == plan.steps.size() )
                        layer = plan.changes.back().toLayer;

                    if( !pad->IsOnLayer( meshed->LayerId( layer ) ) )
                        used.insert( { i, end } );
                }

                // The two ends take the first and the last change; a single one goes to the end nearest to it
                auto off = [&]( int aEnd, const VECTOR2I& aSpot )
                { return ( aSpot - ( aEnd ? bundles[i].to[0] : bundles[i].from[0] ) ).EuclideanNorm(); };

                for( int end : { 0, 1 } )
                {
                    PAD* pad = chipPins[i][end];

                    if( spots.empty() || !pad || laid.count( { i, end } ) || stay.count( { i, end } ) )
                        continue;

                    const VECTOR2I spot = end ? spots.back() : spots.front();

                    if( spots.size() == 1 && off( end, spot ) > off( 1 - end, spot ) && !laid.count( { i, 1 - end } ) )
                        continue;

                    changed |= wishes.emplace( LINK_END( i, end ), spot ).second;
                }
            }

            for( const LINK_END& end : laid )
            {
                if( !used.count( end ) && !hopAtPin( end ) )
                {
                    wishes.erase( end );
                    stay.insert( end );
                    changed = true;
                }
            }

            // The vias down to the planes stand off the roads and off the lanes and rows of this plan, at their pads;
            // where a pad has no such spot the via takes the nearest free one, and the next plan leads the lanes round it
            if( place && !powered && ( round == PLANE_VIA_ROUND || !changed ) )
            {
                const int looseRoom = std::exchange( laneRoom, clearance + trackWidth / 2 );
                int       widest = 0; ///< of the roads

                for( const NET_ROUTER::RESERVED& lane : roadLanes )
                    lanes.push_back( lane.line );

                for( const GIVEN_ROAD& road : roads )
                {
                    const int pitch = LanePitch( trackWidth, clearance, viaSize );
                    widest = std::max( widest, pitch * int( road.nets.size() ) );

                    for( const GIVEN_ROAD::LEG& leg : road.legs )
                    {
                        for( size_t k = 0; k < road.nets.size(); ++k )
                        {
                            const int              aside = LaneAside( int( k ), int( road.nets.size() ), pitch );
                            const SHAPE_LINE_CHAIN lane( OffsetLine( leg.line.CPoints(), aside ) );

                            // A net that goes on on another layer has its via there
                            for( const VECTOR2I& end : { lane.CPoint( 0 ), lane.CLastPoint() } )
                                laneEnds.emplace_back( end, clearance + viaSize / 2 );
                        }
                    }
                }

                // The way straight out of a chip's pin: a via there sends its net round it, or to the other side
                std::vector<SEG> waysOut;

                for( const std::array<PAD*, 2>& ends : chipPins )
                {
                    for( PAD* pad : ends )
                    {
                        if( !pad || inside( pad ) )
                            continue;

                        const VECTOR2I size = pad->GetSize( pad->GetPrincipalLayer() );
                        const VECTOR2D ahead = PinOutward( *pad ) * ( std::max( size.x, size.y ) / 2 + PINS_AHEAD );

                        waysOut.emplace_back( pad->GetPosition(), pad->GetPosition() + KiROUND( ahead ) );
                        planLines.emplace_back( waysOut.back(), pad->GetPrincipalLayer() );
                    }
                }

                lanes.insert( lanes.end(), waysOut.begin(), waysOut.end() );

                const LSEQ stack = b.GetEnabledLayers().CuStack();

                // Where a link of the plan crosses a mesh edge: the middle of its stretch of it
                auto placeOf = [&]( const TOPO_PLAN::STEP& aStep )
                {
                    const TOPO_EDGE& edge = meshed->Edges()[aStep.edge];
                    const VECTOR2I   a = meshed->Nodes()[edge.a].pos;
                    const VECTOR2I   along = meshed->Nodes()[edge.b].pos - a;

                    if( aStep.slotHi <= aStep.slotLo )
                        return a + along / 2;

                    return a + along.Resize( ( aStep.slotLo + aStep.slotHi ) / 2 );
                };

                // A stub across a road would wall it off for the whole bus
                for( const NET_ROUTER::RESERVED& lane : roadLanes )
                    planLines.emplace_back( lane.line, lane.layer );

                // And one across a short link sends that round a whole part
                for( const NET_ROUTER::RESERVED& link : shortLinks() )
                    planLines.emplace_back( link.line, link.layer );

                const size_t lasting = planLines.size();

                for( size_t i = 0; i < bundles.size(); ++i )
                {
                    if( !plans[i].found )
                        lanes.emplace_back( bundles[i].from[0], bundles[i].to[0] );

                    for( const auto& [net, list] : BuildLanes( *meshed, plans[i], bundles[i], trackWidth + clearance ) )
                    {
                        for( const std::vector<SEG>& lane : list )
                            lanes.insert( lanes.end(), lane.begin(), lane.end() );
                    }

                    if( plans[i].steps.empty() )
                        continue;

                    planLines.emplace_back( SEG( bundles[i].from[0], placeOf( plans[i].steps.front() ) ), stack[plans[i].steps.front().layer] );
                    planLines.emplace_back( SEG( placeOf( plans[i].steps.back() ), bundles[i].to[0] ), stack[plans[i].steps.back().layer] );

                    // The line of the link through its places on the edges, where it stays on one layer
                    for( size_t j = 1; j < plans[i].steps.size(); ++j )
                    {
                        const TOPO_PLAN::STEP& from = plans[i].steps[j - 1];
                        const TOPO_PLAN::STEP& to = plans[i].steps[j];

                        if( from.layer == to.layer )
                            planLines.emplace_back( SEG( placeOf( from ), placeOf( to ) ), stack[to.layer] );
                    }
                }

                // A stub across a planned line walls that net in: first the spots whose stub cuts none, and past a
                // road only what has no neighbour to share with
                b.GetConnectivity()->RecalculateRatsnest();
                stitchPads();
                b.GetConnectivity()->RecalculateRatsnest();
                shareVias();
                stitchPads( STUB_MAX + widest );

                planLines.resize( lasting ); // the roads, the ways out and the short links stay
                b.GetConnectivity()->RecalculateRatsnest();
                stitchPads();
                b.GetConnectivity()->RecalculateRatsnest();
                shareVias();

                // A pad under a road gets its via past the edge of the road
                b.GetConnectivity()->RecalculateRatsnest();
                stitchPads( STUB_MAX + widest );

                // The next round lays the stubs of the pin rows anew, so they do not shut in the pin beside them
                for( BOARD_ITEM* item : rowItems )
                    scratch.Take( item );

                rowItems.clear();

                // A lone net is planned round a via in its way, a bus is not: only the roads and the ways out count now
                lanes = waysOut;

                for( const NET_ROUTER::RESERVED& lane : roadLanes )
                    lanes.push_back( lane.line );

                for( const int reach : { STUB_MAX, STUB_MAX + widest } )
                {
                    b.GetConnectivity()->RecalculateRatsnest();
                    stitchPads( reach );
                    b.GetConnectivity()->RecalculateRatsnest();
                    shareVias();
                }

                lanes.clear();
                laneEnds.clear();
                planLines.clear();
                laneRoom = looseRoom;
                b.GetConnectivity()->RecalculateRatsnest();
                stitchPads();
                b.GetConnectivity()->RecalculateRatsnest();

                // A pin whose cap found no spot for a via gets its own after all
                for( const auto& [pin, cap] : std::exchange( atCap, {} ) )
                {
                    if( !needsVia( cap ) )
                        sharing.insert( pin );
                }

                stitchPads();
                powered = true;
                changed = true;
            }

            if( place && draft == balled && junctions.empty() && ( round == JUNCTION_ROUND || !changed ) && !found.junctions.empty() )
            {
                cutAtJunctions( found );
                changed = !junctions.empty();
            }

            if( !draft && ( !changed || ( balled && !shut ) ) )
            {
                if( last )
                    break;

                last = true;
            }

            draft &= changed;
        }

        const TOPO_MESH& mesh = *meshed;

        auto padAt = [&]( int aNet, const VECTOR2I& aAt, PCB_LAYER_ID aLayer )
        {
            for( PAD* pad : b.GetPads() )
            {
                if( pad->GetNetCode() == aNet && pad->GetPosition() == aAt && pad->IsOnLayer( aLayer ) )
                    return true;
            }

            return false;
        };

        // A straight join crosses no edge, so it lies on the outer layer both pins have
        auto joinLayer = [&]( const BUNDLE& aLink )
        {
            return padAt( aLink.nets[0], aLink.from[0], F_Cu ) && padAt( aLink.nets[0], aLink.to[0], F_Cu ) ? F_Cu : B_Cu;
        };

        auto pitchFor = [&]( const TOPO_PLAN& )
        {
            return trackWidth + clearance;
        };

        // Every lane is worked out first: one that has to be searched for keeps out of the room of the
        // lanes still to be laid
        std::vector<decltype( BuildLanes( mesh, plans[0], bundles[0], 0, nullptr ) )> planned( bundles.size() );
        std::vector<std::vector<VECTOR2I>>                      viaSpots( bundles.size() );
        std::vector<std::vector<std::pair<SEG, PCB_LAYER_ID>>>  reserve( bundles.size() );

        for( size_t i = 0; i < bundles.size(); ++i )
        {
            planned[i] = BuildLanes( mesh, plans[i], bundles[i], pitchFor( plans[i] ), &viaSpots[i] );

            for( const auto& [net, list] : planned[i] )
            {
                PCB_LAYER_ID on = joinLayer( bundles[i] );

                if( !plans[i].changes.empty() )
                    on = mesh.LayerId( plans[i].changes.front().fromLayer );
                else if( !plans[i].steps.empty() )
                    on = mesh.LayerId( plans[i].steps.front().layer );

                for( const std::vector<SEG>& lane : list )
                {
                    for( const SEG& s : lane )
                    {
                        reserve[i].emplace_back( s, on );

                        auto via = std::find( viaSpots[i].begin(), viaSpots[i].end(), s.B );

                        if( via != viaSpots[i].end() && size_t( via - viaSpots[i].begin() ) < plans[i].changes.size() )
                            on = mesh.LayerId( plans[i].changes[via - viaSpots[i].begin()].toLayer );
                    }
                }
            }
        }

        const bool together = place;

        // Every lane is drawn as the plan has it, then laid where it keeps the board's rules
        if( together )
        {
            const std::vector<PCB_LAYER_ID> copper = b.GetEnabledLayers().CuStack();
            std::vector<TOPO_PLAN>          wanted = plans;
            std::vector<std::pair<size_t, std::vector<BOARD_ITEM*>>> late; ///< the lanes not laid as drawn, and what they were

            for( size_t i = 0; i < bundles.size(); ++i )
                wanted[i].found &= !planeNetCodes.count( bundles[i].nets[0] );

            const std::vector<DRAWN_LINK> drawn = DrawPlan( mesh, bundles, wanted, clearance, viaSize );

            // Lays the lanes aDrawn of the links aWhich, and gives back those the board's rules refuse
            auto lay = [&]( const std::vector<size_t>& aWhich, const std::vector<TOPO_PLAN>& aPlans, const std::vector<DRAWN_LINK>& aDrawn )
            {
                std::vector<std::pair<size_t, std::vector<BOARD_ITEM*>>> refused;

                // Those with all their room first; then whichever of the rest still fits
                for( bool roomy : { true, false } )
                {
                    for( size_t n = 0; n < aWhich.size(); ++n )
                    {
                        const size_t      i = aWhich[n];
                        const DRAWN_LINK& lane = aDrawn[n];

                        if( !aPlans[n].found || ( lane.drawn && lane.missing <= LANE_ROOM_SLACK ) != roomy )
                            continue;

                        NETINFO_ITEM*            net = b.FindNet( bundles[i].nets[0] );
                        std::vector<BOARD_ITEM*> items;

                        auto put = [&]( const std::vector<PAD*>& aNecks )
                        {
                            for( const DRAWN_LINK::RUN& run : lane.runs )
                            {
                                for( size_t k = 1; k < run.points.size(); ++k )
                                    addNecked( run.points[k - 1], run.points[k], copper[run.layer], bundles[i].width[0], net, aNecks, items );
                            }

                            for( const VECTOR2I& at : lane.vias )
                            {
                                if( std::ranges::none_of( b.Tracks(), [&]( const PCB_TRACK* t ) { return t->Type() == PCB_VIA_T && t->GetPosition() == at && t->GetNet() == net; } ) )
                                    items.push_back( addVia( at, net ) );
                            }

                            return lane.drawn && clear( b, items );
                        };

                        bool laid = put( {} );

                        // One too wide to leave its pins between their neighbours does so at the width of the pins
                        if( std::vector<PAD*> necks; !laid && lane.drawn )
                        {
                            for( PAD* pad : b.GetPads() )
                            {
                                if( pad->GetNet() == net && neckAt( *pad ) < bundles[i].width[0] )
                                    necks.push_back( pad );
                            }

                            if( !necks.empty() )
                            {
                                for( BOARD_ITEM* item : items )
                                    scratch.Take( item );

                                items.clear();
                                laid = put( necks );
                            }
                        }

                        if( laid )
                        {
                            for( BOARD_ITEM* item : items )
                                held.insert( item->m_Uuid );

                            ++lanesPlaced;
                            continue;
                        }

                        for( BOARD_ITEM* item : items )
                            scratch.Take( item );

                        refused.emplace_back( i, lane.drawn ? items : std::vector<BOARD_ITEM*>() );
                    }
                }

                return refused;
            };

            std::vector<size_t> all( bundles.size() );
            std::iota( all.begin(), all.end(), 0 );
            late = lay( all, wanted, drawn );

            // Takes the lane of aNet off again: it has only aWithout then
            auto undo = [&]( NETINFO_ITEM* aNet, const std::vector<PCB_TRACK*>& aWithout )
            {
                const std::vector<PCB_TRACK*> now = tracksOf( aNet->GetNetCode(), false );

                for( PCB_TRACK* t : now )
                {
                    if( !std::ranges::count( aWithout, t ) )
                        scratch.Take( t );
                }

                for( PCB_TRACK* t : aWithout )
                {
                    if( !std::ranges::count( now, t ) )
                        scratch.Put( t );
                }

                return false;
            };

            // Whether what aNet has besides aWithout, its lane as it is now, keeps the rules; else it is taken off
            auto sound = [&]( std::vector<BOARD_ITEM*>& aLane, NETINFO_ITEM* aNet, const std::vector<PCB_TRACK*>& aWithout )
            {
                aLane.clear();

                for( PCB_TRACK* t : tracksOf( aNet->GetNetCode(), false ) )
                {
                    if( !std::ranges::count( aWithout, t ) )
                        aLane.push_back( t );
                }

                return ( !aLane.empty() && clear( b, aLane ) ) || undo( aNet, aWithout );
            };

            // A lane that breaks a rule at a spot keeps the rest of its way: what it comes too near to is shoved aside,
            // else the lane is cut open there
            auto keepRest = [&]( std::vector<BOARD_ITEM*>& aLane, NETINFO_ITEM* aNet, std::vector<GAP>& aGaps )
            {
                const std::vector<PCB_TRACK*> without = tracksOf( aNet->GetNetCode(), false );
                std::vector<BOARD_ITEM*>      near;
                std::vector<PCB_TRACK*>       movable;
                std::vector<UNCHECKED>        unchecked;

                for( BOARD_ITEM* item : aLane )
                    scratch.Put( item );

                const std::vector<PCB_TRACK*> with = tracksOf( aNet->GetNetCode(), false );

                for( const DRC_HIT& hit : CheckItems( b, aLane, unchecked ) )
                {
                    for( const KIID& id : hit.items )
                    {
                        BOARD_ITEM* item = b.ResolveItem( id, true );

                        if( item && !hit.kind.EndsWith( wxS( "_margin" ) ) && !std::ranges::count( with, item ) && !std::ranges::count( near, item ) )
                            near.push_back( item );
                    }
                }

                for( BOARD_ITEM* item : near )
                {
                    if( ( item->Type() == PCB_TRACE_T || item->Type() == PCB_VIA_T ) && scratch.Created( item ) )
                        movable.push_back( static_cast<PCB_TRACK*>( item ) );
                }

                if( !near.empty() && movable.size() == near.size()
                    && ShoveAside( b, aLane, movable, [&]( BOARD_ITEM* aItem ) { return scratch.Created( aItem ); } ) && clear( b, aLane ) )
                {
                    return true;
                }

                // Each of its pieces: where others of the net join it the lane is several chains
                for( BOARD_ITEM* item : aLane )
                {
                    if( std::ranges::count( tracksOf( aNet->GetNetCode(), false ), item ) )
                        cutClear( static_cast<PCB_TRACK*>( item ), near, nullptr, aGaps );
                }

                if( aGaps.empty() )
                    return undo( aNet, without );

                return sound( aLane, aNet, without );
            };

            // Leads a lane round where it was cut open.  Where there is no way round, the gap is left open for the steps
            // that make way
            auto mend = [&]( std::vector<BOARD_ITEM*>& aLane, NETINFO_ITEM* aNet, const std::vector<GAP>& aGaps, bool& aWhole )
            {
                std::vector<PCB_TRACK*> without = tracksOf( aNet->GetNetCode(), false );
                std::erase_if( without, [&]( PCB_TRACK* t ) { return std::ranges::count( aLane, t ) > 0; } );
                aWhole = true;

                for( const GAP& gap : aGaps )
                {
                    BOARD_CONNECTED_ITEM* ends[2] = { endOf( gap, 0 ), endOf( gap, 1 ) };

                    if( !ends[0] || !ends[1] )
                        return undo( aNet, without );

                    NET_ROUTER search( b, *aNet, arcs, {}, planeLayers );
                    search.SetRoads( roads, false );
                    search.SetViaScale( PLAN_VIA_SCALE );

                    NET_ROUTE route = search.Route( *ends[0], gap.at[0], *ends[1], gap.at[1] );

                    if( !route.failure.empty() )
                    {
                        aWhole = false;
                        continue;
                    }

                    for( auto& item : route.built.items )
                        scratch.Add( std::move( item ) );

                    trimTail( aNet->GetNetCode(), gap.at[0] );
                    trimTail( aNet->GetNetCode(), gap.at[1] );
                }

                return sound( aLane, aNet, without );
            };

            // The good parts of all of them are laid before any is led round a spot, so that no way round takes the place
            // of another lane; those with the most of their way along a road first
            std::map<size_t, std::vector<GAP>> cuts;

            std::ranges::stable_sort( late, std::greater<>(),
                                      [&]( const auto& aLane )
                                      {
                                          return std::ranges::count_if( plans[aLane.first].steps, []( const TOPO_PLAN::STEP& s ) { return s.lane.has_value(); } );
                                      } );

            for( auto& [i, lane] : late )
            {
                std::vector<GAP> gaps;

                if( !lane.empty() && keepRest( lane, b.FindNet( bundles[i].nets[0] ), gaps ) )
                    cuts.emplace( i, std::move( gaps ) );
            }

            for( auto& [i, lane] : late )
            {
                const int                 net = bundles[i].nets[0];
                NET_ROUTER                search( b, *b.FindNet( net ), arcs, {}, planeLayers );
                std::vector<PCB_LAYER_ID> layers;
                BOARD_CONNECTED_ITEM*     ends[2] = { nullptr, nullptr };

                bool                      whole = false;

                if( cuts.count( i ) && mend( lane, b.FindNet( net ), cuts[i], whole ) )
                {
                    for( BOARD_ITEM* item : lane )
                        held.insert( item->m_Uuid );

                    whole ? ++lanesPlaced : ++lanesFallback;
                    continue;
                }

                for( const auto& [seg, on] : reserve[i] )
                    layers.push_back( on );

                if( planned[i][net].front().size() != layers.size() )
                    layers.clear();

                for( int end : { 0, 1 } )
                {
                    const VECTOR2I& at = end ? bundles[i].to[0] : bundles[i].from[0];

                    for( PAD* pad : b.GetPads() )
                    {
                        if( pad->GetNetCode() == net && pad->GetPosition() == at )
                            ends[end] = pad;
                    }

                    for( PCB_TRACK* via : b.Tracks() )
                    {
                        if( via->Type() == PCB_VIA_T && via->GetNetCode() == net && via->GetPosition() == at )
                            ends[end] = via;
                    }
                }

                if( !ends[0] || !ends[1] )
                    continue;

                search.SetLanes( { planned[i][net].front() }, layers );
                search.SetRoads( roads, false );

                NET_ROUTE route = search.Route( *ends[0], bundles[i].from[0], *ends[1], bundles[i].to[0] );

                for( auto& item : route.built.items )
                    scratch.Add( std::move( item ) );

                route.failure.empty() ? ++lanesSearched : ++lanesFallback;
            }
        }

        for( size_t i = 0; i < bundles.size(); ++i )
        {
            std::vector<VECTOR2I>& viaPts = viaSpots[i];
            auto&                  lanes = planned[i];

            // A net whose lane is not laid is routed along it
            for( auto& [net, list] : lanes )
                plannedLanes[net].insert( plannedLanes[net].end(), list.begin(), list.end() );

            if( !place || together )
                continue;

            // The lanes become tracks only when the whole plan stays on one layer (a bundle that has to
            // swap two nets is laid as far as its lanes stay clear); the pins at both
            // ends must have copper there. A lane whose tracks break a clearance is not laid: its net
            // is routed like any other.
            // A net alone may change layer where its plan does
            bool viaPlan = bundles[i].nets.size() == 1 && !plans[i].changes.empty();
            bool direct = plans[i].steps.empty();
            bool oneLayer = plans[i].found;

            for( const auto& s : plans[i].steps )
                oneLayer &= viaPlan || s.layer == plans[i].steps.front().layer;

            bool         early = viaPlan && plans[i].changeAt.front() == 0;
            PCB_LAYER_ID layer = !oneLayer || direct ? UNDEFINED_LAYER : mesh.LayerId( early ? plans[i].changes.front().fromLayer : plans[i].steps.front().layer );
            PCB_LAYER_ID endLayer = viaPlan ? mesh.LayerId( plans[i].changes.back().toLayer ) : layer;

            // A straight join crosses no edge, so it lies on the outer layer both pins have
            if( direct && oneLayer )
                layer = endLayer = joinLayer( bundles[i] );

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

                // A lane that cannot be laid straight is searched for now, in plan order, near its line:
                // left for later, other nets take the room it was planned through
                auto searched = [&]( const std::vector<SEG>& aLane, PCB_LAYER_ID aOn )
                {
                    PAD* ends[2] = { nullptr, nullptr };

                    for( PAD* pad : b.GetPads() )
                    {
                        if( pad->GetNetCode() == net && pad->GetPosition() == bundles[i].from[k] )
                            ends[0] = pad;

                        if( pad->GetNetCode() == net && pad->GetPosition() == bundles[i].to[k] )
                            ends[1] = pad;
                    }

                    if( !ends[0] || !ends[1] )
                        return false;

                    NET_ROUTER search( b, *b.FindNet( net ), arcs, {}, planeLayers );

                    search.SetLanes( { aLane }, aOn == UNDEFINED_LAYER ? std::vector<PCB_LAYER_ID>() : std::vector( aLane.size(), aOn ) );

                    std::vector<NET_ROUTER::RESERVED> others;

                    for( size_t j = i + 1; j < reserve.size(); ++j )
                    {
                        if( bundles[j].nets[0] != net )
                            {
                            for( const auto& [seg, on] : reserve[j] )
                                others.push_back( { seg, on, bundles[j].width[0] } );
                        }
                    }

                    search.SetReserved( std::move( others ), clearance );

                    NET_ROUTE route = search.Route( *ends[0], bundles[i].from[k], *ends[1], bundles[i].to[k] );

                    if( !route.failure.empty() )
                        return false;

                    for( auto& item : route.built.items )
                    {
                        bundleItems.push_back( item.get() );
                        scratch.Add( std::move( item ) );
                    }

                    return true;
                };

                // Crystal and RF feeds run as direct as they can, not along squared legs: the search does that
                std::optional<NET_ROLE> role = NetRole( b, *b.FindNet( net ) );
                bool                    feed = role == NET_ROLE::CLOCK || role == NET_ROLE::RF;

                if( !oneLayer || feed || !padAt( net, bundles[i].from[k], layer ) || !padAt( net, bundles[i].to[k], endLayer ) )
                {
                    for( const std::vector<SEG>& lane : at->second )
                    {
                        std::vector<SEG> direct = { SEG( bundles[i].from[k], bundles[i].to[k] ) };

                        searched( feed ? direct : lane, UNDEFINED_LAYER ) ? ++lanesSearched : ++lanesFallback;
                    }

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

                    for( int pass = 0; pass < LANE_PASSES && !laid; ++pass )
                    {
                        items.clear();
                        // The planned line stays as it is; its 45 degree form is what gets laid
                        std::vector<VECTOR2I> drawn = pts;
                        Octilinear( drawn );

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

                        for( size_t v = 0; v + 1 < drawn.size(); ++v )
                        {
                            auto t = std::make_unique<PCB_TRACK>( &b );

                            inside |= hop && drawn[v] == hopIn;
                            t->SetStart( drawn[v] );
                            t->SetEnd( drawn[v + 1] );
                            t->SetWidth( bundles[i].width[k] );
                            t->SetLayer( viaPlan ? current : inside ? otherLayer : layer );
                            auto crossed = std::find( viaPts.begin(), viaPts.end(), drawn[v + 1] );

                            if( viaPlan && crossed != viaPts.end() )
                                current = mesh.LayerId( plans[i].changes[crossed - viaPts.begin()].toLayer );

                            inside &= !( hop && drawn[v + 1] == hopOut );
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

                        // A long leg's corner bulges far off the line: halve the leg, so the corner is half as big
                        if( ( pts[seg + 1] - pts[seg] ).EuclideanNorm() > LANE_MIN_LEG )
                        {
                            pts.insert( pts.begin() + seg + 1, ( pts[seg] + pts[seg + 1] ) / 2 );
                            continue;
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

                    if( !laid && searched( lane, viaPlan || hopped.count( net ) ? UNDEFINED_LAYER : layer ) )
                    {
                        ++lanesSearched;
                        continue;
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

        if( lanesPlaced || lanesSearched )
            b.BuildConnectivity();
    }

    // The nets to route: power and ground first, then the shortest
    std::vector<NETINFO_ITEM*> nets;
    std::map<int, double>      length;
    std::map<int, int>         wanted; ///< connections of each net if nothing were routed
    json                       planeNets = json::array();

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

    b.GetConnectivity()->RecalculateRatsnest();

    for( NETINFO_ITEM* net : nets )
    {
        for( const CN_EDGE& e : edgesOf( net->GetNetCode() ) )
            lanes.emplace_back( e.GetSourcePos(), e.GetTargetPos() );
    }

    stitchPads();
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
    BOX2I searched;           ///< all that the searches of routeNet looked at, until cleared
    bool  stretches = false;  ///< of a net in the way only the stretch in the way is taken up, not all of it
    bool  mayLeave = false;   ///< a net that finds no way on its road is routed anywhere

    // The run of track aTrack belongs to, from one pad or junction to the next
    auto stretchOf = [&]( PCB_TRACK* aTrack )
    {
        std::vector<PCB_TRACK*> run{ aTrack };
        std::vector<PCB_TRACK*> own = tracksOf( aTrack->GetNetCode(), false );
        const std::vector<PAD*> pads = b.GetPads();

        for( size_t i = 0; i < run.size(); ++i )
        {
            const LSET   on = run[i]->GetLayerSet();
            const size_t ways = run[i]->Type() == PCB_VIA_T ? 2 : 1;

            for( const VECTOR2I& end : { run[i]->GetStart(), run[i]->GetEnd() } )
            {
                if( std::any_of( pads.begin(), pads.end(),
                                 [&]( PAD* p )
                                 {
                                     return p->GetNetCode() == aTrack->GetNetCode() && ( p->GetLayerSet() & on ).any() && p->HitTest( end );
                                 } ) )
                {
                    continue;
                }

                // Joined along its middle; one only overlapping counts where there is no such, as next to
                // a piece shorter than its width the one after it overlaps too, and that is no junction
                std::vector<PCB_TRACK*> next;

                for( bool middle : { true, false } )
                {
                    std::copy_if( own.begin(), own.end(), std::back_inserter( next ),
                                  [&]( PCB_TRACK* t )
                                  {
                                      return t != run[i] && ( t->GetLayerSet() & on ).any()
                                             && ( middle ? SEG( t->GetStart(), t->GetEnd() ).Distance( end ) <= ON_TRACK : t->HitTest( end ) );
                                  } );

                    if( !next.empty() )
                        break;
                }

                if( next.size() > ways )
                    continue;

                for( PCB_TRACK* t : next )
                {
                    if( rippable( t ) && std::find( run.begin(), run.end(), t ) == run.end() )
                        run.push_back( t );
                }
            }
        }

        return run;
    };

    // Items of one net to route between and where on them, by the square of the distance
    using LINK = std::tuple<int64_t, BOARD_CONNECTED_ITEM*, BOARD_CONNECTED_ITEM*, VECTOR2I, VECTOR2I>;
    std::vector<GAP>* cuts = nullptr; ///< where set, tracks in the way are cut open there and listed here, not taken up whole
    std::set<KIID> firm; ///< copper others gave way to for the piece being joined: they go round it, or two nets swap one place for ever

    // With aLinks only those are tried, in turn, until one is routed
    auto routeNet = [&]( NETINFO_ITEM* aNet, bool aRipUp, NET_SET& aRipped, const std::vector<LINK>& aLinks = {} )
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
                    if( aRipUp && t->GetNetCode() != code && !firm.count( t->m_Uuid ) )
                        soft.insert( t->m_Uuid );
                }

                router = std::make_unique<NET_ROUTER>( b, *aNet, arcs, soft, planeLayers );
                router->SetViaScale( stretches && poured.count( code ) ? POUR_VIA_SCALE : viaScale );
                router->SetWide( wideSearch );
                router->SetIntoPour( stretches );
                router->SetRoads( roads, mayLeave );

                if( auto at = plannedLanes.find( code ); at != plannedLanes.end() )
                    router->SetLanes( at->second );
            }

            NET_ROUTE route = router->Route( *from, aFromPos, *to, aToPos, aRipUp ? &congestion : nullptr );
            searched.Merge( router->Searched() );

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
                movable &= item->Type() != PCB_ARC_T && scratch.Created( item ) && !pushable.count( id ); // a slid plane via could end on its pin

                if( std::find( victims.begin(), victims.end(), item ) == victims.end() )
                    victims.push_back( item );
            }

            if( !stretches && victimNets.size() > MAX_VICTIMS )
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

            for( BOARD_ITEM* item : path )
            {
                if( stretches && !victims.empty() )
                    firm.insert( item->m_Uuid );
            }

            std::map<int, std::set<PCB_TRACK*>> up;

            for( int victim : victimNets )
            {
                if( !stretches )
                {
                    std::vector<PCB_TRACK*> all = tracksOf( victim, true );
                    up[victim].insert( all.begin(), all.end() );
                }
            }

            for( PCB_TRACK* victim : victims )
            {
                if( cuts )
                {
                    if( std::ranges::count( b.Tracks(), victim ) == 0 )
                        continue; // gone with a cut before

                    if( cutClear( victim, path, &congestion, *cuts ) )
                        continue;
                }

                std::set<PCB_TRACK*>& tracks = up[victim->GetNetCode()];

                if( tracks.count( victim ) )
                    continue;

                std::vector<PCB_TRACK*> run = stretchOf( victim );
                tracks.insert( run.begin(), run.end() );
            }

            for( auto& [victim, tracks] : up )
            {
                for( PCB_TRACK* t : tracks )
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

        if( !aLinks.empty() )
        {
            std::any_of( aLinks.begin(), aLinks.end(),
                         [&]( const LINK& l )
                         {
                             auto [length2, from, to, fromPos, toPos] = l;
                             return routeOne( from, fromPos, to, toPos );
                         } );
            b.GetConnectivity()->RecalculateRatsnest();
            return;
        }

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
                b.GetConnectivity()->RecalculateRatsnest();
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
            b.GetConnectivity()->RecalculateRatsnest();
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

                b.GetConnectivity()->RecalculateRatsnest();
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
            b.GetConnectivity()->RecalculateRatsnest();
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

    // A routed state of the board: each rippable track with its ends, as shoving may move them; with aAll
    // every track, for a step that also lays copper no other net may rip
    using SNAPSHOT = std::vector<std::tuple<PCB_TRACK*, VECTOR2I, VECTOR2I>>;

    auto snapshot = [&]( bool aAll = false )
    {
        SNAPSHOT out;

        for( PCB_TRACK* t : tracksOf( -1, !aAll ) )
            out.emplace_back( t, t->GetStart(), t->GetEnd() );

        return out;
    };

    auto restore = [&]( const SNAPSHOT& aSnap, bool aAll = false )
    {
        std::set<PCB_TRACK*> wanted, live;

        for( const auto& [t, from, to] : aSnap )
            wanted.insert( t );

        for( PCB_TRACK* t : tracksOf( -1, !aAll ) )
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

        mayLeave = false;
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
            mayLeave = cheap;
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

        if( best.empty() || cheaper( cost, bestCost ) )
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

    // The nets of the roads run as buses there, each lane beside the next.  Where one leaves for its pins it is a net like
    // any other: only what lies on its road, or has no room for a lane between it and the lane beside it, is the bus
    const int               lanePitch = LanePitch( usual.GetTrackWidth(), usual.GetClearance(), usual.GetViaDiameter() );
    std::vector<PCB_TRACK*> ofRoads;

    for( PCB_TRACK* t : b.Tracks() )
    {
        if( held.count( t->m_Uuid ) && std::ranges::any_of( roads, [&]( const GIVEN_ROAD& r ) { return std::ranges::count( r.nets, t->GetNetCode() ) > 0; } ) )
            ofRoads.push_back( t );
    }

    auto ofBus = [&]( PCB_TRACK* aTrack )
    {
        const int net = aTrack->GetNetCode();
        const SEG way( aTrack->GetStart(), aTrack->GetEnd() );

        for( const GIVEN_ROAD& road : roads )
        {
            const double reach = road.Reach( usual.GetTrackWidth(), usual.GetClearance() );

            for( const GIVEN_ROAD::LEG& leg : road.legs )
            {
                if( std::ranges::count( road.nets, net ) && aTrack->IsOnLayer( leg.layer ) && leg.line.Distance( way.A ) <= reach
                    && leg.line.Distance( way.B ) <= reach )
                {
                    return true;
                }
            }
        }

        return aTrack->Type() != PCB_VIA_T
               && std::ranges::any_of( ofRoads,
                                       [&]( PCB_TRACK* aOther )
                                       {
                                           const SEG beside( aOther->GetStart(), aOther->GetEnd() );
                                           return aOther->Type() != PCB_VIA_T && aOther->GetNetCode() != net && aOther->GetLayer() == aTrack->GetLayer()
                                                  && way.ApproxParallel( beside ) && beside.Distance( way.Center() ) < 2 * lanePitch;
                                       } );
    };

    // The plan led the end of a lane straight off its pins before its via.  That is worth more than a shorter way, so it is
    // given up only where less is open or a via goes
    std::set<int> laneNets;

    for( PCB_TRACK* t : ofRoads )
        laneNets.insert( t->GetNetCode() );

    auto worthIt = [&]( const COST& aNow, const COST& aBefore, bool aLane )
    {
        return cheaper( aNow, aBefore )
               && ( !aLane || std::get<0>( aNow ) < std::get<0>( aBefore ) || std::get<1>( aNow ) < std::get<1>( aBefore ) );
    };

    // Nothing more has to find room, so only the buses need their planned lanes held: a planned link of a net on its
    // own is improved like any other, and so are a supply link laid before the plan and the end of a lane at its pins
    const std::set<KIID> plannedCopper = held;
    NET_SET              freed;

    for( PCB_TRACK* t : b.Tracks() )
    {
        if( held.count( t->m_Uuid ) && ofBus( t ) )
            continue;

        held.erase( t->m_Uuid );

        if( scratch.Created( t ) && !poured.count( t->GetNetCode() ) )
            freed.insert( t->GetNet() );
    }

    for( NETINFO_ITEM* net : freed )
    {
        if( std::ranges::find( nets, net ) == nets.end() )
        {
            nets.push_back( net );
            want( net );
        }
    }

    // aPad joined to a via of its net within aReach, the nearest first, or else to a new one there that it can be routed to
    auto joinVia = [&]( PAD* aPad, int aReach, bool aSpoke )
    {
        std::shared_ptr<SHAPE>  shape = aPad->GetEffectiveShape( aPad->GetPrincipalLayer() );
        std::vector<PCB_TRACK*> near;

        for( PCB_TRACK* t : b.Tracks() )
        {
            if( t->Type() == PCB_VIA_T && t->GetNetCode() == aPad->GetNetCode() && shape->Collide( t->GetPosition(), aReach ) )
                near.push_back( t );
        }

        std::sort( near.begin(), near.end(),
                   [&]( PCB_TRACK* a, PCB_TRACK* c )
                   {
                       return ( a->GetPosition() - aPad->GetPosition() ).EuclideanNorm()
                              < ( c->GetPosition() - aPad->GetPosition() ).EuclideanNorm();
                   } );

        NET_ROUTER router( b, *aPad->GetNet(), arcs, {}, planeLayers );

        auto join = [&]( PCB_TRACK& aVia )
        {
            NET_ROUTE route = router.Route( *aPad, aPad->GetPosition(), aVia, aVia.GetPosition() );

            // A spoke that changes layer is no spoke
            if( route.built.items.empty()
                || ( aSpoke && std::any_of( route.built.items.begin(), route.built.items.end(),
                                            []( const auto& item ) { return item->Type() == PCB_VIA_T; } ) ) )
            {
                return false;
            }

            for( auto& item : route.built.items )
                scratch.Add( std::move( item ) );

            return true;
        };

        for( size_t i = 0; i < std::min<size_t>( near.size(), 3 ); ++i )
        {
            if( join( *near[i] ) )
            {
                stitched++;
                return true;
            }
        }

        // No via of its own in reach: a new one on a stub, else one farther off, routed to
        return ( aSpoke && stitch( aPad, 0, true, std::nullopt ) ) || stitch( aPad, 0, false, std::nullopt, aReach, join );
    };

    // A plane via has many places and a short link often one, so a link with no way through takes the plane vias in its
    // way up. Kept when less is open and each pad that had a via has one again, at the next free spot
    auto pushPlaneVias = [&]()
    {
        const std::set<PAD*> shared = std::exchange( sharing, {} ); // asked of the copper here

        for( NETINFO_ITEM* net : std::vector( nets ) )
        {
            if( failures[net->GetNetCode()].empty() )
                continue;

            const std::vector<PAD*> pads = b.GetPads();
            std::vector<PAD*>       served;

            std::ranges::copy_if( pads, std::back_inserter( served ), [&]( PAD* p ) { return poured.count( p->GetNetCode() ) && joined( p ); } );

            for( PCB_TRACK* t : b.Tracks() )
            {
                // Those in a chip's heat pad cool it
                if( poured.count( t->GetNetCode() ) && scratch.Created( t )
                    && ( t->Type() != PCB_VIA_T
                         || std::ranges::none_of( pads, [&]( PAD* p ) { return p->GetNetCode() == t->GetNetCode() && p->HitTest( t->GetPosition() ); } ) ) )
                {
                    pushable.insert( t->m_Uuid );
                }
            }

            const SNAPSHOT before = snapshot( true );
            const COST     cost = boardCost();
            const auto     had = failures;
            const int      count = stitched;
            NET_SET        ripped;

            stretches = true;
            routeNet( net, true, ripped );
            stretches = false;
            pushable.clear();
            firm.clear();

            std::vector<NETINFO_ITEM*> again( ripped.begin(), ripped.end() );
            std::ranges::sort( again, {}, &NETINFO_ITEM::GetNetCode );

            for( NETINFO_ITEM* other : again )
            {
                NET_SET none;

                if( !poured.count( other->GetNetCode() ) )
                    routeNet( other, false, none );
            }

            b.GetConnectivity()->RecalculateRatsnest();

            if( std::get<0>( boardCost() ) < std::get<0>( cost )
                && std::ranges::all_of( served,
                                        [&]( PAD* p )
                                        {
                                            return joined( p ) || stitch( p, 0, true, std::nullopt )
                                                   || joinVia( p, STITCH_REACH, false );
                                        } ) )
            {
                b.GetConnectivity()->RecalculateRatsnest();
                continue;
            }

            restore( before, true );
            failures = had;
            stitched = count;
        }

        sharing = shared;
    };

    pushPlaneVias();

    // The other copper in reach of the area, and all of the net itself
    const int reach = b.GetDesignSettings().GetBiggestClearanceValue();
    auto      copperIn = [&]( const BOX2I& aArea, int aNet )
    {
        const BOX2I near = BOX2I( aArea ).Inflate( reach );
        size_t      sum = 0;

        for( PCB_TRACK* t : b.Tracks() )
        {
            if( t->GetNetCode() == aNet || t->GetBoundingBox().Intersects( near ) )
                sum += hash_val( t->m_Uuid.Hash(), t->GetStart().x, t->GetStart().y, t->GetEnd().x, t->GetEnd().y );
        }

        return sum;
    };

    // Improvement: reroute each net against the rest, keep it only when its cost drops. A via
    // is priced high in the search, so that a way without one is found; the cost says whether it is worth it
    auto improve = [&]( double aEnd )
    {
        // Per net and kind of search, the area its last try without gain looked at and the copper there: while that is
        // the same, so is the outcome
        std::map<std::pair<int, bool>, std::pair<BOX2I, size_t>> idle;

        viaScale = IMPROVE_VIA_SCALE;
        mayLeave = false;

        for( bool gain = true; gain && elapsed() < aEnd; )
        {
            gain = false;

            for( NETINFO_ITEM* net : nets )
            {
                if( elapsed() >= aEnd )
                    break;

                int                     code = net->GetNetCode();
                std::vector<PCB_TRACK*> old = tracksOf( code, true );

                if( old.empty() || ( mode == "complete" && !scratch.Created( old.front() ) ) )
                    continue;

                const auto last = idle.find( { code, wideSearch } );
                const bool same = last != idle.end() && copperIn( last->second.first, code ) == last->second.second;

                if( same )
                    continue;

                COST before = costOf( code );

                for( PCB_TRACK* t : old )
                    scratch.Take( t );

                NET_SET none;
                std::map<std::string, std::string> had = failures[code];
                searched = {};
                routeNet( net, false, none );

                if( worthIt( costOf( code ), before, laneNets.count( code ) > 0 ) )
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
                idle[{ code, wideSearch }] = { searched, copperIn( searched, code ) };
            }

            // The plain sweeps are spent: hopping nets look over the whole board for a way round
            if( !gain && !wideSearch )
                gain = wideSearch = true;
        }

        wideSearch = false;
    };

    improve( deadline );

    // A net that hops layers may push through other nets' copper to stop hopping; they route
    // again, and the whole is kept only when the board costs less and nothing opened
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

            if( !unseen && worthIt( after, before, laneNets.count( code ) > 0 ) )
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
    mayLeave = true;

    auto taken = [&]( PCB_TRACK* t ) { return mode != "complete" || scratch.Created( t ); };

    // The nets about an IC were joined one by one, each round those before it.  The pieces that begin and end there are
    // taken up together, supplies and signals alike, and routed again with any giving way to any other.  The buses, and
    // what leaves the place, stay.  Kept only where it is less copper and no more is open
    const double groupEnd = deadline + timeCap * ( IMPROVE_SHARE + GROUP_SHARE );
    auto         regroup = [&]( FOOTPRINT* aPart )
    {
        BOX2I                near = aPart->GetBoundingBox( false );
        std::set<PCB_TRACK*> up;
        NET_SET              group;
        const std::set<KIID> planned = held;

        near.Inflate( CAP_REACH );

        for( PCB_TRACK* t : tracksOf( -1, true ) )
        {
            if( up.count( t ) || !( near.Contains( t->GetStart() ) || near.Contains( t->GetEnd() ) ) )
            {
                continue;
            }

            const CHAIN chain = chainOf( t );

            if( near.Contains( chain.points.front() ) && near.Contains( chain.points.back() )
                && std::ranges::all_of( chain.items, [&]( PCB_TRACK* i ) { return rippable( i ) && taken( i ); } ) )
            {
                up.insert( chain.items.begin(), chain.items.end() );
                group.insert( t->GetNet() );
            }
        }

        if( group.size() < 2 )
            return;

        auto costOfGroup = [&]()
        {
            COST total{ 0, 0, 0.0, 0 };

            for( NETINFO_ITEM* net : group )
            {
                const COST c = costOf( net->GetNetCode() );
                std::get<0>( total ) += std::get<0>( c );
                std::get<1>( total ) += std::get<1>( c );
                std::get<2>( total ) += std::get<2>( c );
                std::get<3>( total ) += std::get<3>( c );
            }

            return total;
        };

        const bool     withLanes = std::ranges::any_of( group, [&]( NETINFO_ITEM* n ) { return laneNets.count( n->GetNetCode() ) > 0; } );
        const COST     before = costOfGroup();
        const SNAPSHOT was = snapshot( true );
        const auto     had = failures;
        auto           lanesWere = std::exchange( plannedLanes, {} ); // they led round what is taken up here
        CONGESTION     jams = std::exchange( congestion, {} );
        SNAPSHOT       shortest = was;
        COST           least = before;

        for( PCB_TRACK* t : b.Tracks() )
        {
            if( up.count( t ) )
                held.erase( t->m_Uuid );
            else
                held.insert( t->m_Uuid );
        }

        for( const auto& [t, from, to] : was )
        {
            if( up.count( t ) )
                scratch.Take( t );
        }

        b.GetConnectivity()->RecalculateRatsnest();

        const SNAPSHOT             bare = snapshot( true );
        std::vector<NETINFO_ITEM*> turn( group.begin(), group.end() );
        std::map<int, double>      apart; ///< of each net, the straight length of what is to be joined

        for( NETINFO_ITEM* net : turn )
        {
            for( const CN_EDGE& e : edgesOf( net->GetNetCode() ) )
                apart[net->GetNetCode()] += ( e.GetTargetPos() - e.GetSourcePos() ).EuclideanNorm();
        }

        std::ranges::stable_sort( turn, {}, [&]( NETINFO_ITEM* n ) { return apart[n->GetNetCode()]; } );
        viaScale = PLAN_VIA_SCALE;
        std::set<std::pair<bool, std::vector<NETINFO_ITEM*>>> been;

        for( int go = 0, idle = 0; go < 2 * GROUP_TRIES && idle < GROUP_IDLE && elapsed() < groupEnd; ++go )
        {
            // Whole nets give way first, which untangles most; in a crowd that never closes, only the stretch in the way
            stretches = go >= GROUP_TRIES;

            // An order met before ends as it did then
            if( !been.emplace( stretches, turn ).second )
                continue;

            firm.clear();
            NET_SET waiting;

            for( NETINFO_ITEM* net : turn )
            {
                routeNet( net, true, waiting );

                if( !failures[net->GetNetCode()].empty() )
                    waiting.insert( net );
            }

            for( int round = 0; round < GROUP_ROUNDS && !waiting.empty() && elapsed() < groupEnd; ++round )
            {
                // Copper others gave way to stands for one round only, and one it walled in tries again
                firm.clear();

                for( NETINFO_ITEM* net : std::exchange( waiting, {} ) )
                {
                    routeNet( net, round + 1 < GROUP_ROUNDS, waiting );

                    if( !failures[net->GetNetCode()].empty() )
                        waiting.insert( net );
                }
            }

            const COST cost = costOfGroup();

            ++idle;

            if( cheaper( cost, least ) && worthIt( cost, before, withLanes ) )
            {
                shortest = snapshot( true );
                idle = 0;
                least = cost;
            }

            // The one led farthest round this time has first pick the next
            std::map<int, double> extra;

            for( NETINFO_ITEM* net : turn )
            {
                const auto [open, vias, length, count] = costOf( net->GetNetCode() );
                extra[net->GetNetCode()] = open ? std::numeric_limits<double>::max() : vias * VIA_LENGTH + length - apart[net->GetNetCode()];
            }

            std::ranges::stable_sort( turn, std::greater{}, [&]( NETINFO_ITEM* n ) { return extra[n->GetNetCode()]; } );

            restore( bare, true );
        }

        viaScale = 1;
        stretches = false;
        firm.clear();
        restore( shortest, true );
        held = planned;
        plannedLanes = std::move( lanesWere );
        congestion = std::move( jams );

        if( !cheaper( least, before ) )
            failures = had;
    };

    for( FOOTPRINT* part : b.Footprints() )
    {
        if( part->Pads().size() > IC_PADS && elapsed() < groupEnd )
            regroup( part );
    }

    // What the group step moved may have opened a way with fewer vias to a net that had none before
    improve( elapsed() + timeCap * IMPROVE_SHARE );
    viaScale = 1;
    mayLeave = true;
    held.insert( plannedCopper.begin(), plannedCopper.end() );

    // Takes up aTracks, of the nets of aBeside, runs aFirst for net aOwn and routes the nets again; everything is put
    // back unless aFirst succeeds and aKeep likes the result
    auto elbowRoom = [&]( const std::map<int, NETINFO_ITEM*>& aBeside, const std::vector<PCB_TRACK*>& aTracks, int aOwn,
                          const std::function<bool()>& aFirst, const std::function<bool()>& aKeep )
    {
        SNAPSHOT                before = snapshot();
        auto                    had = failures;
        std::vector<PCB_TRACK*> own = tracksOf( aOwn, false );

        for( PCB_TRACK* t : aTracks )
            scratch.Take( t );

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

    // A lane laid with a gap ends loose there: it stays until the steps that make way join it
    std::set<int> gapped;
    auto          waits = [&]( const BOARD_CONNECTED_ITEM* aItem ) { return held.count( aItem->m_Uuid ) && gapped.count( aItem->GetNetCode() ); };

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

    // What hangs loose of the routes, seen with every pour filled
    auto takeLoose = [&]()
    {
        FILLS      was = fillAll();
        TIDY_EDITS edits;

        edits.movable = [&]( BOARD_ITEM* aItem )
        {
            PCB_TRACK* t = static_cast<PCB_TRACK*>( aItem );
            return scratch.Created( t ) && !poured.count( t->GetNetCode() ) && !waits( t );
        };
        edits.planned = [&]( BOARD_ITEM* aItem ) { return held.count( aItem->m_Uuid ) > 0; };
        edits.plan = [&]( BOARD_ITEM* aItem ) { held.insert( aItem->m_Uuid ); };
        edits.take = [&]( BOARD_ITEM* aItem ) { scratch.Take( aItem ); };
        edits.add = [&]( std::unique_ptr<BOARD_CONNECTED_ITEM> aItem ) { scratch.Add( std::move( aItem ) ); };

        TakeLooseEnds( b, edits );
        unfill( was );
    };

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
        b.GetConnectivity()->RecalculateRatsnest();

        for( const auto& [code, net] : b.GetNetInfo().NetsByNetcode() )
        {
            if( !edgesOf( code ).empty() )
                gapped.insert( code );
        }

        // Cut back first: the cleaner takes a whole track off for an end that hangs over
        takeLoose();
        cleaner.SetFilter( [&]( BOARD_CONNECTED_ITEM* aItem ) { return !scratch.Created( aItem ) || waits( aItem ); } );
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
        edits.planned = [&]( BOARD_ITEM* aItem ) { return scratch.Created( aItem ) && held.count( aItem->m_Uuid ); };
        edits.plan = [&]( BOARD_ITEM* aItem ) { held.insert( aItem->m_Uuid ); };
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

            // A bare via where the pour joins it to the pad. A pad the pour has no thermal spoke to needs a
            // track to a via: to the nearest one, else on a new stub.  Too few spokes are made up for at the end
            bool starved = island && !spokes( pad );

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
        std::vector<PCB_TRACK*>      inWay;  // of each only up to the next pad or junction: the rest of it lies well

        for( PCB_TRACK* t : tracksOf( -1, true ) )
        {
            if( !taken( t ) || !t->IsOnLayer( aPad->GetPrincipalLayer() )
                || !aShape.Collide( SEG( t->GetStart(), t->GetEnd() ), TIGHT_REACH ) )
            {
                continue;
            }

            beside[t->GetNetCode()] = t->GetNet();

            for( PCB_TRACK* s : stretchOf( t ) )
            {
                if( taken( s ) && std::find( inWay.begin(), inWay.end(), s ) == inWay.end() )
                    inWay.push_back( s );
            }
        }

        if( beside.empty() )
            return false;

        auto had = failures;
        int  count = stitched;
        bool ok = elbowRoom(
                beside, inWay, aPad->GetNetCode(), [&]() { return stitch( aPad, 0, true, std::nullopt ); },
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

        bool                   spoke = spoked.count( pad );
        int                    reach = !spoke ? STITCH_REACH : tight( pad ) ? TIGHT_REACH : LOOSE_REACH;
        std::shared_ptr<SHAPE> shape = pad->GetEffectiveShape( pad->GetPrincipalLayer() );

        if( !joinVia( pad, reach, spoke ) && !makeRoom( pad, *shape ) )
        {
            unreached.push_back( itemName( pad ) );
        }
    }

    // The signals routed again to make room have not been straightened yet
    if( madeRoom )
        tidy();

    // A track that ended in a pour dangles once the fill is redone round the new copper: off it
    // comes. Poured nets were seen to above, and a plane still to be poured joins nothing yet
    takeLoose();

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
            std::map<PCB_LAYER_ID, int> joined;     // layer -> narrowest track over the via's centre

            for( PCB_TRACK* t : b.Tracks() )
            {
                if( t->Type() != PCB_VIA_T && t->GetNetCode() == via->GetNetCode() && t->HitTest( via->GetPosition() ) )
                {
                    auto [it, fresh] = joined.emplace( t->GetLayer(), t->GetWidth() );
                    it->second = std::min( it->second, t->GetWidth() );
                }
            }

            // The other via of a hop is joined to it on one layer, a second via beside it on both
            auto twinOf = [&]( PCB_TRACK* o )
            {
                std::set<PCB_LAYER_ID> shared;

                if( o == via || o->Type() != PCB_VIA_T || o->GetNetCode() != via->GetNetCode() )
                    return false;

                for( PCB_TRACK* t : b.Tracks() )
                {
                    if( t->Type() != PCB_VIA_T && t->GetNetCode() == via->GetNetCode() && t->HitTest( via->GetPosition() )
                        && t->HitTest( o->GetPosition() ) )
                    {
                        shared.insert( t->GetLayer() );
                    }
                }

                return shared.size() > 1;
            };

            const bool paired = std::any_of( b.Tracks().begin(), b.Tracks().end(), twinOf );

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

    // The nets whose connections count: a plane still to be poured joins nothing yet
    std::vector<NETINFO_ITEM*> counted;

    for( NETINFO_ITEM* net : b.GetNetInfo() )
    {
        int  code = net->GetNetCode();
        bool zoned = std::any_of( b.Zones().begin(), b.Zones().end(),
                                  [&]( ZONE* z ) { return !z->GetIsRuleArea() && z->GetNetCode() == code; } );

        if( code > 0 && ( zoned || !poured.count( code ) ) )
            counted.push_back( net );
    }

    auto openCount = [&]()
    {
        size_t open = 0;

        for( NETINFO_ITEM* net : counted )
            open += edgesOf( net->GetNetCode() ).size();

        return open;
    };

    // What hangs together of a net: its tracks, vias and pads; the biggest piece, first, is the net
    using PIECE = std::vector<BOARD_CONNECTED_ITEM*>;

    auto piecesOf = [&]( int aCode )
    {
        std::vector<PIECE>              pieces;
        std::set<BOARD_CONNECTED_ITEM*> seen;

        for( PAD* pad : b.GetPads() )
        {
            if( pad->GetNetCode() != aCode || seen.count( pad ) )
                continue;

            PIECE piece = { pad };

            for( BOARD_CONNECTED_ITEM* item : b.GetConnectivity()->GetConnectedItems( pad ) )
            {
                if( item != pad && item->Type() != PCB_ZONE_T )
                    piece.push_back( item );
            }

            seen.insert( piece.begin(), piece.end() );
            pieces.push_back( piece );
        }

        std::stable_sort( pieces.begin(), pieces.end(),
                          []( const PIECE& x, const PIECE& y ) { return x.size() > y.size(); } );
        return pieces;
    };

    // The shortest ways from one piece to any other
    auto linksOf = []( const std::vector<PIECE>& aPieces, size_t aOwn )
    {
        std::vector<LINK> links;

        for( size_t j = 0; j < aPieces.size(); ++j )
        {
            for( BOARD_CONNECTED_ITEM* from : aPieces[aOwn] )
            {
                for( BOARD_CONNECTED_ITEM* to : aPieces[j] )
                {
                    if( aOwn != j )
                        links.emplace_back( ( to->GetPosition() - from->GetPosition() ).SquaredEuclideanNorm(), from, to, from->GetPosition(), to->GetPosition() );
                }
            }
        }

        size_t tries = std::min<size_t>( links.size(), JOIN_TRIES );
        std::partial_sort( links.begin(), links.begin() + tries, links.end(),
                           []( const LINK& x, const LINK& y ) { return std::get<0>( x ) < std::get<0>( y ); } );
        links.resize( tries );
        return links;
    };

    auto refill = [&]()
    {
        fillAll();
        b.BuildConnectivity();
        b.GetConnectivity()->RecalculateRatsnest();
    };

    // The finished tracks cut pours apart, which shows only now that every pour is filled round them:
    // each piece of a net left on its own is joined to the rest by a via into the plane or by track.
    // What is laid cuts the pours anew, so it goes in rounds, and a round that closes nothing comes off
    for( int round = 0; round < JOIN_ROUNDS; ++round )
    {
        size_t                   open = openCount();
        std::vector<BOARD_ITEM*> laid;
        int                      had = stitched;

        for( NETINFO_ITEM* net : counted )
        {
            int code = net->GetNetCode();

            if( edgesOf( code ).empty() )
                continue;

            std::vector<PIECE> pieces = piecesOf( code );

            NET_ROUTER router( b, *net, arcs, {}, planeLayers );
            router.SetRoads( roads, true );

            for( size_t i = 1; i < pieces.size(); ++i )
            {
                std::set<BOARD_ITEM*>           before( b.Tracks().begin(), b.Tracks().end() );
                bool                            done = false;

                if( poured.count( code ) )
                {
                    for( BOARD_CONNECTED_ITEM* item : pieces[i] )
                    {
                        PAD* pad = dynamic_cast<PAD*>( item );

                        if( pad && planePad( pad ) && ( done = stitch( pad, 0, true, std::nullopt ) ) )
                            break;
                    }
                }

                std::vector<LINK> links = done ? std::vector<LINK>() : linksOf( pieces, i );

                for( size_t k = 0; k < links.size() && !done; ++k )
                {
                    auto [length2, from, to, fromPos, toPos] = links[k];
                    NET_ROUTE route = router.Route( *from, fromPos, *to, toPos );

                    if( route.built.items.empty() )
                        continue;

                    for( auto& item : route.built.items )
                        scratch.Add( std::move( item ) );

                    done = true;
                }

                for( PCB_TRACK* t : b.Tracks() )
                {
                    if( !before.count( t ) )
                        laid.push_back( t );
                }
            }
        }

        if( laid.empty() )
            break;

        refill();

        if( openCount() < open )
            continue;

        for( BOARD_ITEM* item : laid )
            scratch.Take( item );

        stitched = had;
        refill();
        break;
    }

    // Joins the two ends of a cut again, over others if need be, and takes off what the new way leaves hanging
    auto rejoin = [&]( const GAP& aGap, NET_SET& aRipped )
    {
        const int             code = aGap.net->GetNetCode();
        BOARD_CONNECTED_ITEM* ends[2] = { endOf( aGap, 0 ), endOf( aGap, 1 ) };

        b.GetConnectivity()->RecalculateRatsnest();

        if( ends[0] && ends[1] && !std::ranges::count( b.GetConnectivity()->GetConnectedItems( ends[0] ), ends[1] ) )
        {
            const std::vector<LINK> gap{ { 0, ends[0], ends[1], aGap.at[0], aGap.at[1] } };

            for( bool over : { false, true } )
            {
                routeNet( aGap.net, over, aRipped, gap );

                if( failures[code].empty() )
                    break;
            }

            // Walled in by the copper it gave way to: that has to look for another way too
            if( !failures[code].empty() && !firm.empty() )
            {
                firm.clear();
                routeNet( aGap.net, true, aRipped, gap );
            }

            // It is tried by its pieces then
            if( !failures[code].empty() )
            {
                aRipped.insert( aGap.net );
                return;
            }
        }

        trimTail( code, aGap.at[0] );
        trimTail( code, aGap.at[1] );
    };

    // A piece still loose is walled in by tracks laid while the pour seemed to serve it. They make way:
    // it is routed over them, they are routed again, and that stays only when fewer connections are open
    const double joinEnd = elapsed() + timeCap / 4;
    stretches = true;
    held.clear();

    // First what is in the way is only cut open and led round, for every net: one hard to join must not take the time of
    // the others.  Where that closes nothing it makes way whole
    for( bool local : { true, false } )
    {
        for( NETINFO_ITEM* net : std::vector<NETINFO_ITEM*>( counted.begin(), counted.end() ) )
        {
            size_t loose = 1; // the piece tried now; those before it could not be joined

            while( elapsed() < joinEnd && !edgesOf( net->GetNetCode() ).empty() )
            {
                std::vector<PIECE> pieces = piecesOf( net->GetNetCode() );

                if( loose >= pieces.size() )
                    break;

                const size_t                   open = openCount();
                const SNAPSHOT                 was = snapshot( true );
                std::map<NETINFO_ITEM*, size_t> had;
                bool                           joined = false;

                for( NETINFO_ITEM* other : counted )
                    had[other] = edgesOf( other->GetNetCode() ).size();

                NET_SET          ripped;
                std::vector<GAP> gaps;
                size_t           moves = 0;

                firm.clear();
                cuts = local ? &gaps : nullptr;
                routeNet( net, true, ripped, linksOf( pieces, loose ) );

                do
                {
                    // One that finds no free way back makes others way in turn
                    for( ; !( gaps.empty() && ripped.empty() ) && moves < MAKEWAY_MOVES; ++moves )
                    {
                        if( !gaps.empty() )
                        {
                            const GAP gap = gaps.front();
                            gaps.erase( gaps.begin() );
                            rejoin( gap, ripped );
                            continue;
                        }

                        NETINFO_ITEM* other = *ripped.begin();
                        ripped.erase( ripped.begin() );
                        routeNet( other, false, ripped );

                        // By its pieces, as a break between two islands of one pour has the same zone at both ends
                        std::vector<PIECE> parts = piecesOf( other->GetNetCode() );

                        for( size_t i = 1; i < parts.size(); ++i )
                            routeNet( other, true, ripped, linksOf( parts, i ) );
                    }

                    for( NETINFO_ITEM* other : NET_SET( ripped ) )
                        routeNet( other, false, ripped );

                    ripped.clear();
                    refill();
                    joined = openCount() < open;

                    // A pour cut on the way may have held another net together
                    for( NETINFO_ITEM* other : counted )
                    {
                        if( !joined && edgesOf( other->GetNetCode() ).size() > had[other] )
                            ripped.insert( other );
                    }
                } while( !ripped.empty() && moves < MAKEWAY_MOVES );

                if( !joined )
                {
                    restore( was, true );
                    refill();
                }

                cuts = nullptr;
                loose += !joined;
            }
        }
    }

    // Tracks laid since the plane vias were placed cut into the pours, which are filled round them now: a pad left with
    // too few thermal spokes gets a short track into the pour for each one missing.  Counted as KiCad's DRC counts them,
    // which leaves out a pad the pour does not reach at all
    auto brace = [&]( PAD* aPad, const ZONE& aZone, PCB_LAYER_ID aLayer )
    {
        const std::shared_ptr<SHAPE_POLY_SET>& fill = aZone.GetFilledPolysList( aLayer );
        const VECTOR2I                         from = aPad->GetPosition();
        SHAPE_POLY_SET                         grown;
        int                                    count = 0;
        aPad->TransformShapeToPolygon( grown, aLayer, aZone.GetThermalReliefGap() / 2, ARC_LOW_DEF, ERROR_OUTSIDE );
        const SHAPE_LINE_CHAIN& ring = grown.Outline( 0 );

        for( int i = 0; i < fill->OutlineCount(); ++i )
        {
            std::vector<SHAPE_LINE_CHAIN::INTERSECTION> hits;
            std::set<VECTOR2I>                          points;
            fill->Outline( i ).Intersect( ring, hits, true );

            for( const SHAPE_LINE_CHAIN::INTERSECTION& hit : hits )
                points.insert( hit.p );

            count += int( points.size() ) / 2;
        }

        if( !count )
            return false;

        for( PCB_TRACK* t : b.GetConnectivity()->GetConnectedTracks( aPad ) )
        {
            const bool out = ring.PointInside( t->GetStart() );
            count += ( out || ring.PointInside( t->GetEnd() ) ) && fill->Collide( out ? t->GetEnd() : t->GetStart() );
        }

        const int had = count;

        for( int d = 0; d < 8 && count < MIN_SPOKES; ++d )
        {
            for( int dist = STUB_STEP; dist <= STUB_MAX; dist += STUB_STEP )
            {
                VECTOR2I off( KiROUND( dist * std::cos( d * M_PI / 4 ) ), KiROUND( dist * std::sin( d * M_PI / 4 ) ) );
                RotatePoint( off, aPad->GetOrientation() );

                if( ring.PointInside( from + off ) || !fill->Collide( from + off ) )
                    continue;

                // Not where the pour has a spoke already
                std::vector<SHAPE_LINE_CHAIN::INTERSECTION> edge;
                ring.Intersect( SEG( from, from + off ), edge );

                if( std::ranges::any_of( edge, [&]( const auto& hit ) { return fill->Collide( hit.p ); } ) )
                    break;

                // As wide as the pad's other stubs, or between close neighbours as narrow as the board allows
                const int least = b.GetDesignSettings().m_TrackMinWidth;

                for( int width : { std::max( least, StubWidth( *aPad ) ), least } )
                {
                    auto track = std::make_unique<PCB_TRACK>( &b );
                    track->SetNet( aPad->GetNet() );
                    track->SetLayer( aLayer );
                    track->SetWidth( width );
                    track->SetStart( from );
                    track->SetEnd( from + off );

                    std::vector<UNCHECKED> unchecked;
                    std::vector<DRC_HIT>   bad = CheckItems( b, { track.get() }, unchecked );

                    if( std::ranges::all_of( bad, []( const DRC_HIT& h ) { return h.kind.EndsWith( wxS( "_margin" ) ); } ) )
                    {
                        scratch.Add( std::move( track ) );
                        ++count;
                        break;
                    }
                }

                break;
            }
        }

        return count > had;
    };

    bool braced = false;

    for( ZONE* zone : b.Zones() )
    {
        if( zone->GetIsRuleArea() || !zone->IsFilled() || zone->GetPadConnection() != ZONE_CONNECTION::THERMAL )
            continue;

        for( PCB_LAYER_ID layer : zone->GetLayerSet().CuStack() )
        {
            for( PAD* pad : b.GetPads() )
            {
                if( pad->GetNetCode() == zone->GetNetCode() && pad->FlashLayer( layer ) )
                    braced |= brace( pad, *zone, layer );
            }
        }
    }

    if( braced )
        refill();

    for( NETINFO_ITEM* net : counted )
    {
        int code = net->GetNetCode();

        if( !wanted.count( code ) )
            want( net );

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

    if( !apartPairs.empty() )
        report["pairs_apart"] = apartPairs; // found no way side by side, so their nets were routed one by one

    if( !planeNets.empty() )
    {
        report["plane_nets"] = planeNets; // left to their zones
        report["stitch_vias"] = stitched;  // of those, at their pads
    }

    if( lanesPlaced + lanesFallback )
        report["lanes"] = { { "placed", lanesPlaced }, { "fallback", lanesFallback } };

    if( !pourNeeded.empty() )
        report["pour_needed"] = pourNeeded; // add_zone for these, then refill

    if( !noBallVias.empty() )
        report["no_via_between_balls"] = noBallVias; // no size the rules allow fits there: set a smaller via for these parts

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
