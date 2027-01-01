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

#include <pcbuddy/pcb/net_router.h>

#include <board.h>
#include <board_design_settings.h>
#include <connectivity/connectivity_data.h>
#include <drc/drc_engine.h>
#include <footprint.h>
#include <geometry/shape_compound.h>
#include <geometry/shape_poly_set.h>
#include <geometry/shape_segment.h>
#include <geometry/shape_simple.h>
#include <netclass.h>
#include <pad.h>
#include <pcb_shape.h>
#include <pcb_track.h>
#include <project/net_settings.h>
#include <thread_pool.h>
#include <zone.h>

#include <pcbuddy/agent/tool_progress.h>
#include <pcbuddy/agent/tool_registry.h>
#include <pcbuddy/pcb/clearance_check.h>
#include <pcbuddy/pcb/net_roles.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <queue>

// Windows headers define these as empty macros
#undef near
#undef far



namespace
{

constexpr int   CELL = 25000;          ///< grid pitch, 0.025 mm: fine enough for 0.4 mm pitch pads
constexpr int   MARGIN = 1000;          ///< 1 um over the rules: pins leave exactly a track and its clearances
constexpr int   SNAP = 110000;         ///< BuildTrack moves an end this close to a pad or track end
constexpr int   ROOM = 100000;         ///< tracks keep 0.1 mm more from other nets' copper where they can
constexpr int   VIA_ROOM = 400000;     ///< vias keep 0.4 mm more from other nets' pads where they can
constexpr int   NECK_REACH = 1000000;  ///< a track narrows only within 1 mm of its end pads
constexpr int   ESCAPE_LANE = 1500000; ///< no via within 1.5 mm out from a fine-pitch pin's tip
constexpr int   ZONE_REACH = 1000000;  ///< a zone is entered within 1 mm of its ratsnest anchor
constexpr int   WINDOWS[] = { 1500000, 5000000, 12000000 }; ///< search reach round the ends, in turn
constexpr float VIA_COST = 3000; ///< costs are in cells: a via costs 75 mm of track, as the human boards trade it
constexpr float WIDEN_EXCESS = 180; ///< a path this much dearer than the straight run is tried in a wider window
constexpr float VIA_ROOM_COST = 400; ///< a via inside another pad's extra room blocks that pad's escape
constexpr float BEND_COST[] = { 0, 4, 20, 60 }; ///< turning 0, 45, 90 or 135 degrees; never 180
constexpr float RIP_COST = 30;         ///< per cell over rippable copper: crossing a track costs ~20 mm
constexpr float MAKEWAY_RIP = 4;       ///< times dearer once the board is full: a net to route anew is worth a via
constexpr float HISTORY_STEP = 8;      ///< history cost added per conflict at a contested place
constexpr int   CONGESTION_PITCH = 200000; ///< history is kept per 0.2 mm
constexpr float GREED = 1.2f;          ///< heuristic weight: paths at most 20% dearer, found far faster
constexpr float ROOM_COST = 1;         ///< per cell inside another pad's extra room
constexpr float NECK_COST = 1;         ///< per cell where the track is narrowed
constexpr float DIAG_COST = 0.1f;     ///< per cell of a 45 degree run: long diagonals cost, short corner chamfers barely
constexpr float PAD_COST = 20;         ///< leaving or entering a pad off its long axis
constexpr float OFF_CENTRE_COST = 4;   ///< per cell inside an end pad off both its centre lines
constexpr float TUBE_COST = 0.05f;     ///< per cell step, per cell beyond the lane tube, up to TUBE_REACH
constexpr int   TUBE_RADIUS = 24;      ///< cells (0.6 mm) either side of a lane that cost nothing
constexpr float OFF_LAYER_COST = 1;    ///< per cell step off the layer the plan has the lane on
constexpr int   HOLD_COST = 4;         ///< cells beyond the tube that one cell off a line to stay on counts for
constexpr int   TUBE_REACH = 80;       ///< cells beyond the tube at which the cost stops growing
constexpr float HUG_DISCOUNT = 0.1f;   ///< per cell off a step run alongside another net's track, as a bus is
constexpr int   HUG_BAND = 2 * 25000;  ///< width of that band, just beyond the track's room
constexpr float APART_COST = 0.3f;     ///< per cell away from every line planned beside, when lanes are drawn to gather
constexpr float UNDER_COST = 3;      ///< per cell over or under another net's copper on another layer
constexpr float PLANE_COST = 1;        ///< per cell on another net's plane layer: cuts in the plane cost
constexpr float POUR_COST = 4;         ///< per cell over another net's local pour: a nick beats two vias
constexpr float PLANE_IC_COST = 16;    ///< per cell on that plane under a multi-pin part, the return path of its pins
constexpr float RETURN_COST = 64;    ///< per cell on that plane between a decoupling cap and its IC
constexpr float POWER_RETURN_COST = 512; ///< the same for a supply, which can be fed round the cap row
constexpr int   RETURN_WIDTH = 1000000; ///< width of that cap-to-IC return strip (nm)
constexpr int   RETURN_REACH = 5000000; ///< a decoupling cap serves an IC with a supply pad this near (nm)

size_t searchSteps = 0; ///< grid cells rastered and searched by every NET_ROUTER so far

const int DX[8] = { 1, 1, 0, -1, -1, -1, 0, 1 };
const int DY[8] = { 0, 1, 1, 1, 0, -1, -1, -1 };

/// What a track centred on a cell would do, worst last.
enum : uint8_t { FREE, ROOM_CELL, NECK_CELL, BLOCKED };

/// How a cell lies to the lines planned for other nets.
enum : uint8_t { APART, BESIDE, TAKEN };


/// The search window: per copper layer a track state per cell, and one via map for all layers.
struct ROUTE_GRID
{
    VECTOR2I                          origin; ///< centre of cell 0
    int                               w = 0;
    int                               h = 0;
    std::vector<std::vector<uint8_t>> track;
    std::vector<uint8_t>              via;    ///< 1 where a via does not fit, 2 where it crowds a pad
    std::vector<std::vector<uint8_t>> soft;   ///< per layer: 1 where a track would hit rippable copper
    std::vector<uint8_t>              viaSoft;
    std::vector<std::vector<uint8_t>> under;  ///< per layer: 1 over or under other nets' copper
    std::vector<std::vector<uint8_t>> hug;    ///< per layer: 1 alongside another net's track, just beyond its room
    std::vector<uint8_t>              offCentre; ///< bit per layer: inside an end pad, off its centre lines
    std::vector<std::vector<uint8_t>> planeLevel; ///< per layer: NET_ROUTER::PLANE_AREA level

    VECTOR2I At( int aCell ) const { return origin + VECTOR2I( aCell % w * CELL, aCell / w * CELL ); }

    VECTOR2I Xy( int aCell ) const { return VECTOR2I( aCell % w, aCell / w ); }

    /// The cell nearest aPos, or -1 outside the window.
    int Nearest( const VECTOR2I& aPos ) const
    {
        int x = int( std::lround( double( aPos.x - origin.x ) / CELL ) );
        int y = int( std::lround( double( aPos.y - origin.y ) / CELL ) );
        return x < 0 || y < 0 || x >= w || y >= h ? -1 : y * w + x;
    }

    /// Call aFn( cell, distance ) for each cell in the rows from aTop to before aBottom whose centre is closer than aReach
    /// to aShape.
    template <typename FN>
    void ForCells( const SHAPE& aShape, int aReach, FN aFn, int aTop = 0, int aBottom = std::numeric_limits<int>::max() ) const
    {
        if( aShape.Type() == SH_COMPOUND )
        {
            for( const SHAPE* s : static_cast<const SHAPE_COMPOUND&>( aShape ).Shapes() )
                ForCells( *s, aReach, aFn, aTop, aBottom );

            return;
        }

        BOX2I box = aShape.BBox( aReach );
        int   x0 = std::max( 0, int( ( box.GetLeft() - origin.x ) / CELL ) );
        int   y0 = std::max( aTop, int( ( box.GetTop() - origin.y ) / CELL ) );
        int   x1 = std::min( w - 1, int( ( box.GetRight() - origin.x ) / CELL ) + 1 );
        int   y1 = std::min( std::min( h, aBottom ) - 1, int( ( box.GetBottom() - origin.y ) / CELL ) + 1 );

        // A square-cornered rectangle is 0 away from every point in it: no need to ask the shape
        bool  plain = aShape.Type() == SH_RECT && aReach > 0 && static_cast<const SHAPE_RECT&>( aShape ).GetRadius() == 0;
        BOX2I rect = aShape.BBox();

        // A slanted segment fills little of its box: each row is clipped to the band along its line
        double slope = 0;
        double span = 0; // half the band's width along a row; 0: no clipping
        VECTOR2I a;

        if( aShape.Type() == SH_SEGMENT )
        {
            const SHAPE_SEGMENT& s = static_cast<const SHAPE_SEGMENT&>( aShape );
            VECTOR2I             d = s.GetSeg().B - s.GetSeg().A;

            if( d.y != 0 )
            {
                a = s.GetSeg().A;
                slope = double( d.x ) / d.y;
                span = ( s.GetWidth() / 2 + 1 + aReach ) * std::hypot( 1.0, slope ) + CELL;
            }
        }

        for( int y = y0; y <= y1; ++y )
        {
            int xa = x0;
            int xb = x1;

            if( span > 0 )
            {
                double mid = a.x + ( origin.y + y * CELL - a.y ) * slope - origin.x;
                xa = std::max( x0, int( ( mid - span ) / CELL ) );
                xb = std::min( x1, int( ( mid + span ) / CELL ) + 1 );
            }

            for( int x = xa; x <= xb; ++x )
            {
                if( plain && rect.Contains( At( y * w + x ) ) )
                {
                    aFn( y * w + x, 0 );
                    continue;
                }

                int actual = 0;

                if( !aShape.Collide( At( y * w + x ), aReach, &actual ) )
                    continue;

                // A polygon (a turned or trapezoid pad) reports 0 anywhere within aReach of its
                // outline, so outside it the distance is measured here
                if( aShape.Type() == SH_SIMPLE )
                {
                    const auto& poly = static_cast<const SHAPE_SIMPLE&>( aShape );
                    VECTOR2I    p = At( y * w + x );

                    if( !poly.PointInside( p ) )
                    {
                        actual = aReach;

                        for( size_t i = 0; i < poly.GetSegmentCount(); ++i )
                            actual = std::min( actual, poly.GetSegment( i ).Distance( p ) );
                    }
                }

                if( actual < aReach )
                    aFn( y * w + x, actual );
            }
        }
    }
};


int sign( int aV )
{
    return ( aV > 0 ) - ( aV < 0 );
}


/// The DX/DY index of the octilinear direction from aA to aB.
int dirOf( const VECTOR2I& aA, const VECTOR2I& aB )
{
    int d = 0;

    while( DX[d] != sign( aB.x - aA.x ) || DY[d] != sign( aB.y - aA.y ) )
        ++d;

    return d;
}


int dirTurn( int aFrom, int aTo )
{
    int t = std::abs( aFrom - aTo ) % 8;
    return std::min( t, 8 - t );
}


/// Directions (bit per DX/DY index) along a pad's long axis, or both axes for a square pad; all
/// eight for anything else or a pad turned off the 45 degree grid.
int padAxes( const BOARD_CONNECTED_ITEM& aItem )
{
    if( aItem.Type() != PCB_PAD_T )
        return 0xFF;

    const PAD& pad = static_cast<const PAD&>( aItem );
    VECTOR2I   size = pad.GetSize( pad.GetPrincipalLayer() );
    double     steps = pad.GetOrientation().AsDegrees() / 45;

    if( std::abs( steps - std::round( steps ) ) > 1e-6 )
        return 0xFF;

    int mask = size.x > size.y * 6 / 5 ? 0x11 : size.y > size.x * 6 / 5 ? 0x44 : 0x55;
    int k = ( ( -int( std::round( steps ) ) ) % 8 + 8 ) % 8; // counter-clockwise on screen is -y

    return ( ( mask << k ) | ( mask >> ( 8 - k ) ) ) & 0xFF;
}


int64_t congestionKey( size_t aLayer, const VECTOR2I& aPos )
{
    int64_t x = aPos.x / CONGESTION_PITCH;
    int64_t y = aPos.y / CONGESTION_PITCH;
    return ( int64_t( aLayer ) << 56 ) ^ ( ( x & 0xFFFFFFF ) << 28 ) ^ ( y & 0xFFFFFFF );
}


/// Where a connection ends: a pad's or via's box, else (a track or a zone) only the anchor point.
BOX2I endBox( const BOARD_CONNECTED_ITEM& aItem, const VECTOR2I& aAnchor )
{
    if( aItem.Type() == PCB_PAD_T || aItem.Type() == PCB_VIA_T )
        return aItem.GetBoundingBox();

    return BOX2I( aAnchor, VECTOR2I( 0, 0 ) );
}


/// aPoints without the middle of straight runs.
std::vector<VECTOR2I> corners( const std::vector<VECTOR2I>& aPoints )
{
    std::vector<VECTOR2I> pts;

    for( const VECTOR2I& p : aPoints )
    {
        if( pts.size() >= 2 )
        {
            VECTOR2I d1 = pts.back() - pts[pts.size() - 2];
            VECTOR2I d2 = p - pts.back();

            if( int64_t( d1.x ) * d2.y == int64_t( d1.y ) * d2.x && d1.Dot( d2 ) > 0 )
                pts.pop_back();
        }

        pts.push_back( p );
    }

    return pts;
}


/**
 * End an octilinear polyline exactly on aTarget, a fraction of a cell off its last point: the last
 * corner slides along the segment before it, so every segment keeps its direction.
 */
void land( std::vector<VECTOR2I>& aPts, const VECTOR2I& aTarget )
{
    size_t n = aPts.size() - 1;

    if( n >= 2 && aPts[n] != aTarget )
    {
        VECTOR2I d1( sign( aPts[n - 1].x - aPts[n - 2].x ), sign( aPts[n - 1].y - aPts[n - 2].y ) );
        VECTOR2I d2( sign( aPts[n].x - aPts[n - 1].x ), sign( aPts[n].y - aPts[n - 1].y ) );
        VECTOR2I v = aTarget - aPts[n - 1];
        int      det = d1.x * d2.y - d1.y * d2.x;

        if( det != 0 )
        {
            int      s = ( v.x * d2.y - v.y * d2.x ) / det;
            int      u = ( d1.x * v.y - d1.y * v.x ) / det;
            VECTOR2I corner = aPts[n - 1] + d1 * s;

            if( u > 0 && ( corner - aPts[n - 2] ).Dot( d1 ) > 0 )
                aPts[n - 1] = corner;
        }
    }

    aPts[n] = aTarget;
}
} // namespace


size_t SearchSteps()
{
    return searchSteps;
}


void AddCongestion( CONGESTION& aCongestion, const std::vector<PCB_LAYER_ID>& aLayers, const BOARD_ITEM& aItem )
{
    const auto* track = dynamic_cast<const PCB_TRACK*>( &aItem );

    if( !track )
        return;

    VECTOR2D span( track->GetEnd() - track->GetStart() );
    int      steps = int( span.EuclideanNorm() / ( CONGESTION_PITCH / 2 ) ) + 1;

    for( size_t l = 0; l < aLayers.size(); ++l )
    {
        if( !track->IsOnLayer( aLayers[l] ) )
            continue;

        for( int i = 0; i <= steps; ++i )
            aCongestion[congestionKey( l, track->GetStart() + VECTOR2I( span * ( double( i ) / steps ) ) )] += HISTORY_STEP;
    }
}


bool IsLocalPour( const BOARD& aBoard, const ZONE& aZone )
{
    BOX2I edges = aBoard.GetBoardEdgesBoundingBox();
    BOX2I box = aZone.Outline()->BBox();
    LSET  inner = aZone.GetLayerSet() & ~LSET( { F_Cu, B_Cu } );

    return !aZone.GetIsRuleArea() && inner.none()
           && double( box.GetWidth() ) * box.GetHeight() < 0.5 * edges.GetWidth() * edges.GetHeight();
}


std::vector<bool> PlaneLayers( BOARD& aBoard )
{
    std::vector<PCB_LAYER_ID> layers = aBoard.GetEnabledLayers().CuStack();
    std::vector<bool>         plane( layers.size(), false );
    BOX2I                     edges = aBoard.GetBoardEdgesBoundingBox();
    double                    half = 0.5 * edges.GetWidth() * edges.GetHeight();

    for( size_t l = 0; l < layers.size(); ++l )
    {
        for( ZONE* z : aBoard.Zones() )
        {
            BOX2I box = z->Outline()->BBox();

            if( layers[l] != F_Cu && layers[l] != B_Cu && !z->GetIsRuleArea() && z->GetNetCode() > 0
                && z->IsOnLayer( layers[l] ) && double( box.GetWidth() ) * box.GetHeight() >= half )
            {
                plane[l] = true;
            }
        }
    }

    return plane;
}


NET_ROUTER::NET_ROUTER( BOARD& aBoard, NETINFO_ITEM& aNet, std::optional<bool> aArcCorners,
                        const std::set<KIID>& aRippable, bool aUsePlaneLayers ) :
        m_board( aBoard ),
        m_net( aNet ),
        m_arcCorners( aArcCorners ),
        m_layers( aBoard.GetEnabledLayers().CuStack() ),
        m_rippable( aRippable )
{
    BOARD_DESIGN_SETTINGS& bds = aBoard.GetDesignSettings();
    DRC_ENGINE*            drc = bds.m_DRCEngine.get();
    DEFAULTS               dflt = DefaultsFor( aBoard, aNet, F_Cu );
    int                    code = aNet.GetNetCode();

    m_width = dflt.widthIU;
    m_via = dflt.viaSizeIU;
    m_returnCost = NetRole( aBoard, aNet ) == NET_ROLE::POWER ? POWER_RETURN_COST : RETURN_COST;

    // A track of the net, only to ask the rules for its width and its clearance to each obstacle
    PCB_TRACK probe( &aBoard );
    probe.SetNet( &aNet );
    probe.SetWidth( m_width );
    probe.SetLayer( F_Cu );

    // Nets that carry current take the whole of a small pad's width, not half of it
    m_switching = IsSwitchingNet( aBoard, aNet );
    const std::optional<NET_ROLE> role = NetRole( aBoard, aNet );
    m_stubScale = m_switching || role == NET_ROLE::POWER ? 2 : 1;
    m_signal = role != NET_ROLE::POWER && role != NET_ROLE::GROUND;

    m_minWidth = std::max( bds.m_TrackMinWidth,
                           drc->EvalRules( TRACK_WIDTH_CONSTRAINT, &probe, nullptr, F_Cu ).GetValue().Min() );

    // A board that sets no minimum still has a fab's: without it a necked track comes out 0 wide
    if( m_minWidth <= 0 )
        m_minWidth = pcbIUScale.mmToIU( 0.127 );

    auto rule = [&]( DRC_CONSTRAINT_T aType, const BOARD_ITEM* aOther, PCB_LAYER_ID aLayer )
    {
        probe.SetLayer( aLayer );
        return std::max( 0, drc->EvalRules( aType, &probe, aOther, aLayer ).GetValue().Min() );
    };

    auto add = [&]( std::shared_ptr<SHAPE> aShape, int aLayer, int aTrack, int aVia, bool aPad, bool aSoft = false,
                    bool aCopper = false, bool aUnder = false )
    {
        BOX2I box = aShape->BBox();
        m_obstacles.push_back( { std::move( aShape ), box, aLayer, aTrack, aVia, aPad, aSoft, aCopper, aUnder } );
    };

    // Whether a net's copper should not have this net's tracks over or under it: any but ground
    std::map<int, bool> signal;

    auto under = [&]( const BOARD_CONNECTED_ITEM* aItem )
    {
        if( !aItem || aItem->GetNetCode() <= 0 )
            return false;

        auto it = signal.find( aItem->GetNetCode() );

        if( it == signal.end() )
            it = signal.emplace( aItem->GetNetCode(), NetRole( aBoard, *aItem->GetNet() ) != NET_ROLE::GROUND ).first;

        return it->second;
    };

    // Copper of other nets: its clearance on every layer it is on, and its hole on every layer
    auto obstacle = [&]( BOARD_ITEM* aItem )
    {
        auto* connected = dynamic_cast<BOARD_CONNECTED_ITEM*>( aItem );
        bool  sameNet = connected && connected->GetNetCode() == code;
        bool  pad = aItem->Type() == PCB_PAD_T;
        bool  soft = m_rippable.count( aItem->m_Uuid ) > 0;

        for( size_t l = 0; l < m_layers.size(); ++l )
        {
            if( !aItem->IsOnLayer( m_layers[l] ) )
                continue;

            if( sameNet && pad ) // no via on the net's own pads
                add( aItem->GetEffectiveShape( m_layers[l] ), -1, -1, 0, false );
            else if( !sameNet )
            {
                int clr = rule( CLEARANCE_CONSTRAINT, aItem, m_layers[l] );
                add( aItem->GetEffectiveShape( m_layers[l] ), int( l ), clr, clr, pad, soft, true, under( connected ) );
            }
        }

        // A pin with copper that stays has its way out already
        auto mayGo = [&]( const PCB_TRACK* aJoined ) { return m_rippable.count( aJoined->m_Uuid ) > 0; };

        // A fine-pitch pin's escape lane, from its tip outward, takes no via: the via would box
        // the pin in before its own track has fanned out
        if( !sameNet && pad && static_cast<PAD*>( aItem )->GetParentFootprint() )
        {
            PAD*     p = static_cast<PAD*>( aItem );
            VECTOR2I size = p->GetSize( p->GetPrincipalLayer() );

            if( std::min( size.x, size.y ) < 2 * m_width )
            {
                VECTOR2D axis = size.x > size.y ? VECTOR2D( 1, 0 ) : VECTOR2D( 0, 1 );
                RotatePoint( axis, p->GetOrientation() );

                VECTOR2D out( p->GetPosition() - p->GetParentFootprint()->GetPosition() );

                if( out.Dot( axis ) < 0 )
                    axis = -axis;

                VECTOR2I tip = p->GetPosition() + VECTOR2I( axis * ( std::max( size.x, size.y ) / 2.0 ) );
                const SEG way( tip, tip + VECTOR2I( axis * double( ESCAPE_LANE ) ) );
                add( std::make_shared<SHAPE_SEGMENT>( way, 0 ), -1, -1, 0, false );

                for( size_t l = 0; l < m_layers.size(); ++l )
                {
                    if( p->IsOnLayer( m_layers[l] ) && aBoard.GetConnectivity()->GetPadCount( p->GetNetCode() ) > 1
                        && std::ranges::all_of( aBoard.GetConnectivity()->GetConnectedTracks( p ), mayGo ) )
                        m_waysOut.push_back( { way, l } );
                }
            }
        }

        if( !sameNet && aItem->HasHole() )
        {
            std::shared_ptr<SHAPE> hole = aItem->GetEffectiveHoleShape();

            for( size_t l = 0; l < m_layers.size(); ++l )
            {
                int clr = rule( HOLE_CLEARANCE_CONSTRAINT, aItem, m_layers[l] );
                add( hole, int( l ), clr, clr, false, soft );
            }
        }

        // A drill keeps off other drills by the shape the check takes
        if( aItem->HasHole() && !soft && !( sameNet && aItem->Type() == PCB_VIA_T ) )
        {
            add( aItem->GetEffectiveHoleShape( UNDEFINED_LAYER, HOLE_TO_HOLE_CONSTRAINT ), -1, -1,
                 std::max( 0, bds.m_HoleToHoleMin - ( dflt.viaSizeIU - dflt.viaDrillIU ) / 2 ), false );
        }
    };

    auto drawing = [&]( BOARD_ITEM* aItem )
    {
        if( aItem->GetLayer() == Edge_Cuts )
        {
            int clr = std::max( 0, drc->EvalRules( EDGE_CLEARANCE_CONSTRAINT, aItem, &probe, UNDEFINED_LAYER )
                                           .GetValue().Min() );
            std::shared_ptr<SHAPE> shape = aItem->GetEffectiveShape( Edge_Cuts );

            for( size_t l = 0; l < m_layers.size(); ++l )
                add( shape, int( l ), clr, clr, false );
        }
        else if( aItem->Type() == PCB_SHAPE_T && aItem->IsOnCopperLayer() )
        {
            FOOTPRINT* fp = aItem->GetParentFootprint();

            if( !fp || !fp->IsNetTie() )
            {
                obstacle( aItem );
                return;
            }

            // A net tie's drawing (a printed antenna) is joined to its pads: a track of this net
            // may cross it where it leaves such a pad, and nowhere else
            for( size_t l = 0; l < m_layers.size(); ++l )
            {
                if( !aItem->IsOnLayer( m_layers[l] ) )
                    continue;

                int  clr = rule( CLEARANCE_CONSTRAINT, aItem, m_layers[l] );
                int  error = bds.m_MaxError;
                auto shape = std::make_shared<SHAPE_POLY_SET>();
                aItem->TransformShapeToPolygon( *shape, m_layers[l], 0, error, ERROR_OUTSIDE );

                for( PAD* p : fp->Pads() )
                {
                    if( p->GetNetCode() != code || !p->IsOnLayer( m_layers[l] ) )
                        continue;

                    SHAPE_POLY_SET room;
                    p->TransformShapeToPolygon( room, m_layers[l], clr + m_width, error, ERROR_OUTSIDE );
                    shape->BooleanSubtract( room );
                }

                add( shape, int( l ), clr, clr, false, false, true );
            }
        }
    };

    // Rule areas forbid tracks or vias inside their outline; copper zone fills are refilled, so ignored
    auto keepout = [&]( ZONE* aZone )
    {
        if( !aZone->GetIsRuleArea() )
            return;

        auto outline = std::make_shared<SHAPE_POLY_SET>( aZone->GetBoardOutline() );

        for( size_t l = 0; l < m_layers.size(); ++l )
        {
            if( aZone->IsOnLayer( m_layers[l] ) )
            {
                add( outline, int( l ), aZone->GetDoNotAllowTracks() ? 0 : -1,
                     aZone->GetDoNotAllowVias() ? 0 : -1, false );
            }
        }
    };

    for( PCB_TRACK* t : aBoard.Tracks() )
    {
        obstacle( t );

        if( t->GetNetCode() == code )
            m_snaps.insert( m_snaps.end(), { t->GetStart(), t->GetEnd() } );
    }

    for( BOARD_ITEM* d : aBoard.Drawings() )
        drawing( d );

    for( ZONE* z : aBoard.Zones() )
        keepout( z );

    // Nothing but the crystal's own nets and ground goes under a crystal, on any layer
    NETINFO_ITEM* routed = aBoard.FindNet( code );

    for( FOOTPRINT* fp : aBoard.Footprints() )
    {
        if( !IsCrystal( *fp ) || ( routed && NetRole( aBoard, *routed ) == NET_ROLE::GROUND )
            || std::any_of( fp->Pads().begin(), fp->Pads().end(),
                            [&]( const PAD* aPad ) { return aPad->GetNetCode() == code; } ) )
        {
            continue;
        }

        auto area = std::make_shared<SHAPE_RECT>( fp->GetBoundingBox( false ) );

        for( size_t l = 0; l < m_layers.size(); ++l )
            add( area, int( l ), 0, 0, false );
    }

    // Another net's plane on a layer other than the parts' side: tracks there cut its return paths
    int top = 0;

    for( FOOTPRINT* fp : aBoard.Footprints() )
        top += fp->GetLayer() == F_Cu ? 1 : -1;

    PCB_LAYER_ID partSide = top >= 0 ? F_Cu : B_Cu;

    // A track on a plane layer cuts the return path of the signals above and below it
    m_plane = aUsePlaneLayers ? std::vector<bool>( m_layers.size(), false ) : PlaneLayers( aBoard );

    if( std::find( m_plane.begin(), m_plane.end(), true ) != m_plane.end() )
    {
        std::set<int> fast;

        for( NETINFO_ITEM* net : aBoard.GetNetInfo() )
        {
            if( net->GetNetCode() > 0 && IsFastNet( aBoard, *net ) )
                fast.insert( net->GetNetCode() );
        }

        m_fast = fast.count( code ) > 0;

        for( PCB_TRACK* t : aBoard.Tracks() )
        {
            if( t->Type() == PCB_VIA_T || t->GetNetCode() == code )
                continue;

            if( !m_fast && fast.count( t->GetNetCode() ) )
                m_fastCopper.push_back( t->GetEffectiveShape( t->GetLayer() ) );

            // A fast net pays dearly to cross a cut already in the plane above or below it
            for( size_t l = 0; m_fast && l < m_layers.size(); ++l )
            {
                if( !m_plane[l] || !t->IsOnLayer( m_layers[l] ) )
                    continue;

                for( size_t side : { l - 1, l + 1 } )
                {
                    if( side < m_layers.size() )
                        m_planeAreas.push_back( { side, t->GetEffectiveShape( m_layers[l] ), 4 } );
                }
            }
        }

        for( FOOTPRINT* fp : aBoard.Footprints() )
        {
            for( PAD* pad : fp->Pads() )
            {
                if( !m_fast && pad->GetNetCode() != code && fast.count( pad->GetNetCode() ) )
                    m_fastCopper.push_back( pad->GetEffectiveShape( pad->GetPrincipalLayer() ) );
            }
        }
    }

    for( ZONE* z : aBoard.Zones() )
    {
        if( z->GetIsRuleArea() || z->GetNetCode() == code || z->GetNetCode() <= 0 )
            continue;

        // A track across a local pour pinches the copper that carries the current
        bool local = IsLocalPour( aBoard, *z );

        for( size_t l = 0; l < m_layers.size(); ++l )
        {
            if( local && z->IsOnLayer( m_layers[l] ) )
                m_planeAreas.push_back( { l, std::make_shared<SHAPE_POLY_SET>( *z->Outline() ), 2 } );

            // With a plane inside the stack, the far outer side is a routing layer
            std::vector<bool> inner = PlaneLayers( aBoard );
            bool              outer = m_layers[l] == F_Cu || m_layers[l] == B_Cu;

            if( m_layers[l] == partSide || !z->IsOnLayer( m_layers[l] )
                || ( outer && std::count( inner.begin(), inner.end(), true ) ) )
                continue;

            m_planeAreas.push_back( { l, std::make_shared<SHAPE_RECT>( z->Outline()->BBox() ), 1 } );

            for( FOOTPRINT* fp : aBoard.Footprints() )
            {
                if( fp->Pads().size() > 2 && !IsDecouplingCap( *fp ) )
                    m_planeAreas.push_back( { l, std::make_shared<SHAPE_RECT>( fp->GetBoundingBox( false ) ), 3 } );
            }

            // A decoupling cap's return current runs in this plane from its plane pad to the plane
            // pad of the IC it serves (the IC with a supply pad nearest the cap's other pad)
            for( FOOTPRINT* cap : aBoard.Footprints() )
            {
                PAD* ret = nullptr;
                PAD* supply = nullptr;

                if( IsDecouplingCap( *cap ) )
                {
                    for( PAD* p : cap->Pads() )
                        ( p->GetNetCode() == z->GetNetCode() ? ret : supply ) = p;
                }

                if( !ret || !supply )
                    continue;

                FOOTPRINT* ic = nullptr;
                double     best = RETURN_REACH;

                for( FOOTPRINT* fp : aBoard.Footprints() )
                {
                    if( fp->Pads().size() <= 2 || IsDecouplingCap( *fp ) )
                        continue;

                    for( PAD* p : fp->Pads() )
                    {
                        double d = ( p->GetPosition() - supply->GetPosition() ).EuclideanNorm();

                        if( p->GetNetCode() == supply->GetNetCode() && d < best )
                        {
                            best = d;
                            ic = fp;
                        }
                    }
                }

                PAD* icRet = nullptr;
                best = std::numeric_limits<double>::max();

                for( PAD* p : ic ? ic->Pads() : std::deque<PAD*>() )
                {
                    double d = ( p->GetPosition() - ret->GetPosition() ).EuclideanNorm();

                    if( p->GetNetCode() == z->GetNetCode() && d < best )
                    {
                        best = d;
                        icRet = p;
                    }
                }

                if( icRet )
                {
                    m_planeAreas.push_back( { l, std::make_shared<SHAPE_SEGMENT>( ret->GetPosition(),
                                                                                  icRet->GetPosition(),
                                                                                  RETURN_WIDTH ), 4 } );
                }
            }
        }
    }

    for( FOOTPRINT* fp : aBoard.Footprints() )
    {
        for( PAD* pad : fp->Pads() )
        {
            obstacle( pad );

            if( pad->GetNetCode() == code )
                m_snaps.push_back( pad->GetPosition() );
        }

        for( BOARD_ITEM* g : fp->GraphicalItems() )
            drawing( g );

        for( ZONE* z : fp->Zones() )
            keepout( z );
    }
}


void NET_ROUTER::SetRoads( const std::vector<GIVEN_ROAD>& aRoads, bool aMayLeave )
{
    const int clearance = m_board.GetDesignSettings().m_NetSettings->GetDefaultNetclass()->GetClearance();

    m_roads.clear();
    m_mayLeave = aMayLeave;

    for( const GIVEN_ROAD& road : aRoads )
    {
        if( std::ranges::count( road.nets, m_net.GetNetCode() ) == 0 )
            continue;

        for( const GIVEN_ROAD::LEG& leg : road.legs )
            m_roads.push_back( { leg, KiROUND( road.Reach( m_width, clearance ) ) } );
    }
}


NET_ROUTE NET_ROUTER::Route( BOARD_CONNECTED_ITEM& aFrom, const VECTOR2I& aFromPos, BOARD_CONNECTED_ITEM& aTo,
                              const VECTOR2I& aToPos, const CONGESTION* aCongestion )
{
    if( !m_roads.empty() )
    {
        NET_ROUTE out = route( aFrom, aFromPos, aTo, aToPos, aCongestion, true );

        if( out.failure.empty() || !m_mayLeave )
            return out;
    }

    return route( aFrom, aFromPos, aTo, aToPos, aCongestion, false );
}


NET_ROUTE NET_ROUTER::route( BOARD_CONNECTED_ITEM& aFrom, const VECTOR2I& aFromPos, BOARD_CONNECTED_ITEM& aTo,
                              const VECTOR2I& aToPos, const CONGESTION* aCongestion, bool aOnRoad )
{
    // Near the end pads a track may narrow to the rules' minimum, as fine-pitch pins need
    int neck = std::min( m_width, m_minWidth );

    NET_ROUTE                out;
    std::optional<NET_ROUTE> best;
    float                    bestCost = 0;

    for( int reach : WINDOWS )
    {
        BOX2I window = endBox( aFrom, aFromPos );
        window.Merge( endBox( aTo, aToPos ) );

        // Lanes drawn together may go a long way round: the whole lane is searched along
        for( const std::vector<SEG>& lane : m_lanes )
        {
            for( const SEG& s : lane )
            {
                if( m_gather )
                    window.Merge( s.B );
            }
        }

        window.Inflate( reach );

        // A road may go a long way round: in the end all of it is searched along
        if( aOnRoad && reach == std::rbegin( WINDOWS )[0] )
        {
            for( const auto& [leg, side] : m_roads )
                window.Merge( leg.line.BBox( side ) );
        }

        bool  retry = false;
        float pathCost = 0;
        bool  strip = false;
        out = routeIn( aFrom, aFromPos, aTo, aToPos, window, neck, aCongestion, aOnRoad, retry, pathCost, strip );

        if( out.failure.empty() )
        {
            if( !best || pathCost < bestCost )
            {
                out.strip = strip;
                best = std::move( out );
                bestCost = pathCost;
            }

            // A path over a cap-to-IC return strip, or one paying well above the
            // straight run (vias, a pour nick), may only lack the room to go round: a wider window
            // is tried, and the cheaper path kept. A path found at 5 mm
            // stands: searching 12 mm again for it was half the run time
            VECTOR2I d = aToPos - aFromPos;
            float    straight = float( std::max( std::abs( d.x ), std::abs( d.y ) )
                                       + 0.414 * std::min( std::abs( d.x ), std::abs( d.y ) ) )
                             / CELL;

            if( m_gather || !strip && ( reach >= WINDOWS[1] || pathCost - straight < WIDEN_EXCESS ) )
                break;
        }
        else if( !retry || m_gather )
        {
            break;
        }
    }

    // The windows above stop short of a way round that leaves the ends' neighbourhood: a path
    // that still hops layers gets one try over the whole board, and the cheaper path is kept
    if( best && m_wide
        && std::any_of( best->built.items.begin(), best->built.items.end(),
                        []( const auto& i ) { return i->Type() == PCB_VIA_T; } ) )
    {
        bool  retry = false;
        float pathCost = 0;
        bool  strip = false;
        out = routeIn( aFrom, aFromPos, aTo, aToPos, m_board.GetBoardEdgesBoundingBox(), neck, aCongestion, aOnRoad,
                       retry, pathCost, strip, bestCost );

        if( out.failure.empty() && pathCost < bestCost )
        {
            out.strip = strip;
            best = std::move( out );
        }
    }

    return best ? std::move( *best ) : std::move( out );
}


NET_ROUTE NET_ROUTER::routeIn( BOARD_CONNECTED_ITEM& aFrom, const VECTOR2I& aFromPos, BOARD_CONNECTED_ITEM& aTo,
                               const VECTOR2I& aToPos, const BOX2I& aWindow, int aNeck,
                               const CONGESTION* aCongestion, bool aOnRoad, bool& aRetry, float& aCost,
                               bool& aStrip, float aMost )
{
    m_searched.Merge( aWindow );

    size_t layers = m_layers.size();
    int    halfW = m_width / 2;
    int    halfN = aNeck / 2;
    int    halfV = m_via / 2;

    // The grid has a cell centre on the finer end pad, else on aFromPos: a fine-pitch pin off the
    // grid loses its exit to the cell margin
    auto padMin = []( const BOARD_CONNECTED_ITEM& aItem )
    {
        if( aItem.Type() != PCB_PAD_T )
            return std::numeric_limits<int>::max();

        const PAD& pad = static_cast<const PAD&>( aItem );
        VECTOR2I   size = pad.GetSize( pad.GetPrincipalLayer() );
        return std::min( size.x, size.y );
    };

    VECTOR2I   at = padMin( aTo ) < padMin( aFrom ) ? aTo.GetPosition() : aFromPos;
    ROUTE_GRID map;
    map.origin = at - VECTOR2I( ( at.x - aWindow.GetLeft() ) / CELL * CELL,
                                ( at.y - aWindow.GetTop() ) / CELL * CELL );
    map.w = ( aWindow.GetRight() - map.origin.x ) / CELL + 1;
    map.h = ( aWindow.GetBottom() - map.origin.y ) / CELL + 1;

    size_t plane = size_t( map.w ) * map.h;
    map.track.assign( layers, std::vector<uint8_t>( plane, FREE ) );
    map.via.assign( plane, 0 );
    map.soft.assign( layers, std::vector<uint8_t>( aCongestion ? plane : 0, 0 ) );
    map.viaSoft.assign( aCongestion ? plane : 0, 0 );
    map.under.assign( layers, std::vector<uint8_t>( plane, 0 ) );
    map.hug.assign( layers, std::vector<uint8_t>( plane, 0 ) );
    map.offCentre.assign( plane, 0 );
    map.planeLevel.assign( layers, std::vector<uint8_t>( plane, 0 ) );

    // How far each cell lies beyond the tube of the planned lane this connection belongs to
    std::vector<uint8_t>      tube;
    std::vector<PCB_LAYER_ID> tubeLayer; ///< the planned layer of the lane where it passes nearest each cell

    for( const std::vector<SEG>& lane : m_lanes )
    {
        double reach = 1500000;

        if( ( lane.front().A - aFromPos ).EuclideanNorm() < reach && ( lane.back().B - aToPos ).EuclideanNorm() < reach
            || ( lane.front().A - aToPos ).EuclideanNorm() < reach && ( lane.back().B - aFromPos ).EuclideanNorm() < reach )
        {
            // Beyond the reach of the lane the cost is the same everywhere: only its surroundings are measured
            tube.assign( plane, TUBE_REACH );
            tubeLayer.assign( m_laneLayers.empty() ? 0 : plane, UNDEFINED_LAYER );

            BOX2I near( lane.front().A );

            for( const SEG& s : lane )
            {
                near.Merge( s.A );
                near.Merge( s.B );
            }

            near.Inflate( ( TUBE_RADIUS + TUBE_REACH ) * CELL );

            for( int y = 0; y < map.h; ++y )
            {
                for( int x = 0; x < map.w; ++x )
                {
                    VECTOR2I p = map.At( y * map.w + x );

                    if( !near.Contains( p ) )
                        continue;

                    int64_t best = INT64_MAX;
                    int64_t held = INT64_MAX;

                    for( size_t k = 0; k < lane.size(); ++k )
                    {
                        const int64_t distance = lane[k].SquaredDistance( p );

                        if( distance < std::min( best, held ) && !tubeLayer.empty() )
                            tubeLayer[y * map.w + x] = m_laneLayers[k];

                        int64_t& nearest = !m_laneHold.empty() && m_laneHold[k] ? held : best;
                        nearest = std::min( nearest, distance );
                    }

                    int cells = int( std::sqrt( double( std::min( best, held ) ) ) / CELL ) - TUBE_RADIUS;

                    // Off a line to stay on, but not so far that the lane may not pass
                    if( held < best && cells < TUBE_REACH )
                        cells = std::min( int( std::sqrt( double( held ) ) / CELL ) * HOLD_COST, TUBE_REACH - 1 );

                    tube[y * map.w + x] = uint8_t( std::clamp( cells, 0, TUBE_REACH ) );
                }
            }

            break;
        }
    }

    // Per layer, the cells that would crowd a line planned for another net
    std::vector<std::vector<uint8_t>> reserved( m_reserved.empty() ? 0 : layers, std::vector<uint8_t>( plane, 0 ) );
    std::vector<uint8_t>              viaReserved( m_reserved.empty() ? 0 : plane, 0 );
    std::vector<std::vector<float>>   fought( m_gather ? layers : 0, std::vector<float>( plane, 0 ) );

    for( const RESERVED& r : m_reserved )
    {
        const size_t l = std::find( m_layers.begin(), m_layers.end(), r.layer ) - m_layers.begin();

        if( l == m_layers.size() )
            continue;

        const SHAPE_SEGMENT shape( r.line, r.width );
        const int           room = m_reservedClearance + MARGIN + halfW;
        const int           viaRoom = m_reservedClearance + MARGIN + halfV;

        if( !shape.BBox( viaRoom ).Intersects( aWindow ) )
            continue;

        if( r.cost > 0 && m_gather )
        {
            map.ForCells( shape, room, [&]( int aCell, int aDist ) { fought[l][aCell] += r.cost; } );
            continue;
        }

        map.ForCells( shape, std::max( room + HUG_BAND, viaRoom ),
                      [&]( int aCell, int aDist )
                      {
                          if( aDist < room )
                              reserved[l][aCell] = TAKEN;
                          else if( r.drawn && aDist < room + HUG_BAND )
                              reserved[l][aCell] = std::max<uint8_t>( reserved[l][aCell], BESIDE );

                          if( aDist < viaRoom )
                              viaReserved[aCell] = 1;
                      } );
    }

    // Per layer, the cells where a track would wall in another net's pin
    std::vector<std::vector<uint8_t>> wayOut( m_intoPour ? layers : 0, std::vector<uint8_t>( plane, 0 ) );

    for( const auto& [way, l] : m_waysOut )
    {
        if( !wayOut.empty() )
            map.ForCells( SHAPE_SEGMENT( way, 0 ), halfW + MARGIN, [&]( int aCell, int ) { wayOut[l][aCell] = 1; } );
    }

    auto planeAreas = [&]( int aTop, int aBottom )
    {
        for( const PLANE_AREA& a : m_planeAreas )
        {
            if( a.area->Type() == SH_RECT && static_cast<const SHAPE_RECT&>( *a.area ).GetRadius() == 0
                && a.area->BBox().Intersects( aWindow ) )
            {
                // The cells whose centres are in the rectangle, set a row at a time
                BOX2I r = a.area->BBox();
                auto  ceilDiv = []( int64_t n ) { return n >= 0 ? ( n + CELL - 1 ) / CELL : -( -n / CELL ); };
                auto  floorDiv = []( int64_t n ) { return n >= 0 ? n / CELL : -( ( -n + CELL - 1 ) / CELL ); };
                int   x0 = int( std::max<int64_t>( 0, ceilDiv( int64_t( r.GetLeft() ) - map.origin.x ) ) );
                int   x1 = int( std::min<int64_t>( map.w - 1, floorDiv( int64_t( r.GetRight() ) - map.origin.x ) ) );
                int   y0 = int( std::max<int64_t>( aTop, ceilDiv( int64_t( r.GetTop() ) - map.origin.y ) ) );
                int   y1 = int( std::min<int64_t>( aBottom - 1, floorDiv( int64_t( r.GetBottom() ) - map.origin.y ) ) );

                for( int y = y0; y <= y1; ++y )
                {
                    uint8_t* row = &map.planeLevel[a.layer][size_t( y ) * map.w];

                    for( int x = x0; x <= x1; ++x )
                        row[x] = std::max( row[x], a.level );
                }
            }
            else if( a.area->BBox().Intersects( aWindow ) )
            {
                map.ForCells( *a.area, 1,
                              [&]( int aCell, int )
                              {
                                  uint8_t& lv = map.planeLevel[a.layer][aCell];
                                  lv = std::max( lv, a.level );
                              }, aTop, aBottom );
            }
        }
    };

    // Most of the time goes here, so the rows are shared out: no two threads write the same cell
    auto obstacles = [&]( int aTop, int aBottom )
    {
        planeAreas( aTop, aBottom );

        for( const OBSTACLE& o : m_obstacles )
        {
            int trackReach = o.track < 0 ? 0 : o.track + MARGIN + halfW + ( o.copper ? ROOM : 0 );
            int viaReach = o.via < 0 ? 0 : o.via + MARGIN + halfV;
            int viaRoom = o.pad && o.via >= 0 ? viaReach + VIA_ROOM : viaReach;
            bool hug = o.track >= 0 && o.copper && !o.pad && o.shape->Type() == SH_SEGMENT;
            int  reach = std::max( hug ? trackReach + HUG_BAND : trackReach, viaRoom );

            if( !BOX2I( o.box ).Inflate( reach ).Intersects( aWindow ) )
                continue;

            // Copper on one layer couples into a track right over or under it on another
            if( o.under )
            {
                map.ForCells( *o.shape, halfW,
                              [&]( int aCell, int )
                              {
                                  for( size_t l = 0; l < layers; ++l )
                                      map.under[l][aCell] |= l != size_t( o.layer );
                              }, aTop, aBottom );
            }

            // A rip-up search may cross rippable copper, at a cost
            if( o.soft && aCongestion )
            {
                map.ForCells( *o.shape, reach,
                              [&]( int aCell, int aDist )
                              {
                                  if( aDist < o.track + MARGIN + halfW )
                                      map.soft[o.layer][aCell] = 1;

                                  if( aDist < viaReach )
                                      map.viaSoft[aCell] = 1;
                              }, aTop, aBottom );
                continue;
            }

            map.ForCells( *o.shape, reach,
                          [&]( int aCell, int aDist )
                          {
                              if( o.track >= 0 )
                              {
                                  int     base = o.track + MARGIN;
                                  uint8_t state = aDist < base + halfN   ? BLOCKED
                                                  : aDist < base + halfW ? NECK_CELL
                                                  : aDist < trackReach   ? ROOM_CELL
                                                                         : FREE;
                                  uint8_t& cell = map.track[o.layer][aCell];
                                  cell = std::max( cell, state );

                                  if( hug && aDist >= trackReach && aDist < trackReach + HUG_BAND )
                                      map.hug[o.layer][aCell] = 1;
                              }

                              if( o.via >= 0 && aDist < viaReach )
                                  map.via[aCell] = 1;
                              else if( aDist < viaRoom && !map.via[aCell] )
                                  map.via[aCell] = 2;
                          }, aTop, aBottom );
        }
    };

    GetKiCadThreadPool().submit_blocks( 0, map.h, obstacles ).wait();

    // Plane layers: no track for a signal, none under a fast net for power; vias still pass
    for( size_t l = 0; l < layers; ++l )
    {
        if( !m_plane[l] )
            continue;

        if( m_fast || m_switching || m_signal )
            map.track[l].assign( plane, BLOCKED );

        for( const std::shared_ptr<SHAPE>& copper : m_fastCopper )
        {
            if( copper->BBox().Intersects( aWindow ) )
                map.ForCells( *copper, halfW, [&]( int aCell, int ) { map.track[l][aCell] = BLOCKED; } );
        }
    }

    // The net's own vias, laid since the obstacles were collected too: a new via keeps its drill
    // the hole-to-hole distance off theirs
    for( PCB_TRACK* item : m_board.Tracks() )
    {
        if( item->Type() == PCB_VIA_T && item->GetNetCode() == m_net.GetNetCode() )
        {
            map.ForCells( *item->GetEffectiveHoleShape(), m_board.GetDesignSettings().m_HoleToHoleMin + MARGIN + halfV,
                          [&]( int aCell, int ) { map.via[aCell] = 1; } );
        }
    }

    // On an end pad, or within half a track of it, off both its centre lines: a track turning there
    // meets the pad off centre
    for( const BOARD_CONNECTED_ITEM* end : { &aFrom, &aTo } )
    {
        if( end->Type() != PCB_PAD_T )
            continue;

        const PAD& pad = static_cast<const PAD&>( *end );

        for( size_t l = 0; l < layers; ++l )
        {
            if( !pad.IsOnLayer( m_layers[l] ) )
                continue;

            map.ForCells( *pad.GetEffectiveShape( m_layers[l] ), halfW,
                          [&]( int aCell, int )
                          {
                              VECTOR2I v = map.At( aCell ) - pad.GetPosition();
                              RotatePoint( v, -pad.GetOrientation() );

                              if( std::abs( v.x ) > CELL / 2 && std::abs( v.y ) > CELL / 2 )
                                  map.offCentre[aCell] |= 1 << l;
                          } );
        }
    }

    // Narrowed cells are usable only near the two ends
    BOX2I   fromBox = endBox( aFrom, aFromPos );
    BOX2I   toBox = endBox( aTo, aToPos );
    int64_t neckReach2 = int64_t( NECK_REACH ) * NECK_REACH;
    int64_t stubReach2 = int64_t( STUB_REACH ) * STUB_REACH;

    // Near a small end pad the track is no wider than the pad, though never below the rules' minimum
    auto stubOf = [&]( const BOARD_CONNECTED_ITEM& aItem )
    {
        return aItem.Type() == PCB_PAD_T ? std::max( m_minWidth, m_stubScale * StubWidth( static_cast<const PAD&>( aItem ) ) )
                                         : std::numeric_limits<int>::max();
    };

    int stubFrom = stubOf( aFrom );
    int stubTo = stubOf( aTo );

    // Kept to its roads, the net may run along them and round its two ends as far as they are away: per layer,
    // whether each cell is on them, found out when the search first asks
    enum : uint8_t { UNASKED, ON_ROAD, OFF_ROAD };
    std::vector<std::vector<uint8_t>> rides( aOnRoad ? layers : 0, std::vector<uint8_t>( plane, UNASKED ) );
    double                            fromAway = std::numeric_limits<double>::max();
    double                            toAway = std::numeric_limits<double>::max();

    for( const auto& [leg, side] : m_roads )
    {
        fromAway = std::min( fromAway, double( leg.line.Distance( aFromPos ) ) + side );
        toAway = std::min( toAway, double( leg.line.Distance( aToPos ) ) + side );
    }

    auto onRoad = [&]( size_t aLayer, int aCell )
    {
        uint8_t& known = rides[aLayer][aCell];

        if( known == UNASKED )
        {
            const VECTOR2I p = map.At( aCell );
            const bool     on = ( p - aFromPos ).EuclideanNorm() <= fromAway || ( p - aToPos ).EuclideanNorm() <= toAway
                            || std::ranges::any_of( m_roads, [&]( const auto& ride )
                                       { return ride.first.layer == m_layers[aLayer] && ride.first.line.Distance( p ) <= ride.second; } );
            known = on ? ON_ROAD : OFF_ROAD;
        }

        return known == ON_ROAD;
    };

    auto passable = [&]( size_t aLayer, int aCell )
    {
        // A lane drawn with others stays in the corridor of its plan
        if( m_gather && !tube.empty() && tube[aCell] == TUBE_REACH )
            return false;

        if( aOnRoad && !onRoad( aLayer, aCell ) )
            return false;

        uint8_t s = map.track[aLayer][aCell];

        if( s != NECK_CELL )
            return s < NECK_CELL;

        VECTOR2I p = map.At( aCell );
        return fromBox.SquaredDistance( p ) <= neckReach2 || toBox.SquaredDistance( p ) <= neckReach2;
    };

    // Ends: the anchor (a pad or via centre) when it is free; else any free cell of the item away
    // from the points BuildTrack would snap an end to, for a zone only its fill near the anchor
    auto ends = [&]( BOARD_CONNECTED_ITEM& aItem, const VECTOR2I& aAnchor, std::vector<int>& aOut )
    {
        int anchor = map.Nearest( aAnchor );

        for( size_t l = 0; l < layers && anchor >= 0; ++l )
        {
            if( aItem.IsOnLayer( m_layers[l] ) && passable( l, anchor ) )
                aOut.push_back( int( l * plane + anchor ) );
        }

        if( !aOut.empty() )
            return true;

        for( size_t l = 0; l < layers; ++l )
        {
            if( !aItem.IsOnLayer( m_layers[l] ) )
                continue;

            auto consider = [&]( int aCell, int )
            {
                VECTOR2I at = map.At( aCell );

                for( const VECTOR2I& s : m_snaps )
                {
                    if( s != at && ( s - at ).EuclideanNorm() <= SNAP )
                        return;
                }

                if( passable( l, aCell ) )
                    aOut.push_back( int( l * plane + aCell ) );
            };

            if( aItem.Type() != PCB_ZONE_T )
            {
                map.ForCells( *aItem.GetEffectiveShape( m_layers[l] ), 1, consider );
                continue;
            }

            const ZONE& zone = static_cast<const ZONE&>( aItem );
            int         reach = ZONE_REACH / CELL;
            VECTOR2I    c = map.Xy( std::max( anchor, 0 ) );

            for( int y = std::max( 0, c.y - reach ); y <= std::min( map.h - 1, c.y + reach ) && anchor >= 0; ++y )
            {
                for( int x = std::max( 0, c.x - reach ); x <= std::min( map.w - 1, c.x + reach ); ++x )
                {
                    if( zone.HitTestFilledArea( m_layers[l], map.At( y * map.w + x ) ) )
                        consider( y * map.w + x, 0 );
                }
            }
        }

        return false;
    };

    VECTOR2I toAnchor = aTo.Type() == PCB_PAD_T || aTo.Type() == PCB_VIA_T ? aTo.GetPosition() : aToPos;

    std::vector<int> starts, goals;
    ends( aFrom, aFromPos, starts );
    bool             toExact = ends( aTo, toAnchor, goals );
    NET_ROUTE        out;

    if( starts.empty() || goals.empty() )
    {
        VECTOR2I at = starts.empty() ? aFromPos : toAnchor;
        out.failure = "a pad has no clear exit, even narrowed to the minimum track width";

        for( const OBSTACLE& o : m_obstacles )
        {
            if( o.track == 0 && o.shape->Type() == SH_POLY_SET && o.shape->Collide( at ) )
            {
                out.failure = "a pad lies inside a rule area that forbids tracks; move the part or the "
                              "rule area";
            }
        }

        return out;
    }

    // The tracks and vias already joined to aFrom, through a pour too, are starts too: a route leaves its side's copper
    // where that is best, instead of running along it and touching it twice, closing a loop
    std::vector<BOARD_CONNECTED_ITEM*> fromSide = m_board.GetConnectivity()->GetConnectedItems( &aFrom );

    for( BOARD_CONNECTED_ITEM* item : fromSide )
    {
        if( item->Type() != PCB_TRACE_T && item->Type() != PCB_VIA_T )
            continue;

        for( size_t l = 0; l < layers; ++l )
        {
            if( !item->IsOnLayer( m_layers[l] ) )
                continue;

            map.ForCells( *item->GetEffectiveShape( m_layers[l] ), 1,
                          [&]( int aCell, int )
                          {
                              if( passable( l, aCell ) )
                                  starts.push_back( int( l * plane + aCell ) );
                          } );
        }
    }

    searchSteps += plane * layers;
    std::vector<uint8_t> target( plane * layers, 0 );

    for( int g : goals )
        target[g] = 1;

    // The net's tracks and vias not on aFrom's side are goals too (2): a route ends where it first
    // meets that copper, instead of running alongside it as a parallel copy or a loop
    BOX2I goal = toExact ? BOX2I( map.At( goals.front() % plane ), VECTOR2I( 0, 0 ) ) : toBox;

    for( PCB_TRACK* item : m_board.Tracks() )
    {
        if( ( item->Type() != PCB_TRACE_T && item->Type() != PCB_VIA_T ) || item->GetNetCode() != m_net.GetNetCode()
            || std::find( fromSide.begin(), fromSide.end(), item ) != fromSide.end() )
        {
            continue;
        }

        for( size_t l = 0; l < layers; ++l )
        {
            if( !item->IsOnLayer( m_layers[l] ) )
                continue;

            map.ForCells( *item->GetEffectiveShape( m_layers[l] ), 1,
                          [&]( int aCell, int )
                          {
                              if( passable( l, aCell ) && !target[l * plane + aCell] )
                              {
                                  target[l * plane + aCell] = 2;
                                  goal.Merge( BOX2I( map.At( aCell ), VECTOR2I( 0, 0 ) ) );
                              }
                          } );
        }
    }

    // So is each filled piece of its pours that nothing on aFrom's side lies in (3)
    for( const ZONE* zone : m_board.Zones() )
    {
        if( !m_intoPour || zone->GetIsRuleArea() || zone->GetNetCode() != m_net.GetNetCode() )
            continue;

        for( size_t l = 0; l < layers; ++l )
        {
            if( !zone->IsOnLayer( m_layers[l] ) || !zone->HasFilledPolysForLayer( m_layers[l] ) )
                continue;

            const std::shared_ptr<SHAPE_POLY_SET>& fill = zone->GetFilledPolysList( m_layers[l] );

            for( int i = 0; i < fill->OutlineCount(); ++i )
            {
                const SHAPE_LINE_CHAIN& outline = fill->COutline( i );

                if( !outline.BBox().Intersects( aWindow )
                    || std::any_of( fromSide.begin(), fromSide.end(),
                                    [&]( BOARD_CONNECTED_ITEM* item )
                                    {
                                        return item->Type() != PCB_ZONE_T && item->IsOnLayer( m_layers[l] )
                                               && item->GetEffectiveShape( m_layers[l] )->Collide( &outline );
                                    } ) )
                {
                    continue;
                }

                // Row by row, between the crossings of the outline
                for( int y = 0; y < map.h; ++y )
                {
                    const VECTOR2I   row = map.At( y * map.w );
                    std::vector<int> crossings;

                    for( int s = 0; s < outline.SegmentCount(); ++s )
                    {
                        const SEG side = outline.CSegment( s );

                        if( ( side.A.y > row.y ) != ( side.B.y > row.y ) )
                            crossings.push_back( side.A.x + KiROUND( double( side.B.x - side.A.x ) * ( row.y - side.A.y ) / ( side.B.y - side.A.y ) ) );
                    }

                    std::sort( crossings.begin(), crossings.end() );

                    for( size_t c = 0; c + 1 < crossings.size(); c += 2 )
                    {
                        const int first = std::max( 0, ( crossings[c] - row.x + CELL - 1 ) / CELL );

                        for( int x = first; x < map.w && map.At( y * map.w + x ).x <= crossings[c + 1]; ++x )
                        {
                            const int cell = y * map.w + x;

                            if( passable( l, cell ) && !target[l * plane + cell] )
                            {
                                target[l * plane + cell] = 3;
                                goal.Merge( BOX2I( map.At( cell ), VECTOR2I( 0, 0 ) ) );
                            }
                        }
                    }
                }
            }
        }
    }

    // A plain flood fill first, back from the goals and one via at a time.  It proves a window hopeless far faster than
    // an exhaustive A*, and tells how many vias are left at least from each cell; those it has not come to by the time
    // it meets a start have no fewer than that start
    constexpr uint8_t    UNSEEN = std::numeric_limits<uint8_t>::max();
    std::vector<uint8_t> viasLeft( target.size(), UNSEEN );
    std::vector<uint8_t> closed( target.size(), 0 );
    std::vector<int>     later; ///< a via away from the cells flooded so far
    uint8_t              level = 0;
    bool                 reachable = false;

    for( int s : starts )
        closed[s] = 1;

    for( size_t node = 0; node < target.size(); ++node )
    {
        if( target[node] )
            later.push_back( int( node ) );
    }

    while( !later.empty() )
    {
        std::vector<int> queue;

        auto visit = [&]( int aNode )
        {
            if( viasLeft[aNode] == UNSEEN && ( closed[aNode] || passable( aNode / plane, int( aNode % plane ) ) ) )
            {
                viasLeft[aNode] = level;
                queue.push_back( aNode );
            }
        };

        for( int node : std::exchange( later, {} ) )
            visit( node );

        for( size_t q = 0; q < queue.size() && !reachable; ++q )
        {
            int    node = queue[q];
            int    cell = int( node % plane );
            size_t l = node / plane;
            int    x = cell % map.w;
            int    y = cell / map.w;

            reachable = closed[node];

            for( int d = 0; d < 8; ++d )
            {
                if( x + DX[d] >= 0 && y + DY[d] >= 0 && x + DX[d] < map.w && y + DY[d] < map.h )
                    visit( int( l * plane + ( y + DY[d] ) * map.w + x + DX[d] ) );
            }

            for( size_t l2 = 0; l2 < layers && map.via[cell] != 1; ++l2 )
            {
                if( viasLeft[l2 * plane + cell] == UNSEEN )
                    later.push_back( int( l2 * plane + cell ) );
            }
        }

        if( reachable )
            break;

        level = std::min<uint8_t>( level + 1, UNSEEN - 1 );
    }

    if( !reachable )
    {
        aRetry = true;
        out.failure = "no path keeps the clearances on any copper layer; move parts apart, or free room "
                      "near the pads";
        return out;
    }

    // A*: costs in cells; the octile distance to the target box never overestimates them, and is
    // weighted a little to search far fewer cells
    int   fromAxes = padAxes( aFrom );
    int   toAxes = padAxes( aTo );

    auto heuristic = [&]( int aCell )
    {
        VECTOR2I p = map.At( aCell );
        double   dx = std::max( { 0, goal.GetLeft() - p.x, p.x - goal.GetRight() } ) / double( CELL );
        double   dy = std::max( { 0, goal.GetTop() - p.y, p.y - goal.GetBottom() } ) / double( CELL );
        return float( std::max( dx, dy ) + ( M_SQRT2 - 1 ) * std::min( dx, dy ) );
    };

    std::vector<float>  cost( target.size(), std::numeric_limits<float>::max() );
    std::vector<int>    parent( target.size(), -1 );
    int64_t             viaGap2 = SEG::Square( m_board.GetDesignSettings().m_HoleToHoleMin + m_via );
    std::vector<int8_t> dir( target.size(), -1 );
    std::vector<int>    lastVia( target.size(), -1 ); ///< the last via of the path to a cell
    const float         ripCost = RIP_COST * ( m_intoPour ? MAKEWAY_RIP : 1 );

    using ENTRY = std::pair<float, int>;
    std::priority_queue<ENTRY, std::vector<ENTRY>, std::greater<ENTRY>> open;

    const auto viasOf = [&]( int aNode ) { return std::min( viasLeft[aNode], level ) * VIA_COST * m_viaScale; };

    // Weighted A* need not reopen a cell it has expanded; doing so only multiplies the work
    std::fill( closed.begin(), closed.end(), 0 );

    auto relax = [&]( int aNode, int aFrom, float aCost, int aDir )
    {
        if( !closed[aNode] && aCost < cost[aNode] )
        {
            const float ahead = heuristic( int( aNode % plane ) );

            if( aCost + viasOf( aNode ) + ( 1 - HUG_DISCOUNT ) * ahead >= aMost )
                return;

            cost[aNode] = aCost;
            parent[aNode] = aFrom;
            dir[aNode] = int8_t( aDir );
            open.push( { aCost + viasOf( aNode ) + GREED * ahead, aNode } );
        }
    };

    for( int s : starts )
        relax( s, -1, 0, -1 );

    int    found = -1;
    size_t popped = 0;

    while( !open.empty() )
    {
        // A big board can search for seconds; keep the editor painting and cancellable
        ++searchSteps;

        if( ++popped % 256 == 0 )
            TOOL_PROGRESS::Tick();

        auto [f, node] = open.top();
        open.pop();

        int    cell = int( node % plane );
        size_t l = node / plane;

        if( closed[node] || f > cost[node] + viasOf( node ) + GREED * heuristic( cell ) + 1e-3f )
            continue;

        closed[node] = 1;

        if( parent[node] >= 0 )
            lastVia[node] = parent[node] % plane == node % plane ? node : lastVia[parent[node]];

        if( target[node] )
        {
            found = node;
            break;
        }

        int  x = cell % map.w;
        int  y = cell / map.w;

        for( int d = 0; d < 8; ++d )
        {
            int nx = x + DX[d];
            int ny = y + DY[d];
            int turn = dir[node] < 0 ? 0 : dirTurn( dir[node], d );

            if( nx < 0 || ny < 0 || nx >= map.w || ny >= map.h || turn > 3 || !passable( l, ny * map.w + nx ) )
                continue;

            int     next = int( l * plane + ny * map.w + nx );
            uint8_t state = map.track[l][ny * map.w + nx];
            float   len = d % 2 ? float( M_SQRT2 ) : 1.0f;
            float   step = len + BEND_COST[turn];

            step += len * ( state == ROOM_CELL ? ROOM_COST : state == NECK_CELL ? NECK_COST : 0 );
            step += len * ( map.under[l][ny * map.w + nx] ? UNDER_COST : 0 );
            step -= len * ( map.hug[l][ny * map.w + nx] && state == FREE ? HUG_DISCOUNT : 0 );

            if( !tube.empty() )
                step += len * TUBE_COST * tube[ny * map.w + nx];

            if( !tubeLayer.empty() && tubeLayer[ny * map.w + nx] != UNDEFINED_LAYER
                && m_layers[l] != tubeLayer[ny * map.w + nx] )
                step += len * OFF_LAYER_COST;

            if( !reserved.empty() )
            {
                uint8_t lies = reserved[l][ny * map.w + nx];
                step += len * ( lies == TAKEN ? m_reservedCost : m_gather && lies == APART ? APART_COST : 0 );
            }

            if( !wayOut.empty() && wayOut[l][ny * map.w + nx] )
                step += len * m_wayOutCost;

            if( m_gather )
                step += len * fought[l][ny * map.w + nx];

            step += len * ( map.offCentre[ny * map.w + nx] >> l & 1 ? OFF_CENTRE_COST : 0 );
            step += len * ( map.planeLevel[l][ny * map.w + nx] == 4   ? m_returnCost
                            : map.planeLevel[l][ny * map.w + nx] == 3 ? PLANE_IC_COST
                            : map.planeLevel[l][ny * map.w + nx] == 2 ? POUR_COST
                            : map.planeLevel[l][ny * map.w + nx] == 1 ? PLANE_COST
                                                                      : 0 );

            if( d % 2 )
                step += len * DIAG_COST;
            if( ( parent[node] < 0 && !( fromAxes >> d & 1 ) ) || ( target[next] == 1 && !( toAxes >> d & 1 ) ) )
                step += PAD_COST;

            if( aCongestion && map.soft[l][ny * map.w + nx] )
            {
                auto it = aCongestion->find( congestionKey( l, map.At( ny * map.w + nx ) ) );
                step += len * ( ripCost + ( it == aCongestion->end() ? 0 : it->second ) );
            }

            relax( next, node, cost[node] + step, d );
        }

        // A via of the path itself so near that their drills would be closer than hole-to-hole
        auto viaBehind = [&]()
        {
            for( int v = lastVia[node]; v >= 0; v = lastVia[parent[v]] )
            {
                if( ( map.At( int( v % plane ) ) - map.At( cell ) ).SquaredEuclideanNorm() <= viaGap2 )
                    return true;
            }

            return false;
        };

        for( size_t l2 = 0; l2 < layers && map.via[cell] != 1; ++l2 )
        {
            size_t other = l2 * plane + cell;

            if( l2 != l && !closed[other] && cost[node] + VIA_COST * m_viaScale < cost[other] && passable( l2, cell )
                && !viaBehind() )
            {
                float rip = 0;

                // Over rippable copper, plus the history of conflict there on any layer, so a via
                // that keeps being ripped moves elsewhere
                if( aCongestion && map.viaSoft[cell] )
                {
                    rip = ripCost * 10;

                    for( size_t lh = 0; lh < layers; ++lh )
                    {
                        auto it = aCongestion->find( congestionKey( lh, map.At( cell ) ) );
                        rip += it == aCongestion->end() ? 0 : it->second * 10;
                    }
                }

                float crowd = map.via[cell] == 2 ? VIA_ROOM_COST : 0;

                if( !viaReserved.empty() && viaReserved[cell] )
                    crowd += m_reservedCost * 10;

                if( m_gather )
                    crowd += ( fought[l][cell] + fought[l2][cell] ) * 10;

                relax( int( l2 * plane + cell ), node, cost[node] + VIA_COST * m_viaScale + rip + crowd, -1 );
            }
        }
    }

    if( found < 0 )
    {
        aRetry = true;
        out.failure = "no path keeps the clearances on any copper layer; move parts apart, or free room "
                      "near the pads";
        return out;
    }

    // Ended on aTo's tracks: no landing on its pad centre, but on the centre line of the track or
    // via met, so the joint overlaps solidly instead of touching at an edge
    std::optional<SEG> joined;

    if( target[found] != 1 )
        toExact = false;

    if( target[found] == 2 )
    {
        PCB_LAYER_ID layer = m_layers[found / plane];
        VECTOR2I     at = map.At( int( found % plane ) );

        for( PCB_TRACK* t : m_board.Tracks() )
        {
            if( t->GetNetCode() == m_net.GetNetCode() && t->IsOnLayer( layer )
                && std::find( fromSide.begin(), fromSide.end(), t ) == fromSide.end()
                && t->GetEffectiveShape( layer )->Collide( at, CELL ) )
            {
                joined = SEG( t->GetStart(), t->GetEnd() );
                break;
            }
        }
    }

    // Back to front, then cut into runs per layer, joined by vias
    std::vector<int> path;

    for( int n = found; n >= 0; n = parent[n] )
        path.push_back( n );

    std::reverse( path.begin(), path.end() );

    aCost = cost[found];

    for( int n : path )
        aStrip |= map.planeLevel[n / plane][n % plane] == 4;

    struct RUN
    {
        size_t                layer;
        std::vector<VECTOR2I> cells; ///< corner cells, as x, y
    };

    std::vector<RUN> runs;

    for( int n : path )
    {
        size_t l = n / plane;

        if( runs.empty() || runs.back().layer != l )
            runs.push_back( { l, {} } );

        runs.back().cells.push_back( map.Xy( int( n % plane ) ) );
    }

    // A layer change on the net's own via uses that via instead of drilling a second beside it
    std::vector<std::optional<VECTOR2I>> reuse( runs.size() );

    for( size_t r = 1; r < runs.size(); ++r )
    {
        const VECTOR2I& c = runs[r].cells.front();
        VECTOR2I        at = map.At( c.y * map.w + c.x );

        for( PCB_TRACK* t : m_board.Tracks() )
        {
            if( t->Type() == PCB_VIA_T && t->GetNetCode() == m_net.GetNetCode()
                && ( t->GetPosition() - at ).EuclideanNorm() < m_via )
            {
                reuse[r] = t->GetPosition();
            }
        }
    }

    // Walk the octilinear segment aA -> aB on aLayer: false if a cell is not passable; counts the
    // cells that cost extra into aTight
    auto walk = [&]( size_t aLayer, const VECTOR2I& aA, const VECTOR2I& aB, int& aTight )
    {
        VECTOR2I d( sign( aB.x - aA.x ), sign( aB.y - aA.y ) );

        for( VECTOR2I p = aA; p != aB; )
        {
            p += d;
            int c = p.y * map.w + p.x;

            if( !passable( aLayer, c ) )
                return false;

            aTight += ( map.track[aLayer][c] != FREE ) + map.under[aLayer][c] + ( map.offCentre[c] >> aLayer & 1 )
                      + ( map.planeLevel[aLayer][c] == 2 ) + ( map.planeLevel[aLayer][c] == 4 )
                      + ( !reserved.empty() && reserved[aLayer][c] == TAKEN )
                      + ( m_gather && !reserved.empty() && reserved[aLayer][c] != BESIDE )
                      + ( m_gather && fought[aLayer][c] > 0 );
        }

        return true;
    };

    // Whether the segment aA -> aB leaves or enters a pad along its axis, when it is the path's
    // first or last
    auto axial = [&]( const RUN& aRun, const VECTOR2I& aA, const VECTOR2I& aB, bool aFirst, bool aLast )
    {
        int d = dirOf( aA, aB );

        return !( aFirst && &aRun == &runs.front() && !( fromAxes >> d & 1 ) )
               && !( aLast && &aRun == &runs.back() && !( toAxes >> d & 1 ) );
    };

    // String pulling: from each corner, jump to the farthest later corner that one straight or one
    // 45 degree bend reaches through cells as free as the path it replaces, keeping pad exits axial
    for( RUN& run : runs )
    {
        std::vector<VECTOR2I> pts = corners( run.cells );
        std::vector<VECTOR2I> pulled{ pts.front() };

        for( size_t i = 0; i + 1 < pts.size(); )
        {
            size_t j = pts.size() - 1;

            for( ; j > i + 1; --j )
            {
                int was = 0;

                for( size_t k = i; k < j; ++k )
                    walk( run.layer, pts[k], pts[k + 1], was );

                VECTOR2I d = pts[j] - pts[i];
                int      m = std::min( std::abs( d.x ), std::abs( d.y ) );
                VECTOR2I diag( sign( d.x ) * m, sign( d.y ) * m );
                bool     done = false;

                for( const VECTOR2I& joint : { pts[i] + diag, pts[j] - diag } )
                {
                    int      now = 0;
                    VECTOR2I first = joint == pts[i] ? pts[j] : joint;
                    VECTOR2I last = joint == pts[j] ? pts[i] : joint;

                    // No new turn sharper than 45 degrees, before, inside or after the shortcut
                    int  enter = dirOf( pts[i], first );
                    int  leave = dirOf( last, pts[j] );
                    bool gentle = dirTurn( enter, leave ) <= 1
                                  && ( pulled.size() < 2 || dirTurn( dirOf( pulled[pulled.size() - 2], pts[i] ), enter ) <= 1 )
                                  && ( j + 1 == pts.size() || dirTurn( leave, dirOf( pts[j], pts[j + 1] ) ) <= 1 );

                    if( gentle && walk( run.layer, pts[i], joint, now ) && walk( run.layer, joint, pts[j], now )
                        && now <= was && axial( run, pts[i], first, i == 0, false )
                        && axial( run, last, pts[j], false, j + 1 == pts.size() ) )
                    {
                        if( joint != pts[i] && joint != pts[j] )
                            pulled.push_back( joint );

                        done = true;
                        break;
                    }
                }

                if( done )
                    break;
            }

            pulled.push_back( pts[j] );
            i = j;
        }

        run.cells = corners( pulled );
    }

    wxString netName = m_net.GetNetname();

    std::vector<std::tuple<BOX2I, int, const PAD*>> netPads;

    for( PAD* pad : m_board.GetPads() )
    {
        if( pad->GetNetCode() == m_net.GetNetCode() )
            netPads.emplace_back( pad->GetBoundingBox(), std::max( m_minWidth, m_stubScale * StubWidth( *pad ) ), pad );
    }

    auto build = [&]( bool aSmooth )
    {
        BUILT built;

        for( size_t r = 0; r < runs.size(); ++r )
        {
            const RUN&            run = runs[r];
            std::vector<VECTOR2I> pts;

            for( const VECTOR2I& c : run.cells )
                pts.push_back( map.At( c.y * map.w + c.x ) );

            if( r + 1 == runs.size() && toExact && pts.size() >= 2 )
                land( pts, toAnchor );

            // Run the last segment on to the joined copper's centre line, at most a width further
            if( r + 1 == runs.size() && joined && pts.size() >= 2 )
            {
                SEG                   last( pts[pts.size() - 2], pts.back() );
                std::optional<VECTOR2I> x = joined->A == joined->B ? std::optional<VECTOR2I>( last.LineProject( joined->A ) )
                                                                   : last.IntersectLines( *joined );

                if( x && ( *x - last.B ).Dot( last.B - last.A ) > 0 && ( *x - last.B ).EuclideanNorm() <= m_width )
                    pts.back() = *x;
            }

            if( r + 1 < runs.size() && reuse[r + 1] )
                land( pts, *reuse[r + 1] );

            if( r > 0 && reuse[r] )
            {
                std::reverse( pts.begin(), pts.end() );
                land( pts, *reuse[r] );
                std::reverse( pts.begin(), pts.end() );
            }
            else if( r > 0 )
            {
                BUILT via = BuildVia( m_board, netName, pts.front(), m_layers.front(), m_layers.back(),
                                      std::nullopt, std::nullopt );
                built.items.push_back( std::move( via.items.front() ) );
            }

            // Split where the width changes: the narrower piece runs over the change, so no wider
            // end sits on a narrowed cell or a stub
            auto widthAt = [&]( const VECTOR2I& aPos )
            {
                int cell = map.Nearest( aPos );
                int w = cell >= 0 && map.track[run.layer][cell] == NECK_CELL ? aNeck : m_width;

                // Only near pads on the run's own layer: a pad on the other side is no reason to neck
                PCB_LAYER_ID layer = m_layers[run.layer];

                if( aFrom.IsOnLayer( layer ) && fromBox.SquaredDistance( aPos ) <= stubReach2 )
                    w = std::min( w, stubFrom );

                if( aTo.IsOnLayer( layer ) && toBox.SquaredDistance( aPos ) <= stubReach2 )
                    w = std::min( w, stubTo );

                // Past any other pad of the net too: a wide track among small pads is a bar
                for( const auto& [box, stub, pad] : netPads )
                {
                    if( pad->IsOnLayer( layer ) && box.SquaredDistance( aPos ) <= stubReach2 )
                        w = std::min( w, stub );
                }

                return w;
            };

            std::vector<VECTOR2I> split{ pts.front() };
            int                   width = widthAt( pts.front() );

            for( size_t k = 0; k + 1 < pts.size(); ++k )
            {
                // Step along the octilinear direction: a landed end may sit a few microns off it
                VECTOR2I span = pts[k + 1] - pts[k];
                VECTOR2I d( std::abs( span.x ) * 2 >= std::abs( span.y ) ? sign( span.x ) * CELL : 0,
                            std::abs( span.y ) * 2 >= std::abs( span.x ) ? sign( span.y ) * CELL : 0 );
                VECTOR2I prev = pts[k];

                for( VECTOR2I p = pts[k] + d; ( pts[k + 1] - p ).Dot( d ) > 0; prev = p, p += d )
                {
                    int w = widthAt( p );

                    if( w == width )
                        continue;

                    VECTOR2I at = w > width ? p : prev;

                    if( at != split.back() )
                        split.push_back( at );

                    width = w;
                }

                split.push_back( pts[k + 1] );
            }

            if( split.size() < 2 )
                continue;

            TRACK_REQUEST req;
            req.net = netName;
            req.layer = m_layers[run.layer];
            req.points = split;
            req.snap45 = aSmooth;
            req.arcCorners = aSmooth ? m_arcCorners : std::optional<bool>( false );

            std::vector<PCB_TRACK*> pieces;

            for( auto& item : BuildTrack( m_board, req ).items )
            {
                auto*    track = static_cast<PCB_TRACK*>( item.get() );
                VECTOR2D span( track->GetEnd() - track->GetStart() );
                int      steps = int( span.EuclideanNorm() / ( CELL / 2 ) ) + 1;
                int      w = track->GetWidth();

                for( int i = 0; i <= steps; ++i )
                    w = std::min( w, widthAt( track->GetStart() + VECTOR2I( span * ( double( i ) / steps ) ) ) );

                track->SetWidth( w );
                pieces.push_back( track );
                built.items.push_back( std::move( item ) );
            }

            // A piece wider than the pieces beside it and shorter than twice its width is a bubble
            // between two necks: it takes the wider neighbour's width
            for( size_t i = 0; i < pieces.size(); ++i )
            {
                int side = std::max( i > 0 ? pieces[i - 1]->GetWidth() : 0,
                                     i + 1 < pieces.size() ? pieces[i + 1]->GetWidth() : 0 );

                if( side > 0 && side < pieces[i]->GetWidth() && pieces[i]->GetLength() < 2.0 * pieces[i]->GetWidth() )
                    pieces[i]->SetWidth( side );
            }

            // A piece narrower than both pieces beside it is a strait: necked for the net's full
            // width, it may well clear at its neighbours' narrower width, which it takes if so
            for( size_t i = 1; i + 1 < pieces.size(); ++i )
            {
                int narrow = pieces[i]->GetWidth();
                int side = std::min( pieces[i - 1]->GetWidth(), pieces[i + 1]->GetWidth() );

                if( side <= narrow )
                    continue;

                pieces[i]->SetWidth( side );
                std::vector<UNCHECKED> unchecked;

                for( const DRC_HIT& hit : CheckItems( m_board, { pieces[i] }, unchecked ) )
                {
                    if( !hit.kind.EndsWith( wxS( "_margin" ) ) )
                        pieces[i]->SetWidth( narrow );
                }
            }
        }

        return built;
    };

    wxString broken;    // the rule the last rejected path broke

    // Chamfered or rounded corners first; if they cost a clearance, plain corners
    for( bool smooth : { true, false } )
    {
        BUILT built;

        try
        {
            built = build( smooth );
        }
        catch( const TOOL_ERROR& )
        {
            continue; // an end snapped onto the net's own copper, leaving a zero length segment
        }

        std::vector<BOARD_ITEM*> items;
        std::vector<UNCHECKED>   unchecked;
        bool                     tight = false;

        broken.clear();

        for( auto& item : built.items )
            items.push_back( item.get() );

        std::vector<KIID> victims;

        // A hit on rippable copper names a victim in a rip-up search; any other hit is a failure
        for( const DRC_HIT& hit : CheckItems( m_board, items, unchecked ) )
        {
            if( hit.kind.EndsWith( wxS( "_margin" ) ) )
                continue;

            auto rippable = std::find_if( hit.items.begin(), hit.items.end(),
                                          [&]( const KIID& id ) { return m_rippable.count( id ) > 0; } );

            if( aCongestion && rippable != hit.items.end() )
                victims.push_back( *rippable );
            else
            {
                tight = true;
                broken = hit.kind;
            }
        }

        if( !tight )
        {
            out.built = std::move( built );
            out.victims = std::move( victims );
            return out;
        }
    }

    out.failure = "the path found would break the board's " + broken.ToStdString() + " rule; nothing was drawn"
                  + ( broken == wxS( "min_width" ) ? " (the net class track is narrower than the board minimum)" : "" );
    return out;
}
