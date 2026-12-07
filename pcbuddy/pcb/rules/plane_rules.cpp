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


#include <pcbuddy/pcb/rules/rule_common.h>

#include <board.h>
#include <board_design_settings.h>
#include <board_stackup_manager/board_stackup.h>
#include <geometry/shape_poly_set.h>
#include <netinfo.h>
#include <pcb_track.h>
#include <zone.h>

#include <pcbuddy/pcb/finding_store.h>

#include <algorithm>
#include <climits>
#include <cmath>
#include <set>

// Windows headers define these as empty macros
#undef near
#undef far
#undef PLANES

namespace
{

using ITEMS = std::vector<BOARD_ITEM*>;

const int POLY_ERROR = 5000; // 5 um


std::optional<NET_ROLE> roleOf( BOARD& aBoard, BOARD_CONNECTED_ITEM* aItem )
{
    if( !aItem->GetNet() || aItem->GetNetCode() <= 0 )
        return std::nullopt;

    return NetRole( aBoard, *aItem->GetNet() );
}


bool isFastRole( std::optional<NET_ROLE> aRole )
{
    return aRole && IsFast( *aRole );
}


PCB_TRACK* segmentOf( BOARD_ITEM* aItem )
{
    return aItem->Type() == PCB_TRACE_T || aItem->Type() == PCB_ARC_T ? static_cast<PCB_TRACK*>( aItem ) : nullptr;
}


/// The copper layers above and below aLayer in the stackup.
std::vector<PCB_LAYER_ID> adjacentLayers( BOARD& aBoard, PCB_LAYER_ID aLayer )
{
    LSEQ                      stack = aBoard.GetEnabledLayers().CuStack();
    std::vector<PCB_LAYER_ID> out;

    for( size_t i = 0; i < stack.size(); ++i )
    {
        if( stack[i] != aLayer )
            continue;

        if( i > 0 )
            out.push_back( stack[i - 1] );

        if( i + 1 < stack.size() )
            out.push_back( stack[i + 1] );
    }

    return out;
}


/// The track's copper, less a disc around each via of its own net: the plane has an antipad there
/// by design.
SHAPE_POLY_SET trackCopper( BOARD& aBoard, PCB_TRACK* aTrack )
{
    SHAPE_POLY_SET copper;
    aTrack->TransformShapeToPolygon( copper, aTrack->GetLayer(), 0, POLY_ERROR, ERROR_INSIDE );

    SHAPE_POLY_SET discs;
    BOX2I          near = aTrack->GetBoundingBox();
    near.Inflate( pcbIUScale.mmToIU( 2 ) );

    for( PCB_TRACK* t : aBoard.Tracks() )
    {
        if( t->Type() == PCB_VIA_T && t->GetNetCode() == aTrack->GetNetCode() && near.Contains( t->GetPosition() ) )
            t->TransformShapeToPolygon( discs, aTrack->GetLayer(), pcbIUScale.mmToIU( 0.3 ), POLY_ERROR, ERROR_OUTSIDE );
    }

    if( !discs.IsEmpty() )
        copper.BooleanSubtract( discs );

    return copper;
}


/// Ground zones on aLayers: their filled copper in aCopper, their outlines in aOutlines.
/// Returns false when there is none.
bool groundPlanes( BOARD& aBoard, const std::vector<PCB_LAYER_ID>& aLayers, SHAPE_POLY_SET& aCopper,
                   SHAPE_POLY_SET& aOutlines )
{
    bool any = false;

    for( ZONE* z : aBoard.Zones() )
    {
        if( z->GetIsRuleArea() || z->GetNetCode() <= 0 || NetRole( aBoard, *z->GetNet() ) != NET_ROLE::GROUND )
            continue;

        for( PCB_LAYER_ID layer : aLayers )
        {
            if( !z->IsOnLayer( layer ) || !z->HasFilledPolysForLayer( layer ) )
                continue;

            aCopper.BooleanAdd( *z->GetFilledPolysList( layer ) );
            aOutlines.BooleanAdd( *z->Outline() );
            any = true;
        }
    }

    return any;
}


/// GND-001 and GND-002: each fast track over solid ground, GND-002 also over analog.
void checkPlane( BOARD& aBoard, const ITEMS& aItems, std::vector<FINDING>& aFindings, std::vector<UNCHECKED>& aUnchecked,
                 bool aGaps )
{
    const std::string rule = aGaps ? "GND-002" : "GND-001";
    int               margin = aGaps ? 0 : ThresholdIU( "GND-001", "coverage_margin_mm" );

    // Both depend on the item set or the layer pair, not on one track: compute once, not per track
    std::optional<bool> stale;

    struct PLANES
    {
        bool           any = false;
        SHAPE_POLY_SET copper;
        SHAPE_POLY_SET outlines;
    };

    std::map<std::vector<PCB_LAYER_ID>, PLANES> planesByLayers;

    for( BOARD_ITEM* item : aItems )
    {
        PCB_TRACK*              track = segmentOf( item );
        std::optional<NET_ROLE> role = track ? roleOf( aBoard, track ) : std::nullopt;

        if( !role || !( isFastRole( role ) || ( aGaps && *role == NET_ROLE::ANALOG ) ) )
            continue;

        if( !stale )
            stale = FillsStale( aBoard, aItems );

        if( *stale )
        {
            aUnchecked.push_back( { rule, { track->m_Uuid }, wxS( "zones need refill" ) } );
            continue;
        }

        std::vector<PCB_LAYER_ID> layers = adjacentLayers( aBoard, track->GetLayer() );
        auto                      found = planesByLayers.find( layers );

        if( found == planesByLayers.end() )
        {
            PLANES p;
            p.any = groundPlanes( aBoard, layers, p.copper, p.outlines );
            found = planesByLayers.emplace( layers, std::move( p ) ).first;
        }

        const SHAPE_POLY_SET& copper = found->second.copper;
        SHAPE_POLY_SET        outlines = found->second.outlines; // modified below
        bool                  planes = found->second.any;
        SHAPE_POLY_SET        region = trackCopper( aBoard, track );

        if( aGaps )
        {
            if( !planes )
                continue;

            // a void is plane outline with no fill
            outlines.BooleanSubtract( copper );
            region.BooleanIntersection( outlines );
        }
        else
        {
            region.BooleanSubtract( copper );
        }

        int length = static_cast<int>( region.Area() / std::max( 1, track->GetWidth() ) );

        if( region.IsEmpty() || length <= std::max( margin, 0 ) )
            continue;

        VECTOR2I at = region.BBox().GetCenter();

        if( aGaps )
        {
            aFindings.push_back( MakeFinding( rule, role, { track->m_Uuid }, at, MmText( length ) + " over a gap in the plane",
                                              "no gap under the track",
                                              "reroute around the gap, change layer, or bridge it with a cap", false ) );
        }
        else
        {
            aFindings.push_back( MakeFinding( rule, role, { track->m_Uuid }, at,
                                              MmText( length ) + " without a ground plane below",
                                              "solid ground on the adjacent layer along the whole track",
                                              "move to a layer next to a ground plane or reroute over the plane", false ) );
        }
    }
}


// GND-008: ground vias beside each via of a fast net.
void checkReturnVia( BOARD& aBoard, const ITEMS& aItems, std::vector<FINDING>& aFindings, std::vector<UNCHECKED>& )
{
    int near = ThresholdIU( "GND-008", "near_mm" );
    int far = ThresholdIU( "GND-008", "far_mm" );
    int want = static_cast<int>( FindRule( "GND-008" )->thresholds.at( "near_count" ).value );

    for( BOARD_ITEM* item : aItems )
    {
        if( item->Type() != PCB_VIA_T )
            continue;

        PCB_VIA*                via = static_cast<PCB_VIA*>( item );
        std::optional<NET_ROLE> role = roleOf( aBoard, via );

        if( !isFastRole( role ) )
            continue;

        int nearCount = 0;
        int farCount = 0;

        for( PCB_TRACK* t : aBoard.Tracks() )
        {
            if( t->Type() != PCB_VIA_T || t == via || t->GetNetCode() <= 0
                || NetRole( aBoard, *t->GetNet() ) != NET_ROLE::GROUND )
            {
                continue;
            }

            int gap = std::max( 0, static_cast<int>( ( t->GetPosition() - via->GetPosition() ).EuclideanNorm() )
                                           - via->GetWidth( PADSTACK::ALL_LAYERS ) / 2
                                           - static_cast<PCB_VIA*>( t )->GetWidth( PADSTACK::ALL_LAYERS ) / 2 );

            nearCount += gap <= near;
            farCount += gap <= far;
        }

        if( nearCount >= want )
            continue;

        RULE_SEVERITY sev = farCount == 0 ? RULE_SEVERITY::MUST : RULE_SEVERITY::SHOULD;

        aFindings.push_back( MakeFinding( "GND-008", role, { via->m_Uuid }, via->GetPosition(),
                                          std::to_string( nearCount ) + " ground vias within " + MmText( near ),
                                          std::to_string( want ) + " ground vias within " + MmText( near ),
                                          "place_via{net: GND} on each side of the via", ThresholdUnverified( "GND-008", "near_mm" ),
                                          sev ) );
    }
}


// PWR-012: a power route that changes layer uses at least two vias.
void checkPowerVias( BOARD& aBoard, const ITEMS& aItems, std::vector<FINDING>& aFindings, std::vector<UNCHECKED>& )
{
    int    want = static_cast<int>( FindRule( "PWR-012" )->thresholds.at( "min_vias" ).value );
    double factor = FindRule( "PWR-012" )->thresholds.at( "cluster_radius_factor" ).value;

    for( BOARD_ITEM* item : aItems )
    {
        if( item->Type() != PCB_VIA_T )
            continue;

        PCB_VIA* via = static_cast<PCB_VIA*>( item );

        if( roleOf( aBoard, via ) != NET_ROLE::POWER )
            continue;

        // a layer change joins tracks on at least two layers at the via
        std::set<PCB_LAYER_ID> joined;
        int                    radius = static_cast<int>( factor * via->GetWidth( PADSTACK::ALL_LAYERS ) );
        int                    cluster = 0;

        for( PCB_TRACK* t : aBoard.Tracks() )
        {
            if( t->GetNetCode() != via->GetNetCode() )
                continue;

            if( t->Type() == PCB_VIA_T )
                cluster += ( t->GetPosition() - via->GetPosition() ).EuclideanNorm() <= radius;
            else if( t->GetStart() == via->GetPosition() || t->GetEnd() == via->GetPosition() )
                joined.insert( t->GetLayer() );
        }

        if( joined.size() < 2 || cluster >= want )
            continue;

        VECTOR2I beside = via->GetPosition() + VECTOR2I( via->GetWidth( PADSTACK::ALL_LAYERS ) * 3 / 2, 0 );

        aFindings.push_back( MakeFinding( "PWR-012", NET_ROLE::POWER, { via->m_Uuid }, via->GetPosition(),
                                          std::to_string( cluster ) + " via at a power layer change",
                                          std::to_string( want ) + " vias",
                                          "place_via{net: " + via->GetNetname().ToStdString() + ", x_mm: "
                                                  + std::to_string( pcbIUScale.IUTomm( beside.x ) ) + ", y_mm: "
                                                  + std::to_string( pcbIUScale.IUTomm( beside.y ) ) + "}",
                                          false ) );
    }
}


/// Dielectric height from aLayer to the next copper layer below it, or the one above for the
/// bottom layer.  nullopt when the stackup does not say.
std::optional<int> heightAbove( BOARD& aBoard, PCB_LAYER_ID aLayer )
{
    const std::vector<BOARD_STACKUP_ITEM*>& list = aBoard.GetDesignSettings().GetStackupDescriptor().GetList();

    for( int dir : { 1, -1 } )
    {
        int start = -1;

        for( size_t i = 0; i < list.size(); ++i )
        {
            if( list[i]->GetType() == BS_ITEM_TYPE_COPPER && list[i]->GetBrdLayerId() == aLayer )
                start = static_cast<int>( i );
        }

        if( start < 0 )
            return std::nullopt;

        int sum = 0;

        for( int i = start + dir; i >= 0 && i < static_cast<int>( list.size() ); i += dir )
        {
            if( list[i]->GetType() == BS_ITEM_TYPE_COPPER )
                return sum > 0 ? std::optional<int>( sum ) : std::nullopt;

            if( list[i]->GetType() == BS_ITEM_TYPE_DIELECTRIC )
                sum += list[i]->GetThickness();
        }
    }

    return std::nullopt;
}


// HS-008: other nets keep 3 x the wider trace and 3 x the plane height away from a fast run.
void checkParallel( BOARD& aBoard, const ITEMS& aItems, std::vector<FINDING>& aFindings,
                    std::vector<UNCHECKED>& aUnchecked )
{
    const RULE_ENTRY& entry = *FindRule( "HS-008" );
    double            wFactor = entry.thresholds.at( "w_factor" ).value;
    double            hFactor = entry.thresholds.at( "h_factor" ).value;
    double            sinTol = std::sin( entry.thresholds.at( "parallel_tolerance_deg" ).value * M_PI / 180.0 );

    for( BOARD_ITEM* item : aItems )
    {
        PCB_TRACK*              a = item->Type() == PCB_TRACE_T ? static_cast<PCB_TRACK*>( item ) : nullptr;
        std::optional<NET_ROLE> role = a ? roleOf( aBoard, a ) : std::nullopt;

        if( !isFastRole( role ) )
            continue;

        std::optional<int> h = heightAbove( aBoard, a->GetLayer() );

        if( !h )
            aUnchecked.push_back( { "HS-008", { a->m_Uuid }, wxS( "no stackup height; 3W only" ) } );

        VECTOR2D da = VECTOR2D( a->GetEnd() - a->GetStart() );
        double   lenA = da.EuclideanNorm();

        if( lenA <= 0 )
            continue;

        VECTOR2D ua = da / lenA;

        for( PCB_TRACK* b : aBoard.Tracks() )
        {
            if( b->Type() != PCB_TRACE_T || b == a || b->GetLayer() != a->GetLayer() || b->GetNetCode() == a->GetNetCode() )
                continue;

            VECTOR2D db = VECTOR2D( b->GetEnd() - b->GetStart() );
            double   lenB = db.EuclideanNorm();

            if( lenB <= 0 || std::abs( ua.Cross( db ) ) / lenB > sinTol )
                continue;

            // overlap of b on a's axis, and b's distance from a's line
            double t1 = ua.Dot( VECTOR2D( b->GetStart() - a->GetStart() ) );
            double t2 = ua.Dot( VECTOR2D( b->GetEnd() - a->GetStart() ) );
            double overlap = std::min( lenA, std::max( t1, t2 ) ) - std::max( 0.0, std::min( t1, t2 ) );

            if( overlap <= 0 )
                continue;

            double centres = std::abs( ua.Cross( VECTOR2D( b->GetStart() - a->GetStart() ) ) );
            int    gap = static_cast<int>( centres - a->GetWidth() / 2.0 - b->GetWidth() / 2.0 );
            int    limit = static_cast<int>( wFactor * std::max( a->GetWidth(), b->GetWidth() ) );

            if( h )
                limit = std::max( limit, static_cast<int>( hFactor * *h ) );

            if( gap >= limit )
                continue;

            VECTOR2I at = a->GetStart() + VECTOR2I( ua * ( std::max( 0.0, std::min( t1, t2 ) ) + overlap / 2 ) );

            aFindings.push_back( MakeFinding( "HS-008", role, { a->m_Uuid, b->m_Uuid }, at,
                                              MmText( gap ) + " gap over " + MmText( static_cast<int>( overlap ) ),
                                              ">= " + MmText( limit ),
                                              "offset by " + MmText( limit - gap ) + " (edit_track points)", false ) );
        }
    }
}

} // namespace


void RegisterPlaneRules( RULE_ENGINE& aEngine )
{
    aEngine.Add( std::make_unique<FUNC_CHECK>(
            "GND-001", []( BOARD& b, const ITEMS& i, std::vector<FINDING>& f, std::vector<UNCHECKED>& u ) {
                checkPlane( b, i, f, u, false );
            } ) );
    aEngine.Add( std::make_unique<FUNC_CHECK>(
            "GND-002", []( BOARD& b, const ITEMS& i, std::vector<FINDING>& f, std::vector<UNCHECKED>& u ) {
                checkPlane( b, i, f, u, true );
            } ) );
    aEngine.Add( std::make_unique<FUNC_CHECK>( "GND-008", checkReturnVia ) );
    aEngine.Add( std::make_unique<FUNC_CHECK>( "PWR-012", checkPowerVias ) );
    aEngine.Add( std::make_unique<FUNC_CHECK>( "HS-008", checkParallel ) );
}
