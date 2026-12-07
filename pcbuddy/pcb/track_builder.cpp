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


#include <pcbuddy/pcb/track_builder.h>

#include <pcbuddy/agent/tool_registry.h>
#include <pcbuddy/pcb/net_roles.h>

#include <board.h>
#include <footprint.h>
#include <geometry/shape_arc.h>
#include <netinfo.h>
#include <pad.h>
#include <pcb_track.h>

#include <algorithm>
#include <cmath>


namespace
{

/// Distance within which the first and last point snap to same-net copper (builder's call).
constexpr double SNAP_MM = 0.1;

/// A corner arc takes at most this many track widths of each leg, and never more than half a leg.
constexpr double ARC_MAX_WIDTHS = 5.0;
constexpr double CHAMFER_WIDTHS = 4.0; ///< longest cut a 90 degree joint gives up, in track widths


NETINFO_ITEM& requireNet( BOARD& aBoard, const wxString& aName )
{
    NETINFO_ITEM* net = aBoard.FindNet( aName );

    if( !net || aName.IsEmpty() )
        throw TOOL_ERROR( ( "no net named '" + aName + "'" ).ToStdString() );

    return *net;
}


void requireCopper( BOARD& aBoard, PCB_LAYER_ID aLayer )
{
    if( !IsCopperLayer( aLayer ) )
        throw TOOL_ERROR( ( "layer '" + aBoard.GetLayerName( aLayer ) + "' is not a copper layer" ).ToStdString() );

    if( !aBoard.GetEnabledLayers().Contains( aLayer ) )
        throw TOOL_ERROR( ( "layer '" + aBoard.GetLayerName( aLayer ) + "' is not in this board's stackup" ).ToStdString() );
}


double dist( const VECTOR2I& a, const VECTOR2I& b )
{
    return ( a - b ).EuclideanNorm();
}


/// Nearest same-net pad, via or track end within SNAP_MM of aPoint, or nullopt.
std::optional<std::pair<VECTOR2I, wxString>> snapTarget( BOARD& aBoard, const NETINFO_ITEM& aNet,
                                                         PCB_LAYER_ID aLayer, const VECTOR2I& aPoint )
{
    double                best = pcbIUScale.mmToIU( SNAP_MM ) + 1; // pads are tried first and win ties
    VECTOR2I              at;
    wxString              what;
    bool                  found = false;

    auto consider = [&]( const VECTOR2I& aPos, const wxString& aWhat )
    {
        double d = dist( aPos, aPoint );

        if( d < best )
        {
            best = d;
            at = aPos;
            what = aWhat;
            found = true;
        }
    };

    for( FOOTPRINT* fp : aBoard.Footprints() )
    {
        for( PAD* pad : fp->Pads() )
        {
            if( pad->GetNetCode() == aNet.GetNetCode() && pad->IsOnLayer( aLayer ) )
                consider( pad->GetPosition(), wxS( "snap_pad" ) );
        }
    }

    for( PCB_TRACK* t : aBoard.Tracks() )
    {
        if( t->GetNetCode() != aNet.GetNetCode() || !t->IsOnLayer( aLayer ) )
            continue;

        if( t->Type() == PCB_VIA_T )
        {
            consider( t->GetPosition(), wxS( "snap_via" ) );
        }
        else
        {
            consider( t->GetStart(), wxS( "snap_track" ) );
            consider( t->GetEnd(), wxS( "snap_track" ) );
        }
    }

    if( !found )
        return std::nullopt;

    return std::make_pair( at, what );
}


void requireDistinct( const std::vector<VECTOR2I>& aPoints )
{
    for( size_t i = 1; i < aPoints.size(); ++i )
    {
        if( aPoints[i] == aPoints[i - 1] )
            throw TOOL_ERROR( "track has a zero-length segment: two consecutive points are equal" );
    }
}


int sign( int aV )
{
    return aV < 0 ? -1 : 1;
}


double copperRank( PCB_LAYER_ID aLayer )
{
    if( aLayer == F_Cu )
        return -1;

    if( aLayer == B_Cu )
        return 1e9;

    return static_cast<double>( aLayer );
}

} // namespace


BUILT BuildTrack( BOARD& aBoard, const TRACK_REQUEST& aReq )
{
    NETINFO_ITEM& net = requireNet( aBoard, aReq.net );
    requireCopper( aBoard, aReq.layer );

    if( aReq.points.size() < 2 )
        throw TOOL_ERROR( "a track needs at least two points" );

    requireDistinct( aReq.points );

    BUILT                 built;
    DEFAULTS              defaults = DefaultsFor( aBoard, net, aReq.layer );
    int                   width = aReq.widthMm ? pcbIUScale.mmToIU( *aReq.widthMm ) : defaults.widthIU;
    bool                  arcs = aReq.arcCorners.value_or( defaults.arcCorners );
    std::vector<VECTOR2I> pts = aReq.points;

    if( width <= 0 )
        throw TOOL_ERROR( "track width must be positive" );

    for( size_t idx : { size_t( 0 ), pts.size() - 1 } )
    {
        if( auto snap = snapTarget( aBoard, net, aReq.layer, pts[idx] ); snap && snap->first != pts[idx] )
        {
            built.adjusted.push_back( { snap->second, pts[idx], snap->first } );
            pts[idx] = snap->first;
        }
    }

    requireDistinct( pts );

    if( aReq.snap45 )
    {
        std::vector<VECTOR2I> out{ pts[0] };

        for( size_t i = 1; i < pts.size(); ++i )
        {
            VECTOR2I a = out.back();
            VECTOR2I d = pts[i] - a;
            int      m = std::min( std::abs( d.x ), std::abs( d.y ) );

            if( d.x != 0 && d.y != 0 && std::abs( d.x ) != std::abs( d.y ) )
            {
                VECTOR2I joint = a + VECTOR2I( sign( d.x ) * m, sign( d.y ) * m );
                built.adjusted.push_back( { wxS( "snap_45" ), a, joint } );
                out.push_back( joint );
            }

            out.push_back( pts[i] );
        }

        pts = out;

        // A joint that still turns 90 degrees is cut into two 45 degree joints; arcs round it instead
        if( !arcs )
        {
            std::vector<VECTOR2I> cut{ pts[0] };

            for( size_t i = 1; i + 1 < pts.size(); ++i )
            {
                VECTOR2D d1 = VECTOR2D( pts[i] - pts[i - 1] );
                VECTOR2D d2 = VECTOR2D( pts[i + 1] - pts[i] );
                double   len1 = d1.EuclideanNorm();
                double   len2 = d2.EuclideanNorm();
                double   take = std::min( { len1 * 0.5, len2 * 0.5, CHAMFER_WIDTHS * static_cast<double>( width ) } );

                if( take < width || std::abs( d1.Dot( d2 ) ) > 1e-3 * len1 * len2 )
                {
                    cut.push_back( pts[i] );
                    continue;
                }

                VECTOR2I first = pts[i] - VECTOR2I( KiROUND( d1.x / len1 * take ), KiROUND( d1.y / len1 * take ) );
                VECTOR2I second = pts[i] + VECTOR2I( KiROUND( d2.x / len2 * take ), KiROUND( d2.y / len2 * take ) );

                built.adjusted.push_back( { wxS( "chamfer_90" ), pts[i], first } );
                cut.push_back( first );
                cut.push_back( second );
            }

            cut.push_back( pts.back() );
            pts = cut;
        }
    }

    auto addSeg = [&]( const VECTOR2I& a, const VECTOR2I& b )
    {
        if( a == b )
            return;

        auto t = std::make_unique<PCB_TRACK>( &aBoard );
        t->SetStart( a );
        t->SetEnd( b );
        t->SetWidth( width );
        t->SetLayer( aReq.layer );
        t->SetNet( &net );
        built.items.push_back( std::move( t ) );
    };

    VECTOR2I cur = pts[0];

    for( size_t i = 1; i < pts.size(); ++i )
    {
        if( !arcs || i + 1 == pts.size() )
        {
            addSeg( cur, pts[i] );
            cur = pts[i];
            continue;
        }

        VECTOR2I p = pts[i];
        VECTOR2D d1 = VECTOR2D( p - pts[i - 1] );
        VECTOR2D d2 = VECTOR2D( pts[i + 1] - p );
        double   len1 = d1.EuclideanNorm();
        double   len2 = d2.EuclideanNorm();
        d1 = d1 / len1;
        d2 = d2 / len2;

        // Interior angle between the two legs; a straight joint has nothing to round.
        double cosTurn = d1.Dot( d2 );
        double theta = M_PI - std::acos( std::clamp( cosTurn, -1.0, 1.0 ) );

        if( theta > M_PI - 1e-3 )
        {
            addSeg( cur, p );
            cur = p;
            continue;
        }

        // Each arc takes at most half of the remaining leg on either side, so neighbours never overlap.
        double tan = std::min( { dist( cur, p ) * 0.5, len2 * 0.5, ARC_MAX_WIDTHS * width } );

        double   radius = tan * std::tan( theta / 2 );
        VECTOR2D bis = d2 - d1;
        bis = bis / bis.EuclideanNorm();
        VECTOR2D centre = VECTOR2D( p ) + bis * ( radius / std::sin( theta / 2 ) );

        VECTOR2I t1( KiROUND( p.x - d1.x * tan ), KiROUND( p.y - d1.y * tan ) );
        VECTOR2I t2( KiROUND( p.x + d2.x * tan ), KiROUND( p.y + d2.y * tan ) );
        VECTOR2I mid( KiROUND( centre.x - bis.x * radius ), KiROUND( centre.y - bis.y * radius ) );

        addSeg( cur, t1 );

        SHAPE_ARC shape( t1, mid, t2, width );
        auto      arc = std::make_unique<PCB_ARC>( &aBoard, &shape );
        arc->SetWidth( width );
        arc->SetLayer( aReq.layer );
        arc->SetNet( &net );
        built.items.push_back( std::move( arc ) );

        cur = t2;
    }

    return built;
}


BUILT BuildVia( BOARD& aBoard, const wxString& aNet, const VECTOR2I& aAt, PCB_LAYER_ID aFrom, PCB_LAYER_ID aTo,
                std::optional<double> aSizeMm, std::optional<double> aDrillMm )
{
    NETINFO_ITEM& net = requireNet( aBoard, aNet );
    requireCopper( aBoard, aFrom );
    requireCopper( aBoard, aTo );

    if( aFrom == aTo )
        throw TOOL_ERROR( "a via needs two different layers" );

    if( copperRank( aFrom ) > copperRank( aTo ) )
        std::swap( aFrom, aTo );

    DEFAULTS defaults = DefaultsFor( aBoard, net, aFrom );
    int      size = aSizeMm ? pcbIUScale.mmToIU( *aSizeMm ) : defaults.viaSizeIU;
    int      drill = aDrillMm ? pcbIUScale.mmToIU( *aDrillMm ) : defaults.viaDrillIU;

    if( drill <= 0 || size <= drill )
        throw TOOL_ERROR( "via size must be larger than its drill, and both positive" );

    bool fromOuter = aFrom == F_Cu;
    bool toOuter = aTo == B_Cu;

    auto via = std::make_unique<PCB_VIA>( &aBoard );
    via->SetPosition( aAt );
    via->SetViaType( fromOuter && toOuter ? VIATYPE::THROUGH : ( fromOuter || toOuter ) ? VIATYPE::BLIND : VIATYPE::BURIED );
    via->SetLayerPair( aFrom, aTo );
    via->SetWidth( PADSTACK::ALL_LAYERS, size );
    via->SetDrill( drill );
    via->SetNet( &net );

    // A free via keeps its net: otherwise a via placed on a not-yet-refilled pour of another net,
    // before its tracks exist, is taken onto that pour's net
    via->SetIsFree( true );

    BUILT built;
    built.items.push_back( std::move( via ) );
    return built;
}
