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


#include "akira_fixture.h"

#include <footprint.h>
#include <netinfo.h>
#include <pad.h>
#include <pcb_track.h>

#include <pcbuddy/agent/tool_registry.h>
#include <pcbuddy/pcb/net_roles.h>
#include <pcbuddy/pcb/track_builder.h>

#include <cmath>


namespace
{

int mm( double aMm )
{
    return pcbIUScale.mmToIU( aMm );
}

const wxString NET = wxS( "/MCU/SD_CS" );

/// Any signal pad on the front copper layer; only its net and position are used.
PAD* frontPad( BOARD& aBoard )
{
    for( FOOTPRINT* fp : aBoard.Footprints() )
    {
        for( PAD* pad : fp->Pads() )
        {
            if( !pad->GetNetname().IsEmpty() && pad->GetNetname() != wxS( "GND" ) && pad->IsOnLayer( F_Cu ) )
                return pad;
        }
    }

    return nullptr;
}

} // namespace


BOOST_FIXTURE_TEST_SUITE( TrackBuilder, AKIRA_BOARD )


BOOST_AUTO_TEST_CASE( PolylineToSegments )
{
    TRACK_REQUEST req;
    req.net = NET;
    req.layer = F_Cu;
    req.widthMm = 0.25;
    req.snap45 = false;
    req.points = { { mm( 200 ), mm( 200 ) }, { mm( 210 ), mm( 200 ) }, { mm( 210 ), mm( 210 ) } };

    BUILT built = BuildTrack( *m_board, req );

    BOOST_REQUIRE_EQUAL( built.items.size(), 2u );

    auto* a = static_cast<PCB_TRACK*>( built.items[0].get() );
    auto* b = static_cast<PCB_TRACK*>( built.items[1].get() );

    BOOST_CHECK_EQUAL( a->GetEnd(), b->GetStart() );
    BOOST_CHECK_EQUAL( a->GetWidth(), mm( 0.25 ) );
    BOOST_CHECK_EQUAL( a->GetNetname(), NET );
    BOOST_CHECK_EQUAL( b->GetNetname(), NET );
    BOOST_CHECK( a->GetLayer() == F_Cu );
    BOOST_CHECK( built.adjusted.empty() );
}


BOOST_AUTO_TEST_CASE( Snap45InsertsJoint )
{
    TRACK_REQUEST req;
    req.net = NET;
    req.points = { { mm( 200 ), mm( 200 ) }, { mm( 210 ), mm( 203 ) } };

    BUILT built = BuildTrack( *m_board, req );

    BOOST_REQUIRE_EQUAL( built.items.size(), 2u );
    BOOST_REQUIRE_EQUAL( built.adjusted.size(), 1u );
    BOOST_CHECK_EQUAL( built.adjusted[0].what, wxS( "snap_45" ) );

    for( auto& item : built.items )
    {
        auto* t = static_cast<PCB_TRACK*>( item.get() );
        VECTOR2I d = t->GetEnd() - t->GetStart();
        BOOST_CHECK( d.x == 0 || d.y == 0 || std::abs( d.x ) == std::abs( d.y ) );
    }
}


BOOST_AUTO_TEST_CASE( RightAngleJointIsCutTo45 )
{
    TRACK_REQUEST req;
    req.net = NET;
    req.arcCorners = false;
    req.points = { { mm( 200 ), mm( 200 ) }, { mm( 210 ), mm( 200 ) }, { mm( 210 ), mm( 210 ) } };

    BUILT built = BuildTrack( *m_board, req );

    BOOST_REQUIRE_EQUAL( built.items.size(), 3u );
    BOOST_CHECK_EQUAL( built.adjusted.back().what, wxS( "chamfer_90" ) );

    // Nothing turns 90 degrees: every pair of neighbours is straight or a 45 degree turn
    for( size_t i = 1; i < built.items.size(); ++i )
    {
        auto*    a = static_cast<PCB_TRACK*>( built.items[i - 1].get() );
        auto*    b = static_cast<PCB_TRACK*>( built.items[i].get() );
        VECTOR2D d1( a->GetEnd() - a->GetStart() );
        VECTOR2D d2( b->GetEnd() - b->GetStart() );
        BOOST_CHECK( d1.Dot( d2 ) / ( d1.EuclideanNorm() * d2.EuclideanNorm() ) > 0.5 );
    }
}


BOOST_AUTO_TEST_CASE( EndSnapsToPad )
{
    PAD* pad = frontPad( *m_board );
    BOOST_REQUIRE( pad );

    TRACK_REQUEST req;
    req.net = pad->GetNetname();
    req.snap45 = false;
    req.points = { pad->GetPosition() + VECTOR2I( mm( 5 ), mm( 5 ) ), pad->GetPosition() + VECTOR2I( mm( 0.05 ), 0 ) };

    BUILT built = BuildTrack( *m_board, req );

    BOOST_REQUIRE_EQUAL( built.items.size(), 1u );
    BOOST_CHECK_EQUAL( static_cast<PCB_TRACK*>( built.items[0].get() )->GetEnd(), pad->GetPosition() );
    BOOST_REQUIRE_EQUAL( built.adjusted.size(), 1u );
    BOOST_CHECK_EQUAL( built.adjusted[0].what, wxS( "snap_pad" ) );
}


BOOST_AUTO_TEST_CASE( NoSnapOtherNet )
{
    PAD* pad = frontPad( *m_board );
    BOOST_REQUIRE( pad );

    // Same spot, different net: nothing to snap to unless that net also has copper within 0.1 mm.
    TRACK_REQUEST req;
    req.net = wxS( "GND" );
    req.snap45 = false;
    VECTOR2I end = pad->GetPosition() + VECTOR2I( mm( 0.05 ), 0 );
    req.points = { end + VECTOR2I( mm( 5 ), mm( 5 ) ), end };

    BUILT built = BuildTrack( *m_board, req );

    BOOST_CHECK_EQUAL( static_cast<PCB_TRACK*>( built.items.back().get() )->GetEnd(), end );

    for( const ADJUSTMENT& a : built.adjusted )
        BOOST_CHECK( a.to != pad->GetPosition() );
}


BOOST_AUTO_TEST_CASE( ArcCorners )
{
    TRACK_REQUEST req;
    req.net = NET;
    req.snap45 = false;
    req.arcCorners = true;
    req.widthMm = 0.2;
    req.points = { { mm( 200 ), mm( 200 ) }, { mm( 210 ), mm( 200 ) }, { mm( 210 ), mm( 210 ) } };

    BUILT built = BuildTrack( *m_board, req );

    BOOST_REQUIRE_EQUAL( built.items.size(), 3u );

    auto* first = static_cast<PCB_TRACK*>( built.items[0].get() );
    auto* arc = dynamic_cast<PCB_ARC*>( built.items[1].get() );
    auto* last = static_cast<PCB_TRACK*>( built.items[2].get() );

    BOOST_REQUIRE( arc );
    BOOST_CHECK_EQUAL( first->GetEnd(), arc->GetStart() );
    BOOST_CHECK_EQUAL( arc->GetEnd(), last->GetStart() );

    // Tangent: the radius to each end is perpendicular to the straight leg it meets.
    VECTOR2D c = arc->GetCenter();
    VECTOR2D r1 = VECTOR2D( arc->GetStart() ) - c;
    VECTOR2D r2 = VECTOR2D( arc->GetEnd() ) - c;
    VECTOR2D l1 = VECTOR2D( first->GetEnd() - first->GetStart() );
    VECTOR2D l2 = VECTOR2D( last->GetEnd() - last->GetStart() );

    BOOST_CHECK_SMALL( r1.Dot( l1 ) / ( r1.EuclideanNorm() * l1.EuclideanNorm() ), 1e-3 );
    BOOST_CHECK_SMALL( r2.Dot( l2 ) / ( r2.EuclideanNorm() * l2.EuclideanNorm() ), 1e-3 );
}


BOOST_AUTO_TEST_CASE( OmittedWidthUsesDefault )
{
    TRACK_REQUEST req;
    req.net = NET;
    req.points = { { mm( 200 ), mm( 200 ) }, { mm( 210 ), mm( 200 ) } };

    BUILT    built = BuildTrack( *m_board, req );
    NETINFO_ITEM* net = m_board->FindNet( NET );

    BOOST_CHECK_EQUAL( static_cast<PCB_TRACK*>( built.items[0].get() )->GetWidth(),
                       DefaultsFor( *m_board, *net, F_Cu ).widthIU );
}


BOOST_AUTO_TEST_CASE( ZeroLengthErrors )
{
    TRACK_REQUEST req;
    req.net = NET;

    req.points = { { mm( 200 ), mm( 200 ) } };
    BOOST_CHECK_THROW( BuildTrack( *m_board, req ), TOOL_ERROR );

    req.points = { { mm( 200 ), mm( 200 ) }, { mm( 200 ), mm( 200 ) } };
    BOOST_CHECK_THROW( BuildTrack( *m_board, req ), TOOL_ERROR );
}


BOOST_AUTO_TEST_CASE( BadNetOrLayerErrors )
{
    TRACK_REQUEST req;
    req.points = { { mm( 200 ), mm( 200 ) }, { mm( 210 ), mm( 200 ) } };

    req.net = wxS( "/NoSuchNet" );
    BOOST_CHECK_EXCEPTION( BuildTrack( *m_board, req ), TOOL_ERROR,
                           []( const TOOL_ERROR& e ) { return std::string( e.what() ).find( "NoSuchNet" ) != std::string::npos; } );

    req.net = NET;
    req.layer = F_SilkS;
    BOOST_CHECK_THROW( BuildTrack( *m_board, req ), TOOL_ERROR );

    req.layer = In30_Cu; // copper, but not in this board's stackup
    BOOST_CHECK_THROW( BuildTrack( *m_board, req ), TOOL_ERROR );
}


BOOST_AUTO_TEST_CASE( ViaDefaultsAndBadPair )
{
    NETINFO_ITEM* net = m_board->FindNet( NET );
    DEFAULTS      d = DefaultsFor( *m_board, *net, F_Cu );

    BUILT built = BuildVia( *m_board, NET, { mm( 200 ), mm( 200 ) }, F_Cu, B_Cu, std::nullopt, std::nullopt );
    auto* via = static_cast<PCB_VIA*>( built.items[0].get() );

    BOOST_CHECK_EQUAL( via->GetWidth( PADSTACK::ALL_LAYERS ), d.viaSizeIU );
    BOOST_CHECK_EQUAL( via->GetDrillValue(), d.viaDrillIU );
    BOOST_CHECK( via->GetViaType() == VIATYPE::THROUGH );

    BOOST_CHECK_THROW( BuildVia( *m_board, NET, { 0, 0 }, F_Cu, F_Cu, std::nullopt, std::nullopt ), TOOL_ERROR );
    BOOST_CHECK_THROW( BuildVia( *m_board, NET, { 0, 0 }, F_Cu, In30_Cu, std::nullopt, std::nullopt ), TOOL_ERROR );
}


BOOST_AUTO_TEST_SUITE_END()
