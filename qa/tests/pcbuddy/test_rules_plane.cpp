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


#include "rules_fixture.h"

#include <geometry/shape_poly_set.h>
#include <pcbuddy/pcb/rules_table.h>

#include <cstdio>


namespace
{

const VECTOR2I ORIGIN( mm( 340 ), mm( 300 ) ); // empty space far from the Akira outline

} // namespace


struct PLANE_FIXTURE : RULES_FIXTURE
{
    /// A filled ground zone on aLayer covering aBox, with an optional rectangular slot cut out.
    ZONE* addPlane( PCB_LAYER_ID aLayer, const BOX2I& aBox, const std::optional<BOX2I>& aSlot = std::nullopt )
    {
        ZONE* zone = new ZONE( m_board.get() );
        zone->SetLayer( aLayer );
        zone->SetNet( net( wxS( "GND" ) ) );

        auto rect = []( const BOX2I& b ) {
            SHAPE_LINE_CHAIN chain;
            chain.Append( b.GetOrigin() );
            chain.Append( b.GetRight(), b.GetTop() );
            chain.Append( b.GetEnd() );
            chain.Append( b.GetLeft(), b.GetBottom() );
            chain.SetClosed( true );
            return chain;
        };

        zone->Outline()->AddOutline( rect( aBox ) );

        SHAPE_POLY_SET filled;
        filled.AddOutline( rect( aBox ) );

        if( aSlot )
            filled.AddHole( rect( *aSlot ) );

        zone->SetFilledPolysList( aLayer, filled );
        zone->SetIsFilled( true );
        zone->SetNeedRefill( false );
        m_board->Add( zone );
        return zone;
    }

    double measuredMm( const FINDING& aFinding )
    {
        double v = 0;
        std::sscanf( aFinding.measured.c_str(), "%lf", &v );
        return v;
    }
};


BOOST_FIXTURE_TEST_SUITE( RulesPlane, PLANE_FIXTURE )


BOOST_AUTO_TEST_CASE( FastTrackOverPlaneGap )
{
    addPlane( In1_Cu, BOX2I( ORIGIN - VECTOR2I( mm( 5 ), mm( 5 ) ), VECTOR2I( mm( 30 ), mm( 10 ) ) ),
              BOX2I( ORIGIN + VECTOR2I( mm( 10 ), -mm( 2 ) ), VECTOR2I( mm( 1 ), mm( 4 ) ) ) );

    wxString usb = netWith( NET_ROLE::USB );
    auto     bad = draw( usb, { ORIGIN, ORIGIN + VECTOR2I( mm( 20 ), 0 ) }, 0.2 );
    auto     found = findings( "GND-002", bad );

    BOOST_REQUIRE_EQUAL( found.size(), 1u );
    BOOST_CHECK( found[0].severity == RULE_SEVERITY::MUST );

    auto ok = draw( usb, { ORIGIN + VECTOR2I( 0, mm( 3 ) ), ORIGIN + VECTOR2I( mm( 8 ), mm( 3 ) ) }, 0.2 );
    BOOST_CHECK( findings( "GND-002", ok ).empty() );
}


BOOST_AUTO_TEST_CASE( FastTrackOffPlane )
{
    addPlane( In1_Cu, BOX2I( ORIGIN - VECTOR2I( mm( 5 ), mm( 5 ) ), VECTOR2I( mm( 15 ), mm( 10 ) ) ) );

    wxString usb = netWith( NET_ROLE::USB );
    auto     bad = draw( usb, { ORIGIN, ORIGIN + VECTOR2I( mm( 15 ), 0 ) }, 0.2 ); // plane ends at +10 mm
    auto     found = findings( "GND-001", bad );

    BOOST_REQUIRE_EQUAL( found.size(), 1u );
    BOOST_CHECK_CLOSE( measuredMm( found[0] ), 5.0, 8.0 );

    auto ok = draw( usb, { ORIGIN + VECTOR2I( 0, mm( 3 ) ), ORIGIN + VECTOR2I( mm( 8 ), mm( 3 ) ) }, 0.2 );
    BOOST_CHECK( findings( "GND-001", ok ).empty() );
}


BOOST_AUTO_TEST_CASE( PlaneRulesStale )
{
    ZONE* plane = addPlane( In1_Cu, BOX2I( ORIGIN - VECTOR2I( mm( 5 ), mm( 5 ) ), VECTOR2I( mm( 15 ), mm( 10 ) ) ) );
    plane->SetNeedRefill( true );

    auto track = draw( netWith( NET_ROLE::USB ), { ORIGIN, ORIGIN + VECTOR2I( mm( 15 ), 0 ) }, 0.2 );

    BOOST_CHECK( findings( "GND-001", track ).empty() );
    BOOST_CHECK( findings( "GND-002", track ).empty() );
    BOOST_CHECK( unchecked( "GND-001", track ) );
    BOOST_CHECK( unchecked( "GND-002", track ) );
}


BOOST_AUTO_TEST_CASE( ReturnViaMissing )
{
    wxString usb = netWith( NET_ROLE::USB );
    wxString gnd = wxS( "GND" );
    PCB_VIA* via = drawVia( usb, ORIGIN, 0.4, 0.2 );

    auto found = findings( "GND-008", { via } );
    BOOST_REQUIRE_EQUAL( found.size(), 1u );
    BOOST_CHECK( found[0].severity == RULE_SEVERITY::MUST );
    BOOST_CHECK( found[0].unverified );

    drawVia( gnd, ORIGIN + VECTOR2I( mm( 1.2 ), 0 ), 0.4, 0.2 ); // beyond 0.5 mm, within 1.6 mm
    found = findings( "GND-008", { via } );
    BOOST_REQUIRE_EQUAL( found.size(), 1u );
    BOOST_CHECK( found[0].severity == RULE_SEVERITY::SHOULD );

    drawVia( gnd, ORIGIN + VECTOR2I( -mm( 0.9 ), 0 ), 0.4, 0.2 );
    drawVia( gnd, ORIGIN + VECTOR2I( 0, mm( 0.9 ) ), 0.4, 0.2 );
    BOOST_CHECK( findings( "GND-008", { via } ).empty() );
}


BOOST_AUTO_TEST_CASE( SingleViaOnPowerLayerChange )
{
    wxString power = netWith( NET_ROLE::POWER );
    draw( power, { ORIGIN, ORIGIN + VECTOR2I( mm( 4 ), 0 ) }, 0.5 );
    draw( power, { ORIGIN + VECTOR2I( mm( 4 ), 0 ), ORIGIN + VECTOR2I( mm( 4 ), mm( 4 ) ) }, 0.5, false, B_Cu );
    PCB_VIA* via = drawVia( power, ORIGIN + VECTOR2I( mm( 4 ), 0 ), 0.6, 0.3 );

    auto found = findings( "PWR-012", { via } );
    BOOST_REQUIRE_EQUAL( found.size(), 1u );
    BOOST_CHECK_NE( found[0].suggestedFix.find( "place_via" ), std::string::npos );

    drawVia( power, ORIGIN + VECTOR2I( mm( 4 ), mm( 1 ) ), 0.6, 0.3 );
    BOOST_CHECK( findings( "PWR-012", { via } ).empty() );
}


BOOST_AUTO_TEST_CASE( ParallelRunTooClose )
{
    auto aggressor = draw( netWith( NET_ROLE::USB ), { ORIGIN, ORIGIN + VECTOR2I( mm( 10 ), 0 ) }, 0.2 );
    draw( netWith( NET_ROLE::GENERAL ), { ORIGIN + VECTOR2I( 0, mm( 0.3 ) ), ORIGIN + VECTOR2I( mm( 10 ), mm( 0.3 ) ) },
          0.2 ); // 0.1 mm edge to edge, limit is 3 x 0.2 mm

    BOOST_CHECK_EQUAL( findings( "HS-008", aggressor ).size(), 1u );

    auto far = draw( netWith( NET_ROLE::USB ), { ORIGIN + VECTOR2I( 0, mm( 20 ) ), ORIGIN + VECTOR2I( mm( 10 ), mm( 20 ) ) },
                     0.2 );
    draw( netWith( NET_ROLE::GENERAL ), { ORIGIN + VECTOR2I( 0, mm( 22 ) ), ORIGIN + VECTOR2I( mm( 10 ), mm( 22 ) ) }, 0.2 );
    BOOST_CHECK( findings( "HS-008", far ).empty() );
}


BOOST_AUTO_TEST_CASE( RegisterFirstSetCovers22 )
{
    std::vector<std::string> expected;

    for( const RULE_ENTRY& r : FirstEngineSet() )
        expected.push_back( r.id );

    std::vector<std::string> have = m_engine.RuleIds();

    std::sort( expected.begin(), expected.end() );
    std::sort( have.begin(), have.end() );
    BOOST_CHECK_EQUAL_COLLECTIONS( have.begin(), have.end(), expected.begin(), expected.end() );
}


BOOST_AUTO_TEST_SUITE_END()
