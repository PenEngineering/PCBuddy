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


namespace
{

const VECTOR2I ORIGIN( mm( 320 ), mm( 300 ) ); // empty space far from the Akira outline

} // namespace


BOOST_FIXTURE_TEST_SUITE( RulesFootprint, RULES_FIXTURE )


// J1 - D1 - U1 on one line, parts 10 mm apart; aTvsAt moves the TVS off the line
struct ESD_LINE : RULES_FIXTURE
{
    wxString name = wxS( "TEST_IO" );

    void parts( const VECTOR2I& aTvsAt = VECTOR2I( mm( 5 ), 0 ) )
    {
        NETINFO_ITEM* io = newNet( name );

        addPart( wxS( "J99" ), wxS( "CONN" ), ORIGIN, { { "1", io, "passive", { 0, 0 } } } );
        addPart( wxS( "D99" ), wxS( "TVS" ), ORIGIN + aTvsAt, { { "1", io, "passive", { 0, 0 } } } );
        addPart( wxS( "U99" ), wxS( "IC" ), ORIGIN + VECTOR2I( mm( 10 ), 0 ), { { "1", io, "passive", { 0, 0 } } } );
    }

    VECTOR2I at( double aX, double aY ) { return ORIGIN + VECTOR2I( mm( aX ), mm( aY ) ); }

    std::vector<BOARD_ITEM*> track( double aX1, double aY1, double aX2, double aY2, PCB_LAYER_ID aLayer = F_Cu )
    {
        return draw( name, { at( aX1, aY1 ), at( aX2, aY2 ) }, 0.2, false, aLayer );
    }
};


BOOST_FIXTURE_TEST_CASE( EsdLineThroughTvsPasses, ESD_LINE )
{
    parts();
    auto items = track( 0, 0, 5, 0 );
    track( 5, 0, 10, 0 );

    BOOST_CHECK( findings( "RF-017", items ).empty() );
}


BOOST_FIXTURE_TEST_CASE( EsdTvsOnBranchFlagged, ESD_LINE )
{
    parts( VECTOR2I( mm( 5 ), mm( 5 ) ) );
    auto items = track( 0, 0, 5, 0 );
    track( 5, 0, 10, 0 );
    track( 5, 0, 5, 5 );

    auto found = findings( "RF-017", items );
    BOOST_REQUIRE_EQUAL( found.size(), 1u );
    BOOST_CHECK_NE( found[0].measured.find( "U99.1" ), std::string::npos );
}


BOOST_FIXTURE_TEST_CASE( EsdShortStubPasses, ESD_LINE )
{
    parts( VECTOR2I( mm( 5 ), mm( 0.8 ) ) );
    auto items = track( 0, 0, 5, 0 );
    track( 5, 0, 10, 0 );
    track( 5, 0, 5, 0.8 );

    BOOST_CHECK( findings( "RF-017", items ).empty() );
}


BOOST_FIXTURE_TEST_CASE( EsdViaBeforeTvsFlagged, ESD_LINE )
{
    parts();
    auto items = track( 0, 0, 1.5, 0 );
    drawVia( name, at( 1.5, 0 ), 0.4, 0.2 );
    track( 1.5, 0, 3, 0, B_Cu );
    drawVia( name, at( 3, 0 ), 0.4, 0.2 );
    track( 3, 0, 5, 0 );
    track( 5, 0, 10, 0 );

    auto found = findings( "RF-017", items );
    BOOST_REQUIRE_EQUAL( found.size(), 1u );
    BOOST_CHECK_NE( found[0].measured.find( "via" ), std::string::npos );
}


BOOST_AUTO_TEST_CASE( CapTooFarFromPin )
{
    NETINFO_ITEM* vcc = newNet( wxS( "TEST_VCC" ) );

    addPart( wxS( "U99" ), wxS( "IC" ), ORIGIN, { { "1", vcc, "power_in", { 0, 0 } } } );
    FOOTPRINT* cap = addPart( wxS( "C99" ), wxS( "100nF" ), ORIGIN + VECTOR2I( mm( 10 ), 0 ),
                              { { "1", vcc, "passive", { 0, 0 } }, { "2", net( wxS( "GND" ) ), "passive", { mm( 1 ), 0 } } } );

    auto track = draw( vcc->GetNetname(), { ORIGIN, ORIGIN + VECTOR2I( mm( 3 ), 0 ) }, 0.4 );
    auto found = findings( "PWR-020", track );

    BOOST_REQUIRE_EQUAL( found.size(), 1u );
    BOOST_CHECK( found[0].severity == RULE_SEVERITY::MUST );
    BOOST_CHECK( found[0].unverified );
    BOOST_CHECK_NE( found[0].suggestedFix.find( "move C99" ), std::string::npos );

    cap->SetPosition( ORIGIN + VECTOR2I( mm( 1.5 ), 0 ) );
    BOOST_CHECK( findings( "PWR-020", track ).empty() );
}


BOOST_AUTO_TEST_CASE( GndViaMissingAtCap )
{
    NETINFO_ITEM* vcc = newNet( wxS( "TEST_VCC" ) );
    NETINFO_ITEM* gnd = net( wxS( "GND" ) );

    addPart( wxS( "C99" ), wxS( "100nF" ), ORIGIN,
             { { "1", vcc, "passive", { 0, 0 } }, { "2", gnd, "passive", { mm( 1 ), 0 } } } );
    addPart( wxS( "U99" ), wxS( "IC" ), ORIGIN + VECTOR2I( 0, mm( 2 ) ), { { "1", vcc, "power_in", { 0, 0 } } } );

    auto track = draw( vcc->GetNetname(), { ORIGIN, ORIGIN + VECTOR2I( mm( 0.5 ), mm( 2 ) ) }, 0.4 );
    auto found = findings( "PWR-021", track );

    BOOST_REQUIRE_EQUAL( found.size(), 1u );
    BOOST_CHECK_NE( found[0].suggestedFix.find( "place_via" ), std::string::npos );

    drawVia( gnd->GetNetname(), ORIGIN + VECTOR2I( mm( 1 ), mm( 0.8 ) ), 0.4, 0.2 );
    BOOST_CHECK( findings( "PWR-021", track ).empty() );
}


BOOST_AUTO_TEST_CASE( ViaOnCrystalNet )
{
    NETINFO_ITEM* xi = newNet( wxS( "TEST_XI" ) );

    addPart( wxS( "Y99" ), wxS( "32MHz" ), ORIGIN,
             { { "1", xi, "passive", { 0, 0 } }, { "2", net( wxS( "GND" ) ), "passive", { mm( 2 ), 0 } } } );

    PCB_VIA* bad = drawVia( xi->GetNetname(), ORIGIN + VECTOR2I( mm( 5 ), 0 ), 0.4, 0.2 );
    BOOST_CHECK_EQUAL( findings( "HS-030", { bad } ).size(), 1u );

    PCB_VIA* ok = drawVia( netWith( NET_ROLE::GENERAL ), ORIGIN + VECTOR2I( mm( 20 ), 0 ), 0.4, 0.2 );
    BOOST_CHECK( findings( "HS-030", { ok } ).empty() );
}


BOOST_AUTO_TEST_CASE( CopperUnderCrystal )
{
    NETINFO_ITEM* xi = newNet( wxS( "TEST_XI" ) );

    addPart( wxS( "Y99" ), wxS( "32MHz" ), ORIGIN,
             { { "1", xi, "passive", { 0, 0 } }, { "2", net( wxS( "GND" ) ), "passive", { mm( 2 ), 0 } } } );

    wxString general = netWith( NET_ROLE::GENERAL );
    auto     under = draw( general, { ORIGIN + VECTOR2I( mm( 1 ), -mm( 1 ) ), ORIGIN + VECTOR2I( mm( 1 ), mm( 1 ) ) }, 0.15,
                           false, In1_Cu );

    BOOST_CHECK_EQUAL( findings( "HS-032", under ).size(), 1u );

    auto away = draw( general, { ORIGIN + VECTOR2I( mm( 1 ), mm( 10 ) ), ORIGIN + VECTOR2I( mm( 4 ), mm( 10 ) ) }, 0.15 );
    BOOST_CHECK( findings( "HS-032", away ).empty() );
}


BOOST_AUTO_TEST_CASE( RfTraceHasVia )
{
    wxString rf = netWith( NET_ROLE::RF );
    PCB_VIA* via = drawVia( rf, ORIGIN, 0.4, 0.2 );

    auto found = findings( "RF-007", { via } );
    BOOST_CHECK( std::any_of( found.begin(), found.end(),
                              [&]( const FINDING& f ) { return f.items == std::vector<KIID>{ via->m_Uuid }; } ) );

    PCB_VIA* ok = drawVia( netWith( NET_ROLE::GENERAL ), ORIGIN + VECTOR2I( mm( 20 ), 0 ), 0.4, 0.2 );
    BOOST_CHECK( findings( "RF-007", { ok } ).empty() );
}


BOOST_AUTO_TEST_CASE( AntennaKeepoutViolated )
{
    FOOTPRINT* module = nullptr;

    for( FOOTPRINT* fp : m_board->Footprints() )
    {
        if( fp->GetValue().Upper().Contains( wxS( "ESP32" ) ) )
            module = fp;
    }

    BOOST_REQUIRE( module );

    for( ZONE* z : std::vector<ZONE*>( module->Zones().begin(), module->Zones().end() ) )
    {
        if( z->GetIsRuleArea() )
            module->Remove( z );
    }

    BOX2I    box = module->GetBoundingBox( false );
    VECTOR2I inside = box.GetCenter();
    wxString general = netWith( NET_ROLE::GENERAL );
    auto     track = draw( general, { inside, inside + VECTOR2I( mm( 1 ), 0 ) }, 0.15 );

    BOOST_CHECK( unchecked( "RF-001", track ) );

    ZONE* area = new ZONE( module );
    area->SetIsRuleArea( true );
    area->SetDoNotAllowTracks( true );
    area->SetDoNotAllowVias( true );
    area->SetLayerSet( LSET::AllCuMask() );
    area->AppendCorner( box.GetOrigin(), -1 );
    area->AppendCorner( VECTOR2I( box.GetRight(), box.GetTop() ), -1 );
    area->AppendCorner( box.GetEnd(), -1 );
    area->AppendCorner( VECTOR2I( box.GetLeft(), box.GetBottom() ), -1 );
    module->Add( area );

    auto found = findings( "RF-001", track );
    BOOST_CHECK( std::any_of( found.begin(), found.end(), [&]( const FINDING& f ) {
        return std::find( f.items.begin(), f.items.end(), track[0]->m_Uuid ) != f.items.end();
    } ) );
}


BOOST_AUTO_TEST_CASE( SignalOnIn1 )
{
    wxString general = netWith( NET_ROLE::GENERAL );
    auto     bad = draw( general, { ORIGIN, ORIGIN + VECTOR2I( mm( 3 ), 0 ) }, 0.15, false, In1_Cu );

    BOOST_CHECK_EQUAL( findings( "GND-016", bad ).size(), 1u );

    auto ok = draw( general, { ORIGIN + VECTOR2I( 0, mm( 10 ) ), ORIGIN + VECTOR2I( mm( 3 ), mm( 10 ) ) }, 0.15 );
    BOOST_CHECK( findings( "GND-016", ok ).empty() );

    auto ground = draw( netWith( NET_ROLE::GROUND ), { ORIGIN + VECTOR2I( 0, mm( 20 ) ), ORIGIN + VECTOR2I( mm( 3 ), mm( 20 ) ) },
                        0.15, false, In1_Cu );
    BOOST_CHECK( findings( "GND-016", ground ).empty() );
}


BOOST_AUTO_TEST_SUITE_END()
