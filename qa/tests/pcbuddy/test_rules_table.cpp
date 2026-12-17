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

#include <netclass.h>
#include <netinfo.h>
#include <project/net_settings.h>

#include <pcbuddy/pcb/net_roles.h>
#include <pcbuddy/pcb/rules_table.h>


namespace
{

int mm( double aMm )
{
    return pcbIUScale.mmToIU( aMm );
}

} // namespace


BOOST_FIXTURE_TEST_SUITE( RulesTable, AKIRA_BOARD )


BOOST_AUTO_TEST_CASE( FirstSetHas23Rules )
{
    const char* expected[] = { "MFG-001", "MFG-002", "PWR-014", "PWR-013", "MFG-015", "HS-028",
                               "MFG-004", "MFG-006", "MFG-008", "MFG-009", "PWR-020", "PWR-021",
                               "GND-002", "GND-001", "HS-008",  "GND-008", "PWR-012", "HS-030",
                               "HS-032",  "RF-007",  "RF-001",  "GND-016", "RF-017" };

    BOOST_CHECK_EQUAL( FirstEngineSet().size(), 23u );

    for( const char* id : expected )
        BOOST_CHECK_MESSAGE( FindRule( id ), "missing " << id );

    BOOST_CHECK( !FindRule( "PWR-001" ) );
}


BOOST_AUTO_TEST_CASE( UnverifiedFlagged )
{
    BOOST_REQUIRE( FindRule( "PWR-014" ) );
    BOOST_CHECK_EQUAL( FindRule( "PWR-014" )->thresholds.at( "floor_mm" ).value, 0.38 );
    BOOST_CHECK( FindRule( "PWR-014" )->thresholds.at( "floor_mm" ).unverified );

    BOOST_REQUIRE( FindRule( "HS-028" ) );
    BOOST_CHECK( FindRule( "HS-028" )->thresholds.at( "angle_tolerance_deg" ).unverified );

    // A number the catalog marks verified stays unflagged
    BOOST_CHECK( !FindRule( "MFG-008" )->thresholds.at( "min_gap_mm" ).unverified );
}


BOOST_AUTO_TEST_CASE( SeverityByRole )
{
    const RULE_ENTRY* hs028 = FindRule( "HS-028" );

    BOOST_CHECK( SeverityFor( *hs028, NET_ROLE::RF ) == RULE_SEVERITY::MUST );
    BOOST_CHECK( SeverityFor( *hs028, NET_ROLE::USB ) == RULE_SEVERITY::MUST );
    BOOST_CHECK( SeverityFor( *hs028, NET_ROLE::CLOCK ) == RULE_SEVERITY::SHOULD );
    BOOST_CHECK( SeverityFor( *hs028, NET_ROLE::GENERAL ) == RULE_SEVERITY::NICE );
    BOOST_CHECK( SeverityFor( *hs028, std::nullopt ) == RULE_SEVERITY::NICE );
    BOOST_CHECK( SeverityFor( *FindRule( "MFG-001" ), NET_ROLE::GENERAL ) == RULE_SEVERITY::MUST );
    BOOST_CHECK( IsFast( NET_ROLE::USB ) && !IsFast( NET_ROLE::POWER ) );
}


BOOST_AUTO_TEST_CASE( AkiraRoles )
{
    auto role = [&]( const wxString& aName )
    {
        NETINFO_ITEM* net = m_board->FindNet( aName );
        BOOST_REQUIRE_MESSAGE( net, "no net " << aName );
        return NetRole( *m_board, *net );
    };

    BOOST_CHECK( role( wxS( "/PWR/VBUS1" ) ) == NET_ROLE::POWER );
    BOOST_CHECK( role( wxS( "+3.3V" ) ) == NET_ROLE::POWER );
    BOOST_CHECK( role( wxS( "GND" ) ) == NET_ROLE::GROUND );
    BOOST_CHECK( role( wxS( "/MCU/USB.D_P" ) ) == NET_ROLE::USB );
    BOOST_CHECK( role( wxS( "/MCU/USB.D_N" ) ) == NET_ROLE::USB );
    BOOST_CHECK( role( wxS( "Net-(U16-XOSC_Q1)" ) ) == NET_ROLE::CLOCK );
    BOOST_CHECK( role( wxS( "Net-(U18-ANT)" ) ) == NET_ROLE::RF );
    BOOST_CHECK( role( wxS( "/MCU/SD_CS" ) ) == NET_ROLE::GENERAL );
    BOOST_CHECK( !role( wxS( "unconnected-(J6-Pin_1-Pad1)" ) ).has_value() );
}


BOOST_AUTO_TEST_CASE( GroundStaysGroundInPowerClass )
{
    NET_SETTINGS& settings = *m_board->GetDesignSettings().m_NetSettings;
    auto          power = std::make_shared<NETCLASS>( wxS( "Power" ) );
    settings.SetNetclass( wxS( "Power" ), power );
    settings.SetNetclassPatternAssignment( wxS( "GND" ), wxS( "Power" ) );
    settings.ClearCacheForNet( wxS( "GND" ) );

    BOOST_CHECK( NetRole( *m_board, *m_board->FindNet( wxS( "GND" ) ) ) == NET_ROLE::GROUND );
}


BOOST_AUTO_TEST_CASE( DefaultPowerWidth )
{
    // Net class width of the Akira Default class is 0.2 mm, below the 0.38 mm PWR-014 floor
    DEFAULTS power = DefaultsFor( *m_board, *m_board->FindNet( wxS( "/PWR/VBUS1" ) ), F_Cu );
    BOOST_CHECK_EQUAL( power.widthIU, mm( 0.38 ) );

    // The ESP32-S3 3V3 net takes the PWR-013 width
    DEFAULTS supply = DefaultsFor( *m_board, *m_board->FindNet( wxS( "+3.3V" ) ), F_Cu );
    BOOST_CHECK_EQUAL( supply.widthIU, mm( 0.635 ) );

    DEFAULTS signal = DefaultsFor( *m_board, *m_board->FindNet( wxS( "/MCU/SD_CS" ) ), F_Cu );
    BOOST_CHECK_EQUAL( signal.widthIU, mm( 0.2 ) );
}


BOOST_AUTO_TEST_CASE( BoardRuleWins )
{
    NET_SETTINGS& settings = *m_board->GetDesignSettings().m_NetSettings;
    auto          wide = std::make_shared<NETCLASS>( wxS( "Wide" ) );
    wide->SetTrackWidth( mm( 0.8 ) );
    settings.SetNetclass( wxS( "Wide" ), wide );
    settings.SetNetclassPatternAssignment( wxS( "/PWR/VBUS1" ), wxS( "Wide" ) );
    settings.ClearCacheForNet( wxS( "/PWR/VBUS1" ) );

    DEFAULTS d = DefaultsFor( *m_board, *m_board->FindNet( wxS( "/PWR/VBUS1" ) ), F_Cu );
    BOOST_CHECK_EQUAL( d.widthIU, mm( 0.8 ) );
}


BOOST_AUTO_TEST_CASE( DefaultViaSize )
{
    // The Akira Default class carries a 0.6 / 0.3 mm via, which is the net-class via
    DEFAULTS sig = DefaultsFor( *m_board, *m_board->FindNet( wxS( "/MCU/SD_CS" ) ), F_Cu );
    BOOST_CHECK_EQUAL( sig.viaSizeIU, mm( 0.6 ) );
    BOOST_CHECK_EQUAL( sig.viaDrillIU, mm( 0.3 ) );

    // A class with no via: power and ground 0.3 / 0.6, signals 0.2 / 0.4, floored at MFG-004
    NET_SETTINGS& settings = *m_board->GetDesignSettings().m_NetSettings;
    settings.GetDefaultNetclass()->SetViaDiameter( std::optional<int>() );
    settings.GetDefaultNetclass()->SetViaDrill( std::optional<int>() );
    settings.ClearCacheForNet( wxS( "/MCU/SD_CS" ) );
    settings.ClearCacheForNet( wxS( "GND" ) );

    DEFAULTS g = DefaultsFor( *m_board, *m_board->FindNet( wxS( "GND" ) ), F_Cu );
    BOOST_CHECK_EQUAL( g.viaDrillIU, mm( 0.3 ) );
    BOOST_CHECK_EQUAL( g.viaSizeIU, mm( 0.6 ) );

    DEFAULTS s = DefaultsFor( *m_board, *m_board->FindNet( wxS( "/MCU/SD_CS" ) ), F_Cu );
    BOOST_CHECK_EQUAL( s.viaDrillIU, mm( 0.2 ) );
    BOOST_CHECK_EQUAL( s.viaSizeIU, mm( 0.4 ) );
}


BOOST_AUTO_TEST_CASE( ArcCornersOnRfUsb )
{
    auto arc = [&]( const wxString& aName )
    {
        return DefaultsFor( *m_board, *m_board->FindNet( aName ), F_Cu ).arcCorners;
    };

    BOOST_CHECK( arc( wxS( "Net-(U18-ANT)" ) ) );
    BOOST_CHECK( arc( wxS( "/MCU/USB.D_P" ) ) );
    BOOST_CHECK( !arc( wxS( "/MCU/SD_CS" ) ) );
    BOOST_CHECK( !arc( wxS( "GND" ) ) );
}


BOOST_AUTO_TEST_SUITE_END()
