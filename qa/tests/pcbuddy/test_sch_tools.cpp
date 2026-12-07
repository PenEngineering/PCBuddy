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



#include <qa_utils/wx_utils/unit_test_utils.h>
#include <eeschema_test_utils.h>

#include <schematic.h>
#include <wx/filename.h>

#include <set>

#include <pcbuddy/agent/tool_registry.h>
#include <pcbuddy/sch/sch_tools.h>

#include "test_data_dir.h"


struct SCH_TOOLS_FIXTURE : public KI_TEST::SCHEMATIC_TEST_FIXTURE
{
    SCH_TOOLS_FIXTURE()
    {
        LoadSchematic( wxFileName( PCBUDDY_TEST::EarPetalDir() + wxS( "/AkiraEarPetal.kicad_sch" ) ) );
        m_session.schematic = m_schematic.get();
        RegisterSchTools( m_tools, m_session );
    }

    nlohmann::json call( const std::string& aName, const nlohmann::json& aArgs = nlohmann::json::object() )
    {
        const PCBUDDY_TOOL* tool = m_tools.Find( aName );
        BOOST_REQUIRE( tool );
        return tool->run( aArgs );
    }

    SCH_EDIT_SESSION m_session;
    TOOL_REGISTRY    m_tools;
};


BOOST_FIXTURE_TEST_SUITE( SchTools, SCH_TOOLS_FIXTURE )


BOOST_AUTO_TEST_CASE( SummaryCountsSymbols )
{
    nlohmann::json s = call( "get_schematic_summary" );

    BOOST_CHECK_GT( s["symbols"].get<int>(), 0 );
    BOOST_CHECK_GE( s["sheets"].get<int>(), 1 );
}


BOOST_AUTO_TEST_CASE( ListFiltersByReference )
{
    nlohmann::json out = call( "list_symbols", { { "filter", "U1" } } );

    BOOST_REQUIRE( !out["symbols"].empty() );

    for( const auto& s : out["symbols"] )
        BOOST_CHECK( s["ref"].get<std::string>().find( "U1" ) != std::string::npos );
}


BOOST_AUTO_TEST_CASE( GetSymbolListsPinsWithNets )
{
    nlohmann::json u1 = call( "get_symbol", { { "ref", "U12" } } );

    BOOST_REQUIRE( !u1["pins"].empty() );

    BOOST_CHECK_EQUAL( u1["pins"].size(), 3u );

    bool hasOutput = false;

    for( const auto& p : u1["pins"] )
        hasOutput |= p["name"] == "VO" && p["net"] == "+3.3V";

    BOOST_CHECK( hasOutput );
}


BOOST_AUTO_TEST_CASE( GetSymbolUnknownErrors )
{
    BOOST_CHECK_THROW( call( "get_symbol", { { "ref", "ZZ99" } } ), TOOL_ERROR );
}


BOOST_AUTO_TEST_CASE( AddSymbolPlacesWithNextReference )
{
    int before = call( "get_schematic_summary" )["symbols"].get<int>();

    nlohmann::json r = call( "add_symbol", { { "lib_id", "Device:C" },
                                             { "value", "100nF" },
                                             { "footprint", "Capacitor_SMD:C_0402_1005Metric" },
                                             { "x_mm", 100.0 },
                                             { "y_mm", 100.0 } } );

    BOOST_CHECK_EQUAL( r["ref"].get<std::string>(), "C35" );

    nlohmann::json c = call( "get_symbol", { { "ref", "C35" } } );

    BOOST_CHECK_EQUAL( c["value"].get<std::string>(), "100nF" );
    BOOST_CHECK_EQUAL( c["footprint"].get<std::string>(), "Capacitor_SMD:C_0402_1005Metric" );
    BOOST_CHECK_EQUAL( call( "get_schematic_summary" )["symbols"].get<int>(), before + 1 );
}


BOOST_AUTO_TEST_CASE( AddSymbolUnknownLibErrors )
{
    int before = call( "get_schematic_summary" )["symbols"].get<int>();

    BOOST_CHECK_THROW( call( "add_symbol", { { "lib_id", "Nope:Missing" }, { "x_mm", 0 }, { "y_mm", 0 } } ),
                       TOOL_ERROR );
    BOOST_CHECK_EQUAL( call( "get_schematic_summary" )["symbols"].get<int>(), before );
}


BOOST_AUTO_TEST_CASE( AddDecouplingCap )
{
    nlohmann::json before = call( "run_erc" );

    nlohmann::json r = call( "add_symbol", { { "lib_id", "Device:C" },
                                             { "value", "100nF" },
                                             { "footprint", "Capacitor_SMD:C_0402_1005Metric" },
                                             { "x_mm", 200.0 },
                                             { "y_mm", 150.0 } } );
    std::string    ref = r["ref"];

    call( "connect", { { "from", { { "ref", ref }, { "pin", "1" } } },
                       { "to", { { "net", "+3.3V" }, { "global", true } } } } );
    call( "connect", { { "from", { { "ref", ref }, { "pin", "2" } } },
                       { "to", { { "net", "GND" }, { "global", true } } } } );

    nlohmann::json c = call( "get_symbol", { { "ref", ref } } );

    BOOST_REQUIRE_EQUAL( c["pins"].size(), 2u );

    std::set<std::string> nets;

    for( const auto& p : c["pins"] )
        nets.insert( p["net"].get<std::string>() );

    BOOST_CHECK( nets.count( "+3.3V" ) );
    BOOST_CHECK( nets.count( "GND" ) );

    nlohmann::json after = call( "run_erc" );

    BOOST_CHECK_EQUAL( after["errors"].get<int>(), before["errors"].get<int>() );
}


BOOST_AUTO_TEST_CASE( ConnectPinToPinDrawsAWire )
{
    nlohmann::json r = call( "add_symbol", { { "lib_id", "Device:C" }, { "x_mm", 200.0 }, { "y_mm", 150.0 } } );
    std::string    a = r["ref"];

    r = call( "add_symbol", { { "lib_id", "Device:C" }, { "x_mm", 220.0 }, { "y_mm", 150.0 } } );
    std::string b = r["ref"];

    call( "connect", { { "from", { { "ref", a }, { "pin", "1" } } }, { "to", { { "ref", b }, { "pin", "1" } } } } );

    std::string netA = call( "get_symbol", { { "ref", a } } )["pins"][0]["net"];
    std::string netB = call( "get_symbol", { { "ref", b } } )["pins"][0]["net"];

    BOOST_CHECK( !netA.empty() );
    BOOST_CHECK_EQUAL( netA, netB );
}


BOOST_AUTO_TEST_CASE( ConnectToUnknownPinErrors )
{
    nlohmann::json r = call( "add_symbol", { { "lib_id", "Device:C" }, { "x_mm", 200.0 }, { "y_mm", 150.0 } } );

    BOOST_CHECK_THROW( call( "connect", { { "from", { { "ref", r["ref"] }, { "pin", "9" } } },
                                          { "to", { { "net", "GND" } } } } ),
                       TOOL_ERROR );
}


BOOST_AUTO_TEST_CASE( UpdatePcbWithoutEditorErrors )
{
    BOOST_CHECK_THROW( call( "update_pcb_from_schematic" ), TOOL_ERROR );
}


BOOST_AUTO_TEST_CASE( UpdatePcbHandsOverToTheEditor )
{
    int calls = 0;
    m_session.updatePcb = [&]() { ++calls; return std::string(); };

    BOOST_CHECK_EQUAL( call( "update_pcb_from_schematic" )["opened"], "update dialog" );
    BOOST_CHECK_EQUAL( calls, 1 );
    BOOST_CHECK( m_tools.Find( "update_pcb_from_schematic" )->edits ); // Plan mode must not run it
}


BOOST_AUTO_TEST_CASE( UpdatePcbSilentReturnsReport )
{
    m_session.updatePcb = []() { return std::string( "Add R1 (footprint Resistor_SMD:R_0603).\n" ); };

    nlohmann::json result = call( "update_pcb_from_schematic" );

    BOOST_CHECK_EQUAL( result["updated"], true );
    BOOST_CHECK( result["report"].get<std::string>().find( "Add R1" ) != std::string::npos );
}


BOOST_AUTO_TEST_SUITE_END()
