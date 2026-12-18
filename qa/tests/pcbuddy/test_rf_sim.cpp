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
#include <pcbnew_utils/board_file_utils.h>

#include <board.h>
#include <board_design_settings.h>
#include <board_stackup_manager/board_stackup.h>
#include <footprint.h>
#include <netinfo.h>
#include <pad.h>
#include <pcb_track.h>
#include <zone.h>
#include <geometry/shape_poly_set.h>

#include <pcbuddy/agent/tool_registry.h>
#include <pcbuddy/pcb/rf_sim.h>
#include <pcbuddy/pcb/routing_tools.h>

#include <chrono>
#include <cstdlib>
#include <fstream>
#include <thread>

using json = nlohmann::json;


namespace
{

int mm( double aMm )
{
    return pcbIUScale.mmToIU( aMm );
}

} // namespace


struct RF_FIXTURE
{
    RF_FIXTURE()
    {
        m_board.SetCopperLayerCount( 2 );
        BOARD_DESIGN_SETTINGS& bds = m_board.GetDesignSettings();
        bds.GetStackupDescriptor().RemoveAll();
        bds.GetStackupDescriptor().BuildDefaultStackupList( &bds, 2 );
        bds.m_HasStackup = true;

        m_net = new NETINFO_ITEM( &m_board, wxS( "SIG" ) );
        m_board.Add( m_net );
        m_session.board = &m_board;
    }

    /// A 3 mm wide line from J1 to U1 on F_Cu, close to 50 ohm over 1.6 mm of FR4 with the plane on B_Cu.
    void line( double aLengthMm, double aWidthMm = 3.0, bool aPlane = true )
    {
        for( auto [ref, x] : { std::pair<const wxChar*, double>( wxS( "J1" ), 0 ), { wxS( "U1" ), aLengthMm } } )
        {
            FOOTPRINT* fp = new FOOTPRINT( &m_board );
            fp->SetReference( ref );
            fp->SetPosition( { mm( x ), 0 } );

            PAD* pad = new PAD( fp );
            pad->SetNumber( wxS( "1" ) );
            pad->SetAttribute( PAD_ATTRIB::SMD );
            pad->SetLayerSet( LSET( { F_Cu } ) );
            pad->SetShape( PADSTACK::ALL_LAYERS, PAD_SHAPE::RECTANGLE );
            pad->SetSize( PADSTACK::ALL_LAYERS, VECTOR2I( mm( 1.0 ), mm( aWidthMm ) ) );
            pad->SetPosition( { mm( x ), 0 } );
            pad->SetNet( m_net );
            fp->Add( pad );
            m_board.Add( fp );
        }

        if( aPlane )
        {
            ZONE*            z = new ZONE( &m_board );
            SHAPE_LINE_CHAIN box;

            box.Append( mm( -10 ), mm( -15 ) );
            box.Append( mm( aLengthMm + 10 ), mm( -15 ) );
            box.Append( mm( aLengthMm + 10 ), mm( 15 ) );
            box.Append( mm( -10 ), mm( 15 ) );
            box.SetClosed( true );
            z->SetLayer( B_Cu );
            z->Outline()->AddOutline( box );
            z->SetFilledPolysList( B_Cu, SHAPE_POLY_SET( box ) );
            z->SetIsFilled( true );
            m_board.Add( z );
        }

        PCB_TRACK* t = new PCB_TRACK( &m_board );
        t->SetStart( { 0, 0 } );
        t->SetEnd( { mm( aLengthMm ), 0 } );
        t->SetWidth( mm( aWidthMm ) );
        t->SetLayer( F_Cu );
        t->SetNet( m_net );
        m_board.Add( t );
    }

    json args( double aStartGhz = 1, double aStopGhz = 2 )
    {
        return { { "ports", { "J1.1", "U1.1" } }, { "freq_start_ghz", aStartGhz }, { "freq_stop_ghz", aStopGhz } };
    }

    BOARD            m_board;
    NETINFO_ITEM*    m_net = nullptr;
    ROUTING_SESSION  m_session;
};


BOOST_FIXTURE_TEST_SUITE( RfSim, RF_FIXTURE )


BOOST_AUTO_TEST_CASE( NoStackupFallsBackToTheDefault )
{
    line( 20 );
    m_board.GetDesignSettings().m_HasStackup = false;
    m_board.GetDesignSettings().GetStackupDescriptor().RemoveAll();

    json job = RfJobGeometry( m_board, args() );

    BOOST_CHECK( job["stackup_assumed"].get<bool>() );
    BOOST_REQUIRE_EQUAL( job["dielectrics"].size(), 1u );
    BOOST_CHECK_CLOSE( job["dielectrics"][0]["z1"].get<double>() - job["dielectrics"][0]["z0"].get<double>(), 1.545, 0.5 );
}

BOOST_AUTO_TEST_CASE( JobHoldsThePortsAndTheCopper )
{
    line( 20 );

    json job = RfJobGeometry( m_board, args() );

    BOOST_REQUIRE_EQUAL( job["ports"].size(), 2u );
    BOOST_CHECK_EQUAL( job["ports"][0]["layer"], "F.Cu" );
    BOOST_CHECK_EQUAL( job["ports"][0]["reference"], "B.Cu" );
    BOOST_CHECK_CLOSE( job["ports"][1]["x"].get<double>(), 20.0, 0.01 );
    BOOST_CHECK_GT( job["ports"][0]["z1"].get<double>(), job["ports"][0]["z0"].get<double>() );

    // The one dielectric slab runs from the plane's middle to the signal copper's middle
    BOOST_REQUIRE_EQUAL( job["dielectrics"].size(), 1u );
    BOOST_CHECK_GT( job["dielectrics"][0]["er"].get<double>(), 3.0 );

    BOOST_REQUIRE_EQUAL( job["layers"].size(), 2u );
    BOOST_CHECK( !job["layers"][0]["polys"].empty() );
    BOOST_CHECK( !job["layers"][1]["polys"].empty() );
}


BOOST_AUTO_TEST_CASE( BadArgumentsAreRefused )
{
    line( 20 );

    json noPad = args();
    noPad["ports"] = { "J1.1", "Z9.1" };
    BOOST_CHECK_THROW( RfJobGeometry( m_board, noPad ), TOOL_ERROR );

    BOOST_CHECK_THROW( RfJobGeometry( m_board, args( 2, 1 ) ), TOOL_ERROR );

    json same = args();
    same["reference_layer"] = "F.Cu";
    BOOST_CHECK_THROW( RfJobGeometry( m_board, same ), TOOL_ERROR );
}


BOOST_AUTO_TEST_CASE( OnePortFarFieldGivesRoomForTheNearField )
{
    line( 20 );

    json one = args();
    one["ports"] = { "J1.1" };
    one["far_field_ghz"] = 1.5;

    json job = RfJobGeometry( m_board, one );

    BOOST_CHECK_EQUAL( job["ports"].size(), 1u );
    BOOST_CHECK_CLOSE( job["far_field_hz"].get<double>(), 1.5e9, 1e-6 );
    BOOST_CHECK_CLOSE( job["air_mm"].get<double>(), 29.98 / 1.5, 0.01 );

    // Without a far field the air stays at its old default
    BOOST_CHECK_CLOSE( RfJobGeometry( m_board, args() )["air_mm"].get<double>(), 3.0, 1e-6 );

    json coarse = args();

    coarse["quick"] = true;
    BOOST_CHECK_EQUAL( RfJobGeometry( m_board, coarse )["cells_per_wavelength"], 10 );
    BOOST_CHECK_EQUAL( RfJobGeometry( m_board, args() )["cells_per_wavelength"], 20 );

    one["far_field_ghz"] = 5;
    BOOST_CHECK_THROW( RfJobGeometry( m_board, one ), TOOL_ERROR );

    one["ports"] = json::array();
    one["far_field_ghz"] = 1.5;
    BOOST_CHECK_THROW( RfJobGeometry( m_board, one ), TOOL_ERROR );
}


BOOST_AUTO_TEST_CASE( NoReferencePlaneIsRefused )
{
    line( 20, 3.0, false );

    BOOST_CHECK_THROW( RfJobGeometry( m_board, args() ), TOOL_ERROR );
}


/// A 20 mm, 3 mm wide line is near 50 ohm, so a good run passes nearly everything and reflects little.
BOOST_AUTO_TEST_CASE( StraightLineNearFiftyOhmPassesSignal )
{
    if( std::system( "python3 -c 'import openEMS, CSXCAD' >/dev/null 2>&1" ) != 0 )
        return; // no openEMS here

    line( 20 );

    TOOL_REGISTRY tools;
    RegisterRfSimTools( tools, m_session );

    json started = tools.Find( "simulate_rf" )->run( args() );
    json r;

    auto deadline = std::chrono::steady_clock::now() + std::chrono::minutes( 20 );

    // The list is what the UI polls; a run that ends is handed to the agent once
    auto state = [&]() { return RfJobList()[0]["state"].get<std::string>(); };

    do
    {
        std::this_thread::sleep_for( std::chrono::seconds( 2 ) );
    } while( state() == "running" && std::chrono::steady_clock::now() < deadline );

    BOOST_REQUIRE_EQUAL( state(), "done" );

    auto notes = RfTakeFinished();

    BOOST_REQUIRE_EQUAL( notes.size(), 1u );
    BOOST_CHECK( notes[0].find( started["job"].get<std::string>() ) != std::string::npos );
    BOOST_CHECK( RfTakeFinished().empty() );

    r = tools.Find( "rf_sim_status" )->run( { { "job", started["job"] } } );
    BOOST_REQUIRE_EQUAL( r["status"], "done" );

    BOOST_CHECK_GT( r["worst_insertion_loss"]["s21_db"].get<double>(), -0.5 );
    BOOST_CHECK_LT( r["worst_return_loss"]["s11_db"].get<double>(), -15.0 );
}


/// One pad and a far field: S11 alone comes back, with a radiation efficiency that is a plausible fraction.
BOOST_AUTO_TEST_CASE( OnePortRunGivesFarField )
{
    if( std::system( "python3 -c 'import openEMS, CSXCAD' >/dev/null 2>&1" ) != 0 )
        return; // no openEMS here

    line( 20 );

    TOOL_REGISTRY tools;
    RegisterRfSimTools( tools, m_session );

    json one = args();
    one["ports"] = { "J1.1" };
    one["far_field_ghz"] = 1.5;
    one["notify"] = false;

    json started = tools.Find( "simulate_rf" )->run( one );
    auto deadline = std::chrono::steady_clock::now() + std::chrono::minutes( 30 );
    json r;

    do
    {
        std::this_thread::sleep_for( std::chrono::seconds( 2 ) );
        r = tools.Find( "rf_sim_status" )->run( { { "job", started["job"] } } );
    } while( r["status"] == "running" && std::chrono::steady_clock::now() < deadline );

    BOOST_REQUIRE_EQUAL( r["status"], "done" );
    BOOST_CHECK( !r.contains( "worst_insertion_loss" ) );
    BOOST_REQUIRE( r.contains( "far_field" ) );

    double eff = r["far_field"]["efficiency"].get<double>();

    BOOST_CHECK_GT( eff, 0.0 );
    BOOST_CHECK_LT( eff, 1.3 );
    BOOST_CHECK_GT( r["far_field"]["directivity_dbi"].get<double>(), 0.0 );
    BOOST_CHECK( !r["far_field"].contains( "gain_dbi" ) );

    json full = tools.Find( "rf_sim_status" )->run( { { "job", started["job"] }, { "full", true } } );

    BOOST_CHECK_EQUAL( full["far_field"]["gain_dbi"].size(), 8u );
    BOOST_CHECK_EQUAL( full["far_field"]["gain_dbi"][0].size(), 37u );

    // No parts leaves the simulated S11 as it was; a series 100 ohm changes it
    json bare = tools.Find( "rf_match" )->run( { { "job", started["job"] }, { "parts", json::array() } } );

    BOOST_CHECK_CLOSE( bare["best_match"]["s11_db"].get<double>(), r["best_match"]["s11_db"].get<double>(), 0.5 );

    json part = tools.Find( "rf_match" )->run(
            { { "job", started["job"] }, { "parts", { { { "how", "series" }, { "part", "R" }, { "value", 100.0 } } } } } );

    BOOST_CHECK_NE( part["best_match"]["s11_db"], bare["best_match"]["s11_db"] );
    BOOST_CHECK_THROW( tools.Find( "rf_match" )->run( { { "job", "nope" }, { "parts", json::array() } } ), TOOL_ERROR );
}


/// Lab: PCBUDDY_RF_PCB is a board, PCBUDDY_RF_ARGS a json file of simulate_rf arguments and PCBUDDY_RF_OUT where the
/// full result goes.  Without all three it does nothing.
BOOST_AUTO_TEST_CASE( RunBoard )
{
    const char* pcb = std::getenv( "PCBUDDY_RF_PCB" );
    const char* argsPath = std::getenv( "PCBUDDY_RF_ARGS" );
    const char* outPath = std::getenv( "PCBUDDY_RF_OUT" );

    if( !pcb || !argsPath || !outPath )
        return;

    std::unique_ptr<BOARD> board = KI_TEST::ReadBoardFromFileOrStream( pcb );
    ROUTING_SESSION        session;
    TOOL_REGISTRY          tools;

    BOOST_REQUIRE( board );
    session.board = board.get();
    RegisterRfSimTools( tools, session );

    json args = json::parse( std::ifstream( argsPath ) );

    if( std::getenv( "PCBUDDY_RF_GEOMETRY" ) )
    {
        std::ofstream( outPath ) << RfJobGeometry( *board, args ).dump( 1 );
        return;
    }

    json started = tools.Find( "simulate_rf" )->run( args );
    json r = started;

    BOOST_TEST_MESSAGE( started.dump() );

    while( r["status"] == "started" || r["status"] == "running" )
    {
        std::this_thread::sleep_for( std::chrono::seconds( 5 ) );
        r = tools.Find( "rf_sim_status" )->run( { { "job", started["job"] }, { "full", true } } );
        BOOST_TEST_MESSAGE( r.value( "phase", "" ) );
    }

    std::ofstream( outPath ) << r.dump( 1 );
}


BOOST_AUTO_TEST_SUITE_END()
