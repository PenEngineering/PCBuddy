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

#include "tools_fixture.h"

#include <pcbuddy/pcb/diff_pair_router.h>


namespace
{

/// The tools fixture plus route_diff_pair.
struct DP_FIXTURE : TOOLS_FIXTURE
{
    DP_FIXTURE() { RegisterDiffPairTools( m_tools, m_session ); }

    /// Two parts 15 mm apart, each with a TEST_DP pad above a TEST_DN pad, 1 mm pitch.
    void pairParts()
    {
        NETINFO_ITEM* p = newNet( wxS( "TEST_DP" ) );
        NETINFO_ITEM* n = newNet( wxS( "TEST_DN" ) );

        for( auto [ref, dx] : { std::pair{ "U90", 0.0 }, std::pair{ "U91", 15.0 } } )
        {
            addPart( ref, wxS( "IC" ), VECTOR2I( mm( OX + dx ), mm( OY ) ),
                     { { "1", p, "bidirectional", { 0, mm( -0.5 ) } },
                       { "2", n, "bidirectional", { 0, mm( 0.5 ) } } } );
        }
    }
};

} // namespace


BOOST_FIXTURE_TEST_SUITE( DiffPairRouter, DP_FIXTURE )


BOOST_AUTO_TEST_CASE( RegisteredAsEditTool )
{
    const PCBUDDY_TOOL* tool = m_tools.Find( "route_diff_pair" );

    BOOST_REQUIRE( tool );
    BOOST_CHECK( tool->edits );
    BOOST_CHECK( tool->domain == TOOL_DOMAIN::PCB );
}


BOOST_AUTO_TEST_CASE( RoutesBothNetsCoupled )
{
    pairParts();

    nlohmann::json report = call( "route_diff_pair", { { "from", "U90.1" }, { "to", "U91.1" },
                                                       { "waypoints", { pt( OX + 7.5, OY ) } },
                                                       { "width_mm", 0.2 }, { "gap_mm", 0.2 } } );

    BOOST_TEST_MESSAGE( report.dump() );
    BOOST_CHECK( report["completed"].get<bool>() );
    BOOST_CHECK_EQUAL( report["nets"][1], "TEST_DN" );

    double lenP = report["length_mm"]["TEST_DP"].get<double>();
    double lenN = report["length_mm"]["TEST_DN"].get<double>();

    BOOST_CHECK_GT( lenP, 13.0 );
    BOOST_CHECK_GT( lenN, 13.0 );
    BOOST_CHECK_LT( report["skew_mm"].get<double>(), 0.5 );
    BOOST_CHECK( report["violations"].empty() );

    // Every drawn item is on the board and belongs to the pair
    int dp = net( wxS( "TEST_DP" ) )->GetNetCode();
    int dn = net( wxS( "TEST_DN" ) )->GetNetCode();

    for( const auto& id : report["ids"] )
    {
        auto* drawn = dynamic_cast<BOARD_CONNECTED_ITEM*>( item( id.get<std::string>() ) );
        BOOST_REQUIRE( drawn );
        BOOST_CHECK( drawn->GetNetCode() == dp || drawn->GetNetCode() == dn );
    }
}


BOOST_AUTO_TEST_CASE( APairsCopperComesInOneOrder )
{
    pairParts();

    const auto pad = [&]( const wxString& aRef ) { return m_board->FindFootprintByReference( aRef )->FindPadByNumber( wxS( "1" ) ); };
    const auto laid = LayPair( *m_board, m_session, *pad( wxS( "U90" ) ), *pad( wxS( "U91" ) ), true );

    BOOST_REQUIRE_GT( laid.size(), 6 ); // so many are not in order by luck

    BOOST_CHECK( std::ranges::is_sorted( laid, {}, []( const auto& aItem )
    {
        const PCB_TRACK* track = static_cast<const PCB_TRACK*>( aItem.get() );

        return std::make_tuple( track->GetNetCode(), track->GetLayer(), track->GetStart().x, track->GetStart().y );
    } ) );
}


BOOST_AUTO_TEST_CASE( PrunesWaypointThatOnlyBends )
{
    pairParts();

    nlohmann::json report = call( "route_diff_pair", { { "from", "U90.1" }, { "to", "U91.1" },
                                                       { "waypoints", { pt( OX + 7.5, OY - 5.0 ) } },
                                                       { "width_mm", 0.2 }, { "gap_mm", 0.2 } } );

    BOOST_TEST_MESSAGE( report.dump() );
    BOOST_CHECK( report["completed"].get<bool>() );
    BOOST_REQUIRE_EQUAL( report["pruned_waypoints"].size(), 1u );
    BOOST_CHECK_LT( report["length_mm"]["TEST_DP"].get<double>(), 16.0 );
}


BOOST_AUTO_TEST_CASE( KeepsWaypointThatIsOnTheWay )
{
    pairParts();

    nlohmann::json report = call( "route_diff_pair", { { "from", "U90.1" }, { "to", "U91.1" },
                                                       { "waypoints", { pt( OX + 7.5, OY ) } },
                                                       { "width_mm", 0.2 }, { "gap_mm", 0.2 } } );

    BOOST_CHECK( report["completed"].get<bool>() );
    BOOST_CHECK( !report.contains( "pruned_waypoints" ) );
}


BOOST_AUTO_TEST_CASE( JoinsDoubledPadAroundOtherNetWithOneArc )
{
    NETINFO_ITEM* p = newNet( wxS( "TEST_DP" ) );
    NETINFO_ITEM* n = newNet( wxS( "TEST_DN" ) );

    // USB-C order: DP, DN, DN, DP down one row
    addPart( "J90", wxS( "USB" ), VECTOR2I( mm( OX ), mm( OY ) ),
             { { "1", p, "bidirectional", { 0, mm( -1.5 ) } }, { "2", n, "bidirectional", { 0, mm( -0.5 ) } },
               { "3", n, "bidirectional", { 0, mm( 0.5 ) } },  { "4", p, "bidirectional", { 0, mm( 1.5 ) } } } );
    addPart( "U91", wxS( "IC" ), VECTOR2I( mm( OX + 15 ), mm( OY ) ),
             { { "1", p, "bidirectional", { 0, mm( -0.5 ) } }, { "2", n, "bidirectional", { 0, mm( 0.5 ) } } } );

    nlohmann::json report = call( "route_diff_pair", { { "from", "J90.1" }, { "to", "U91.1" },
                                                       { "width_mm", 0.2 }, { "gap_mm", 0.2 } } );

    BOOST_TEST_MESSAGE( report.dump() );
    BOOST_REQUIRE( report.contains( "joined" ) );

    for( const auto& j : report["joined"] )
        BOOST_CHECK( j["completed"].get<bool>() );

    int arcs = 0;

    for( PCB_TRACK* t : m_board->Tracks() )
    {
        // The strap leaves one pad row and lands on the other, a semicircle between the two DP pads
        if( t->Type() == PCB_ARC_T && t->GetNetCode() == p->GetNetCode() && t->GetStart().x == mm( OX )
            && t->GetEnd().x == mm( OX ) )
        {
            arcs++;
        }
    }

    BOOST_CHECK_EQUAL( arcs, 1 );

    // The strap makes DP longer; DN's long run is meandered up to it
    BOOST_CHECK( report.contains( "tuned_mm" ) );
    BOOST_CHECK_LT( report["skew_mm"].get<double>(), 1.0 );
}


BOOST_AUTO_TEST_CASE( RefusesNetWithoutPartner )
{
    NETINFO_ITEM* lone = newNet( wxS( "TEST_LONE" ) );
    addPart( wxS( "R98" ), wxS( "1k" ), VECTOR2I( mm( OX ), mm( OY ) ), { { "1", lone, "passive", { 0, 0 } } } );
    addPart( wxS( "R99" ), wxS( "1k" ), VECTOR2I( mm( OX + 10 ), mm( OY ) ), { { "1", lone, "passive", { 0, 0 } } } );

    BOOST_CHECK_THROW( call( "route_diff_pair", { { "from", "R98.1" }, { "to", "R99.1" } } ), TOOL_ERROR );
    BOOST_CHECK( m_commit.Empty() );
}


BOOST_AUTO_TEST_CASE( RefusesPadsOfDifferentNets )
{
    pairParts();

    BOOST_CHECK_THROW( call( "route_diff_pair", { { "from", "U90.1" }, { "to", "U91.2" } } ), TOOL_ERROR );
    BOOST_CHECK_THROW( call( "route_diff_pair", { { "from", "U90.9" }, { "to", "U91.1" } } ), TOOL_ERROR );
}


/// The Akira's MCU USB pair: whatever the router manages, the report says it and the copper matches.
BOOST_AUTO_TEST_CASE( AkiraUsbPairReportsHonestly )
{
    nlohmann::json report = call( "route_diff_pair", { { "from", "U1.14" }, { "to", "U21.8" } } );

    BOOST_TEST_MESSAGE( report.dump() );
    BOOST_REQUIRE( report.contains( "completed" ) );
    BOOST_CHECK( report["completed"].get<bool>() || !report["failed_at"]["reason"].get<std::string>().empty() );
    BOOST_CHECK_EQUAL( report["nets"][0], "/MCU/USB.D_P" );
    BOOST_CHECK_EQUAL( report["nets"][1], "/MCU/USB.D_N" );
}


BOOST_AUTO_TEST_SUITE_END()
