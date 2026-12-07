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

#include <pcbuddy/pcb/report.h>

#include <pcbuddy/pcb/rule_engine.h>

#include <algorithm>


namespace
{

const VECTOR2I ORIGIN( mm( 360 ), mm( 300 ) ); // empty space far from the Akira outline

bool contains( const nlohmann::json& aArray, const std::string& aValue )
{
    return std::find( aArray.begin(), aArray.end(), aValue ) != aArray.end();
}

} // namespace


BOOST_FIXTURE_TEST_SUITE( Report, RULES_FIXTURE )


BOOST_AUTO_TEST_CASE( ConnectsAfterPush )
{
    NETINFO_ITEM* n = newNet( wxS( "TEST_N" ) );
    addPart( wxS( "R98" ), wxS( "1k" ), ORIGIN, { { "1", n, "passive", { 0, 0 } } } );
    addPart( wxS( "R99" ), wxS( "1k" ), ORIGIN + VECTOR2I( mm( 10 ), 0 ), { { "1", n, "passive", { 0, 0 } } } );

    RATSNEST_SNAPSHOT before = SnapshotRatsnest( *m_board, { n->GetNetCode() } );
    BOOST_REQUIRE_EQUAL( before.edges.size(), 1u );

    TRACK_REQUEST req;
    req.net = n->GetNetname();
    req.widthMm = 0.25;
    req.points = { ORIGIN, ORIGIN + VECTOR2I( mm( 10 ), 0 ) };

    BUILT                              built = BuildTrack( *m_board, req );
    std::vector<BOARD_CONNECTED_ITEM*> items;
    BOARD_COMMIT                       commit( &m_toolMgr, true, false );

    for( auto& item : built.items )
    {
        items.push_back( item.get() );
        commit.Add( item.release() );
    }

    commit.Push( wxS( "PCBuddy test route" ), SKIP_UNDO );

    FINDING_STORE  store;
    nlohmann::json report = BuildReport( *m_board, items, built.adjusted, m_engine, store, {}, before );

    BOOST_CHECK( contains( report["connects"], "R98.1" ) );
    BOOST_CHECK( contains( report["connects"], "R99.1" ) );
    BOOST_CHECK( !report["newly_connected"].empty() );
    BOOST_CHECK_EQUAL( SnapshotRatsnest( *m_board, { n->GetNetCode() } ).edges.size(), 0u );
    BOOST_CHECK_CLOSE( report["length_mm"].get<double>(), 10.0, 1.0 );
    BOOST_CHECK_EQUAL( report["ids"].size(), items.size() );
}


BOOST_AUTO_TEST_CASE( StubIsNotNewlyConnected )
{
    NETINFO_ITEM* n = newNet( wxS( "TEST_N" ) );
    addPart( wxS( "R98" ), wxS( "1k" ), ORIGIN, { { "1", n, "passive", { 0, 0 } } } );
    addPart( wxS( "R99" ), wxS( "1k" ), ORIGIN + VECTOR2I( mm( 10 ), 0 ), { { "1", n, "passive", { 0, 0 } } } );

    RATSNEST_SNAPSHOT before = SnapshotRatsnest( *m_board, { n->GetNetCode() } );

    TRACK_REQUEST req;
    req.net = n->GetNetname();
    req.widthMm = 0.25;
    req.points = { ORIGIN, ORIGIN + VECTOR2I( mm( 4 ), 0 ) };

    BUILT                              built = BuildTrack( *m_board, req );
    std::vector<BOARD_CONNECTED_ITEM*> items;
    BOARD_COMMIT                       commit( &m_toolMgr, true, false );

    for( auto& item : built.items )
    {
        items.push_back( item.get() );
        commit.Add( item.release() );
    }

    commit.Push( wxS( "PCBuddy test stub" ), SKIP_UNDO );

    FINDING_STORE  store;
    nlohmann::json report = BuildReport( *m_board, items, built.adjusted, m_engine, store, {}, before );

    BOOST_CHECK( report["newly_connected"].empty() );
    BOOST_CHECK_EQUAL( SnapshotRatsnest( *m_board, { n->GetNetCode() } ).edges.size(), 1u );
}


BOOST_AUTO_TEST_CASE( OpenEdgeBetweenTracksStaysListed )
{
    NETINFO_ITEM* n = newNet( wxS( "TEST_N" ) );
    VECTOR2I      a = ORIGIN;
    VECTOR2I      b = ORIGIN + VECTOR2I( mm( 10 ), 0 );
    addPart( wxS( "R98" ), wxS( "1k" ), a, { { "1", n, "passive", { 0, 0 } } } );
    addPart( wxS( "R99" ), wxS( "1k" ), b, { { "1", n, "passive", { 0, 0 } } } );

    BOARD_COMMIT commit( &m_toolMgr, true, false );

    // Two stubs that stop short of each other
    for( auto [from, to] : { std::pair( a, a + VECTOR2I( mm( 4 ), 0 ) ), std::pair( b, b - VECTOR2I( mm( 4 ), 0 ) ) } )
    {
        TRACK_REQUEST req;
        req.net = n->GetNetname();
        req.widthMm = 0.25;
        req.points = { from, to };

        BUILT built = BuildTrack( *m_board, req );

        for( auto& item : built.items )
            commit.Add( item.release() );
    }

    commit.Push( wxS( "PCBuddy test two stubs" ), SKIP_UNDO );

    // The open connection left runs from one stub end to the other
    BOOST_CHECK_EQUAL( SnapshotRatsnest( *m_board, { n->GetNetCode() } ).edges.size(), 1u );
}


BOOST_AUTO_TEST_CASE( DryRunConnectsByHitTest )
{
    NETINFO_ITEM* n = newNet( wxS( "TEST_N" ) );
    addPart( wxS( "R98" ), wxS( "1k" ), ORIGIN, { { "1", n, "passive", { 0, 0 } } } );
    addPart( wxS( "R99" ), wxS( "1k" ), ORIGIN + VECTOR2I( mm( 10 ), 0 ), { { "1", n, "passive", { 0, 0 } } } );

    TRACK_REQUEST req;
    req.net = n->GetNetname();
    req.points = { ORIGIN, ORIGIN + VECTOR2I( mm( 10 ), 0 ) };

    BUILT                              built = BuildTrack( *m_board, req );
    std::vector<BOARD_CONNECTED_ITEM*> items;

    for( auto& item : built.items )
        items.push_back( item.get() );

    FINDING_STORE  store;
    nlohmann::json report = BuildReport( *m_board, items, built.adjusted, m_engine, store, {}, std::nullopt );

    BOOST_CHECK( contains( report["connects"], "R98.1" ) );
    BOOST_CHECK( contains( report["connects"], "R99.1" ) );
    BOOST_CHECK( report["newly_connected"].empty() );
}


BOOST_AUTO_TEST_CASE( AcksAppliedToThisCallsFindings )
{
    auto bad = draw( netWith( NET_ROLE::POWER ), { ORIGIN, ORIGIN + VECTOR2I( mm( 5 ), 0 ) }, 0.2 );

    std::vector<BOARD_CONNECTED_ITEM*> items;

    for( BOARD_ITEM* item : bad )
        items.push_back( static_cast<BOARD_CONNECTED_ITEM*>( item ) );

    FINDING_STORE  store;
    nlohmann::json open = BuildReport( *m_board, items, {}, m_engine, store, {}, RATSNEST_SNAPSHOT{} );
    auto           isPwr = []( const nlohmann::json& f ) { return f["rule"] == "PWR-014"; };

    auto entry = std::find_if( open["rule_findings"].begin(), open["rule_findings"].end(), isPwr );
    BOOST_REQUIRE( entry != open["rule_findings"].end() );
    BOOST_CHECK( !entry->contains( "acknowledged" ) );
    BOOST_CHECK( ( *entry )["unverified"].get<bool>() );

    nlohmann::json acked = BuildReport( *m_board, items, {}, m_engine, store,
                                        { { "PWR-014", wxS( "current is 50 mA" ) } }, RATSNEST_SNAPSHOT{} );

    entry = std::find_if( acked["rule_findings"].begin(), acked["rule_findings"].end(), isPwr );
    BOOST_REQUIRE( entry != acked["rule_findings"].end() );
    BOOST_CHECK_EQUAL( ( *entry )["acknowledged"], "current is 50 mA" );
    BOOST_CHECK( store.AckReason( ( *entry )["id"].get<std::string>() ) );

    // The ack persists into a later call that asks for none
    nlohmann::json later = BuildReport( *m_board, items, {}, m_engine, store, {}, RATSNEST_SNAPSHOT{} );
    entry = std::find_if( later["rule_findings"].begin(), later["rule_findings"].end(), isPwr );
    BOOST_REQUIRE( entry != later["rule_findings"].end() );
    BOOST_CHECK( entry->contains( "acknowledged" ) );
}


BOOST_AUTO_TEST_CASE( AckOnlyCoversFindingsNamingTheCallsItems )
{
    NETINFO_ITEM* n = newNet( wxS( "TEST_N" ) );
    FOOTPRINT*    other = addPart( wxS( "R98" ), wxS( "1k" ), ORIGIN, { { "1", n, "passive", { 0, 0 } } } );

    RULE_ENGINE engine;
    engine.Add( std::make_unique<FIXED_CHECK>( other->m_Uuid ) );

    TRACK_REQUEST req;
    req.net = n->GetNetname();
    req.widthMm = 0.25;
    req.points = { ORIGIN + VECTOR2I( mm( 20 ), 0 ), ORIGIN + VECTOR2I( mm( 25 ), 0 ) };

    BUILT                              built = BuildTrack( *m_board, req );
    std::vector<BOARD_CONNECTED_ITEM*> items;

    for( auto& item : built.items )
        items.push_back( item.get() );

    FINDING_STORE  store;
    nlohmann::json report = BuildReport( *m_board, items, {}, engine, store, { { "TST-001", wxS( "not mine" ) } },
                                         std::nullopt );

    // The finding is about a footprint this call never touched, so it stays open
    BOOST_REQUIRE_EQUAL( report["rule_findings"].size(), 1u );
    BOOST_CHECK( !report["rule_findings"][0].contains( "acknowledged" ) );
}


BOOST_AUTO_TEST_SUITE_END()
