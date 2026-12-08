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


namespace
{

const char* EDIT_TOOLS[] = { "draw_track", "place_via", "edit_track", "delete_track", "split_track", "acknowledge",
                            "route_net", "route_board" };


/// A finding between two tracks that only shows when both are reviewed, as a spacing rule
/// between two nets does.
class PAIR_CHECK : public RULE_CHECK
{
public:
    PAIR_CHECK( KIID aA, KIID aB ) : m_a( aA ), m_b( aB ) {}

    std::string RuleId() const override { return "TST-002"; }

    void Run( BOARD&, const std::vector<BOARD_ITEM*>& aItems, std::vector<FINDING>& aFindings,
              std::vector<UNCHECKED>& ) override
    {
        auto has = [&]( const KIID& aId )
        {
            return std::any_of( aItems.begin(), aItems.end(), [&]( BOARD_ITEM* i ) { return i->m_Uuid == aId; } );
        };

        if( !has( m_a ) || !has( m_b ) )
            return;

        FINDING f;
        f.rule = "TST-002";
        f.items = { m_a, m_b };
        f.id = FindingId( f.rule, f.items );
        aFindings.push_back( f );
    }

private:
    KIID m_a;
    KIID m_b;
};

} // namespace


BOOST_FIXTURE_TEST_SUITE( RoutingTools, TOOLS_FIXTURE )


BOOST_AUTO_TEST_CASE( DrawTrackRoundTrip )
{
    NETINFO_ITEM* n = newNet( wxS( "TEST_N" ) );
    twoPads( n );

    nlohmann::json report = call( "draw_track", drawArgs( "TEST_N" ) );

    BOOST_REQUIRE( !report["ids"].empty() );

    for( const auto& id : report["ids"] )
        BOOST_CHECK( item( id.get<std::string>() ) );

    BOOST_CHECK( report["violations"].empty() );
    BOOST_CHECK( !report["newly_connected"].empty() );
}


BOOST_AUTO_TEST_CASE( DeliberateViolationDrawnAndReported )
{
    NETINFO_ITEM* a = newNet( wxS( "TEST_A" ) );
    newNet( wxS( "TEST_B" ) );
    addPart( wxS( "R98" ), wxS( "1k" ), VECTOR2I( mm( OX ), mm( OY ) ), { { "1", a, "passive", { 0, 0 } } } );

    // Pad edge is 0.3 mm from its centre; the track edge sits 0.05 mm beyond that.
    nlohmann::json report = call( "draw_track", drawArgs( "TEST_B", 0.3 + 0.05 + 0.125, -3, 3 ) );

    BOOST_REQUIRE( !report["ids"].empty() );
    BOOST_CHECK( item( report["ids"][0].get<std::string>() ) );

    auto hit = std::find_if( report["violations"].begin(), report["violations"].end(),
                             []( const nlohmann::json& v ) { return v["kind"] == "clearance"; } );

    BOOST_REQUIRE( hit != report["violations"].end() );
    BOOST_CHECK_CLOSE( ( *hit )["actual_mm"].get<double>(), 0.05, 5.0 );
    BOOST_CHECK_GT( ( *hit )["required_mm"].get<double>(), 0.05 );
    BOOST_CHECK_EQUAL( ( *hit )["severity"], "must" );
}


BOOST_AUTO_TEST_CASE( CheckTrackChangesNothing )
{
    NETINFO_ITEM* n = newNet( wxS( "TEST_N" ) );
    twoPads( n );

    size_t tracks = m_board->Tracks().size();
    size_t edges = SnapshotRatsnest( *m_board, { n->GetNetCode() } ).edges.size();

    nlohmann::json report = call( "check_track", drawArgs( "TEST_N" ) );

    BOOST_CHECK( !report["ids"].empty() );
    BOOST_CHECK( report["newly_connected"].empty() );
    BOOST_CHECK( !report["connects"].empty() );
    BOOST_CHECK_EQUAL( m_board->Tracks().size(), tracks );
    BOOST_CHECK( m_commit.Empty() );
    BOOST_CHECK_EQUAL( SnapshotRatsnest( *m_board, { n->GetNetCode() } ).edges.size(), edges );
}


BOOST_AUTO_TEST_CASE( EditAndSplitAnnounceTheItemBeforeModifying )
{
    NETINFO_ITEM* n = newNet( wxS( "TEST_N" ) );
    twoPads( n );

    std::string                id = call( "draw_track", drawArgs( "TEST_N" ) )["ids"][0];
    std::vector<std::string>   announced;

    m_session.willModify = [&]( BOARD_ITEM* aItem ) { announced.push_back( aItem->m_Uuid.AsStdString() ); };

    call( "edit_track", { { "id", id }, { "width_mm", 0.4 } } );
    call( "split_track", { { "id", id }, { "at", pt( OX + 4, OY ) } } );

    BOOST_REQUIRE_EQUAL( announced.size(), 2u );
    BOOST_CHECK_EQUAL( announced[0], id );
    BOOST_CHECK_EQUAL( announced[1], id );
}


BOOST_AUTO_TEST_CASE( EditSplitDelete )
{
    NETINFO_ITEM* n = newNet( wxS( "TEST_N" ) );
    twoPads( n );

    std::string id = call( "draw_track", drawArgs( "TEST_N" ) )["ids"][0];

    call( "edit_track", { { "id", id }, { "width_mm", 0.4 } } );
    BOOST_CHECK_EQUAL( static_cast<PCB_TRACK*>( item( id ) )->GetWidth(), mm( 0.4 ) );

    nlohmann::json split = call( "split_track", { { "id", id }, { "at", pt( OX + 4, OY ) } } );

    BOOST_REQUIRE_EQUAL( split["ids"].size(), 2u );
    BOOST_CHECK_EQUAL( split["ids"][0], id );
    BOOST_CHECK_NE( split["ids"][1], id );

    auto* first = static_cast<PCB_TRACK*>( item( id ) );
    auto* second = static_cast<PCB_TRACK*>( item( split["ids"][1].get<std::string>() ) );

    BOOST_REQUIRE( first && second );
    BOOST_CHECK_EQUAL( first->GetEnd(), second->GetStart() );
    BOOST_CHECK_EQUAL( first->GetEnd(), VECTOR2I( mm( OX + 4 ), mm( OY ) ) );

    nlohmann::json via = call( "place_via", { { "net", "TEST_N" }, { "x_mm", OX + 2 }, { "y_mm", OY + 5 } } );
    std::string    viaId = via["ids"][0];

    BOOST_REQUIRE( item( viaId ) );
    call( "delete_track", { { "id", viaId } } );
    BOOST_CHECK( !item( viaId ) );
}


BOOST_AUTO_TEST_CASE( ViaOnOtherNetRefused )
{
    NETINFO_ITEM* a = newNet( wxS( "TEST_A" ) );
    newNet( wxS( "TEST_B" ) );
    addPart( wxS( "R98" ), wxS( "1k" ), VECTOR2I( mm( OX ), mm( OY ) ), { { "1", a, "passive", { 0, 0 } } } );

    size_t tracks = m_board->Tracks().size();

    BOOST_CHECK_THROW( call( "place_via", { { "net", "TEST_B" }, { "x_mm", OX }, { "y_mm", OY } } ), TOOL_ERROR );
    BOOST_CHECK_EQUAL( m_board->Tracks().size(), tracks );
}


BOOST_AUTO_TEST_CASE( ReviewListsDanglingVia )
{
    newNet( wxS( "TEST_N" ) );

    std::string viaId = call( "place_via", { { "net", "TEST_N" }, { "x_mm", OX + 20 }, { "y_mm", OY + 20 } } )["ids"][0];
    m_board->BuildConnectivity();

    nlohmann::json dangling = call( "review_routing", { { "net", "TEST_N" } } )["dangling"];

    BOOST_CHECK( std::any_of( dangling.begin(), dangling.end(),
                              [&]( const nlohmann::json& d ) { return d["id"] == viaId && d["kind"] == "via"; } ) );
}


BOOST_AUTO_TEST_CASE( BadArgumentChangesNothing )
{
    NETINFO_ITEM* n = newNet( wxS( "TEST_N" ) );
    twoPads( n );

    std::string id = call( "draw_track", drawArgs( "TEST_N" ) )["ids"][0];
    auto*       track = static_cast<PCB_TRACK*>( item( id ) );
    int         width = track->GetWidth();
    VECTOR2I    end = track->GetEnd();
    size_t      count = m_board->Tracks().size();

    // An acknowledgement without a reason is malformed
    nlohmann::json badAck = { { { "rule", "MFG-002" } } };

    BOOST_CHECK_THROW( call( "edit_track", { { "id", id }, { "width_mm", 0.4 }, { "acknowledge", badAck } } ),
                       std::exception );
    BOOST_CHECK_THROW( call( "edit_track", { { "id", id }, { "width_mm", 0.0 } } ), TOOL_ERROR );
    BOOST_CHECK_THROW( call( "split_track", { { "id", id }, { "at", pt( OX + 4, OY ) }, { "acknowledge", badAck } } ),
                       std::exception );

    BOOST_CHECK_EQUAL( track->GetWidth(), width );
    BOOST_CHECK_EQUAL( track->GetEnd(), end );
    BOOST_CHECK_EQUAL( m_board->Tracks().size(), count );
}


BOOST_AUTO_TEST_CASE( BoardReviewListsFewFindingsPerRule )
{
    NETINFO_ITEM* n = newNet( wxS( "TEST_N" ) );

    for( int i = 0; i < 7; i++ )
    {
        FOOTPRINT* part = addPart( wxS( "R" ) + wxString::Format( wxS( "%d" ), 90 + i ), wxS( "1k" ),
                                   VECTOR2I( mm( OX + 3 * i ), mm( OY ) ), { { "1", n, "passive", { 0, 0 } } } );
        m_session.engine.Add( std::make_unique<FIXED_CHECK>( part->m_Uuid ) );
    }

    nlohmann::json review = call( "review_routing", {} );

    BOOST_CHECK_EQUAL( std::count_if( review["open"].begin(), review["open"].end(),
                                      []( const nlohmann::json& f ) { return f["rule"] == "TST-001"; } ),
                       5 );
    BOOST_CHECK_EQUAL( review["more"]["TST-001"], 2 );
}


BOOST_AUTO_TEST_CASE( AcknowledgeFindingBetweenTwoNets )
{
    newNet( wxS( "TEST_N" ) );
    newNet( wxS( "TEST_B" ) );
    std::string a = call( "draw_track", drawArgs( "TEST_N" ) )["ids"][0];
    std::string b = call( "draw_track", drawArgs( "TEST_B", 3 ) )["ids"][0];

    m_session.engine.Add( std::make_unique<PAIR_CHECK>( KIID( a ), KIID( b ) ) );

    std::string id = FindingId( "TST-002", { KIID( a ), KIID( b ) } );
    BOOST_CHECK_EQUAL( call( "acknowledge", { { "findings", { { { "id", id }, { "reason", "fine" } } } } } )["acknowledged"], 1 );
}


BOOST_AUTO_TEST_CASE( AcknowledgeFindingThatNamesNoTrack )
{
    NETINFO_ITEM* n = newNet( wxS( "TEST_N" ) );
    FOOTPRINT*    part = addPart( wxS( "R98" ), wxS( "1k" ), VECTOR2I( mm( OX ), mm( OY ) ),
                                  { { "1", n, "passive", { 0, 0 } } } );

    m_session.engine.Add( std::make_unique<FIXED_CHECK>( part->m_Uuid ) );

    nlohmann::json review = call( "review_routing", {} );
    std::string    id;

    for( const auto& f : review["open"] )
    {
        if( f["rule"] == "TST-001" )
            id = f["id"];
    }

    BOOST_REQUIRE( !id.empty() );
    BOOST_CHECK_EQUAL( call( "acknowledge", { { "findings", { { { "id", id }, { "reason", "fine" } } } } } )["acknowledged"], 1 );
    BOOST_CHECK( m_session.findings.AckReason( id ) );
}


BOOST_AUTO_TEST_CASE( UndoRedoKeepsIds )
{
    NETINFO_ITEM* n = newNet( wxS( "TEST_N" ) );
    twoPads( n );

    std::string id = call( "draw_track", drawArgs( "TEST_N" ) )["ids"][0];
    BOARD_ITEM* track = item( id );
    BOOST_REQUIRE( track );

    std::string before = FindingId( "PWR-014", { track->m_Uuid } );

    // KiCad's undo of an add removes the object; redo adds the same object back
    m_board->Remove( track );
    BOOST_CHECK( !item( id ) );
    m_board->Add( track );

    BOOST_CHECK_EQUAL( item( id ), track );
    BOOST_CHECK_EQUAL( track->m_Uuid.AsStdString(), id );
    BOOST_CHECK_EQUAL( FindingId( "PWR-014", { track->m_Uuid } ), before );
}


BOOST_AUTO_TEST_CASE( StaleIdErrors )
{
    NETINFO_ITEM* n = newNet( wxS( "TEST_N" ) );
    twoPads( n );

    std::string id = call( "draw_track", drawArgs( "TEST_N" ) )["ids"][0];
    BOARD_ITEM* track = item( id );

    m_board->Remove( track );

    auto names = [&]( const TOOL_ERROR& e ) { return std::string( e.what() ).find( id ) != std::string::npos; };

    BOOST_CHECK_EXCEPTION( call( "edit_track", { { "id", id }, { "width_mm", 0.3 } } ), TOOL_ERROR, names );
    BOOST_CHECK_EXCEPTION( call( "delete_track", { { "id", id } } ), TOOL_ERROR, names );

    m_board->Add( track ); // leave the board whole for teardown
}


BOOST_AUTO_TEST_CASE( NonCopperLayerNothingStaged )
{
    newNet( wxS( "TEST_N" ) );

    nlohmann::json args = drawArgs( "TEST_N" );
    args["layer"] = "Edge.Cuts";

    size_t tracks = m_board->Tracks().size();

    BOOST_CHECK_THROW( call( "draw_track", args ), TOOL_ERROR );
    BOOST_CHECK( m_commit.Empty() );
    BOOST_CHECK_EQUAL( m_board->Tracks().size(), tracks );
}


BOOST_AUTO_TEST_CASE( PlanModeRefusesOnlyEditTools )
{
    // Plan mode refuses the tools marked as edits; the read tools must not be marked
    for( const char* edit : EDIT_TOOLS )
        BOOST_CHECK_MESSAGE( m_tools.Find( edit )->edits, edit << " not marked as an edit" );

    for( const char* look : { "get_copper_near", "get_ratsnest", "get_net_tracks", "get_pad", "check_track",
                              "review_routing", "get_routing_rules" } )
        BOOST_CHECK_MESSAGE( !m_tools.Find( look )->edits, look << " marked as an edit" );
}


BOOST_AUTO_TEST_CASE( RoutingReportSumsLengthPerLayer )
{
    twoPads( newNet( wxS( "TEST_N" ) ) );
    call( "draw_track", drawArgs( "TEST_N" ) );

    nlohmann::json nets = call( "routing_report", { { "filter", "test_n" } } )["nets"];

    BOOST_REQUIRE_EQUAL( nets.size(), 1u );
    BOOST_CHECK_EQUAL( nets[0]["vias"], 0 );
    BOOST_REQUIRE_EQUAL( nets[0]["mm_by_layer"].size(), 1u );
    BOOST_CHECK_GT( nets[0]["mm_by_layer"].begin().value().get<double>(), 0.0 );
    BOOST_CHECK_GT( nets[0]["min_width_mm"].get<double>(), 0.0 );
}


BOOST_AUTO_TEST_CASE( ReviewRoutingListsOpenAndAcked )
{
    NETINFO_ITEM* a = newNet( wxS( "TEST_A" ) );
    newNet( wxS( "TEST_B" ) );
    addPart( wxS( "R98" ), wxS( "1k" ), VECTOR2I( mm( OX ), mm( OY ) ), { { "1", a, "passive", { 0, 0 } } } );

    call( "draw_track", drawArgs( "TEST_B", 0.3 + 0.05 + 0.125, -3, 3 ) );

    nlohmann::json review = call( "review_routing", { { "net", "TEST_B" } } );

    auto isClearance = []( const nlohmann::json& f ) { return f["rule"] == "MFG-002"; };
    auto open = std::find_if( review["open"].begin(), review["open"].end(), isClearance );

    BOOST_REQUIRE( open != review["open"].end() );
    BOOST_CHECK( review["acknowledged"].empty() );

    std::string id = ( *open )["id"];
    call( "acknowledge", { { "findings", { { { "id", id }, { "reason", "pad is a test point" } } } } } );

    review = call( "review_routing", { { "net", "TEST_B" } } );

    BOOST_CHECK( std::none_of( review["open"].begin(), review["open"].end(),
                               [&]( const nlohmann::json& f ) { return f["id"] == id; } ) );

    auto acked = std::find_if( review["acknowledged"].begin(), review["acknowledged"].end(),
                               [&]( const nlohmann::json& f ) { return f["id"] == id; } );

    BOOST_REQUIRE( acked != review["acknowledged"].end() );
    BOOST_CHECK_EQUAL( ( *acked )["acknowledged"], "pad is a test point" );

    BOOST_CHECK_THROW( call( "acknowledge", { { "findings", { { { "id", "NOPE" }, { "reason", "x" } } } } } ),
                       TOOL_ERROR );
}


BOOST_AUTO_TEST_CASE( GetCopperNearListsItems )
{
    NETINFO_ITEM* n = newNet( wxS( "TEST_N" ) );
    twoPads( n );
    call( "draw_track", drawArgs( "TEST_N" ) );
    call( "place_via", { { "net", "TEST_N" }, { "x_mm", OX + 5 }, { "y_mm", OY + 2 } } );

    nlohmann::json near = call( "get_copper_near", { { "x_mm", OX + 5 }, { "y_mm", OY }, { "radius_mm", 3 } } );

    std::set<std::string> types;

    for( const auto& e : near["items"] )
    {
        types.insert( e["type"] );
        BOOST_CHECK( e.contains( "id" ) );
        BOOST_CHECK( e.contains( "net" ) );
        BOOST_CHECK( e.contains( "clearance_mm" ) );
    }

    BOOST_CHECK( types.count( "track" ) );
    BOOST_CHECK( types.count( "via" ) );
    BOOST_CHECK( !types.count( "pad" ) ); // pads are 5 mm away

    near = call( "get_copper_near", { { "x_mm", OX }, { "y_mm", OY }, { "radius_mm", 1 } } );

    bool pad = false;

    for( const auto& e : near["items"] )
    {
        pad = pad || ( e["type"] == "pad" && e["ref_pin"] == "R98.1" );

        // Pads go by ref_pin; no tool takes their id
        BOOST_CHECK( e["type"] != "pad" || !e.contains( "id" ) );
    }

    BOOST_CHECK( pad );
}


BOOST_AUTO_TEST_CASE( GetRoutingRulesLists23 )
{
    nlohmann::json rules = call( "get_routing_rules", nlohmann::json::object() );

    BOOST_CHECK_EQUAL( rules["rules"].size(), 23u );
    BOOST_CHECK( std::any_of( rules["rules"].begin(), rules["rules"].end(),
                              []( const nlohmann::json& r ) { return r["id"] == "PWR-014"; } ) );
}


BOOST_AUTO_TEST_SUITE_END()
