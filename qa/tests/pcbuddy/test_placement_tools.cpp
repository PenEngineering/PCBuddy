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

#include <pcbuddy/agent/tool_registry.h>
#include <pcbuddy/core/proposal.h>
#include <pcbuddy/pcb/placement_tools.h>
#include <pcbuddy/pcb/review_tools.h>
#include <pcbuddy/pcb/routing_tools.h>

#include <pcb_shape.h>

using json = nlohmann::json;


namespace
{

const double PX = 360; // empty space far from the Akira outline, mm
const double PY = 300;


struct PLACEMENT_FIXTURE : RULES_FIXTURE
{
    PLACEMENT_FIXTURE() :
            m_proposal( { [this]( const KIID& aId ) -> EDA_ITEM* { return m_board->ResolveItem( aId, true ); },
                          []( EDA_ITEM* aLive, EDA_ITEM* aImage )
                          {
                              static_cast<BOARD_ITEM*>( aLive )->SwapItemData( static_cast<BOARD_ITEM*>( aImage ) );
                          } } )
    {
        m_session.board = m_board.get();
        m_session.commit = [this]() -> BOARD_COMMIT&
        {
            if( !m_commit )
                m_commit = std::make_unique<BOARD_COMMIT>( &m_toolMgr, true, false );

            return *m_commit;
        };
        m_session.push = [this]()
        {
            if( m_commit )
                m_commit->Push( wxS( "PCBuddy test" ), SKIP_UNDO );

            m_commit.reset();
        };

        m_review.board = m_board.get();
        RegisterFirstSet( m_review.engine );

        RegisterPcbTools( m_tools, m_session );
        RegisterPlacementTools( m_tools, m_session );
        RegisterReviewTools( m_tools, m_review );
    }

    json call( const std::string& aName, const json& aArgs )
    {
        const PCBUDDY_TOOL* tool = m_tools.Find( aName );
        BOOST_REQUIRE_MESSAGE( tool, "no tool " << aName );
        return tool->run( aArgs );
    }

    void rejectAll()
    {
        BOARD_COMMIT undo( &m_toolMgr, true, false );
        m_proposal.RejectAll( undo );
        undo.Push( wxS( "Reject" ), SKIP_UNDO );
    }

    /// An IC with a power pin and a ground pin, and its decoupling cap aCapDx mm to the right.
    void icAndCap( double aCapDx )
    {
        NETINFO_ITEM* pwr = net( netWith( NET_ROLE::POWER ) );
        NETINFO_ITEM* gnd = net( netWith( NET_ROLE::GROUND ) );

        m_ic = addPart( wxS( "U98" ), wxS( "IC" ), VECTOR2I( mm( PX ), mm( PY ) ),
                        { { "1", pwr, "power_in", { mm( -1 ), 0 } }, { "2", gnd, "power_in", { mm( 1 ), 0 } } } );
        m_cap = addPart( wxS( "C98" ), wxS( "100n" ), VECTOR2I( mm( PX + aCapDx ), mm( PY ) ),
                         { { "1", pwr, "passive", { mm( -0.5 ), 0 } }, { "2", gnd, "passive", { mm( 0.5 ), 0 } } } );
    }

    /// Remove the board outline so parts placed far from the board are not refused for it.
    void noOutline()
    {
        std::vector<BOARD_ITEM*> edges;

        for( BOARD_ITEM* item : m_board->Drawings() )
        {
            if( item->GetLayer() == Edge_Cuts )
                edges.push_back( item );
        }

        for( BOARD_ITEM* item : edges )
            m_board->Remove( item );
    }

    /// The message of the TOOL_ERROR aName throws.
    std::string refusal( const std::string& aName, const json& aArgs )
    {
        try
        {
            call( aName, aArgs );
        }
        catch( const TOOL_ERROR& e )
        {
            return e.what();
        }

        BOOST_FAIL( aName << " was not refused" );
        return {};
    }

    /// Four two-pad resistors stacked on one spot.
    std::vector<FOOTPRINT*> stack()
    {
        std::vector<FOOTPRINT*> out;

        for( int i = 0; i < 4; ++i )
        {
            NETINFO_ITEM* a = newNet( wxString::Format( wxS( "PLACE_A%d" ), i ) );
            NETINFO_ITEM* b = newNet( wxString::Format( wxS( "PLACE_B%d" ), i ) );

            out.push_back( addPart( wxString::Format( wxS( "R9%d" ), i ), wxS( "1k" ), VECTOR2I( mm( PX + 50 ), mm( PY ) ),
                                    { { "1", a, "passive", { mm( -0.5 ), 0 } }, { "2", b, "passive", { mm( 0.5 ), 0 } } } ) );
        }

        return out;
    }

    static bool overlap( const FOOTPRINT* aA, const FOOTPRINT* aB )
    {
        BOX2I a = aA->GetBoundingBox( false );
        BOX2I b = aB->GetBoundingBox( false );

        return a.GetLeft() < b.GetRight() && b.GetLeft() < a.GetRight() && a.GetTop() < b.GetBottom()
               && b.GetTop() < a.GetBottom();
    }

    TOOL_REGISTRY                 m_tools;
    PCB_EDIT_SESSION              m_session;
    ROUTING_SESSION               m_review;
    PROPOSAL                      m_proposal;
    std::unique_ptr<BOARD_COMMIT> m_commit;
    FOOTPRINT*                    m_ic = nullptr;
    FOOTPRINT*                    m_cap = nullptr;
};

} // namespace


BOOST_FIXTURE_TEST_SUITE( PlacementTools, PLACEMENT_FIXTURE )


BOOST_AUTO_TEST_CASE( DecouplingCapMovesWithinDistance )
{
    noOutline();
    icAndCap( 20 );

    json r = call( "place_decoupling", { { "ic_ref", "U98" } } );

    BOOST_REQUIRE_EQUAL( r["moved"].size(), 1u );
    BOOST_CHECK_EQUAL( r["moved"][0]["ref"], "C98" );
    BOOST_CHECK_EQUAL( r["moved"][0]["pin"], "U98.1" );
    BOOST_CHECK_LE( r["moved"][0]["distance_mm"].get<double>(), 3.0 );

    PAD* pin = m_ic->FindPadByNumber( wxS( "1" ) );
    PAD* capPad = m_cap->FindPadByNumber( wxS( "1" ) );
    BOOST_CHECK_LE( ( pin->GetPosition() - capPad->GetPosition() ).EuclideanNorm(), mm( 3 ) );
    BOOST_CHECK( !overlap( m_ic, m_cap ) );

    // A second call finds it already close
    json again = call( "place_decoupling", { { "ic_ref", "U98" } } );
    BOOST_CHECK( again["moved"].empty() );
    BOOST_CHECK_EQUAL( again["already_close"].size(), 1u );
}


BOOST_AUTO_TEST_CASE( ParkedCapsAreSharedOutAmongTheChipsOnTheirRail )
{
    noOutline();

    auto* edge = new PCB_SHAPE( m_board.get(), SHAPE_T::RECTANGLE );
    edge->SetLayer( Edge_Cuts );
    edge->SetStart( VECTOR2I( mm( PX - 10 ), mm( PY - 10 ) ) );
    edge->SetEnd( VECTOR2I( mm( PX + 30 ), mm( PY + 10 ) ) );
    m_board->Add( edge );

    NETINFO_ITEM* pwr = newNet( wxS( "+9V9" ) );
    NETINFO_ITEM* gnd = net( netWith( NET_ROLE::GROUND ) );

    // Two chips on one rail, and their caps still piled off the board, both nearer the second chip
    for( int i = 0; i < 2; ++i )
    {
        addPart( wxString::Format( wxS( "U9%d" ), 8 + i ), wxS( "IC" ), VECTOR2I( mm( PX + 20 * i ), mm( PY ) ),
                 { { "1", pwr, "power_in", { mm( -1 ), 0 } }, { "2", gnd, "power_in", { mm( 1 ), 0 } },
                   { "3", gnd, "power_in", { 0, mm( 1 ) } } } );
        addPart( wxString::Format( wxS( "C9%d" ), 8 + i ), wxS( "100n" ), VECTOR2I( mm( PX + 60 ), mm( PY + 5 * i ) ),
                 { { "1", pwr, "passive", { mm( -0.5 ), 0 } }, { "2", gnd, "passive", { mm( 0.5 ), 0 } } } );
    }

    json first = call( "place_decoupling", { { "ic_ref", "U98" } } );
    json second = call( "place_decoupling", { { "ic_ref", "U99" } } );

    BOOST_CHECK_EQUAL( first["moved"].size(), 1u );
    BOOST_CHECK_EQUAL( second["moved"].size(), 1u );
}


BOOST_AUTO_TEST_CASE( SpareParkedCapsGoToTheOnlyChipOnTheirRail )
{
    noOutline();

    auto* edge = new PCB_SHAPE( m_board.get(), SHAPE_T::RECTANGLE );
    edge->SetLayer( Edge_Cuts );
    edge->SetStart( VECTOR2I( mm( PX - 10 ), mm( PY - 10 ) ) );
    edge->SetEnd( VECTOR2I( mm( PX + 30 ), mm( PY + 10 ) ) );
    m_board->Add( edge );

    NETINFO_ITEM* pwr = newNet( wxS( "+9V9" ) );
    NETINFO_ITEM* gnd = net( netWith( NET_ROLE::GROUND ) );

    addPart( wxS( "U98" ), wxS( "IC" ), VECTOR2I( mm( PX ), mm( PY ) ),
             { { "1", pwr, "power_in", { mm( -1 ), 0 } }, { "2", gnd, "power_in", { mm( 1 ), 0 } } } );

    for( int i = 0; i < 2; ++i )
    {
        addPart( wxString::Format( wxS( "C9%d" ), 8 + i ), wxS( "100n" ), VECTOR2I( mm( PX + 60 ), mm( PY + 5 * i ) ),
                 { { "1", pwr, "passive", { mm( -0.5 ), 0 } }, { "2", gnd, "passive", { mm( 0.5 ), 0 } } } );
    }

    json r = call( "place_decoupling", { { "ic_ref", "U98" } } );

    BOOST_CHECK_EQUAL( r["moved"].size(), 2u );
}


BOOST_AUTO_TEST_CASE( ParkedCapComesOnBoardWhenNothingCloseIsFree )
{
    noOutline();

    auto* edge = new PCB_SHAPE( m_board.get(), SHAPE_T::RECTANGLE );
    edge->SetLayer( Edge_Cuts );
    edge->SetStart( VECTOR2I( mm( PX - 10 ), mm( PY - 10 ) ) );
    edge->SetEnd( VECTOR2I( mm( PX + 30 ), mm( PY + 10 ) ) );
    m_board->Add( edge );

    NETINFO_ITEM* pwr = newNet( wxS( "+9V9" ) );
    NETINFO_ITEM* gnd = net( netWith( NET_ROLE::GROUND ) );

    // A chip big enough that no spot within 3 mm of its middle pin is clear of it
    addPart( wxS( "U98" ), wxS( "IC" ), VECTOR2I( mm( PX ), mm( PY ) ),
             { { "1", pwr, "power_in", { 0, 0 } }, { "2", gnd, "power_in", { mm( -3 ), mm( -3 ) } },
               { "3", gnd, "power_in", { mm( 3 ), mm( 3 ) } } } );
    addPart( wxS( "C98" ), wxS( "100n" ), VECTOR2I( mm( PX + 60 ), mm( PY ) ),
             { { "1", pwr, "passive", { mm( -0.5 ), 0 } }, { "2", gnd, "passive", { mm( 0.5 ), 0 } } } );

    json r = call( "place_decoupling", { { "ic_ref", "U98" } } );

    BOOST_REQUIRE_EQUAL( r["moved"].size(), 1u );
    BOOST_CHECK_GT( r["moved"][0]["distance_mm"].get<double>(), 3.0 );
}


BOOST_AUTO_TEST_CASE( DecouplingCapLeavesTheNeighbourPinsAWayOut )
{
    noOutline();

    NETINFO_ITEM* pwr = net( netWith( NET_ROLE::POWER ) );
    NETINFO_ITEM* gnd = net( netWith( NET_ROLE::GROUND ) );
    NETINFO_ITEM* a = newNet( wxS( "ESC_A" ) );
    NETINFO_ITEM* c = newNet( wxS( "ESC_B" ) );

    // A fine-pitch pin row: a cap straight in front of the supply pin covers its neighbours' exits
    addPart( wxS( "U98" ), wxS( "IC" ), VECTOR2I( mm( PX ), mm( PY ) ),
             { { "1", pwr, "power_in", { mm( -2 ), 0 } }, { "2", a, "output", { mm( -2 ), mm( -0.5 ) } },
               { "3", c, "output", { mm( -2 ), mm( 0.5 ) } }, { "4", gnd, "power_in", { mm( 2 ), 0 } } } );
    FOOTPRINT* cap = addPart( wxS( "C98" ), wxS( "100n" ), VECTOR2I( mm( PX + 20 ), mm( PY ) ),
                              { { "1", pwr, "passive", { mm( -0.5 ), 0 } }, { "2", gnd, "passive", { mm( 0.5 ), 0 } } } );

    BOOST_REQUIRE_EQUAL( call( "place_decoupling", { { "ic_ref", "U98" } } )["moved"].size(), 1u );

    for( double y : { -0.5, 0.5 } )
    {
        BOX2I way( VECTOR2I( mm( PX - 3.2 ), mm( PY + y - 0.2 ) ), VECTOR2I( mm( 0.8 ), mm( 0.4 ) ) );
        BOOST_CHECK( !way.Intersects( cap->GetBoundingBox( false ) ) );
    }
}


BOOST_AUTO_TEST_CASE( ArrangeLeavesNoOverlaps )
{
    noOutline();
    std::vector<FOOTPRINT*> fps = stack();

    json r = call( "arrange_footprints", { { "refs", { "R90", "R91", "R92", "R93" } },
                                           { "anchor", { { "x_mm", PX + 50 }, { "y_mm", PY + 20 } } },
                                           { "pitch_mm", 0.1 },
                                           { "rotation_deg", 90 } } );

    BOOST_CHECK_EQUAL( r["moved"].size(), 4u );
    BOOST_CHECK_EQUAL( r["cols"], 2 );

    for( size_t i = 0; i < fps.size(); ++i )
    {
        BOOST_CHECK_CLOSE( fps[i]->GetOrientationDegrees(), 90.0, 1e-6 );

        for( size_t j = i + 1; j < fps.size(); ++j )
            BOOST_CHECK_MESSAGE( !overlap( fps[i], fps[j] ), "overlap " << i << " " << j );
    }

    // A region too small refuses and moves nothing
    VECTOR2I before = fps[0]->GetPosition();
    BOOST_CHECK_THROW( call( "arrange_footprints", { { "refs", { "R90", "R91", "R92", "R93" } },
                                                     { "region", { { "x_mm", PX }, { "y_mm", PY + 40 }, { "w_mm", 3 },
                                                                   { "h_mm", 3 } } } } ),
                       TOOL_ERROR );
    BOOST_CHECK_EQUAL( fps[0]->GetPosition(), before );
}


BOOST_AUTO_TEST_CASE( AlignAndDistribute )
{
    noOutline();
    std::vector<FOOTPRINT*> fps = stack();

    call( "arrange_footprints", { { "refs", { "R90", "R91", "R92", "R93" } },
                                  { "anchor", { { "x_mm", PX + 50 }, { "y_mm", PY + 20 } } },
                                  { "cols", 4 } } );

    // Stagger them vertically, then align their tops
    for( int i = 1; i < 4; ++i )
        fps[i]->Move( VECTOR2I( 0, mm( i ) ) );

    call( "align_footprints", { { "refs", { "R90", "R91", "R92", "R93" } }, { "mode", "top" } } );

    for( FOOTPRINT* fp : fps )
        BOOST_CHECK_EQUAL( fp->GetBoundingBox( false ).GetTop(), fps[0]->GetBoundingBox( false ).GetTop() );

    // Squeeze one toward its neighbour, distribute restores equal gaps
    fps[1]->Move( VECTOR2I( mm( -0.3 ), 0 ) );
    call( "align_footprints", { { "refs", { "R90", "R91", "R92", "R93" } }, { "mode", "distribute" }, { "axis", "x" } } );

    int gap0 = fps[1]->GetBoundingBox( false ).GetLeft() - fps[0]->GetBoundingBox( false ).GetRight();
    int gap1 = fps[2]->GetBoundingBox( false ).GetLeft() - fps[1]->GetBoundingBox( false ).GetRight();
    BOOST_CHECK_LE( std::abs( gap0 - gap1 ), 2 );

    BOOST_CHECK_THROW( call( "align_footprints", { { "refs", { "R90", "R91" } }, { "mode", "center" } } ), TOOL_ERROR );
}


BOOST_AUTO_TEST_CASE( ManualRejectRestores )
{
    noOutline();
    std::vector<FOOTPRINT*> fps = stack();
    icAndCap( 20 );
    VECTOR2I stacked = fps[0]->GetPosition();
    VECTOR2I capAt = m_cap->GetPosition();

    m_session.proposal = &m_proposal;
    call( "arrange_footprints", { { "refs", { "R90", "R91", "R92", "R93" } },
                                  { "anchor", { { "x_mm", PX + 50 }, { "y_mm", PY + 20 } } } } );
    call( "place_decoupling", { { "ic_ref", "U98" } } );
    BOOST_CHECK( m_cap->GetPosition() != capAt );

    rejectAll();

    for( FOOTPRINT* fp : fps )
        BOOST_CHECK_EQUAL( fp->GetPosition(), stacked );

    BOOST_CHECK_EQUAL( m_cap->GetPosition(), capAt );
}


BOOST_AUTO_TEST_CASE( PlacementReportFlagsProblems )
{
    std::vector<FOOTPRINT*> fps = stack();
    icAndCap( 20 );

    // A track of another net across R93's pad 1
    VECTOR2I pad = fps[3]->FindPadByNumber( wxS( "1" ) )->GetPosition();
    draw( wxS( "PLACE_B0" ), { pad - VECTOR2I( 0, mm( 1 ) ), pad + VECTOR2I( 0, mm( 1 ) ) }, 0.2 );

    json r = call( "placement_report", json::object() );

    auto has = [&]( const char* aList, const std::string& aRef )
    {
        for( const json& e : r[aList] )
        {
            if( ( e.contains( "refs" ) && ( e["refs"][0] == aRef || e["refs"][1] == aRef ) )
                || ( e.contains( "ref" ) && e["ref"] == aRef ) || ( e.contains( "pad" ) && e["pad"] == aRef ) )
                return true;
        }

        return false;
    };

    BOOST_CHECK( has( "off_board", "U98" ) );
    BOOST_CHECK( has( "overlapping", "R90" ) );
    BOOST_CHECK( has( "far_decoupling", "C98" ) );
    BOOST_CHECK( has( "uncovered_supply_pins", "U98" ) );
    BOOST_CHECK( has( "pads_over_tracks", "R93.1" ) );
    BOOST_CHECK( r["overlapping"][0].contains( "at" ) );
}


BOOST_AUTO_TEST_CASE( PlacementReportFlagsConnectorFacingInward )
{
    // A 40x20 mm board with a right-angle connector near its left edge: signal pads at the
    // rear (+x), body reaching forward (-x), so the plug opening faces left, out of the board
    noOutline();

    PCB_SHAPE* edge = new PCB_SHAPE( m_board.get(), SHAPE_T::RECTANGLE );
    edge->SetLayer( Edge_Cuts );
    edge->SetStart( VECTOR2I( mm( PX ), mm( PY ) ) );
    edge->SetEnd( VECTOR2I( mm( PX + 40 ), mm( PY + 20 ) ) );
    m_board->Add( edge );

    NETINFO_ITEM* a = newNet( wxS( "FACE_A" ) );
    NETINFO_ITEM* b = newNet( wxS( "FACE_B" ) );
    FOOTPRINT*    j = addPart( wxS( "J97" ), wxS( "USB" ), VECTOR2I( mm( PX + 4 ), mm( PY + 10 ) ),
                               { { "1", a, "passive", { mm( 2.5 ), mm( -1 ) } },
                                 { "2", b, "passive", { mm( 2.5 ), mm( 1 ) } } } );

    PCB_SHAPE* body = new PCB_SHAPE( j, SHAPE_T::RECTANGLE );
    body->SetLayer( F_Fab );
    body->SetStart( j->GetPosition() + VECTOR2I( mm( -4 ), mm( -4 ) ) );
    body->SetEnd( j->GetPosition() + VECTOR2I( mm( 3 ), mm( 4 ) ) );
    j->Add( body );

    auto entry = [&]() -> json
    {
        json r = call( "placement_report", json::object() );

        for( const json& e : r["connector_facing_inward"] )
        {
            if( e["ref"] == "J97" )
                return e;
        }

        return nullptr;
    };

    BOOST_CHECK( entry().is_null() );

    // Turned round, the opening faces into the board; a half turn fixes it
    j->SetOrientationDegrees( 180 );
    json e = entry();
    BOOST_REQUIRE( !e.is_null() );
    BOOST_CHECK_EQUAL( e["opening"], "right" );
    BOOST_CHECK_EQUAL( e["edge"], "left" );
    BOOST_CHECK_CLOSE( e["rotation_deg"].get<double>(), 0.0, 1e-6 );
}


BOOST_AUTO_TEST_CASE( MoveRefusesOverlapUnlessAllowed )
{
    noOutline();
    std::vector<FOOTPRINT*> fps = stack();
    json                    clear = { { "ref", "R90" }, { "x_mm", PX + 60 }, { "y_mm", PY } };

    // A clear spot moves; then R91 onto R90 is refused, names R90 and offers a free spot
    call( "move_footprint", clear );
    BOOST_CHECK_EQUAL( fps[0]->GetPosition(), VECTOR2I( mm( PX + 60 ), mm( PY ) ) );

    VECTOR2I    before = fps[1]->GetPosition();
    json        onto = { { "ref", "R91" }, { "x_mm", PX + 60.5 }, { "y_mm", PY } };
    std::string why = refusal( "move_footprint", onto );

    BOOST_CHECK_MESSAGE( why.find( "R90" ) != std::string::npos, why );
    BOOST_CHECK_MESSAGE( why.find( "nearest free position" ) != std::string::npos, why );
    BOOST_CHECK_EQUAL( fps[1]->GetPosition(), before );

    // The override moves it anyway, and the report then finds the overlap
    onto["allow_overlap"] = true;
    call( "move_footprint", onto );
    BOOST_CHECK_EQUAL( fps[1]->GetPosition(), VECTOR2I( mm( PX + 60.5 ), mm( PY ) ) );

    json report = call( "placement_report", json::object() );
    bool found = false;

    for( const json& e : report["overlapping"] )
        found |= e["refs"] == json::array( { "R90", "R91" } ) || e["refs"] == json::array( { "R91", "R90" } );

    BOOST_CHECK( found );
}


BOOST_AUTO_TEST_CASE( MovesInOneCallAreCheckedTogether )
{
    noOutline();
    std::vector<FOOTPRINT*> fps = stack();

    call( "move_footprint", { { "ref", "R90" }, { "x_mm", PX + 60 }, { "y_mm", PY } } );
    call( "move_footprint", { { "ref", "R91" }, { "x_mm", PX + 70 }, { "y_mm", PY } } );

    // Swapping the two one by one is refused; together each lands where the other left
    json swap = { { "moves", { { { "ref", "R90" }, { "x_mm", PX + 70 }, { "y_mm", PY } },
                               { { "ref", "R91" }, { "x_mm", PX + 60 }, { "y_mm", PY } } } } };

    refusal( "move_footprint", swap["moves"][0] );
    json r = call( "move_footprint", swap );

    BOOST_CHECK_EQUAL( r["moved"].size(), 2u );
    BOOST_CHECK_EQUAL( fps[0]->GetPosition(), VECTOR2I( mm( PX + 70 ), mm( PY ) ) );
    BOOST_CHECK_EQUAL( fps[1]->GetPosition(), VECTOR2I( mm( PX + 60 ), mm( PY ) ) );
}


BOOST_AUTO_TEST_CASE( MoveOffBoardIsRefused )
{
    std::vector<FOOTPRINT*> fps = stack();
    std::string             why = refusal( "move_footprint", { { "ref", "R90" }, { "x_mm", PX + 60 }, { "y_mm", PY } } );

    BOOST_CHECK_MESSAGE( why.find( "board outline" ) != std::string::npos, why );

    // Arranging off the board is refused too, and nothing moves
    VECTOR2I before = fps[0]->GetPosition();
    why = refusal( "arrange_footprints", { { "refs", { "R90", "R91" } }, { "anchor", { { "x_mm", PX + 60 }, { "y_mm", PY } } } } );

    BOOST_CHECK_MESSAGE( why.find( "board outline" ) != std::string::npos, why );
    BOOST_CHECK_EQUAL( fps[0]->GetPosition(), before );
}


BOOST_AUTO_TEST_CASE( ReviewDesignFindsFarCap )
{
    icAndCap( 20 );

    json r = call( "review_design", { { "nets", { netWith( NET_ROLE::POWER ).ToStdString() } }, { "rules", { "PWR-020" } } } );

    bool found = false;

    for( const json& f : r["findings"]["must"] )
    {
        BOOST_CHECK_EQUAL( f["rule"], "PWR-020" );
        BOOST_CHECK( f.contains( "guideline" ) && f.contains( "at" ) );

        for( const json& id : f["items"] )
            found |= id == m_ic->m_Uuid.AsStdString();
    }

    BOOST_CHECK( found );
    BOOST_CHECK( r["findings"]["should"].empty() );
    BOOST_CHECK_THROW( call( "review_design", { { "rules", { "XXX-999" } } } ), TOOL_ERROR );
}


BOOST_AUTO_TEST_CASE( DecouplingLoopGrowsWithDistance )
{
    icAndCap( 20 );

    // The board has caps of its own, so look up ours
    auto find = [&]( const json& aList ) -> const json*
    {
        for( const json& e : aList )
        {
            if( e["ref"] == "C98" )
                return &e;
        }

        return nullptr;
    };

    json far = call( "decoupling_loops", json::object() );

    BOOST_REQUIRE( find( far["caps"] ) );
    BOOST_CHECK( find( far["above_max"] ) );

    double farNh = ( *find( far["caps"] ) )["loop_nh"];

    m_cap->SetPosition( VECTOR2I( mm( PX + 2 ), mm( PY ) ) );

    json near = call( "decoupling_loops", json::object() );

    BOOST_REQUIRE( find( near["caps"] ) );
    BOOST_CHECK_LT( ( *find( near["caps"] ) )["loop_nh"].get<double>(), farNh / 4 );
    BOOST_CHECK( !find( near["above_max"] ) );
    BOOST_CHECK_THROW( call( "decoupling_loops", { { "max_nh", 0 } } ), TOOL_ERROR );
}


BOOST_AUTO_TEST_SUITE_END()
