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
#include <pad.h>
#include <pcb_track.h>

#include <pcbuddy/core/proposal.h>
#include <pcbuddy/pcb/pcb_review.h>


namespace
{

struct REVIEW_FIXTURE : AKIRA_BOARD
{
    REVIEW_FIXTURE() :
            m_proposal( { [this]( const KIID& aId ) -> EDA_ITEM* { return m_board->ResolveItem( aId, true ); },
                          []( EDA_ITEM* aLive, EDA_ITEM* aImage )
                          {
                              static_cast<BOARD_ITEM*>( aLive )->SwapItemData( static_cast<BOARD_ITEM*>( aImage ) );
                          } } ),
            m_review( *m_board, [this]() { return std::make_unique<BOARD_COMMIT>( &m_toolMgr, true, false ); },
                      { [this]() { return m_stack.size(); }, [this]( size_t i ) { return m_stack[i]; },
                        [this]() { m_stack.pop_back(); } } )
    {
    }

    FOOTPRINT& part( const wxString& aRef )
    {
        FOOTPRINT* fp = m_board->FindFootprintByReference( aRef );
        BOOST_REQUIRE( fp );
        return *fp;
    }

    PROPOSAL                 m_proposal;
    std::vector<std::string> m_stack;
    PCB_REVIEW               m_review;
};

} // namespace


BOOST_FIXTURE_TEST_SUITE( PcbReview, REVIEW_FIXTURE )


BOOST_AUTO_TEST_CASE( HandEditOnProposalItemReleases )
{
    FOOTPRINT& j2 = part( wxS( "J2" ) );

    m_proposal.Record( &j2, CHT_MODIFY, wxS( "J2" ) );
    m_review.Begin( m_proposal );
    m_review.OnBoardItemChanged( *m_board, &j2 );

    BOOST_CHECK( !m_proposal.Contains( j2.m_Uuid ) );
    BOOST_CHECK_EQUAL( m_review.TakeNotes().size(), 1u );
}


BOOST_AUTO_TEST_CASE( CompositeUpdateFromACommitReleases )
{
    FOOTPRINT& j2 = part( wxS( "J2" ) );

    m_proposal.Record( &j2, CHT_MODIFY, wxS( "J2" ) );
    m_review.Begin( m_proposal );

    std::vector<BOARD_ITEM*> none, changed = { &j2 };
    m_review.OnBoardCompositeUpdate( *m_board, none, none, changed );

    BOOST_CHECK( !m_proposal.Contains( j2.m_Uuid ) );
}


BOOST_AUTO_TEST_CASE( AgentsOwnEditsAreIgnored )
{
    FOOTPRINT& j2 = part( wxS( "J2" ) );

    m_proposal.Record( &j2, CHT_MODIFY, wxS( "J2" ) );
    m_review.Begin( m_proposal );
    m_review.SetAgentEditing( true );
    m_review.OnBoardItemChanged( *m_board, &j2 );
    m_review.SetAgentEditing( false );

    BOOST_CHECK( m_proposal.Contains( j2.m_Uuid ) );
}


BOOST_AUTO_TEST_CASE( UnrelatedEditIgnored )
{
    FOOTPRINT& j2 = part( wxS( "J2" ) );
    FOOTPRINT& u1 = part( wxS( "U1" ) );

    m_proposal.Record( &j2, CHT_MODIFY, wxS( "J2" ) );
    m_review.Begin( m_proposal );
    m_review.OnBoardItemChanged( *m_board, &u1 );

    BOOST_CHECK( m_proposal.Contains( j2.m_Uuid ) );
    BOOST_CHECK( m_review.TakeNotes().empty() );
}


BOOST_AUTO_TEST_CASE( DeleteDependencyDrops )
{
    FOOTPRINT& j2 = part( wxS( "J2" ) );
    PCB_TRACK* track = nullptr;

    for( PAD* pad : j2.Pads() )
    {
        for( PCB_TRACK* t : m_board->Tracks() )
        {
            if( pad->GetNetCode() > 0 && t->Type() == PCB_TRACE_T && t->GetNetCode() == pad->GetNetCode() )
            {
                track = t;
                break;
            }
        }

        if( track )
            break;
    }

    BOOST_REQUIRE( track );
    m_proposal.Record( track, CHT_MODIFY, wxS( "track" ) );
    m_review.Begin( m_proposal );
    m_review.OnBoardItemRemoved( *m_board, &j2 );

    BOOST_CHECK( !m_proposal.Contains( track->m_Uuid ) );
    BOOST_CHECK_EQUAL( m_review.TakeNotes().size(), 1u );
}


BOOST_AUTO_TEST_CASE( StepCyclesAndFocuses )
{
    std::vector<KIID> focused;
    PCB_REVIEW review( *m_board, nullptr, {}, [&]( const KIID& aId ) { focused.push_back( aId ); } );

    FOOTPRINT& j2 = part( wxS( "J2" ) );
    FOOTPRINT& j3 = part( wxS( "J3" ) );

    m_proposal.Record( &j2, CHT_MODIFY, wxS( "J2" ) );
    m_proposal.Record( &j3, CHT_MODIFY, wxS( "J3" ) );
    review.Begin( m_proposal );
    review.Step( 1 );
    review.Step( 1 );
    review.Step( 1 );

    BOOST_REQUIRE_EQUAL( focused.size(), 3u );
    BOOST_CHECK( focused[0] == j2.m_Uuid );
    BOOST_CHECK( focused[1] == j3.m_Uuid );
    BOOST_CHECK( focused[2] == j2.m_Uuid );
}


BOOST_AUTO_TEST_CASE( RejectRestoresAndEndsReview )
{
    FOOTPRINT& j2 = part( wxS( "J2" ) );
    VECTOR2I   at = j2.GetPosition();

    m_proposal.Record( &j2, CHT_MODIFY, wxS( "J2" ) );
    j2.Move( VECTOR2I( 1000000, 0 ) );
    m_review.Begin( m_proposal );
    m_review.Reject();

    BOOST_CHECK_EQUAL( j2.GetPosition(), at );
    BOOST_CHECK( !m_review.Active() );
}


BOOST_AUTO_TEST_CASE( RevertRunStopsAtMarker )
{
    m_stack = { "user edit" };
    m_review.BeginRun( 1 );
    m_stack.push_back( "PCBuddy run 1: move J2" );
    m_stack.push_back( "PCBuddy run 1: draw track" );

    PCB_REVIEW::REVERT_RESULT r = m_review.RevertRun( false );

    BOOST_CHECK( !r.needsConfirm );
    BOOST_CHECK_EQUAL( r.undone, 2 );
    BOOST_CHECK_EQUAL( m_stack.size(), 1u );
}


BOOST_AUTO_TEST_CASE( RevertWithoutARunDoesNothing )
{
    m_stack.push_back( "Move U1" );
    m_stack.push_back( "Move U2" );

    PCB_REVIEW::REVERT_RESULT r = m_review.RevertRun( true );

    BOOST_CHECK_EQUAL( r.undone, 0 );
    BOOST_CHECK_EQUAL( m_stack.size(), 2u );
}


BOOST_AUTO_TEST_CASE( RevertRunWarnsOnUserEntries )
{
    m_review.BeginRun( 1 );
    m_stack.push_back( "PCBuddy run 1: move J2" );
    m_stack.push_back( "Move U1" );

    PCB_REVIEW::REVERT_RESULT r = m_review.RevertRun( false );

    BOOST_CHECK( r.needsConfirm );
    BOOST_CHECK_EQUAL( r.undone, 0 );
    BOOST_CHECK_EQUAL( m_stack.size(), 2u );

    r = m_review.RevertRun( true );
    BOOST_CHECK_EQUAL( r.undone, 2 );
}


BOOST_AUTO_TEST_CASE( RecordStagedMakesRoutedCopperRejectable )
{
    size_t tracks = m_board->Tracks().size();

    auto* added = new PCB_TRACK( m_board.get() );
    added->SetStart( VECTOR2I( 360000000, 300000000 ) );
    added->SetEnd( VECTOR2I( 370000000, 300000000 ) );
    added->SetLayer( F_Cu );

    PCB_TRACK* doomed = *m_board->Tracks().begin();
    KIID       doomedId = doomed->m_Uuid;

    m_review.Begin( m_proposal );

    BOARD_COMMIT commit( &m_toolMgr, true, false );

    commit.Add( added );
    commit.Remove( doomed );
    m_review.RecordStaged( commit );
    m_review.SetAgentEditing( true );
    commit.Push( wxS( "PCBuddy test" ), SKIP_UNDO );
    m_review.SetAgentEditing( false );

    BOOST_CHECK( m_proposal.Contains( added->m_Uuid ) );
    BOOST_CHECK( m_proposal.Contains( doomedId ) );
    BOOST_CHECK_EQUAL( m_board->Tracks().size(), tracks );

    m_review.Reject();

    BOOST_CHECK_EQUAL( m_board->Tracks().size(), tracks );
    BOOST_CHECK( m_board->ResolveItem( doomedId, true ) != nullptr );
}


BOOST_AUTO_TEST_SUITE_END()
