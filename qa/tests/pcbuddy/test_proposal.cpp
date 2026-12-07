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

#include "akira_fixture.h"

#include <footprint.h>
#include <pcb_track.h>

#include <pcbuddy/core/proposal.h>


namespace
{

struct PROPOSAL_FIXTURE : AKIRA_BOARD
{
    PROPOSAL_FIXTURE() :
            m_proposal( { [this]( const KIID& aId ) -> EDA_ITEM* { return m_board->ResolveItem( aId, true ); },
                          []( EDA_ITEM* aLive, EDA_ITEM* aImage )
                          {
                              static_cast<BOARD_ITEM*>( aLive )->SwapItemData( static_cast<BOARD_ITEM*>( aImage ) );
                          } } )
    {
    }

    FOOTPRINT& part( const wxString& aRef )
    {
        FOOTPRINT* fp = m_board->FindFootprintByReference( aRef );
        BOOST_REQUIRE_MESSAGE( fp, "No footprint " << aRef );
        return *fp;
    }

    /// Move a footprint the way the agent does: recorded first, then applied.
    void agentMoves( FOOTPRINT& aFp, const VECTOR2I& aBy )
    {
        m_proposal.Record( &aFp, CHT_MODIFY, aFp.GetReference() );
        userMoves( aFp, aBy );
    }

    void userMoves( FOOTPRINT& aFp, const VECTOR2I& aBy )
    {
        BOARD_COMMIT commit( &m_toolMgr, true, false );
        commit.Modify( &aFp );
        aFp.Move( aBy );
        commit.Push( wxS( "PCBuddy test move" ), SKIP_UNDO );
    }

    PROPOSAL m_proposal;
};

const VECTOR2I BY( 2000000, 3000000 );

} // namespace


BOOST_FIXTURE_TEST_SUITE( Proposal, PROPOSAL_FIXTURE )


BOOST_AUTO_TEST_CASE( RejectRestoresOnlyProposalItems )
{
    FOOTPRINT& j2 = part( wxS( "J2" ) );
    FOOTPRINT& j3 = part( wxS( "J3" ) );
    FOOTPRINT& u1 = part( wxS( "U1" ) );
    VECTOR2I   j2At = j2.GetPosition(), j3At = j3.GetPosition(), u1At = u1.GetPosition();

    agentMoves( j2, BY );
    agentMoves( j3, BY );
    userMoves( u1, BY );

    BOARD_COMMIT commit( &m_toolMgr, true, false );
    m_proposal.RejectAll( commit );
    commit.Push( wxS( "Reject" ), SKIP_UNDO );

    BOOST_CHECK_EQUAL( j2.GetPosition(), j2At );
    BOOST_CHECK_EQUAL( j3.GetPosition(), j3At );
    BOOST_CHECK_EQUAL( u1.GetPosition(), u1At + BY );
}


// A router shove changes another net's track before PCBuddy can record it; the commit's copy is the original
BOOST_AUTO_TEST_CASE( RecordAfterChangeUsesStagedCopy )
{
    FOOTPRINT& u1 = part( wxS( "U1" ) );
    VECTOR2I   u1At = u1.GetPosition();

    BOARD_COMMIT commit( &m_toolMgr, true, false );
    commit.Modify( &u1 );
    u1.Move( BY );
    BOOST_REQUIRE( commit.StagedCopy( &u1 ) );
    m_proposal.Record( &u1, CHT_MODIFY, wxS( "shoved" ), commit.StagedCopy( &u1 ) );
    commit.Push( wxS( "PCBuddy test shove" ), SKIP_UNDO );

    BOARD_COMMIT reject( &m_toolMgr, true, false );
    m_proposal.RejectAll( reject );
    reject.Push( wxS( "Reject" ), SKIP_UNDO );

    BOOST_CHECK_EQUAL( u1.GetPosition(), u1At );
}


BOOST_AUTO_TEST_CASE( UserEditOnProposalItemReleasesIt )
{
    FOOTPRINT& j2 = part( wxS( "J2" ) );
    FOOTPRINT& j3 = part( wxS( "J3" ) );
    VECTOR2I   j2At = j2.GetPosition(), j3At = j3.GetPosition();

    agentMoves( j2, BY );
    agentMoves( j3, BY );
    userMoves( j2, BY );
    m_proposal.Release( j2.m_Uuid );

    BOARD_COMMIT commit( &m_toolMgr, true, false );
    m_proposal.RejectAll( commit );
    commit.Push( wxS( "Reject" ), SKIP_UNDO );

    BOOST_CHECK_EQUAL( j2.GetPosition(), j2At + BY + BY );
    BOOST_CHECK_EQUAL( j3.GetPosition(), j3At );
}


BOOST_AUTO_TEST_CASE( RejectOneLeavesRest )
{
    FOOTPRINT& j2 = part( wxS( "J2" ) );
    FOOTPRINT& j3 = part( wxS( "J3" ) );
    VECTOR2I   j2At = j2.GetPosition(), j3At = j3.GetPosition();

    agentMoves( j2, BY );
    agentMoves( j3, BY );

    BOARD_COMMIT commit( &m_toolMgr, true, false );
    m_proposal.RejectOne( j2.m_Uuid, commit );
    commit.Push( wxS( "Reject one" ), SKIP_UNDO );

    BOOST_CHECK_EQUAL( j2.GetPosition(), j2At );
    BOOST_CHECK_EQUAL( j3.GetPosition(), j3At + BY );
    BOOST_CHECK_EQUAL( m_proposal.Changes().size(), 1u );
}


/// The editor's undo list needs a frame, so headless this checks the commit: one commit holds
/// every change, as a modify of each item with its original state, and the items stay as moved.
BOOST_AUTO_TEST_CASE( AcceptAllStagesOneCommit )
{
    FOOTPRINT& j2 = part( wxS( "J2" ) );
    FOOTPRINT& j3 = part( wxS( "J3" ) );
    VECTOR2I   j2At = j2.GetPosition(), j3At = j3.GetPosition();

    agentMoves( j2, BY );
    agentMoves( j3, BY );

    BOARD_COMMIT commit( &m_toolMgr, true, false );
    m_proposal.AcceptAll( commit );

    BOOST_CHECK_EQUAL( commit.GetStatus( &j2 ), CHT_MODIFY );
    BOOST_CHECK_EQUAL( commit.GetStatus( &j3 ), CHT_MODIFY );
    BOOST_CHECK( m_proposal.Changes().empty() );

    commit.Push( wxS( "Accept" ), SKIP_UNDO );

    BOOST_CHECK_EQUAL( j2.GetPosition(), j2At + BY );
    BOOST_CHECK_EQUAL( j3.GetPosition(), j3At + BY );
}


BOOST_AUTO_TEST_CASE( RejectRemovedTrackRestoresIt )
{
    PCB_TRACK* track = nullptr;

    for( PCB_TRACK* t : m_board->Tracks() )
    {
        if( t->Type() == PCB_TRACE_T )
        {
            track = t;
            break;
        }
    }

    BOOST_REQUIRE( track );

    KIID     id = track->m_Uuid;
    VECTOR2I start = track->GetStart(), end = track->GetEnd();
    int      width = track->GetWidth();

    m_proposal.Record( track, CHT_REMOVE, wxS( "delete" ) );

    {
        BOARD_COMMIT commit( &m_toolMgr, true, false );
        commit.Remove( track );
        commit.Push( wxS( "Agent delete" ), SKIP_UNDO );
    }

    BOOST_REQUIRE( !m_board->ResolveItem( id, true ) );

    BOARD_COMMIT commit( &m_toolMgr, true, false );
    m_proposal.RejectAll( commit );
    commit.Push( wxS( "Reject" ), SKIP_UNDO );

    auto* back = dynamic_cast<PCB_TRACK*>( m_board->ResolveItem( id, true ) );

    BOOST_REQUIRE( back );
    BOOST_CHECK_EQUAL( back->GetStart(), start );
    BOOST_CHECK_EQUAL( back->GetEnd(), end );
    BOOST_CHECK_EQUAL( back->GetWidth(), width );
}


BOOST_AUTO_TEST_SUITE_END()
