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

#include <pcbuddy/pcb/pcb_review.h>

#include <board_commit.h>
#include <footprint.h>
#include <pad.h>
#include <pcb_track.h>

#include <pcbuddy/core/proposal.h>

#include <set>


PCB_REVIEW::PCB_REVIEW( BOARD& aBoard, COMMIT_MAKER aMakeCommit, UNDO_ACCESS aUndo, FOCUS aFocus ) :
        m_board( aBoard ),
        m_makeCommit( std::move( aMakeCommit ) ),
        m_undo( std::move( aUndo ) ),
        m_focus( std::move( aFocus ) )
{
    m_board.AddListener( this );
}


PCB_REVIEW::~PCB_REVIEW()
{
    m_board.RemoveListener( this );
}


void PCB_REVIEW::Begin( PROPOSAL& aProposal )
{
    m_proposal = &aProposal;
    m_cursor = -1;
}


void PCB_REVIEW::end()
{
    m_proposal = nullptr;
    m_cursor = -1;
}


void PCB_REVIEW::Accept()
{
    if( !m_proposal )
        return;

    std::unique_ptr<BOARD_COMMIT> commit = m_makeCommit();
    m_proposal->AcceptAll( *commit );
    commit->Push( wxS( "PCBuddy changes" ) );
    end();
}


void PCB_REVIEW::Reject()
{
    if( !m_proposal )
        return;

    std::unique_ptr<BOARD_COMMIT> commit = m_makeCommit();

    // The restore is its own edit; it must not release the items it puts back
    m_agentEditing = true;
    m_proposal->RejectAll( *commit );
    commit->Push( wxS( "PCBuddy reject" ), SKIP_UNDO );
    m_agentEditing = false;
    end();
}


void PCB_REVIEW::Keep( const KIID& aId )
{
    if( m_proposal )
        m_proposal->Release( aId );
}


void PCB_REVIEW::Undo( const KIID& aId )
{
    if( !m_proposal )
        return;

    std::unique_ptr<BOARD_COMMIT> commit = m_makeCommit();

    m_agentEditing = true;
    m_proposal->RejectOne( aId, *commit );
    commit->Push( wxS( "PCBuddy reject" ), SKIP_UNDO );
    m_agentEditing = false;
}


void PCB_REVIEW::RecordStaged( BOARD_COMMIT& aCommit )
{
    if( !m_proposal )
        return;

    for( const auto& [item, type] : aCommit.StagedItems() )
    {
        int kind = type & CHT_TYPE;

        // A shove has already moved other nets' tracks; their staged copy is the state to restore
        if( kind == CHT_ADD || kind == CHT_REMOVE )
            m_proposal->Record( item, static_cast<CHANGE_TYPE>( kind ), wxS( "routing" ) );
        else if( kind == CHT_MODIFY && aCommit.StagedCopy( item ) )
            m_proposal->Record( item, CHT_MODIFY, wxS( "routing" ), aCommit.StagedCopy( item ) );
    }
}


void PCB_REVIEW::Step( int aDir )
{
    if( !m_proposal || m_proposal->Changes().empty() )
        return;

    int count = static_cast<int>( m_proposal->Changes().size() );

    m_cursor = ( ( m_cursor + aDir ) % count + count ) % count;

    if( m_focus )
        m_focus( m_proposal->Changes()[m_cursor].id );
}


std::vector<std::string> PCB_REVIEW::TakeNotes()
{
    std::vector<std::string> notes;
    notes.swap( m_notes );
    return notes;
}


void PCB_REVIEW::OnBoardItemChanged( BOARD&, BOARD_ITEM* aItem )
{
    if( m_agentEditing || !m_proposal || !aItem || !m_proposal->Contains( aItem->m_Uuid ) )
        return;

    // The user took the item over: it keeps their edit whatever Reject does
    m_proposal->Release( aItem->m_Uuid );
    m_notes.push_back( "The user edited an item you changed; it is theirs now and is no longer in the proposal." );
}


void PCB_REVIEW::OnBoardItemRemoved( BOARD&, BOARD_ITEM* aItem )
{
    if( m_agentEditing || !m_proposal || !aItem )
        return;

    if( m_proposal->Contains( aItem->m_Uuid ) )
    {
        m_proposal->Release( aItem->m_Uuid );
        m_notes.push_back( "The user deleted an item you changed; it is no longer in the proposal." );
        return;
    }

    if( aItem->Type() != PCB_FOOTPRINT_T )
        return;

    // A footprint the proposal's copper was routed to is gone: restoring that copper would
    // reconnect nothing, so it is dropped from the proposal and left as it is
    std::set<int> nets;

    for( PAD* pad : static_cast<FOOTPRINT*>( aItem )->Pads() )
        nets.insert( pad->GetNetCode() );

    std::vector<KIID> doomed;

    for( const PROPOSED_CHANGE& change : m_proposal->Changes() )
    {
        BOARD_ITEM* live = m_board.ResolveItem( change.id, true );
        auto*       track = dynamic_cast<PCB_TRACK*>( live );

        if( track && nets.count( track->GetNetCode() ) )
            doomed.push_back( change.id );
    }

    for( const KIID& id : doomed )
        m_proposal->Drop( id );

    if( !doomed.empty() )
    {
        m_notes.push_back( "The user deleted a footprint your routing was attached to; " + std::to_string( doomed.size() )
                           + " of your tracks are no longer in the proposal." );
    }
}


void PCB_REVIEW::OnBoardCompositeUpdate( BOARD& aBoard, std::vector<BOARD_ITEM*>&, std::vector<BOARD_ITEM*>& aRemoved,
                                         std::vector<BOARD_ITEM*>& aChanged )
{
    for( BOARD_ITEM* item : aChanged )
        OnBoardItemChanged( aBoard, item );

    for( BOARD_ITEM* item : aRemoved )
        OnBoardItemRemoved( aBoard, item );
}


void PCB_REVIEW::BeginRun( int aRun )
{
    m_run = aRun;
    m_markerDepth = m_undo.depth();
    m_runStarted = true;
}


PCB_REVIEW::REVERT_RESULT PCB_REVIEW::RevertRun( bool aForce )
{
    REVERT_RESULT result;
    size_t        depth = m_undo.depth();

    if( !m_runStarted || depth <= m_markerDepth )
        return result;

    if( !aForce )
    {
        for( size_t i = m_markerDepth; i < depth; ++i )
        {
            if( m_undo.label( i ).rfind( PCBUDDY_RUN_PREFIX, 0 ) != 0 )
            {
                result.needsConfirm = true;
                return result;
            }
        }
    }

    while( m_undo.depth() > m_markerDepth )
    {
        m_undo.undoOne();
        ++result.undone;
    }

    return result;
}
