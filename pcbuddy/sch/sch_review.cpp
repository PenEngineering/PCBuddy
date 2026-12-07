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


#include <pcbuddy/sch/sch_review.h>

#include <commit.h>
#include <sch_item.h>

#include <pcbuddy/core/proposal.h>


SCH_REVIEW::SCH_REVIEW( SCHEMATIC& aSchematic, COMMIT_MAKER aMakeCommit ) :
        m_schematic( aSchematic ),
        m_makeCommit( std::move( aMakeCommit ) )
{
    m_schematic.AddListener( this );
}


SCH_REVIEW::~SCH_REVIEW()
{
    m_schematic.RemoveListener( this );
}


void SCH_REVIEW::Begin( PROPOSAL& aProposal )
{
    m_proposal = &aProposal;
}


void SCH_REVIEW::Accept()
{
    if( !m_proposal )
        return;

    std::unique_ptr<COMMIT> commit = m_makeCommit();
    m_proposal->AcceptAll( *commit );
    commit->Push( wxS( "PCBuddy changes" ) );
    m_proposal = nullptr;
}


void SCH_REVIEW::Reject()
{
    if( !m_proposal )
        return;

    std::unique_ptr<COMMIT> commit = m_makeCommit();

    // The removal is its own edit; it must not release the items it takes out
    m_agentEditing = true;
    m_proposal->RejectAll( *commit );
    commit->Push( wxS( "PCBuddy reject" ), 0x0001 /* SKIP_UNDO */ );
    m_agentEditing = false;
    m_proposal = nullptr;
}


void SCH_REVIEW::Keep( const KIID& aId )
{
    if( m_proposal )
        m_proposal->Release( aId );
}


void SCH_REVIEW::Undo( const KIID& aId )
{
    if( !m_proposal )
        return;

    std::unique_ptr<COMMIT> commit = m_makeCommit();

    m_agentEditing = true;
    m_proposal->RejectOne( aId, *commit );
    commit->Push( wxS( "PCBuddy reject" ), 0x0001 /* SKIP_UNDO */ );
    m_agentEditing = false;
}


std::vector<std::string> SCH_REVIEW::TakeNotes()
{
    std::vector<std::string> notes;
    notes.swap( m_notes );
    return notes;
}


void SCH_REVIEW::OnSchItemsChanged( SCHEMATIC&, std::vector<SCH_ITEM*>& aItems )
{
    if( m_agentEditing || !m_proposal )
        return;

    for( SCH_ITEM* item : aItems )
    {
        if( item && m_proposal->Contains( item->m_Uuid ) )
        {
            // The user took the item over: it keeps their edit whatever Reject does
            m_proposal->Release( item->m_Uuid );
            m_notes.push_back( "The user edited an item you added; it is theirs now and is no longer in the proposal." );
        }
    }
}


void SCH_REVIEW::OnSchItemsRemoved( SCHEMATIC&, std::vector<SCH_ITEM*>& aItems )
{
    if( m_agentEditing || !m_proposal )
        return;

    for( SCH_ITEM* item : aItems )
    {
        if( item && m_proposal->Contains( item->m_Uuid ) )
        {
            m_proposal->Release( item->m_Uuid );
            m_notes.push_back( "The user deleted an item you added; it is no longer in the proposal." );
        }
    }
}
