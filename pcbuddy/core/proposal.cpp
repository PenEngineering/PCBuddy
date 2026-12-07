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

#include <pcbuddy/core/proposal.h>

#include <eda_item.h>

#include <algorithm>


void SETTINGS_CHECKPOINT::Record( const std::string& aKey, const wxString& aLabel, std::function<void()> aRestore )
{
    auto found = std::find_if( m_changes.begin(), m_changes.end(),
                               [&]( const SETTINGS_CHANGE& c ) { return c.key == aKey; } );

    if( found != m_changes.end() )
        found->label = aLabel;
    else
        m_changes.push_back( { KIID(), aKey, aLabel, std::move( aRestore ) } );
}


void SETTINGS_CHECKPOINT::Release( const KIID& aId )
{
    std::erase_if( m_changes, [&]( const SETTINGS_CHANGE& c ) { return c.id == aId; } );
}


void SETTINGS_CHECKPOINT::RestoreOne( const KIID& aId )
{
    auto found = std::find_if( m_changes.begin(), m_changes.end(),
                               [&]( const SETTINGS_CHANGE& c ) { return c.id == aId; } );

    if( found == m_changes.end() )
        return;

    found->restore();
    m_changes.erase( found );
}


int SETTINGS_CHECKPOINT::RestoreAll()
{
    int count = static_cast<int>( m_changes.size() );

    // Newest first: a pattern assigned to a new class goes before the class does
    for( auto it = m_changes.rbegin(); it != m_changes.rend(); ++it )
        it->restore();

    m_changes.clear();
    return count;
}


void PROPOSAL::Record( EDA_ITEM* aItem, CHANGE_TYPE aType, const wxString& aLabel, const EDA_ITEM* aBefore )
{
    aType = static_cast<CHANGE_TYPE>( aType & CHT_TYPE );

    auto found = std::find_if( m_changes.begin(), m_changes.end(),
                               [&]( const PROPOSED_CHANGE& c ) { return c.id == aItem->m_Uuid; } );

    if( found != m_changes.end() )
    {
        // Added then removed leaves nothing; modified then removed is a removal of the original
        if( aType == CHT_REMOVE && found->type == CHT_ADD )
            m_changes.erase( found );
        else if( aType == CHT_REMOVE )
            found->type = CHT_REMOVE;

        return;
    }

    m_changes.push_back( { aItem->m_Uuid, aType,
                           aType == CHT_ADD ? nullptr : std::unique_ptr<EDA_ITEM>( ( aBefore ? aBefore : aItem )->Clone() ),
                           aLabel } );
}


bool PROPOSAL::Contains( const KIID& aId ) const
{
    return std::any_of( m_changes.begin(), m_changes.end(),
                        [&]( const PROPOSED_CHANGE& c ) { return c.id == aId; } );
}


std::vector<std::pair<std::string, std::string>> PROPOSAL::Summary() const
{
    std::vector<std::pair<std::string, std::string>> list;

    for( const PROPOSED_CHANGE& c : m_changes )
    {
        const char* verb = c.type == CHT_ADD ? "Added" : c.type == CHT_REMOVE ? "Removed" : "Changed";
        list.emplace_back( c.id.AsStdString(), std::string( verb ) + " " + std::string( c.label.utf8_string() ) );
    }

    for( const SETTINGS_CHANGE& c : m_settings.Changes() )
        list.emplace_back( c.id.AsStdString(), c.label.utf8_string() );

    return list;
}


void PROPOSAL::Release( const KIID& aId )
{
    std::erase_if( m_changes, [&]( const PROPOSED_CHANGE& c ) { return c.id == aId; } );
    m_settings.Release( aId );
}


void PROPOSAL::Drop( const KIID& aId )
{
    Release( aId );
}


void PROPOSAL::reject( PROPOSED_CHANGE& aChange, COMMIT& aCommit )
{
    EDA_ITEM* live = m_model.resolve( aChange.id );

    switch( aChange.type )
    {
    case CHT_ADD:
        if( live )
            aCommit.Remove( live );

        break;

    case CHT_REMOVE:
        // The item is gone; the saved copy goes back with the same id
        if( !live )
            aCommit.Add( aChange.before.release() );

        break;

    default:
        if( live )
        {
            aCommit.Modify( live );
            m_model.swap( live, aChange.before.get() );

            // After the swap the image holds the agent's state, and the board's connectivity may
            // still point into it until the caller pushes the commit
            m_spent.push_back( std::move( aChange.before ) );
        }

        break;
    }
}


void PROPOSAL::RejectAll( COMMIT& aCommit )
{
    for( PROPOSED_CHANGE& change : m_changes )
        reject( change, aCommit );

    m_changes.clear();
    m_settings.RestoreAll();
}


void PROPOSAL::RejectOne( const KIID& aId, COMMIT& aCommit )
{
    auto found = std::find_if( m_changes.begin(), m_changes.end(),
                               [&]( const PROPOSED_CHANGE& c ) { return c.id == aId; } );

    if( found == m_changes.end() )
    {
        m_settings.RestoreOne( aId );
        return;
    }

    reject( *found, aCommit );
    m_changes.erase( found );
}


void PROPOSAL::AcceptAll( COMMIT& aCommit )
{
    for( PROPOSED_CHANGE& change : m_changes )
    {
        EDA_ITEM* live = m_model.resolve( change.id );

        switch( change.type )
        {
        case CHT_ADD:
            if( live )
                aCommit.Added( live );

            break;

        case CHT_REMOVE: aCommit.Removed( change.before.release() ); break;

        default:
            if( live )
                aCommit.Modified( live, change.before.release() );

            break;
        }
    }

    m_changes.clear();
    m_settings.Clear();
}
