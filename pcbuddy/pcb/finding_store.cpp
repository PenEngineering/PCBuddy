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


#include <pcbuddy/pcb/finding_store.h>

#include <board.h>
#include <footprint.h>
#include <pcb_track.h>
#include <zone.h>

#include <algorithm>


std::string FindingId( const std::string& aRule, std::vector<KIID> aItems )
{
    std::vector<std::string> ids;

    for( const KIID& id : aItems )
        ids.push_back( id.AsStdString() );

    std::sort( ids.begin(), ids.end() );

    std::string out = aRule;

    for( const std::string& id : ids )
        out += ":" + id;

    return out;
}


bool FillsStale( const BOARD& aBoard, const std::vector<BOARD_ITEM*>& aItems )
{
    for( const ZONE* zone : aBoard.Zones() )
    {
        if( zone->GetIsRuleArea() )
            continue;

        if( !zone->IsFilled() || zone->NeedRefill() )
            return true;

        for( BOARD_ITEM* item : aItems )
        {
            auto* connected = dynamic_cast<BOARD_CONNECTED_ITEM*>( item );

            if( !connected || connected->GetNetCode() == zone->GetNetCode() )
                continue;

            for( PCB_LAYER_ID layer : zone->GetLayerSet() )
            {
                if( !item->IsOnLayer( layer ) || !zone->HasFilledPolysForLayer( layer ) )
                    continue;

                if( zone->GetFilledPolysList( layer )->Collide( item->GetEffectiveShape( layer ).get(), 0 ) )
                    return true;
            }
        }
    }

    return false;
}


void FINDING_STORE::Acknowledge( const std::string& aId, const wxString& aReason, const std::vector<KIID>& aItems )
{
    m_acks[aId] = { aReason, aItems };
}


void FINDING_STORE::ForgetItems( const std::vector<KIID>& aItems )
{
    for( auto it = m_acks.begin(); it != m_acks.end(); )
    {
        bool named = std::any_of( it->second.items.begin(), it->second.items.end(),
                                  [&]( const KIID& aId )
                                  {
                                      return std::find( aItems.begin(), aItems.end(), aId ) != aItems.end();
                                  } );

        it = named ? m_acks.erase( it ) : std::next( it );
    }
}


const wxString* FINDING_STORE::AckReason( const std::string& aId ) const
{
    auto it = m_acks.find( aId );
    return it == m_acks.end() ? nullptr : &it->second.reason;
}
