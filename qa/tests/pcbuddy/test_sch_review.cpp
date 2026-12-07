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
#include <eeschema_test_utils.h>

#include <sch_screen.h>
#include <sch_symbol.h>
#include <schematic.h>
#include <wx/filename.h>

#include <pcbuddy/agent/tool_registry.h>
#include <pcbuddy/core/proposal.h>
#include <pcbuddy/sch/sch_review.h>
#include <pcbuddy/sch/sch_tools.h>

#include "test_data_dir.h"


struct SCH_REVIEW_FIXTURE : public KI_TEST::SCHEMATIC_TEST_FIXTURE
{
    SCH_REVIEW_FIXTURE() :
            m_proposal( { [this]( const KIID& aId ) -> EDA_ITEM* { return m_schematic->ResolveItem( aId, nullptr, true ); },
                          []( EDA_ITEM* aLive, EDA_ITEM* aImage )
                          { static_cast<SCH_ITEM*>( aLive )->SwapItemData( static_cast<SCH_ITEM*>( aImage ) ); } } )
    {
        LoadSchematic( wxFileName( PCBUDDY_TEST::EarPetalDir() + wxS( "/AkiraEarPetal.kicad_sch" ) ) );

        // A symbol the agent added, recorded the way the panel does
        SCH_SCREEN* screen = m_schematic->Hierarchy().at( 0 ).LastScreen();
        m_session.schematic = m_schematic.get();
        m_session.addItem = [&]( SCH_ITEM* aItem, SCH_SCREEN* aScreen )
        {
            aScreen->Append( aItem );
            m_proposal.Record( aItem, CHT_ADD, wxS( "agent" ) );
            m_added.push_back( aItem );
        };
        RegisterSchTools( m_tools, m_session );
        m_tools.Find( "add_symbol" )->run( { { "lib_id", "Device:C" }, { "x_mm", 50 }, { "y_mm", 50 } } );
        BOOST_REQUIRE( !m_added.empty() );
        (void) screen;

        m_review = std::make_unique<SCH_REVIEW>( *m_schematic, nullptr );
        m_review->Begin( m_proposal );
    }

    SCH_EDIT_SESSION            m_session;
    TOOL_REGISTRY               m_tools;
    PROPOSAL                    m_proposal;
    std::vector<SCH_ITEM*>      m_added;
    std::unique_ptr<SCH_REVIEW> m_review;
};


BOOST_FIXTURE_TEST_SUITE( SchReview, SCH_REVIEW_FIXTURE )


BOOST_AUTO_TEST_CASE( UserEditReleasesTheItem )
{
    BOOST_REQUIRE( m_proposal.Contains( m_added[0]->m_Uuid ) );

    m_review->OnSchItemsChanged( *m_schematic, m_added );

    BOOST_CHECK( !m_proposal.Contains( m_added[0]->m_Uuid ) );
    BOOST_CHECK_EQUAL( m_review->TakeNotes().size(), 1u );
}


BOOST_AUTO_TEST_CASE( UserDeleteReleasesTheItem )
{
    m_review->OnSchItemsRemoved( *m_schematic, m_added );

    BOOST_CHECK( !m_proposal.Contains( m_added[0]->m_Uuid ) );
    BOOST_CHECK_EQUAL( m_review->TakeNotes().size(), 1u );
}


BOOST_AUTO_TEST_CASE( AgentEditsAreIgnored )
{
    m_review->SetAgentEditing( true );
    m_review->OnSchItemsChanged( *m_schematic, m_added );

    BOOST_CHECK( m_proposal.Contains( m_added[0]->m_Uuid ) );
    BOOST_CHECK( m_review->TakeNotes().empty() );
}


BOOST_AUTO_TEST_SUITE_END()
