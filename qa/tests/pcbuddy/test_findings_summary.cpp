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

#include <pcbuddy/pcb/findings_summary.h>
#include <pcbuddy/pcb/rules_table.h>

#include <sstream>


namespace
{
const double OX = 300;
const double OY = 300;
} // namespace


BOOST_FIXTURE_TEST_SUITE( FindingsSummary, RULES_FIXTURE )


BOOST_AUTO_TEST_CASE( SummaryListsMustUnderChange )
{
    NETINFO_ITEM* a = newNet( wxS( "TEST_A" ) );
    newNet( wxS( "TEST_B" ) );
    addPart( wxS( "R98" ), wxS( "1k" ), VECTOR2I( mm( OX ), mm( OY ) ), { { "1", a, "passive", { 0, 0 } } } );

    auto bad = draw( wxS( "TEST_B" ), { { mm( OX - 3 ), mm( OY + 0.475 ) }, { mm( OX + 3 ), mm( OY + 0.475 ) } }, 0.25 );
    FINDING_STORE store;

    std::string text = SummarizeFindings( { bad[0]->m_Uuid }, store, m_engine, *m_board );

    BOOST_CHECK_NE( text.find( bad[0]->m_Uuid.AsStdString() ), std::string::npos );
    BOOST_CHECK_NE( text.find( "MFG-002" ), std::string::npos );
    BOOST_CHECK_NE( text.find( "Fix:" ), std::string::npos );
}


BOOST_AUTO_TEST_CASE( SummaryShowsAckReason )
{
    NETINFO_ITEM* a = newNet( wxS( "TEST_A" ) );
    newNet( wxS( "TEST_B" ) );
    addPart( wxS( "R98" ), wxS( "1k" ), VECTOR2I( mm( OX ), mm( OY ) ), { { "1", a, "passive", { 0, 0 } } } );

    auto bad = draw( wxS( "TEST_B" ), { { mm( OX - 3 ), mm( OY + 0.475 ) }, { mm( OX + 3 ), mm( OY + 0.475 ) } }, 0.25 );
    FINDING_STORE store;

    for( const VIOLATION& v : m_engine.Evaluate( *m_board, bad ).violations )
        store.Acknowledge( v.finding.id, wxS( "pad is a test point" ), v.finding.items );

    std::string text = SummarizeFindings( { bad[0]->m_Uuid }, store, m_engine, *m_board );

    BOOST_CHECK_NE( text.find( "acknowledged MFG-002: pad is a test point" ), std::string::npos );
    BOOST_CHECK_EQUAL( text.find( "must MFG-002" ), std::string::npos );
}


BOOST_AUTO_TEST_CASE( SummarySkipsDeletedAndCleanItems )
{
    auto ok = draw( netWith( NET_ROLE::GENERAL ), { { mm( OX ), mm( OY + 30 ) }, { mm( OX + 5 ), mm( OY + 30 ) } }, 0.25 );
    FINDING_STORE store;

    BOOST_CHECK( SummarizeFindings( { ok[0]->m_Uuid, KIID() }, store, m_engine, *m_board ).empty() );
}


BOOST_AUTO_TEST_CASE( PromptHasUnmeasurableRules )
{
    std::string        prompt = RoutingRulesPrompt();
    std::istringstream in( prompt );
    std::string        line;
    int                rules = 0;

    std::getline( in, line ); // header

    while( std::getline( in, line ) )
    {
        ++rules;
        BOOST_CHECK_EQUAL( line.find( "] " ), std::string::npos ); // one rule per line
    }

    BOOST_CHECK_EQUAL( rules, 168 );
    BOOST_CHECK_NE( prompt.find( "HS-001 " ), std::string::npos );
    BOOST_CHECK_NE( prompt.find( "STRAT-003 " ), std::string::npos );

    for( const RULE_ENTRY& r : FirstEngineSet() )
        BOOST_CHECK_MESSAGE( prompt.find( "\n" + r.id + " " ) == std::string::npos, r.id << " is enforced, not prompted" );
}


BOOST_AUTO_TEST_SUITE_END()
