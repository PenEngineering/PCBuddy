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

#include <netinfo.h>
#include <pcb_track.h>
#include <zone.h>

#include <pcbuddy/pcb/rule_engine.h>

#include <algorithm>


namespace
{

int mm( double aMm )
{
    return pcbIUScale.mmToIU( aMm );
}


/// Emits one finding with a chosen id, to prove the engine drops duplicates of a violation.
class FIXED_CHECK : public RULE_CHECK
{
public:
    FIXED_CHECK( std::string aId ) : m_id( std::move( aId ) ) {}

    std::string RuleId() const override { return "TEST-001"; }

    void Run( BOARD&, const std::vector<BOARD_ITEM*>&, std::vector<FINDING>& aFindings,
              std::vector<UNCHECKED>& ) override
    {
        FINDING f;
        f.rule = "MFG-002";
        f.id = m_id;
        aFindings.push_back( f );
    }

    std::string m_id;
};

} // namespace


BOOST_FIXTURE_TEST_SUITE( FindingStore, AKIRA_BOARD )


/// A copy of an existing track on another net, added to the board: it lies on top of the original.
PCB_TRACK* stageShort( BOARD& aBoard )
{
    for( PCB_TRACK* t : aBoard.Tracks() )
    {
        if( t->Type() != PCB_TRACE_T || t->GetNetname().IsEmpty() )
            continue;

        for( NETINFO_ITEM* net : aBoard.GetNetInfo() )
        {
            if( net->GetNetCode() > 0 && net->GetNetCode() != t->GetNetCode() )
            {
                auto* copy = static_cast<PCB_TRACK*>( t->Clone() );
                copy->SetNet( net );
                aBoard.Add( copy );
                return copy;
            }
        }
    }

    return nullptr;
}


BOOST_AUTO_TEST_CASE( FindingIdStable )
{
    KIID a, b;
    BOOST_CHECK_EQUAL( FindingId( "MFG-002", { a, b } ), FindingId( "MFG-002", { b, a } ) );
    BOOST_CHECK( FindingId( "MFG-002", { a, b } ) != FindingId( "MFG-001", { a, b } ) );
}


BOOST_AUTO_TEST_CASE( ViolationsBecomeFindings )
{
    DRC_HIT clearance;
    clearance.kind = wxS( "clearance" );
    clearance.items = { KIID(), KIID() };
    clearance.actual = mm( 0.1 );
    clearance.required = mm( 0.2 );

    VIOLATION c = ViolationFromHit( clearance );
    BOOST_CHECK_EQUAL( c.finding.rule, "MFG-002" );
    BOOST_CHECK( c.finding.severity == RULE_SEVERITY::MUST );
    BOOST_CHECK( !c.finding.suggestedFix.empty() );

    DRC_HIT width;
    width.kind = wxS( "min_width" );
    width.items = { KIID() };
    width.actual = mm( 0.05 );
    width.required = mm( 0.09 );

    VIOLATION w = ViolationFromHit( width );
    BOOST_CHECK_EQUAL( w.finding.rule, "MFG-001" );
    BOOST_CHECK( w.finding.severity == RULE_SEVERITY::SHOULD );
}


BOOST_AUTO_TEST_CASE( NoDuplicateOfViolation )
{
    PCB_TRACK* copy = stageShort( *m_board );
    BOOST_REQUIRE( copy );

    RULE_ENGINE plain;
    EVALUATION  first = plain.Evaluate( *m_board, { copy } );
    BOOST_REQUIRE( !first.violations.empty() );

    RULE_ENGINE engine;
    engine.Add( std::make_unique<FIXED_CHECK>( first.violations[0].finding.id ) );
    EVALUATION second = engine.Evaluate( *m_board, { copy } );

    BOOST_CHECK( second.ruleFindings.empty() );
    BOOST_CHECK_EQUAL( second.violations.size(), first.violations.size() );
}


BOOST_AUTO_TEST_CASE( AckHidesFinding )
{
    FINDING_STORE store;
    KIID          item;

    BOOST_CHECK( store.AckReason( "x" ) == nullptr );
    store.Acknowledge( "x", wxS( "intended" ), { item } );
    BOOST_REQUIRE( store.AckReason( "x" ) );
    BOOST_CHECK_EQUAL( *store.AckReason( "x" ), wxS( "intended" ) );
}


BOOST_AUTO_TEST_CASE( AckDroppedOnEdit )
{
    FINDING_STORE store;
    KIID          edited, other;

    store.Acknowledge( "x", wxS( "intended" ), { edited } );
    store.Acknowledge( "y", wxS( "intended" ), { other } );
    store.ForgetItems( { edited } );

    BOOST_CHECK( store.AckReason( "x" ) == nullptr );
    BOOST_CHECK( store.AckReason( "y" ) != nullptr );
}


BOOST_AUTO_TEST_CASE( AckSurvivesNextTurn )
{
    PCB_TRACK* copy = stageShort( *m_board );
    BOOST_REQUIRE( copy );

    RULE_ENGINE   engine;
    FINDING_STORE store;
    EVALUATION    first = engine.Evaluate( *m_board, { copy } );
    BOOST_REQUIRE( !first.violations.empty() );

    const FINDING& f = first.violations[0].finding;
    store.Acknowledge( f.id, wxS( "intended" ), f.items );

    EVALUATION second = engine.Evaluate( *m_board, { copy } );

    BOOST_REQUIRE( !second.violations.empty() );
    BOOST_CHECK_EQUAL( second.violations[0].finding.id, f.id );
    BOOST_CHECK( store.AckReason( f.id ) != nullptr );
}


BOOST_AUTO_TEST_CASE( GoneItemsDisappear )
{
    PCB_TRACK* copy = stageShort( *m_board );
    BOOST_REQUIRE( copy );

    KIID          id = copy->m_Uuid;
    NETINFO_ITEM* net = copy->GetNet();
    RULE_ENGINE   engine;

    auto mentions = [&]( const EVALUATION& e )
    {
        return std::any_of( e.violations.begin(), e.violations.end(),
                            [&]( const VIOLATION& v )
                            {
                                return std::find( v.finding.items.begin(), v.finding.items.end(), id )
                                       != v.finding.items.end();
                            } );
    };

    BOOST_CHECK( mentions( engine.ReviewAll( *m_board, net ) ) );

    m_board->Remove( copy );
    delete copy;

    BOOST_CHECK( !mentions( engine.ReviewAll( *m_board, net ) ) );
}


BOOST_AUTO_TEST_CASE( StaleFillDetected )
{
    KI_TEST::FillZones( m_board.get() );

    ZONE* gnd = nullptr;

    for( ZONE* z : m_board->Zones() )
    {
        if( !z->GetIsRuleArea() && z->GetNetname() == wxS( "GND" ) && z->HasFilledPolysForLayer( z->GetFirstLayer() ) )
            gnd = z;
    }

    BOOST_REQUIRE( gnd );

    PCB_LAYER_ID layer = gnd->GetFirstLayer();
    auto         fill = gnd->GetFilledPolysList( layer );
    BOX2I        box = fill->BBox();
    VECTOR2I     a, b;
    bool         found = false;

    for( int x = box.GetLeft(); x < box.GetRight() && !found; x += mm( 0.5 ) )
    {
        for( int y = box.GetTop(); y < box.GetBottom() && !found; y += mm( 0.5 ) )
        {
            VECTOR2I p( x, y );
            VECTOR2I q( x + mm( 1 ), y );
            VECTOR2I m( x + mm( 0.5 ), y );

            if( fill->Contains( p ) && fill->Contains( q ) && fill->Contains( m ) )
            {
                a = p;
                b = q;
                found = true;
            }
        }
    }

    BOOST_REQUIRE( found );
    BOOST_REQUIRE( !FillsStale( *m_board, {} ) );

    NETINFO_ITEM* other = m_board->FindNet( wxS( "/MCU/SD_CS" ) );
    BOOST_REQUIRE( other );

    auto* track = new PCB_TRACK( m_board.get() );
    track->SetStart( a );
    track->SetEnd( b );
    track->SetWidth( mm( 0.2 ) );
    track->SetLayer( layer );
    track->SetNet( other );
    m_board->Add( track );

    BOOST_CHECK( FillsStale( *m_board, { track } ) );

    KI_TEST::FillZones( m_board.get() );

    BOOST_CHECK( !FillsStale( *m_board, { track } ) );
}


BOOST_AUTO_TEST_SUITE_END()
