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

#include <netinfo.h>
#include <wx/filename.h>
#include <wx/wfstream.h>
#include <wx/file.h>
#include <pcb_track.h>
#include <zone.h>
#include <project/net_settings.h>

#include <pcbuddy/pcb/net_roles.h>
#include <pcbuddy/pcb/rules/register_first_set.h>
#include <pcbuddy/pcb/rule_engine.h>
#include <pcbuddy/pcb/track_builder.h>

#include <algorithm>


namespace
{

const VECTOR2I ORIGIN( mm( 300 ), mm( 300 ) ); // empty space far from the Akira outline

} // namespace


BOOST_FIXTURE_TEST_SUITE( RulesGeometry, RULES_FIXTURE )


BOOST_AUTO_TEST_CASE( PowerTrackTooNarrow )
{
    wxString net = netWith( NET_ROLE::POWER );
    auto     bad = draw( net, { ORIGIN, ORIGIN + VECTOR2I( mm( 5 ), 0 ) }, 0.2 );
    auto     found = findings( "PWR-014", bad );

    BOOST_REQUIRE_EQUAL( found.size(), 1u );
    BOOST_CHECK( found[0].unverified );
    BOOST_CHECK_NE( found[0].suggestedFix.find( "0.38" ), std::string::npos );

    auto ok = draw( net, { ORIGIN + VECTOR2I( 0, mm( 20 ) ), ORIGIN + VECTOR2I( mm( 5 ), mm( 20 ) ) }, 0.4 );
    BOOST_CHECK( findings( "PWR-014", ok ).empty() );
}


BOOST_AUTO_TEST_CASE( PowerStubIntoSmallPadMayBeNarrow )
{
    // 0.3 mm pad: a stub down to half its side (0.15 mm) is fine, a 0.1 mm one too narrow; far from
    // the pad the power floor holds
    wxString net = netWith( NET_ROLE::POWER );
    addPart( wxS( "C99" ), wxS( "100nF" ), ORIGIN, { { "1", m_board->FindNet( net ), "passive", { 0, 0 } } } );

    for( PAD* p : m_board->GetPads() )
    {
        if( p->GetNetname() == net )
            p->SetSize( PADSTACK::ALL_LAYERS, VECTOR2I( mm( 0.3 ), mm( 0.3 ) ) );
    }

    auto stub = draw( net, { ORIGIN, ORIGIN + VECTOR2I( mm( 0.5 ), 0 ) }, 0.24 );
    BOOST_CHECK( findings( "PWR-014", stub ).empty() );

    auto thin = draw( net, { ORIGIN, ORIGIN + VECTOR2I( 0, mm( 0.5 ) ) }, 0.1 );
    BOOST_CHECK_EQUAL( findings( "PWR-014", thin ).size(), 1u );

    auto far = draw( net, { ORIGIN + VECTOR2I( 0, mm( 20 ) ), ORIGIN + VECTOR2I( mm( 5 ), mm( 20 ) ) }, 0.24 );
    BOOST_CHECK_EQUAL( findings( "PWR-014", far ).size(), 1u );
}


BOOST_AUTO_TEST_CASE( TrackBelowFabMargin )
{
    wxString net = netWith( NET_ROLE::GENERAL );
    auto     thin = draw( net, { ORIGIN, ORIGIN + VECTOR2I( mm( 5 ), 0 ) }, 0.1 );
    auto     found = findings( "MFG-001", thin );

    BOOST_REQUIRE_EQUAL( found.size(), 1u );
    BOOST_CHECK( found[0].severity == RULE_SEVERITY::SHOULD || found[0].severity == RULE_SEVERITY::MUST );

    auto ok = draw( net, { ORIGIN + VECTOR2I( 0, mm( 20 ) ), ORIGIN + VECTOR2I( mm( 5 ), mm( 20 ) ) }, 0.15 );
    BOOST_CHECK( findings( "MFG-001", ok ).empty() );
}


BOOST_AUTO_TEST_CASE( ViaBelowMinimum )
{
    wxString net = netWith( NET_ROLE::GENERAL );
    PCB_VIA* small = drawVia( net, ORIGIN, 0.3, 0.1 );
    auto     found = findings( "MFG-004", { small } );

    BOOST_REQUIRE_EQUAL( found.size(), 1u );
    BOOST_CHECK( found[0].severity == RULE_SEVERITY::MUST );

    PCB_VIA* ok = drawVia( net, ORIGIN + VECTOR2I( mm( 20 ), 0 ), 0.4, 0.2 );
    BOOST_CHECK( findings( "MFG-004", { ok } ).empty() );
}


BOOST_AUTO_TEST_CASE( ThinViaRing )
{
    wxString net = netWith( NET_ROLE::GENERAL );
    PCB_VIA* thin = drawVia( net, ORIGIN, 0.26, 0.2 ); // ring 0.03 mm
    auto     found = findings( "MFG-006", { thin } );

    // the board's annular rule reports it first; either way it is one finding
    BOOST_REQUIRE_EQUAL( found.size(), 1u );

    PCB_VIA* ok = drawVia( net, ORIGIN + VECTOR2I( mm( 20 ), 0 ), 0.4, 0.2 );
    BOOST_CHECK( findings( "MFG-006", { ok } ).empty() );
}


BOOST_AUTO_TEST_CASE( AcuteAngleFlagged )
{
    wxString net = netWith( NET_ROLE::GENERAL );
    auto     acute = draw( net, { ORIGIN, ORIGIN + VECTOR2I( mm( 5 ), 0 ), ORIGIN + VECTOR2I( mm( 1 ), mm( 1 ) ) }, 0.15 );

    BOOST_CHECK_EQUAL( findings( "MFG-015", acute ).size(), 1u );

    auto ok = draw( net, { ORIGIN + VECTOR2I( 0, mm( 20 ) ), ORIGIN + VECTOR2I( mm( 5 ), mm( 20 ) ),
                           ORIGIN + VECTOR2I( mm( 8 ), mm( 23 ) ) }, 0.15 );
    BOOST_CHECK( findings( "MFG-015", ok ).empty() );
}


BOOST_AUTO_TEST_CASE( Right90OnUsbNet )
{
    auto corner = []( VECTOR2I aO ) -> std::vector<VECTOR2I>
    {
        return { aO, aO + VECTOR2I( mm( 5 ), 0 ), aO + VECTOR2I( mm( 5 ), mm( 5 ) ) };
    };

    wxString usb = netWith( NET_ROLE::USB );
    auto     found = findings( "HS-028", draw( usb, corner( ORIGIN ), 0.15 ) );

    BOOST_REQUIRE_EQUAL( found.size(), 1u );
    BOOST_CHECK( found[0].severity == RULE_SEVERITY::MUST );

    wxString general = netWith( NET_ROLE::GENERAL );
    found = findings( "HS-028", draw( general, corner( ORIGIN + VECTOR2I( 0, mm( 20 ) ) ), 0.15 ) );

    BOOST_REQUIRE_EQUAL( found.size(), 1u );
    BOOST_CHECK( found[0].severity == RULE_SEVERITY::NICE );
}


BOOST_AUTO_TEST_CASE( SpacingBelowMargin )
{
    // the board's own rule is above the 0.127 mm margin; a custom rule lowers it for this test
    wxFileName rules( wxFileName::GetTempDir(), wxS( "pcbuddy_geometry_test.kicad_dru" ) );
    wxFile     file( rules.GetFullPath(), wxFile::write );

    file.Write( wxS( "(version 1)\n(rule low_clearance (constraint clearance (min 0.10mm)))\n" ) );
    file.Close();
    m_board->GetDesignSettings().m_DRCEngine->InitEngine( rules );
    wxRemoveFile( rules.GetFullPath() );

    wxString a = netWith( NET_ROLE::GENERAL );
    wxString b;

    for( NETINFO_ITEM* net : m_board->GetNetInfo() )
    {
        if( net->GetNetCode() > 0 && net->GetNetname() != a && NetRole( *m_board, *net ) == NET_ROLE::GENERAL )
        {
            b = net->GetNetname();
            break;
        }
    }

    BOOST_REQUIRE( !b.IsEmpty() );

    // two 0.15 mm tracks with 0.11 mm between their edges
    auto first = draw( a, { ORIGIN, ORIGIN + VECTOR2I( mm( 5 ), 0 ) }, 0.15 );
    auto second = draw( b, { ORIGIN + VECTOR2I( 0, mm( 0.26 ) ), ORIGIN + VECTOR2I( mm( 5 ), mm( 0.26 ) ) }, 0.15 );

    EVALUATION eval = m_engine.Evaluate( *m_board, second );

    bool       margin = std::any_of( eval.ruleFindings.begin(), eval.ruleFindings.end(),
                                     []( const FINDING& f ) { return f.rule == "MFG-002"; } );

    BOOST_CHECK( margin );
    BOOST_CHECK( eval.violations.empty() );

    auto far = draw( b, { ORIGIN + VECTOR2I( 0, mm( 20 ) ), ORIGIN + VECTOR2I( mm( 5 ), mm( 20 ) ) }, 0.15 );
    BOOST_CHECK( findings( "MFG-002", far ).empty() );
}


BOOST_AUTO_TEST_CASE( HoleToHole )
{
    wxString net = netWith( NET_ROLE::GENERAL );
    PCB_VIA* a = drawVia( net, ORIGIN, 0.4, 0.2 );
    PCB_VIA* b = drawVia( net, ORIGIN + VECTOR2I( mm( 0.5 ), 0 ), 0.4, 0.2 ); // hole gap 0.3 mm

    BOOST_CHECK( findings( "MFG-008", { b } ).empty() );

    PCB_VIA* c = drawVia( net, ORIGIN + VECTOR2I( 0, mm( 0.35 ) ), 0.4, 0.2 ); // hole gap 0.15 mm to a

    BOOST_CHECK( !findings( "MFG-008", { c } ).empty() );
    (void) a;
}


BOOST_AUTO_TEST_CASE( CopperToEdge )
{
    BOX2I    box = m_board->GetBoardEdgesBoundingBox();
    wxString net = netWith( NET_ROLE::GENERAL );
    int      y = box.GetCenter().y;

    // 0.15 mm centre-to-edge with a 0.1 mm track leaves copper 0.1 mm from the edge line
    auto edge = draw( net, { { box.GetLeft() + mm( 0.15 ), y }, { box.GetLeft() + mm( 0.15 ), y + mm( 1 ) } }, 0.1 );
    BOOST_CHECK( !findings( "MFG-009", edge ).empty() );

    auto inside = draw( net, { { box.GetLeft() + mm( 3 ), y }, { box.GetLeft() + mm( 3 ), y + mm( 1 ) } }, 0.1 );
    BOOST_CHECK( findings( "MFG-009", inside ).empty() );
}


BOOST_AUTO_TEST_CASE( ZoneFillToEdgeStale )
{
    auto items = draw( netWith( NET_ROLE::GENERAL ), { ORIGIN, ORIGIN + VECTOR2I( mm( 5 ), 0 ) }, 0.15 );

    for( ZONE* z : m_board->Zones() )
        z->SetNeedRefill( true );

    BOOST_CHECK( unchecked( "MFG-009", items ) );
}


BOOST_AUTO_TEST_CASE( UnknownRoleUnchecked )
{
    NETINFO_ITEM* unknown = nullptr;

    for( NETINFO_ITEM* net : m_board->GetNetInfo() )
    {
        if( net->GetNetCode() > 0 && !NetRole( *m_board, *net ) )
        {
            unknown = net;
            break;
        }
    }

    if( !unknown )
        BOOST_TEST_MESSAGE( "no role-less net on the board; skipped" );
    else
    {
        auto items = draw( unknown->GetNetname(), { ORIGIN, ORIGIN + VECTOR2I( mm( 5 ), 0 ) }, 0.15 );
        BOOST_CHECK( unchecked( "PWR-014", items ) );
    }
}


BOOST_AUTO_TEST_SUITE_END()
