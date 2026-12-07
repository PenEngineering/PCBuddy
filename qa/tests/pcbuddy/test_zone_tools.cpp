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

#include <zone.h>

#include <pcbuddy/agent/tool_registry.h>
#include <pcbuddy/core/proposal.h>
#include <pcbuddy/pcb/pcb_tools.h>
#include <pcbuddy/pcb/zone_tools.h>
#include <pcbuddy/pcb/track_builder.h>
#include <pcb_track.h>

using json = nlohmann::json;


namespace
{

struct ZONE_TOOLS_FIXTURE : AKIRA_BOARD
{
    ZONE_TOOLS_FIXTURE() :
            m_proposal( { [this]( const KIID& aId ) -> EDA_ITEM* { return m_board->ResolveItem( aId, true ); },
                          []( EDA_ITEM* aLive, EDA_ITEM* aImage )
                          {
                              static_cast<BOARD_ITEM*>( aLive )->SwapItemData( static_cast<BOARD_ITEM*>( aImage ) );
                          } } )
    {
        m_session.board = m_board.get();
        m_session.commit = [this]() -> BOARD_COMMIT&
        {
            if( !m_commit )
                m_commit = std::make_unique<BOARD_COMMIT>( &m_toolMgr, true, false );

            return *m_commit;
        };
        m_session.push = [this]()
        {
            if( m_commit )
                m_commit->Push( wxS( "PCBuddy test" ), SKIP_UNDO );

            m_commit.reset();
        };

        RegisterPcbTools( m_tools, m_session );
        RegisterZoneTools( m_tools, m_session );
    }

    json call( const std::string& aName, const json& aArgs = json::object() )
    {
        const PCBUDDY_TOOL* tool = m_tools.Find( aName );
        BOOST_REQUIRE_MESSAGE( tool, "no tool " << aName );
        return tool->run( aArgs );
    }

    TOOL_REGISTRY                  m_tools;
    PCB_EDIT_SESSION               m_session;
    PROPOSAL                       m_proposal;
    std::unique_ptr<BOARD_COMMIT>  m_commit;
};


json pt( double aX, double aY )
{
    return { { "x_mm", aX }, { "y_mm", aY } };
}


json square( double aX, double aY, double aSide )
{
    return json::array( { { { "x_mm", aX }, { "y_mm", aY } },
                          { { "x_mm", aX + aSide }, { "y_mm", aY } },
                          { { "x_mm", aX + aSide }, { "y_mm", aY + aSide } },
                          { { "x_mm", aX }, { "y_mm", aY + aSide } } } );
}


// Empty space far from the Akira outline, mm
const double OX = 360;
const double OY = 300;

} // namespace


BOOST_FIXTURE_TEST_SUITE( ZoneTools, ZONE_TOOLS_FIXTURE )


BOOST_AUTO_TEST_CASE( AddAndListZone )
{
    size_t before = m_board->Zones().size();

    json r = call( "add_zone", { { "net", "GND" }, { "layers", { "F.Cu", "B.Cu" } }, { "points", square( OX, OY, 20 ) },
                                 { "clearance_mm", 0.3 }, { "min_width_mm", 0.2 }, { "priority", 3 },
                                 { "pad_connection", "thermal" }, { "thermal_gap_mm", 0.4 }, { "thermal_spoke_mm", 0.35 },
                                 { "name", "test_gnd" } } );

    BOOST_CHECK_EQUAL( m_board->Zones().size(), before + 1 );
    BOOST_CHECK_EQUAL( r["zone"]["net"], "GND" );
    BOOST_CHECK_EQUAL( r["zone"]["layers"].size(), 2u );
    BOOST_CHECK_EQUAL( r["zone"]["priority"].get<int>(), 3 );
    BOOST_CHECK_CLOSE( r["zone"]["clearance_mm"].get<double>(), 0.3, 0.01 );
    BOOST_CHECK_EQUAL( r["zone"]["pad_connection"], "thermal" );
    BOOST_CHECK_EQUAL( r["zone"]["filled"].get<bool>(), false );

    json list = call( "list_zones" );
    bool found = false;

    for( const json& z : list["zones"] )
        found |= z["id"] == r["zone"]["id"] && z["name"] == "test_gnd";

    BOOST_CHECK( found );
}


BOOST_AUTO_TEST_CASE( AddZoneFromBoardOutline )
{
    json r = call( "add_zone", { { "net", "GND" }, { "layer", "B.Cu" }, { "use_board_outline", true } } );
    BOOST_CHECK_GT( r["zone"]["bbox"]["width_mm"].get<double>(), 10 );
}


BOOST_AUTO_TEST_CASE( EditZone )
{
    std::string id = call( "add_zone", { { "net", "GND" }, { "layer", "F.Cu" }, { "points", square( OX, OY, 20 ) } } )
                             ["zone"]["id"];

    json r = call( "edit_zone", { { "id", id }, { "clearance_mm", 0.45 }, { "pad_connection", "full" }, { "priority", 2 } } );

    BOOST_CHECK_CLOSE( r["zone"]["clearance_mm"].get<double>(), 0.45, 0.01 );
    BOOST_CHECK_EQUAL( r["zone"]["pad_connection"], "full" );
    BOOST_CHECK_EQUAL( r["zone"]["priority"].get<int>(), 2 );
}


BOOST_AUTO_TEST_CASE( DeleteZone )
{
    std::string id = call( "add_zone", { { "net", "GND" }, { "layer", "F.Cu" }, { "points", square( OX, OY, 20 ) } } )
                             ["zone"]["id"];
    size_t      n = m_board->Zones().size();

    call( "delete_zone", { { "id", id } } );
    BOOST_CHECK_EQUAL( m_board->Zones().size(), n - 1 );
}


BOOST_AUTO_TEST_CASE( RefillByIdFillsAndReports )
{
    std::string id = call( "add_zone", { { "net", "GND" }, { "layer", "F.Cu" }, { "points", square( OX, OY, 20 ) } } )
                             ["zone"]["id"];

    json r = call( "refill_zones", { { "id", id } } );

    BOOST_CHECK_EQUAL( r["zones_filled"].get<int>(), 1 );
    BOOST_CHECK_EQUAL( r["zones"][0]["filled"].get<bool>(), true );

    // DRC runs on the refilled board
    BOOST_CHECK( call( "run_drc" ).contains( "total" ) );
}


BOOST_AUTO_TEST_CASE( ViaOnAStaleFillKeepsItsNet )
{
    call( "refill_zones", { { "net", "GND" } } );

    // A spot deep inside a GND fill on both outer layers: free of all other copper
    std::optional<VECTOR2I> spot;

    for( ZONE* z : m_board->Zones() )
    {
        if( spot || z->GetIsRuleArea() || z->GetNetname() != wxS( "GND" ) || !z->IsOnLayer( F_Cu )
            || !z->IsOnLayer( B_Cu ) )
            continue;

        BOX2I box = z->GetBoundingBox();
        int   r = pcbIUScale.mmToIU( 1 );

        for( int x = box.GetLeft() + r; x < box.GetRight() - r && !spot; x += r )
        {
            for( int y = box.GetTop() + r; y < box.GetBottom() - r && !spot; y += r )
            {
                bool deep = true;

                for( PCB_LAYER_ID l : { F_Cu, B_Cu } )
                {
                    for( VECTOR2I d : { VECTOR2I( 0, 0 ), VECTOR2I( r, 0 ), VECTOR2I( -r, 0 ), VECTOR2I( 0, r ),
                                        VECTOR2I( 0, -r ) } )
                        deep &= z->HitTestFilledArea( l, VECTOR2I( x, y ) + d );
                }

                if( deep )
                    spot = VECTOR2I( x, y );
            }
        }
    }

    BOOST_REQUIRE( spot );

    wxString signal;

    for( NETINFO_ITEM* net : m_board->GetNetInfo() )
    {
        if( net->GetNetCode() > 0 && net->GetNetname() != wxS( "GND" ) )
            signal = net->GetNetname();
    }

    // A lone signal via dropped on the GND fill must not be taken onto GND
    BUILT    built = BuildVia( *m_board, signal, *spot, F_Cu, B_Cu, std::nullopt, std::nullopt );
    PCB_VIA* via = static_cast<PCB_VIA*>( built.items.front().get() );

    m_session.commit().Add( built.items.front().release() );
    m_session.push();

    BOOST_CHECK_EQUAL( via->GetNetname(), signal );
}


BOOST_AUTO_TEST_CASE( RefillByNetSkipsOtherNets )
{
    json all = call( "list_zones" );
    int  gnd = 0;

    for( const json& z : all["zones"] )
        gnd += z["kind"] == "copper" && z["net"] == "GND";

    BOOST_REQUIRE_GT( gnd, 0 );
    BOOST_CHECK_EQUAL( call( "refill_zones", { { "net", "GND" } } )["zones_filled"].get<int>(), gnd );
}


BOOST_AUTO_TEST_CASE( AddRuleArea )
{
    json r = call( "add_rule_area", { { "layers", { "F.Cu", "B.Cu" } }, { "points", square( OX, OY, 5 ) },
                                      { "no_vias", true }, { "no_copper", true } } );

    BOOST_CHECK_EQUAL( r["zone"]["kind"], "rule_area" );
    BOOST_CHECK_EQUAL( r["zone"]["forbid"]["vias"].get<bool>(), true );
    BOOST_CHECK_EQUAL( r["zone"]["forbid"]["tracks"].get<bool>(), false );

    ZONE* z = nullptr;

    for( ZONE* zone : m_board->Zones() )
    {
        if( zone->m_Uuid.AsStdString() == r["zone"]["id"].get<std::string>() )
            z = zone;
    }

    BOOST_REQUIRE( z );
    BOOST_CHECK( z->GetIsRuleArea() );
    BOOST_CHECK( z->GetDoNotAllowVias() );
}


BOOST_AUTO_TEST_CASE( BadArgumentsChangeNothing )
{
    size_t n = m_board->Zones().size();
    json   pts = square( OX, OY, 10 );

    BOOST_CHECK_THROW( call( "add_zone", { { "net", "NO_SUCH_NET" }, { "layer", "F.Cu" }, { "points", pts } } ), TOOL_ERROR );
    BOOST_CHECK_THROW( call( "add_zone", { { "net", "GND" }, { "layer", "NoLayer" }, { "points", pts } } ), TOOL_ERROR );
    BOOST_CHECK_THROW( call( "add_zone", { { "net", "GND" }, { "layer", "F.SilkS" }, { "points", pts } } ), TOOL_ERROR );
    BOOST_CHECK_THROW( call( "add_zone", { { "net", "GND" }, { "layer", "F.Cu" } } ), TOOL_ERROR );
    BOOST_CHECK_THROW( call( "add_zone", { { "net", "GND" }, { "layer", "F.Cu" }, { "points", { pt( 0, 0 ), pt( 1, 1 ) } } } ),
                       TOOL_ERROR );
    BOOST_CHECK_THROW( call( "add_zone", { { "net", "GND" }, { "layer", "F.Cu" },
                                           { "points", { pt( 0, 0 ), pt( 1, 1 ), pt( 2, 2 ) } } } ), TOOL_ERROR );
    BOOST_CHECK_THROW( call( "add_zone", { { "net", "GND" }, { "layer", "F.Cu" }, { "points", pts },
                                           { "pad_connection", "weird" } } ), TOOL_ERROR );
    BOOST_CHECK_THROW( call( "add_zone", { { "net", "GND" }, { "layer", "F.Cu" }, { "points", pts },
                                           { "clearance_mm", -1 } } ), TOOL_ERROR );
    BOOST_CHECK_THROW( call( "add_rule_area", { { "layer", "F.Cu" }, { "points", pts } } ), TOOL_ERROR );
    BOOST_CHECK_THROW( call( "delete_zone", { { "id", "nope" } } ), TOOL_ERROR );
    BOOST_CHECK_THROW( call( "refill_zones", { { "id", "nope" } } ), TOOL_ERROR );
    BOOST_CHECK_THROW( call( "refill_zones", { { "net", "NO_SUCH_NET" } } ), TOOL_ERROR );
    BOOST_CHECK_EQUAL( m_board->Zones().size(), n );

    std::string id = call( "add_zone", { { "net", "GND" }, { "layer", "F.Cu" }, { "points", pts }, { "clearance_mm", 0.3 } } )
                             ["zone"]["id"];

    BOOST_CHECK_THROW( call( "edit_zone", { { "id", id } } ), TOOL_ERROR );
    BOOST_CHECK_THROW( call( "edit_zone", { { "id", id }, { "clearance_mm", 0.9 }, { "layer", "NoLayer" } } ), TOOL_ERROR );

    ZONE* z = nullptr;

    for( ZONE* zone : m_board->Zones() )
    {
        if( zone->m_Uuid.AsStdString() == id )
            z = zone;
    }

    BOOST_REQUIRE( z );
    BOOST_CHECK_EQUAL( z->GetLocalClearance().value(), pcbIUScale.mmToIU( 0.3 ) );
}


BOOST_AUTO_TEST_CASE( ManualAddRejectRemovesZone )
{
    size_t n = m_board->Zones().size();

    m_session.proposal = &m_proposal;
    call( "add_zone", { { "net", "GND" }, { "layer", "F.Cu" }, { "points", square( OX, OY, 10 ) } } );
    BOOST_CHECK_EQUAL( m_board->Zones().size(), n + 1 );

    BOARD_COMMIT undo( &m_toolMgr, true, false );
    m_proposal.RejectAll( undo );
    undo.Push( wxS( "Reject" ), SKIP_UNDO );
    BOOST_CHECK_EQUAL( m_board->Zones().size(), n );
}


BOOST_AUTO_TEST_CASE( ManualEditRejectRestoresSettings )
{
    std::string id = call( "add_zone", { { "net", "GND" }, { "layer", "F.Cu" }, { "points", square( OX, OY, 10 ) },
                                         { "clearance_mm", 0.3 }, { "priority", 1 } } )["zone"]["id"];

    m_session.proposal = &m_proposal;
    call( "edit_zone", { { "id", id }, { "clearance_mm", 0.8 }, { "priority", 5 }, { "pad_connection", "none" } } );

    BOARD_COMMIT undo( &m_toolMgr, true, false );
    m_proposal.RejectAll( undo );
    undo.Push( wxS( "Reject" ), SKIP_UNDO );

    for( const json& z : call( "list_zones" )["zones"] )
    {
        if( z["id"] == id )
        {
            BOOST_CHECK_CLOSE( z["clearance_mm"].get<double>(), 0.3, 0.01 );
            BOOST_CHECK_EQUAL( z["priority"].get<int>(), 1 );
            BOOST_CHECK_NE( z["pad_connection"], "none" );
        }
    }
}


BOOST_AUTO_TEST_CASE( ManualDeleteRejectRestoresZone )
{
    std::string id = call( "add_zone", { { "net", "GND" }, { "layer", "F.Cu" }, { "points", square( OX, OY, 10 ) } } )
                             ["zone"]["id"];
    size_t      n = m_board->Zones().size();

    m_session.proposal = &m_proposal;
    call( "delete_zone", { { "id", id } } );
    BOOST_CHECK_EQUAL( m_board->Zones().size(), n - 1 );

    BOARD_COMMIT undo( &m_toolMgr, true, false );
    m_proposal.RejectAll( undo );
    undo.Push( wxS( "Reject" ), SKIP_UNDO );
    BOOST_CHECK_EQUAL( m_board->Zones().size(), n );
}


BOOST_AUTO_TEST_CASE( ManualRefillRecordsZone )
{
    std::string id = call( "add_zone", { { "net", "GND" }, { "layer", "F.Cu" }, { "points", square( OX, OY, 10 ) },
                                         { "clearance_mm", 0.3 } } )["zone"]["id"];

    m_session.proposal = &m_proposal;
    call( "refill_zones", { { "id", id } } );
    BOOST_CHECK( m_proposal.Contains( KIID( id ) ) );

    BOARD_COMMIT undo( &m_toolMgr, true, false );
    m_proposal.RejectAll( undo );
    undo.Push( wxS( "Reject" ), SKIP_UNDO );

    // The zone and its settings survive a rejected refill
    for( const json& z : call( "list_zones" )["zones"] )
    {
        if( z["id"] == id )
            BOOST_CHECK_CLOSE( z["clearance_mm"].get<double>(), 0.3, 0.01 );
    }
}


BOOST_AUTO_TEST_SUITE_END()
