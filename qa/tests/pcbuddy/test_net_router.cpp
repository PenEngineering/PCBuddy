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


#include <boost/test/data/test_case.hpp>
#include "tools_fixture.h"

#include <pcbuddy/agent/tool_progress.h>
#include <pcbuddy/pcb/diff_pair_router.h>
#include <pcbuddy/pcb/board_router.h>
#include <pcbuddy/pcb/net_roles.h>
#include <pcbuddy/pcb/net_router.h>
#include <pcbuddy/pcb/topo/roads.h>
#include <pcbuddy/pcb/zone_tools.h>
#include <widgets/progress_reporter_base.h>
#include <connectivity/connectivity_data.h>

#include <drc/drc_item.h>
#include <geometry/shape_rect.h>
#include <pcb_shape.h>
#include <project/net_settings.h>
#include <zone_filler.h>


namespace
{

const std::set<int> DRC_CODES = { DRCE_CLEARANCE, DRCE_SHORTING_ITEMS, DRCE_TRACKS_CROSSING, DRCE_HOLE_CLEARANCE };


/// TEST_N pads at OX and OX + 10, with a TEST_B wall across the straight line on aLayers.
struct NET_ROUTER_FIXTURE : TOOLS_FIXTURE
{
    void wall( std::vector<PCB_LAYER_ID> aLayers, double aHalfLength )
    {
        twoPads( newNet( wxS( "TEST_N" ) ) );
        newNet( wxS( "TEST_B" ) );

        for( PCB_LAYER_ID layer : aLayers )
            draw( wxS( "TEST_B" ), { { mm( OX + 5 ), mm( OY - aHalfLength ) }, { mm( OX + 5 ), mm( OY + aHalfLength ) } },
                  0.25, false, layer );
    }

    std::vector<PCB_LAYER_ID> copper() { return m_board->GetEnabledLayers().CuStack(); }

    /// Take every footprint, track, drawing and zone off the board, leaving its nets and rules.
    void blank()
    {
        std::vector<BOARD_ITEM*> items;

        for( FOOTPRINT* fp : m_board->Footprints() )
            items.push_back( fp );

        for( PCB_TRACK* t : m_board->Tracks() )
            items.push_back( t );

        for( BOARD_ITEM* d : m_board->Drawings() )
            items.push_back( d );

        for( ZONE* z : m_board->Zones() )
            items.push_back( z );

        for( BOARD_ITEM* item : items )
        {
            m_board->Remove( item );
            delete item;
        }

        m_board->BuildConnectivity();
    }

    /// One pad of aNet at aX, aY (mm), on a new part aRef.
    void pad( const wxString& aRef, NETINFO_ITEM* aNet, double aX, double aY )
    {
        addPart( aRef, wxS( "1k" ), VECTOR2I( mm( aX ), mm( aY ) ), { { "1", aNet, "passive", { 0, 0 } } } );
    }

    /// TidyTracks with every track and via movable.
    void tidy( bool aExpired = false, std::optional<bool> aArcs = {} )
    {
        std::set<BOARD_ITEM*> off;
        TIDY_EDITS            edits;

        edits.arcCorners = aArcs;

        edits.movable = []( BOARD_ITEM* ) { return true; };
        edits.take = [&]( BOARD_ITEM* aItem ) { m_board->Remove( aItem ); off.insert( aItem ); };
        edits.put = [&]( BOARD_ITEM* aItem ) { m_board->Add( aItem ); off.erase( aItem ); };
        edits.add = [&]( std::unique_ptr<BOARD_CONNECTED_ITEM> aItem ) { m_board->Add( aItem.release() ); };
        edits.expired = [&]() { return aExpired; };

        TidyTracks( *m_board, edits );

        for( BOARD_ITEM* item : off )
            delete item;

        m_board->BuildConnectivity();
    }

    /// TEST_N pads at OX and OX + 10, joined by a detour 3 mm to one side.
    NETINFO_ITEM* detour()
    {
        blank();
        NETINFO_ITEM* net = newNet( wxS( "TEST_N" ) );
        pad( wxS( "R90" ), net, OX, OY );
        pad( wxS( "R91" ), net, OX + 10, OY );
        draw( wxS( "TEST_N" ), { at( 0, 0 ), at( 0, -3 ), at( 10, -3 ), at( 10, 0 ) }, 0.25 );
        return net;
    }

    static VECTOR2I at( double aX, double aY ) { return VECTOR2I( mm( OX + aX ), mm( OY + aY ) ); }

    bool connected( const wxString& aNet ) { return call( "get_ratsnest", { { "net", aNet } } )["nets"].empty(); }

    /// Whether any track of aNet comes within aBox.
    bool tracksEnter( const wxString& aNet, const BOX2I& aBox )
    {
        SHAPE_RECT rect( aBox );

        return std::any_of( m_board->Tracks().begin(), m_board->Tracks().end(),
                            [&]( PCB_TRACK* t ) {
                                return t->GetNetname() == aNet && rect.Collide( SEG( t->GetStart(), t->GetEnd() ) );
                            } );
    }

    double netLength( const wxString& aNet )
    {
        double length = 0;

        for( PCB_TRACK* t : m_board->Tracks() )
        {
            if( t->GetNetname() == aNet && t->Type() != PCB_VIA_T )
                length += t->GetLength();
        }

        return pcbIUScale.IUTomm( length );
    }

    /// Every new track is a multiple of 45 degrees; returns the number of vias among the ids.
    int checkGeometry( const nlohmann::json& aReport )
    {
        int vias = 0;

        for( const auto& id : aReport["ids"] )
        {
            auto* t = dynamic_cast<PCB_TRACK*>( item( id.get<std::string>() ) );
            BOOST_REQUIRE( t );

            if( t->Type() == PCB_VIA_T )
            {
                vias++;
                continue;
            }

            BOOST_REQUIRE( t->Type() == PCB_TRACE_T );
            VECTOR2I d = t->GetEnd() - t->GetStart();
            BOOST_CHECK_MESSAGE( d.x == 0 || d.y == 0 || std::abs( d.x ) == std::abs( d.y ),
                                 "segment at " << d.x << "," << d.y << " is not a multiple of 45 degrees" );
        }

        return vias;
    }
};

} // namespace


BOOST_FIXTURE_TEST_SUITE( NetRouter, NET_ROUTER_FIXTURE )


BOOST_AUTO_TEST_CASE( RoutesAroundObstacle )
{
    wall( copper(), 1.5 );
    auto baseline = DrcViolations( DRC_CODES );

    nlohmann::json report = call( "route_net", { { "net", "TEST_N" } } );

    BOOST_TEST_MESSAGE( report.dump() );
    BOOST_REQUIRE( report["completed"].get<bool>() );
    BOOST_CHECK_EQUAL( report["routed"], 1 );
    BOOST_CHECK_EQUAL( report["violations_count"], 0 );
    BOOST_CHECK_EQUAL( report["newly_connected"].size(), 2u );
    checkGeometry( report );

    for( const auto& v : DrcViolations( DRC_CODES ) )
        BOOST_CHECK_MESSAGE( baseline.count( v ), "new DRC error code " << std::get<0>( v ) );

    BOOST_CHECK( call( "get_ratsnest", { { "net", "TEST_N" } } )["nets"].empty() );
}


BOOST_AUTO_TEST_CASE( RoutesAroundACrystal )
{
    blank();
    NETINFO_ITEM* signal = newNet( wxS( "TEST_N" ) );
    pad( wxS( "R90" ), signal, OX, OY );
    pad( wxS( "R91" ), signal, OX + 10, OY );

    // The straight line passes between the crystal's pads
    addPart( wxS( "Y99" ), wxS( "32MHz" ), VECTOR2I( mm( OX + 5 ), mm( OY ) ),
             { { "1", newNet( wxS( "TEST_XI" ) ), "passive", { 0, -mm( 1.5 ) } },
               { "2", net( wxS( "GND" ) ), "passive", { 0, mm( 1.5 ) } } } );

    SHAPE_RECT area( m_board->FindFootprintByReference( wxS( "Y99" ) )->GetBoundingBox( false ) );

    BOOST_REQUIRE( call( "route_net", { { "net", "TEST_N" } } )["completed"].get<bool>() );

    for( PCB_TRACK* t : m_board->Tracks() )
        BOOST_CHECK( !t->GetEffectiveShape()->Collide( &area, 0 ) );
}


BOOST_AUTO_TEST_CASE( PassesCloseToATurnedPad )
{
    blank();
    NETINFO_ITEM* signal = newNet( wxS( "TEST_N" ) );
    pad( wxS( "R90" ), signal, OX, OY );
    pad( wxS( "R91" ), signal, OX + 10, OY );

    // Another net's square pad turned 45 degrees, its corner 0.5 mm off the straight line
    pad( wxS( "R92" ), newNet( wxS( "TEST_B" ) ), OX + 5, OY - 1.207 );
    PAD* turned = m_board->FindFootprintByReference( wxS( "R92" ) )->Pads().front();
    turned->SetShape( F_Cu, PAD_SHAPE::RECTANGLE );
    turned->SetSize( F_Cu, VECTOR2I( mm( 1 ), mm( 1 ) ) );
    turned->SetOrientation( ANGLE_45 );
    m_board->BuildConnectivity();

    BOOST_REQUIRE( call( "route_net", { { "net", "TEST_N" } } )["completed"].get<bool>() );
    BOOST_CHECK_LT( netLength( wxS( "TEST_N" ) ), 10.05 );
}


BOOST_AUTO_TEST_CASE( FeedsAnAntennaDrawnOverItsOwnNetTiePad )
{
    // AE1's copper drawing covers its feed pad, as a printed antenna does in a net-tie footprint
    blank();
    NETINFO_ITEM* a = newNet( wxS( "TEST_A" ) );
    pad( wxS( "AE1" ), a, 0, 0 );
    pad( wxS( "R1" ), a, 0, -6 );

    FOOTPRINT* antenna = m_board->FindFootprintByReference( wxS( "AE1" ) );
    antenna->AddNetTiePadGroup( antenna->Pads().front()->GetNumber() );

    PCB_SHAPE* copper = new PCB_SHAPE( antenna, SHAPE_T::RECTANGLE );
    antenna->Pads().front()->SetSize( PADSTACK::ALL_LAYERS, VECTOR2I( mm( 0.5 ), mm( 0.5 ) ) );
    BOX2I feed = antenna->Pads().front()->GetBoundingBox();
    copper->SetStart( VECTOR2I( mm( -1 ), feed.GetTop() ) );
    copper->SetEnd( VECTOR2I( mm( 1 ), mm( 4 ) ) );
    copper->SetFilled( true );
    copper->SetLayer( F_Cu );
    antenna->Add( copper );
    m_board->BuildConnectivity();

    nlohmann::json result = call( "route_net", { { "net", "TEST_A" } } );

    BOOST_TEST_MESSAGE( result.dump() );
    BOOST_CHECK( connected( wxS( "TEST_A" ) ) );
    // Over the drawing only where it leaves the pad: nothing runs down the antenna
    BOOST_CHECK( !tracksEnter( wxS( "TEST_A" ), BOX2I( VECTOR2I( mm( -1 ), mm( 1.5 ) ), VECTOR2I( mm( 2 ), mm( 2.5 ) ) ) ) );
}


BOOST_AUTO_TEST_CASE( ChangesLayerWhenBlocked )
{
    wall( { F_Cu }, 30 ); // longer than the search reaches round it
    auto baseline = DrcViolations( DRC_CODES );

    nlohmann::json report = call( "route_net", { { "from", "R98.1" }, { "to", "R99.1" } } );

    BOOST_TEST_MESSAGE( report.dump() );
    BOOST_REQUIRE( report["completed"].get<bool>() );
    BOOST_CHECK_GE( checkGeometry( report ), 2 );
    BOOST_CHECK_EQUAL( report["newly_connected"].size(), 2u );

    for( const auto& v : DrcViolations( DRC_CODES ) )
        BOOST_CHECK_MESSAGE( baseline.count( v ), "new DRC error code " << std::get<0>( v ) );
}


BOOST_AUTO_TEST_CASE( NoPathDrawsNothing )
{
    wall( copper(), 30 );
    size_t tracks = m_board->Tracks().size();

    nlohmann::json report = call( "route_net", { { "net", "TEST_N" } } );

    BOOST_CHECK( !report["completed"].get<bool>() );
    BOOST_CHECK( !report["reason"].get<std::string>().empty() );
    BOOST_CHECK_EQUAL( m_board->Tracks().size(), tracks );
    BOOST_CHECK( m_commit.Empty() );
}


BOOST_AUTO_TEST_CASE( CancelStopsTheSearchAndDrawsNothing )
{
    // A dialog whose Cancel was pressed
    struct CANCELLED : PROGRESS_REPORTER_BASE
    {
        CANCELLED() : PROGRESS_REPORTER_BASE( 1 ) {}
        bool updateUI() override { return false; }
    } cancelled;

    int asked = 0;

    TOOL_PROGRESS::Source() = [&]( bool ) -> PROGRESS_REPORTER*
    {
        asked++;
        return &cancelled;
    };

    wall( copper(), 1.5 ); // a route that needs a search
    size_t tracks = m_board->Tracks().size();

    BOOST_CHECK_THROW( call( "route_net", { { "net", "TEST_N" } } ), TOOL_ERROR );
    TOOL_PROGRESS::Source() = nullptr;

    BOOST_CHECK_GT( asked, 0 );
    BOOST_CHECK_EQUAL( m_board->Tracks().size(), tracks );
    BOOST_CHECK( m_commit.Empty() );
}


BOOST_AUTO_TEST_CASE( DrawTrackRefusesShort )
{
    NETINFO_ITEM* a = newNet( wxS( "TEST_A" ) );
    newNet( wxS( "TEST_B" ) );
    addPart( wxS( "R98" ), wxS( "1k" ), VECTOR2I( mm( OX ), mm( OY ) ), { { "1", a, "passive", { 0, 0 } } } );

    size_t tracks = m_board->Tracks().size();

    BOOST_CHECK_EXCEPTION( call( "draw_track", drawArgs( "TEST_B", 0, -3, 3 ) ), TOOL_ERROR,
                           []( const TOOL_ERROR& e ) { return std::string( e.what() ).find( "route_net" ) != std::string::npos; } );
    BOOST_CHECK_EQUAL( m_board->Tracks().size(), tracks );
}


BOOST_AUTO_TEST_CASE( RoutesSeveralNetsShortestFirst )
{
    twoPads( newNet( wxS( "TEST_N" ) ) );
    NETINFO_ITEM* m = newNet( wxS( "TEST_M" ) );
    addPart( wxS( "R96" ), wxS( "1k" ), VECTOR2I( mm( OX ), mm( OY + 5 ) ), { { "1", m, "passive", { 0, 0 } } } );
    addPart( wxS( "R97" ), wxS( "1k" ), VECTOR2I( mm( OX + 3 ), mm( OY + 5 ) ), { { "1", m, "passive", { 0, 0 } } } );
    auto baseline = DrcViolations( DRC_CODES );

    nlohmann::json report = call( "route_net", { { "nets", { "TEST_N", "TEST_M" } } } );

    BOOST_TEST_MESSAGE( report.dump() );
    BOOST_REQUIRE( report["completed"].get<bool>() );
    BOOST_REQUIRE_EQUAL( report["nets"].size(), 2u );
    BOOST_CHECK_EQUAL( report["nets"][0]["net"], "TEST_M" );
    BOOST_CHECK_EQUAL( report["nets"][1]["net"], "TEST_N" );

    for( const auto& v : DrcViolations( DRC_CODES ) )
        BOOST_CHECK_MESSAGE( baseline.count( v ), "new DRC error code " << std::get<0>( v ) );

    BOOST_CHECK( call( "get_ratsnest", { { "net", "TEST_N" } } )["nets"].empty() );
    BOOST_CHECK( call( "get_ratsnest", { { "net", "TEST_M" } } )["nets"].empty() );
}


BOOST_AUTO_TEST_CASE( RouteBoardFromScratch )
{
    // Two crossing nets, a stray track of one of them to take up, and a locked track to keep
    blank();
    NETINFO_ITEM* a = newNet( wxS( "TEST_A" ) );
    NETINFO_ITEM* b = newNet( wxS( "TEST_B" ) );
    NETINFO_ITEM* c = newNet( wxS( "TEST_C" ) );
    pad( wxS( "R1" ), a, 0, 0 );
    pad( wxS( "R2" ), a, 10, 0 );
    pad( wxS( "R3" ), b, 5, -5 );
    pad( wxS( "R4" ), b, 5, 5 );
    pad( wxS( "R5" ), c, 0, 10 );
    pad( wxS( "R6" ), c, 10, 10 );
    draw( wxS( "TEST_A" ), { { mm( 0 ), mm( 0 ) }, { mm( 0 ), mm( 3 ) } }, 0.25 );
    auto locked = draw( wxS( "TEST_C" ), { { mm( 0 ), mm( 10 ) }, { mm( 10 ), mm( 10 ) } }, 0.25 );
    static_cast<PCB_TRACK*>( locked[0] )->SetLocked( true );
    auto baseline = DrcViolations( DRC_CODES );

    nlohmann::json report = call( "route_board", { { "mode", "from_scratch" }, { "time_s", 5 } } );

    BOOST_TEST_MESSAGE( report.dump() );
    BOOST_CHECK_EQUAL( report["completion_pct"].get<double>(), 100.0 );
    BOOST_CHECK_EQUAL( report["unrouted_count"], 0 );
    BOOST_CHECK( m_board->ResolveItem( locked[0]->m_Uuid, true ) == locked[0] );

    for( PCB_TRACK* t : m_board->Tracks() )
    {
        BOOST_CHECK_MESSAGE( t->GetStart() != VECTOR2I( mm( 0 ), mm( 3 ) ) && t->GetEnd() != VECTOR2I( mm( 0 ), mm( 3 ) ),
                             "the stray track is still there" );
    }

    for( const auto& v : DrcViolations( DRC_CODES ) )
        BOOST_CHECK_MESSAGE( baseline.count( v ), "new DRC error code " << std::get<0>( v ) );
}


BOOST_AUTO_TEST_CASE( RouteBoardRipsUpBlockingCopper )
{
    // TEST_B's wall blocks TEST_A on every layer; complete must take it up and route both
    blank();
    NETINFO_ITEM* a = newNet( wxS( "TEST_A" ) );
    NETINFO_ITEM* b = newNet( wxS( "TEST_B" ) );
    pad( wxS( "R1" ), a, 0, 0 );
    pad( wxS( "R2" ), a, 10, 0 );
    pad( wxS( "R3" ), b, 5, -4 );
    pad( wxS( "R4" ), b, 5, 4 );

    for( PCB_LAYER_ID layer : copper() )
        draw( wxS( "TEST_B" ), { { mm( 5 ), mm( -40 ) }, { mm( 5 ), mm( 40 ) } }, 0.25, false, layer );

    auto baseline = DrcViolations( DRC_CODES );

    nlohmann::json report = call( "route_board", { { "mode", "complete" }, { "time_s", 5 } } );

    BOOST_TEST_MESSAGE( report.dump() );
    BOOST_CHECK_EQUAL( report["unrouted_count"], 0 );
    BOOST_CHECK( call( "get_ratsnest", { { "net", "TEST_A" } } )["nets"].empty() );
    BOOST_CHECK( call( "get_ratsnest", { { "net", "TEST_B" } } )["nets"].empty() );

    for( const auto& v : DrcViolations( DRC_CODES ) )
        BOOST_CHECK_MESSAGE( baseline.count( v ), "new DRC error code " << std::get<0>( v ) );
}


BOOST_AUTO_TEST_CASE( RouteBoardKeepsOrdinaryLongRunsOffTheDiagonal )
{
    // Pads on opposite corners of a square: an ordinary net goes along the sides with 45 degree
    // corners, a crystal's net straight across
    blank();
    NETINFO_ITEM* a = newNet( wxS( "TEST_A" ) );
    NETINFO_ITEM* x = newNet( wxS( "XTAL_IN" ) );
    pad( wxS( "R1" ), a, 0, 0 );
    pad( wxS( "R2" ), a, 10, 10 );
    pad( wxS( "R3" ), x, 20, 0 );
    pad( wxS( "R4" ), x, 30, 10 );

    nlohmann::json report = call( "route_board", { { "mode", "from_scratch" }, { "time_s", 5 } } );

    BOOST_TEST_MESSAGE( report.dump() );
    BOOST_CHECK_EQUAL( report["unrouted_count"], 0 );

    std::map<wxString, double> slant; // the longest 45 degree segment of each net

    for( PCB_TRACK* t : m_board->Tracks() )
    {
        VECTOR2I d = t->GetEnd() - t->GetStart();

        if( std::abs( std::abs( d.x ) - std::abs( d.y ) ) < mm( 0.05 ) )
            slant[t->GetNetname()] = std::max( slant[t->GetNetname()], double( t->GetLength() ) );
    }

    BOOST_CHECK_LE( slant[wxS( "TEST_A" )], mm( 4 ) );
    BOOST_CHECK_GT( slant[wxS( "XTAL_IN" )], mm( 10 ) );
}


BOOST_AUTO_TEST_CASE( RouteBoardLeavesPouredNetsToTheirZone )
{
    // TEST_G has an unfilled zone: its pour, not tracks, connects its pads; each pad only gets a
    // via of its own on a short stub
    blank();
    NETINFO_ITEM* a = newNet( wxS( "TEST_A" ) );
    NETINFO_ITEM* g = newNet( wxS( "TEST_G" ) );
    pad( wxS( "R1" ), a, 0, 0 );
    pad( wxS( "R2" ), a, 10, 0 );
    pad( wxS( "R3" ), g, 0, 5 );
    pad( wxS( "R4" ), g, 10, 5 );

    ZONE* zone = new ZONE( m_board.get() );
    zone->SetLayer( B_Cu );
    zone->SetNet( g );
    zone->AppendCorner( VECTOR2I( mm( -5 ), mm( -5 ) ), -1 );
    zone->AppendCorner( VECTOR2I( mm( 15 ), mm( -5 ) ), -1 );
    zone->AppendCorner( VECTOR2I( mm( 15 ), mm( 10 ) ), -1 );
    zone->AppendCorner( VECTOR2I( mm( -5 ), mm( 10 ) ), -1 );
    m_board->Add( zone );
    m_board->BuildConnectivity();

    nlohmann::json report = call( "route_board", { { "mode", "from_scratch" }, { "time_s", 2 } } );

    BOOST_TEST_MESSAGE( report.dump() );
    BOOST_CHECK_EQUAL( report["plane_nets"], nlohmann::json::array( { "TEST_G" } ) );
    BOOST_CHECK_EQUAL( report["unrouted_count"], 0 );
    BOOST_CHECK( call( "get_ratsnest", { { "net", "TEST_A" } } )["nets"].empty() );

    BOOST_CHECK_EQUAL( report["stitch_vias"], 2 );

    for( PCB_TRACK* t : m_board->Tracks() )
    {
        BOOST_CHECK_MESSAGE( t->GetNetname() != wxS( "TEST_G" ) || t->GetLength() < mm( 2 ),
                             "a track was drawn on the poured net" );
    }
}


BOOST_AUTO_TEST_CASE( RouteBoardIgnoresTheSavedFillOfALocalPour )
{
    // A local pour's saved fill joins R1 and R2, but the wall across it is newer than that fill:
    // starting over must route TEST_A rather than trust a connection the next fill will cut
    auto p = []( double aX, double aY ) { return VECTOR2I( mm( aX ), mm( aY ) ); };
    blank();
    NETINFO_ITEM* a = newNet( wxS( "TEST_A" ) );
    newNet( wxS( "TEST_B" ) );
    pad( wxS( "R1" ), a, 0, 0 );
    pad( wxS( "R2" ), a, 10, 0 );

    PCB_SHAPE* edge = new PCB_SHAPE( m_board.get(), SHAPE_T::RECTANGLE );
    edge->SetLayer( Edge_Cuts );
    edge->SetStart( p( -20, -20 ) );
    edge->SetEnd( p( 80, 20 ) );
    m_board->Add( edge );

    ZONE* zone = new ZONE( m_board.get() );
    zone->SetLayer( F_Cu );
    zone->SetNet( a );

    for( VECTOR2I corner : { p( -10, -5 ), p( 20, -5 ), p( 20, 5 ), p( -10, 5 ) } )
        zone->AppendCorner( corner, -1 );

    m_board->Add( zone );
    m_board->BuildConnectivity();

    std::vector<ZONE*> zones = { zone };
    ZONE_FILLER( m_board.get(), nullptr ).Fill( zones, false, nullptr );

    PCB_TRACK* wall = new PCB_TRACK( m_board.get() );
    wall->SetLayer( F_Cu );
    wall->SetNet( m_board->FindNet( wxS( "TEST_B" ) ) );
    wall->SetWidth( mm( 0.5 ) );
    wall->SetStart( p( 5, -5 ) );
    wall->SetEnd( p( 5, 5 ) );
    wall->SetLocked( true );
    m_board->Add( wall );
    m_board->BuildConnectivity();

    call( "route_board", { { "mode", "from_scratch" }, { "time_s", 2 } } );

    BOOST_CHECK( std::any_of( m_board->Tracks().begin(), m_board->Tracks().end(),
                              []( PCB_TRACK* t ) { return t->GetNetname() == wxS( "TEST_A" ); } ) );
}


BOOST_AUTO_TEST_CASE( RouteBoardJoinsWhatTheTracksCutOffASmallPour )
{
    // A small local pour keeps its saved fill while routing, which joins R1 and R2 as if the wall
    // across it were not there: with the pour filled anew the two are apart, so they must be joined
    auto p = []( double aX, double aY ) { return VECTOR2I( mm( aX ), mm( aY ) ); };
    blank();
    NETINFO_ITEM* a = newNet( wxS( "TEST_A" ) );
    newNet( wxS( "TEST_B" ) );
    pad( wxS( "R1" ), a, 0, 0 );
    pad( wxS( "R2" ), a, 10, 0 );

    PCB_SHAPE* edge = new PCB_SHAPE( m_board.get(), SHAPE_T::RECTANGLE );
    edge->SetLayer( Edge_Cuts );
    edge->SetStart( p( -20, -20 ) );
    edge->SetEnd( p( 80, 20 ) );
    m_board->Add( edge );

    ZONE* zone = new ZONE( m_board.get() );
    zone->SetLayer( F_Cu );
    zone->SetNet( a );

    for( VECTOR2I corner : { p( -2, -2 ), p( 12, -2 ), p( 12, 2 ), p( -2, 2 ) } )
        zone->AppendCorner( corner, -1 );

    m_board->Add( zone );
    m_board->BuildConnectivity();

    std::vector<ZONE*> zones = { zone };
    ZONE_FILLER( m_board.get(), nullptr ).Fill( zones, false, nullptr );

    PCB_TRACK* wall = new PCB_TRACK( m_board.get() );
    wall->SetLayer( F_Cu );
    wall->SetNet( m_board->FindNet( wxS( "TEST_B" ) ) );
    wall->SetWidth( mm( 0.5 ) );
    wall->SetStart( p( 5, -5 ) );
    wall->SetEnd( p( 5, 5 ) );
    wall->SetLocked( true );
    m_board->Add( wall );
    m_board->BuildConnectivity();

    nlohmann::json report = call( "route_board", { { "mode", "from_scratch" }, { "time_s", 2 } } );

    BOOST_TEST_MESSAGE( report.dump() );
    BOOST_CHECK_EQUAL( report["unrouted_count"], 0 );

    ZONE_FILLER( m_board.get(), nullptr ).Fill( zones, false, nullptr );
    m_board->BuildConnectivity();
    BOOST_CHECK( connected( wxS( "TEST_A" ) ) );
}


BOOST_AUTO_TEST_CASE( ASearchKnowsWhereItNeedsAVia )
{
    // A track from edge to edge walls the pins off on their layer: the search goes under it at once, and does not look at
    // the whole of that layer first
    blank();
    NETINFO_ITEM* a = newNet( wxS( "TEST_A" ) );
    const double  half = 10, side = 8;
    const size_t  MOST_STEPS = 4000000; ///< drawing the grid takes 2.7 million, a look at all of the layer as much again
    pad( wxS( "R1" ), a, -side, 0 );
    pad( wxS( "R2" ), a, side, 0 );

    PCB_TRACK* wall = new PCB_TRACK( m_board.get() );
    wall->SetLayer( F_Cu );
    wall->SetNet( newNet( wxS( "TEST_WALL" ) ) );
    wall->SetWidth( mm( 0.5 ) );
    wall->SetStart( VECTOR2I( 0, mm( -half ) ) );
    wall->SetEnd( VECTOR2I( 0, mm( half ) ) );
    m_board->Add( wall );

    PCB_SHAPE* outline = new PCB_SHAPE( m_board.get(), SHAPE_T::RECTANGLE );
    outline->SetLayer( Edge_Cuts );
    outline->SetStart( VECTOR2I( mm( -half ), mm( -half ) ) );
    outline->SetEnd( VECTOR2I( mm( half ), mm( half ) ) );
    m_board->Add( outline );
    m_board->BuildConnectivity();

    const std::vector<PAD*> pads = m_board->GetPads();
    NET_ROUTER              router( *m_board, *a, {} );
    const size_t            before = SearchSteps();
    const NET_ROUTE         route = router.Route( *pads[0], pads[0]->GetPosition(), *pads[1], pads[1]->GetPosition() );

    BOOST_CHECK_LT( SearchSteps() - before, MOST_STEPS );
    BOOST_CHECK_MESSAGE( route.failure.empty(), route.failure );
    BOOST_CHECK_EQUAL( std::ranges::count_if( route.built.items, []( const auto& i ) { return i->Type() == PCB_VIA_T; } ), 2 );
}


BOOST_AUTO_TEST_CASE( ANetWithARoadIsRoutedAlongIt )
{
    // The way straight across is free, the road goes round 20 mm to the side
    auto p = []( double aX, double aY ) { return VECTOR2I( mm( aX ), mm( aY ) ); };
    blank();
    NETINFO_ITEM* a = newNet( wxS( "TEST_A" ) );
    newNet( wxS( "TEST_B" ) );
    pad( wxS( "R1" ), a, 0, 0 );
    pad( wxS( "R2" ), a, 20, 0 );

    PCB_SHAPE* edge = new PCB_SHAPE( m_board.get(), SHAPE_T::RECTANGLE );
    edge->SetLayer( Edge_Cuts );
    edge->SetStart( p( -10, -10 ) );
    edge->SetEnd( p( 30, 30 ) );
    m_board->Add( edge );
    m_board->BuildConnectivity();

    const std::vector<PAD*>       pads = m_board->GetPads();
    const std::vector<GIVEN_ROAD> roads = {
        { { a->GetNetCode() }, { { F_Cu, SHAPE_LINE_CHAIN( { p( 0, 0 ), p( 0, 20 ), p( 20, 20 ), p( 20, 0 ) } ) } } }
    };

    auto route = [&]( bool aMayLeave )
    {
        NET_ROUTER router( *m_board, *a, {} );
        router.SetRoads( roads, aMayLeave );
        return router.Route( *pads[0], pads[0]->GetPosition(), *pads[1], pads[1]->GetPosition() );
    };

    // Whether the route goes along the far side of the road, and none of it across the middle
    auto along = [&]( const NET_ROUTE& aRoute )
    {
        const BOX2I middle( p( 3, -10 ), p( 14, 25 ) );
        bool        far = false;

        for( const auto& item : aRoute.built.items )
        {
            const SEG seg( static_cast<PCB_TRACK*>( item.get() )->GetStart(), static_cast<PCB_TRACK*>( item.get() )->GetEnd() );

            if( SHAPE_RECT( middle ).Collide( seg ) )
                return false;

            far |= seg.Distance( p( 10, 20 ) ) < mm( 2 );
        }

        return far;
    };

    NET_ROUTE kept = route( false );

    BOOST_CHECK_MESSAGE( kept.failure.empty(), kept.failure );
    BOOST_CHECK( along( kept ) );

    // With a wall across the road there is no way on it: the net leaves it only where it may
    for( PCB_LAYER_ID layer : copper() )
        draw( wxS( "TEST_B" ), { p( 10, 14 ), p( 10, 26 ) }, 0.25, false, layer );

    m_board->BuildConnectivity();

    BOOST_CHECK( !route( false ).failure.empty() );

    NET_ROUTE left = route( true );

    BOOST_CHECK_MESSAGE( left.failure.empty(), left.failure );
    BOOST_CHECK( !along( left ) );
}


BOOST_AUTO_TEST_CASE( RouteBoardTracksAPlanePadThePourDoesNotReach )
{
    // R1 sits well past the edge of its plane: a via there would reach nothing, a track to R2 does
    blank();
    NETINFO_ITEM* g = newNet( wxS( "TEST_G" ) );
    pad( wxS( "R1" ), g, 0, 0 );
    pad( wxS( "R2" ), g, 15, 0 );

    PCB_SHAPE* edge = new PCB_SHAPE( m_board.get(), SHAPE_T::RECTANGLE );
    edge->SetLayer( Edge_Cuts );
    edge->SetStart( VECTOR2I( mm( -20 ), mm( -20 ) ) );
    edge->SetEnd( VECTOR2I( mm( 40 ), mm( 20 ) ) );
    m_board->Add( edge );

    ZONE* zone = new ZONE( m_board.get() );
    zone->SetLayer( B_Cu );
    zone->SetNet( g );

    for( auto [x, y] : { std::pair{ 10, -8 }, { 30, -8 }, { 30, 8 }, { 10, 8 } } )
        zone->AppendCorner( VECTOR2I( mm( x ), mm( y ) ), -1 );

    m_board->Add( zone );
    m_board->BuildConnectivity();

    nlohmann::json report = call( "route_board", { { "mode", "from_scratch" }, { "time_s", 2 } } );

    BOOST_TEST_MESSAGE( report.dump() );
    BOOST_CHECK_EQUAL( report["unrouted_count"], 0 );

    for( PCB_TRACK* t : m_board->Tracks() )
    {
        BOOST_CHECK_MESSAGE( t->Type() != PCB_VIA_T || zone->Outline()->Contains( t->GetPosition() ),
                             "a via of the plane lies outside it" );
    }

    std::vector<ZONE*> zones = { zone };
    ZONE_FILLER( m_board.get(), nullptr ).Fill( zones, false, nullptr );
    m_board->BuildConnectivity();
    BOOST_CHECK( connected( wxS( "TEST_G" ) ) );
}


BOOST_AUTO_TEST_CASE( RouteBoardRoutesAHemmedInPlanePadToAFartherVia )
{
    // No via may sit within 2.5 mm of R1, past the reach of a straight stub
    blank();
    NETINFO_ITEM* g = newNet( wxS( "TEST_G" ) );
    pad( wxS( "R1" ), g, 0, 0 );

    auto area = [&]( double aHalf )
    {
        ZONE* zone = new ZONE( m_board.get() );
        zone->SetLayer( B_Cu );

        for( auto [x, y] : { std::pair{ -1, -1 }, { 1, -1 }, { 1, 1 }, { -1, 1 } } )
            zone->AppendCorner( VECTOR2I( mm( x * aHalf ), mm( y * aHalf ) ), -1 );

        m_board->Add( zone );
        return zone;
    };

    area( 8 )->SetNet( g );

    ZONE* keepout = area( 2.5 );
    keepout->SetIsRuleArea( true );
    keepout->SetDoNotAllowVias( true );
    m_board->BuildConnectivity();

    nlohmann::json report = call( "route_board", { { "mode", "from_scratch" }, { "time_s", 2 } } );

    BOOST_TEST_MESSAGE( report.dump() );
    BOOST_CHECK( !report.contains( "unreached_plane_pads" ) || report["unreached_plane_pads"].empty() );
    BOOST_CHECK_EQUAL( report["stitch_vias"], 1 );
}


BOOST_AUTO_TEST_CASE( RouteBoardMovesSignalsToGiveAPlanePadItsVia )
{
    // Two signals run straight past R1, too close together for a via anywhere between them
    blank();
    NETINFO_ITEM* g = newNet( wxS( "TEST_G" ) );
    NETINFO_ITEM* a = newNet( wxS( "TEST_A" ) );
    NETINFO_ITEM* c = newNet( wxS( "TEST_B" ) );
    pad( wxS( "R1" ), g, 0, 0 );
    m_board->FindFootprintByReference( wxS( "R1" ) )->Pads().front()->SetSize( PADSTACK::ALL_LAYERS,
                                                                               { mm( 0.5 ), mm( 0.5 ) } );
    m_board->GetDesignSettings().m_NetSettings->GetDefaultNetclass()->SetViaDiameter( mm( 0.9 ) );
    pad( wxS( "R2" ), a, -20, 0.6 );
    pad( wxS( "R3" ), a, 20, 0.6 );
    pad( wxS( "R4" ), c, -20, -0.6 );
    pad( wxS( "R5" ), c, 20, -0.6 );

    ZONE* zone = new ZONE( m_board.get() );
    zone->SetLayerSet( LSET( { F_Cu, B_Cu } ) ); // poured on R1's side too: no via before the signals
    zone->SetNet( g );

    for( auto [x, y] : { std::pair{ -24, -6 }, { 24, -6 }, { 24, 6 }, { -24, 6 } } )
        zone->AppendCorner( VECTOR2I( mm( x ), mm( y ) ), -1 );

    m_board->Add( zone );
    m_board->BuildConnectivity();

    nlohmann::json report = call( "route_board", { { "mode", "from_scratch" }, { "time_s", 5 } } );

    BOOST_TEST_MESSAGE( report.dump() );
    BOOST_CHECK_EQUAL( report["unrouted_count"], 0 );
    BOOST_CHECK( !report.contains( "unreached_plane_pads" ) || report["unreached_plane_pads"].empty() );
}


BOOST_AUTO_TEST_CASE( RouteBoardMovesOnlyThePieceBesideAPlanePad )
{
    // As above, both signals laid already, and TEST_A goes on past R3 to R6: that piece is not in the way of the via
    const double far = 20, beside = 0.6, on = 10;

    blank();
    NETINFO_ITEM* g = newNet( wxS( "TEST_G" ) );
    NETINFO_ITEM* a = newNet( wxS( "TEST_A" ) );
    NETINFO_ITEM* c = newNet( wxS( "TEST_B" ) );
    pad( wxS( "R1" ), g, 0, 0 );
    m_board->FindFootprintByReference( wxS( "R1" ) )->Pads().front()->SetSize( PADSTACK::ALL_LAYERS, { mm( 0.5 ), mm( 0.5 ) } );
    m_board->GetDesignSettings().m_NetSettings->GetDefaultNetclass()->SetViaDiameter( mm( 0.9 ) );
    pad( wxS( "R2" ), a, -far, beside );
    pad( wxS( "R3" ), a, far, beside );
    pad( wxS( "R6" ), a, far, on );
    pad( wxS( "R4" ), c, -far, -beside );
    pad( wxS( "R5" ), c, far, -beside );

    draw( wxS( "TEST_A" ), { { mm( -far ), mm( beside ) }, { mm( far ), mm( beside ) } }, 0.25 );
    draw( wxS( "TEST_B" ), { { mm( -far ), mm( -beside ) }, { mm( far ), mm( -beside ) } }, 0.25 );
    draw( wxS( "TEST_A" ), { { mm( far ), mm( beside ) }, { mm( far ), mm( on ) } }, 0.25 );
    const KIID past = m_board->Tracks().front()->m_Uuid; // the newest is the first

    ZONE* zone = new ZONE( m_board.get() );
    zone->SetLayerSet( LSET( { F_Cu, B_Cu } ) );
    zone->SetNet( g );

    for( auto [x, y] : { std::pair{ -24, -6 }, { 24, -6 }, { 24, 14 }, { -24, 14 } } )
        zone->AppendCorner( VECTOR2I( mm( x ), mm( y ) ), -1 );

    m_board->Add( zone );
    m_board->BuildConnectivity();

    nlohmann::json report = call( "route_board", { { "mode", "improve" }, { "time_s", 5 } } );

    BOOST_TEST_MESSAGE( report.dump() );
    BOOST_CHECK_EQUAL( report["unrouted_count"], 0 );
    BOOST_CHECK( !report.contains( "unreached_plane_pads" ) || report["unreached_plane_pads"].empty() );
    BOOST_CHECK( std::ranges::any_of( m_board->Tracks(), [&]( PCB_TRACK* t ) { return t->m_Uuid == past; } ) );
}


BOOST_AUTO_TEST_CASE( RouteBoardCutsATrackInTheWayOpenOnlyThere )
{
    // TEST_B's track, laid well round the straight way between its pads, cuts TEST_G's pour in two, and only where
    // they cross is there room to change layer: it hops there and stays as it was elsewhere
    blank();
    NETINFO_ITEM* g = newNet( wxS( "TEST_G" ) );
    NETINFO_ITEM* n = newNet( wxS( "TEST_B" ) );
    pad( wxS( "R1" ), g, 0, 0 );
    pad( wxS( "R2" ), g, 30, 0 );
    pad( wxS( "R3" ), n, 25, -38 );
    pad( wxS( "R4" ), n, 25, 38 );
    draw( wxS( "TEST_B" ), { { mm( 25 ), mm( -38 ) }, { mm( 15 ), mm( -28 ) }, { mm( 15 ), mm( 28 ) }, { mm( 25 ), mm( 38 ) } }, 0.25 );

    auto area = [&]( const LSET& aLayers, double aLeft, double aTop, double aRight, double aBottom )
    {
        ZONE* zone = new ZONE( m_board.get() );
        zone->SetLayerSet( aLayers );

        for( auto [x, y] : { std::pair{ aLeft, aTop }, { aRight, aTop }, { aRight, aBottom }, { aLeft, aBottom } } )
            zone->AppendCorner( VECTOR2I( mm( x ), mm( y ) ), -1 );

        m_board->Add( zone );
        return zone;
    };

    LSET inside = LSET::AllCuMask( m_board->GetCopperLayerCount() );
    inside.reset( F_Cu );
    ZONE* pour = area( LSET( { F_Cu } ), -5, -5, 35, 5 );
    pour->SetNet( g );
    pour->SetLocalClearance( mm( 0.2 ) );

    for( ZONE* keepout : { area( inside, -20, -60, 14.6, 60 ), area( inside, 15.4, -60, 50, 60 ), area( LSET( { F_Cu } ), 15.6, -5, 29.2, 5 ) } )
    {
        keepout->SetIsRuleArea( true );
        keepout->SetDoNotAllowTracks( true );
        keepout->SetDoNotAllowVias( true );
    }

    m_board->BuildConnectivity();

    nlohmann::json report = call( "route_board", { { "mode", "complete" }, { "time_s", 20 } } );

    BOOST_TEST_MESSAGE( report.dump() );
    BOOST_CHECK_EQUAL( report["unrouted_count"], 0 );
    BOOST_CHECK( call( "get_ratsnest", { { "net", "TEST_B" } } )["nets"].empty() );

    double stayed = 0;

    for( PCB_TRACK* t : m_board->Tracks() )
    {
        if( t->GetNet() == n && t->GetStart().x == mm( 15 ) && t->GetEnd().x == mm( 15 ) && t->IsOnLayer( F_Cu ) )
            stayed += t->GetLength();
    }

    BOOST_CHECK_GT( stayed, mm( 45 ) );
}


BOOST_AUTO_TEST_CASE( RouteBoardPlansLanesRoundThePlaneVias )
{
    // R1 sits between the straight ways of TEST_A and TEST_C, and its via down to the inner plane fits between
    // them only when they make room: the lanes are planned round it, so both are laid as planned
    blank();
    NETINFO_ITEM* g = newNet( wxS( "TEST_G" ) );
    NETINFO_ITEM* a = newNet( wxS( "TEST_A" ) );
    NETINFO_ITEM* c = newNet( wxS( "TEST_C" ) );
    pad( wxS( "R1" ), g, 0, 0 );
    m_board->FindFootprintByReference( wxS( "R1" ) )->Pads().front()->SetSize( PADSTACK::ALL_LAYERS,
                                                                               { mm( 0.5 ), mm( 0.5 ) } );
    m_board->GetDesignSettings().m_NetSettings->GetDefaultNetclass()->SetViaDiameter( mm( 0.9 ) );
    pad( wxS( "R2" ), a, -20, 0.6 );
    pad( wxS( "R3" ), a, 20, 0.6 );
    pad( wxS( "R4" ), c, -20, -0.6 );
    pad( wxS( "R5" ), c, 20, -0.6 );

    ZONE* zone = new ZONE( m_board.get() );
    zone->SetLayerSet( LSET( { In1_Cu } ) );
    zone->SetNet( g );

    for( auto [x, y] : { std::pair{ -24, -6 }, { 24, -6 }, { 24, 6 }, { -24, 6 } } )
        zone->AppendCorner( VECTOR2I( mm( x ), mm( y ) ), -1 );

    m_board->Add( zone );
    m_board->BuildConnectivity();

    nlohmann::json report = call( "route_board", { { "mode", "from_scratch" }, { "time_s", 5 } } );

    BOOST_TEST_MESSAGE( report.dump() );
    BOOST_CHECK_EQUAL( report["unrouted_count"], 0 );
    BOOST_CHECK_EQUAL( report["lanes"]["placed"], 2 );
    BOOST_CHECK( !report.contains( "unreached_plane_pads" ) || report["unreached_plane_pads"].empty() );
}


BOOST_AUTO_TEST_CASE( RouteBoardLaysEachNetAtTheWidthOfItsClass )
{
    // TEST_W asks for a wide track: it gets it all the way where its pins stand alone, and is as wide as its
    // pin only beside the next pins of a fine row
    const int WIDE = mm( 0.6 );
    const int PIN = mm( 0.25 );

    NETINFO_ITEM* w = newNet( wxS( "TEST_W" ) );
    NETINFO_ITEM* a = newNet( wxS( "TEST_A" ) );
    NETINFO_ITEM* c = newNet( wxS( "TEST_C" ) );

    for( bool fine : { false, true } )
    {
        blank();

        const std::shared_ptr<NET_SETTINGS>& settings = m_board->GetDesignSettings().m_NetSettings;
        auto                                 wide = std::make_shared<NETCLASS>( wxS( "Wide" ) );
        wide->SetTrackWidth( WIDE );
        settings->SetNetclass( wxS( "Wide" ), wide );
        settings->SetNetclassPatternAssignment( wxS( "TEST_W" ), wxS( "Wide" ) );

        const int usual = settings->GetDefaultNetclass()->GetTrackWidth();

        for( auto [ref, x, side] : { std::tuple{ "U90", 0.0, 1.0 }, std::tuple{ "U91", 20.0, -1.0 } } )
        {
            const double pitch = fine ? 0.5 : 2;

            addPart( ref, wxS( "IC" ), at( x, 0 ),
                     { { "1", a, "passive", { 0, mm( -pitch ) } }, { "2", w, "passive", { 0, 0 } }, { "3", c, "passive", { 0, mm( pitch ) } },
                       { "4", nullptr, "passive", { mm( -4 * side ), mm( -pitch ) } }, { "5", nullptr, "passive", { mm( -4 * side ), 0 } },
                       { "6", nullptr, "passive", { mm( -4 * side ), mm( pitch ) } } } );

            if( fine )
            {
                for( PAD* pad : m_board->FindFootprintByReference( ref )->Pads() )
                    pad->SetSize( PADSTACK::ALL_LAYERS, { mm( 0.8 ), PIN } );
            }
        }

        PCB_SHAPE* edge = new PCB_SHAPE( m_board.get(), SHAPE_T::RECTANGLE );
        edge->SetLayer( Edge_Cuts );
        edge->SetStart( at( -8, -8 ) );
        edge->SetEnd( at( 28, 8 ) );
        m_board->Add( edge );

        m_board->BuildConnectivity();

        nlohmann::json report = call( "route_board", { { "mode", "from_scratch" }, { "time_s", 5 } } );

        BOOST_TEST_MESSAGE( report.dump() );
        BOOST_CHECK_EQUAL( report["unrouted_count"], 0 );
        BOOST_CHECK_EQUAL( report["lanes"]["placed"], 3 );

        double atWidth = 0;

        for( PCB_TRACK* t : m_board->Tracks() )
        {
            if( t->GetNet() != w )
                BOOST_CHECK_EQUAL( t->GetWidth(), usual );
            else if( t->GetWidth() == WIDE )
                atWidth += t->GetLength();
            else
                BOOST_CHECK( fine && t->GetWidth() >= std::min( PIN, usual ) );
        }

        BOOST_CHECK_GT( atWidth, mm( 17 ) );
    }
}


BOOST_AUTO_TEST_CASE( RouteBoardLaysPairsSideBySide )
{
    // A pair runs from a chip through two series resistors to the next chip.  Either half has nets of its own, one
    // named DP/DM.  A second run leaves it as it is, and takes up one whose nets were drawn apart
    const double PITCH = 1;

    NETINFO_ITEM* p = newNet( wxS( "TEST_DP" ) );
    NETINFO_ITEM* m = newNet( wxS( "TEST_DM" ) );
    NETINFO_ITEM* rp = newNet( wxS( "TEST_R_P" ) );
    NETINFO_ITEM* rn = newNet( wxS( "TEST_R_N" ) );

    blank();

    addPart( "U90", wxS( "IC" ), at( 0, 0 ),
             { { "1", p, "passive", { 0, 0 } }, { "2", m, "passive", { 0, mm( PITCH ) } }, { "3", nullptr, "passive", { mm( -4 ), 0 } } } );
    addPart( "R90", wxS( "22" ), at( 12, 0 ), { { "1", p, "passive", { 0, 0 } }, { "2", rp, "passive", { mm( PITCH ), 0 } } } );
    addPart( "R91", wxS( "22" ), at( 12, PITCH ), { { "1", m, "passive", { 0, 0 } }, { "2", rn, "passive", { mm( PITCH ), 0 } } } );
    addPart( "U91", wxS( "IC" ), at( 25, 0 ),
             { { "1", rp, "passive", { 0, 0 } }, { "2", rn, "passive", { 0, mm( PITCH ) } }, { "3", nullptr, "passive", { mm( 4 ), 0 } } } );

    PCB_SHAPE* edge = new PCB_SHAPE( m_board.get(), SHAPE_T::RECTANGLE );
    edge->SetLayer( Edge_Cuts );
    edge->SetStart( at( -8, -8 ) );
    edge->SetEnd( at( 33, 9 ) );
    m_board->Add( edge );

    // TEST_R_P and TEST_R_N go apart, round opposite sides
    draw( wxS( "TEST_R_P" ), { at( 13, 0 ), at( 13, -6 ), at( 25, -6 ), at( 25, 0 ) }, 0.25 );
    draw( wxS( "TEST_R_N" ), { at( 13, PITCH ), at( 13, 7 ), at( 25, 7 ), at( 25, PITCH ) }, 0.25 );
    m_board->BuildConnectivity();

    std::set<KIID> laid;

    for( int run : { 0, 1 } )
    {
        nlohmann::json report = call( "route_board", { { "mode", "from_scratch" }, { "time_s", 5 } } );

        BOOST_TEST_MESSAGE( report.dump() );
        BOOST_CHECK_EQUAL( report["unrouted_count"], 0 );
        BOOST_CHECK( !report.contains( "pairs_apart" ) );

        std::set<KIID> now;

        for( PCB_TRACK* t : m_board->Tracks() )
        {
            now.insert( t->m_Uuid );
            BOOST_CHECK( t->GetPosition().y > at( 0, -2 ).y && t->GetPosition().y < at( 0, PITCH + 2 ).y );
        }

        if( run )
            BOOST_CHECK( now == laid );

        laid = now;
    }
}


BOOST_AUTO_TEST_CASE( RouteBoardRoutesAPairWithNoWaySideBySide )
{
    // Its two nets start on opposite sides of a chip and end at a pad row of the other order, on one layer only
    // round the chip: routed all the same, as two nets.  A crystal's two nets are no pair to begin with
    NETINFO_ITEM* p = newNet( wxS( "TEST_P" ) );
    NETINFO_ITEM* n = newNet( wxS( "TEST_N" ) );

    for( bool crystal : { false, true } )
    {
        blank();

        addPart( "U90", wxS( "IC" ), at( 0, 0 ),
                 { { "1", p, "passive", { mm( -6 ), 0 } }, { "2", n, "passive", { mm( 6 ), 0 } }, { "3", nullptr, "passive", { 0, mm( 3 ) } },
                   { "4", nullptr, "passive", { 0, mm( -3 ) } } } );
        addPart( crystal ? "Y91" : "U91", crystal ? wxS( "40MHz" ) : wxS( "IC" ), at( 0, 12 ),
                 { { "1", n, "passive", { mm( -6 ), 0 } }, { "2", p, "passive", { mm( 6 ), 0 } }, { "3", nullptr, "passive", { 0, mm( 3 ) } } } );
        m_board->BuildConnectivity();

        nlohmann::json report = call( "route_board", { { "mode", "from_scratch" }, { "time_s", 5 } } );

        BOOST_TEST_MESSAGE( report.dump() );
        BOOST_CHECK_EQUAL( report["unrouted_count"], 0 );
        BOOST_REQUIRE_EQUAL( report.contains( "pairs_apart" ), !crystal );

        if( !crystal )
            BOOST_CHECK_EQUAL( report["pairs_apart"][0][0], "TEST_P" );
    }
}


BOOST_AUTO_TEST_CASE( PairPlacesLeavesOutPartsToGround )
{
    NETINFO_ITEM* p = newNet( wxS( "TEST_P" ) );
    NETINFO_ITEM* n = newNet( wxS( "TEST_N" ) );
    NETINFO_ITEM* q = newNet( wxS( "TEST_Q" ) );

    blank();

    addPart( "U90", wxS( "IC" ), at( 0, 0 ), { { "1", p, "passive", { 0, 0 } }, { "2", n, "passive", { 0, mm( 1 ) } } } );

    for( auto [ref, y, own, far] : { std::tuple{ "C90", 0.0, p, net( wxS( "GND" ) ) }, std::tuple{ "C91", 1.0, n, net( wxS( "GND" ) ) },
                                     std::tuple{ "R90", 6.0, p, q }, std::tuple{ "R91", 7.0, n, q }, std::tuple{ "R92", 20.0, n, q } } )
        addPart( ref, wxS( "x" ), at( 8, y ), { { "1", own, "passive", { 0, 0 } }, { "2", far, "passive", { mm( 1 ), 0 } } } );

    std::vector<std::vector<PAD*>> places = PairPlaces( *m_board, p->GetNetCode(), n->GetNetCode() );

    BOOST_REQUIRE_EQUAL( places.size(), 2u );
    BOOST_CHECK( places[1][0]->GetParentFootprint()->GetReference() == wxS( "R90" ) );
    BOOST_CHECK( places[1][1]->GetParentFootprint()->GetReference() == wxS( "R91" ) );
}


BOOST_AUTO_TEST_CASE( RouteBoardKeepsPlaneViasOffTheRoads )
{
    // R1 sits over a road of which only the middle lane is in use: its via down to the inner plane
    // goes past all of them, not into the first free one, however wide the road is
    blank();
    NETINFO_ITEM* g = newNet( wxS( "TEST_G" ) );
    NETINFO_ITEM* a = newNet( wxS( "TEST_A" ) );
    nlohmann::json nets = { "TEST_A" };

    for( int count : { 5, 11 } )
    {
        blank();

        for( int n = int( nets.size() ); n < count; ++n )
        {
            const std::string name = "TEST_" + std::to_string( n );
            newNet( wxString::FromUTF8( name ) );
            nets.push_back( name );
        }

        pad( wxS( "R1" ), g, 0, 0.6 );
        m_board->FindFootprintByReference( wxS( "R1" ) )->Pads().front()->SetSize( PADSTACK::ALL_LAYERS,
                                                                                   { mm( 0.5 ), mm( 0.5 ) } );
        pad( wxS( "R2" ), a, -20, 0 );
        pad( wxS( "R3" ), a, 20, 0 );

        ZONE* zone = new ZONE( m_board.get() );
        zone->SetLayerSet( LSET( { In1_Cu } ) );
        zone->SetNet( g );

        for( auto [x, y] : { std::pair{ -24, -6 }, { 24, -6 }, { 24, 6 }, { -24, 6 } } )
            zone->AppendCorner( VECTOR2I( mm( x ), mm( y ) ), -1 );

        m_board->Add( zone );
        m_board->BuildConnectivity();

        const nlohmann::json road = { { "nets", nets },
                                      { "path", { { { "layer", "B.Cu" }, { "points", { { -18, 0 }, { 18, 0 } } } } } } };

        nlohmann::json report = call( "route_board", { { "mode", "from_scratch" }, { "time_s", 5 }, { "roads", { road } } } );

        BOOST_TEST_MESSAGE( report.dump() );
        BOOST_CHECK_EQUAL( report["unrouted_count"], 0 );

        const NETCLASS& usual = *m_board->GetDesignSettings().m_NetSettings->GetDefaultNetclass();
        const int       outermost = count / 2 * LanePitch( usual.GetTrackWidth(), usual.GetClearance(), usual.GetViaDiameter() );
        int             vias = 0;

        for( PCB_TRACK* t : m_board->Tracks() )
        {
            if( t->Type() != PCB_VIA_T || t->GetNet() != g )
                continue;

            ++vias;
            BOOST_CHECK_GT( std::abs( t->GetPosition().y ), outermost + usual.GetViaDiameter() / 2 );
        }

        BOOST_CHECK_EQUAL( vias, 1 );
    }
}


BOOST_AUTO_TEST_CASE( RouteBoardKeepsPlaneStubsOutOfRoads )
{
    // R1 lies over a wide road, beside a narrow one on its own layer.  The nearest free spot for its via is past the
    // narrow one, but the track to it would wall that road off: it goes past the wide one, under which nothing runs
    blank();
    NETINFO_ITEM* g = newNet( wxS( "TEST_G" ) );
    NETINFO_ITEM* a = newNet( wxS( "TEST_A" ) );

    auto netsOf = [&]( const std::string& aFirst, int aCount )
    {
        nlohmann::json nets = { "TEST_" + aFirst };

        for( int n = 1; n < aCount; ++n )
        {
            nets.push_back( "TEST_" + aFirst + std::to_string( n ) );
            newNet( wxString::FromUTF8( nets.back().get<std::string>() ) );
        }

        return nets;
    };

    const int NARROW = 3, WIDE = 9;

    newNet( wxS( "TEST_B" ) );
    const nlohmann::json narrow = netsOf( "B", NARROW ), wide = netsOf( "A", WIDE );
    const NETCLASS&      usual = *m_board->GetDesignSettings().m_NetSettings->GetDefaultNetclass();
    const int            pitch = LanePitch( usual.GetTrackWidth(), usual.GetClearance(), usual.GetViaDiameter() );
    const double         mmPitch = pcbIUScale.IUTomm( pitch );
    const double         below = 0.6 + mmPitch * ( NARROW + 1 ) / 2, above = 0.6 - mmPitch * ( WIDE - 1 ) / 2;

    pad( wxS( "R1" ), g, 0, 0 );
    m_board->FindFootprintByReference( wxS( "R1" ) )->Pads().front()->SetSize( PADSTACK::ALL_LAYERS, { mm( 0.5 ), mm( 0.5 ) } );
    pad( wxS( "R2" ), a, -20, above );
    pad( wxS( "R3" ), a, 20, above );

    ZONE* zone = new ZONE( m_board.get() );
    zone->SetLayerSet( LSET( { In1_Cu } ) );
    zone->SetNet( g );

    for( auto [x, y] : { std::pair{ -24, -12 }, { 24, -12 }, { 24, 12 }, { -24, 12 } } )
        zone->AppendCorner( VECTOR2I( mm( x ), mm( y ) ), -1 );

    m_board->Add( zone );
    m_board->BuildConnectivity();

    auto road = []( const nlohmann::json& aNets, const char* aLayer, double aAt )
    {
        return nlohmann::json{ { "nets", aNets },
                               { "path", { { { "layer", aLayer }, { "points", { { -18, aAt }, { 18, aAt } } } } } } };
    };

    nlohmann::json report = call( "route_board", { { "mode", "from_scratch" }, { "time_s", 5 },
                                                   { "roads", { road( narrow, "F.Cu", below ), road( wide, "B.Cu", above ) } } } );

    BOOST_TEST_CONTEXT( report.dump() )
    {
        BOOST_CHECK_EQUAL( report["unrouted_count"], 0 );

        for( PCB_TRACK* t : m_board->Tracks() )
        {
            if( t->GetNet() == g )
                BOOST_CHECK_LT( std::max( t->GetStart().y, t->GetEnd().y ), mm( below ) - pitch );
        }
    }
}


BOOST_AUTO_TEST_CASE( RouteBoardGivesAPlanePadOneVia )
{
    // The ground pin of U1 sits over a road, with a pour on its own layer.  The first spot past the road is farther off
    // than a fast return allows without a track: a via there would not serve the pin, and it would get another one
    blank();
    NETINFO_ITEM*  g = newNet( wxS( "TEST_G" ) );
    NETINFO_ITEM*  a = newNet( wxS( "TEST_A" ) );
    nlohmann::json nets = { "TEST_A" };

    for( int n = 1; n < 7; ++n )
    {
        const std::string name = "TEST_" + std::to_string( n );
        newNet( wxString::FromUTF8( name ) );
        nets.push_back( name );
    }

    addPart( wxS( "U1" ), wxS( "chip" ), { 0, 0 },
             { { "1", g, "power_in", { 0, mm( 0.6 ) } },
               { "2", net( wxS( "TEST_1" ) ), "passive", { mm( -1.5 ), mm( -5 ) } },
               { "3", net( wxS( "TEST_2" ) ), "passive", { mm( 1.5 ), mm( -5 ) } } } );
    pad( wxS( "R2" ), a, -20, 0 );
    pad( wxS( "R3" ), a, 20, 0 );

    ZONE* zone = new ZONE( m_board.get() );
    zone->SetLayerSet( LSET( { F_Cu, In1_Cu } ) );
    zone->SetNet( g );

    for( auto [x, y] : { std::pair{ -24, -6 }, { 24, -6 }, { 24, 6 }, { -24, 6 } } )
        zone->AppendCorner( VECTOR2I( mm( x ), mm( y ) ), -1 );

    m_board->Add( zone );
    m_board->BuildConnectivity();

    const nlohmann::json road = { { "nets", nets },
                                  { "path", { { { "layer", "B.Cu" }, { "points", { { -18, 0 }, { 18, 0 } } } } } } };

    nlohmann::json report = call( "route_board", { { "mode", "from_scratch" }, { "time_s", 5 }, { "roads", { road } } } );

    BOOST_TEST_MESSAGE( report.dump() );
    BOOST_CHECK_EQUAL( report["unrouted_count"], 0 );
    BOOST_CHECK_EQUAL( std::ranges::count_if( m_board->Tracks(),
                                              [&]( PCB_TRACK* t ) { return t->Type() == PCB_VIA_T && t->GetNet() == g; } ),
                       1 );
}


BOOST_AUTO_TEST_CASE( RouteBoardPutsNoPlaneViaOnAPin )
{
    // Two ground pins side by side in a row of a connector: the spot nearest to the one is on the other.  Both pads of
    // the capacitor are wide enough for a via, with room beside them.  The pad under the IC is not, though one would lie within it
    const double pitch = 0.5, capPad = 1.2, heatPad = 0.9, icX = -5, rowAt = 2.5;
    const int    pins = 8, ground = 3;

    blank();
    NETINFO_ITEM*         g = net( wxS( "GND" ) );
    std::vector<PART_PAD> row;

    for( int k = 0; k < pins; ++k )
    {
        const bool grounded = k == ground || k == ground + 1;
        NETINFO_ITEM* n = grounded ? g : newNet( wxString::Format( wxS( "TEST_%d" ), k ) );
        row.push_back( { "", n, "passive", { mm( k * pitch ), 0 } } );
    }

    FOOTPRINT* conn = addPart( wxS( "J1" ), wxS( "connector" ), { 0, 0 }, row );
    FOOTPRINT* cap = addPart( wxS( "C1" ), wxS( "100nF" ), { mm( 10 ), 0 },
                              { { "1", newNet( wxS( "TEST_V" ) ), "passive", { 0, 0 } }, { "2", g, "passive", { mm( 2 ), 0 } } } );

    for( PAD* p : conn->Pads() )
        p->SetSize( PADSTACK::ALL_LAYERS, { mm( 0.25 ), mm( 1.1 ) } );

    for( PAD* p : cap->Pads() )
        p->SetSize( PADSTACK::ALL_LAYERS, { mm( capPad ), mm( capPad ) } );

    std::vector<PART_PAD> ic{ { "", g, "passive", { 0, 0 } } };

    for( int k = 0; k < pins; ++k )
        ic.push_back( { wxString::Format( wxS( "%d" ), k + 1 ), nullptr, "passive", { mm( ( k / 2 - 1.5 ) * pitch ), mm( k % 2 ? rowAt : -rowAt ) } } );

    FOOTPRINT* chip = addPart( wxS( "U1" ), wxS( "MCU" ), { mm( icX ), 0 }, ic );

    for( PAD* p : chip->Pads() )
        p->SetSize( PADSTACK::ALL_LAYERS, p->GetNet() == g ? VECTOR2I( mm( heatPad ), mm( heatPad ) ) : VECTOR2I( mm( 0.25 ), mm( 0.6 ) ) );

    ZONE* zone = new ZONE( m_board.get() );
    zone->SetLayerSet( LSET( { In1_Cu } ) );
    zone->SetNet( g );

    for( auto [x, y] : { std::pair{ -10, -10 }, { 20, -10 }, { 20, 10 }, { -10, 10 } } )
        zone->AppendCorner( VECTOR2I( mm( x ), mm( y ) ), -1 );

    m_board->Add( zone );
    m_board->BuildConnectivity();

    nlohmann::json report = call( "route_board", { { "mode", "from_scratch" }, { "time_s", 2 } } );

    BOOST_TEST_MESSAGE( report.dump() );
    BOOST_CHECK_EQUAL( report["unrouted_count"], 0 );
    int vias = 0;

    for( PCB_TRACK* t : m_board->Tracks() )
    {
        if( t->Type() != PCB_VIA_T )
            continue;

        ++vias;

        for( PAD* p : m_board->GetPads() )
            BOOST_CHECK( !p->HitTest( t->GetPosition(), t->GetBoundingBox().GetWidth() / 2 ) );
    }

    BOOST_CHECK_GE( vias, 3 );
}


BOOST_AUTO_TEST_CASE( RouteBoardPutsAPlaneViaBesideTheEndOfALongPad )
{
    // A via finds room only in a window beside one end of the pad's long side, on no way out from its centre
    const double length = 3, width = 1, viaR = 0.25, slack = 0.05, windowX = 1, windowY = 0.85, areaAt = 10, zoneAt = 5;

    blank();
    NETINFO_ITEM* g = net( wxS( "GND" ) );
    PAD*          pin = addPart( wxS( "J1" ), wxS( "connector" ), { 0, 0 }, { { "1", g, "passive", { 0, 0 } } } )->Pads().front();
    pin->SetSize( PADSTACK::ALL_LAYERS, { mm( length ), mm( width ) } );

    auto area = [&]( const LSET& aLayers, double aLeft, double aTop, double aRight, double aBottom )
    {
        ZONE* zone = new ZONE( m_board.get() );
        zone->SetLayerSet( aLayers );

        for( auto [x, y] : { std::pair{ aLeft, aTop }, { aRight, aTop }, { aRight, aBottom }, { aLeft, aBottom } } )
            zone->AppendCorner( VECTOR2I( mm( x ), mm( y ) ), -1 );

        m_board->Add( zone );
        return zone;
    };

    area( LSET( { In1_Cu } ), -zoneAt, -zoneAt, zoneAt, zoneAt )->SetNet( g );

    const double half = viaR + slack, left = windowX - half, right = windowX + half, top = windowY - half, bottom = windowY + half;

    for( ZONE* keepout : { area( LSET( { F_Cu, B_Cu } ), -areaAt, -areaAt, left, areaAt ), area( LSET( { F_Cu, B_Cu } ), right, -areaAt, areaAt, areaAt ),
                           area( LSET( { F_Cu, B_Cu } ), left, -areaAt, right, top ), area( LSET( { F_Cu, B_Cu } ), left, bottom, right, areaAt ) } )
    {
        keepout->SetIsRuleArea( true );
        keepout->SetDoNotAllowVias( true );
        keepout->SetDoNotAllowTracks( false );
        keepout->SetDoNotAllowPads( false );
    }

    m_board->BuildConnectivity();
    call( "route_board", { { "mode", "from_scratch" }, { "time_s", 2 } } );
    int vias = 0;

    for( PCB_TRACK* t : m_board->Tracks() )
    {
        if( t->Type() != PCB_VIA_T )
            continue;

        ++vias;
        BOOST_CHECK( !pin->HitTest( t->GetPosition(), mm( viaR ) ) );
    }

    BOOST_CHECK_EQUAL( vias, 1 );
}


BOOST_AUTO_TEST_CASE( RouteBoardMovesAPlaneViaOutOfTheOnlyWayOfALink )
{
    // The only way from pad to pad is a lane with room for one track, and the ground pad's nearest spot for a via is in it;
    // its other spot is on the far side
    const double linkX = 4, wallX = 2, wallY = 30, laneTop = 1.4, laneBottom = 2, padY = 2.6, padSize = 0.6, pocketX = 0.5, pocketBottom = 4.4,
                 noViaTop = 3, noViaBottom = 3.6, zoneAt = 5;

    blank();
    NETINFO_ITEM* g = net( wxS( "GND" ) );
    NETINFO_ITEM* s = newNet( wxS( "SIG" ) );
    addPart( wxS( "R1" ), wxS( "resistor" ), { mm( -linkX ), 0 }, { { "1", s, "passive", { 0, 0 } } } );
    addPart( wxS( "R2" ), wxS( "resistor" ), { mm( linkX ), 0 }, { { "1", s, "passive", { 0, 0 } } } );
    PAD* pin = addPart( wxS( "J1" ), wxS( "connector" ), { 0, mm( padY ) }, { { "1", g, "passive", { 0, 0 } } } )->Pads().front();
    pin->SetSize( PADSTACK::ALL_LAYERS, { mm( padSize ), mm( padSize ) } );

    auto area = [&]( const LSET& aLayers, double aLeft, double aTop, double aRight, double aBottom )
    {
        ZONE* zone = new ZONE( m_board.get() );
        zone->SetLayerSet( aLayers );

        for( auto [x, y] : { std::pair{ aLeft, aTop }, { aRight, aTop }, { aRight, aBottom }, { aLeft, aBottom } } )
            zone->AppendCorner( VECTOR2I( mm( x ), mm( y ) ), -1 );

        m_board->Add( zone );
        return zone;
    };

    auto keepOut = [&]( double aLeft, double aTop, double aRight, double aBottom, bool aTracks )
    {
        ZONE* zone = area( LSET::AllCuMask(), aLeft, aTop, aRight, aBottom );
        zone->SetIsRuleArea( true );
        zone->SetDoNotAllowVias( true );
        zone->SetDoNotAllowTracks( aTracks );
        zone->SetDoNotAllowPads( false );
        zone->SetDoNotAllowZoneFills( false );
    };

    area( LSET( { In1_Cu } ), -zoneAt, -zoneAt, zoneAt, zoneAt )->SetNet( g );
    keepOut( -wallX, -wallY, wallX, laneTop, true );
    keepOut( -wallX, laneBottom, -pocketX, wallY, true );
    keepOut( pocketX, laneBottom, wallX, wallY, true );
    keepOut( -pocketX, pocketBottom, pocketX, wallY, true );
    keepOut( -pocketX, noViaTop, pocketX, noViaBottom, false );

    m_board->BuildConnectivity();
    nlohmann::json report = call( "route_board", { { "mode", "from_scratch" }, { "time_s", 2 }, { "place_lanes", false } } );

    BOOST_CHECK_EQUAL( report["unrouted_count"], 0 );

    int vias = 0;

    for( PCB_TRACK* t : m_board->Tracks() )
    {
        if( t->Type() != PCB_VIA_T || t->GetNetCode() != g->GetNetCode() )
            continue;

        ++vias;
        BOOST_CHECK( !pin->HitTest( t->GetPosition(), static_cast<PCB_VIA*>( t )->GetWidth( F_Cu ) / 2 ) );
    }

    BOOST_CHECK_EQUAL( vias, 1 );
}


BOOST_AUTO_TEST_CASE( RouteBoardJoinsAPadToAViaUnderAnOldPour )
{
    // As above, but the ground pad's other way is a track to the via of the pad below it: there is room for that one
    // only.  The pour on the top is as it was filled before the tracks were taken up, over both pads and the via
    const double linkX = 4, wallX = 2, wallY = 30, laneTop = 1.4, laneBottom = 2, padY = 2.6, lowerY = 6, padSize = 0.6, pocketX = 0.5,
                 pocketBottom = 7.6, noViaTop = 3, noViaBottom = 6.6, zoneAt = 9, restAt = 12;
    const int    others = 8;

    blank();
    NETINFO_ITEM* g = net( wxS( "GND" ) );
    NETINFO_ITEM* s = newNet( wxS( "SIG" ) );
    addPart( wxS( "R1" ), wxS( "resistor" ), { mm( -linkX ), 0 }, { { "1", s, "passive", { 0, 0 } } } );
    addPart( wxS( "R2" ), wxS( "resistor" ), { mm( linkX ), 0 }, { { "1", s, "passive", { 0, 0 } } } );

    // Parts of enough pins to be ICs: each ground pin has a via of its own on a short track
    for( auto [ref, y] : { std::pair{ wxS( "J1" ), padY }, { wxS( "J2" ), lowerY } } )
    {
        std::vector<PART_PAD> pins = { { "1", g, "passive", { 0, 0 } } };

        for( int i = 0; i < others; ++i )
            pins.push_back( { "2", NETINFO_LIST::OrphanedItem(), "passive", { 0, mm( restAt + i ) } } );

        PAD* pin = addPart( ref, wxS( "connector" ), { 0, mm( y ) }, pins )->Pads().front();
        pin->SetSize( PADSTACK::ALL_LAYERS, { mm( padSize ), mm( padSize ) } );
    }

    auto area = [&]( const LSET& aLayers, double aLeft, double aTop, double aRight, double aBottom )
    {
        ZONE* zone = new ZONE( m_board.get() );
        zone->SetLayerSet( aLayers );

        for( auto [x, y] : { std::pair{ aLeft, aTop }, { aRight, aTop }, { aRight, aBottom }, { aLeft, aBottom } } )
            zone->AppendCorner( VECTOR2I( mm( x ), mm( y ) ), -1 );

        m_board->Add( zone );
        return zone;
    };

    auto keepOut = [&]( double aLeft, double aTop, double aRight, double aBottom, bool aTracks )
    {
        ZONE* zone = area( LSET::AllCuMask(), aLeft, aTop, aRight, aBottom );
        zone->SetIsRuleArea( true );
        zone->SetDoNotAllowVias( true );
        zone->SetDoNotAllowTracks( aTracks );
        zone->SetDoNotAllowPads( false );
        zone->SetDoNotAllowZoneFills( aTracks );
    };

    ZONE* pour = area( LSET( { F_Cu, In1_Cu } ), -zoneAt, -zoneAt, zoneAt, zoneAt );
    pour->SetNet( g );
    pour->SetFilledPolysList( F_Cu, *pour->Outline() );
    pour->SetIsFilled( true );
    keepOut( -wallX, -wallY, wallX, laneTop, true );
    keepOut( -wallX, laneBottom, -pocketX, wallY, true );
    keepOut( pocketX, laneBottom, wallX, wallY, true );
    keepOut( -pocketX, pocketBottom, pocketX, wallY, true );
    keepOut( -pocketX, noViaTop, pocketX, noViaBottom, false );

    m_board->BuildConnectivity();
    nlohmann::json report = call( "route_board", { { "mode", "from_scratch" }, { "time_s", 2 }, { "place_lanes", false } } );

    BOOST_CHECK_EQUAL( report["unrouted_count"], 0 );
}


BOOST_AUTO_TEST_CASE( RouteBoardGivesTheGroundPadUnderAChipAGridOfVias )
{
    // Three parts with a 3.4 mm ground pad: under the pins, the same with a hole of its own, and at the edge of the part
    blank();
    NETINFO_ITEM* g = net( wxS( "GND" ) );

    auto part = [&]( const wxString& aRef, double aX, double aPadX, bool aHole )
    {
        std::vector<PART_PAD> pads = { { "9", g, "power_in", { mm( aPadX ), 0 } } };

        for( const char* n : { "1", "2", "3", "4" } )
        {
            NETINFO_ITEM* none = newNet( aRef + wxString::FromUTF8( n ) );
            pads.push_back( { n, none, "passive", { mm( *n < '3' ? -2.5 : 2.5 ), mm( *n % 2 ? -1 : 1 ) } } );
        }

        if( aHole )
            pads.push_back( { "9", g, "power_in", { mm( aPadX ), 0 } } );

        FOOTPRINT* fp = addPart( aRef, wxS( "chip" ), { mm( aX ), 0 }, pads );
        fp->Pads().back()->SetSize( PADSTACK::ALL_LAYERS, VECTOR2I( mm( 3.4 ), mm( 3.4 ) ) );

        if( aHole )
        {
            fp->Pads().front()->SetAttribute( PAD_ATTRIB::PTH );
            fp->Pads().front()->SetLayerSet( PAD::PTHMask() );
            fp->Pads().front()->SetDrillSize( VECTOR2I( mm( 0.3 ), mm( 0.3 ) ) );
        }

        return fp->Pads().back();
    };

    PAD* under = part( wxS( "U1" ), -12, 0, false );
    PAD* drilled = part( wxS( "U2" ), 0, 0, true );
    PAD* tab = part( wxS( "U3" ), 12, 5.5, false );

    ZONE* zone = new ZONE( m_board.get() );
    zone->SetLayerSet( LSET( { In1_Cu } ) );
    zone->SetNet( g );

    for( auto [x, y] : { std::pair{ -24, -6 }, { 24, -6 }, { 24, 6 }, { -24, 6 } } )
        zone->AppendCorner( VECTOR2I( mm( x ), mm( y ) ), -1 );

    m_board->Add( zone );
    m_board->BuildConnectivity();

    auto vias = [&]( PAD* aPad )
    {
        return std::ranges::count_if( m_board->Tracks(), [&]( PCB_TRACK* t )
                                      { return t->Type() == PCB_VIA_T && aPad->HitTest( t->GetPosition() ); } );
    };

    // Again, and the pad that has its grid is left as it is
    for( const char* mode : { "from_scratch", "complete" } )
    {
        nlohmann::json report = call( "route_board", { { "mode", mode }, { "time_s", 2 } } );

        BOOST_TEST_MESSAGE( report.dump() );
        BOOST_CHECK_EQUAL( report["unrouted_count"], 0 );
        BOOST_CHECK_EQUAL( vias( under ), 9 );
        BOOST_CHECK_LE( vias( drilled ), 1 );
        BOOST_CHECK_LE( vias( tab ), 1 );
    }

    for( PCB_TRACK* t : m_board->Tracks() )
    {
        if( t->Type() == PCB_VIA_T && under->HitTest( t->GetPosition() ) )
            BOOST_CHECK( static_cast<PCB_VIA*>( t )->GetBackTentingMode() == TENTING_MODE::TENTED );
    }
}


BOOST_AUTO_TEST_CASE( RouteBoardTiesAChipsGroundPinsToItsGroundPad )
{
    // Pin 1 faces the pad 1.25 mm off, pin 2 is past its corner, pin 3 is a signal, pin 4 faces it from 3.75 mm
    blank();
    NETINFO_ITEM* g = net( wxS( "GND" ) );

    FOOTPRINT* fp = addPart( wxS( "U1" ), wxS( "chip" ), { 0, 0 },
                             { { "9", g, "power_in", { 0, 0 } },
                               { "1", g, "power_in", { mm( -2.5 ), 0 } },
                               { "2", g, "power_in", { mm( -2.5 ), mm( 2 ) } },
                               { "3", newNet( wxS( "SIG" ) ), "passive", { mm( -2.5 ), mm( -1 ) } },
                               { "4", g, "power_in", { mm( 5 ), 0 } } } );
    PAD* big = fp->FindPadByNumber( wxS( "9" ) );
    big->SetSize( PADSTACK::ALL_LAYERS, VECTOR2I( mm( 2.5 ), mm( 2.5 ) ) );

    ZONE* zone = new ZONE( m_board.get() );
    zone->SetLayerSet( LSET( { In1_Cu } ) );
    zone->SetNet( g );

    for( auto [x, y] : { std::pair{ -10, -6 }, { 10, -6 }, { 10, 6 }, { -10, 6 } } )
        zone->AppendCorner( VECTOR2I( mm( x ), mm( y ) ), -1 );

    m_board->Add( zone );
    m_board->BuildConnectivity();

    auto ties = [&]( const wxString& aPin )
    {
        PAD* pin = fp->FindPadByNumber( aPin );

        return std::ranges::count_if( m_board->Tracks(), [&]( PCB_TRACK* t )
                                      {
                                          return t->Type() == PCB_TRACE_T && pin->HitTest( t->GetStart() )
                                                 && big->HitTest( t->GetEnd() );
                                      } );
    };

    // Again, and the pin that is tied gets no second track
    for( const char* mode : { "from_scratch", "complete" } )
    {
        nlohmann::json report = call( "route_board", { { "mode", mode }, { "time_s", 2 } } );

        BOOST_TEST_MESSAGE( report.dump() );
        BOOST_CHECK_EQUAL( report["unrouted_count"], 0 );
        BOOST_CHECK_EQUAL( ties( wxS( "1" ) ), 1 );

        for( const wxString& other : { wxS( "2" ), wxS( "3" ), wxS( "4" ) } )
            BOOST_CHECK_EQUAL( ties( other ), 0 );
    }
}


BOOST_AUTO_TEST_CASE( RouteBoardKeepsPlaneStubsOffThePlannedLines )
{
    // R1 sits over a road on the other side, so its via goes past the road.  The near edge is across the line of
    // TEST_A, which such a stub would cut: the via goes past the far edge
    NETINFO_ITEM* g = newNet( wxS( "TEST_G" ) );
    NETINFO_ITEM* a = newNet( wxS( "TEST_A" ) );
    nlohmann::json nets;

    for( int n = 0; n < 9; ++n )
    {
        const std::string name = "TEST_" + std::to_string( n );
        newNet( wxString::FromUTF8( name ) );
        nets.push_back( name );
    }

    blank();
    pad( wxS( "R1" ), g, 0, 0 );
    m_board->FindFootprintByReference( wxS( "R1" ) )->Pads().front()->SetSize( PADSTACK::ALL_LAYERS,
                                                                               { mm( 0.5 ), mm( 0.5 ) } );
    pad( wxS( "R2" ), a, -20, 1.5 );
    pad( wxS( "R3" ), a, 20, 1.5 );

    ZONE* zone = new ZONE( m_board.get() );
    zone->SetLayerSet( LSET( { In1_Cu } ) );
    zone->SetNet( g );

    for( auto [x, y] : { std::pair{ -24, -9 }, { 24, -9 }, { 24, 9 }, { -24, 9 } } )
        zone->AppendCorner( VECTOR2I( mm( x ), mm( y ) ), -1 );

    m_board->Add( zone );
    m_board->BuildConnectivity();

    const nlohmann::json road = { { "nets", nets },
                                  { "path", { { { "layer", "B.Cu" }, { "points", { { -18, -0.5 }, { 18, -0.5 } } } } } } };

    nlohmann::json report = call( "route_board", { { "mode", "from_scratch" }, { "time_s", 5 }, { "roads", { road } } } );

    BOOST_TEST_MESSAGE( report.dump() );
    BOOST_CHECK_EQUAL( report["unrouted_count"], 0 );

    int vias = 0;

    for( PCB_TRACK* t : m_board->Tracks() )
    {
        if( t->Type() == PCB_VIA_T && t->GetNet() == g )
        {
            ++vias;
            BOOST_CHECK_LT( t->GetPosition().y, 0 );
        }
    }

    BOOST_CHECK_EQUAL( vias, 1 );
}


BOOST_AUTO_TEST_CASE( RouteBoardKeepsPlaneStubsOffAShortLink )
{
    // R1 sits over a road on the other side.  Past its near edge the via's stub would cut the short way from R2 to R3,
    // which is in no plan: the via goes past the far edge, and that way stays straight
    NETINFO_ITEM* g = newNet( wxS( "TEST_G" ) );
    NETINFO_ITEM* a = newNet( wxS( "TEST_A" ) );
    nlohmann::json nets;

    for( int n = 0; n < 9; ++n )
    {
        const std::string name = "TEST_" + std::to_string( n );
        newNet( wxString::FromUTF8( name ) );
        nets.push_back( name );
    }

    blank();
    pad( wxS( "R1" ), g, 0, 0 );
    m_board->FindFootprintByReference( wxS( "R1" ) )->Pads().front()->SetSize( PADSTACK::ALL_LAYERS,
                                                                               { mm( 0.5 ), mm( 0.5 ) } );
    pad( wxS( "R2" ), a, -1.4, 1.1 );
    pad( wxS( "R3" ), a, 1.4, 1.1 );

    ZONE* zone = new ZONE( m_board.get() );
    zone->SetLayerSet( LSET( { In1_Cu } ) );
    zone->SetNet( g );

    for( auto [x, y] : { std::pair{ -24, -9 }, { 24, -9 }, { 24, 9 }, { -24, 9 } } )
        zone->AppendCorner( VECTOR2I( mm( x ), mm( y ) ), -1 );

    m_board->Add( zone );
    m_board->BuildConnectivity();

    const nlohmann::json road = { { "nets", nets },
                                  { "path", { { { "layer", "B.Cu" }, { "points", { { -18, -0.5 }, { 18, -0.5 } } } } } } };

    nlohmann::json report = call( "route_board", { { "mode", "from_scratch" }, { "time_s", 5 }, { "roads", { road } } } );

    BOOST_TEST_MESSAGE( report.dump() );
    BOOST_CHECK_EQUAL( report["unrouted_count"], 0 );

    for( PCB_TRACK* t : m_board->Tracks() )
    {
        if( t->Type() == PCB_VIA_T && t->GetNet() == g )
            BOOST_CHECK_LT( t->GetPosition().y, 0 );
    }
}


BOOST_AUTO_TEST_CASE( RouteBoardSharesAPlaneViaWithThePadBeside )
{
    // R1 lies between the lines of TEST_A and TEST_C and over a road on the other side: every via of its own is far
    // or behind a line, but R2 beside it has one. R7 is beside R1 only, so it is joined over R1
    NETINFO_ITEM* g = newNet( wxS( "TEST_G" ) );
    NETINFO_ITEM* a = newNet( wxS( "TEST_A" ) );
    NETINFO_ITEM* c = newNet( wxS( "TEST_C" ) );
    nlohmann::json nets;

    for( int n = 0; n < 9; ++n )
    {
        const std::string name = "TEST_" + std::to_string( n );
        newNet( wxString::FromUTF8( name ) );
        nets.push_back( name );
    }

    blank();

    for( auto [ref, y] : { std::pair{ wxS( "R1" ), 0.0 }, { wxS( "R2" ), 1.6 } } )
    {
        pad( ref, g, 0, y );
        m_board->FindFootprintByReference( ref )->Pads().front()->SetSize( PADSTACK::ALL_LAYERS, { mm( 0.5 ), mm( 0.5 ) } );
    }

    pad( wxS( "R7" ), g, 1.3, 0 );
    m_board->FindFootprintByReference( wxS( "R7" ) )->Pads().front()->SetSize( PADSTACK::ALL_LAYERS, { mm( 0.5 ), mm( 0.5 ) } );

    pad( wxS( "R3" ), a, -20, -1.2 );
    pad( wxS( "R4" ), a, 20, -1.2 );
    pad( wxS( "R5" ), c, -20, 4.5 );
    pad( wxS( "R6" ), c, 20, 4.5 );

    ZONE* zone = new ZONE( m_board.get() );
    zone->SetLayerSet( LSET( { In1_Cu } ) );
    zone->SetNet( g );

    for( auto [x, y] : { std::pair{ -24, -9 }, { 24, -9 }, { 24, 9 }, { -24, 9 } } )
        zone->AppendCorner( VECTOR2I( mm( x ), mm( y ) ), -1 );

    m_board->Add( zone );
    m_board->BuildConnectivity();

    const nlohmann::json road = { { "nets", nets },
                                  { "path", { { { "layer", "B.Cu" }, { "points", { { -18, -0.4 }, { 18, -0.4 } } } } } } };

    nlohmann::json report = call( "route_board", { { "mode", "from_scratch" }, { "time_s", 5 }, { "roads", { road } } } );

    BOOST_TEST_MESSAGE( report.dump() );
    BOOST_CHECK_EQUAL( report["unrouted_count"], 0 );
    BOOST_CHECK_EQUAL( std::ranges::count_if( m_board->Tracks(), [&]( PCB_TRACK* t ) { return t->Type() == PCB_VIA_T && t->GetNet() == g; } ), 1 );
}


BOOST_AUTO_TEST_CASE( RouteBoardJoinsAnIcsSupplyBeforeTheLanes )
{
    // The net of U1's two supply pins stays beside it, so it is in no plan, be there a small pour of it or not.  It is
    // joined before the lanes are laid:
    // straight across, and the signals between the pins make way, but under a road there, which stays as it is
    NETINFO_ITEM* v = newNet( wxS( "TEST_VDD" ) );
    NETINFO_ITEM* a = newNet( wxS( "TEST_A" ) );
    NETINFO_ITEM* c = newNet( wxS( "TEST_C" ) );

    for( auto [onRoad, poured] : { std::pair{ true, true }, { false, true }, { true, false }, { false, false } } )
    {
        blank();

        addPart( wxS( "U1" ), wxS( "MCU" ), VECTOR2I( 0, 0 ),
                 { { "1", v, "power_in", { 0, 0 } }, { "2", v, "power_in", { 0, mm( 5 ) } },
                   { "3", nullptr, "passive", { mm( -6 ), 0 } }, { "4", nullptr, "passive", { mm( -4 ), 0 } },
                   { "5", nullptr, "passive", { mm( 4 ), 0 } }, { "6", nullptr, "passive", { mm( 6 ), 0 } },
                   { "7", nullptr, "passive", { mm( -6 ), mm( 5 ) } }, { "8", nullptr, "passive", { mm( -4 ), mm( 5 ) } },
                   { "9", nullptr, "passive", { mm( 4 ), mm( 5 ) } }, { "10", nullptr, "passive", { mm( 6 ), mm( 5 ) } } } );
        pad( wxS( "R2" ), a, -20, 2 );
        pad( wxS( "R3" ), a, 20, 2 );
        pad( wxS( "R4" ), c, -20, 3 );
        pad( wxS( "R5" ), c, 20, 3 );

        PCB_SHAPE* outline = new PCB_SHAPE( m_board.get(), SHAPE_T::RECTANGLE );
        outline->SetLayer( Edge_Cuts );
        outline->SetStart( VECTOR2I( mm( -24 ), mm( -12 ) ) );
        outline->SetEnd( VECTOR2I( mm( 24 ), mm( 12 ) ) );
        m_board->Add( outline );

        ZONE* zone = new ZONE( m_board.get() );
        zone->SetLayerSet( LSET( { F_Cu } ) );
        zone->SetNet( v );

        for( auto [x, y] : { std::pair{ -0.25, -0.25 }, { 0.25, -0.25 }, { 0.25, 0.25 }, { -0.25, 0.25 } } )
            zone->AppendCorner( VECTOR2I( mm( x ), mm( y ) ), -1 );

        if( poured )
            m_board->Add( zone );
        else
            delete zone;

        m_board->BuildConnectivity();

        const nlohmann::json road = { { "nets", { "TEST_A", "TEST_C" } },
                                      { "path", { { { "layer", "F.Cu" }, { "points", { { -18, 2.5 }, { 18, 2.5 } } } } } } };
        nlohmann::json       report = call( "route_board", { { "mode", "from_scratch" }, { "time_s", 5 }, { "roads", onRoad ? nlohmann::json{ road } : nlohmann::json::array() } } );

        BOOST_TEST_MESSAGE( report.dump() );
        BOOST_CHECK_EQUAL( report["unrouted_count"], 0 );
        BOOST_CHECK_EQUAL( report["lanes"]["placed"], 2 );

        std::map<NETINFO_ITEM*, int> vias;

        for( PCB_TRACK* t : m_board->Tracks() )
            vias[t->GetNet()] += t->Type() == PCB_VIA_T;

        BOOST_CHECK_EQUAL( vias[v] > 0, onRoad );
        BOOST_CHECK( !onRoad || vias[a] + vias[c] == 0 );
    }
}


BOOST_AUTO_TEST_CASE( RouteBoardJoinsAnIcsSupplyBeforeThePlaneVias )
{
    // U1's two supply pins face each other through a gap that takes one track or one via.  The nearest spot for the via of
    // the ground pad beside it, towards the middle of U1, is in the gap, the next one past the
    // two posts on the pad's other side: the supply goes straight, the via there
    blank();
    m_board->SetCopperLayerCount( 4 );
    m_board->SetEnabledLayers( m_board->GetEnabledLayers() | LSET( { In1_Cu, In2_Cu } ) );
    NETINFO_ITEM* v = newNet( wxS( "TEST_VDD" ) );
    NETINFO_ITEM* a = newNet( wxS( "TEST_A" ) );
    NETINFO_ITEM* g = newNet( wxS( "TEST_G" ) );
    const double  far = 3, gap = 1.2, ground = 0.6, block = 4, post = 1.2, halfX = 10, halfY = 6;
    const double  column = 4;

    FOOTPRINT* fp = addPart( wxS( "U1" ), wxS( "MCU" ), VECTOR2I( 0, 0 ),
                             { { "1", v, "power_in", { mm( column ), mm( -far ) } }, { "2", v, "power_in", { mm( column ), mm( far ) } },
                               { "3", g, "power_in", { mm( column + ( gap + ground ) / 2 ), 0 } },
                               { "4", nullptr, "passive", { mm( column - ( gap + block ) / 2 ), 0 } },
                               { "5", nullptr, "passive", { mm( column + ( gap + post ) / 2 ), mm( -1.5 ) } },
                               { "6", nullptr, "passive", { mm( column + ( gap + post ) / 2 ), mm( 1.5 ) } },
                               { "7", nullptr, "passive", { mm( -4 ), mm( -3 ) } }, { "8", nullptr, "passive", { mm( -6 ), mm( -3 ) } },
                               { "9", nullptr, "passive", { mm( -4 ), mm( 3 ) } }, { "10", nullptr, "passive", { mm( -6 ), mm( 3 ) } } } );

    for( PAD* p : fp->Pads() )
    {
        const wxString n = p->GetNumber();
        const bool     beyond = n == wxS( "5" ) || n == wxS( "6" );

        p->SetSize( PADSTACK::ALL_LAYERS, n == wxS( "4" ) ? VECTOR2I( mm( block ), mm( 5 ) )
                                          : beyond        ? VECTOR2I( mm( post ), mm( 2.3 ) )
                                                          : VECTOR2I( mm( ground ), mm( ground ) ) );
    }

    pad( wxS( "R2" ), a, -7, 5 );
    pad( wxS( "R3" ), a, 7, 5 );

    PCB_SHAPE* outline = new PCB_SHAPE( m_board.get(), SHAPE_T::RECTANGLE );
    outline->SetLayer( Edge_Cuts );
    outline->SetStart( VECTOR2I( mm( -halfX ), mm( -halfY ) ) );
    outline->SetEnd( VECTOR2I( mm( halfX ), mm( halfY ) ) );
    m_board->Add( outline );

    ZONE* zone = new ZONE( m_board.get() );
    zone->SetLayerSet( LSET( { In1_Cu } ) );
    zone->SetNet( g );

    for( auto [x, y] : { std::pair( -halfX, -halfY ), { halfX, -halfY }, { halfX, halfY }, { -halfX, halfY } } )
        zone->AppendCorner( VECTOR2I( mm( x ), mm( y ) ), -1 );

    m_board->Add( zone );
    m_board->BuildConnectivity();

    const nlohmann::json report = call( "route_board", { { "mode", "from_scratch" }, { "time_s", 5 } } );

    BOOST_TEST_MESSAGE( report.dump() );
    BOOST_CHECK_EQUAL( report["unrouted_count"], 0 );

    for( PCB_TRACK* t : m_board->Tracks() )
        BOOST_CHECK( t->GetNet() != v || ( t->Type() != PCB_VIA_T && t->GetStart().x == mm( column ) && t->GetEnd().x == mm( column ) ) );
}


BOOST_AUTO_TEST_CASE( RouteBoardLeadsASupplyPinToItsCapBeforeThePlane )
{
    // The plane of TEST_VDD lies inside.  Pin 1 of U1 goes to C1 on the front and shares its via there; pin 6, with no cap
    // within reach, has its own
    blank();
    m_board->SetCopperLayerCount( 4 );
    m_board->SetEnabledLayers( m_board->GetEnabledLayers() | LSET( { In1_Cu, In2_Cu } ) );
    NETINFO_ITEM* v = newNet( wxS( "TEST_VDD" ) );
    NETINFO_ITEM* g = newNet( wxS( "TEST_GND" ) );
    const double  halfX = 14, halfY = 10, capX = -7;

    const char* const     numbers[] = { "1", "2", "3", "4", "5", "6", "7", "8", "9", "10" };
    std::vector<PART_PAD> pins;

    for( int n = 0; n < 10; ++n )
    {
        const bool supply = n == 0 || n == 5;
        pins.push_back( { numbers[n], supply ? v : nullptr, supply ? "power_in" : "passive",
                          { mm( n < 5 ? -4 : 4 ), mm( n % 5 - 2 ) } } );
    }

    addPart( wxS( "U1" ), wxS( "MCU" ), VECTOR2I( 0, 0 ), pins );
    addPart( wxS( "C1" ), wxS( "100n" ), VECTOR2I( 0, 0 ),
             { { "1", v, "passive", { mm( capX ), mm( -2 ) } }, { "2", g, "passive", { mm( capX ), mm( -3.5 ) } } } );

    PCB_SHAPE* outline = new PCB_SHAPE( m_board.get(), SHAPE_T::RECTANGLE );
    outline->SetLayer( Edge_Cuts );
    outline->SetStart( VECTOR2I( mm( -halfX ), mm( -halfY ) ) );
    outline->SetEnd( VECTOR2I( mm( halfX ), mm( halfY ) ) );
    m_board->Add( outline );

    for( auto [net, layer] : { std::pair{ g, In1_Cu }, { v, In2_Cu } } )
    {
        ZONE* zone = new ZONE( m_board.get() );
        zone->SetLayerSet( LSET( { layer } ) );
        zone->SetNet( net );

        for( auto [x, y] : { std::pair( -halfX, -halfY ), { halfX, -halfY }, { halfX, halfY }, { -halfX, halfY } } )
            zone->AppendCorner( VECTOR2I( mm( x ), mm( y ) ), -1 );

        m_board->Add( zone );
    }

    m_board->BuildConnectivity();

    const nlohmann::json report = call( "route_board", { { "mode", "from_scratch" }, { "time_s", 5 } } );

    BOOST_TEST_MESSAGE( report.dump() );
    BOOST_CHECK_EQUAL( report["unrouted_count"], 0 );

    int atCap = 0, atPin = 0;

    for( PCB_TRACK* t : m_board->Tracks() )
    {
        if( t->Type() != PCB_VIA_T || t->GetNet() != v )
            continue;

        ( t->GetPosition().x < 0 ? atCap : atPin )++;
        BOOST_CHECK( t->GetPosition().x > 0 || std::abs( t->GetPosition().x - mm( capX ) ) < std::abs( t->GetPosition().x - mm( -4 ) ) );
    }

    BOOST_CHECK_EQUAL( atCap, 1 );
    BOOST_CHECK_EQUAL( atPin, 1 );
}


BOOST_AUTO_TEST_CASE( RouteBoardLeadsEverySupplyPinToACapOfItsOwn )
{
    // Pins 1 and 3 of U1 are supply pins and C1 is the nearest cap of both, but a track from pin 3 to it would shut in pin 2
    // between them, which goes to R2: pin 3 goes to C2.  The pin of the small U3 goes to its cap C3 too
    blank();
    m_board->SetCopperLayerCount( 4 );
    m_board->SetEnabledLayers( m_board->GetEnabledLayers() | LSET( { In1_Cu, In2_Cu } ) );
    NETINFO_ITEM* v = newNet( wxS( "TEST_VDD" ) );
    NETINFO_ITEM* g = newNet( wxS( "TEST_GND" ) );
    NETINFO_ITEM* a = newNet( wxS( "TEST_A" ) );
    const double  halfX = 14, halfY = 10, pinX = -4, capX = -7, firstY = -2, lastY = 2.5;

    const char* const     numbers[] = { "1", "2", "3", "4", "5", "6", "7", "8", "9", "10" };
    std::vector<PART_PAD> pins;

    for( int n = 0; n < 10; ++n )
    {
        NETINFO_ITEM* net = n == 0 || n == 2 ? v : n == 1 ? a : nullptr;
        pins.push_back( { numbers[n], net, net == v ? "power_in" : "passive",
                          { mm( n < 5 ? pinX : -pinX ), mm( n % 5 + firstY ) } } );
    }

    addPart( wxS( "U1" ), wxS( "MCU" ), VECTOR2I( 0, 0 ), pins );
    addPart( wxS( "C1" ), wxS( "100n" ), VECTOR2I( 0, 0 ),
             { { "1", v, "passive", { mm( capX ), mm( firstY ) } }, { "2", g, "passive", { mm( capX ), mm( firstY - 1.5 ) } } } );
    addPart( wxS( "C2" ), wxS( "100n" ), VECTOR2I( 0, 0 ),
             { { "1", v, "passive", { mm( capX ), mm( lastY ) } }, { "2", g, "passive", { mm( capX ), mm( lastY + 1.5 ) } } } );
    pad( wxS( "R2" ), a, capX, firstY + 1.5 );

    const double smallX = 9, smallY = -6, small = 1.5;
    addPart( wxS( "U3" ), wxS( "SENSOR" ), VECTOR2I( 0, 0 ),
             { { "1", v, "power_in", { mm( smallX ), mm( smallY ) } }, { "2", g, "passive", { mm( smallX ), mm( smallY + small ) } },
               { "3", nullptr, "passive", { mm( smallX + small ), mm( smallY ) } } } );
    addPart( wxS( "C3" ), wxS( "100n" ), VECTOR2I( 0, 0 ),
             { { "1", v, "passive", { mm( smallX - 2 * small ), mm( smallY ) } },
               { "2", g, "passive", { mm( smallX - 2 * small ), mm( smallY - small ) } } } );

    PCB_SHAPE* outline = new PCB_SHAPE( m_board.get(), SHAPE_T::RECTANGLE );
    outline->SetLayer( Edge_Cuts );
    outline->SetStart( VECTOR2I( mm( -halfX ), mm( -halfY ) ) );
    outline->SetEnd( VECTOR2I( mm( halfX ), mm( halfY ) ) );
    m_board->Add( outline );

    for( auto [net, layer] : { std::pair{ g, In1_Cu }, { v, In2_Cu } } )
    {
        ZONE* zone = new ZONE( m_board.get() );
        zone->SetLayerSet( LSET( { layer } ) );
        zone->SetNet( net );

        for( auto [x, y] : { std::pair( -halfX, -halfY ), { halfX, -halfY }, { halfX, halfY }, { -halfX, halfY } } )
            zone->AppendCorner( VECTOR2I( mm( x ), mm( y ) ), -1 );

        m_board->Add( zone );
    }

    m_board->BuildConnectivity();

    const nlohmann::json report = call( "route_board", { { "mode", "from_scratch" }, { "time_s", 5 } } );

    BOOST_TEST_MESSAGE( report.dump() );
    BOOST_CHECK_EQUAL( report["unrouted_count"], 0 );

    for( PCB_TRACK* t : m_board->Tracks() )
        BOOST_CHECK( t->Type() != PCB_VIA_T || t->GetNet() != a );

    auto padOf = [&]( const char* aRef, const char* aPad ) { return m_board->FindFootprintByReference( aRef )->FindPadByNumber( aPad ); };

    for( auto [pin, cap] : { std::pair{ padOf( "U1", "3" ), padOf( "C2", "1" ) }, { padOf( "U3", "1" ), padOf( "C3", "1" ) } } )
    {
        std::set<BOARD_CONNECTED_ITEM*> reached{ pin };

        for( size_t before = 0; before < reached.size(); )
        {
            before = reached.size();

            for( BOARD_CONNECTED_ITEM* item : std::vector<BOARD_CONNECTED_ITEM*>( reached.begin(), reached.end() ) )
            {
                if( item != pin && item->Type() != PCB_TRACE_T )
                    continue;

                for( BOARD_CONNECTED_ITEM* next : m_board->GetConnectivity()->GetConnectedItems( item, EXCLUDE_ZONES ) )
                    reached.insert( next );
            }
        }

        BOOST_CHECK( reached.count( cap ) );
    }
}


BOOST_AUTO_TEST_CASE( RouteBoardLeavesAGroundPinTheRoomForItsViaWhenItLeadsASupplyToItsCap )
{
    // C1 is close to pin 1 of U1: a track from pin 3 to it would run right in front of the ground pin 2 between them
    blank();
    m_board->SetCopperLayerCount( 4 );
    m_board->SetEnabledLayers( m_board->GetEnabledLayers() | LSET( { In1_Cu, In2_Cu } ) );
    NETINFO_ITEM* v = newNet( wxS( "TEST_VDD" ) );
    NETINFO_ITEM* g = newNet( wxS( "TEST_GND" ) );
    const double  halfX = 14, halfY = 10, pinX = -4, capX = -5.5, firstY = -2;

    const char* const     numbers[] = { "1", "2", "3", "4", "5", "6", "7", "8", "9", "10" };
    std::vector<PART_PAD> pins;

    for( int n = 0; n < 10; ++n )
    {
        NETINFO_ITEM* net = n == 0 || n == 2 ? v : n == 1 ? g : nullptr;
        pins.push_back( { numbers[n], net, net == v ? "power_in" : "passive",
                          { mm( n < 5 ? pinX : -pinX ), mm( n % 5 + firstY ) } } );
    }

    addPart( wxS( "U1" ), wxS( "MCU" ), VECTOR2I( 0, 0 ), pins );
    addPart( wxS( "C1" ), wxS( "100n" ), VECTOR2I( 0, 0 ),
             { { "1", v, "passive", { mm( capX ), mm( firstY ) } }, { "2", g, "passive", { mm( capX ), mm( firstY - 1.5 ) } } } );

    PCB_SHAPE* outline = new PCB_SHAPE( m_board.get(), SHAPE_T::RECTANGLE );
    outline->SetLayer( Edge_Cuts );
    outline->SetStart( VECTOR2I( mm( -halfX ), mm( -halfY ) ) );
    outline->SetEnd( VECTOR2I( mm( halfX ), mm( halfY ) ) );
    m_board->Add( outline );

    for( auto [net, layer] : { std::pair{ g, In1_Cu }, { v, In2_Cu } } )
    {
        ZONE* zone = new ZONE( m_board.get() );
        zone->SetLayerSet( LSET( { layer } ) );
        zone->SetNet( net );

        for( auto [x, y] : { std::pair( -halfX, -halfY ), { halfX, -halfY }, { halfX, halfY }, { -halfX, halfY } } )
            zone->AppendCorner( VECTOR2I( mm( x ), mm( y ) ), -1 );

        m_board->Add( zone );
    }

    m_board->BuildConnectivity();

    const nlohmann::json report = call( "route_board", { { "mode", "from_scratch" }, { "time_s", 5 } } );

    BOOST_TEST_MESSAGE( report.dump() );
    BOOST_CHECK_EQUAL( report["unrouted_count"], 0 );

    const SEG front( VECTOR2I( mm( pinX ), mm( firstY + 1 ) ), VECTOR2I( mm( capX ), mm( firstY + 1 ) ) );

    for( PCB_TRACK* t : m_board->Tracks() )
        BOOST_CHECK( t->GetNet() != v || t->Type() == PCB_VIA_T || !front.Intersects( SEG( t->GetStart(), t->GetEnd() ) ) );
}


BOOST_AUTO_TEST_CASE( RouteBoardTakesAnIcsSupplyUnderASignalPin )
{
    // The supply pins 1 and 3 of U1 have the signal pin 2 between them: joined round it on their layer they would shut
    // it in, so the supply goes under its way out and pin 2 needs no via
    blank();
    NETINFO_ITEM* v = newNet( wxS( "TEST_VDD" ) );
    NETINFO_ITEM* a = newNet( wxS( "TEST_A" ) );
    const double  halfX = 12.8, halfY = 18, outerX = -4, innerX = -3.1; // no way round R2
    const int     perRow = 16; // nor a short one round the end of U1

    std::vector<PART_PAD> pins;

    for( int n = 0; n < 2 * perRow; ++n )
    {
        NETINFO_ITEM* net = n == 0 || n == 2 ? v : n == 1 ? a : nullptr;
        pins.push_back( { wxString::Format( wxS( "%d" ), n + 1 ), net, net == v ? "power_in" : "passive", { mm( n < perRow ? outerX : innerX ), mm( n % perRow - 2 ) } } );
    }

    addPart( wxS( "U1" ), wxS( "MCU" ), VECTOR2I( 0, 0 ), pins );
    pad( wxS( "R2" ), a, -12, -1 );

    PCB_SHAPE* outline = new PCB_SHAPE( m_board.get(), SHAPE_T::RECTANGLE );
    outline->SetLayer( Edge_Cuts );
    outline->SetStart( VECTOR2I( mm( -halfX ), mm( -halfY ) ) );
    outline->SetEnd( VECTOR2I( mm( halfX ), mm( halfY ) ) );
    m_board->Add( outline );
    m_board->BuildConnectivity();

    const nlohmann::json report = call( "route_board", { { "mode", "from_scratch" }, { "time_s", 5 } } );

    BOOST_TEST_MESSAGE( report.dump() );
    BOOST_CHECK_EQUAL( report["unrouted_count"], 0 );

    std::map<NETINFO_ITEM*, int> vias;

    for( PCB_TRACK* t : m_board->Tracks() )
        vias[t->GetNet()] += t->Type() == PCB_VIA_T;

    BOOST_CHECK_GT( vias[v], 0 );
    BOOST_CHECK_EQUAL( vias[a], 0 );
}


BOOST_AUTO_TEST_CASE( RouteBoardKeepsPinStubsOutOfTheLanesOfOtherRoads )
{
    // The lane of TEST_N lies on the back past a road of three on the front, its pins on the near side of that: a stub
    // on the front to a via in the lane would wall the road off, so TEST_N goes under it
    blank();
    NETINFO_ITEM*  crossing = newNet( wxS( "TEST_N" ) );
    nlohmann::json bus;

    for( int n : { -1, 0, 1 } )
    {
        const std::string name = "TEST_" + std::to_string( n + 1 );
        NETINFO_ITEM*     net = newNet( wxString::FromUTF8( name ) );
        bus.push_back( name );
        pad( wxString::Format( wxS( "R%d" ), n + 2 ), net, n * 2, -20 );
        pad( wxString::Format( wxS( "R%d" ), n + 5 ), net, n * 2, 20 );
    }

    pad( wxS( "R7" ), crossing, 1.7, -6 );
    pad( wxS( "R8" ), crossing, 1.7, 6 );
    m_board->BuildConnectivity();

    auto road = []( const nlohmann::json& aNets, const char* aLayer, double aX )
    {
        return nlohmann::json{ { "nets", aNets },
                               { "path", { { { "layer", aLayer }, { "points", { { aX, -16 }, { aX, 16 } } } } } } };
    };

    nlohmann::json report = call( "route_board", { { "mode", "from_scratch" },
                                                   { "time_s", 5 },
                                                   { "roads", { road( bus, "F.Cu", 0 ),
                                                                road( { "TEST_N" }, "B.Cu", -1.4 ) } } } );

    BOOST_TEST_MESSAGE( report.dump() );
    BOOST_CHECK_EQUAL( report["unrouted_count"], 0 );
    BOOST_CHECK_EQUAL( report["lanes"]["fallback"], 0 );

    for( PCB_TRACK* t : m_board->Tracks() )
    {
        if( t->GetNet() != crossing )
            BOOST_CHECK( t->Type() == PCB_TRACE_T && t->GetLayer() == F_Cu );
    }
}


BOOST_AUTO_TEST_CASE( RouteBoardCutsALaneOpenPastWhereItsNetJoins )
{
    // Both links of TEST_A leave the middle pin over the same way to the road, so the second one's first stretch ends
    // where the first turns off.  What it comes too near to lies beyond that: only that spot is led round
    blank();
    NETINFO_ITEM* a = newNet( wxS( "TEST_A" ) );
    NETINFO_ITEM* wide = newNet( wxS( "TEST_WIDE" ) );
    auto          settings = m_board->GetDesignSettings().m_NetSettings;
    auto          asks = std::make_shared<NETCLASS>( wxS( "TEST_WIDE" ) );

    asks->SetClearance( mm( 0.3 ) );
    settings->SetNetclass( wxS( "TEST_WIDE" ), asks );
    settings->SetNetclassPatternAssignment( wxS( "TEST_WIDE" ), wxS( "TEST_WIDE" ) );
    pad( wxS( "R1" ), a, 0, 8 );
    pad( wxS( "R2" ), a, -20, 0 );
    pad( wxS( "R3" ), a, 20, 0 );

    const double half = settings->GetDefaultNetclass()->GetTrackWidth() / 2e6;
    const double radius = m_board->Footprints().back()->Pads().front()->GetSize( F_Cu ).x / 2e6;

    for( int side : { -1, 1 } )
        pad( side < 0 ? wxS( "R4" ) : wxS( "R5" ), wide, side * 10, -( radius + half + 0.25 ) );

    m_board->SynchronizeNetsAndNetClasses( true );
    m_board->GetDesignSettings().m_DRCEngine->InitEngine( wxFileName() );
    m_board->BuildConnectivity();

    const nlohmann::json road = { { "nets", { "TEST_A" } },
                                  { "path", { { { "layer", "F.Cu" }, { "points", { { -18, 0 }, { 18, 0 } } } } } } };
    nlohmann::json       report = call( "route_board", { { "mode", "from_scratch" }, { "time_s", 5 }, { "roads", { road } } } );

    BOOST_CHECK_EQUAL( report["lanes"]["placed"], 3 );
}




BOOST_AUTO_TEST_CASE( RouteBoardKeepsWhatIsLaidOfALaneWithAGap )
{
    // R4 asks for more room than the plan knows of, on every layer: nothing of TEST_A gets past it.  The lane stays up
    // to there on both sides, though its ends hang loose
    blank();
    NETINFO_ITEM* a = newNet( wxS( "TEST_A" ) );
    NETINFO_ITEM* wide = newNet( wxS( "TEST_WIDE" ) );
    auto          settings = m_board->GetDesignSettings().m_NetSettings;
    auto          asks = std::make_shared<NETCLASS>( wxS( "TEST_WIDE" ) );
    const int     room = mm( 4 );

    asks->SetClearance( room );
    settings->SetNetclass( wxS( "TEST_WIDE" ), asks );
    settings->SetNetclassPatternAssignment( wxS( "TEST_WIDE" ), wxS( "TEST_WIDE" ) );
    pad( wxS( "R2" ), a, -20, 0 );
    pad( wxS( "R3" ), a, 20, 0 );
    pad( wxS( "R4" ), wide, 0, 0.8 );

    ::PAD* post = m_board->FindFootprintByReference( wxS( "R4" ) )->Pads().front();
    post->SetAttribute( PAD_ATTRIB::PTH );
    post->SetLayerSet( ::PAD::PTHMask() );
    post->SetDrillSize( { mm( 0.3 ), mm( 0.3 ) } );

    PCB_SHAPE* outline = new PCB_SHAPE( m_board.get(), SHAPE_T::RECTANGLE );
    outline->SetLayer( Edge_Cuts );
    outline->SetStart( VECTOR2I( mm( -24 ), mm( -2 ) ) );
    outline->SetEnd( VECTOR2I( mm( 24 ), mm( 2 ) ) );
    m_board->Add( outline );

    m_board->SynchronizeNetsAndNetClasses( true );
    m_board->GetDesignSettings().m_DRCEngine->InitEngine( wxFileName() );
    m_board->BuildConnectivity();

    const nlohmann::json road = { { "nets", { "TEST_A" } },
                                  { "path", { { { "layer", "F.Cu" }, { "points", { { -18, 0 }, { 18, 0 } } } } } } };
    nlohmann::json       report = call( "route_board", { { "mode", "from_scratch" }, { "time_s", 5 }, { "roads", { road } } } );

    BOOST_CHECK_EQUAL( report["unrouted_count"], 1 );

    double left = 0, right = 0;

    for( PCB_TRACK* t : m_board->Tracks() )
        ( t->GetPosition().x < 0 ? left : right ) += t->GetLength();

    BOOST_CHECK_GT( left, room );
    BOOST_CHECK_GT( right, room );
}


BOOST_AUTO_TEST_CASE( RouteBoardLeadsNoLaneRoundIntoAnotherOne )
{
    // Two pads beside a channel ask more room than the plan gives them, one of the lane of TEST_A and one, further
    // on, of the lane of TEST_B: where TEST_A is led round its own, TEST_B keeps its lane
    blank();
    const double  half = 20, side = 5, wall = 13, channel = 1, notch = 0.6, padA = -5, padB = 8;
    NETINFO_ITEM* a = newNet( wxS( "TEST_A" ) );
    NETINFO_ITEM* n = newNet( wxS( "TEST_B" ) );
    pad( wxS( "R1" ), a, -half, -side );
    pad( wxS( "R2" ), a, half, -side );
    pad( wxS( "R3" ), n, -half, side );
    pad( wxS( "R4" ), n, half, side );

    auto picky = [&]( const wxString& aRef, double aX, double aY, double aClearance )
    {
        const wxString                net = wxS( "TEST_" ) + aRef;
        std::shared_ptr<NET_SETTINGS> settings = m_board->GetDesignSettings().m_NetSettings;
        auto                          wide = std::make_shared<NETCLASS>( net );

        pad( aRef, newNet( net ), aX, aY );
        wide->SetClearance( mm( aClearance ) );
        settings->SetNetclass( net, wide );
        settings->SetNetclassPatternAssignment( net, net );
        settings->ClearCacheForNet( net );
    };

    auto block = [&]( double aFrom, double aTo, double aSide )
    {
        PCB_SHAPE* shape = new PCB_SHAPE( m_board.get(), SHAPE_T::RECTANGLE );
        shape->SetLayer( F_Cu );
        shape->SetFilled( true );
        shape->SetStart( { mm( aFrom ), mm( aSide * channel ) } );
        shape->SetEnd( { mm( aTo ), mm( aSide * side ) } );
        m_board->Add( shape );
    };

    // The pads stand in notches of the walls
    block( -wall, padA - notch, -1 );
    block( padA + notch, wall, -1 );
    block( -wall, padB - notch, 1 );
    block( padB + notch, wall, 1 );

    picky( wxS( "X1" ), padA, -1.3, 0.6 );
    picky( wxS( "X2" ), padB, 1.3, 1.1 );
    m_board->SynchronizeNetsAndNetClasses( true );
    m_board->GetDesignSettings().m_DRCEngine->InitEngine( wxFileName() );
    m_board->BuildConnectivity();

    nlohmann::json report = call( "route_board",
                                  { { "mode", "from_scratch" },
                                    { "time_s", 5 },
                                    { "roads", { { { "nets", { "TEST_A", "TEST_B" } },
                                                   { "path", { { { "layer", "F.Cu" }, { "points", { { -17, 0 }, { 17, 0 } } } } } } } } } } );

    BOOST_CHECK_EQUAL( report["unrouted_count"], 0 );

    BOOST_CHECK( std::ranges::any_of( m_board->Tracks(),
                                      [&]( PCB_TRACK* t )
                                      {
                                          const auto [from, to] = std::minmax( { t->GetStart().x, t->GetEnd().x } );
                                          return t->GetNet() == n && t->GetLayer() == F_Cu && t->GetStart().y == t->GetEnd().y
                                                 && from < mm( padA - channel ) && to > mm( padA + channel );
                                      } ) );
}


BOOST_AUTO_TEST_CASE( RouteBoardLeavesAPinRowStraightOffThePart )
{
    // The lane passes the row's end nearer to the pin than over its top, but the other pins stand in the way there
    blank();
    NETINFO_ITEM* n = newNet( wxS( "TEST_N" ) );
    const double  laneY = -3.6, pinX = 2;

    addPart( wxS( "U1" ), wxS( "chip" ), { 0, 0 },
             { { "1", nullptr, "passive", { 0, 0 } },
               { "2", nullptr, "passive", { mm( 1 ), 0 } },
               { "3", n, "passive", { mm( pinX ), 0 } },
               { "4", nullptr, "passive", { mm( 3 ), 0 } },
               { "5", nullptr, "passive", { mm( 4 ), 0 } },
               { "6", nullptr, "passive", { mm( 4 ), mm( 6 ) } } } );
    pad( wxS( "R1" ), n, -1.2, 15 );
    m_board->BuildConnectivity();

    nlohmann::json report = call( "route_board",
                                  { { "mode", "from_scratch" },
                                    { "time_s", 5 },
                                    { "roads", { { { "nets", { "TEST_N" } },
                                                   { "path", { { { "layer", "B.Cu" },
                                                                 { "points", { { -1.2, 16 }, { -1.2, laneY }, { 12, laneY } } } } } } } } } } );

    BOOST_TEST_MESSAGE( report.dump() );
    BOOST_CHECK_EQUAL( report["unrouted_count"], 0 );
    BOOST_CHECK( std::ranges::any_of( m_board->Tracks(),
                                      [&]( PCB_TRACK* t )
                                      {
                                          return t->Type() == PCB_VIA_T
                                                 && ( t->GetPosition() - VECTOR2I( mm( pinX ), mm( laneY ) ) ).EuclideanNorm() < mm( 0.1 );
                                      } ) );
}


BOOST_AUTO_TEST_CASE( RouteBoardEntersALaneThatTurnsAwayAheadOfThePin )
{
    // The lane turns off along the row before it is ahead of the pin: out and over at 45 degrees never meets it, and
    // square to it stands the next pin
    blank();
    NETINFO_ITEM*  n = newNet( wxS( "TEST_N" ) );
    const VECTOR2I pin( mm( 2 ), 0 ), turn( mm( 1.8 ), mm( 0.5 ) ), end( mm( 14 ), mm( -11.7 ) );

    addPart( wxS( "U1" ), wxS( "chip" ), { 0, 0 },
             { { "1", nullptr, "passive", { 0, 0 } },
               { "2", nullptr, "passive", { mm( 1 ), 0 } },
               { "3", n, "passive", pin },
               { "4", nullptr, "passive", { mm( 3 ), 0 } },
               { "5", nullptr, "passive", { mm( 4 ), mm( 6 ) } } } );
    pad( wxS( "R1" ), n, 14, -11.7 );
    m_board->BuildConnectivity();

    nlohmann::json report = call( "route_board",
                                  { { "mode", "from_scratch" },
                                    { "time_s", 5 },
                                    { "roads", { { { "nets", { "TEST_N" } },
                                                   { "path", { { { "layer", "B.Cu" },
                                                                 { "points", { { 1.8, 16 }, { 1.8, 0.5 }, { 14, -11.7 } } } } } } } } } } );

    BOOST_TEST_MESSAGE( report.dump() );
    BOOST_CHECK_EQUAL( report["unrouted_count"], 0 );
    BOOST_CHECK( std::ranges::any_of( m_board->Tracks(),
                                      [&]( PCB_TRACK* t )
                                      {
                                          return t->Type() == PCB_VIA_T && SEG( turn, end ).Distance( t->GetPosition() ) < mm( 0.1 )
                                                 && ( t->GetPosition() - pin ).EuclideanNorm() < mm( 3 );
                                      } ) );
}


BOOST_AUTO_TEST_CASE( RouteBoardLeavesAPinByOneViaForAllItsLinks )
{
    // The pin on the back has a via into the lane beside it.  Its other link ends a little nearer the pin than that via,
    // but out past it: it goes on from there too, rather than by a second via.  No time to improve on the plan
    blank();
    NETINFO_ITEM* n = newNet( wxS( "TEST_N" ) );
    NETINFO_ITEM* m = newNet( wxS( "TEST_M" ) );
    const double  lane = 2, end = -16;

    pad( wxS( "R1" ), n, 0, 0 );
    m_board->FindFootprintByReference( wxS( "R1" ) )->Pads().front()->SetLayerSet( LSET( { B_Cu } ) );
    pad( wxS( "R2" ), n, end, lane );
    pad( wxS( "R3" ), n, 8, 0.2 );
    pad( wxS( "R4" ), m, end, lane + 1.5 );
    pad( wxS( "R5" ), m, 4, lane + 1.5 );

    for( const wxString& ref : { wxString( wxS( "R2" ) ), wxString( wxS( "R3" ) ) } )
        m_board->FindFootprintByReference( ref )->Pads().front()->SetLayerSet( LSET( { F_Cu } ) );

    m_board->BuildConnectivity();

    const nlohmann::json road = { { "nets", { "TEST_N", "TEST_M" } },
                                  { "path", { { { "layer", "F.Cu" }, { "points", { { end, lane }, { 1, lane } } } } } } };
    const nlohmann::json report = call( "route_board", { { "mode", "from_scratch" }, { "time_s", 0 }, { "roads", { road } } } );

    BOOST_CHECK_EQUAL( report["unrouted_count"], 0 );
    BOOST_CHECK_EQUAL( std::ranges::count_if( m_board->Tracks(), []( PCB_TRACK* t ) { return t->Type() == PCB_VIA_T; } ), 1 );
}


BOOST_AUTO_TEST_CASE( RouteBoardMovesTheViaBetweenTwoLanesOffAPad )
{
    // The road changes layer at the corner, a little too near a pad for a via there: it stands right beside, in the lane
    blank();
    NETINFO_ITEM*  n = newNet( wxS( "TEST_N" ) );
    const VECTOR2I corner( mm( 10 ), 0 );
    const double   padHalf = 0.3, gap = 0.3;

    pad( wxS( "R1" ), n, -2, 0 );
    pad( wxS( "R2" ), n, 10, 14 );
    pad( wxS( "R3" ), nullptr, 10 + gap + padHalf, 0 );
    m_board->BuildConnectivity();

    nlohmann::json report = call( "route_board",
                                  { { "mode", "from_scratch" },
                                    { "time_s", 5 },
                                    { "roads", { { { "nets", { "TEST_N" } },
                                                   { "path", { { { "layer", "F.Cu" }, { "points", { { -2, 0 }, { 10, 0 } } } },
                                                               { { "layer", "B.Cu" }, { "points", { { 10, 0 }, { 10, 14 } } } } } } } } } } );

    BOOST_CHECK_EQUAL( report["unrouted_count"], 0 );

    for( PCB_TRACK* t : m_board->Tracks() )
    {
        if( t->Type() == PCB_VIA_T )
            BOOST_TEST_MESSAGE( "via at " << t->GetPosition().x / 1e6 << " " << t->GetPosition().y / 1e6 );
    }

    BOOST_CHECK( std::ranges::any_of( m_board->Tracks(),
                                      [&]( PCB_TRACK* t )
                                      {
                                          return t->Type() == PCB_VIA_T && std::abs( t->GetPosition().y ) < mm( 0.01 )
                                                 && ( t->GetPosition() - corner ).EuclideanNorm() < mm( gap );
                                      } ) );
}


BOOST_AUTO_TEST_CASE( RouteBoardKeepsPlaneViasOffTheEndsOfRoads )
{
    // A goes from a road on the front to one on the back at the turn, so its via stands there. The narrow pour of R1 on
    // the inner plane runs towards it, and the via of R1 leaves it the room however near R1 is
    const VECTOR2I turn( 0, 0 );
    const double   half = 0.2; // of the width of the pour, along each axis

    blank();
    NETINFO_ITEM* g = newNet( wxS( "TEST_G" ) );
    NETINFO_ITEM* a = newNet( wxS( "TEST_A" ) );

    for( double off : { 0.8, 0.9, 1.0, 1.1, 1.2, 1.3, 1.4 } )
    {
        blank();
        pad( wxS( "R1" ), g, off, -off );
        pad( wxS( "R2" ), a, -20, 0 );
        pad( wxS( "R3" ), a, 0, 20 );

        ZONE* zone = new ZONE( m_board.get() );
        zone->SetLayerSet( LSET( { In1_Cu } ) );
        zone->SetNet( g );

        for( auto [px, py] : { std::pair{ half, half }, { off + 2 + half, half - off - 2 }, { off + 2 - half, -half - off - 2 }, { -half, -half } } )
            zone->AppendCorner( VECTOR2I( mm( px ), mm( py ) ), -1 );

        m_board->Add( zone );
        m_board->BuildConnectivity();

        const nlohmann::json roads = {
            { { "nets", { "TEST_A" } }, { "path", { { { "layer", "F.Cu" }, { "points", { { -18, 0 }, { 0, 0 } } } } } } },
            { { "nets", { "TEST_A" } }, { "path", { { { "layer", "B.Cu" }, { "points", { { 0, 0 }, { 0, 18 } } } } } } } };

        nlohmann::json report = call( "route_board", { { "mode", "from_scratch" }, { "time_s", 5 }, { "roads", roads } } );

        BOOST_CHECK_EQUAL( report["unrouted_count"], 0 );

        const NETCLASS& usual = *m_board->GetDesignSettings().m_NetSettings->GetDefaultNetclass();

        for( PCB_TRACK* t : m_board->Tracks() )
        {
            if( t->Type() == PCB_VIA_T && t->GetNet() == g )
                BOOST_CHECK_GE( ( t->GetPosition() - turn ).EuclideanNorm(), usual.GetViaDiameter() + usual.GetClearance() );
        }
    }
}


BOOST_AUTO_TEST_CASE( RouteBoardKeepsPlaneStubsOffTheEndsOfRoads )
{
    // The nearest place in the pour of R1 lies right past the turn, where A changes layer: the track there would take
    // the room of the via of A, so R1 goes to the pour the other way
    const VECTOR2I turn( 0, 0 );

    blank();
    NETINFO_ITEM* g = newNet( wxS( "TEST_G" ) );
    NETINFO_ITEM* a = newNet( wxS( "TEST_A" ) );

    pad( wxS( "R1" ), g, 0.9, 0.3 );
    pad( wxS( "R2" ), a, -20, 0 );
    pad( wxS( "R3" ), a, 0, 20 );

    ZONE* zone = new ZONE( m_board.get() );
    zone->SetLayerSet( LSET( { In1_Cu } ) );
    zone->SetNet( g );

    for( auto [px, py] : { std::pair{ -4.0, -0.8 }, { 0.0, -0.8 }, { 0.0, -1.6 }, { 4.0, -1.6 }, { 4.0, -4.0 }, { -4.0, -4.0 } } )
        zone->AppendCorner( VECTOR2I( mm( px ), mm( py ) ), -1 );

    m_board->Add( zone );
    m_board->BuildConnectivity();

    const nlohmann::json roads = {
        { { "nets", { "TEST_A" } }, { "path", { { { "layer", "F.Cu" }, { "points", { { -18, 0 }, { 0, 0 } } } } } } },
        { { "nets", { "TEST_A" } }, { "path", { { { "layer", "B.Cu" }, { "points", { { 0, 0 }, { 0, 18 } } } } } } } };

    nlohmann::json report = call( "route_board", { { "mode", "from_scratch" }, { "time_s", 5 }, { "roads", roads } } );

    BOOST_CHECK_EQUAL( report["unrouted_count"], 0 );

    const NETCLASS& usual = *m_board->GetDesignSettings().m_NetSettings->GetDefaultNetclass();

    for( PCB_TRACK* t : m_board->Tracks() )
    {
        if( t->Type() == PCB_TRACE_T && t->GetNet() == g )
        {
            BOOST_CHECK_GE( SEG( t->GetStart(), t->GetEnd() ).Distance( turn ),
                            usual.GetViaDiameter() / 2 + usual.GetClearance() + t->GetWidth() / 2 );
        }
    }
}


BOOST_AUTO_TEST_CASE( RouteBoardEntersALaneBehindThePartStraight )
{
    // The lane lies behind the row of pins and turns away just before the pin: the nearest point of it is the turn,
    // where the lanes of the other pins are, so the pin goes straight back to it
    blank();
    NETINFO_ITEM* n = newNet( wxS( "TEST_N" ) );

    addPart( wxS( "U1" ), wxS( "chip" ), { 0, 0 },
             { { "1", nullptr, "passive", { 0, 0 } },
               { "2", nullptr, "passive", { mm( 1 ), 0 } },
               { "3", n, "passive", { mm( 2 ), 0 } },
               { "4", nullptr, "passive", { mm( 3 ), 0 } },
               { "5", nullptr, "passive", { mm( 4 ), mm( 7 ) } } } );
    pad( wxS( "R1" ), n, -14, 2 );
    pad( wxS( "R2" ), n, 12, 12.5 );
    m_board->BuildConnectivity();

    nlohmann::json report = call( "route_board",
                                  { { "mode", "from_scratch" },
                                    { "time_s", 5 },
                                    { "roads", { { { "nets", { "TEST_N" } },
                                                   { "path", { { { "layer", "B.Cu" },
                                                                 { "points", { { -14, 2 }, { 1.5, 2 }, { 12, 12.5 } } } } } } } } } } );

    BOOST_CHECK_EQUAL( report["unrouted_count"], 0 );
    BOOST_CHECK( std::ranges::any_of( m_board->Tracks(),
                                      []( PCB_TRACK* t )
                                      {
                                          return t->Type() == PCB_VIA_T && std::abs( t->GetPosition().x - mm( 2 ) ) < mm( 0.1 )
                                                 && std::abs( t->GetPosition().y - mm( 2.5 ) ) < mm( 0.1 );
                                      } ) );
}


BOOST_AUTO_TEST_CASE( RouteBoardGivesAPlanePinItsViaBetweenTheViasOfItsRow )
{
    // The vias laid for the signals of the row stand past its end on both sides of the ground pin, and the other row is
    // too near for a via between the two; those of the signals are laid anew, so they do not keep the ground via out
    const double pitch = 0.5, rows = 1.4, stubMax = 2;
    const int    pins = 7, ground = 3;

    blank();
    NETINFO_ITEM*              g = newNet( wxS( "TEST_G" ) );
    std::vector<NETINFO_ITEM*> signals;

    for( int k = 0; k < pins; ++k )
        signals.push_back( k == ground ? g : newNet( wxString::Format( wxS( "TEST_%d" ), k ) ) );

    std::vector<PART_PAD> all;

    for( int k = 0; k < pins; ++k )
    {
        all.push_back( { "", signals[k], "passive", { mm( k * pitch ), 0 } } );
        all.push_back( { "", nullptr, "passive", { mm( k * pitch ), mm( rows ) } } );
    }

    addPart( wxS( "U1" ), wxS( "chip" ), { 0, 0 }, all );

    for( PAD* p : m_board->FindFootprintByReference( wxS( "U1" ) )->Pads() )
        p->SetSize( PADSTACK::ALL_LAYERS, { mm( 0.25 ), mm( 0.7 ) } );

    for( int k = 0; k < pins; ++k )
    {
        if( k == ground )
            continue;

        const wxString ref = wxString::Format( wxS( "R%d" ), k + 1 );
        pad( ref, signals[k], ( k - ground ) * 1.5, -15 );
        FOOTPRINT* part = m_board->FindFootprintByReference( ref );
        part->Flip( part->GetPosition(), FLIP_DIRECTION::LEFT_RIGHT );
    }

    ZONE* zone = new ZONE( m_board.get() );
    zone->SetLayerSet( LSET( { In1_Cu } ) );
    zone->SetNet( g );

    for( auto [x, y] : { std::pair{ -10, -20 }, { 13, -20 }, { 13, 10 }, { -10, 10 } } )
        zone->AppendCorner( VECTOR2I( mm( x ), mm( y ) ), -1 );

    m_board->Add( zone );
    m_board->BuildConnectivity();

    nlohmann::json nets;

    for( NETINFO_ITEM* n : signals )
    {
        if( n != g )
            nets.push_back( n->GetNetname().ToStdString() );
    }

    const nlohmann::json road = { { "nets", nets },
                                  { "path", { { { "layer", "B.Cu" }, { "points", { { 1.5, -2.2 }, { 1.5, -13 } } } } } } };

    nlohmann::json report = call( "route_board", { { "mode", "from_scratch" }, { "time_s", 5 }, { "roads", { road } } } );

    BOOST_CHECK_EQUAL( report["unrouted_count"], 0 );
    BOOST_CHECK( std::ranges::any_of( m_board->Tracks(),
                                      [&]( PCB_TRACK* t )
                                      {
                                          return t->Type() == PCB_VIA_T && t->GetNet() == g
                                                 && ( t->GetPosition() - VECTOR2I( mm( ground * pitch ), 0 ) ).EuclideanNorm() <= mm( stubMax );
                                      } ) );
}


BOOST_AUTO_TEST_CASE( RouteBoardLeadsAPlanePinUnderItsPartRoundTheOtherRow )
{
    // The other row is too near for a via straight in from the ground pin; past its end there is room, off to one side
    const double pitch = 0.5, rows = 1.3;
    const int    pins = 7, ground = 3;

    blank();
    NETINFO_ITEM*         g = newNet( wxS( "TEST_G" ) );
    std::vector<PART_PAD> all;

    for( int k = 0; k < pins; ++k )
    {
        all.push_back( { "", k == ground ? g : nullptr, "passive", { mm( k * pitch ), 0 } } );

        if( k <= ground )
            all.push_back( { "", nullptr, "passive", { mm( k * pitch ), mm( rows ) } } );
    }

    addPart( wxS( "U1" ), wxS( "chip" ), { 0, 0 }, all );

    for( PAD* p : m_board->FindFootprintByReference( wxS( "U1" ) )->Pads() )
        p->SetSize( PADSTACK::ALL_LAYERS, { mm( 0.25 ), mm( 0.7 ) } );

    ZONE* zone = new ZONE( m_board.get() );
    zone->SetLayerSet( LSET( { In1_Cu } ) );
    zone->SetNet( g );

    for( auto [x, y] : { std::pair{ -10, -10 }, { 13, -10 }, { 13, 10 }, { -10, 10 } } )
        zone->AppendCorner( VECTOR2I( mm( x ), mm( y ) ), -1 );

    m_board->Add( zone );
    m_board->BuildConnectivity();

    nlohmann::json report = call( "route_board", { { "mode", "from_scratch" }, { "time_s", 5 } } );

    BOOST_CHECK_EQUAL( report["unrouted_count"], 0 );
    BOOST_CHECK( std::ranges::any_of( m_board->Tracks(),
                                      [&]( PCB_TRACK* t )
                                      {
                                          return t->Type() == PCB_VIA_T && t->GetNet() == g && t->GetPosition().y > 0
                                                 && t->GetPosition().y < mm( rows );
                                      } ) );
}


BOOST_AUTO_TEST_CASE( ASupplyLeavesThePinsBetweenItsOwnAWayOut )
{
    // The supply pins 1 and 4 stand on both sides of the signal pin 2, and the board and the part close every way but
    // the one round its tip.  No via fits on that pin's way out: the supply goes under it, however dear its vias, when told
    // that nothing is dearer than crossing it
    blank();
    NETINFO_ITEM* v = newNet( wxS( "TEST_VDD" ) );
    NETINFO_ITEM* a = newNet( wxS( "TEST_A" ) );
    const double  half = 6, pitch = 0.4, row = 2, edge = 4.2;

    FOOTPRINT* fp = addPart( wxS( "U1" ), wxS( "MCU" ), VECTOR2I( 0, 0 ),
                             { { "1", v, "power_in", { 0, mm( row ) } }, { "2", a, "passive", { mm( pitch ), mm( row ) } },
                               { "3", nullptr, "passive", { mm( 2 * pitch ), mm( row ) } },
                               { "4", v, "power_in", { mm( 3 * pitch ), mm( row ) } }, { "5", nullptr, "passive", { 0, 0 } } } );

    for( PAD* p : fp->Pads() )
        p->SetSize( PADSTACK::ALL_LAYERS, p->GetNumber() == wxS( "5" ) ? VECTOR2I( mm( 2 * half - 0.4 ), mm( 3 ) ) : VECTOR2I( mm( 0.2 ), mm( 0.7 ) ) );

    pad( wxS( "R2" ), a, -4, 3.5 );

    PCB_SHAPE* outline = new PCB_SHAPE( m_board.get(), SHAPE_T::RECTANGLE );
    outline->SetLayer( Edge_Cuts );
    outline->SetStart( VECTOR2I( mm( -half ), mm( -half ) ) );
    outline->SetEnd( VECTOR2I( mm( half ), mm( edge ) ) );
    m_board->Add( outline );
    m_board->BuildConnectivity();

    PAD*       from = fp->FindPadByNumber( wxS( "1" ) );
    PAD*       to = fp->FindPadByNumber( wxS( "4" ) );
    NET_ROUTER search( *m_board, *v, {} );
    search.SetIntoPour( true );
    search.SetViaScale( 4 );
    search.SetWayOutCost( 1e5f );

    const NET_ROUTE route = search.Route( *from, from->GetPosition(), *to, to->GetPosition() );
    const SEG       wayOut( VECTOR2I( mm( pitch ), mm( row ) ), VECTOR2I( mm( pitch ), mm( edge ) ) );

    BOOST_REQUIRE_MESSAGE( route.failure.empty(), route.failure );

    for( const auto& item : route.built.items )
    {
        PCB_TRACK* track = static_cast<PCB_TRACK*>( item.get() );

        BOOST_CHECK( track->Type() == PCB_VIA_T || track->GetLayer() != F_Cu
                     || !SEG( track->GetStart(), track->GetEnd() ).Intersects( wayOut ) );
    }
}


BOOST_AUTO_TEST_CASE( RouteBoardLeadsALaneRoundBesideItsOwnVia )
{
    // The posts in the way ask for more room than the plan knows of, so the via the plan leaves the back by is cut out of the lane.
    // A new one goes in close by, rather than a second way along the front from R1
    blank();
    NETINFO_ITEM* a = newNet( wxS( "TEST_A" ) );
    auto          settings = m_board->GetDesignSettings().m_NetSettings;
    auto          asks = std::make_shared<NETCLASS>( wxS( "TEST_WIDE" ) );
    const double  back = 0, front = 10, start = -4, padHalf = 0.3;

    asks->SetClearance( mm( 0.3 ) );
    settings->SetNetclass( wxS( "TEST_WIDE" ), asks );
    settings->SetNetclassPatternAssignment( wxS( "TEST_WIDE*" ), wxS( "TEST_WIDE" ) );
    pad( wxS( "R1" ), a, start, 0 );
    pad( wxS( "R2" ), a, back, 0 );
    m_board->FindFootprintByReference( wxS( "R2" ) )->Pads().front()->SetLayerSet( LSET( { B_Cu } ) );

    // From R1 the front is open only by a long way round two walls
    for( int wall : { -1, 1 } )
    {
        for( int post = -4; post <= 10; ++post )
            pad( wxString::Format( wxS( "W%d" ), post + ( wall < 0 ? 10 : 30 ) ), nullptr, wall < 0 ? -2.6 : -1.2, wall * post * 0.7 );
    }

    pad( wxS( "R3" ), a, front, 0 );

    const double half = settings->GetDefaultNetclass()->GetTrackWidth() / 2e6;

    // Wherever between the two the plan puts its via, it is cut out
    for( int spot = 0; spot < 12; ++spot )
    {
        const int      post = 2 * ( spot % 6 ) - 5;
        const wxString ref = wxString::Format( wxS( "R%d" ), 10 + spot );

        pad( ref, newNet( wxString::Format( wxS( "TEST_WIDE%d" ), spot ) ), spot < 6 ? 3 : 7,
             post * ( padHalf + half + 0.25 ) );
        m_board->FindFootprintByReference( ref )->Pads().front()->SetLayerSet( LSET( { F_Cu, B_Cu } ) );
    }

    m_board->SynchronizeNetsAndNetClasses( true );
    m_board->GetDesignSettings().m_DRCEngine->InitEngine( wxFileName() );
    m_board->BuildConnectivity();

    nlohmann::json report = call( "route_board", { { "mode", "from_scratch" }, { "time_s", 5 } } );

    BOOST_CHECK_EQUAL( report["unrouted_count"], 0 );
    BOOST_CHECK( std::ranges::any_of( m_board->Tracks(), [&]( PCB_TRACK* t )
                                      {
                                          return t->Type() == PCB_VIA_T && t->GetStart().x > mm( back );
                                      } ) );
}


BOOST_AUTO_TEST_CASE( RouteBoardKeepsPlaneViasOutOfAPinsWay )
{
    // The nearest spot for the via of C1 is straight ahead of pin 2 of U1.  The net of that pin turns off to the right, so
    // no line of the plan keeps the via away
    blank();
    NETINFO_ITEM* g = newNet( wxS( "TEST_G" ) );
    NETINFO_ITEM* a = newNet( wxS( "TEST_A" ) );
    const double  pitch = 1, ahead = 1.8, beside = 0.9;

    addPart( wxS( "U1" ), wxS( "MCU" ), VECTOR2I( 0, 0 ),
             { { "1", nullptr, "passive", { mm( -pitch ), 0 } }, { "2", a, "passive", { 0, 0 } }, { "3", nullptr, "passive", { mm( pitch ), 0 } },
               { "4", nullptr, "passive", { mm( pitch ), mm( -4 ) } }, { "5", nullptr, "passive", { mm( -pitch ), mm( -4 ) } } } );
    pad( wxS( "C1" ), g, -beside, ahead );
    pad( wxS( "R2" ), a, 12, 1.5 );

    ZONE* zone = new ZONE( m_board.get() );
    zone->SetLayerSet( LSET( { In1_Cu } ) );
    zone->SetNet( g );

    for( auto [x, y] : { std::pair{ -10, -10 }, { 16, -10 }, { 16, 10 }, { -10, 10 } } )
        zone->AppendCorner( VECTOR2I( mm( x ), mm( y ) ), -1 );

    m_board->Add( zone );
    m_board->BuildConnectivity();

    nlohmann::json report = call( "route_board", { { "mode", "from_scratch" }, { "time_s", 5 } } );
    const NETCLASS& usual = *m_board->GetDesignSettings().m_NetSettings->GetDefaultNetclass();
    const int       room = usual.GetViaDiameter() / 2 + usual.GetClearance() + usual.GetTrackWidth() / 2;
    int             vias = 0;

    BOOST_TEST_CONTEXT( report.dump() )
    {
        BOOST_CHECK_EQUAL( report["unrouted_count"], 0 );

        for( PCB_TRACK* t : m_board->Tracks() )
        {
            if( t->Type() != PCB_VIA_T || t->GetNet() != g )
                continue;

            vias++;
            BOOST_CHECK_GE( SEG( VECTOR2I( 0, 0 ), VECTOR2I( 0, mm( ahead ) ) ).Distance( t->GetPosition() ), room );
        }

        BOOST_CHECK_EQUAL( vias, 1 );
    }
}


BOOST_AUTO_TEST_CASE( RouteBoardLeavesAJoinedNetAsItIs )
{
    // TEST_B is joined the long way round: no lane is laid for it when TEST_A is routed
    blank();
    NETINFO_ITEM* a = newNet( wxS( "TEST_A" ) );
    NETINFO_ITEM* n = newNet( wxS( "TEST_B" ) );
    pad( wxS( "R1" ), a, 0, 0 );
    pad( wxS( "R2" ), a, 10, 0 );
    pad( wxS( "R3" ), n, 25, -10 );
    pad( wxS( "R4" ), n, 25, 10 );
    draw( wxS( "TEST_B" ), { { mm( 25 ), mm( -10 ) }, { mm( 35 ), mm( 0 ) }, { mm( 25 ), mm( 10 ) } }, 0.25 );

    nlohmann::json report = call( "route_board", { { "mode", "complete" }, { "time_s", 5 } } );

    BOOST_TEST_MESSAGE( report.dump() );
    BOOST_CHECK_EQUAL( report["unrouted_count"], 0 );
    BOOST_CHECK_EQUAL( std::ranges::count_if( m_board->Tracks(), [&]( PCB_TRACK* t ) { return t->GetNet() == n; } ), 2 );
}


BOOST_AUTO_TEST_CASE( RouteBoardLeavesGroundForAPourNotYetAdded )
{
    blank();
    NETINFO_ITEM* g = newNet( wxS( "TEST_GND" ) );
    pad( wxS( "R1" ), g, 0, 0 );
    pad( wxS( "R2" ), g, 10, 0 );
    m_board->BuildConnectivity();

    nlohmann::json report = call( "route_board", { { "mode", "complete" }, { "time_s", 2 } } );

    BOOST_CHECK_EQUAL( report["pour_needed"], nlohmann::json::array( { "TEST_GND" } ) );

    for( PCB_TRACK* t : m_board->Tracks() )
        BOOST_CHECK_LT( t->GetLength(), mm( 2 ) );
}


BOOST_AUTO_TEST_CASE( RefillStitchesACutOffPieceOfPour )
{
    // A TEST_A track splits the front pour; R4's piece reaches the rest only through a via to the back
    blank();
    NETINFO_ITEM* a = newNet( wxS( "TEST_A" ) );
    NETINFO_ITEM* g = newNet( wxS( "TEST_GND" ) );
    pad( wxS( "R3" ), g, 0, 5 );
    pad( wxS( "R4" ), g, 10, 5 );
    pad( wxS( "R1" ), a, 5, -8 );
    pad( wxS( "R2" ), a, 5, 18 );
    draw( wxS( "TEST_A" ), { VECTOR2I( mm( 5 ), mm( -8 ) ), VECTOR2I( mm( 5 ), mm( 18 ) ) }, 0.25 );

    PCB_VIA* via = new PCB_VIA( m_board.get() );
    via->SetPosition( VECTOR2I( mm( 0 ), mm( 8 ) ) );
    via->SetWidth( PADSTACK::ALL_LAYERS, mm( 0.6 ) );
    via->SetDrill( mm( 0.3 ) );
    via->SetNet( g );
    m_board->Add( via );

    nlohmann::json corners = nlohmann::json::array();

    for( auto [x, y] : { std::pair( -4, -5 ), std::pair( 14, -5 ), std::pair( 14, 15 ), std::pair( -4, 15 ) } )
        corners.push_back( { { "x_mm", x }, { "y_mm", y } } );

    m_board->BuildConnectivity();

    PCB_EDIT_SESSION edit;
    edit.board = m_board.get();
    edit.commit = m_session.commit;
    edit.push = m_session.push;
    RegisterZoneTools( m_tools, edit );

    call( "add_zone", { { "net", "TEST_GND" }, { "layers", { "F.Cu", "B.Cu" } }, { "points", corners } } );

    nlohmann::json report = call( "refill_zones", nlohmann::json::object() );

    BOOST_TEST_MESSAGE( report.dump() );
    BOOST_REQUIRE_EQUAL( report["cut_off"].size(), 1 );
    BOOST_CHECK_EQUAL( report["cut_off"][0]["pads"], nlohmann::json::array( { "R4.1" } ) );
    BOOST_CHECK( report["cut_off"][0].contains( "stitched_at" ) );
    BOOST_CHECK( connected( wxS( "TEST_GND" ) ) );
}


BOOST_AUTO_TEST_CASE( RouteNetLeavesAPouredNetToItsZone )
{
    blank();
    NETINFO_ITEM* a = newNet( wxS( "TEST_A" ) );
    NETINFO_ITEM* g = newNet( wxS( "TEST_G" ) );
    pad( wxS( "R1" ), a, 0, 0 );
    pad( wxS( "R2" ), a, 10, 0 );
    pad( wxS( "R3" ), g, 0, 5 );
    pad( wxS( "R4" ), g, 10, 5 );

    ZONE* zone = new ZONE( m_board.get() );
    zone->SetLayer( B_Cu );
    zone->SetNet( g );
    zone->AppendCorner( VECTOR2I( mm( -5 ), mm( -5 ) ), -1 );
    zone->AppendCorner( VECTOR2I( mm( 15 ), mm( -5 ) ), -1 );
    zone->AppendCorner( VECTOR2I( mm( 15 ), mm( 10 ) ), -1 );
    zone->AppendCorner( VECTOR2I( mm( -5 ), mm( 10 ) ), -1 );
    m_board->Add( zone );
    m_board->BuildConnectivity();

    nlohmann::json report = call( "route_net", { { "net", "TEST_G" } } );

    BOOST_TEST_MESSAGE( report.dump() );
    BOOST_CHECK_EQUAL( report["completed"], true );
    BOOST_CHECK_EQUAL( report["stitch_vias"], 2 );

    for( PCB_TRACK* t : m_board->Tracks() )
    {
        BOOST_CHECK_MESSAGE( t->GetNetname() == wxS( "TEST_G" ), "copper drawn on another net" );
        BOOST_CHECK_MESSAGE( t->GetLength() < mm( 2 ), "a track was drawn on the poured net" );
    }
}


BOOST_AUTO_TEST_CASE( RouteNetGoesRoundAnotherNetsLocalPour )
{
    // A small pour of TEST_P sits across the straight way from R1 to R2
    blank();
    NETINFO_ITEM* a = newNet( wxS( "TEST_A" ) );
    NETINFO_ITEM* p = newNet( wxS( "TEST_P" ) );
    pad( wxS( "R1" ), a, 0, 0 );
    pad( wxS( "R2" ), a, 10, 0 );

    PCB_SHAPE* edge = new PCB_SHAPE( m_board.get(), SHAPE_T::RECTANGLE );
    edge->SetLayer( Edge_Cuts );
    edge->SetStart( VECTOR2I( mm( -10 ), mm( -10 ) ) );
    edge->SetEnd( VECTOR2I( mm( 20 ), mm( 10 ) ) );
    m_board->Add( edge );

    ZONE* zone = new ZONE( m_board.get() );
    zone->SetLayer( F_Cu );
    zone->SetNet( p );
    zone->AppendCorner( VECTOR2I( mm( 4 ), mm( -3 ) ), -1 );
    zone->AppendCorner( VECTOR2I( mm( 6 ), mm( -3 ) ), -1 );
    zone->AppendCorner( VECTOR2I( mm( 6 ), mm( 3 ) ), -1 );
    zone->AppendCorner( VECTOR2I( mm( 4 ), mm( 3 ) ), -1 );
    m_board->Add( zone );
    m_board->BuildConnectivity();

    BOOST_CHECK_EQUAL( call( "route_net", { { "net", "TEST_A" } } )["completed"], true );

    for( PCB_TRACK* t : m_board->Tracks() )
    {
        if( t->Type() != PCB_VIA_T && t->GetLayer() == F_Cu )
            BOOST_CHECK( !zone->Outline()->Collide( SEG( t->GetStart(), t->GetEnd() ) ) );
    }

    // TEST_P's own pads outside its pour are still routed to
    pad( wxS( "R3" ), p, 5, 0 );
    pad( wxS( "R4" ), p, 15, 5 );
    m_board->BuildConnectivity();

    call( "route_board", { { "mode", "complete" }, { "time_s", 2 } } );

    BOOST_CHECK( call( "get_ratsnest", { { "net", "TEST_P" } } )["nets"].empty() );
}


BOOST_AUTO_TEST_CASE( RouteNetNicksANarrowLocalPourRatherThanViaUnderIt )
{
    // A narrow pour of TEST_P reaches almost across the board between R1 and R2
    blank();
    NETINFO_ITEM* a = newNet( wxS( "TEST_A" ) );
    NETINFO_ITEM* p = newNet( wxS( "TEST_P" ) );
    pad( wxS( "R1" ), a, 0, 0 );
    pad( wxS( "R2" ), a, 10, 0 );

    PCB_SHAPE* edge = new PCB_SHAPE( m_board.get(), SHAPE_T::RECTANGLE );
    edge->SetLayer( Edge_Cuts );
    edge->SetStart( VECTOR2I( mm( -10 ), mm( -10 ) ) );
    edge->SetEnd( VECTOR2I( mm( 20 ), mm( 10 ) ) );
    m_board->Add( edge );

    ZONE* zone = new ZONE( m_board.get() );
    zone->SetLayer( F_Cu );
    zone->SetNet( p );
    zone->AppendCorner( VECTOR2I( mm( 4.75 ), mm( -9 ) ), -1 );
    zone->AppendCorner( VECTOR2I( mm( 5.25 ), mm( -9 ) ), -1 );
    zone->AppendCorner( VECTOR2I( mm( 5.25 ), mm( 9 ) ), -1 );
    zone->AppendCorner( VECTOR2I( mm( 4.75 ), mm( 9 ) ), -1 );
    m_board->Add( zone );
    m_board->BuildConnectivity();

    BOOST_CHECK_EQUAL( call( "route_net", { { "net", "TEST_A" } } )["completed"], true );

    for( PCB_TRACK* t : m_board->Tracks() )
        BOOST_CHECK( t->Type() != PCB_VIA_T );
}


BOOST_AUTO_TEST_CASE( RouteNetUsesTheTopPourWhenTheGroundPlaneIsInside )
{
    // Most parts are underneath, so the top is the far side; the ground there also has an inner plane
    blank();
    m_board->SetCopperLayerCount( 4 );
    m_board->SetEnabledLayers( m_board->GetEnabledLayers() | LSET( { In1_Cu, In2_Cu } ) );
    NETINFO_ITEM* a = newNet( wxS( "TEST_A" ) );
    NETINFO_ITEM* g = newNet( wxS( "TEST_G" ) );
    pad( wxS( "R1" ), a, 0, 0 );
    pad( wxS( "R2" ), a, 20, 0 );

    for( int i = 0; i < 3; ++i )
    {
        FOOTPRINT* under = new FOOTPRINT( m_board.get() );
        under->SetLayer( B_Cu );
        m_board->Add( under );
    }

    PCB_SHAPE* edge = new PCB_SHAPE( m_board.get(), SHAPE_T::RECTANGLE );
    edge->SetLayer( Edge_Cuts );
    edge->SetStart( VECTOR2I( mm( -5 ), mm( -5 ) ) );
    edge->SetEnd( VECTOR2I( mm( 25 ), mm( 5 ) ) );
    m_board->Add( edge );

    ZONE* zone = new ZONE( m_board.get() );
    zone->SetLayerSet( LSET( { F_Cu, In1_Cu } ) );
    zone->SetNet( g );

    for( auto [x, y] : { std::pair( -5, -5 ), { 25, -5 }, { 25, 5 }, { -5, 5 } } )
        zone->AppendCorner( VECTOR2I( mm( x ), mm( y ) ), -1 );

    m_board->Add( zone );
    m_board->BuildConnectivity();

    BOOST_CHECK_EQUAL( call( "route_net", { { "net", "TEST_A" } } )["completed"], true );

    BOOST_CHECK( std::none_of( m_board->Tracks().begin(), m_board->Tracks().end(),
                               []( PCB_TRACK* t ) { return t->Type() == PCB_VIA_T; } ) );
}


BOOST_AUTO_TEST_CASE( RouteNetKeepsSignalsOffTheInnerPlane )
{
    // A wall on both outer layers leaves only the inner ground plane as a way across
    for( bool signal : { true, false } )
    {
        blank();
        m_board->SetCopperLayerCount( 4 );
        m_board->SetEnabledLayers( m_board->GetEnabledLayers() | LSET( { In1_Cu, In2_Cu } ) );
        const wxString name = signal ? wxS( "TEST_A" ) : wxS( "+3.3V" );
        NETINFO_ITEM*  a = newNet( name );
        NETINFO_ITEM*  g = newNet( wxS( "TEST_G" ) );
        NETINFO_ITEM*  w = newNet( wxS( "TEST_W" ) );
        pad( wxS( "R1" ), a, 0, 0 );
        pad( wxS( "R2" ), a, 20, 0 );

        PCB_SHAPE* edge = new PCB_SHAPE( m_board.get(), SHAPE_T::RECTANGLE );
        edge->SetLayer( Edge_Cuts );
        edge->SetStart( VECTOR2I( mm( -5 ), mm( -5 ) ) );
        edge->SetEnd( VECTOR2I( mm( 25 ), mm( 5 ) ) );
        m_board->Add( edge );

        for( PCB_LAYER_ID layer : { F_Cu, B_Cu, In2_Cu } )
        {
            PCB_TRACK* wall = new PCB_TRACK( m_board.get() );
            wall->SetNet( w );
            wall->SetLayer( layer );
            wall->SetWidth( mm( 0.2 ) );
            wall->SetStart( VECTOR2I( mm( 10 ), mm( -4.7 ) ) );
            wall->SetEnd( VECTOR2I( mm( 10 ), mm( 4.7 ) ) );
            m_board->Add( wall );
        }

        ZONE* zone = new ZONE( m_board.get() );
        zone->SetLayerSet( LSET( { In1_Cu } ) );
        zone->SetNet( g );

        for( auto [x, y] : { std::pair( -5, -5 ), { 25, -5 }, { 25, 5 }, { -5, 5 } } )
            zone->AppendCorner( VECTOR2I( mm( x ), mm( y ) ), -1 );

        m_board->Add( zone );
        m_board->BuildConnectivity();

        BOOST_CHECK_EQUAL( call( "route_net", { { "net", name.ToStdString() } } )["completed"], !signal );
    }
}


BOOST_AUTO_TEST_CASE( RouteBoardSpokesAStarvedPadDespiteASolidPourElsewhere )
{
    // TEST_G's pour hugs R3's pad on three sides, leaving one thermal spoke; another TEST_G pour,
    // solid-connected, sits well away from it
    blank();
    NETINFO_ITEM* g = newNet( wxS( "TEST_G" ) );
    pad( wxS( "R3" ), g, 0, 0 );

    auto pour = [&]( double aX0, double aY0, double aX1, double aY1, ZONE_CONNECTION aConnection )
    {
        ZONE* zone = new ZONE( m_board.get() );
        zone->SetLayerSet( LSET( { F_Cu, B_Cu } ) );
        zone->SetNet( g );
        zone->SetPadConnection( aConnection );
        zone->SetThermalReliefGap( mm( 0.5 ) );

        for( auto [x, y] : { std::pair( aX0, aY0 ), { aX1, aY0 }, { aX1, aY1 }, { aX0, aY1 } } )
            zone->AppendCorner( VECTOR2I( mm( x ), mm( y ) ), -1 );

        m_board->Add( zone );
    };

    pour( -0.6, -0.6, 8, 0.6, ZONE_CONNECTION::THERMAL );
    pour( 20, 20, 25, 25, ZONE_CONNECTION::FULL );
    m_board->BuildConnectivity();

    call( "route_board", { { "mode", "complete" }, { "time_s", 2 } } );

    BOOST_CHECK( std::any_of( m_board->Tracks().begin(), m_board->Tracks().end(),
                              []( PCB_TRACK* t ) { return t->Type() != PCB_VIA_T; } ) );
}


BOOST_AUTO_TEST_CASE( RouteBoardGivesAPadShortOfSpokesATrackIntoThePour )
{
    // The pour lies to one side of J1, a pad with a hole, and reaches round it only by a tongue: one spoke of four.  A
    // track into the pour makes the second, without a via
    blank();
    NETINFO_ITEM* g = newNet( wxS( "TEST_G" ) );
    const double  size = 1, drill = 0.6, tongue = 0.6, deep = 6, farX = 8;

    pad( wxS( "J1" ), g, 0, 0 );
    PAD* pin = m_board->GetPads().front();
    pin->SetSize( PADSTACK::ALL_LAYERS, VECTOR2I( mm( size ), mm( size ) ) );
    pin->SetAttribute( PAD_ATTRIB::PTH );
    pin->SetDrillSize( VECTOR2I( mm( drill ), mm( drill ) ) );
    pin->SetLayerSet( PAD::PTHMask() );
    pin->SetThermalSpokeAngle( F_Cu, ANGLE_90 );

    ZONE* zone = new ZONE( m_board.get() );
    zone->SetLayerSet( LSET( { F_Cu, B_Cu } ) );
    zone->SetNet( g );
    zone->SetPadConnection( ZONE_CONNECTION::THERMAL );
    zone->SetThermalReliefGap( mm( 0.5 ) );

    for( auto [x, y] : { std::pair( -tongue, -tongue ), { tongue, -tongue }, { tongue, -deep }, { farX, -deep }, { farX, deep },
                         { tongue, deep }, { tongue, tongue }, { -tongue, tongue } } )
    {
        zone->AppendCorner( VECTOR2I( mm( x ), mm( y ) ), -1 );
    }

    m_board->Add( zone );
    m_board->BuildConnectivity();

    call( "route_board", { { "mode", "complete" }, { "time_s", 2 } } );

    std::map<PCB_LAYER_ID, int> tracks;
    int                         vias = 0;

    for( PCB_TRACK* t : m_board->Tracks() )
        t->Type() == PCB_VIA_T ? ++vias : ++tracks[t->GetLayer()];

    BOOST_CHECK_EQUAL( vias, 0 );
    BOOST_CHECK_EQUAL( tracks[F_Cu], 1 );
    BOOST_CHECK_EQUAL( tracks[B_Cu], 1 );
}


BOOST_AUTO_TEST_CASE( RouteBoardLeavesNamedPlaneNetsWithoutAZone )
{
    // No zone yet: TEST_G is named as a net the caller will pour
    blank();
    NETINFO_ITEM* g = newNet( wxS( "TEST_G" ) );
    pad( wxS( "R3" ), g, 0, 5 );
    pad( wxS( "R4" ), g, 10, 5 );
    m_board->BuildConnectivity();

    nlohmann::json report = call( "route_board", { { "mode", "from_scratch" },
                                                   { "time_s", 2 },
                                                   { "plane_nets", { "TEST_G" } } } );

    BOOST_CHECK_EQUAL( report["plane_nets"], nlohmann::json::array( { "TEST_G" } ) );
    BOOST_CHECK_EQUAL( report["stitch_vias"], 2 );

    for( PCB_TRACK* t : m_board->Tracks() )
        BOOST_CHECK( t->Type() == PCB_VIA_T || t->GetLength() < mm( 2 ) );
}


BOOST_AUTO_TEST_CASE( RouteBoardPutsTwoViasAtAPowerLayerChange )
{
    // A long wall on the top layer: the supply has to dive under it and come back
    blank();
    NETINFO_ITEM* v = newNet( wxS( "+5V_TEST" ) );
    newNet( wxS( "TEST_B" ) );
    pad( wxS( "R1" ), v, 0, 0 );
    pad( wxS( "R2" ), v, 10, 0 );
    draw( wxS( "TEST_B" ), { { mm( 5 ), mm( -20 ) }, { mm( 5 ), mm( 20 ) } }, 0.25 );
    m_board->BuildConnectivity();

    call( "route_board", { { "mode", "complete" }, { "time_s", 2 } } );

    BOOST_CHECK_EQUAL( std::count_if( m_board->Tracks().begin(), m_board->Tracks().end(),
                                      []( PCB_TRACK* t ) { return t->Type() == PCB_VIA_T; } ),
                       4 );
}


BOOST_AUTO_TEST_CASE( RouteBoardTakesNoLongWayRoundToSaveVias )
{
    // Two vias lead under the wall; the way round its end, on one layer, is some 60 mm
    blank();
    NETINFO_ITEM* a = newNet( wxS( "TEST_A" ) );
    const double  wall = 30, apart = 10, edgeAt = 40, in = 3;

    newNet( wxS( "TEST_B" ) );
    pad( wxS( "R1" ), a, 0, 0 );
    pad( wxS( "R2" ), a, apart, 0 );
    draw( wxS( "TEST_B" ), { { mm( apart / 2 ), mm( -wall ) }, { mm( apart / 2 ), mm( wall ) } }, 0.25 ).front()->SetLocked( true );

    draw( wxS( "TEST_A" ), { { mm( 0 ), mm( 0 ) }, { mm( in ), mm( 0 ) } }, 0.25 );
    draw( wxS( "TEST_A" ), { { mm( in ), mm( 0 ) }, { mm( apart - in ), mm( 0 ) } }, 0.25, false, B_Cu );
    draw( wxS( "TEST_A" ), { { mm( apart - in ), mm( 0 ) }, { mm( apart ), mm( 0 ) } }, 0.25 );

    for( double x : { in, apart - in } )
    {
        PCB_VIA* via = new PCB_VIA( m_board.get() );
        via->SetPosition( { mm( x ), mm( 0 ) } );
        via->SetWidth( PADSTACK::ALL_LAYERS, mm( 0.6 ) );
        via->SetDrill( mm( 0.3 ) );
        via->SetNet( a );
        m_board->Add( via );
    }

    PCB_SHAPE* edge = new PCB_SHAPE( m_board.get(), SHAPE_T::RECTANGLE );
    edge->SetLayer( Edge_Cuts );
    edge->SetStart( { mm( -edgeAt ), mm( -edgeAt ) } );
    edge->SetEnd( { mm( edgeAt ), mm( edgeAt ) } );
    m_board->Add( edge );
    m_board->BuildConnectivity();

    call( "route_board", { { "mode", "improve" }, { "time_s", 5 } } );

    BOOST_CHECK( connected( wxS( "TEST_A" ) ) );
    BOOST_CHECK_LT( netLength( wxS( "TEST_A" ) ), 2 * apart );
}


BOOST_AUTO_TEST_CASE( RouteBoardImprovesAPlannedLinkThatIsOnNoRoad )
{
    // Two slanted pads leave a way between them, but the plan, to which a pad is its box, sees a wall and dives under it
    blank();
    NETINFO_ITEM* a = newNet( wxS( "TEST_A" ) );
    const double  out = 4.5, barX = 0.5, barY = 8, off = 3, blockX = 6, blockY = 8, blockAt = 9.8, half = 15;

    FOOTPRINT* fp = addPart( wxS( "U1" ), wxS( "MCU" ), VECTOR2I( 0, 0 ),
                             { { "1", nullptr, "passive", { 0, mm( -off ) } }, { "2", nullptr, "passive", { 0, mm( off ) } },
                               { "3", nullptr, "passive", { 0, mm( -blockAt ) } }, { "4", nullptr, "passive", { 0, mm( blockAt ) } } } );

    for( PAD* p : fp->Pads() )
    {
        const bool bar = p->GetNumber() == wxS( "1" ) || p->GetNumber() == wxS( "2" );

        p->SetSize( PADSTACK::ALL_LAYERS, bar ? VECTOR2I( mm( barX ), mm( barY ) ) : VECTOR2I( mm( blockX ), mm( blockY ) ) );
        p->SetOrientation( bar ? ANGLE_45 : ANGLE_0 );
    }

    pad( wxS( "R1" ), a, -out, 0 );
    pad( wxS( "R2" ), a, out, 0 );

    PCB_SHAPE* outline = new PCB_SHAPE( m_board.get(), SHAPE_T::RECTANGLE );
    outline->SetLayer( Edge_Cuts );
    outline->SetStart( VECTOR2I( mm( -half ), mm( -half ) ) );
    outline->SetEnd( VECTOR2I( mm( half ), mm( half ) ) );
    m_board->Add( outline );
    m_board->BuildConnectivity();

    const nlohmann::json report = call( "route_board", { { "mode", "from_scratch" }, { "time_s", 5 } } );

    BOOST_TEST_MESSAGE( report.dump() );
    BOOST_CHECK_EQUAL( report["unrouted_count"], 0 );
    BOOST_CHECK_EQUAL( std::ranges::count_if( m_board->Tracks(), []( PCB_TRACK* t ) { return t->Type() == PCB_VIA_T; } ), 0 );
}


BOOST_AUTO_TEST_CASE( RouteBoardImprovesTheEndOfALaneOffItsRoad )
{
    // TEST_A runs on a road from R3 to R1 only; from there on to R2 it is a net like any other.  The plan dives under the
    // slanted pads, which leave a way between them
    blank();
    NETINFO_ITEM* a = newNet( wxS( "TEST_A" ) );
    const double  out = 4.5, barX = 0.5, barY = 8, off = 3, blockX = 6, blockY = 8, blockAt = 9.8, half = 15, far = 30;

    FOOTPRINT* fp = addPart( wxS( "U1" ), wxS( "MCU" ), VECTOR2I( 0, 0 ),
                             { { "1", nullptr, "passive", { 0, mm( -off ) } }, { "2", nullptr, "passive", { 0, mm( off ) } },
                               { "3", nullptr, "passive", { 0, mm( -blockAt ) } }, { "4", nullptr, "passive", { 0, mm( blockAt ) } } } );

    for( PAD* p : fp->Pads() )
    {
        const bool bar = p->GetNumber() == wxS( "1" ) || p->GetNumber() == wxS( "2" );

        p->SetSize( PADSTACK::ALL_LAYERS, bar ? VECTOR2I( mm( barX ), mm( barY ) ) : VECTOR2I( mm( blockX ), mm( blockY ) ) );
        p->SetOrientation( bar ? ANGLE_45 : ANGLE_0 );
    }

    pad( wxS( "R1" ), a, -out, 0 );
    pad( wxS( "R2" ), a, out, 0 );
    pad( wxS( "R3" ), a, -far, 0 );

    PCB_SHAPE* outline = new PCB_SHAPE( m_board.get(), SHAPE_T::RECTANGLE );
    outline->SetLayer( Edge_Cuts );
    outline->SetStart( VECTOR2I( mm( -far - half ), mm( -half ) ) );
    outline->SetEnd( VECTOR2I( mm( half ), mm( half ) ) );
    m_board->Add( outline );
    m_board->BuildConnectivity();

    const nlohmann::json road = { { "nets", { "TEST_A" } },
                                  { "path", { { { "layer", "F.Cu" }, { "points", { { -far + 1, 0 }, { -2 * out, 0 } } } } } } };
    const nlohmann::json report = call( "route_board", { { "mode", "from_scratch" }, { "time_s", 5 }, { "roads", { road } } } );

    BOOST_TEST_MESSAGE( report.dump() );
    BOOST_CHECK_EQUAL( report["unrouted_count"], 0 );
    BOOST_CHECK_EQUAL( std::ranges::count_if( m_board->Tracks(), []( PCB_TRACK* t ) { return t->Type() == PCB_VIA_T; } ), 0 );
}


BOOST_AUTO_TEST_CASE( RouteBoardImprovesASupplyLinkLaidBeforeThePlan )
{
    // The way out of the signal pin is kept free while the supply is joined to its cap, so that dives under it.  Behind
    // the pins there is a way round without a via
    blank();
    NETINFO_ITEM* v = newNet( wxS( "TEST_VDD" ) );
    NETINFO_ITEM* a = newNet( wxS( "TEST_A" ) );
    const double  row = -4, pitch = 1, capX = 1, capY = -5.5, signalX = -1, farY = -24, edgeAt = 26;
    const int     pins = 9, supplyPin = 2, signalPin = 3;

    std::vector<PART_PAD> ic;

    for( int k = 0; k < pins; ++k )
    {
        ic.push_back( { wxString::Format( wxS( "%d" ), k + 1 ), k == supplyPin ? v : k == signalPin ? a : nullptr,
                        k == supplyPin ? "power_in" : "passive", { mm( ( k - pins / 2 ) * pitch ), mm( row ) } } );
    }

    for( PAD* p : addPart( wxS( "U1" ), wxS( "MCU" ), VECTOR2I( 0, 0 ), ic )->Pads() )
        p->SetSize( PADSTACK::ALL_LAYERS, VECTOR2I( mm( 0.5 ), mm( 0.5 ) ) );

    pad( wxS( "C1" ), v, capX, capY );
    pad( wxS( "R1" ), a, signalX, farY );

    PCB_SHAPE* outline = new PCB_SHAPE( m_board.get(), SHAPE_T::RECTANGLE );
    outline->SetLayer( Edge_Cuts );
    outline->SetStart( VECTOR2I( mm( -edgeAt ), mm( -edgeAt ) ) );
    outline->SetEnd( VECTOR2I( mm( edgeAt ), mm( edgeAt ) ) );
    m_board->Add( outline );
    m_board->BuildConnectivity();

    // On a road the signal is in no group, which would untangle the two as well
    const nlohmann::json road = { { "nets", { "TEST_A" } },
                                  { "path", { { { "layer", "F.Cu" }, { "points", { { signalX, 2 * row }, { signalX, farY - row } } } } } } };
    const nlohmann::json report = call( "route_board", { { "mode", "from_scratch" }, { "time_s", 5 }, { "roads", { road } } } );

    BOOST_TEST_MESSAGE( report.dump() );
    BOOST_CHECK_EQUAL( report["unrouted_count"], 0 );
    BOOST_CHECK_EQUAL( std::ranges::count_if( m_board->Tracks(), []( PCB_TRACK* t ) { return t->Type() == PCB_VIA_T; } ), 0 );
}


BOOST_AUTO_TEST_CASE( RouteBoardRoutesTheNetsAboutAnIcAgainTogether )
{
    // The supply runs straight across the short way of the signal, which goes round its end.  Each alone is as short as
    // it can be; with the signal straight and the supply round it there is less track
    blank();
    NETINFO_ITEM* v = newNet( wxS( "TEST_VDD" ) );
    NETINFO_ITEM* a = newNet( wxS( "TEST_A" ) );
    const double  across = 4, up = 1.5, round = 5.5, row = -4, pitch = 1, edgeAt = 12;
    const int     pins = 9;

    std::vector<PART_PAD> ic;

    for( int k = 0; k < pins; ++k )
        ic.push_back( { wxString::Format( wxS( "%d" ), k + 1 ), nullptr, "passive", { mm( ( k - pins / 2 ) * pitch ), mm( row ) } } );

    for( PAD* p : addPart( wxS( "U1" ), wxS( "MCU" ), VECTOR2I( 0, 0 ), ic )->Pads() )
        p->SetSize( PADSTACK::ALL_LAYERS, VECTOR2I( mm( 0.5 ), mm( 0.5 ) ) );

    pad( wxS( "C1" ), v, -across, 0 );
    pad( wxS( "C2" ), v, across, 0 );
    pad( wxS( "R1" ), a, 0, -up );
    pad( wxS( "R2" ), a, 0, up );
    draw( wxS( "TEST_VDD" ), { { mm( -across ), 0 }, { mm( across ), 0 } }, 0.38 );
    draw( wxS( "TEST_A" ), { { 0, mm( -up ) }, { mm( round ), mm( -up ) }, { mm( round ), mm( up ) }, { 0, mm( up ) } }, 0.25 );

    PCB_SHAPE* edge = new PCB_SHAPE( m_board.get(), SHAPE_T::RECTANGLE );
    edge->SetLayer( Edge_Cuts );
    edge->SetStart( { mm( -edgeAt ), mm( -edgeAt ) } );
    edge->SetEnd( { mm( edgeAt ), mm( edgeAt ) } );
    m_board->Add( edge );
    m_board->BuildConnectivity();

    call( "route_board", { { "mode", "improve" }, { "time_s", 5 } } );

    BOOST_CHECK( connected( wxS( "TEST_A" ) ) );
    BOOST_CHECK( connected( wxS( "TEST_VDD" ) ) );
    BOOST_CHECK_LT( netLength( wxS( "TEST_A" ) ), 3 * up );
    BOOST_CHECK_LT( netLength( wxS( "TEST_VDD" ) ), 2 * 2 * across );
}


BOOST_AUTO_TEST_CASE( RouteNetPutsAViaWhereItsTracksMeetUnderAnOldPour )
{
    // The tracks of the two sides end at one point, and a pour filled before they were laid touches both: the net is
    // to be joined there, not at a corner of the pour
    blank();
    NETINFO_ITEM* a = newNet( wxS( "TEST_A" ) );
    const double  far = 6, side = 3;

    pad( wxS( "R1" ), a, -far, 0 );
    pad( wxS( "R2" ), a, far, 0 );
    m_board->FindFootprintByReference( wxS( "R2" ) )->Pads().front()->SetLayerSet( LSET( { B_Cu } ) );
    draw( wxS( "TEST_A" ), { { mm( -far ), 0 }, { 0, 0 } }, 0.25 );
    draw( wxS( "TEST_A" ), { { 0, 0 }, { mm( far ), 0 } }, 0.25, false, B_Cu );

    ZONE* zone = new ZONE( m_board.get() );
    zone->SetLayerSet( LSET( { F_Cu, B_Cu } ) );
    zone->SetNet( newNet( wxS( "TEST_GND" ) ) );

    for( const VECTOR2I& at : { VECTOR2I( -1, -1 ), VECTOR2I( 1, -1 ), VECTOR2I( 1, 1 ), VECTOR2I( -1, 1 ) } )
        zone->AppendCorner( VECTOR2I( mm( at.x * side ), mm( at.y * side ) ), -1 );

    m_board->Add( zone );

    for( PCB_LAYER_ID layer : { F_Cu, B_Cu } )
        zone->SetFilledPolysList( layer, *zone->Outline() );

    zone->SetIsFilled( true );
    m_board->BuildConnectivity();

    call( "route_net", { { "net", "TEST_A" } } );

    BOOST_CHECK( connected( wxS( "TEST_A" ) ) );
}


BOOST_AUTO_TEST_CASE( RouteBoardLeavesTheViaOfAWayPastAnIc )
{
    // As above, and a net from edge to edge changes sides beside the part.  Its ends are far from there, so it stays as
    // it is, its via too: with that gone the net is open however the rest is routed
    blank();
    NETINFO_ITEM* v = newNet( wxS( "TEST_VDD" ) );
    NETINFO_ITEM* a = newNet( wxS( "TEST_A" ) );
    NETINFO_ITEM* past = newNet( wxS( "TEST_PAST" ) );
    const double  across = 4, up = 1.5, round = 5.5, row = -4, pitch = 1, far = 18, beside = -2.75, edgeAt = 20;
    const int     pins = 9;

    std::vector<PART_PAD> ic;

    for( int k = 0; k < pins; ++k )
        ic.push_back( { wxString::Format( wxS( "%d" ), k + 1 ), nullptr, "passive", { mm( ( k - pins / 2 ) * pitch ), mm( row ) } } );

    for( PAD* p : addPart( wxS( "U1" ), wxS( "MCU" ), VECTOR2I( 0, 0 ), ic )->Pads() )
        p->SetSize( PADSTACK::ALL_LAYERS, VECTOR2I( mm( 0.5 ), mm( 0.5 ) ) );

    pad( wxS( "C1" ), v, -across, 0 );
    pad( wxS( "C2" ), v, across, 0 );
    pad( wxS( "R1" ), a, 0, -up );
    pad( wxS( "R2" ), a, 0, up );
    pad( wxS( "J1" ), past, -far, beside );
    pad( wxS( "J2" ), past, far, beside );
    m_board->FindFootprintByReference( wxS( "J2" ) )->Pads().front()->SetLayerSet( LSET( { B_Cu } ) );

    draw( wxS( "TEST_VDD" ), { { mm( -across ), 0 }, { mm( across ), 0 } }, 0.38 );
    draw( wxS( "TEST_A" ), { { 0, mm( -up ) }, { mm( round ), mm( -up ) }, { mm( round ), mm( up ) }, { 0, mm( up ) } }, 0.25 );
    draw( wxS( "TEST_PAST" ), { { mm( -far ), mm( beside ) }, { 0, mm( beside ) } }, 0.25 );
    draw( wxS( "TEST_PAST" ), { { 0, mm( beside ) }, { mm( far ), mm( beside ) } }, 0.25, false, B_Cu );
    const KIID via = drawVia( wxS( "TEST_PAST" ), { 0, mm( beside ) }, 0.6, 0.3 )->m_Uuid;

    // The pour is as it was filled before that net was laid: it touches both sides of it
    ZONE* zone = new ZONE( m_board.get() );
    zone->SetLayerSet( LSET( { F_Cu, B_Cu } ) );
    zone->SetNet( newNet( wxS( "TEST_GND" ) ) );

    for( const VECTOR2I& at : { VECTOR2I( -3, -4 ), VECTOR2I( 3, -4 ), VECTOR2I( 3, -2 ), VECTOR2I( -3, -2 ) } )
        zone->AppendCorner( VECTOR2I( mm( at.x ), mm( at.y ) ), -1 );

    m_board->Add( zone );

    for( PCB_LAYER_ID layer : { F_Cu, B_Cu } )
        zone->SetFilledPolysList( layer, *zone->Outline() );

    zone->SetIsFilled( true );

    PCB_SHAPE* edge = new PCB_SHAPE( m_board.get(), SHAPE_T::RECTANGLE );
    edge->SetLayer( Edge_Cuts );
    edge->SetStart( { mm( -edgeAt ), mm( -edgeAt ) } );
    edge->SetEnd( { mm( edgeAt ), mm( edgeAt ) } );
    m_board->Add( edge );
    m_board->BuildConnectivity();

    call( "route_board", { { "mode", "improve" }, { "time_s", 5 } } );

    for( const wxString& name : { wxS( "TEST_A" ), wxS( "TEST_VDD" ), wxS( "TEST_PAST" ) } )
        BOOST_CHECK( connected( name ) );

    BOOST_CHECK( std::ranges::any_of( m_board->Tracks(), [&]( PCB_TRACK* i ) { return i->m_Uuid == via; } ) );

    BOOST_CHECK_LT( netLength( wxS( "TEST_A" ) ), 3 * up );
}


BOOST_AUTO_TEST_CASE( RouteBoardEndsAboutItsTimeWithAPartOfManyNets )
{
    // Every net is there, from one row of the part to a pin of the other across those of the rest: taken up together,
    // they keep giving way to each other
    blank();
    const int    pins = 16, mix = 7; // no common factor: each pin leads to one of its own
    const double pitch = 1.3, rowPitch = 0.7, across = ( pins + 1 ) * rowPitch, size = 0.6, hole = 0.3, width = 0.25, edgeAt = 2;
    const double timeCap = 1, atMost = 30; // s: a try begun in time is finished, without a limit they take 100

    std::vector<PART_PAD> ic;

    for( int k = 0; k < pins; ++k )
    {
        const wxString name = wxString::Format( wxS( "TEST_%d" ), k );
        NETINFO_ITEM*  net = newNet( name );
        const double   from = k * pitch, to = ( k * mix % pins + 0.5 ) * pitch, row = ( k + 1 ) * rowPitch;

        ic.push_back( { wxString::Format( wxS( "%d" ), k + 1 ), net, "passive", { mm( from ), 0 } } );
        ic.push_back( { wxString::Format( wxS( "%d" ), pins + k + 1 ), net, "passive", { mm( to ), mm( across ) } } );

        draw( name, { { mm( from ), 0 }, { mm( from ), mm( row ) } }, width, false, B_Cu );
        draw( name, { { mm( from ), mm( row ) }, { mm( to ), mm( row ) } }, width );
        draw( name, { { mm( to ), mm( row ) }, { mm( to ), mm( across ) } }, width, false, B_Cu );
        drawVia( name, { mm( from ), mm( row ) }, size, hole );
        drawVia( name, { mm( to ), mm( row ) }, size, hole );
    }

    for( PAD* p : addPart( wxS( "U1" ), wxS( "MCU" ), VECTOR2I( 0, 0 ), ic )->Pads() )
    {
        p->SetAttribute( PAD_ATTRIB::PTH );
        p->SetLayerSet( PAD::PTHMask() );
        p->SetSize( PADSTACK::ALL_LAYERS, VECTOR2I( mm( size ), mm( size ) ) );
        p->SetDrillSize( { mm( hole ), mm( hole ) } );
    }

    PCB_SHAPE* edge = new PCB_SHAPE( m_board.get(), SHAPE_T::RECTANGLE );
    edge->SetLayer( Edge_Cuts );
    edge->SetStart( { mm( -edgeAt ), mm( -edgeAt ) } );
    edge->SetEnd( { mm( pins * pitch + edgeAt ), mm( across + edgeAt ) } );
    m_board->Add( edge );
    m_board->BuildConnectivity();

    const nlohmann::json report = call( "route_board", { { "mode", "improve" }, { "time_s", timeCap } } );

    BOOST_CHECK_LT( report["time_s"].get<double>(), atMost );
}


BOOST_AUTO_TEST_CASE( RouteBoardImprovesWhatTheNetsAboutAnIcMadeWayFor )
{
    // The signal goes round the end of the supply and shuts R3 in, so TEST_B leaves by a via.  Routed again together, the
    // signal runs straight: only then is there a way for TEST_B without one.
    blank();
    NETINFO_ITEM* v = newNet( wxS( "TEST_VDD" ) );
    NETINFO_ITEM* a = newNet( wxS( "TEST_A" ) );
    NETINFO_ITEM* c = newNet( wxS( "TEST_B" ) );
    const double  left = -8, right = 3.7, up = 2.5, inX = 4.6, round = 5.9, hopY = 1.1, farX = 24, icX = -2.75, row = -5, pitch = 0.5, edgeAt = 12, edgeLeft = -8.9, edgeX = 28;
    const int     pins = 9;

    std::vector<PART_PAD> ic;

    for( int k = 0; k < pins; ++k )
        ic.push_back( { wxString::Format( wxS( "%d" ), k + 1 ), nullptr, "passive", { mm( ( k - pins / 2 ) * pitch ), mm( row ) } } );

    for( PAD* p : addPart( wxS( "U1" ), wxS( "MCU" ), VECTOR2I( mm( icX ), 0 ), ic )->Pads() )
        p->SetSize( PADSTACK::ALL_LAYERS, VECTOR2I( mm( 0.3 ), mm( 0.3 ) ) );

    pad( wxS( "C1" ), v, left, 0 );
    pad( wxS( "C2" ), v, right, 0 );
    pad( wxS( "R1" ), a, 0, -up );
    pad( wxS( "R2" ), a, 0, up );

    pad( wxS( "R3" ), c, inX, 0 );
    pad( wxS( "R4" ), c, farX, 0 );

    ::PAD* through = m_board->FindFootprintByReference( wxS( "R4" ) )->Pads().front();
    through->SetAttribute( PAD_ATTRIB::PTH );
    through->SetLayerSet( ::PAD::PTHMask() );
    through->SetDrillSize( { mm( 0.3 ), mm( 0.3 ) } );

    draw( wxS( "TEST_VDD" ), { { mm( left ), 0 }, { mm( right ), 0 } }, 0.38 );
    draw( wxS( "TEST_A" ), { { 0, mm( -up ) }, { mm( round ), mm( -up ) }, { mm( round ), mm( up ) }, { 0, mm( up ) } }, 0.25 );
    draw( wxS( "TEST_B" ), { { mm( inX ), 0 }, { mm( inX ), mm( hopY ) } }, 0.25 );
    drawVia( wxS( "TEST_B" ), { mm( inX ), mm( hopY ) }, 0.6, 0.3 );
    draw( wxS( "TEST_B" ), { { mm( inX ), mm( hopY ) }, { mm( farX ), mm( hopY ) }, { mm( farX ), 0 } }, 0.25, false, B_Cu );

    PCB_SHAPE* edge = new PCB_SHAPE( m_board.get(), SHAPE_T::RECTANGLE );
    edge->SetLayer( Edge_Cuts );
    edge->SetStart( { mm( edgeLeft ), mm( -edgeAt ) } );
    edge->SetEnd( { mm( edgeX ), mm( edgeAt ) } );
    m_board->Add( edge );

    m_board->BuildConnectivity();

    const nlohmann::json report = call( "route_board", { { "mode", "improve" }, { "time_s", 5 } } );

    BOOST_TEST_MESSAGE( report.dump() );

    for( const wxString& net : { wxS( "TEST_VDD" ), wxS( "TEST_A" ), wxS( "TEST_B" ) } )
        BOOST_CHECK( connected( net ) );

    BOOST_CHECK_EQUAL( std::ranges::count_if( m_board->Tracks(), []( PCB_TRACK* t ) { return t->Type() == PCB_VIA_T; } ), 0 );
}


BOOST_AUTO_TEST_CASE( BridgePinsMakeANetSwitching )
{
    blank();
    NETINFO_ITEM* n = newNet( wxS( "TEST_N" ) );
    pad( wxS( "U1" ), n, 0, 0 );
    m_board->BuildConnectivity();
    BOOST_CHECK( !IsSwitchingNet( *m_board, *n ) );

    m_board->FindFootprintByReference( wxS( "U1" ) )->Pads().front()->SetPinFunction( wxS( "VS1_18" ) );
    BOOST_CHECK( IsSwitchingNet( *m_board, *n ) );
}


BOOST_AUTO_TEST_CASE( RouteBoardKeepsListedNets )
{
    blank();
    NETINFO_ITEM* a = newNet( wxS( "TEST_A" ) );
    pad( wxS( "R1" ), a, 0, 0 );
    pad( wxS( "R2" ), a, 10, 0 );
    auto kept = draw( wxS( "TEST_A" ), { { mm( 0 ), mm( 0 ) }, { mm( 0 ), mm( 3 ) } }, 0.25 );

    call( "route_board", { { "mode", "from_scratch" }, { "keep", { "TEST_A" } }, { "time_s", 1 } } );

    BOOST_CHECK( m_board->ResolveItem( kept[0]->m_Uuid, true ) == kept[0] );
    BOOST_CHECK( call( "get_ratsnest", { { "net", "TEST_A" } } )["nets"].empty() );
}


BOOST_AUTO_TEST_CASE( EntersPadsOnTheirCentreLine )
{
    // The second pad sits 0.2 mm below the first's line: the jog must happen before the pad
    NETINFO_ITEM* n = newNet( wxS( "TEST_N" ) );
    pad( wxS( "R98" ), n, OX, OY );
    pad( wxS( "R99" ), n, OX + 5, OY + 0.2 );

    nlohmann::json report = call( "route_net", { { "net", "TEST_N" } } );

    BOOST_TEST_MESSAGE( report.dump() );
    BOOST_REQUIRE( report["completed"].get<bool>() );

    for( PCB_TRACK* t : m_board->Tracks() )
    {
        if( t->GetNetname() != wxS( "TEST_N" ) )
            continue;

        for( PAD* p : m_board->GetPads() )
        {
            for( auto [at, other] : { std::pair( t->GetStart(), t->GetEnd() ), std::pair( t->GetEnd(), t->GetStart() ) } )
            {
                if( at == p->GetPosition() )
                    BOOST_CHECK_MESSAGE( !p->GetBoundingBox().Contains( other ),
                                         "track into " << p->GetParentFootprint()->GetReference()
                                                       << " turns inside the pad, from " << other.x << "," << other.y
                                                       << " to " << at.x << "," << at.y );
            }
        }
    }
}


BOOST_AUTO_TEST_CASE( TracksNarrowNearSmallPads )
{
    // A 0.5 mm net between 0.3 mm pads: 0.24 mm stubs, the full width in between
    m_board->GetDesignSettings().m_NetSettings->GetDefaultNetclass()->SetTrackWidth( mm( 0.5 ) );
    NETINFO_ITEM* n = newNet( wxS( "TEST_N" ) );
    pad( wxS( "R98" ), n, OX, OY );
    pad( wxS( "R99" ), n, OX + 5, OY );

    for( PAD* p : m_board->GetPads() )
    {
        if( p->GetNetname() == wxS( "TEST_N" ) )
            p->SetSize( PADSTACK::ALL_LAYERS, VECTOR2I( mm( 0.3 ), mm( 0.3 ) ) );
    }

    nlohmann::json report = call( "route_net", { { "net", "TEST_N" } } );

    BOOST_TEST_MESSAGE( report.dump() );
    BOOST_REQUIRE( report["completed"].get<bool>() );

    int widest = 0;

    for( PCB_TRACK* t : m_board->Tracks() )
    {
        if( t->GetNetname() != wxS( "TEST_N" ) )
            continue;

        widest = std::max( widest, t->GetWidth() );

        for( PAD* p : m_board->GetPads() )
        {
            if( t->GetStart() == p->GetPosition() || t->GetEnd() == p->GetPosition() )
                BOOST_CHECK_LE( t->GetWidth(), mm( 0.24 ) );
        }
    }

    BOOST_CHECK_EQUAL( widest, mm( 0.5 ) );
}


BOOST_AUTO_TEST_CASE( NarrowsToAFloorOnABoardWithNoMinimumWidth )
{
    // TEST_N's 0.5 mm track only fits between TEST_B's two tracks if narrowed
    m_board->GetDesignSettings().m_TrackMinWidth = 0;
    m_board->GetDesignSettings().m_DRCEngine->InitEngine( wxFileName() );
    m_board->GetDesignSettings().m_NetSettings->GetDefaultNetclass()->SetTrackWidth( mm( 0.5 ) );
    NETINFO_ITEM* n = newNet( wxS( "TEST_N" ) );
    pad( wxS( "R98" ), n, OX, OY );
    pad( wxS( "R99" ), n, OX + 5, OY );
    newNet( wxS( "TEST_B" ) );

    for( PCB_LAYER_ID layer : { F_Cu, B_Cu } )
    {
        draw( wxS( "TEST_B" ),
              { { mm( OX + 0.8 ), mm( OY - 0.45 ) }, { mm( OX - 0.8 ), mm( OY - 0.45 ) },
                { mm( OX - 0.8 ), mm( OY + 0.45 ) }, { mm( OX + 0.8 ), mm( OY + 0.45 ) } },
              0.25, false, layer );
    }

    nlohmann::json report = call( "route_net", { { "net", "TEST_N" } } );

    BOOST_TEST_MESSAGE( report.dump() );

    for( PCB_TRACK* t : m_board->Tracks() )
    {
        if( t->GetNetname() == wxS( "TEST_N" ) )
            BOOST_CHECK_GE( t->GetWidth(), mm( 0.127 ) );
    }
}


BOOST_AUTO_TEST_CASE( KeepsOutFromUnderOtherNets )
{
    // TEST_B runs on B.Cu along the straight line: TEST_N on F.Cu should step aside, not ride on it
    twoPads( newNet( wxS( "TEST_N" ) ) );
    newNet( wxS( "TEST_B" ) );
    draw( wxS( "TEST_B" ), { { mm( OX + 2 ), mm( OY ) }, { mm( OX + 8 ), mm( OY ) } }, 0.25, false, B_Cu );

    nlohmann::json report = call( "route_net", { { "net", "TEST_N" } } );

    BOOST_TEST_MESSAGE( report.dump() );
    BOOST_REQUIRE( report["completed"].get<bool>() );

    // Length of TEST_N copper over TEST_B copper, sampled every 0.05 mm
    double over = 0;
    SEG    under( VECTOR2I( mm( OX + 2 ), mm( OY ) ), VECTOR2I( mm( OX + 8 ), mm( OY ) ) );

    for( PCB_TRACK* t : m_board->Tracks() )
    {
        if( t->GetNetname() != wxS( "TEST_N" ) || t->Type() != PCB_TRACE_T )
            continue;

        VECTOR2D span( t->GetEnd() - t->GetStart() );
        int      steps = int( span.EuclideanNorm() / mm( 0.05 ) );

        for( int i = 0; i < steps; ++i )
        {
            if( under.Distance( t->GetStart() + VECTOR2I( span * ( double( i ) / steps ) ) ) < ( t->GetWidth() + mm( 0.25 ) ) / 2 )
                over += 0.05;
        }
    }

    BOOST_CHECK_LT( over, 1.0 );
}


BOOST_AUTO_TEST_CASE( DetoursAlongsideANeighbourTrack )
{
    // A wall of TEST_C sits across TEST_N's straight line, so TEST_N goes round one end or the
    // other at equal length: it takes the end where its detour runs beside TEST_B at an even
    // distance, as a bus does
    blank();
    NETINFO_ITEM* net = newNet( wxS( "TEST_N" ) );
    newNet( wxS( "TEST_B" ) );
    newNet( wxS( "TEST_C" ) );
    pad( wxS( "R90" ), net, OX, OY );
    pad( wxS( "R91" ), net, OX + 10, OY );

    std::shared_ptr<NETCLASS> nc = m_board->GetDesignSettings().m_NetSettings->GetDefaultNetclass();
    double beside = ( mm( 0.25 ) + nc->GetTrackWidth() ) / 2.0 + nc->GetClearance() + mm( 0.1 ); // track's room
    double end = OY + ( 1.5 + beside / mm( 1 ) + 0.025 ); // TEST_N's detour, a cell clear of the wall end's room
    double y = end + ( beside / mm( 1 ) + 0.02 );                // TEST_B, its band on that detour

    draw( wxS( "TEST_C" ), { { mm( OX + 5 ), mm( OY - 1.5 ) }, { mm( OX + 5 ), mm( OY + 1.5 ) } }, 0.25 );
    draw( wxS( "TEST_B" ), { { mm( OX + 3 ), mm( y ) }, { mm( OX + 7 ), mm( y ) } }, 0.25 );

    nlohmann::json report = call( "route_net", { { "net", "TEST_N" } } );

    BOOST_TEST_MESSAGE( report.dump() );
    BOOST_REQUIRE( report["completed"].get<bool>() );

    // TEST_N passes the wall on TEST_B's side, below it
    std::optional<double> at;

    for( PCB_TRACK* t : m_board->Tracks() )
    {
        SEG s( t->GetStart(), t->GetEnd() );

        if( t->GetNetCode() == net->GetNetCode() && t->Type() == PCB_TRACE_T
            && std::min( s.A.x, s.B.x ) <= mm( OX + 5 ) && std::max( s.A.x, s.B.x ) >= mm( OX + 5 ) && s.A.y == s.B.y )
        {
            at = ( s.A.y - mm( OY ) ) / mm( 1 );
        }
    }

    BOOST_REQUIRE( at );
    BOOST_TEST_MESSAGE( "passes at " << *at << " mm, TEST_B at " << y - OY );
    BOOST_CHECK_GT( *at, 0 );
}


BOOST_AUTO_TEST_CASE( ViasKeepOffOtherNetsPads )
{
    // A front-only wall forces a layer change; TEST_B pads line the wall where a via would go
    wall( { F_Cu }, 30 );
    NETINFO_ITEM* b = m_board->FindNet( wxS( "TEST_B" ) );

    for( double y : { -1.0, 0.0, 1.0 } )
    {
        pad( wxString::Format( wxS( "R%d" ), int( 80 + y ) ), b, OX + 4, OY + y );
        pad( wxString::Format( wxS( "R%d" ), int( 90 + y ) ), b, OX + 6, OY + y );
    }

    nlohmann::json report = call( "route_net", { { "net", "TEST_N" } } );

    BOOST_TEST_MESSAGE( report.dump() );
    BOOST_REQUIRE( report["completed"].get<bool>() );

    for( PCB_TRACK* t : m_board->Tracks() )
    {
        if( t->Type() != PCB_VIA_T || t->GetNetname() != wxS( "TEST_N" ) )
            continue;

        for( PAD* p : m_board->GetPads() )
        {
            if( p->GetNetname() == wxS( "TEST_B" ) )
                BOOST_CHECK_GE( ( t->GetPosition() - p->GetPosition() ).EuclideanNorm(), mm( 0.7 ) );
        }
    }
}


BOOST_AUTO_TEST_CASE( RouteBoardIsRepeatable )
{
    // Crossing nets that need rip-up: two runs must draw the same copper
    blank();
    NETINFO_ITEM* a = newNet( wxS( "TEST_A" ) );
    NETINFO_ITEM* b = newNet( wxS( "TEST_B" ) );
    NETINFO_ITEM* c = newNet( wxS( "TEST_C" ) );
    pad( wxS( "R1" ), a, 0, 0 );
    pad( wxS( "R2" ), a, 10, 0 );
    pad( wxS( "R3" ), b, 5, -5 );
    pad( wxS( "R4" ), b, 5, 5 );
    pad( wxS( "R5" ), c, 2, -5 );
    pad( wxS( "R6" ), c, 8, 5 );

    auto copperOf = [&]()
    {
        std::multiset<std::tuple<wxString, int, int, int, int, int>> out;

        for( PCB_TRACK* t : m_board->Tracks() )
            out.emplace( t->GetNetname(), t->GetLayer(), t->GetStart().x, t->GetStart().y, t->GetEnd().x, t->GetEnd().y );

        return out;
    };

    call( "route_board", { { "mode", "from_scratch" }, { "time_s", 5 } } );
    auto first = copperOf();
    call( "route_board", { { "mode", "from_scratch" }, { "time_s", 5 } } );

    BOOST_CHECK( !first.empty() );
    BOOST_CHECK( copperOf() == first );
}


BOOST_AUTO_TEST_CASE( ShoveMovesTrackAside )
{
    // A U of TEST_B whose bottom runs too close to a new TEST_A track: the bottom moves down, its
    // legs stay vertical and everything clears
    blank();
    newNet( wxS( "TEST_A" ) );
    newNet( wxS( "TEST_B" ) );
    auto u = draw( wxS( "TEST_B" ), { { mm( 0 ), mm( -5 ) }, { mm( 0 ), mm( 0.3 ) }, { mm( 10 ), mm( 0.3 ) }, { mm( 10 ), mm( -5 ) } },
                   0.25 );
    auto path = draw( wxS( "TEST_A" ), { { mm( 2 ), mm( 0 ) }, { mm( 8 ), mm( 0 ) } }, 0.25 );
    auto* bottom = static_cast<PCB_TRACK*>( u[1] );

    BOOST_REQUIRE( ShoveAside( *m_board, path, { bottom }, []( BOARD_ITEM* ) { return true; } ) );

    BOOST_CHECK_EQUAL( bottom->GetStart().y, bottom->GetEnd().y );
    BOOST_CHECK_GT( bottom->GetStart().y, mm( 0.3 ) ); // away from the path; the legs grow
    BOOST_CHECK_EQUAL( static_cast<PCB_TRACK*>( u[0] )->GetEnd(), bottom->GetStart() );
    BOOST_CHECK_EQUAL( static_cast<PCB_TRACK*>( u[0] )->GetStart().x, static_cast<PCB_TRACK*>( u[0] )->GetEnd().x );
    BOOST_CHECK_EQUAL( static_cast<PCB_TRACK*>( u[2] )->GetStart(), bottom->GetEnd() );

    std::vector<UNCHECKED> unchecked;
    std::vector<BOARD_ITEM*> all( u.begin(), u.end() );
    all.insert( all.end(), path.begin(), path.end() );

    for( const DRC_HIT& hit : CheckItems( *m_board, all, unchecked ) )
        BOOST_CHECK_MESSAGE( hit.kind.EndsWith( wxS( "_margin" ) ), "still " << hit.kind );
}


BOOST_AUTO_TEST_CASE( LengthMatchAddsMeanders )
{
    twoPads( newNet( wxS( "TEST_N" ) ) );
    auto baseline = DrcViolations( DRC_CODES );

    nlohmann::json report = call( "route_net", { { "net", "TEST_N" }, { "target_length_mm", 16 }, { "tolerance_mm", 0.2 } } );

    BOOST_TEST_MESSAGE( report.dump() );
    BOOST_REQUIRE( report["completed"].get<bool>() );
    BOOST_CHECK_SMALL( report["delta_mm"].get<double>(), 0.2 );
    BOOST_CHECK_CLOSE( netLength( wxS( "TEST_N" ) ), 16, 1.5 );
    BOOST_CHECK( call( "get_ratsnest", { { "net", "TEST_N" } } )["nets"].empty() );

    for( const auto& v : DrcViolations( DRC_CODES ) )
        BOOST_CHECK_MESSAGE( baseline.count( v ), "new DRC error code " << std::get<0>( v ) );
}


BOOST_AUTO_TEST_CASE( TidyStraightensADetour )
{
    detour();

    tidy( true ); // out of time: nothing changes
    BOOST_CHECK_CLOSE( netLength( wxS( "TEST_N" ) ), 16, 0.1 );

    tidy();
    BOOST_CHECK_CLOSE( netLength( wxS( "TEST_N" ) ), 10, 0.1 );
    BOOST_CHECK( connected( wxS( "TEST_N" ) ) );
}


// A track running on past the place where its net leaves it is cut back to there, not taken up; a spur goes
BOOST_AUTO_TEST_CASE( TidyCutsALooseEndBackToWhereItsNetJoins )
{
    blank();
    NETINFO_ITEM* net = newNet( wxS( "TEST_N" ) );
    pad( wxS( "R90" ), net, OX, OY );
    pad( wxS( "R91" ), net, OX + 6, OY + 5 );
    draw( wxS( "TEST_N" ), { at( 0, 0 ), at( 10, 0 ) }, 0.25 );
    draw( wxS( "TEST_N" ), { at( 6, 0.1 ), at( 6, 5 ) }, 0.25 ); // joins beside the middle of the first
    draw( wxS( "TEST_N" ), { at( 3, 0 ), at( 3, -3 ) }, 0.25 );
    m_board->BuildConnectivity();
    BOOST_REQUIRE( connected( wxS( "TEST_N" ) ) );

    std::vector<std::unique_ptr<BOARD_ITEM>> off;
    TIDY_EDITS                               edits;
    edits.movable = []( BOARD_ITEM* ) { return true; };
    edits.take = [&]( BOARD_ITEM* aItem ) { m_board->Remove( aItem ); off.emplace_back( aItem ); };
    edits.add = [&]( std::unique_ptr<BOARD_CONNECTED_ITEM> aItem ) { m_board->Add( aItem.release() ); };

    TakeLooseEnds( *m_board, edits );
    m_board->BuildConnectivity();

    BOOST_CHECK( connected( wxS( "TEST_N" ) ) );
    BOOST_CHECK_CLOSE( netLength( wxS( "TEST_N" ) ), 6 + 4.9, 0.1 );
}


// A long 45 degree run goes along the axes, its corner cut by a diagonal of over a millimetre, not a jog
BOOST_AUTO_TEST_CASE( TidySquaresALongSlantWithAMillimetreCut )
{
    blank();
    NETINFO_ITEM* net = newNet( wxS( "TEST_N" ) );
    pad( wxS( "R90" ), net, OX, OY );
    pad( wxS( "R91" ), net, OX + 6, OY + 6 );
    draw( wxS( "TEST_N" ), { at( 0, 0 ), at( 6, 6 ) }, 0.25 );
    BOOST_REQUIRE( connected( wxS( "TEST_N" ) ) );

    tidy();

    int cuts = 0;

    for( PCB_TRACK* t : m_board->Tracks() )
    {
        VECTOR2I d = t->GetEnd() - t->GetStart();

        if( t->Type() == PCB_TRACE_T && t->GetNetCode() == net->GetNetCode() && std::abs( d.x ) == std::abs( d.y ) )
        {
            BOOST_CHECK_LT( t->GetLength(), mm( 2 ) );
            BOOST_CHECK_GE( t->GetLength(), mm( 1 ) );
            ++cuts;
        }
    }

    BOOST_CHECK_EQUAL( cuts, 1 );
    BOOST_CHECK( connected( wxS( "TEST_N" ) ) );
}


// What the planner laid is not for shortening, but its square corners are cut like any other: as wide as there is room for
BOOST_AUTO_TEST_CASE( TidyCutsTheSquareCornersOfPlannedTracks )
{
    NETINFO_ITEM* net = detour();
    newNet( wxS( "TEST_B" ) );
    drawVia( wxS( "TEST_B" ), at( 0.742, -2.258 ), 0.6, 0.3 ); // in the first corner: room for half the cut only
    drawVia( wxS( "TEST_N" ), at( 10, -3 ), 0.6, 0.3 ); // changes to no other layer: it does not hold the corner
    TIDY_EDITS                               edits;
    std::vector<std::unique_ptr<BOARD_ITEM>> off;
    std::set<KIID>                           planned;

    for( PCB_TRACK* t : m_board->Tracks() )
        planned.insert( t->m_Uuid );

    edits.movable = []( BOARD_ITEM* ) { return false; };
    edits.planned = [&]( BOARD_ITEM* aItem ) { return planned.contains( aItem->m_Uuid ); };
    edits.plan = [&]( BOARD_ITEM* aItem ) { planned.insert( aItem->m_Uuid ); };
    edits.take = [&]( BOARD_ITEM* aItem ) { m_board->Remove( aItem ); off.emplace_back( aItem ); };
    edits.put = [&]( BOARD_ITEM* aItem )
    { m_board->Add( std::ranges::find( off, aItem, &std::unique_ptr<BOARD_ITEM>::get )->release() ); };
    edits.add = [&]( std::unique_ptr<BOARD_CONNECTED_ITEM> aItem ) { m_board->Add( aItem.release() ); };
    edits.expired = []() { return false; };

    TidyTracks( *m_board, edits );
    m_board->BuildConnectivity();

    std::vector<double> cuts;

    for( PCB_TRACK* t : m_board->Tracks() )
    {
        const VECTOR2I d = t->GetEnd() - t->GetStart();

        if( t->Type() == PCB_TRACE_T && t->GetNetCode() == net->GetNetCode() && d.x != 0 && d.y != 0 )
        {
            BOOST_CHECK_EQUAL( std::abs( d.x ), std::abs( d.y ) );
            cuts.push_back( std::abs( d.x ) );
        }
    }

    std::ranges::sort( cuts );
    BOOST_REQUIRE_EQUAL( cuts.size(), 2 );
    BOOST_CHECK_LT( cuts[0], cuts[1] );
    BOOST_CHECK_CLOSE( cuts[1], mm( 0.75 ), 0.1 );
    BOOST_CHECK( connected( wxS( "TEST_N" ) ) );

    // The new tracks are as planned as the old ones
    for( PCB_TRACK* t : m_board->Tracks() )
        BOOST_CHECK( planned.contains( t->m_Uuid ) );
}


// Slants that run beside each other are a bus: squaring one would pull it out
BOOST_AUTO_TEST_CASE( TidyKeepsSlantsThatRunSideBySide )
{
    blank();

    for( int k = 0; k < 2; ++k )
    {
        const wxString name = wxString::Format( wxS( "TEST_%d" ), k );
        NETINFO_ITEM*  net = newNet( name );
        pad( wxString::Format( wxS( "R9%d" ), 2 * k ), net, OX + 2 * k, OY );
        pad( wxString::Format( wxS( "R9%d" ), 2 * k + 1 ), net, OX + 2 * k + 6, OY + 6 );
        draw( name, { at( 2 * k, 0 ), at( 2 * k + 6, 6 ) }, 0.25 );
    }

    tidy();

    for( PCB_TRACK* t : m_board->Tracks() )
        BOOST_CHECK_GT( t->GetLength(), mm( 8 ) );
}


BOOST_AUTO_TEST_CASE( TidyKeepsABranchThatJoinsMidSegment )
{
    pad( wxS( "R92" ), detour(), OX + 5, OY - 6 );
    draw( wxS( "TEST_N" ), { at( 5, -6 ), at( 5, -3 ) }, 0.25 );
    BOOST_REQUIRE( connected( wxS( "TEST_N" ) ) );

    tidy();

    BOOST_CHECK( connected( wxS( "TEST_N" ) ) );
}


BOOST_AUTO_TEST_CASE( TidyLeavesNoStubOfASecondPath )
{
    detour();
    draw( wxS( "TEST_N" ), { at( 0, 0 ), at( 3, -3 ) }, 0.25 ); // a second way onto the detour
    m_board->BuildConnectivity();

    tidy();

    for( PCB_TRACK* t : m_board->Tracks() )
        BOOST_CHECK( !m_board->GetConnectivity()->TestTrackEndpointDangling( t, false ) );

    BOOST_CHECK( connected( wxS( "TEST_N" ) ) );
}


BOOST_AUTO_TEST_CASE( TidyRoundsItsCornersWhenArcsAreAsked )
{
    blank();
    NETINFO_ITEM* net = newNet( wxS( "TEST_N" ) );
    pad( wxS( "R90" ), net, OX, OY );
    pad( wxS( "R91" ), net, OX + 10, OY + 4 );
    draw( wxS( "TEST_N" ), { at( 0, 0 ), at( 0, -3 ), at( 10, -3 ), at( 10, 4 ) }, 0.25 );

    tidy( false, true );

    BOOST_CHECK( std::any_of( m_board->Tracks().begin(), m_board->Tracks().end(),
                              []( PCB_TRACK* t ) { return t->Type() == PCB_ARC_T; } ) );
    BOOST_CHECK( connected( wxS( "TEST_N" ) ) );
}


BOOST_AUTO_TEST_CASE( TidyMakesNoSharpCornerWithTheTrackItJoins )
{
    // A wide track comes in from the left; straight down from its end would be shorter, at 90 degrees
    blank();
    NETINFO_ITEM* net = newNet( wxS( "TEST_N" ) );
    pad( wxS( "R90" ), net, OX, OY );
    pad( wxS( "R91" ), net, OX + 5, OY + 6 );
    draw( wxS( "TEST_N" ), { at( 0, 0 ), at( 5, 0 ) }, 0.4 );
    draw( wxS( "TEST_N" ), { at( 5, 0 ), at( 8, 3 ), at( 8, 4 ), at( 6, 6 ), at( 5, 6 ) }, 0.25 );

    tidy();

    for( PCB_TRACK* t : m_board->Tracks() )
    {
        if( t->GetWidth() == mm( 0.25 ) && ( t->GetStart() == at( 5, 0 ) || t->GetEnd() == at( 5, 0 ) ) )
            BOOST_CHECK_GT( std::max( t->GetStart().x, t->GetEnd().x ), at( 5, 0 ).x );
    }

    BOOST_CHECK( connected( wxS( "TEST_N" ) ) );
}


BOOST_AUTO_TEST_CASE( TidyKeepsAHopWhoseRemovalWouldMakeASharpCorner )
{
    // Without the vias the shortest path runs straight down, at 90 degrees to both tracks it joins
    blank();
    NETINFO_ITEM* net = newNet( wxS( "TEST_N" ) );
    pad( wxS( "R90" ), net, OX, OY );
    pad( wxS( "R91" ), net, OX + 2, OY + 6 );
    draw( wxS( "TEST_N" ), { at( 0, 0 ), at( 5, 0 ) }, 0.25 );
    draw( wxS( "TEST_N" ), { at( 5, 6 ), at( 2, 6 ) }, 0.25 );
    draw( wxS( "TEST_N" ), { at( 5, 0 ), at( 8, 3 ), at( 8, 4 ), at( 6, 6 ), at( 5, 6 ) }, 0.25, false, B_Cu );
    drawVia( wxS( "TEST_N" ), at( 5, 0 ), 0.6, 0.3 );
    drawVia( wxS( "TEST_N" ), at( 5, 6 ), 0.6, 0.3 );
    BOOST_REQUIRE( connected( wxS( "TEST_N" ) ) );

    tidy();

    BOOST_CHECK_EQUAL( std::count_if( m_board->Tracks().begin(), m_board->Tracks().end(),
                                      []( PCB_TRACK* t ) { return t->Type() == PCB_VIA_T; } ),
                       2 );
    BOOST_CHECK( connected( wxS( "TEST_N" ) ) );
}


BOOST_AUTO_TEST_CASE( TidyRemovesAViaHopOnlyWhenNothingElseHangsOnIt )
{
    NETINFO_ITEM* net = newNet( wxS( "TEST_N" ) );

    for( bool branch : { false, true } )
    {
        blank();
        pad( wxS( "R90" ), net, OX, OY );
        pad( wxS( "R91" ), net, OX + 10, OY );
        draw( wxS( "TEST_N" ), { at( 0, 0 ), at( 2, 0 ) }, 0.25 );
        draw( wxS( "TEST_N" ), { at( 8, 0 ), at( 10, 0 ) }, 0.25 );
        draw( wxS( "TEST_N" ), { at( 2, 0 ), at( 8, 0 ) }, 0.25, false, B_Cu );
        drawVia( wxS( "TEST_N" ), at( 2, 0 ), 0.6, 0.3 );
        drawVia( wxS( "TEST_N" ), at( 8, 0 ), 0.6, 0.3 );

        if( branch ) // on the hop's own layer, from the second via on to another pad
        {
            pad( wxS( "R92" ), net, OX + 8, OY + 5 );
            draw( wxS( "TEST_N" ), { at( 8, 0 ), at( 8, 3 ) }, 0.25, false, B_Cu );
            drawVia( wxS( "TEST_N" ), at( 8, 3 ), 0.6, 0.3 );
            draw( wxS( "TEST_N" ), { at( 8, 3 ), at( 8, 5 ) }, 0.25 );
        }

        BOOST_REQUIRE( connected( wxS( "TEST_N" ) ) );

        tidy();

        long vias = std::count_if( m_board->Tracks().begin(), m_board->Tracks().end(),
                                   []( PCB_TRACK* t ) { return t->Type() == PCB_VIA_T; } );
        BOOST_CHECK_EQUAL( vias, branch ? 3 : 0 );
        BOOST_CHECK( connected( wxS( "TEST_N" ) ) );
    }
}


BOOST_AUTO_TEST_CASE( TidyRemovesAHopWithPairedVias )
{
    // As the router draws a wider net's layer change: two vias each end, stubs on both layers
    blank();
    NETINFO_ITEM* net = newNet( wxS( "TEST_N" ) );
    pad( wxS( "R90" ), net, OX, OY );
    pad( wxS( "R91" ), net, OX + 10, OY );
    draw( wxS( "TEST_N" ), { at( 0, 0 ), at( 3, 0 ) }, 0.25 );
    draw( wxS( "TEST_N" ), { at( 7, 0 ), at( 10, 0 ) }, 0.25 );
    draw( wxS( "TEST_N" ), { at( 3, 0 ), at( 7, 0 ) }, 0.25, false, B_Cu );

    for( double x : { 3.0, 6.3 } )
    {
        draw( wxS( "TEST_N" ), { at( x, 0 ), at( x + 0.7, 0 ) }, 0.25 );
        draw( wxS( "TEST_N" ), { at( x, 0 ), at( x + 0.7, 0 ) }, 0.25, false, B_Cu );
        drawVia( wxS( "TEST_N" ), at( x, 0 ), 0.6, 0.3 );
        drawVia( wxS( "TEST_N" ), at( x + 0.7, 0 ), 0.6, 0.3 );
    }

    BOOST_REQUIRE( connected( wxS( "TEST_N" ) ) );

    tidy();

    BOOST_CHECK( std::none_of( m_board->Tracks().begin(), m_board->Tracks().end(),
                               []( PCB_TRACK* t ) { return t->Type() == PCB_VIA_T || t->GetLayer() == B_Cu; } ) );
    BOOST_CHECK( connected( wxS( "TEST_N" ) ) );
}


BOOST_AUTO_TEST_CASE( TidyStaysOutFromUnderACrystal )
{
    detour();
    NETINFO_ITEM* clock = newNet( wxS( "TEST_B" ) );
    FOOTPRINT*    crystal = addPart( wxS( "Y1" ), wxS( "8MHz" ), at( 5, 0 ),
                                     { { "1", clock, "passive", { 0, mm( -1 ) } },
                                       { "2", clock, "passive", { 0, mm( 1 ) } } } );

    tidy();

    BOOST_CHECK( !tracksEnter( wxS( "TEST_N" ), crystal->GetBoundingBox( false ) ) );
}


BOOST_AUTO_TEST_CASE( TidyLeavesAThermalPadItsSpokes )
{
    detour();
    NETINFO_ITEM* ground = newNet( wxS( "TEST_G" ) );
    pad( wxS( "R3" ), ground, OX + 5, OY + 0.9 );

    ZONE* zone = new ZONE( m_board.get() );
    zone->SetLayerSet( LSET( { F_Cu } ) );
    zone->SetNet( ground );
    zone->SetPadConnection( ZONE_CONNECTION::THERMAL );
    zone->SetThermalReliefGap( mm( 0.5 ) );
    zone->SetMinThickness( mm( 0.25 ) );

    for( VECTOR2I corner : { at( 3, 0.2 ), at( 7, 0.2 ), at( 7, 2.5 ), at( 3, 2.5 ) } )
        zone->AppendCorner( corner, -1 );

    m_board->Add( zone );
    m_board->BuildConnectivity();

    tidy();

    BOX2I spokes( at( 4.7, 0.6 ), VECTOR2I( mm( 0.6 ), mm( 0.6 ) ) ); // the pad
    spokes.Inflate( mm( 0.75 ) );                                      // gap and the pour's width
    BOOST_CHECK( !tracksEnter( wxS( "TEST_N" ), spokes ) );
}


// A signal via already in line with a ground via still slides into line with a signal via of another net
BOOST_AUTO_TEST_CASE( TidyLinesSignalViasUpWithEachOtherNotWithGround )
{
    blank();
    NETINFO_ITEM* net = newNet( wxS( "TEST_N" ) );
    NETINFO_ITEM* other = newNet( wxS( "TEST_B" ) );
    NETINFO_ITEM* ground = newNet( wxS( "TEST_GND" ) );
    pad( wxS( "R90" ), net, OX, OY );
    pad( wxS( "R91" ), net, OX + 10, OY );
    pad( wxS( "R92" ), net, OX + 8, OY + 5 );
    draw( wxS( "TEST_N" ), { at( 0, 0 ), at( 2, 0 ) }, 0.25 );
    draw( wxS( "TEST_N" ), { at( 8, 0 ), at( 10, 0 ) }, 0.25 );
    draw( wxS( "TEST_N" ), { at( 2, 0 ), at( 8, 0 ) }, 0.25, false, B_Cu );
    draw( wxS( "TEST_N" ), { at( 8, 0 ), at( 8, 3 ) }, 0.25, false, B_Cu );
    draw( wxS( "TEST_N" ), { at( 8, 3 ), at( 8, 5 ) }, 0.25 );
    drawVia( wxS( "TEST_N" ), at( 2, 0 ), 0.6, 0.3 );
    drawVia( wxS( "TEST_N" ), at( 8, 0 ), 0.6, 0.3 );
    drawVia( wxS( "TEST_N" ), at( 8, 3 ), 0.6, 0.3 );
    pad( wxS( "R93" ), other, OX + 9.5, OY + 4 );
    drawVia( wxS( "TEST_B" ), at( 9.5, 4 ), 0.6, 0.3 );
    pad( wxS( "R94" ), ground, OX + 6.5, OY + 4.5 );
    drawVia( wxS( "TEST_GND" ), at( 6.5, 4.5 ), 0.6, 0.3 ); // on a 45 degree line from the TEST_N via
    BOOST_REQUIRE( connected( wxS( "TEST_N" ) ) );

    tidy();

    VECTOR2I b = at( 9.5, 4 );
    bool     lined = false;

    for( PCB_TRACK* t : m_board->Tracks() )
    {
        if( t->Type() != PCB_VIA_T || t->GetNetCode() != net->GetNetCode() || ( t->GetPosition() - b ).EuclideanNorm() > mm( 2.5 ) )
            continue;

        VECTOR2I d = t->GetPosition() - b;
        lined |= d.x == 0 || d.y == 0 || std::abs( d.x ) == std::abs( d.y );
    }

    BOOST_CHECK( lined );
    BOOST_CHECK( connected( wxS( "TEST_N" ) ) );
}


// Every foot on a line through the neighbour is too close to it for a via: a spot further along the line is taken
BOOST_AUTO_TEST_CASE( TidyLinesViaUpFurtherAlongTheLine )
{
    blank();
    NETINFO_ITEM* net = newNet( wxS( "TEST_N" ) );
    NETINFO_ITEM* other = newNet( wxS( "TEST_B" ) );
    pad( wxS( "R90" ), net, OX, OY );
    pad( wxS( "R91" ), net, OX + 10, OY );
    pad( wxS( "R92" ), net, OX + 8, OY + 5 );
    draw( wxS( "TEST_N" ), { at( 0, 0 ), at( 2, 0 ) }, 0.25 );
    draw( wxS( "TEST_N" ), { at( 8, 0 ), at( 10, 0 ) }, 0.25 );
    draw( wxS( "TEST_N" ), { at( 2, 0 ), at( 8, 0 ) }, 0.25, false, B_Cu );
    draw( wxS( "TEST_N" ), { at( 8, 0 ), at( 8, 3 ) }, 0.25, false, B_Cu );
    draw( wxS( "TEST_N" ), { at( 8, 3 ), at( 8, 5 ) }, 0.25 );
    drawVia( wxS( "TEST_N" ), at( 2, 0 ), 0.6, 0.3 );
    drawVia( wxS( "TEST_N" ), at( 8, 0 ), 0.6, 0.3 );
    drawVia( wxS( "TEST_N" ), at( 8, 3 ), 0.6, 0.3 );
    pad( wxS( "R93" ), other, OX + 8.7, OY + 3.33 );
    drawVia( wxS( "TEST_B" ), at( 8.7, 3.33 ), 0.6, 0.3 );
    BOOST_REQUIRE( connected( wxS( "TEST_N" ) ) );

    tidy();

    VECTOR2I b = at( 8.7, 3.33 );
    bool     lined = false;

    for( PCB_TRACK* t : m_board->Tracks() )
    {
        if( t->Type() != PCB_VIA_T || t->GetNetCode() != net->GetNetCode() || ( t->GetPosition() - b ).EuclideanNorm() > mm( 2.5 ) )
            continue;

        VECTOR2I d = t->GetPosition() - b;
        lined |= d.x == 0 || d.y == 0 || std::abs( d.x ) == std::abs( d.y );
    }

    BOOST_CHECK( lined );
    BOOST_CHECK( connected( wxS( "TEST_N" ) ) );
}


// A long run 3 mm off another net's parallel track slides over beside it, its corners running along their sides
BOOST_AUTO_TEST_CASE( TidyHugsParallelTrack )
{
    blank();
    NETINFO_ITEM* net = newNet( wxS( "TEST_N" ) );
    NETINFO_ITEM* other = newNet( wxS( "TEST_B" ) );
    pad( wxS( "R90" ), net, OX, OY );
    pad( wxS( "R91" ), net, OX + 20, OY );
    pad( wxS( "R92" ), other, OX, OY + 6 );
    pad( wxS( "R93" ), other, OX + 20, OY + 6 );
    NETINFO_ITEM* wall = newNet( wxS( "TEST_C" ) );

    for( int x : { 4, 6, 8, 10, 12, 14, 16 } )
        pad( wxString::Format( wxS( "R%d" ), 100 + x ), wall, OX + x, OY );

    draw( wxS( "TEST_N" ), { at( 0, 0 ), at( 0, 2.5 ), at( 0.5, 3 ), at( 19.5, 3 ), at( 20, 2.5 ), at( 20, 0 ) }, 0.25 );
    draw( wxS( "TEST_B" ), { at( 0, 6 ), at( 20, 6 ) }, 0.25 );
    BOOST_REQUIRE( connected( wxS( "TEST_N" ) ) );

    tidy();

    bool hugs = false;

    for( PCB_TRACK* t : m_board->Tracks() )
    {
        if( t->Type() == PCB_TRACE_T && t->GetNetCode() == net->GetNetCode() && t->GetStart().y == t->GetEnd().y
            && t->GetLength() >= mm( 2 ) )
        {
            hugs |= t->GetStart().y > at( 0, 5 ).y && t->GetStart().y < at( 0, 6 ).y;
        }
    }

    BOOST_CHECK( hugs );
    BOOST_CHECK( connected( wxS( "TEST_N" ) ) );
}


// A run ending on a pad leaves the pad at 45 degrees to slide over beside the parallel track
BOOST_AUTO_TEST_CASE( TidyHugsParallelTrackFromPad )
{
    blank();
    NETINFO_ITEM* net = newNet( wxS( "TEST_N" ) );
    NETINFO_ITEM* other = newNet( wxS( "TEST_B" ) );
    NETINFO_ITEM* wall = newNet( wxS( "TEST_C" ) );
    pad( wxS( "R90" ), net, OX, OY );
    pad( wxS( "R91" ), net, OX + 20, OY + 3 );
    pad( wxS( "R92" ), other, OX, OY + 6 );
    pad( wxS( "R93" ), other, OX + 20, OY + 6 );

    for( int x : { 4, 6, 8, 10, 12, 14, 16 } )
        pad( wxString::Format( wxS( "R%d" ), 100 + x ), wall, OX + x, OY );

    draw( wxS( "TEST_N" ), { at( 0, 0 ), at( 0, 2.5 ), at( 0.5, 3 ), at( 20, 3 ) }, 0.25 );
    draw( wxS( "TEST_B" ), { at( 0, 6 ), at( 20, 6 ) }, 0.25 );
    BOOST_REQUIRE( connected( wxS( "TEST_N" ) ) );

    tidy();

    bool hugs = false;

    for( PCB_TRACK* t : m_board->Tracks() )
    {
        if( t->Type() == PCB_TRACE_T && t->GetNetCode() == net->GetNetCode() && t->GetStart().y == t->GetEnd().y
            && t->GetLength() >= mm( 2 ) )
        {
            hugs |= t->GetStart().y > at( 0, 5 ).y && t->GetStart().y < at( 0, 6 ).y;
        }
    }

    BOOST_CHECK( hugs );
    BOOST_CHECK( connected( wxS( "TEST_N" ) ) );
}


// A track of another net covers the line within half a millimetre of the foot: the via goes a millimetre along it
BOOST_AUTO_TEST_CASE( TidyLinesViaUpAMillimetreAlongTheLine )
{
    blank();
    NETINFO_ITEM* net = newNet( wxS( "TEST_N" ) );
    NETINFO_ITEM* other = newNet( wxS( "TEST_B" ) );
    newNet( wxS( "TEST_C" ) );
    pad( wxS( "R90" ), net, OX, OY );
    pad( wxS( "R91" ), net, OX + 10, OY );
    pad( wxS( "R92" ), net, OX + 8, OY + 5 );
    draw( wxS( "TEST_N" ), { at( 0, 0 ), at( 2, 0 ) }, 0.25 );
    draw( wxS( "TEST_N" ), { at( 8, 0 ), at( 10, 0 ) }, 0.25 );
    draw( wxS( "TEST_N" ), { at( 2, 0 ), at( 8, 0 ) }, 0.25, false, B_Cu );
    draw( wxS( "TEST_N" ), { at( 8, 0 ), at( 8, 3 ) }, 0.25, false, B_Cu );
    draw( wxS( "TEST_N" ), { at( 8, 3 ), at( 8, 5 ) }, 0.25 );
    drawVia( wxS( "TEST_N" ), at( 2, 0 ), 0.6, 0.3 );
    drawVia( wxS( "TEST_N" ), at( 8, 0 ), 0.6, 0.3 );
    drawVia( wxS( "TEST_N" ), at( 8, 3 ), 0.6, 0.3 );
    pad( wxS( "R93" ), other, OX + 10.45, OY + 3.3 );
    drawVia( wxS( "TEST_B" ), at( 10.45, 3.3 ), 0.6, 0.3 );
    draw( wxS( "TEST_C" ), { at( 6.5, 3.85 ), at( 8.6, 3.85 ) }, 0.25, false, B_Cu );
    BOOST_REQUIRE( connected( wxS( "TEST_N" ) ) );

    tidy();

    VECTOR2I b = at( 10.45, 3.3 );
    bool     lined = false;

    for( PCB_TRACK* t : m_board->Tracks() )
    {
        if( t->Type() != PCB_VIA_T || t->GetNetCode() != net->GetNetCode() || ( t->GetPosition() - b ).EuclideanNorm() > mm( 2.5 ) )
            continue;

        VECTOR2I d = t->GetPosition() - b;
        lined |= d.x == 0 || d.y == 0 || std::abs( d.x ) == std::abs( d.y );
    }

    BOOST_CHECK( lined );
    BOOST_CHECK( connected( wxS( "TEST_N" ) ) );
}


BOOST_AUTO_TEST_CASE( LengthMatchWithoutRoomFails )
{
    // A channel 1.4 mm wide round the straight path leaves no room for meanders
    twoPads( newNet( wxS( "TEST_N" ) ) );
    newNet( wxS( "TEST_B" ) );

    for( double y : { -0.7, 0.7 } )
    {
        for( PCB_LAYER_ID layer : copper() )
            draw( wxS( "TEST_B" ), { { mm( OX - 5 ), mm( OY + y ) }, { mm( OX + 15 ), mm( OY + y ) } }, 0.2, false, layer );
    }

    size_t         tracks = m_board->Tracks().size();
    nlohmann::json report = call( "route_net", { { "net", "TEST_N" }, { "target_length_mm", 30 } } );

    BOOST_TEST_MESSAGE( report.dump() );
    BOOST_CHECK( !report["completed"].get<bool>() );
    BOOST_CHECK( report["reason"].get<std::string>().find( "meander" ) != std::string::npos );
    BOOST_CHECK_EQUAL( m_board->Tracks().size(), tracks );
}


BOOST_AUTO_TEST_SUITE_END()
