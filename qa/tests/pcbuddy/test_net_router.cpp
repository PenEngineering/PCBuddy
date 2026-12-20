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


#include "tools_fixture.h"

#include <pcbuddy/agent/tool_progress.h>
#include <pcbuddy/pcb/board_router.h>
#include <pcbuddy/pcb/net_roles.h>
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
