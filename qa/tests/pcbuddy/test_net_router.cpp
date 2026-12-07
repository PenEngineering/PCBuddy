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
#include <widgets/progress_reporter_base.h>

#include <drc/drc_item.h>
#include <project/net_settings.h>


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
    BOOST_CHECK_GE( report["vias"].get<int>(), 2 ); // one of the crossing nets changes layer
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
