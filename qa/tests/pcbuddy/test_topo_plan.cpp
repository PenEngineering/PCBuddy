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

/**
 * The bundle plan checked on the board named by PCBUDDY_MESH_BOARD (a hand-routed one, whose own
 * tracks give the order to expect).  Without the variable the cases do nothing.
 */

#include <qa_utils/wx_utils/unit_test_utils.h>
#include <pcbnew_utils/board_file_utils.h>

#include <boost/test/data/test_case.hpp>

#include <board.h>
#include <board_design_settings.h>
#include <drc/drc_engine.h>
#include <footprint.h>
#include <pad.h>
#include <pcb_shape.h>
#include <pcb_track.h>
#include <pcbuddy/pcb/topo/plan.h>
#include <pcbuddy/pcb/net_router.h>
#include <pcbuddy/pcb/topo/draw_plan.h>
#include <pcbuddy/pcb/topo/lanes.h>
#include <pcbuddy/pcb/topo/ball_vias.h>
#include <pcbuddy/pcb/topo/pin_rows.h>
#include <pcbuddy/pcb/topo/roads.h>
#include <pcbuddy/pcb/topo/room_map.h>
#include <pcbuddy/pcb/topo/sketch.h>
#include <pcbuddy/pcb/topo/team.h>
#include <pcbuddy/pcb/topo/topo_mesh.h>
#include <project/net_settings.h>
#include <settings/settings_manager.h>
#include <wx/filename.h>
#include <zone.h>

#include <thread>
#include <atomic>
#include <chrono>
#include <iostream>
#include <random>


static std::unique_ptr<BOARD> labBoard()
{
    const char* path = std::getenv( "PCBUDDY_MESH_BOARD" );

    if( !path )
        return nullptr;

    // The clearances and via sizes live in the project file; it stays loaded as long as the board is used
    static SETTINGS_MANAGER settings;
    wxFileName              pro( wxString::FromUTF8( path ) );
    pro.SetExt( wxS( "kicad_pro" ) );

    BOOST_REQUIRE( settings.LoadProject( pro.GetFullPath() ) );

    std::unique_ptr<BOARD> board = KI_TEST::ReadBoardFromFileOrStream( path );
    board->SetProject( &settings.Prj() );
    return board;
}


BOOST_AUTO_TEST_SUITE( TopoPlan )


BOOST_AUTO_TEST_CASE( ThreeNetsMinimum )
{
    std::unique_ptr<BOARD> board = labBoard();

    if( !board )
        return;

    std::vector<BUNDLE> bundles = FindBundles( *board );

    std::cout << "BUNDLES " << bundles.size() << std::endl;
    BOOST_CHECK( !bundles.empty() );

    for( const BUNDLE& b : bundles )
    {
        BOOST_CHECK_GE( b.nets.size(), 3u );
        BOOST_CHECK_EQUAL( b.nets.size(), b.from.size() );
        BOOST_CHECK_EQUAL( b.nets.size(), b.to.size() );
    }
}


BOOST_AUTO_TEST_CASE( NoCrossingsWithoutSwap )
{
    std::unique_ptr<BOARD> board = labBoard();

    if( !board )
        return;

    TOPO_MESH              mesh( *board );
    std::vector<BUNDLE>    bundles = FindBundles( *board );
    std::vector<TOPO_PLAN> plans = PlanBundles( mesh, bundles, board->GetDesignSettings().m_MinClearance );

    BOOST_REQUIRE_EQUAL( plans.size(), bundles.size() );

    for( size_t i = 0; i < plans.size(); ++i )
    {
        std::vector<int> forward = bundles[i].nets;
        std::vector<int> backward( forward.rbegin(), forward.rend() );

        for( const TOPO_PLAN::STEP& s : plans[i].steps )
        {
            // Without a swap, the nets keep the order they start in; an edge is read either way round
            if( plans[i].vias.empty() )
                BOOST_CHECK( s.nets == forward || s.nets == backward );
            else
                BOOST_CHECK_EQUAL( s.nets.size(), forward.size() );
        }
    }
}


// A bundle whose pins share no copper layer gets no plan: its nets are left to the router
BOOST_AUTO_TEST_CASE( BundlesWithSharedLayerArePlanned )
{
    std::unique_ptr<BOARD> board = labBoard();

    if( !board )
        return;

    TOPO_MESH              mesh( *board );
    std::vector<BUNDLE>    bundles = FindBundles( *board );
    std::vector<TOPO_PLAN> plans = PlanBundles( mesh, bundles, board->GetDesignSettings().m_MinClearance );

    int planned = 0;

    for( const TOPO_PLAN& plan : plans )
        planned += !plan.steps.empty();

    BOOST_CHECK_GT( planned, 0 );
}


// With every link a bundle of its own, the share of links the plan finds a channel for
BOOST_AUTO_TEST_CASE( EveryLinkCoverage )
{
    std::unique_ptr<BOARD> board = labBoard();

    if( !board )
        return;

    TOPO_MESH              mesh( *board );
    std::vector<BUNDLE>    bundles = FindBundles( *board, 4000000, 3000000, 1 );
    std::vector<TOPO_PLAN> plans = PlanBundles( mesh, bundles, board->GetDesignSettings().m_MinClearance );

    size_t planned = 0, links = 0, plannedLinks = 0, noLayer = 0, sameTriangle = 0;

    auto sharesTriangle = [&]( const VECTOR2I& aA, const VECTOR2I& aB )
    {
        for( const std::array<int, 3>& t : mesh.Triangles() )
        {
            bool a = false, b = false;

            for( int n : t )
            {
                a |= mesh.Nodes()[n].pos == aA;
                b |= mesh.Nodes()[n].pos == aB;
            }

            if( a && b )
                return true;
        }

        return false;
    };

    auto layersAt = [&]( const VECTOR2I& aAt )
    {
        LSET set;

        for( PAD* pad : board->GetPads() )
        {
            if( pad->GetPosition() == aAt )
                set |= pad->GetLayerSet() & LSET::AllCuMask();
        }

        return set;
    };

    for( size_t i = 0; i < plans.size(); ++i )
    {
        links += bundles[i].nets.size();

        if( !plans[i].steps.empty() )
        {
            ++planned;
            plannedLinks += bundles[i].nets.size();
        }
        else if( ( layersAt( bundles[i].from[0] ) & layersAt( bundles[i].to[0] ) ).none() )
            noLayer += bundles[i].nets.size();
        else if( sharesTriangle( bundles[i].from[0], bundles[i].to[0] ) )
            sameTriangle += bundles[i].nets.size();
        else
        {
            for( size_t k = 0; k < bundles[i].nets.size(); ++k )
            {
                auto refAt = [&]( const VECTOR2I& aAt )
                {
                    for( PAD* pad : board->GetPads() )
                    {
                        if( pad->GetPosition() == aAt )
                            return pad->GetParentFootprint()->GetReference() + "." + pad->GetNumber();
                    }

                    return wxString( "?" );
                };

                std::cout << "NOPATH " << refAt( bundles[i].from[k] ) << " -> " << refAt( bundles[i].to[k] ) << " "
                          << ( bundles[i].from[k] - bundles[i].to[k] ).EuclideanNorm() / 1e6 << " mm" << std::endl;
            }
        }
    }

    std::cout << "COVER links " << links << " planned " << plannedLinks << " in one triangle " << sameTriangle
              << " without a shared layer " << noLayer << " no path "
              << links - plannedLinks - sameTriangle - noLayer << std::endl;
}


// Four parallel 20 mm links 1 mm apart, at most three to a group: a bundle of three and one alone
BOOST_AUTO_TEST_CASE( MaxGroupSplitsWideRibbon )
{
    BOARD      board;
    FOOTPRINT* fp = new FOOTPRINT( &board );
    board.Add( fp );

    for( int i = 0; i < 4; ++i )
    {
        NETINFO_ITEM* net = new NETINFO_ITEM( &board, wxString::Format( wxS( "N%d" ), i ), i + 1 );
        board.Add( net );

        for( int x : { 0, 20 } )
        {
            PAD* pad = new PAD( fp );
            pad->SetNumber( wxString::Format( wxS( "%d" ), 2 * i + x / 20 + 1 ) );
            pad->SetNet( net );
            pad->SetPosition( VECTOR2I( pcbIUScale.mmToIU( x ), pcbIUScale.mmToIU( i ) ) );
            fp->Add( pad );
        }
    }

    std::vector<BUNDLE> bundles = FindBundles( board, 6000000, 3000000, 1, 3 );

    BOOST_REQUIRE_EQUAL( bundles.size(), 2 );
    BOOST_CHECK_EQUAL( bundles[0].nets.size(), 3 );
    BOOST_CHECK_EQUAL( bundles[1].nets.size(), 1 );
    BOOST_CHECK_EQUAL( FindBundles( board, 6000000, 3000000, 1 ).size(), 1 );
}


BOOST_AUTO_TEST_CASE( PlanKeepsOutOfGapsNarrowerThanTheBundle )
{
    // Three nets cross a row of pads 1 mm apart that has one 4 mm hole well off the straight line:
    // the plan goes through the hole, not between two pads
    BOARD      board;
    FOOTPRINT* fp = new FOOTPRINT( &board );
    board.Add( fp );

    auto add = [&]( NETINFO_ITEM* aNet, int aX, int aY )
    {
        PAD* pad = new PAD( fp );
        pad->SetNumber( wxString::Format( wxS( "%d_%d" ), aX, aY ) );
        pad->SetAttribute( PAD_ATTRIB::SMD );
        pad->SetLayerSet( LSET( { F_Cu } ) );
        pad->SetSize( PADSTACK::ALL_LAYERS, VECTOR2I( 600000, 600000 ) );

        if( aNet )
            pad->SetNet( aNet );

        pad->SetPosition( VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) ) );
        fp->Add( pad );
    };

    for( int i = 0; i < 3; ++i )
    {
        NETINFO_ITEM* net = new NETINFO_ITEM( &board, wxString::Format( wxS( "N%d" ), i ), i + 1 );
        board.Add( net );
        add( net, 0, i );
        add( net, 20, i );
    }

    for( int y = -4; y <= 20; ++y )
    {
        if( y < 13 || y > 15 )
            add( nullptr, 10, y );
    }

    TOPO_MESH              mesh( board );
    std::vector<BUNDLE>    bundles = FindBundles( board, 6000000, 3000000, 1, 3 );
    int                    clearance = board.GetDesignSettings().m_MinClearance;
    std::vector<TOPO_PLAN> plans = PlanBundles( mesh, bundles, clearance );

    BOOST_REQUIRE_EQUAL( bundles.size(), 1 );
    BOOST_REQUIRE( !plans[0].steps.empty() );

    int need = clearance;

    for( int w : bundles[0].width )
        need += w + clearance;

    for( const TOPO_PLAN::STEP& s : plans[0].steps )
    {
        const TOPO_EDGE& e = mesh.Edges()[s.edge];
        bool             column = mesh.Nodes()[e.a].pos.x == pcbIUScale.mmToIU( 10 )
                                  && mesh.Nodes()[e.b].pos.x == pcbIUScale.mmToIU( 10 );

        if( column )
            BOOST_CHECK_GE( mesh.Gap( s.edge, s.layer ), need );
    }
}


// A part's row of four pins to a column of four resistors 10 mm away is one bus, in pin order
BOOST_AUTO_TEST_CASE( BusJoinsARowOfPinsToAColumnOfSmallParts )
{
    BOARD      board;
    FOOTPRINT* ic = new FOOTPRINT( &board );
    board.Add( ic );

    auto add = [&]( FOOTPRINT* aFp, NETINFO_ITEM* aNet, int aX, int aY )
    {
        PAD* pad = new PAD( aFp );
        pad->SetNumber( wxString::Format( wxS( "%d_%d" ), aX, aY ) );

        if( aNet )
            pad->SetNet( aNet );

        pad->SetPosition( VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) ) );
        aFp->Add( pad );
    };

    for( int i = 0; i < 4; ++i )
    {
        NETINFO_ITEM* net = new NETINFO_ITEM( &board, wxString::Format( wxS( "N%d" ), i ), i + 1 );
        board.Add( net );
        add( ic, nullptr, 0, i ); // the other side of the part
        add( ic, net, 5, i );

        FOOTPRINT* r = new FOOTPRINT( &board );
        board.Add( r );
        add( r, net, 15, 2 * i );
        add( r, nullptr, 17, 2 * i );
    }

    std::vector<BUNDLE> buses = FindBuses( board );

    BOOST_REQUIRE_EQUAL( buses.size(), 1 );
    BOOST_REQUIRE_EQUAL( buses[0].nets.size(), 4 );

    // In order along the row, one way or the other
    int step = buses[0].from[1].y - buses[0].from[0].y;

    for( size_t i = 1; i < buses[0].from.size(); ++i )
        BOOST_CHECK_EQUAL( buses[0].from[i].y - buses[0].from[i - 1].y, step );

    // Of a part of the board only the links that lie in it are planned
    const VECTOR2I corner( pcbIUScale.mmToIU( -1 ), pcbIUScale.mmToIU( -1 ) );
    buses = FindBuses( board, {}, BOX2I( corner, VECTOR2I( pcbIUScale.mmToIU( 21 ), pcbIUScale.mmToIU( 4 ) ) ) );

    BOOST_REQUIRE_EQUAL( buses.size(), 1 );
    BOOST_CHECK_EQUAL( buses[0].nets.size(), 2 );
}


// Two nets join the same three parts.  Alone, one net's shortest tree leaves out one side of the triangle and
// the other's another; as a bus both take the same two, so they can run side by side
BOOST_AUTO_TEST_CASE( BusNetsJoinTheirPartsInOneOrder )
{
    BOARD                                board;
    const int                            NETS = 2, PARTS = 3;
    const double                         pinAt[PARTS][NETS][2] = { { { 0, 0 }, { 0, 2 } }, { { 20, 0 }, { 18, 2 } }, { { 10, 15 }, { 10, 19 } } };
    std::vector<NETINFO_ITEM*>           nets;
    std::map<std::pair<int, int>, int>   partAt;
    std::map<std::pair<int, int>, int>   netAt;
    std::map<int, std::set<std::set<int>>> joined; ///< per net, the pairs of parts it joins

    for( int n = 0; n < NETS; ++n )
    {
        nets.push_back( new NETINFO_ITEM( &board, wxString::Format( wxS( "N%d" ), n ), n + 1 ) );
        board.Add( nets.back() );
    }

    for( int part = 0; part < PARTS; ++part )
    {
        FOOTPRINT* fp = new FOOTPRINT( &board );
        board.Add( fp );

        auto add = [&]( NETINFO_ITEM* aNet, double aX, double aY )
        {
            PAD* pad = new PAD( fp );
            pad->SetNumber( wxString::Format( wxS( "%d" ), int( fp->Pads().size() ) + 1 ) );

            if( aNet )
                pad->SetNet( aNet );

            pad->SetPosition( VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) ) );
            netAt[{ pad->GetPosition().x, pad->GetPosition().y }] = pad->GetNetCode();
            partAt[{ pad->GetPosition().x, pad->GetPosition().y }] = part;
            fp->Add( pad );
        };

        for( int n = 0; n < NETS; ++n )
            add( nets[n], pinAt[part][n][0], pinAt[part][n][1] );

        add( nullptr, pinAt[part][0][0] + 1, pinAt[part][0][1] - 1 ); // more pins than a resistor has
    }

    for( const BUNDLE& bus : FindBuses( board ) )
    {
        for( size_t k = 0; k < bus.nets.size(); ++k )
            joined[bus.nets[k]].insert( { partAt[{ bus.from[k].x, bus.from[k].y }], partAt[{ bus.to[k].x, bus.to[k].y }] } );
    }

    BOOST_CHECK_EQUAL( joined[1].size(), PARTS - 1 );
    BOOST_CHECK( joined[1] == joined[2] );

    // The way between two parts is asked for from pins of one net to pins of that net
    FindBuses( board, [&]( const std::vector<int>&, const std::vector<VECTOR2I>& aFrom, const std::vector<std::vector<VECTOR2I>>& aTo )
                      {
                          std::set<int> asked;

                          for( const VECTOR2I& pin : aFrom )
                              asked.insert( netAt[{ pin.x, pin.y }] );

                          for( const std::vector<VECTOR2I>& pins : aTo )
                          {
                              for( const VECTOR2I& pin : pins )
                                  asked.insert( netAt[{ pin.x, pin.y }] );
                          }

                          BOOST_CHECK_EQUAL( asked.size(), 1u );
                          return std::vector<double>( aTo.size(), pcbIUScale.mmToIU( 1 ) );
                      } );
}


// The buses of a lab board, to be looked at over its own routing
BOOST_AUTO_TEST_CASE( BusDump )
{
    std::unique_ptr<BOARD> board = labBoard();

    if( !board )
        return;

    std::vector<BUNDLE> buses = FindBuses( *board );

    for( size_t i = 0; i < buses.size(); ++i )
    {
        for( size_t k = 0; k < buses[i].nets.size(); ++k )
        {
            std::cout << "BUS " << i << " " << buses[i].nets[k] << " " << buses[i].from[k].x / 1e6 << " "
                      << buses[i].from[k].y / 1e6 << " " << buses[i].to[k].x / 1e6 << " " << buses[i].to[k].y / 1e6
                      << std::endl;
        }
    }
}


/// A plan as a line through the middles of its stretches, one per step
static std::vector<VECTOR2D> lineOf( const TOPO_MESH& aMesh, const TOPO_PLAN& aPlan, const BUNDLE& aLink )
{
    std::vector<VECTOR2D> line = { VECTOR2D( aLink.from[0] ) };

    for( const TOPO_PLAN::STEP& s : aPlan.steps )
    {
        const TOPO_EDGE& e = aMesh.Edges()[s.edge];
        VECTOR2D         a( aMesh.Nodes()[e.a].pos );
        VECTOR2D         dir = ( VECTOR2D( aMesh.Nodes()[e.b].pos ) - a ).Resize( 1.0 );

        line.push_back( a + dir * ( ( s.slotLo + s.slotHi ) / 2.0 ) );
    }

    line.emplace_back( aLink.to[0] );
    return line;
}


// A link straight from one pad to the next runs along an edge of the mesh and crosses none.  Another that changes layer
// on that edge would stand on it, whichever side of the edge it comes from and whichever of the two is planned first
BOOST_AUTO_TEST_CASE( SketchPutsNoViaOnALinkBetweenTwoPads )
{
    const int WIDTH = pcbIUScale.mmToIU( 0.2 );
    const int CLEARANCE = pcbIUScale.mmToIU( 0.15 );
    const int VIA = pcbIUScale.mmToIU( 0.5 );

    // The shorter link is planned first.  Near one of the pads the one across may be shorter, and the edge between the
    // pads is still there
    for( const auto& [fromBelow, half, aside] : { std::tuple( false, 1.0, 0.0 ), std::tuple( true, 1.0, 0.0 ),
                                                  std::tuple( false, 2.0, 1.4 ), std::tuple( true, 2.0, 1.4 ) } )
    {
        BOARD      board;
        FOOTPRINT* fp = new FOOTPRINT( &board );
        board.Add( fp );

        auto pad = [&]( double aX, double aY, PCB_LAYER_ID aLayer, NETINFO_ITEM* aNet )
        {
            const VECTOR2I at( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
            ::PAD*         p = new ::PAD( fp );
            p->SetNumber( wxString::Format( wxS( "%d" ), int( fp->Pads().size() ) + 1 ) );
            p->SetAttribute( PAD_ATTRIB::SMD );
            p->SetLayerSet( LSET( { aLayer } ) );
            p->SetSize( PADSTACK::ALL_LAYERS, VECTOR2I( 300000, 300000 ) );

            if( aNet )
                p->SetNet( aNet );

            p->SetPosition( at );
            fp->Add( p );
            return at;
        };

        NETINFO_ITEM* beside = new NETINFO_ITEM( &board, wxS( "BESIDE" ), 1 );
        NETINFO_ITEM* across = new NETINFO_ITEM( &board, wxS( "ACROSS" ), 2 );
        board.Add( beside );
        board.Add( across );

        const VECTOR2I left = pad( 10 - half, 10, F_Cu, beside ), right = pad( 10 + half, 10, F_Cu, beside );
        const VECTOR2I front = pad( 10 + aside, fromBelow ? 11.5 : 8.5, F_Cu, across );
        const VECTOR2I back = pad( 10 + aside, fromBelow ? 8.5 : 11.5, B_Cu, across );

        for( int k = 2; k <= 18; k += 4 )
        {
            for( const auto& [x, y] : { std::pair( k, 2 ), std::pair( k, 18 ), std::pair( 2, k ), std::pair( 18, k ) } )
                pad( x, y, F_Cu, nullptr );
        }

        TOPO_MESH                    mesh( board );
        const std::vector<TOPO_PLAN> plans = RouteSketch( mesh, { { { 1 }, { left }, { right }, { WIDTH } },
                                                                  { { 2 }, { front }, { back }, { WIDTH } } },
                                                          CLEARANCE, VIA );

        BOOST_REQUIRE( plans[0].found && plans[1].found );

        for( const TOPO_PLAN::STEP& s : plans[plans[0].steps.empty() ? 1 : 0].steps )
        {
            const TOPO_EDGE& e = mesh.Edges()[s.edge];
            const bool       between = mesh.Nodes()[e.a].net == 1 && mesh.Nodes()[e.b].net == 1;

            BOOST_CHECK_MESSAGE( !between || mesh.LayerId( s.layer ) != F_Cu, "crosses between the pads, below " << fromBelow << " half " << half );
        }
    }
}




// Two links drawn straight would cross; planned on one layer they go round each other instead
BOOST_AUTO_TEST_CASE( SketchNeverCrossesPlannedLinks )
{
    BOARD      board;
    FOOTPRINT* fp = new FOOTPRINT( &board );
    board.Add( fp );

    const int ends[2][4] = { { 4, 4, 16, 10 }, { 4, 10, 16, 4 } };
    int       number = 0;

    auto pad = [&]( NETINFO_ITEM* aNet, int aX, int aY )
    {
        PAD* p = new PAD( fp );
        p->SetNumber( wxString::Format( wxS( "%d" ), ++number ) );
        p->SetAttribute( PAD_ATTRIB::SMD );
        p->SetLayerSet( LSET( { F_Cu } ) );
        p->SetSize( PADSTACK::ALL_LAYERS, VECTOR2I( 600000, 600000 ) );

        if( aNet )
            p->SetNet( aNet );

        p->SetPosition( VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) ) );
        fp->Add( p );
    };

    for( int i = 0; i < 2; ++i )
    {
        NETINFO_ITEM* net = new NETINFO_ITEM( &board, wxString::Format( wxS( "N%d" ), i ), i + 1 );
        board.Add( net );
        pad( net, ends[i][0], ends[i][1] );
        pad( net, ends[i][2], ends[i][3] );
    }

    // Unconnected pads round about, so there is a way behind each pin
    for( int x = 0; x <= 20; x += 2 )
    {
        pad( nullptr, x, 0 );
        pad( nullptr, x, 14 );
    }

    for( int y = 2; y <= 12; y += 2 )
    {
        pad( nullptr, 0, y );
        pad( nullptr, 20, y );
    }

    TOPO_MESH           mesh( board );
    std::vector<BUNDLE> links = FindBuses( board );

    // One link to a plan
    BOOST_REQUIRE_EQUAL( links.size(), 1 ); // one bus
    links = { { { links[0].nets[0] }, { links[0].from[0] }, { links[0].to[0] }, { links[0].width[0] } },
              { { links[0].nets[1] }, { links[0].from[1] }, { links[0].to[1] }, { links[0].width[1] } } };
    BOOST_REQUIRE_EQUAL( links[0].nets.size(), 1 );

    std::vector<TOPO_PLAN> plans = RouteSketch( mesh, links, board.GetDesignSettings().m_MinClearance, 0 );

    BOOST_REQUIRE( plans[0].found );
    BOOST_REQUIRE( plans[1].found );
    // Where both cross one edge they keep a track's room between them
    for( const TOPO_PLAN::STEP& s : plans[0].steps )
    {
        for( const TOPO_PLAN::STEP& u : plans[1].steps )
        {
            if( s.edge == u.edge && s.layer == u.layer )
                BOOST_CHECK_GE( std::abs( s.slotLo - u.slotLo ), links[0].width[0] + board.GetDesignSettings().m_MinClearance - 2 );
        }
    }


    std::vector<VECTOR2D> a = lineOf( mesh, plans[0], links[0] ), b = lineOf( mesh, plans[1], links[1] );

    for( size_t i = 0; i + 1 < a.size(); ++i )
    {
        for( size_t j = 0; j + 1 < b.size(); ++j )
        {
            SEG s{ VECTOR2I( a[i] ), VECTOR2I( a[i + 1] ) }, t{ VECTOR2I( b[j] ), VECTOR2I( b[j + 1] ) };

            BOOST_CHECK( !s.Intersect( t ) );
        }
    }
}


// A track already on the board walls off its own line only: a link runs beside it on the same layer
BOOST_AUTO_TEST_CASE( SketchRunsBesideATrackOnTheBoard )
{
    const int NET_LINK = 1, NET_TRACK = 2;
    const int WIDTH = pcbIUScale.mmToIU( 0.2 );

    BOARD board;
    auto  at = []( double aX, double aY ) { return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) ); };

    PCB_SHAPE* outline = new PCB_SHAPE( &board, SHAPE_T::RECTANGLE );
    outline->SetLayer( Edge_Cuts );
    outline->SetStart( at( 0, 0 ) );
    outline->SetEnd( at( 6, 30 ) );
    board.Add( outline );

    FOOTPRINT* fp = new FOOTPRINT( &board );
    board.Add( fp );

    for( int code : { NET_LINK, NET_TRACK } )
    {
        NETINFO_ITEM* net = new NETINFO_ITEM( &board, wxString::Format( wxS( "N%d" ), code ), code );
        board.Add( net );

        for( double y : { 3.0, 27.0 } )
        {
            PAD* pad = new PAD( fp );
            pad->SetNumber( wxString::Format( wxS( "%d" ), int( fp->Pads().size() ) + 1 ) );
            pad->SetAttribute( PAD_ATTRIB::SMD );
            pad->SetLayerSet( LSET( { F_Cu } ) );
            pad->SetSize( PADSTACK::ALL_LAYERS, at( 0.6, 0.6 ) );
            pad->SetNet( net );
            pad->SetPosition( at( code == NET_LINK ? 4.5 : 3, y ) );
            fp->Add( pad );
        }
    }

    PCB_TRACK* track = new PCB_TRACK( &board );
    track->SetStart( at( 3, 3 ) );
    track->SetEnd( at( 3, 27 ) );
    track->SetLayer( F_Cu );
    track->SetWidth( WIDTH );
    track->SetNetCode( NET_TRACK );
    board.Add( track );

    TOPO_MESH mesh( board );
    const SEG wall( track->GetStart(), track->GetEnd() );

    for( int e = 0; e < int( mesh.Edges().size() ); ++e )
    {
        SEG edge( mesh.Nodes()[mesh.Edges()[e].a].pos, mesh.Nodes()[mesh.Edges()[e].b].pos );

        if( wall.Distance( edge.A ) == 0 && wall.Distance( edge.B ) == 0 )
            BOOST_CHECK( mesh.Blocked( e, 0 ) );
        else
            BOOST_CHECK( !mesh.Blocked( e, 0 ) );
    }

    std::vector<BUNDLE>    links = { { { NET_LINK }, { at( 4.5, 3 ) }, { at( 4.5, 27 ) }, { WIDTH } } };
    std::vector<TOPO_PLAN> plans = RouteSketch( mesh, links, pcbIUScale.mmToIU( 0.15 ), pcbIUScale.mmToIU( 0.5 ) );

    BOOST_REQUIRE( plans[0].found );
    BOOST_CHECK( plans[0].changes.empty() );
}


// The straight way runs between the pins of other parts and the free ground beside them is a little
// longer: a link pays that to leave the parts their room
BOOST_AUTO_TEST_CASE( SketchKeepsClearOfOtherPads )
{
    BOARD            board;
    const int        NET_LINK = 1;
    const int        WIDTH = pcbIUScale.mmToIU( 0.15 );
    const double     COLUMN[2] = { 8.5, 11.5 }; // the straight way is x = 10, between two columns of pads
    const double     CLEAR = 0.6;           // of the way, from any pad but the link's own

    auto at = []( double aX, double aY )
    {
        return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
    };

    PCB_SHAPE* outline = new PCB_SHAPE( &board, SHAPE_T::RECTANGLE );
    outline->SetLayer( Edge_Cuts );
    outline->SetStart( at( 0, 0 ) );
    outline->SetEnd( at( 20, 40 ) );
    board.Add( outline );

    FOOTPRINT* fp = new FOOTPRINT( &board );
    board.Add( fp );

    NETINFO_ITEM* net = new NETINFO_ITEM( &board, wxS( "N1" ), NET_LINK );
    board.Add( net );

    auto pad = [&]( NETINFO_ITEM* aNet, double aX, double aY )
    {
        PAD* p = new PAD( fp );
        p->SetNumber( wxString::Format( wxS( "%d" ), int( fp->Pads().size() ) + 1 ) );
        p->SetAttribute( PAD_ATTRIB::SMD );
        p->SetLayerSet( LSET( { F_Cu } ) );
        p->SetSize( PADSTACK::ALL_LAYERS, at( 2, 1 ) );

        if( aNet )
            p->SetNet( aNet );

        p->SetPosition( at( aX, aY ) );
        fp->Add( p );
    };

    pad( net, 10, 3 );
    pad( net, 10, 37 );

    for( double y = 8; y <= 32; y += 2 )
    {
        for( double x : COLUMN )
            pad( nullptr, x, y );
    }

    TOPO_MESH              mesh( board );
    std::vector<BUNDLE>    links = { { { NET_LINK }, { at( 10, 3 ) }, { at( 10, 37 ) }, { WIDTH } } };
    std::vector<TOPO_PLAN> plans = RouteSketch( mesh, links, pcbIUScale.mmToIU( 0.15 ), 0 );

    BOOST_REQUIRE( plans[0].found );

    // Where the way passes the middle of the columns it is beside them, not between
    std::vector<VECTOR2D> line = lineOf( mesh, plans[0], links[0] );

    for( size_t i = 0; i + 1 < line.size(); ++i )
    {
        const double middle = pcbIUScale.mmToIU( 20 );

        if( ( line[i].y < middle ) == ( line[i + 1].y < middle ) )
            continue;

        const double x = line[i].x + ( line[i + 1].x - line[i].x ) * ( middle - line[i].y ) / ( line[i + 1].y - line[i].y );
        BOOST_CHECK_GT( std::abs( x - pcbIUScale.mmToIU( 10 ) ), pcbIUScale.mmToIU( COLUMN[1] + 1 + CLEAR - 10 ) );
    }
}


// A rule area no track may enter lies across the straight way: the plan goes round it
BOOST_AUTO_TEST_CASE( SketchKeepsOutOfClosedAreas )
{
    BOARD     board;
    const int NET_LINK = 1;
    const int WIDTH = pcbIUScale.mmToIU( 0.15 );

    auto at = []( double aX, double aY )
    {
        return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
    };

    PCB_SHAPE* outline = new PCB_SHAPE( &board, SHAPE_T::RECTANGLE );
    outline->SetLayer( Edge_Cuts );
    outline->SetStart( at( 0, 0 ) );
    outline->SetEnd( at( 20, 40 ) );
    board.Add( outline );

    FOOTPRINT* fp = new FOOTPRINT( &board );
    board.Add( fp );

    NETINFO_ITEM* net = new NETINFO_ITEM( &board, wxS( "N1" ), NET_LINK );
    board.Add( net );

    for( double y : { 3.0, 37.0 } )
    {
        PAD* p = new PAD( fp );
        p->SetNumber( y < 20 ? wxS( "1" ) : wxS( "2" ) );
        p->SetAttribute( PAD_ATTRIB::SMD );
        p->SetLayerSet( LSET( { F_Cu } ) );
        p->SetSize( PADSTACK::ALL_LAYERS, at( 1, 1 ) );
        p->SetNet( net );
        p->SetPosition( at( 5, y ) );
        fp->Add( p );
    }

    SHAPE_POLY_SET shape;
    shape.NewOutline();

    for( const VECTOR2I& corner : { at( -2, 10 ), at( 12, 10 ), at( 12, 30 ), at( -2, 30 ) } )
        shape.Append( corner );

    ZONE* area = new ZONE( &board );
    area->SetIsRuleArea( true );
    area->SetDoNotAllowTracks( true );
    area->SetLayerSet( LSET::AllCuMask() );
    area->AddPolygon( shape.COutline( 0 ) );
    board.Add( area );

    TOPO_MESH              mesh( board );
    std::vector<BUNDLE>    links = { { { NET_LINK }, { at( 5, 3 ) }, { at( 5, 37 ) }, { WIDTH } } };
    std::vector<TOPO_PLAN> plans = RouteSketch( mesh, links, WIDTH, 0 );

    BOOST_REQUIRE( plans[0].found );

    std::vector<VECTOR2D> line = lineOf( mesh, plans[0], links[0] );

    for( size_t i = 0; i + 1 < line.size(); ++i )
        BOOST_CHECK( !shape.Contains( VECTOR2I( ( line[i] + line[i + 1] ) / 2 ) ) );
}


// Lanes turn round the inner corner of their road, unless another road passes there: its lanes would have
// to go round a corner that is not theirs
BOOST_AUTO_TEST_CASE( RoadsTurnRoundTheirOwnCornersOnly )
{
    const int WIDTH = pcbIUScale.mmToIU( 0.2 );
    const int CLEARANCE = pcbIUScale.mmToIU( 0.15 );

    auto at = []( double aX, double aY )
    {
        return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
    };

    const GIVEN_ROAD bent{ { 1 }, { { F_Cu, SHAPE_LINE_CHAIN( { at( 0, 0 ), at( 20, 0 ), at( 20, 20 ) } ) } } };

    const auto alone = RoadTurns( { bent }, {}, WIDTH, CLEARANCE );
    BOOST_REQUIRE_EQUAL( alone.size(), 1 );

    // The inner corner is on the side the road bends to
    BOOST_CHECK_LT( alone[0].first.x, at( 20, 0 ).x );
    BOOST_CHECK_GT( alone[0].first.y, at( 20, 0 ).y );

    auto passing = [&]( PCB_LAYER_ID aLayer )
    {
        const VECTOR2I along = at( 10, -10 );
        return GIVEN_ROAD{ { 2 }, { { aLayer, SHAPE_LINE_CHAIN( { alone[0].first - along, alone[0].first + along } ) } } };
    };

    BOOST_CHECK( !std::ranges::count( RoadTurns( { bent, passing( F_Cu ) }, {}, WIDTH, CLEARANCE ), alone[0] ) );
    BOOST_CHECK( std::ranges::count( RoadTurns( { bent, passing( B_Cu ) }, {}, WIDTH, CLEARANCE ), alone[0] ) );
}


// A pin in the bend of its road joins it past the corner: a point to turn round there would press the whole road outwards
BOOST_AUTO_TEST_CASE( RoadDoesNotTurnRoundACornerItsPinsLieIn )
{
    const int WIDTH = pcbIUScale.mmToIU( 0.2 );
    const int CLEARANCE = pcbIUScale.mmToIU( 0.15 );

    auto at = []( double aX, double aY )
    {
        return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
    };

    auto turns = [&]( const VECTOR2I& aBend, int aNet, const VECTOR2I& aPin )
    {
        const GIVEN_ROAD road{ { 1, 2 }, { { F_Cu, SHAPE_LINE_CHAIN( { at( 20, 0 ), aBend, at( 10, 40 ) } ) } } };
        return RoadTurns( { road }, { { { aNet }, { aPin }, { at( 10, 39 ) }, { WIDTH } } }, WIDTH, CLEARANCE ).size();
    };

    const VECTOR2I gentle = at( 10, 10 ), square = at( 10, 0 );

    BOOST_CHECK_EQUAL( turns( gentle, 2, at( 19, 4 ) ), 0 );
    BOOST_CHECK_EQUAL( turns( gentle, 2, at( 15, 2 ) ), 1 ); // on the other side of the road
    BOOST_CHECK_EQUAL( turns( gentle, 3, at( 19, 4 ) ), 1 ); // of another net
    BOOST_CHECK_EQUAL( turns( square, 2, at( 15, 4 ) ), 1 );
}


// A road changes layer under a part, where no via fits: the link stays on the road and changes a little
// before it
BOOST_AUTO_TEST_CASE( SketchChangesLayerNearTheTurnOfARoad )
{
    BOARD     board;
    const int NET_LINK = 1;
    const int WIDTH = pcbIUScale.mmToIU( 0.15 );
    const int VIA = pcbIUScale.mmToIU( 0.5 );

    auto at = []( double aX, double aY )
    {
        return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
    };

    PCB_SHAPE* outline = new PCB_SHAPE( &board, SHAPE_T::RECTANGLE );
    outline->SetLayer( Edge_Cuts );
    outline->SetStart( at( 0, 0 ) );
    outline->SetEnd( at( 40, 40 ) );
    board.Add( outline );

    FOOTPRINT* fp = new FOOTPRINT( &board );
    board.Add( fp );

    NETINFO_ITEM* net = new NETINFO_ITEM( &board, wxS( "N1" ), NET_LINK );
    board.Add( net );

    auto pad = [&]( const VECTOR2I& aAt, double aSize, PCB_LAYER_ID aLayer, NETINFO_ITEM* aNet )
    {
        PAD* p = new PAD( fp );
        p->SetNumber( wxString::Format( wxS( "%d" ), int( fp->Pads().size() ) + 1 ) );
        p->SetAttribute( PAD_ATTRIB::SMD );
        p->SetLayerSet( LSET( { aLayer } ) );
        p->SetSize( PADSTACK::ALL_LAYERS, at( aSize, aSize ) );

        if( aNet )
            p->SetNet( aNet );

        p->SetPosition( aAt );
        fp->Add( p );
    };

    const VECTOR2I from = at( 4, 30 ), turn = at( 30, 30 ), to = at( 30, 4 );
    const double   PART = 3.0; // wider than the road, less than one and a half times as wide

    pad( from, 0.5, F_Cu, net );
    pad( to, 0.5, B_Cu, net );
    pad( turn, PART, B_Cu, nullptr );

    // Pads without a net in rows, for the mesh to have edges all over the board
    for( double x = 3; x < 40; ++x )
    {
        for( double y = 3; y < 40; ++y )
            pad( at( x, y ), 0.1, F_Cu, nullptr );
    }

    const GIVEN_ROAD road{ { NET_LINK },
                           { { F_Cu, SHAPE_LINE_CHAIN( { from, turn } ) }, { B_Cu, SHAPE_LINE_CHAIN( { turn, to } ) } } };

    TOPO_MESH              mesh( board );
    std::vector<BUNDLE>    links = { { { NET_LINK }, { from }, { to }, { WIDTH } } };
    std::vector<TOPO_PLAN> plans = RouteSketch( mesh, links, WIDTH, VIA, {}, {}, { road } );

    BOOST_REQUIRE( plans[0].found );

    // Free of its road it would go straight across, some 18 mm from the turn
    double nearest = std::numeric_limits<double>::max();

    for( const VECTOR2D& p : lineOf( mesh, plans[0], links[0] ) )
        nearest = std::min( nearest, ( p - VECTOR2D( turn ) ).EuclideanNorm() );

    BOOST_CHECK_LE( nearest, 3 * road.Reach( WIDTH, WIDTH ) );
}


// Lanes that bend round a part together run one via apart, and closer only where there is no room for that
BOOST_AUTO_TEST_CASE( DrawnLanesRunOneViaApart )
{
    const int    LANES = 3;
    const int    WIDTH = pcbIUScale.mmToIU( 0.2 );
    const int    CLEARANCE = pcbIUScale.mmToIU( 0.15 );
    const int    VIA = pcbIUScale.mmToIU( 0.5 );
    const double MIDDLE = 20.0, PART_TOP = 16.0; // of the part they go round, in mm
    const double NARROW = 1.6;                   // fits the lanes at their clearance, but not one via apart

    auto at = []( double aX, double aY )
    {
        return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
    };

    for( bool narrow : { false, true } )
    {
        BOARD      board;
        PCB_SHAPE* outline = new PCB_SHAPE( &board, SHAPE_T::RECTANGLE );
        outline->SetLayer( Edge_Cuts );
        outline->SetStart( at( 0, 0 ) );
        outline->SetEnd( at( 40, 40 ) );
        board.Add( outline );

        FOOTPRINT* fp = new FOOTPRINT( &board );
        board.Add( fp );

        auto pad = [&]( const VECTOR2I& aAt, const VECTOR2I& aSize, NETINFO_ITEM* aNet )
        {
            PAD* p = new PAD( fp );
            p->SetNumber( wxString::Format( wxS( "%d" ), int( fp->Pads().size() ) + 1 ) );
            p->SetAttribute( PAD_ATTRIB::SMD );
            p->SetLayerSet( LSET( { F_Cu } ) );
            p->SetShape( PADSTACK::ALL_LAYERS, PAD_SHAPE::RECTANGLE );
            p->SetSize( PADSTACK::ALL_LAYERS, aSize );

            if( aNet )
                p->SetNet( aNet );

            p->SetPosition( aAt );
            fp->Add( p );
        };

        std::vector<BUNDLE> links;

        for( int i = 0; i < LANES; ++i )
        {
            NETINFO_ITEM* net = new NETINFO_ITEM( &board, wxString::Format( wxS( "N%d" ), i + 1 ), i + 1 );
            board.Add( net );

            const VECTOR2I from = at( 4, 18 + 2 * i ), to = at( 36, 18 + 2 * i );
            pad( from, at( 0.5, 0.5 ), net );
            pad( to, at( 0.5, 0.5 ), net );
            links.push_back( { { net->GetNetCode() }, { from }, { to }, { WIDTH } } );
        }

        pad( at( MIDDLE, ( PART_TOP + 39 ) / 2 ), at( 4, 39 - PART_TOP ), nullptr );

        if( narrow )
            pad( at( MIDDLE, ( PART_TOP - NARROW + 1 ) / 2 ), at( 4, PART_TOP - NARROW - 1 ), nullptr );

        TOPO_MESH               mesh( board );
        std::vector<TOPO_PLAN>  plans = RouteSketch( mesh, links, CLEARANCE, VIA );
        std::vector<DRAWN_LINK> drawn = DrawPlan( mesh, links, plans, CLEARANCE, VIA );
        std::vector<double>     across;

        for( const DRAWN_LINK& link : drawn )
        {
            BOOST_REQUIRE( link.drawn );
            BOOST_REQUIRE_EQUAL( link.runs.size(), 1 );
            BOOST_CHECK_SMALL( double( link.missing ), double( pcbIUScale.mmToIU( 0.001 ) ) );

            const SEG cut( at( MIDDLE, 0 ), at( MIDDLE, 40 ) );

            for( size_t k = 1; k < link.runs[0].points.size(); ++k )
            {
                if( const OPT_VECTOR2I hit = cut.Intersect( SEG( link.runs[0].points[k - 1], link.runs[0].points[k] ) ) )
                {
                    across.push_back( hit->y );
                    break;
                }
            }
        }

        BOOST_REQUIRE_EQUAL( across.size(), LANES );
        std::sort( across.begin(), across.end() );

        for( int i = 1; i < LANES; ++i )
        {
            const double pitch = across[i] - across[i - 1];
            const double slack = pcbIUScale.mmToIU( 0.001 );

            BOOST_CHECK_GE( pitch, ( narrow ? WIDTH : VIA ) + CLEARANCE - slack );

            if( narrow )
                BOOST_CHECK_LT( pitch, VIA + CLEARANCE );
        }
    }
}


/// A via goes through every layer: it needs room beside the tracks on those that the link does not run on, planes too.
BOOST_DATA_TEST_CASE( SketchPutsNoViaOnATrackOfALayerBetween, boost::unit_test::data::make( { false, true } ), plane )
{
    const int NET_LINK = 1, NET_TRACK = 2;
    const int WIDTH = pcbIUScale.mmToIU( 0.2 );
    const int CLEARANCE = pcbIUScale.mmToIU( 0.15 );
    const int VIA = pcbIUScale.mmToIU( 0.5 );

    BOARD board;
    board.SetCopperLayerCount( 4 );

    auto at = []( double aX, double aY ) { return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) ); };

    PCB_SHAPE* outline = new PCB_SHAPE( &board, SHAPE_T::RECTANGLE );
    outline->SetLayer( Edge_Cuts );
    outline->SetStart( at( 0, 0 ) );
    outline->SetEnd( at( 30, 10 ) );
    board.Add( outline );

    FOOTPRINT* fp = new FOOTPRINT( &board );
    board.Add( fp );

    std::map<int, NETINFO_ITEM*> nets;

    for( int code : { NET_LINK, NET_TRACK } )
        board.Add( nets[code] = new NETINFO_ITEM( &board, wxString::Format( wxS( "N%d" ), code ), code ) );

    const VECTOR2I from = at( 10, 5 ), to = at( 20, 5 );

    for( const auto& [pos, layer] : { std::pair( from, F_Cu ), std::pair( to, B_Cu ) } )
    {
        PAD* pad = new PAD( fp );
        pad->SetNumber( wxString::Format( wxS( "%d" ), int( fp->Pads().size() ) + 1 ) );
        pad->SetAttribute( PAD_ATTRIB::SMD );
        pad->SetLayerSet( LSET( { layer } ) );
        pad->SetSize( PADSTACK::ALL_LAYERS, at( 0.4, 0.4 ) );
        pad->SetNet( nets[NET_LINK] );
        pad->SetPosition( pos );
        fp->Add( pad );
    }

    // Tracks side by side with no room for a via between them, all the way from one pad to the other and past both
    for( double x = 8; x <= 22; x += 0.5 )
    {
        PCB_TRACK* track = new PCB_TRACK( &board );
        track->SetStart( at( x, 1 ) );
        track->SetEnd( at( x, 9 ) );
        track->SetLayer( In2_Cu );
        track->SetWidth( WIDTH );
        track->SetNet( nets[NET_TRACK] );
        board.Add( track );
    }

    const std::vector<BUNDLE>     links{ { { NET_LINK }, { from }, { to }, { WIDTH } } };
    TOPO_MESH                     mesh( board );
    const std::vector<TOPO_PLAN>  plans = RouteSketch( mesh, links, CLEARANCE, VIA, { false, plane, plane, false } );
    const std::vector<DRAWN_LINK> drawn = DrawPlan( mesh, links, plans, CLEARANCE, VIA );

    BOOST_REQUIRE( plans[0].found );
    BOOST_REQUIRE( !drawn[0].vias.empty() );

    for( const VECTOR2I& via : drawn[0].vias )
    {
        for( PCB_TRACK* track : board.Tracks() )
        {
            BOOST_TEST( SEG( track->GetStart(), track->GetEnd() ).Distance( via ) + 1 >= VIA / 2 + CLEARANCE + WIDTH / 2,
                        "via at " << via.x << "," << via.y << " on the track at " << track->GetStart().x );
        }
    }
}


// A track already on the board is a wall on its layer: a via drawn beside it stays on the side it was planned on,
// however hard its lanes pull it to the other
BOOST_AUTO_TEST_CASE( DrawnViaStaysOnItsSideOfATrackOnTheBoard )
{
    const int    WIDTH = pcbIUScale.mmToIU( 0.2 );
    const int    CLEARANCE = pcbIUScale.mmToIU( 0.15 );
    const int    VIA = pcbIUScale.mmToIU( 0.5 );
    const double WALL_X = 20.0, WALL_TOP = 12.0;

    auto at = []( double aX, double aY )
    {
        return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
    };

    for( double length : { 3.0, 6.0, 12.0 } )
    {
        for( double east : { 0.5, 1.0, 2.0 } ) // of the wall, where the link ends
        {
            BOARD      board;
            PCB_SHAPE* outline = new PCB_SHAPE( &board, SHAPE_T::RECTANGLE );
            outline->SetLayer( Edge_Cuts );
            outline->SetStart( at( 0, 0 ) );
            outline->SetEnd( at( 40, 40 ) );
            board.Add( outline );

            FOOTPRINT* fp = new FOOTPRINT( &board );
            board.Add( fp );

            auto net = [&]( int aCode )
            {
                NETINFO_ITEM* item = new NETINFO_ITEM( &board, wxString::Format( wxS( "N%d" ), aCode ), aCode );
                board.Add( item );
                return item;
            };

            auto pad = [&]( const VECTOR2I& aAt, PCB_LAYER_ID aLayer, NETINFO_ITEM* aNet )
            {
                PAD* p = new PAD( fp );
                p->SetNumber( wxString::Format( wxS( "%d" ), int( fp->Pads().size() ) + 1 ) );
                p->SetAttribute( PAD_ATTRIB::SMD );
                p->SetLayerSet( LSET( { aLayer } ) );
                p->SetShape( PADSTACK::ALL_LAYERS, PAD_SHAPE::RECTANGLE );
                p->SetSize( PADSTACK::ALL_LAYERS, at( 0.4, 0.4 ) );
                p->SetNet( aNet );
                p->SetPosition( aAt );
                fp->Add( p );
            };

            NETINFO_ITEM *own = net( 1 ), *other = net( 2 );
            const double  middle = WALL_TOP + length / 2;
            const VECTOR2I from = at( WALL_X - 3, middle ), to = at( WALL_X + east, middle );

            pad( from, F_Cu, own );
            pad( to, B_Cu, own );

            PCB_TRACK* wall = new PCB_TRACK( &board );
            wall->SetLayer( B_Cu );
            wall->SetWidth( WIDTH );
            wall->SetNet( other );
            wall->SetStart( at( WALL_X, WALL_TOP ) );
            wall->SetEnd( at( WALL_X, WALL_TOP + length ) );
            board.Add( wall );

            std::vector<BUNDLE>     links{ { { 1 }, { from }, { to }, { WIDTH } } };
            TOPO_MESH               mesh( board );
            std::vector<TOPO_PLAN>  plans = RouteSketch( mesh, links, CLEARANCE, VIA );
            std::vector<DRAWN_LINK> drawn = DrawPlan( mesh, links, plans, CLEARANCE, VIA );
            const SEG               line( wall->GetStart(), wall->GetEnd() );
            const int               slack = pcbIUScale.mmToIU( 0.001 );

            BOOST_REQUIRE( drawn[0].drawn );

            for( const VECTOR2I& via : drawn[0].vias )
                BOOST_CHECK_GE( line.Distance( via ) + slack, ( WIDTH + VIA ) / 2 + CLEARANCE );

            for( const DRAWN_LINK::RUN& run : drawn[0].runs )
            {
                for( size_t k = 1; k < run.points.size() && mesh.LayerId( run.layer ) == B_Cu; ++k )
                    BOOST_CHECK_GE( line.Distance( SEG( run.points[k - 1], run.points[k] ) ) + slack, WIDTH + CLEARANCE );
            }
        }
    }
}


// Roads running side by side on one layer are one road, so that their nets get their lanes in one order
BOOST_AUTO_TEST_CASE( RoadsSideBySideBecomeOne )
{
    const int PITCH = pcbIUScale.mmToIU( 0.5 );

    auto line = []( const std::vector<std::pair<double, double>>& aPoints )
    {
        SHAPE_LINE_CHAIN chain;

        for( const auto& [x, y] : aPoints )
            chain.Append( pcbIUScale.mmToIU( x ), pcbIUScale.mmToIU( y ) );

        return chain;
    };

    std::vector<GIVEN_ROAD> roads = {
        { { 5, 6 }, { { F_Cu, line( { { 10, 22 }, { 40, 22 } } ) }, { B_Cu, line( { { 40, 22 }, { 40, 38 } } ) } } },
        { { 1, 2, 3, 4 }, { { F_Cu, line( { { 5, 20 }, { 45, 20 } } ) } } },
        { { 7 }, { { F_Cu, line( { { 5, 30 }, { 45, 30 } } ) } } },                  // too far away
        { { 8 }, { { B_Cu, line( { { 5, 20 }, { 45, 20 } } ) } } },                  // on another layer
        { { 9 }, { { F_Cu, line( { { 30, 5 }, { 30, 35 } } ) } } },                  // crosses
        { { 10 }, { { F_Cu, line( { { 20, 21 }, { 24, 21 }, { 24, 35 } } ) } } },    // beside it only for a moment
        { { 4 }, { { F_Cu, line( { { 15, 19 }, { 35, 19 } } ) } } }                  // nothing of its own
    };

    JoinRoads( roads, PITCH );

    BOOST_REQUIRE_EQUAL( roads.size(), 6 );
    BOOST_CHECK( roads[0].nets == std::vector<int>( { 5, 6 } ) );
    BOOST_REQUIRE_EQUAL( roads[0].legs.size(), 1 );
    BOOST_CHECK_EQUAL( roads[0].legs[0].layer, B_Cu );
    BOOST_CHECK( roads[1].nets == std::vector<int>( { 1, 2, 3, 4, 5, 6 } ) );

    for( int i = 2; i < 6; ++i )
        BOOST_CHECK( roads[i].nets == std::vector<int>( { i + 5 } ) && roads[i].legs.size() == 1 );
}


// A road that runs beside a wider one only for a part of its way is one with it there, and goes on alone from it
BOOST_AUTO_TEST_CASE( RoadBesideAWiderOneForAPartJoinsItThere )
{
    const int PITCH = pcbIUScale.mmToIU( 0.5 );
    const int NEAR = pcbIUScale.mmToIU( 2.5 );

    auto at = []( double aX, double aY )
    {
        return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
    };

    std::vector<GIVEN_ROAD> roads = {
        { { 1, 2, 3, 4 }, { { F_Cu, SHAPE_LINE_CHAIN( { at( 5, 20 ), at( 45, 20 ) } ) } } },
        { { 7 }, { { F_Cu, SHAPE_LINE_CHAIN( { at( 10, 5 ), at( 10, 21 ), at( 25, 21 ), at( 25, 40 ) } ) } } }
    };

    JoinRoads( roads, PITCH );

    BOOST_REQUIRE_EQUAL( roads.size(), 2 );
    BOOST_CHECK( roads[0].nets == std::vector<int>( { 1, 2, 3, 4, 7 } ) );
    BOOST_CHECK( roads[1].nets == std::vector<int>( { 7 } ) );
    BOOST_REQUIRE_EQUAL( roads[1].legs.size(), 2 );

    const SHAPE_LINE_CHAIN& before = roads[1].legs[0].line;
    const SHAPE_LINE_CHAIN& after = roads[1].legs[1].line;

    BOOST_CHECK( before.CPoint( 0 ) == at( 10, 5 ) && after.CPoint( -1 ) == at( 25, 40 ) );
    BOOST_CHECK_LE( ( before.CPoint( -1 ) - at( 10, 21 ) ).EuclideanNorm(), NEAR );
    BOOST_CHECK_LE( ( after.CPoint( 0 ) - at( 25, 21 ) ).EuclideanNorm(), NEAR );
}


// A road with nets of a wider one beside it is a branch of that bus: it is not taken in, or it would have to part from
// the bus in the middle of the other nets
BOOST_AUTO_TEST_CASE( BranchOfABusKeepsItsOwnRoad )
{
    const int PITCH = pcbIUScale.mmToIU( 0.5 );

    auto at = []( double aX, double aY )
    {
        return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
    };

    const SHAPE_LINE_CHAIN branch( { at( 12, 0 ), at( 12, 6 ), at( 22, 16 ) } );

    std::vector<GIVEN_ROAD> roads = {
        { { 1, 2, 3, 4, 5, 6 }, { { B_Cu, SHAPE_LINE_CHAIN( { at( 10, 0 ), at( 10, 20 ) } ) } } },
        { { 1, 2, 3 }, { { B_Cu, branch } } }
    };

    JoinRoads( roads, PITCH );

    BOOST_REQUIRE_EQUAL( roads.size(), 2 );
    BOOST_CHECK( roads[0].nets == std::vector<int>( { 1, 2, 3, 4, 5, 6 } ) );
    BOOST_REQUIRE_EQUAL( roads[1].legs.size(), 1 );
    BOOST_CHECK( roads[1].legs[0].line.CompareGeometry( branch ) );
}


// Two roads that become one run between where the two were drawn, each lane as near its own as can be
BOOST_AUTO_TEST_CASE( JoinedRoadRunsBetweenTheTwoDrawn )
{
    const int PITCH = pcbIUScale.mmToIU( 0.5 );

    auto at = []( double aX, double aY )
    {
        return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
    };

    std::vector<GIVEN_ROAD> roads = {
        { { 1, 2, 3 }, { { B_Cu, SHAPE_LINE_CHAIN( { at( 12, 0 ), at( 12, 20 ) } ) } } },
        { { 4, 5, 6 }, { { B_Cu, SHAPE_LINE_CHAIN( { at( 10, 2 ), at( 10, 18 ) } ) } } }
    };

    JoinRoads( roads, PITCH );

    BOOST_REQUIRE_EQUAL( roads.size(), 1 );
    BOOST_CHECK_EQUAL( roads[0].nets.size(), 6 );
    BOOST_CHECK( roads[0].Drawn() == std::vector<std::vector<int>>( { { 1, 2, 3 }, { 4, 5, 6 } } ) );
    BOOST_CHECK_EQUAL( roads[0].legs[0].line.CPoint( 0 ), at( 11, 0 ) );
    BOOST_CHECK_EQUAL( roads[0].legs[0].line.CLastPoint(), at( 11, 20 ) );
}


// Two roads drawn side by side are one there, and each lies in it on the side it was drawn on, though the pins of its
// nets would have them the other way round
BOOST_AUTO_TEST_CASE( JoinedRoadsKeepTheirSides )
{
    const int    WIDTH = pcbIUScale.mmToIU( 0.2 );
    const int    CLEARANCE = pcbIUScale.mmToIU( 0.15 );
    const int    VIA = pcbIUScale.mmToIU( 0.5 );
    const double ROAD_Y = 15.0, ROAD_STEP = 1.0, PIN_Y = 25.0;
    const double MIDDLE = 25.0, INNER = 8.0, STEP = 4.0; // the pins lie this far to both sides of the middle

    auto at = []( double aX, double aY )
    {
        return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
    };

    for( bool outerBelow : { false, true } )
    {
        BOARD      board;
        PCB_SHAPE* outline = new PCB_SHAPE( &board, SHAPE_T::RECTANGLE );
        outline->SetLayer( Edge_Cuts );
        outline->SetStart( at( 0, 0 ) );
        outline->SetEnd( at( 50, 40 ) );
        board.Add( outline );

        FOOTPRINT* fp = new FOOTPRINT( &board );
        board.Add( fp );

        std::vector<BUNDLE>     links; // the inner one, then the outer one
        std::vector<GIVEN_ROAD> roads;

        for( int i = 0; i < 2; ++i )
        {
            NETINFO_ITEM* net = new NETINFO_ITEM( &board, wxString::Format( wxS( "N%d" ), i + 1 ), i + 1 );
            board.Add( net );

            const VECTOR2I ends[2] = { at( MIDDLE - INNER - STEP * i, PIN_Y ), at( MIDDLE + INNER + STEP * i, PIN_Y ) };

            for( const VECTOR2I& end : ends )
            {
                PAD* p = new PAD( fp );
                p->SetNumber( wxString::Format( wxS( "%d" ), int( fp->Pads().size() ) + 1 ) );
                p->SetAttribute( PAD_ATTRIB::SMD );
                p->SetLayerSet( LSET( { F_Cu } ) );
                p->SetSize( PADSTACK::ALL_LAYERS, at( 0.5, 0.5 ) );
                p->SetNet( net );
                p->SetPosition( end );
                fp->Add( p );
            }

            const double y = ( i == 1 ) == outerBelow ? ROAD_Y + ROAD_STEP : ROAD_Y;
            links.push_back( { { net->GetNetCode() }, { ends[0] }, { ends[1] }, { WIDTH } } );
            roads.push_back( { { net->GetNetCode() }, { { F_Cu, SHAPE_LINE_CHAIN( { at( 6, y ), at( 44, y ) } ) } } } );
        }

        JoinRoads( roads, LanePitch( WIDTH, CLEARANCE, VIA ) );
        BOOST_REQUIRE_EQUAL( roads.size(), 1 );

        TOPO_MESH                    mesh( board );
        const std::vector<TOPO_PLAN> plans = RouteSketch( mesh, links, CLEARANCE, VIA, {}, {}, roads );
        std::vector<double>          across; ///< where each crosses the middle

        for( int i = 0; i < 2; ++i )
        {
            BOOST_REQUIRE( plans[i].found );

            const std::vector<VECTOR2D> line = lineOf( mesh, plans[i], links[i] );

            for( size_t k = 1; k < line.size(); ++k )
            {
                if( line[k - 1].x <= pcbIUScale.mmToIU( MIDDLE ) && line[k].x > pcbIUScale.mmToIU( MIDDLE ) )
                    across.push_back( line[k].y );
            }
        }

        BOOST_REQUIRE_EQUAL( across.size(), 2 );
        BOOST_CHECK_EQUAL( across[1] > across[0], outerBelow );
    }
}




// A net that leaves a bus halfway, by a branch on the bus' own layer to one side and by a hop under it to the other,
// lies on the side of the branch: only the hop may cross the others
BOOST_AUTO_TEST_CASE( NetLiesOnTheSideWhereItsBranchLeavesOnTheSameLayer )
{
    const int    NETS = 4; // the last one leaves
    const int    WIDTH = pcbIUScale.mmToIU( 0.2 );
    const int    CLEARANCE = pcbIUScale.mmToIU( 0.15 );
    const int    VIA = pcbIUScale.mmToIU( 0.5 );
    const double ROAD_Y = 18.0, HOP_Y = 6.0, BRANCH_Y = 32.0;
    const double START = 6.0, LOOK = 16.0, LEAVE = 26.0, END = 44.0;
    const double START_Y[NETS] = { 15.0, 18.0, 19.5, 16.5 }; // it starts among the others

    auto at = []( double aX, double aY )
    {
        return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
    };

    BOARD      board;
    PCB_SHAPE* outline = new PCB_SHAPE( &board, SHAPE_T::RECTANGLE );
    outline->SetLayer( Edge_Cuts );
    outline->SetStart( at( 0, 0 ) );
    outline->SetEnd( at( 50, 40 ) );
    board.Add( outline );

    FOOTPRINT* fp = new FOOTPRINT( &board );
    board.Add( fp );

    auto pin = [&]( NETINFO_ITEM* aNet, const VECTOR2I& aAt )
    {
        PAD* p = new PAD( fp );
        p->SetNumber( wxString::Format( wxS( "%d" ), int( fp->Pads().size() ) + 1 ) );
        p->SetAttribute( PAD_ATTRIB::SMD );
        p->SetLayerSet( LSET( { F_Cu } ) );
        p->SetSize( PADSTACK::ALL_LAYERS, at( 0.5, 0.5 ) );
        p->SetNet( aNet );
        p->SetPosition( aAt );
        fp->Add( p );
        return aAt;
    };

    std::vector<BUNDLE> links;

    for( int i = 0; i < NETS; ++i )
    {
        NETINFO_ITEM* net = new NETINFO_ITEM( &board, wxString::Format( wxS( "N%d" ), i + 1 ), i + 1 );
        board.Add( net );

        const bool     leaves = i == NETS - 1;
        const VECTOR2I from = pin( net, at( START - 2.0, START_Y[i] ) );
        const VECTOR2I to = pin( net, at( END + 2.0, leaves ? HOP_Y : START_Y[i] ) );

        links.push_back( { { net->GetNetCode() }, { from }, { to }, { WIDTH } } );

        if( leaves )
            links.push_back( { { net->GetNetCode() }, { to }, { pin( net, at( END + 2.0, BRANCH_Y ) ) }, { WIDTH } } );
    }

    std::vector<GIVEN_ROAD> roads = {
        { { 1, 2, 3 }, { { F_Cu, SHAPE_LINE_CHAIN( { at( START, ROAD_Y ), at( END, ROAD_Y ) } ) } } },
        { { NETS }, { { F_Cu, SHAPE_LINE_CHAIN( { at( START, ROAD_Y ), at( LEAVE, ROAD_Y ) } ) } } },
        { { NETS }, { { F_Cu, SHAPE_LINE_CHAIN( { at( LEAVE, ROAD_Y ), at( LEAVE, BRANCH_Y ), at( END, BRANCH_Y ) } ) } } },
        { { NETS }, { { B_Cu, SHAPE_LINE_CHAIN( { at( LEAVE, ROAD_Y ), at( LEAVE, HOP_Y ), at( END, HOP_Y ) } ) } } }
    };

    JoinRoads( roads, LanePitch( WIDTH, CLEARANCE, VIA ) );
    BOOST_REQUIRE_EQUAL( roads.size(), 3 );

    TOPO_MESH                    mesh( board );
    const std::vector<TOPO_PLAN> plans = RouteSketch( mesh, links, CLEARANCE, VIA, {}, {}, roads );
    std::vector<double>          places; ///< by net, where it passes LOOK

    for( int i = 0; i < NETS; ++i )
    {
        BOOST_REQUIRE( plans[i].found );

        const std::vector<VECTOR2D> line = lineOf( mesh, plans[i], links[i] );
        double                      y = 0;

        for( size_t k = 1; k < line.size(); ++k )
        {
            if( line[k - 1].x <= pcbIUScale.mmToIU( LOOK ) && line[k].x > pcbIUScale.mmToIU( LOOK ) )
                y = line[k].y;
        }

        places.push_back( y );
    }

    BOOST_CHECK_EQUAL( std::ranges::max_element( places ) - places.begin(), NETS - 1 );
}


// A net whose road runs beside a wider one only for a while has a lane there only so far: from where its road leaves the
// others it takes that way, though the wide road goes on to its pin
BOOST_AUTO_TEST_CASE( NetLeavesAJoinedRoadWhereItsOwnDoes )
{
    const int    NETS = 4; // the last one leaves
    const int    WIDTH = pcbIUScale.mmToIU( 0.2 );
    const int    CLEARANCE = pcbIUScale.mmToIU( 0.15 );
    const int    VIA = pcbIUScale.mmToIU( 0.5 );
    const double ROAD_Y = 15.0, OWN_Y = 17.0, AWAY_Y = 32.0;
    const double START = 6.0, LEAVE = 20.0, LOOK = 32.0, END = 44.0;

    auto at = []( double aX, double aY )
    {
        return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
    };

    BOARD      board;
    PCB_SHAPE* outline = new PCB_SHAPE( &board, SHAPE_T::RECTANGLE );
    outline->SetLayer( Edge_Cuts );
    outline->SetStart( at( 0, 0 ) );
    outline->SetEnd( at( 50, 40 ) );
    board.Add( outline );

    FOOTPRINT* fp = new FOOTPRINT( &board );
    board.Add( fp );

    std::vector<BUNDLE> links;

    for( int i = 0; i < NETS; ++i )
    {
        NETINFO_ITEM* net = new NETINFO_ITEM( &board, wxString::Format( wxS( "N%d" ), i + 1 ), i + 1 );
        board.Add( net );

        const VECTOR2I ends[2] = { at( START - 2.0, ROAD_Y - 2.0 + 1.5 * i ), at( END + 2.0, ROAD_Y - 2.0 + 1.5 * i ) };

        for( const VECTOR2I& end : ends )
        {
            PAD* p = new PAD( fp );
            p->SetNumber( wxString::Format( wxS( "%d" ), int( fp->Pads().size() ) + 1 ) );
            p->SetAttribute( PAD_ATTRIB::SMD );
            p->SetLayerSet( LSET( { F_Cu } ) );
            p->SetSize( PADSTACK::ALL_LAYERS, at( 0.5, 0.5 ) );
            p->SetNet( net );
            p->SetPosition( end );
            fp->Add( p );
        }

        links.push_back( { { net->GetNetCode() }, { ends[0] }, { ends[1] }, { WIDTH } } );
    }

    std::vector<GIVEN_ROAD> roads = {
        { { 1, 2, 3 }, { { F_Cu, SHAPE_LINE_CHAIN( { at( START, ROAD_Y ), at( END, ROAD_Y ) } ) } } },
        { { NETS }, { { F_Cu, SHAPE_LINE_CHAIN( { at( START, OWN_Y ), at( LEAVE, OWN_Y ) } ) } } },
        { { NETS }, { { B_Cu, SHAPE_LINE_CHAIN( { at( LEAVE, OWN_Y ), at( LEAVE, AWAY_Y ), at( END, AWAY_Y ) } ) } } }
    };

    JoinRoads( roads, LanePitch( WIDTH, CLEARANCE, VIA ) );
    BOOST_REQUIRE_EQUAL( roads.size(), 2 );

    TOPO_MESH                    mesh( board );
    const std::vector<TOPO_PLAN> plans = RouteSketch( mesh, links, CLEARANCE, VIA, {}, {}, roads );

    for( int i = 0; i < NETS; ++i )
    {
        BOOST_REQUIRE( plans[i].found );

        const std::vector<VECTOR2D> line = lineOf( mesh, plans[i], links[i] );
        double                      y = 0; ///< where it passes LOOK

        for( size_t k = 1; k < line.size(); ++k )
        {
            if( line[k - 1].x <= pcbIUScale.mmToIU( LOOK ) && line[k].x > pcbIUScale.mmToIU( LOOK ) )
                y = line[k].y;
        }

        BOOST_CHECK_EQUAL( y > at( 0, ( ROAD_Y + AWAY_Y ) / 2 ).y, i == NETS - 1 );
    }
}


// Where a bus turns a corner over a gap between two roads its lanes do it on a slant.  A net that leaves the bus there on
// a slant of its own stays outside them: a lane with a square corner would cut across it
BOOST_AUTO_TEST_CASE( LanesTurnASquareCornerOnASlant )
{
    const int NETS = 3;
    const int WIDTH = pcbIUScale.mmToIU( 0.2 );
    const int CLEARANCE = pcbIUScale.mmToIU( 0.15 );
    const int VIA = pcbIUScale.mmToIU( 0.5 );

    auto at = []( double aX, double aY )
    {
        return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
    };

    BOARD      board;
    PCB_SHAPE* outline = new PCB_SHAPE( &board, SHAPE_T::RECTANGLE );
    outline->SetLayer( Edge_Cuts );
    outline->SetStart( at( 0, 0 ) );
    outline->SetEnd( at( 50, 50 ) );
    board.Add( outline );

    FOOTPRINT* fp = new FOOTPRINT( &board );
    board.Add( fp );

    std::vector<BUNDLE> links;
    std::vector<int>    nets;

    auto link = [&]( const VECTOR2I& aFrom, const VECTOR2I& aTo )
    {
        NETINFO_ITEM* net = new NETINFO_ITEM( &board, wxString::Format( wxS( "N%d" ), int( nets.size() ) ) );
        board.Add( net );

        for( const VECTOR2I& pos : { aFrom, aTo } )
        {
            ::PAD* p = new ::PAD( fp );
            p->SetNumber( wxString::Format( wxS( "%d" ), int( fp->Pads().size() ) + 1 ) );
            p->SetAttribute( PAD_ATTRIB::SMD );
            p->SetLayerSet( LSET( { F_Cu } ) );
            p->SetSize( PADSTACK::ALL_LAYERS, at( 0.4, 0.4 ) );
            p->SetNet( net );
            p->SetPosition( pos );
            fp->Add( p );
        }

        links.push_back( { { net->GetNetCode() }, { aFrom }, { aTo }, { WIDTH } } );
        nets.push_back( net->GetNetCode() );
    };

    for( int i = 0; i < NETS; ++i )
        link( at( 4, 15 + i ), at( 27 - i, 46 ) );

    const std::vector<GIVEN_ROAD> roads = {
        { nets, { { F_Cu, SHAPE_LINE_CHAIN( { at( 6, 16 ), at( 24, 16 ) } ) } } },
        { nets, { { F_Cu, SHAPE_LINE_CHAIN( { at( 26, 18 ), at( 26, 42 ) } ) } } }
    };

    TOPO_MESH   mesh( board );
    LANES_GIVEN found;
    RouteSketch( mesh, links, CLEARANCE, VIA, {}, {}, roads, &found );

    for( int net : nets )
    {
        std::vector<SHAPE_LINE_CHAIN> ways;

        for( const LANES_GIVEN::LINE& line : found.lines )
        {
            if( line.net == net )
                ways.push_back( line.way );
        }

        BOOST_REQUIRE_EQUAL( ways.size(), 2 );
        BOOST_REQUIRE_EQUAL( ways[0].CLastPoint(), ways[1].CPoint( 0 ) );
        ways[0].Append( ways[1] );

        for( int s = 1; s < ways[0].SegmentCount(); ++s )
        {
            const SEG in = ways[0].CSegment( s - 1 ), out = ways[0].CSegment( s );
            BOOST_CHECK_GT( VECTOR2D( in.B - in.A ).Resize( 1.0 ).Dot( VECTOR2D( out.B - out.A ).Resize( 1.0 ) ), 0.5 );
        }
    }
}


// A net leaves the others early by a road of its own, and that comes back beside them farther along.  It is still the
// first to leave, and lies on the side it leaves to: not inside those that leave there later
BOOST_AUTO_TEST_CASE( NetWhoseRoadComesBackLiesWhereItLeaves )
{
    const int WIDTH = pcbIUScale.mmToIU( 0.2 );
    const int CLEARANCE = pcbIUScale.mmToIU( 0.15 );
    const int VIA = pcbIUScale.mmToIU( 0.5 );
    const int LATER = 2; // these leave after the first net
    const int STAY = 3; // and these go on to the end of the road
    const int NETS = 1 + LATER + STAY;

    auto at = []( double aX, double aY )
    {
        return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
    };

    BOARD      board;
    PCB_SHAPE* outline = new PCB_SHAPE( &board, SHAPE_T::RECTANGLE );
    outline->SetLayer( Edge_Cuts );
    outline->SetStart( at( 0, 0 ) );
    outline->SetEnd( at( 50, 50 ) );
    board.Add( outline );

    FOOTPRINT* fp = new FOOTPRINT( &board );
    board.Add( fp );

    std::vector<BUNDLE> links;
    std::vector<int>    nets;

    auto link = [&]( const VECTOR2I& aFrom, const VECTOR2I& aTo, PCB_LAYER_ID aFirst = B_Cu )
    {
        NETINFO_ITEM* net = new NETINFO_ITEM( &board, wxString::Format( wxS( "N%d" ), int( nets.size() ) ) );
        board.Add( net );

        for( const VECTOR2I& pos : { aFrom, aTo } )
        {
            ::PAD* p = new ::PAD( fp );
            p->SetNumber( wxString::Format( wxS( "%d" ), int( fp->Pads().size() ) + 1 ) );
            p->SetAttribute( PAD_ATTRIB::SMD );
            p->SetLayerSet( LSET( { pos == aFrom ? aFirst : B_Cu } ) );
            p->SetSize( PADSTACK::ALL_LAYERS, at( 0.4, 0.4 ) );
            p->SetNet( net );
            p->SetPosition( pos );
            fp->Add( p );
        }

        links.push_back( { { net->GetNetCode() }, { aFrom }, { aTo }, { WIDTH } } );
        nets.push_back( net->GetNetCode() );
    };

    link( at( 20, 3 ), at( 35, 38 ), F_Cu );

    for( int i = 0; i < LATER; ++i )
        link( at( 25 + i, 3 ), at( 6, 27 + i ) );

    for( int i = 0; i < STAY; ++i )
        link( at( 25 + LATER + i, 3 ), at( 24 + i, 47 ) );

    std::vector<GIVEN_ROAD> roads = {
        { { nets[3], nets[4], nets[5] }, { { B_Cu, SHAPE_LINE_CHAIN( { at( 25, 5 ), at( 25, 44 ) } ) } } },
        { { nets[1], nets[2] }, { { B_Cu, SHAPE_LINE_CHAIN( { at( 25, 5 ), at( 25, 27 ), at( 8, 27 ) } ) } } },
        { { nets[0] }, { { B_Cu, SHAPE_LINE_CHAIN( { at( 25, 5 ), at( 25, 12 ) } ) } } },
        { { nets[0] }, { { F_Cu, SHAPE_LINE_CHAIN( { at( 24.6, 12 ), at( 12, 12 ), at( 12, 38 ), at( 34, 38 ) } ) } } }
    };

    JoinRoads( roads, LanePitch( WIDTH, CLEARANCE, VIA ) );

    TOPO_MESH   mesh( board );
    LANES_GIVEN found;
    RouteSketch( mesh, links, CLEARANCE, VIA, {}, {}, roads, &found );

    // Where the lanes cross the height of the first piece of road all of them run on
    const SEG        across( at( 15, 9 ), at( 35, 9 ) );
    std::vector<int> places( NETS, 0 );

    for( const LANES_GIVEN::LINE& line : found.lines )
    {
        std::vector<SHAPE_LINE_CHAIN::INTERSECTION> hits;

        if( line.way.Intersect( across, hits ) )
            places[std::ranges::find( nets, line.net ) - nets.begin()] = hits.front().p.x;
    }

    for( int i = 0; i < NETS; ++i )
        BOOST_REQUIRE_GT( places[i], 0 );

    for( int i = 1; i < NETS; ++i )
        BOOST_CHECK_LT( places[0], places[i] );
}


// A board with the pins of a few nets on it and the lanes the nets get on given roads
struct LANE_ORDER_BOARD
{
    const int WIDTH = pcbIUScale.mmToIU( 0.2 );
    const int CLEARANCE = pcbIUScale.mmToIU( 0.15 );
    const int VIA = pcbIUScale.mmToIU( 0.5 );

    BOARD               board;
    FOOTPRINT*          fp;
    std::vector<BUNDLE> links;
    LANES_GIVEN         found;

    LANE_ORDER_BOARD( int aNets )
    {
        PCB_SHAPE* outline = new PCB_SHAPE( &board, SHAPE_T::RECTANGLE );
        outline->SetLayer( Edge_Cuts );
        outline->SetStart( At( 0, 0 ) );
        outline->SetEnd( At( 50, 50 ) );
        board.Add( outline );
        board.Add( fp = new FOOTPRINT( &board ) );

        for( int code = 1; code <= aNets; ++code )
            board.Add( new NETINFO_ITEM( &board, wxString::Format( wxS( "N%d" ), code ), code ) );
    }

    static VECTOR2I At( double aX, double aY )
    {
        return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
    }

    const PAD* Pin( int aNet, double aX, double aY, PCB_LAYER_ID aLayer )
    {
        PAD* p = new PAD( fp );
        p->SetNumber( wxString::Format( wxS( "%d" ), int( fp->Pads().size() ) + 1 ) );
        p->SetAttribute( PAD_ATTRIB::SMD );
        p->SetLayerSet( LSET( { aLayer } ) );
        p->SetSize( PADSTACK::ALL_LAYERS, At( 0.4, 0.4 ) );
        p->SetNetCode( aNet );
        p->SetPosition( At( aX, aY ) );
        fp->Add( p );
        return p;
    }

    void Link( int aNet, const PAD* aFrom, const PAD* aTo )
    {
        links.push_back( { { aNet }, { aFrom->GetPosition() }, { aTo->GetPosition() }, { WIDTH } } );
        found.pins.push_back( { aFrom->GetLayerSet(), aTo->GetLayerSet() } );
        found.pads.push_back( { aFrom, aTo } );
    }

    /// The nets from the top down where their lanes on the front cross aX
    std::vector<int> Order( const std::vector<GIVEN_ROAD>& aRoads, double aX )
    {
        TOPO_MESH mesh( board );
        RouteSketch( mesh, links, CLEARANCE, VIA, {}, {}, aRoads, &found );

        const SEG                        across( At( aX, 15 ), At( aX, 25 ) );
        std::vector<std::pair<int, int>> places;

        for( const LANES_GIVEN::LINE& line : found.lines )
        {
            std::vector<SHAPE_LINE_CHAIN::INTERSECTION> hits;

            if( line.layer == F_Cu && line.way.Intersect( across, hits ) )
                places.push_back( { hits.front().p.y, line.net } );
        }

        std::ranges::sort( places );
        std::vector<int> order;

        for( const auto& [y, net] : places )
            order.push_back( net );

        return order;
    }
};


// Where a bus turns into its next leg and one of its nets also leaves by a road of its own under it, that net lies on the
// side it leaves to, seen from where the bus goes on
BOOST_AUTO_TEST_CASE( NetThatForksOffWhereItsBusTurnsLiesOnThatSide )
{
    const int    NETS = 3;
    const double ROAD_Y = 20, TURN_X = 30, END_X = 40, FAR = 12;

    for( int side : { -1, 1 } ) // the fork goes up, the bus down, or the other way round
    {
        for( int forks = 1; forks <= NETS; ++forks )
        {
            BOOST_TEST_CONTEXT( "side " << side << " net " << forks )
            {
                LANE_ORDER_BOARD b( NETS );

                for( int net = 1; net <= NETS; ++net )
                {
                    const PAD* from = b.Pin( net, 5.8 - 0.6 * net, ROAD_Y, F_Cu );
                    const PAD* to = b.Pin( net, END_X + 1 + net, ROAD_Y - side * ( END_X - TURN_X + 1 + net ), F_Cu );
                    b.Link( net, from, to );

                    if( net == forks )
                        b.Link( net, to, b.Pin( net, TURN_X, ROAD_Y + side * ( FAR + 1 ), B_Cu ) );
                }

                const std::vector<int> order = b.Order(
                        { { { 1, 2, 3 }, { { F_Cu, SHAPE_LINE_CHAIN( { b.At( 6, ROAD_Y ), b.At( TURN_X, ROAD_Y ) } ) } } },
                          { { 1, 2, 3 }, { { F_Cu, SHAPE_LINE_CHAIN( { b.At( TURN_X, ROAD_Y ),
                                                                       b.At( END_X, ROAD_Y - side * ( END_X - TURN_X ) ) } ) } } },
                          { { forks }, { { B_Cu, SHAPE_LINE_CHAIN( { b.At( TURN_X, ROAD_Y ),
                                                                     b.At( TURN_X, ROAD_Y + side * FAR ) } ) } } } }, 15 );

                BOOST_REQUIRE_EQUAL( order.size(), size_t( NETS ) );
                BOOST_CHECK_EQUAL( side < 0 ? order.front() : order.back(), forks );
            }
        }
    }
}


// A net that leaves its bus halfway by roads of its own on another layer has its vias in its own lane there and crosses
// none: that does not decide where it lies, its pins do
BOOST_AUTO_TEST_CASE( HopsUnderABusDoNotDecideItsOrder )
{
    const int    NETS = 3;
    const double ROAD_Y = 20, END_X = 44, FAR = 12, STEP = 1.5;

    for( int side : { -1, 1 } ) // the hops go to
    {
        LANE_ORDER_BOARD        b( NETS );
        std::vector<GIVEN_ROAD> roads = {
            { { 1, 2, 3 }, { { F_Cu, SHAPE_LINE_CHAIN( { b.At( 6, ROAD_Y ), b.At( END_X, ROAD_Y ) } ) } } }
        };

        for( int net = 1; net <= NETS; ++net )
        {
            const PAD* from = b.Pin( net, 4, ROAD_Y + side * ( net - 2 ) * STEP, B_Cu );
            b.Link( net, from, b.Pin( net, END_X + 1 + net, ROAD_Y, F_Cu ) );
        }

        // Its other pins hang on the bus by short roads, each linked to the next
        const PAD* last = nullptr;

        for( double x : { 12.0, 20.0, 28.0, 36.0 } )
        {
            const PAD* pin = b.Pin( 1, x, ROAD_Y + side * ( FAR + 1 ), B_Cu );
            roads.push_back( { { 1 }, { { B_Cu, SHAPE_LINE_CHAIN( { b.At( x, ROAD_Y ), b.At( x, ROAD_Y + side * FAR ) } ) } } } );

            if( last )
                b.Link( 1, last, pin );

            last = pin;
        }

        const std::vector<int> order = b.Order( roads, 12 );
        BOOST_REQUIRE_EQUAL( order.size(), size_t( NETS ) );
        BOOST_CHECK_EQUAL( side < 0 ? order.back() : order.front(), 1 );
    }
}


// A net whose roads lead on from its bus, one after the other, to a pin does not leave the bus straight to that pin,
// whatever way its link found first
BOOST_AUTO_TEST_CASE( NetLeavesItsBusWhereItsRoadsLeadToThePin )
{
    const int    NETS = 3;
    const double ROAD_Y = 20, END_X = 44, BACK_Y = 34, PIN_X = 20, STEP = 1.5;

    for( int side : { -1, 1 } ) // the roads lead round to
    {
        LANE_ORDER_BOARD b( NETS );

        for( int net = 1; net <= NETS; ++net )
        {
            const PAD* from = b.Pin( net, 4, ROAD_Y + side * ( net - 2 ) * STEP, B_Cu );

            if( net == 1 )
            {
                const PAD* beside = b.Pin( net, PIN_X, ROAD_Y - side * 1.5, B_Cu );
                b.Link( net, from, beside );
                b.Link( net, beside, b.Pin( net, PIN_X, ROAD_Y + side * ( BACK_Y - ROAD_Y + 1 ), F_Cu ) );
            }
            else
            {
                b.Link( net, from, b.Pin( net, PIN_X - 12, ROAD_Y + side * ( BACK_Y - ROAD_Y - net ), F_Cu ) );
            }
        }

        const double           back = ROAD_Y + side * ( BACK_Y - ROAD_Y );
        const std::vector<int> nets = { 1, 2, 3 };
        const std::vector<int> order = b.Order(
                { { nets, { { F_Cu, SHAPE_LINE_CHAIN( { b.At( 6, ROAD_Y ), b.At( END_X, ROAD_Y ) } ) } } },
                  { nets, { { F_Cu, SHAPE_LINE_CHAIN( { b.At( END_X, ROAD_Y ), b.At( END_X, back ) } ) } } },
                  { nets, { { F_Cu, SHAPE_LINE_CHAIN( { b.At( END_X, back ), b.At( PIN_X - 10, back ) } ) } } } }, 12 );

        BOOST_REQUIRE_EQUAL( order.size(), size_t( NETS ) );
        BOOST_CHECK_EQUAL( side < 0 ? order.back() : order.front(), 1 );
    }
}

// Nets that share another road too stay neighbours: one that only comes along for a while does not lie between them,
// though its pins would have it there
BOOST_AUTO_TEST_CASE( NetsSharingAnotherRoadStayNeighbours )
{
    const int    NETS = 3;
    const int    GUEST = 1; // of the nets, from the innermost pins out: the one that goes on by itself
    const int    WIDTH = pcbIUScale.mmToIU( 0.2 );
    const int    CLEARANCE = pcbIUScale.mmToIU( 0.15 );
    const int    VIA = pcbIUScale.mmToIU( 0.5 );
    const double ROAD_Y = 15.0, OTHER_Y = 38.0, PIN_Y = 25.0;
    const double MIDDLE = 25.0, INNER = 6.0, STEP = 4.0; // the pins lie this far to both sides of the middle

    auto at = []( double aX, double aY )
    {
        return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
    };

    BOARD      board;
    PCB_SHAPE* outline = new PCB_SHAPE( &board, SHAPE_T::RECTANGLE );
    outline->SetLayer( Edge_Cuts );
    outline->SetStart( at( 0, 0 ) );
    outline->SetEnd( at( 50, 40 ) );
    board.Add( outline );

    FOOTPRINT* fp = new FOOTPRINT( &board );
    board.Add( fp );

    std::vector<BUNDLE> links;
    std::vector<int>    nets, shared;

    for( int i = 0; i < NETS; ++i )
    {
        NETINFO_ITEM* net = new NETINFO_ITEM( &board, wxString::Format( wxS( "N%d" ), i + 1 ), i + 1 );
        board.Add( net );

        const VECTOR2I ends[2] = { at( MIDDLE - INNER - STEP * i, PIN_Y ), at( MIDDLE + INNER + STEP * i, PIN_Y ) };

        for( const VECTOR2I& end : ends )
        {
            PAD* p = new PAD( fp );
            p->SetNumber( wxString::Format( wxS( "%d" ), int( fp->Pads().size() ) + 1 ) );
            p->SetAttribute( PAD_ATTRIB::SMD );
            p->SetLayerSet( LSET( { F_Cu } ) );
            p->SetSize( PADSTACK::ALL_LAYERS, at( 0.5, 0.5 ) );
            p->SetNet( net );
            p->SetPosition( end );
            fp->Add( p );
        }

        links.push_back( { { net->GetNetCode() }, { ends[0] }, { ends[1] }, { WIDTH } } );
        nets.push_back( net->GetNetCode() );

        if( i != GUEST )
            shared.push_back( net->GetNetCode() );
    }

    const std::vector<GIVEN_ROAD> roads = {
        { nets, { { F_Cu, SHAPE_LINE_CHAIN( { at( 6, ROAD_Y ), at( 44, ROAD_Y ) } ) } } },
        { shared, { { B_Cu, SHAPE_LINE_CHAIN( { at( 46, OTHER_Y ), at( 48, OTHER_Y ) } ) } } }
    };

    TOPO_MESH                    mesh( board );
    const std::vector<TOPO_PLAN> plans = RouteSketch( mesh, links, CLEARANCE, VIA, {}, {}, roads );
    std::vector<double>          across; ///< where each crosses the middle

    for( int i = 0; i < NETS; ++i )
    {
        BOOST_REQUIRE( plans[i].found );

        const std::vector<VECTOR2D> line = lineOf( mesh, plans[i], links[i] );

        for( size_t k = 1; k < line.size(); ++k )
        {
            if( line[k - 1].x <= pcbIUScale.mmToIU( MIDDLE ) && line[k].x > pcbIUScale.mmToIU( MIDDLE ) )
                across.push_back( line[k].y );
        }
    }

    BOOST_REQUIRE_EQUAL( across.size(), size_t( NETS ) );
    for( double y : across )
        BOOST_CHECK_LT( y, pcbIUScale.mmToIU( PIN_Y ) ); // on the road all three share

    BOOST_CHECK( across[GUEST] < std::min( across[0], across[2] ) || across[GUEST] > std::max( across[0], across[2] ) );
}




// A joined road still starts where the road it was made from parts from another one
BOOST_AUTO_TEST_CASE( JoinedRoadStaysAtItsFork )
{
    const int PITCH = pcbIUScale.mmToIU( 0.5 );

    auto at = []( double aX, double aY )
    {
        return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
    };

    const VECTOR2I          fork = at( 12, 0 );
    std::vector<GIVEN_ROAD> roads = {
        { { 1, 2, 3 }, { { B_Cu, SHAPE_LINE_CHAIN( { fork, at( 12, 20 ) } ) } } },
        { { 4, 5, 6 }, { { B_Cu, SHAPE_LINE_CHAIN( { at( 10, 2 ), at( 10, 18 ) } ) } } },
        { { 7 }, { { B_Cu, SHAPE_LINE_CHAIN( { fork, at( 20, 0 ) } ) } } }
    };

    JoinRoads( roads, PITCH );

    BOOST_REQUIRE_EQUAL( roads.size(), 2 );
    BOOST_CHECK_EQUAL( roads[0].legs[0].line.CPoint( 0 ), fork );
    BOOST_CHECK_EQUAL( roads[0].legs[0].line.CPoint( 1 ), at( 11, 1 ) );
    BOOST_CHECK_EQUAL( roads[0].legs[0].line.CLastPoint(), at( 11, 20 ) );
}


// A joined road that starts where one of the other layer runs across slides along that one: a slant would push its vias together
BOOST_AUTO_TEST_CASE( JoinedRoadSlidesAlongTheRoadItDropsFrom )
{
    const int PITCH = pcbIUScale.mmToIU( 0.5 );

    auto at = []( double aX, double aY )
    {
        return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
    };

    std::vector<GIVEN_ROAD> roads = {
        { { 1, 2, 3 }, { { F_Cu, SHAPE_LINE_CHAIN( { at( 0, 0 ), at( 12, 0 ) } ) }, { B_Cu, SHAPE_LINE_CHAIN( { at( 12, 0 ), at( 12, 20 ) } ) } } },
        { { 4, 5, 6 }, { { B_Cu, SHAPE_LINE_CHAIN( { at( 10, 2 ), at( 10, 18 ) } ) } } }
    };

    JoinRoads( roads, PITCH );

    BOOST_REQUIRE_EQUAL( roads.size(), 1 );
    BOOST_CHECK_EQUAL( roads[0].legs[1].line.CPoint( 0 ), at( 11, 0 ) );
    BOOST_CHECK_EQUAL( roads[0].legs[1].line.CPoint( 1 ), at( 11, 20 ) );
}




// Roads that part at one place are not in each other's way there: neither leaves the fork
BOOST_AUTO_TEST_CASE( RoadsStayAtTheForkTheyPartAt )
{
    const int WIDTH = pcbIUScale.mmToIU( 0.2 );
    const int CLEARANCE = pcbIUScale.mmToIU( 0.15 );
    const int PITCH = pcbIUScale.mmToIU( 0.5 );
    BOARD     board;

    auto at = []( double aX, double aY )
    {
        return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
    };

    PCB_SHAPE* outline = new PCB_SHAPE( &board, SHAPE_T::RECTANGLE );
    outline->SetLayer( Edge_Cuts );
    outline->SetStart( at( -10, -10 ) );
    outline->SetEnd( at( 30, 30 ) );
    board.Add( outline );

    const VECTOR2I          fork = at( 10, 0 );
    std::vector<GIVEN_ROAD> roads = {
        { { 1, 2, 3, 4, 5, 6 }, { { B_Cu, SHAPE_LINE_CHAIN( { fork, at( 10, 20 ) } ) } } },
        { { 7 }, { { B_Cu, SHAPE_LINE_CHAIN( { fork, at( 16, 0 ), at( 16, 20 ) } ) } } }
    };

    SquareRoads( roads, board, WIDTH, CLEARANCE, PITCH );

    BOOST_CHECK_EQUAL( roads[0].legs[0].line.CPoint( 0 ), fork );
    BOOST_CHECK_EQUAL( roads[0].legs[0].line.CLastPoint(), at( 10, 20 ) );
    BOOST_CHECK_EQUAL( roads[1].legs[0].line.CPoint( 0 ), fork );
}


// The end of a road moves along with the road it was drawn to, not with another branch of the same bus beside it
BOOST_AUTO_TEST_CASE( RoadEndMovesWithTheNearestRoadOnly )
{
    const int WIDTH = pcbIUScale.mmToIU( 0.2 );
    const int CLEARANCE = pcbIUScale.mmToIU( 0.15 );
    const int PITCH = pcbIUScale.mmToIU( 0.5 );
    BOARD     board;

    auto at = []( double aX, double aY )
    {
        return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
    };

    // A part in the outer lane of the wide road, which goes aside for it
    FOOTPRINT* fp = new FOOTPRINT( &board );
    board.Add( fp );

    PAD* part = new PAD( fp );
    part->SetAttribute( PAD_ATTRIB::SMD );
    part->SetLayerSet( LSET( { B_Cu } ) );
    part->SetSize( PADSTACK::ALL_LAYERS, at( 1, 1 ) );
    part->SetPosition( at( 8.5, 10 ) );
    fp->Add( part );

    PCB_SHAPE* outline = new PCB_SHAPE( &board, SHAPE_T::RECTANGLE );
    outline->SetLayer( Edge_Cuts );
    outline->SetStart( at( -10, -10 ) );
    outline->SetEnd( at( 30, 30 ) );
    board.Add( outline );

    const VECTOR2I          start = at( 11.9, 0 );
    std::vector<GIVEN_ROAD> roads = {
        { { 1, 2, 3, 4, 5, 6 }, { { B_Cu, SHAPE_LINE_CHAIN( { at( 10, 0 ), at( 10, 20 ) } ) } } },
        { { 1, 2, 3 }, { { B_Cu, SHAPE_LINE_CHAIN( { start, at( 11.9, 8 ), at( 19.9, 16 ) } ) } } },
        { { 1, 2 }, { { F_Cu, SHAPE_LINE_CHAIN( { at( 0, 0 ), start } ) } } }
    };

    SquareRoads( roads, board, WIDTH, CLEARANCE, PITCH );

    BOOST_CHECK_GT( roads[0].legs[0].line.CPoint( 0 ).x, at( 10, 0 ).x );
    BOOST_CHECK_EQUAL( roads[1].legs[0].line.CPoint( 0 ), start );
    BOOST_CHECK_EQUAL( roads[2].legs[0].line.CLastPoint(), start );
}


// A road is drawn to turn where it does: it moves aside for what is in its lanes, not to save the corner
BOOST_AUTO_TEST_CASE( RoadTurnsWhereItWasDrawnTo )
{
    const int WIDTH = pcbIUScale.mmToIU( 0.2 );
    const int CLEARANCE = pcbIUScale.mmToIU( 0.15 );
    const int PITCH = pcbIUScale.mmToIU( 0.5 );
    BOARD     board;

    auto at = []( double aX, double aY )
    {
        return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
    };

    const SHAPE_LINE_CHAIN  drawn( { at( 0, 10 ), at( 10, 10 ), at( 12, 8 ), at( 20, 8 ) } );
    std::vector<GIVEN_ROAD> roads = { { { 1, 2, 3 }, { { B_Cu, drawn } } } };

    SquareRoads( roads, board, WIDTH, CLEARANCE, PITCH );

    BOOST_CHECK( roads[0].legs[0].line.CPoints() == drawn.CPoints() );
}


// Drawn by hand it does not run at exactly 45 degrees: it has the corners it was drawn with, not a jog beside one
BOOST_AUTO_TEST_CASE( RoadDrawnByHandHasNoMoreCornersThanDrawn )
{
    const int WIDTH = pcbIUScale.mmToIU( 0.2 );
    const int CLEARANCE = pcbIUScale.mmToIU( 0.15 );
    const int PITCH = pcbIUScale.mmToIU( 0.5 );
    BOARD     board;

    auto at = []( double aX, double aY )
    {
        return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
    };

    const std::vector<SHAPE_LINE_CHAIN> drawn = {
        SHAPE_LINE_CHAIN( { at( 24.2, 24 ), at( 26.7, 27 ), at( 26.7, 37 ), at( 28.5, 39 ), at( 47, 39 ) } ),
        SHAPE_LINE_CHAIN( { at( 21.5, 15 ), at( 18, 13.5 ), at( 15.6, 10.7 ), at( 15.6, 4.5 ), at( 17, 3.3 ),
                            at( 29.5, 3.3 ) } )
    };

    for( const SHAPE_LINE_CHAIN& line : drawn )
    {
        std::vector<GIVEN_ROAD> roads = { { { 1, 2, 3 }, { { F_Cu, line } } } };

        SquareRoads( roads, board, WIDTH, CLEARANCE, PITCH );

        BOOST_TEST_CONTEXT( roads[0].legs[0].line.Format( false ) )
        {
            BOOST_CHECK_LE( roads[0].legs[0].line.PointCount(), line.PointCount() );
        }
    }
}


// A road drawn by hand runs at multiples of 45 degrees near where it was drawn, moves aside for a part in its lanes, and
// the road that goes on from it moves along
BOOST_AUTO_TEST_CASE( RoadsRunAtMultiplesOf45Degrees )
{
    auto at = []( double aX, double aY )
    {
        return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
    };

    const int WIDTH = pcbIUScale.mmToIU( 0.2 );
    const int CLEARANCE = pcbIUScale.mmToIU( 0.15 );
    const int PITCH = pcbIUScale.mmToIU( 0.65 );
    const int NEAR = pcbIUScale.mmToIU( 3 ); // two steps of 1 mm both ways
    BOARD     board;

    const std::vector<GIVEN_ROAD> drawn{
        { { 1, 2 }, { { F_Cu, SHAPE_LINE_CHAIN( { at( 0, 0 ), at( 10, 3 ), at( 20, 4 ) } ) } } },
        { { 1 }, { { F_Cu, SHAPE_LINE_CHAIN( { at( 20, 4 ), at( 21, 20 ) } ) } } }
    };

    auto check = [&]( const std::vector<GIVEN_ROAD>& aRoads )
    {
        for( size_t r = 0; r < aRoads.size(); ++r )
        {
            const SHAPE_LINE_CHAIN& line = aRoads[r].legs[0].line;

            for( int s = 0; s < line.SegmentCount(); ++s )
            {
                const VECTOR2I way = line.CSegment( s ).B - line.CSegment( s ).A;
                BOOST_CHECK( way.x == 0 || way.y == 0 || std::abs( way.x ) == std::abs( way.y ) );
            }

            for( int end : { 0, -1 } )
                BOOST_CHECK_LE( ( line.CPoint( end ) - drawn[r].legs[0].line.CPoint( end ) ).EuclideanNorm(), NEAR );
        }

        BOOST_CHECK_EQUAL( aRoads[0].legs[0].line.CLastPoint(), aRoads[1].legs[0].line.CPoint( 0 ) );
    };

    std::vector<GIVEN_ROAD> roads = drawn;
    SquareRoads( roads, board, WIDTH, CLEARANCE, PITCH );
    check( roads );

    const SHAPE_LINE_CHAIN& line = roads[0].legs[0].line;
    BOOST_CHECK_EQUAL( line.SegmentCount(), 1 ); // a millimetre or two aside there is a straight way

    // A part in its lanes
    FOOTPRINT* fp = new FOOTPRINT( &board );
    board.Add( fp );

    PAD* part = new PAD( fp );
    part->SetAttribute( PAD_ATTRIB::SMD );
    part->SetLayerSet( LSET( { F_Cu } ) );
    part->SetSize( PADSTACK::ALL_LAYERS, at( 0.5, 0.5 ) );
    part->SetPosition( line.CSegment( 0 ).Center() );
    fp->Add( part );

    std::vector<GIVEN_ROAD> beside = drawn;
    SquareRoads( beside, board, WIDTH, CLEARANCE, PITCH );
    check( beside );
    BOOST_CHECK( !part->GetEffectiveShape( F_Cu )->Collide( &beside[0].legs[0].line, PITCH / 2 + CLEARANCE + WIDTH / 2 ) );
}


// The nets of a road each keep one lane of it, side by side one via apart, whatever order their pins ask for on the way
BOOST_AUTO_TEST_CASE( NetsOfARoadKeepTheirLanes )
{
    const int    NETS = 3;
    const int    WIDTH = pcbIUScale.mmToIU( 0.2 );
    const int    CLEARANCE = pcbIUScale.mmToIU( 0.15 );
    const int    VIA = pcbIUScale.mmToIU( 0.5 );
    const double ROAD_Y = 20.0;
    const double FIRST = 14.0, LAST = 36.0; // where the lanes are looked at, clear of the ends of the road

    auto at = []( double aX, double aY )
    {
        return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
    };

    BOARD      board;
    PCB_SHAPE* outline = new PCB_SHAPE( &board, SHAPE_T::RECTANGLE );
    outline->SetLayer( Edge_Cuts );
    outline->SetStart( at( 0, 0 ) );
    outline->SetEnd( at( 50, 40 ) );
    board.Add( outline );

    FOOTPRINT* fp = new FOOTPRINT( &board );
    board.Add( fp );

    auto pad = [&]( const VECTOR2I& aAt, NETINFO_ITEM* aNet, PCB_LAYER_ID aLayer = F_Cu )
    {
        PAD* p = new PAD( fp );
        p->SetNumber( wxString::Format( wxS( "%d" ), int( fp->Pads().size() ) + 1 ) );
        p->SetAttribute( PAD_ATTRIB::SMD );
        p->SetLayerSet( LSET( { aLayer } ) );
        p->SetSize( PADSTACK::ALL_LAYERS, at( 0.5, 0.5 ) );

        if( aNet )
            p->SetNet( aNet );

        p->SetPosition( aAt );
        fp->Add( p );
    };

    std::vector<BUNDLE> links;
    std::vector<int>    nets;

    for( int i = 0; i < NETS; ++i )
    {
        NETINFO_ITEM* net = new NETINFO_ITEM( &board, wxString::Format( wxS( "N%d" ), i + 1 ), i + 1 );
        board.Add( net );

        const VECTOR2I from = at( 4, 14 + 6 * i ), to = at( 46, 18 + 2 * i );
        pad( from, net );
        pad( to, net );
        links.push_back( { { net->GetNetCode() }, { from }, { to }, { WIDTH } } );
        nets.push_back( net->GetNetCode() );
    }

    // Parts beside the road, first on one side and then on the other
    for( double x = FIRST; x <= LAST; x += 4 )
        pad( at( x, ROAD_Y + ( int( x ) % 8 ? 2.5 : -2.5 ) ), nullptr );

    // Parts on the other side of the board, right behind the lanes: nothing to go round
    for( double x = FIRST + 2; x < LAST; x += 4 )
        pad( at( x, ROAD_Y + 0.1 ), nullptr, B_Cu );

    const GIVEN_ROAD       road{ nets, { { F_Cu, SHAPE_LINE_CHAIN( { at( 8, ROAD_Y ), at( 42, ROAD_Y ) } ) } } };
    TOPO_MESH              mesh( board );
    std::vector<TOPO_PLAN> plans = RouteSketch( mesh, links, CLEARANCE, VIA, {}, {}, { road } );
    std::vector<double>    across;

    for( int i = 0; i < NETS; ++i )
    {
        BOOST_REQUIRE( plans[i].found );
        BOOST_CHECK( plans[i].vias.empty() && plans[i].changes.empty() );

        double low = std::numeric_limits<double>::max(), high = 0;

        for( const VECTOR2D& p : lineOf( mesh, plans[i], links[i] ) )
        {
            if( p.x < pcbIUScale.mmToIU( FIRST ) || p.x > pcbIUScale.mmToIU( LAST ) )
                continue;

            low = std::min( low, p.y );
            high = std::max( high, p.y );
        }

        BOOST_CHECK_LE( high - low, pcbIUScale.mmToIU( 0.01 ) );
        across.push_back( ( low + high ) / 2 );
    }

    for( int i = 1; i < NETS; ++i )
        BOOST_CHECK_GE( across[i] - across[i - 1], LanePitch( WIDTH, CLEARANCE, VIA ) - pcbIUScale.mmToIU( 0.01 ) );
}




// A pad inside the corner of a road stands clear of the lanes.  All its nets go round the outside of it: the way behind
// the pad is shorter, but the net that took it would leave the others
BOOST_AUTO_TEST_CASE( NetsOfARoadPassAPadOnTheSameSide )
{
    const int       NETS = 3;
    const int       WIDTH = pcbIUScale.mmToIU( 0.2 );
    const int       CLEARANCE = pcbIUScale.mmToIU( 0.15 );
    const int       VIA = pcbIUScale.mmToIU( 0.5 );
    const VECTOR2D  CORNER( 30, 20 );
    const VECTOR2D  PAD( 28, 21.6 );

    auto at = []( double aX, double aY )
    {
        return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
    };

    BOARD      board;
    PCB_SHAPE* outline = new PCB_SHAPE( &board, SHAPE_T::RECTANGLE );
    outline->SetLayer( Edge_Cuts );
    outline->SetStart( at( 0, 0 ) );
    outline->SetEnd( at( 50, 50 ) );
    board.Add( outline );

    FOOTPRINT* fp = new FOOTPRINT( &board );
    board.Add( fp );

    auto pad = [&]( const VECTOR2I& aAt, const VECTOR2I& aSize, NETINFO_ITEM* aNet )
    {
        ::PAD* p = new ::PAD( fp );
        p->SetNumber( wxString::Format( wxS( "%d" ), int( fp->Pads().size() ) + 1 ) );
        p->SetAttribute( PAD_ATTRIB::SMD );
        p->SetShape( PADSTACK::ALL_LAYERS, PAD_SHAPE::RECTANGLE );
        p->SetLayerSet( LSET( { F_Cu } ) );
        p->SetSize( PADSTACK::ALL_LAYERS, aSize );

        if( aNet )
            p->SetNet( aNet );

        p->SetPosition( aAt );
        fp->Add( p );
    };

    std::vector<BUNDLE> links;
    std::vector<int>    nets;

    for( int i = 0; i < NETS; ++i )
    {
        NETINFO_ITEM* net = new NETINFO_ITEM( &board, wxString::Format( wxS( "N%d" ), i + 1 ), i + 1 );
        board.Add( net );

        const VECTOR2I from = at( 4, 18 + 2 * i ), to = at( 33 - 2 * i, 46 );
        pad( from, at( 0.5, 0.5 ), net );
        pad( to, at( 0.5, 0.5 ), net );
        links.push_back( { { net->GetNetCode() }, { from }, { to }, { WIDTH } } );
        nets.push_back( net->GetNetCode() );
    }

    pad( at( PAD.x, PAD.y ), at( 2, 1 ), nullptr );

    const GIVEN_ROAD across{ nets, { { F_Cu, SHAPE_LINE_CHAIN( { at( 8, CORNER.y ), at( CORNER.x, CORNER.y ) } ) } } };
    const GIVEN_ROAD down{ nets, { { F_Cu, SHAPE_LINE_CHAIN( { at( CORNER.x, CORNER.y ), at( CORNER.x, 42 ) } ) } } };

    TOPO_MESH                    mesh( board );
    const std::vector<TOPO_PLAN> plans = RouteSketch( mesh, links, CLEARANCE, VIA, {}, {}, { across, down } );

    for( int i = 0; i < NETS; ++i )
    {
        BOOST_REQUIRE( plans[i].found );

        double beside = 0; // how far down the net is where it passes the middle of the pad

        const std::vector<VECTOR2D> line = lineOf( mesh, plans[i], links[i] );

        for( size_t k = 1; k < line.size(); ++k )
        {
            const double x = pcbIUScale.mmToIU( PAD.x );

            if( ( line[k - 1].x - x ) * ( line[k].x - x ) <= 0 && line[k - 1].x != line[k].x )
                beside = line[k - 1].y + ( line[k].y - line[k - 1].y ) * ( x - line[k - 1].x ) / ( line[k].x - line[k - 1].x );
        }

        BOOST_CHECK_MESSAGE( beside > 0 && beside < pcbIUScale.mmToIU( PAD.y ), "N" << i + 1 << " at " << beside / 1e6 );
    }
}


// The nets of a pin row leave as one and part where their roads do.  Each keeps to its own road from there, though the
// one they followed goes the other way and straight on would be shorter
BOOST_AUTO_TEST_CASE( NetsOfAPinRowKeepTheirRoadsWhereThosePart )
{
    const int    WIDTH = pcbIUScale.mmToIU( 0.2 );
    const int    CLEARANCE = pcbIUScale.mmToIU( 0.15 );
    const int    VIA = pcbIUScale.mmToIU( 0.5 );
    const double PIN_Y = 4, START_Y = 8, PART_Y = 24, MIDDLE_Y = 40, END_Y = 50, TARGET_Y = 56;
    const double TRUNK_X = 25, SIDE = 18, BACK = 4;
    const int    EACH = 2; // nets of each branch
    const double CLEAR = 4; // of where the roads begin, part and end

    auto at = []( double aX, double aY )
    {
        return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
    };

    BOARD      board;
    PCB_SHAPE* outline = new PCB_SHAPE( &board, SHAPE_T::RECTANGLE );
    outline->SetLayer( Edge_Cuts );
    outline->SetStart( at( 0, 0 ) );
    outline->SetEnd( at( 50, 60 ) );
    board.Add( outline );

    FOOTPRINT* fp = new FOOTPRINT( &board );
    board.Add( fp );

    std::vector<BUNDLE>     links;
    std::vector<size_t>     row;
    std::vector<int>        nets;
    std::vector<GIVEN_ROAD> roads;

    for( int side : { -1, 1 } )
    {
        const double x = TRUNK_X + side * SIDE;
        GIVEN_ROAD   branch;

        for( int i = 0; i < EACH; ++i )
        {
            const int     code = int( links.size() ) + 1;
            NETINFO_ITEM* net = new NETINFO_ITEM( &board, wxString::Format( wxS( "N%d" ), code ), code );
            board.Add( net );

            const VECTOR2I pin = at( TRUNK_X - EACH - 0.5 + code, PIN_Y ), target = at( TRUNK_X + side * BACK - 0.5 + i, TARGET_Y );

            for( const VECTOR2I& pos : { pin, target } )
            {
                ::PAD* pad = new ::PAD( fp );
                pad->SetNumber( wxString::Format( wxS( "%d" ), int( fp->Pads().size() ) + 1 ) );
                pad->SetAttribute( PAD_ATTRIB::SMD );
                pad->SetLayerSet( LSET( { F_Cu } ) );
                pad->SetSize( PADSTACK::ALL_LAYERS, at( 0.5, 0.5 ) );
                pad->SetNet( net );
                pad->SetPosition( pos );
                fp->Add( pad );
            }

            row.push_back( links.size() );
            links.push_back( { { code }, { pin }, { target }, { WIDTH } } );
            nets.push_back( code );
            branch.nets.push_back( code );
        }

        branch.legs.push_back( { F_Cu, SHAPE_LINE_CHAIN( { at( TRUNK_X, PART_Y ), at( x, PART_Y ), at( x, END_Y ),
                                                                 at( TRUNK_X + side * BACK, END_Y ) } ) } );
        roads.push_back( branch );
    }

    roads.push_back( { nets, { { F_Cu, SHAPE_LINE_CHAIN( { at( TRUNK_X, START_Y ), at( TRUNK_X, PART_Y ) } ) } } } );

    TOPO_MESH                    mesh( board );
    const std::vector<TOPO_PLAN> plans = RouteSketch( mesh, links, CLEARANCE, VIA, {}, { row }, roads );

    for( size_t k = 0; k < links.size(); ++k )
    {
        BOOST_REQUIRE_MESSAGE( plans[k].found, "N" << k + 1 );

        const std::vector<VECTOR2D> line = lineOf( mesh, plans[k], links[k] );
        const double                middle = pcbIUScale.mmToIU( MIDDLE_Y );
        const double                road = pcbIUScale.mmToIU( TRUNK_X + ( k < size_t( EACH ) ? -SIDE : SIDE ) );

        for( size_t i = 1; i < line.size(); ++i )
        {
            if( ( line[i - 1].y < middle ) == ( line[i].y < middle ) )
                continue;

            const double x = line[i - 1].x + ( line[i].x - line[i - 1].x ) * ( middle - line[i - 1].y ) / ( line[i].y - line[i - 1].y );
            BOOST_CHECK_MESSAGE( std::abs( x - road ) < pcbIUScale.mmToIU( 1 ), "N" << k + 1 << " at " << x / 1e6 );
        }

        // In its lane all along the trunk and the branch
        for( size_t i = 0; i < plans[k].steps.size(); ++i )
        {
            const TOPO_PLAN::STEP& step = plans[k].steps[i];
            const double           y = line[i + 1].y;
            auto                   within = [&]( double aFrom, double aTo ) { return y > pcbIUScale.mmToIU( aFrom + CLEAR ) && y < pcbIUScale.mmToIU( aTo - CLEAR ); };

            BOOST_CHECK_MESSAGE( step.layer == 0, "N" << k + 1 << " changes layer" );

            if( within( START_Y, PART_Y ) || within( PART_Y, END_Y ) )
                BOOST_CHECK_MESSAGE( step.lane, "N" << k + 1 << " out of its lane at " << line[i + 1] / 1e6 );
        }
    }
}


// A long pad reaches across the gap between two others, and the lane of a net passes clear of its end.  The body closes
// only the part of the gap it covers
BOOST_AUTO_TEST_CASE( LanePassesBesideABodyAcrossAGap )
{
    const int    WIDTH = pcbIUScale.mmToIU( 0.2 );
    const int    CLEARANCE = pcbIUScale.mmToIU( 0.15 );
    const int    VIA = pcbIUScale.mmToIU( 0.5 );
    const double ROAD_Y = 21.5, FIRST_X = 16, LAST_X = 32; // the pad lies above the road between these

    auto at = []( double aX, double aY )
    {
        return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
    };

    BOARD      board;
    PCB_SHAPE* outline = new PCB_SHAPE( &board, SHAPE_T::RECTANGLE );
    outline->SetLayer( Edge_Cuts );
    outline->SetStart( at( 0, 0 ) );
    outline->SetEnd( at( 50, 40 ) );
    board.Add( outline );

    NETINFO_ITEM* net = new NETINFO_ITEM( &board, wxS( "N1" ), 1 );
    board.Add( net );

    FOOTPRINT* fp = new FOOTPRINT( &board );
    board.Add( fp );

    auto pad = [&]( const VECTOR2I& aAt, const VECTOR2I& aSize, NETINFO_ITEM* aNet )
    {
        ::PAD* p = new ::PAD( fp );
        p->SetNumber( wxString::Format( wxS( "%d" ), int( fp->Pads().size() ) + 1 ) );
        p->SetAttribute( PAD_ATTRIB::SMD );
        p->SetShape( PADSTACK::ALL_LAYERS, PAD_SHAPE::RECTANGLE );
        p->SetLayerSet( LSET( { F_Cu } ) );
        p->SetSize( PADSTACK::ALL_LAYERS, aSize );

        if( aNet )
            p->SetNet( aNet );

        p->SetPosition( aAt );
        fp->Add( p );
    };

    const VECTOR2I from = at( 4, ROAD_Y ), to = at( 46, ROAD_Y );
    pad( from, at( 0.5, 0.5 ), net );
    pad( to, at( 0.5, 0.5 ), net );
    pad( at( ( FIRST_X + LAST_X ) / 2, 20 ), at( LAST_X - FIRST_X, 1 ), nullptr );

    for( double x : { 18, 20, 22, 26, 28, 30 } )
    {
        pad( at( x, 18 ), at( 0.5, 0.5 ), nullptr );
        pad( at( x, 23 ), at( 0.5, 0.5 ), nullptr );
    }

    const std::vector<BUNDLE> links{ { { 1 }, { from }, { to }, { WIDTH } } };
    const GIVEN_ROAD          road{ { 1 }, { { F_Cu, SHAPE_LINE_CHAIN( { at( 7, ROAD_Y ), at( 43, ROAD_Y ) } ) } } };
    TOPO_MESH                 mesh( board );

    // There is such a gap
    int across = 0;

    for( int e = 0; e < int( mesh.Edges().size() ); ++e )
        across += SEG( mesh.Nodes()[mesh.Edges()[e].a].pos, mesh.Nodes()[mesh.Edges()[e].b].pos ).Intersect( SEG( from, to ) )
                  && mesh.Blocked( e, 0, { 1 } );

    BOOST_REQUIRE( across > 0 );

    const std::vector<TOPO_PLAN> plans = RouteSketch( mesh, links, CLEARANCE, VIA, {}, {}, { road } );
    BOOST_REQUIRE( plans[0].found );

    for( const TOPO_PLAN::STEP& step : plans[0].steps )
    {
        const VECTOR2D point = StepPoint( mesh, step );

        BOOST_CHECK( step.layer == 0 );

        if( point.x > pcbIUScale.mmToIU( FIRST_X ) && point.x < pcbIUScale.mmToIU( LAST_X ) )
            BOOST_CHECK_MESSAGE( std::abs( point.y - pcbIUScale.mmToIU( ROAD_Y ) ) < pcbIUScale.mmToIU( 1 ), "at " << point / 1e6 );
    }
}


// A road on the front runs over a pad on the back that has a via in its middle.  The via leaves the lane its room
BOOST_AUTO_TEST_CASE( LaneRunsOverAPadOnTheBackWithAViaInIt )
{
    const int    WIDTH = pcbIUScale.mmToIU( 0.2 );
    const int    CLEARANCE = pcbIUScale.mmToIU( 0.15 );
    const int    VIA = pcbIUScale.mmToIU( 0.5 );
    const double ROAD_Y = 20, VIA_Y = 21, PAD_HEIGHT = 3; // the pad reaches over the road

    auto at = []( double aX, double aY )
    {
        return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
    };

    BOARD      board;
    PCB_SHAPE* outline = new PCB_SHAPE( &board, SHAPE_T::RECTANGLE );
    outline->SetLayer( Edge_Cuts );
    outline->SetStart( at( 0, 0 ) );
    outline->SetEnd( at( 50, 40 ) );
    board.Add( outline );

    NETINFO_ITEM* nets[2];

    for( int n : { 0, 1 } )
    {
        nets[n] = new NETINFO_ITEM( &board, wxString::Format( wxS( "N%d" ), n + 1 ), n + 1 );
        board.Add( nets[n] );
    }

    FOOTPRINT* fp = new FOOTPRINT( &board );
    board.Add( fp );

    auto pad = [&]( const VECTOR2I& aAt, const VECTOR2I& aSize, NETINFO_ITEM* aNet, PCB_LAYER_ID aLayer )
    {
        ::PAD* p = new ::PAD( fp );
        p->SetNumber( wxString::Format( wxS( "%d" ), int( fp->Pads().size() ) + 1 ) );
        p->SetAttribute( PAD_ATTRIB::SMD );
        p->SetShape( PADSTACK::ALL_LAYERS, PAD_SHAPE::RECTANGLE );
        p->SetLayerSet( LSET( { aLayer } ) );
        p->SetSize( PADSTACK::ALL_LAYERS, aSize );
        p->SetNet( aNet );
        p->SetPosition( aAt );
        fp->Add( p );
    };

    const VECTOR2I from = at( 4, ROAD_Y ), to = at( 46, ROAD_Y ), middle = at( 25, VIA_Y );
    pad( from, at( 0.5, 0.5 ), nets[0], F_Cu );
    pad( to, at( 0.5, 0.5 ), nets[0], F_Cu );
    pad( middle, at( 1, PAD_HEIGHT ), nets[1], B_Cu );

    PCB_VIA* via = new PCB_VIA( &board );
    via->SetPosition( middle );
    via->SetWidth( PADSTACK::ALL_LAYERS, VIA );
    via->SetDrill( VIA / 2 );
    via->SetNet( nets[1] );
    board.Add( via );

    const std::vector<BUNDLE> links{ { { 1 }, { from }, { to }, { WIDTH } } };
    const GIVEN_ROAD          road{ { 1 }, { { F_Cu, SHAPE_LINE_CHAIN( { at( 7, ROAD_Y ), at( 43, ROAD_Y ) } ) } } };
    TOPO_MESH                 mesh( board );

    const std::vector<TOPO_PLAN> plans = RouteSketch( mesh, links, CLEARANCE, VIA, {}, {}, { road } );
    BOOST_REQUIRE( plans[0].found );

    bool over = false;

    for( const TOPO_PLAN::STEP& step : plans[0].steps )
    {
        const VECTOR2D  point = StepPoint( mesh, step );
        const TOPO_EDGE edge = mesh.Edges()[step.edge];

        BOOST_CHECK( step.layer == 0 );

        if( mesh.Nodes()[edge.a].pos != middle && mesh.Nodes()[edge.b].pos != middle )
            continue;

        over = true;
        BOOST_CHECK_MESSAGE( std::abs( point.y - from.y ) < WIDTH + CLEARANCE, "at " << point / 1e6 );
    }

    BOOST_CHECK( over );
}


// A road through an empty part of the board, with a corner in it: no pad beside it tells the drawing where it runs,
// and the net is drawn along it all the same
BOOST_AUTO_TEST_CASE( LaneIsDrawnWhereItRunsWithNothingBesideIt )
{
    const int WIDTH = pcbIUScale.mmToIU( 0.2 );
    const int CLEARANCE = pcbIUScale.mmToIU( 0.15 );
    const int VIA = pcbIUScale.mmToIU( 0.5 );
    const int OFF = pcbIUScale.mmToIU( 0.01 );

    auto at = []( double aX, double aY )
    {
        return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
    };

    BOARD      board;
    PCB_SHAPE* outline = new PCB_SHAPE( &board, SHAPE_T::RECTANGLE );
    outline->SetLayer( Edge_Cuts );
    outline->SetStart( at( 0, 0 ) );
    outline->SetEnd( at( 50, 40 ) );
    board.Add( outline );

    NETINFO_ITEM* net = new NETINFO_ITEM( &board, wxS( "N1" ), 1 );
    board.Add( net );

    FOOTPRINT* fp = new FOOTPRINT( &board );
    board.Add( fp );

    const VECTOR2I from = at( 10, 22 ), to = at( 42, 14 ); // straight on from the road

    for( const VECTOR2I& pos : { from, to } )
    {
        ::PAD* p = new ::PAD( fp );
        p->SetAttribute( PAD_ATTRIB::SMD );
        p->SetShape( PADSTACK::ALL_LAYERS, PAD_SHAPE::RECTANGLE );
        p->SetLayerSet( LSET( { F_Cu } ) );
        p->SetSize( PADSTACK::ALL_LAYERS, at( 0.5, 0.5 ) );
        p->SetNet( net );
        p->SetPosition( pos );
        fp->Add( p );
    }

    const std::vector<VECTOR2I> line{ at( 13, 25 ), at( 31, 25 ), at( 40, 16 ) };
    const std::vector<BUNDLE>   links{ { { 1 }, { from }, { to }, { WIDTH } } };
    TOPO_MESH                   mesh( board );

    const GIVEN_ROAD              road{ { 1 }, { { F_Cu, SHAPE_LINE_CHAIN( line ) } } };
    const std::vector<TOPO_PLAN>  plans = RouteSketch( mesh, links, CLEARANCE, VIA, {}, {}, { road } );
    const std::vector<DRAWN_LINK> drawn = DrawPlan( mesh, links, plans, CLEARANCE, VIA );

    BOOST_REQUIRE( drawn[0].drawn );

    for( const VECTOR2I& point : { at( 17, 25 ), at( 24, 25 ), line[1], at( 35, 21 ) } )
    {
        int off = std::numeric_limits<int>::max();

        for( const DRAWN_LINK::RUN& run : drawn[0].runs )
        {
            for( size_t i = 0; i + 1 < run.points.size(); ++i )
                off = std::min( off, SEG( run.points[i], run.points[i + 1] ).Distance( point ) );
        }

        BOOST_CHECK_MESSAGE( off < OFF, off / 1e6 << " mm off at " << point / 1e6 );
    }
}


// A row of pins beside the corner of a road: each net runs on a diagonal to where that meets its lane, all of them side
// by side.  Square to the road instead, each would run sideways to the corner first
BOOST_AUTO_TEST_CASE( NetsOfAPinRowJoinTheirRoadOnADiagonal )
{
    const int    NETS = 7;
    const int    WIDTH = pcbIUScale.mmToIU( 0.2 );
    const int    CLEARANCE = pcbIUScale.mmToIU( 0.15 );
    const int    VIA = pcbIUScale.mmToIU( 0.5 );
    const int    SIDEWAYS = pcbIUScale.mmToIU( 0.5 ); // less is no more than a corner

    auto at = []( double aX, double aY )
    {
        return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
    };

    const std::vector<VECTOR2I> PINS{ at( 12.43, 15.08 ), at( 12.151, 17.487 ), at( 14.34, 17.4 ), at( 15.36, 17.4 ),
                                      at( 16.63, 17.4 ),  at( 17.9, 17.4 ),  at( 19.17, 17.4 ) };

    BOARD      board;
    PCB_SHAPE* outline = new PCB_SHAPE( &board, SHAPE_T::RECTANGLE );
    outline->SetLayer( Edge_Cuts );
    outline->SetStart( at( 0, 0 ) );
    outline->SetEnd( at( 40, 50 ) );
    board.Add( outline );

    FOOTPRINT* fp = new FOOTPRINT( &board );
    board.Add( fp );

    std::vector<BUNDLE> links;
    std::vector<int>    codes;

    for( int i = 0; i < NETS; ++i )
    {
        NETINFO_ITEM* net = new NETINFO_ITEM( &board, wxString::Format( wxS( "N%d" ), i + 1 ), i + 1 );
        board.Add( net );

        const VECTOR2I from = PINS[i], to = at( 7 + i, 46 );

        for( const VECTOR2I& pos : { from, to } )
        {
            PAD* p = new PAD( fp );
            p->SetAttribute( PAD_ATTRIB::SMD );
            p->SetLayerSet( LSET( { F_Cu } ) );
            p->SetSize( PADSTACK::ALL_LAYERS, at( 0.5, 0.5 ) );
            p->SetNet( net );
            p->SetPosition( pos );
            fp->Add( p );
        }

        links.push_back( { { net->GetNetCode() }, { from }, { to }, { WIDTH } } );
        codes.push_back( net->GetNetCode() );
    }

    // Other parts to both sides of the road, as on any board
    for( double y = 24; y <= 44; y += 4 )
    {
        for( double x : { 4.0, 15.0, 20.0 } )
        {
            PAD* p = new PAD( fp );
            p->SetAttribute( PAD_ATTRIB::SMD );
            p->SetLayerSet( LSET( { F_Cu } ) );
            p->SetSize( PADSTACK::ALL_LAYERS, at( 0.5, 0.5 ) );
            p->SetPosition( at( x, y ) );
            fp->Add( p );
        }
    }

    const GIVEN_ROAD road{ codes, { { F_Cu, SHAPE_LINE_CHAIN( { at( 13.9955, 15.9959 ), at( 9.9939, 19.9975 ), at( 9.9939, 43 ) } ) } } };
    TOPO_MESH        mesh( board );

    const std::vector<TOPO_PLAN>  plans = RouteSketch( mesh, links, CLEARANCE, VIA, {}, { { 1, 2, 3, 4, 5, 6 } }, { road } );
    const std::vector<DRAWN_LINK> drawn = DrawPlan( mesh, links, plans, CLEARANCE, VIA );

    // The first one is no pin of the row
    for( int i = 1; i < NETS; ++i )
    {
        BOOST_REQUIRE( drawn[i].drawn );

        for( const DRAWN_LINK::RUN& run : drawn[i].runs )
        {
            for( size_t k = 0; k + 1 < run.points.size(); ++k )
            {
                const VECTOR2I way = run.points[k + 1] - run.points[k];

                BOOST_CHECK_MESSAGE( way.y != 0 || std::abs( way.x ) < SIDEWAYS,
                                     "N" << i + 1 << " goes " << way.x / 1e6 << " mm sideways at " << run.points[k] / 1e6 );
            }
        }
    }
}


// Two roads that meet end to end, one of them drawn towards the other: the nets that go on from one to the other stay
// in their lanes round the corner
BOOST_AUTO_TEST_CASE( LanesRunOnWhereTwoRoadsMeet )
{
    const int    NETS = 3;
    const int    WIDTH = pcbIUScale.mmToIU( 0.2 );
    const int    CLEARANCE = pcbIUScale.mmToIU( 0.15 );
    const int    VIA = pcbIUScale.mmToIU( 0.5 );
    const double NEAR = pcbIUScale.mmToIU( 5 ); // round the corner

    auto at = []( double aX, double aY )
    {
        return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
    };

    BOARD      board;
    PCB_SHAPE* outline = new PCB_SHAPE( &board, SHAPE_T::RECTANGLE );
    outline->SetLayer( Edge_Cuts );
    outline->SetStart( at( 0, 0 ) );
    outline->SetEnd( at( 50, 40 ) );
    board.Add( outline );

    FOOTPRINT* fp = new FOOTPRINT( &board );
    board.Add( fp );

    auto pad = [&]( const VECTOR2I& aAt, NETINFO_ITEM* aNet )
    {
        PAD* p = new PAD( fp );
        p->SetAttribute( PAD_ATTRIB::SMD );
        p->SetLayerSet( LSET( { F_Cu } ) );
        p->SetSize( PADSTACK::ALL_LAYERS, at( 0.5, 0.5 ) );

        if( aNet )
            p->SetNet( aNet );

        p->SetPosition( aAt );
        fp->Add( p );
    };

    std::vector<BUNDLE> links;
    std::vector<int>    nets;

    for( int i = 0; i < NETS; ++i )
    {
        NETINFO_ITEM* net = new NETINFO_ITEM( &board, wxString::Format( wxS( "N%d" ), i + 1 ), i + 1 );
        board.Add( net );

        const VECTOR2I from = at( 4, 8 + 2 * i ), to = at( 38 - 2 * i, 37 );
        pad( from, net );
        pad( to, net );
        links.push_back( { { net->GetNetCode() }, { from }, { to }, { WIDTH } } );
        nets.push_back( net->GetNetCode() );
    }

    // Parts along both roads, inside and outside of the corner
    for( const VECTOR2I& pos : { at( 22, 7 ), at( 26, 7 ), at( 30, 7 ), at( 34, 7 ), at( 39, 10 ), at( 39, 14 ), at( 39, 18 ),
                                 at( 22, 13 ), at( 26, 13 ), at( 30, 13 ), at( 33, 13 ), at( 33, 17 ), at( 33, 21 ) } )
        pad( pos, nullptr );

    const VECTOR2I               corner = at( 36, 10 );
    const GIVEN_ROAD             one{ nets, { { F_Cu, SHAPE_LINE_CHAIN( { at( 8, 10 ), corner } ) } } };
    const GIVEN_ROAD             two{ nets, { { F_Cu, SHAPE_LINE_CHAIN( { at( 36, 33 ), corner } ) } } };
    TOPO_MESH                    mesh( board );
    const std::vector<TOPO_PLAN> plans = RouteSketch( mesh, links, CLEARANCE, VIA, {}, {}, { one, two } );

    for( int i = 0; i < NETS; ++i )
    {
        BOOST_REQUIRE( plans[i].found );

        int steps = 0;

        for( const TOPO_PLAN::STEP& s : plans[i].steps )
        {
            const TOPO_EDGE& e = mesh.Edges()[s.edge];
            const VECTOR2I   mid = ( mesh.Nodes()[e.a].pos + mesh.Nodes()[e.b].pos ) / 2;

            if( ( mid - corner ).EuclideanNorm() > NEAR )
                continue;

            ++steps;
            BOOST_CHECK_MESSAGE( s.lane, "net " << i + 1 << " is in no lane at " << mid / 1e6 );
        }

        BOOST_CHECK_GT( steps, 2 );
    }
}




// Pads that stand just clear of the lanes of a road, first on one side and then on the other, so that every gap between
// two of them runs askew: the lanes go straight on between them
BOOST_AUTO_TEST_CASE( LanesOfARoadPassPadsThatLeaveThemRoom )
{
    const int    NETS = 3;
    const int    WIDTH = pcbIUScale.mmToIU( 0.2 );
    const int    CLEARANCE = pcbIUScale.mmToIU( 0.15 );
    const int    VIA = pcbIUScale.mmToIU( 0.5 );
    const double ROAD_Y = 20.0;
    const double PITCH = 0.5;                    // of the lanes, for these sizes
    const double PAD_X = 2.1, PAD_Y = 1.4;
    const double SPARE = 0.05;                   // beyond what the track and its clearance need
    const double ASIDE = PITCH + 0.1 + 0.15 + SPARE + PAD_Y / 2;
    const double FIRST = 14.0, LAST = 36.0, STEP = 3.0;

    auto at = []( double aX, double aY )
    {
        return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
    };

    BOOST_REQUIRE_EQUAL( LanePitch( WIDTH, CLEARANCE, VIA ), pcbIUScale.mmToIU( PITCH ) );

    BOARD      board;
    PCB_SHAPE* outline = new PCB_SHAPE( &board, SHAPE_T::RECTANGLE );
    outline->SetLayer( Edge_Cuts );
    outline->SetStart( at( 0, 0 ) );
    outline->SetEnd( at( 50, 40 ) );
    board.Add( outline );

    FOOTPRINT* fp = new FOOTPRINT( &board );
    board.Add( fp );

    auto pad = [&]( const VECTOR2I& aAt, const VECTOR2I& aSize, NETINFO_ITEM* aNet )
    {
        PAD* p = new PAD( fp );
        p->SetNumber( wxString::Format( wxS( "%d" ), int( fp->Pads().size() ) + 1 ) );
        p->SetAttribute( PAD_ATTRIB::SMD );
        p->SetLayerSet( LSET( { F_Cu } ) );
        p->SetShape( PADSTACK::ALL_LAYERS, PAD_SHAPE::RECTANGLE );
        p->SetSize( PADSTACK::ALL_LAYERS, aSize );

        if( aNet )
            p->SetNet( aNet );

        p->SetPosition( aAt );
        fp->Add( p );
    };

    std::vector<BUNDLE> links;
    std::vector<int>    nets;

    for( int i = 0; i < NETS; ++i )
    {
        NETINFO_ITEM* net = new NETINFO_ITEM( &board, wxString::Format( wxS( "N%d" ), i + 1 ), i + 1 );
        board.Add( net );

        const VECTOR2I from = at( 4, 18 + 2 * i ), to = at( 46, 18 + 2 * i );
        pad( from, at( 0.5, 0.5 ), net );
        pad( to, at( 0.5, 0.5 ), net );
        links.push_back( { { net->GetNetCode() }, { from }, { to }, { WIDTH } } );
        nets.push_back( net->GetNetCode() );
    }

    int side = 1;

    for( double x = FIRST; x <= LAST; x += STEP, side = -side )
        pad( at( x, ROAD_Y + side * ASIDE ), at( PAD_X, PAD_Y ), nullptr );

    const GIVEN_ROAD       road{ nets, { { F_Cu, SHAPE_LINE_CHAIN( { at( 8, ROAD_Y ), at( 42, ROAD_Y ) } ) } } };
    TOPO_MESH              mesh( board );
    std::vector<TOPO_PLAN> plans = RouteSketch( mesh, links, CLEARANCE, VIA, {}, {}, { road } );

    for( int i = 0; i < NETS; ++i )
    {
        BOOST_REQUIRE( plans[i].found );
        BOOST_CHECK( plans[i].vias.empty() && plans[i].changes.empty() );

        const double lane = pcbIUScale.mmToIU( ROAD_Y + ( i - 1 ) * PITCH );

        for( const VECTOR2D& p : lineOf( mesh, plans[i], links[i] ) )
        {
            if( p.x > pcbIUScale.mmToIU( FIRST ) && p.x < pcbIUScale.mmToIU( LAST ) )
                BOOST_CHECK_SMALL( p.y - lane, double( pcbIUScale.mmToIU( 0.01 ) ) );
        }
    }
}


// Something lies right across a road: its nets go round that, and keep to their lanes before and after it
BOOST_AUTO_TEST_CASE( NetsOfARoadLeaveItOnlyWhereItIsShut )
{
    const int    NETS = 3;
    const int    WIDTH = pcbIUScale.mmToIU( 0.2 );
    const int    CLEARANCE = pcbIUScale.mmToIU( 0.15 );
    const int    VIA = pcbIUScale.mmToIU( 0.5 );
    const double ROAD_Y = 20.0;
    const double WALL_X = 32.0;      // the pads across the road, on both layers, with no room between them
    const double WALL_ASIDE = 3.0, WALL_STEP = 0.6;
    const double FIRST = 12.0, LAST = 22.0; // where the lanes are looked at, clear of the way round
    const double PIN_ASIDE = 6.0;    // the shortest way between the pins is beside the road

    auto at = []( double aX, double aY )
    {
        return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
    };

    BOARD      board;
    PCB_SHAPE* outline = new PCB_SHAPE( &board, SHAPE_T::RECTANGLE );
    outline->SetLayer( Edge_Cuts );
    outline->SetStart( at( 0, 0 ) );
    outline->SetEnd( at( 50, 40 ) );
    board.Add( outline );

    FOOTPRINT* fp = new FOOTPRINT( &board );
    board.Add( fp );

    auto pad = [&]( const VECTOR2I& aAt, const VECTOR2I& aSize, NETINFO_ITEM* aNet, const LSET& aLayers )
    {
        PAD* p = new PAD( fp );
        p->SetNumber( wxString::Format( wxS( "%d" ), int( fp->Pads().size() ) + 1 ) );
        p->SetAttribute( PAD_ATTRIB::SMD );
        p->SetLayerSet( aLayers );
        p->SetShape( PADSTACK::ALL_LAYERS, PAD_SHAPE::RECTANGLE );
        p->SetSize( PADSTACK::ALL_LAYERS, aSize );

        if( aNet )
            p->SetNet( aNet );

        p->SetPosition( aAt );
        fp->Add( p );
    };

    std::vector<BUNDLE> links;
    std::vector<int>    nets;

    for( int i = 0; i < NETS; ++i )
    {
        NETINFO_ITEM* net = new NETINFO_ITEM( &board, wxString::Format( wxS( "N%d" ), i + 1 ), i + 1 );
        board.Add( net );

        const VECTOR2I from = at( 4, ROAD_Y + PIN_ASIDE + 2 * i ), to = at( 46, ROAD_Y + PIN_ASIDE + 2 * i );
        pad( from, at( 0.5, 0.5 ), net, LSET( { F_Cu } ) );
        pad( to, at( 0.5, 0.5 ), net, LSET( { F_Cu } ) );
        links.push_back( { { net->GetNetCode() }, { from }, { to }, { WIDTH } } );
        nets.push_back( net->GetNetCode() );
    }

    for( double aside = -WALL_ASIDE; aside < WALL_ASIDE; aside += WALL_STEP )
        pad( at( WALL_X, ROAD_Y + aside ), at( 0.5, 0.5 ), nullptr, LSET( { F_Cu, B_Cu } ) );

    // Parts beside the road and farther out, with room for all nets between them
    for( double x = 10; x < 42; x += 2 )
    {
        for( double aside : { -9.0, -5.0, 2.7, 5.0, 9.0 } )
            pad( at( x, ROAD_Y + aside ), at( 0.5, 0.5 ), nullptr, LSET( { F_Cu, B_Cu } ) );
    }

    const GIVEN_ROAD       road{ nets, { { F_Cu, SHAPE_LINE_CHAIN( { at( 8, ROAD_Y ), at( 42, ROAD_Y ) } ) } } };
    TOPO_MESH              mesh( board );
    std::vector<TOPO_PLAN> plans = RouteSketch( mesh, links, CLEARANCE, VIA, {}, {}, { road } );

    for( int i = 0; i < NETS; ++i )
    {
        BOOST_REQUIRE( plans[i].found );

        for( const VECTOR2D& p : lineOf( mesh, plans[i], links[i] ) )
        {
            if( p.x > pcbIUScale.mmToIU( FIRST ) && p.x < pcbIUScale.mmToIU( LAST ) )
                BOOST_CHECK_LE( std::abs( p.y - pcbIUScale.mmToIU( ROAD_Y ) ), road.Reach( WIDTH, CLEARANCE ) );
        }
    }
}


// A net gets off its road before a gap that has room for the others alone.  Each of those has a lane of its own and looks
// for its own room there, not for that of the whole bus: they stay in their lanes instead of going round
BOOST_AUTO_TEST_CASE( NetsOfARoadPassAGapThatIsTooNarrowForAllOfThem )
{
    const int    NETS = 3;
    const int    WIDTH = pcbIUScale.mmToIU( 0.2 );
    const int    CLEARANCE = pcbIUScale.mmToIU( 0.15 );
    const int    VIA = pcbIUScale.mmToIU( 0.5 );
    const double ROAD_Y = 20.0;
    const double WALL_X = 32.0, WALL_END = 8.0, WALL_STEP = 0.6;
    const double PAD_SIZE = 0.5;
    const double SPARE = 0.05;       // room left over beside the outer tracks in the gap
    const double FIRST = 26.0, LAST = 38.0; // where the lanes are looked at

    auto at = []( double aX, double aY )
    {
        return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
    };

    BOARD      board;
    PCB_SHAPE* outline = new PCB_SHAPE( &board, SHAPE_T::RECTANGLE );
    outline->SetLayer( Edge_Cuts );
    outline->SetStart( at( 0, 0 ) );
    outline->SetEnd( at( 50, 40 ) );
    board.Add( outline );

    FOOTPRINT* fp = new FOOTPRINT( &board );
    board.Add( fp );

    auto pad = [&]( const VECTOR2I& aAt, NETINFO_ITEM* aNet, const LSET& aLayers )
    {
        PAD* p = new PAD( fp );
        p->SetNumber( wxString::Format( wxS( "%d" ), int( fp->Pads().size() ) + 1 ) );
        p->SetAttribute( PAD_ATTRIB::SMD );
        p->SetLayerSet( aLayers );
        p->SetShape( PADSTACK::ALL_LAYERS, PAD_SHAPE::RECTANGLE );
        p->SetSize( PADSTACK::ALL_LAYERS, at( PAD_SIZE, PAD_SIZE ) );

        if( aNet )
            p->SetNet( aNet );

        p->SetPosition( aAt );
        fp->Add( p );
    };

    std::vector<BUNDLE> links;
    std::vector<int>    nets;

    for( int i = 0; i < NETS; ++i )
    {
        NETINFO_ITEM* net = new NETINFO_ITEM( &board, wxString::Format( wxS( "N%d" ), i + 1 ), i + 1 );
        board.Add( net );

        const bool     last = i == NETS - 1;
        const VECTOR2I from = at( 4, ROAD_Y + 2 * ( i - 1 ) ), to = last ? at( 22, 26 ) : at( 46, ROAD_Y + 2 * ( i - 1 ) );
        pad( from, net, LSET( { F_Cu } ) );
        pad( to, net, LSET( { F_Cu } ) );
        links.push_back( { { net->GetNetCode() }, { from }, { to }, { WIDTH } } );
        nets.push_back( net->GetNetCode() );
    }

    const double pitch = LanePitch( WIDTH, CLEARANCE, VIA ) / pcbIUScale.IU_PER_MM;
    const double beside = ( WIDTH / 2 + CLEARANCE ) / pcbIUScale.IU_PER_MM + SPARE + PAD_SIZE / 2;

    for( double off = 0; off < WALL_END; off += WALL_STEP )
    {
        pad( at( WALL_X, ROAD_Y - pitch - beside - off ), nullptr, LSET( { F_Cu, B_Cu } ) );
        pad( at( WALL_X, ROAD_Y + beside + off ), nullptr, LSET( { F_Cu, B_Cu } ) );
    }

    const GIVEN_ROAD       road{ nets, { { F_Cu, SHAPE_LINE_CHAIN( { at( 8, ROAD_Y ), at( 42, ROAD_Y ) } ) } } };
    TOPO_MESH              mesh( board );
    std::vector<TOPO_PLAN> plans = RouteSketch( mesh, links, CLEARANCE, VIA, {}, { { 0, 1, 2 } }, { road } );

    for( int i = 0; i < NETS; ++i )
    {
        BOOST_REQUIRE( plans[i].found );
        BOOST_CHECK( plans[i].vias.empty() && plans[i].changes.empty() );

        for( const VECTOR2D& p : lineOf( mesh, plans[i], links[i] ) )
        {
            if( p.x > pcbIUScale.mmToIU( FIRST ) && p.x < pcbIUScale.mmToIU( LAST ) )
                BOOST_CHECK_LE( std::abs( p.y - pcbIUScale.mmToIU( ROAD_Y ) ), road.Reach( WIDTH, CLEARANCE ) );
        }
    }
}


// Two roads run through one gap that has room for a single track.  Each is open until the net of the other one is in
// its lane there: then that road is shut for its own net, which goes round instead of being left out
BOOST_AUTO_TEST_CASE( NetLeavesARoadThatOthersHaveShut )
{
    const int    NETS = 2;
    const int    WIDTH = pcbIUScale.mmToIU( 0.2 );
    const int    CLEARANCE = pcbIUScale.mmToIU( 0.15 );
    const int    VIA = pcbIUScale.mmToIU( 0.5 );
    const double ROAD_Y = 20.0;
    const double WALL_X = 25.0, WALL_END = 8.0, WALL_STEP = 0.6;
    const double GAP_ASIDE = 0.55;   // of the pads on both sides of the gap, 0.5 mm wide each
    const double PIN_ASIDE = 2.0;

    auto at = []( double aX, double aY )
    {
        return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
    };

    BOARD      board;
    PCB_SHAPE* outline = new PCB_SHAPE( &board, SHAPE_T::RECTANGLE );
    outline->SetLayer( Edge_Cuts );
    outline->SetStart( at( 0, 0 ) );
    outline->SetEnd( at( 50, 40 ) );
    board.Add( outline );

    FOOTPRINT* fp = new FOOTPRINT( &board );
    board.Add( fp );

    auto pad = [&]( const VECTOR2I& aAt, NETINFO_ITEM* aNet, const LSET& aLayers )
    {
        PAD* p = new PAD( fp );
        p->SetNumber( wxString::Format( wxS( "%d" ), int( fp->Pads().size() ) + 1 ) );
        p->SetAttribute( PAD_ATTRIB::SMD );
        p->SetLayerSet( aLayers );
        p->SetShape( PADSTACK::ALL_LAYERS, PAD_SHAPE::RECTANGLE );
        p->SetSize( PADSTACK::ALL_LAYERS, at( 0.5, 0.5 ) );

        if( aNet )
            p->SetNet( aNet );

        p->SetPosition( aAt );
        fp->Add( p );
    };

    std::vector<BUNDLE>     links;
    std::vector<GIVEN_ROAD> roads;

    for( int i = 0; i < NETS; ++i )
    {
        NETINFO_ITEM* net = new NETINFO_ITEM( &board, wxString::Format( wxS( "N%d" ), i + 1 ), i + 1 );
        board.Add( net );

        const double   aside = i ? PIN_ASIDE : -PIN_ASIDE;
        const VECTOR2I from = at( 4, ROAD_Y + aside ), to = at( 46, ROAD_Y + aside );
        pad( from, net, LSET( { F_Cu } ) );
        pad( to, net, LSET( { F_Cu } ) );
        links.push_back( { { net->GetNetCode() }, { from }, { to }, { WIDTH } } );
        roads.push_back( { { net->GetNetCode() }, { { F_Cu, SHAPE_LINE_CHAIN( { at( 8, ROAD_Y ), at( 42, ROAD_Y ) } ) } } } );
    }

    for( double aside = GAP_ASIDE; aside < WALL_END; aside += WALL_STEP )
    {
        for( int side : { -1, 1 } )
            pad( at( WALL_X, ROAD_Y + side * aside ), nullptr, LSET( { F_Cu, B_Cu } ) );
    }

    pad( at( WALL_X, ROAD_Y ), nullptr, LSET( { B_Cu } ) ); // the gap is on the front only

    TOPO_MESH                    mesh( board );
    const std::vector<TOPO_PLAN> plans = RouteSketch( mesh, links, CLEARANCE, VIA, {}, {}, roads );
    int                          through = 0;

    for( int i = 0; i < NETS; ++i )
    {
        BOOST_REQUIRE_MESSAGE( plans[i].found, "net " << i + 1 << " is left out" );

        for( const TOPO_PLAN::STEP& step : plans[i].steps )
        {
            const VECTOR2D point = StepPoint( mesh, step ) - VECTOR2D( at( WALL_X, ROAD_Y ) );
            through += point.EuclideanNorm() < pcbIUScale.mmToIU( GAP_ASIDE );
        }
    }

    BOOST_CHECK( through > 0 ); // one of them does go through
}


// A link of another net keeps out of the lanes of a road, of those too that no net of the road needs there. Where it
// has no other way it gets in, but the nets in their lanes do not bend for it
BOOST_AUTO_TEST_CASE( OthersKeepOutOfTheLanesOfARoad )
{
    const int    WIDTH = pcbIUScale.mmToIU( 0.2 );
    const int    CLEARANCE = pcbIUScale.mmToIU( 0.15 );
    const int    VIA = pcbIUScale.mmToIU( 0.5 );
    const double ROAD_Y = 20.0, WALL_X = 28.0, WALL_END = 19.0, WALL_STEP = 1.3;

    auto at = []( double aX, double aY )
    {
        return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
    };

    for( bool backBlocked : { false, true } )
    {
        BOARD      board;
        PCB_SHAPE* outline = new PCB_SHAPE( &board, SHAPE_T::RECTANGLE );
        outline->SetLayer( Edge_Cuts );
        outline->SetStart( at( 0, 0 ) );
        outline->SetEnd( at( 50, 40 ) );
        board.Add( outline );

        FOOTPRINT* fp = new FOOTPRINT( &board );
        board.Add( fp );

        auto pad = [&]( const VECTOR2I& aAt, const VECTOR2I& aSize, PCB_LAYER_ID aLayer, NETINFO_ITEM* aNet )
        {
            PAD* p = new PAD( fp );
            p->SetNumber( wxString::Format( wxS( "%d" ), int( fp->Pads().size() ) + 1 ) );
            p->SetAttribute( PAD_ATTRIB::SMD );
            p->SetLayerSet( LSET( { aLayer } ) );
            p->SetShape( PADSTACK::ALL_LAYERS, PAD_SHAPE::RECTANGLE );
            p->SetSize( PADSTACK::ALL_LAYERS, aSize );

            if( aNet )
                p->SetNet( aNet );

            p->SetPosition( aAt );
            fp->Add( p );
        };

        std::vector<BUNDLE> links;

        auto link = [&]( const VECTOR2I& aFrom, const VECTOR2I& aTo )
        {
            const int     code = int( links.size() ) + 1;
            NETINFO_ITEM* net = new NETINFO_ITEM( &board, wxString::Format( wxS( "N%d" ), code ), code );
            board.Add( net );
            pad( aFrom, at( 0.5, 0.5 ), F_Cu, net );
            pad( aTo, at( 0.5, 0.5 ), F_Cu, net );
            links.push_back( { { code }, { aFrom }, { aTo }, { WIDTH } } );
        };

        // The first net gets off before the wall where the back is free, its lane is empty from there on
        link( at( 4, 17 ), backBlocked ? at( 46, 17 ) : at( 18, 17 ) );
        link( at( 4, 23 ), at( 46, 23 ) );
        link( at( WALL_X - 3, 14 ), at( WALL_X + 3, 14 ) );

        // Walls of small pads with no room for a track between them
        for( double y = 0.5; y < 40; y += WALL_STEP )
        {
            if( y < WALL_END )
                pad( at( WALL_X, y ), at( 1, 1 ), F_Cu, nullptr );

            if( backBlocked )
                pad( at( WALL_X, y ), at( 1, 1 ), B_Cu, nullptr );
        }

        const GIVEN_ROAD road{ { 1, 2 }, { { F_Cu, SHAPE_LINE_CHAIN( { at( 8, ROAD_Y ), at( 42, ROAD_Y ) } ) } } };
        TOPO_MESH        mesh( board );
        const std::vector<TOPO_PLAN> plans = RouteSketch( mesh, links, CLEARANCE, VIA, {}, {}, { road } );
        const double     half = LanePitch( WIDTH, CLEARANCE, VIA ) + pcbIUScale.mmToIU( 0.01 );

        BOOST_CHECK( plans[2].found );

        for( const TOPO_PLAN::STEP& s : plans[2].steps )
            BOOST_CHECK( backBlocked || mesh.LayerId( s.layer ) != F_Cu || std::abs( StepPoint( mesh, s ).y - pcbIUScale.mmToIU( ROAD_Y ) ) > half );

        for( int i = backBlocked ? 0 : 1; i < 2; ++i )
        {
            BOOST_REQUIRE( plans[i].found );

            for( const VECTOR2D& p : lineOf( mesh, plans[i], links[i] ) )
            {
                if( std::abs( p.x - pcbIUScale.mmToIU( WALL_X ) ) < pcbIUScale.mmToIU( 5 ) )
                    BOOST_CHECK_LE( std::abs( p.y - pcbIUScale.mmToIU( ROAD_Y ) ), half );
            }
        }
    }
}

// The nets of a road lie evenly about the line it was drawn with, an even number of them too
BOOST_AUTO_TEST_CASE( LanesLieEvenlyAboutTheLineOfTheirRoad )
{
    const int    WIDTH = pcbIUScale.mmToIU( 0.2 );
    const int    CLEARANCE = pcbIUScale.mmToIU( 0.15 );
    const int    VIA = pcbIUScale.mmToIU( 0.5 );
    const double ROAD_Y = 20.0, PIN_STEP = 2.0;
    const int    PITCH = LanePitch( WIDTH, CLEARANCE, VIA );

    auto at = []( double aX, double aY )
    {
        return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
    };

    for( int count : { 2, 3, 4 } )
    {
        BOARD      board;
        PCB_SHAPE* outline = new PCB_SHAPE( &board, SHAPE_T::RECTANGLE );
        outline->SetLayer( Edge_Cuts );
        outline->SetStart( at( 0, 0 ) );
        outline->SetEnd( at( 50, 40 ) );
        board.Add( outline );

        FOOTPRINT* fp = new FOOTPRINT( &board );
        board.Add( fp );

        std::vector<BUNDLE> links;
        std::vector<int>    nets;

        for( int i = 0; i < count; ++i )
        {
            NETINFO_ITEM* net = new NETINFO_ITEM( &board, wxString::Format( wxS( "N%d" ), i + 1 ), i + 1 );
            board.Add( net );

            const double   y = ROAD_Y + ( i - ( count - 1 ) / 2.0 ) * PIN_STEP;
            const VECTOR2I ends[2] = { at( 4, y ), at( 46, y ) };

            for( const VECTOR2I& end : ends )
            {
                PAD* p = new PAD( fp );
                p->SetNumber( wxString::Format( wxS( "%d" ), int( fp->Pads().size() ) + 1 ) );
                p->SetAttribute( PAD_ATTRIB::SMD );
                p->SetLayerSet( LSET( { F_Cu } ) );
                p->SetShape( PADSTACK::ALL_LAYERS, PAD_SHAPE::RECTANGLE );
                p->SetSize( PADSTACK::ALL_LAYERS, at( 0.5, 0.5 ) );
                p->SetNet( net );
                p->SetPosition( end );
                fp->Add( p );
            }

            links.push_back( { { net->GetNetCode() }, { ends[0] }, { ends[1] }, { WIDTH } } );
            nets.push_back( net->GetNetCode() );
        }

        const GIVEN_ROAD             road{ nets, { { F_Cu, SHAPE_LINE_CHAIN( { at( 8, ROAD_Y ), at( 42, ROAD_Y ) } ) } } };
        TOPO_MESH                    mesh( board );
        const std::vector<TOPO_PLAN> plans = RouteSketch( mesh, links, CLEARANCE, VIA, {}, {}, { road } );
        int                          seen = 0;

        for( int i = 0; i < count; ++i )
        {
            BOOST_REQUIRE( plans[i].found );

            for( const TOPO_PLAN::STEP& s : plans[i].steps )
            {
                if( !s.lane )
                    continue;

                ++seen;
                BOOST_CHECK_SMALL( double( s.lane->A.y - pcbIUScale.mmToIU( ROAD_Y ) - PITCH * ( 2 * i + 1 - count ) / 2 ),
                                   double( pcbIUScale.mmToIU( 0.001 ) ) );
            }
        }

        BOOST_CHECK_GE( seen, count );
    }
}

// Lanes do not move aside: a net that has none may not be planned between two of them that lie one pitch apart
BOOST_AUTO_TEST_CASE( NothingGoesBetweenNeighbouringLanes )
{
    const int    WIDTH = pcbIUScale.mmToIU( 0.2 );
    const int    CLEARANCE = pcbIUScale.mmToIU( 0.15 );
    const int    VIA = pcbIUScale.mmToIU( 0.5 );
    const double ROAD_Y = 20.0, WALL_X = 25.0, WALL_STEP = 1.3;
    const double GAP = 1.4;   // wide enough for three tracks, but not beside two lanes in the middle of it
    const double WAY_ROUND = 34.0;

    auto at = []( double aX, double aY )
    {
        return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
    };

    BOARD      board;
    PCB_SHAPE* outline = new PCB_SHAPE( &board, SHAPE_T::RECTANGLE );
    outline->SetLayer( Edge_Cuts );
    outline->SetStart( at( 0, 0 ) );
    outline->SetEnd( at( 50, 40 ) );
    board.Add( outline );

    FOOTPRINT* fp = new FOOTPRINT( &board );
    board.Add( fp );

    auto pad = [&]( const VECTOR2I& aAt, const VECTOR2I& aSize, PCB_LAYER_ID aLayer, NETINFO_ITEM* aNet )
    {
        PAD* p = new PAD( fp );
        p->SetNumber( wxString::Format( wxS( "%d" ), int( fp->Pads().size() ) + 1 ) );
        p->SetAttribute( PAD_ATTRIB::SMD );
        p->SetLayerSet( LSET( { aLayer } ) );
        p->SetShape( PADSTACK::ALL_LAYERS, PAD_SHAPE::RECTANGLE );
        p->SetSize( PADSTACK::ALL_LAYERS, aSize );

        if( aNet )
            p->SetNet( aNet );

        p->SetPosition( aAt );
        fp->Add( p );
    };

    std::vector<BUNDLE> links;

    auto link = [&]( const VECTOR2I& aFrom, const VECTOR2I& aTo, PCB_LAYER_ID aLayer )
    {
        const int     code = int( links.size() ) + 1;
        NETINFO_ITEM* net = new NETINFO_ITEM( &board, wxString::Format( wxS( "N%d" ), code ), code );
        board.Add( net );
        pad( aFrom, at( 0.5, 0.5 ), aLayer, net );
        pad( aTo, at( 0.5, 0.5 ), aLayer, net );
        links.push_back( { { code }, { aFrom }, { aTo }, { WIDTH } } );
    };

    link( at( 4, 17 ), at( 46, 17 ), B_Cu );
    link( at( 4, 23 ), at( 46, 23 ), B_Cu );
    link( at( WALL_X - 5, ROAD_Y ), at( WALL_X + 5, ROAD_Y ), F_Cu );

    // The front is walled off, the back is open where the road goes through and far away from it
    for( double off = ( GAP + 1 ) / 2; off < 20; off += WALL_STEP )
    {
        for( double y : { ROAD_Y - off, ROAD_Y + off } )
        {
            pad( at( WALL_X, y ), at( 1, 1 ), F_Cu, nullptr );

            if( y < WAY_ROUND )
                pad( at( WALL_X, y ), at( 1, 1 ), B_Cu, nullptr );
        }
    }

    pad( at( WALL_X, ROAD_Y ), at( 1, GAP ), F_Cu, nullptr );

    // One lane on each side of the line of the road: both in the middle of the gap
    const GIVEN_ROAD road{ { 1, 2 }, { { B_Cu, SHAPE_LINE_CHAIN( { at( 8, ROAD_Y ), at( 42, ROAD_Y ) } ) } } };
    TOPO_MESH        mesh( board );
    const std::vector<TOPO_PLAN> plans = RouteSketch( mesh, links, CLEARANCE, VIA, {}, {}, { road } );

    for( const TOPO_PLAN& plan : plans )
        BOOST_REQUIRE( plan.found );

    for( const TOPO_PLAN::STEP& s : plans[2].steps )
    {
        const VECTOR2D p = StepPoint( mesh, s );

        if( std::abs( p.x - pcbIUScale.mmToIU( WALL_X ) ) < pcbIUScale.mmToIU( 0.5 ) )
            BOOST_CHECK_GT( p.y, pcbIUScale.mmToIU( WAY_ROUND - WALL_STEP ) );
    }
}

// Where a road changes layer each net gets one place for its via, on none of the lanes of the others
BOOST_AUTO_TEST_CASE( NetsOfARoadChangeLayerWhereTheirLanesCross )
{
    const int    WIDTH = pcbIUScale.mmToIU( 0.2 );
    const int    CLEARANCE = pcbIUScale.mmToIU( 0.15 );
    const int    VIA = pcbIUScale.mmToIU( 0.5 );
    const int    ROUNDING = pcbIUScale.mmToIU( 0.01 );
    const double ROAD_Y = 14.0, ROAD_X = 30.0, PIN_STEP = 2.0;
    const int    NETS = 3;

    auto at = []( double aX, double aY )
    {
        return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
    };

    // The pins at the far end in one order and in the other: their lanes cross there or do not
    for( bool turned : { false, true } )
    {
        BOARD      board;
        PCB_SHAPE* outline = new PCB_SHAPE( &board, SHAPE_T::RECTANGLE );
        outline->SetLayer( Edge_Cuts );
        outline->SetStart( at( 0, 0 ) );
        outline->SetEnd( at( 50, 40 ) );
        board.Add( outline );

        FOOTPRINT* fp = new FOOTPRINT( &board );
        board.Add( fp );

        auto pad = [&]( const VECTOR2I& aAt, PCB_LAYER_ID aLayer, NETINFO_ITEM* aNet )
        {
            PAD* p = new PAD( fp );
            p->SetNumber( wxString::Format( wxS( "%d" ), int( fp->Pads().size() ) + 1 ) );
            p->SetAttribute( PAD_ATTRIB::SMD );
            p->SetLayerSet( LSET( { aLayer } ) );
            p->SetShape( PADSTACK::ALL_LAYERS, PAD_SHAPE::RECTANGLE );
            p->SetSize( PADSTACK::ALL_LAYERS, at( 0.5, 0.5 ) );
            p->SetNet( aNet );
            p->SetPosition( aAt );
            fp->Add( p );
        };

        std::vector<BUNDLE> links;
        GIVEN_ROAD          road{ {},
                                  { { F_Cu, SHAPE_LINE_CHAIN( { at( 8, ROAD_Y ), at( ROAD_X, ROAD_Y ) } ) },
                                    { B_Cu, SHAPE_LINE_CHAIN( { at( ROAD_X, ROAD_Y ), at( ROAD_X, 34 ) } ) } } };

        for( int n = 0; n < NETS; ++n )
        {
            const int      code = n + 1;
            const double   far = ( turned ? n : NETS - 1 - n ) * PIN_STEP;
            const VECTOR2I from = at( 4, ROAD_Y - PIN_STEP + n * PIN_STEP ), to = at( ROAD_X - PIN_STEP + far, 37 );
            NETINFO_ITEM*  net = new NETINFO_ITEM( &board, wxString::Format( wxS( "N%d" ), code ), code );
            board.Add( net );
            pad( from, F_Cu, net );
            pad( to, B_Cu, net );
            links.push_back( { { code }, { from }, { to }, { WIDTH } } );
            road.nets.push_back( code );
        }

        TOPO_MESH   mesh( board );
        LANES_GIVEN found;
        RouteSketch( mesh, links, CLEARANCE, VIA, {}, {}, { road }, &found );

        BOOST_REQUIRE_EQUAL( found.junctions.size(), links.size() );
        const double pitch = LanePitch( WIDTH, CLEARANCE, VIA ) - ROUNDING;

        for( int n = 0; n < NETS; ++n )
            BOOST_REQUIRE_EQUAL( found.junctions[n].size(), 1 );

        for( int n = 0; n < NETS; ++n )
        {
            for( int m = 0; m < n; ++m )
            {
                const VECTOR2I apart = found.junctions[n][0] - found.junctions[m][0];
                BOOST_CHECK( std::abs( apart.x ) >= pitch && std::abs( apart.y ) >= pitch );
            }
        }
    }
}


// Two roads that cross meet where they cross, not at the end of the one that lies nearest to the other: a net that goes
// from one to the other there gets off to the side it goes on to
BOOST_AUTO_TEST_CASE( NetLeavesARoadWhereTheOtherOneCrossesIt )
{
    const int    WIDTH = pcbIUScale.mmToIU( 0.2 );
    const int    CLEARANCE = pcbIUScale.mmToIU( 0.15 );
    const int    VIA = pcbIUScale.mmToIU( 0.5 );
    const double ROAD_X = 25.0, BEND_Y = 24.0, CROSS_Y = 20.0, WALL_Y = 14.0, WALL_STEP = 1.3, LOOK_Y = 16.0;
    const int    MATES = 3;

    auto at = []( double aX, double aY )
    {
        return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
    };

    BOARD      board;
    PCB_SHAPE* outline = new PCB_SHAPE( &board, SHAPE_T::RECTANGLE );
    outline->SetLayer( Edge_Cuts );
    outline->SetStart( at( 0, 0 ) );
    outline->SetEnd( at( 50, 42 ) );
    board.Add( outline );

    FOOTPRINT* fp = new FOOTPRINT( &board );
    board.Add( fp );

    auto pad = [&]( const VECTOR2I& aAt, const VECTOR2I& aSize, PCB_LAYER_ID aLayer, NETINFO_ITEM* aNet )
    {
        PAD* p = new PAD( fp );
        p->SetNumber( wxString::Format( wxS( "%d" ), int( fp->Pads().size() ) + 1 ) );
        p->SetAttribute( PAD_ATTRIB::SMD );
        p->SetLayerSet( LSET( { aLayer } ) );
        p->SetShape( PADSTACK::ALL_LAYERS, PAD_SHAPE::RECTANGLE );
        p->SetSize( PADSTACK::ALL_LAYERS, aSize );

        if( aNet )
            p->SetNet( aNet );

        p->SetPosition( aAt );
        fp->Add( p );
    };

    std::vector<BUNDLE> links;

    auto link = [&]( const VECTOR2I& aFrom, const VECTOR2I& aTo, PCB_LAYER_ID aLayer )
    {
        const int     code = int( links.size() ) + 1;
        NETINFO_ITEM* net = new NETINFO_ITEM( &board, wxString::Format( wxS( "N%d" ), code ), code );
        board.Add( net );
        pad( aFrom, at( 0.5, 0.5 ), aLayer, net );
        pad( aTo, at( 0.5, 0.5 ), aLayer, net );
        links.push_back( { { code }, { aFrom }, { aTo }, { WIDTH } } );
    };

    // The first net comes from the right and goes on to the right, the others stay on the road to its end
    link( at( ROAD_X + 4, 10 ), at( 47, CROSS_Y ), F_Cu );

    for( int n = 0; n < MATES; ++n )
        link( at( ROAD_X - 2 + n * 2, 3 ), at( 7 + n * 2, 40 ), B_Cu );

    // Nothing passes on the front above the crossing
    for( double x = 0.5; x < 50; x += WALL_STEP )
        pad( at( x, WALL_Y ), at( 1, 1 ), F_Cu, nullptr );

    const GIVEN_ROAD down{ { 1, 2, 3, 4 },
                           { { B_Cu, SHAPE_LINE_CHAIN( { at( ROAD_X, 6 ), at( ROAD_X, BEND_Y ), at( 11, 38 ) } ) } } };
    const GIVEN_ROAD across{ { 1 }, { { F_Cu, SHAPE_LINE_CHAIN( { at( 12, CROSS_Y ), at( 44, CROSS_Y ) } ) } } };

    TOPO_MESH   mesh( board );
    LANES_GIVEN found;
    RouteSketch( mesh, links, CLEARANCE, VIA, {}, {}, { down, across }, &found );

    std::map<int, int> lanes; ///< by net, where its lane runs down
    const SEG          look( at( 0, LOOK_Y ), at( 50, LOOK_Y ) );

    for( const auto& line : found.lines )
    {
        std::vector<SHAPE_LINE_CHAIN::INTERSECTION> hits;

        if( line.layer == B_Cu && line.way.Intersect( look, hits ) > 0 )
            lanes[line.net] = hits[0].p.x;
    }

    BOOST_REQUIRE_EQUAL( lanes.size(), links.size() );

    for( int n = 0; n < MATES; ++n )
        BOOST_CHECK_GT( lanes[1], lanes[n + 2] );
}


// Pins on another layer beside a road reach their lanes under it, so the lanes lie in the order of the far ends
BOOST_AUTO_TEST_CASE( PinsBesideARoadOnAnotherLayerDoNotDecideItsOrder )
{
    const int    WIDTH = pcbIUScale.mmToIU( 0.2 );
    const int    CLEARANCE = pcbIUScale.mmToIU( 0.15 );
    const int    VIA = pcbIUScale.mmToIU( 0.5 );
    const double ROAD_X = 25.0, PIN_X = 22.0, FIRST_Y = 12.0, STEP_Y = 4.0, PIN_STEP = 2.0;
    const int    NETS = 3;

    auto at = []( double aX, double aY )
    {
        return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
    };

    // The pins at the far end in one order and in the other
    for( bool turned : { false, true } )
    {
        BOARD      board;
        PCB_SHAPE* outline = new PCB_SHAPE( &board, SHAPE_T::RECTANGLE );
        outline->SetLayer( Edge_Cuts );
        outline->SetStart( at( 0, 0 ) );
        outline->SetEnd( at( 50, 42 ) );
        board.Add( outline );

        FOOTPRINT* fp = new FOOTPRINT( &board );
        board.Add( fp );

        auto pad = [&]( const VECTOR2I& aAt, PCB_LAYER_ID aLayer, NETINFO_ITEM* aNet )
        {
            PAD* p = new PAD( fp );
            p->SetNumber( wxString::Format( wxS( "%d" ), int( fp->Pads().size() ) + 1 ) );
            p->SetAttribute( PAD_ATTRIB::SMD );
            p->SetLayerSet( LSET( { aLayer } ) );
            p->SetShape( PADSTACK::ALL_LAYERS, PAD_SHAPE::RECTANGLE );
            p->SetSize( PADSTACK::ALL_LAYERS, at( 0.5, 0.5 ) );
            p->SetNet( aNet );
            p->SetPosition( aAt );
            fp->Add( p );
        };

        std::vector<BUNDLE> links;
        LANES_GIVEN         found;
        GIVEN_ROAD          road{ {}, { { F_Cu, SHAPE_LINE_CHAIN( { at( ROAD_X, 5 ), at( ROAD_X, 35 ) } ) } } };

        for( int n = 0; n < NETS; ++n )
        {
            const int      code = n + 1;
            const double   far = ( turned ? NETS - 1 - n : n ) * PIN_STEP;
            const VECTOR2I from = at( PIN_X, FIRST_Y + n * STEP_Y ), to = at( ROAD_X - PIN_STEP + far, 39 );
            NETINFO_ITEM*  net = new NETINFO_ITEM( &board, wxString::Format( wxS( "N%d" ), code ), code );
            board.Add( net );
            pad( from, B_Cu, net );
            pad( to, B_Cu, net );
            links.push_back( { { code }, { from }, { to }, { WIDTH } } );
            road.nets.push_back( code );
            found.pins.push_back( { LSET( { B_Cu } ), LSET( { B_Cu } ) } );
        }

        TOPO_MESH mesh( board );
        RouteSketch( mesh, links, CLEARANCE, VIA, {}, {}, { road }, &found );

        BOOST_REQUIRE_EQUAL( found.entries.size(), links.size() );

        for( int n = 0; n < NETS; ++n )
        {
            BOOST_REQUIRE_GE( found.entries[n][0].PointCount(), 2 );

            for( int m = 0; m < n; ++m )
                BOOST_CHECK_EQUAL( found.entries[m][0].CPoint( 0 ).x < found.entries[n][0].CPoint( 0 ).x, !turned );
        }
    }
}

// A pin straight ahead of a road lies on neither side of it. A net that gets off there keeps its place between the
// others, whichever side of the middle its pin is off by a hair
BOOST_AUTO_TEST_CASE( PinStraightAheadOfARoadKeepsItsPlaceBetweenTheOthers )
{
    const int    WIDTH = pcbIUScale.mmToIU( 0.2 );
    const int    CLEARANCE = pcbIUScale.mmToIU( 0.15 );
    const int    VIA = pcbIUScale.mmToIU( 0.5 );
    const double ROAD_X = 25.0, PIN_X = 22.0, FIRST_Y = 12.0, STEP_Y = 4.0, SIDE = 1.0, OFF = 0.1;

    auto at = []( double aX, double aY )
    {
        return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
    };

    for( double off : { -OFF, OFF } )
    {
        BOARD      board;
        PCB_SHAPE* outline = new PCB_SHAPE( &board, SHAPE_T::RECTANGLE );
        outline->SetLayer( Edge_Cuts );
        outline->SetStart( at( 0, 0 ) );
        outline->SetEnd( at( 50, 42 ) );
        board.Add( outline );

        FOOTPRINT* fp = new FOOTPRINT( &board );
        board.Add( fp );

        auto pad = [&]( const VECTOR2I& aAt, PCB_LAYER_ID aLayer, NETINFO_ITEM* aNet )
        {
            PAD* p = new PAD( fp );
            p->SetNumber( wxString::Format( wxS( "%d" ), int( fp->Pads().size() ) + 1 ) );
            p->SetAttribute( PAD_ATTRIB::SMD );
            p->SetLayerSet( LSET( { aLayer } ) );
            p->SetShape( PADSTACK::ALL_LAYERS, PAD_SHAPE::RECTANGLE );
            p->SetSize( PADSTACK::ALL_LAYERS, at( 0.5, 0.5 ) );
            p->SetNet( aNet );
            p->SetPosition( aAt );
            fp->Add( p );
        };

        // The one in the middle gets off first
        const std::vector<VECTOR2I> ahead = { at( ROAD_X - SIDE, 35 ), at( ROAD_X + off, 33.5 ), at( ROAD_X + SIDE, 35 ) };
        std::vector<BUNDLE>         links;
        LANES_GIVEN                 found;
        GIVEN_ROAD                  road{ {}, { { F_Cu, SHAPE_LINE_CHAIN( { at( ROAD_X, 5 ), at( ROAD_X, 35 ) } ) } } };

        for( size_t n = 0; n < ahead.size(); ++n )
        {
            const int      code = int( n ) + 1;
            const VECTOR2I from = at( PIN_X, FIRST_Y + n * STEP_Y );
            NETINFO_ITEM*  net = new NETINFO_ITEM( &board, wxString::Format( wxS( "N%d" ), code ), code );
            board.Add( net );
            pad( from, B_Cu, net );
            pad( ahead[n], F_Cu, net );
            links.push_back( { { code }, { from }, { ahead[n] }, { WIDTH } } );
            road.nets.push_back( code );
            found.pins.push_back( { LSET( { B_Cu } ), LSET( { F_Cu } ) } );
        }

        TOPO_MESH mesh( board );
        RouteSketch( mesh, links, CLEARANCE, VIA, {}, {}, { road }, &found );

        BOOST_REQUIRE_EQUAL( found.entries.size(), links.size() );

        for( size_t n = 0; n < ahead.size(); ++n )
        {
            BOOST_REQUIRE_GE( found.entries[n][0].PointCount(), 2 );

            if( n > 0 )
                BOOST_CHECK_LT( found.entries[n - 1][0].CPoint( 0 ).x, found.entries[n][0].CPoint( 0 ).x );
        }
    }
}

// Past the end of a road the nets fan out by the angle they turn off at: one with a pin far ahead stays outside
// the ones that turn off there, though its pin lies farther to the side than theirs
BOOST_AUTO_TEST_CASE( NetsOfARoadFanOutAtItsEndByTheAngleTheyTurn )
{
    const int    WIDTH = pcbIUScale.mmToIU( 0.2 );
    const int    CLEARANCE = pcbIUScale.mmToIU( 0.15 );
    const int    VIA = pcbIUScale.mmToIU( 0.5 );
    const double ROAD_X = 30.0, TOP = 12.0, BOTTOM = 34.0, APART = 2.0;

    // How far each net's pin lies aside and past the end of the road, the outermost lane first
    const std::vector<std::array<double, 2>> PINS = { { 7, 12 }, { 5, 2 }, { 3, -1 } };

    auto at = []( double aX, double aY )
    {
        return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
    };

    for( int side : { 1, -1 } ) // the nets turn off to the right, or to the left
    {
        BOARD      board;
        PCB_SHAPE* outline = new PCB_SHAPE( &board, SHAPE_T::RECTANGLE );
        outline->SetLayer( Edge_Cuts );
        outline->SetStart( at( 0, 0 ) );
        outline->SetEnd( at( 60, 60 ) );
        board.Add( outline );

        FOOTPRINT* fp = new FOOTPRINT( &board );
        board.Add( fp );

        auto pad = [&]( const VECTOR2I& aAt, PCB_LAYER_ID aLayer, NETINFO_ITEM* aNet )
        {
            PAD* p = new PAD( fp );
            p->SetNumber( wxString::Format( wxS( "%d" ), int( fp->Pads().size() ) + 1 ) );
            p->SetAttribute( PAD_ATTRIB::SMD );
            p->SetLayerSet( LSET( { aLayer } ) );
            p->SetShape( PADSTACK::ALL_LAYERS, PAD_SHAPE::RECTANGLE );
            p->SetSize( PADSTACK::ALL_LAYERS, at( 0.4, 0.4 ) );
            p->SetNet( aNet );
            p->SetPosition( aAt );
            fp->Add( p );
        };

        std::vector<BUNDLE> links;
        LANES_GIVEN         found;
        GIVEN_ROAD          road{ {}, { { F_Cu, SHAPE_LINE_CHAIN( { at( ROAD_X, TOP ), at( ROAD_X, BOTTOM ) } ) } } };

        for( size_t n = 0; n < PINS.size(); ++n )
        {
            const int      code = int( n ) + 1;
            const VECTOR2I from = at( ROAD_X, TOP - code * APART ); // straight behind the road: on neither side of it
            const VECTOR2I to = at( ROAD_X + side * PINS[n][0], BOTTOM + PINS[n][1] );
            NETINFO_ITEM*  net = new NETINFO_ITEM( &board, wxString::Format( wxS( "N%d" ), code ), code );
            board.Add( net );
            pad( from, B_Cu, net );
            pad( to, F_Cu, net );
            links.push_back( { { code }, { from }, { to }, { WIDTH } } );
            road.nets.push_back( code );
            found.pins.push_back( { LSET( { B_Cu } ), LSET( { F_Cu } ) } );
        }

        TOPO_MESH mesh( board );
        RouteSketch( mesh, links, CLEARANCE, VIA, {}, {}, { road }, &found );

        BOOST_REQUIRE_EQUAL( found.lines.size(), PINS.size() );
        std::map<int, int> laneX;

        for( const LANES_GIVEN::LINE& line : found.lines )
            laneX[line.net] = line.way.CPoint( 0 ).x;

        for( int code = 2; code <= int( PINS.size() ); ++code )
            BOOST_CHECK_EQUAL( laneX[code - 1] < laneX[code], side > 0 );
    }
}



// Where three or more nets of a road end close together, at a chip's pins say, there is no room to change places: they
// lie in the road as their pins do there, and cross at the other end, where the pins stand apart
BOOST_AUTO_TEST_CASE( NetsOfARoadLieAsTheirTightPinsDo )
{
    const int    WIDTH = pcbIUScale.mmToIU( 0.2 );
    const int    CLEARANCE = pcbIUScale.mmToIU( 0.15 );
    const int    VIA = pcbIUScale.mmToIU( 0.5 );
    const int    NETS = 3;
    const double ROAD_X = 25.0, TOP = 8.0, BOTTOM = 34.0, APART = 5.0, TIGHT = 0.6, PAST = 1.5;

    auto at = []( double aX, double aY )
    {
        return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
    };

    for( int side : { 1, -1 } ) // the first net's tight pin is the leftmost, or the rightmost
    {
        BOARD      board;
        PCB_SHAPE* outline = new PCB_SHAPE( &board, SHAPE_T::RECTANGLE );
        outline->SetLayer( Edge_Cuts );
        outline->SetStart( at( 0, 0 ) );
        outline->SetEnd( at( 50, 42 ) );
        board.Add( outline );

        FOOTPRINT* fp = new FOOTPRINT( &board );
        board.Add( fp );

        auto pad = [&]( const VECTOR2I& aAt, NETINFO_ITEM* aNet )
        {
            PAD* p = new PAD( fp );
            p->SetNumber( wxString::Format( wxS( "%d" ), int( fp->Pads().size() ) + 1 ) );
            p->SetAttribute( PAD_ATTRIB::SMD );
            p->SetLayerSet( LSET( { B_Cu } ) );
            p->SetShape( PADSTACK::ALL_LAYERS, PAD_SHAPE::RECTANGLE );
            p->SetSize( PADSTACK::ALL_LAYERS, at( 0.25, 0.5 ) );
            p->SetNet( aNet );
            p->SetPosition( aAt );
            fp->Add( p );
        };

        std::vector<BUNDLE> links;
        LANES_GIVEN         found;
        GIVEN_ROAD          road{ {}, { { F_Cu, SHAPE_LINE_CHAIN( { at( ROAD_X, TOP ), at( ROAD_X, BOTTOM ) } ) } } };

        for( int n = 0; n < NETS; ++n )
        {
            const int      code = n + 1;
            const double   aside = side * ( n - NETS / 2 );
            const VECTOR2I from = at( ROAD_X - aside * APART, TOP - PAST );
            const VECTOR2I to = at( ROAD_X + aside * TIGHT, BOTTOM + PAST );
            NETINFO_ITEM*  net = new NETINFO_ITEM( &board, wxString::Format( wxS( "N%d" ), code ), code );
            board.Add( net );
            pad( from, net );
            pad( to, net );
            links.push_back( { { code }, { from }, { to }, { WIDTH } } );
            road.nets.push_back( code );
            found.pins.push_back( { LSET( { B_Cu } ), LSET( { B_Cu } ) } );
        }

        TOPO_MESH mesh( board );
        RouteSketch( mesh, links, CLEARANCE, VIA, {}, {}, { road }, &found );

        BOOST_REQUIRE_EQUAL( found.lines.size(), size_t( NETS ) );
        std::map<int, int> laneX;

        for( const LANES_GIVEN::LINE& line : found.lines )
            laneX[line.net] = line.way.CPoint( 0 ).x;

        for( int code = 2; code <= NETS; ++code )
            BOOST_CHECK_EQUAL( laneX[code - 1] < laneX[code], side > 0 );
    }
}

// A net that goes on beside its road from a pin there, on a link of its own, is among the others up to where that ends
// and lies as its pin there does, also where the two links leave the pad at different points
BOOST_AUTO_TEST_CASE( NetThatGoesOnFromAPinBesideItsRoadLiesAsItsLastPinDoes )
{
    const int    WIDTH = pcbIUScale.mmToIU( 0.2 );
    const int    CLEARANCE = pcbIUScale.mmToIU( 0.15 );
    const int    VIA = pcbIUScale.mmToIU( 0.5 );
    const int    NETS = 3;
    const double ROAD_X = 25.0, TOP = 8.0, BOTTOM = 34.0, APART = 5.0, TIGHT = 0.6, PAST = 1.5, MID_Y = 30.0;

    auto at = []( double aX, double aY )
    {
        return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
    };

    for( double off : { 0.0, 0.8 } ) // of the points the links leave the pad at, from its middle
    {
        BOARD      board;
        PCB_SHAPE* outline = new PCB_SHAPE( &board, SHAPE_T::RECTANGLE );
        outline->SetLayer( Edge_Cuts );
        outline->SetStart( at( 0, 0 ) );
        outline->SetEnd( at( 50, 42 ) );
        board.Add( outline );

        FOOTPRINT* fp = new FOOTPRINT( &board );
        board.Add( fp );

        auto pad = [&]( const VECTOR2I& aAt, double aTall, NETINFO_ITEM* aNet )
        {
            PAD* p = new PAD( fp );
            p->SetNumber( wxString::Format( wxS( "%d" ), int( fp->Pads().size() ) + 1 ) );
            p->SetAttribute( PAD_ATTRIB::SMD );
            p->SetLayerSet( LSET( { B_Cu } ) );
            p->SetShape( PADSTACK::ALL_LAYERS, PAD_SHAPE::RECTANGLE );
            p->SetSize( PADSTACK::ALL_LAYERS, at( 0.25, aTall ) );
            p->SetNet( aNet );
            p->SetPosition( aAt );
            fp->Add( p );
            return p;
        };

        std::vector<BUNDLE> links;
        LANES_GIVEN         found;
        GIVEN_ROAD          road{ {}, { { F_Cu, SHAPE_LINE_CHAIN( { at( ROAD_X, TOP ), at( ROAD_X, BOTTOM ) } ) } } };

        auto link = [&]( int aNet, const PAD* aFrom, const VECTOR2I& aStart, const PAD* aTo, const VECTOR2I& aEnd )
        {
            links.push_back( { { aNet }, { aStart }, { aEnd }, { WIDTH } } );
            found.pins.push_back( { aFrom->GetLayerSet(), aTo->GetLayerSet() } );
            found.pads.push_back( { aFrom, aTo } );
        };

        // The first net comes from the left and ends to the right of the others
        for( int n = 0; n < NETS; ++n )
        {
            const int     code = n + 1;
            const double  aside = ( n + NETS - 1 ) % NETS - NETS / 2;
            NETINFO_ITEM* net = new NETINFO_ITEM( &board, wxString::Format( wxS( "N%d" ), code ), code );
            board.Add( net );
            road.nets.push_back( code );
            const PAD* from = pad( at( ROAD_X + ( n - NETS / 2 ) * APART, TOP - PAST ), 0.5, net );
            const PAD* to = pad( at( ROAD_X + aside * TIGHT, BOTTOM + PAST ), 0.5, net );

            if( n > 0 )
            {
                link( code, from, from->GetPosition(), to, to->GetPosition() );
                continue;
            }

            const PAD* mid = pad( at( ROAD_X - PAST, MID_Y ), 1.2, net );

            if( off > 0 )
            {
                PCB_TRACK* stub = new PCB_TRACK( &board );
                stub->SetLayer( B_Cu );
                stub->SetWidth( WIDTH );
                stub->SetNet( net );
                stub->SetStart( at( ROAD_X - PAST, MID_Y - off ) );
                stub->SetEnd( at( ROAD_X - PAST, MID_Y + off ) );
                board.Add( stub );
            }

            link( code, from, from->GetPosition(), mid, at( ROAD_X - PAST, MID_Y - off ) );
            link( code, mid, at( ROAD_X - PAST, MID_Y + off ), to, to->GetPosition() );
        }

        TOPO_MESH mesh( board );
        RouteSketch( mesh, links, CLEARANCE, VIA, {}, {}, { road }, &found );

        std::map<int, int> laneX;

        for( const LANES_GIVEN::LINE& line : found.lines )
            laneX[line.net] = line.way.CPoint( 0 ).x;

        BOOST_REQUIRE_EQUAL( laneX.size(), size_t( NETS ) );
        BOOST_CHECK_LT( laneX[2], laneX[1] );
        BOOST_CHECK_LT( laneX[3], laneX[1] );
    }
}

// A net with a branch from a pin beside its road to the other side lies on the side the branch leaves to: the stub to the
// pin goes under the others with the via it needs anyway, the branch would cross them on its whole way
BOOST_AUTO_TEST_CASE( NetLiesOnTheSideItsBranchLeavesTheRoadTo )
{
    const int    WIDTH = pcbIUScale.mmToIU( 0.2 );
    const int    CLEARANCE = pcbIUScale.mmToIU( 0.15 );
    const int    VIA = pcbIUScale.mmToIU( 0.5 );
    const double ROAD_X = 25.0, TOP = 8.0, BOTTOM = 34.0, APART = 2.0, PAST = 1.5, PIN_Y = 33.0, FAR = 12.0, FAR_Y = 28.0;

    auto at = []( double aX, double aY )
    {
        return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
    };

    for( int side : { -1, 1 } ) // of the pin
    {
        BOARD      board;
        PCB_SHAPE* outline = new PCB_SHAPE( &board, SHAPE_T::RECTANGLE );
        outline->SetLayer( Edge_Cuts );
        outline->SetStart( at( 0, 0 ) );
        outline->SetEnd( at( 50, 42 ) );
        board.Add( outline );

        FOOTPRINT* fp = new FOOTPRINT( &board );
        board.Add( fp );

        std::vector<BUNDLE> links;
        LANES_GIVEN         found;
        GIVEN_ROAD          road{ { 1, 2 }, { { F_Cu, SHAPE_LINE_CHAIN( { at( ROAD_X, TOP ), at( ROAD_X, BOTTOM ) } ) } } };

        for( int code : road.nets )
            board.Add( new NETINFO_ITEM( &board, wxString::Format( wxS( "N%d" ), code ), code ) );

        auto pad = [&]( const VECTOR2I& aAt, int aNet )
        {
            PAD* p = new PAD( fp );
            p->SetNumber( wxString::Format( wxS( "%d" ), int( fp->Pads().size() ) + 1 ) );
            p->SetAttribute( PAD_ATTRIB::SMD );
            p->SetLayerSet( LSET( { B_Cu } ) );
            p->SetShape( PADSTACK::ALL_LAYERS, PAD_SHAPE::RECTANGLE );
            p->SetSize( PADSTACK::ALL_LAYERS, at( 0.25, 0.5 ) );
            p->SetNetCode( aNet );
            p->SetPosition( aAt );
            fp->Add( p );
            return p;
        };

        auto link = [&]( int aNet, const PAD* aFrom, const PAD* aTo )
        {
            links.push_back( { { aNet }, { aFrom->GetPosition() }, { aTo->GetPosition() }, { WIDTH } } );
            found.pins.push_back( { aFrom->GetLayerSet(), aTo->GetLayerSet() } );
            found.pads.push_back( { aFrom, aTo } );
        };

        const PAD* pin = pad( at( ROAD_X + side * PAST, PIN_Y ), 1 );

        link( 1, pad( at( ROAD_X + side * APART, TOP - PAST ), 1 ), pin );
        link( 1, pin, pad( at( ROAD_X - side * FAR, FAR_Y ), 1 ) );
        link( 2, pad( at( ROAD_X - side * APART, TOP - PAST ), 2 ), pad( at( ROAD_X, BOTTOM + 2 * PAST ), 2 ) );

        TOPO_MESH mesh( board );
        RouteSketch( mesh, links, CLEARANCE, VIA, {}, {}, { road }, &found );

        std::map<int, int> laneX;

        for( const LANES_GIVEN::LINE& line : found.lines )
            laneX[line.net] = line.way.CPoint( 0 ).x;

        BOOST_REQUIRE_EQUAL( laneX.size(), road.nets.size() );
        BOOST_CHECK_EQUAL( laneX[1] < laneX[2], side > 0 );
    }
}

// Nets that get on and off a road from the same side lie nested in it, so that none has to cross another
BOOST_AUTO_TEST_CASE( NetsOfARoadLieInTheOrderTheyGetOnAndOff )
{
    const int    NETS = 4;
    const int    WIDTH = pcbIUScale.mmToIU( 0.2 );
    const int    CLEARANCE = pcbIUScale.mmToIU( 0.15 );
    const int    VIA = pcbIUScale.mmToIU( 0.5 );
    const double ROAD_Y = 15.0, PIN_Y = 25.0;
    const double MIDDLE = 25.0, INNER = 4.0, STEP = 4.0; // the pins lie this far to both sides of the middle

    auto at = []( double aX, double aY )
    {
        return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
    };

    BOARD      board;
    PCB_SHAPE* outline = new PCB_SHAPE( &board, SHAPE_T::RECTANGLE );
    outline->SetLayer( Edge_Cuts );
    outline->SetStart( at( 0, 0 ) );
    outline->SetEnd( at( 50, 40 ) );
    board.Add( outline );

    FOOTPRINT* fp = new FOOTPRINT( &board );
    board.Add( fp );

    std::vector<BUNDLE> links; // from the innermost out
    std::vector<int>    nets;

    for( int i = 0; i < NETS; ++i )
    {
        NETINFO_ITEM* net = new NETINFO_ITEM( &board, wxString::Format( wxS( "N%d" ), i + 1 ), i + 1 );
        board.Add( net );

        const VECTOR2I ends[2] = { at( MIDDLE - INNER - STEP * i, PIN_Y ), at( MIDDLE + INNER + STEP * i, PIN_Y ) };

        for( const VECTOR2I& end : ends )
        {
            PAD* p = new PAD( fp );
            p->SetNumber( wxString::Format( wxS( "%d" ), int( fp->Pads().size() ) + 1 ) );
            p->SetAttribute( PAD_ATTRIB::SMD );
            p->SetLayerSet( LSET( { F_Cu } ) );
            p->SetSize( PADSTACK::ALL_LAYERS, at( 0.5, 0.5 ) );
            p->SetNet( net );
            p->SetPosition( end );
            fp->Add( p );
        }

        links.push_back( { { net->GetNetCode() }, { ends[0] }, { ends[1] }, { WIDTH } } );
        nets.push_back( net->GetNetCode() );
    }

    const GIVEN_ROAD       road{ nets, { { F_Cu, SHAPE_LINE_CHAIN( { at( 6, ROAD_Y ), at( 44, ROAD_Y ) } ) } } };
    TOPO_MESH              mesh( board );
    std::vector<TOPO_PLAN> plans = RouteSketch( mesh, links, CLEARANCE, VIA, {}, {}, { road } );
    std::vector<double>    across; ///< where each crosses the middle

    for( int i = 0; i < NETS; ++i )
    {
        BOOST_REQUIRE( plans[i].found );
        BOOST_CHECK( plans[i].vias.empty() && plans[i].changes.empty() );

        const std::vector<VECTOR2D> line = lineOf( mesh, plans[i], links[i] );

        for( size_t k = 1; k < line.size(); ++k )
        {
            if( line[k - 1].x <= pcbIUScale.mmToIU( MIDDLE ) && line[k].x > pcbIUScale.mmToIU( MIDDLE ) )
                across.push_back( line[k].y );
        }
    }

    BOOST_REQUIRE_EQUAL( across.size(), size_t( NETS ) );

    for( int i = 1; i < NETS; ++i )
        BOOST_CHECK_GE( across[i - 1] - across[i], LanePitch( WIDTH, CLEARANCE, VIA ) - pcbIUScale.mmToIU( 0.01 ) );
}


// Two roads that follow each other with a gap between their ends, too long for them to touch: the nets go straight on
// from one to the other, so they keep one order, though their pins at the far ends ask for the opposite one
// Where a road on the other side leads over the gap they change layer there, so each road has the order its pins want
BOOST_DATA_TEST_CASE( NetsKeepTheirOrderOverAGapBetweenTwoRoads, boost::unit_test::data::make( { false, true } ), aRoadOver )
{
    const int    NETS = 3;
    const int    WIDTH = pcbIUScale.mmToIU( 0.2 );
    const int    CLEARANCE = pcbIUScale.mmToIU( 0.15 );
    const int    VIA = pcbIUScale.mmToIU( 0.5 );
    const double ROAD_Y = 18.0, STEP = 1.5;
    const double START = 6.0, GAP_FROM = 24.0, GAP_TO = 27.2, END = 46.0;
    const double LOOKS[] = { 15.0, 37.0 };

    auto at = []( double aX, double aY )
    {
        return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
    };

    BOARD      board;
    PCB_SHAPE* outline = new PCB_SHAPE( &board, SHAPE_T::RECTANGLE );
    outline->SetLayer( Edge_Cuts );
    outline->SetStart( at( 0, 0 ) );
    outline->SetEnd( at( 52, 36 ) );
    board.Add( outline );

    FOOTPRINT* fp = new FOOTPRINT( &board );
    board.Add( fp );

    auto pin = [&]( NETINFO_ITEM* aNet, const VECTOR2I& aAt )
    {
        PAD* p = new PAD( fp );
        p->SetNumber( wxString::Format( wxS( "%d" ), int( fp->Pads().size() ) + 1 ) );
        p->SetAttribute( PAD_ATTRIB::SMD );
        p->SetLayerSet( LSET( { F_Cu } ) );
        p->SetSize( PADSTACK::ALL_LAYERS, at( 0.5, 0.5 ) );
        p->SetNet( aNet );
        p->SetPosition( aAt );
        fp->Add( p );
        return aAt;
    };

    std::vector<BUNDLE> links;

    for( int i = 0; i < NETS; ++i )
    {
        NETINFO_ITEM* net = new NETINFO_ITEM( &board, wxString::Format( wxS( "N%d" ), i + 1 ), i + 1 );
        board.Add( net );

        const double   off = ( i - ( NETS - 1 ) / 2.0 ) * STEP;
        const VECTOR2I from = pin( net, at( START - 2.0, ROAD_Y + off ) );
        const VECTOR2I to = pin( net, at( END + 2.0, ROAD_Y - off ) );

        links.push_back( { { net->GetNetCode() }, { from }, { to }, { WIDTH } } );
    }

    std::vector<GIVEN_ROAD> roads = {
        { { 1, 2, 3 }, { { F_Cu, SHAPE_LINE_CHAIN( { at( START, ROAD_Y ), at( GAP_FROM, ROAD_Y ) } ) } } },
        { { 1, 2, 3 }, { { F_Cu, SHAPE_LINE_CHAIN( { at( GAP_TO, ROAD_Y ), at( END, ROAD_Y ) } ) } } }
    };

    if( aRoadOver )
        roads.push_back( { { 1, 2, 3 }, { { B_Cu, SHAPE_LINE_CHAIN( { at( GAP_FROM, ROAD_Y ), at( GAP_TO, ROAD_Y ) } ) } } } );

    TOPO_MESH                    mesh( board );
    const std::vector<TOPO_PLAN> plans = RouteSketch( mesh, links, CLEARANCE, VIA, {}, {}, roads );
    std::vector<int>             orders[2]; ///< at each look, the nets from top to bottom

    for( int n = 0; n < 2; ++n )
    {
        std::vector<std::pair<double, int>> places;

        for( int i = 0; i < NETS; ++i )
        {
            BOOST_REQUIRE( plans[i].found );

            const std::vector<VECTOR2D> line = lineOf( mesh, plans[i], links[i] );
            double                      y = 0;

            for( size_t k = 1; k < line.size(); ++k )
            {
                if( line[k - 1].x <= pcbIUScale.mmToIU( LOOKS[n] ) && line[k].x > pcbIUScale.mmToIU( LOOKS[n] ) )
                    y = line[k].y;
            }

            places.push_back( { y, i } );
        }

        std::ranges::sort( places );

        for( const auto& [y, i] : places )
            orders[n].push_back( i );
    }

    if( aRoadOver )
        std::ranges::reverse( orders[1] );

    BOOST_CHECK_EQUAL_COLLECTIONS( orders[0].begin(), orders[0].end(), orders[1].begin(), orders[1].end() );
}


// The road says which nets have a lane on it, not the ways found first: a net whose first way runs elsewhere has its
// lane there from the first round on, as later rounds keep the lanes of the earlier ones
BOOST_AUTO_TEST_CASE( NetHasALaneOnItsRoadThoughItsFirstWayRunsElsewhere )
{
    const int    NETS = 3; // the last one gets by without the road
    const int    WIDTH = pcbIUScale.mmToIU( 0.2 );
    const int    CLEARANCE = pcbIUScale.mmToIU( 0.15 );
    const int    VIA = pcbIUScale.mmToIU( 0.5 );
    const double ROAD_Y = 12.0, START = 6.0, END = 44.0;
    const double START_Y[NETS] = { 11.0, 12.5, 14.0 };
    const double NEAR_Y = 18.0;

    auto at = []( double aX, double aY )
    {
        return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
    };

    BOARD      board;
    PCB_SHAPE* outline = new PCB_SHAPE( &board, SHAPE_T::RECTANGLE );
    outline->SetLayer( Edge_Cuts );
    outline->SetStart( at( 0, 0 ) );
    outline->SetEnd( at( 50, 30 ) );
    board.Add( outline );

    FOOTPRINT* fp = new FOOTPRINT( &board );
    board.Add( fp );

    auto pin = [&]( NETINFO_ITEM* aNet, const VECTOR2I& aAt )
    {
        PAD* p = new PAD( fp );
        p->SetNumber( wxString::Format( wxS( "%d" ), int( fp->Pads().size() ) + 1 ) );
        p->SetAttribute( PAD_ATTRIB::SMD );
        p->SetLayerSet( LSET( { F_Cu } ) );
        p->SetSize( PADSTACK::ALL_LAYERS, at( 0.5, 0.5 ) );
        p->SetNet( aNet );
        p->SetPosition( aAt );
        fp->Add( p );
        return aAt;
    };

    std::vector<BUNDLE> links;

    for( int i = 0; i < NETS; ++i )
    {
        NETINFO_ITEM* net = new NETINFO_ITEM( &board, wxString::Format( wxS( "N%d" ), i + 1 ), i + 1 );
        board.Add( net );

        const VECTOR2I from = pin( net, at( START - 2.0, START_Y[i] ) );
        const VECTOR2I to = pin( net, i == NETS - 1 ? at( START - 2.0, NEAR_Y ) : at( END + 2.0, START_Y[i] ) );

        links.push_back( { { net->GetNetCode() }, { from }, { to }, { WIDTH } } );
    }

    const std::vector<GIVEN_ROAD> roads = {
        { { 1, 2, 3 }, { { F_Cu, SHAPE_LINE_CHAIN( { at( START, ROAD_Y ), at( END, ROAD_Y ) } ) } } }
    };

    TOPO_MESH   mesh( board );
    LANES_GIVEN found;
    RouteSketch( mesh, links, CLEARANCE, VIA, {}, {}, roads, &found );

    BOOST_REQUIRE_EQUAL( found.lanes.size(), 1 );
    BOOST_CHECK( found.lanes[0][0].contains( NETS ) );
}


// The via a net of the road starts at moves to the lane the net gets, so it takes none from the others: they lie side by side
BOOST_AUTO_TEST_CASE( ViaOfANetOfTheRoadKeepsNoLaneFree )
{
    const int    WIDTH = pcbIUScale.mmToIU( 0.2 );
    const int    CLEARANCE = pcbIUScale.mmToIU( 0.15 );
    const int    VIA = pcbIUScale.mmToIU( 0.5 );
    const int    PITCH = LanePitch( WIDTH, CLEARANCE, VIA );
    const double ROAD_Y = 20.0, START = 8.0, END = 42.0, VIA_X = 11.0;

    auto at = []( double aX, double aY )
    {
        return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
    };

    BOARD      board;
    PCB_SHAPE* outline = new PCB_SHAPE( &board, SHAPE_T::RECTANGLE );
    outline->SetLayer( Edge_Cuts );
    outline->SetStart( at( 0, 0 ) );
    outline->SetEnd( at( 50, 40 ) );
    board.Add( outline );

    FOOTPRINT* fp = new FOOTPRINT( &board );
    board.Add( fp );

    NETINFO_ITEM* nets[2];

    for( int n = 0; n < 2; ++n )
    {
        nets[n] = new NETINFO_ITEM( &board, wxString::Format( wxS( "N%d" ), n + 1 ), n + 1 );
        board.Add( nets[n] );
    }

    auto pad = [&]( const VECTOR2I& aAt, NETINFO_ITEM* aNet )
    {
        PAD* p = new PAD( fp );
        p->SetNumber( wxString::Format( wxS( "%d" ), int( fp->Pads().size() ) + 1 ) );
        p->SetAttribute( PAD_ATTRIB::SMD );
        p->SetLayerSet( LSET( { F_Cu } ) );
        p->SetSize( PADSTACK::ALL_LAYERS, at( 0.3, 0.3 ) );

        if( aNet )
            p->SetNet( aNet );

        p->SetPosition( aAt );
        fp->Add( p );
    };

    // The second net gets on by a via in the middle of the lane the first one would have
    const VECTOR2I low = at( 4, ROAD_Y - 0.25 ), lowEnd = at( 46, ROAD_Y - 0.25 );
    const VECTOR2I start = at( VIA_X, ROAD_Y ) - VECTOR2I( 0, PITCH / 2 ), end = at( 46, ROAD_Y + 0.75 );
    pad( low, nets[0] );
    pad( lowEnd, nets[0] );
    pad( end, nets[1] );

    for( double x = START; x <= END; x += 2 )
    {
        pad( at( x, ROAD_Y - 3 ), nullptr );
        pad( at( x, ROAD_Y + 3 ), nullptr );
    }

    // Parts leave them only the two lanes in the middle and, for the first net, the one below
    pad( at( 20, ROAD_Y ) + VECTOR2I( 0, PITCH * 3 / 2 ), nullptr );
    pad( at( 24, ROAD_Y ) - VECTOR2I( 0, PITCH * 5 / 2 ), nullptr );
    pad( at( 28, ROAD_Y ) - VECTOR2I( 0, PITCH / 2 ), nets[0] );

    PCB_VIA* via = new PCB_VIA( &board );
    via->SetPosition( start );
    via->SetWidth( PADSTACK::ALL_LAYERS, VIA );
    via->SetDrill( VIA / 2 );
    via->SetNet( nets[1] );
    board.Add( via );

    const std::vector<BUNDLE> links{ { { 1 }, { low }, { lowEnd }, { WIDTH } }, { { 2 }, { start }, { end }, { WIDTH } } };
    const GIVEN_ROAD          road{ { 1, 2 }, { { F_Cu, SHAPE_LINE_CHAIN( { at( START, ROAD_Y ), at( END, ROAD_Y ) } ) } } };
    TOPO_MESH                 mesh( board );
    LANES_GIVEN               found;
    RouteSketch( mesh, links, CLEARANCE, VIA, {}, {}, { road }, &found );

    BOOST_REQUIRE_EQUAL( found.lanes.size(), 1 );
    BOOST_REQUIRE( found.lanes[0][0].contains( 1 ) && found.lanes[0][0].contains( 2 ) );
    BOOST_CHECK_EQUAL( std::abs( found.lanes[0][0].at( 2 ) - found.lanes[0][0].at( 1 ) ), 1 );
}


// On any board the ways of two nets, drawn straight from edge to edge, do not cross on a layer: on each edge they stand
// in the order they were planned in, a via where there is room for it, and none goes over an edge twice
BOOST_DATA_TEST_CASE( PlannedWaysOfTwoNetsDoNotCross, boost::unit_test::data::make( { 3, 18, 20, 38, 42, 46 } ), seed )
{
    const int    WIDTH = pcbIUScale.mmToIU( 0.2 );
    const int    CLEARANCE = pcbIUScale.mmToIU( 0.15 );
    const int    VIA = pcbIUScale.mmToIU( 0.5 );
    const int    LINKS = 16, ON_ROAD = 5, PARTS = 24, TRACKS = 8;
    const double SIZE_X = 30.0, SIZE_Y = 20.0, STEP = 0.5;

    std::mt19937 random( seed );
    BOARD        board;

    auto at = []( double aX, double aY )
    {
        return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
    };

    PCB_SHAPE* outline = new PCB_SHAPE( &board, SHAPE_T::RECTANGLE );
    outline->SetLayer( Edge_Cuts );
    outline->SetStart( at( 0, 0 ) );
    outline->SetEnd( at( SIZE_X, SIZE_Y ) );
    board.Add( outline );

    FOOTPRINT* fp = new FOOTPRINT( &board );
    board.Add( fp );

    // Pads stand on a grid, no two next to each other
    std::set<std::pair<int, int>> used;

    auto place = [&]( double aFromX, double aToX )
    {
        while( true )
        {
            const int x = int( ( aFromX + 1 ) / STEP ) + int( random() % int( ( aToX - aFromX - 2 ) / STEP ) );
            const int y = int( 1 / STEP ) + int( random() % int( ( SIZE_Y - 2 ) / STEP ) );
            bool      free = true;

            for( int dx : { -1, 0, 1 } )
            {
                for( int dy : { -1, 0, 1 } )
                    free = free && !used.contains( { x + dx, y + dy } );
            }

            if( free )
            {
                used.emplace( x, y );
                return at( x * STEP, y * STEP );
            }
        }
    };

    auto pad = [&]( const VECTOR2I& aAt, PCB_LAYER_ID aLayer, NETINFO_ITEM* aNet )
    {
        PAD* p = new PAD( fp );
        p->SetNumber( wxString::Format( wxS( "%d" ), int( fp->Pads().size() ) + 1 ) );
        p->SetAttribute( PAD_ATTRIB::SMD );
        p->SetLayerSet( LSET( { aLayer } ) );
        p->SetSize( PADSTACK::ALL_LAYERS, at( 0.4, 0.4 ) );

        if( aNet )
            p->SetNet( aNet );

        p->SetPosition( aAt );
        fp->Add( p );
    };

    std::vector<BUNDLE> links;
    GIVEN_ROAD          road{ {}, { { F_Cu, SHAPE_LINE_CHAIN( { at( 8, 10 ), at( 15, 10 ), at( 22, 13 ) } ) } } };

    for( int net = 1; net <= LINKS; ++net )
    {
        NETINFO_ITEM* info = new NETINFO_ITEM( &board, wxString::Format( wxS( "N%d" ), net ), net );
        board.Add( info );

        const bool     rides = net <= ON_ROAD;
        const VECTOR2I from = place( 0, rides ? 8 : SIZE_X ), to = place( rides ? 22 : 0, SIZE_X );
        pad( from, F_Cu, info );
        pad( to, net % 2 ? F_Cu : B_Cu, info );
        links.push_back( { { net }, { from }, { to }, { WIDTH } } );

        if( rides )
            road.nets.push_back( net );
    }

    for( int k = 0; k < PARTS; ++k )
        pad( place( 0, SIZE_X ), k % 2 ? F_Cu : B_Cu, nullptr );

    for( int k = 0; k < TRACKS; ++k )
    {
        PCB_TRACK*     track = new PCB_TRACK( &board );
        const VECTOR2I start = place( 0, SIZE_X );
        track->SetStart( start );
        track->SetEnd( start + at( k % 2 ? 1.5 : 0, k % 2 ? 0 : 1.5 ) );
        track->SetLayer( B_Cu );
        track->SetWidth( WIDTH );
        board.Add( track );
    }

    TOPO_MESH                    mesh( board );
    const std::vector<TOPO_PLAN> plans = RouteSketch( mesh, links, CLEARANCE, VIA, {}, {}, { road } );

    struct PIECE
    {
        int net, layer;
        SEG seg;
    };

    std::vector<PIECE> pieces;

    for( size_t i = 0; i < links.size(); ++i )
    {
        if( !plans[i].found )
            continue;

        const std::vector<VECTOR2D>   line = lineOf( mesh, plans[i], links[i] );
        std::set<std::pair<int, int>> over;

        // Along an edge up to the pin it ends at, a way may lie on either side of a via on that edge
        auto along = [&]( size_t aStep, const VECTOR2I& aPin )
        {
            const TOPO_EDGE& e = mesh.Edges()[plans[i].steps[aStep].edge];
            return mesh.Nodes()[e.a].pos == aPin || mesh.Nodes()[e.b].pos == aPin;
        };

        for( size_t k = 0; k + 1 < line.size(); ++k )
        {
            const bool last = k == plans[i].steps.size();

            if( plans[i].steps.empty() || ( !( k == 0 && along( 0, links[i].from[0] ) ) && !( last && along( k - 1, links[i].to[0] ) ) ) )
                pieces.push_back( { links[i].nets[0], last ? int( links[i].nets[0] % 2 == 0 ) : plans[i].steps[k].layer,
                                SEG( VECTOR2I( line[k] ), VECTOR2I( line[k + 1] ) ) } );

            if( !last )
                BOOST_TEST( over.emplace( plans[i].steps[k].edge, plans[i].steps[k].layer ).second, "net " << i + 1 << " goes over an edge twice" );
        }
    }

    for( const PIECE& a : pieces )
    {
        for( const PIECE& b : pieces )
        {
            if( a.net < b.net && a.layer == b.layer )
                BOOST_TEST( !a.seg.Intersects( b.seg ), "nets " << a.net << " and " << b.net << " cross on layer " << a.layer << ": " << a.seg.A.Format() << a.seg.B.Format() << " " << b.seg.A.Format() << b.seg.B.Format() );
        }
    }
}


// A net that has a road in common with others for a part only changes layer where that part ends, though the rest of
// the road would lead it to its pin without
BOOST_AUTO_TEST_CASE( NetChangesLayerWhereItsPartOfARoadEnds )
{
    const int    NETS = 3; // the first one leaves early
    const int    WIDTH = pcbIUScale.mmToIU( 0.2 );
    const int    CLEARANCE = pcbIUScale.mmToIU( 0.15 );
    const int    VIA = pcbIUScale.mmToIU( 0.5 );
    const double ROAD_Y = 18.0, OWN_Y = 14.0, START = 6.0, LEAVES = 26.0, END = 46.0, PIN_STEP = 1.5, NEAR = 1.7;
    const double BELOW_Y = 22.0, BEGINS_Y = 17.0, BRANCH_END = 34.0;
    const int    MIDDLE = 3; // of the seven lanes that a road for one net has

    auto at = []( double aX, double aY )
    {
        return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
    };

    BOARD      board;
    PCB_SHAPE* outline = new PCB_SHAPE( &board, SHAPE_T::RECTANGLE );
    outline->SetLayer( Edge_Cuts );
    outline->SetStart( at( 0, 0 ) );
    outline->SetEnd( at( 52, 36 ) );
    board.Add( outline );

    FOOTPRINT* fp = new FOOTPRINT( &board );
    board.Add( fp );

    auto pin = [&]( NETINFO_ITEM* aNet, const VECTOR2I& aAt, PCB_LAYER_ID aLayer )
    {
        PAD* p = new PAD( fp );
        p->SetNumber( wxString::Format( wxS( "%d" ), int( fp->Pads().size() ) + 1 ) );
        p->SetAttribute( PAD_ATTRIB::SMD );
        p->SetLayerSet( LSET( { aLayer } ) );
        p->SetSize( PADSTACK::ALL_LAYERS, at( 0.5, 0.5 ) );
        p->SetNet( aNet );
        p->SetPosition( aAt );
        fp->Add( p );
        return aAt;
    };

    std::vector<BUNDLE> links;

    for( int i = 0; i < NETS; ++i )
    {
        NETINFO_ITEM* net = new NETINFO_ITEM( &board, wxString::Format( wxS( "N%d" ), i + 1 ), i + 1 );
        board.Add( net );

        const double   y = ROAD_Y + ( i - 1 ) * PIN_STEP;
        const VECTOR2I from = pin( net, at( START - 2.0, y ), B_Cu );
        const VECTOR2I to = pin( net, i ? at( END + 2.0, y ) : at( END + 2.0, ( ROAD_Y + OWN_Y ) / 2 ), i ? B_Cu : F_Cu );

        links.push_back( { { net->GetNetCode() }, { from }, { to }, { WIDTH } } );
    }

    GIVEN_ROAD shared{ { 1, 2, 3 }, { { B_Cu, SHAPE_LINE_CHAIN( { at( START, ROAD_Y ), at( END, ROAD_Y ) } ) } } };
    shared.legs[0].parts[1] = SEG( at( START, ROAD_Y ), at( LEAVES, ROAD_Y ) );

    const GIVEN_ROAD own{ { 1 }, { { F_Cu, SHAPE_LINE_CHAIN( { at( LEAVES, ROAD_Y ), at( LEAVES, OWN_Y ), at( END, OWN_Y ) } ) } } };

    const VECTOR2I below = pin( board.FindNet( 1 ), at( END + 2.0, BELOW_Y ), F_Cu );

    TOPO_MESH   mesh( board );
    LANES_GIVEN found;
    RouteSketch( mesh, links, CLEARANCE, VIA, {}, {}, { shared, own }, &found );

    BOOST_REQUIRE_EQUAL( found.junctions.size(), links.size() );
    BOOST_REQUIRE_EQUAL( found.junctions[0].size(), 1 );
    BOOST_CHECK_LT( ( found.junctions[0][0] - at( LEAVES, ROAD_Y ) ).EuclideanNorm(), pcbIUScale.mmToIU( NEAR ) );

    // A road of its own begins there too, in the lane of the second net: the via stays out of that one, though the way by
    // it is a bit shorter
    GIVEN_ROAD branch{ { 1 }, { { B_Cu, SHAPE_LINE_CHAIN( { at( LEAVES, ROAD_Y ), at( BRANCH_END, ROAD_Y ) } ) } } };
    branch.legs[0].lanes[1] = MIDDLE;

    const GIVEN_ROAD down{ { 1 }, { { F_Cu, SHAPE_LINE_CHAIN( { at( LEAVES, BEGINS_Y ), at( LEAVES, BELOW_Y ), at( END, BELOW_Y ) } ) } } };
    links[0].to[0] = below;

    RouteSketch( mesh, links, CLEARANCE, VIA, {}, {}, { shared, branch, down }, &found );

    BOOST_REQUIRE_EQUAL( found.junctions[0].size(), 1 );

    for( const LANES_GIVEN::LINE& line : found.lines )
    {
        if( line.net == 2 )
            BOOST_CHECK_GE( line.way.Distance( found.junctions[0][0] ), ( VIA + WIDTH ) / 2 + CLEARANCE );
    }
}


// A net's own road that goes on where the net leaves a bus begins in the lane the net has in the bus, not in its middle
BOOST_AUTO_TEST_CASE( BranchBeginsInTheLaneItsNetHasInTheBus )
{
    const int    NETS = 5; // the first one, on the outside of the turn, goes straight on
    const int    WIDTH = pcbIUScale.mmToIU( 0.2 );
    const int    CLEARANCE = pcbIUScale.mmToIU( 0.15 );
    const int    VIA = pcbIUScale.mmToIU( 0.5 );
    const double ROAD_Y = 18.0, START = 6.0, TURNS = 26.0, LEAVES = 27.0, DOWN = 30.0, END = 46.0, PIN_STEP = 1.5;

    auto at = []( double aX, double aY )
    {
        return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
    };

    BOARD      board;
    PCB_SHAPE* outline = new PCB_SHAPE( &board, SHAPE_T::RECTANGLE );
    outline->SetLayer( Edge_Cuts );
    outline->SetStart( at( 0, 0 ) );
    outline->SetEnd( at( 52, 36 ) );
    board.Add( outline );

    FOOTPRINT* fp = new FOOTPRINT( &board );
    board.Add( fp );

    auto pin = [&]( NETINFO_ITEM* aNet, const VECTOR2I& aAt )
    {
        PAD* p = new PAD( fp );
        p->SetNumber( wxString::Format( wxS( "%d" ), int( fp->Pads().size() ) + 1 ) );
        p->SetAttribute( PAD_ATTRIB::SMD );
        p->SetLayerSet( LSET( { F_Cu } ) );
        p->SetSize( PADSTACK::ALL_LAYERS, at( 0.5, 0.5 ) );
        p->SetNet( aNet );
        p->SetPosition( aAt );
        fp->Add( p );
        return aAt;
    };

    std::vector<BUNDLE> links;
    std::vector<int>    codes;

    for( int i = 0; i < NETS; ++i )
    {
        NETINFO_ITEM* net = new NETINFO_ITEM( &board, wxString::Format( wxS( "N%d" ), i + 1 ), i + 1 );
        board.Add( net );

        const double   aside = ( i - NETS / 2 ) * PIN_STEP;
        const VECTOR2I from = pin( net, at( START - 2.0, ROAD_Y + aside ) );
        const VECTOR2I to = pin( net, i ? at( TURNS - aside, DOWN + 2.0 ) : at( END + 2.0, ROAD_Y + aside ) );

        links.push_back( { { net->GetNetCode() }, { from }, { to }, { WIDTH } } );
        codes.push_back( net->GetNetCode() );
    }

    GIVEN_ROAD bus{ codes, { { F_Cu, SHAPE_LINE_CHAIN( { at( START, ROAD_Y ), at( TURNS, ROAD_Y ), at( TURNS, DOWN ) } ) } } };
    bus.legs[0].parts[1] = SEG( at( START, ROAD_Y ), at( TURNS, ROAD_Y ) );

    const GIVEN_ROAD branch{ { 1 }, { { F_Cu, SHAPE_LINE_CHAIN( { at( LEAVES, ROAD_Y ), at( END, ROAD_Y ) } ) } } };

    TOPO_MESH   mesh( board );
    LANES_GIVEN found;
    RouteSketch( mesh, links, CLEARANCE, VIA, {}, {}, { bus, branch }, &found );

    std::vector<int> heights; // of the first net's lanes at their beginnings

    for( const LANES_GIVEN::LINE& line : found.lines )
    {
        if( line.net == 1 )
            heights.push_back( line.way.CPoint( 0 ).y );
    }

    BOOST_REQUIRE_EQUAL( heights.size(), 2 );
    BOOST_CHECK_LT( heights[0], at( 0, ROAD_Y ).y );
    BOOST_CHECK_EQUAL( heights[0], heights[1] );
}


// A link whose pin stands in its lane keeps to the lane from there on; it does not cut the corner that the road has near by
BOOST_AUTO_TEST_CASE( LinkThatBeginsInItsLaneKeepsToItFromThere )
{
    const int    WIDTH = pcbIUScale.mmToIU( 0.2 );
    const int    CLEARANCE = pcbIUScale.mmToIU( 0.15 );
    const int    VIA = pcbIUScale.mmToIU( 0.5 );
    const int    MIDDLE = 3; // of the seven lanes that a road for one net has
    const double START_X = 10.0, START_Y = 10.0, TURN_Y = 12.4, END_X = 36.0, FREE_X = 32.0, ASIDE = 0.25;

    auto at = []( double aX, double aY )
    {
        return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
    };

    BOARD      board;
    PCB_SHAPE* outline = new PCB_SHAPE( &board, SHAPE_T::RECTANGLE );
    outline->SetLayer( Edge_Cuts );
    outline->SetStart( at( 0, 0 ) );
    outline->SetEnd( at( 48, 30 ) );
    board.Add( outline );

    FOOTPRINT* fp = new FOOTPRINT( &board );
    board.Add( fp );

    NETINFO_ITEM* net = new NETINFO_ITEM( &board, wxS( "N1" ), 1 );
    board.Add( net );

    auto pin = [&]( const VECTOR2I& aAt )
    {
        PAD* p = new PAD( fp );
        p->SetNumber( wxString::Format( wxS( "%d" ), int( fp->Pads().size() ) + 1 ) );
        p->SetAttribute( PAD_ATTRIB::SMD );
        p->SetLayerSet( LSET( { F_Cu } ) );
        p->SetSize( PADSTACK::ALL_LAYERS, at( 0.5, 0.5 ) );
        p->SetNet( net );
        p->SetPosition( aAt );
        fp->Add( p );
        return aAt;
    };

    const std::vector<BUNDLE> links{ { { 1 }, { pin( at( START_X, START_Y ) ) }, { pin( at( END_X + 2.0, TURN_Y ) ) }, { WIDTH } } };
    GIVEN_ROAD road{ { 1 }, { { F_Cu, SHAPE_LINE_CHAIN( { at( START_X, START_Y ), at( START_X, TURN_Y ), at( END_X, TURN_Y ) } ) } } };
    road.legs[0].lanes[1] = MIDDLE;

    TOPO_MESH                    mesh( board );
    const std::vector<TOPO_PLAN> plans = RouteSketch( mesh, links, CLEARANCE, VIA, {}, {}, { road } );

    BOOST_REQUIRE( plans[0].found );

    for( const TOPO_PLAN::STEP& step : plans[0].steps )
    {
        const VECTOR2I point( StepPoint( mesh, step ) );

        if( point.x < at( FREE_X, 0 ).x )
            BOOST_CHECK_LT( road.legs[0].line.Distance( point ), pcbIUScale.mmToIU( ASIDE ) );
    }
}


// A road drawn for one net alone is gone to its end, though the net's pin on the other layer lies beside it before that
BOOST_AUTO_TEST_CASE( NetGoesToTheEndOfARoadOfItsOwn )
{
    const int    WIDTH = pcbIUScale.mmToIU( 0.2 );
    const int    CLEARANCE = pcbIUScale.mmToIU( 0.15 );
    const int    VIA = pcbIUScale.mmToIU( 0.5 );
    const double ROAD_Y = 18.0, START = 6.0, END = 40.0, PIN_X = 37.0, PIN_Y = 21.0, GAP = 20.0, ASIDE = 2.0;

    auto at = []( double aX, double aY )
    {
        return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
    };

    BOARD      board;
    PCB_SHAPE* outline = new PCB_SHAPE( &board, SHAPE_T::RECTANGLE );
    outline->SetLayer( Edge_Cuts );
    outline->SetStart( at( 0, 0 ) );
    outline->SetEnd( at( 52, 36 ) );
    board.Add( outline );

    FOOTPRINT* fp = new FOOTPRINT( &board );
    board.Add( fp );

    NETINFO_ITEM* net = new NETINFO_ITEM( &board, wxS( "N1" ), 1 );
    board.Add( net );

    auto pin = [&]( const VECTOR2I& aAt, PCB_LAYER_ID aLayer )
    {
        PAD* p = new PAD( fp );
        p->SetNumber( wxString::Format( wxS( "%d" ), int( fp->Pads().size() ) + 1 ) );
        p->SetAttribute( PAD_ATTRIB::SMD );
        p->SetLayerSet( LSET( { aLayer } ) );
        p->SetSize( PADSTACK::ALL_LAYERS, at( 0.5, 0.5 ) );
        p->SetNet( net );
        p->SetPosition( aAt );
        fp->Add( p );
        return aAt;
    };

    const std::vector<BUNDLE> links{ { { 1 }, { pin( at( START - 2.0, ROAD_Y ), F_Cu ) }, { pin( at( PIN_X, PIN_Y ), B_Cu ) }, { WIDTH } } };
    const GIVEN_ROAD          road{ { 1 }, { { F_Cu, SHAPE_LINE_CHAIN( { at( START, ROAD_Y ), at( END, ROAD_Y ) } ) } } };

    TOPO_MESH  mesh( board );
    LANES_GIVEN found;
    found.pins.push_back( { LSET( { F_Cu } ), LSET( { B_Cu } ) } );
    RouteSketch( mesh, links, CLEARANCE, VIA, {}, {}, { road }, &found );

    BOOST_REQUIRE_EQUAL( found.junctions[0].size(), 1 );
    BOOST_CHECK_EQUAL( found.junctions[0][0], at( END, ROAD_Y ) );

    // The same with the road in two parts that do not touch
    const GIVEN_ROAD part{ { 1 }, { { F_Cu, SHAPE_LINE_CHAIN( { at( START, ROAD_Y ), at( GAP, ROAD_Y ) } ) } } };
    const GIVEN_ROAD rest{ { 1 }, { { F_Cu, SHAPE_LINE_CHAIN( { at( GAP + ASIDE, ROAD_Y + ASIDE ), at( END, ROAD_Y + ASIDE ) } ) } } };

    RouteSketch( mesh, links, CLEARANCE, VIA, {}, {}, { part, rest }, &found );

    BOOST_REQUIRE_EQUAL( found.junctions[0].size(), 1 );
    BOOST_CHECK_EQUAL( found.junctions[0][0], at( END, ROAD_Y + ASIDE ) );

    // With a road of its own across the gap on the other layer it takes that one
    const GIVEN_ROAD hop{ { 1 }, { { B_Cu, SHAPE_LINE_CHAIN( { at( GAP, ROAD_Y ), at( GAP + ASIDE, ROAD_Y + ASIDE ) } ) } } };

    RouteSketch( mesh, links, CLEARANCE, VIA, {}, {}, { part, rest, hop }, &found );

    BOOST_CHECK_EQUAL( found.junctions[0].size(), 3 );

    // The same where that road was drawn beside a bus that goes on past its end
    const double   BUS_END = 48.0, PITCH = 0.5;
    const GIVEN_ROAD::LEG bus{ F_Cu, SHAPE_LINE_CHAIN( { at( START, ROAD_Y ), at( BUS_END, ROAD_Y ) } ), {}, {},
                               { { 1, SEG( at( START, ROAD_Y ), at( END, ROAD_Y ) ) } } };

    RouteSketch( mesh, links, CLEARANCE, VIA, {}, {}, { GIVEN_ROAD{ { 1, 2, 3 }, { bus }, { { 1 }, { 2, 3 } } } }, &found );

    BOOST_REQUIRE_EQUAL( found.junctions[0].size(), 1 );
    BOOST_CHECK_EQUAL( found.junctions[0][0].x, at( END, ROAD_Y ).x );
    BOOST_CHECK_LE( std::abs( found.junctions[0][0].y - at( END, ROAD_Y ).y ), pcbIUScale.mmToIU( 2 * PITCH ) );
}


// One net of a bus goes on by a road of its own on the other layer that begins a little farther on: it changes over where
// that road begins, off the lanes of the others
BOOST_AUTO_TEST_CASE( NetChangesLayerWhereItsOwnRoadBegins )
{
    const int    NETS = 3;
    const int    WIDTH = pcbIUScale.mmToIU( 0.2 );
    const int    CLEARANCE = pcbIUScale.mmToIU( 0.15 );
    const int    VIA = pcbIUScale.mmToIU( 0.5 );
    const double ROAD_Y = 18.0, START = 6.0, GAP = 20.0, OWN_X = 22.0, OWN_Y = 16.0, END = 40.0;

    auto at = []( double aX, double aY )
    {
        return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
    };

    BOARD      board;
    PCB_SHAPE* outline = new PCB_SHAPE( &board, SHAPE_T::RECTANGLE );
    outline->SetLayer( Edge_Cuts );
    outline->SetStart( at( 0, 0 ) );
    outline->SetEnd( at( 52, 36 ) );
    board.Add( outline );

    FOOTPRINT* fp = new FOOTPRINT( &board );
    board.Add( fp );

    auto pin = [&]( int aNet, const VECTOR2I& aAt, PCB_LAYER_ID aLayer )
    {
        PAD* p = new PAD( fp );
        p->SetNumber( wxString::Format( wxS( "%d" ), int( fp->Pads().size() ) + 1 ) );
        p->SetAttribute( PAD_ATTRIB::SMD );
        p->SetLayerSet( LSET( { aLayer } ) );
        p->SetSize( PADSTACK::ALL_LAYERS, at( 0.3, 0.3 ) );
        p->SetNetCode( aNet );
        p->SetPosition( aAt );
        fp->Add( p );
        return aAt;
    };

    std::vector<BUNDLE> links;
    LANES_GIVEN         found;

    for( int n = 1; n <= NETS; ++n )
    {
        const double y = ROAD_Y + 0.5 * ( n - 2 );

        board.Add( new NETINFO_ITEM( &board, wxString::Format( "N%d", n ), n ) );
        links.push_back( { { n }, { pin( n, at( START - 2, y ), F_Cu ) },
                           { n == 1 ? pin( n, at( END + 2, OWN_Y ), B_Cu ) : pin( n, at( GAP + 4, y ), F_Cu ) }, { WIDTH } } );
        found.pins.push_back( { LSET( { F_Cu } ), LSET( { n == 1 ? B_Cu : F_Cu } ) } );
    }

    const GIVEN_ROAD bus{ { 1, 2, 3 }, { { F_Cu, SHAPE_LINE_CHAIN( { at( START, ROAD_Y ), at( GAP, ROAD_Y ) } ) } } };
    const GIVEN_ROAD own{ { 1 }, { { B_Cu, SHAPE_LINE_CHAIN( { at( OWN_X, OWN_Y ), at( END, OWN_Y ) } ) } } };

    TOPO_MESH mesh( board );
    RouteSketch( mesh, links, CLEARANCE, VIA, {}, {}, { bus, own }, &found );

    BOOST_REQUIRE_EQUAL( found.junctions[0].size(), 1 );
    BOOST_CHECK_EQUAL( found.junctions[0][0], at( OWN_X, OWN_Y ) );
    BOOST_CHECK( found.junctions[1].empty() );
    BOOST_CHECK( found.junctions[2].empty() );
}


// A road turns down into the next one, but they end short of each other and the second carries other nets too, so its
// lanes lie aside.  The nets run on in their lanes to where those meet, though the way straight over the gap is shorter
BOOST_AUTO_TEST_CASE( NetsKeepTheirLanesOverAGapBetweenTwoRoads )
{
    const int NETS = 3;
    const int WIDTH = pcbIUScale.mmToIU( 0.2 );
    const int CLEARANCE = pcbIUScale.mmToIU( 0.15 );
    const int VIA = pcbIUScale.mmToIU( 0.5 );
    const int NEAR = pcbIUScale.mmToIU( 0.5 );

    auto at = []( double aX, double aY )
    {
        return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
    };

    BOARD      board;
    PCB_SHAPE* outline = new PCB_SHAPE( &board, SHAPE_T::RECTANGLE );
    outline->SetLayer( Edge_Cuts );
    outline->SetStart( at( 0, 0 ) );
    outline->SetEnd( at( 50, 50 ) );
    board.Add( outline );

    FOOTPRINT* fp = new FOOTPRINT( &board );
    board.Add( fp );

    std::vector<BUNDLE> links;
    std::vector<int>    nets;

    auto link = [&]( const VECTOR2I& aFrom, const VECTOR2I& aTo )
    {
        NETINFO_ITEM* net = new NETINFO_ITEM( &board, wxString::Format( wxS( "N%d" ), int( nets.size() ) ) );
        board.Add( net );

        for( const VECTOR2I& pos : { aFrom, aTo } )
        {
            ::PAD* p = new ::PAD( fp );
            p->SetNumber( wxString::Format( wxS( "%d" ), int( fp->Pads().size() ) + 1 ) );
            p->SetAttribute( PAD_ATTRIB::SMD );
            p->SetLayerSet( LSET( { F_Cu } ) );
            p->SetSize( PADSTACK::ALL_LAYERS, at( 0.4, 0.4 ) );
            p->SetNet( net );
            p->SetPosition( pos );
            fp->Add( p );
        }

        links.push_back( { { net->GetNetCode() }, { aFrom }, { aTo }, { WIDTH } } );
        nets.push_back( net->GetNetCode() );
    };

    for( int i = 0; i < NETS; ++i )
        link( at( 4, 15 + i ), at( 29 - i, 46 ) );

    for( int i = 0; i < 2; ++i )
        link( at( 22 + i, 24 ), at( 25 + i, 46 ) );

    const std::vector<GIVEN_ROAD> roads = {
        { { nets[0], nets[1], nets[2] }, { { F_Cu, SHAPE_LINE_CHAIN( { at( 6, 16 ), at( 24, 16 ) } ) } } },
        { nets, { { F_Cu, SHAPE_LINE_CHAIN( { at( 25.6, 19 ), at( 25.6, 42 ) } ) } } }
    };

    TOPO_MESH                    mesh( board );
    LANES_GIVEN                  found;
    const std::vector<TOPO_PLAN> plans = RouteSketch( mesh, links, CLEARANCE, VIA, {}, {}, roads, &found );

    for( int i = 0; i < NETS; ++i )
    {
        std::vector<SHAPE_LINE_CHAIN> ways;

        for( const LANES_GIVEN::LINE& line : found.lines )
        {
            if( line.net == nets[i] )
                ways.push_back( line.way );
        }

        BOOST_REQUIRE_EQUAL( ways.size(), 2 );
        BOOST_CHECK_EQUAL( ways[0].CLastPoint(), ways[1].CPoint( 0 ) );

        BOOST_REQUIRE( plans[i].found );
        BOOST_CHECK( plans[i].vias.empty() );

        SHAPE_LINE_CHAIN line;

        for( const VECTOR2D& p : lineOf( mesh, plans[i], links[i] ) )
            line.Append( KiROUND( p.x ), KiROUND( p.y ) );

        BOOST_CHECK_LE( line.Distance( ways[0].CLastPoint() ), NEAR );
    }
}


// A bus turns off just before it is ahead of a pin on the other layer: the lane the pin gets on to goes on round the turn, for
// the pin looks straight onto it there
BOOST_AUTO_TEST_CASE( PinLooksOntoTheLaneBehindATurnOfItsBus )
{
    const int    NETS = 2;
    const int    WIDTH = pcbIUScale.mmToIU( 0.2 );
    const int    CLEARANCE = pcbIUScale.mmToIU( 0.15 );
    const int    VIA = pcbIUScale.mmToIU( 0.5 );
    const double ROAD_Y = 18.0, START = 6.0, TURN = 20.0, FAR = 10.0, PIN_X = 20.6, PIN_Y = 16.5;

    auto at = []( double aX, double aY )
    {
        return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
    };

    BOARD      board;
    PCB_SHAPE* outline = new PCB_SHAPE( &board, SHAPE_T::RECTANGLE );
    outline->SetLayer( Edge_Cuts );
    outline->SetStart( at( 0, 0 ) );
    outline->SetEnd( at( 52, 36 ) );
    board.Add( outline );

    FOOTPRINT* fp = new FOOTPRINT( &board );
    board.Add( fp );

    auto pin = [&]( int aNet, const VECTOR2I& aAt, PCB_LAYER_ID aLayer )
    {
        PAD* p = new PAD( fp );
        p->SetNumber( wxString::Format( wxS( "%d" ), int( fp->Pads().size() ) + 1 ) );
        p->SetAttribute( PAD_ATTRIB::SMD );
        p->SetLayerSet( LSET( { aLayer } ) );
        p->SetSize( PADSTACK::ALL_LAYERS, at( 0.3, 0.3 ) );
        p->SetNetCode( aNet );
        p->SetPosition( aAt );
        fp->Add( p );
        return aAt;
    };

    std::vector<BUNDLE> links;
    LANES_GIVEN         found;

    for( int n = 1; n <= NETS; ++n )
    {
        const double aside = 0.5 * n - 0.75;

        board.Add( new NETINFO_ITEM( &board, wxString::Format( "N%d", n ), n ) );
        links.push_back( { { n }, { pin( n, at( START - 2, ROAD_Y + aside ), F_Cu ) },
                           { pin( n, at( TURN + FAR + 2 - aside, ROAD_Y + FAR + 2 + aside ), F_Cu ) }, { WIDTH } } );
        found.pins.push_back( { LSET( { F_Cu } ), LSET( { F_Cu } ) } );
    }

    links.push_back( { { 1 }, { pin( 1, at( PIN_X, PIN_Y ), B_Cu ) }, { links[0].from[0] }, { WIDTH } } );
    found.pins.push_back( { LSET( { B_Cu } ), LSET( { F_Cu } ) } );

    const GIVEN_ROAD before{ { 1, 2 }, { { F_Cu, SHAPE_LINE_CHAIN( { at( START, ROAD_Y ), at( TURN, ROAD_Y ) } ) } } };
    const GIVEN_ROAD after{ { 1, 2 }, { { F_Cu, SHAPE_LINE_CHAIN( { at( TURN, ROAD_Y ), at( TURN + FAR, ROAD_Y + FAR ) } ) } } };

    TOPO_MESH mesh( board );
    RouteSketch( mesh, links, CLEARANCE, VIA, {}, {}, { before, after }, &found );

    const SHAPE_LINE_CHAIN& lane = found.entries.back()[0];

    BOOST_REQUIRE_GE( lane.PointCount(), 2 );
    BOOST_CHECK_LT( lane.BBox().GetLeft(), at( TURN, 0 ).x );
    BOOST_CHECK_GT( lane.BBox().GetRight(), at( PIN_X, 0 ).x );
}


// Two points of one net can lie at almost the same place, a via and the branch beside it or two vias of a pin row:
// the thin triangle between them does not hold a via that has to make room
BOOST_AUTO_TEST_CASE( DrawnViaMakesRoomForTwoPointsAtOnePlace )
{
    const int    WIDTH = pcbIUScale.mmToIU( 0.2 );
    const int    CLEARANCE = pcbIUScale.mmToIU( 0.15 );
    const int    VIA = pcbIUScale.mmToIU( 0.5 );
    const int    DRILL = pcbIUScale.mmToIU( 0.3 );
    const int    APART = 250; // of the two points, in nm
    const double SHORT = 0.6; // from the planned via to them, in mm: 0.05 less than it needs

    auto at = []( double aX, double aY )
    {
        return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
    };

    BOARD      board;
    PCB_SHAPE* outline = new PCB_SHAPE( &board, SHAPE_T::RECTANGLE );
    outline->SetLayer( Edge_Cuts );
    outline->SetStart( at( 0, 0 ) );
    outline->SetEnd( at( 40, 40 ) );
    board.Add( outline );

    FOOTPRINT* fp = new FOOTPRINT( &board );
    board.Add( fp );

    NETINFO_ITEM* own = new NETINFO_ITEM( &board, wxS( "N1" ), 1 );
    NETINFO_ITEM* other = new NETINFO_ITEM( &board, wxS( "N2" ), 2 );
    board.Add( own );
    board.Add( other );

    auto pad = [&]( const VECTOR2I& aAt, PCB_LAYER_ID aLayer )
    {
        PAD* p = new PAD( fp );
        p->SetNumber( wxString::Format( wxS( "%d" ), int( fp->Pads().size() ) + 1 ) );
        p->SetAttribute( PAD_ATTRIB::SMD );
        p->SetLayerSet( LSET( { aLayer } ) );
        p->SetShape( PADSTACK::ALL_LAYERS, PAD_SHAPE::RECTANGLE );
        p->SetSize( PADSTACK::ALL_LAYERS, at( 0.4, 0.4 ) );
        p->SetNet( own );
        p->SetPosition( aAt );
        fp->Add( p );
    };

    const VECTOR2I from = at( 17, 19 ), to = at( 23, 19 ), there = at( 20, 20 );

    pad( from, F_Cu );
    pad( to, B_Cu );

    for( int k : { 0, 1 } )
    {
        PCB_VIA* via = new PCB_VIA( &board );
        via->SetPosition( there + VECTOR2I( k * APART, 0 ) );
        via->SetWidth( PADSTACK::ALL_LAYERS, VIA );
        via->SetDrill( DRILL );
        via->SetNet( other );
        board.Add( via );
    }

    // The link's via on an edge that goes up from them
    TOPO_MESH mesh( board );
    int       edge = -1;
    bool      back = false;

    for( size_t e = 0; e < mesh.Edges().size(); ++e )
    {
        const VECTOR2I a = mesh.Nodes()[mesh.Edges()[e].a].pos, b = mesh.Nodes()[mesh.Edges()[e].b].pos;
        const VECTOR2I way = a == there ? b - a : a - b;

        if( ( a == there || b == there ) && -way.y > 2 * std::abs( way.x ) )
        {
            edge = int( e );
            back = b == there;
        }
    }

    BOOST_REQUIRE( edge >= 0 );

    const int  length = ( mesh.Nodes()[mesh.Edges()[edge].a].pos - mesh.Nodes()[mesh.Edges()[edge].b].pos ).EuclideanNorm();
    const int  slot = back ? length - pcbIUScale.mmToIU( SHORT ) : pcbIUScale.mmToIU( SHORT );
    const int  top = 0, bottom = mesh.LayerCount() - 1;
    TOPO_PLAN  plan;

    plan.steps = { { edge, top, { 1 }, slot, slot } };
    plan.changes = { { -1, top, bottom, { 1 } } };
    plan.changeAt = { 1 };
    plan.found = true;

    const std::vector<DRAWN_LINK> drawn = DrawPlan( mesh, { { { 1 }, { from }, { to }, { WIDTH } } }, { plan }, CLEARANCE, VIA );

    BOOST_REQUIRE( drawn[0].drawn );
    BOOST_REQUIRE( !drawn[0].vias.empty() );

    for( const VECTOR2I& via : drawn[0].vias )
        BOOST_CHECK_GE( ( via - there ).EuclideanNorm(), VIA + CLEARANCE - pcbIUScale.mmToIU( 0.001 ) );
}


// A road that runs beside a wider one, leaves it for a while and comes back is one with it at both places.  Only what lies
// between them stays a road of its own
BOOST_AUTO_TEST_CASE( RoadThatComesBackJoinsAtBothPlaces )
{
    const int    PITCH = pcbIUScale.mmToIU( 0.5 );
    const double ROAD_Y = 10.0, OWN_Y = 11.0, AWAY_Y = 15.0;
    const double LEAVE = 8.0, BACK = 28.0, END = 32.0, SLANT = 4.0; // it comes back for less than would make them one

    auto at = []( double aX, double aY )
    {
        return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
    };

    for( bool fromBack : { false, true } ) // which end it was drawn from does not matter
    {
        std::vector<GIVEN_ROAD> roads = {
            { { 1, 2 }, { { F_Cu, SHAPE_LINE_CHAIN( { at( 0, ROAD_Y ), at( END, ROAD_Y ) } ) } } },
            { { 3 }, { { F_Cu, SHAPE_LINE_CHAIN( { at( 0, OWN_Y ), at( LEAVE, OWN_Y ), at( LEAVE + SLANT, AWAY_Y ),
                                                   at( BACK - SLANT, AWAY_Y ), at( BACK, OWN_Y ), at( END, OWN_Y ) } ) } } }
        };

        if( fromBack )
            roads[1].legs[0].line = roads[1].legs[0].line.Reverse();

        JoinRoads( roads, PITCH );

        BOOST_REQUIRE_EQUAL( roads.size(), 2 );
        BOOST_CHECK_EQUAL( roads[0].nets.size(), 3 );
        BOOST_CHECK( roads[0].legs[0].parts.empty() ); // it is there at both ends of it
        BOOST_REQUIRE_EQUAL( roads[1].legs.size(), 1 );

        const BOX2I left = roads[1].legs[0].line.BBox();
        BOOST_CHECK_GE( left.GetLeft(), at( LEAVE, 0 ).x );
        BOOST_CHECK_LE( left.GetRight(), at( BACK, 0 ).x );
        BOOST_CHECK_EQUAL( left.GetBottom(), at( 0, AWAY_Y ).y );
    }
}


// Where a net of a joined road does not run, its lane takes no room: the others may pass a place too narrow for all
BOOST_AUTO_TEST_CASE( RoadTakesTheRoomOfTheNetsThatRunThere )
{
    const int WIDTH = pcbIUScale.mmToIU( 0.2 );
    const int CLEARANCE = pcbIUScale.mmToIU( 0.15 );
    const int PITCH = pcbIUScale.mmToIU( 0.5 );
    BOARD     board;

    auto at = []( double aX, double aY )
    {
        return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
    };

    FOOTPRINT* fp = new FOOTPRINT( &board );
    board.Add( fp );

    // Between them there is room from 8.65 to 10.25 for the middle of a track
    for( const auto& [y, height] : { std::pair( 6.4, 4.0 ), std::pair( 12.5, 4.0 ) } )
    {
        PAD* pad = new PAD( fp );
        pad->SetAttribute( PAD_ATTRIB::SMD );
        pad->SetLayerSet( LSET( { F_Cu } ) );
        pad->SetShape( PADSTACK::ALL_LAYERS, PAD_SHAPE::RECTANGLE );
        pad->SetSize( PADSTACK::ALL_LAYERS, at( 1, height ) );
        pad->SetPosition( at( 10, y ) );
        fp->Add( pad );
    }

    // Net 3 runs along the first piece only, on one side of the others or on the other
    for( bool below : { false, true } )
    {
        GIVEN_ROAD road{ { 1, 2, 3 }, { { F_Cu, SHAPE_LINE_CHAIN( { at( 0, 0 ), at( 0, 9 ), at( 20, 9 ) } ) } } };

        for( int net : { 1, 2 } )
            road.legs[0].sides.push_back( below ? std::pair( 3, net ) : std::pair( net, 3 ) );

        road.legs[0].parts[3] = SEG( at( 0, 0 ), at( 0, 7 ) );

        std::vector<GIVEN_ROAD> roads = { road };
        SquareRoads( roads, board, WIDTH, CLEARANCE, PITCH );

        // The lanes of the two lie at 9 and 9.5 both ways
        BOOST_CHECK_EQUAL( roads[0].legs[0].line.CLastPoint().y, at( 0, below ? 9 : 9.5 ).y );
    }
}


// The room between two parts seldom lies whole millimetres from where a road was drawn
BOOST_AUTO_TEST_CASE( RoadFindsTheRoomBetweenTwoParts )
{
    const int WIDTH = pcbIUScale.mmToIU( 0.2 );
    const int CLEARANCE = pcbIUScale.mmToIU( 0.15 );
    const int PITCH = pcbIUScale.mmToIU( 0.5 );
    BOARD     board;

    auto at = []( double aX, double aY )
    {
        return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
    };

    FOOTPRINT* fp = new FOOTPRINT( &board );
    board.Add( fp );

    // Between them there is room from 9.35 to 9.65 for the middle of a track
    for( double y : { 7.1, 11.9 } )
    {
        PAD* pad = new PAD( fp );
        pad->SetAttribute( PAD_ATTRIB::SMD );
        pad->SetLayerSet( LSET( { F_Cu } ) );
        pad->SetShape( PADSTACK::ALL_LAYERS, PAD_SHAPE::RECTANGLE );
        pad->SetSize( PADSTACK::ALL_LAYERS, at( 1, 4 ) );
        pad->SetPosition( at( 10, y ) );
        fp->Add( pad );
    }

    std::vector<GIVEN_ROAD> roads = { { { 1 }, { { F_Cu, SHAPE_LINE_CHAIN( { at( 0, 9 ), at( 20, 9 ) } ) } } } };
    SquareRoads( roads, board, WIDTH, CLEARANCE, PITCH );

    BOOST_REQUIRE_EQUAL( roads[0].legs[0].line.PointCount(), 2 );
    BOOST_CHECK_EQUAL( roads[0].legs[0].line.CPoint( 0 ).y, at( 0, 9.5 ).y );
    BOOST_CHECK_EQUAL( roads[0].legs[0].line.CLastPoint().y, at( 0, 9.5 ).y );
}


// A net that has a road of its own to a pin off the bus leaves the bus where that road does: the way its link found first,
// straight across from beside the pin, says nothing about its side
BOOST_AUTO_TEST_CASE( NetWithABranchRoadToItsPinLeavesTheRoadWhereThatDoes )
{
    const int    WIDTH = pcbIUScale.mmToIU( 0.2 );
    const int    CLEARANCE = pcbIUScale.mmToIU( 0.15 );
    const int    VIA = pcbIUScale.mmToIU( 0.5 );
    const double ROAD_X = 25.0, TOP = 8.0, BOTTOM = 34.0, APART = 2.0, PAST = 1.5, FAR = 4.0, FAR_Y = 16.0, BRANCH_Y = 30.0;

    auto at = []( double aX, double aY )
    {
        return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
    };

    for( int side : { -1, 1 } ) // of the pin off the bus
    {
        BOARD      board;
        PCB_SHAPE* outline = new PCB_SHAPE( &board, SHAPE_T::RECTANGLE );
        outline->SetLayer( Edge_Cuts );
        outline->SetStart( at( 0, 0 ) );
        outline->SetEnd( at( 50, 42 ) );
        board.Add( outline );

        FOOTPRINT* fp = new FOOTPRINT( &board );
        board.Add( fp );

        std::vector<BUNDLE> links;
        LANES_GIVEN         found;
        GIVEN_ROAD          road{ { 1, 2 }, { { F_Cu, SHAPE_LINE_CHAIN( { at( ROAD_X, TOP ), at( ROAD_X, BOTTOM ) } ) } } };
        GIVEN_ROAD          branch{ { 1, 2 }, { { B_Cu, SHAPE_LINE_CHAIN( { at( ROAD_X, BRANCH_Y ), at( ROAD_X + side * FAR, BRANCH_Y ),
                                                                           at( ROAD_X + side * FAR, FAR_Y + PAST ) } ) } } };

        for( int code : road.nets )
            board.Add( new NETINFO_ITEM( &board, wxString::Format( wxS( "N%d" ), code ), code ) );

        auto pad = [&]( const VECTOR2I& aAt, PCB_LAYER_ID aLayer, int aNet )
        {
            PAD* p = new PAD( fp );
            p->SetNumber( wxString::Format( wxS( "%d" ), int( fp->Pads().size() ) + 1 ) );
            p->SetAttribute( PAD_ATTRIB::SMD );
            p->SetLayerSet( LSET( { aLayer } ) );
            p->SetShape( PADSTACK::ALL_LAYERS, PAD_SHAPE::RECTANGLE );
            p->SetSize( PADSTACK::ALL_LAYERS, at( 0.25, 0.5 ) );
            p->SetNetCode( aNet );
            p->SetPosition( aAt );
            fp->Add( p );
            return p;
        };

        auto link = [&]( int aNet, const PAD* aFrom, const PAD* aTo )
        {
            links.push_back( { { aNet }, { aFrom->GetPosition() }, { aTo->GetPosition() }, { WIDTH } } );
            found.pins.push_back( { aFrom->GetLayerSet(), aTo->GetLayerSet() } );
            found.pads.push_back( { aFrom, aTo } );
        };

        // At the bottom the first net lies on the side away from the pin off the bus
        for( int code : road.nets )
        {
            const int  aside = code == 1 ? -side : side;
            const PAD* top = pad( at( ROAD_X + aside * APART, TOP - PAST ), B_Cu, code );

            link( code, top, pad( at( ROAD_X + aside * APART, BOTTOM + PAST ), B_Cu, code ) );

            if( code == 1 )
                link( code, top, pad( at( ROAD_X + side * FAR, FAR_Y ), F_Cu, code ) );
        }

        TOPO_MESH mesh( board );
        RouteSketch( mesh, links, CLEARANCE, VIA, {}, {}, { road, branch }, &found );

        std::map<int, int> laneX;

        for( const LANES_GIVEN::LINE& line : found.lines )
        {
            if( line.way.CPoint( 0 ).x == line.way.CLastPoint().x && std::abs( line.way.CPoint( 0 ).x - at( ROAD_X, 0 ).x ) < at( APART, 0 ).x )
                laneX[line.net] = line.way.CPoint( 0 ).x;
        }

        BOOST_REQUIRE_EQUAL( laneX.size(), road.nets.size() );
        BOOST_CHECK_EQUAL( laneX[1] < laneX[2], side > 0 );
    }
}


// Pads lie under a road, on the other layer, and the way round them is empty: it was drawn there, so its nets keep to it
BOOST_AUTO_TEST_CASE( NetsKeepToTheirRoadAmongPads )
{
    const int    NETS = 5;
    const int    WIDTH = pcbIUScale.mmToIU( 0.2 );
    const int    CLEARANCE = pcbIUScale.mmToIU( 0.15 );
    const int    VIA = pcbIUScale.mmToIU( 0.5 );
    const int    PIN_SIZE = pcbIUScale.mmToIU( 0.25 );
    const double MIDDLE = 20.0;
    const double LANE_STEP = 0.5;
    const double ROAD_ASIDE = NETS * LANE_STEP / 2;
    const double ROAD_LENGTH = 8.0; // it ends at its pins
    const double FIRST = MIDDLE - ROAD_LENGTH / 2, LAST = MIDDLE + ROAD_LENGTH / 2;
    const double PAD_STEP = 1.0;
    const double PAD_ASIDE = 1.0; // within the road, on the other layer

    auto at = []( double aX, double aY )
    {
        return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
    };

    BOARD      board;
    PCB_SHAPE* outline = new PCB_SHAPE( &board, SHAPE_T::RECTANGLE );
    outline->SetLayer( Edge_Cuts );
    outline->SetStart( at( 0, 0 ) );
    outline->SetEnd( at( 2 * MIDDLE, 2 * MIDDLE ) );
    board.Add( outline );

    FOOTPRINT* fp = new FOOTPRINT( &board );
    board.Add( fp );

    auto pad = [&]( const VECTOR2I& aAt, NETINFO_ITEM* aNet, PCB_LAYER_ID aLayer )
    {
        PAD* p = new PAD( fp );
        p->SetNumber( wxString::Format( wxS( "%d" ), int( fp->Pads().size() ) + 1 ) );
        p->SetAttribute( PAD_ATTRIB::SMD );
        p->SetLayerSet( LSET( { aLayer } ) );
        p->SetShape( PADSTACK::ALL_LAYERS, PAD_SHAPE::RECTANGLE );
        p->SetSize( PADSTACK::ALL_LAYERS, VECTOR2I( PIN_SIZE, PIN_SIZE ) );

        if( aNet )
            p->SetNet( aNet );

        p->SetPosition( aAt );
        fp->Add( p );
    };

    std::vector<BUNDLE> links;
    std::vector<int>    nets;

    for( int i = 0; i < NETS; ++i )
    {
        NETINFO_ITEM* net = new NETINFO_ITEM( &board, wxString::Format( wxS( "N%d" ), i + 1 ), i + 1 );
        board.Add( net );

        const double   y = MIDDLE + ( i - ( NETS - 1 ) / 2.0 ) * LANE_STEP;
        const VECTOR2I from = at( FIRST, y ), to = at( LAST, y );
        pad( from, net, F_Cu );
        pad( to, net, F_Cu );
        links.push_back( { { net->GetNetCode() }, { from }, { to }, { WIDTH } } );
        nets.push_back( net->GetNetCode() );
    }

    for( double x = FIRST + PAD_STEP; x < LAST; x += PAD_STEP )
    {
        for( double aside : { -PAD_ASIDE, PAD_ASIDE } )
            pad( at( x, MIDDLE + aside ), nullptr, B_Cu );
    }

    const GIVEN_ROAD       road{ nets, { { F_Cu, SHAPE_LINE_CHAIN( { at( FIRST, MIDDLE ), at( LAST, MIDDLE ) } ) } } };
    TOPO_MESH              mesh( board );
    std::vector<TOPO_PLAN> plans = RouteSketch( mesh, links, CLEARANCE, VIA, {}, {}, { road } );

    for( int i = 0; i < NETS; ++i )
    {
        BOOST_REQUIRE( plans[i].found );

        for( const TOPO_PLAN::STEP& step : plans[i].steps )
        {
            const TOPO_EDGE& edge = mesh.Edges()[step.edge];
            const VECTOR2I   mid = ( mesh.Nodes()[edge.a].pos + mesh.Nodes()[edge.b].pos ) / 2;
            BOOST_TEST( std::abs( mid.y - at( 0, MIDDLE ).y ) < at( 0, ROAD_ASIDE ).y,
                        "net " << i << " leaves its road at " << pcbIUScale.IUTomm( mid.x ) << "," << pcbIUScale.IUTomm( mid.y ) );
        }
    }
}


// A net whose road is walled off goes round the wall beside it, not another way across the board, though that costs less:
// here along its second road, which ends far from the pin but nearly free
BOOST_AUTO_TEST_CASE( NetStepsRoundAWallOnItsRoad )
{
    const int    WIDTH = pcbIUScale.mmToIU( 0.2 );
    const int    CLEARANCE = pcbIUScale.mmToIU( 0.15 );
    const int    VIA = pcbIUScale.mmToIU( 0.5 );
    const double ROAD_Y = 12.0, OTHER_Y = 28.0;
    const double WALL_FROM = 14.0, WALL_TO = 36.0, WALL_ASIDE = 2.4, WALL_STEP = 0.6; // wider than the road, not than a step beside it
    const double FAR_ASIDE = 7.0; // from the road: beside it no longer

    auto at = []( double aX, double aY )
    {
        return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
    };

    BOARD      board;
    PCB_SHAPE* outline = new PCB_SHAPE( &board, SHAPE_T::RECTANGLE );
    outline->SetLayer( Edge_Cuts );
    outline->SetStart( at( 0, 0 ) );
    outline->SetEnd( at( 50, 40 ) );
    board.Add( outline );

    FOOTPRINT* fp = new FOOTPRINT( &board );
    board.Add( fp );

    auto pad = [&]( const VECTOR2I& aAt, NETINFO_ITEM* aNet, const LSET& aLayers )
    {
        PAD* p = new PAD( fp );
        p->SetNumber( wxString::Format( wxS( "%d" ), int( fp->Pads().size() ) + 1 ) );
        p->SetAttribute( PAD_ATTRIB::SMD );
        p->SetLayerSet( aLayers );
        p->SetShape( PADSTACK::ALL_LAYERS, PAD_SHAPE::RECTANGLE );
        p->SetSize( PADSTACK::ALL_LAYERS, at( 0.5, 0.5 ) );

        if( aNet )
            p->SetNet( aNet );

        p->SetPosition( aAt );
        fp->Add( p );
    };

    NETINFO_ITEM* net = new NETINFO_ITEM( &board, wxS( "N1" ), 1 );
    board.Add( net );

    const VECTOR2I from = at( 4, ROAD_Y ), to = at( 46, ROAD_Y );
    pad( from, net, LSET( { F_Cu } ) );
    pad( to, net, LSET( { F_Cu } ) );

    for( double x = WALL_FROM; x <= WALL_TO; x += WALL_STEP )
    {
        for( double aside = -WALL_ASIDE; aside <= WALL_ASIDE + WALL_STEP / 2; aside += WALL_STEP )
            pad( at( x, ROAD_Y + aside ), nullptr, LSET( { F_Cu, B_Cu } ) );
    }

    const std::vector<BUNDLE>     links{ { { 1 }, { from }, { to }, { WIDTH } } };
    const std::vector<GIVEN_ROAD> roads{ { { 1 }, { { F_Cu, SHAPE_LINE_CHAIN( { at( 8, ROAD_Y ), at( 42, ROAD_Y ) } ) } } },
                                         { { 1 }, { { F_Cu, SHAPE_LINE_CHAIN( { at( 5, ROAD_Y + 2 ), at( 5, OTHER_Y ), at( 45, OTHER_Y ) } ) } } } };

    TOPO_MESH                    mesh( board );
    const std::vector<TOPO_PLAN> plans = RouteSketch( mesh, links, CLEARANCE, VIA, {}, {}, roads );
    BOOST_REQUIRE( plans[0].found );

    for( const TOPO_PLAN::STEP& step : plans[0].steps )
        BOOST_CHECK_MESSAGE( std::abs( StepPoint( mesh, step ).y - pcbIUScale.mmToIU( ROAD_Y ) ) < pcbIUScale.mmToIU( FAR_ASIDE ),
                             "goes by " << StepPoint( mesh, step ).x / 1e6 << " " << StepPoint( mesh, step ).y / 1e6 );
}


// Pins nearer to each other than to the road of their net are joined past it, and the farther one hangs on the nearer:
// one way from the road serves both
BOOST_AUTO_TEST_CASE( PinsNearerThanTheirRoadAreNeighbours )
{
    const int    WIDTH = pcbIUScale.mmToIU( 0.2 );
    const int    CLEARANCE = pcbIUScale.mmToIU( 0.15 );
    const double ROAD_Y = 5.0, PINS_Y = 12.0, NEARER_Y = 11.8;
    const double PIN_X = 14.0, NEAR_X = 18.0, FAR_X = 44.0;
    const double DETOUR = 1.5; ///< a way longer than this times the straight one is no neighbour's

    auto at = []( double aX, double aY )
    {
        return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
    };

    BOARD      board;
    PCB_SHAPE* outline = new PCB_SHAPE( &board, SHAPE_T::RECTANGLE );
    outline->SetLayer( Edge_Cuts );
    outline->SetStart( at( 0, 0 ) );
    outline->SetEnd( at( 50, 40 ) );
    board.Add( outline );

    FOOTPRINT* fp = new FOOTPRINT( &board );
    board.Add( fp );

    NETINFO_ITEM* net = new NETINFO_ITEM( &board, wxS( "N1" ), 1 );
    board.Add( net );

    auto pad = [&]( const VECTOR2I& aAt, NETINFO_ITEM* aNet )
    {
        PAD* p = new PAD( fp );
        p->SetNumber( wxString::Format( wxS( "%d" ), int( fp->Pads().size() ) + 1 ) );
        p->SetAttribute( PAD_ATTRIB::SMD );
        p->SetLayerSet( LSET( { F_Cu } ) );
        p->SetShape( PADSTACK::ALL_LAYERS, PAD_SHAPE::RECTANGLE );
        p->SetSize( PADSTACK::ALL_LAYERS, at( 0.5, 0.5 ) );

        if( aNet )
            p->SetNet( aNet );

        p->SetPosition( aAt );
        fp->Add( p );
    };

    const VECTOR2I pin = at( PIN_X, PINS_Y ), nearby = at( NEAR_X, NEARER_Y ), far = at( FAR_X, PINS_Y );
    pad( pin, net );
    pad( nearby, net );
    pad( far, net );
    pad( at( ( PIN_X + NEAR_X ) / 2, PINS_Y ), nullptr ); // so that no edge of the mesh joins the two

    const std::vector<GIVEN_ROAD> roads{ { { 1 }, { { F_Cu, SHAPE_LINE_CHAIN( { at( 5, ROAD_Y ), at( 45, ROAD_Y ) } ) } } } };
    const TOPO_MESH               mesh( board );
    ROOM_MAP                      room( mesh, CLEARANCE, WIDTH, {}, roads );
    const std::vector<std::vector<VECTOR2I>> all{ { pin }, { nearby }, { far } };
    const std::vector<double>              length = room.Lengths( { 1 }, { pin }, all );
    const std::vector<double>              fromNearby = room.Lengths( { 1 }, { nearby }, all );

    BOOST_CHECK_LT( length[1], DETOUR * ( nearby - pin ).EuclideanNorm() );
    BOOST_CHECK_GT( length[2], length[1] + fromNearby[2] );
}


// A link with a road given to it goes the long way round on it, though the straight way is free
BOOST_AUTO_TEST_CASE( SketchStaysOnTheRoadGiven )
{
    BOARD     board;
    const int NET_LINK = 1;
    const int WIDTH = pcbIUScale.mmToIU( 0.15 );

    auto at = []( double aX, double aY )
    {
        return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
    };

    PCB_SHAPE* outline = new PCB_SHAPE( &board, SHAPE_T::RECTANGLE );
    outline->SetLayer( Edge_Cuts );
    outline->SetStart( at( 0, 0 ) );
    outline->SetEnd( at( 20, 40 ) );
    board.Add( outline );

    FOOTPRINT* fp = new FOOTPRINT( &board );
    board.Add( fp );

    NETINFO_ITEM* net = new NETINFO_ITEM( &board, wxS( "N1" ), NET_LINK );
    board.Add( net );

    // Pads without a net in rows, for the mesh to have edges all over the board
    for( double x : { 2.0, 5.0, 8.0, 11.0, 14.0, 17.0 } )
    {
        for( double y : { 3.0, 10.0, 20.0, 30.0, 37.0 } )
        {
            const bool end = x == 5.0 && ( y == 3.0 || y == 37.0 );

            PAD* p = new PAD( fp );
            p->SetNumber( wxString::Format( wxS( "%d" ), int( fp->Pads().size() ) + 1 ) );
            p->SetAttribute( PAD_ATTRIB::SMD );
            p->SetLayerSet( LSET( { F_Cu } ) );
            p->SetSize( PADSTACK::ALL_LAYERS, at( 0.5, 0.5 ) );

            if( end )
                p->SetNet( net );

            p->SetPosition( at( x, y ) );
            fp->Add( p );
        }
    }

    const GIVEN_ROAD road{ { NET_LINK },
                           { { F_Cu, SHAPE_LINE_CHAIN( { at( 5, 3 ), at( 5, 5 ), at( 15.5, 5 ), at( 15.5, 35 ), at( 5, 35 ), at( 5, 37 ) } ) } } };

    TOPO_MESH              mesh( board );
    std::vector<BUNDLE>    links = { { { NET_LINK }, { at( 5, 3 ) }, { at( 5, 37 ) }, { WIDTH } } };
    std::vector<TOPO_PLAN> plans = RouteSketch( mesh, links, WIDTH, 0, {}, {}, { road } );

    BOOST_REQUIRE( plans[0].found );

    std::vector<VECTOR2D> line = lineOf( mesh, plans[0], links[0] );
    int                   passes = 0;

    for( size_t i = 0; i + 1 < line.size(); ++i )
    {
        const double middle = pcbIUScale.mmToIU( 20.5 );

        if( ( line[i].y < middle ) == ( line[i + 1].y < middle ) )
            continue;

        const double x = line[i].x + ( line[i + 1].x - line[i].x ) * ( middle - line[i].y ) / ( line[i + 1].y - line[i].y );
        BOOST_CHECK_LE( std::abs( x - pcbIUScale.mmToIU( 15.5 ) ), road.Reach( WIDTH, WIDTH ) );
        ++passes;
    }

    BOOST_CHECK_EQUAL( passes, 1 );
}

// A net with two roads that do not touch goes from one to the other where they are nearest, not round by their ends
BOOST_AUTO_TEST_CASE( SketchCrossesOverWhereTwoRoadsAreNearest )
{
    const int    WIDTH = pcbIUScale.mmToIU( 0.2 );
    const int    CLEARANCE = pcbIUScale.mmToIU( 0.15 );
    const int    VIA = pcbIUScale.mmToIU( 0.5 );
    const double SIZE = 70, FAR = 60, NEAR = 10, TURN = 35, OTHER = 20;

    auto at = []( double aX, double aY )
    {
        return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
    };

    BOARD      board;
    PCB_SHAPE* outline = new PCB_SHAPE( &board, SHAPE_T::RECTANGLE );
    outline->SetLayer( Edge_Cuts );
    outline->SetStart( at( 0, 0 ) );
    outline->SetEnd( at( SIZE, SIZE ) );
    board.Add( outline );

    NETINFO_ITEM* net = new NETINFO_ITEM( &board, wxS( "N1" ), 1 );
    board.Add( net );

    FOOTPRINT*     fp = new FOOTPRINT( &board );
    const VECTOR2I from = at( NEAR, NEAR ), to = at( FAR, FAR );
    board.Add( fp );

    for( const VECTOR2I& pos : { from, to } )
    {
        PAD* p = new PAD( fp );
        p->SetNumber( pos == from ? wxS( "1" ) : wxS( "2" ) );
        p->SetAttribute( PAD_ATTRIB::SMD );
        p->SetLayerSet( LSET( { F_Cu } ) );
        p->SetShape( PADSTACK::ALL_LAYERS, PAD_SHAPE::RECTANGLE );
        p->SetSize( PADSTACK::ALL_LAYERS, at( 0.5, 0.5 ) );
        p->SetNet( net );
        p->SetPosition( pos );
        fp->Add( p );
    }

    // One road straight down, the other comes nearest to it at its turn
    const SHAPE_LINE_CHAIN down( { from, at( NEAR, FAR ) } );
    const SHAPE_LINE_CHAIN bent( { at( FAR, NEAR ), at( OTHER, TURN ), to } );
    const GIVEN_ROAD       one{ { 1 }, { { F_Cu, down } } };
    const GIVEN_ROAD       two{ { 1 }, { { F_Cu, bent } } };
    const double           reach = one.Reach( WIDTH, CLEARANCE );

    TOPO_MESH                    mesh( board );
    const std::vector<BUNDLE>    links{ { { 1 }, { from }, { to }, { WIDTH } } };
    const std::vector<TOPO_PLAN> plans = RouteSketch( mesh, links, CLEARANCE, VIA, {}, {}, { one, two } );

    BOOST_REQUIRE( plans[0].found );

    const std::vector<VECTOR2D> line = lineOf( mesh, plans[0], links[0] );
    const double                middle = pcbIUScale.mmToIU( ( NEAR + OTHER ) / 2 );
    int                         passes = 0;

    for( size_t i = 0; i + 1 < line.size(); ++i )
    {
        if( ( line[i].x < middle ) == ( line[i + 1].x < middle ) )
            continue;

        const double y = line[i].y + ( line[i + 1].y - line[i].y ) * ( middle - line[i].x ) / ( line[i + 1].x - line[i].x );
        BOOST_CHECK_LE( std::abs( y - pcbIUScale.mmToIU( TURN ) ), reach );
        ++passes;
    }

    BOOST_CHECK_EQUAL( passes, 1 );
}


// A net changes layer in its lane between two roads of other nets, though round the pad ahead there is room for its via
// too: what counts is where the via stands, not how far the mesh edge under it reaches into the roads
BOOST_AUTO_TEST_CASE( ViaInALaneStandsBetweenOtherRoads )
{
    const int    WIDTH = pcbIUScale.mmToIU( 0.2 );
    const int    CLEARANCE = pcbIUScale.mmToIU( 0.15 );
    const int    VIA = pcbIUScale.mmToIU( 0.5 );
    const double FROM = 8, TO = 52, TURN = 30, ASIDE = 1.02, AHEAD = 0.5, OVERLAP = 3;

    auto at = []( double aX, double aY )
    {
        return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
    };

    // Places where the middles of the mesh edges under the lane lie in one of the other roads
    for( double x : { 30.2, 30.4, 31.6, 31.8 } )
    {
        BOARD      board;
        PCB_SHAPE* outline = new PCB_SHAPE( &board, SHAPE_T::RECTANGLE );
        outline->SetLayer( Edge_Cuts );
        outline->SetStart( at( 0, 0 ) );
        outline->SetEnd( at( 60, 60 ) );
        board.Add( outline );

        NETINFO_ITEM* net = new NETINFO_ITEM( &board, wxS( "N1" ), 1 );
        board.Add( net );

        FOOTPRINT* fp = new FOOTPRINT( &board );
        board.Add( fp );

        auto pad = [&]( double aY, PCB_LAYER_ID aLayer, NETINFO_ITEM* aNet, const VECTOR2I& aSize )
        {
            PAD* p = new PAD( fp );
            p->SetNumber( wxString::Format( wxS( "%d" ), int( fp->Pads().size() ) + 1 ) );
            p->SetAttribute( PAD_ATTRIB::SMD );
            p->SetLayerSet( LSET( { aLayer } ) );
            p->SetShape( PADSTACK::ALL_LAYERS, PAD_SHAPE::RECTANGLE );
            p->SetSize( PADSTACK::ALL_LAYERS, aSize );
            p->SetNet( aNet );
            p->SetPosition( at( x, aY ) );
            fp->Add( p );
        };

        pad( FROM, F_Cu, net, at( 0.5, 0.5 ) );
        pad( TO, B_Cu, net, at( 0.5, 0.5 ) );
        pad( TURN + AHEAD, F_Cu, nullptr, at( 2, 0.4 ) );

        std::vector<GIVEN_ROAD> roads{ { { 1 },
                                         { { F_Cu, SHAPE_LINE_CHAIN( { at( x, FROM ), at( x, TURN ) } ) },
                                           { B_Cu, SHAPE_LINE_CHAIN( { at( x, TURN - OVERLAP ), at( x, TO ) } ) } } } };

        for( double side : { -ASIDE, ASIDE } )
            roads.push_back( { { 2, 3, 4 }, { { B_Cu, SHAPE_LINE_CHAIN( { at( x + side, FROM ), at( x + side, TURN ) } ) } } } );

        TOPO_MESH                    mesh( board );
        const std::vector<BUNDLE>    links{ { { 1 }, { at( x, FROM ) }, { at( x, TO ) }, { WIDTH } } };
        const std::vector<TOPO_PLAN> plans = RouteSketch( mesh, links, CLEARANCE, VIA, {}, {}, roads );

        BOOST_REQUIRE( plans[0].found );

        const std::vector<VECTOR2D> line = lineOf( mesh, plans[0], links[0] );
        int                         vias = 0;

        for( size_t s = 1; s < plans[0].steps.size(); ++s )
        {
            if( plans[0].steps[s].layer == plans[0].steps[s - 1].layer )
                continue;

            // The via lies on the edge before the first step on the other layer: line[0] is the pin
            BOOST_TEST_CONTEXT( "road at " << x )
            BOOST_CHECK_LT( line[s].y, pcbIUScale.mmToIU( TURN + AHEAD ) );
            ++vias;
        }

        BOOST_CHECK_EQUAL( vias, 1 );
    }
}


// The lanes of a road that ends at a row of pins meet them: a road drawn between two pins moves aside by less than a lane.
// Where another road takes its nets on it stays, or the lanes of the two would miss each other
BOOST_AUTO_TEST_CASE( RoadMovesAsideToThePinsItEndsAt )
{
    const int PITCH = pcbIUScale.mmToIU( 0.5 );
    const int NETS = 4;
    BOARD     board;

    auto at = []( double aX, double aY )
    {
        return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
    };

    FOOTPRINT* fp = new FOOTPRINT( &board );
    board.Add( fp );

    for( int n = 1; n <= NETS; ++n )
    {
        board.Add( new NETINFO_ITEM( &board, wxString::Format( "N%d", n ), n ) );

        PAD* pin = new PAD( fp );
        pin->SetAttribute( PAD_ATTRIB::SMD );
        pin->SetLayerSet( LSET( { B_Cu } ) );
        pin->SetSize( PADSTACK::ALL_LAYERS, at( 0.8, 0.25 ) );
        pin->SetPosition( at( 0, 10 + 0.5 * n ) );
        pin->SetNetCode( n );
        fp->Add( pin );
    }

    // The pins lie at 10.5 to 12, so their middle is at 11.25
    const GIVEN_ROAD drawn{ { 1, 2, 3, 4 }, { { B_Cu, SHAPE_LINE_CHAIN( { at( 14, 0 ), at( 14, 7.42 ), at( 10, 11.42 ), at( 1.5, 11.42 ) } ) } } };
    const GIVEN_ROAD next{ { 1, 2 }, { { F_Cu, SHAPE_LINE_CHAIN( { at( 1.5, 11.42 ), at( 1.5, 20 ) } ) } } };

    std::vector<GIVEN_ROAD> roads = { drawn };
    AlignRoads( roads, board, PITCH );

    const SHAPE_LINE_CHAIN& line = roads[0].legs[0].line;

    BOOST_REQUIRE_EQUAL( line.PointCount(), 4 );
    BOOST_CHECK_EQUAL( line.CPoint( 0 ), at( 14, 0 ) );
    BOOST_CHECK_EQUAL( line.CPoint( 1 ), at( 14, 7.42 ) );
    BOOST_CHECK_EQUAL( line.CPoint( 2 ), at( 10.17, 11.25 ) );
    BOOST_CHECK_EQUAL( line.CPoint( 3 ), at( 1.5, 11.25 ) );

    roads = { drawn, next };
    AlignRoads( roads, board, PITCH );
    BOOST_CHECK_EQUAL( roads[0].legs[0].line.CLastPoint(), drawn.legs[0].line.CLastPoint() );
}


// One net of a bus of four goes straight on alone.  The middle of its road is no lane of the bus: it moves aside by half a
// lane, or the net would jog where it leaves the others
BOOST_AUTO_TEST_CASE( RoadMovesAsideToTheLanesItRunsOnFrom )
{
    const int PITCH = pcbIUScale.mmToIU( 0.5 );
    BOARD     board;

    auto at = []( double aX, double aY )
    {
        return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
    };

    const GIVEN_ROAD bus{ { 1, 2, 3, 4 }, { { B_Cu, SHAPE_LINE_CHAIN( { at( 0, 0 ), at( 10, 0 ) } ) } } };
    const GIVEN_ROAD alone{ { 1 }, { { B_Cu, SHAPE_LINE_CHAIN( { at( 10, 0 ), at( 13, 0 ), at( 17, 4 ), at( 17, 10 ) } ) } } };

    std::vector<GIVEN_ROAD> roads = { bus, alone };
    AlignRoads( roads, board, PITCH );

    const SHAPE_LINE_CHAIN& line = roads[1].legs[0].line;

    BOOST_CHECK_EQUAL( roads[0].legs[0].line.CPoint( 1 ), at( 10, 0 ) );
    BOOST_REQUIRE_EQUAL( line.PointCount(), 4 );
    BOOST_CHECK_EQUAL( std::abs( line.CPoint( 0 ).y ), PITCH / 2 );
    BOOST_CHECK_EQUAL( line.CPoint( 1 ).y, line.CPoint( 0 ).y );
    BOOST_CHECK_EQUAL( line.CPoint( 3 ), at( 17, 10 ) );
}


// A road that ends at a row of pins: its nets take the lanes that run into them, though those are not the middle ones
BOOST_AUTO_TEST_CASE( NetsTakeTheLanesThatEndAtTheirPins )
{
    const int NETS = 4;
    const int WIDTH = pcbIUScale.mmToIU( 0.2 );
    const int CLEARANCE = pcbIUScale.mmToIU( 0.15 );
    const int VIA = pcbIUScale.mmToIU( 0.5 );
    const int PITCH = LanePitch( WIDTH, CLEARANCE, VIA );

    auto at = []( double aX, double aY )
    {
        return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
    };

    BOARD      board;
    PCB_SHAPE* outline = new PCB_SHAPE( &board, SHAPE_T::RECTANGLE );
    outline->SetLayer( Edge_Cuts );
    outline->SetStart( at( 0, 0 ) );
    outline->SetEnd( at( 50, 50 ) );
    board.Add( outline );

    FOOTPRINT* fp = new FOOTPRINT( &board );
    board.Add( fp );

    auto pad = [&]( const VECTOR2I& aAt, NETINFO_ITEM* aNet )
    {
        ::PAD* p = new ::PAD( fp );
        p->SetNumber( wxString::Format( wxS( "%d" ), int( fp->Pads().size() ) + 1 ) );
        p->SetAttribute( PAD_ATTRIB::SMD );
        p->SetShape( PADSTACK::ALL_LAYERS, PAD_SHAPE::RECTANGLE );
        p->SetLayerSet( LSET( { F_Cu } ) );
        p->SetSize( PADSTACK::ALL_LAYERS, at( 0.8, 0.25 ) );
        p->SetNet( aNet );
        p->SetPosition( aAt );
        fp->Add( p );
    };

    // Evenly about the road they would lie at -0.75 to 0.75 from it.  The pins lie one lane further down
    const VECTOR2I      end = at( 40, 20 );
    std::vector<BUNDLE> links;
    std::vector<int>    nets;

    for( int i = 0; i < NETS; ++i )
    {
        NETINFO_ITEM* net = new NETINFO_ITEM( &board, wxString::Format( wxS( "N%d" ), i ) );
        board.Add( net );

        const VECTOR2I from = at( 4, 14 + 4 * i );
        const VECTOR2I to = end + VECTOR2I( pcbIUScale.mmToIU( 1.2 ), LaneAside( i + 1, NETS, PITCH ) );
        pad( from, net );
        pad( to, net );
        links.push_back( { { net->GetNetCode() }, { from }, { to }, { WIDTH } } );
        nets.push_back( net->GetNetCode() );
    }

    const GIVEN_ROAD road{ nets, { { F_Cu, SHAPE_LINE_CHAIN( { at( 8, 20 ), end } ) } } };
    TOPO_MESH        mesh( board );
    LANES_GIVEN      found;

    RouteSketch( mesh, links, CLEARANCE, VIA, {}, {}, { road }, &found );

    for( int i = 0; i < NETS; ++i )
    {
        const auto line = std::ranges::find( found.lines, nets[i], &LANES_GIVEN::LINE::net );

        BOOST_REQUIRE( line != found.lines.end() );
        BOOST_CHECK_LE( std::abs( line->way.CLastPoint().y - links[i].to[0].y ), 1 );
    }
}


// Two roads cross on one layer: the one with fewer nets may pass on the other side there, and only there
BOOST_AUTO_TEST_CASE( SmallerRoadGetsABridgeWhereRoadsCross )
{
    const int WIDTH = pcbIUScale.mmToIU( 0.15 );

    auto at = []( double aX, double aY )
    {
        return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
    };

    const GIVEN_ROAD wide{ { 1, 2, 3 }, { { F_Cu, SHAPE_LINE_CHAIN( { at( 0, 20 ), at( 40, 20 ) } ) } } };
    const GIVEN_ROAD thin{ { 4 }, { { F_Cu, SHAPE_LINE_CHAIN( { at( 20, 0 ), at( 20, 40 ) } ) } } };

    std::vector<GIVEN_ROAD> roads = { wide, thin };
    BridgeRoads( roads, WIDTH, WIDTH );

    BOOST_CHECK_EQUAL( roads[0].legs.size(), 1 );
    BOOST_REQUIRE_EQUAL( roads[1].legs.size(), 2 );

    const GIVEN_ROAD::LEG& bridge = roads[1].legs.back();

    BOOST_CHECK_EQUAL( bridge.layer, B_Cu );
    BOOST_CHECK_LT( bridge.line.CPoint( 0 ).y, at( 20, 20 ).y - wide.Reach( WIDTH, WIDTH ) );
    BOOST_CHECK_GT( bridge.line.CLastPoint().y, at( 20, 20 ).y + wide.Reach( WIDTH, WIDTH ) );
    BOOST_CHECK_LT( bridge.line.Length(), thin.legs[0].line.Length() );

    // Roads that share a net meet on purpose, roads on two layers do not meet at all
    GIVEN_ROAD branch = thin, below = thin;
    branch.nets = { 1 };
    below.legs[0].layer = B_Cu;

    for( const GIVEN_ROAD& other : { branch, below } )
    {
        roads = { wide, other };
        BridgeRoads( roads, WIDTH, WIDTH );
        BOOST_CHECK_EQUAL( roads[0].legs.size() + roads[1].legs.size(), 2 );
    }
}


// Every other pin of a side changes layer: the vias keep pin order and leave a track's room to the pins between
// Every ball of a grid has a via of its own between four balls, pointing away from the middle, turned part or not; where
// such a place is shut the ball turns another way.  Pins about an edge are no ball grid
BOOST_AUTO_TEST_CASE( BallsShareOutThePlacesBetweenThem )
{
    const int BALLS = 8;
    const int PITCH = pcbIUScale.mmToIU( 0.8 );

    for( const double turn : { 0.0, 90.0, 30.0 } )
    {
        BOARD      board;
        FOOTPRINT* fp = new FOOTPRINT( &board );
        board.Add( fp );

        for( int i = 0; i < BALLS * BALLS; ++i )
        {
            PAD* p = new PAD( fp );
            p->SetAttribute( PAD_ATTRIB::SMD );
            p->SetLayerSet( LSET( { F_Cu } ) );
            p->SetSize( PADSTACK::ALL_LAYERS, VECTOR2I( PITCH / 2, PITCH / 2 ) );
            p->SetPosition( VECTOR2I( ( 2 * ( i % BALLS ) - BALLS + 1 ) * PITCH / 2, ( 2 * ( i / BALLS ) - BALLS + 1 ) * PITCH / 2 ) );
            fp->Add( p );
        }

        fp->SetOrientationDegrees( turn );

        const std::vector<PAD*>   pads( fp->Pads().begin(), fp->Pads().end() );
        const std::map<PAD*, int> rings = BallRings( *fp );
        BOOST_REQUIRE_EQUAL( rings.size(), pads.size() );
        BOOST_CHECK_EQUAL( rings.at( pads.front() ), 1 );
        BOOST_CHECK_EQUAL( rings.at( pads[( BALLS + 1 ) * ( BALLS / 2 )] ), BALLS / 2 );

        // The place the second ball of the second row would take
        const VECTOR2I shut = pads[BALLS + 1]->GetPosition() + ( pads[0]->GetPosition() - pads[BALLS + 1]->GetPosition() ) / 2;

        for( const bool closed : { false, true } )
        {
            const std::vector<PIN_EXIT> exits = PlanBallVias( *fp, pads, [&]( const PIN_EXIT& aExit )
                                                              { return !closed || ( aExit.way.back() - shut ).EuclideanNorm() > PITCH / 4; } );
            BOOST_REQUIRE_EQUAL( exits.size(), pads.size() );

            for( const PIN_EXIT& exit : exits )
            {
                const VECTOR2I at = exit.way.back();

                if( !closed )
                    BOOST_CHECK_GT( at.EuclideanNorm(), exit.pad->GetPosition().EuclideanNorm() );

                for( const PIN_EXIT& other : exits )
                    BOOST_CHECK( other.pad == exit.pad || ( other.way.back() - at ).EuclideanNorm() > 0.9 * PITCH );

                for( const PAD* pad : pads )
                    BOOST_CHECK_GT( ( pad->GetPosition() - at ).EuclideanNorm(), 0.7 * PITCH );
            }
        }

        // Only the outermost balls
        while( fp->Pads().size() > size_t( 4 * ( BALLS - 1 ) ) )
        {
            const auto inner = std::ranges::find_if( fp->Pads(), [&]( PAD* p ) { return rings.at( p ) > 1; } );
            PAD*       gone = *inner;
            fp->Remove( gone );
            delete gone;
        }

        BOOST_CHECK_EQUAL( BallRings( *fp ).size(), 0 );
    }
}


// The usual via does not fit between four balls: the smallest that the rules allow does, there and only there.  Where the
// rules allow none that fits, a ball in the middle has no way out
BOOST_DATA_TEST_CASE( BallsTooCloseForTheUsualViaTakeASmallerOne, boost::unit_test::data::make( { false, true } ), allowed )
{
    const int             BALLS = 8, MIDDLE = BALLS / 2;
    const int             PITCH = pcbIUScale.mmToIU( 0.8 ), BALL = pcbIUScale.mmToIU( 0.45 ), WIDTH = pcbIUScale.mmToIU( 0.127 );
    const int             USUAL = pcbIUScale.mmToIU( 0.6 ), SMALL = pcbIUScale.mmToIU( 0.4 ), SMALL_DRILL = pcbIUScale.mmToIU( 0.2 );
    const VECTOR2I        AWAY( 2 * BALLS * PITCH, MIDDLE * PITCH );
    BOARD                 board;
    BOARD_DESIGN_SETTINGS& settings = board.GetDesignSettings();

    settings.m_NetSettings->GetDefaultNetclass()->SetViaDiameter( USUAL );
    settings.m_NetSettings->GetDefaultNetclass()->SetViaDrill( USUAL / 2 );
    settings.m_NetSettings->GetDefaultNetclass()->SetClearance( WIDTH );
    settings.m_MinClearance = WIDTH;
    settings.m_ViasMinSize = SMALL;
    settings.m_ViasMinAnnularWidth = ( SMALL - SMALL_DRILL ) / 2;
    settings.m_MinThroughDrill = allowed ? SMALL_DRILL : USUAL / 2;

    PCB_SHAPE* outline = new PCB_SHAPE( &board, SHAPE_T::RECTANGLE );
    outline->SetLayer( Edge_Cuts );
    outline->SetStart( VECTOR2I( -4 * PITCH, -4 * PITCH ) );
    outline->SetEnd( VECTOR2I( AWAY.x + 4 * PITCH, ( BALLS + 4 ) * PITCH ) );
    board.Add( outline );

    NETINFO_ITEM* net = new NETINFO_ITEM( &board, wxS( "N1" ), 1 );
    board.Add( net );

    auto addPad = [&]( FOOTPRINT* aPart, const VECTOR2I& aAt, PCB_LAYER_ID aLayer )
    {
        PAD* pad = new PAD( aPart );
        pad->SetAttribute( PAD_ATTRIB::SMD );
        pad->SetShape( PADSTACK::ALL_LAYERS, PAD_SHAPE::CIRCLE );
        pad->SetLayerSet( LSET( { aLayer } ) );
        pad->SetSize( PADSTACK::ALL_LAYERS, VECTOR2I( BALL, BALL ) );
        pad->SetPosition( aAt );
        aPart->Add( pad );
        return pad;
    };

    FOOTPRINT* chip = new FOOTPRINT( &board );
    board.Add( chip );

    for( int i = 0; i < BALLS * BALLS; ++i )
    {
        PAD* ball = addPad( chip, VECTOR2I( i % BALLS, i / BALLS ) * PITCH, F_Cu );

        if( i == MIDDLE * BALLS + MIDDLE )
            ball->SetNet( net );
    }

    FOOTPRINT* other = new FOOTPRINT( &board );
    board.Add( other );
    addPad( other, AWAY, B_Cu )->SetNet( net );

    settings.m_DRCEngine = std::make_shared<DRC_ENGINE>( &board, &settings );
    settings.m_DRCEngine->InitEngine( wxFileName() );

    const std::vector<BALL_VIA> vias = BallVias( board );
    BOOST_REQUIRE_EQUAL( vias.size(), allowed ? 1 : 0 );

    if( allowed )
    {
        BOOST_CHECK_EQUAL( vias.front().via.m_Diameter, SMALL );
        BOOST_CHECK_EQUAL( vias.front().via.m_Drill, SMALL_DRILL );
    }

    TOPO_MESH mesh( board );
    BOOST_CHECK_EQUAL( mesh.ViaAt( VECTOR2I( PITCH / 2, PITCH / 2 ), USUAL ), allowed ? SMALL : USUAL );
    BOOST_CHECK_EQUAL( mesh.ViaAt( AWAY, USUAL ), USUAL );

    const std::vector<BUNDLE> links{ { { 1 }, { VECTOR2I( MIDDLE, MIDDLE ) * PITCH }, { AWAY }, { WIDTH } } };
    BOOST_CHECK_EQUAL( RouteSketch( mesh, links, WIDTH, USUAL ).front().found, allowed );
}


BOOST_AUTO_TEST_CASE( LinksOfBallsGoByWhereTheyLead )
{
    const int BALLS = 6;
    const int PITCH = pcbIUScale.mmToIU( 0.8 );
    BOARD     board;

    auto addGrid = [&]( int aColumns, int aRows, const VECTOR2I& aAt )
    {
        FOOTPRINT* fp = new FOOTPRINT( &board );
        board.Add( fp );

        for( int i = 0; i < aColumns * aRows; ++i )
        {
            PAD* p = new PAD( fp );
            p->SetAttribute( PAD_ATTRIB::SMD );
            p->SetLayerSet( LSET( { F_Cu } ) );
            p->SetSize( PADSTACK::ALL_LAYERS, VECTOR2I( PITCH / 2, PITCH / 2 ) );
            p->SetPosition( aAt + VECTOR2I( i % aColumns * PITCH, i / aColumns * PITCH ) );
            fp->Add( p );
        }

        return std::vector<PAD*>( fp->Pads().begin(), fp->Pads().end() );
    };

    const std::vector<PAD*> chip = addGrid( BALLS, BALLS, { 0, 0 } );
    const std::vector<PAD*> memory = addGrid( BALLS, BALLS, { 30 * PITCH, 0 } );
    const std::vector<PAD*> header = addGrid( 1, BALLS, { -30 * PITCH, 0 } ); // its pins stand in one row

    std::map<PAD*, int> balls = BallRings( *chip.front()->GetParentFootprint() );
    balls.merge( BallRings( *memory.front()->GetParentFootprint() ) );
    BOOST_REQUIRE_EQUAL( balls.size(), chip.size() + memory.size() );

    // All from the chip's first two rows: eight to the memory, four to the header in between, and one to a small part
    std::vector<std::array<PAD*, 2>> pins;

    for( int i = 0; i < 2 * BALLS; ++i )
        pins.push_back( { chip[i], i % 3 ? memory[i] : header[i / 3] } );

    pins.push_back( { chip.back(), nullptr } );

    const auto rows = LinkRows( pins, balls );
    BOOST_REQUIRE_EQUAL( rows.size(), 2 );
    BOOST_CHECK_EQUAL( rows[0].size(), 8 );
    BOOST_CHECK_EQUAL( rows[1].size(), 4 );

    for( const auto& [link, end] : rows[0] )
        BOOST_CHECK( balls.count( pins[link][1 - end] ) );

    for( const auto& [link, end] : rows[1] )
        BOOST_CHECK_EQUAL( pins[link][end]->GetParentFootprint(), header.front()->GetParentFootprint() );
}


BOOST_AUTO_TEST_CASE( PinRowLeavesRoomForThePinsBetween )
{
    BOARD     board;
    const int PINS = 7;
    const int PITCH = pcbIUScale.mmToIU( 0.4 );
    const int VIA_PITCH = pcbIUScale.mmToIU( 0.6 );
    const int TRACK_PITCH = pcbIUScale.mmToIU( 0.3 );
    const int START = pcbIUScale.mmToIU( 0.4 );
    const int DEPTH = pcbIUScale.mmToIU( 5 );

    FOOTPRINT* fp = new FOOTPRINT( &board );
    board.Add( fp );

    std::vector<PIN_EXIT> asked;
    std::set<PAD*>        passing;

    for( int y : { 0, DEPTH } )
    {
        for( int i = 0; i < PINS; ++i )
        {
            PAD* p = new PAD( fp );
            p->SetAttribute( PAD_ATTRIB::SMD );
            p->SetLayerSet( LSET( { F_Cu } ) );
            p->SetSize( PADSTACK::ALL_LAYERS, VECTOR2I( PITCH / 2, 2 * PITCH ) );
            p->SetPosition( VECTOR2I( i * PITCH, y ) );
            fp->Add( p );

            // The corner pins belong to no side for sure
            if( y || i == 0 || i == PINS - 1 )
                continue;

            if( i % 2 )
                asked.push_back( { p, VECTOR2I( i * PITCH, -DEPTH ), {} } );
            else
                passing.insert( p );
        }
    }

    const std::vector<PIN_EXIT> exits = PlanPinRows( board, asked, passing, VIA_PITCH, TRACK_PITCH, START,
                                                     []( const std::vector<PIN_EXIT>& ) { return true; }, []( const PIN_EXIT& ) { return true; } );

    BOOST_REQUIRE_EQUAL( exits.size(), asked.size() );

    for( const PIN_EXIT& exit : exits )
    {
        for( const PIN_EXIT& other : exits )
        {
            const int pins = other.pad->GetPosition().x - exit.pad->GetPosition().x;

            if( pins > 0 )
                BOOST_CHECK_GE( other.way.back().x - exit.way.back().x, ( VIA_PITCH + TRACK_PITCH ) * ( pins / ( 2 * PITCH ) ) - 2 );
        }

        BOOST_CHECK_LE( exit.way.back().y, exit.pad->GetPosition().y - START );
    }
}


// Pins closer than vias can stand fan out first, a track's room off the pads, or as near as before where only that fits;
// pins with room between them have their vias at the pads
BOOST_AUTO_TEST_CASE( PinRowOfATightSideStandsATrackOffItsPins )
{
    const int PINS = 6;
    const int VIA_PITCH = pcbIUScale.mmToIU( 0.65 );
    const int TRACK_PITCH = pcbIUScale.mmToIU( 0.35 );
    const int START = pcbIUScale.mmToIU( 0.4 );
    const int DEPTH = pcbIUScale.mmToIU( 8 );
    const int HALF = pcbIUScale.mmToIU( 0.5 );
    const int STEP = pcbIUScale.mmToIU( 0.05 );

    for( auto [pitch, room, off] : { std::tuple( 0.5, true, START + TRACK_PITCH ), { 0.5, false, START }, { 1.27, true, START } } )
    {
        BOARD                 board;
        const int             PITCH = pcbIUScale.mmToIU( pitch );
        const int             asks = PINS / 2;
        std::vector<PIN_EXIT> asked;

        FOOTPRINT* fp = new FOOTPRINT( &board );
        board.Add( fp );

        for( int y : { 0, DEPTH } )
        {
            for( int i = 0; i < PINS; ++i )
            {
                PAD* p = new PAD( fp );
                p->SetAttribute( PAD_ATTRIB::SMD );
                p->SetLayerSet( LSET( { F_Cu } ) );
                p->SetShape( PADSTACK::ALL_LAYERS, PAD_SHAPE::RECTANGLE );
                p->SetSize( PADSTACK::ALL_LAYERS, VECTOR2I( pcbIUScale.mmToIU( 0.25 ), 2 * HALF ) );
                p->SetPosition( VECTOR2I( i * PITCH, y ) );
                fp->Add( p );

                if( !y && i == asks )
                    asked.push_back( { p, VECTOR2I( i * PITCH, HALF ), {} } );
            }
        }

        const int  most = room ? DEPTH : HALF + START + TRACK_PITCH - STEP;
        const auto fits = [&]( const std::vector<PIN_EXIT>& aRow ) { return std::abs( aRow.front().way.back().y ) < most; };

        const std::vector<PIN_EXIT> exits = PlanPinRows( board, asked, {}, VIA_PITCH, TRACK_PITCH, START, fits, []( const PIN_EXIT& ) { return true; } );

        BOOST_REQUIRE_EQUAL( exits.size(), 1 );
        BOOST_CHECK_LE( std::abs( exits[0].way.back().y - ( HALF + off ) ), STEP );
    }
}


// The ground pads under a part and the pins of its other sides say nothing of how close the pins of a row stand
BOOST_AUTO_TEST_CASE( PinRowStaysOneRowWithPadsUnderItsPart )
{
    const int PINS = 7;
    const int PITCH = pcbIUScale.mmToIU( 1.27 );
    const int VIA_PITCH = pcbIUScale.mmToIU( 0.65 );
    const int TRACK_PITCH = pcbIUScale.mmToIU( 0.35 );
    const int START = pcbIUScale.mmToIU( 0.4 );
    const int SIZE = pcbIUScale.mmToIU( 0.9 );
    const int DEPTH = pcbIUScale.mmToIU( 18 );
    const int ASIDE = pcbIUScale.mmToIU( 0.1 );

    BOARD                 board;
    std::vector<PIN_EXIT> asked;

    FOOTPRINT* fp = new FOOTPRINT( &board );
    board.Add( fp );

    auto addPad = [&]( const VECTOR2I& aAt )
    {
        PAD* p = new PAD( fp );
        p->SetAttribute( PAD_ATTRIB::SMD );
        p->SetLayerSet( LSET( { F_Cu } ) );
        p->SetSize( PADSTACK::ALL_LAYERS, VECTOR2I( SIZE, SIZE ) );
        p->SetPosition( aAt );
        fp->Add( p );
        return p;
    };

    for( int i = 0; i < PINS; ++i )
    {
        PAD* p = addPad( { i * PITCH, 0 } );

        // Their plans change layer now off the part, now under it
        if( i && i < PINS - 1 )
            asked.push_back( { p, VECTOR2I( i * PITCH, i % 2 ? -PITCH : PITCH ), {}, 0 } );
    }

    addPad( { PINS / 2 * PITCH + ASIDE, 2 * PITCH } );
    addPad( { 0, DEPTH } );
    addPad( { ( PINS - 1 ) * PITCH, DEPTH } );

    const std::vector<PIN_EXIT> exits = PlanPinRows( board, asked, {}, VIA_PITCH, TRACK_PITCH, START,
                                                     []( const std::vector<PIN_EXIT>& ) { return true; }, []( const PIN_EXIT& ) { return true; } );

    BOOST_REQUIRE_EQUAL( exits.size(), asked.size() );

    for( const PIN_EXIT& exit : exits )
    {
        BOOST_CHECK_EQUAL( exit.way.back().y, exits.front().way.back().y );
        BOOST_CHECK_LE( std::abs( exit.way.back().y ), SIZE / 2 + START + pcbIUScale.mmToIU( 0.05 ) );
    }
}


// Copper beside a pin that stays on its layer leaves it one narrow way out: the via of the pin next to it moves
// along the side, not into that way
BOOST_AUTO_TEST_CASE( PinRowLeavesAWayBesideWhatStandsThere )
{
    BOARD     board;
    const int PINS = 6;
    const int STAYS = 2;
    const int PITCH = pcbIUScale.mmToIU( 0.5 );
    const int VIA_PITCH = pcbIUScale.mmToIU( 0.65 );
    const int TRACK_PITCH = pcbIUScale.mmToIU( 0.35 );
    const int START = pcbIUScale.mmToIU( 0.4 );
    const int DEPTH = pcbIUScale.mmToIU( 5 );

    FOOTPRINT* fp = new FOOTPRINT( &board );
    board.Add( fp );

    std::vector<PAD*> pads;

    for( int y : { 0, DEPTH } )
    {
        for( int i = 0; i < PINS; ++i )
        {
            PAD* p = new PAD( fp );
            p->SetAttribute( PAD_ATTRIB::SMD );
            p->SetLayerSet( LSET( { F_Cu } ) );
            p->SetSize( PADSTACK::ALL_LAYERS, VECTOR2I( PITCH / 2, 2 * PITCH ) );
            p->SetPosition( VECTOR2I( i * PITCH, y ) );
            fp->Add( p );
            pads.push_back( p );
        }
    }

    // Off the part a track is free only this far to the right of the pin's own middle, none is inward
    const int ASIDE = pcbIUScale.mmToIU( 0.2 );

    auto free = [&]( const PIN_EXIT& aWay )
    {
        return aWay.way.back().y < 0 && aWay.way.back().x >= aWay.pad->GetPosition().x + ASIDE;
    };

    // The pin beside it wants a via for another road and finds no place for one: it needs its way out as well
    auto fits = [&]( const std::vector<PIN_EXIT>& aRow ) { return aRow.front().pad != pads[STAYS]; };

    const VECTOR2I wish( ( STAYS + 1 ) * PITCH, -DEPTH );

    for( bool asks : { false, true } )
    {
        std::vector<PIN_EXIT> asked = { { pads[STAYS + 1], wish, {}, 0 } };
        std::set<PAD*>        passing;

        if( asks )
            asked.push_back( { pads[STAYS], VECTOR2I( STAYS * PITCH, -DEPTH ), {}, 1 } );
        else
            passing.insert( pads[STAYS] );

        const std::vector<PIN_EXIT> exits = PlanPinRows( board, asked, passing, VIA_PITCH, TRACK_PITCH, START, fits, free );

        BOOST_REQUIRE_EQUAL( exits.size(), 1 );
        BOOST_CHECK_LT( exits[0].way.back().y, 0 );
        BOOST_CHECK_GE( exits[0].way.back().x - pads[STAYS]->GetPosition().x, ASIDE + ( VIA_PITCH + TRACK_PITCH ) / 2 - 1 );
    }
}


// Pins of one side whose nets go to both sides of it get their vias on the side they go to; those of one
// road stay in one row
BOOST_AUTO_TEST_CASE( PinRowsTakeTheSideTheirNetsGoTo )
{
    BOARD                 board;
    const int             PINS = 8;
    const int             PITCH = pcbIUScale.mmToIU( 1.27 );
    const int             VIA_PITCH = pcbIUScale.mmToIU( 0.65 );
    const int             TRACK_PITCH = pcbIUScale.mmToIU( 0.35 );
    const int             START = pcbIUScale.mmToIU( 0.4 );
    const int             DEPTH = pcbIUScale.mmToIU( 5 );
    const int             FAR_ROW = 4 * DEPTH;
    const int             ROAD = 0;
    std::vector<PIN_EXIT> asked;

    FOOTPRINT* fp = new FOOTPRINT( &board );
    board.Add( fp );

    for( int y : { 0, FAR_ROW } )
    {
        for( int i = 0; i < PINS; ++i )
        {
            PAD* p = new PAD( fp );
            p->SetAttribute( PAD_ATTRIB::SMD );
            p->SetLayerSet( LSET( { F_Cu } ) );
            p->SetSize( PADSTACK::ALL_LAYERS, VECTOR2I( PITCH / 2, PITCH ) );
            p->SetPosition( VECTOR2I( i * PITCH, y ) );
            fp->Add( p );

            // The corner pins belong to no side for sure
            if( y || i == 0 || i == PINS - 1 )
                continue;

            // The first three share a road that goes off the part, though the second would go in alone;
            // the rest are on no road and go in
            const bool onRoad = i <= PINS / 2 - 1;
            const bool off = onRoad && i != 2;
            asked.push_back( { p, VECTOR2I( i * PITCH, off ? -DEPTH : DEPTH ), {}, onRoad ? ROAD : -1 } );
        }
    }

    const std::vector<PIN_EXIT> exits =
            PlanPinRows( board, asked, {}, VIA_PITCH, TRACK_PITCH, START, []( const std::vector<PIN_EXIT>& ) { return true; }, []( const PIN_EXIT& ) { return true; } );

    BOOST_REQUIRE_EQUAL( exits.size(), asked.size() );

    for( const PIN_EXIT& exit : exits )
        BOOST_CHECK_EQUAL( exit.way.back().y < 0, exit.road == ROAD );
}


// Four pins in a row go to four places in another order.  Halfway they are still one bus: one layer, in the
// order of their pins, so what has to cross does so where it leaves the bus
BOOST_AUTO_TEST_CASE( SketchKeepsPinOrderInsideABus )
{
    BOARD               board;
    const int           WIDTH = pcbIUScale.mmToIU( 0.15 );
    const double        PIN_Y = 5, MIDDLE_Y = 27, TARGET_Y = 55;
    const double        TARGET_X[] = { 19, 7, 23, 11 };
    std::vector<BUNDLE> links;
    std::vector<size_t> row;

    auto at = []( double aX, double aY )
    {
        return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
    };

    PCB_SHAPE* outline = new PCB_SHAPE( &board, SHAPE_T::RECTANGLE );
    outline->SetLayer( Edge_Cuts );
    outline->SetStart( at( 0, 0 ) );
    outline->SetEnd( at( 30, 60 ) );
    board.Add( outline );

    FOOTPRINT* fp = new FOOTPRINT( &board );
    board.Add( fp );

    for( double targetX : TARGET_X )
    {
        const int     code = int( links.size() ) + 1;
        NETINFO_ITEM* net = new NETINFO_ITEM( &board, wxString::Format( wxS( "N%d" ), code ), code );
        board.Add( net );

        const VECTOR2I pin = at( 12 + code, PIN_Y ), target = at( targetX, TARGET_Y );

        for( const VECTOR2I& pos : { pin, target } )
        {
            PAD* pad = new PAD( fp );
            pad->SetNumber( wxString::Format( wxS( "%d" ), int( fp->Pads().size() ) + 1 ) );
            pad->SetAttribute( PAD_ATTRIB::SMD );
            pad->SetLayerSet( LSET( { F_Cu } ) );
            pad->SetSize( PADSTACK::ALL_LAYERS, at( 0.6, 0.6 ) );
            pad->SetNet( net );
            pad->SetPosition( pos );
            fp->Add( pad );
        }

        row.push_back( links.size() );
        links.push_back( { { code }, { pin }, { target }, { WIDTH } } );
    }

    TOPO_MESH              mesh( board );
    std::vector<TOPO_PLAN> plans = RouteSketch( mesh, links, WIDTH, pcbIUScale.mmToIU( 0.5 ), {}, { row } );
    std::vector<double>    halfway;
    std::set<int>          layers;

    for( size_t k = 0; k < links.size(); ++k )
    {
        BOOST_REQUIRE( plans[k].found );

        std::vector<VECTOR2D> line = lineOf( mesh, plans[k], links[k] );
        const double          middle = pcbIUScale.mmToIU( MIDDLE_Y );

        for( size_t i = 0; i < plans[k].steps.size(); ++i )
        {
            if( ( line[i].y < middle ) == ( line[i + 1].y < middle ) )
                continue;

            halfway.push_back( line[i].x + ( line[i + 1].x - line[i].x ) * ( middle - line[i].y ) / ( line[i + 1].y - line[i].y ) );
            layers.insert( plans[k].steps[i].layer );
        }
    }

    BOOST_CHECK_EQUAL( halfway.size(), links.size() );
    BOOST_CHECK_EQUAL( layers.size(), 1 );
    BOOST_CHECK( std::is_sorted( halfway.begin(), halfway.end() ) );
}


// Only one track fits between two balls, so a bus comes apart at the edge of the ball grid; up to there it stays
// together and passes a wall where it is wide enough for all of it, not each link where it fits alone.  From balls deep
// in the grid it gathers all along that edge
BOOST_DATA_TEST_CASE( SketchKeepsABusTogetherUpToTheBallsItLeadsTo, boost::unit_test::data::make( { false, true } ), fromBalls )
{
    BOARD               board;
    const int           WIDTH = pcbIUScale.mmToIU( 0.127 );
    const int           ROWS = 10, COLUMNS = fromBalls ? 20 : 10, FIRST_ROW = fromBalls ? 0 : 3, COLUMN = fromBalls ? 8 : 5, LINKS = 4;
    const double        PITCH = 0.8, HEADER_X = 3, HEADER_PAD = 0.6, WALL_X = 12;
    const double        WALL_STEP = 0.6, NARROW_Y = 11.5, NARROW = 0.2, WIDE_FROM = 13.5, WIDE_TO = 16, HEIGHT = 24;
    std::vector<BUNDLE> links;
    std::vector<size_t> row;

    auto at = []( double aX, double aY )
    {
        return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
    };

    auto addPart = [&]()
    {
        FOOTPRINT* fp = new FOOTPRINT( &board );
        board.Add( fp );
        return fp;
    };

    auto addPad = [&]( FOOTPRINT* aPart, const VECTOR2I& aAt, double aSize )
    {
        PAD* pad = new PAD( aPart );
        pad->SetAttribute( PAD_ATTRIB::SMD );
        pad->SetLayerSet( LSET( { F_Cu } ) );
        pad->SetSize( PADSTACK::ALL_LAYERS, at( aSize, aSize ) );
        pad->SetPosition( aAt );
        aPart->Add( pad );
        return pad;
    };

    PCB_SHAPE* outline = new PCB_SHAPE( &board, SHAPE_T::RECTANGLE );
    outline->SetLayer( Edge_Cuts );
    outline->SetStart( at( 0, 0 ) );
    outline->SetEnd( at( 40, HEIGHT ) );
    board.Add( outline );

    FOOTPRINT* wall = addPart();

    for( double y = NARROW_Y + NARROW + WALL_STEP / 2; y < HEIGHT; y += WALL_STEP )
    {
        if( y < WIDE_FROM || y > WIDE_TO )
            addPad( wall, at( WALL_X, y ), 0.5 );
    }

    for( double y = NARROW_Y - NARROW - WALL_STEP / 2; y > 0; y -= WALL_STEP )
        addPad( wall, at( WALL_X, y ), 0.5 );

    FOOTPRINT*        chip = addPart();
    std::vector<PAD*> balls;

    for( int i = 0; i < ROWS * COLUMNS; ++i )
        balls.push_back( addPad( chip, at( 20 + i % COLUMNS * PITCH, 8 + i / COLUMNS * PITCH ), 0.4 ) );

    FOOTPRINT* header = addPart();

    for( int k = 0; k < LINKS; ++k )
    {
        NETINFO_ITEM* net = new NETINFO_ITEM( &board, wxString::Format( wxS( "N%d" ), k + 1 ), k + 1 );
        board.Add( net );

        PAD* pin = addPad( header, at( HEADER_X, 10 + k ), HEADER_PAD );
        PAD* ball = balls[( FIRST_ROW + k ) * COLUMNS + COLUMN];
        pin->SetNet( net );
        ball->SetNet( net );
        row.push_back( links.size() );

        const VECTOR2I ends[] = { pin->GetPosition(), ball->GetPosition() };
        links.push_back( { { k + 1 }, { ends[fromBalls] }, { ends[!fromBalls] }, { WIDTH } } );
    }

    TOPO_MESH              mesh( board );
    std::vector<TOPO_PLAN> plans = RouteSketch( mesh, links, WIDTH, 0, {}, { row } );
    const double           wallAt = pcbIUScale.mmToIU( WALL_X );

    for( size_t k = 0; k < links.size(); ++k )
    {
        BOOST_REQUIRE( plans[k].found );

        const std::vector<VECTOR2D> line = lineOf( mesh, plans[k], links[k] );

        // One that never got on its bus comes in round the back of the header
        for( const VECTOR2D& at : line )
            BOOST_CHECK_GT( at.x, pcbIUScale.mmToIU( HEADER_X - HEADER_PAD / 2 ) - 1 );

        for( size_t i = 0; i + 1 < line.size(); ++i )
        {
            if( ( line[i].x < wallAt ) != ( line[i + 1].x < wallAt ) )
                BOOST_CHECK_GT( line[i].y + ( line[i + 1].y - line[i].y ) * ( wallAt - line[i].x ) / ( line[i + 1].x - line[i].x ), pcbIUScale.mmToIU( NARROW_Y + 1 ) );
        }
    }
}


// The plan of a lab board, to be looked at beside its own routing
// Tries are kept as if made one after another: an early one that takes long goes before a later one done sooner
BOOST_AUTO_TEST_CASE( TeamKeepsTheEarliestTryNotTheFastest )
{
    const int         CREW = 4, TRIES = 12, SLOW = 1, FAST = 2;
    const auto        LONG = std::chrono::milliseconds( 50 );
    TEAM              team( CREW );
    std::vector<int>  kept( CREW, -1 );
    std::atomic<bool> fastDone = false;
    {
        std::vector<std::jthread> crew;

        for( int me = 0; me < CREW; ++me )
        {
            crew.emplace_back( [&, me]()
            {
                kept[me] = team.FirstKept( me, 0, TRIES, [&]( int aTry )
                {
                    if( aTry == SLOW )
                    {
                        fastDone.wait( false );
                        std::this_thread::sleep_for( LONG );
                    }

                    if( aTry == FAST )
                    {
                        fastDone = true;
                        fastDone.notify_all();
                    }

                    return aTry == SLOW || aTry == FAST;
                } );
            } );
        }
    }

    BOOST_CHECK( kept == std::vector<int>( CREW, SLOW ) );
}


BOOST_AUTO_TEST_CASE( ATryThatAnEarlierOneBeatStops )
{
    constexpr int  CREW = 2;
    constexpr auto PATIENCE = std::chrono::seconds( 10 ); // far longer than a thread takes to see it

    TEAM              team( CREW );
    std::atomic<bool> laterRuns = false;
    std::atomic<bool> stopped = false;

    auto plan = [&]( int aMe )
    {
        return team.FirstKept( aMe, 0, CREW, [&]( int aTry )
        {
            const auto end = std::chrono::steady_clock::now() + PATIENCE;

            if( aTry == 0 )
            {
                while( !laterRuns && std::chrono::steady_clock::now() < end )
                    std::this_thread::yield();

                return true;
            }

            laterRuns = true;

            while( !team.Beaten( aMe ) && std::chrono::steady_clock::now() < end )
                std::this_thread::yield();

            stopped = team.Beaten( aMe );
            return true;
        } );
    };

    int         other = -1;
    std::thread second( [&]() { other = plan( 1 ); } );
    const int   first = plan( 0 );
    second.join();

    BOOST_CHECK( stopped );
    BOOST_CHECK_EQUAL( first, 0 );
    BOOST_CHECK_EQUAL( other, 0 );
}


// The tries of a plan are shared out between threads: the first that makes the board cheaper counts, not the first
// to be done, so the plan is the one a single thread makes
BOOST_AUTO_TEST_CASE( SketchIsTheSameWithAnyCrew )
{
    BOARD               board;
    const int           WIDTH = pcbIUScale.mmToIU( 0.15 );
    const int           LINKS = 10, STRIDE = 3; // the pins of one side meet those of the other in a mixed up order
    const int           CREW = 4;
    std::vector<BUNDLE> links;
    std::vector<size_t> row;

    auto at = []( double aX, double aY )
    {
        return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
    };

    PCB_SHAPE* outline = new PCB_SHAPE( &board, SHAPE_T::RECTANGLE );
    outline->SetLayer( Edge_Cuts );
    outline->SetStart( at( 0, 0 ) );
    outline->SetEnd( at( 20, 30 ) );
    board.Add( outline );

    FOOTPRINT* fp = new FOOTPRINT( &board );
    board.Add( fp );

    for( int i = 0; i < LINKS; ++i )
    {
        const int     code = i + 1;
        NETINFO_ITEM* net = new NETINFO_ITEM( &board, wxString::Format( wxS( "N%d" ), code ), code );
        board.Add( net );

        const VECTOR2I pin = at( 3 + i, 5 ), target = at( 3 + i * STRIDE % LINKS, 25 );

        for( const VECTOR2I& pos : { pin, target } )
        {
            PAD* pad = new PAD( fp );
            pad->SetNumber( wxString::Format( wxS( "%d" ), int( fp->Pads().size() ) + 1 ) );
            pad->SetAttribute( PAD_ATTRIB::SMD );
            pad->SetLayerSet( LSET( { F_Cu } ) );
            pad->SetSize( PADSTACK::ALL_LAYERS, at( 0.6, 0.6 ) );
            pad->SetNet( net );
            pad->SetPosition( pos );
            fp->Add( pad );
        }

        row.push_back( links.size() );
        links.push_back( { { code }, { pin }, { target }, { WIDTH } } );
    }

    TOPO_MESH mesh( board );

    auto planned = [&]( int aCrew )
    {
        std::vector<std::vector<std::pair<int, int>>> ways;

        for( const TOPO_PLAN& plan : RouteSketch( mesh, links, WIDTH, pcbIUScale.mmToIU( 0.5 ), {}, { row }, {}, nullptr, aCrew ) )
        {
            ways.emplace_back();

            for( const TOPO_PLAN::STEP& step : plan.steps )
                ways.back().emplace_back( step.edge, step.layer );
        }

        return ways;
    };

    BOOST_CHECK( planned( 1 ) == planned( CREW ) );
}


// Where the pins get their vias is found out on drafts: every link laid, but not tidied up to the end
BOOST_AUTO_TEST_CASE( DraftLaysTheLinksAndLeavesThemUntidy )
{
    BOARD               board;
    const int           WIDTH = pcbIUScale.mmToIU( 0.15 );
    const int           LINKS = 10, STRIDE = 3; // the pins of one side meet those of the other in a mixed up order
    std::vector<BUNDLE> links;
    std::vector<size_t> row;

    auto at = []( double aX, double aY )
    {
        return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
    };

    PCB_SHAPE* outline = new PCB_SHAPE( &board, SHAPE_T::RECTANGLE );
    outline->SetLayer( Edge_Cuts );
    outline->SetStart( at( 0, 0 ) );
    outline->SetEnd( at( 20, 30 ) );
    board.Add( outline );

    FOOTPRINT* fp = new FOOTPRINT( &board );
    board.Add( fp );

    for( int i = 0; i < LINKS; ++i )
    {
        const int     code = i + 1;
        NETINFO_ITEM* net = new NETINFO_ITEM( &board, wxString::Format( wxS( "N%d" ), code ), code );
        board.Add( net );

        const VECTOR2I pin = at( 3 + i, 5 ), target = at( 3 + i * STRIDE % LINKS, 25 );

        for( const VECTOR2I& pos : { pin, target } )
        {
            PAD* pad = new PAD( fp );
            pad->SetNumber( wxString::Format( wxS( "%d" ), int( fp->Pads().size() ) + 1 ) );
            pad->SetAttribute( PAD_ATTRIB::SMD );
            pad->SetLayerSet( LSET( { F_Cu } ) );
            pad->SetSize( PADSTACK::ALL_LAYERS, at( 0.6, 0.6 ) );
            pad->SetNet( net );
            pad->SetPosition( pos );
            fp->Add( pad );
        }

        row.push_back( links.size() );
        links.push_back( { { code }, { pin }, { target }, { WIDTH } } );
    }

    TOPO_MESH mesh( board );

    auto vias = [&]( bool aDraft )
    {
        LANES_GIVEN found;
        found.draft = aDraft;
        size_t count = 0;

        for( const TOPO_PLAN& plan : RouteSketch( mesh, links, WIDTH, pcbIUScale.mmToIU( 0.5 ), {}, { row }, {}, &found ) )
        {
            BOOST_CHECK( plan.found );
            count += plan.changes.size();
        }

        return count;
    };

    BOOST_CHECK_LT( vias( false ), vias( true ) );
}


BOOST_AUTO_TEST_CASE( SketchDump )
{
    std::unique_ptr<BOARD> board = labBoard();

    if( !board )
        return;

    // Planned afresh, but for the differential pairs, whose tracks route_board keeps
    std::vector<PCB_TRACK*> tracks( board->Tracks().begin(), board->Tracks().end() );

    for( PCB_TRACK* track : tracks )
    {
        int p, n;

        if( !DRC_ENGINE::IsNetADiffPair( board.get(), track->GetNet(), p, n ) )
            board->Remove( track );
    }

    TOPO_MESH           mesh( *board );
    std::vector<BUNDLE> links;

    for( const BUNDLE& bus : FindBuses( *board ) )
    {
        for( size_t k = 0; k < bus.nets.size(); ++k )
        {
            int p, n;

            if( !DRC_ENGINE::IsNetADiffPair( board.get(), board->FindNet( bus.nets[k] ), p, n ) )
                links.push_back( { { bus.nets[k] }, { bus.from[k] }, { bus.to[k] }, { bus.width[k] } } );
        }
    }

    std::vector<TOPO_PLAN> plans = RouteSketch( mesh, links, board->GetDesignSettings().m_MinClearance,
                                                board->GetDesignSettings().GetCurrentViaSize(), PlaneLayers( *board ) );

    for( size_t i = 0; i < links.size(); ++i )
    {
        if( !plans[i].found )
        {
            std::cout << "FAIL " << links[i].nets[0] << std::endl;
            continue;
        }

        std::vector<VECTOR2D> line = lineOf( mesh, plans[i], links[i] );

        for( size_t k = 0; k + 1 < line.size(); ++k )
        {
            int layer = plans[i].steps.empty() ? 0 : plans[i].steps[std::min( k, plans[i].steps.size() - 1 )].layer;

            std::cout << "PATH " << i << " " << layer << " " << line[k].x / 1e6 << " " << line[k].y / 1e6 << " "
                      << line[k + 1].x / 1e6 << " " << line[k + 1].y / 1e6 << std::endl;
        }

        std::cout << "VIAS " << plans[i].changes.size() << std::endl;
    }
}


BOOST_AUTO_TEST_CASE( PinsSharingATriangleGetAStraightLane )
{
    BOARD  board;
    BUNDLE link{ { 1 }, { VECTOR2I( 0, 0 ) }, { VECTOR2I( 1000000, 0 ) }, { 150000 } };

    TOPO_PLAN plan;
    plan.found = true;

    auto lanes = BuildLanes( TOPO_MESH( board ), plan, link, 300000, nullptr );

    BOOST_REQUIRE_EQUAL( lanes[1].size(), 1 );
    BOOST_CHECK( lanes[1][0].front().A == link.from[0] );
    BOOST_CHECK( lanes[1][0].front().B == link.to[0] );
}

BOOST_AUTO_TEST_SUITE_END()
