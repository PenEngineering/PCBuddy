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

#include <board.h>
#include <board_design_settings.h>
#include <footprint.h>
#include <pad.h>
#include <pcbuddy/pcb/topo/plan.h>
#include <pcbuddy/pcb/topo/topo_mesh.h>

#include <iostream>


static std::unique_ptr<BOARD> labBoard()
{
    const char* path = std::getenv( "PCBUDDY_MESH_BOARD" );
    return path ? KI_TEST::ReadBoardFromFileOrStream( path ) : nullptr;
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


BOOST_AUTO_TEST_SUITE_END()
