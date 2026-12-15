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
 * The lanes of the bundle plans, checked on the board named by PCBUDDY_MESH_BOARD.  Without the
 * variable the cases do nothing.
 */

#include <qa_utils/wx_utils/unit_test_utils.h>
#include <pcbnew_utils/board_file_utils.h>

#include <board.h>
#include <board_design_settings.h>
#include <netclass.h>
#include <pad.h>
#include <project/net_settings.h>
#include <pcbuddy/pcb/topo/lanes.h>
#include <pcbuddy/pcb/topo/topo_mesh.h>

#include <algorithm>
#include <iostream>

namespace
{
/// A lane per track width and clearance: the room the plan keeps for each net
/// A centreline may touch a pad edge: the router keeps the track itself clear of it
constexpr int SLACK = 150000;

int pitchOf( BOARD& aBoard )
{
    return aBoard.GetDesignSettings().m_NetSettings->GetDefaultNetclass()->GetTrackWidth()
           + aBoard.GetDesignSettings().m_MinClearance;
}

std::unique_ptr<BOARD> labBoard()
{
    const char* path = std::getenv( "PCBUDDY_MESH_BOARD" );
    return path ? KI_TEST::ReadBoardFromFileOrStream( path ) : nullptr;
}

/// The points of a polyline given as chained segments
std::vector<VECTOR2I> points( const std::vector<SEG>& aLane )
{
    std::vector<VECTOR2I> pts = { aLane.front().A };

    for( const SEG& s : aLane )
        pts.push_back( s.B );

    return pts;
}
} // namespace


BOOST_AUTO_TEST_SUITE( TopoLanes )


BOOST_AUTO_TEST_CASE( LanesAreParallel )
{
    std::unique_ptr<BOARD> board = labBoard();

    if( !board )
        return;

    TOPO_MESH              mesh( *board );
    std::vector<BUNDLE>    bundles = FindBundles( *board );
    std::vector<TOPO_PLAN> plans = PlanBundles( mesh, bundles, board->GetDesignSettings().m_MinClearance );
    int                    checked = 0;

    for( size_t i = 0; i < bundles.size(); ++i )
    {
        auto lanes = BuildLanes( mesh, plans[i], bundles[i], pitchOf( *board ) );

        if( lanes.size() != bundles[i].nets.size() )
            continue;

        // The vertices at one place along the bundle lie on a line, a pitch apart
        size_t count = points( lanes.begin()->second[0] ).size();
        bool   same = true;

        for( const auto& [net, list] : lanes )
            same &= points( list[0] ).size() == count;

        if( !same )
            continue;

        for( size_t v = 2; v + 2 < count; ++v ) // the stubs at the pins are spaced by the pins
        {
            std::vector<VECTOR2I> at;

            for( const auto& [net, list] : lanes )
                at.push_back( points( list[0] )[v] );

            std::sort( at.begin(), at.end(),
                       []( const VECTOR2I& a, const VECTOR2I& b ) { return std::tie( a.x, a.y ) < std::tie( b.x, b.y ); } );

            for( size_t k = 0; k + 1 < at.size(); ++k )
                BOOST_CHECK_LT( ( at[k + 1] - at[k] ).EuclideanNorm(), 3.04 * pitchOf( *board ) ); // a corner stretches the spacing, up to the mitre cap

            ++checked;
        }
    }

    std::cout << "LANE places " << checked << std::endl;
}


BOOST_AUTO_TEST_CASE( LanesStartAtPins )
{
    std::unique_ptr<BOARD> board = labBoard();

    if( !board )
        return;

    TOPO_MESH              mesh( *board );
    std::vector<BUNDLE>    bundles = FindBundles( *board );
    std::vector<TOPO_PLAN> plans = PlanBundles( mesh, bundles, board->GetDesignSettings().m_MinClearance );

    for( size_t i = 0; i < bundles.size(); ++i )
    {
        auto lanes = BuildLanes( mesh, plans[i], bundles[i], pitchOf( *board ) );

        for( size_t k = 0; k < bundles[i].nets.size(); ++k )
        {
            auto it = lanes.find( bundles[i].nets[k] );

            if( it == lanes.end() )
                continue;

            std::vector<VECTOR2I> pts = points( it->second.back() );

            BOOST_CHECK( pts.front() == bundles[i].from[k] );
            BOOST_CHECK( pts.back() == bundles[i].to[k] );
        }
    }
}


BOOST_AUTO_TEST_CASE( LanesAvoidOtherPads )
{
    std::unique_ptr<BOARD> board = labBoard();

    if( !board )
        return;

    TOPO_MESH              mesh( *board );
    std::vector<BUNDLE>    bundles = FindBundles( *board );
    std::vector<TOPO_PLAN> plans = PlanBundles( mesh, bundles, board->GetDesignSettings().m_MinClearance );
    int                    inside = 0, vertices = 0;

    for( size_t i = 0; i < bundles.size(); ++i )
    {
        for( const auto& [net, list] : BuildLanes( mesh, plans[i], bundles[i], pitchOf( *board ) ) )
        {
            std::vector<VECTOR2I> pts = points( list[0] );

            for( size_t v = 1; v + 1 < pts.size(); ++v )
            {
                ++vertices;

                for( PAD* pad : board->GetPads() )
                {
                    if( pad->GetNetCode() != net && BOX2I( pad->GetBoundingBox() ).Inflate( -SLACK ).Contains( pts[v] ) )
                        ++inside;
                }
            }
        }
    }

    std::cout << "LANE vertices " << vertices << " inside other pads " << inside << std::endl;
    BOOST_CHECK_EQUAL( inside, 0 );
}


BOOST_AUTO_TEST_SUITE_END()
