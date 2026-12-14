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
 * The topological mesh checked on the board named by PCBUDDY_MESH_BOARD (a hand-routed one, so its
 * own tracks must fit the mesh).  Without the variable the cases do nothing.
 */

#include <qa_utils/wx_utils/unit_test_utils.h>
#include <pcbnew_utils/board_file_utils.h>

#include <board.h>
#include <footprint.h>
#include <geometry/seg.h>
#include <geometry/shape_poly_set.h>
#include <pad.h>
#include <pcbuddy/pcb/topo/topo_mesh.h>

#include <iostream>
#include <set>


static std::unique_ptr<BOARD> labBoard()
{
    const char* path = std::getenv( "PCBUDDY_MESH_BOARD" );
    return path ? KI_TEST::ReadBoardFromFileOrStream( path ) : nullptr;
}


BOOST_AUTO_TEST_SUITE( TopoMesh )


BOOST_AUTO_TEST_CASE( MeshCoversBoard )
{
    std::unique_ptr<BOARD> board = labBoard();

    if( !board )
        return;

    TOPO_MESH mesh( *board );

    for( FOOTPRINT* fp : board->Footprints() )
    {
        for( PAD* pad : fp->Pads() )
            BOOST_CHECK_MESSAGE( mesh.Locate( pad->GetPosition() ) >= 0, "pad outside mesh at " << pad->GetPosition() );
    }
}


BOOST_AUTO_TEST_CASE( DuplicatePadsDedupe )
{
    std::unique_ptr<BOARD> board = labBoard();

    if( !board )
        return;

    TOPO_MESH                     mesh( *board );
    std::set<std::pair<int, int>> seen;

    for( const TOPO_NODE& n : mesh.Nodes() )
        BOOST_CHECK( seen.insert( { n.pos.x, n.pos.y } ).second );
}


BOOST_AUTO_TEST_CASE( OutlineIsConstrained )
{
    std::unique_ptr<BOARD> board = labBoard();

    if( !board )
        return;

    TOPO_MESH      mesh( *board );
    SHAPE_POLY_SET outline;
    BOOST_REQUIRE( board->GetBoardPolygonOutlines( outline, true ) );

    int crossing = 0;

    for( int o = 0; o < outline.OutlineCount(); ++o )
    {
        for( int c = 0; c < outline.HoleCount( o ) + 1; ++c )
        {
            const SHAPE_LINE_CHAIN& chain = c == 0 ? outline.Outline( o ) : outline.Hole( o, c - 1 );

            for( int i = 0; i < chain.PointCount(); ++i )
            {
                SEG wall( chain.CPoint( i ), chain.CPoint( ( i + 1 ) % chain.PointCount() ) );

                for( const TOPO_EDGE& e : mesh.Edges() )
                {
                    SEG edge( mesh.Nodes()[e.a].pos, mesh.Nodes()[e.b].pos );

                    // An edge lying along the wall between two samples is on the outline, not across it
                    // Samples sit on the wall to the nearest nm, so an edge that starts on it is not across it
                    if( !wall.ApproxCollinear( edge, 2000 ) && wall.Distance( edge.A ) > 1000
                        && wall.Distance( edge.B ) > 1000 )
                        crossing += wall.Intersect( edge, true, false ).has_value();
                }
            }
        }
    }

    BOOST_CHECK_EQUAL( crossing, 0 );
}


BOOST_AUTO_TEST_CASE( HumanTracksFit )
{
    std::unique_ptr<BOARD> board = labBoard();

    if( !board )
        return;

    TOPO_MESH mesh( *board );
    auto      crossings = mesh.Crossings();

    std::cout << "MESH nodes " << mesh.Nodes().size() << " edges " << mesh.Edges().size() << " triangles "
              << mesh.Triangles().size() << " crossings " << crossings.size() << " overflows "
              << mesh.Overflows( crossings ) << std::endl;

    BOOST_CHECK_EQUAL( mesh.Overflows( crossings ), 0 );
}


BOOST_AUTO_TEST_SUITE_END()
