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

#include <pcbuddy/pcb/topo/topo_mesh.h>

#include <board.h>
#include <board_design_settings.h>
#include <delaunator.hpp>
#include <footprint.h>
#include <geometry/seg.h>
#include <geometry/shape_poly_set.h>
#include <netclass.h>
#include <pad.h>
#include <pcb_track.h>
#include <project/net_settings.h>

#include <algorithm>
#include <map>
#include <set>


TOPO_MESH::TOPO_MESH( BOARD& aBoard, int aSample ) :
        m_board( aBoard ),
        m_layers( aBoard.GetEnabledLayers().CuStack() )
{
    std::map<std::pair<int, int>, int> at;

    auto node = [&]( const VECTOR2I& aPos ) -> TOPO_NODE&
    {
        auto [it, added] = at.emplace( std::make_pair( aPos.x, aPos.y ), int( m_nodes.size() ) );

        if( added )
            m_nodes.push_back( { aPos, { 0, 0 }, {}, 0 } );

        return m_nodes[it->second];
    };

    for( FOOTPRINT* fp : aBoard.Footprints() )
    {
        for( PAD* pad : fp->Pads() )
        {
            TOPO_NODE& n = node( pad->GetPosition() );
            BOX2I      box = pad->GetBoundingBox();

            n.half.x = std::max<int>( n.half.x, box.GetWidth() / 2 );
            n.half.y = std::max<int>( n.half.y, box.GetHeight() / 2 );
            n.layers |= pad->GetLayerSet() & LSET::AllCuMask();
            n.net = pad->GetNetCode();
        }
    }

    for( PCB_TRACK* track : aBoard.Tracks() )
    {
        if( track->Type() != PCB_VIA_T )
            continue;

        TOPO_NODE& n = node( track->GetStart() );
        int        r = static_cast<PCB_VIA*>( track )->GetWidth( PADSTACK::ALL_LAYERS ) / 2;

        n.half = { std::max( n.half.x, r ), std::max( n.half.y, r ) };
        n.layers |= LSET::AllCuMask();
        n.net = track->GetNetCode();
    }

    // The outline as dense samples: the triangulation then follows it closely enough that the
    // triangles outside the board can be told from those inside
    SHAPE_POLY_SET outline;
    std::vector<SEG> walls;
    BOX2I          area = aBoard.GetBoardEdgesBoundingBox();

    if( aBoard.GetBoardPolygonOutlines( outline, true ) )
    {
        for( int o = 0; o < outline.OutlineCount(); ++o )
        {
            for( int c = 0; c < outline.HoleCount( o ) + 1; ++c )
            {
                const SHAPE_LINE_CHAIN& chain = c == 0 ? outline.Outline( o ) : outline.Hole( o, c - 1 );

                for( int i = 0; i < chain.PointCount(); ++i )
                {
                    VECTOR2I a = chain.CPoint( i );
                    VECTOR2I b = chain.CPoint( ( i + 1 ) % chain.PointCount() );
                    int      n = std::max( 1, int( ( b - a ).EuclideanNorm() / aSample ) + 1 );

                    walls.emplace_back( a, b );

                    for( int k = 0; k < n; ++k )
                        node( a + ( b - a ) * k / n );
                }
            }
        }
    }
    else
    {
        if( area.GetWidth() <= 0 || area.GetHeight() <= 0 )
        {
            area = aBoard.ComputeBoundingBox( false );
            area.Inflate( pcbIUScale.mmToIU( 1.0 ) );
        }

        for( const VECTOR2I& corner : { area.GetOrigin(), VECTOR2I( area.GetRight(), area.GetTop() ), area.GetEnd(),
                                        VECTOR2I( area.GetLeft(), area.GetBottom() ) } )
            node( corner );
    }

    if( m_nodes.size() < 3 )
        return;

    std::vector<double> coords;

    for( const TOPO_NODE& n : m_nodes )
    {
        coords.push_back( n.pos.x );
        coords.push_back( n.pos.y );
    }

    delaunator::Delaunator d( coords );

    // Keep the triangles whose centre is on the board; an outline that did not load keeps all
    bool haveOutline = outline.OutlineCount() > 0;

    for( size_t t = 0; t + 2 < d.triangles.size(); t += 3 )
    {
        std::array<int, 3> tri = { int( d.triangles[t] ), int( d.triangles[t + 1] ), int( d.triangles[t + 2] ) };
        VECTOR2I           centre = ( m_nodes[tri[0]].pos + m_nodes[tri[1]].pos + m_nodes[tri[2]].pos ) / 3;

        if( haveOutline && !outline.Contains( centre ) )
            continue;

        // A triangle with a side across the outline would let a route leave the board.  Samples sit
        // on the wall to the nearest nm, so a side that starts on it is not across it.
        bool across = false;

        for( int i = 0; i < 3 && !across; ++i )
        {
            SEG side( m_nodes[tri[i]].pos, m_nodes[tri[( i + 1 ) % 3]].pos );

            for( const SEG& wall : walls )
            {
                across = !wall.ApproxCollinear( side, 2000 ) && wall.Distance( side.A ) > 1000
                         && wall.Distance( side.B ) > 1000 && wall.Intersect( side, true, false ).has_value();

                if( across )
                    break;
            }
        }

        if( across )
            continue;

        m_triangles.push_back( tri );
    }

    // An edge belongs to the mesh when a kept triangle has it
    std::set<std::pair<int, int>> seen;

    for( const std::array<int, 3>& tri : m_triangles )
    {
        for( int i = 0; i < 3; ++i )
        {
            int a = tri[i];
            int b = tri[( i + 1 ) % 3];

            if( seen.insert( { std::min( a, b ), std::max( a, b ) } ).second )
                m_edges.push_back( { std::min( a, b ), std::max( a, b ) } );
        }
    }

    // Obstacles with a body, to find the edges that run through one that is not at their ends
    std::vector<int> bodies;

    for( int i = 0; i < int( m_nodes.size() ); ++i )
    {
        if( m_nodes[i].half.x > 0 || m_nodes[i].half.y > 0 )
            bodies.push_back( i );
    }

    m_blocked.assign( m_edges.size(), 0 );
    m_blockers.assign( m_edges.size(), {} );

    for( size_t e = 0; e < m_edges.size(); ++e )
    {
        BOX2I reach( m_nodes[m_edges[e].a].pos );
        reach.Merge( m_nodes[m_edges[e].b].pos );

        for( int n : bodies )
        {
            if( n == m_edges[e].a || n == m_edges[e].b )
                continue;

            const TOPO_NODE& node = m_nodes[n];
            BOX2I            body( node.pos - node.half, node.half * 2 );

            if( !reach.Intersects( body ) || !body.Intersects( m_nodes[m_edges[e].a].pos, m_nodes[m_edges[e].b].pos ) )
                continue;

            m_blockers[e].push_back( n );

            for( size_t l = 0; l < m_layers.size(); ++l )
                m_blocked[e] |= uint32_t( node.layers.Contains( m_layers[l] ) ) << l;
        }
    }

    // A track already on the board cannot be crossed on its layer either
    m_trackBlocked.assign( m_edges.size(), 0 );

    for( const TOPO_CROSSING& c : Crossings() )
    {
        m_blocked[c.edge] |= uint32_t( 1 ) << c.layer;
        m_trackBlocked[c.edge] |= uint32_t( 1 ) << c.layer;
    }
}


bool TOPO_MESH::Blocked( int aEdge, int aLayer, const std::set<int>& aNets ) const
{
    if( m_trackBlocked[aEdge] >> aLayer & 1 )
        return true;

    for( int n : m_blockers[aEdge] )
    {
        const TOPO_NODE& node = m_nodes[n];

        if( node.layers.Contains( m_layers[aLayer] ) && !( node.net > 0 && aNets.count( node.net ) ) )
            return true;
    }

    return false;
}


/// Whether aPos lies in the triangle, edges included, either winding.
static bool inside( const std::vector<TOPO_NODE>& aNodes, const std::array<int, 3>& aTri, const VECTOR2I& aPos )
{
    int sign = 0;

    for( int i = 0; i < 3; ++i )
    {
        VECTOR2L a = aNodes[aTri[i]].pos;
        VECTOR2L b = aNodes[aTri[( i + 1 ) % 3]].pos;
        int64_t  c = ( b - a ).Cross( VECTOR2L( aPos ) - a );

        if( c != 0 )
        {
            if( sign && ( c > 0 ) != ( sign > 0 ) )
                return false;

            sign = c > 0 ? 1 : -1;
        }
    }

    return true;
}


int TOPO_MESH::Locate( const VECTOR2I& aPos ) const
{
    for( int t = 0; t < int( m_triangles.size() ); ++t )
    {
        if( inside( m_nodes, m_triangles[t], aPos ) )
            return t;
    }

    return -1;
}


int TOPO_MESH::radius( int aNode, const VECTOR2I& aDir, int aLayer ) const
{
    const TOPO_NODE& n = m_nodes[aNode];
    double           len = aDir.EuclideanNorm();

    if( !n.layers.Contains( m_layers[aLayer] ) || len == 0 )
        return 0;

    return int( ( std::abs( double( aDir.x ) ) * n.half.x + std::abs( double( aDir.y ) ) * n.half.y ) / len );
}


int TOPO_MESH::Gap( int aEdge, int aLayer ) const
{
    const TOPO_EDGE& e = m_edges[aEdge];
    VECTOR2I         dir = m_nodes[e.b].pos - m_nodes[e.a].pos;

    return std::max( 0, int( dir.EuclideanNorm() ) - radius( e.a, dir, aLayer ) - radius( e.b, dir, aLayer ) );
}


std::vector<TOPO_CROSSING> TOPO_MESH::Crossings() const
{
    std::vector<TOPO_CROSSING> result;

    for( PCB_TRACK* track : m_board.Tracks() )
    {
        if( track->Type() == PCB_VIA_T )
            continue;

        int layer = std::find( m_layers.begin(), m_layers.end(), track->GetLayer() ) - m_layers.begin();

        if( layer == int( m_layers.size() ) )
            continue;

        VECTOR2D r = track->GetStart();
        VECTOR2D s = VECTOR2D( track->GetEnd() ) - r;

        for( int i = 0; i < int( m_edges.size() ); ++i )
        {
            VECTOR2I dir = m_nodes[m_edges[i].b].pos - m_nodes[m_edges[i].a].pos;
            VECTOR2D p = m_nodes[m_edges[i].a].pos;
            VECTOR2D q = dir;
            double   cross = q.Cross( s );

            if( cross == 0 )
                continue;

            double t = ( r - p ).Cross( s ) / cross;
            double u = ( r - p ).Cross( q ) / cross;
            double len = dir.EuclideanNorm();

            // A track leaving a pad at the end of an edge does not pass through the edge
            if( u >= 0 && u < 1 && t > radius( m_edges[i].a, dir, layer ) / len
                && t < 1 - radius( m_edges[i].b, dir, layer ) / len )
            {
                result.push_back( { i, layer, track->GetNetCode(), track->GetWidth(), t } );
            }
        }
    }

    return result;
}


int TOPO_MESH::Overflows( const std::vector<TOPO_CROSSING>& aCrossings ) const
{
    // The board's own minimum: hand routing runs tighter than the default netclass
    int clearance = m_board.GetDesignSettings().m_MinClearance;

    std::map<std::pair<int, int>, std::map<int, int>> widths; ///< edge, layer -> net -> width

    for( const TOPO_CROSSING& c : aCrossings )
    {
        int& w = widths[{ c.edge, c.layer }][c.net];
        w = std::max( w, c.width );
    }

    int over = 0;

    for( const auto& [key, nets] : widths )
    {
        int need = clearance;

        for( const auto& [net, width] : nets )
        {
            // A track joining the two obstacles at the ends of its edge is their connection, not a passer-by
            if( m_nodes[m_edges[key.first].a].net == net && m_nodes[m_edges[key.first].b].net == net )
                continue;

            need += width + clearance;
        }

        // A net needs no clearance from an obstacle of its own net
        for( int end : { m_edges[key.first].a, m_edges[key.first].b } )
        {
            if( m_nodes[end].net > 0 && nets.count( m_nodes[end].net ) )
                need -= clearance;
        }

        over += need > Gap( key.first, key.second );
    }

    return over;
}
