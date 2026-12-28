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
#include <pcb_shape.h>
#include <pcb_track.h>
#include <project/net_settings.h>
#include <zone.h>

#include <algorithm>
#include <limits>
#include <map>
#include <set>

constexpr int TRACK_PIECE_MIN = 100000; ///< a track on the board is not cut into pieces shorter than this, in nm
constexpr int ON_TRACK = 1000;           ///< a node this near a track's centre line lies on it, in nm: rounding
constexpr int VIA_STEP = 50000;           ///< from one place for a via tried along an edge to the next, in nm
constexpr int DRAWING_ERROR = 20000;     ///< how far the outline of a copper drawing may be off where it is round, in nm
constexpr int OPEN_SPACING = 2000000; ///< between the free points in open areas, in nm: room for a bus of eight


std::map<std::pair<int, PCB_LAYER_ID>, SHAPE_POLY_SET> CopperAreas( const BOARD& aBoard )
{
    std::map<std::pair<int, PCB_LAYER_ID>, SHAPE_POLY_SET> copper;

    auto draw = [&]( const BOARD_ITEM* aItem )
    {
        if( aItem->Type() != PCB_SHAPE_T || !aItem->IsOnCopperLayer() )
            return;

        const PCB_SHAPE* shape = static_cast<const PCB_SHAPE*>( aItem );

        for( PCB_LAYER_ID layer : aBoard.GetEnabledLayers().CuStack() )
        {
            if( shape->IsOnLayer( layer ) )
                shape->TransformShapeToPolygon( copper[{ shape->GetNetCode(), layer }], layer, 0, DRAWING_ERROR, ERROR_OUTSIDE );
        }
    };

    // A pad of a shape of its own: its position and size tell only of the pin it was drawn round
    auto outline = [&]( const PAD* aPad )
    {
        for( PCB_LAYER_ID layer : LSET( aPad->GetLayerSet() & LSET::AllCuMask() ).Seq() )
        {
            if( aPad->GetShape( layer ) == PAD_SHAPE::CUSTOM )
                aPad->TransformShapeToPolygon( copper[{ aPad->GetNetCode(), layer }], layer, 0, DRAWING_ERROR, ERROR_OUTSIDE );
        }
    };

    for( const BOARD_ITEM* item : aBoard.Drawings() )
        draw( item );

    for( const FOOTPRINT* fp : aBoard.Footprints() )
    {
        for( const BOARD_ITEM* item : fp->GraphicalItems() )
            draw( item );

        for( const PAD* pad : fp->Pads() )
            outline( pad );
    }

    for( auto& [key, shape] : copper )
        shape.Simplify();

    return copper;
}


int TrackClearance( const BOARD& aBoard )
{
    const BOARD_DESIGN_SETTINGS& settings = aBoard.GetDesignSettings();

    return std::max( settings.m_MinClearance, settings.m_NetSettings->GetDefaultNetclass()->GetClearance() );
}


double BoxReach( const VECTOR2D& aHalf, double aRound, const VECTOR2D& aDir )
{
    return std::abs( aDir.x ) * ( aHalf.x - aRound ) + std::abs( aDir.y ) * ( aHalf.y - aRound ) + aRound;
}


void TOPO_NODE::BODY::Grow( const VECTOR2I& aHalf, int aRound )
{
    // Of two obstacles on one spot the sharper corners count
    round = half == VECTOR2I( 0, 0 ) ? aRound : std::min( round, aRound );
    half = { std::max( half.x, aHalf.x ), std::max( half.y, aHalf.y ) };
}


void TOPO_NODE::Grow( const VECTOR2I& aHalf, int aRound, const LSET& aLayers )
{
    BODY all{ half, round };

    all.Grow( aHalf, aRound );
    half = all.half;
    round = all.round;
    layers |= aLayers;

    for( PCB_LAYER_ID layer : aLayers )
        bodies[layer].Grow( aHalf, aRound );
}


TOPO_NODE::BODY TOPO_NODE::Body( PCB_LAYER_ID aLayer ) const
{
    const auto body = bodies.find( aLayer );

    return body == bodies.end() ? BODY{ half, round } : body->second;
}


BOX2I TOPO_NODE::Box( PCB_LAYER_ID aLayer ) const
{
    const BODY body = Body( aLayer );

    return BOX2I( pos - body.half, body.half * 2 );
}


bool TOPO_NODE::Cuts( const SEG& aEdge, PCB_LAYER_ID aLayer ) const
{
    const BOX2I box = Box( aLayer );

    return layers.Contains( aLayer ) && !box.Contains( aEdge.A ) && !box.Contains( aEdge.B ) && box.Intersects( aEdge.A, aEdge.B );
}


double TOPO_NODE::Reach( const VECTOR2D& aDir, PCB_LAYER_ID aLayer ) const
{
    const BODY body = Body( aLayer );

    return BoxReach( VECTOR2D( body.half ), body.round, aDir );
}


/// Radius of the corners of the box round a pad, 0 for a shape that fills them
static int padRound( const PAD& aPad, const BOX2I& aBox )
{
    const int most = std::min( aBox.GetWidth(), aBox.GetHeight() ) / 2;
    int       round = most;

    aPad.Padstack().ForEachUniqueLayer(
            [&]( PCB_LAYER_ID aLayer )
            {
                const PAD_SHAPE shape = aPad.GetShape( aLayer );
                const bool      straight = aPad.GetOrientation().IsCardinal();

                if( shape == PAD_SHAPE::ROUNDRECT && straight )
                    round = std::min( round, aPad.GetRoundRectCornerRadius( aLayer ) );
                else if( shape != PAD_SHAPE::CIRCLE && !( shape == PAD_SHAPE::OVAL && straight ) )
                    round = 0;
            } );

    return round;
}


/// Whether a body makes the end of an edge wider on a layer: the end lies inside it, or it is the same net's and too near
/// for a track to pass between them
static bool widens( const TOPO_NODE& aBody, const TOPO_NODE& aEnd, PCB_LAYER_ID aLayer, int aTight )
{
    const BOX2I box = aBody.Box( aLayer );

    if( !aBody.layers.Contains( aLayer ) )
        return false;

    return box.Contains( aEnd.pos )
           || ( aBody.net > 0 && aBody.net == aEnd.net && aEnd.layers.Contains( aLayer )
                && box.GetInflated( aTight ).Intersects( aEnd.Box( aLayer ) ) );
}


TOPO_MESH::TOPO_MESH( BOARD& aBoard, const std::vector<std::pair<VECTOR2I, PCB_LAYER_ID>>& aTurns, int aSample ) :
        m_board( aBoard ),
        m_layers( aBoard.GetEnabledLayers().CuStack() )
{
    std::map<std::pair<int, int>, int> at;

    // The room the board asks of a hole and of its edge, beyond the clearance tracks keep from everything
    const int holeMore = std::max( 0, aBoard.GetDesignSettings().m_HoleClearance - TrackClearance( aBoard ) );
    const int edgeMore = std::max( 0, aBoard.GetDesignSettings().m_CopperEdgeClearance - TrackClearance( aBoard ) );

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
            // An opening in the paste or mask only is no obstacle: tracks run under it
            if( ( pad->GetLayerSet() & LSET::AllCuMask() ).none() && !pad->HasHole() )
                continue;

            TOPO_NODE& n = node( pad->GetPosition() );
            BOX2I      box = pad->GetShape( PADSTACK::ALL_LAYERS ) == PAD_SHAPE::CUSTOM
                                     ? BOX2I::ByCenter( pad->GetPosition(), pad->GetSize( PADSTACK::ALL_LAYERS ) )
                                     : pad->GetBoundingBox();

            n.Grow( { int( box.GetWidth() / 2 ), int( box.GetHeight() / 2 ) }, padRound( *pad, box ),
                    ( pad->HasHole() ? LSET::AllCuMask() : pad->GetLayerSet() ) & LSET::AllCuMask() );

            // Where the board asks more room of a hole than tracks keep, the hole counts as that much larger
            if( pad->HasHole() )
            {
                const BOX2I    drill = pad->GetEffectiveHoleShape()->BBox( holeMore );
                const VECTOR2I half( drill.GetWidth() / 2, drill.GetHeight() / 2 );

                if( half.x > n.half.x || half.y > n.half.y )
                    n.Grow( half, std::min( half.x, half.y ), LSET::AllCuMask() );
            }

            n.net = pad->GetNetCode();
        }
    }

    for( PCB_TRACK* track : aBoard.Tracks() )
    {
        if( track->Type() != PCB_VIA_T )
            continue;

        TOPO_NODE& n = node( track->GetStart() );
        int        r = static_cast<PCB_VIA*>( track )->GetWidth( PADSTACK::ALL_LAYERS ) / 2;

        n.Grow( { r, r }, r, LSET::AllCuMask() );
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
                    {
                        TOPO_NODE& sample = node( a + KiROUND( VECTOR2D( b - a ) * k / n ) );

                        if( sample.layers.none() )
                            sample.Grow( { edgeMore, edgeMore }, edgeMore, {} );
                    }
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

    // Rule areas no track may enter: their outline is sampled like the board's, so that edges end on it
    std::vector<std::pair<SHAPE_POLY_SET, LSET>> closed;

    auto close = [&]( const ZONE* aZone )
    {
        if( !aZone->GetIsRuleArea() || !aZone->GetDoNotAllowTracks() )
            return;

        const SHAPE_POLY_SET shape = aZone->GetBoardOutline();

        for( auto it = shape.CIterateSegmentsWithHoles(); it; it++ )
        {
            const SEG wall = *it;
            const int n = wall.Length() / aSample + 1;

            for( int k = 0; k < n; ++k )
            {
                const VECTOR2I p = wall.A + KiROUND( VECTOR2D( wall.B - wall.A ) * k / n );

                if( outline.OutlineCount() == 0 || outline.Contains( p ) )
                    node( p );
            }
        }

        closed.emplace_back( shape, aZone->GetLayerSet() );
    };

    for( const ZONE* zone : aBoard.Zones() )
        close( zone );

    for( const FOOTPRINT* fp : aBoard.Footprints() )
    {
        for( const ZONE* zone : fp->Zones() )
            close( zone );
    }

    // Tracks already on the board and the outlines of copper drawings, cut into pieces short enough that no
    // other node comes between the ends of one: the triangulation then runs along them, and the room beside
    // them stays usable
    for( PCB_TRACK* track : aBoard.Tracks() )
    {
        if( track->Type() != PCB_VIA_T )
            m_pieces.push_back( { SEG( track->GetStart(), track->GetEnd() ), track->GetNetCode(), track->GetLayer(), track->GetWidth() / 2 } );
    }

    const auto copper = CopperAreas( aBoard );

    for( const auto& [key, shape] : copper )
    {
        for( auto it = shape.CIterateSegmentsWithHoles(); it; it++ )
            m_pieces.push_back( { *it, key.first, key.second, 0 } );
    }

    // A point inside a pad of the piece's own net is covered by the pad
    auto onPiece = [&]( const VECTOR2I& aPos, const TOPO_PIECE& aPiece )
    {
        for( const TOPO_NODE& n : m_nodes )
        {
            if( n.net == aPiece.net && n.layers.Contains( aPiece.layer )
                && n.Box( aPiece.layer ).Contains( aPos ) )
                return;
        }

        TOPO_NODE& n = node( aPos );

        n.Grow( { aPiece.half, aPiece.half }, aPiece.half, LSET( { aPiece.layer } ) );
        n.net = aPiece.net;
    };

    for( const TOPO_PIECE& piece : m_pieces )
    {
        onPiece( piece.seg.A, piece );
        onPiece( piece.seg.B, piece );
    }

    for( bool cut = true; cut; )
    {
        cut = false;

        for( size_t i = 0; i < m_pieces.size(); ++i )
        {
            const SEG      seg = m_pieces[i].seg;
            const VECTOR2I mid = seg.Center();
            const int64_t  r = seg.Length() / 2;

            if( 2 * r < 2 * TRACK_PIECE_MIN )
                continue;

            bool between = 2 * r > OPEN_SPACING;

            for( size_t k = 0; k < m_nodes.size() && !between; ++k )
            {
                between = m_nodes[k].pos != seg.A && m_nodes[k].pos != seg.B
                          && ( m_nodes[k].pos - mid ).SquaredEuclideanNorm() < r * r;
            }

            if( !between )
                continue;

            onPiece( mid, m_pieces[i] );
            m_pieces[i].seg = SEG( seg.A, mid );
            m_pieces.push_back( { SEG( mid, seg.B ), m_pieces[i].net, m_pieces[i].layer, m_pieces[i].half } );
            cut = true;
        }
    }

    // Where a road turns there is a point to turn round, but for what lies there already
    for( const auto& [pos, layer] : aTurns )
    {
        const bool taken = std::ranges::any_of( m_nodes, [&]( const TOPO_NODE& n )
                {
                    return ( n.open ? n.turn.Contains( layer ) : n.layers.none() || n.layers.Contains( layer ) )
                           && n.Box( layer ).Inflate( OPEN_SPACING / 2 ).Contains( pos );
                } );

        const auto same = at.find( { pos.x, pos.y } );

        if( taken || ( same != at.end() && !m_nodes[same->second].open ) || ( outline.OutlineCount() > 0 && !outline.Contains( pos ) ) )
            continue;

        TOPO_NODE& n = node( pos );
        n.open = true;
        n.turn.set( layer );
    }

    // Free points where the board is open.  Without them a wide space is one triangle or two: every
    // path crosses it by the same few edges, so its length there means nothing and vias pile up.
    const size_t bodyCount = m_nodes.size();

    for( int y = area.GetTop() + OPEN_SPACING; y < area.GetBottom(); y += OPEN_SPACING )
    {
        for( int x = area.GetLeft() + OPEN_SPACING; x < area.GetRight(); x += OPEN_SPACING )
        {
            const VECTOR2I p( x, y );
            bool           isOpen = true;

            for( size_t i = 0; i < bodyCount && isOpen; ++i )
            {
                BOX2I around( m_nodes[i].pos - m_nodes[i].half, m_nodes[i].half * 2 );
                isOpen = !around.Inflate( OPEN_SPACING / 2 ).Contains( p );
            }

            if( isOpen )
                node( p ).open = true;
        }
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
    std::set<std::pair<int, int>>           seen;
    std::map<std::pair<int, int>, std::set<int>> facing; ///< by edge, the third corners of its triangles

    for( const std::array<int, 3>& tri : m_triangles )
    {
        for( int i = 0; i < 3; ++i )
        {
            int a = tri[i];
            int b = tri[( i + 1 ) % 3];

            facing[{ std::min( a, b ), std::max( a, b ) }].insert( tri[( i + 2 ) % 3] );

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
    m_covers.assign( m_edges.size(), {} );

    const int tight = 2 * TrackClearance( aBoard ); ///< no track passes between two bodies this near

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

            const SEG edge( m_nodes[m_edges[e].a].pos, m_nodes[m_edges[e].b].pos );
            uint32_t  across = 0;
            COVER     cover{ n };

            for( size_t l = 0; l < m_layers.size(); ++l )
            {
                // An edge from a via inside a pad starts at the pad's side, it does not cut the pad
                cover.layers[0] |= uint32_t( widens( node, m_nodes[m_edges[e].a], m_layers[l], tight ) ) << l;
                cover.layers[1] |= uint32_t( widens( node, m_nodes[m_edges[e].b], m_layers[l], tight ) ) << l;
                across |= uint32_t( node.Cuts( edge, m_layers[l] ) ) << l;
            }

            if( cover.layers[0] | cover.layers[1] )
                m_covers[e].push_back( cover );

            // What faces the edge in its triangle parts it in two: a way across goes on past one side of it, over
            // the edge between it and an end, which has the room there
            if( !across || facing[{ m_edges[e].a, m_edges[e].b }].count( n ) )
                continue;

            m_blockers[e].push_back( n );
            m_blocked[e] |= across & ~( cover.layers[0] | cover.layers[1] );
        }
    }

    // A track already on the board cannot be crossed on its layer either
    m_trackBlocked.assign( m_edges.size(), 0 );

    for( const TOPO_CROSSING& c : Crossings() )
    {
        m_blocked[c.edge] |= uint32_t( 1 ) << c.layer;
        m_trackBlocked[c.edge] |= uint32_t( 1 ) << c.layer;
    }

    // Nor may any net pass inside a closed area or along its outline
    for( const auto& [shape, on] : closed )
    {
        for( size_t e = 0; e < m_edges.size(); ++e )
        {
            const VECTOR2I mid = ( m_nodes[m_edges[e].a].pos + m_nodes[m_edges[e].b].pos ) / 2;

            if( !shape.Contains( mid, -1, ON_TRACK ) )
                continue;

            for( size_t l = 0; l < m_layers.size(); ++l )
            {
                const uint32_t bit = uint32_t( on.Contains( m_layers[l] ) ) << l;

                m_blocked[e] |= bit;
                m_trackBlocked[e] |= bit;
            }
        }
    }

    // Only a drawing's own net passes inside it or along its outline
    m_drawn.assign( m_edges.size(), {} );

    for( const auto& [key, shape] : copper )
    {
        const int layer = int( std::ranges::find( m_layers, key.second ) - m_layers.begin() );

        for( size_t e = 0; e < m_edges.size(); ++e )
        {
            if( shape.Contains( ( m_nodes[m_edges[e].a].pos + m_nodes[m_edges[e].b].pos ) / 2, -1, ON_TRACK ) )
            {
                m_blocked[e] |= uint32_t( 1 ) << layer;
                m_drawn[e].emplace_back( layer, key.first );
            }
        }
    }

    // Nor between two points along a track, or a pad it ends in, beside the middle of the pad too
    for( PCB_TRACK* track : aBoard.Tracks() )
    {
        const auto layer = std::find( m_layers.begin(), m_layers.end(), track->GetLayer() );

        if( track->Type() == PCB_VIA_T || layer == m_layers.end() )
            continue;

        const SEG      seg( track->GetStart(), track->GetEnd() );
        const uint32_t bit = uint32_t( 1 ) << ( layer - m_layers.begin() );

        auto joins = [&]( int aNode )
        {
            const TOPO_NODE& n = m_nodes[aNode];

            if( seg.Distance( n.pos ) <= ON_TRACK )
                return true;

            return n.net == track->GetNetCode() && n.layers.Contains( *layer )
                   && ( n.Box( *layer ).Contains( seg.A ) || n.Box( *layer ).Contains( seg.B ) );
        };

        for( size_t e = 0; e < m_edges.size(); ++e )
        {
            if( joins( m_edges[e].a ) && joins( m_edges[e].b ) )
            {
                m_blocked[e] |= bit;
                m_trackBlocked[e] |= bit;
            }
        }
    }
}


bool TOPO_MESH::Blocked( int aEdge, int aLayer, const std::set<int>& aNets, bool aBodies ) const
{
    if( m_trackBlocked[aEdge] >> aLayer & 1 )
        return true;

    auto own = [&]( int aNet ) { return aNet > 0 && aNets.count( aNet ); };

    for( const auto& [layer, net] : m_drawn[aEdge] )
    {
        if( layer == aLayer && !own( net ) )
            return true;
    }

    for( int n : m_blockers[aEdge] )
    {
        const TOPO_NODE& node = m_nodes[n];

        // One that only widens an end leaves the rest of the edge
        const bool atEnd = std::ranges::any_of( m_covers[aEdge], [&]( const COVER& c )
                { return c.node == n && ( c.layers[0] | c.layers[1] ) >> aLayer & 1; } );

        if( aBodies && !atEnd && !own( node.net )
            && node.Cuts( SEG( m_nodes[m_edges[aEdge].a].pos, m_nodes[m_edges[aEdge].b].pos ), m_layers[aLayer] ) )
            return true;
    }

    return false;
}


double TOPO_MESH::ViaRoom( int aEdge, int aNet ) const
{
    const VECTOR2D from( m_nodes[m_edges[aEdge].a].pos ), along = VECTOR2D( m_nodes[m_edges[aEdge].b].pos ) - from;
    const int      parts = std::max( 1, KiROUND( along.EuclideanNorm() / VIA_STEP ) );
    double         most = 0;

    for( int k = 0; k <= parts; ++k )
    {
        const VECTOR2D at = from + along * k / parts;
        double         room = std::numeric_limits<double>::max();

        for( const TOPO_NODE& node : m_nodes )
        {
            if( node.open || ( node.net > 0 && node.net == aNet ) )
                continue;

            for( PCB_LAYER_ID layer : m_layers )
            {
                if( node.layers.any() && !node.layers.Contains( layer ) )
                    continue;

                const TOPO_NODE::BODY body = node.Body( layer );
                const VECTOR2D        off = at - VECTOR2D( node.pos );
                const VECTOR2D        out( std::max( 0.0, std::abs( off.x ) - body.half.x + body.round ),
                                           std::max( 0.0, std::abs( off.y ) - body.half.y + body.round ) );

                room = std::min( room, out.EuclideanNorm() - body.round );
            }
        }

        most = std::max( most, room );
    }

    return most;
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

    return int( n.Reach( VECTOR2D( aDir ) / len, m_layers[aLayer] ) );
}


const std::array<VECTOR2D, 4> TOPO_MESH::ACROSS = { VECTOR2D( 1, 0 ), VECTOR2D( 0, 1 ), VECTOR2D( M_SQRT1_2, M_SQRT1_2 ),
                                                    VECTOR2D( M_SQRT1_2, -M_SQRT1_2 ) };


int TOPO_MESH::Gap( int aEdge, int aLayer ) const
{
    double most = 0;

    for( const VECTOR2D& across : ACROSS )
        most = std::max( most, Gap( aEdge, aLayer, across ) );

    return int( most );
}


double TOPO_MESH::Gap( int aEdge, int aLayer, const VECTOR2D& aAcross ) const
{
    const int      ends[2] = { m_edges[aEdge].a, m_edges[aEdge].b };
    const VECTOR2D span( m_nodes[ends[1]].pos - m_nodes[ends[0]].pos );
    double         room = std::abs( aAcross.Dot( span ) );

    for( int side : { 0, 1 } )
    {
        const TOPO_NODE& end = m_nodes[ends[side]];
        const VECTOR2D   inward = aAcross * ( ( aAcross.Dot( span ) < 0 ) == ( side == 0 ) ? -1.0 : 1.0 );

        // How far past the end's centre a body reaches towards the other end
        auto reach = [&]( const TOPO_NODE& aNode )
        {
            return inward.Dot( VECTOR2D( aNode.pos - end.pos ) ) + aNode.Reach( aAcross, m_layers[aLayer] );
        };

        // Beside an obstacle that is on other layers only, a track shares its clearance with the next edge's
        const bool on = end.layers.Contains( m_layers[aLayer] );
        double     taken = on || end.layers.none() ? reach( end ) : -TrackClearance( m_board ) / 2.0;

        // Where a road turns, a track may touch the point
        if( end.turn.Contains( m_layers[aLayer] ) )
            taken = -TrackClearance( m_board );

        for( const COVER& cover : m_covers[aEdge] )
        {
            if( cover.layers[side] >> aLayer & 1 )
                taken = std::max( taken, reach( m_nodes[cover.node] ) );
        }

        room -= taken;
    }

    return room;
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
