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

#include <pcbuddy/pcb/topo/roads.h>
#include <pcbuddy/pcb/topo/sketch.h>
#include <pcbuddy/pcb/topo/topo_mesh.h>

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <deque>
#include <base_units.h>
#include <convert_basic_shapes_to_polygon.h>
#include <geometry/seg.h>
#include <geometry/shape_rect.h>
#include <geometry/shape_poly_set.h>
#include <layer_ids.h>

#include <limits>
#include <functional>
#include <map>
#include <numeric>
#include <queue>
#include <random>
#include <set>
#include <utility>
#include <tuple>
#include <unordered_map>

// Windows headers define these as empty macros
#undef near
#undef far


namespace
{
constexpr double ALONG_COST = 0.5;         ///< a stretch beside a planned link costs this share of its length
constexpr int    GROUP_FULL = 3;           ///< links side by side from which a stretch beside them is cheapest
constexpr double VIA_COST = 8e6;           ///< what a via costs, in nm of track
constexpr double ACROSS_COST = 1.5e6;      ///< what lying across the way of links not planned yet costs, for each
constexpr double DISPLACE_COST = 2 * VIA_COST; ///< pushing a planned link out: what passing under it costs
constexpr double CROWD_COST = 1;           ///< what a stretch among pads costs on top, in lengths
constexpr double OWN_COST = 0.05;          ///< a stretch along a planned link of its own net costs this share of its length: the track is there
constexpr double SHARED_VIA = 0.5;         ///< a via where other links of the net pass costs the first of them this share: two use it
constexpr int    CROWD_REACH = 1000000;    ///< a stretch this near a pad is among them, on any layer: its pins need vias there
constexpr double NEGOTIATE_COST = 1e6;     ///< what crossing a planned link costs one that asks those in its way to make room
constexpr int    YIELD_ROUNDS = 3;         ///< times every link asks those in its way to make room
constexpr double KNOT_REACH = 3000000;     ///< vias this close to each other are one knot, in nm
constexpr int    KNOT_NETS = 3;            ///< fewer do not make a knot
constexpr int    KNOT_ORDERS = 24;         ///< orders its nets are laid in again
constexpr int    DISPLACE_ROUNDS = 8;    ///< times a link gives way before it keeps its place
constexpr int    REVIEW_ROUNDS = 3;       ///< times every link is planned again with the others in place
constexpr int    ORDER_NETS = 12;         ///< up to so many nets of a road every order of them is tried
constexpr int    JOINT_NETS = 2;          ///< so many nets that go on from one road to the next make a bus of the two
constexpr size_t TIGHT_NETS = 3;          ///< nets of a road that end closer together than it is wide have no room to change places there
constexpr double UNDER_COST = 0.25;       ///< what crossing a lane on another layer counts, in crossings on its own
constexpr double WENT_COST = 0.01;        ///< and lying the other way round than two nets went in: it only decides between equals
constexpr double DRAWN_COST = 1000;      ///< and lying on the other side than their roads were drawn, or between nets that share another road too: more than any crossings
constexpr double SHUT = std::numeric_limits<double>::infinity();
constexpr int    SIDE = 1 << 16;      ///< places along one side of a triangle's rim; more than any edge holds
constexpr int    NONE = -1;

constexpr int    LOCAL_LINK = 5000000;     ///< a link shorter than this belongs to no corridor, in nm
constexpr int    CORRIDOR_REACH = 3000000; ///< how near two desired paths run to share a corridor, in nm
constexpr double CORRIDOR_SHARE = 0.5;     ///< the part of its way a member runs along its leader
constexpr double HEADING = 0.70710678;     ///< cos 45: stretches within this angle head the same way
constexpr int    TIGHTEN_SWEEPS = 200;     ///< passes pulling every path tight; positions settle well before
constexpr int    REGROUP_TRIES = 1300;     ///< sets of links planned again together
constexpr int    REGROUP_TRIES_EACH = 12;  ///< but no more than this for each link
constexpr unsigned REGROUP_SEED = 1;       ///< the same tries every run
constexpr int    REGROUP_LINKS = 12;       ///< most links taken up at once
constexpr int    SHUN_MIN = 3000000;       ///< how far round it the dear spot reaches, in nm
constexpr int    SHUN_MAX = 20000000;
constexpr double SHUN_COST = 4;            ///< a stretch there costs this many times its length
constexpr size_t ROW_LINKS = 3; ///< the least links of a pin row that leave as one
constexpr double ROW_DETOUR = 2;           ///< a link leaves with its row at up to this many times its own cost
constexpr int    ROAD_SLACK = 1500000;     ///< how far a link may be beside the road it is given, past the room for all on it, in nm
constexpr double ROAD_END = 1.5;           ///< times that far round an end of a road it may be on any layer, to find room for a via
constexpr int    LANE_PIN = 1500000;      ///< how far beside the straight way from a pin to its road a link may cross the lanes there, in nm
constexpr double OFF_ROAD = 10;            ///< a way beside the roads is this many times as long, where it is chosen which of them a link takes
constexpr double LANE_SHIFT = 1.0;         ///< what giving a net the lane beside the one it went in costs, in blocked crossings
constexpr double LANE_LEFT = 4e6;          ///< what each crossing beside its lane costs a link that finds no way in it
constexpr double LANE_BLOCKED = 1e6;       ///< what each crossing costs a lane where a pad or via stands on it
constexpr int    LANE_SNUG = 1000;         ///< lanes lie on whole nm and cross edges askew: so much less room between them still counts as enough, in nm
constexpr double BRIDGE_REACH = 2;         ///< a road passes under another from this many times that one's reach before its middle to as far after
constexpr double ROAD_TURN = 0.17;         ///< a road that bends less than this has no corner: the sine of 10 degrees
constexpr int    CHANGE_REACH = 3000000;   ///< a link of a bus changes to the bus's layer this near its pin, in nm
constexpr double CUT_REACH = 6000000;      ///< how far past an edge its cut is followed: wider than a bus, in nm
constexpr int    ROAD_SIDES = 4;           ///< other ways round each road tries
constexpr int    ROAD_ROUNDS = 3;          ///< times all roads try
constexpr double LOST_COST = 100 * VIA_COST; ///< a link left without a way

/// Where a path meets a triangle's rim: a corner, or an edge it crosses.
struct PORT
{
    int node = NONE; ///< the corner, when the path ends there
    int edge = NONE;
};

struct CHORD
{
    int  path;
    PORT a;
    PORT b;
};

struct STATE
{
    int tri;
    int layer;
    int edge; ///< crossed to get here; NONE at the start pin
    int gap;  ///< place among the paths on that edge: before the gap-th from its first node
    int from; ///< the layer it came over that edge on; another than layer is a via on the edge
    int out;  ///< its place in that layer's order
    bool left = true; ///< no longer bound to its road
    int  lane = NONE; ///< the lane of its road it is in, among those of its net
    int  came = NONE; ///< the lane it came over that edge in
    int  back = 0;    ///< turned back at a via on that edge: which edge of the triangle it came in by, from 1 on

    uint64_t key() const
    {
        // An edge has under 2^10 places, a net under 2^8 lanes, a board up to 2^5 layers and under 2^20 edges
        return ( ( ( ( ( ( uint64_t( tri + 1 ) << 1 | left ) << 5 | layer ) << 20 | uint64_t( edge + 1 ) ) << 8 | uint64_t( lane + 1 ) ) << 2 | back ) << 10 ) | gap;
    }
};
} // namespace


bool GIVEN_ROAD::LEG::Crosses( const SEG& aEdge, double aReach ) const
{
    return line.Distance( aEdge.Center() ) <= aReach || line.Collide( aEdge );
}


GIVEN_ROAD::LEG GIVEN_ROAD::LEG::PartOf( int aNet ) const
{
    LEG        part = *this;
    const auto own = parts.find( aNet );

    if( own == parts.end() )
        return part;

    if( !own->second )
    {
        part.line.Clear();
        return part;
    }

    const auto [from, to] = std::minmax( { line.PathLength( line.NearestPoint( own->second->A ) ),
                                           line.PathLength( line.NearestPoint( own->second->B ) ) } );
    const int first = part.line.Split( line.PointAlong( from ), true );

    part.line = part.line.Slice( first, part.line.Split( line.PointAlong( to ), true ) );
    return part;
}


double GIVEN_ROAD::Reach( int aWidth, int aClearance ) const
{
    return ROAD_SLACK + double( nets.size() ) * ( aWidth + aClearance ) / 2;
}


void BridgeRoads( std::vector<GIVEN_ROAD>& aRoads, int aWidth, int aClearance )
{
    std::vector<std::pair<size_t, GIVEN_ROAD::LEG>> bridges;

    for( size_t a = 0; a < aRoads.size(); ++a )
    {
        for( size_t b = 0; b < aRoads.size(); ++b )
        {
            const GIVEN_ROAD& under = aRoads[a];
            const GIVEN_ROAD& over = aRoads[b];

            if( std::pair( under.nets.size(), a ) >= std::pair( over.nets.size(), b )
                || std::ranges::any_of( under.nets, [&]( int n ) { return std::ranges::count( over.nets, n ) > 0; } ) )
                continue;

            const int reach = KiROUND( BRIDGE_REACH * over.Reach( aWidth, aClearance ) );

            for( const GIVEN_ROAD::LEG& leg : under.legs )
            {
                for( const GIVEN_ROAD::LEG& cut : over.legs )
                {
                    std::vector<SHAPE_LINE_CHAIN::INTERSECTION> hits;

                    if( leg.layer == cut.layer )
                        leg.line.Intersect( cut.line, hits );

                    for( const SHAPE_LINE_CHAIN::INTERSECTION& hit : hits )
                    {
                        const int        at = leg.line.PathLength( hit.p );
                        const VECTOR2I   to = leg.line.PointAlong( std::min<long long>( at + reach, leg.line.Length() ) );
                        SHAPE_LINE_CHAIN line = leg.line;
                        const int        first = line.Split( line.PointAlong( std::max( at - reach, 0 ) ) );

                        bridges.push_back( { a, { leg.layer == F_Cu ? B_Cu : F_Cu, line.Slice( first, line.Split( to ) ) } } );
                    }
                }
            }
        }
    }

    for( auto& [road, leg] : bridges )
        aRoads[road].legs.push_back( std::move( leg ) );
}


std::vector<std::pair<VECTOR2I, PCB_LAYER_ID>> RoadTurns( const std::vector<GIVEN_ROAD>& aRoads, int aWidth, int aClearance )
{
    struct GROUP
    {
        std::set<int>                          nets;
        std::map<PCB_LAYER_ID, SHAPE_POLY_SET> strips;
    };

    std::vector<GROUP> groups;

    for( const GIVEN_ROAD& road : aRoads )
    {
        GROUP all{ { road.nets.begin(), road.nets.end() }, {} };

        for( const GIVEN_ROAD::LEG& leg : road.legs )
        {
            for( int s = 0; s < leg.line.SegmentCount(); ++s )
            {
                TransformOvalToPolygon( all.strips[leg.layer], leg.line.CSegment( s ).A, leg.line.CSegment( s ).B,
                                        KiROUND( 2 * road.Reach( aWidth, aClearance ) ), ARC_HIGH_DEF, ERROR_INSIDE );
            }
        }

        for( GROUP& other : groups )
        {
            if( std::ranges::none_of( road.nets, [&]( int n ) { return other.nets.count( n ) > 0; } ) )
                continue;

            all.nets.merge( other.nets );
            other.nets.clear();

            for( auto& [layer, strip] : other.strips )
                all.strips[layer].Append( strip );
        }

        std::erase_if( groups, []( const GROUP& g ) { return g.nets.empty(); } );
        groups.push_back( std::move( all ) );
    }

    for( GROUP& group : groups )
    {
        for( auto& [layer, strip] : group.strips )
            strip.Simplify();
    }

    // A corner that lies on another road would stand in the way of the nets there
    auto onAnother = [&]( const GROUP& aGroup, PCB_LAYER_ID aLayer, const VECTOR2I& aAt )
    {
        return std::ranges::any_of( groups,
                [&]( const GROUP& g )
                {
                    const auto it = g.strips.find( aLayer );
                    return &g != &aGroup && it != g.strips.end() && it->second.Contains( aAt );
                } );
    };

    std::vector<std::pair<VECTOR2I, PCB_LAYER_ID>> turns;

    for( GROUP& group : groups )
    {
        for( auto& [layer, strip] : group.strips )
        {

            for( int o = 0; o < strip.OutlineCount(); ++o )
            {
                for( int c = -1; c < strip.HoleCount( o ); ++c )
                {
                    const SHAPE_LINE_CHAIN& chain = c < 0 ? strip.COutline( o ) : strip.CHole( o, c );
                    const double            inward = ( c < 0 ? -1 : 1 ) * chain.Area( false );
                    const int               n = chain.PointCount();

                    for( int k = 0; k < n; ++k )
                    {
                        const VECTOR2D before = VECTOR2D( chain.CPoint( k ) - chain.CPoint( ( k + n - 1 ) % n ) ).Resize( 1.0 );
                        const VECTOR2D after = VECTOR2D( chain.CPoint( ( k + 1 ) % n ) - chain.CPoint( k ) ).Resize( 1.0 );
                        const double   turn = before.Cross( after );

                        if( turn * inward > 0 && std::abs( turn ) > ROAD_TURN && !onAnother( group, layer, chain.CPoint( k ) ) )
                            turns.push_back( { chain.CPoint( k ), layer } );
                    }
                }
            }
        }
    }

    return turns;
}


std::vector<TOPO_PLAN> RouteSketch( const TOPO_MESH& aMesh, const std::vector<BUNDLE>& aLinks, int aClearance,
                                    int aVia, const std::vector<bool>& aPlane,
                                    const std::vector<std::vector<size_t>>& aRows,
                                    const std::vector<GIVEN_ROAD>& aRoads, LANES_GIVEN* aFound )
{
    const std::vector<TOPO_NODE>&          nodes = aMesh.Nodes();
    const std::vector<TOPO_EDGE>&          edges = aMesh.Edges();
    const std::vector<std::array<int, 3>>& tris = aMesh.Triangles();
    const int                              layers = aMesh.LayerCount();
    const int                              laneWidth = UsualWidth( aLinks ); ///< the lanes of a road lie as far apart as its usual tracks need
    std::map<int, int>                     widthOf; ///< by net

    for( const BUNDLE& link : aLinks )
        widthOf[link.nets[0]] = link.width[0];

    auto isPlane = [&]( int aLayer )
    {
        size_t ordinal = CopperLayerToOrdinal( aMesh.LayerId( aLayer ) );
        return ordinal < aPlane.size() && aPlane[ordinal];
    };

    std::map<std::pair<int, int>, int> nodeAt;
    std::map<std::pair<int, int>, int> edgeOf;

    for( int i = 0; i < int( nodes.size() ); ++i )
        nodeAt[{ nodes[i].pos.x, nodes[i].pos.y }] = i;

    for( int i = 0; i < int( edges.size() ); ++i )
        edgeOf[{ edges[i].a, edges[i].b }] = i;

    std::vector<std::array<int, 3>> triEdges( tris.size() );
    std::vector<std::vector<int>>   edgeTris( edges.size() );
    std::vector<std::vector<int>>   nodeTris( nodes.size() );

    for( int t = 0; t < int( tris.size() ); ++t )
    {
        for( int i = 0; i < 3; ++i )
        {
            int a = tris[t][i], b = tris[t][( i + 1 ) % 3];

            triEdges[t][i] = edgeOf[{ std::min( a, b ), std::max( a, b ) }];
            edgeTris[triEdges[t][i]].push_back( t );
            nodeTris[a].push_back( t );
        }
    }

    auto midOf = [&]( int aEdge )
    {
        return ( VECTOR2D( nodes[edges[aEdge].a].pos ) + VECTOR2D( nodes[edges[aEdge].b].pos ) ) / 2;
    };

    // The edges among pads.  Long links that keep clear of them leave the room to the parts that need it
    std::vector<bool> crowded( edges.size(), false );

    for( int e = 0; e < int( edges.size() ); ++e )
    {
        const VECTOR2D mid = midOf( e );

        crowded[e] = std::any_of( nodes.begin(), nodes.end(),
                                  [&]( const TOPO_NODE& n )
                                  {
                                      return n.layers.any() && std::abs( mid.x - n.pos.x ) < n.half.x + CROWD_REACH
                                             && std::abs( mid.y - n.pos.y ) < n.half.y + CROWD_REACH;
                                  } );
    }

    // The room on each edge, which planning does not change
    std::vector<int> gapOf( edges.size() * layers );

    for( int e = 0; e < int( edges.size() ); ++e )
    {
        for( int l = 0; l < layers; ++l )
            gapOf[size_t( e ) * layers + l] = aMesh.Gap( e, l );
    }

    // A free point, or a pad on other layers only, parts no room: tracks lie across it.  The room at an edge
    // that ends at one is that of the whole cut, straight on over such points to what is really in the way
    struct CUT
    {
        std::vector<std::pair<int, bool>> parts; ///< edges, and whether the cut runs from their first node on
        size_t                            self;  ///< which of them it was made for
        int                               gap;
        std::array<int, 2>                tips = { NONE, NONE }; ///< the nodes with the bodies it ends at, if it does
        std::array<double, 2>             body = {};             ///< and how much of the cut lies on those
    };

    std::vector<CUT>              cutOf( edges.size() * layers );
    std::vector<std::vector<int>> nodeEdges( nodes.size() );

    for( int e = 0; e < int( edges.size() ); ++e )
    {
        nodeEdges[edges[e].a].push_back( e );
        nodeEdges[edges[e].b].push_back( e );
    }

    for( int e = 0; e < int( edges.size() ); ++e )
    {
        for( int l = 0; l < layers; ++l )
        {
            auto on = [&]( int aNode ) { return nodes[aNode].layers.Contains( aMesh.LayerId( l ) ); };
            auto passes = [&]( int aNode ) { return nodes[aNode].open ? !nodes[aNode].turn.Contains( aMesh.LayerId( l ) ) : nodes[aNode].layers.any() && !on( aNode ); };

            CUT&   cut = cutOf[size_t( e ) * layers + l];
            int    tips[2] = { edges[e].a, edges[e].b };
            std::array<double, TOPO_MESH::ACROSS.size()> lost = {};

            // What the ends of an edge and the bodies over it take of its length
            auto take = [&]( int aEdge )
            {
                const VECTOR2D span( nodes[edges[aEdge].b].pos - nodes[edges[aEdge].a].pos );

                for( size_t d = 0; d < lost.size(); ++d )
                {
                    const VECTOR2D& across = TOPO_MESH::ACROSS[d];
                    lost[d] += std::abs( across.Dot( span ) ) - aMesh.Gap( aEdge, l, across );

                    for( int n : { edges[aEdge].a, edges[aEdge].b } )
                        lost[d] += nodes[n].layers.any() && !on( n ) ? aClearance / 2.0 : 0;
                }
            };

            cut.parts = { { e, true } };
            cut.self = 0;
            cut.gap = gapOf[size_t( e ) * layers + l];

            if( aMesh.Blocked( e, l ) )
                continue;

            take( e );

            for( int side : { 0, 1 } )
            {
                const VECTOR2D ahead = VECTOR2D( nodes[tips[side]].pos - nodes[tips[1 - side]].pos ).Resize( 1.0 );
                const VECTOR2D from( nodes[tips[side]].pos );

                while( passes( tips[side] ) && ( VECTOR2D( nodes[tips[side]].pos ) - from ).EuclideanNorm() < CUT_REACH )
                {
                    int    next = NONE;
                    double straightest = HEADING;

                    for( int k : nodeEdges[tips[side]] )
                    {
                        const int      far = edges[k].a == tips[side] ? edges[k].b : edges[k].a;
                        const VECTOR2D step = VECTOR2D( nodes[far].pos - nodes[tips[side]].pos ).Resize( 1.0 );

                        if( step.Dot( ahead ) > straightest && !aMesh.Blocked( k, l ) )
                        {
                            straightest = step.Dot( ahead );
                            next = k;
                        }
                    }

                    if( next == NONE )
                        break;

                    const bool out = edges[next].a == tips[side];
                    take( next );
                    tips[side] = out ? edges[next].b : edges[next].a;

                    if( side )
                        cut.parts.emplace_back( next, out );
                    else
                    {
                        cut.parts.emplace( cut.parts.begin(), next, !out );
                        ++cut.self;
                    }
                }
            }

            const VECTOR2D whole( nodes[tips[1]].pos - nodes[tips[0]].pos );

            for( int side : { 0, 1 } )
            {
                const TOPO_NODE& n = nodes[tips[side]];
                const VECTOR2D   way = whole.Resize( 1.0 );
                const auto       body = n.Body( aMesh.LayerId( l ) );

                if( !on( tips[side] ) )
                    continue;

                const double x = way.x ? ( body.half.x - body.round ) / std::abs( way.x ) : SHUT;
                const double y = way.y ? ( body.half.y - body.round ) / std::abs( way.y ) : SHUT;

                cut.tips[side] = tips[side];
                cut.body[side] = std::min( x, y ) + body.round;
            }

            for( size_t d = 0; cut.parts.size() > 1 && d < lost.size(); ++d )
                cut.gap = std::max( cut.gap, int( std::abs( TOPO_MESH::ACROSS[d].Dot( whole ) ) - lost[d] ) );
        }
    }

    // What is planned: the paths crossing each edge from its first node, and each triangle's chords
    std::vector<std::vector<int>>   order( edges.size() * layers );
    std::vector<std::vector<double>> laneAt( edges.size() * layers ); ///< for each of those paths where its lane crosses the edge, from the first node on; SHUT in none
    std::vector<std::vector<CHORD>> chords( tris.size() * layers );
    std::vector<int>                widened( edges.size() * layers, 0 ); ///< what vias on an edge add to it
    std::vector<TOPO_PLAN>          plans( aLinks.size() );

    auto netOf = [&]( int aPath ) { return aLinks[aPath].nets[0]; };

    // A place on a triangle's rim, going round: corner i, then the edge from it in the direction of
    // travel.  Planned paths take even places, so a new one fits between two of them on an odd one.
    auto place = [&]( int aTri, const PORT& aPort, int aLayer, int aPath, int aGap ) -> int
    {
        for( int i = 0; i < 3; ++i )
        {
            if( aPort.node != NONE && tris[aTri][i] == aPort.node )
                return i * SIDE;

            if( aPort.node == NONE && triEdges[aTri][i] == aPort.edge )
            {
                const std::vector<int>& list = order[size_t( aPort.edge ) * layers + aLayer];
                int                     n = int( list.size() );
                bool                    forward = edges[aPort.edge].a == tris[aTri][i];
                int                     at;

                if( aPath != NONE )
                {
                    int k = int( std::find( list.begin(), list.end(), aPath ) - list.begin() );
                    at = 2 * ( forward ? k + 1 : n - k );
                }
                else
                    at = 2 * ( forward ? aGap : n - aGap ) + 1;

                return i * SIDE + at;
            }
        }

        return NONE;
    };

    // Pushing a planned link out costs more each time it has happened, so two links stop trading places
    std::vector<int>              pushed( aLinks.size(), 0 );
    std::set<std::pair<int, int>> viaOn; ///< (path, edge) with a via there
    bool                          displace = false;

    std::vector<int> home( aLinks.size(), NONE ); ///< the leader of the bus each link belongs to
    int              looking = NONE;              ///< the link that looks for its way
    std::set<size_t> crossed;                     ///< the buses and links that ways went through while they could
    std::vector<std::vector<int>> lanesOf( aLinks.size() ); ///< per link, its lanes on each leg of its roads
    std::vector<bool> laned( aLinks.size(), false ); ///< the links that keep to their lanes all along their roads
    double           crossing = 0;                ///< what crossing a planned link costs while they negotiate; 0 = they do not cross
    std::vector<int> quarrels( aLinks.size() * aLinks.size(), 0 ); ///< per two links, how often one took a way through the other

    // The links of one bus never push each other out
    auto price = [&]( int aPath )
    {
        const bool mates = home[aPath] != NONE && home[aPath] == home[looking];

        if( crossing > 0 && !mates )
            return crossing * ( 1 + quarrels[size_t( aPath ) * aLinks.size() + looking] );

        // A link that keeps to its lane is not moved for one that has none
        if( laned[aPath] && lanesOf[looking].empty() )
            return SHUT;

        return displace && !mates && pushed[aPath] < DISPLACE_ROUNDS ? DISPLACE_COST * ( 1 + pushed[aPath] ) : SHUT;
    };

    // What a new chord between the two places costs in links of other nets it cuts; they are added to aOut
    auto cuts = [&]( int aTri, int aLayer, int aNet, int aFrom, int aTo, std::set<int>* aOut = nullptr )
    {
        int    lo = std::min( aFrom, aTo ), hi = std::max( aFrom, aTo );
        double cost = 0;

        for( const CHORD& c : chords[size_t( aTri ) * layers + aLayer] )
        {
            if( netOf( c.path ) == aNet )
                continue;

            int r = place( aTri, c.a, aLayer, c.path, 0 );
            int s = place( aTri, c.b, aLayer, c.path, 0 );

            if( r == lo || r == hi || s == lo || s == hi )
                continue;

            if( ( r > lo && r < hi ) != ( s > lo && s < hi ) )
            {
                cost += price( c.path );

                if( aOut )
                    aOut->insert( c.path );
            }
        }

        return cost;
    };

    // The lanes of the roads, side by side at one pitch.  A link of a road takes one of them and stays in it: links
    // that could go anywhere in the strip would trade places on the way
    struct LANE
    {
        int                             layer;
        PCB_LAYER_ID                    on;
        SHAPE_LINE_CHAIN                line;
        std::unordered_map<int, double> crosses; ///< where it crosses edges, from their first node on
        std::unordered_map<int, SEG>    pieces;  ///< and which piece of it does
        std::map<int, std::set<int>>    blocked; ///< those of them where something stands on it, and of which nets

        bool Blocked( int aEdge, int aNet ) const
        {
            const auto there = blocked.find( aEdge );
            return there != blocked.end() && ( there->second.size() > 1 || !there->second.contains( aNet ) );
        }

        /// Whether a pad or via is this far from the lane where it crosses the edge.  Measured from the lane itself:
        /// along an edge that runs askew there is always more
        bool Clears( int aEdge, const TOPO_NODE& aNode, double aRoom ) const
        {
            const auto     body = aNode.Body( on );
            const VECTOR2I core = body.half - VECTOR2I( body.round, body.round );
            return !SHAPE_RECT( aNode.pos - core, aNode.pos + core ).Collide( pieces.at( aEdge ), KiROUND( aRoom ) + body.round );
        }

        /// How squarely it crosses an edge: the sine of the angle between
        double Square( int aEdge, const VECTOR2D& aAlong ) const
        {
            const SEG& piece = pieces.at( aEdge );
            return std::abs( VECTOR2D( piece.B - piece.A ).Resize( 1.0 ).Cross( VECTOR2D( aAlong ).Resize( 1.0 ) ) );
        }
    };

    std::vector<LANE> lanes;

    // What crosses a cut, from one end of it to the other
    struct ON_CUT
    {
        int    path;      ///< NONE is the one that looks for its place
        int    edge;      ///< of the cut; NONE once it has made way
        double at = SHUT; ///< where on the cut its lane crosses, if it is in one
    };

    std::vector<ON_CUT> onCut;

    // What it costs to fit something aWidth wide in at a place on an edge: the nearest links there make way
    auto room = [&]( int aEdge, int aLayer, int aWidth, int aGap, const std::set<int>& aOwn,
                     std::set<int>* aOut = nullptr, const LANE* aLane = nullptr )
    {
        // A lane is known to pass the bodies there, a via in it is wider
        if( aMesh.Blocked( aEdge, aLayer, aOwn, !aLane || aWidth >= aVia ) )
            return SHUT;

        // The links on the whole cut, in order, each with the edge it crosses there
        const CUT& cut = cutOf[size_t( aEdge ) * layers + aLayer];
        int        at = 0;
        double     passed = 0; ///< the length of the edges before
        ON_CUT     self{ NONE, aEdge };

        onCut.clear();

        for( size_t k = 0; k < cut.parts.size(); ++k )
        {
            const auto& [e, forward] = cut.parts[k];
            const std::vector<int>&    list = order[size_t( e ) * layers + aLayer];
            const std::vector<double>& where = laneAt[size_t( e ) * layers + aLayer];
            const double               length = ( nodes[edges[e].b].pos - nodes[edges[e].a].pos ).EuclideanNorm();

            auto onLane = [&]( double aAlong ) { return aAlong == SHUT ? SHUT : passed + ( forward ? aAlong : length - aAlong ); };

            if( k == cut.self )
            {
                at = int( onCut.size() ) + aGap;

                if( aLane )
                    self.at = onLane( aLane->crosses.at( e ) );
            }

            for( size_t n = 0; n < list.size(); ++n )
            {
                const size_t m = forward ? n : list.size() - 1 - n;
                onCut.push_back( { list[m], e, onLane( where[m] ) } );
            }

            passed += length;
        }

        onCut.insert( onCut.begin() + at, self );

        auto netAt = [&]( const ON_CUT& aOne ) { return aOne.path == NONE ? *aOwn.begin() : netOf( aOne.path ); };

        auto wideAt = [&]( const ON_CUT& aOne )
        {
            if( aOne.path == NONE )
                return aWidth;

            const bool via = widened[size_t( aOne.edge ) * layers + aLayer] > 0 && viaOn.count( { aOne.path, aOne.edge } );
            return via ? std::max( aLinks[aOne.path].width[0], aVia ) : aLinks[aOne.path].width[0];
        };

        // What does not give way: a lane, or the body the cut ends at
        struct POST
        {
            int    index; ///< on the cut
            int    net;
            int    half;  ///< what it takes of the cut on the side looked at
            double at;
        };

        // How squarely it crosses the cut
        auto square = [&]( const POST& aPost )
        {
            if( aPost.index < 0 || aPost.index == int( onCut.size() ) )
                return 1.0;

            const auto&    [path, e, along] = onCut[aPost.index];
            const VECTOR2D span( nodes[edges[e].b].pos - nodes[edges[e].a].pos );

            if( path == NONE )
                return aLane->Square( e, span );

            const std::vector<int>& list = order[size_t( e ) * layers + aLayer];
            const double            there = laneAt[size_t( e ) * layers + aLayer][std::ranges::find( list, path ) - list.begin()];

            for( int lane : lanesOf[path] )
            {
                const auto it = lanes[lane].crosses.find( e );

                if( lanes[lane].layer == aLayer && it != lanes[lane].crosses.end() && it->second == there )
                    return lanes[lane].Square( e, span );
            }

            return 1.0;
        };

        auto postAt = [&]( int k ) { return POST{ k, netAt( onCut[k] ), wideAt( onCut[k] ) / 2, onCut[k].at }; };

        // The next one of another net from a place on
        auto next = [&]( int aFrom, int aStep ) -> std::optional<POST>
        {
            int k = aFrom + aStep;

            while( k >= 0 && k < int( onCut.size() ) && ( onCut[k].edge == NONE || onCut[k].at == SHUT || netAt( onCut[k] ) == *aOwn.begin() ) )
                k += aStep;

            if( k >= 0 && k < int( onCut.size() ) )
                return postAt( k );

            const int side = aStep > 0;

            if( cut.tips[side] == NONE )
                return std::nullopt;

            return POST{ k, nodes[cut.tips[side]].net, 0, side ? passed - cut.body[side] : cut.body[side] };
        };

        // What does not fit between two of them
        auto between = [&]( const std::optional<POST>& aLow, const std::optional<POST>& aHigh )
        {
            // From body to body it is the room of the whole cut
            if( !aLow || !aHigh || ( aLow->index < 0 && aHigh->index == int( onCut.size() ) ) )
                return 0;

            int  last = aLow->net, widest = 2 * aLow->half, need = aLow->half + aHigh->half + aClearance;
            bool any = false;

            for( int k = aLow->index + 1; k < aHigh->index; ++k )
            {
                if( onCut[k].edge == NONE || netAt( onCut[k] ) == aHigh->net )
                    continue;

                const int wide = wideAt( onCut[k] );

                if( netAt( onCut[k] ) != last )
                    need += aClearance + ( widest = wide );
                else if( last != aLow->net && wide > widest )
                    need += wide - std::exchange( widest, wide );

                any = any || netAt( onCut[k] ) != aLow->net;
                last = netAt( onCut[k] );
            }

            return any ? need - LANE_SNUG - int( ( aHigh->at - aLow->at ) * std::max( square( *aLow ), square( *aHigh ) ) ) : 0;
        };

        // What does not fit.  Links of one net side by side are one track, which takes its room once
        auto over = [&]()
        {
            int total = aClearance - cut.gap, last = NONE, widest = 0;

            for( const ON_CUT& one : onCut )
            {
                if( one.edge == NONE )
                    continue;

                const int net = netAt( one );
                const int wide = wideAt( one );

                if( net != last )
                    total += aClearance + ( widest = wide );
                else if( wide > widest )
                    total += wide - std::exchange( widest, wide );

                last = net;
            }

            if( self.at == SHUT )
                return std::max( total, between( next( at, -1 ), next( at, 1 ) ) );

            return std::max( { total, between( next( at, -1 ), postAt( at ) ), between( postAt( at ), next( at, 1 ) ) } );
        };

        double cost = 0;

        for( int below = at - 1, above = at + 1; over() > 0; )
        {
            const bool more = above < int( onCut.size() );

            if( below < 0 && !more )
                return SHUT;

            auto& [p, e, where] = below >= 0 && ( !more || at - below <= above - at ) ? onCut[below--] : onCut[above++];

            // A link that keeps its place leaves it to the next one to make way
            if( aOwn.count( netOf( p ) ) || price( p ) == SHUT )
                continue;

            e = NONE;
            cost += price( p );

            if( aOut )
                aOut->insert( p );
        }

        return cost;
    };

    // Whether nothing but links of the net lies between a place on an edge and a link there
    auto adjoins = [&]( int aEdge, int aLayer, int aGap, int aPath, int aNet )
    {
        const std::vector<int>& list = order[size_t( aEdge ) * layers + aLayer];
        const int               at = int( std::find( list.begin(), list.end(), aPath ) - list.begin() );

        return at < int( list.size() )
               && std::all_of( list.begin() + std::min( at, aGap ), list.begin() + std::max( at, aGap ),
                               [&]( int p ) { return netOf( p ) == aNet; } );
    };

    // The triangle on the other side of the edge between two corners.  A link straight from pin to pin runs along that
    // edge, in both of them
    auto behind = [&]( int aTri, int aFrom, int aTo )
    {
        for( int t : nodeTris[aFrom] )
        {
            if( t != aTri && std::ranges::count( tris[t], aTo ) )
                return t;
        }

        return NONE;
    };

    // What the last step costs in links of other nets it cuts, from a place in a triangle to the pin at its corner
    auto cutsToPin = [&]( int aTri, int aLayer, int aNet, int aHere, const PORT& aEntry, int aPin, std::set<int>* aOut = nullptr )
    {
        const int other = aEntry.node == NONE ? NONE : behind( aTri, aEntry.node, aPin );
        double    cost = cuts( aTri, aLayer, aNet, aHere, place( aTri, { aPin, NONE }, aLayer, NONE, 0 ), aOut );

        if( other != NONE )
            cost += cuts( other, aLayer, aNet, place( other, aEntry, aLayer, NONE, 0 ), place( other, { aPin, NONE }, aLayer, NONE, 0 ), aOut );

        return cost;
    };

    // Whether a step through a triangle runs along a planned link of its own net, before aBelow: the two are one track there
    auto rides = [&]( int aTri, int aLayer, const PORT& aIn, int aInGap, const PORT& aOut, int aOutGap, int aNet, int aBelow )
    {
        auto is = [&]( const PORT& aOne, const PORT& aOther, int aGap, int aPath )
        {
            return aOne.node == aOther.node && aOne.edge == aOther.edge
                   && ( aOne.edge == NONE || adjoins( aOne.edge, aLayer, aGap, aPath, aNet ) );
        };

        return std::ranges::any_of( chords[size_t( aTri ) * layers + aLayer],
                                    [&]( const CHORD& c )
                                    {
                                        return c.path < aBelow && netOf( c.path ) == aNet
                                               && ( ( is( aIn, c.a, aInGap, c.path ) && is( aOut, c.b, aOutGap, c.path ) )
                                                    || ( is( aIn, c.b, aInGap, c.path ) && is( aOut, c.a, aOutGap, c.path ) ) );
                                    } );
    };

    // Whether its own net has a via at a place on an edge, so that it needs none
    auto viaThere = [&]( int aEdge, int aLayer, int aGap, int aOther, int aOtherGap, int aNet, int aBelow )
    {
        return std::ranges::any_of( order[size_t( aEdge ) * layers + aLayer],
                                    [&]( int p )
                                    {
                                        return p < aBelow && netOf( p ) == aNet && viaOn.count( { p, aEdge } )
                                               && adjoins( aEdge, aLayer, aGap, p, aNet ) && adjoins( aEdge, aOther, aOtherGap, p, aNet );
                                    } );
    };

    // Which corridor each path belongs to; only its own corridor is worth running beside
    std::vector<int> corridor( aLinks.size(), NONE );
    std::vector<std::array<int, 3>> ends( aLinks.size() ); ///< start node, finish node, net

    // Per triangle and layer, the stretches of the ways links would take with the board to themselves
    std::vector<std::vector<std::pair<int, VECTOR2D>>> wanted( tris.size() * layers );

    // How many of those ways of other nets a step through a triangle is expected to cut
    auto inTheWay = [&]( int aTri, int aLayer, int aPath, const VECTOR2D& aStep )
    {
        const VECTOR2D a( nodes[tris[aTri][0]].pos );
        const double   area = std::abs( ( VECTOR2D( nodes[tris[aTri][1]].pos ) - a ).Cross( VECTOR2D( nodes[tris[aTri][2]].pos ) - a ) ) / 2;
        double         total = 0;

        for( const auto& [other, stretch] : wanted[size_t( aTri ) * layers + aLayer] )
        {
            if( netOf( other ) != netOf( aPath ) && ( corridor[aPath] == NONE || corridor[other] != corridor[aPath] ) )
                total += std::min( 1.0, std::abs( aStep.Cross( stretch ) ) / area );
        }

        return total;
    };

    std::vector<bool> dear( edges.size(), false ); ///< edges dear to cross, while links look for another way round
    std::vector<bool> met( edges.size(), false );  ///< edges the other links of its net cross: a via there can serve them too
    std::vector<int>  berth( aLinks.size() );       ///< the width each link looks for: a road's leader looks for all of it
    bool              across = true;

    for( size_t i = 0; i < aLinks.size(); ++i )
        berth[i] = aLinks[i].width[0];

    std::vector<STATE> way;
    double             paid = 0; ///< what that way costs
    std::set<int>      victims;  ///< the planned links that way goes through

    // Links that share a road follow the way of its leader, from the point of it nearest to where they start
    // to the point nearest to where they go.  The links of a pin row leave as one that way
    struct FOLLOW
    {
        int      leader = NONE;
        double   reach = 0;  ///< how far beside the leader's way still is with it
        double   join = 0;   ///< how far from its start it may be to get there
        VECTOR2D leaveAt;
        double   together = 0; ///< the leader's way between the two
        double   left = 0;     ///< how far along the leader's way that is
        int      with = NONE;  ///< the link it leaves no later than, being in its way
    };

    struct STRETCH
    {
        SEG seg;
        int layer;
    };

    std::vector<FOLLOW>               follow( aLinks.size() );
    std::vector<std::vector<STRETCH>> trail( aLinks.size() ); ///< the way each link was last planned
    std::vector<std::vector<int>>     strip( aLinks.size() ); ///< the edges it crosses as the leader of a bus

    // A bus off a pin row runs on one layer and in the order of its pins.  Its links change layer only at their
    // own pins and from where they leave the bus on, so what has to cross does so there
    std::map<int, std::vector<size_t>> crews;                   ///< by leader: the links of its bus, from it outwards
    std::vector<int>              busOf( aLinks.size(), NONE ); ///< the leader of the bus each link is in
    std::vector<double>           seat( aLinks.size(), 0 );     ///< its place in the bus, across the way it goes
    std::set<std::pair<int, int>> aboard;                       ///< (path, edge) crossed before leaving the bus
    std::vector<std::set<int>>    guide( aLinks.size() );       ///< the edges by the road a leader lays its bus along

    // The first stretch of a link clear of its pin
    auto offPin = [&]( size_t aIndex ) -> const STRETCH&
    {
        for( const STRETCH& s : trail[aIndex] )
        {
            if( ( s.seg.B - aLinks[aIndex].from[0] ).EuclideanNorm() > CHANGE_REACH )
                return s;
        }

        return trail[aIndex].back();
    };

    auto aimAt = [&]( auto& self, size_t aMember ) -> void
    {
        FOLLOW&        f = follow[aMember];
        const VECTOR2D pin( aLinks[aMember].from[0] );
        const VECTOR2D target( aLinks[aMember].to[0] );
        double         nearest = SHUT, run = 0, joined = 0, left = 0, latest = SHUT;

        if( f.with != NONE && follow[f.with].leader == f.leader )
        {
            self( self, f.with );
            latest = follow[f.with].left;
        }

        f.join = ( VECTOR2D( aLinks[f.leader].from[0] ) - pin ).EuclideanNorm();

        for( const STRETCH& s : trail[f.leader] )
        {
            run += VECTOR2D( s.seg.B - s.seg.A ).EuclideanNorm();

            // It stays as long as that costs less than going there from here on its own
            if( double off = ALONG_COST * run + ( VECTOR2D( s.seg.B ) - target ).EuclideanNorm();
                off < nearest && ( run <= latest || nearest == SHUT ) )
            {
                nearest = off;
                f.leaveAt = s.seg.B;
                left = run;
            }

            if( double off = ( VECTOR2D( s.seg.B ) - pin ).EuclideanNorm(); off < f.join )
            {
                f.join = off;
                joined = run;
            }
        }

        f.together = std::abs( left - joined );
        f.left = left;
    };

    auto aim = [&]( size_t aMember ) { aimAt( aimAt, aMember ); };

    auto mark = [&]( size_t aIndex, const std::vector<STATE>& aWay )
    {
        VECTOR2I prev = aLinks[aIndex].from[0];
        trail[aIndex].clear();

        for( size_t k = 1; k <= aWay.size(); ++k )
        {
            const VECTOR2I next = k < aWay.size() ? VECTOR2I( midOf( aWay[k].edge ) ) : aLinks[aIndex].to[0];
            trail[aIndex].push_back( { SEG( prev, next ), aWay[k - 1].layer } );
            prev = next;
        }

        strip[aIndex].clear();

        for( size_t k = 1; k < aWay.size() && !aWay[k].left; ++k )
        {
            if( aWay[k].from != aWay[k].layer )
                strip[aIndex].clear();
            else if( aWay[k].layer == offPin( aIndex ).layer )
                strip[aIndex].push_back( aWay[k].edge );
        }

        for( size_t m = 0; m < follow.size(); ++m )
        {
            if( follow[m].leader == int( aIndex ) )
                aim( m );
        }
    };

    // The leader of a bus leaves it where it ends
    auto leaves = [&]( size_t aIndex, int aEdge )
    {
        const FOLLOW& f = follow[aIndex];

        return f.leader == NONE ? ( midOf( aEdge ) - VECTOR2D( aLinks[aIndex].to[0] ) ).EuclideanNorm() <= CORRIDOR_REACH
                                : ( midOf( aEdge ) - f.leaveAt ).EuclideanNorm() <= f.reach;
    };

    // By net, the legs of its roads, and of each the part that is its own
    struct OWN_LEG
    {
        const GIVEN_ROAD*      road;
        const GIVEN_ROAD::LEG* leg;
        GIVEN_ROAD::LEG        part;
    };

    std::map<int, std::vector<OWN_LEG>> ownLegs;

    for( const GIVEN_ROAD& road : aRoads )
    {
        for( const GIVEN_ROAD::LEG& leg : road.legs )
        {
            for( int net : road.nets )
            {
                if( GIVEN_ROAD::LEG part = leg.PartOf( net ); part.line.PointCount() > 0 )
                    ownLegs[net].push_back( { &road, &leg, std::move( part ) } );
            }
        }
    }

    auto ownOn = [&]( const GIVEN_ROAD::LEG& aLeg, int aNet ) -> const OWN_LEG*
    {
        for( const OWN_LEG& own : ownLegs[aNet] )
        {
            if( own.leg == &aLeg )
                return &own;
        }

        return nullptr;
    };

    // Whether a leg is a net's road beside a place
    auto carries = [&]( const GIVEN_ROAD::LEG& aLeg, int aNet, const VECTOR2I& aAt )
    {
        const OWN_LEG* own = ownOn( aLeg, aNet );

        return own && ( aLeg.parts.count( aNet ) == 0 || own->part.line.Distance( aLeg.line.NearestPoint( aAt ) ) <= LANE_SNUG );
    };

    // Where a road ends and another one of the same nets begins their lanes run on, round the corner between: by leg and
    // end, the leg there and which end of it.  Lanes of an even and an odd number of nets lie half a lane apart
    struct JOINT
    {
        const GIVEN_ROAD*      road;
        const GIVEN_ROAD::LEG* leg;
        int                    end;
        int                    nets; ///< that both have
    };

    std::map<std::pair<const GIVEN_ROAD::LEG*, int>, JOINT> joints;

    auto pointAt = []( const GIVEN_ROAD::LEG& aLeg, int aEnd )
    {
        return aEnd ? aLeg.line.CLastPoint() : aLeg.line.CPoint( 0 );
    };

    for( const GIVEN_ROAD& road : aRoads )
    {
        for( const GIVEN_ROAD::LEG& leg : road.legs )
        {
            for( const GIVEN_ROAD& other : aRoads )
            {
                const int shared = int( std::ranges::count_if( road.nets, [&]( int n ) { return std::ranges::count( other.nets, n ) > 0; } ) );

                if( &other == &road || shared < JOINT_NETS || ( road.nets.size() - other.nets.size() ) % 2 )
                    continue;

                for( const GIVEN_ROAD::LEG& next : other.legs )
                {
                    for( int k = 0; k < 4; ++k )
                    {
                        const int end = k / 2, there = k % 2;

                        if( next.layer != leg.layer || pointAt( leg, end ) != pointAt( next, there ) )
                            continue;

                        JOINT& joint = joints[{ &leg, end }];

                        if( shared > joint.nets )
                            joint = { &other, &next, there, shared };
                    }
                }
            }
        }
    }

    // At a fork only the two that share most nets
    std::erase_if( joints, [&, all = joints]( const auto& aJoint )
                   {
                       const auto back = all.find( { aJoint.second.leg, aJoint.second.end } );
                       return back->second.leg != aJoint.first.first || back->second.end != aJoint.first.second;
                   } );

    // The line of a lane, as far as where the lane of the next road goes on
    auto laneLine = [&]( const GIVEN_ROAD::LEG& aLeg, int aAside )
    {
        std::vector<VECTOR2I> line = OffsetLine( aLeg.line.CPoints(), aAside );

        for( int end : { 0, 1 } )
        {
            const auto joint = joints.find( { &aLeg, end } );

            if( joint == joints.end() )
                continue;

            const SHAPE_LINE_CHAIN& on = joint->second.leg->line;
            const VECTOR2I          far = joint->second.end ? on.CPoint( on.PointCount() - 2 ) : on.CPoint( 1 );
            const VECTOR2I          here = pointAt( aLeg, end );
            const auto              next = OffsetLine( end ? std::vector<VECTOR2I>{ here, far } : std::vector<VECTOR2I>{ far, here }, aAside );
            VECTOR2I&               last = end ? line.back() : line.front();
            const VECTOR2I          before = end ? line[line.size() - 2] : line[1];

            // Nothing where the two are in line
            const OPT_VECTOR2I corner = SEG( before, last ).IntersectLines( SEG( next.front(), next.back() ) );

            if( corner && VECTOR2D( *corner - before ).Dot( VECTOR2D( last - before ) ) > 0 )
                last = *corner;
        }

        return line;
    };

    // The ends of legs from where a net's lane runs on over a gap to that of its next leg: by net, leg and end
    std::set<std::tuple<int, const GIVEN_ROAD::LEG*, int>> runsOver;

    // How far round an end of a leg a link is free: where another leg of its net goes on it stays in the strips, and
    // where their lanes run on it stays in its lane
    auto endOf = [&]( size_t aIndex, const GIVEN_ROAD::LEG& aLeg, int aPoint )
    {
        double     free = 0;
        const int  net = aLinks[aIndex].nets[0];
        const auto joint = joints.find( { &aLeg, aPoint ? 1 : 0 } );
        const VECTOR2I at = ownOn( aLeg, net )->part.line.CPoint( aPoint );

        if( joint != joints.end() && at == aLeg.line.CPoint( aPoint ) && ownOn( *joint->second.leg, net ) )
            return 0.0;

        if( runsOver.contains( { net, &aLeg, aPoint ? 1 : 0 } ) )
            return 0.0;

        for( const OWN_LEG& own : ownLegs[net] )
        {
            const double reach = own.road->Reach( laneWidth, aClearance );

            if( own.leg == &aLeg )
                free = std::max( free, ROAD_END * reach );
            else if( own.part.line.Distance( at ) <= reach )
                return reach;
        }

        return free;
    };

    // The shortest ways between the legs of a net's roads: there it goes from one to the other, on any layer.  With how
    // far beside them it may go, nearer legs meet
    auto joinsOf = [&]( int aNet, int aWidth )
    {
        struct JOIN
        {
            SEG    way;
            double reach;
            size_t legs[2];
        };

        std::vector<std::pair<const GIVEN_ROAD::LEG*, double>> legs;
        std::vector<JOIN>                                      all;
        std::vector<JOIN>                                      joins;

        for( const OWN_LEG& own : ownLegs[aNet] )
            legs.push_back( { &own.part, own.road->Reach( aWidth, aClearance ) } );

        for( size_t a = 0; a < legs.size(); ++a )
        {
            for( size_t b = 0; b < a; ++b )
            {
                const SHAPE_LINE_CHAIN& one = legs[a].first->line;
                const SHAPE_LINE_CHAIN& two = legs[b].first->line;
                JOIN                    join{ {}, std::min( legs[a].second, legs[b].second ), { a, b } };
                double                  far = SHUT;

                for( int i = 0; i < one.SegmentCount(); ++i )
                {
                    for( int k = 0; k < two.SegmentCount(); ++k )
                    {
                        VECTOR2I on, to;
                        int64_t  apartSq;

                        one.CSegment( i ).NearestPoints( two.CSegment( k ), on, to, apartSq );

                        if( const double apart = ( to - on ).EuclideanNorm(); apart < far )
                        {
                            far = apart;
                            join.way = SEG( on, to );
                        }
                    }
                }

                all.push_back( join );
            }
        }

        std::ranges::sort( all, {}, []( const JOIN& aJoin ) { return aJoin.way.Length(); } );

        std::vector<size_t> group( legs.size() );
        std::iota( group.begin(), group.end(), 0 );

        for( const JOIN& join : all )
        {
            const size_t one = group[join.legs[0]], two = group[join.legs[1]];

            if( one == two )
                continue;

            std::ranges::replace( group, one, two );

            joins.push_back( join );
        }

        return joins;
    };

    // A link of a net with a road keeps to it: by link, the edges on each layer it may not cross.  From a pin it goes
    // straight to the road, or anywhere as far as the road is away when aWide
    // With aBeside it may stand that much farther off, on any layer
    auto stripsOf = [&]( size_t i, bool aWide, int aBeside = 0 )
    {
        struct RIDE
        {
            const GIVEN_ROAD::LEG* leg;
            double                 reach;   ///< to its sides
            double                 ends[2]; ///< round its ends
        };

        std::vector<RIDE> legs;
        std::vector<bool> off;
        double            away[2] = { SHUT, SHUT };
        double            beside[2] = { 0, 0 };
        SEG               ways[2];

        for( const OWN_LEG& own : ownLegs[aLinks[i].nets[0]] )
        {
            const double reach = own.road->Reach( laneWidth, aClearance ) + aBeside;

            legs.push_back( { &own.part, reach, { aWide ? ROAD_END * reach : endOf( i, *own.leg, 0 ) + aBeside,
                                                  aWide ? ROAD_END * reach : endOf( i, *own.leg, -1 ) + aBeside } } );

            for( int end : { 0, 1 } )
            {
                const VECTOR2I pin = end ? aLinks[i].to[0] : aLinks[i].from[0];
                const double   far = own.part.line.Distance( pin ) + reach;

                if( far >= away[end] )
                    continue;

                away[end] = far;
                beside[end] = reach;
                ways[end] = SEG( pin, own.part.line.NearestPoint( pin ) );
            }
        }

        if( legs.empty() )
            return off;

        const auto joins = joinsOf( aLinks[i].nets[0], aLinks[i].width[0] );

        off.assign( edges.size() * layers, false );

        for( int e = 0; e < int( edges.size() ); ++e )
        {
            const SEG seg( nodes[edges[e].a].pos, nodes[edges[e].b].pos );

            if( std::ranges::any_of( std::array{ 0, 1 }, [&]( int end )
                                     { return aWide ? seg.Distance( ways[end].A ) <= away[end] : seg.Distance( ways[end] ) <= beside[end]; } ) )
                continue;

            if( std::ranges::any_of( joins, [&]( const auto& join ) { return join.way.Length() > join.reach && seg.Distance( join.way ) <= join.reach; } ) )
                continue;

            for( int l = 0; l < layers; ++l )
            {
                off[size_t( e ) * layers + l] = std::ranges::none_of( legs, [&]( const RIDE& ride )
                        {
                            const VECTOR2I mid = seg.Center();

                            return ( ( aBeside > 0 || ride.leg->layer == aMesh.LayerId( l ) ) && ride.leg->Crosses( seg, ride.reach ) )
                                   || ( ride.leg->line.CPoint( 0 ) - mid ).EuclideanNorm() <= ride.ends[0]
                                   || ( ride.leg->line.CLastPoint() - mid ).EuclideanNorm() <= ride.ends[1];
                        } );
            }
        }

        return off;
    };

    std::vector<std::vector<bool>> offRoad( aLinks.size() );
    std::vector<std::vector<bool>> farOff( aLinks.size() );  ///< and those too far from it to be a step round what stands on it

    // How far a link may leave its road, at a price, where that is walled off: round the wall, and only when that
    // is no way either, anywhere
    enum : int
    {
        ON_ROAD,
        BESIDE_ROAD,
        OFF_IT
    };

    std::vector<int> shutOut( aLinks.size(), ON_ROAD );

    for( size_t i = 0; i < aLinks.size(); ++i )
    {
        offRoad[i] = stripsOf( i, false );
        farOff[i] = stripsOf( i, false, CORRIDOR_REACH );
    }

    auto barred = [&]( size_t aIndex, size_t aSlot )
    {
        return !offRoad[aIndex].empty() && offRoad[aIndex][aSlot]
               && ( shutOut[aIndex] == ON_ROAD || ( shutOut[aIndex] == BESIDE_ROAD && farOff[aIndex][aSlot] ) );
    };

    /// The lanes of one leg, from one side of it to the other: they are the lanes from first on
    struct LANE_ROW
    {
        const GIVEN_ROAD*      road;
        const GIVEN_ROAD::LEG* leg;
        int                    first;
        int                    count;
    };

    std::vector<LANE_ROW>          laneRows;
    enum { ANYWHERE, LANE_ONLY, OPEN };
    std::vector<std::vector<char>> inLane( aLinks.size() ); ///< by link, how it may cross the edges on each layer; where one leg leaves it open, all do
    bool                           leavesLane = false;      ///< whether it may go beside its lane where it has to
    bool                           keepsLane = false;       ///< whether the link that looks for its way does

    // The way of each link from its pins to the nearest of its roads: only there it gets on and off
    std::vector<std::array<SEG, 2>> ways( aLinks.size() );

    for( size_t i = 0; i < aLinks.size(); ++i )
    {
        for( int end : { 0, 1 } )
        {
            const VECTOR2I pin = end ? aLinks[i].to[0] : aLinks[i].from[0];
            double         away = SHUT;

            for( const OWN_LEG& own : ownLegs[aLinks[i].nets[0]] )
            {
                const double far = own.part.line.Distance( pin );

                if( far < away )
                {
                    away = far;
                    ways[i][end] = SEG( pin, own.part.line.NearestPoint( pin ) );
                }
            }
        }
    }

    // The ends of links that stand in their lane of a leg already, as a via does where two lanes meet
    std::set<std::tuple<size_t, int, const GIVEN_ROAD::LEG*>> standsIn;

    // Whether a link has to be in a lane of this leg where it crosses an edge: not round the ends of the road, nor on its
    // way from and to its pins. One that begins in its lane needs no way to it
    auto keepsTo = [&]( size_t aIndex, const GIVEN_ROAD::LEG& aLeg, int aEdge )
    {
        const VECTOR2I          mid( midOf( aEdge ) );
        const SHAPE_LINE_CHAIN& own = ownOn( aLeg, aLinks[aIndex].nets[0] )->part.line;

        for( int end : { 0, 1 } )
        {
            if( ways[aIndex][end].Distance( mid ) <= LANE_PIN && !standsIn.contains( { aIndex, end, &aLeg } ) )
                return false;
        }

        for( int point : { 0, -1 } )
        {
            const double free = endOf( aIndex, aLeg, point );
            const bool   stands = std::ranges::any_of( std::array{ 0, 1 }, [&]( int aEnd )
            {
                return standsIn.contains( { aIndex, aEnd, &aLeg } )
                       && ( ways[aIndex][aEnd].A - own.CPoint( point ) ).EuclideanNorm() <= free;
            } );

            if( !stands && ( own.CPoint( point ) - mid ).EuclideanNorm() <= free )
                return false;
        }

        return true;
    };

    // Where a lane along a line crosses the edges, and where something stands on it
    auto layLane = [&]( LANE& aLane, const SHAPE_LINE_CHAIN& aLine )
    {
        const int    width = laneWidth;
        const double room = aClearance + width / 2.0;

        aLane.line = aLine;
        aLane.crosses.clear();
        aLane.pieces.clear();
        aLane.blocked.clear();

        for( int e = 0; e < int( edges.size() ); ++e )
        {
            const SEG edge( nodes[edges[e].a].pos, nodes[edges[e].b].pos );

            for( int s = 0; s < aLine.SegmentCount(); ++s )
            {
                const OPT_VECTOR2I at = aLine.CSegment( s ).Intersect( edge );

                if( !at )
                    continue;

                const VECTOR2D dir = VECTOR2D( edge.B - edge.A ).Resize( 1.0 );

                aLane.crosses[e] = VECTOR2D( *at - edge.A ).EuclideanNorm();
                aLane.pieces[e] = aLine.CSegment( s );

                for( int end : { edges[e].a, edges[e].b } )
                {
                    const TOPO_NODE& node = nodes[end];

                    // Only where it passes the pad: the lane is free on the edges that run to it from further on
                    if( node.layers.Contains( aLane.on ) && VECTOR2D( *at - node.pos ).EuclideanNorm() < node.Reach( dir, aLane.on ) + room
                        && !aLane.Clears( e, node, room ) )
                        aLane.blocked[e].insert( node.net );
                }

                // A body across the edge closes the lane only where the lane runs over it
                for( int n : aMesh.Blockers( e ) )
                {
                    if( nodes[n].layers.Contains( aLane.on ) && !aLane.Clears( e, nodes[n], room ) )
                        aLane.blocked[e].insert( nodes[n].net );
                }

                break;
            }
        }
    };

    for( const GIVEN_ROAD& road : aRoads )
    {
        if( aLinks.empty() || aVia <= 0 )
            break;

        const int    width = laneWidth;
        const int    pitch = LanePitch( width, aClearance, aVia );
        const double reach = road.Reach( width, aClearance );
        const int    side = std::max( int( reach / pitch ), int( road.nets.size() / 2 ) );
        const int    count = 2 * side + int( road.nets.size() % 2 ); ///< as even or odd as its nets, which so lie evenly about its line

        for( const GIVEN_ROAD::LEG& leg : road.legs )
        {
            std::vector<int> own;

            for( int k = 0; k < count; ++k )
            {
                LANE                   lane;
                const SHAPE_LINE_CHAIN line( laneLine( leg, LaneAside( k, count, pitch ) ) );

                for( lane.layer = 0; lane.layer < layers && aMesh.LayerId( lane.layer ) != leg.layer; )
                    ++lane.layer;

                lane.on = leg.layer;

                for( size_t i = 0; i < aLinks.size(); ++i )
                {
                    const auto given = leg.lanes.find( aLinks[i].nets[0] );

                    if( given == leg.lanes.end() || given->second != k )
                        continue;

                    for( int end : { 0, 1 } )
                    {
                        if( nodes[ends[i][end]].layers.Contains( leg.layer ) && line.Distance( ways[i][end].A ) <= LANE_SNUG )
                            standsIn.insert( { i, end, &leg } );
                    }
                }

                layLane( lane, line );
                own.push_back( int( lanes.size() ) );
                lanes.push_back( std::move( lane ) );
            }

            laneRows.push_back( { &road, &leg, own.front(), int( own.size() ) } );

            for( size_t i = 0; i < aLinks.size(); ++i )
            {
                if( !ownOn( leg, aLinks[i].nets[0] ) )
                    continue;

                lanesOf[i].insert( lanesOf[i].end(), own.begin(), own.end() );
            }
        }
    }

    // Which lanes are one where a road runs on into the next
    std::vector<int> runsOn[2]; // by lane, at each end of it

    for( int end : { 0, 1 } )
    {
        runsOn[end].assign( lanes.size(), NONE );

        for( const LANE_ROW& row : laneRows )
        {
            const auto joint = joints.find( { row.leg, end } );

            if( joint == joints.end() )
                continue;

            const LANE_ROW& next = *std::ranges::find( laneRows, joint->second.leg, &LANE_ROW::leg );
            const bool      turned = joint->second.end == end; // the other one was drawn towards it

            for( int k = 0; k < row.count; ++k )
            {
                const int there = turned ? ( next.count + row.count ) / 2 - 1 - k : k + ( next.count - row.count ) / 2;

                if( there >= 0 && there < next.count )
                    runsOn[end][row.first + k] = next.first + there;
            }
        }
    }

    // Where a net goes from the lane of one leg to that of the next over a gap, and how far to its sides that counts
    struct GAP
    {
        GIVEN_ROAD::LEG leg;
        double          reach;
    };

    std::map<int, std::vector<GAP>> gaps; ///< by net

    // How a link may cross the edges
    auto layZones = [&]( size_t i )
    {
        if( lanesOf[i].empty() )
            return;

        inLane[i].assign( edges.size() * layers, ANYWHERE );

        for( const LANE_ROW& row : laneRows )
        {
            if( !ownOn( *row.leg, aLinks[i].nets[0] ) )
                continue;

            for( int k = row.first; k < row.first + row.count; ++k )
            {
                for( const auto& [e, from] : lanes[k].crosses )
                {
                    if( !carries( *row.leg, aLinks[i].nets[0], VECTOR2I( midOf( e ) ) ) )
                        continue;

                    const size_t slot = size_t( e ) * layers + lanes[k].layer;

                    inLane[i][slot] = std::max( inLane[i][slot], char( keepsTo( i, *row.leg, e ) ? LANE_ONLY : OPEN ) );
                    offRoad[i][slot] = false;
                }
            }
        }

        // Where its roads run but none of their lanes crosses it is beside them: round the far side of a pad, say
        for( int slot = 0; slot < int( inLane[i].size() ); ++slot )
        {
            const int e = slot / layers;
            const SEG edge( nodes[edges[e].a].pos, nodes[edges[e].b].pos );
            bool      inRoad = false;
            bool      open = inLane[i][slot] != ANYWHERE;

            for( const LANE_ROW& row : laneRows )
            {
                const OWN_LEG* own = open ? nullptr : ownOn( *row.leg, aLinks[i].nets[0] );

                if( !own )
                    continue;

                open = !keepsTo( i, *row.leg, e );
                inRoad |= aMesh.LayerId( slot % layers ) == row.leg->layer
                          && own->part.Crosses( edge, row.road->Reach( laneWidth, aClearance ) );
            }

            for( const GAP& gap : gaps[aLinks[i].nets[0]] )
                inRoad |= aMesh.LayerId( slot % layers ) == gap.leg.layer && gap.leg.Crosses( edge, gap.reach );

            if( inRoad && !open )
                inLane[i][slot] = LANE_ONLY;
        }
    };

    for( size_t i = 0; i < aLinks.size(); ++i )
        layZones( i );

    // The roads that run over the middle of each edge on each layer, and which way: a link of other nets may cross
    // them there, it neither runs along them nor puts a via between their lanes
    std::vector<std::vector<std::pair<const GIVEN_ROAD::LEG*, VECTOR2D>>> roadsAt( edges.size() * layers );
    bool                                                                  keepsOff = true; ///< whether the link that looks for its way does

    for( const GIVEN_ROAD& road : aRoads )
    {
        const double half = double( LanePitch( laneWidth, aClearance, aVia ) ) * road.nets.size() / 2;

        for( const GIVEN_ROAD::LEG& leg : road.legs )
        {
            for( int l = 0; l < layers; ++l )
            {
                if( aMesh.LayerId( l ) != leg.layer )
                    continue;

                for( int e = 0; e < int( edges.size() ); ++e )
                {
                    const VECTOR2I mid( midOf( e ) );

                    if( leg.line.Distance( mid ) > half )
                        continue;

                    const SEG run = leg.line.CSegment( leg.line.NearestSegment( mid ) );
                    roadsAt[size_t( e ) * layers + l].push_back( { &leg, VECTOR2D( run.B - run.A ).Resize( 1.0 ) } );
                }
            }
        }
    }

    // The roads whose lanes a via would stand in where a lane crosses an edge
    std::map<std::pair<int, int>, std::vector<const GIVEN_ROAD::LEG*>> roadsBy;

    auto roadsOver = [&]( int aLane, int aEdge ) -> const std::vector<const GIVEN_ROAD::LEG*>&
    {
        auto [known, isNew] = roadsBy.try_emplace( { aLane, aEdge } );

        if( isNew )
        {
            const VECTOR2D a( nodes[edges[aEdge].a].pos ), b( nodes[edges[aEdge].b].pos );
            const VECTOR2I at( a + ( b - a ).Resize( lanes[aLane].crosses.at( aEdge ) ) );
            const int      pitch = LanePitch( laneWidth, aClearance, aVia );

            for( const GIVEN_ROAD& road : aRoads )
            {
                for( const GIVEN_ROAD::LEG& leg : road.legs )
                {
                    if( leg.line.Distance( at ) < pitch * ( int( road.nets.size() ) + 1 ) / 2 )
                        known->second.push_back( &leg );
                }
            }
        }

        return known->second;
    };

    // How much of a step onto an edge runs along a road of other nets; SHUT with none there, or where a road of its
    // own runs over the edge too: two roads that meet share the place
    auto alongOther = [&]( size_t aIndex, size_t aSlot, const VECTOR2D& aStep )
    {
        double most = SHUT;

        for( const auto& [leg, dir] : roadsAt[aSlot] )
        {
            if( carries( *leg, aLinks[aIndex].nets[0], VECTOR2I( midOf( int( aSlot ) / layers ) ) ) )
                return SHUT;

            most = std::max( most == SHUT ? 0 : most, std::abs( aStep.Dot( dir ) ) );
        }

        return most;
    };

    // The lanes a link may be in where it crosses an edge, coming in one or in none
    auto lanesAt = [&]( size_t aIndex, int aEdge, int aLayer, int aCame )
    {
        if( !keepsLane )
            return std::vector<int>{ NONE };

        std::vector<int> can;
        const bool       bound = inLane[aIndex][size_t( aEdge ) * layers + aLayer] == LANE_ONLY;

        if( !bound || leavesLane )
            can.push_back( NONE );

        for( int k = 0; k < int( lanesOf[aIndex].size() ); ++k )
        {
            const int   id = lanesOf[aIndex][k];
            const LANE& lane = lanes[id];
            const int   from = aCame == NONE ? NONE : lanesOf[aIndex][aCame];
            const bool  onward = from != NONE && ( runsOn[0][from] == id || runsOn[1][from] == id );

            if( lane.layer == aLayer && ( k == aCame || onward || ( bound && aCame == NONE ) ) && lane.crosses.count( aEdge )
                && inLane[aIndex][size_t( aEdge ) * layers + aLayer] != ANYWHERE )
                can.push_back( k );
        }

        return can;
    };

    // Where a lane of a link crosses an edge
    auto laneOn = [&]( size_t aIndex, int aLane, int aEdge )
    {
        return aLane == NONE ? SHUT : lanes[lanesOf[aIndex][aLane]].crosses.at( aEdge );
    };

    auto laneOf = [&]( size_t aIndex, int aLane ) -> const LANE*
    {
        return aLane == NONE ? nullptr : &lanes[lanesOf[aIndex][aLane]];
    };

    // Whether a link beside its lanes pays for that at an edge on a layer
    auto leavesRoad = [&]( size_t aIndex, size_t aSlot )
    {
        return inLane[aIndex][aSlot] == LANE_ONLY || ( shutOut[aIndex] && offRoad[aIndex][aSlot] );
    };

    // What a place on an edge costs a link in a lane: the links there stay in the order of their lanes, one in each
    auto laneFit = [&]( size_t aIndex, int aLane, int aEdge, int aLayer, int aGap )
    {
        if( aLane == NONE )
            return keepsLane && leavesRoad( aIndex, size_t( aEdge ) * layers + aLayer ) ? LANE_LEFT : 0.0;

        const std::vector<int>&    list = order[size_t( aEdge ) * layers + aLayer];
        const std::vector<double>& where = laneAt[size_t( aEdge ) * layers + aLayer];
        const double               mine = laneOn( aIndex, aLane, aEdge );
        const double               apart = aLinks[aIndex].width[0] + aClearance;

        for( int k = 0; k < int( list.size() ); ++k )
        {
            if( where[k] != SHUT && netOf( list[k] ) != netOf( int( aIndex ) ) && ( k < aGap ? mine - where[k] : where[k] - mine ) < apart )
                return SHUT;
        }

        return lanes[lanesOf[aIndex][aLane]].Blocked( aEdge, netOf( int( aIndex ) ) ) ? LANE_BLOCKED : 0.0;
    };

    // What a link and a via cost at each place of an edge's order, worked out once a search
    std::array<std::vector<std::vector<double>>, 2> fits;
    std::vector<size_t>                             fitted;

    fits.fill( std::vector<std::vector<double>>( edges.size() * layers ) );

    auto seek = [&]( size_t index )
    {
        const BUNDLE& link = aLinks[index];
        const int     path = int( index );
        const int     net = link.nets[0];
        looking = path;
        auto          from = nodeAt.find( { link.from[0].x, link.from[0].y } );
        auto          to = nodeAt.find( { link.to[0].x, link.to[0].y } );

        if( from == nodeAt.end() || to == nodeAt.end() )
            return false;

        const int start = from->second, finish = to->second;
        ends[index] = { start, finish, net };
        const std::set<int> own = { net };

        auto onLayer = [&]( int aNode, int aLayer ) { return nodes[aNode].layers.Contains( aMesh.LayerId( aLayer ) ); };

        auto open = [&]( int aEdge, int aLayer, int aGap, const LANE* aLane = nullptr, std::set<int>* aOut = nullptr )
        {
            // The edges at the link's own pins are how it leaves them
            if( edges[aEdge].a == start || edges[aEdge].b == start || edges[aEdge].a == finish
                || edges[aEdge].b == finish )
                return aMesh.Blocked( aEdge, aLayer, own, !aLane ) ? SHUT : 0.0;

            // A bus narrows to single links at its pins, and where a link runs in a lane of its own it needs that alone
            const double wide = berth[index];
            const bool   single = aLane || ( midOf( aEdge ) - VECTOR2D( nodes[start].pos ) ).EuclideanNorm() < wide
                               || ( midOf( aEdge ) - VECTOR2D( nodes[finish].pos ) ).EuclideanNorm() < wide;

            return room( aEdge, aLayer, single ? link.width[0] : berth[index], aGap, own, aOut, aLane );
        };

        for( size_t at : fitted )
        {
            fits[0][at].clear();
            fits[1][at].clear();
        }

        fitted.clear();

        auto fit = [&]( int aEdge, int aLayer, bool aIsVia ) -> const std::vector<double>&
        {
            const size_t         at = size_t( aEdge ) * layers + aLayer;
            std::vector<double>& costs = fits[aIsVia][at];

            if( costs.empty() )
            {
                fitted.push_back( at );

                for( int g = 0; g <= int( order[at].size() ); ++g )
                    costs.push_back( aIsVia ? room( aEdge, aLayer, aVia, g, own ) : open( aEdge, aLayer, g ) );
            }

            return costs;
        };

        // Dijkstra over crossings; the path to a state is kept as the states before it
        struct NODE
        {
            STATE state;
            int   prev;
            double cost;
        };

        std::vector<NODE>                    found;
        std::unordered_map<uint64_t, double>  best;
        using Q = std::pair<double, int>;
        std::priority_queue<Q, std::vector<Q>, std::greater<Q>> queue;

        // Whether the seats of a bus count up along an edge it leaves a triangle by
        auto countsUp = [&]( int aTri, int aEdge )
        {
            VECTOR2D middle;

            for( int n : tris[aTri] )
                middle += VECTOR2D( nodes[n].pos ) / double( tris[aTri].size() );

            return ( midOf( aEdge ) - middle ).Cross( nodes[edges[aEdge].b].pos - nodes[edges[aEdge].a].pos ) > 0;
        };

        // The places on an edge that keep a link in a bus on its own side of the others in it; on the strip the one
        // right beside them
        auto seats = [&]( int aTri, int aEdge, int aLayer, bool aBeside )
        {
            const std::vector<int>& list = order[size_t( aEdge ) * layers + aLayer];
            std::pair<int, int>     range( 0, int( list.size() ) );
            const bool              rising = countsUp( aTri, aEdge );

            for( int k = 0; k < int( list.size() ); ++k )
            {
                if( busOf[list[k]] != busOf[index] || !aboard.count( { list[k], aEdge } ) )
                    continue;

                if( ( seat[list[k]] < seat[index] ) == rising )
                    range.first = k + 1;
                else
                    range.second = std::min( range.second, k );
            }

            if( aBeside && range.first > 0 )
                range.second = range.first;
            else if( aBeside && range.second < int( list.size() ) )
                range.first = range.second;

            return range;
        };

        auto push = [&]( const STATE& aState, int aPrev, double aCost )
        {
            if( aCost == SHUT )
                return;

            auto [it, fresh] = best.emplace( aState.key(), aCost );

            if( !fresh && it->second <= aCost )
                return;

            it->second = aCost;
            found.push_back( { aState, aPrev, aCost } );
            queue.emplace( aCost, int( found.size() ) - 1 );
        };

        // Its lane alone holds a link that has one: it follows no leader besides
        const bool bound = !keepsLane && follow[index].leader != NONE;

        // A link of a bus gets from its pin onto the strip its leader laid, crosses what the leader crosses, right
        // beside its neighbour there, and looks for its own way again only where it leaves.  By edge: its place on
        // the strip
        const std::vector<int>& ride = bound ? strip[follow[index].leader] : strip[index];
        std::vector<int>        rideAt( bound ? edges.size() : 0, NONE );

        for( size_t k = 0; bound && k < ride.size(); ++k )
            rideAt[ride[k]] = int( k );

        if( bound && ride.empty() )
            return false;

        // The links farther out in the bus still have to get past where this one leaves: it may go under their
        // places there, not across them
        std::vector<bool> kept( bound ? edges.size() : 0, false );

        if( bound )
        {
            const int  leader = follow[index].leader;
            const bool up = seat[index] > seat[leader];
            int        past = 0;

            for( size_t m = 0; m < follow.size(); ++m )
            {
                if( follow[m].leader != leader || seat[m] == seat[index] || ( seat[m] > seat[index] ) != up )
                    continue;

                int k = 0;

                while( k + 1 < int( ride.size() ) && !leaves( m, ride[k] ) )
                    ++k;

                past = std::max( past, k );
            }

            for( int k = 1; k <= past; ++k )
            {
                kept[ride[k]] = true;

                for( int t : edgeTris[ride[k]] )
                {
                    if( std::ranges::count( triEdges[t], ride[k - 1] ) == 0 )
                        continue;

                    // The two edges meet at one side of the bus, the third one lies along the other
                    const TOPO_EDGE& out = edges[ride[k]];
                    const TOPO_EDGE& in = edges[ride[k - 1]];
                    const int        outer = countsUp( t, ride[k] ) == up ? out.b : out.a;

                    for( int e : triEdges[t] )
                    {
                        if( e != ride[k] && e != ride[k - 1] && in.a != outer && in.b != outer )
                            kept[e] = true;
                    }
                }
            }
        }

        const int  bus = bound ? offPin( follow[index].leader ).layer : NONE; ///< the layer it has to run on
        const bool onBus = bus != NONE && onLayer( start, bus );
        int        startLayers = 0;

        for( int l = 0; l < layers; ++l )
        {
            if( onLayer( start, l ) && !isPlane( l ) )
            {
                ++startLayers;

                if( onBus && l != bus )
                    continue;

                for( int t : nodeTris[start] )
                    push( { t, l, NONE, 0, l, 0, keepsLane || ( !bound && busOf[index] == NONE ) }, NONE, 0 );
            }
        }

        // A via goes through all layers, so no road of other nets may run there on any, not even where its own does.  In
        // a lane it stands where that crosses the edge, else anywhere on it
        auto inOther = [&]( int aEdge, int aLane )
        {
            const auto others = [&]( const GIVEN_ROAD::LEG* aLeg ) { return !carries( *aLeg, net, VECTOR2I( midOf( aEdge ) ) ); };

            if( keepsOff && aLane != NONE )
                return std::ranges::any_of( roadsOver( lanesOf[index][aLane], aEdge ), others );

            for( int l = 0; keepsOff && l < layers; ++l )
            {
                if( std::ranges::any_of( roadsAt[size_t( aEdge ) * layers + l],
                                         [&]( const auto& aRoad ) { return others( aRoad.first ); } ) )
                    return true;
            }

            return false;
        };

        std::vector<std::tuple<int, int, double>> rim;     ///< chords of other nets: both places, price
        int goal = NONE;

        while( !queue.empty() )
        {
            auto [c, at] = queue.top();
            queue.pop();

            const STATE s = found[at].state;

            if( c > best[s.key()] )
                continue;

            // The finish pin, by the cheapest way
            if( s.tri == NONE )
            {
                goal = found[at].prev;
                paid = c;
                break;
            }

            PORT entry;
            entry.node = s.edge == NONE ? start : NONE;
            entry.edge = s.edge;

            const int here = place( s.tri, entry, s.layer, NONE, s.gap );

            bool hasFinish = std::count( tris[s.tri].begin(), tris[s.tri].end(), finish ) > 0;

            if( hasFinish && onLayer( finish, s.layer ) )
            {
                push( { NONE, s.layer, NONE, 0, s.layer, 0 }, at,
                      c + cutsToPin( s.tri, s.layer, net, here, entry, finish ) );
            }

            // The chords in the way, read once for all the places it may leave by
            rim.clear();

            for( const CHORD& ch : chords[size_t( s.tri ) * layers + s.layer] )
            {
                if( netOf( ch.path ) == net )
                    continue;

                int p = place( s.tri, ch.a, s.layer, ch.path, 0 );
                int q = place( s.tri, ch.b, s.layer, ch.path, 0 );

                if( p != here && q != here )
                    rim.push_back( { p, q, price( ch.path ) } );
            }

            VECTOR2D  prevAt = s.edge == NONE ? VECTOR2D( nodes[start].pos ) : midOf( s.edge );
            const int riding = bound && !s.left && s.edge != NONE && s.layer == bus ? rideAt[s.edge] : NONE;

            // Turned back at a via, it does not leave by the edge it came in by
            const int cameIn = s.back ? triEdges[s.tri][s.back - 1] : NONE;
            const int in = s.edge == NONE ? 0 : int( std::ranges::find( triEdges[s.tri], s.edge ) - triEdges[s.tri].begin() ) + 1;

            // The edges it may go on by, and whether it has left its bus there
            std::vector<std::pair<int, bool>> steps;

            for( int e : triEdges[s.tri] )
            {
                if( e == s.edge || e == cameIn || edgeTris[e].size() < 2 )
                    continue;

                // Between its own two pins it runs straight; across there it would only go round what stands in its way
                if( std::minmax( edges[e].a, edges[e].b ) == std::minmax( start, finish ) )
                    continue;

                if( !bound || s.left )
                {
                    if( !( bound && s.layer == bus && kept[e] ) )
                        steps.emplace_back( e, s.left || leaves( index, e ) );

                    continue;
                }

                const int next = edgeTris[e][0] == s.tri ? edgeTris[e][1] : edgeTris[e][0];
                const int onto = s.layer == bus ? rideAt[e] : NONE;
                const bool ends = onto + 1 == int( ride.size() );

                if( riding != NONE && onto != riding + 1 )
                    continue;

                if( onto == NONE )
                {
                    if( ( midOf( e ) - VECTOR2D( nodes[start].pos ) ).EuclideanNorm() <= follow[index].join + follow[index].reach )
                        steps.emplace_back( e, false );

                    continue;
                }

                // It gets on heading the way the strip goes
                if( riding == NONE && !ends && std::ranges::count( triEdges[next], ride[onto + 1] ) == 0 )
                    continue;

                if( !ends )
                    steps.emplace_back( e, false );

                if( ends || leaves( index, e ) )
                    steps.emplace_back( e, true );
            }

            for( const auto& [e, left] : steps )
            {
                const int               next = edgeTris[e][0] == s.tri ? edgeTris[e][1] : edgeTris[e][0];
                const std::vector<int>& list = order[size_t( e ) * layers + s.layer];
                const bool              onStrip = bound && !s.left && s.layer == bus && rideAt[e] != NONE;

                if( barred( index, size_t( e ) * layers + s.layer ) )
                    continue;

                // The leader of a bus lays it along the road found for it
                const bool astray = busOf[index] == path && !guide[index].empty() && !guide[index].count( e );

                // At a pin with copper on both layers the link has already chosen
                const bool atPin = ( midOf( e ) - VECTOR2D( nodes[start].pos ) ).EuclideanNorm() <= CHANGE_REACH;
                const bool mayChange = left || ( atPin && startLayers < 2 );

                if( !left && !atPin && bus != NONE && s.layer != bus )
                    continue;

                const auto [first, last] = left && !onStrip ? std::pair( 0, int( list.size() ) ) : seats( s.tri, e, s.layer, onStrip );

                for( int came : lanesAt( index, e, s.layer, s.lane ) )
                for( int g = first; g <= last; ++g )
                {
                    const double inPlace = laneFit( index, came, e, s.layer, g );

                    if( inPlace == SHUT )
                        continue;

                    int out = place( s.tri, { NONE, e }, s.layer, NONE, g );

                    const int lo = std::min( here, out ), hi = std::max( here, out );
                    double    through = 0;

                    for( const auto& [p, q, dear] : rim )
                    {
                        if( p != out && q != out && ( p > lo && p < hi ) != ( q > lo && q < hi ) )
                            through += dear;
                    }

                    if( through == SHUT )
                        continue;

                    // The planned group it would run in: the links next to it, one after another, both
                    // here and at the edge it came by
                    int beside = 0;

                    if( s.edge != NONE )
                    {
                        const std::vector<int>& before = order[size_t( s.edge ) * layers + s.layer];
                        const int               limit = GROUP_FULL;

                        for( int side : { -1, 1 } )
                        {
                            for( int k = side < 0 ? g - 1 : g; k >= 0 && k < int( list.size() ) && beside < limit; k += side )
                            {
                                if( !GROUP_FULL && corridor[list[k]] != corridor[index] )
                                    break;

                                const int j = int( std::find( before.begin(), before.end(), list[k] ) - before.begin() );
                                const int off = side < 0 ? g - k : k - g + 1;

                                if( j == int( before.size() ) || ( j != s.gap - off && j != s.gap + off - 1 ) )
                                    break;

                                ++beside;
                            }
                        }
                    }

                    // Across plus down: round the edge of the board is then no longer than slanting
                    // through its middle, where a long link would cut the ways of all the others
                    const VECTOR2D step = midOf( e ) - prevAt;
                    const double   length = ( std::abs( step.x ) + std::abs( step.y ) ) * ( dear[e] || astray ? SHUN_COST : 1 );

                    double cost = c + through + inPlace;

                    if( const double off = keepsOff ? alongOther( index, size_t( e ) * layers + s.layer, step ) : SHUT; off != SHUT )
                        cost += SHUN_COST * off;

                    if( rides( s.tri, s.layer, entry, s.gap, { NONE, e }, g, net, int( aLinks.size() ) ) )
                        cost += OWN_COST * length;
                    else
                        cost += length * ( ( 1 - ( 1 - ALONG_COST ) * beside / GROUP_FULL ) + ( crowded[e] ? CROWD_COST : 0 ) )
                                + ( across ? ACROSS_COST * inTheWay( s.tri, s.layer, path, step ) : 0 );

                    // Its lane tells where it crosses, so what stands elsewhere on the edge is no matter
                    auto drops = [&]( int aLayer, int aGap, int aLane )
                    {
                        return aLane == NONE ? fit( e, aLayer, true )[aGap] : room( e, aLayer, aVia, aGap, own, nullptr, laneOf( index, aLane ) );
                    };

                    push( { next, s.layer, e, g, s.layer, g, left, came, came }, at, cost + ( came == NONE ? fit( e, s.layer, false )[g] : open( e, s.layer, g, laneOf( index, came ) ) ) );

                    // Or down a via on this edge, to any place in the other layer's order
                    if( !mayChange )
                        continue;

                    const double drop = aVia > 0 ? drops( s.layer, g, came ) : SHUT;

                    for( int l = 0; l < layers; ++l )
                    {
                        if( l == s.layer || isPlane( l ) || ( bound && l == bus && ( left ? kept[e] : rideAt[e] != NONE ) )
                            || barred( index, size_t( e ) * layers + l ) )
                            continue;

                        // The vias on an edge lie in one order on both layers
                        const std::vector<int>& other = order[size_t( e ) * layers + l];
                        auto [lowest, highest] = left ? std::pair( 0, int( other.size() ) ) : seats( s.tri, e, l, false );

                        for( int k = 0; k < int( other.size() ); ++k )
                        {
                            auto same = viaOn.count( { other[k], e } ) ? std::find( list.begin(), list.end(), other[k] ) : list.end();

                            if( same == list.end() )
                                continue;

                            if( same - list.begin() < g )
                                lowest = std::max( lowest, k + 1 );
                            else
                                highest = std::min( highest, k );
                        }

                        for( int lane : lanesAt( index, e, l, NONE ) )
                        for( int k = lowest; k <= highest && !inOther( e, came != NONE ? came : lane ); ++k )
                        {
                            const double turned = laneFit( index, lane, e, l, k );

                            if( turned == SHUT )
                                continue;

                            const double land = drops( l, k, lane );

                            const bool there = viaThere( e, s.layer, g, l, k, net, int( aLinks.size() ) );

                            // From its via it goes on, or back into this triangle: where a branch comes up to a line
                            // that runs on both ways, one side of that line lies there
                            for( int tri : { next, s.tri } )
                                push( { tri, l, e, k, s.layer, g, left, lane, came, tri == next ? 0 : in }, at, cost + turned + ( there ? 0 : VIA_COST * ( met[e] ? SHARED_VIA : 1 ) + drop + land ) );
                        }
                    }
                }
            }
        }

        if( goal == NONE )
            return false;

        way.clear();

        for( int i = goal; i != NONE; i = found[i].prev )
            way.push_back( found[i].state );

        std::reverse( way.begin(), way.end() );

        // The planned links it goes through
        victims.clear();

        PORT entry{ start, NONE };

        for( size_t i = 0; i < way.size(); ++i )
        {
            const STATE& s = way[i];
            const int    here = place( s.tri, entry, s.layer, NONE, s.gap );

            if( i + 1 == way.size() )
            {
                cutsToPin( s.tri, s.layer, net, here, entry, finish, &victims );
                break;
            }

            const STATE& n = way[i + 1];

            cuts( s.tri, s.layer, net, here, place( s.tri, { NONE, n.edge }, s.layer, NONE, n.out ), &victims );

            if( n.layer == n.from )
                open( n.edge, n.from, n.out, laneOf( index, n.came ), &victims );
            else
            {
                room( n.edge, n.from, aVia, n.out, own, &victims, laneOf( index, n.came ) );
                room( n.edge, n.layer, aVia, n.gap, own, &victims, laneOf( index, n.lane ) );
            }

            entry = { NONE, n.edge };
        }

        return true;
    };

    // The cheapest way for one link between what is planned; fills way, takes no places.  One that finds none in the
    // lanes of its road goes over the roads of others, then leaves its lanes where it must
    auto search = [&]( size_t aIndex )
    {
        keepsLane = !lanesOf[aIndex].empty() && !offRoad[aIndex].empty();

        bool any = false;

        for( bool leaves : { false, true } )
        {
            for( bool off : { true, false } )
            {
                leavesLane = leaves;
                keepsOff = off;
                any = any || ( ( keepsLane || !leaves ) && seek( aIndex ) );
            }
        }

        leavesLane = false;
        keepsOff = true;
        return any;
    };

    // Take the places: chords first name their edges, then the edges take the path into their order
    auto commit = [&]( size_t index )
    {
        const int path = int( index );
        const int start = ends[index][0], finish = ends[index][1], net = ends[index][2];

        TOPO_PLAN& plan = plans[index];
        plan.found = true;
        laned[index] = keepsLane && std::ranges::none_of( way, [&]( const STATE& s ) { return s.edge != NONE && ( ( s.came == NONE && inLane[index][size_t( s.edge ) * layers + s.from] == LANE_ONLY ) || ( s.lane == NONE && inLane[index][size_t( s.edge ) * layers + s.layer] == LANE_ONLY ) ); } );
        mark( index, way );

        PORT       entry{ start, NONE };

        for( size_t i = 0; i < way.size(); ++i )
        {
            const STATE& s = way[i];

            PORT exit{ finish, NONE };

            if( i + 1 < way.size() )
            {
                const STATE& n = way[i + 1];
                auto&        list = order[size_t( n.edge ) * layers + n.from];

                exit = { NONE, n.edge };

                if( !s.left )
                    aboard.emplace( path, n.edge );

                auto& where = laneAt[size_t( n.edge ) * layers + n.from];
                where.insert( where.begin() + std::min<size_t>( n.out, list.size() ), laneOn( index, n.came, n.edge ) );
                list.insert( list.begin() + std::min<size_t>( n.out, list.size() ), path );
                plan.steps.push_back( { n.edge, n.from, { net } } );

                // A via on the edge: the path has a place in its order on both layers
                if( n.layer != n.from )
                {
                    auto& other = order[size_t( n.edge ) * layers + n.layer];

                    auto& there = laneAt[size_t( n.edge ) * layers + n.layer];
                    there.insert( there.begin() + std::min<size_t>( n.gap, other.size() ), laneOn( index, n.lane, n.edge ) );
                    other.insert( other.begin() + std::min<size_t>( n.gap, other.size() ), path );

                    for( int l : { n.from, n.layer } )
                        widened[size_t( n.edge ) * layers + l] += std::max( 0, aVia - aLinks[index].width[0] );

                    viaOn.emplace( path, n.edge );
                    plan.changes.push_back( { NONE, n.from, n.layer, {} } );
                    plan.changeAt.push_back( plan.steps.size() );
                }
            }

            chords[size_t( s.tri ) * layers + s.layer].push_back( { path, entry, exit } );

            if( const int other = way.size() == 1 ? behind( s.tri, start, finish ) : NONE; other != NONE )
                chords[size_t( other ) * layers + s.layer].push_back( { path, entry, exit } );

            entry = exit;
        }
    };

    // Where each link would go with the board to itself
    const size_t                       count = aLinks.size();
    std::vector<std::vector<VECTOR2I>> desired( count );
    std::vector<double>                length( count, 0 );
    std::vector<std::vector<STATE>>    ownWay( count );
    std::vector<size_t>                longest;
    std::vector<double>                alone( count, 0 ); ///< what that way costs

    for( size_t i = 0; i < count; ++i )
    {
        bool any = search( i );

        // One that finds no way so close to its road gets more room round its pins and where the legs end
        if( !any && !offRoad[i].empty() )
        {
            const std::vector<bool> wide = stripsOf( i, true );

            for( size_t slot = 0; slot < wide.size(); ++slot )
                offRoad[i][slot] = offRoad[i][slot] && wide[slot];

            any = search( i );
        }

        // One whose road does not take it to where it goes, even on an empty board, leaves it where it must
        while( !any && !offRoad[i].empty() && shutOut[i] < OFF_IT )
        {
            ++shutOut[i];
            any = search( i );
        }

        if( !any )
            continue;

        ownWay[i] = way;
        alone[i] = paid;
        desired[i] = { aLinks[i].from[0] };

        for( const STATE& s : way )
        {
            if( s.edge != NONE )
                desired[i].push_back( VECTOR2I( midOf( s.edge ) ) );
        }

        desired[i].push_back( aLinks[i].to[0] );

        for( size_t k = 1; k < desired[i].size(); ++k )
            length[i] += ( desired[i][k] - desired[i][k - 1] ).EuclideanNorm();

        longest.push_back( i );
    }

    std::stable_sort( longest.begin(), longest.end(), [&]( size_t p, size_t q ) { return length[p] > length[q]; } );

    // How much of one desired path runs near another, heading the same way
    auto shared = [&]( size_t aMember, size_t aLeader )
    {
        double total = 0;

        for( size_t i = 1; i < desired[aMember].size(); ++i )
        {
            VECTOR2I step = desired[aMember][i] - desired[aMember][i - 1];
            VECTOR2I mid = desired[aMember][i - 1] + step / 2;
            double   len = VECTOR2D( step ).EuclideanNorm();

            for( size_t k = 1; k < desired[aLeader].size(); ++k )
            {
                SEG      lead( desired[aLeader][k - 1], desired[aLeader][k] );
                VECTOR2D dir( lead.B - lead.A );

                if( lead.Distance( mid ) <= CORRIDOR_REACH
                    && std::abs( dir.Dot( VECTOR2D( step ) ) ) >= HEADING * len * dir.EuclideanNorm() )
                {
                    total += len;
                    break;
                }
            }
        }

        return total;
    };

    // The corridors: the longest link left leads one, and those running mostly along it join
    std::vector<double> weight( count, 0 ); ///< by leader: the length of all its members
    std::vector<double> along( count, 0 );

    for( size_t lead : longest )
    {
        if( corridor[lead] != NONE || length[lead] < LOCAL_LINK )
            continue;

        corridor[lead] = int( lead );
        weight[lead] = along[lead] = length[lead];

        for( size_t m : longest )
        {
            if( corridor[m] != NONE || length[m] < LOCAL_LINK )
                continue;

            double s = shared( m, lead );

            if( s >= std::max( double( LOCAL_LINK ), CORRIDOR_SHARE * length[m] ) )
            {
                corridor[m] = int( lead );
                weight[lead] += length[m];
                along[m] = s;
            }
        }
    }

    for( size_t i : longest )
    {
        for( size_t k = 0; k + 1 < ownWay[i].size(); ++k )
        {
            const STATE& s = ownWay[i][k];
            const STATE& n = ownWay[i][k + 1];
            VECTOR2D     entry = s.edge == NONE ? VECTOR2D( aLinks[i].from[0] ) : midOf( s.edge );

            wanted[size_t( s.tri ) * layers + s.layer].emplace_back( int( i ), midOf( n.edge ) - entry );
        }
    }

    // What a link gains by following a leader on a road of so many: the length they share less its detour.
    // Its path that way is left in way
    auto gainOf = [&]( size_t aMember, size_t aLead, size_t aSize, double aShare = 0 )
    {
        FOLLOW& f = follow[aMember];
        f.leader = int( aLead );
        f.reach = std::max( double( CORRIDOR_REACH ), double( aSize ) * ( aLinks[aMember].width[0] + aClearance ) );
        aim( aMember );

        const double shortest = f.join + f.together + ( f.leaveAt - VECTOR2D( aLinks[aMember].to[0] ) ).EuclideanNorm();
        double       gain = 0;

        // It can share no more than the road has between the two points: not worth a search beyond its limit
        if( f.together > std::max( f.reach, aShare ) && shortest <= ROW_DETOUR * alone[aMember] && search( aMember )
            && paid <= ROW_DETOUR * alone[aMember] )
            gain = f.together - ( paid - alone[aMember] );

        f = FOLLOW();
        return gain;
    };

    // The place of each link of a bus across the way its leader leaves the row
    auto takeSeats = [&]( size_t aLead, const std::vector<size_t>& aMembers )
    {
        const VECTOR2D pin( aLinks[aLead].from[0] );
        VECTOR2D       across;

        for( size_t m : aMembers )
        {
            if( VECTOR2D span = VECTOR2D( aLinks[m].from[0] ) - pin; span.EuclideanNorm() > across.EuclideanNorm() )
                across = span;
        }

        VECTOR2D out = across.Perpendicular().Resize( 1.0 );

        if( out.Dot( VECTOR2D( offPin( aLead ).seg.B ) - pin ) < 0 )
            out = -out;

        for( size_t m : aMembers )
            seat[m] = out.Cross( VECTOR2D( aLinks[m].from[0] ) - pin );
    };

    // A bus that a leader could lay, along one way for it
    struct BUS
    {
        double              gain = 0;
        std::vector<size_t> members;  ///< its leader first
        std::vector<size_t> crossing; ///< the links that would have to cross others in it where they leave
        std::vector<int>    with;     ///< by link: the one it leaves no later than
        std::vector<STATE>  way;
        std::set<int>       guide;    ///< the edges by the road it runs along
    };

    // A point so far along the way a link was last planned
    auto wayAt = [&]( size_t aIndex, double aRun )
    {
        for( const STRETCH& s : trail[aIndex] )
        {
            const VECTOR2D step( s.seg.B - s.seg.A );
            const double   length = step.EuclideanNorm();

            if( aRun <= length )
                return VECTOR2D( s.seg.A ) + step.Resize( std::max( 0.0, aRun ) );

            aRun -= length;
        }

        return VECTOR2D( trail[aIndex].back().seg.B );
    };

    // The way a link leads a bus along a road, or its own way when there is none
    auto searchLead = [&]( size_t aLead, const std::set<int>& aGuide )
    {
        guide[aLead] = aGuide;
        busOf[aLead] = int( aLead );
        const bool found = search( aLead );
        busOf[aLead] = NONE;
        guide[aLead].clear();
        return found;
    };

    // A bus keeps its lines in order from pin to pin: each leaves it from the outside, on the side it goes to, and
    // those further out on that side leave with it.  One that has to cross many others for that does not belong in it
    auto busAlong = [&]( size_t aLead, const std::vector<size_t>& aOpen, const std::set<int>& aGuide )
    {
        BUS bus;
        bus.guide = aGuide;
        bus.with.assign( aLinks.size(), NONE );

        if( !searchLead( aLead, aGuide ) )
            return bus;

        bus.gain = alone[aLead] - paid;
        bus.way = way;
        bus.members = { aLead };
        mark( aLead, bus.way );

        std::vector<double> own( aLinks.size(), 0 );
        std::vector<double> left( aLinks.size(), SHUT ); ///< how far along the way each leaves
        std::vector<double> side( aLinks.size(), 0 );    ///< above 0 where it goes to the side of the higher seats

        for( size_t m : aOpen )
        {
            if( m == aLead )
                continue;

            own[m] = gainOf( m, aLead, aOpen.size() );

            if( own[m] <= 0 )
                continue;

            follow[m].leader = int( aLead );
            aim( m );
            left[m] = follow[m].left;
            side[m] = ( wayAt( aLead, left[m] + CHANGE_REACH ) - wayAt( aLead, left[m] - CHANGE_REACH ) )
                              .Cross( VECTOR2D( aLinks[m].to[0] ) - follow[m].leaveAt );
            follow[m] = FOLLOW();
            bus.members.push_back( m );
        }

        takeSeats( aLead, bus.members );

        auto inWay = [&]( size_t m, size_t n ) { return left[n] > left[m] && ( seat[n] - seat[m] ) * side[m] > 0; };

        while( true )
        {
            size_t worst = 0, most = 0;

            for( size_t m : bus.members )
            {
                const size_t over = std::ranges::count_if( bus.members, [&]( size_t n ) { return inWay( m, n ); } );

                if( over > most )
                {
                    most = over;
                    worst = m;
                }
            }

            if( most == 0 )
                break;

            double lost = 0; ///< what the others share less when they leave with it

            for( size_t n : bus.members )
            {
                if( inWay( worst, n ) )
                    lost += n == aLead ? SHUT : left[n] - left[worst];
            }

            const double under = 2 * VIA_COST * most; ///< what passing under each of them costs

            if( std::min( own[worst] + 2 * VIA_COST, under ) <= lost )
            {
                if( own[worst] <= under )
                    std::erase( bus.members, worst );

                own[worst] -= under;
                side[worst] = 0;
                bus.crossing.push_back( worst );
                continue;
            }

            for( size_t n : bus.members )
            {
                if( !inWay( worst, n ) )
                    continue;

                own[n] -= left[n] - left[worst];
                left[n] = left[worst];
                bus.with[n] = int( worst );
            }
        }

        for( size_t m : bus.members )
            bus.gain += own[m];

        bus.gain -= 2 * VIA_COST * std::ranges::count_if( bus.crossing, [&]( size_t m ) { return own[m] <= 0; } );
        return bus;
    };

    // The edges near a way
    auto roadBy = [&]( size_t aIndex, const std::vector<STATE>& aWay )
    {
        std::set<int> road;
        mark( aIndex, aWay );

        for( int e = 0; e < int( edges.size() ); ++e )
        {
            const VECTOR2I mid( midOf( e ) );

            if( std::ranges::any_of( trail[aIndex], [&]( const STRETCH& s ) { return s.seg.Distance( mid ) <= CORRIDOR_REACH; } ) )
                road.insert( e );
        }

        return road;
    };

    // The links of a pin row leave as one, along the way that keeps them together longest for the least detour;
    // those that do not belong there look for another leader among themselves
    for( const std::vector<size_t>& row : aRows )
    {
        std::vector<size_t> open;

        std::copy_if( row.begin(), row.end(), std::back_inserter( open ), [&]( size_t i ) { return length[i] >= LOCAL_LINK; } );

        while( open.size() >= ROW_LINKS )
        {
            BUS best;
            std::vector<std::vector<STATE>> leadWay( count );

            for( size_t m : open )
            {
                if( searchLead( m, {} ) )
                    leadWay[m] = way;
            }

            for( size_t lead : open )
            {
                // Along its own way, or along that of any other as far as it goes
                std::vector<std::set<int>> ways( 1 );

                for( size_t m : open )
                {
                    if( m == lead || leadWay[m].empty() )
                        continue;

                    mark( m, leadWay[m] );

                    if( gainOf( lead, m, open.size() ) > 0 )
                        ways.push_back( roadBy( lead, way ) );
                }

                for( const std::set<int>& road : ways )
                {
                    if( BUS bus = busAlong( lead, open, road ); bus.members.size() >= ROW_LINKS && bus.gain > best.gain )
                        best = bus;
                }
            }

            const std::vector<size_t>& joined = best.members;

            if( joined.empty() )
                break;

            const size_t lead = joined.front();
            weight[lead] = 0;
            guide[lead] = best.guide;
            mark( lead, best.way );
            takeSeats( lead, joined );

            for( size_t m : joined )
            {
                follow[m].leader = m == lead ? NONE : int( lead );
                follow[m].with = best.with[m];
            }

            for( size_t m : joined )
            {
                home[m] = busOf[m] = int( lead );
                corridor[m] = int( lead );
                weight[lead] += length[m];
                along[m] = length[m];
                std::erase( open, m );

                if( m != lead )
                {
                    follow[m].reach = std::max( double( CORRIDOR_REACH ), double( joined.size() ) * ( aLinks[m].width[0] + aClearance ) );
                    aim( m );
                }
            }

            std::vector<size_t>& crew = crews[int( lead )] = joined;
            std::stable_sort( crew.begin(), crew.end(), [&]( size_t p, size_t q ) { return std::abs( seat[p] ) < std::abs( seat[q] ); } );
        }
    }

    std::map<size_t, size_t> onRoad; ///< by leader: how many links

    for( size_t i : longest )
    {
        if( const auto led = std::count_if( follow.begin(), follow.end(), [&]( const FOLLOW& f ) { return f.leader == int( i ); } ); led > 0 )
            onRoad[i] = 1 + led;
    }

    for( size_t i = 0; i < count; ++i )
    {
        if( follow[i].leader != NONE )
        {
            follow[i].reach = std::max( double( CORRIDOR_REACH ), double( onRoad[follow[i].leader] ) * ( aLinks[i].width[0] + aClearance ) );
            aim( i );
        }
    }

    // Short links first, their pins leave them no choice; then the heaviest corridor, its leader first
    std::vector<size_t> turn = longest;

    auto rank = [&]( size_t i )
    {
        bool local = corridor[i] == NONE;

        return std::make_tuple( !local, local ? length[i] : -weight[corridor[i]], corridor[i],
                                corridor[i] != int( i ), -along[i] );
    };

    std::stable_sort( turn.begin(), turn.end(), [&]( size_t p, size_t q ) { return rank( p ) < rank( q ); } );

    // Take a planned path back off the board
    auto remove = [&]( int aPath )
    {
        std::set<int> touched( nodeTris[ends[aPath][0]].begin(), nodeTris[ends[aPath][0]].end() );

        for( const TOPO_PLAN::STEP& s : plans[aPath].steps )
        {
            touched.insert( edgeTris[s.edge].begin(), edgeTris[s.edge].end() );
            const bool via = viaOn.erase( { aPath, s.edge } ) > 0;
            aboard.erase( { aPath, s.edge } );

            for( int l = 0; l < layers; ++l )
            {
                auto& list = order[size_t( s.edge ) * layers + l];
                auto  it = std::find( list.begin(), list.end(), aPath );

                if( it == list.end() )
                    continue;

                auto& where = laneAt[size_t( s.edge ) * layers + l];
                where.erase( where.begin() + ( it - list.begin() ) );
                list.erase( it );
                widened[size_t( s.edge ) * layers + l] -= via ? std::max( 0, aVia - aLinks[aPath].width[0] ) : 0;
            }
        }

        for( int t : touched )
        {
            for( int l = 0; l < layers; ++l )
                std::erase_if( chords[size_t( t ) * layers + l], [&]( const CHORD& c ) { return c.path == aPath; } );
        }

        plans[aPath] = TOPO_PLAN();
    };

    auto unitOf = [&]( size_t aIndex ) { return home[aIndex] == NONE ? aIndex : size_t( home[aIndex] ); };

    auto linksOf = [&]( size_t aUnit )
    {
        auto crew = crews.find( int( aUnit ) );

        return crew == crews.end() ? std::vector<size_t>{ aUnit } : crew->second;
    };

    // Each bus of a set of links once, and each link that is in none
    auto unitsOf = [&]( const std::vector<size_t>& aSet )
    {
        std::vector<size_t> units;

        for( size_t i : aSet )
        {
            if( std::find( units.begin(), units.end(), unitOf( i ) ) == units.end() )
                units.push_back( unitOf( i ) );
        }

        return units;
    };

    auto lift = [&]( size_t aUnit )
    {
        for( size_t i : linksOf( aUnit ) )
        {
            if( plans[i].found )
                remove( int( i ) );
        }
    };

    // Links are planned against each other, not one after another for good: one with no way or only a dear
    // one pushes planned links out, and those look for their way again.  A bus goes on and off the board as
    // one: its leader first, with room for all of it, then the others from the leader outwards.  Those that
    // find no place in it go on their own until it is laid again
    auto settle = [&]( std::deque<size_t> aWaiting )
    {
        auto lay = [&]( size_t aIndex, double aLimit = SHUT )
        {
            bool any = search( aIndex );

            // One that the others leave no way along its road leaves the road where it must
            while( !any && !offRoad[aIndex].empty() && shutOut[aIndex] < OFF_IT )
            {
                ++shutOut[aIndex];
                any = search( aIndex );
            }

            if( !any || paid > aLimit )
            {
                return false;
            }

            commit( aIndex );

            for( int victim : std::set<int>( victims ) )
            {
                if( crossing > 0 )
                {
                    ++quarrels[size_t( victim ) * count + aIndex];
                    ++quarrels[aIndex * count + victim];
                    crossed.insert( unitOf( victim ) );
                    continue;
                }

                // It may have gone with its bus already
                if( !plans[victim].found )
                    continue;

                const size_t unit = unitOf( victim );
                lift( unit );

                for( size_t i : linksOf( unit ) )
                    ++pushed[i];

                aWaiting.push_back( unit );
            }

            return true;
        };

        while( !aWaiting.empty() )
        {
            const size_t        unit = aWaiting.front();
            std::vector<size_t> alone = linksOf( unit );
            aWaiting.pop_front();
            lift( unit );

            if( alone.size() > 1 )
            {
                const int width = aLinks[unit].width[0];
                const int wide = int( alone.size() ) * ( width + aClearance ) - aClearance;

                // A link rides with its bus at up to so many times what going on its own costs as the board is now
                std::map<size_t, double> limit;

                for( size_t i : alone )
                {
                    busOf[i] = NONE;
                    follow[i] = FOLLOW();
                    limit[i] = search( i ) ? ROW_DETOUR * paid : SHUT;
                }

                for( size_t i : alone )
                {
                    busOf[i] = int( unit );
                    follow[i] = FOLLOW();

                    if( i != unit )
                    {
                        follow[i].leader = int( unit );
                        follow[i].reach = std::max( CORRIDOR_REACH, wide );
                    }
                }

                berth[unit] = wide;
                bool led = lay( unit, limit[unit] );
                berth[unit] = width;

                if( !led )
                    led = lay( unit, limit[unit] );

                std::erase_if( alone, [&]( size_t i ) { return led && ( i == unit || lay( i, limit[i] ) ); } );

                for( size_t i : alone )
                {
                    busOf[i] = NONE;
                    follow[i] = FOLLOW();
                }
            }

            for( size_t i : alone )
                lay( i );
        }
    };

    std::vector<size_t> units = unitsOf( turn );

    displace = true;

    settle( { units.begin(), units.end() } );

    // The first links were planned with the board empty: each looks again with all the others in place
    for( int round = 0; round < REVIEW_ROUNDS; ++round )
    {
        for( size_t unit : units )
            settle( { unit } );
    }

    // Every net gets one lane of each leg for good, side by side, clear of what stands there and of the lanes of other
    // roads: links that each pick their own trade places from pin to pin.  The nets lie in the order that crosses least
    // where they get on and off, the same one in all legs that go on into each other on a layer
    auto giveLanes = [&]()
    {
        struct RIDER
        {
            int    net;
            double lane; ///< where it went, in lanes from the first
            int    votes;
            int    from; ///< the stretch of the leg it used
            int    to;
        };

        std::vector<std::vector<RIDER>> riders( laneRows.size() );
        std::vector<std::vector<int>>   given( count );

        auto along = [&]( const LANE_ROW& aRow, int aEdge )
        {
            return aRow.leg->line.PathLength( aRow.leg->line.NearestPoint( VECTOR2I( midOf( aEdge ) ) ) );
        };

        for( size_t w = 0; w < laneRows.size(); ++w )
        {
            const LANE_ROW& row = laneRows[w];

            for( int net : row.road->nets )
            {
                RIDER rider{ net, 0, 0, int( row.leg->line.Length() ), 0 };

                for( int k = 0; k < row.count; ++k )
                {
                    for( const auto& [e, at] : lanes[row.first + k].crosses )
                    {
                        if( !carries( *row.leg, net, VECTOR2I( midOf( e ) ) ) )
                            continue;

                        const size_t slot = size_t( e ) * layers + lanes[row.first].layer;

                        for( size_t p = 0; p < order[slot].size(); ++p )
                        {
                            if( netOf( order[slot][p] ) != net || laneAt[slot][p] != at )
                                continue;

                            rider.lane += k;
                            ++rider.votes;
                            rider.from = std::min( rider.from, along( row, e ) );
                            rider.to = std::max( rider.to, along( row, e ) );
                        }
                    }
                }

                if( rider.votes > 0 )
                    rider.lane /= rider.votes;
                else if( ownOn( *row.leg, net ) && std::ranges::any_of( aLinks, [&]( const BUNDLE& aLink ) { return aLink.nets[0] == net; } ) )
                    rider = { net, ( row.count - 1 ) / 2.0, 1, 0, 0 }; // it has a road here, though none of its links found it yet
                else
                    continue;

                riders[w].push_back( rider );
            }
        }

        std::vector<std::vector<int>>             legsOf( count );
        std::map<std::pair<int, int>, std::set<int>> onward; ///< by two legs, the nets with a link that goes on from one to the other

        for( size_t i = 0; i < count; ++i )
        {
            if( lanesOf[i].empty() || !plans[i].found )
                continue;

            const std::vector<TOPO_PLAN::STEP>& steps = plans[i].steps;
            std::vector<int>                    on( steps.size(), NONE ); ///< by step, the row it is in a lane of

            for( size_t s = 0; s < steps.size(); ++s )
            {
                const size_t slot = size_t( steps[s].edge ) * layers + steps[s].layer;
                const double at = laneAt[slot][std::ranges::find( order[slot], int( i ) ) - order[slot].begin()];

                for( size_t w = 0; w < laneRows.size() && on[s] == NONE && at != SHUT; ++w )
                {
                    const LANE_ROW& row = laneRows[w];

                    if( lanes[row.first].layer != steps[s].layer || !carries( *row.leg, netOf( int( i ) ), VECTOR2I( midOf( steps[s].edge ) ) ) )
                        continue;

                    for( int k = row.first; k < row.first + row.count; ++k )
                    {
                        const auto cross = lanes[k].crosses.find( steps[s].edge );

                        if( cross != lanes[k].crosses.end() && cross->second == at )
                            on[s] = int( w );
                    }
                }
            }

            // The legs it goes along.  Where it left them on its first way does not count: that is what the order is to mend
            std::vector<int>& legs = legsOf[i];

            for( int w : on )
            {
                if( w == NONE )
                    continue;

                legs.erase( std::ranges::find( legs, w ), legs.end() );
                legs.push_back( w );
            }

            for( size_t k = 1; k < legs.size(); ++k )
                onward[std::minmax( legs[k - 1], legs[k] )].insert( netOf( int( i ) ) );
        }

        // The legs that go on into each other, and whether they run the same way.  Where all nets have a pin between two
        // legs, each of them has an order of its own
        std::vector<int>    chain( laneRows.size(), NONE );
        std::vector<int>    sense( laneRows.size(), 1 );
        std::map<int, std::map<int, std::pair<double, int>>> places; ///< by chain and net, its place beside the middle, summed, and how many

        for( size_t w = 0; w < laneRows.size(); ++w )
        {
            if( chain[w] != NONE )
                continue;

            std::vector<size_t> open = { w };
            chain[w] = int( w );

            while( !open.empty() )
            {
                const size_t    a = open.back();
                const LANE_ROW& one = laneRows[a];
                const double    reach = one.road->Reach( laneWidth, aClearance );
                open.pop_back();

                for( const RIDER& r : riders[a] )
                {
                    auto& [sum, votes] = places[int( w )][r.net];
                    sum += sense[a] * ( r.lane - ( one.count - 1 ) / 2.0 ) * r.votes;
                    votes += r.votes;
                }

                for( size_t b = 0; b < laneRows.size(); ++b )
                {
                    const LANE_ROW& two = laneRows[b];

                    if( chain[b] != NONE || lanes[two.first].layer != lanes[one.first].layer
                        || onward[std::minmax( int( a ), int( b ) )].size() < 2 )
                        continue;

                    for( int endA : { 0, -1 } )
                    {
                        for( int endB : { 0, -1 } )
                        {
                            if( chain[b] != NONE
                                || ( one.leg->line.CPoint( endA ) - two.leg->line.CPoint( endB ) ).EuclideanNorm() > reach )
                                continue;

                            chain[b] = int( w );
                            sense[b] = endA == endB ? -sense[a] : sense[a];
                            open.push_back( b );
                        }
                    }

                    // Or one branches off the other on its way
                    for( const auto& [stem, branch] : { std::pair( &one, &two ), std::pair( &two, &one ) } )
                    {
                        for( int end : { 0, -1 } )
                        {
                            const SHAPE_LINE_CHAIN& line = stem->leg->line;
                            const SHAPE_LINE_CHAIN& off = branch->leg->line;

                            if( chain[b] != NONE || line.Distance( off.CPoint( end ) ) > reach )
                                continue;

                            const SEG&     run = line.CSegment( line.NearestSegment( off.CPoint( end ) ) );
                            const VECTOR2I away = off.CPoint( end == 0 ? 1 : -2 ) - off.CPoint( end );
                            const bool     onward = away.Dot( run.B - run.A ) > 0;

                            chain[b] = int( w );
                            sense[b] = onward == ( end == 0 ) ? sense[a] : -sense[a];
                            open.push_back( b );
                        }
                    }

                    if( chain[b] != NONE )
                        continue;

                    // Or their nets go straight on over a gap: at the two ends that are nearest to each other
                    auto gap = [&]( const std::pair<int, int>& aEnds )
                    {
                        return ( one.leg->line.CPoint( aEnds.first ) - two.leg->line.CPoint( aEnds.second ) ).SquaredEuclideanNorm();
                    };

                    const auto [endA, endB] = std::ranges::min( { std::pair( 0, 0 ), std::pair( 0, -1 ), std::pair( -1, 0 ), std::pair( -1, -1 ) }, {}, gap );
                    const VECTOR2I from = one.leg->line.CPoint( endA );
                    const VECTOR2I to = two.leg->line.CPoint( endB );

                    // A net with another road over the gap turns there from one layer to the other: it may change its place
                    auto leadsOver = [&]( int aNet )
                    {
                        return std::ranges::any_of( laneRows, [&]( const LANE_ROW& aRow )
                                {
                                    return aRow.leg != one.leg && aRow.leg != two.leg && ownOn( *aRow.leg, aNet )
                                           && aRow.leg->line.Distance( from ) <= reach && aRow.leg->line.Distance( to ) <= reach;
                                } );
                    };

                    const std::set<int>& over = onward[std::minmax( int( a ), int( b ) )];

                    if( std::ranges::count_if( over, leadsOver ) > std::ssize( over ) - JOINT_NETS )
                        continue;

                    chain[b] = int( w );
                    sense[b] = endA == endB ? -sense[a] : sense[a];
                    open.push_back( b );
                }
            }
        }

        // Where a link gets on or off the lanes of a leg, and to which side
        struct EXIT
        {
            int      net;
            size_t   row;
            int      at;     ///< along the leg
            double   aside;  ///< how far beside it the link comes from or goes to, seen the way the chain runs
            double   weight; ///< of crossing a lane there
            int      next;   ///< the row of the chain it goes on to, if any
            bool     ends;   ///< at a pin or via of the net
            VECTOR2I to;     ///< that pin or via
            const PAD* pad;  ///< the pad there, if any
        };

        // Where two legs that go on into each other meet: where they cross, else at the end nearest to the other one
        auto meetOf = []( const SHAPE_LINE_CHAIN& aOne, const SHAPE_LINE_CHAIN& aTwo )
        {
            if( std::vector<SHAPE_LINE_CHAIN::INTERSECTION> hits; aOne.Intersect( aTwo, hits ) > 0 )
                return hits[0].p;

            VECTOR2I meet = aTwo.CPoint( 0 );

            for( const VECTOR2I& p : { aTwo.CPoint( -1 ), aOne.CPoint( 0 ), aOne.CPoint( -1 ) } )
            {
                if( aOne.Distance( p ) + aTwo.Distance( p ) < aOne.Distance( meet ) + aTwo.Distance( meet ) )
                    meet = p;
            }

            return meet;
        };

        const int         pitch = LanePitch( laneWidth, aClearance, aVia );
        std::vector<EXIT> exits;
        std::vector<std::map<int, std::pair<int, int>>> rides( laneRows.size() ); ///< by leg and net, from where to where it goes along

        // What it costs a link to cross a lane of a leg where it gets to its pin.
        // A pin on another layer beside the leg gets a via in the net's own lane: it crosses none of the others.
        // Near an end of the leg the nets turn off together, and their order counts
        auto atPin = [&]( size_t aLink, int aEnd, size_t aRow, int aAt, const VECTOR2I& aPin ) -> double
        {
            const LANE_ROW&    row = laneRows[aRow];
            const int          reach = int( row.road->Reach( laneWidth, aClearance ) );
            const PCB_LAYER_ID layer = aMesh.LayerId( lanes[row.first].layer );
            const bool         apart = aFound && aLink < aFound->pins.size() && !aFound->pins[aLink][aEnd].Contains( layer );

            if( apart && row.leg->line.Distance( aPin ) <= 2 * reach && aAt >= reach && aAt <= int( row.leg->line.Length() ) - reach )
                return 0;

            return apart || !nodes[ends[aLink][aEnd]].layers.Contains( layer ) ? UNDER_COST : 1;
        };

        // A pad may be left at more than one point: links of a net meet there all the same
        auto padAt = [&]( size_t aLink, int aEnd ) -> const PAD*
        {
            return aFound && aLink < aFound->pads.size() ? aFound->pads[aLink][aEnd] : nullptr;
        };

        // How far beside a leg a point lies, seen the way the chain runs
        auto asideOf = [&]( size_t aRow, const VECTOR2I& aPoint )
        {
            const SHAPE_LINE_CHAIN& line = laneRows[aRow].leg->line;
            const SEG&              piece = line.CSegment( line.NearestSegment( aPoint ) );
            const VECTOR2D          run( piece.B - piece.A );

            return sense[aRow] * VECTOR2D( -run.y, run.x ).Resize( 1.0 ).Dot( VECTOR2D( aPoint - piece.A ) );
        };

        // Whether another road of a net goes on from a place along a leg
        auto goesOn = [&]( int aNet, size_t aRow, int aAt, int aReach )
        {
            return std::ranges::any_of( laneRows, [&]( const LANE_ROW& aOther )
                    {
                        return aOther.leg != laneRows[aRow].leg && ownOn( *aOther.leg, aNet )
                               && aOther.leg->line.Distance( laneRows[aRow].leg->line.PointAlong( aAt ) ) <= aReach;
                    } );
        };

        // Whether another road of the net runs nearer to a pin than a leg does: then the net leaves the leg where that road does,
        // whatever way its link found first
        auto branchTo = [&]( int aNet, size_t aRow, const VECTOR2I& aPin )
        {
            const LANE_ROW& row = laneRows[aRow];
            const int       reach = int( row.road->Reach( laneWidth, aClearance ) );

            return std::ranges::any_of( laneRows, [&]( const LANE_ROW& aEnd )
                    {
                        const OWN_LEG* own = aEnd.road == row.road ? nullptr : ownOn( *aEnd.leg, aNet );

                        return own && own->part.line.Distance( aPin ) < std::min( 2 * reach, row.leg->line.Distance( aPin ) )
                               && std::ranges::any_of( laneRows, [&]( const LANE_ROW& aStart )
                                       {
                                           return aStart.road == aEnd.road && ownOn( *aStart.leg, aNet )
                                                  && row.leg->line.Distance( meetOf( row.leg->line, aStart.leg->line ) ) <= reach
                                                  && aStart.leg->line.Distance( meetOf( row.leg->line, aStart.leg->line ) ) <= reach;
                                       } );
                    } );
        };

        for( size_t i = 0; i < count; ++i )
        {
            if( lanesOf[i].empty() || !plans[i].found )
                continue;

            const std::vector<int>& legs = legsOf[i];

            if( legs.empty() )
                continue;

            auto lineAt = [&]( size_t aLeg ) -> const SHAPE_LINE_CHAIN& { return laneRows[legs[aLeg]].leg->line; };
            auto placeOf = [&]( size_t aLeg, const VECTOR2I& aPoint )
            {
                return lineAt( aLeg ).PathLength( lineAt( aLeg ).NearestPoint( aPoint ) );
            };

            // Beside a pin, but no further than the net's own road goes along: past that it takes another road of its own
            auto pinStop = [&]( size_t aLeg, int aEnd )
            {
                const VECTOR2I& pin = aEnd == 0 ? aLinks[i].from[0] : aLinks[i].to[0];
                const OWN_LEG*  own = ownOn( *laneRows[legs[aLeg]].leg, netOf( int( i ) ) );
                const int       at = placeOf( aLeg, pin );

                if( !own )
                    return at;

                const auto [low, high] = std::minmax( { placeOf( aLeg, own->part.line.CPoint( 0 ) ),
                                                        placeOf( aLeg, own->part.line.CLastPoint() ) } );
                return std::clamp( at, low, high );
            };

            // Where it gets on and off each of them: beside its pins, and where one meets the next
            std::vector<std::array<int, 2>> stops( legs.size() );
            stops.front()[0] = pinStop( 0, 0 );
            stops.back()[1] = pinStop( legs.size() - 1, 1 );

            for( size_t k = 1; k < legs.size(); ++k )
            {
                const SHAPE_LINE_CHAIN& one = lineAt( k - 1 );
                const SHAPE_LINE_CHAIN& two = lineAt( k );
                const VECTOR2I          meet = meetOf( one, two );

                stops[k - 1][1] = placeOf( k - 1, meet );
                stops[k][0] = placeOf( k, meet );
            }

            for( size_t k = 0; k < legs.size(); ++k )
            {
                const LANE_ROW& row = laneRows[legs[k]];
                const int       layer = lanes[row.first].layer;
                const int       reach = int( row.road->Reach( laneWidth, aClearance ) );
                const auto [low, high] = std::minmax( stops[k][0], stops[k][1] );
                const auto known = rides[legs[k]].try_emplace( netOf( int( i ) ), low, high ).first;

                known->second.first = std::min( known->second.first, low );
                known->second.second = std::max( known->second.second, high );

                for( int end : { 0, 1 } )
                {
                    const size_t other = end == 0 ? k - 1 : k + 1; // past the last of them at a pin
                    VECTOR2I     to = end == 0 ? aLinks[i].from[0] : aLinks[i].to[0];
                    double       weight = atPin( i, end, legs[k], stops[k][end], to );
                    int          next = NONE;

                    if( other >= legs.size() && branchTo( netOf( int( i ) ), legs[k], to ) )
                        continue;

                    // Where its road goes on in another one, that tells the side it leaves on, not the way found first
                    if( ( other < legs.size() || std::abs( placeOf( k, to ) - stops[k][end] ) > reach )
                        && goesOn( netOf( int( i ) ), legs[k], stops[k][end], reach ) )
                    {
                        continue;
                    }

                    if( other < legs.size() )
                    {
                        const int in = stops[other][1 - end], out = stops[other][end];

                        to = lineAt( other ).PointAlong( in + std::clamp( out - in, -2 * reach, 2 * reach ) );
                        // It need not cross on this layer where it has a road the same way on another one, whichever way it found first
                        const VECTOR2I here = row.leg->line.PointAlong( stops[k][end] );

                        weight = std::ranges::any_of( laneRows, [&]( const LANE_ROW& aRow )
                                {
                                    return lanes[aRow.first].layer != layer
                                           && std::ranges::count( aRow.road->nets, netOf( int( i ) ) ) > 0
                                           && aRow.leg->line.Distance( here ) <= reach
                                           && aRow.leg->line.Distance( to ) <= reach;
                                } ) ? UNDER_COST : 1;
                        next = chain[legs[other]] == chain[legs[k]] ? legs[other] : NONE;
                    }

                    exits.push_back( { netOf( int( i ) ), size_t( legs[k] ), stops[k][end],
                                       asideOf( legs[k], to ), weight, next, other >= legs.size(), to,
                                       other >= legs.size() ? padAt( i, end ) : nullptr } );
                }
            }
        }

        // The road says how far a net goes along, not the first way of its links: one that ran beside the lanes rides too
        for( size_t w = 0; w < laneRows.size(); ++w )
        {
            for( const RIDER& r : riders[w] )
            {
                const SHAPE_LINE_CHAIN& own = ownOn( *laneRows[w].leg, r.net )->part.line;
                const auto [low, high] = std::minmax( { laneRows[w].leg->line.PathLength( own.CPoint( 0 ) ),
                                                        laneRows[w].leg->line.PathLength( own.CLastPoint() ) } );

                rides[w].try_emplace( r.net, int( low ), int( high ) );
            }
        }

        // Where a road of the net meets another one its lane has to reach that, whichever way its links took first.
        // On another layer it crosses under the others
        for( size_t w = 0; w < laneRows.size(); ++w )
        {
            for( const auto& [net, ride] : rides[w] )
            {
                for( size_t v = 0; v < laneRows.size(); ++v )
                {
                    const LANE_ROW& row = laneRows[w];
                    const LANE_ROW& off = laneRows[v];

                    if( v == w || !ownOn( *off.leg, net ) )
                        continue;

                    const int      reach = int( row.road->Reach( laneWidth, aClearance ) );
                    const VECTOR2I meet = meetOf( row.leg->line, off.leg->line );
                    const int      at = row.leg->line.PathLength( row.leg->line.NearestPoint( meet ) );
                    const int      in = off.leg->line.PathLength( off.leg->line.NearestPoint( meet ) );
                    const int      out = in < off.leg->line.Length() / 2 ? in + 2 * reach : in - 2 * reach;

                    if( row.leg->line.Distance( meet ) > reach || off.leg->line.Distance( meet ) > reach
                        || at < ride.first - reach || at > ride.second + reach )
                        continue;

                    const VECTOR2I to = off.leg->line.PointAlong( std::clamp( out, 0, int( off.leg->line.Length() ) ) );

                    const double   weight = lanes[off.first].layer == lanes[row.first].layer ? 1 : UNDER_COST;

                    exits.push_back( { net, w, at, asideOf( w, to ), weight, chain[v] == chain[w] ? int( v ) : NONE, false, to, nullptr } );
                }
            }
        }

        // A net that goes on beside the leg from its pin there, on another link, is still among the others up to where that ends
        for( size_t e = 0, known = exits.size(); e < known; ++e )
        {
            const EXIT      x = exits[e];
            const LANE_ROW& row = laneRows[x.row];
            auto&           ride = rides[x.row].at( x.net );

            for( size_t i = 0; i < count && x.ends; ++i )
            {
                for( int end : { 0, 1 } )
                {
                    if( std::ranges::count( legsOf[i], int( x.row ) ) > 0 || netOf( int( i ) ) != x.net )
                        continue;

                    if( ( end == 0 ? aLinks[i].from[0] : aLinks[i].to[0] ) != x.to && ( !x.pad || padAt( i, end ) != x.pad ) )
                        continue;

                    const VECTOR2I to = end == 0 ? aLinks[i].to[0] : aLinks[i].from[0];
                    const int      at = row.leg->line.PathLength( row.leg->line.NearestPoint( to ) );
                    const bool     onward = x.at >= ride.second - pitch && at > ride.second + pitch;
                    const bool     back = x.at <= ride.first + pitch && at < ride.first - pitch;

                    if( ( !onward && !back ) || row.leg->line.Distance( to ) > 2 * row.road->Reach( laneWidth, aClearance ) )
                        continue;

                    ( onward ? ride.second : ride.first ) = at;
                    exits.push_back( { x.net, x.row, at, asideOf( x.row, to ),
                                       atPin( i, 1 - end, x.row, at, to ), NONE, true, to, padAt( i, 1 - end ) } );
                }
            }
        }

        // A branch from a pin beside the leg to far on its other side crosses the lanes between on its whole way, whichever way
        // it took first; the stub to the pin only goes under them
        for( size_t e = 0, known = exits.size(); e < known; ++e )
        {
            const EXIT   x = exits[e];
            const double beside = 2 * laneRows[x.row].road->Reach( laneWidth, aClearance );

            if( !x.ends || std::abs( x.aside ) > beside || goesOn( x.net, x.row, x.at, int( beside / 2 ) ) )
                continue;

            for( size_t i = 0; i < count; ++i )
            {
                for( int end : { 0, 1 } )
                {
                    const VECTOR2I from = end == 0 ? aLinks[i].from[0] : aLinks[i].to[0];
                    const VECTOR2I to = end == 0 ? aLinks[i].to[0] : aLinks[i].from[0];
                    const double   aside = asideOf( x.row, to );
                    const int      along = laneRows[x.row].leg->line.PathLength( laneRows[x.row].leg->line.NearestPoint( to ) );

                    // One that goes farther along the leg than aside from it rides it
                    if( netOf( int( i ) ) != x.net || from != x.to || ( aside > 0 ) == ( x.aside > 0 )
                        || std::abs( aside ) <= std::max<double>( beside, std::abs( along - x.at ) )
                        || branchTo( x.net, x.row, to ) )
                        continue;

                    // Two links that end at the pin bring the same branch
                    if( std::none_of( exits.begin() + known, exits.end(), [&]( const EXIT& y ) { return y.net == x.net && y.row == x.row && y.to == to; } ) )
                        exits.push_back( { x.net, x.row, x.at, aside, 1, NONE, false, to, nullptr } );
                }
            }
        }

        auto endTogether = [&]( const EXIT& aOne, const EXIT& aOther )
        {
            return aOne.row == aOther.row && aOne.ends && aOther.ends
                   && ( aOne.to - aOther.to ).EuclideanNorm() <= laneRows[aOne.row].road->Reach( laneWidth, aClearance );
        };

        // Whether one net gets off farther to the side than another. Past an end of the leg the nets fan out: the one that
        // turns off the least stays outside, however far its pin is, so the angles count, all seen from one point before the end
        auto outside = [&]( const EXIT& aOne, const EXIT& aOther )
        {
            const SHAPE_LINE_CHAIN& line = laneRows[aOne.row].leg->line;
            const int               length = int( line.Length() );
            const int               reach = int( laneRows[aOne.row].road->Reach( laneWidth, aClearance ) );
            const bool              first = std::max( aOne.at, aOther.at ) <= reach;

            if( length <= 2 * reach || ( !first && std::min( aOne.at, aOther.at ) < length - reach ) )
                return aOne.aside > aOther.aside;

            const VECTOR2I base = line.PointAlong( first ? reach : length - reach );
            const VECTOR2D out = VECTOR2D( line.CPoint( first ? 0 : -1 ) - base ).Resize( 1.0 );
            const VECTOR2D side = VECTOR2D( -out.y, out.x ) * ( first ? -sense[aOne.row] : sense[aOne.row] );

            auto turn = [&]( const EXIT& aExit )
            {
                const VECTOR2D to( aExit.to - base );
                return std::atan2( side.Dot( to ), out.Dot( to ) );
            };

            return turn( aOne ) > turn( aOther );
        };

        // Where many end close together none can cross under the others: they come in the order of their pins.
        // One with a via in its own lane crosses none
        for( EXIT& x : exits )
        {
            std::set<int> tight;

            for( const EXIT& y : exits )
            {
                if( endTogether( x, y ) )
                    tight.insert( y.net );
            }

            if( x.weight > 0 && tight.size() >= TIGHT_NETS )
                x.weight = 1;
        }

        // The nets of a chain lie in the order in which they cross least where they get on and off
        for( auto& [first, nets] : places )
        {
            const int n = int( nets.size() );

            if( n < 2 || n > ORDER_NETS )
                continue;

            std::vector<int> ids;

            for( const auto& [net, place] : nets )
                ids.push_back( net );

            // What it costs that one net lies before another
            auto crossing = [&]( int aNet, int aNext )
            {
                const auto& a = nets[aNet];
                const auto& b = nets[aNext];
                double      sum = a.first / a.second > b.first / b.second ? WENT_COST : 0;

                for( size_t w = 0; w < laneRows.size(); ++w )
                {
                    const std::pair<int, int> against = sense[w] > 0 ? std::pair( aNext, aNet ) : std::pair( aNet, aNext );

                    if( chain[w] == first && std::ranges::count( laneRows[w].leg->sides, against ) > 0 )
                        sum += DRAWN_COST;
                }

                for( const EXIT& x : exits )
                {
                    if( chain[x.row] != first || ( x.net != aNet && x.net != aNext ) )
                        continue;

                    const int  other = x.net == aNet ? aNext : aNet;
                    const auto rider = rides[x.row].find( other );

                    // Where both go on to the same leg they turn there side by side
                    if( rider == rides[x.row].end()
                        || ( x.next != NONE && rides[x.next].count( other ) ) )
                        continue;

                    if( rider->second.first + pitch < x.at && x.at < rider->second.second - pitch )
                    {
                        // Two that end together lie as their pins do: a pin straight ahead is on neither side of the road
                        bool out = x.aside > 0;

                        for( const EXIT& y : exits )
                        {
                            if( y.net == other && endTogether( x, y ) )
                                out = outside( x, y );
                        }

                        sum += ( x.net == aNet ) == out ? x.weight : 0;
                        continue;
                    }

                    // Both get on or off here: the one from farther aside is the outer one
                    for( const EXIT& y : exits )
                    {
                        if( x.net == aNet && y.net == aNext && y.row == x.row && std::abs( y.at - x.at ) <= pitch && outside( x, y ) )
                            sum += std::min( x.weight, y.weight );
                    }
                }

                return sum;
            };

            std::vector<std::vector<double>> pair( n, std::vector<double>( n, 0 ) );

            for( int a = 0; a < n; ++a )
            {
                for( int b = 0; b < n; ++b )
                    pair[a][b] = a == b ? 0 : crossing( ids[a], ids[b] );
            }

            // Nets that share another road too stay neighbours here: a net that gets on or off lies beside them
            std::set<size_t> mates;

            for( const GIVEN_ROAD& road : aRoads )
            {
                for( const std::vector<int>& drawn : road.Drawn() )
                {
                    size_t shared = 0;

                    for( int k = 0; k < n; ++k )
                        shared |= size_t( std::ranges::count( drawn, ids[k] ) > 0 ) << k;

                    if( std::popcount( shared ) > 1 )
                        mates.insert( shared );
                }
            }

            // The best order of every set of them, by the one that lies last
            std::vector<double> best( size_t( 1 ) << n, SHUT );
            std::vector<int>    last( best.size(), NONE );
            best[0] = 0;

            for( size_t set = 1; set < best.size(); ++set )
            {
                for( int b = 0; b < n; ++b )
                {
                    if( !( set >> b & 1 ) )
                        continue;

                    double sum = best[set ^ size_t( 1 ) << b];

                    for( int a = 0; a < n; ++a )
                        sum += set >> a & 1 ? pair[a][b] : 0;

                    for( size_t shared : mates )
                    {
                        const size_t before = set & shared;

                        if( !( shared >> b & 1 ) && before && before != shared )
                            sum += DRAWN_COST;
                    }

                    if( sum < best[set] )
                    {
                        best[set] = sum;
                        last[set] = b;
                    }
                }
            }

            int place = n;

            for( size_t set = best.size() - 1; set; set ^= size_t( 1 ) << last[set] )
            {
                nets[ids[last[set]]] = { double( --place ), 1 };
            }
        }

        std::map<size_t, std::vector<std::pair<int, double>>> taken; ///< by edge and layer, the lanes given there: net and place
        std::vector<std::map<int, int>>                       got( laneRows.size() ); ///< by leg and net, its lane from the first

        for( size_t w = 0; w < laneRows.size(); ++w )
        {
            const LANE_ROW&    row = laneRows[w];
            const int          layer = lanes[row.first].layer;
            std::vector<RIDER>& here = riders[w];

            if( here.empty() || int( here.size() ) > row.count )
                continue;

            auto place = [&]( const RIDER& aRider )
            {
                const auto& [sum, votes] = places[chain[w]][aRider.net];
                return sense[w] * sum / votes;
            };

            std::ranges::stable_sort( here, {}, place );

            // A lane has to be free all the way from where the net gets on to where it gets off
            for( RIDER& rider : here )
            {
                if( const auto ride = rides[w].find( rider.net ); ride != rides[w].end() )
                    std::tie( rider.from, rider.to ) = ride->second;
            }

            // Where the road begins or ends beside another one of the net, how far aside the net's lane there lies
            std::vector<std::vector<double>> besides( here.size() );
            std::vector<std::vector<double>> pins( here.size() ); // and how far aside its own pin is there

            for( int end : { 0, 1 } )
            {
                const SHAPE_LINE_CHAIN& line = row.leg->line;
                const VECTOR2I          tip = pointAt( *row.leg, end );
                const VECTOR2D          way( end ? tip - line.CPoint( line.PointCount() - 2 ) : line.CPoint( 1 ) - tip );
                const VECTOR2D          aside = VECTOR2D( -way.y, way.x ).Resize( 1.0 );

                if( joints.contains( { row.leg, end } ) )
                    continue;

                for( size_t next = 0; next < laneRows.size(); ++next )
                {
                    const LANE_ROW& other = laneRows[next];

                    if( other.leg == row.leg || lanes[other.first].layer != layer )
                        continue;

                    for( size_t r = 0; r < here.size(); ++r )
                    {
                        const auto     has = got[next].find( here[r].net );
                        const OWN_LEG* own = ownOn( *other.leg, here[r].net );

                        if( own && has != got[next].end() && has->second != NONE
                            && own->part.line.Distance( tip ) <= std::abs( LaneAside( 0, other.count, pitch ) ) )
                        {
                            const SHAPE_LINE_CHAIN there( OffsetLine( own->part.line.CPoints(), LaneAside( has->second, other.count, pitch ) ) );
                            besides[r].push_back( aside.Dot( VECTOR2D( there.NearestPoint( tip ) - tip ) ) );
                        }
                    }
                }

                for( size_t i = 0; i < count; ++i )
                {
                    const auto rider = std::ranges::find( here, netOf( int( i ) ), &RIDER::net );

                    for( int from : { 0, 1 } )
                    {
                        const VECTOR2D to( ( from ? aLinks[i].to[0] : aLinks[i].from[0] ) - tip );
                        const double   ahead = ( end ? 1 : -1 ) * to.Dot( way ) / way.EuclideanNorm();

                        if( rider != here.end() && nodes[ends[i][from]].layers.Contains( row.leg->layer )
                            && ahead >= 0 && ahead <= PINS_AHEAD
                            && std::abs( to.Dot( aside ) ) <= std::abs( LaneAside( 0, row.count, pitch ) ) )
                        {
                            pins[rider - here.begin()].push_back( to.Dot( aside ) );
                        }
                    }
                }
            }

            // The cheapest lanes for the first so many of them, the last one in lane k
            std::vector<std::vector<double>> cost( here.size(), std::vector<double>( row.count, SHUT ) );
            std::vector<std::vector<int>>    before( here.size(), std::vector<int>( row.count, NONE ) );

            for( size_t r = 0; r < here.size(); ++r )
            {
                for( int k = int( r ); k < row.count; ++k )
                {
                    const LANE& lane = lanes[row.first + k];
                    double      own = LANE_SHIFT * std::abs( k - ( row.count - 1 ) / 2.0 ) / row.count;

                    // Where the road runs on it stays in the lane it has there
                    for( int end : { 0, 1 } )
                    {
                        const auto joint = joints.find( { row.leg, end } );

                        if( joint == joints.end() )
                            continue;

                        const size_t next = std::ranges::find( laneRows, joint->second.leg, &LANE_ROW::leg ) - laneRows.begin();
                        const auto   has = got[next].find( here[r].net );

                        if( has == got[next].end() || has->second == NONE )
                            continue;

                        const int side = joint->second.end == end ? -1 : 1; // the other one was drawn towards it
                        own += LANE_SHIFT * std::abs( LaneAside( k, row.count, pitch ) - side * LaneAside( has->second, laneRows[next].count, pitch ) ) / double( pitch );
                    }

                    for( double beside : besides[r] )
                        own += LANE_SHIFT * std::abs( LaneAside( k, row.count, pitch ) - beside ) / pitch;

                    // The pins move the road's nets together.  Even all of them do not outweigh a lane left empty between two nets
                    for( double pin : pins[r] )
                        own += LANE_SHIFT * std::abs( LaneAside( k, row.count, pitch ) - pin ) / pitch / ( 2 * here.size() );

                    for( const auto& [e, at] : lane.crosses )
                    {
                        if( along( row, e ) < here[r].from || along( row, e ) > here[r].to )
                            continue;

                        const auto others = taken.find( size_t( e ) * layers + layer );

                        own += lane.Blocked( e, here[r].net )
                               || ( others != taken.end()
                                    && std::ranges::any_of( others->second, [&]( const auto& o )
                                            { return o.first != here[r].net && std::abs( o.second - at ) < ( widthOf.at( o.first ) + widthOf.at( here[r].net ) ) / 2 + aClearance; } ) );
                    }

                    if( r == 0 )
                        cost[r][k] = own;

                    for( int j = 0; r > 0 && j < k; ++j )
                    {
                        const double with = cost[r - 1][j] + own + LANE_SHIFT * ( k - j - 1 );

                        if( with < cost[r][k] )
                        {
                            cost[r][k] = with;
                            before[r][k] = j;
                        }
                    }
                }
            }

            int at = int( std::ranges::min_element( cost.back() ) - cost.back().begin() );

            for( size_t r = here.size(); r-- > 0; at = before[r][at] )
                got[w][here[r].net] = at;

            // Lanes given before hold: the nets have vias where they cross
            for( const auto& [net, lane] : row.leg->lanes )
                got[w][net] = lane;

            for( const RIDER& rider : here )
            {
                if( row.leg->lanes.empty() || row.leg->lanes.contains( rider.net ) )
                    continue;

                int& own = got[w][rider.net];
                own = NONE;

                for( int k = 0; k < row.count; ++k )
                {
                    if( std::ranges::none_of( got[w], [&]( const auto& o ) { return o.second == k; } )
                        && ( own == NONE || std::abs( k - rider.lane ) < std::abs( own - rider.lane ) ) )
                        own = k;
                }
            }

            for( size_t r = here.size(); r-- > 0; )
            {
                at = got[w][here[r].net];

                if( at == NONE )
                    continue;

                for( const auto& [e, from] : lanes[row.first + at].crosses )
                {
                    if( along( row, e ) >= here[r].from && along( row, e ) <= here[r].to )
                        taken[size_t( e ) * layers + layer].push_back( { here[r].net, from } );
                }

                for( size_t i = 0; i < count; ++i )
                {
                    if( netOf( int( i ) ) == here[r].net )
                        given[i].push_back( row.first + at );
                }
            }
        }

        lanesOf = given;

        // Over a gap between two of its legs a net keeps its lane: both run on to where they meet, or straight across
        // where they do not
        std::set<int> crossing;

        for( size_t i = 0; i < count; ++i )
        {
            const int net = netOf( int( i ) );

            if( lanesOf[i].empty() || !crossing.insert( net ).second )
                continue;

            const std::vector<OWN_LEG>& legs = ownLegs[net];

            for( const auto& join : joinsOf( net, aLinks[i].width[0] ) )
            {
                int              at[2], ids[2];
                SHAPE_LINE_CHAIN lines[2]; ///< each towards the gap
                double           reach = 0;
                bool             both = legs[join.legs[0]].leg->layer == legs[join.legs[1]].leg->layer;

                for( int k = 0; k < 2 && both; ++k )
                {
                    const OWN_LEG&  own = legs[join.legs[k]];
                    const VECTOR2I& tip = k == 0 ? join.way.A : join.way.B;
                    const auto      row = std::ranges::find( laneRows, own.leg, &LANE_ROW::leg );
                    const auto      lane = got[row - laneRows.begin()].find( net );

                    at[k] = tip == own.leg->line.CLastPoint() ? 1 : 0;
                    both = lane != got[row - laneRows.begin()].end() && lane->second != NONE && tip == own.part.line.CPoint( at[k] ? -1 : 0 )
                           && tip == pointAt( *own.leg, at[k] ) && !joints.contains( { own.leg, at[k] } );

                    if( !both )
                        break;

                    ids[k] = row->first + lane->second;
                    lines[k] = at[k] ? lanes[ids[k]].line : lanes[ids[k]].line.Reverse();
                    reach += own.road->Reach( laneWidth, aClearance );
                }

                if( !both || join.way.Length() > reach )
                    continue;

                const SEG          one = lines[0].CSegment( -1 ), two = lines[1].CSegment( -1 );
                const OPT_VECTOR2I corner = one.IntersectLines( two );
                const bool         ahead = corner && std::ranges::all_of( std::array{ one, two }, [&]( const SEG& aLast )
                        {
                            return VECTOR2D( *corner - aLast.A ).Dot( VECTOR2D( aLast.B - aLast.A ) ) > 0
                                   && ( *corner - aLast.B ).EuclideanNorm() <= reach;
                        } );
                LANE               on[2] = { lanes[ids[0]], lanes[ids[1]] };

                for( int k = 0; k < 2; ++k )
                {
                    if( ahead )
                        lines[k].SetPoint( -1, *corner );
                    else if( k == 0 )
                        lines[k].Append( two.B );

                    layLane( on[k], at[k] ? lines[k] : lines[k].Reverse() );
                }

                auto shut = [&]( const LANE& aLane )
                {
                    return std::ranges::count_if( aLane.crosses, [&]( const auto& c ) { return aLane.Blocked( c.first, net ); } );
                };

                // One that something stands in the way of finds its own way across
                if( shut( on[0] ) > shut( lanes[ids[0]] ) || shut( on[1] ) > shut( lanes[ids[1]] ) )
                    continue;

                SHAPE_LINE_CHAIN way( std::vector<VECTOR2I>{ one.B, two.B } );

                if( ahead )
                    way.Insert( 1, *corner );

                gaps[net].push_back( { { legs[join.legs[0]].leg->layer, way }, join.reach } );

                for( int k = 0; k < 2; ++k )
                {
                    lanes[ids[k]] = on[k];
                    runsOn[at[k]][ids[k]] = ids[1 - k];
                    runsOver.insert( { net, legs[join.legs[k]].leg, at[k] } );
                }
            }
        }

        for( size_t i = 0; i < count; ++i )
        {
            if( gaps.contains( netOf( int( i ) ) ) )
                layZones( i );
        }

        if( !aFound )
            return;

        // A net's lane with that of the road before and after it: a pin off the end of one may look straight onto the next
        auto wholeLane = [&]( int aLane, int aNet )
        {
            SHAPE_LINE_CHAIN line = lanes[aLane].line;

            for( int end : { 0, 1 } )
            {
                const int next = runsOn[end][aLane];

                const auto row = std::ranges::find_if( laneRows, [&]( const LANE_ROW& r )
                                                       { return next >= r.first && next < r.first + r.count; } );

                if( next == NONE || row == laneRows.end() )
                    continue;

                const auto& there = got[row - laneRows.begin()];

                if( const auto its = there.find( aNet ); its == there.end() || its->second != next - row->first )
                    continue;

                SHAPE_LINE_CHAIN more = runsOn[end][next] == aLane ? lanes[next].line.Reverse() : lanes[next].line;

                if( end )
                {
                    line.Append( more );
                }
                else
                {
                    more.Append( line );
                    line = more;
                }
            }

            return line;
        };

        aFound->lanes.clear();
        aFound->junctions.assign( count, {} );
        aFound->entries.assign( count, {} );
        aFound->lines.clear();

        for( const GIVEN_ROAD& road : aRoads )
            aFound->lanes.emplace_back( road.legs.size() );

        for( size_t w = 0; w < laneRows.size(); ++w )
        {
            const LANE_ROW& row = laneRows[w];
            aFound->lanes[row.road - aRoads.data()][row.leg - row.road->legs.data()] = got[w];

            for( const auto& [net, lane] : got[w] )
            {
                if( lane != NONE )
                    aFound->lines.push_back( { net, row.leg->layer, lanes[row.first + lane].line } );
            }
        }

        // Where a net goes on to a leg on another layer its via belongs where its two lanes cross: there it is in the
        // lane of no other net, whatever the order on the two legs.  A link takes the shortest way along the lanes
        struct MEET
        {
            VECTOR2I at;
            size_t   rows[2];
            bool     via;
            double   cost; ///< of a via there: more where it stands in the lanes of other nets
        };

        for( size_t i = 0; i < count; ++i )
        {
            const int                       net = netOf( int( i ) );
            std::vector<size_t>             legs;
            std::map<size_t, SHAPE_LINE_CHAIN> ways; ///< by leg, the net's lane, on past its ends to where it meets others
            std::vector<MEET>               meets;

            auto reachOf = [&]( size_t aRow ) { return laneRows[aRow].road->Reach( laneWidth, aClearance ); };

            // A joined road is the net's only as far as its own road ran beside it
            auto roadOf = [&]( size_t aRow ) -> const SHAPE_LINE_CHAIN&
            {
                const OWN_LEG* own = ownOn( *laneRows[aRow].leg, net );
                return own ? own->part.line : laneRows[aRow].leg->line;
            };

            for( size_t w = 0; w < laneRows.size(); ++w )
            {
                const auto lane = got[w].find( net );

                if( lane == got[w].end() || lane->second == NONE )
                    continue;

                std::vector<VECTOR2I> line = laneLine( *laneRows[w].leg, LaneAside( lane->second, laneRows[w].count, pitch ) );
                line.front() += ( line.front() - line[1] ).Resize( int( reachOf( w ) ) );
                line.back() += ( line.back() - line[line.size() - 2] ).Resize( int( reachOf( w ) ) );
                ways[w] = SHAPE_LINE_CHAIN( line );
                legs.push_back( w );
            }

            // How far apart two legs are at their ends
            auto endsApart = [&]( size_t aOne, size_t aTwo )
            {
                double apart = SHUT;

                for( int one : { 0, -1 } )
                {
                    for( int two : { 0, -1 } )
                        apart = std::min<double>( apart, ( roadOf( aOne ).CPoint( one ) - roadOf( aTwo ).CPoint( two ) ).EuclideanNorm() );
                }

                return apart;
            };

            std::map<size_t, size_t> part; ///< by leg, the legs that hang together have the same one

            for( size_t w : legs )
                part[w] = w;

            // How many other nets have a lane where a via at this spot would stand
            auto standsOn = [&]( const VECTOR2I& aAt, size_t aRow )
            {
                int nets = 0;

                for( size_t w = 0; w < laneRows.size(); ++w )
                {
                    const LANE_ROW& row = laneRows[w];

                    if( lanes[row.first].layer != lanes[laneRows[aRow].first].layer )
                        continue;

                    for( const auto& [other, lane] : got[w] )
                    {
                        const OWN_LEG* own = other == net || lane == NONE ? nullptr : ownOn( *row.leg, other );

                        nets += own && own->part.line.Distance( aAt ) <= std::abs( LaneAside( 0, row.count, pitch ) )
                                && SHAPE_LINE_CHAIN( laneLine( *row.leg, LaneAside( lane, row.count, pitch ) ) ).Distance( aAt ) < pitch - LANE_SNUG;
                    }
                }

                return nets;
            };

            auto meet = [&]( const VECTOR2I& aAt, size_t aOne, size_t aTwo, bool aVia )
            {
                meets.push_back( { aAt, { aOne, aTwo }, aVia,
                                   aVia ? VIA_COST + DISPLACE_COST * ( standsOn( aAt, aOne ) + standsOn( aAt, aTwo ) ) : 0 } );

                for( auto& [w, of] : part )
                {
                    if( w != aTwo && of == part[aTwo] )
                        of = part[aOne];
                }

                part[aTwo] = part[aOne];
            };

            for( size_t one : legs )
            {
                for( size_t two : legs )
                {
                    if( one >= two )
                        continue;

                    if( lanes[laneRows[one].first].layer != lanes[laneRows[two].first].layer )
                    {
                        std::vector<SHAPE_LINE_CHAIN::INTERSECTION> hits;
                        ways[one].Intersect( ways[two], hits );

                        for( const auto& hit : hits )
                        {
                            if( roadOf( one ).Distance( hit.p ) <= reachOf( one ) && roadOf( two ).Distance( hit.p ) <= reachOf( two ) )
                                meet( hit.p, one, two, true );
                        }
                    }
                    else if( const VECTOR2I at = meetOf( roadOf( one ), roadOf( two ) );
                             roadOf( one ).Distance( at ) + roadOf( two ).Distance( at ) <= std::min( reachOf( one ), reachOf( two ) ) )
                    {
                        meet( at, one, two, false );
                    }
                }
            }

            // Where a leg's lane ends on the side of another leg
            auto tipOf = [&]( size_t aRow, size_t aOther )
            {
                const SHAPE_LINE_CHAIN& road = roadOf( aRow );
                const SHAPE_LINE_CHAIN  lane( laneLine( *laneRows[aRow].leg, LaneAside( got[aRow][net], laneRows[aRow].count, pitch ) ) );
                const bool first = roadOf( aOther ).Distance( road.CPoint( 0 ) ) < roadOf( aOther ).Distance( road.CLastPoint() );

                return lane.NearestPoint( road.CPoint( first ? 0 : -1 ) );
            };

            // Over a gap it goes on from one to the other, unless it has a road across.  To another layer it changes where
            // the road of fewer nets begins: there are the fewest lanes beside it
            for( bool via : { false, true } )
            {
                for( size_t one : legs )
                {
                    for( size_t two : legs )
                    {
                        if( part[one] == part[two] || via != ( lanes[laneRows[one].first].layer != lanes[laneRows[two].first].layer )
                            || endsApart( one, two ) > reachOf( one ) + reachOf( two ) )
                        {
                            continue;
                        }

                        if( !via )
                            meet( meetOf( roadOf( one ), roadOf( two ) ), one, two, false );
                        else if( laneRows[one].road->nets.size() <= laneRows[two].road->nets.size() )
                            meet( tipOf( one, two ), one, two, true );
                        else
                            meet( tipOf( two, one ), one, two, true );
                    }
                }
            }

            // How far it is along a leg between two spots, and from a pin to one: beside the roads it is no way to go
            auto ride = [&]( size_t aRow, const VECTOR2I& aFrom, const VECTOR2I& aTo ) -> double
            {
                const SHAPE_LINE_CHAIN& line = roadOf( aRow );
                return std::abs( line.PathLength( line.NearestPoint( aFrom ) ) - line.PathLength( line.NearestPoint( aTo ) ) );
            };

            auto fromPin = [&]( int aEnd, size_t aRow )
            {
                const VECTOR2I& pin = aEnd ? aLinks[i].to[0] : aLinks[i].from[0];
                const bool      hop = !nodes[ends[i][aEnd]].layers.Contains( laneRows[aRow].leg->layer );
                return OFF_ROAD * roadOf( aRow ).Distance( pin ) + ( hop ? VIA_COST : 0 );
            };

            // By meeting and the leg it is left on, the shortest way there and the one before it
            std::vector<std::array<double, 2>>              far( meets.size(), { SHUT, SHUT } );
            std::vector<std::array<std::pair<int, int>, 2>> back( meets.size() );
            double             best = OFF_ROAD * ( aLinks[i].to[0] - aLinks[i].from[0] ).EuclideanNorm();
            std::pair<int, int> last{ NONE, 0 };
            std::array<int, 2>  rows = { NONE, NONE }; ///< the leg it gets on to from each pin

            for( size_t w : legs )
            {
                if( const double way = fromPin( 0, w ) + ride( w, aLinks[i].from[0], aLinks[i].to[0] ) + fromPin( 1, w ); way < best )
                {
                    best = way;
                    rows = { int( w ), int( w ) };
                }
            }

            for( size_t m = 0; m < meets.size(); ++m )
            {
                for( int out : { 0, 1 } )
                {
                    const size_t in = meets[m].rows[1 - out];
                    far[m][out] = fromPin( 0, in ) + ride( in, aLinks[i].from[0], meets[m].at ) + meets[m].cost;
                    back[m][out] = { NONE, 0 };
                }
            }

            for( bool shorter = true; shorter; )
            {
                shorter = false;

                for( size_t m = 0; m < meets.size(); ++m )
                {
                    for( size_t n = 0; n < meets.size(); ++n )
                    {
                        for( int out : { 0, 1 } )
                        {
                            for( int to : { 0, 1 } )
                            {
                                if( m == n || meets[m].rows[out] != meets[n].rows[1 - to] )
                                    continue;

                                const double way = far[m][out] + ride( meets[m].rows[out], meets[m].at, meets[n].at ) + meets[n].cost;

                                if( way < far[n][to] - 1 )
                                {
                                    far[n][to] = way;
                                    back[n][to] = { int( m ), out };
                                    shorter = true;
                                }
                            }
                        }
                    }
                }
            }

            for( size_t m = 0; m < meets.size(); ++m )
            {
                for( int out : { 0, 1 } )
                {
                    const size_t leg = meets[m].rows[out];

                    if( const double way = far[m][out] + ride( leg, meets[m].at, aLinks[i].to[0] ) + fromPin( 1, leg ); way < best )
                    {
                        best = way;
                        last = { int( m ), out };
                        rows[1] = int( leg );
                    }
                }
            }

            std::array<VECTOR2I, 2> comes = { aLinks[i].to[0], aLinks[i].from[0] }; ///< by end, where it gets on to the leg there from the other side

            if( last.first != NONE )
                comes[1] = meets[last.first].at;

            for( ; last.first != NONE; last = back[last.first][last.second] )
            {
                comes[0] = meets[last.first].at;
                rows[0] = int( meets[last.first].rows[1 - last.second] );

                if( meets[last.first].via )
                    aFound->junctions[i].insert( aFound->junctions[i].begin(), meets[last.first].at );
            }

            for( int end : { 0, 1 } )
            {
                if( rows[end] == NONE || i >= aFound->pins.size() )
                    continue;

                const LANE_ROW& row = laneRows[rows[end]];
                const VECTOR2I& pin = end ? aLinks[i].to[0] : aLinks[i].from[0];

                if( aFound->pins[i][end].Contains( row.leg->layer ) )
                    continue;

                const SHAPE_LINE_CHAIN lane( laneLine( *row.leg, LaneAside( got[rows[end]][net], row.count, pitch ) ) );

                // A road drawn for this net alone is gone to its end where that is close to the pin and to no other, and
                // there it changes to the layer of the pin, also where the road runs in a bus that goes on.  Any other is
                // left beside the pin
                SEG ends( lane.CPoint( 0 ), lane.CLastPoint() );

                if( const auto own = row.leg->parts.find( net ); own != row.leg->parts.end() && own->second )
                    ends = SEG( lane.NearestPoint( own->second->A ), lane.NearestPoint( own->second->B ) );

                const VECTOR2I tip = ( ends.A - comes[end] ).SquaredEuclideanNorm() > ( ends.B - comes[end] ).SquaredEuclideanNorm() ? ends.A : ends.B;
                const auto     drawn = row.road->Drawn();

                const bool goesOn = std::ranges::any_of( legs, [&]( size_t w )
                        { return int( w ) != rows[end] && roadOf( w ).Distance( tip ) <= reachOf( w ); } ) 
                                    || std::ranges::any_of( aLinks, [&]( const BUNDLE& o )
                        { return o.nets[0] == net && std::min( ( o.from[0] - tip ).SquaredEuclideanNorm(), ( o.to[0] - tip ).SquaredEuclideanNorm() )
                                                             < ( pin - tip ).SquaredEuclideanNorm(); } );

                if( std::vector<VECTOR2I>& junctions = aFound->junctions[i]; std::ranges::count( drawn, std::vector<int>{ net } ) && !goesOn
                                                                            && ( pin - tip ).EuclideanNorm() <= LOCAL_LINK )
                    junctions.insert( end ? junctions.end() : junctions.begin(), tip );
                else if( roadOf( rows[end] ).Distance( pin ) <= 2 * reachOf( rows[end] ) )
                    aFound->entries[i][end] = wholeLane( row.first + got[rows[end]][net], net );
            }
        }
    };

    if( !laneRows.empty() )
    {
        giveLanes();

        // Those with a lane go first and the short links fit in round them, or the lanes bend round the short links
        std::ranges::stable_partition( units, [&]( size_t aUnit ) { return !lanesOf[aUnit].empty(); } );

        for( size_t unit : units )
            lift( unit );

        settle( { units.begin(), units.end() } );

        for( size_t unit : units )
            settle( { unit } );
    }

    // What the whole plan costs, by the same prices a link pays when it looks for its way
    auto spent = [&]()
    {
        double total = 0;

        for( size_t i = 0; i < count; ++i )
        {
            if( !plans[i].found )
            {
                total += length[i] > 0 ? LOST_COST : 0;
                continue;
            }

            auto placeOn = [&]( int aEdge, int aLayer )
            {
                const std::vector<int>& list = order[size_t( aEdge ) * layers + aLayer];
                return int( std::find( list.begin(), list.end(), int( i ) ) - list.begin() );
            };

            for( size_t v = 0; v < plans[i].changes.size(); ++v )
            {
                const int e = plans[i].steps[plans[i].changeAt[v] - 1].edge;
                const int a = plans[i].changes[v].fromLayer, b = plans[i].changes[v].toLayer;

                if( viaThere( e, a, placeOn( e, a ), b, placeOn( e, b ), netOf( int( i ) ), int( i ) ) )
                    continue;

                total += VIA_COST;
            }

            const bool bound = !lanesOf[i].empty() && !offRoad[i].empty();
            VECTOR2D prev( aLinks[i].from[0] );
            int      cameBy = NONE;
            
            for( const TOPO_PLAN::STEP& s : plans[i].steps )
            {
                int beside = 0;

                if( bound && leavesRoad( i, size_t( s.edge ) * layers + s.layer )
                    && laneAt[size_t( s.edge ) * layers + s.layer][placeOn( s.edge, s.layer )] == SHUT )
                {
                    total += LANE_LEFT;
                }

                if( cameBy != NONE )
                {
                    const std::vector<int>& list = order[size_t( s.edge ) * layers + s.layer];
                    const std::vector<int>& before = order[size_t( cameBy ) * layers + s.layer];
                    const int here = int( std::find( list.begin(), list.end(), int( i ) ) - list.begin() );
                    const int there = int( std::find( before.begin(), before.end(), int( i ) ) - before.begin() );

                    for( int side : { -1, 1 } )
                    {
                        for( int k = here + side; k >= 0 && k < int( list.size() ) && beside < GROUP_FULL; k += side )
                        {
                            const int j = int( std::find( before.begin(), before.end(), list[k] ) - before.begin() );

                            if( j == int( before.size() ) || std::abs( j - there ) != std::abs( k - here ) )
                                break;

                            ++beside;
                        }
                    }
                }

                const VECTOR2D step = midOf( s.edge ) - prev;
                const PORT     in = cameBy == NONE ? PORT{ ends[i][0], NONE } : PORT{ NONE, cameBy };
                const int      inAt = cameBy == NONE ? 0 : placeOn( cameBy, s.layer );

                if( std::ranges::any_of( edgeTris[s.edge], [&]( int t )
                                         { return rides( t, s.layer, in, inAt, { NONE, s.edge }, placeOn( s.edge, s.layer ), netOf( int( i ) ), int( i ) ); } ) )
                {
                    total += OWN_COST * ( std::abs( step.x ) + std::abs( step.y ) );
                    prev = midOf( s.edge );
                    cameBy = s.edge;
                    continue;
                }

                total += ( std::abs( step.x ) + std::abs( step.y ) )
                         * ( 1 - ( 1 - ALONG_COST ) * beside / GROUP_FULL + ( crowded[s.edge] ? CROWD_COST : 0 ) );
                prev = midOf( s.edge );
                cameBy = s.edge;
            }
        }

        return total;
    };

    // A bus pays only once several links run in it, so no link moves to a better place alone.  Links that
    // run together are taken up together, planned as if the spot they shared were dear, and settled again
    // at the true prices.  The board keeps what makes it cheaper as a whole.
    std::mt19937         dice( REGROUP_SEED );
    double               total = spent(), now = 0;
    std::vector<STRETCH> taken; ///< the way the first of them took while the spot was dear
    across = false;

    // The board keeps a change only when that makes it cheaper as a whole
    auto keepsIf = [&]( const std::function<void()>& aChange )
    {
        auto was = std::make_tuple( order, laneAt, chords, widened, viaOn, plans, trail, strip, follow, busOf, aboard, laned, shutOut );

        std::fill( pushed.begin(), pushed.end(), 0 );
        aChange();
        now = spent();

        if( now < total )
        {
            total = now;
            return true;
        }

        std::tie( order, laneAt, chords, widened, viaOn, plans, trail, strip, follow, busOf, aboard, laned, shutOut ) = std::move( was );
        return false;
    };

    // Links that left their lanes may stand in the way of each other alone: they are taken up together, and each
    // looks for its lane again
    auto relane = [&]()
    {
        std::vector<size_t> strays;

        std::ranges::copy_if( units, std::back_inserter( strays ), [&]( size_t aUnit )
                              { return std::ranges::any_of( linksOf( aUnit ), [&]( size_t i ) { return !lanesOf[i].empty() && plans[i].found && !laned[i]; } ); } );

        const bool kept = !strays.empty() && keepsIf( [&]()
        {
            for( size_t unit : strays )
            {
                lift( unit );

                for( size_t i : linksOf( unit ) )
                    shutOut[i] = ON_ROAD;
            }

            settle( { strays.begin(), strays.end() } );
        } );

        return kept;
    };

    // Nobody goes round what could make way for less: each takes the way it would if the others let it through,
    // and those it went through look for another one
    bool yielded = true;
    std::map<int, std::vector<size_t>> trees; ///< per net of several links, its links

    for( size_t unit : units )
        trees[netOf( int( unit ) )].push_back( unit );

    std::erase_if( trees, []( const auto& aTree ) { return aTree.second.size() < 2; } );

    for( int round = 0; round < YIELD_ROUNDS && yielded; ++round )
    {
        yielded = relane();

        std::map<size_t, std::vector<size_t>> wanting; ///< per bus or link, those whose way goes through it

        for( size_t unit : units )
        {
            const bool kept = keepsIf( [&]()
            {
                crossed.clear();
                crossing = NEGOTIATE_COST;
                settle( { unit } );
                crossing = 0;

                const std::vector<size_t> asked( crossed.begin(), crossed.end() );

                for( size_t other : asked )
                    lift( other );

                settle( { asked.begin(), asked.end() } );
                settle( { unit } );

                for( size_t other : asked )
                    settle( { other } );
            } );

            yielded |= kept;

            for( size_t other : crossed )
                wanting[other].push_back( unit );
        }

        // The links of a net are one tree: planned one after another, the first goes down where that suits it alone
        // and the next needs vias of its own.  Each of them in turn goes first, with an eye to where the others
        // pass, and they branch off it
        for( const auto& [net, tree] : trees )
        {
            for( size_t first : tree )
            {
                const bool kept = keepsIf( [&]()
                {
                    for( size_t unit : tree )
                    {
                        if( unit == first )
                            continue;

                        for( const TOPO_PLAN::STEP& s : plans[unit].steps )
                            met[s.edge] = true;
                    }

                    for( size_t unit : tree )
                        lift( unit );

                    settle( { first } );
                    std::fill( met.begin(), met.end(), false );

                    for( size_t unit : tree )
                    {
                        if( unit != first )
                            settle( { unit } );
                    }

                    settle( { first } );
                } );

                yielded |= kept;
            }
        }

        // One in the way of several looks for another way only once they all have theirs: moving it for one of them
        // leaves the others going round
        std::vector<std::pair<int, size_t>> most;

        for( const auto& [blocker, those] : wanting )
        {
            if( those.size() > 1 )
                most.emplace_back( -int( those.size() ), blocker );
        }

        std::sort( most.begin(), most.end() );

        for( const auto& [many, blocker] : most )
        {
            const std::vector<size_t>& those = wanting[blocker];

            const bool kept = keepsIf( [&]()
            {
                lift( blocker );

                for( size_t unit : those )
                    lift( unit );

                settle( { those.begin(), those.end() } );
                settle( { blocker } );

                for( size_t unit : those )
                    settle( { unit } );
            } );

            yielded |= kept;
        }
    }

    // Where vias crowd, who was laid first decides who hops over whom, and no net can change that alone: all of
    // them are taken up and laid again in one order after another
    std::vector<VECTOR2D> untied;

    while( true )
    {
        std::vector<std::pair<VECTOR2D, int>> spots; ///< the vias of the plan, and whose they are

        for( size_t i : turn )
        {
            for( int at : plans[i].changeAt )
                spots.emplace_back( midOf( plans[i].steps[at - 1].edge ), netOf( int( i ) ) );
        }

        VECTOR2D middle;
        int      most = 0;

        for( const auto& [spot, owner] : spots )
        {
            if( std::ranges::any_of( untied, [&]( const VECTOR2D& u ) { return ( u - spot ).EuclideanNorm() < KNOT_REACH; } ) )
                continue;

            std::set<int> near;
            int           vias = 0;

            for( const auto& [other, net] : spots )
            {
                if( ( other - spot ).EuclideanNorm() < KNOT_REACH )
                {
                    near.insert( net );
                    ++vias;
                }
            }

            if( int( near.size() ) >= KNOT_NETS && vias > most )
            {
                middle = spot;
                most = vias;
            }
        }

        if( most == 0 )
            break;

        untied.push_back( middle );

        std::map<int, std::vector<size_t>> knot; ///< per net, what of it runs there: one that has no via may be what the others hop over

        for( size_t unit : units )
        {
            const auto& steps = plans[unit].steps;

            if( std::ranges::any_of( steps, [&]( const TOPO_PLAN::STEP& s ) { return ( midOf( s.edge ) - middle ).EuclideanNorm() < KNOT_REACH; } ) )
                knot[netOf( int( unit ) )].push_back( unit );
        }

        std::vector<int> order;

        for( const auto& [net, those] : knot )
            order.push_back( net );

        for( int go = 0; go < KNOT_ORDERS; ++go )
        {
            std::shuffle( order.begin(), order.end(), dice );

            keepsIf( [&]()
            {
                for( const auto& [net, those] : knot )
                {
                    for( size_t unit : those )
                        lift( unit );
                }

                // Again once all are down: those laid first did not know of the others
                for( int pass : { 0, 1 } )
                {
                    for( int net : order )
                    {
                        for( size_t unit : knot[net] )
                        {
                            if( pass == 0 || plans[unit].found )
                                settle( { unit } );
                        }
                    }
                }
            } );
        }
    }

    auto again = [&]( const std::vector<size_t>& aSet )
    {
        return keepsIf( [&]()
        {
        const std::vector<size_t> lifted = unitsOf( aSet );

        for( size_t unit : lifted )
            lift( unit );

        settle( { lifted.begin(), lifted.end() } );
        taken = trail[aSet.front()];
        std::fill( dear.begin(), dear.end(), false );
        berth[aSet.front()] = aLinks[aSet.front()].width[0];

        for( size_t unit : lifted )
            settle( { unit } );
        } );
    };

    // A road picks its side as a whole: each looks for ways round clear of the one it has and of those tried
    std::map<int, std::vector<size_t>> onWay;

    for( size_t i : turn )
    {
        if( corridor[i] != NONE )
            onWay[corridor[i]].push_back( i );
    }

    bool better = true;

    for( int round = 0; round < ROAD_ROUNDS && better; ++round )
    {
        better = false;

        for( const auto& [lead, road] : onWay )
        {
            if( road.size() < ROW_LINKS )
                continue;

            const size_t         first = road.front();
            const int            wide = int( road.size() ) * ( aLinks[first].width[0] + aClearance ) - aClearance;
            const double         reach = std::max( CORRIDOR_REACH, wide );
            std::vector<bool>    tried( edges.size(), false );
            std::vector<STRETCH> avoid = trail[first];

            for( int side = 0; side < ROAD_SIDES; ++side )
            {
                for( size_t e = 0; e < edges.size(); ++e )
                {
                    const VECTOR2I mid( midOf( int( e ) ) );

                    if( tried[e] || ( mid - aLinks[first].from[0] ).EuclideanNorm() < reach
                        || ( mid - aLinks[first].to[0] ).EuclideanNorm() < reach )
                        continue;

                    tried[e] = std::any_of( avoid.begin(), avoid.end(), [&]( const STRETCH& s ) { return s.seg.Distance( mid ) < reach; } );
                }

                dear = tried;
                berth[first] = wide;

                const bool   kept = again( road );

                avoid = taken;
                better |= kept;
            }
        }
    }

    for( int go = 0; go < std::min<int>( REGROUP_TRIES, REGROUP_TRIES_EACH * plans.size() ) && !turn.empty(); ++go )
    {
        const size_t seed = turn[dice() % turn.size()];

        if( length[seed] < LOCAL_LINK || plans[seed].steps.empty() )
            continue;

        const VECTOR2D shunAt = midOf( plans[seed].steps[dice() % plans[seed].steps.size()].edge );
        const double   shunReach = SHUN_MIN + dice() % ( SHUN_MAX - SHUN_MIN );

        // The links through that spot, those sharing most of the seed's way first
        std::set<int> seedEdges;

        for( const TOPO_PLAN::STEP& s : plans[seed].steps )
            seedEdges.insert( s.edge );

        std::vector<std::pair<int, size_t>> through;

        for( size_t i : turn )
        {
            int  share = 0;
            bool near = false;

            for( const TOPO_PLAN::STEP& s : plans[i].steps )
            {
                share -= int( seedEdges.count( s.edge ) );
                near |= ( midOf( s.edge ) - shunAt ).EuclideanNorm() < shunReach;
            }

            if( near && length[i] >= LOCAL_LINK )
                through.emplace_back( share, i );
        }

        std::stable_sort( through.begin(), through.end(), []( const auto& p, const auto& q ) { return p.first < q.first; } );
        through.resize( std::min<size_t>( through.size(), 1 + dice() % REGROUP_LINKS ) );

        std::vector<size_t> set;

        for( auto [share, i] : through )
            set.push_back( i );

        if( set.empty() )
            continue;

        for( size_t e = 0; e < edges.size(); ++e )
            dear[e] = ( midOf( int( e ) ) - shunAt ).EuclideanNorm() < shunReach;

        again( set );
    }

    relane();

    // Where each path crosses each edge: all pulled tight together, keeping their order and their room,
    // so paths going the same way lie side by side at track pitch
    std::map<std::pair<int, int>, double> at; ///< (path, edge) -> distance from the edge's first node
    std::set<std::pair<int, int>>         vias;

    for( size_t e = 0; e < edges.size(); ++e )
    {
        double length = VECTOR2D( nodes[edges[e].b].pos - nodes[edges[e].a].pos ).EuclideanNorm();

        for( int l = 0; l < layers; ++l )
        {
            const std::vector<int>& list = order[e * layers + l];

            for( size_t k = 0; k < list.size(); ++k )
            {
                if( !at.emplace( std::make_pair( list[k], int( e ) ), length * ( k + 0.5 ) / list.size() ).second )
                    vias.emplace( list[k], int( e ) );
            }
        }
    }

    auto widthOn = [&]( int aPath, int aEdge ) -> double
    {
        return vias.count( { aPath, aEdge } ) ? aVia : aLinks[aPath].width[0];
    };

    // The lane each path is in where it crosses an edge
    std::map<std::pair<int, int>, const LANE*> laneRides;

    for( size_t slot = 0; slot < order.size(); ++slot )
    {
        const int e = int( slot ) / layers;

        for( size_t k = 0; k < order[slot].size(); ++k )
        {
            const int i = order[slot][k];

            for( int lane : lanesOf[i] )
            {
                if( laneAt[slot][k] != SHUT && lanes[lane].layer == int( slot ) % layers && lanes[lane].crosses.count( e )
                    && lanes[lane].crosses.at( e ) == laneAt[slot][k] && laneRides.emplace( std::make_pair( i, e ), &lanes[lane] ).second )
                    at[{ i, e }] = laneAt[slot][k];
            }
        }
    }

    auto pointOn = [&]( int aPath, int aEdge )
    {
        VECTOR2D a( nodes[edges[aEdge].a].pos );

        return a + ( VECTOR2D( nodes[edges[aEdge].b].pos ) - a ).Resize( at[{ aPath, aEdge }] );
    };

    for( int sweep = 0; sweep < TIGHTEN_SWEEPS; ++sweep )
    {
        for( int i = 0; i < int( plans.size() ); ++i )
        {
            const std::vector<TOPO_PLAN::STEP>& steps = plans[i].steps;

            for( size_t j = 0; j < steps.size(); ++j )
            {
                const int        edge = steps[j].edge;
                const TOPO_EDGE& e = edges[edge];
                VECTOR2D         a( nodes[e.a].pos );
                VECTOR2D         dir = VECTOR2D( nodes[e.b].pos ) - a;
                const double     length = dir.EuclideanNorm();

                dir = dir.Resize( 1.0 );

                VECTOR2D prev = j == 0 ? VECTOR2D( aLinks[i].from[0] ) : pointOn( i, steps[j - 1].edge );
                VECTOR2D next = j + 1 == steps.size() ? VECTOR2D( aLinks[i].to[0] ) : pointOn( i, steps[j + 1].edge );
                VECTOR2D way = next - prev;
                double   turn = dir.x * way.y - dir.y * way.x;
                double   want = turn == 0 ? ( ( prev + next ) / 2 - a ).Dot( dir )
                                          : ( ( prev - a ).x * way.y - ( prev - a ).y * way.x ) / turn;

                // A pad takes room only on the layers it is on
                auto reach = [&]( int aNode, int aLayer )
                {
                    if( nodes[aNode].layers.any() && !nodes[aNode].layers.Contains( aMesh.LayerId( aLayer ) ) )
                        return -aClearance / 2.0;

                    return nodes[aNode].Reach( dir, aMesh.LayerId( aLayer ) );
                };

                // Nothing is in the way of a lane at a free point or at a pad of another layer, it may pass right by
                auto passes = [&]( int aNode, int aLayer )
                {
                    const auto& node = nodes[aNode];

                    return node.open || ( node.layers.any() && !node.layers.Contains( aMesh.LayerId( aLayer ) ) );
                };

                const auto   ride = laneRides.find( { i, edge } );
                const double width = widthOn( i, edge );

                // Nor is a pad that its lane keeps clear of
                auto clears = [&]( int aNode, int aLayer )
                {
                    return ride != laneRides.end()
                           && ( passes( aNode, aLayer ) || ride->second->Clears( edge, nodes[aNode], aClearance + width / 2 ) );
                };

                double       lo = 0;
                double       hi = length;

                for( int l = 0; l < layers; ++l )
                {
                    const std::vector<int>& list = order[size_t( edge ) * layers + l];
                    auto                    it = std::find( list.begin(), list.end(), i );

                    if( it == list.end() )
                        continue;

                    // A bus over a free point is wider than the edge: its links share what there is, in order
                    double need = reach( e.a, l ) + reach( e.b, l ) + aClearance;

                    for( size_t k = 0; k < list.size(); ++k )
                    {
                        if( k == 0 || netOf( list[k] ) != netOf( list[k - 1] ) )
                            need += widthOn( list[k], edge ) + aClearance;
                    }

                    const double part = std::min( 1.0, length / need );

                    if( !clears( e.a, l ) )
                        lo = std::max( lo, part * ( reach( e.a, l ) + aClearance + width / 2 ) );

                    if( !clears( e.b, l ) )
                        hi = std::min( hi, length - part * ( reach( e.b, l ) + aClearance + width / 2 ) );

                    auto apart = [&]( int aOther )
                    {
                        return part * ( ( width + widthOn( aOther, edge ) ) / 2 + aClearance );
                    };

                    // In its lane it leaves those beside it that are in none the room they take, wherever they are now
                    if( ride != laneRides.end() )
                    {
                        want = ride->second->crosses.at( edge );

                        for( int way : { -1, 1 } )
                        {
                            double room = width / 2;
                            int    last = netOf( i );
                            int    k = int( it - list.begin() ) + way;

                            for( ; k >= 0 && k < int( list.size() ); k += way )
                            {
                                if( netOf( list[k] ) == last )
                                    continue;

                                last = netOf( list[k] );
                                room += aClearance + widthOn( list[k], edge );

                                if( laneRides.count( { list[k], edge } ) )
                                    break;
                            }

                            const bool pad = k < 0 || k == int( list.size() );

                            const int  end = way < 0 ? e.a : e.b;

                            // With others between them the pad still asks for their room
                            if( pad && ( last == netOf( i ) ? clears( end, l ) : passes( end, l ) ) )
                                continue;

                            const double from = pad ? ( way < 0 ? part * ( reach( e.a, l ) + aClearance ) : length - part * ( reach( e.b, l ) + aClearance ) )
                                                    : at[{ list[k], edge }];

                            if( way < 0 )
                                lo = std::max( lo, from + part * ( pad ? room : room - widthOn( list[k], edge ) / 2 ) );
                            else
                                hi = std::min( hi, from - part * ( pad ? room : room - widthOn( list[k], edge ) / 2 ) );
                        }

                        continue;
                    }

                    // Links of its own net may lie on it, but the next one behind them keeps its place
                    for( auto low = it; low != list.begin(); )
                    {
                        --low;
                        const bool own = netOf( *low ) == netOf( i );
                        lo = std::max( lo, at[{ *low, edge }] + ( own ? 0 : apart( *low ) ) );

                        if( !own )
                            break;
                    }

                    for( auto high = it + 1; high != list.end(); ++high )
                    {
                        const bool own = netOf( *high ) == netOf( i );
                        hi = std::min( hi, at[{ *high, edge }] - ( own ? 0 : apart( *high ) ) );

                        if( !own )
                            break;
                    }
                }

                at[{ i, edge }] = lo <= hi ? std::clamp( want, lo, hi ) : ( lo + hi ) / 2;
            }
        }
    }

    // A stretch of one point either side: the lane goes through there
    for( int i = 0; i < int( plans.size() ); ++i )
    {
        for( TOPO_PLAN::STEP& s : plans[i].steps )
        {
            s.slotLo = int( at[{ i, s.edge }] ) - 1;
            s.slotHi = s.slotLo + 2;

            const auto ride = laneRides.find( { i, s.edge } );

            if( ride != laneRides.end() && std::abs( ride->second->crosses.at( s.edge ) - at[{ i, s.edge }] ) < 1 )
                s.lane = ride->second->pieces.at( s.edge );
        }
    }

    return plans;
}
