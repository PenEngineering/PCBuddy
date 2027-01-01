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

#include <pcbuddy/pcb/topo/draw_plan.h>
#include <pcbuddy/pcb/topo/roads.h>

#include <pcbuddy/pcb/topo/topo_mesh.h>

#include <delaunator.hpp>
#include <geometry/seg.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <limits>
#include <map>
#include <numeric>
#include <optional>
#include <queue>
#include <set>
#include <tuple>

// Windows headers define these as empty macros
#undef near
#undef far

namespace
{
constexpr int    NONE = -1;
constexpr double HUGE_COST = 1e18;
constexpr double SAME_LINE = 1000;        ///< lines closer than this are one, in nm
constexpr double CORNER_COST = 500000;    ///< a 45 degree corner counts as this much track, in nm
constexpr double SQUARE_COST = 3000000;   ///< a square corner, in nm
constexpr double ROOM_COST = 20;          ///< per nm of room missing beside a planned lane
constexpr double PAD_COST = 200;          ///< per nm of clearance missing at a pad or via
constexpr double LANE_COST = 40;          ///< per nm of clearance missing at a drawn lane
constexpr double BREACH_COST = 3000000;   ///< for each place where a clearance is missing, in nm
constexpr double CROSS_COST = 1e9;        ///< for each lane crossed, in nm: more than any way round it
constexpr int    STRAIGHT_OFF = 10;        ///< rounding of the ends of a line, in nm
constexpr double SLACK = 100;             ///< rounding of a length, in nm
constexpr double BESIDE_GAIN = 0.01;       ///< share of the track saved where it runs right beside its neighbour: picks among ways as short, pays for none longer
constexpr double BESIDE_REACH = 1.2;      ///< how far off, in pitches, still counts as right beside
constexpr int    SIDE_STEPS = 3;          ///< triangles a line may stray from the planned ones, and come back
constexpr int    FAN_STEPS = 16;          ///< triangles round a pin it may leave by
constexpr int    CELL = 1000000;          ///< of the obstacle grid, in nm
constexpr int    ROUNDS = 4;              ///< drawings of every lane: the first beside the plan, the rest beside each other
constexpr double SPREAD_STEP = 200000;    ///< the most a via moves at a time, in nm
constexpr int    SPREAD_ROUNDS = 60;       ///< moves of the vias at most
constexpr int PULL_ROUNDS = 60; ///< moves of the vias to where the lanes pull and press them
constexpr int    TAUT_SWEEPS = 30;        ///< looks at every crossing while the lanes are pulled taut
constexpr double BULGE = 0.01;            ///< how far a way back along an edge keeps off it, as a share of its length

const double      HALF = std::sqrt( 0.5 );
const VECTOR2D    HEADINGS[8] = { { 1, 0 },  { HALF, HALF },   { 0, 1 },  { -HALF, HALF },
                                  { -1, 0 }, { -HALF, -HALF }, { 0, -1 }, { HALF, -HALF } };


/// Whether a piece of a lane runs at a multiple of 45 degrees, as the drawn lines do
bool isStraight( const SEG& aPiece )
{
    const VECTOR2I way = aPiece.B - aPiece.A;
    const int      x = std::abs( way.x ), y = std::abs( way.y );

    return std::min( { x, y, std::abs( x - y ) } ) <= STRAIGHT_OFF && std::max( x, y ) > STRAIGHT_OFF;
}


/// The point of a piece's line nearest to another
VECTOR2D onLine( const SEG& aPiece, const VECTOR2I& aAt )
{
    const VECTOR2D way( aPiece.B - aPiece.A );
    return VECTOR2D( aPiece.A ) + way * ( way.Dot( VECTOR2D( aAt - aPiece.A ) ) / way.SquaredEuclideanNorm() );
}


/// A line at a multiple of 45 degrees: the points whose product with the heading's normal is .at
struct LINE
{
    int    dir; ///< 0 to 3
    double at;
};


VECTOR2D normal( int aDir )
{
    return { -HEADINGS[aDir].y, HEADINGS[aDir].x };
}


double cross( const VECTOR2D& aA, const VECTOR2D& aB )
{
    return aA.x * aB.y - aA.y * aB.x;
}


double toSegment( const VECTOR2D& aAt, const VECTOR2D& aFrom, const VECTOR2D& aTo )
{
    const VECTOR2D d = aTo - aFrom;
    const double   q = d.Dot( d );
    const double   t = q == 0 ? 0 : std::clamp( ( aAt - aFrom ).Dot( d ) / q, 0.0, 1.0 );

    return ( aAt - aFrom - d * t ).EuclideanNorm();
}


bool cut( const VECTOR2D& aA, const VECTOR2D& aB, const VECTOR2D& aC, const VECTOR2D& aD )
{
    return cross( aB - aA, aC - aA ) * cross( aB - aA, aD - aA ) < 0 && cross( aD - aC, aA - aC ) * cross( aD - aC, aB - aC ) < 0;
}


double apart( const VECTOR2D& aA, const VECTOR2D& aB, const VECTOR2D& aC, const VECTOR2D& aD )
{
    if( cut( aA, aB, aC, aD ) )
        return 0;

    return std::min( { toSegment( aA, aC, aD ), toSegment( aB, aC, aD ), toSegment( aC, aA, aB ), toSegment( aD, aA, aB ) } );
}


/// Distance from a segment to a box, 0 when they touch
double toBox( const VECTOR2D& aA, const VECTOR2D& aB, const VECTOR2D& aCentre, const VECTOR2D& aHalf )
{
    auto point = [&]( const VECTOR2D& aAt )
    {
        return std::hypot( std::max( 0.0, std::abs( aAt.x - aCentre.x ) - aHalf.x ),
                           std::max( 0.0, std::abs( aAt.y - aCentre.y ) - aHalf.y ) );
    };

    double best = std::min( point( aA ), point( aB ) );

    if( aHalf.x == 0 && aHalf.y == 0 )
        return toSegment( aCentre, aA, aB );

    const VECTOR2D corners[4] = { aCentre + VECTOR2D( -aHalf.x, -aHalf.y ), aCentre + VECTOR2D( aHalf.x, -aHalf.y ),
                                  aCentre + VECTOR2D( aHalf.x, aHalf.y ), aCentre + VECTOR2D( -aHalf.x, aHalf.y ) };

    for( int i = 0; i < 4 && best > 0; ++i )
        best = std::min( best, apart( aA, aB, corners[i], corners[( i + 1 ) % 4] ) );

    return best;
}


/// The things on one layer, by the cells they touch
class GRID
{
public:
    void Add( int aItem, const VECTOR2D& aA, const VECTOR2D& aB, double aReach )
    {
        visit( aA, aB, aReach, [&]( std::vector<int>& aCell ) { aCell.push_back( aItem ); } );
    }

    void Remove( int aItem, const VECTOR2D& aA, const VECTOR2D& aB, double aReach )
    {
        visit( aA, aB, aReach, [&]( std::vector<int>& aCell ) { std::erase( aCell, aItem ); } );
    }

    template <typename F>
    void Near( const VECTOR2D& aA, const VECTOR2D& aB, F aEach )
    {
        ++m_turn;

        visit( aA, aB, 0,
               [&]( std::vector<int>& aCell )
               {
                   for( int item : aCell )
                   {
                       if( size_t( item ) >= m_seen.size() )
                           m_seen.resize( item + 1, 0 );

                       if( m_seen[item] == m_turn )
                           continue;

                       m_seen[item] = m_turn;
                       aEach( item );
                   }
               } );
    }

private:
    template <typename F>
    void visit( const VECTOR2D& aA, const VECTOR2D& aB, double aReach, F aEach )
    {
        const int x0 = std::floor( ( std::min( aA.x, aB.x ) - aReach ) / CELL ), x1 = std::floor( ( std::max( aA.x, aB.x ) + aReach ) / CELL );
        const int y0 = std::floor( ( std::min( aA.y, aB.y ) - aReach ) / CELL ), y1 = std::floor( ( std::max( aA.y, aB.y ) + aReach ) / CELL );

        for( int y = y0; y <= y1; ++y )
        {
            for( int x = x0; x <= x1; ++x )
                aEach( m_cells[{ x, y }] );
        }
    }

    std::map<std::pair<int, int>, std::vector<int>> m_cells;
    std::vector<unsigned>                           m_seen;
    unsigned                                        m_turn = 0;
};


struct BODY
{
    VECTOR2D pos;
    VECTOR2D half;
    double   round; ///< radius of its corners
    int      net;
    bool     post = false; ///< where a road turns: lanes go round it, and may touch it
    bool     tee = false;  ///< a branch of a track: what is of its net may touch it

    double Reach( const VECTOR2D& aDir ) const { return BoxReach( half, round, aDir ); }

    /// Distance from its side to a segment
    double From( const VECTOR2D& aA, const VECTOR2D& aB ) const { return toBox( aA, aB, pos, half - VECTOR2D( round, round ) ) - round; }
};


/// Room for a track at a multiple of 45 degrees between two bodies, below 0 where they overlap
double Gap( const BODY& aA, const BODY& aB )
{
    double gap = -HUGE_COST;

    for( int d = 0; d < 4; ++d )
    {
        const VECTOR2D n = normal( d );
        gap = std::max( gap, std::abs( n.Dot( aB.pos - aA.pos ) ) - aA.Reach( n ) - aB.Reach( n ) );
    }

    return gap;
}


struct TRIANGLE
{
    std::array<int, 3> corner; ///< all wound the same way round
    std::array<int, 3> edge;   ///< from corner i to the next
    std::array<int, 3> beyond; ///< the triangle across that edge, or NONE
};


/// What one planned link does on one layer, from a pin or via to the next
struct LEG
{
    size_t                link;
    int                   layer;
    int                   net;
    double                width;
    std::vector<VECTOR2I> way; ///< as planned
    std::set<size_t>      lanes;              ///< the pieces of the way, by their first point, that are lanes: they stay where they are
    int                   ends[2] = { NONE, NONE };
    std::vector<int>      gates;              ///< the edges of the layer's map it crosses, in order
    std::vector<size_t>   pieces;             ///< the piece of the way that crosses each
    std::vector<double>   rooms[2];           ///< at each, what it keeps from the edge's two ends for the lanes between
    std::set<int>         beside;             ///< the legs next to it at one of them
    std::vector<VECTOR2D> drawn;
};


/// One layer: what lies on it, and how the legs run between
struct LAYER_MAP
{
    std::vector<BODY>                         bodies;
    std::map<std::pair<int, int>, int>        at;
    std::vector<TRIANGLE>                     triangles;
    std::vector<std::pair<int, int>>          edges;
    std::vector<std::array<int, 2>>           sides; ///< the triangles of each edge
    std::vector<std::vector<std::pair<double, int>>> order; ///< the legs crossing each edge, from its first end
    std::vector<double>                       loose; ///< at each edge, what its lanes keep from each other past the clearance
    GRID                                      obstacles;
    GRID                                      lanes;
    std::vector<std::pair<int, std::pair<VECTOR2D, VECTOR2D>>> pieces; ///< the drawn pieces, with their leg
    std::vector<std::vector<int>>             piecesOf;

    void add( const VECTOR2I& aPos, const VECTOR2D& aHalf, double aRound, int aNet, bool aPost = false, bool aTee = false )
    {
        auto [it, added] = at.emplace( std::make_pair( aPos.x, aPos.y ), int( bodies.size() ) );

        if( added )
        {
            bodies.push_back( { VECTOR2D( aPos ), aHalf, aRound, aNet, aPost, aTee } );
            return;
        }

        BODY& body = bodies[it->second];

        body.round = body.half == VECTOR2D( 0, 0 ) ? aRound : std::min( body.round, aRound );
        body.half = { std::max( body.half.x, aHalf.x ), std::max( body.half.y, aHalf.y ) };
        body.net = aNet;
        body.post = aPost;
        body.tee &= aTee;
    }

    void triangulate()
    {
        std::vector<double> coords;

        for( const BODY& b : bodies )
        {
            coords.push_back( b.pos.x );
            coords.push_back( b.pos.y );
        }

        delaunator::Delaunator              d( coords );
        std::map<std::pair<int, int>, int>  known;

        for( size_t t = 0; t + 2 < d.triangles.size(); t += 3 )
        {
            TRIANGLE tri{ { int( d.triangles[t] ), int( d.triangles[t + 1] ), int( d.triangles[t + 2] ) }, {}, {} };

            if( cross( bodies[tri.corner[1]].pos - bodies[tri.corner[0]].pos, bodies[tri.corner[2]].pos - bodies[tri.corner[0]].pos ) < 0 )
                std::swap( tri.corner[1], tri.corner[2] );

            for( int i = 0; i < 3; ++i )
            {
                const std::pair<int, int> key = std::minmax( tri.corner[i], tri.corner[( i + 1 ) % 3] );
                auto [it, added] = known.emplace( key, int( edges.size() ) );

                if( added )
                {
                    edges.push_back( key );
                    sides.push_back( { NONE, NONE } );
                }

                tri.edge[i] = it->second;
                sides[it->second][sides[it->second][0] != NONE] = int( triangles.size() );
            }

            triangles.push_back( tri );
        }

        for( size_t t = 0; t < triangles.size(); ++t )
        {
            for( int i = 0; i < 3; ++i )
            {
                const std::array<int, 2>& two = sides[triangles[t].edge[i]];
                triangles[t].beyond[i] = two[0] == int( t ) ? two[1] : two[0];
            }
        }

        for( size_t i = 0; i < bodies.size(); ++i )
            obstacles.Add( int( i ), bodies[i].pos - bodies[i].half, bodies[i].pos + bodies[i].half, CELL );

        order.resize( edges.size() );
    }

    bool touches( int aEdge, int aNode ) const { return edges[aEdge].first == aNode || edges[aEdge].second == aNode; }

    /// The triangle two edges share, or NONE
    int between( int aOne, int aOther ) const
    {
        for( int t : sides[aOne] )
        {
            if( t != NONE && ( sides[aOther][0] == t || sides[aOther][1] == t ) )
                return t;
        }

        return NONE;
    }

    /// The triangle an edge makes with a node, or NONE
    int with( int aEdge, int aNode ) const
    {
        for( int t : sides[aEdge] )
        {
            if( t != NONE && std::ranges::count( triangles[t].corner, aNode ) )
                return t;
        }

        return NONE;
    }
};


/// Where a way crosses an edge
struct GATE
{
    int    edge;
    double along; ///< from the edge's first end
    size_t piece; ///< of the way
};


/// The edges a planned way crosses, with nothing in it that can be pulled straight.  Of the crossings of one
/// edge that a weaving way comes down to, it is the one nearest the edge's first end: ways that weave side by
/// side in opposite directions then stay in order.
std::vector<GATE> gatesOf( const LAYER_MAP& aMap, const LEG& aLeg )
{
    std::vector<GATE>                  out;
    std::vector<std::map<int, double>> pulled( 1 ); ///< by place in out: the crossings pulled straight there

    for( size_t i = 0; i + 1 < aLeg.way.size(); ++i )
    {
        const VECTOR2D p( aLeg.way[i] ), q( aLeg.way[i + 1] );

        std::vector<std::pair<double, std::pair<int, double>>> hits;

        if( p == q )
            continue;

        for( size_t e = 0; e < aMap.edges.size(); ++e )
        {
            const VECTOR2D a = aMap.bodies[aMap.edges[e].first].pos, b = aMap.bodies[aMap.edges[e].second].pos;

            if( std::max( a.x, b.x ) < std::min( p.x, q.x ) || std::min( a.x, b.x ) > std::max( p.x, q.x )
                || std::max( a.y, b.y ) < std::min( p.y, q.y ) || std::min( a.y, b.y ) > std::max( p.y, q.y ) )
                continue;

            // A point on a line counts to one side of it, so that a way through the point crosses once
            const double sp = cross( b - a, p - a ), sq = cross( b - a, q - a );

            if( ( sp >= 0 ) == ( sq >= 0 ) || ( cross( q - p, a - p ) >= 0 ) == ( cross( q - p, b - p ) >= 0 ) )
                continue;

            const VECTOR2D at = p + ( q - p ) * ( sp / ( sp - sq ) );

            hits.push_back( { sp / ( sp - sq ), { int( e ), ( at - a ).EuclideanNorm() } } );
        }

        std::sort( hits.begin(), hits.end() );

        for( const auto& [t, hit] : hits )
        {
            if( !out.empty() && out.back().edge == hit.first )
            {
                pulled.resize( out.size() );
                pulled.back().emplace( out.back().edge, out.back().along );
                out.pop_back();
                continue;
            }

            pulled.resize( out.size() + 1 );
            out.push_back( { hit.first, hit.second, i } );

            if( const auto same = pulled.back().find( hit.first ); same != pulled.back().end() )
                out.back().along = std::min( hit.second, same->second );

            pulled.emplace_back();
        }
    }

    while( !out.empty() && aMap.touches( out.front().edge, aLeg.ends[0] ) )
        out.erase( out.begin() );

    while( !out.empty() && aMap.touches( out.back().edge, aLeg.ends[1] ) )
        out.pop_back();

    return out;
}


/// One triangle a leg may pass through.  They form a tree along the planned ones, so a line that comes back
/// to a triangle on the other side of a pad is in another one of these.
struct ROOM
{
    int                   triangle;
    std::array<int, 3>    beyond = { NONE, NONE, NONE };
    std::array<double, 3> keep = { 0, 0, 0 }; ///< from its corners, for the lanes planned between
    std::vector<int>      lines;              ///< those that cross it
    std::vector<size_t>   lanes;              ///< the pieces of the way in it that are lanes
    std::vector<char>     clean;              ///< of each line: 0 not looked at, 1 nothing near it, 2 something is
    bool                  start = false;
    bool                  finish = false;
};


class DRAWER
{
public:
    DRAWER( LAYER_MAP& aMap, std::vector<LEG>& aLegs, double aClearance, double aPitch ) :
            m_map( aMap ),
            m_legs( aLegs ),
            m_clearance( aClearance ),
            m_pitch( aPitch )
    {}

    /// Draws a leg beside the plan, and beside the lanes drawn so far when aBeside is set
    bool Draw( int aLeg, bool aBeside );

    /// The most room the drawn leg lacks
    double Missing( int aLeg );

private:
    struct STATE
    {
        double g;
        int    room;
        int    line; ///< index into its room's lines
        int    heading;
        double s; ///< along the heading
        int    from;
    };

    bool   rooms();
    void   candidates( bool aBeside );
    double cost( ROOM& aRoom, const VECTOR2D& aFrom, const VECTOR2D& aTo, int aDir, bool& aAlone );
    bool   chord( const ROOM& aRoom, const LINE& aLine, int aHeading, double& aIn, double& aOut, int& aExit ) const;

    LAYER_MAP&        m_map;
    std::vector<LEG>& m_legs;
    double            m_clearance;
    double            m_pitch; ///< between lanes where there is room
    int               m_leg = NONE;
    bool              m_beside = false;
    std::vector<ROOM> m_rooms;
    std::vector<LINE> m_lines;
};


bool DRAWER::rooms()
{
    const LEG& leg = m_legs[m_leg];
    m_rooms.clear();

    std::vector<int> along;

    if( leg.gates.empty() )
    {
        for( size_t t = 0; t < m_map.triangles.size() && along.empty(); ++t )
        {
            const auto& c = m_map.triangles[t].corner;

            if( std::ranges::count( c, leg.ends[0] ) && std::ranges::count( c, leg.ends[1] ) )
                along.push_back( int( t ) );
        }

        if( along.empty() )
            return false;
    }
    else
    {
        along.push_back( m_map.with( leg.gates.front(), leg.ends[0] ) );

        for( size_t i = 0; i + 1 < leg.gates.size(); ++i )
            along.push_back( m_map.between( leg.gates[i], leg.gates[i + 1] ) );

        along.push_back( m_map.with( leg.gates.back(), leg.ends[1] ) );
    }

    if( std::ranges::count( along, NONE ) )
        return false;

    for( size_t i = 0; i < along.size(); ++i )
    {
        ROOM            room{ along[i] };
        const TRIANGLE& tri = m_map.triangles[along[i]];

        for( int k = 0; k < 3; ++k )
        {
            double keep = HUGE_COST;

            for( size_t g : { i - 1, i } )
            {
                if( g >= leg.gates.size() )
                    continue;

                if( tri.edge[k] == leg.gates[g] )
                    room.beyond[k] = int( g < i ? i - 1 : i + 1 );

                if( m_map.edges[leg.gates[g]].first == tri.corner[k] )
                    keep = std::min( keep, leg.rooms[0][g] );
                else if( m_map.edges[leg.gates[g]].second == tri.corner[k] )
                    keep = std::min( keep, leg.rooms[1][g] );
            }

            room.keep[k] = keep == HUGE_COST ? 0 : keep;
        }

        const size_t from = i == 0 ? 0 : leg.pieces[i - 1], to = i < leg.gates.size() ? leg.pieces[i] : leg.way.size();
        room.lanes.assign( leg.lanes.lower_bound( from ), leg.lanes.upper_bound( to ) );
        room.start = i == 0;
        room.finish = i + 1 == along.size();
        m_rooms.push_back( room );
    }

    // The triangles beside them, and those round the two pins
    struct BRANCH
    {
        int room;
        int depth;
        int fan[2];
    };

    std::vector<BRANCH> open;

    for( size_t i = 0; i < along.size(); ++i )
        open.push_back( { int( i ), 0, { i == 0 ? 0 : FAN_STEPS, i + 1 == along.size() ? 0 : FAN_STEPS } } );

    while( !open.empty() )
    {
        const BRANCH now = open.back();
        open.pop_back();

        for( int k = 0; k < 3; ++k )
        {
            const int triangle = m_rooms[now.room].triangle;
            const int next = m_map.triangles[triangle].beyond[k];
            const int edge = m_map.triangles[triangle].edge[k];

            if( m_rooms[now.room].beyond[k] != NONE || next == NONE )
                continue;

            BRANCH then{ int( m_rooms.size() ), now.depth + 1, { FAN_STEPS, FAN_STEPS } };
            bool   fan = false;

            for( int end : { 0, 1 } )
            {
                if( now.fan[end] < FAN_STEPS && m_map.touches( edge, leg.ends[end] ) )
                {
                    then.fan[end] = now.fan[end] + 1;
                    fan = true;
                }
            }

            if( fan )
                then.depth = now.depth;

            if( then.depth > SIDE_STEPS )
                continue;

            ROOM            room{ next };
            room.lanes = m_rooms[now.room].lanes;
            const TRIANGLE& tri = m_map.triangles[next];

            for( int j = 0; j < 3; ++j )
            {
                if( tri.edge[j] == edge )
                    room.beyond[j] = now.room;

                for( int i = 0; i < 3; ++i )
                {
                    if( m_map.triangles[triangle].corner[i] == tri.corner[j] )
                        room.keep[j] = m_rooms[now.room].keep[i];
                }
            }

            room.start = then.fan[0] < FAN_STEPS;
            room.finish = then.fan[1] < FAN_STEPS;
            m_rooms[now.room].beyond[k] = then.room;
            m_rooms.push_back( room );
            open.push_back( then );
        }
    }

    return true;
}


/// The lines a shortest way can run on: through its ends, and as near to each pad beside it as the lanes
/// between allow; beside a drawn neighbour too
void DRAWER::candidates( bool aBeside )
{
    const LEG& leg = m_legs[m_leg];
    m_lines.clear();

    auto add = [&]( int aDir, double aAt )
    {
        for( const LINE& l : m_lines )
        {
            if( l.dir == aDir && std::abs( l.at - aAt ) < SAME_LINE )
                return;
        }

        m_lines.push_back( { aDir, aAt } );
    };

    for( int end : leg.ends )
    {
        for( int d = 0; d < 4; ++d )
            add( d, normal( d ).Dot( m_map.bodies[end].pos ) );
    }

    for( size_t g = 0; g < leg.gates.size(); ++g )
    {
        const auto& [a, b] = m_map.edges[leg.gates[g]];

        for( int d = 0; d < 4; ++d )
        {
            const VECTOR2D n = normal( d );
            const double   way = n.Dot( m_map.bodies[b].pos - m_map.bodies[a].pos );

            for( int side : { 0, 1 } )
            {
                const BODY&  body = m_map.bodies[side ? b : a];
                const double reach = body.Reach( n ) + leg.rooms[side][g] + SLACK;

                add( d, n.Dot( body.pos ) + std::copysign( reach, side ? -way : way ) );
            }
        }
    }

    for( size_t piece : leg.lanes )
    {
        const VECTOR2D a( leg.way[piece] ), way = VECTOR2D( leg.way[piece + 1] ) - a;

        for( int d = 0; d < 4; ++d )
        {
            if( std::abs( normal( d ).Dot( way ) ) <= STRAIGHT_OFF )
                add( d, normal( d ).Dot( a ) );
        }
    }

    if( aBeside )
    {
        for( int other : leg.beside )
        {
            const double near = ( leg.width + m_legs[other].width ) / 2 + m_clearance + SLACK;

            for( int p : m_map.piecesOf[other] )
            {
                const VECTOR2D a = m_map.pieces[p].second.first;
                const VECTOR2D way = m_map.pieces[p].second.second - a;

                for( int d = 0; d < 4; ++d )
                {
                    if( std::abs( normal( d ).Dot( way ) ) > SAME_LINE )
                        continue;

                    for( double off : { near, std::max( near, m_pitch ) } )
                    {
                        add( d, normal( d ).Dot( a ) + off );
                        add( d, normal( d ).Dot( a ) - off );
                    }
                }
            }
        }
    }

    for( ROOM& room : m_rooms )
    {
        const auto& c = m_map.triangles[room.triangle].corner;

        for( size_t l = 0; l < m_lines.size(); ++l )
        {
            const VECTOR2D n = normal( m_lines[l].dir );
            double         lo = HUGE_COST, hi = -HUGE_COST;

            for( int corner : c )
            {
                lo = std::min( lo, n.Dot( m_map.bodies[corner].pos ) );
                hi = std::max( hi, n.Dot( m_map.bodies[corner].pos ) );
            }

            if( m_lines[l].at >= lo - 1 && m_lines[l].at <= hi + 1 )
                room.lines.push_back( int( l ) );
        }

        room.clean.assign( room.lines.size(), 0 );
    }
}


/// The part of a line inside a triangle, as lengths along the heading
bool DRAWER::chord( const ROOM& aRoom, const LINE& aLine, int aHeading, double& aIn, double& aOut, int& aExit ) const
{
    const TRIANGLE& tri = m_map.triangles[aRoom.triangle];
    const VECTOR2D  u = HEADINGS[aHeading];
    const VECTOR2D  base = normal( aLine.dir ) * aLine.at;

    aIn = -HUGE_COST;
    aOut = HUGE_COST;
    aExit = NONE;

    for( int i = 0; i < 3; ++i )
    {
        const VECTOR2D a = m_map.bodies[tri.corner[i]].pos;
        const VECTOR2D side = ( m_map.bodies[tri.corner[( i + 1 ) % 3]].pos - a ).Resize( 1.0 );
        const VECTOR2D out( side.y, -side.x );
        const double   speed = u.Dot( out );
        const double   off = ( a - base ).Dot( out );

        if( std::abs( speed ) < 1e-9 )
        {
            if( off < -1 )
                return false;

            continue;
        }

        if( speed > 0 && off / speed < aOut )
        {
            aOut = off / speed;
            aExit = i;
        }
        else if( speed < 0 )
        {
            aIn = std::max( aIn, off / speed );
        }
    }

    return aOut > aIn;
}


/// What a piece of line costs.  aAlone is cleared when anything lies near it.
double DRAWER::cost( ROOM& aRoom, const VECTOR2D& aFrom, const VECTOR2D& aTo, int aDir, bool& aAlone )
{
    const LEG&      leg = m_legs[m_leg];
    const TRIANGLE& tri = m_map.triangles[aRoom.triangle];
    double          total = ( aTo - aFrom ).EuclideanNorm();
    const double    length = total;

    for( int i = 0; i < 3; ++i )
    {
        const BODY& body = m_map.bodies[tri.corner[i]];

        if( aRoom.keep[i] <= 0 )
            continue;

        const double lacks = aRoom.keep[i] - body.From( aFrom, aTo );

        if( lacks > 0 )
        {
            total += ROOM_COST * lacks;
            aAlone = false;
        }
    }

    // Beside its own lane it is as wrong as in the room of others
    for( size_t piece : aRoom.lanes )
    {
        const VECTOR2D from( leg.way[piece] ), way = VECTOR2D( leg.way[piece + 1] ) - from;
        const VECTOR2D u = VECTOR2D( way ).Resize( 1.0 );
        const double   a = u.Dot( aFrom - from ), b = u.Dot( aTo - from );
        const double   lo = std::max( 0.0, std::min( a, b ) ), hi = std::min( way.EuclideanNorm(), std::max( a, b ) );

        if( hi - lo <= SAME_LINE )
            continue;

        double off = 0;

        for( double t : { lo, hi } )
            off = std::max( off, std::abs( cross( u, aFrom + ( aTo - aFrom ) * ( ( t - a ) / ( b - a ) ) - from ) ) );

        if( off > SLACK )
        {
            total += ROOM_COST * off;
            aAlone = false;
        }
    }

    m_map.obstacles.Near( aFrom, aTo,
                          [&]( int aBody )
                          {
                              const BODY&  body = m_map.bodies[aBody];
                              const double need = leg.width / 2 + ( body.post ? 0 : m_clearance );

                              if( body.net == leg.net && body.net > 0 )
                                  return;

                              const double lacks = need - body.From( aFrom, aTo );

                              if( lacks > 0 )
                              {
                                  total += PAD_COST * lacks + BREACH_COST;
                                  aAlone = false;
                              }
                          } );

    if( !m_beside )
        return total;

    double beside = 0;

    m_map.lanes.Near( aFrom, aTo,
                      [&]( int aPiece )
                      {
                          const auto& [other, piece] = m_map.pieces[aPiece];

                          if( other == m_leg || m_legs[other].net == leg.net )
                              return;

                          const double need = ( leg.width + m_legs[other].width ) / 2 + m_clearance;
                          const double off = apart( aFrom, aTo, piece.first, piece.second );

                          if( off < need - SLACK )
                          {
                              total += LANE_COST * ( need - off ) + ( off > 0 ? BREACH_COST : CROSS_COST );
                              aAlone = false;
                          }
                          else if( off < std::max( need, m_pitch ) * BESIDE_REACH )
                          {
                              const VECTOR2D u = HEADINGS[aDir];
                              const VECTOR2D n = normal( aDir );

                              if( std::abs( n.Dot( piece.second - piece.first ) ) > SAME_LINE )
                                  return;

                              const auto [a, b] = std::minmax( u.Dot( aFrom ), u.Dot( aTo ) );
                              const auto [c, d] = std::minmax( u.Dot( piece.first ), u.Dot( piece.second ) );

                              beside += std::max( 0.0, std::min( b, d ) - std::max( a, c ) );
                              aAlone = false;
                          }
                      } );

    return total - BESIDE_GAIN * std::min( length, beside );
}


bool DRAWER::Draw( int aLeg, bool aBeside )
{
    LEG& leg = m_legs[aLeg];

    m_leg = aLeg;
    m_beside = aBeside;

    if( !rooms() )
        return false;

    candidates( aBeside );

    const VECTOR2D     start = m_map.bodies[leg.ends[0]].pos;
    const VECTOR2D     finish = m_map.bodies[leg.ends[1]].pos;
    std::vector<STATE> states;
    std::vector<size_t> first( m_rooms.size() + 1, 0 );

    for( size_t r = 0; r < m_rooms.size(); ++r )
        first[r + 1] = first[r] + 2 * m_rooms[r].lines.size();

    std::vector<double> best( first.back(), HUGE_COST );

    using ENTRY = std::pair<double, int>;
    std::priority_queue<ENTRY, std::vector<ENTRY>, std::greater<ENTRY>> open;

    auto left = [&]( const VECTOR2D& aAt )
    {
        const double x = std::abs( finish.x - aAt.x ), y = std::abs( finish.y - aAt.y );
        return ( std::max( x, y ) + ( 2 * HALF - 1 ) * std::min( x, y ) ) * ( m_beside ? 1 - BESIDE_GAIN : 1 );
    };

    auto point = [&]( const LINE& aLine, int aHeading, double aS )
    {
        return HEADINGS[aHeading] * aS + normal( aLine.dir ) * aLine.at;
    };

    auto push = [&]( const STATE& aState, const VECTOR2D& aAt )
    {
        double& known = best[first[aState.room] + 2 * aState.line + ( aState.heading >= 4 )];

        if( aState.g >= known )
            return;

        known = aState.g;
        states.push_back( aState );
        open.push( { aState.g + left( aAt ), int( states.size() ) - 1 } );
    };

    for( size_t r = 0; r < m_rooms.size(); ++r )
    {
        if( !m_rooms[r].start )
            continue;

        for( size_t l = 0; l < m_rooms[r].lines.size(); ++l )
        {
            const LINE& line = m_lines[m_rooms[r].lines[l]];

            if( std::abs( normal( line.dir ).Dot( start ) - line.at ) >= SAME_LINE )
                continue;

            for( int h : { line.dir, line.dir + 4 } )
            {
                double    in, out;
                int       exit;
                const double s = HEADINGS[h].Dot( start );

                if( chord( m_rooms[r], line, h, in, out, exit ) && s < out - SAME_LINE && s > in - SAME_LINE )
                    push( { 0, int( r ), int( l ), h, s, NONE }, start );
            }
        }
    }

    double goal = HUGE_COST;
    int    goalFrom = NONE;

    while( !open.empty() && open.top().first < goal )
    {
        const int   index = open.top().second;
        const STATE now = states[index];
        open.pop();

        if( now.g > best[first[now.room] + 2 * now.line + ( now.heading >= 4 )] )
            continue;

        const int   lineIndex = m_rooms[now.room].lines[now.line];
        const LINE  line = m_lines[lineIndex];
        const bool  toFinish = std::abs( normal( line.dir ).Dot( finish ) - line.at ) < SAME_LINE;
        double      g = now.g;
        double      s = now.s;
        int         local = now.line;

        for( int r = now.room; r != NONE && g < goal; )
        {
            ROOM&  room = m_rooms[r];
            double in, out;
            int    exit;

            if( !chord( room, line, now.heading, in, out, exit ) || out < s - SAME_LINE )
                break;

            in = std::max( in, s );
            out = std::max( out, in );

            // One look at the whole of the line in this triangle: where nothing is near, a piece costs its length
            if( room.clean[local] == 0 )
            {
                bool   alone = true;
                double all[2];
                int    e;

                chord( room, line, now.heading, all[0], all[1], e );
                cost( room, point( line, now.heading, all[0] ), point( line, now.heading, all[1] ), line.dir, alone );
                room.clean[local] = alone ? 1 : 2;
            }

            auto piece = [&]( double aTo )
            {
                bool alone;
                return room.clean[local] == 1 ? aTo - in
                                              : cost( room, point( line, now.heading, in ), point( line, now.heading, aTo ), line.dir, alone );
            };

            if( toFinish && room.finish )
            {
                const double at = HEADINGS[now.heading].Dot( finish );

                if( at >= in - SAME_LINE && at <= out + SAME_LINE )
                {
                    const double total = g + piece( std::max( at, in ) );

                    if( total < goal )
                    {
                        goal = total;
                        goalFrom = index;
                    }
                }
            }

            for( size_t l = 0; l < room.lines.size(); ++l )
            {
                const LINE& other = m_lines[room.lines[l]];

                if( other.dir == line.dir )
                    continue;

                const VECTOR2D n = normal( other.dir );
                const double   at = ( other.at - line.at * n.Dot( normal( line.dir ) ) ) / n.Dot( HEADINGS[now.heading] );

                if( at < in || at > out || at - now.s < SAME_LINE )
                    continue;

                double price = HUGE_COST;

                for( int h : { other.dir, other.dir + 4 } )
                {
                    const int turn = std::min( std::abs( h - now.heading ), 8 - std::abs( h - now.heading ) );

                    if( turn > 2 )
                        continue;

                    const double corner = turn == 1 ? CORNER_COST : SQUARE_COST;
                    const double known = best[first[r] + 2 * l + ( h >= 4 )];

                    if( g + ( at - in ) * ( m_beside ? 1 - BESIDE_GAIN : 1 ) + corner >= known )
                        continue;

                    if( price == HUGE_COST )
                        price = piece( at );

                    const VECTOR2D where = point( line, now.heading, at );
                    push( { g + price + corner, r, int( l ), h, HEADINGS[h].Dot( where ), index }, where );
                }
            }

            g += piece( out );

            const int next = exit == NONE ? NONE : room.beyond[exit];

            if( next != NONE )
            {
                const auto& lines = m_rooms[next].lines;
                const auto  it = std::lower_bound( lines.begin(), lines.end(), lineIndex );

                if( it == lines.end() || *it != lineIndex )
                    break;

                local = int( it - lines.begin() );
            }

            s = out;
            r = next;
        }
    }

    if( goalFrom == NONE )
        return false;

    std::vector<VECTOR2D> points = { finish };

    for( int i = goalFrom; i != NONE; i = states[i].from )
    {
        const STATE& at = states[i];
        points.push_back( at.from == NONE ? start : point( m_lines[m_rooms[at.room].lines[at.line]], at.heading, at.s ) );
    }

    std::reverse( points.begin(), points.end() );

    for( int p : m_map.piecesOf[aLeg] )
        m_map.lanes.Remove( p, m_map.pieces[p].second.first, m_map.pieces[p].second.second, CELL );

    m_map.piecesOf[aLeg].clear();

    for( size_t i = 0; i + 1 < points.size(); ++i )
    {
        m_map.piecesOf[aLeg].push_back( int( m_map.pieces.size() ) );
        m_map.lanes.Add( int( m_map.pieces.size() ), points[i], points[i + 1], CELL );
        m_map.pieces.push_back( { aLeg, { points[i], points[i + 1] } } );
    }

    leg.drawn = std::move( points );
    return true;
}


double DRAWER::Missing( int aLeg )
{
    const LEG& leg = m_legs[aLeg];
    double     worst = 0;

    for( size_t i = 0; i + 1 < leg.drawn.size(); ++i )
    {
        const VECTOR2D a = leg.drawn[i], b = leg.drawn[i + 1];

        m_map.obstacles.Near( a, b,
                              [&]( int aBody )
                              {
                                  const BODY& body = m_map.bodies[aBody];

                                  if( body.net != leg.net || body.net == 0 )
                                  {
                                      const double lacks = leg.width / 2 + ( body.post ? 0 : m_clearance ) - body.From( a, b );
                                      worst = std::max( worst, lacks );
                                  }
                              } );

        m_map.lanes.Near( a, b,
                          [&]( int aPiece )
                          {
                              const auto& [other, piece] = m_map.pieces[aPiece];

                              if( m_legs[other].net != leg.net )
                              {
                                  const double lacks = ( leg.width + m_legs[other].width ) / 2 + m_clearance - apart( a, b, piece.first, piece.second );
                                  worst = std::max( worst, lacks );
                              }
                          } );
    }

    return worst;
}

/// A pin, a via, or where the links of one net cross an edge of the mesh as one
struct SPOT
{
    VECTOR2I         pos;
    int              net;
    bool             pin = false;
    bool             via = false;
    std::optional<SEG> lane; ///< the piece of a lane it is on
    std::vector<int> stretches; ///< those that end there
};


/// A piece of the plan between two spots
struct STRETCH
{
    int                   a;
    int                   b;
    int                   layer;
    size_t                link;
    std::vector<VECTOR2I> bend; ///< what the way goes round between, from a to b
};


/// The plan with every stretch that links of one net run side by side taken once: a trunk with branches
struct PLAN_TREE
{
    using CHAIN = std::vector<std::pair<int, bool>>; ///< stretches one after the other, and whether each is taken from b to a

    std::vector<SPOT>    spots;
    std::vector<STRETCH> stretches;

    int  Pin( const VECTOR2I& aAt, int aNet );
    int  Cross( const VECTOR2I& aAt, int aNet, int aEdge, int aLayer, double aAlong );
    void Change( int aSpot, int aEdge, int aLayer, double aAlong );

    void Join();  ///< makes one of the stretches side by side
    void Prune(); ///< opens every ring at its longest chain, and drops what then leads to no pin

    std::vector<CHAIN> Chains() const; ///< the ways between pins, vias and branches

private:
    void index();
    void drop( const std::vector<char>& aGone );

    std::map<std::tuple<int, int, int>, int>                               m_pins;
    std::map<std::pair<int, int>, std::vector<std::pair<double, int>>> m_order;   ///< per edge and layer, the spots along it
    std::vector<std::tuple<int, int, int>>                           m_changes; ///< per via its spot, edge and layer
};


int PLAN_TREE::Pin( const VECTOR2I& aAt, int aNet )
{
    const auto [it, added] = m_pins.emplace( std::make_tuple( aAt.x, aAt.y, aNet ), int( spots.size() ) );

    if( added )
        spots.push_back( { aAt, aNet, true } );

    return it->second;
}


int PLAN_TREE::Cross( const VECTOR2I& aAt, int aNet, int aEdge, int aLayer, double aAlong )
{
    m_order[{ aEdge, aLayer }].emplace_back( aAlong, int( spots.size() ) );
    spots.push_back( { aAt, aNet } );
    return int( spots.size() ) - 1;
}


void PLAN_TREE::Change( int aSpot, int aEdge, int aLayer, double aAlong )
{
    m_order[{ aEdge, aLayer }].emplace_back( aAlong, aSpot );
    m_changes.emplace_back( aSpot, aEdge, aLayer );
    spots[aSpot].via = true;
}


void PLAN_TREE::Join()
{
    // The spots of one net next to each other on an edge
    std::map<std::pair<int, int>, int> runOf; ///< (spot, layer)
    int                                runs = int( spots.size() );

    for( auto& [where, list] : m_order )
    {
        std::sort( list.begin(), list.end() );

        for( size_t k = 0; k < list.size(); ++k )
        {
            runs += k == 0 || spots[list[k].second].net != spots[list[k - 1].second].net;
            runOf[{ list[k].second, where.second }] = runs;
        }
    }

    auto run = [&]( int aSpot, int aLayer )
    {
        const auto it = runOf.find( { aSpot, aLayer } );
        return it == runOf.end() ? aSpot : it->second;
    };

    std::vector<int> joined( spots.size() );
    std::iota( joined.begin(), joined.end(), 0 );

    std::function<int( int )> root = [&]( int aSpot ) { return joined[aSpot] == aSpot ? aSpot : joined[aSpot] = root( joined[aSpot] ); };

    // Two that come from one run and go to one run, the same way round a pin, are one track
    std::map<std::tuple<int, int, int, std::vector<int>>, std::pair<int, int>> tracks;

    for( const STRETCH& s : stretches )
    {
        const int  a = run( s.a, s.layer ), b = run( s.b, s.layer );
        const bool turned = a > b;

        // Which side of its edge a way goes round, not how far
        std::vector<int> round;

        for( const VECTOR2I& p : s.bend )
        {
            const VECTOR2D from( spots[s.a].pos ), way = VECTOR2D( spots[s.b].pos ) - from;
            round.push_back( ( cross( way, VECTOR2D( p ) - from ) > 0 ) != turned );
        }

        const std::pair<int, int> ends = turned ? std::make_pair( s.b, s.a ) : std::make_pair( s.a, s.b );
        const auto [it, added] = tracks.emplace( std::make_tuple( std::min( a, b ), std::max( a, b ), s.layer, round ), ends );

        if( !added )
        {
            joined[root( ends.first )] = root( it->second.first );
            joined[root( ends.second )] = root( it->second.second );
        }
    }

    // Two vias between the same two runs are one
    std::map<std::pair<int, int>, int> vias;

    for( const auto& [spot, edge, layer] : m_changes )
    {
        int other = NONE;

        for( auto it = runOf.lower_bound( { spot, NONE } ); it != runOf.end() && it->first.first == spot; ++it )
            other = it->first.second != layer ? it->second : other;

        const int  on = run( spot, layer );
        const auto [it, added] = vias.emplace( std::make_pair( std::min( on, other ), std::max( on, other ) ), spot );

        if( !added )
            joined[root( spot )] = root( it->second );
    }

    // A joined spot is where its via is, or else in the middle of what it was
    std::vector<VECTOR2D> sum( spots.size() );
    std::vector<int>      count( spots.size(), 0 );

    for( size_t i = 0; i < spots.size(); ++i )
    {
        const int r = root( int( i ) );

        if( !spots[r].lane )
            spots[r].lane = spots[i].lane;

        sum[r] += VECTOR2D( spots[i].pos );
        ++count[r];
    }

    for( size_t i = 0; i < spots.size(); ++i )
    {
        SPOT& to = spots[root( int( i ) )];

        if( count[root( int( i ) )] > 1 && spots[i].via && ( !to.via || &to == &spots[i] ) )
        {
            to.pos = spots[i].pos;
            to.via = true;
            count[root( int( i ) )] = 1;
        }
    }

    for( size_t i = 0; i < spots.size(); ++i )
    {
        if( count[i] > 1 )
            spots[i].pos = KiROUND( sum[i] / count[i] );
    }

    std::set<std::tuple<int, int, int>> had;
    std::vector<char>                   gone( stretches.size(), 0 );

    for( size_t i = 0; i < stretches.size(); ++i )
    {
        STRETCH& s = stretches[i];

        s.a = root( s.a );
        s.b = root( s.b );
        gone[i] = s.a == s.b || !had.emplace( std::min( s.a, s.b ), std::max( s.a, s.b ), s.layer ).second;
    }

    drop( gone );
}


void PLAN_TREE::drop( const std::vector<char>& aGone )
{
    std::vector<STRETCH> kept;

    for( size_t i = 0; i < stretches.size(); ++i )
    {
        if( !aGone[i] )
            kept.push_back( std::move( stretches[i] ) );
    }

    stretches = std::move( kept );
    index();
}


void PLAN_TREE::index()
{
    for( SPOT& spot : spots )
        spot.stretches.clear();

    for( size_t i = 0; i < stretches.size(); ++i )
    {
        spots[stretches[i].a].stretches.push_back( int( i ) );
        spots[stretches[i].b].stretches.push_back( int( i ) );
    }

    // A via with one layer left is none
    for( SPOT& spot : spots )
        spot.via = std::ranges::any_of( spot.stretches, [&]( int s ) { return !spot.pin && stretches[s].layer != stretches[spot.stretches.front()].layer; } );
}


std::vector<PLAN_TREE::CHAIN> PLAN_TREE::Chains() const
{
    auto stops = [&]( int aSpot ) { return spots[aSpot].pin || spots[aSpot].via || spots[aSpot].stretches.size() != 2; };

    std::vector<CHAIN> chains;
    std::vector<char>  taken( stretches.size(), 0 );

    for( size_t i = 0; i < stretches.size(); ++i )
    {
        for( bool back : { false, true } )
        {
            if( taken[i] || !stops( back ? stretches[i].b : stretches[i].a ) )
                continue;

            CHAIN chain;

            for( int s = int( i ); s != NONE; )
            {
                taken[s] = 1;
                chain.emplace_back( s, back );

                const int at = back ? stretches[s].a : stretches[s].b;

                if( stops( at ) )
                    break;

                s = spots[at].stretches[spots[at].stretches[0] == s];
                back = stretches[s].b == at;
            }

            chains.push_back( chain );
        }
    }

    return chains;
}


void PLAN_TREE::Prune()
{
    std::vector<std::pair<double, CHAIN>> byLength;

    for( const CHAIN& chain : Chains() )
    {
        double length = 0;

        for( const auto& [s, back] : chain )
            length += ( VECTOR2D( spots[stretches[s].a].pos ) - VECTOR2D( spots[stretches[s].b].pos ) ).EuclideanNorm();

        byLength.emplace_back( length, chain );
    }

    std::ranges::stable_sort( byLength, {}, &std::pair<double, CHAIN>::first );

    std::vector<int> group( spots.size() );
    std::iota( group.begin(), group.end(), 0 );

    std::function<int( int )> root = [&]( int aSpot ) { return group[aSpot] == aSpot ? aSpot : group[aSpot] = root( group[aSpot] ); };

    std::vector<char> gone( stretches.size(), 0 );

    for( const auto& [length, chain] : byLength )
    {
        const auto& [first, turned] = chain.front();
        const auto& [last, back] = chain.back();
        const int   a = root( turned ? stretches[first].b : stretches[first].a );
        const int   b = root( back ? stretches[last].a : stretches[last].b );

        for( const auto& [s, unused] : chain )
            gone[s] = a == b;

        group[a] = b;
    }

    // What leads to no pin any more, from its loose end back
    std::vector<int> left( spots.size(), 0 );

    for( size_t i = 0; i < stretches.size(); ++i )
    {
        left[stretches[i].a] += !gone[i];
        left[stretches[i].b] += !gone[i];
    }

    for( size_t i = 0; i < spots.size(); ++i )
    {
        for( int at = int( i ); at != NONE && !spots[at].pin && left[at] == 1; )
        {
            const auto s = std::ranges::find_if( spots[at].stretches, [&]( int aOne ) { return !gone[aOne]; } );

            gone[*s] = 1;
            --left[at];
            at = stretches[*s].a == at ? stretches[*s].b : stretches[*s].a;
            --left[at];
        }
    }

    drop( gone );
}


/// A via of the plan, or a branch of a track: what the lanes that end there move with
struct PLAN_VIA
{
    int    spot;
    size_t leg;   ///< one that ends there
    int    end;   ///< with its first or its last point
    int    layer; ///< of a branch; a via is on all
    double radius;
};


/// All layers with their pins and vias, and the legs between
struct SKETCH
{
    std::vector<LAYER_MAP>        maps;
    std::vector<LEG>              legs;
    std::vector<PLAN_VIA>         vias;
    std::vector<std::pair<int, TOPO_PIECE>> walls; ///< the board's own tracks, with their layer
    std::vector<std::vector<int>> on; ///< the legs of each layer
    double                        clearance;
    double                        pitch; ///< between lanes where there is room: a via fits in one without moving the next

    const VECTOR2I& at( const PLAN_VIA& aVia ) const { return aVia.end ? legs[aVia.leg].way.back() : legs[aVia.leg].way.front(); }

    void Lay( const std::vector<LAYER_MAP>& aFixed );
    bool Spread( bool aPull );

    /// Pulls every lane taut, on its side of everything and with its room, and gives what presses on each via
    std::vector<VECTOR2D> Taut();

    /// How far a leg's lane passes from the two ends of an edge it crosses, or nothing where it is on none
    std::optional<std::array<double, 2>> LaneRoom( const LAYER_MAP& aMap, const LEG& aLeg, size_t aGate ) const;

    /// What the lanes across an edge and their clearances take, up to a lane from one end when aUntil is set
    double Need( const LAYER_MAP& aMap, int aEdge, int aSide = 0, int aUntil = NONE ) const;

    /// How far apart the lanes across an edge can be, past their clearance, up to the pitch
    double Loose( const LAYER_MAP& aMap, int aEdge ) const;
};


/// The room between the two ends of an edge for lanes at multiples of 45 degrees
double roomOf( const LAYER_MAP& aMap, int aEdge )
{
    const BODY& a = aMap.bodies[aMap.edges[aEdge].first];
    const BODY& b = aMap.bodies[aMap.edges[aEdge].second];
    double      has = -HUGE_COST;

    for( int d = 0; d < 4; ++d )
    {
        const VECTOR2D n = normal( d );
        has = std::max( has, std::abs( n.Dot( b.pos - a.pos ) ) - a.Reach( n ) - b.Reach( n ) );
    }

    return has;
}


double SKETCH::Loose( const LAYER_MAP& aMap, int aEdge ) const
{
    const auto& list = aMap.order[aEdge];
    int         gaps = 0;
    double      wish = HUGE_COST;

    for( size_t k = 1; k < list.size(); ++k )
    {
        const LEG &one = legs[list[k - 1].second], &next = legs[list[k].second];

        if( one.net == next.net )
            continue;

        ++gaps;
        wish = std::min( wish, pitch - clearance - ( one.width + next.width ) / 2 );
    }

    return gaps ? std::max( 0.0, std::min( wish, ( roomOf( aMap, aEdge ) - Need( aMap, aEdge ) ) / gaps ) ) : 0;
}


double SKETCH::Need( const LAYER_MAP& aMap, int aEdge, int aSide, int aUntil ) const
{
    const auto& [a, b] = aMap.edges[aEdge];
    const auto& list = aMap.order[aEdge];
    const int   count = int( list.size() );
    double      keep = 0;
    int         last = aMap.bodies[aSide ? b : a].net;

    // The outline has no net, and nothing touches it
    if( last == 0 )
        last = NONE;

    for( int k = 0; k < count; ++k )
    {
        const int  at = aSide ? count - 1 - k : k;
        const LEG& leg = legs[list[at].second];

        keep += leg.net != last && ( k > 0 || !aMap.bodies[aSide ? b : a].post ) ? clearance : 0;
        keep += leg.net != last && k > 0 ? aMap.loose[aEdge] : 0;

        if( at == aUntil )
            return keep + leg.width / 2;

        keep += leg.width;
        last = leg.net;
    }

    const BODY& end = aMap.bodies[aSide ? a : b];

    // A branch may lie right beside its own net
    if( list.empty() && end.net == last && ( end.tee || aMap.bodies[aSide ? b : a].tee ) )
        return -HUGE_COST;

    return keep + ( !end.post && ( list.empty() || end.net != last ) ? clearance : 0 );
}


std::optional<std::array<double, 2>> SKETCH::LaneRoom( const LAYER_MAP& aMap, const LEG& aLeg, size_t aGate ) const
{
    const size_t piece = aLeg.pieces[aGate];

    if( !aLeg.lanes.count( piece ) )
        return std::nullopt;

    const VECTOR2D from( aLeg.way[piece] );
    const VECTOR2D way = VECTOR2D( aLeg.way[piece + 1] ) - from;
    const VECTOR2D n = VECTOR2D( -way.y, way.x ).Resize( 1.0 );
    const auto& [a, b] = aMap.edges[aLeg.gates[aGate]];

    return std::array{ std::abs( n.Dot( aMap.bodies[a].pos - from ) ) - aMap.bodies[a].Reach( n ),
                       std::abs( n.Dot( aMap.bodies[b].pos - from ) ) - aMap.bodies[b].Reach( n ) };
}


/// Finds the edges every leg crosses, among the pins and the vias where they are now
void SKETCH::Lay( const std::vector<LAYER_MAP>& aFixed )
{
    maps = aFixed;
    on.assign( maps.size(), {} );

    for( const PLAN_VIA& via : vias )
    {
        for( size_t l = 0; l < maps.size(); ++l )
        {
            if( via.layer == NONE || via.layer == int( l ) )
                maps[l].add( at( via ), VECTOR2D( via.radius, via.radius ), via.radius, legs[via.leg].net, false, via.layer != NONE );
        }
    }

    for( LAYER_MAP& map : maps )
    {
        map.triangulate();
        map.piecesOf.resize( legs.size() );
        map.loose.assign( map.edges.size(), 0 );
    }

    for( size_t i = 0; i < legs.size(); ++i )
    {
        LEG& leg = legs[i];

        leg.gates.clear();
        leg.pieces.clear();
        leg.beside.clear();

        if( leg.layer == NONE )
            continue;

        LAYER_MAP& map = maps[leg.layer];

        for( int e : { 0, 1 } )
        {
            const VECTOR2I& pin = e ? leg.way.back() : leg.way.front();
            const auto      it = map.at.find( { pin.x, pin.y } );

            leg.ends[e] = it == map.at.end() ? NONE : it->second;
        }

        if( leg.ends[0] == NONE || leg.ends[1] == NONE || leg.ends[0] == leg.ends[1] )
            continue;

        for( const auto& [edge, along, piece] : gatesOf( map, leg ) )
        {
            leg.gates.push_back( edge );
            leg.pieces.push_back( piece );
            map.order[edge].push_back( { along, int( i ) } );
        }

        for( std::vector<double>& room : leg.rooms )
            room.assign( leg.gates.size(), 0 );

        on[leg.layer].push_back( int( i ) );
    }

    std::vector<size_t> met( legs.size() );

    for( LAYER_MAP& map : maps )
    {
        for( size_t e = 0; e < map.edges.size(); ++e )
        {
            auto& list = map.order[e];
            std::sort( list.begin(), list.end() );
            map.loose[e] = Loose( map, int( e ) );

            for( int k = 0; k < int( list.size() ); ++k )
            {
                LEG&         leg = legs[list[k].second];
                const size_t gate = std::ranges::find( leg.gates, int( e ) ) - leg.gates.begin();

                leg.rooms[0][gate] = Need( map, int( e ), 0, k );
                leg.rooms[1][gate] = Need( map, int( e ), 1, k );

                if( k > 0 )
                {
                    leg.beside.insert( list[k - 1].second );
                    legs[list[k - 1].second].beside.insert( list[k].second );
                }
            }

            // Those on their lanes have the room that is there, and the ones beside them what the lanes leave
            for( int side : { 0, 1 } )
            {
                double pushed = 0; ///< how much farther off than need be the last lane passes

                for( int n = 0; n < int( list.size() ); ++n )
                {
                    const int    k = side ? int( list.size() ) - 1 - n : n;
                    LEG&         leg = legs[list[k].second];
                    const size_t gate = std::ranges::find( leg.gates, int( e ) ) - leg.gates.begin();
                    double&      room = leg.rooms[side][gate];

                    if( const auto lane = LaneRoom( map, leg, gate ) )
                    {
                        pushed = std::max( 0.0, ( *lane )[side] - room );
                        room = ( *lane )[side] - SLACK;
                    }
                    else
                    {
                        room += pushed;
                    }
                }
            }
        }
    }
}


std::vector<VECTOR2D> SKETCH::Taut()
{
    struct CROSSING
    {
        VECTOR2D from; ///< the edge's first end
        VECTOR2D along;
        double   lo;   ///< the nearest it may come to either end
        double   hi;
        double   at;
    };

    std::vector<std::vector<CROSSING>> crossings( legs.size() );

    auto isDrawn = []( const LEG& aLeg )
    {
        return aLeg.ends[0] != NONE && aLeg.ends[1] != NONE && aLeg.ends[0] != aLeg.ends[1];
    };

    auto place = [&]( const std::pair<double, int>& aEntry, int aEdge ) -> CROSSING&
    {
        const LEG& leg = legs[aEntry.second];
        return crossings[aEntry.second][std::ranges::find( leg.gates, aEdge ) - leg.gates.begin()];
    };

    for( size_t i = 0; i < legs.size(); ++i )
    {
        const LEG& leg = legs[i];

        if( !isDrawn( leg ) )
            continue;

        for( size_t g = 0; g < leg.gates.size(); ++g )
        {
            const LAYER_MAP& map = maps[leg.layer];
            const BODY&      a = map.bodies[map.edges[leg.gates[g]].first];
            const BODY&      b = map.bodies[map.edges[leg.gates[g]].second];
            const double     length = ( b.pos - a.pos ).EuclideanNorm();
            const VECTOR2D   u = ( b.pos - a.pos ) / length;
            const auto       at = std::ranges::find( map.order[leg.gates[g]], int( i ), []( const auto& e ) { return e.second; } );
            double           lo = a.Reach( u ) + leg.rooms[0][g];
            double           hi = length - b.Reach( u ) - leg.rooms[1][g];

            if( lo > hi )
                lo = hi = length * lo / ( lo + length - hi );

            if( leg.lanes.count( leg.pieces[g] ) )
                lo = hi = at->first;

            crossings[i].push_back( { a.pos, u, lo, hi, std::clamp( at->first, lo, hi ) } );
        }
    }

    // The point of a leg before or after one of its crossings
    auto point = [&]( size_t aLeg, size_t aIndex )
    {
        const LEG& leg = legs[aLeg];

        if( aIndex == 0 || aIndex > crossings[aLeg].size() )
            return maps[leg.layer].bodies[leg.ends[aIndex != 0]].pos;

        const CROSSING& c = crossings[aLeg][aIndex - 1];
        return c.from + c.along * c.at;
    };

    for( int sweep = 0; sweep < TAUT_SWEEPS; ++sweep )
    {
        for( size_t i = 0; i < legs.size(); ++i )
        {
            for( size_t g = 0; g < crossings[i].size(); ++g )
            {
                CROSSING&      c = crossings[i][g];
                const VECTOR2D p = point( i, g ), way = point( i, g + 2 ) - p;
                const double   slant = cross( way, c.along );

                if( std::abs( slant ) > SAME_LINE )
                    c.at = std::clamp( cross( way, p - c.from ) / slant, c.lo, c.hi );
            }
        }

        // They stay in order, and apart
        for( LAYER_MAP& map : maps )
        {
            for( size_t e = 0; e < map.edges.size(); ++e )
            {
                const auto& list = map.order[e];

                auto gap = [&]( size_t aOne )
                {
                    const LEG &one = legs[list[aOne].second], &next = legs[list[aOne + 1].second];
                    return one.net == next.net ? 0 : ( one.width + next.width ) / 2 + clearance + map.loose[e];
                };

                for( size_t k = 1; k < list.size(); ++k )
                {
                    CROSSING& c = place( list[k], int( e ) );
                    c.at = std::clamp( std::max( c.at, place( list[k - 1], int( e ) ).at + gap( k - 1 ) ), c.lo, c.hi );
                }

                for( size_t k = list.size(); k-- > 1; )
                {
                    CROSSING& c = place( list[k - 1], int( e ) );
                    c.at = std::clamp( std::min( c.at, place( list[k], int( e ) ).at - gap( k - 1 ) ), c.lo, c.hi );
                }
            }
        }
    }

    for( LAYER_MAP& map : maps )
    {
        for( size_t e = 0; e < map.edges.size(); ++e )
        {
            for( auto& entry : map.order[e] )
                entry.first = place( entry, int( e ) ).at;
        }
    }

    // A via is pulled by its own lanes, and pressed by those that bend round it
    std::vector<VECTOR2D>                 force( vias.size() );
    std::map<std::pair<int, int>, size_t> viaAt;

    for( size_t v = 0; v < vias.size(); ++v )
        viaAt[{ at( vias[v] ).x, at( vias[v] ).y }] = v;

    for( size_t i = 0; i < legs.size(); ++i )
    {
        for( int end : { 0, 1 } )
        {
            const VECTOR2I& to = end ? legs[i].way.back() : legs[i].way.front();
            const auto      it = viaAt.find( { to.x, to.y } );

            if( it != viaAt.end() && isDrawn( legs[i] ) )
                force[it->second] += ( point( i, end ? crossings[i].size() : 1 ) - VECTOR2D( to ) ).Resize( 1.0 );
        }
    }

    for( size_t i = 0; i < legs.size(); ++i )
    {
        for( size_t g = 0; g < crossings[i].size(); ++g )
        {
            if( legs[i].lanes.count( legs[i].pieces[g] ) )
                continue;

            const CROSSING& c = crossings[i][g];
            const VECTOR2D  at = point( i, g + 1 );
            const VECTOR2D  press = ( point( i, g ) - at ).Resize( 1.0 ) + ( point( i, g + 2 ) - at ).Resize( 1.0 );
            const LAYER_MAP& map = maps[legs[i].layer];
            const auto& [a, b] = map.edges[legs[i].gates[g]];

            for( int side : { 0, 1 } )
            {
                const VECTOR2D pos = map.bodies[side ? b : a].pos;
                const auto     it = viaAt.find( { KiROUND( pos.x ), KiROUND( pos.y ) } );

                if( it != viaAt.end() && ( side ? c.at >= c.hi - SLACK : c.at <= c.lo + SLACK ) && press.Dot( pos - at ) > 0 )
                    force[it->second] += press;
            }
        }
    }

    return force;
}


/// Moves the vias of the plan apart from whatever leaves too little room for the lanes between, and the
/// lanes with them: no lane changes sides.  With aPull also to where the lanes pull and press them.
/// False once every via has its room
bool SKETCH::Spread( bool aPull )
{
    std::map<std::pair<int, int>, size_t> viaAt;
    std::vector<VECTOR2D>                 move( vias.size() );
    bool                                  crowded = false;

    for( size_t v = 0; v < vias.size(); ++v )
        viaAt[{ at( vias[v] ).x, at( vias[v] ).y }] = v;

    // A via stands on many layers and edges: what pushes it one way more than once still moves it once, or it would
    // jump past its place and back, round after round
    auto push = [&]( int aVia, const VECTOR2D& aPush )
    {
        const double length = aPush.EuclideanNorm();
        const double done = length > 0 ? std::max( 0.0, move[aVia].Dot( aPush ) / length ) : length;

        if( done < length )
            move[aVia] += aPush * ( 1 - done / length );
    };

    // For each body of each layer, the via it is
    std::vector<std::vector<int>> viaOf( maps.size() );

    for( size_t l = 0; l < maps.size(); ++l )
    {
        const LAYER_MAP& map = maps[l];
        viaOf[l].assign( map.bodies.size(), NONE );

        for( const auto& [at, body] : map.at )
        {
            if( const auto it = viaAt.find( at ); it != viaAt.end() )
                viaOf[l][body] = int( it->second );
        }

        if( on[l].empty() )
            continue;

        for( size_t e = 0; e < map.edges.size(); ++e )
        {
            const auto& [a, b] = map.edges[e];
            const int va = viaOf[l][a], vb = viaOf[l][b];

            if( va == NONE && vb == NONE )
                continue;

            // A lane does not give way to a via: the via does
            for( int k = 0; k < int( map.order[e].size() ); ++k )
            {
                const LEG&   leg = legs[map.order[e][k].second];
                const size_t gate = std::ranges::find( leg.gates, int( e ) ) - leg.gates.begin();
                const auto   lane = LaneRoom( map, leg, gate );

                for( int side : { 0, 1 } )
                {
                    const int    v = side ? vb : va;
                    const double lacks = lane && v != NONE ? Need( map, int( e ), side, k ) - ( *lane )[side] : 0;

                    if( lacks <= SLACK )
                        continue;

                    const VECTOR2D piece( leg.way[leg.pieces[gate] + 1] - leg.way[leg.pieces[gate]] );
                    const VECTOR2D n = VECTOR2D( -piece.y, piece.x ).Resize( std::min( lacks, SPREAD_STEP ) );

                    push( v, n.Dot( map.bodies[b].pos - map.bodies[a].pos ) > 0 == ( side == 1 ) ? n : -n );
                    crowded = true;
                }
            }

            const VECTOR2D way = map.bodies[b].pos - map.bodies[a].pos;
            const double   lacks = Need( map, int( e ) ) - Gap( map.bodies[a], map.bodies[b] );

            if( lacks <= SLACK )
                continue;

            const VECTOR2D apart = VECTOR2D( way ).Resize( std::min( lacks, SPREAD_STEP ) * ( va != NONE && vb != NONE ? 0.5 : 1 ) );
            crowded = true;

            if( va != NONE )
                push( va, -apart );

            if( vb != NONE )
                push( vb, apart );
        }
    }

    // The points of a track on the board keep a via from passing it, but between two of them it could come too close
    for( size_t v = 0; v < vias.size(); ++v )
    {
        for( const auto& [layer, wall] : walls )
        {
            if( ( vias[v].layer != NONE && vias[v].layer != layer ) || legs[vias[v].leg].net == wall.net )
                continue;

            const VECTOR2D off = VECTOR2D( at( vias[v] ) - wall.seg.NearestPoint( at( vias[v] ) ) );
            const double   lacks = wall.half + clearance + vias[v].radius - off.EuclideanNorm();

            if( lacks <= SLACK || off == VECTOR2D() )
                continue;

            push( int( v ), VECTOR2D( off ).Resize( std::min( lacks, SPREAD_STEP ) ) );
            crowded = true;
        }
    }

    if( aPull )
    {
        const std::vector<VECTOR2D> force = Taut();

        for( size_t v = 0; v < vias.size(); ++v )
        {
            if( move[v] == VECTOR2D() )
                move[v] = force[v] * SPREAD_STEP;
        }
    }
    else if( !crowded )
    {
        return false;
    }

    for( VECTOR2D& m : move )
        m = m.EuclideanNorm() > SPREAD_STEP ? m.Resize( SPREAD_STEP ) : m;

    // Nor may a via pass a lane, which stays where it is
    std::vector<std::vector<SEG>> beside( vias.size() );

    for( const LEG& leg : legs )
    {
        for( size_t piece : leg.lanes )
        {
            const SEG lane( leg.way[piece], leg.way[piece + 1] );

            for( size_t v = 0; v < vias.size(); ++v )
            {
                if( ( vias[v].layer == NONE || vias[v].layer == leg.layer ) && legs[vias[v].leg].net != leg.net
                    && lane.Side( at( vias[v] ) ) != 0 && lane.Distance( at( vias[v] ) ) <= SPREAD_STEP )
                {
                    beside[v].push_back( lane );
                }
            }
        }
    }

    for( size_t v = 0; v < vias.size(); ++v )
    {
        auto passes = [&]( const SEG& aLane )
        {
            return aLane.Intersects( SEG( at( vias[v] ), KiROUND( VECTOR2D( at( vias[v] ) ) + move[v] ) ) );
        };

        while( std::ranges::any_of( beside[v], passes ) )
            move[v] = move[v] / 2.0;
    }

    // No triangle may turn over: its lanes would change sides.  But no lane runs between two points of one net
    // that touch: a third may pass their line
    auto touch = []( const BODY& aA, const BODY& aB )
    {
        return aA.net == aB.net && Gap( aA, aB ) <= SLACK;
    };

    auto where = [&]( size_t aLayer, int aBody )
    {
        const int v = viaOf[aLayer][aBody];
        return maps[aLayer].bodies[aBody].pos + ( v == NONE ? VECTOR2D() : move[v] );
    };

    for( bool turned = true; turned; )
    {
        turned = false;

        for( size_t l = 0; l < maps.size(); ++l )
        {
            if( on[l].empty() )
                continue;

            for( const TRIANGLE& t : maps[l].triangles )
            {
                const auto&    c = t.corner;
                const VECTOR2D p = where( l, c[0] ), q = where( l, c[1] ), r = where( l, c[2] );
                const double   longest = std::max( { ( q - p ).EuclideanNorm(), ( r - q ).EuclideanNorm(), ( p - r ).EuclideanNorm() } );

                if( cross( q - p, r - p ) >= longest * SAME_LINE )
                    continue;

                const std::vector<BODY>& bodies = maps[l].bodies;

                if( touch( bodies[c[0]], bodies[c[1]] ) || touch( bodies[c[1]], bodies[c[2]] ) || touch( bodies[c[2]], bodies[c[0]] ) )
                    continue;

                for( int corner : c )
                {
                    if( const int v = viaOf[l][corner]; v != NONE && move[v] != VECTOR2D() )
                    {
                        move[v] = move[v].EuclideanNorm() < SAME_LINE ? VECTOR2D() : move[v] / 2.0;
                        turned = true;
                    }
                }
            }
        }
    }

    std::vector<std::vector<VECTOR2I>> ways( legs.size() );

    for( size_t i = 0; i < legs.size(); ++i )
    {
        LEG& leg = legs[i];

        if( leg.ends[0] == NONE || leg.ends[1] == NONE || leg.ends[0] == leg.ends[1] )
            continue;

        const LAYER_MAP& map = maps[leg.layer];

        std::set<size_t> kept;
        auto             next = leg.lanes.begin();

        // The lanes up to a piece of the way stay as they are
        auto keep = [&]( size_t aUntil )
        {
            for( ; next != leg.lanes.end() && *next <= aUntil; ++next )
            {
                if( ways[i].back() != leg.way[*next] )
                    ways[i].push_back( leg.way[*next] );

                kept.insert( ways[i].size() - 1 );
                ways[i].push_back( leg.way[*next + 1] );
            }
        };

        ways[i].push_back( KiROUND( where( leg.layer, leg.ends[0] ) ) );

        for( size_t g = 0; g < leg.gates.size(); ++g )
        {
            keep( leg.pieces[g] );

            if( leg.lanes.count( leg.pieces[g] ) )
                continue;

            const auto& [a, b] = map.edges[leg.gates[g]];
            const VECTOR2D from = where( leg.layer, a ), way = where( leg.layer, b ) - from;
            const VECTOR2D u = VECTOR2D( way ).Resize( 1.0 );
            const double   length = way.EuclideanNorm();
            const auto     at = std::ranges::find( map.order[leg.gates[g]], int( i ), []( const auto& e ) { return e.second; } );
            const double   before = at->first / ( map.bodies[b].pos - map.bodies[a].pos ).EuclideanNorm() * length;
            const double   lo = map.bodies[a].Reach( u ) + leg.rooms[0][g];
            const double   hi = map.bodies[b].Reach( u ) + leg.rooms[1][g];

            // Every lane gets its place, or its share when there is too little room
            ways[i].push_back( KiROUND( from + u * ( lo + hi > length ? length * lo / ( lo + hi ) : std::clamp( before, lo, length - hi ) ) ) );
        }

        keep( leg.way.size() );
        ways[i].push_back( KiROUND( where( leg.layer, leg.ends[1] ) ) );
        leg.lanes = std::move( kept );
    }

    for( size_t i = 0; i < legs.size(); ++i )
    {
        if( !ways[i].empty() )
            legs[i].way = std::move( ways[i] );
    }

    return true;
}
} // namespace


std::vector<DRAWN_LINK> DrawPlan( const TOPO_MESH& aMesh, const std::vector<BUNDLE>& aLinks,
                                  const std::vector<TOPO_PLAN>& aPlans, int aClearance, int aVia )
{
    std::vector<LAYER_MAP> fixed( aMesh.LayerCount() );
    SKETCH                 sketch;
    std::vector<LEG>&      legs = sketch.legs;

    sketch.clearance = aClearance;
    sketch.pitch = aLinks.empty() ? 0 : LanePitch( UsualWidth( aLinks ), aClearance, aVia );

    for( const TOPO_NODE& n : aMesh.Nodes() )
    {
        for( int l = 0; l < aMesh.LayerCount(); ++l )
        {
            const TOPO_NODE::BODY body = n.Body( aMesh.LayerId( l ) );

            if( n.open ? n.turn.Contains( aMesh.LayerId( l ) ) : n.layers.none() || n.layers.Contains( aMesh.LayerId( l ) ) )
                fixed[l].add( n.pos, VECTOR2D( body.half ), body.round, n.net, n.open );
        }
    }

    // A track on the board is a wall: its points lie so close that no via that keeps its distance comes between two
    for( const TOPO_PIECE& piece : aMesh.Pieces() )
    {
        const int64_t apart = 2 * ( piece.half + aClearance + aVia / 2 );
        const int64_t parts = piece.seg.Length() / apart + 1;

        for( int l = 0; l < aMesh.LayerCount(); ++l )
        {
            if( aMesh.LayerId( l ) != piece.layer )
                continue;

            sketch.walls.push_back( { l, piece } );

            for( int64_t k = 1; k < parts; ++k )
            {
                const VECTOR2I at = KiROUND( VECTOR2D( piece.seg.A ) + VECTOR2D( piece.seg.B - piece.seg.A ) * ( double( k ) / parts ) );

                if( std::ranges::none_of( fixed[l].bodies, [&]( const BODY& b ) { return b.net == piece.net && !b.post && toBox( at, at, b.pos, b.half ) == 0; } ) )
                    fixed[l].add( at, VECTOR2D( piece.half, piece.half ), piece.half, piece.net );
            }
        }
    }

    // A way that crosses an edge of its own pin goes on to the pin round what lies between them on that edge,
    // in the triangle there: the one that aNear, a point of the way's edge before it, is no corner of
    auto turn = [&]( int aEdge, const VECTOR2D& aAt, const VECTOR2I& aPin, const std::set<VECTOR2I>& aNear, std::vector<VECTOR2I>& aWay )
    {
        const int ends[2] = { aMesh.Edges()[aEdge].a, aMesh.Edges()[aEdge].b };

        if( aMesh.Nodes()[ends[0]].pos != aPin && aMesh.Nodes()[ends[1]].pos != aPin )
            return;

        for( const std::array<int, 3>& t : aMesh.Triangles() )
        {
            if( !std::ranges::count( t, ends[0] ) || !std::ranges::count( t, ends[1] ) )
                continue;

            const VECTOR2I third = aMesh.Nodes()[t[0] + t[1] + t[2] - ends[0] - ends[1]].pos;

            if( aNear.count( third ) )
                continue;

            const VECTOR2D back = aAt - VECTOR2D( aPin );
            const VECTOR2D off = VECTOR2D( -back.y, back.x ) * BULGE;

            aWay.push_back( KiROUND( VECTOR2D( aPin ) + back / 2 + ( off.Dot( VECTOR2D( third - aPin ) ) > 0 ? off : -off ) ) );
        }
    };

    auto endsOf = [&]( const TOPO_PLAN::STEP& aStep )
    {
        const TOPO_EDGE& e = aMesh.Edges()[aStep.edge];
        return std::set<VECTOR2I>{ aMesh.Nodes()[e.a].pos, aMesh.Nodes()[e.b].pos };
    };

    PLAN_TREE tree;

    for( size_t i = 0; i < aLinks.size(); ++i )
    {
        const TOPO_PLAN&      plan = aPlans[i];
        const int             net = aLinks[i].nets[0];
        std::vector<VECTOR2I> bend;
        size_t                change = 0;

        if( !plan.found )
            continue;

        const int first = tree.Pin( aLinks[i].from[0], net ), last = tree.Pin( aLinks[i].to[0], net );
        int       before = first, layer = NONE;

        for( size_t k = 0; k < plan.steps.size(); ++k )
        {
            const TOPO_PLAN::STEP& step = plan.steps[k];
            const VECTOR2D         a( aMesh.Nodes()[aMesh.Edges()[step.edge].a].pos );
            const VECTOR2D         b( aMesh.Nodes()[aMesh.Edges()[step.edge].b].pos );
            const double           along = ( step.slotLo + step.slotHi ) / 2.0;
            const VECTOR2D         at = a + ( b - a ).Resize( along );

            if( k == 0 )
                turn( step.edge, at, aLinks[i].from[0], plan.steps.size() > 1 ? endsOf( plan.steps[1] ) : std::set<VECTOR2I>{ aLinks[i].to[0] }, bend );

            const int spot = tree.Cross( KiROUND( at ), net, step.edge, step.layer, along );
            tree.spots[spot].lane = step.lane;

            tree.stretches.push_back( { before, spot, step.layer, i, std::exchange( bend, {} ) } );
            before = spot;
            layer = step.layer;

            for( ; change < plan.changes.size() && plan.changeAt[change] == k + 1; ++change )
            {
                layer = plan.changes[change].toLayer;
                tree.Change( spot, step.edge, layer, along );
            }
        }

        if( const size_t count = plan.steps.size(); count > 0 )
            turn( plan.steps.back().edge, VECTOR2D( tree.spots[before].pos ), aLinks[i].to[0], count > 1 ? endsOf( plan.steps[count - 2] ) : std::set<VECTOR2I>{ aLinks[i].from[0] }, bend );

        // Two pins in one triangle: on a layer both are on
        for( int l = 0; l < aMesh.LayerCount() && layer == NONE; ++l )
        {
            if( fixed[l].at.count( { aLinks[i].from[0].x, aLinks[i].from[0].y } ) && fixed[l].at.count( { aLinks[i].to[0].x, aLinks[i].to[0].y } ) )
                layer = l;
        }

        tree.stretches.push_back( { before, last, layer, i, bend } );
    }

    tree.Join();
    tree.Prune();

    for( const PLAN_TREE::CHAIN& chain : tree.Chains() )
    {
        const STRETCH& one = tree.stretches[chain.front().first];
        LEG            leg{ one.link, one.layer, aLinks[one.link].nets[0], double( aLinks[one.link].width[0] ), {} };

        std::optional<SEG> on; ///< the piece of a lane the way is on

        for( const auto& [s, back] : chain )
        {
            const STRETCH& stretch = tree.stretches[s];
            const SPOT&    spot = tree.spots[back ? stretch.b : stretch.a];

            // A lane goes on straight as long as its spots follow each other
            if( spot.lane && !leg.way.empty() && isStraight( *spot.lane ) )
            {
                const VECTOR2I at = KiROUND( onLine( *spot.lane, spot.pos ) );

                const bool     turns = on && on != spot.lane && ( on->B == spot.lane->A || on->A == spot.lane->B );

                // Round the corner between two pieces of its lane
                if( turns )
                {
                    if( leg.lanes.count( leg.way.size() - 2 ) )
                        leg.way.pop_back();
                    else
                        leg.lanes.insert( leg.way.size() - 1 );

                    leg.way.push_back( on->B == spot.lane->A ? on->B : on->A );
                }

                if( on == spot.lane && leg.lanes.count( leg.way.size() - 2 ) )
                {
                    leg.way.back() = at;
                }
                else
                {
                    if( turns || on == spot.lane )
                        leg.lanes.insert( leg.way.size() - 1 );

                    leg.way.push_back( at );
                }

                on = spot.lane;
            }
            else
            {
                on.reset();
                leg.way.push_back( spot.pos );
            }

            if( back )
                leg.way.insert( leg.way.end(), stretch.bend.rbegin(), stretch.bend.rend() );
            else
                leg.way.insert( leg.way.end(), stretch.bend.begin(), stretch.bend.end() );
        }

        const auto& [s, back] = chain.back();
        const int   ends[2] = { chain.front().second ? one.b : one.a, back ? tree.stretches[s].a : tree.stretches[s].b };

        leg.way.push_back( tree.spots[ends[1]].pos );

        for( int end : { 0, 1 } )
        {
            const SPOT& spot = tree.spots[ends[end]];

            if( !spot.pin && std::ranges::none_of( sketch.vias, [&]( const PLAN_VIA& v ) { return v.spot == ends[end]; } ) )
                sketch.vias.push_back( { ends[end], legs.size(), end, spot.via ? NONE : leg.layer, spot.via ? aMesh.ViaAt( VECTOR2I( spot.pos ), aVia ) / 2.0 : leg.width / 2 } );
        }

        legs.push_back( leg );
    }

    sketch.Lay( fixed );

    for( int round = 0; round < PULL_ROUNDS; ++round )
    {
        sketch.Spread( true );
        sketch.Lay( fixed );
    }

    for( int round = 0; round < SPREAD_ROUNDS && sketch.Spread( false ); ++round )
    {
        sketch.Lay( fixed );
    }

    std::vector<LAYER_MAP>&              maps = sketch.maps;
    const std::vector<std::vector<int>>& on = sketch.on;

    // Where lanes at multiples of 45 degrees are short of room, they share what there is and stay in order
    for( LEG& leg : legs )
    {
        const LAYER_MAP& map = maps[leg.layer];

        for( size_t g = 0; g < leg.gates.size(); ++g )
        {
            const BODY&  a = map.bodies[map.edges[leg.gates[g]].first];
            const BODY&  b = map.bodies[map.edges[leg.gates[g]].second];
            const double need = leg.rooms[0][g] + leg.rooms[1][g];
            double       has = 0;

            for( int d = 0; d < 4; ++d )
            {
                const VECTOR2D n = normal( d );
                has = std::max( has, std::abs( n.Dot( b.pos - a.pos ) ) - a.Reach( n ) - b.Reach( n ) );
            }

            if( has < need )
            {
                leg.rooms[0][g] *= has / need;
                leg.rooms[1][g] *= has / need;
            }
        }
    }

    std::vector<char> drawn( legs.size(), 0 );

    for( int round = 0; round < ROUNDS; ++round )
    {
        for( size_t l = 0; l < maps.size(); ++l )
        {
            DRAWER drawer( maps[l], legs, aClearance, sketch.pitch );

            for( int i : on[l] )
                drawn[i] = drawer.Draw( i, round > 0 );
        }
    }

    std::vector<DRAWN_LINK> out( aLinks.size() );

    for( size_t i = 0; i < aLinks.size(); ++i )
        out[i].drawn = aPlans[i].found;

    for( size_t i = 0; i < legs.size(); ++i )
    {
        DRAWN_LINK&      link = out[legs[i].link];
        DRAWN_LINK::RUN  run{ legs[i].layer, {} };

        link.drawn &= drawn[i];

        if( drawn[i] )
            link.missing = std::max( link.missing, int( DRAWER( maps[legs[i].layer], legs, aClearance, sketch.pitch ).Missing( int( i ) ) ) );

        for( const VECTOR2D& p : legs[i].drawn )
            run.points.emplace_back( KiROUND( p ) );

        link.runs.push_back( run );

        for( const PLAN_VIA& via : sketch.vias )
        {
            const VECTOR2I& at = sketch.at( via );

            if( via.layer == NONE && ( at == legs[i].way.front() || at == legs[i].way.back() ) )
                link.vias.push_back( at );
        }
    }

    return out;
}
