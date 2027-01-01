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

#include <pcbuddy/pcb/topo/room_map.h>

#include <pcbuddy/pcb/topo/topo_mesh.h>

#include <algorithm>
#include <limits>
#include <queue>

// Windows headers define these as empty macros
#undef near
#undef far

namespace
{
constexpr int    LAY_ROUNDS = 4;       ///< times each bus looks for a road again, now that the others have theirs
constexpr double VIA_LENGTH = 8000000; ///< a layer change counts as this much road, in nm

/// How much longer a road counts where none of the bus has room
constexpr double FULL = 4.0;

constexpr double OFF_ROAD = 5; ///< how much longer a way counts beside the roads given to its nets

/// Added to the ways a pin does not take because it hangs on a neighbour, in nm: farther than any way on a board
constexpr double HANGING = 1e9;

constexpr double NO_WAY = std::numeric_limits<double>::max();
} // namespace


ROOM_MAP::ROOM_MAP( const TOPO_MESH& aMesh, int aClearance, int aWidth, const std::vector<bool>& aPlane,
                    const std::vector<GIVEN_ROAD>& aGiven ) :
        m_mesh( aMesh ),
        m_layers( aMesh.LayerCount() ),
        m_room( aMesh.Edges().size() * aMesh.LayerCount(), 0 ),
        m_beside( aMesh.Edges().size() ),
        m_around( aMesh.Nodes().size() )
{
    for( int e = 0; e < int( aMesh.Edges().size() ); ++e )
    {
        const TOPO_EDGE& edge = aMesh.Edges()[e];
        m_edgeOf[std::minmax( edge.a, edge.b )] = e;

        for( int layer = 0; layer < m_layers; ++layer )
        {
            if( ( layer < int( aPlane.size() ) && aPlane[layer] ) || aMesh.Blocked( e, layer ) )
                continue;

            m_room[e * m_layers + layer] = std::max( 0, ( aMesh.Gap( e, layer ) - aClearance ) / ( aWidth + aClearance ) );
        }
    }

    for( const GIVEN_ROAD& road : aGiven )
    {
        ROAD on{ { road.nets.begin(), road.nets.end() }, {}, {} };

        for( const GIVEN_ROAD::LEG& leg : road.legs )
        {
            for( int s = 0; s < leg.line.SegmentCount(); ++s )
                on.line.push_back( leg.line.CSegment( s ) );
        }

        for( PLACE place = 0; place < int( m_room.size() ); ++place )
        {
            const TOPO_EDGE& edge = aMesh.Edges()[place / m_layers];
            const SEG        seg( aMesh.Nodes()[edge.a].pos, aMesh.Nodes()[edge.b].pos );

            if( std::ranges::any_of( road.legs, [&]( const GIVEN_ROAD::LEG& leg )
                                     {
                                         return leg.layer == aMesh.LayerId( place % m_layers )
                                                && leg.Crosses( seg, road.Reach( aWidth, aClearance ) );
                                     } ) )
            {
                on.places.push_back( place );
            }
        }

        m_given.push_back( std::move( on ) );
    }

    for( int n = 0; n < int( aMesh.Nodes().size() ); ++n )
        m_nodeAt[{ aMesh.Nodes()[n].pos.x, aMesh.Nodes()[n].pos.y }] = n;

    for( const std::array<int, 3>& t : aMesh.Triangles() )
    {
        for( int k : { 0, 1, 2 } )
        {
            const int own = m_edgeOf.at( std::minmax( t[k], t[( k + 1 ) % 3] ) );

            m_around[t[( k + 2 ) % 3]].push_back( own );
            m_beside[own].push_back( m_edgeOf.at( std::minmax( t[( k + 1 ) % 3], t[( k + 2 ) % 3] ) ) );
            m_beside[own].push_back( m_edgeOf.at( std::minmax( t[( k + 2 ) % 3], t[k] ) ) );
        }
    }
}


VECTOR2D ROOM_MAP::middle( int aEdge ) const
{
    const TOPO_EDGE& e = m_mesh.Edges()[aEdge];
    return ( VECTOR2D( m_mesh.Nodes()[e.a].pos ) + VECTOR2D( m_mesh.Nodes()[e.b].pos ) ) / 2.0;
}


double ROOM_MAP::toPin( PLACE aPlace, const VECTOR2I& aPin ) const
{
    return ( middle( aPlace / m_layers ) - VECTOR2D( aPin ) ).EuclideanNorm();
}


double ROOM_MAP::toRoad( const std::vector<int>& aNets, const VECTOR2I& aPin ) const
{
    double nearest = NO_WAY;

    for( const ROAD& road : m_given )
    {
        if( std::ranges::none_of( aNets, [&]( int n ) { return road.nets.count( n ) > 0; } ) )
            continue;

        for( const SEG& seg : road.line )
            nearest = std::min( nearest, double( seg.Distance( aPin ) ) );
    }

    return nearest < NO_WAY ? nearest : 0;
}


std::vector<ROOM_MAP::PLACE> ROOM_MAP::exits( const VECTOR2I& aPin ) const
{
    std::vector<PLACE> out;
    auto               node = m_nodeAt.find( { aPin.x, aPin.y } );

    if( node == m_nodeAt.end() )
        return out;

    for( int edge : m_around[node->second] )
    {
        for( int layer = 0; layer < m_layers; ++layer )
        {
            if( m_mesh.Nodes()[node->second].layers.Contains( m_mesh.LayerId( layer ) ) && m_room[edge * m_layers + layer] )
                out.push_back( edge * m_layers + layer );
        }
    }

    return out;
}


void ROOM_MAP::search( const std::vector<VECTOR2I>& aFrom, const std::vector<VECTOR2I>& aTo, bool aAll, const std::vector<int>& aNets,
                       const std::vector<int>& aUsed, WAYS& aWays, bool aByRoad ) const
{
    using ENTRY = std::pair<double, PLACE>;
    std::priority_queue<ENTRY, std::vector<ENTRY>, std::greater<ENTRY>> open;

    const int           lanes = int( aNets.size() );
    std::vector<double> off; ///< per place, how much longer it counts; empty with no road given

    for( const ROAD& road : m_given )
    {
        if( !aByRoad || std::ranges::none_of( aNets, [&]( int n ) { return road.nets.count( n ) > 0; } ) )
            continue;

        if( off.empty() )
            off.assign( m_room.size(), OFF_ROAD );

        for( PLACE place : road.places )
            off[place] = 1;
    }

    aWays.length.resize( m_room.size(), NO_WAY );
    aWays.before.resize( m_room.size(), -1 );

    // The search before left its ways only where it came
    for( PLACE place : aWays.reached )
        aWays.length[place] = NO_WAY;

    aWays.reached.clear();

    auto reach = [&]( PLACE aPlace, double aAt, PLACE aBeforeIt )
    {
        if( m_room[aPlace] && aAt < aWays.length[aPlace] )
        {
            if( aWays.length[aPlace] == NO_WAY )
                aWays.reached.push_back( aPlace );

            aWays.length[aPlace] = aAt;
            aWays.before[aPlace] = aBeforeIt;
            open.push( { aAt, aPlace } );
        }
    };

    for( const VECTOR2I& pin : aFrom )
    {
        for( PLACE place : exits( pin ) )
            reach( place, toPin( place, pin ), -1 );
    }

    std::multimap<PLACE, std::pair<size_t, double>> finish; ///< by place, a pin it is an exit of and the way on to it
    std::vector<double>                             ways;   ///< to each pin with an exit, as far as known

    for( const VECTOR2I& pin : aTo )
    {
        const std::vector<PLACE> out = exits( pin );

        for( PLACE place : out )
            finish.emplace( place, std::make_pair( ways.size(), toPin( place, pin ) ) );

        if( !out.empty() )
            ways.push_back( NO_WAY );
    }

    double enough = ways.empty() ? 0 : NO_WAY; ///< nothing farther than this is on the way to a pin asked for

    while( !open.empty() )
    {
        auto [at, place] = open.top();
        open.pop();

        if( at > enough )
            break;

        if( at > aWays.length[place] )
            continue;

        for( auto [it, end] = finish.equal_range( place ); it != end; ++it )
        {
            double& way = ways[it->second.first];
            way = std::min( way, at + it->second.second );
            enough = aAll ? std::ranges::max( ways ) : std::ranges::min( ways );
        }

        const int edge = place / m_layers;
        const int layer = place % m_layers;

        for( int next : m_beside[edge] )
        {
            const PLACE to = next * m_layers + layer;
            const int   over = std::clamp( aUsed[to] + lanes - m_room[to], 0, lanes );

            reach( to, at + ( middle( next ) - middle( edge ) ).EuclideanNorm() * ( 1 + FULL * over / lanes ) * ( off.empty() ? 1 : off[to] ), place );
        }

        for( int other = 0; other < m_layers; ++other )
        {
            if( other != layer )
                reach( edge * m_layers + other, at + VIA_LENGTH, place );
        }
    }
}


void ROOM_MAP::Lay( const std::vector<BUNDLE>& aBuses )
{
    std::vector<int>    used( m_room.size(), 0 );
    WAYS                ways;

    m_roads.assign( aBuses.size(), {} );

    for( int round = 0; round < LAY_ROUNDS; ++round )
    {
        for( size_t i = 0; i < aBuses.size(); ++i )
        {
            const BUNDLE& bus = aBuses[i];
            const int     lanes = int( bus.nets.size() );
            ROAD&         road = m_roads[i];

            for( PLACE place : road.places )
                used[place] -= lanes;

            road = { { bus.nets.begin(), bus.nets.end() }, {}, {} };
            search( bus.from, bus.to, false, bus.nets, used, ways );

            double best = NO_WAY;
            PLACE  last = -1;

            for( const VECTOR2I& pin : bus.to )
            {
                for( PLACE place : exits( pin ) )
                {
                    if( ways.length[place] < NO_WAY && ways.length[place] + toPin( place, pin ) < best )
                    {
                        best = ways.length[place] + toPin( place, pin );
                        last = place;
                    }
                }
            }

            for( ; last >= 0; last = ways.before[last] )
            {
                road.places.push_back( last );
                used[last] += lanes;
            }
        }
    }
}


std::vector<double> ROOM_MAP::Lengths( const std::vector<int>& aNets, const std::vector<VECTOR2I>& aFrom,
                                       const std::vector<std::vector<VECTOR2I>>& aTo )
{
    std::vector<int> used( m_room.size(), 0 );

    for( const ROAD& road : m_roads )
    {
        const int lanes = int( std::count_if( road.nets.begin(), road.nets.end(),
                                              [&]( int n ) { return std::find( aNets.begin(), aNets.end(), n ) == aNets.end(); } ) );

        for( PLACE place : road.places )
            used[place] += lanes;
    }

    std::vector<VECTOR2I> all;

    for( const std::vector<VECTOR2I>& pins : aTo )
        all.insert( all.end(), pins.begin(), pins.end() );

    search( aFrom, all, true, aNets, used, m_ways );

    const bool given = std::ranges::any_of( m_given, [&]( const ROAD& road )
                                            { return std::ranges::any_of( aNets, [&]( int n ) { return road.nets.count( n ) > 0; } ); } );

    if( given )
        search( aFrom, all, true, aNets, used, m_direct, false );

    // Pins nearer to each other than to their road are joined past it
    auto near = [&]( const VECTOR2I& aA, const VECTOR2I& aB )
    {
        return ( aA - aB ).EuclideanNorm() < std::max( toRoad( aNets, aA ), toRoad( aNets, aB ) );
    };

    // One with such a neighbour closer to the road hangs on it, so one way from the road serves them all
    auto hangs = [&]( const VECTOR2I& aPin )
    {
        const double own = toRoad( aNets, aPin );

        return std::ranges::any_of( aTo, [&]( const std::vector<VECTOR2I>& aPins )
                { return std::ranges::any_of( aPins, [&]( const VECTOR2I& aOther )
                                              { return toRoad( aNets, aOther ) < own && ( aOther - aPin ).EuclideanNorm() < own; } ); } );
    };

    const bool fromHangs = std::ranges::all_of( aFrom, hangs );

    std::vector<double> out;

    for( const std::vector<VECTOR2I>& pins : aTo )
    {
        double best = NO_WAY;

        for( const VECTOR2I& pin : pins )
        {
            // Pins beside each other are joined straight
            for( const VECTOR2I& from : aFrom )
            {
                auto a = m_nodeAt.find( { from.x, from.y } ), b = m_nodeAt.find( { pin.x, pin.y } );

                if( a != m_nodeAt.end() && b != m_nodeAt.end() && m_edgeOf.count( std::minmax( a->second, b->second ) ) )
                    best = std::min( best, double( ( from - pin ).EuclideanNorm() ) );
            }

            const bool                 beside = std::ranges::any_of( aFrom, [&]( const VECTOR2I& from ) { return near( from, pin ); } );
            const std::vector<double>& way = given && beside ? m_direct.length : m_ways.length;
            const double               extra = !beside && ( fromHangs || hangs( pin ) ) ? HANGING : 0;

            for( PLACE place : exits( pin ) )
            {
                if( way[place] < NO_WAY )
                    best = std::min( best, way[place] + toPin( place, pin ) + extra );
            }
        }

        out.push_back( best );
    }

    return out;
}
