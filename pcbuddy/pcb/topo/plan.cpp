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

#include <pcbuddy/pcb/topo/plan.h>
#include <pcbuddy/pcb/topo/topo_mesh.h>

#include <board.h>
#include <board_design_settings.h>
#include <netclass.h>
#include <pad.h>
#include <project/net_settings.h>
#include <zone.h>

#include <algorithm>
#include <limits>
#include <map>
#include <queue>
#include <set>


namespace
{
constexpr int ROUNDS = 3; ///< negotiation rounds

struct LINK
{
    int      net;
    VECTOR2I a;
    VECTOR2I b;
    int      width;

    double length() const { return ( b - a ).EuclideanNorm(); }
};

double cross( const VECTOR2I& aD, const VECTOR2I& aP )
{
    return double( aD.x ) * aP.y - double( aD.y ) * aP.x;
}


/// The nets sorted by their place across aDir, measured from aOrigin, ascending.
std::vector<int> byPlace( const std::vector<int>& aNets, const std::vector<VECTOR2I>& aPins, const VECTOR2I& aOrigin,
                          const VECTOR2I& aDir )
{
    std::vector<int> idx( aNets.size() );

    for( size_t i = 0; i < idx.size(); ++i )
        idx[i] = int( i );

    std::sort( idx.begin(), idx.end(),
               [&]( int p, int q ) { return cross( aDir, aPins[p] - aOrigin ) < cross( aDir, aPins[q] - aOrigin ); } );

    std::vector<int> result;

    for( int i : idx )
        result.push_back( aNets[i] );

    return result;
}
} // namespace


std::vector<BUNDLE> FindBundles( BOARD& aBoard, int aReach, int aMinLink, size_t aMinGroup )
{
    std::set<int> planes;

    for( ZONE* zone : aBoard.Zones() )
        planes.insert( zone->GetNetCode() );

    int width = aBoard.GetDesignSettings().m_NetSettings->GetDefaultNetclass()->GetTrackWidth();

    std::map<int, std::set<std::pair<int, int>>> pins;

    for( PAD* pad : aBoard.GetPads() )
    {
        if( pad->GetNetCode() > 0 && !planes.count( pad->GetNetCode() ) )
            pins[pad->GetNetCode()].insert( { pad->GetPosition().x, pad->GetPosition().y } );
    }

    // Each net's pads joined by a minimum spanning tree: its links
    std::vector<LINK> links;

    for( const auto& [net, set] : pins )
    {
        std::vector<VECTOR2I> p;

        for( const auto& [x, y] : set )
            p.emplace_back( x, y );

        std::vector<bool> in( p.size(), false );
        in[0] = true;

        for( size_t k = 1; k < p.size(); ++k )
        {
            double best = std::numeric_limits<double>::max();
            size_t bi = 0, bj = 0;

            for( size_t i = 0; i < p.size(); ++i )
            {
                for( size_t j = 0; j < p.size(); ++j )
                {
                    if( in[i] && !in[j] && ( p[i] - p[j] ).EuclideanNorm() < best )
                    {
                        best = ( p[i] - p[j] ).EuclideanNorm();
                        bi = i;
                        bj = j;
                    }
                }
            }

            in[bj] = true;

            if( best >= aMinLink )
                links.push_back( { net, p[bi], p[bj], width } );
        }
    }

    std::sort( links.begin(), links.end(), []( const LINK& a, const LINK& b ) { return a.length() > b.length(); } );

    std::vector<bool>   used( links.size(), false );
    std::vector<BUNDLE> result;

    for( size_t s = 0; s < links.size(); ++s )
    {
        if( used[s] )
            continue;

        const LINK&       seed = links[s];
        std::vector<LINK> group = { seed };
        std::vector<int>  member = { int( s ) };

        for( size_t k = s + 1; k < links.size(); ++k )
        {
            LINK l = links[k];

            if( used[k] || std::any_of( group.begin(), group.end(), [&]( const LINK& g ) { return g.net == l.net; } ) )
                continue;

            // Either way round, both ends must lie near the seed's
            if( ( l.a - seed.a ).EuclideanNorm() + ( l.b - seed.b ).EuclideanNorm()
                > ( l.b - seed.a ).EuclideanNorm() + ( l.a - seed.b ).EuclideanNorm() )
                std::swap( l.a, l.b );

            if( ( l.a - seed.a ).EuclideanNorm() <= aReach && ( l.b - seed.b ).EuclideanNorm() <= aReach )
            {
                group.push_back( l );
                member.push_back( int( k ) );
            }
        }

        if( group.size() < aMinGroup )
            continue;

        for( int m : member )
            used[m] = true;

        BUNDLE b;
        VECTOR2I d = seed.b - seed.a;

        std::vector<int>      nets;
        std::vector<VECTOR2I> starts, ends;
        std::map<int, LINK>   byNet;

        for( const LINK& l : group )
        {
            nets.push_back( l.net );
            starts.push_back( l.a );
            byNet[l.net] = l;
        }

        b.nets = byPlace( nets, starts, seed.a, d );

        for( int n : b.nets )
        {
            b.from.push_back( byNet[n].a );
            b.to.push_back( byNet[n].b );
            b.width.push_back( byNet[n].width );
        }

        result.push_back( b );
    }

    return result;
}


std::vector<TOPO_PLAN> PlanBundles( const TOPO_MESH& aMesh, const std::vector<BUNDLE>& aBundles, int aClearance )
{
    const std::vector<TOPO_NODE>&           nodes = aMesh.Nodes();
    const std::vector<TOPO_EDGE>&           edges = aMesh.Edges();
    const std::vector<std::array<int, 3>>&  tris = aMesh.Triangles();
    const int                               layers = aMesh.LayerCount();

    std::map<std::pair<int, int>, int> nodeAt;
    std::map<std::pair<int, int>, int> edgeOf;

    for( int i = 0; i < int( nodes.size() ); ++i )
        nodeAt[{ nodes[i].pos.x, nodes[i].pos.y }] = i;

    for( int i = 0; i < int( edges.size() ); ++i )
        edgeOf[{ edges[i].a, edges[i].b }] = i;

    // Each triangle's three edges, each edge's triangles, each node's triangles
    std::vector<std::array<int, 3>> triEdges( tris.size() );
    std::vector<std::vector<int>>   edgeTris( edges.size() );
    std::vector<std::vector<int>>   nodeTris( nodes.size() );
    std::vector<VECTOR2D>           centre( tris.size() );

    for( int t = 0; t < int( tris.size() ); ++t )
    {
        for( int i = 0; i < 3; ++i )
        {
            int a = tris[t][i], b = tris[t][( i + 1 ) % 3];

            triEdges[t][i] = edgeOf[{ std::min( a, b ), std::max( a, b ) }];
            edgeTris[triEdges[t][i]].push_back( t );
            nodeTris[a].push_back( t );
            centre[t] += VECTOR2D( nodes[a].pos ) / 3.0;
        }
    }

    std::vector<int64_t> demand( edges.size() * layers, 0 );
    std::vector<double>  history( edges.size() * layers, 0.0 );

    struct ROUTE
    {
        int              layer = 0;
        std::vector<int> tris;
        std::vector<int> crossed;
        int64_t          need = 0;
    };

    std::vector<ROUTE>     routes( aBundles.size() );
    std::vector<TOPO_PLAN> plans( aBundles.size() );

    auto needOf = [&]( const BUNDLE& aBundle )
    {
        int64_t need = aClearance;

        for( int w : aBundle.width )
            need += w + aClearance;

        return need;
    };

    auto route = [&]( size_t aIndex ) -> ROUTE
    {
        const BUNDLE& bundle = aBundles[aIndex];
        ROUTE         best;
        double        bestCost = std::numeric_limits<double>::max();
        size_t        mid = bundle.nets.size() / 2;
        auto          from = nodeAt.find( { bundle.from[mid].x, bundle.from[mid].y } );
        auto          to = nodeAt.find( { bundle.to[mid].x, bundle.to[mid].y } );

        if( from == nodeAt.end() || to == nodeAt.end() )
            return best;

        // Edges at the bundle's own pins are where its order is set, so they need not hold the bundle
        std::set<int> pinNodes;

        for( size_t i = 0; i < bundle.nets.size(); ++i )
        {
            for( const VECTOR2I& p : { bundle.from[i], bundle.to[i] } )
            {
                auto it = nodeAt.find( { p.x, p.y } );

                if( it != nodeAt.end() )
                    pinNodes.insert( it->second );
            }
        }

        int64_t need = needOf( bundle );
        std::set<int> ownNets( bundle.nets.begin(), bundle.nets.end() );

        for( int layer = 0; layer < layers; ++layer )
        {
            // The bundle runs on a layer its pins have copper on, so its lanes can start and end there
            bool reachable = true;

            for( int n : pinNodes )
                reachable &= nodes[n].layers.Contains( aMesh.LayerId( layer ) );

            if( !reachable )
                continue;

            std::vector<double> cost( tris.size(), std::numeric_limits<double>::max() );
            std::vector<int>    prevTri( tris.size(), -1 ), prevEdge( tris.size(), -1 );

            using Q = std::pair<double, int>;
            std::priority_queue<Q, std::vector<Q>, std::greater<Q>> queue;

            for( int t : nodeTris[from->second] )
            {
                cost[t] = 0;
                queue.push( { 0, t } );
            }

            int goal = -1;

            while( !queue.empty() )
            {
                auto [c, t] = queue.top();
                queue.pop();

                if( c > cost[t] )
                    continue;

                if( std::count( nodeTris[to->second].begin(), nodeTris[to->second].end(), t ) )
                {
                    goal = t;
                    break;
                }

                for( int e : triEdges[t] )
                {
                    bool free = pinNodes.count( edges[e].a ) || pinNodes.count( edges[e].b );
                    int  gap = aMesh.Gap( e, layer );

                    if( aMesh.Blocked( e, layer, ownNets ) )
                        continue;

                    size_t slot = size_t( e ) * layers + layer;
                    double over = free ? 0 : std::max<int64_t>( 0, demand[slot] + need - gap ) / double( need );

                    for( int u : edgeTris[e] )
                    {
                        double next = c + ( centre[u] - centre[t] ).EuclideanNorm() * ( 1 + 4 * over + history[slot] );

                        if( u != t && next < cost[u] )
                        {
                            cost[u] = next;
                            prevTri[u] = t;
                            prevEdge[u] = e;
                            queue.push( { next, u } );
                        }
                    }
                }
            }

            if( goal < 0 || cost[goal] >= bestCost )
                continue;

            bestCost = cost[goal];
            best = ROUTE();
            best.layer = layer;
            best.need = need;

            for( int t = goal; t >= 0; t = prevTri[t] )
            {
                best.tris.push_back( t );

                if( prevEdge[t] >= 0 )
                    best.crossed.push_back( prevEdge[t] );
            }

            std::reverse( best.tris.begin(), best.tris.end() );
            std::reverse( best.crossed.begin(), best.crossed.end() );
        }

        return best;
    };

    for( int round = 0; round < ROUNDS; ++round )
    {
        for( size_t b = 0; b < aBundles.size(); ++b )
        {
            for( int e : routes[b].crossed )
                demand[size_t( e ) * layers + routes[b].layer] -= routes[b].need;

            routes[b] = route( b );

            for( int e : routes[b].crossed )
                demand[size_t( e ) * layers + routes[b].layer] += routes[b].need;
        }

        for( size_t s = 0; s < demand.size(); ++s )
        {
            int over = int( demand[s] ) - aMesh.Gap( int( s / layers ), int( s % layers ) );

            if( demand[s] > 0 && over > 0 )
                history[s] += 0.5;
        }
    }

    for( size_t b = 0; b < aBundles.size(); ++b )
    {
        const BUNDLE& bundle = aBundles[b];
        const ROUTE&  r = routes[b];

        if( r.crossed.empty() )
            continue;

        // Order at the finish, from the pins there; where it differs from the start one swap is placed
        size_t           mid = bundle.nets.size() / 2;
        // Left and right are by the line from the start pins to the finish pins; the first and last hops
        // of the path wander inside a pin's fan of triangles and say nothing of the heading
        VECTOR2I         heading = bundle.to[mid] - bundle.from[mid];
        std::vector<int> finish = byPlace( bundle.nets, bundle.to, bundle.to[mid], heading );
        std::vector<int> start = byPlace( bundle.nets, bundle.from, bundle.from[mid], heading );
        bool             swap = finish != start;
        size_t           at = r.crossed.size() / 2;

        if( swap )
        {
            plans[b].vias.push_back( { r.tris[at], r.layer, r.layer == 0 ? layers - 1 : 0, finish } );
        }

        for( size_t i = 0; i < r.crossed.size(); ++i )
        {
            const TOPO_EDGE& e = edges[r.crossed[i]];
            VECTOR2I         travel( centre[r.tris[i + 1]] - centre[r.tris[i]] );
            VECTOR2I         along = nodes[e.b].pos - nodes[e.a].pos;
            std::vector<int> order = swap && i >= at ? finish : start;

            // The lists run right to left of the travel, so against the edge when it points right
            if( cross( travel, along ) < 0 )
                std::reverse( order.begin(), order.end() );

            plans[b].steps.push_back( { r.crossed[i], r.layer, order } );
        }
    }

    return plans;
}
