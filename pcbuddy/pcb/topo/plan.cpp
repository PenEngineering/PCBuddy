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
#include <footprint.h>
#include <netclass.h>
#include <pad.h>
#include <project/net_settings.h>
#include <trigo.h>
#include <zone.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <queue>
#include <set>

// Windows headers define these as macros
#undef far
#undef small


namespace
{
constexpr int ROUNDS = 3; ///< negotiation rounds
constexpr double VIA_COST = 1500000; ///< a layer change costs as much as this much path, in nm
constexpr double FAN_ANGLE = M_PI / 4; ///< the links of a fan head within this of each other
constexpr size_t SMALL_PART_PADS = 2; ///< a resistor or capacitor: its pads make rows only with their neighbours'
constexpr size_t BUS_PARTS = 3; ///< nets that have this many parts in common are one bus
constexpr double ROW_GAP = 2500000; ///< two-pin parts this near stand in one row, in nm (two 1.27 mm pitches)
constexpr double HUB_COST = 0.3; ///< what the way back to the main part counts, against the length of the new piece

constexpr double UNSHARED = 1e9; ///< added between parts of a bus that no net joins, in nm: farther than any way on a board

constexpr double JOINED = -1; ///< the way between pins that copper joins already: nearer than any other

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


int NetWidth( BOARD& aBoard, int aNet )
{
    return aBoard.GetDesignSettings().m_NetSettings->GetEffectiveNetClass( aBoard.FindNet( aNet )->GetNetname() )->GetTrackWidth();
}


int UsualWidth( const std::vector<BUNDLE>& aLinks )
{
    std::map<int, size_t> count;

    for( const BUNDLE& link : aLinks )
        ++count[link.width[0]];

    const auto most = std::ranges::max_element( count, {}, []( const auto& aOne ) { return aOne.second; } );
    return most == count.end() ? 0 : most->first;
}


std::vector<BUNDLE> FindBundles( BOARD& aBoard, int aReach, int aMinLink, size_t aMinGroup, size_t aMaxGroup, int aFar )
{
    std::set<int> planes;

    for( ZONE* zone : aBoard.Zones() )
        planes.insert( zone->GetNetCode() );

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
                links.push_back( { net, p[bi], p[bj], NetWidth( aBoard, net ) } );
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
        int               fanSide = -1;

        for( size_t k = s + 1; k < links.size() && group.size() < aMaxGroup; ++k )
        {
            LINK l = links[k];

            if( used[k] || std::any_of( group.begin(), group.end(), [&]( const LINK& g ) { return g.net == l.net; } ) )
                continue;

            // Either way round, both ends must lie near the seed's
            if( ( l.a - seed.a ).EuclideanNorm() + ( l.b - seed.b ).EuclideanNorm()
                > ( l.b - seed.a ).EuclideanNorm() + ( l.a - seed.b ).EuclideanNorm() )
                std::swap( l.a, l.b );

            double nearA = ( l.a - seed.a ).EuclideanNorm(), nearB = ( l.b - seed.b ).EuclideanNorm();
            VECTOR2D u( seed.b - seed.a ), v( l.b - l.a );
            bool     sameWay = u.Dot( v ) >= std::cos( FAN_ANGLE ) * u.EuclideanNorm() * v.EuclideanNorm();
            // A fan shares one end, the one its first member shares, and spreads at the other
            int      side = nearA <= aReach && nearB <= aFar ? 0 : nearB <= aReach && nearA <= aFar ? 1 : -1;
            bool     fan = aFar > aReach && sameWay && side >= 0 && ( fanSide < 0 || side == fanSide );

            if( ( nearA <= aReach && nearB <= aReach ) || fan )
            {
                if( fan && ( nearA > aReach || nearB > aReach ) )
                    fanSide = side;

                group.push_back( l );
                member.push_back( int( k ) );
            }
        }

        if( group.size() < aMinGroup )
            continue;

        for( int m : member )
            used[m] = true;

        // The shared end of a fan is its start: its lanes part towards the finish
        if( fanSide == 1 )
        {
            for( LINK& l : group )
                std::swap( l.a, l.b );
        }

        const LINK& head = group.front();
        BUNDLE      b;
        VECTOR2I    d = head.b - head.a;

        std::vector<int>      nets;
        std::vector<VECTOR2I> starts, ends;
        std::map<int, LINK>   byNet;

        for( const LINK& l : group )
        {
            nets.push_back( l.net );
            starts.push_back( l.a );
            byNet[l.net] = l;
        }

        b.nets = byPlace( nets, starts, head.a, d );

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


std::vector<BUNDLE> FindBuses( BOARD& aBoard, const PART_LENGTHS& aLengths, const std::optional<BOX2I>& aWindow )
{
    std::set<int> planes;

    for( ZONE* zone : aBoard.Zones() )
        planes.insert( zone->GetNetCode() );

    // Each pad's row: the side of its part it is nearest, in the part's own frame.  A small part's pads
    // take their rows from the small parts around them instead
    std::vector<PAD*>   pads;
    std::vector<int>    row;
    std::vector<size_t> small;
    int                 rows = 0;

    for( FOOTPRINT* fp : aBoard.Footprints() )
    {
        std::vector<VECTOR2I> local;
        BOX2I                 box;

        for( PAD* pad : fp->Pads() )
        {
            VECTOR2I p = pad->GetPosition() - fp->GetPosition();
            RotatePoint( p, -fp->GetOrientation() );

            if( local.empty() )
                box = BOX2I( p, VECTOR2I( 0, 0 ) );
            else
                box.Merge( p );

            local.push_back( p );
        }

        bool isSmall = local.size() <= SMALL_PART_PADS;

        for( size_t i = 0; i < local.size(); ++i )
        {
            const int off[4] = { local[i].x - box.GetLeft(), box.GetRight() - local[i].x,
                                 local[i].y - box.GetTop(), box.GetBottom() - local[i].y };

            if( isSmall )
                small.push_back( pads.size() );

            row.push_back( isSmall ? -1 : rows + int( std::min_element( off, off + 4 ) - off ) );
            pads.push_back( fp->Pads()[i] );
        }

        rows += isSmall ? 0 : 4;
    }

    const int bigRows = rows;

    for( size_t s : small )
    {
        if( row[s] >= 0 )
            continue;

        std::vector<size_t> open = { s };
        row[s] = rows;

        while( !open.empty() )
        {
            size_t a = open.back();
            open.pop_back();

            for( size_t b : small )
            {
                if( row[b] < 0 && ( pads[a]->GetPosition() - pads[b]->GetPosition() ).EuclideanNorm() <= ROW_GAP )
                {
                    row[b] = rows;
                    open.push_back( b );
                }
            }
        }

        ++rows;
    }

    std::map<int, std::vector<std::pair<VECTOR2I, int>>> pins; ///< per net: place, row
    std::set<std::tuple<int, int, int>>                  seen;

    for( size_t i = 0; i < pads.size(); ++i )
    {
        int      net = pads[i]->GetNetCode();
        VECTOR2I p = pads[i]->GetPosition();

        if( net > 0 && !planes.count( net ) && ( !aWindow || aWindow->Contains( p ) ) && seen.insert( { net, p.x, p.y } ).second )
            pins[net].push_back( { p, row[i] } );
    }

    // The nets of a bus visit the same parts, and side by side only when all do so in the same order: they
    // hang on one tree of parts, grown from the one that serves the most nets by short ways back to it
    auto partOf = [&]( int aRow ) { return aRow < bigRows ? aRow / 4 : aRow; };

    std::map<int, std::set<int>> parts;  ///< per net
    std::map<int, int>           busOf;  ///< per net, the first net of its bus
    std::map<int, int>           served; ///< per part that is not small, how many nets

    for( const auto& [net, p] : pins )
    {
        busOf[net] = net;

        for( const auto& [at, r] : p )
            served[partOf( r )] += parts[net].insert( partOf( r ) ).second && r < bigRows;
    }

    for( const auto& [net, own] : parts )
    {
        for( const auto& [other, theirs] : parts )
        {
            std::vector<int> common;
            std::set_intersection( own.begin(), own.end(), theirs.begin(), theirs.end(), std::back_inserter( common ) );

            if( other >= net || common.size() < BUS_PARTS || busOf[other] == busOf[net] )
                continue;

            for( int from = std::max( busOf[net], busOf[other] ), to = std::min( busOf[net], busOf[other] ); auto& [n, bus] : busOf )
                bus = bus == from ? to : bus;
        }
    }

    // Per bus, how far apart its parts are along its tree
    std::map<int, std::map<std::pair<int, int>, double>> along;

    for( const auto& [first, bus] : busOf )
    {
        if( bus != first )
            continue;

        std::map<int, std::pair<VECTOR2D, int>> sum; ///< per part, the bus's pins on it
        std::map<int, std::map<int, std::vector<VECTOR2I>>> pinsOn; ///< per net, its pins on each part
        std::map<std::pair<int, int>, double>   apart;
        std::vector<int>                        nets;

        for( const auto& [net, p] : pins )
        {
            for( const auto& [at, r] : p )
            {
                if( busOf[net] != bus )
                    break;

                auto& [total, n] = sum[partOf( r )];
                total += VECTOR2D( at );
                ++n;
                pinsOn[net][partOf( r )].push_back( at );
            }

            if( busOf[net] == bus )
                nets.push_back( net );
        }

        for( const auto& [a, pinA] : sum )
        {
            for( const auto& [b, pinB] : sum )
                apart[{ a, b }] = UNSHARED + ( pinA.first / pinA.second - pinB.first / pinB.second ).EuclideanNorm();
        }

        // Two parts are as far apart as their pins on one net are: pins of two nets are never joined
        for( const auto& [net, onPart] : pinsOn )
        {
            std::vector<std::vector<VECTOR2I>> groups;

            for( const auto& [part, at] : onPart )
                groups.push_back( at );

            for( const auto& [a, at] : onPart )
            {
                const std::vector<double> lengths = aLengths ? aLengths( nets, at, groups ) : std::vector<double>();
                size_t                    k = 0;

                for( const auto& [b, pin] : onPart )
                {
                    const double length = aLengths ? lengths[k++]
                                                   : ( sum[a].first / sum[a].second - sum[b].first / sum[b].second ).EuclideanNorm();
                    apart[{ a, b }] = std::min( apart[{ a, b }], length );
                }
            }
        }

        std::map<std::pair<int, int>, double>& tree = along[bus];
        std::vector<int>                       in = { std::max_element( sum.begin(), sum.end(),
                [&]( const auto& a, const auto& b ) { return served[a.first] < served[b.first]; } )->first };

        while( in.size() < sum.size() )
        {
            double best = std::numeric_limits<double>::max();
            int    from = 0, to = 0;

            for( int a : in )
            {
                for( const auto& [b, pin] : sum )
                {
                    const double d = apart[{ a, b }] + HUB_COST * tree[{ in.front(), a }];

                    if( d < best && std::find( in.begin(), in.end(), b ) == in.end() )
                    {
                        best = d;
                        from = a;
                        to = b;
                    }
                }
            }

            for( int a : in )
                tree[{ a, to }] = tree[{ to, a }] = tree[{ a, from }] + apart[{ from, to }];

            in.push_back( to );
        }
    }

    // Pins of a net that touch the same drawn copper are joined by it
    std::map<int, std::vector<std::set<VECTOR2I>>> touching; ///< per net, the pins on each piece of drawn copper

    for( auto& [key, shape] : CopperAreas( aBoard ) )
    {
        for( int o = 0; o < shape.OutlineCount(); ++o )
        {
            const SHAPE_POLY_SET piece( shape.COutline( o ) );
            std::set<VECTOR2I>&  on = touching[key.first].emplace_back();

            for( PAD* pad : pads )
            {
                if( pad->GetNetCode() == key.first && pad->IsOnLayer( key.second )
                    && piece.Collide( pad->GetEffectiveShape( key.second ).get() ) )
                {
                    on.insert( pad->GetPosition() );
                }
            }
        }
    }

    auto joined = [&]( int aNet, const VECTOR2I& aFrom, const VECTOR2I& aTo )
    {
        return std::ranges::any_of( touching[aNet], [&]( const std::set<VECTOR2I>& aOn )
                                                    { return aOn.count( aFrom ) && aOn.count( aTo ); } );
    };

    // Each net's spanning tree links, filed under the two rows they join; a second link of a net between
    // the same rows goes to a bus of its own
    std::map<std::tuple<int, int, int>, std::vector<LINK>> buses;

    for( const auto& [net, p] : pins )
    {
        std::vector<bool>                  in( p.size(), false );
        std::map<std::pair<int, int>, int> count;
        in[0] = true;

        auto far = [&]( const std::pair<VECTOR2I, int>& a, const std::pair<VECTOR2I, int>& b )
        {
            if( joined( net, a.first, b.first ) )
                return std::pair<double, double>( JOINED, 0 );

            return std::pair<double, double>( along[busOf[net]][{ partOf( a.second ), partOf( b.second ) }],
                                              ( a.first - b.first ).EuclideanNorm() );
        };

        for( size_t k = 1; k < p.size(); ++k )
        {
            std::pair<double, double> best( std::numeric_limits<double>::max(), 0 );
            size_t bi = 0, bj = 0;

            for( size_t i = 0; i < p.size(); ++i )
            {
                for( size_t j = 0; j < p.size(); ++j )
                {
                    if( in[i] && !in[j] && far( p[i], p[j] ) < best )
                    {
                        best = far( p[i], p[j] );
                        bi = i;
                        bj = j;
                    }
                }
            }

            in[bj] = true;

            if( best.first == JOINED )
                continue;

            if( p[bi].second > p[bj].second )
                std::swap( bi, bj );

            std::pair<int, int> ends( p[bi].second, p[bj].second );

            buses[{ ends.first, ends.second, count[ends]++ }].push_back( { net, p[bi].first, p[bj].first, NetWidth( aBoard, net ) } );
        }
    }

    std::vector<BUNDLE> result;

    for( const auto& [key, group] : buses )
    {
        std::vector<int>      nets;
        std::vector<VECTOR2I> starts;
        std::map<int, LINK>   byNet;

        for( const LINK& l : group )
        {
            nets.push_back( l.net );
            starts.push_back( l.a );
            byNet[l.net] = l;
        }

        BUNDLE bus;
        bus.nets = byPlace( nets, starts, group.front().a, group.front().b - group.front().a );

        for( int n : bus.nets )
        {
            bus.from.push_back( byNet[n].a );
            bus.to.push_back( byNet[n].b );
            bus.width.push_back( byNet[n].width );
        }

        result.push_back( bus );
    }

    return result;
}


std::vector<TOPO_PLAN> PlanBundles( const TOPO_MESH&aMesh, const std::vector<BUNDLE>& aBundles, int aClearance, int aVia )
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
        int                           layer = 0;
        std::vector<int>              tris;
        std::vector<int>              crossed;
        std::vector<int>              crossLayer; ///< the layer each crossed edge is crossed on
        std::vector<TOPO_PLAN::VIA_AT> changes;  ///< layer changes; .triangle is the triangle, .nets unused
        std::vector<size_t>           changeAt;   ///< crossings made before each change
        int64_t                       need = 0;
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

        // The bundle starts and ends on a layer its pins there have copper on; one net may change layer
        // in a triangle with room for a via
        auto hasCopper = [&]( const std::vector<VECTOR2I>& aPins, int aLayer )
        {
            for( const VECTOR2I& p : aPins )
            {
                auto it = nodeAt.find( { p.x, p.y } );

                if( it == nodeAt.end() || !nodes[it->second].layers.Contains( aMesh.LayerId( aLayer ) ) )
                    return false;
            }

            return true;
        };

        const bool          mayVia = aVia > 0 && bundle.nets.size() == 1 && layers > 1;
        const size_t        states = tris.size() * layers;
        std::vector<double> cost( states, std::numeric_limits<double>::max() );
        std::vector<int>    prevState( states, -1 ), prevEdge( states, -1 );

        using Q = std::pair<double, int>;
        std::priority_queue<Q, std::vector<Q>, std::greater<Q>> queue;

        for( int layer = 0; layer < layers; ++layer )
        {
            if( !hasCopper( bundle.from, layer ) )
                continue;

            for( int t : nodeTris[from->second] )
            {
                cost[size_t( t ) * layers + layer] = 0;
                queue.push( { 0, int( size_t( t ) * layers + layer ) } );
            }
        }

        int goal = -1;

        while( !queue.empty() )
        {
            auto [c, s] = queue.top();
            queue.pop();

            int t = s / layers;
            int layer = s % layers;

            if( c > cost[s] )
                continue;

            if( hasCopper( bundle.to, layer ) && std::count( nodeTris[to->second].begin(), nodeTris[to->second].end(), t ) )
            {
                goal = s;
                break;
            }

            if( mayVia )
            {
                bool room = true;

                for( int e : triEdges[t] )
                {
                    for( int l = 0; l < layers; ++l )
                        room &= !aMesh.Blocked( e, l, ownNets ) && aMesh.Gap( e, l ) >= aVia + 2 * aClearance;
                }

                for( int l = 0; room && l < layers; ++l )
                {
                    size_t u = size_t( t ) * layers + l;

                    if( l != layer && c + VIA_COST < cost[u] )
                    {
                        cost[u] = c + VIA_COST;
                        prevState[u] = s;
                        prevEdge[u] = -2;
                        queue.push( { cost[u], int( u ) } );
                    }
                }
            }

            for( int e : triEdges[t] )
            {
                bool free = pinNodes.count( edges[e].a ) || pinNodes.count( edges[e].b );
                int  gap = aMesh.Gap( e, layer );

                // A gap narrower than the bundle is no way through: its lanes cannot be laid there
                if( aMesh.Blocked( e, layer, ownNets ) || ( !free && gap < need ) )
                    continue;

                size_t slot = size_t( e ) * layers + layer;
                double over = free ? 0 : std::max<int64_t>( 0, demand[slot] + need - gap ) / double( need );

                for( int tu : edgeTris[e] )
                {
                    size_t u = size_t( tu ) * layers + layer;
                    double next = c + ( centre[tu] - centre[t] ).EuclideanNorm() * ( 1 + 4 * over + history[slot] );

                    if( tu != t && next < cost[u] )
                    {
                        cost[u] = next;
                        prevState[u] = s;
                        prevEdge[u] = e;
                        queue.push( { next, int( u ) } );
                    }
                }
            }
        }

        if( goal < 0 )
            return best;

        best.need = need;

        for( int s = goal; s >= 0; s = prevState[s] )
        {
            if( prevEdge[s] == -2 )
            {
                best.changes.push_back( { s / layers, prevState[s] % layers, s % layers, {} } );
                best.changeAt.push_back( best.crossed.size() );
                continue;
            }

            best.tris.push_back( s / layers );

            if( prevEdge[s] >= 0 )
            {
                best.crossed.push_back( prevEdge[s] );
                best.crossLayer.push_back( prevState[s] % layers );
            }
            else
                best.layer = s % layers;
        }

        std::reverse( best.tris.begin(), best.tris.end() );
        std::reverse( best.crossed.begin(), best.crossed.end() );
        std::reverse( best.crossLayer.begin(), best.crossLayer.end() );
        std::reverse( best.changes.begin(), best.changes.end() );
        std::reverse( best.changeAt.begin(), best.changeAt.end() );

        for( size_t& at : best.changeAt )
            at = best.crossed.size() - at;

        return best;
    };

    for( int round = 0; round < ROUNDS; ++round )
    {
        for( size_t b = 0; b < aBundles.size(); ++b )
        {
            for( size_t k = 0; k < routes[b].crossed.size(); ++k )
                demand[size_t( routes[b].crossed[k] ) * layers + routes[b].crossLayer[k]] -= routes[b].need;

            routes[b] = route( b );

            for( size_t k = 0; k < routes[b].crossed.size(); ++k )
                demand[size_t( routes[b].crossed[k] ) * layers + routes[b].crossLayer[k]] += routes[b].need;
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

            plans[b].steps.push_back( { r.crossed[i], r.crossLayer[i], order } );
        }

        plans[b].changes = r.changes;
        plans[b].changeAt = r.changeAt;
    }

    // Bundles crossing the same edge each get a stretch of it, in the order their paths leave each other:
    // +1 when bundle aA's path at its step aI is left of aB's at aJ, looking along aA's way; 0 if they never part
    auto leftOf = [&]( size_t aA, size_t aI, size_t aB, size_t aJ ) -> int
    {
        const ROUTE& A = routes[aA];
        const ROUTE& B = routes[aB];
        bool         same = B.tris[aJ + 1] == A.tris[aI + 1];

        for( int dir : { 1, -1 } )
        {
            for( long k = 1;; ++k )
            {
                long i = long( aI ) + dir * k;
                long j = long( aJ ) + ( same ? dir : -dir ) * k;

                if( i < 0 || j < 0 || i >= long( A.crossed.size() ) || j >= long( B.crossed.size() ) )
                    break;

                if( A.crossed[i] == B.crossed[j] && A.crossLayer[i] == B.crossLayer[j] )
                    continue;

                // They part in the triangle after the last edge they share
                int t = dir > 0 ? A.tris[i] : A.tris[i + 1];

                if( std::count( triEdges[t].begin(), triEdges[t].end(), B.crossed[j] ) == 0 || A.crossed[i] == B.crossed[j] )
                    return 0;

                auto midOf = [&]( int aEdge )
                {
                    return ( VECTOR2D( nodes[edges[aEdge].a].pos ) + VECTOR2D( nodes[edges[aEdge].b].pos ) ) / 2;
                };

                VECTOR2D in = midOf( A.crossed[i - dir] );
                VECTOR2D way = centre[t] - in;
                double   side = way.Cross( midOf( A.crossed[i] ) - in );

                return ( side > 0 ? 1 : -1 ) * dir;
            }
        }

        return 0;
    };

    std::map<std::pair<int, int>, std::vector<std::pair<size_t, size_t>>> users; ///< per edge and layer: bundle, step

    for( size_t b = 0; b < plans.size(); ++b )
    {
        for( size_t i = 0; i < plans[b].steps.size(); ++i )
            users[{ plans[b].steps[i].edge, plans[b].steps[i].layer }].push_back( { b, i } );
    }

    for( auto& [key, list] : users )
    {
        if( list.size() < 2 )
            continue;

        const TOPO_EDGE& e = edges[key.first];
        VECTOR2D         a( nodes[e.a].pos );
        VECTOR2D         along = VECTOR2D( nodes[e.b].pos ) - a;
        VECTOR2D         dir = along.Resize( 1.0 );
        std::vector<int> score( list.size(), 0 ); ///< higher is nearer the edge's second node

        for( size_t u = 0; u < list.size(); ++u )
        {
            const ROUTE& r = routes[list[u].first];
            VECTOR2D     travel = centre[r.tris[list[u].second + 1]] - centre[r.tris[list[u].second]];
            int          toB = travel.Cross( along ) > 0 ? 1 : -1;

            for( size_t v = 0; v < list.size(); ++v )
            {
                if( v != u )
                    score[u] += toB * leftOf( list[u].first, list[u].second, list[v].first, list[v].second );
            }
        }

        std::vector<size_t> order( list.size() );

        for( size_t u = 0; u < order.size(); ++u )
            order[u] = u;

        std::sort( order.begin(), order.end(), [&]( size_t aU, size_t aV )
                   { return score[aU] != score[aV] ? score[aU] < score[aV] : list[aU].first < list[aV].first; } );

        auto reach = [&]( int aNode )
        {
            return nodes[aNode].Reach( dir );
        };

        double lo = reach( e.a );
        double hi = along.EuclideanNorm() - reach( e.b );
        double total = 0;

        for( const auto& [b, i] : list )
            total += routes[b].need;

        double scale = hi - lo >= total ? 1.0 : std::max( 0.0, hi - lo ) / total;
        double spare = ( hi - lo - total * scale ) / ( list.size() + 1 );
        double at = lo;

        for( size_t u : order )
        {
            TOPO_PLAN::STEP& s = plans[list[u].first].steps[list[u].second];

            at += spare;
            s.slotLo = int( at );
            at += routes[list[u].first].need * scale;
            s.slotHi = int( at );
        }
    }

    return plans;
}
