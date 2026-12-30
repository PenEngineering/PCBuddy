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

#include <pcbuddy/pcb/topo/lanes.h>

#include <pcbuddy/pcb/topo/topo_mesh.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <set>

// Windows headers define these as empty macros
#undef near
#undef far

namespace
{
constexpr double PEEL_MIN = 3000000; ///< a pin this far off its ribbon's finish is left to the router (nm)

double cross( const VECTOR2D& aA, const VECTOR2D& aB )
{
    return aA.x * aB.y - aA.y * aB.x;
}


/// A mesh edge the bundle passes through: the ends of the part of it that is free for the middle of the
/// bundle, left and right of the way, and the whole free length.
struct PORTAL
{
    VECTOR2D left;
    VECTOR2D right;
    double   room = 0;
    size_t   step = 0; ///< index into the plan's steps
    bool     reversed = false; ///< the plan lists the nets left to right here, not right to left
};

/// A bend of the pulled line, and the portal whose end it hugs.
struct BEND
{
    VECTOR2D at;
    size_t   portal;
};


/// String pulling (the funnel algorithm): the shortest line from the first portal to the last that goes
/// through all of them.  Its bends are the portal ends it touches.
std::vector<BEND> pull( const std::vector<PORTAL>& aPortals )
{
    std::vector<BEND> out;
    VECTOR2D          apex = aPortals.front().left;
    VECTOR2D          l = apex, r = apex;
    size_t            li = 0, ri = 0;
    size_t            guard = aPortals.size() * aPortals.size() + 16;

    out.push_back( { apex, 0 } );

    for( size_t i = 1; i < aPortals.size() && guard--; ++i )
    {
        const VECTOR2D& nl = aPortals[i].left;
        const VECTOR2D& nr = aPortals[i].right;

        if( cross( r - apex, nr - apex ) >= 0 )
        {
            if( apex == r || cross( l - apex, nr - apex ) < 0 )
            {
                r = nr;
                ri = i;
            }
            else
            {
                out.push_back( { l, li } );
                apex = l;
                i = li;
                l = r = apex;
                ri = li;
                continue;
            }
        }

        if( cross( l - apex, nl - apex ) <= 0 )
        {
            if( apex == l || cross( r - apex, nl - apex ) > 0 )
            {
                l = nl;
                li = i;
            }
            else
            {
                out.push_back( { r, ri } );
                apex = r;
                i = ri;
                l = r = apex;
                li = ri;
                continue;
            }
        }
    }

    out.push_back( { aPortals.back().left, aPortals.size() - 1 } );
    return out;
}

} // namespace


std::optional<VECTOR2D> OctilinearCorner( const VECTOR2D& aFrom, const VECTOR2D& aTo, const VECTOR2D& aBefore )
{
    VECTOR2D d = aTo - aFrom;
    double   ax = std::abs( d.x );
    double   ay = std::abs( d.y );

    if( ax < 1000 || ay < 1000 || std::abs( ax - ay ) < 1000 )
        return std::nullopt;

    double diagonal = std::min( ax, ay );

    VECTOR2D diagonalPiece( std::copysign( diagonal, d.x ), std::copysign( diagonal, d.y ) );
    VECTOR2D straightPiece = d - diagonalPiece;

    // The piece that runs on the way the leg before ends goes first, so the two merge into one run
    if( aBefore.EuclideanNorm() > 0 && std::abs( cross( aBefore.Resize( 1.0 ), straightPiece.Resize( 1.0 ) ) ) < 1e-6
        && aBefore.Dot( straightPiece ) > 0 )
        return aFrom + straightPiece;

    return aFrom + diagonalPiece;
}


void Octilinear( std::vector<VECTOR2I>& aPts )
{
    for( size_t v = 0; v + 1 < aPts.size(); ++v )
    {
        VECTOR2D before = v > 0 ? VECTOR2D( aPts[v] - aPts[v - 1] ) : VECTOR2D();

        if( std::optional<VECTOR2D> corner = OctilinearCorner( aPts[v], aPts[v + 1], before ) )
        {
            aPts.insert( aPts.begin() + v + 1, VECTOR2I( *corner ) );
            ++v;
        }
    }

    // A square corner gets a 45 degree cut, as a person draws it
    for( size_t v = 1; v + 1 < aPts.size(); ++v )
    {
        VECTOR2I a = aPts[v] - aPts[v - 1];
        VECTOR2I b = aPts[v + 1] - aPts[v];

        if( a.x == 0 && a.y == 0 || b.x == 0 && b.y == 0 || int64_t( a.x ) * b.x + int64_t( a.y ) * b.y != 0 )
            continue;

        double   cut = std::min( { 250000.0, a.EuclideanNorm() / 2.0, b.EuclideanNorm() / 2.0 } );
        VECTOR2I at = aPts[v];

        aPts[v] = at - VECTOR2I( VECTOR2D( a ).Resize( cut ) );
        aPts.insert( aPts.begin() + v + 1, at + VECTOR2I( VECTOR2D( b ).Resize( cut ) ) );
        ++v;
    }
}


std::map<int, std::vector<std::vector<SEG>>> BuildLanes( const TOPO_MESH& aMesh, const TOPO_PLAN& aPlan,
                                                         const BUNDLE& aBundle, int aPitch, std::vector<VECTOR2I>* aVias )
{
    std::map<int, std::vector<std::vector<SEG>>> lanes;

    // Pins that share a triangle have no edge to cross: the lane joins them straight
    if( aPlan.steps.empty() && aPlan.found && aBundle.nets.size() == 1 )
        lanes[aBundle.nets[0]] = { { SEG( aBundle.from[0], aBundle.to[0] ) } };

    if( aPlan.steps.empty() )
        return lanes;

    const size_t nets = aBundle.nets.size();

    // The bundle is drawn as one ribbon, pulled tight through the free parts of the edges it crosses and
    // kept clear of the pads at their ends by half its width and a pitch; the lanes are that line moved
    // sideways, so they are parallel and bend together
    double half = ( ( nets - 1 ) / 2.0 + 1.5 ) * aPitch;

    auto own = [&]( const VECTOR2I& aAt )
    {
        for( size_t k = 0; k < nets; ++k )
        {
            if( aAt == aBundle.from[k] || aAt == aBundle.to[k] )
                return true;
        }

        return false;
    };

    VECTOR2D start, finish;

    for( size_t k = 0; k < nets; ++k )
    {
        start += VECTOR2D( aBundle.from[k] ) / double( nets );
        finish += VECTOR2D( aBundle.to[k] ) / double( nets );
    }

    std::vector<VECTOR2D> mid;

    for( const TOPO_PLAN::STEP& s : aPlan.steps )
    {
        const TOPO_EDGE& e = aMesh.Edges()[s.edge];
        VECTOR2D         a( aMesh.Nodes()[e.a].pos );
        VECTOR2D         b( aMesh.Nodes()[e.b].pos );
        VECTOR2D         dir = ( b - a ).Resize( 1.0 );
        double           reachA = std::abs( dir.x ) * aMesh.Nodes()[e.a].half.x + std::abs( dir.y ) * aMesh.Nodes()[e.a].half.y;
        double           reachB = std::abs( dir.x ) * aMesh.Nodes()[e.b].half.x + std::abs( dir.y ) * aMesh.Nodes()[e.b].half.y;

        mid.push_back( a + dir * ( ( ( b - a ).EuclideanNorm() + reachA - reachB ) / 2 ) );
    }

    // The ends are not gaps: the bends added on the first and last legs take their room from them
    const double        open = std::numeric_limits<double>::max();
    std::vector<PORTAL> portals = { { start, start, open, 0 } };

    for( size_t j = 0; j < aPlan.steps.size(); ++j )
    {
        const TOPO_EDGE& e = aMesh.Edges()[aPlan.steps[j].edge];

        // The edges at the bundle's own pins are where its order is set, not a place to pass through
        if( own( aMesh.Nodes()[e.a].pos ) || own( aMesh.Nodes()[e.b].pos ) )
            continue;

        VECTOR2D a( aMesh.Nodes()[e.a].pos );
        VECTOR2D b( aMesh.Nodes()[e.b].pos );
        VECTOR2D dir = ( b - a ).Resize( 1.0 );
        double   reachA = std::abs( dir.x ) * aMesh.Nodes()[e.a].half.x + std::abs( dir.y ) * aMesh.Nodes()[e.a].half.y;
        double   reachB = std::abs( dir.x ) * aMesh.Nodes()[e.b].half.x + std::abs( dir.y ) * aMesh.Nodes()[e.b].half.y;
        VECTOR2D lo = a + dir * reachA;
        VECTOR2D hi = b - dir * reachB;

        // An edge shared with other bundles: this one keeps to its stretch of it
        if( aPlan.steps[j].slotHi > aPlan.steps[j].slotLo )
        {
            lo = a + dir * aPlan.steps[j].slotLo;
            hi = a + dir * aPlan.steps[j].slotHi;
        }

        double   room = ( hi - lo ).Dot( dir );

        if( room <= 0 )
        {
            lo = hi = mid[j];
            room = 0;
        }
        else
        {
            double m = std::min( half, room / 2 );

            lo += dir * m;
            hi -= dir * m;
        }

        VECTOR2D travel = mid[std::min( j + 1, mid.size() - 1 )] - mid[j > 0 ? j - 1 : 0];

        if( travel.EuclideanNorm() == 0 )
            travel = finish - start;

        PORTAL p;

        p.step = j;
        p.room = room;
        p.reversed = cross( travel, b - a ) < 0;

        if( cross( travel, lo - mid[j] ) > 0 )
        {
            p.left = lo;
            p.right = hi;
        }
        else
        {
            p.left = hi;
            p.right = lo;
        }

        portals.push_back( p );
    }

    portals.push_back( { finish, finish, open, aPlan.steps.size() - 1 } );

    std::vector<BEND> line = pull( portals );

    // The margin at the portals is along an edge, not across the line: a bend still leaves a stretch of
    // the ribbon close to a pad that is not at one of them.  Push such stretches away, whole, so the lanes
    // stay parallel; a ribbon that cannot get clear is not laid.
    const double need = ( ( nets - 1 ) / 2.0 + 0.75 ) * aPitch;
    bool         early = !aPlan.changes.empty() && aBundle.nets.size() == 1 && aPlan.changeAt.front() == 0;
    PCB_LAYER_ID layer = aMesh.LayerId( early ? aPlan.changes.front().fromLayer : aPlan.steps.front().layer );
    PCB_LAYER_ID endLayer = aMesh.LayerId( !aPlan.changes.empty() && aBundle.nets.size() == 1 ? aPlan.changes.back().toLayer : aPlan.steps.back().layer );
    std::map<int, std::vector<const TOPO_NODE*>> nearBy; ///< per plan layer

    for( const TOPO_PLAN::STEP& s : aPlan.steps )
        nearBy[s.layer];

    for( auto& [planLayer, near] : nearBy )
    {
    PCB_LAYER_ID onLayer = aMesh.LayerId( planLayer );

    for( const TOPO_NODE& n : aMesh.Nodes() )
    {
        bool bundled = false;

        for( int net : aBundle.nets )
            bundled |= n.net == net;

        auto away = [&]( const VECTOR2D& aFrom )
        {
            // Distance from a point to the pad's box: its own part's pads at the ends are handled by the stubs
            return std::hypot( std::max( 0.0, std::abs( aFrom.x - n.pos.x ) - n.half.x ),
                               std::max( 0.0, std::abs( aFrom.y - n.pos.y ) - n.half.y ) );
        };

        if( !bundled && n.layers.Contains( onLayer ) && away( start ) > 2000000 && away( finish ) > 2000000 )
            near.push_back( &n );
    }
    }

    for( int pass = 0; pass < 60; ++pass )
    {
        bool clear = true;

        for( size_t v = 0; v + 1 < line.size() && clear; ++v )
        {
            SEG ribbon( VECTOR2I( line[v].at ), VECTOR2I( line[v + 1].at ) );

            for( const TOPO_NODE* n : nearBy[aPlan.steps[portals[line[v + 1].portal].step].layer] )
            {
                VECTOR2I lo = n->pos - n->half;
                VECTOR2I hi = n->pos + n->half;
                SEG      sides[4] = { { lo, { hi.x, lo.y } }, { { hi.x, lo.y }, hi }, { hi, { lo.x, hi.y } },
                                      { { lo.x, hi.y }, lo } };
                double   d = 0;
                bool     inside = ribbon.A.x >= lo.x && ribbon.A.x <= hi.x && ribbon.A.y >= lo.y && ribbon.A.y <= hi.y;

                d = inside ? 0 : std::numeric_limits<double>::max();

                for( const SEG& side : sides )
                {
                    double sd = ribbon.Distance( side );

                    if( sd < d )
                    {
                        d = sd;
                    }
                }

                if( d >= need )
                    continue;

                // Away from the pad's centre, by what is missing; the bend nearest the stretch takes it
                VECTOR2I q = ribbon.NearestPoint( n->pos );
                VECTOR2D away = VECTOR2D( q ) - VECTOR2D( n->pos );

                away = away.EuclideanNorm() < 1 ? VECTOR2D( 0, 1 ) : away.Resize( 1.0 );

                size_t at = v;

                if( v == 0 || ( v + 2 < line.size() && ( line[v + 1].at - VECTOR2D( q ) ).EuclideanNorm()
                                                           < ( line[v].at - VECTOR2D( q ) ).EuclideanNorm() ) )
                    at = v + 1;

                if( at == 0 || at + 1 == line.size() )
                {
                    line.insert( line.begin() + ( v + 1 ), BEND{ VECTOR2D( q ), line[v].portal } );
                    at = v + 1;
                }

                line[at].at += away * ( need - d + 20000 );
                clear = false;
                break;
            }
        }

        if( clear )
            break;
    }

    // The ribbon runs at multiples of 45 degrees; its lanes, offset from it, stay parallel
    for( size_t v = 0; v + 1 < line.size(); ++v )
    {
        VECTOR2D before = v > 0 ? line[v].at - line[v - 1].at : VECTOR2D();

        if( std::optional<VECTOR2D> corner = nets > 1 ? OctilinearCorner( line[v].at, line[v + 1].at, before ) : std::nullopt )
        {
            line.insert( line.begin() + v + 1, BEND{ *corner, line[v].portal } );
            ++v;
        }
    }

    // A lane leaves its pad straight out along the pad's long side, past its end, before it turns: that is
    // how it gets by the neighbouring pads of the same part
    auto stub = [&]( const VECTOR2I& aPin, const VECTOR2I& aTowards, PCB_LAYER_ID aLayer )
    {
        for( const TOPO_NODE& n : aMesh.Nodes() )
        {
            if( n.pos != aPin )
                continue;

            bool     alongX = n.half.x >= n.half.y;
            VECTOR2I dir = alongX ? VECTOR2I( 1, 0 ) : VECTOR2I( 0, 1 );
            int      reach = std::max( n.half.x, n.half.y ) + aPitch;

            if( dir.Dot( aTowards - aPin ) < 0 )
                dir = -dir;

            // Out of a part's pad row the stub must not run into the pads of the row beside it: of the
            // two ways along the pad, the one towards the line wins unless its tip lands near another pad
            auto room = [&]( const VECTOR2I& aTip )
            {
                double best = std::numeric_limits<double>::max();

                for( const TOPO_NODE& o : aMesh.Nodes() )
                {
                    if( &o == &n || !o.layers.Contains( aLayer ) )
                        continue;

                    best = std::min( best, std::hypot( std::max( 0.0, std::abs( double( aTip.x - o.pos.x ) ) - o.half.x ),
                                                       std::max( 0.0, std::abs( double( aTip.y - o.pos.y ) ) - o.half.y ) ) );
                }

                return best;
            };

            if( room( aPin + dir * reach ) < aPitch * 0.75 && room( aPin - dir * reach ) > room( aPin + dir * reach ) )
                dir = -dir;

            return aPin + dir * reach;
        }

        return aPin;
    };
    double            middle = ( nets - 1 ) / 2.0;

    for( size_t k = 0; k < nets; ++k )
    {
        std::vector<VECTOR2I> pts = { aBundle.from[k] };
        VECTOR2I              towards = line.size() > 2 ? VECTOR2I( line[1].at ) : VECTOR2I( finish );

        pts.push_back( stub( aBundle.from[k], towards, layer ) );
        bool                  placed = true;
        size_t                change = 0;

        // A layer change is a point at the middle of its triangle, between the bends before and after it
        auto viaPoint = [&]()
        {
            const int triangle = aPlan.changes[change].triangle;
            VECTOR2D  at;

            if( triangle >= 0 )
            {
                for( int node : aMesh.Triangles()[triangle] )
                    at += VECTOR2D( aMesh.Nodes()[node].pos ) / 3.0;
            }
            else
            {
                // On an edge: the middle of the stretch the order gives this net there
                const TOPO_PLAN::STEP& s = aPlan.steps[aPlan.changeAt[change] - 1];
                const TOPO_EDGE&       e = aMesh.Edges()[s.edge];
                VECTOR2D               a( aMesh.Nodes()[e.a].pos );

                at = a + ( VECTOR2D( aMesh.Nodes()[e.b].pos ) - a ).Resize( ( s.slotLo + s.slotHi ) / 2.0 );
            }

            pts.emplace_back( at );

            if( aVias )
                aVias->emplace_back( at );

            ++change;
        };

        for( size_t v = 1; v + 1 < line.size() && placed; ++v )
        {
            const PORTAL&           portal = portals[line[v].portal];

            while( nets == 1 && change < aPlan.changes.size() && portal.step >= aPlan.changeAt[change] )
                viaPoint();

            const std::vector<int>& order = aPlan.steps[portal.step].nets;
            auto                    at = std::find( order.begin(), order.end(), aBundle.nets[k] );

            if( at == order.end() )
            {
                placed = false;
                break;
            }

            // The sideways direction at a bend is the bisector of the two legs, stretched so the lane
            // keeps its distance from both; the order lists nets from the right of the way to the left
            VECTOR2D d0 = ( line[v].at - line[v - 1].at ).Resize( 1.0 );
            VECTOR2D d1 = ( line[v + 1].at - line[v].at ).Resize( 1.0 );
            VECTOR2D n0( -d0.y, d0.x );
            VECTOR2D n1( -d1.y, d1.x );
            VECTOR2D side = n0 + n1;

            side = side.EuclideanNorm() < 1e-9 ? n0 : side.Resize( 1.0 );

            // A ribbon through a gap too narrow for its nets would pile them onto one point
            if( nets > 1 && portal.room < nets * aPitch + ( aPitch - *std::max_element( aBundle.width.begin(), aBundle.width.end() ) ) )
            {
                placed = false;
                break;
            }

            double stretch = 1.0 / std::max( 0.33, side.Dot( n0 ) );
            double pitch = std::min<double>( aPitch, portal.room / nets );
            double rank = double( portal.reversed ? order.end() - at - 1 : at - order.begin() ) - middle;

            pts.push_back( VECTOR2I( line[v].at + side * ( stretch * rank * pitch ) ) );
        }

        if( !placed )
            continue;

        while( nets == 1 && change < aPlan.changes.size() )
            viaPoint();

        // A pin of a fan far off the finish takes the lane only to the point of it nearest the pin: the
        // router goes on from there
        if( ( VECTOR2D( aBundle.to[k] ) - finish ).EuclideanNorm() > PEEL_MIN )
        {
            VECTOR2D d = ( finish - line[line.size() - 2].at ).Resize( 1.0 );
            double   rank = double( k ) - middle;

            pts.push_back( VECTOR2I( finish + VECTOR2D( -d.y, d.x ) * ( rank * aPitch ) ) );

            size_t   cut = pts.size() - 2;
            VECTOR2I end = pts.back();

            for( size_t i = 1; i + 1 < pts.size(); ++i )
            {
                VECTOR2I q = SEG( pts[i], pts[i + 1] ).NearestPoint( aBundle.to[k] );

                if( ( q - aBundle.to[k] ).EuclideanNorm() < ( end - aBundle.to[k] ).EuclideanNorm() )
                {
                    cut = i;
                    end = q;
                }
            }

            pts.resize( cut + 1 );
            pts.push_back( end );
        }
        else
        {
            pts.push_back( stub( aBundle.to[k], line.size() > 2 ? VECTOR2I( line[line.size() - 2].at ) : VECTOR2I( start ), endLayer ) );
            pts.push_back( aBundle.to[k] );
        }

        std::vector<SEG> lane;

        for( size_t i = 0; i + 1 < pts.size(); ++i )
        {
            if( pts[i] != pts[i + 1] )
                lane.emplace_back( pts[i], pts[i + 1] );
        }

        if( !lane.empty() )
            lanes[aBundle.nets[k]].push_back( std::move( lane ) );
    }

    return lanes;
}
