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
#include <cmath>
#include <cstdlib>
#include <functional>
#include <limits>
#include <map>
#include <numeric>
#include <optional>

#include <board.h>
#include <board_design_settings.h>
#include <footprint.h>
#include <pad.h>

// Windows headers define these as empty macros
#undef near
#undef far

namespace
{
constexpr int    SLANT_PLACES = 5;        ///< places along a piece of a road where its slant may be, both ends included
constexpr int    ROAD_MOVES = 4;          ///< steps a drawn point of a road may move to each side, to where there is room
constexpr int    ROAD_MOVE = 500000;      ///< one such step (nm)
constexpr double STRAIGHT_ON = 0.99;       ///< cosine: a road this near to the direction of another runs straight on into it
constexpr double MOVE_COST = 0.1;         ///< of one such step, in corners
constexpr int    DIRECTIONS = 8;          ///< a road runs in, at multiples of 45 degrees
constexpr double DEGREES = 360.0 / DIRECTIONS; ///< from one to the next
constexpr int    JOIN_STEP = 500000;      ///< between two looks at whether two roads run side by side (nm)
constexpr double JOIN_SHARE = 0.75;       ///< of a road beside a wider one, at which it is one with it
constexpr int    JOIN_RUN = 5000000;       ///< of a road beside a wider one in one piece, at which that piece is one with it (nm)
constexpr int    JOIN_LANES = 2;          ///< free lanes between two roads that still make one
constexpr double ROAD_MIN = 3000000;  ///< a stretch shorter than this is not worth following (nm)
constexpr double ROAD_PULL = 1000000; ///< a lane this much farther off than its place still comes to the road (nm)

/// A link crossing an edge on one layer.
struct PASS
{
    size_t   link;
    size_t   step;
    VECTOR2D at;
    double   along; ///< from the first node of the edge
};

double cross( const VECTOR2D& aA, const VECTOR2D& aB )
{
    return aA.x * aB.y - aA.y * aB.x;
}


/// A stretch beside a possible leader, and the most lanes that lie between the two on it.
struct BESIDE
{
    size_t   link;
    ROAD_RUN run;
    int      between;
    double   length;
};
} // namespace


VECTOR2D StepPoint( const TOPO_MESH& aMesh, const TOPO_PLAN::STEP& aStep )
{
    const TOPO_EDGE& e = aMesh.Edges()[aStep.edge];
    VECTOR2D         a( aMesh.Nodes()[e.a].pos );

    return a + ( VECTOR2D( aMesh.Nodes()[e.b].pos ) - a ).Resize( ( aStep.slotLo + aStep.slotHi ) / 2.0 );
}


std::vector<std::vector<ROAD_RUN>> FindRoads( const TOPO_MESH& aMesh, const std::vector<BUNDLE>& aLinks,
                                              const std::vector<TOPO_PLAN>& aPlans, int aPitch )
{
    enum USE
    {
        FREE,
        FOLLOWS,
        LEADS
    };

    std::map<std::pair<int, int>, std::vector<PASS>> passes; ///< by edge and layer, in order along the edge
    std::vector<std::vector<VECTOR2D>>               points( aPlans.size() );
    std::vector<std::vector<USE>>                    use( aPlans.size() );
    std::vector<std::vector<ROAD_RUN>>               out( aPlans.size() );
    std::vector<char>                                led( aPlans.size(), false );

    for( size_t i = 0; i < aPlans.size(); ++i )
    {
        use[i].assign( aPlans[i].steps.size(), FREE );

        for( size_t s = 0; s < aPlans[i].steps.size(); ++s )
        {
            const TOPO_PLAN::STEP& step = aPlans[i].steps[s];

            points[i].push_back( StepPoint( aMesh, step ) );
            passes[{ step.edge, step.layer }].push_back( { i, s, points[i].back(), double( step.slotLo ) } );
        }
    }

    for( auto& [edge, list] : passes )
        std::stable_sort( list.begin(), list.end(), []( const PASS& p, const PASS& q ) { return p.along < q.along; } );

    auto placeOn = [&]( const std::vector<PASS>& aList, size_t aLink, size_t aStep )
    {
        return int( std::find_if( aList.begin(), aList.end(),
                                  [&]( const PASS& p ) { return p.link == aLink && p.step == aStep; } )
                    - aList.begin() );
    };

    std::function<bool( size_t, size_t )> follows = [&]( size_t aLink, size_t aOther )
    {
        return std::any_of( out[aLink].begin(), out[aLink].end(),
                            [&]( const ROAD_RUN& r ) { return r.leader == aOther || follows( r.leader, aOther ); } );
    };

    auto beside = [&]( size_t aLeader )
    {
        const std::vector<TOPO_PLAN::STEP>& steps = aPlans[aLeader].steps;
        const std::vector<VECTOR2D>&        line = points[aLeader];
        std::vector<BESIDE>                 found;
        std::map<size_t, size_t>            open; ///< the stretch each link had at the step before

        for( size_t s = 0; s < steps.size(); ++s )
        {
            std::map<size_t, size_t> still;
            const VECTOR2D           way = line[std::min( s + 1, line.size() - 1 )] - line[s ? s - 1 : 0];

            if( use[aLeader][s] != FOLLOWS && way.EuclideanNorm() > 0 )
            {
                const std::vector<PASS>& list = passes[{ steps[s].edge, steps[s].layer }];
                const int                mine = placeOn( list, aLeader, s );

                for( int k = 0; k < int( list.size() ); ++k )
                {
                    const PASS&  p = list[k];
                    const double off = cross( way.Resize( 1.0 ), p.at - line[s] );
                    const int    between = std::abs( k - mine ) - 1;

                    if( p.link == aLeader || aLinks[p.link].nets[0] == aLinks[aLeader].nets[0] || use[p.link][p.step] != FREE
                        || std::abs( off ) > ( between + 1.0 ) * aPitch + ROAD_PULL || follows( aLeader, p.link ) )
                        continue;

                    if( auto it = open.find( p.link ); it != open.end() )
                    {
                        BESIDE&   b = found[it->second];
                        ROAD_RUN& r = b.run;
                        const int next = int( p.step ) - int( r.ownLast );
                        const int turn = r.ownLast == r.ownFirst ? next : r.ownLast > r.ownFirst ? 1 : -1;

                        if( std::abs( next ) == 1 && next == turn && ( off > 0 ) == ( r.place > 0 ) )
                        {
                            r.last = s;
                            r.ownLast = p.step;
                            b.between = std::max( b.between, between );
                            b.length += ( line[s] - line[s - 1] ).EuclideanNorm();
                            still[p.link] = it->second;
                            continue;
                        }
                    }

                    still[p.link] = found.size();
                    found.push_back( { p.link, { aLeader, s, s, p.step, p.step, off > 0 ? 1 : -1 }, between, 0 } );
                }
            }

            open = std::move( still );
        }

        std::erase_if( found, []( const BESIDE& b ) { return b.length < ROAD_MIN; } );
        return found;
    };

    while( true )
    {
        std::vector<BESIDE> best;
        double              most = 0;
        size_t              leader = 0;

        for( size_t i = 0; i < aPlans.size(); ++i )
        {
            if( led[i] )
                continue;

            std::vector<BESIDE> found = beside( i );
            double              gain = 0;

            for( const BESIDE& b : found )
                gain += b.length;

            if( gain > most )
            {
                most = gain;
                leader = i;
                best = std::move( found );
            }
        }

        if( best.empty() )
            break;

        for( BESIDE& b : best )
            b.run.place *= b.between + 1;

        // A lane keeps one place all along, so it lies outside every lane that comes between on the way
        for( bool moved = true; moved; )
        {
            moved = false;

            for( BESIDE& outer : best )
            {
                for( const BESIDE& inner : best )
                {
                    const size_t s = std::max( outer.run.first, inner.run.first );

                    if( s > std::min( outer.run.last, inner.run.last ) || ( outer.run.place > 0 ) != ( inner.run.place > 0 )
                        || std::abs( outer.run.place ) > std::abs( inner.run.place ) )
                        continue;

                    const std::vector<PASS>& list = passes[{ aPlans[leader].steps[s].edge, aPlans[leader].steps[s].layer }];
                    const int                mine = placeOn( list, leader, s );

                    auto off = [&]( const BESIDE& b )
                    {
                        const int at = int( s - b.run.first );
                        return std::abs( placeOn( list, b.link, b.run.ownLast >= b.run.ownFirst ? b.run.ownFirst + at : b.run.ownFirst - at )
                                         - mine );
                    };

                    if( off( inner ) < off( outer ) )
                    {
                        outer.run.place = inner.run.place + ( inner.run.place > 0 ? 1 : -1 );
                        moved = true;
                    }
                }
            }
        }

        led[leader] = true;

        for( const BESIDE& b : best )
        {
            out[b.link].push_back( b.run );

            for( size_t s = b.run.first; s <= b.run.last; ++s )
                use[leader][s] = LEADS;

            for( size_t s = std::min( b.run.ownFirst, b.run.ownLast ); s <= std::max( b.run.ownFirst, b.run.ownLast ); ++s )
                use[b.link][s] = FOLLOWS;
        }
    }

    return out;
}


std::vector<VECTOR2I> OffsetLine( std::vector<VECTOR2I> aLine, int aBy )
{
    // Each piece as a point on it once moved, and its direction
    std::vector<std::pair<VECTOR2D, VECTOR2D>> pieces;

    for( size_t k = 1; k < aLine.size(); ++k )
    {
        if( aLine[k] == aLine[k - 1] )
            continue;

        const VECTOR2D way = VECTOR2D( aLine[k] - aLine[k - 1] ).Resize( 1.0 );

        if( pieces.empty() || std::abs( cross( pieces.back().second, way ) ) > 1e-3 )
            pieces.push_back( { VECTOR2D( aLine[k - 1] ) + VECTOR2D( -way.y, way.x ) * aBy, way } );
    }

    if( pieces.empty() )
        return aLine;

    auto cornerAt = [&]( size_t aPiece ) ///< where the piece meets the next
    {
        const auto& [p, d] = pieces[aPiece];
        const auto& [q, e] = pieces[aPiece + 1];

        return p + d * ( cross( q - p, e ) / cross( d, e ) );
    };

    const VECTOR2D back = pieces.back().second;
    const VECTOR2D end = VECTOR2D( aLine.back() ) + VECTOR2D( -back.y, back.x ) * aBy;

    for( size_t k = 1; k + 1 < pieces.size(); )
    {
        if( ( cornerAt( k ) - cornerAt( k - 1 ) ).Dot( pieces[k].second ) > 0 )
        {
            ++k;
            continue;
        }

        pieces.erase( pieces.begin() + k );

        // Its neighbours meet now; two on one line become one
        if( std::abs( cross( pieces[k - 1].second, pieces[k].second ) ) <= 1e-3 )
            pieces.erase( pieces.begin() + k );

        k = std::max<size_t>( 1, k - 1 );
    }

    std::vector<VECTOR2I> out = { VECTOR2I( pieces.front().first ) };

    for( size_t k = 0; k + 1 < pieces.size(); ++k )
        out.push_back( VECTOR2I( cornerAt( k ) ) );

    out.push_back( VECTOR2I( end ) );
    return out;
}


void JoinRoads( std::vector<GIVEN_ROAD>& aRoads, int aPitch )
{
    // What is left of a leg without the parts that run beside one of the wider road, on its layer and along with it, and
    // how far to the side of that one they ran, and from where to where
    auto leftOf = [&]( const GIVEN_ROAD& aRoad, const GIVEN_ROAD::LEG& aLeg, const GIVEN_ROAD& aWide, const GIVEN_ROAD::LEG& aStem, double& aAside,
                       std::vector<SEG>& aParts )
    {
        const int near = aPitch * ( int( aRoad.nets.size() + aWide.nets.size() ) / 2 + JOIN_LANES );
        // One that carries some of the same nets branches off the wider road, and parts from it where it was drawn to
        const bool branch = std::ranges::any_of( aRoad.nets, [&]( int n ) { return std::ranges::count( aWide.nets, n ) > 0; } );
        const int length = int( aLeg.line.Length() );
        int       looks = 0, beside = 0;
        bool      along = false;
        double    aside = 0;

        std::vector<std::pair<int, int>> runs; ///< the parts, by the way along the leg

        for( int at = 0; at <= length; at += JOIN_STEP, ++looks )
        {
            const VECTOR2I here = aLeg.line.PointAlong( at );
            const SEG&     own = aLeg.line.CSegment( aLeg.line.NearestSegment( here ) );
            const SEG&     other = aStem.line.CSegment( aStem.line.NearestSegment( here ) );

            // Which end a road was drawn from does not matter
            const EDA_ANGLE angle = own.Angle( other );

            if( aStem.line.Distance( here ) > near || ( angle > ANGLE_45 && angle < ANGLE_135 ) )
            {
                along = false;
                continue;
            }

            ++beside;
            aside += cross( VECTOR2D( other.B - other.A ).Resize( 1.0 ), VECTOR2D( here - other.A ) );

            if( !along )
                runs.emplace_back( at, at );

            runs.back().second = at;
            along = true;
        }

        const bool joins = std::ranges::any_of( runs, []( const auto& aRun ) { return aRun.second - aRun.first >= JOIN_RUN; } );

        if( aLeg.layer != aStem.layer || ( beside < JOIN_SHARE * looks && ( branch || !joins ) ) )
            return std::vector<GIVEN_ROAD::LEG>{ aLeg };

        aAside = aside / beside;

        std::vector<GIVEN_ROAD::LEG> left;

        if( beside >= JOIN_SHARE * looks )
        {
            aParts.emplace_back( aLeg.line.CPoint( 0 ), aLeg.line.CLastPoint() );
            return left;
        }

        // The rest that is no longer than the way to the wider road is not worth a road
        auto keep = [&]( int aFrom, int aTo )
        {
            if( aTo - aFrom <= near )
                return;

            SHAPE_LINE_CHAIN line = aLeg.line;
            const int        from = line.Split( line.PointAlong( aFrom ), true );
            const int        to = line.Split( line.PointAlong( aTo ), true );

            left.push_back( { aLeg.layer, line.Slice( from, to ) } );
        };

        int kept = 0;

        for( const auto& [from, to] : runs )
        {
            // Once it is one with the wider road it comes back for any stretch longer than the way over
            if( to - from <= near )
                continue;

            aParts.emplace_back( aLeg.line.PointAlong( from ), aLeg.line.PointAlong( to ) );
            keep( kept, from );
            kept = to;
        }

        keep( kept, length );
        return left;
    };

    // Whether a leg other than this one ends at a place, one of the road that is taken in aside.  One of another layer that
    // runs across does not count: this one can drop from it anywhere along it
    auto endSegment = []( const SHAPE_LINE_CHAIN& aLine, const VECTOR2I& aAt )
    {
        return ( aLine.CPoint( 0 ) - aAt ).SquaredEuclideanNorm() < ( aLine.CLastPoint() - aAt ).SquaredEuclideanNorm() ? aLine.CSegment( 0 )
                                                                                                                         : aLine.CSegment( -1 );
    };

    auto othersEndAt = [&]( const VECTOR2I& aAt, const GIVEN_ROAD::LEG& aLeg, const GIVEN_ROAD& aTaken )
    {
        for( const GIVEN_ROAD& road : aRoads )
        {
            for( const GIVEN_ROAD::LEG& leg : road.legs )
            {
                if( &road != &aTaken && &leg != &aLeg
                    && ( leg.layer == aLeg.layer || endSegment( leg.line, aAt ).Angle( endSegment( aLeg.line, aAt ) ) <= ANGLE_45 )
                    && std::min( ( leg.line.CPoint( 0 ) - aAt ).EuclideanNorm(), ( leg.line.CLastPoint() - aAt ).EuclideanNorm() ) <= aPitch )
                {
                    return true;
                }
            }
        }

        return false;
    };

    // The wide ones take in the narrow ones
    std::vector<size_t> order( aRoads.size() );
    std::iota( order.begin(), order.end(), 0 );
    std::ranges::stable_sort( order, std::greater<>(), [&]( size_t r )
            {
                double length = 0;

                for( const GIVEN_ROAD::LEG& leg : aRoads[r].legs )
                    length += leg.line.Length();

                return std::pair( aRoads[r].nets.size(), length );
            } );

    for( auto wide = order.begin(); wide != order.end(); ++wide )
    {
        for( auto narrow = std::next( wide ); narrow != order.end(); ++narrow )
        {
            GIVEN_ROAD& into = aRoads[*wide];
            GIVEN_ROAD& road = aRoads[*narrow];

            bool        taken = false;
            const auto  more = std::ranges::count_if( road.nets, [&]( int n ) { return std::ranges::count( into.nets, n ) == 0; } );

            std::vector<std::vector<SEG>> parts; ///< by leg of the wide one, where the narrow one ran beside it

            for( GIVEN_ROAD::LEG& stem : into.legs )
            {
                std::vector<GIVEN_ROAD::LEG> rest;
                double                       aside = 0;

                parts.emplace_back();

                for( const GIVEN_ROAD::LEG& leg : road.legs )
                {
                    const std::vector<GIVEN_ROAD::LEG> left = leftOf( road, leg, into, stem, aside, parts.back() );

                    taken |= left.size() != 1 || left[0].line.Length() < leg.line.Length();
                    rest.insert( rest.end(), left.begin(), left.end() );
                }

                road.legs = rest;

                // Each lies on the side it was drawn on.  One drawn in the middle of the other lies on neither
                if( std::abs( aside ) >= aPitch * int( into.nets.size() ) / 2.0 )
                {
                    for( int a : into.nets )
                    {
                        for( int b : road.nets )
                        {
                            if( std::ranges::count( road.nets, a ) == 0 && std::ranges::count( into.nets, b ) == 0 )
                                stem.sides.push_back( aside > 0 ? std::pair( a, b ) : std::pair( b, a ) );
                        }
                    }
                }

                // The one road runs between the two, by how many lanes each brings.  Where other roads meet its end it starts
                // from there, and slants over
                const int by = KiROUND( aside * more / ( into.nets.size() + more ) );

                if( by == 0 )
                    continue;

                SHAPE_LINE_CHAIN line( OffsetLine( stem.line.CPoints(), by ) );
                const int        slant = std::min( std::abs( by ), int( line.Length() / 2 ) );

                for( const VECTOR2I& end : { stem.line.CPoint( 0 ), stem.line.CLastPoint() } )
                {
                    if( othersEndAt( end, stem, road ) )
                    {
                        line = line.Slice( line.Split( line.PointAlong( slant ), true ), -1 );
                        line.Insert( 0, end );
                    }

                    line = line.Reverse();
                }

                stem.line = line;
            }

            if( !taken )
                continue;

            into.drawn = into.Drawn();
            std::ranges::copy( road.Drawn(), std::back_inserter( into.drawn ) );

            // Its nets go along with the others where it did.  Near an end of the wide road they go on to that
            const int near = aPitch * ( int( into.nets.size() + more ) / 2 + JOIN_LANES );

            for( int net : road.nets )
            {
                const bool isNew = std::ranges::count( into.nets, net ) == 0;

                for( size_t l = 0; l < parts.size(); ++l )
                {
                    GIVEN_ROAD::LEG& stem = into.legs[l];

                    if( !isNew && stem.parts.count( net ) == 0 )
                        continue;

                    std::vector<SEG> own = parts[l];

                    if( const auto& known = stem.parts[net] )
                        own.push_back( *known );

                    if( own.empty() )
                        continue;

                    int from = int( stem.line.Length() ), to = 0;

                    for( const SEG& part : own )
                    {
                        for( const VECTOR2I& at : { part.A, part.B } )
                        {
                            from = std::min( from, stem.line.PathLength( stem.line.NearestPoint( at ) ) );
                            to = std::max( to, stem.line.PathLength( stem.line.NearestPoint( at ) ) );
                        }
                    }

                    const bool first = from <= near, last = to >= stem.line.Length() - near;

                    if( first && last )
                        stem.parts.erase( net );
                    else
                        stem.parts[net] = SEG( stem.line.PointAlong( first ? 0 : from ), last ? stem.line.CLastPoint() : stem.line.PointAlong( to ) );
                }

                if( isNew )
                    into.nets.push_back( net );
            }
        }
    }

    std::erase_if( aRoads, []( const GIVEN_ROAD& aRoad ) { return aRoad.legs.empty(); } );
}


void SquareRoads( std::vector<GIVEN_ROAD>& aRoads, BOARD& aBoard, int aWidth, int aClearance, int aPitch )
{
    const std::vector<GIVEN_ROAD> asDrawn = aRoads;

    SHAPE_POLY_SET outline;
    aBoard.GetBoardPolygonOutlines( outline, false );

    const int apart = aClearance + aWidth / 2;
    const int toEdge = aBoard.GetDesignSettings().m_CopperEdgeClearance + aWidth / 2;

    // The wide roads take their places first, the narrow ones go where those left room
    std::vector<size_t> order( aRoads.size() );
    std::iota( order.begin(), order.end(), 0 );
    std::ranges::stable_sort( order, std::greater<>(), [&]( size_t r ) { return aRoads[r].nets.size(); } );

    for( auto next = order.begin(); next != order.end(); ++next )
    {
        GIVEN_ROAD& road = aRoads[*next];
        const int   lanes = int( road.nets.size() );
        const int   half = aPitch * ( lanes - 1 ) / 2;

        auto sharesNets = [&]( const GIVEN_ROAD& aOther )
        {
            return std::ranges::any_of( aOther.nets, [&]( int n ) { return std::ranges::count( road.nets, n ) > 0; } );
        };

        // How far an end of a leg moves with the one it met as drawn, if that has its place already.  It met the nearest:
        // another branch beside it is not where it ends
        auto movesWith = [&]( const VECTOR2I& aEnd, size_t aLeg ) -> std::optional<VECTOR2I>
        {
            std::optional<VECTOR2I> move;
            int                     nearest = road.Reach( aWidth, aClearance );
            int                     nearestPlaced = nearest;

            for( auto other = order.begin(); other != order.end(); ++other )
            {
                if( !sharesNets( aRoads[*other] ) )
                    continue;

                for( size_t l = 0; l < asDrawn[*other].legs.size(); ++l )
                {
                    if( other == next && l == aLeg )
                        continue;

                    const SHAPE_LINE_CHAIN& was = asDrawn[*other].legs[l].line;
                    const SHAPE_LINE_CHAIN& is = aRoads[*other].legs[l].line;
                    const VECTOR2I          met = was.NearestPoint( aEnd );
                    const int               away = ( met - aEnd ).EuclideanNorm();

                    nearest = std::min( nearest, away );

                    if( other > next || ( other == next && l > aLeg ) || away > nearestPlaced || ( move && away == nearestPlaced ) )
                        continue;

                    nearestPlaced = away;

                    if( met == was.CPoint( 0 ) || met == was.CLastPoint() )
                        move = ( met == was.CPoint( 0 ) ? is.CPoint( 0 ) : is.CLastPoint() ) - met;
                    else
                        move = is.NearestPoint( met ) - met;
                }
            }

            // Ends drawn within a lane of each other are at one place
            return nearestPlaced <= nearest + aPitch ? move : std::nullopt;
        };

        for( size_t l = 0; l < road.legs.size(); ++l )
        {
            GIVEN_ROAD::LEG& leg = road.legs[l];

            struct WAY
            {
                SHAPE_LINE_CHAIN line;
                double           cost = std::numeric_limits<double>::max(); ///< corners, lanes with something in them, moves
            };

            auto dirOf = []( const VECTOR2I& aRun )
            {
                return ( KiROUND( EDA_ANGLE( aRun ).AsDegrees() / DEGREES ) + DIRECTIONS ) % DIRECTIONS;
            };

            // A corner of 90 degrees counts as the two it is drawn as, a sharper one as three
            auto cornersOf = []( int aIn, int aOut )
            {
                const int turn = std::abs( aOut - aIn );
                return std::min( turn, DIRECTIONS - turn );
            };

            // The corners it was drawn with are free, or it would leave where it was drawn only to save one
            int drawnCorners = 0;

            for( int s = 1; s < leg.line.SegmentCount(); ++s )
            {
                const SEG in = leg.line.CSegment( s - 1 ), out = leg.line.CSegment( s );
                drawnCorners += cornersOf( dirOf( in.B - in.A ), dirOf( out.B - out.A ) );
            }

            // The best way to every place a drawn point may move to, by the way it runs in there (the last: it did not
            // run yet) and the free corners it has left
            using WAYS = std::array<std::vector<WAY>, DIRECTIONS + 1>;
            std::vector<VECTOR2I> places;
            std::vector<WAYS>     best;

            for( int s = 0; s < leg.line.PointCount(); ++s )
            {
                const VECTOR2I        drawn = leg.line.CPoint( s );
                std::vector<VECTOR2I> spots;

                const std::optional<VECTOR2I> with =
                        s == 0 || s + 1 == leg.line.PointCount() ? movesWith( drawn, l ) : std::nullopt;

                if( with )
                {
                    spots.push_back( drawn + *with );
                }
                else
                {
                    for( int x = -ROAD_MOVES; x <= ROAD_MOVES; ++x )
                    {
                        for( int y = -ROAD_MOVES; y <= ROAD_MOVES; ++y )
                            spots.push_back( drawn + VECTOR2I( x, y ) * ROAD_MOVE );
                    }
                }

                auto moved = [&]( const VECTOR2I& aSpot )
                {
                    return with ? 0.0 : MOVE_COST * ( aSpot - drawn ).EuclideanNorm() / ROAD_MOVE;
                };

                std::vector<WAYS> here( spots.size() );

                if( s == 0 )
                {
                    for( size_t k = 0; k < spots.size(); ++k )
                    {
                        here[k][DIRECTIONS].resize( drawnCorners + 1 );
                        here[k][DIRECTIONS][drawnCorners].line.Append( spots[k] );
                        here[k][DIRECTIONS][drawnCorners].cost = moved( spots[k] );
                    }

                    places = std::move( spots );
                    best = std::move( here );
                    continue;
                }

                // What lies near enough to be in the lanes of a run between any two of the places
                BOX2I near( leg.line.CPoint( s - 1 ), leg.line.CPoint( s ) - leg.line.CPoint( s - 1 ) );
                near.Normalize();
                near.Inflate( half + std::max( apart, toEdge ) + 2 * ROAD_MOVES * ROAD_MOVE );

                std::vector<const PAD*> pads;
                std::vector<SEG>        edges;

                for( const FOOTPRINT* fp : aBoard.Footprints() )
                {
                    for( const PAD* pad : fp->Pads() )
                    {
                        if( pad->IsOnLayer( leg.layer ) && std::ranges::count( road.nets, pad->GetNetCode() ) == 0
                            && near.Intersects( pad->GetBoundingBox() ) )
                        {
                            pads.push_back( pad );
                        }
                    }
                }

                for( auto edge = outline.CIterateSegmentsWithHoles(); edge; ++edge )
                {
                    if( near.Intersects( BOX2I( ( *edge ).A, ( *edge ).B - ( *edge ).A ).Normalize() ) )
                        edges.push_back( *edge );
                }

                // Roads drawn to part at one place are not in each other's way there
                auto partHere = [&]( const GIVEN_ROAD& aOther )
                {
                    return std::ranges::any_of( asDrawn[&aOther - aRoads.data()].legs, [&]( const GIVEN_ROAD::LEG& aBeside )
                            {
                                const VECTOR2I ends[] = { aBeside.line.CPoint( 0 ), aBeside.line.CLastPoint() };
                                return std::ranges::any_of( ends, [&]( const VECTOR2I& aEnd )
                                        {
                                            return ( s == 1 && ( aEnd - leg.line.CPoint( 0 ) ).EuclideanNorm() <= aPitch )
                                                   || ( s + 1 == leg.line.PointCount() && ( aEnd - drawn ).EuclideanNorm() <= aPitch );
                                        } );
                            } );
                };

                // Lanes at the sides whose nets do not run here lie free
                std::set<int> gone;

                for( const auto& [net, part] : leg.parts )
                {
                    if( !part )
                        continue;

                    const auto [from, to] = std::minmax( { leg.line.PathLength( leg.line.NearestPoint( part->A ) ),
                                                           leg.line.PathLength( leg.line.NearestPoint( part->B ) ) } );

                    if( to <= leg.line.PathLength( leg.line.CPoint( s - 1 ) ) || from >= leg.line.PathLength( drawn ) )
                        gone.insert( net );
                }

                auto freeAt = [&]( bool aAbove )
                {
                    return int( std::ranges::count_if( gone, [&]( int a )
                            {
                                return std::ranges::all_of( road.nets, [&]( int b )
                                        {
                                            return gone.count( b ) > 0
                                                   || std::ranges::count( leg.sides, aAbove ? std::pair( b, a ) : std::pair( a, b ) ) > 0;
                                        } );
                            } ) );
                };

                const int below = freeAt( false ), above = freeAt( true );
                const int used = lanes - below - above;
                const int usedHalf = aPitch * ( used - 1 ) / 2;

                // The lanes of a run with a part in them, off the board or on another road
                auto inTheWay = [&]( const SEG& aLine )
                {
                    const VECTOR2D way( aLine.B - aLine.A );
                    const VECTOR2I aside = KiROUND( VECTOR2D( -way.y, way.x ).Resize( aPitch * ( below - above ) / 2.0 ) );
                    const SEG      run( aLine.A + aside, aLine.B + aside ); // the middle of the lanes in use
                    int            count = 0;

                    auto laneOf = [&]( int aLane )
                    {
                        const VECTOR2I off = KiROUND( VECTOR2D( -way.y, way.x ).Resize( aPitch * aLane - usedHalf ) );
                        return SEG( run.A + off, run.B + off );
                    };

                    for( const PAD* pad : pads )
                    {
                        if( run.Distance( pad->GetPosition() ) >= usedHalf + pad->GetBoundingRadius() + apart )
                            continue;

                        for( int k = 0; k < used; ++k )
                            count += pad->GetEffectiveShape( leg.layer )->Collide( laneOf( k ), apart );
                    }

                    for( const SEG& edge : edges )
                    {
                        if( run.Distance( edge ) >= usedHalf + toEdge )
                            continue;

                        for( int k = 0; k < used; ++k )
                            count += laneOf( k ).Distance( edge ) < toEdge;
                    }

                    for( const GIVEN_ROAD& other : aRoads )
                    {
                        if( sharesNets( other ) || partHere( other ) )
                            continue;

                        const int room = usedHalf + aPitch * int( other.nets.size() + 1 ) / 2; // between the two lines

                        for( const GIVEN_ROAD::LEG& beside : other.legs )
                        {
                            int missing = 0;

                            for( int k = 0; beside.layer == leg.layer && k < beside.line.SegmentCount(); ++k )
                                missing = std::max( missing, room - beside.line.CSegment( k ).Distance( run ) );

                            count += std::min( used, ( missing + aPitch - 1 ) / aPitch );
                        }
                    }

                    return count;
                };

                for( size_t p = 0; p < places.size(); ++p )
                {
                    for( size_t k = 0; k < spots.size(); ++k )
                    {
                        // Between two places it runs straight with a slant somewhere on it
                        const VECTOR2I from = places[p], to = spots[k], way = to - from;
                        const int      both = std::min( std::abs( way.x ), std::abs( way.y ) );
                        const VECTOR2I slant( way.x < 0 ? -both : both, way.y < 0 ? -both : both );
                        const int      slants = both == 0 || way == slant ? 1 : SLANT_PLACES;

                        for( int place = 0; place < slants; ++place )
                        {
                            const VECTOR2I a = from + KiROUND( VECTOR2D( way - slant ) * place / ( SLANT_PLACES - 1 ) );
                            const VECTOR2I b = a + slant;
                            const double   blocked = [&]
                            {
                                double sum = moved( to );

                                for( const SEG& run : { SEG( from, a ), SEG( a, b ), SEG( b, to ) } )
                                    sum += run.A == run.B ? 0 : inTheWay( run );

                                return sum;
                            }();

                            for( int in = 0; in <= DIRECTIONS; ++in )
                            {
                                int corners = 0;
                                int out = in;

                                for( const VECTOR2I& run : { a - from, b - a, to - b } )
                                {
                                    if( run == VECTOR2I() )
                                        continue;

                                    corners += out == DIRECTIONS ? 0 : cornersOf( out, dirOf( run ) );
                                    out = dirOf( run );
                                }

                                for( int free = 0; free < int( best[p][in].size() ); ++free )
                                {
                                    const WAY&   before = best[p][in][free];
                                    const double cost = before.cost + blocked + std::max( 0, corners - free );

                                    if( before.cost == std::numeric_limits<double>::max() )
                                        continue;

                                    here[k][out].resize( drawnCorners + 1 );

                                    WAY& then = here[k][out][std::max( 0, free - corners )];

                                    if( cost < then.cost )
                                    {
                                        then.line = before.line;
                                        then.line.Append( a );
                                        then.line.Append( b );
                                        then.line.Append( to );
                                        then.cost = cost;
                                    }
                                }
                            }
                        }
                    }
                }

                places = std::move( spots );
                best = std::move( here );
            }

            const WAY* least = nullptr;

            for( const WAYS& ways : best )
            {
                for( const std::vector<WAY>& byFree : ways )
                {
                    for( const WAY& way : byFree )
                        least = !least || way.cost < least->cost ? &way : least;
                }
            }

            if( least )
            {
                leg.line = least->line;
                leg.line.Simplify();
            }
        }
    }
}


void AlignRoads( std::vector<GIVEN_ROAD>& aRoads, const BOARD& aBoard, int aPitch )
{
    auto goesOn = [&]( const GIVEN_ROAD& aRoad, const GIVEN_ROAD::LEG& aLeg, const VECTOR2I& aEnd )
    {
        return std::ranges::any_of( aRoads, [&]( const GIVEN_ROAD& aOther )
        {
            return std::ranges::any_of( aOther.nets, [&]( int n ) { return std::ranges::count( aRoad.nets, n ) > 0; } )
                   && std::ranges::any_of( aOther.legs, [&]( const GIVEN_ROAD::LEG& l ) { return &l != &aLeg && l.line.Distance( aEnd ) <= aPitch; } );
        } );
    };

    // How far aside the lanes of a wider road lie that a road's end runs straight on into
    auto offLanes = [&]( const GIVEN_ROAD& aRoad, PCB_LAYER_ID aLayer, const VECTOR2I& aEnd, const VECTOR2D& aAhead ) -> std::optional<double>
    {
        const VECTOR2D aside( -aAhead.y, aAhead.x );

        for( const GIVEN_ROAD& other : aRoads )
        {
            if( other.nets.size() <= aRoad.nets.size()
                || std::ranges::none_of( other.nets, [&]( int n ) { return std::ranges::count( aRoad.nets, n ) > 0; } ) )
            {
                continue;
            }

            for( const GIVEN_ROAD::LEG& leg : other.legs )
            {
                for( int end : { 0, 1 } )
                {
                    const SEG      piece = leg.line.CSegment( end ? -1 : 0 );
                    const VECTOR2D to( ( end ? piece.B : piece.A ) - aEnd );
                    const VECTOR2D on = VECTOR2D( end ? piece.A - piece.B : piece.B - piece.A ).Resize( 1.0 );

                    if( leg.layer == aLayer && on.Dot( aAhead ) > STRAIGHT_ON && std::abs( to.Dot( aAhead ) ) <= PINS_AHEAD
                        && std::abs( to.Dot( aside ) ) <= aPitch * other.nets.size() / 2.0 )
                    {
                        const double shift = aPitch * ( double( other.nets.size() ) - double( aRoad.nets.size() ) ) / 2;
                        return std::remainder( to.Dot( aside ) - shift, aPitch );
                    }
                }
            }
        }

        return std::nullopt;
    };

    for( GIVEN_ROAD& road : aRoads )
    {
        const double lanes = road.nets.size();

        for( GIVEN_ROAD::LEG& leg : road.legs )
        {
            for( int end : { 0, 1 } )
            {
                leg.line = leg.line.Reverse(); // twice, so it ends as it began

                const int last = leg.line.PointCount() - 1;

                // With one piece only, its other end would move too
                if( last < 2 )
                    continue;

                const VECTOR2I at = leg.line.CPoint( last );
                const VECTOR2D ahead = VECTOR2D( at - leg.line.CPoint( last - 1 ) ).Resize( 1.0 );
                const VECTOR2D aside( -ahead.y, ahead.x );

                std::vector<double> off; ///< of each pin, or the lanes ahead, from the nearest lane

                if( const std::optional<double> lane = offLanes( road, leg.layer, at, ahead ) )
                    off.push_back( *lane );
                else if( goesOn( road, leg, at ) )
                    continue;

                for( const FOOTPRINT* fp : off.empty() ? aBoard.Footprints() : FOOTPRINTS() )
                {
                    for( const PAD* pad : fp->Pads() )
                    {
                        const VECTOR2D to( pad->GetPosition() - at );

                        if( pad->IsOnLayer( leg.layer ) && std::ranges::count( road.nets, pad->GetNetCode() ) > 0
                            && to.Dot( ahead ) >= 0 && to.Dot( ahead ) <= PINS_AHEAD
                            && std::abs( to.Dot( aside ) ) <= aPitch * ( lanes + 1 ) / 2 )
                        {
                            off.push_back( std::remainder( to.Dot( aside ) - aPitch * ( lanes - 1 ) / 2, aPitch ) );
                        }
                    }
                }

                if( off.empty() )
                    continue;

                auto missed = [&]( double aBy )
                {
                    double sum = 0;

                    for( double pin : off )
                        sum += std::abs( std::remainder( pin - aBy, aPitch ) );

                    return std::pair( KiROUND( sum ), std::abs( aBy ) );
                };

                const VECTOR2I by = KiROUND( aside * std::ranges::min( off, {}, missed ) );
                const SEG      before = leg.line.CSegment( last - 2 );
                const SEG      moved( leg.line.CPoint( last - 1 ) + by, at + by );

                // The corner slides along the piece before it, as long as both keep their direction
                const OPT_VECTOR2I corner = moved.IntersectLines( before );

                if( !corner || VECTOR2D( *corner - before.A ).Dot( VECTOR2D( before.B - before.A ) ) <= 0
                    || VECTOR2D( moved.B - *corner ).Dot( ahead ) <= 0 )
                {
                    continue;
                }

                leg.line.SetPoint( last - 1, *corner );
                leg.line.SetPoint( last, moved.B );
            }
        }
    }
}
