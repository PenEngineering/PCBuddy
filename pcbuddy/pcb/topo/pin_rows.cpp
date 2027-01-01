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

#include <pcbuddy/pcb/topo/pin_rows.h>

#include <board.h>
#include <footprint.h>
#include <geometry/seg.h>
#include <pad.h>

#include <algorithm>
#include <cmath>
#include <map>
#include <optional>
#include <set>

namespace
{
constexpr size_t FEW_PADS = 4;        ///< a part with no more pads than this has no pin rows
constexpr int    ROW_DEPTH = 3000000; ///< a row of vias is at most this far from its pins (nm)
constexpr int    ROW_STEP = 50000;    ///< depths tried for a row (nm)
constexpr int    ROW_SPLIT = 3;       ///< pins further apart than this many pitches are in different rows

struct PIN
{
    PIN_EXIT exit;
    double   along; ///< place along the side
    double   half;  ///< half the pad's size across the side
    double   room;  ///< what it takes in the row: half the pitch of a via, or of a track that passes
    double   spot;  ///< where its via or track goes along the side
};

struct SIDE
{
    VECTOR2D         out;   ///< off the part
    VECTOR2D         along; ///< the way the pins follow each other
    std::vector<PIN> pins;
    std::vector<PIN> others; ///< all of the side: those beside and between them need a way out too
    bool             tight;  ///< the pins stand closer than vias can
};


/// Places for vias and tracks as near their pins as the room each takes allows, in the same order.
std::vector<double> spread( const std::vector<PIN>& aPins )
{
    // Pins closer than the pitch share their shift: blocks grow until none overlaps the next
    struct BLOCK
    {
        double sum;
        int    count;
    };

    std::vector<BLOCK>  blocks;
    std::vector<double> before; ///< from the first pin's place, with none to spare

    for( size_t i = 0; i < aPins.size(); ++i )
    {
        before.push_back( i ? before.back() + aPins[i - 1].room + aPins[i].room : 0 );
        blocks.push_back( { aPins[i].along - before.back(), 1 } );

        while( blocks.size() > 1
               && blocks.back().sum / blocks.back().count < blocks[blocks.size() - 2].sum / blocks[blocks.size() - 2].count )
        {
            BLOCK last = blocks.back();
            blocks.pop_back();
            blocks.back().sum += last.sum;
            blocks.back().count += last.count;
        }
    }

    std::vector<double> at;

    for( const BLOCK& block : blocks )
    {
        for( int k = 0; k < block.count; ++k )
            at.push_back( block.sum / block.count + before[at.size()] );
    }

    return at;
}


/// Straight off a pin and then at 45 degrees to a place aDeep off it and aAside along its side.
std::vector<VECTOR2I> wayOff( const VECTOR2I& aPin, const SIDE& aSide, double aDeep, double aAside )
{
    const VECTOR2D pin( aPin );
    const double   straight = aDeep - std::copysign( std::abs( aAside ), aDeep );
    const VECTOR2D bend = pin + aSide.out * straight;
    const VECTOR2D end = pin + aSide.out * aDeep + aSide.along * aAside;

    std::vector<VECTOR2I> way = { aPin };

    if( std::abs( aAside ) > 1 )
        way.push_back( VECTOR2I( KiROUND( bend.x ), KiROUND( bend.y ) ) );

    way.push_back( VECTOR2I( KiROUND( end.x ), KiROUND( end.y ) ) );
    return way;
}

} // namespace


/// The way off the part from one of its sides, as PinSide() numbers them.
static VECTOR2D outward( const FOOTPRINT& aPart, int aSide )
{
    const VECTOR2D outs[4] = { { -1, 0 }, { 1, 0 }, { 0, -1 }, { 0, 1 } };
    VECTOR2D       out = outs[aSide];
    RotatePoint( out, aPart.GetOrientation() );
    return out;
}


VECTOR2D PinOutward( const PAD& aPad )
{
    return outward( *aPad.GetParentFootprint(), PinSide( aPad ) );
}


int PinSide( const PAD& aPad )
{
    const FOOTPRINT* fp = aPad.GetParentFootprint();

    auto local = [&]( const VECTOR2I& aAt )
    {
        VECTOR2I p = aAt - fp->GetPosition();
        RotatePoint( p, -fp->GetOrientation() );
        return p;
    };

    BOX2I box( local( fp->Pads().front()->GetPosition() ), VECTOR2I( 0, 0 ) );

    for( const PAD* pad : fp->Pads() )
        box.Merge( local( pad->GetPosition() ) );

    const VECTOR2I p = local( aPad.GetPosition() );
    const int      off[4] = { p.x - box.GetLeft(), box.GetRight() - p.x, p.y - box.GetTop(), box.GetBottom() - p.y };

    return int( std::min_element( off, off + 4 ) - off );
}


std::vector<PIN_EXIT> PlanPinRows( BOARD& aBoard, const std::vector<PIN_EXIT>& aPins, const std::set<PAD*>& aPassing, int aPitch,
                                   int aTrackPitch, int aStart, const std::function<bool( const std::vector<PIN_EXIT>& )>& aFits,
                                   const std::function<bool( const PIN_EXIT& )>& aFree )
{
    std::vector<SIDE> rows;

    for( FOOTPRINT* fp : aBoard.Footprints() )
    {
        if( fp->Pads().size() <= FEW_PADS )
            continue;

        SIDE sides[4];

        for( int s = 0; s < 4; ++s )
        {
            const VECTOR2D out = outward( *fp, s );
            sides[s].out = out;
            sides[s].along = VECTOR2D( -out.y, out.x );
        }

        std::vector<std::pair<int, double>> places[4]; ///< how far off the part, in steps, and how far along the side
        std::set<int>                       lines[4];  ///< those where the pins of a side stand; pads under the part and at its corners do not

        for( PAD* pad : fp->Pads() )
        {
            const int      s = PinSide( *pad );
            const double   along = VECTOR2D( pad->GetPosition() ).Dot( sides[s].along );
            const int      line = KiROUND( VECTOR2D( pad->GetPosition() ).Dot( sides[s].out ) / ROW_STEP );

            places[s].emplace_back( line, along );

            auto pin = std::find_if( aPins.begin(), aPins.end(), [&]( const PIN_EXIT& e ) { return e.pad == pad; } );

            if( pin != aPins.end() || aPassing.count( pad ) )
                lines[s].insert( line );

            const BOX2I  size = pad->GetBoundingBox();
            const double across = ( std::abs( sides[s].out.x ) * size.GetWidth() + std::abs( sides[s].out.y ) * size.GetHeight() ) / 2;

            if( pin != aPins.end() )
                sides[s].pins.push_back( { *pin, along, across, aPitch / 2.0, along } );
            else if( aPassing.count( pad ) )
                sides[s].pins.push_back( { { pad, {}, {} }, along, across, aTrackPitch / 2.0, along } );
        }

        for( int s = 0; s < 4; ++s )
        {
            if( sides[s].pins.empty() )
                continue;

            std::sort( places[s].begin(), places[s].end() );
            std::sort( sides[s].pins.begin(), sides[s].pins.end(), []( const PIN& a, const PIN& b ) { return a.along < b.along; } );

            // The whole side shares the room, vias and the tracks between them; then only the vias are laid
            const std::vector<double> spots = spread( sides[s].pins );

            for( size_t i = 0; i < spots.size(); ++i )
                sides[s].pins[i].spot = spots[i];

            sides[s].others = sides[s].pins;
            std::erase_if( sides[s].pins, [&]( const PIN& pin ) { return aPassing.count( pin.exit.pad ) > 0; } );

            double pitch = std::numeric_limits<double>::max();

            for( size_t i = 1; i < places[s].size(); ++i )
            {
                if( places[s][i].first == places[s][i - 1].first && lines[s].count( places[s][i].first )
                    && places[s][i].second - places[s][i - 1].second > ROW_STEP )
                    pitch = std::min( pitch, places[s][i].second - places[s][i - 1].second );
            }

            // Those that go the same way, by their road or on their own
            std::map<std::pair<int, bool>, std::vector<PIN>> ways;

            for( const PIN& pin : sides[s].pins )
            {
                const bool outward = VECTOR2D( pin.exit.wish - pin.exit.pad->GetPosition() ).Dot( sides[s].out ) > 0;
                ways[{ pin.exit.road, pin.exit.road < 0 && outward }].push_back( pin );
            }

            for( const auto& [way, pins] : ways )
            {
                for( const PIN& pin : pins )
                {
                    if( &pin == &pins.front() || pin.along - rows.back().pins.back().along > ROW_SPLIT * pitch + ROW_STEP )
                        rows.push_back( { sides[s].out, sides[s].along, {}, sides[s].others, pitch < aPitch } );

                    rows.back().pins.push_back( pin );
                }
            }
        }
    }

    const int             most = aPitch / ROW_STEP * ROW_STEP; ///< the furthest along the side, in whole steps
    std::vector<PIN_EXIT> laid;
    std::set<std::pair<PAD*, std::vector<int>>> shut; ///< ways off a pin with no room for them; more rows do not free them

    while( !rows.empty() )
    {
        // The longest row chooses first
        auto pick = std::max_element( rows.begin(), rows.end(), []( const SIDE& a, const SIDE& b ) { return a.pins.size() < b.pins.size(); } );
        SIDE row = *pick;
        rows.erase( pick );

        double half = 0, line = -std::numeric_limits<double>::max(), shift = 0;

        for( size_t i = 0; i < row.pins.size(); ++i )
        {
            half = std::max( half, row.pins[i].half );
            line = std::max( line, VECTOR2D( row.pins[i].exit.pad->GetPosition() ).Dot( row.out ) );
            shift = std::max( shift, std::abs( row.pins[i].spot - row.pins[i].along ) );
        }

        struct WAY
        {
            PIN_EXIT            exit;
            std::optional<bool> free; ///< among what stands there already, once that is asked
        };

        auto isFree = [&]( WAY& aWay )
        {
            if( !aWay.free )
            {
                std::pair<PAD*, std::vector<int>> key{ aWay.exit.pad, {} };

                for( const VECTOR2I& at : aWay.exit.way )
                    key.second.insert( key.second.end(), { at.x, at.y } );

                aWay.free = !shut.count( key ) && aFree( aWay.exit );

                if( !*aWay.free )
                    shut.insert( std::move( key ) );
            }

            return *aWay.free;
        };

        // The ways a pin beside it could take past a row this deep
        std::map<std::pair<PAD*, int>, std::vector<WAY>> known;

        auto waysPast = [&]( const PIN& aPin, double aDepth ) -> std::vector<WAY>&
        {
            auto [at, fresh] = known.try_emplace( { aPin.exit.pad, KiROUND( aDepth ) } );

            for( int way : { 1, -1 } )
            {
                for( int aside = -most; fresh && aside <= most; aside += ROW_STEP )
                {
                    PIN_EXIT       exit = aPin.exit;
                    const VECTOR2I pin = exit.pad->GetPosition();
                    const double   deep = line + way * aDepth - VECTOR2D( pin ).Dot( row.out );

                    if( std::abs( aside ) > std::abs( deep ) )
                        continue;

                    exit.way = wayOff( pin, row, deep, aside );
                    exit.way.push_back( exit.way.back() + VECTOR2I( row.out * double( way * aPitch ) ) );
                    at->second.push_back( { std::move( exit ), {} } );
                }
            }

            return at->second;
        };

        // Whether the row leaves each pin beside it that has no via yet, and is not shut in already, a way past
        auto leavesWays = [&]( const std::vector<PIN_EXIT>& aRow, double aDepth )
        {
            auto apart = [&]( const PIN_EXIT& aWay )
            {
                for( size_t k = 1; k < aWay.way.size(); ++k )
                {
                    const SEG track( aWay.way[k - 1], aWay.way[k] );

                    for( const PIN_EXIT& exit : aRow )
                    {
                        if( track.Distance( exit.way.back() ) < ( aPitch + aTrackPitch ) / 2 - 1 )
                            return false;

                        for( size_t n = 1; n < exit.way.size(); ++n )
                        {
                            if( track.Distance( SEG( exit.way[n - 1], exit.way[n] ) ) < aTrackPitch - 1 )
                                return false;
                        }
                    }
                }

                return true;
            };

            for( const PIN& pin : row.others )
            {
                auto same = [&]( const PIN_EXIT& e ) { return e.pad == pin.exit.pad; };

                if( std::ranges::any_of( aRow, same ) || std::ranges::any_of( laid, same ) )
                    continue;

                if( pin.along < row.pins.front().along - 2 * aPitch || pin.along > row.pins.back().along + 2 * aPitch )
                    continue;

                std::vector<WAY>& ways = waysPast( pin, aDepth );

                if( std::ranges::none_of( ways, [&]( WAY& w ) { return apart( w.exit ) && isFree( w ); } ) && std::ranges::any_of( ways, isFree ) )
                    return false;
            }

            return true;
        };

        struct TRY
        {
            double                copper;
            double                depth;
            std::vector<PIN_EXIT> exits;
        };

        // Laid nearest to its pins and wishes; the way along the side counts twice, or every row would slide to its wishes
        auto lay = [&]( bool aLeavesWays, int aStandOff )
        {
            std::vector<TRY> tries;

            for( int slide = aLeavesWays ? -most : 0; slide <= ( aLeavesWays ? most : 0 ); slide += ROW_STEP )
            {
                for( int way : { 1, -1 } )
                {
                    for( double depth = std::max( half + aStandOff, shift + std::abs( slide ) ); depth <= ROW_DEPTH + half; depth += ROW_STEP )
                    {
                        TRY one{ 0, depth, {} };

                        for( const PIN& pin : row.pins )
                        {
                            PIN_EXIT       exit = pin.exit;
                            const VECTOR2I at = exit.pad->GetPosition();
                            const double   deep = line + way * depth - VECTOR2D( at ).Dot( row.out );

                            exit.way = wayOff( at, row, deep, pin.spot - pin.along + slide );
                            one.copper += std::abs( deep ) + 2.0 * std::abs( slide ) + VECTOR2D( exit.way.back() - exit.wish ).EuclideanNorm();
                            one.exits.push_back( std::move( exit ) );
                        }

                        tries.push_back( std::move( one ) );
                    }
                }
            }

            std::stable_sort( tries.begin(), tries.end(), []( const TRY& a, const TRY& b ) { return a.copper < b.copper; } );

            auto found = std::find_if( tries.begin(), tries.end(),
                                       [&]( const TRY& t ) { return ( !aLeavesWays || leavesWays( t.exits, t.depth ) ) && aFits( t.exits ); } );

            if( found == tries.end() )
                return false;

            laid.insert( laid.end(), found->exits.begin(), found->exits.end() );
            return true;
        };

        // The pins of a tight side fan out before their vias: a track still turns between the two, where there is room for it.
        // A row that would shut in a pin beside it moves along its side; only one that finds no such place does shut it in
        if( ( row.tight && lay( true, aStart + aTrackPitch ) ) || lay( true, aStart ) || lay( false, aStart ) )
            continue;

        if( row.pins.size() < 2 )
            continue;

        size_t cut = row.pins.size() / 2;

        for( size_t i = 1; i < row.pins.size(); ++i )
        {
            if( row.pins[i].along - row.pins[i - 1].along > row.pins[cut].along - row.pins[cut - 1].along + ROW_STEP )
                cut = i;
        }

        SIDE rest = row;
        rest.pins.assign( row.pins.begin() + cut, row.pins.end() );
        row.pins.resize( cut );
        rows.push_back( std::move( row ) );
        rows.push_back( std::move( rest ) );
    }

    return laid;
}
