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

#include <pcbuddy/pcb/topo/ball_vias.h>

#include <board.h>
#include <drc/drc_engine.h>
#include <footprint.h>
#include <pad.h>
#include <pcb_track.h>

#include <algorithm>
#include <array>
#include <optional>
#include <set>

namespace
{
constexpr int    GRID_LINES = 5;    ///< a ball grid has at least this many rows and columns
constexpr double GRID_FILL = 0.5;   ///< and balls at this share of its places; pins about an edge fill less
constexpr int    GRID_SLACK = 20000; ///< a ball is at most this far off its place in the grid (nm)
constexpr int    SIDES = 4;         ///< the sides of a part, as PinSide has them

struct BALL_GRID
{
    VECTOR2I                 first; ///< the corner ball's place, as the part lies unturned
    VECTOR2I                 pitch;
    VECTOR2I                 last;  ///< column and row of the opposite corner
    std::map<PAD*, VECTOR2I> balls; ///< column and row of each
};


/// aAt as the part lies unturned, from its anchor.
VECTOR2I local( const FOOTPRINT& aPart, const VECTOR2I& aAt )
{
    VECTOR2I at = aAt - aPart.GetPosition();
    RotatePoint( at, -aPart.GetOrientation() );
    return at;
}


/// The least step between the places along one axis.
int stepOf( const std::vector<int>& aPlaces )
{
    int step = 0;

    for( size_t i = 1; i < aPlaces.size(); ++i )
    {
        const int gap = aPlaces[i] - aPlaces[i - 1];

        if( gap > GRID_SLACK && ( !step || gap < step ) )
            step = gap;
    }

    return step;
}


std::optional<BALL_GRID> gridOf( const FOOTPRINT& aPart )
{
    // Marks and thermal pads among the balls have another size
    std::map<std::pair<int, int>, std::vector<PAD*>> bySize;

    for( PAD* pad : aPart.Pads() )
    {
        if( const VECTOR2I size = pad->GetSize( pad->GetPrincipalLayer() ); pad->GetAttribute() == PAD_ATTRIB::SMD && pad->IsOnCopperLayer() )
            bySize[{ size.x, size.y }].push_back( pad );
    }

    if( bySize.empty() )
        return std::nullopt;

    const std::vector<PAD*>& pads =
            std::ranges::max_element( bySize, {}, []( const auto& s ) { return s.second.size(); } )->second;
    std::vector<int> xs, ys;

    for( PAD* pad : pads )
    {
        const VECTOR2I at = local( aPart, pad->GetPosition() );
        xs.push_back( at.x );
        ys.push_back( at.y );
    }

    std::ranges::sort( xs );
    std::ranges::sort( ys );

    BALL_GRID grid{ { xs.front(), ys.front() }, { stepOf( xs ), stepOf( ys ) }, { 0, 0 }, {} };

    if( !grid.pitch.x || !grid.pitch.y )
        return std::nullopt;

    grid.last = { KiROUND( double( xs.back() - xs.front() ) / grid.pitch.x ), KiROUND( double( ys.back() - ys.front() ) / grid.pitch.y ) };

    if( std::min( grid.last.x, grid.last.y ) + 1 < GRID_LINES || double( pads.size() ) < GRID_FILL * ( grid.last.x + 1 ) * ( grid.last.y + 1 ) )
        return std::nullopt;

    for( PAD* pad : pads )
    {
        const VECTOR2I off = local( aPart, pad->GetPosition() ) - grid.first;
        const VECTOR2I cell( KiROUND( double( off.x ) / grid.pitch.x ), KiROUND( double( off.y ) / grid.pitch.y ) );

        if( std::abs( off.x - cell.x * grid.pitch.x ) > GRID_SLACK || std::abs( off.y - cell.y * grid.pitch.y ) > GRID_SLACK )
            return std::nullopt;

        grid.balls[pad] = cell;
    }

    return grid;
}

} // namespace


std::map<PAD*, int> BallRings( const FOOTPRINT& aPart )
{
    std::map<PAD*, int> rings;

    if( const std::optional<BALL_GRID> grid = gridOf( aPart ) )
    {
        for( const auto& [pad, at] : grid->balls )
            rings[pad] = 1 + std::min( { at.x, at.y, grid->last.x - at.x, grid->last.y - at.y } );
    }

    return rings;
}


std::vector<std::vector<LINK_END>> LinkRows( const std::vector<std::array<PAD*, 2>>& aPins, const std::map<PAD*, int>& aBalls )
{
    std::map<const FOOTPRINT*, int>                      seen; ///< parts by the first link that has them
    std::map<std::pair<int, int>, std::vector<LINK_END>> rows;

    auto number = [&]( const PAD* aPad ) { return seen.emplace( aPad->GetParentFootprint(), int( seen.size() ) ).first->second; };

    for( size_t i = 0; i < aPins.size(); ++i )
    {
        for( int end : { 0, 1 } )
        {
            PAD* pad = aPins[i][end];
            PAD* far = aPins[i][1 - end];

            if( !pad )
                continue;

            if( !aBalls.count( pad ) )
                rows[{ number( pad ), PinSide( *pad ) }].emplace_back( i, end );
            else if( aBalls.count( far ) && number( pad ) < number( far ) )
                rows[{ number( pad ), SIDES + number( far ) }].emplace_back( i, end );
        }
    }

    std::vector<std::vector<LINK_END>> bySize;

    for( const auto& [row, links] : rows )
        bySize.push_back( links );

    std::ranges::stable_sort( bySize, std::greater(), []( const auto& links ) { return links.size(); } );
    return bySize;
}


std::vector<PIN_EXIT> PlanBallVias( const FOOTPRINT& aPart, const std::vector<PAD*>& aBalls,
                                    const std::function<bool( const PIN_EXIT& )>& aFits )
{
    const std::optional<BALL_GRID> grid = gridOf( aPart );

    if( !grid )
        return {};

    // A gap is named by the ball place at its upper left.  Each ball has the four about it, the one away from the
    // middle first and the one towards it last
    using GAP = std::pair<int, int>;

    struct WISH
    {
        GAP      gap;
        PIN_EXIT exit;
    };

    std::vector<std::vector<WISH>> wishes( aBalls.size() );

    for( size_t i = 0; i < aBalls.size(); ++i )
    {
        const VECTOR2I cell = grid->balls.at( aBalls[i] );
        const int      right = 2 * cell.x >= grid->last.x ? 1 : -1;
        const int      down = 2 * cell.y >= grid->last.y ? 1 : -1;

        for( const auto& [x, y] : { std::pair( right, down ), { right, -down }, { -right, down }, { -right, -down } } )
        {
            VECTOR2I off( x * grid->pitch.x / 2, y * grid->pitch.y / 2 );
            RotatePoint( off, aPart.GetOrientation() );

            const VECTOR2I at = aBalls[i]->GetPosition();
            WISH           wish{ { cell.x + std::min( x, 0 ), cell.y + std::min( y, 0 ) }, { aBalls[i], at + off, { at, at + off } } };

            if( aFits( wish.exit ) )
                wishes[i].push_back( std::move( wish ) );
        }
    }

    // One ball to a gap: a ball whose gaps are all taken gets one if those there can turn
    std::map<GAP, size_t>    owner;
    std::vector<const WISH*> has( aBalls.size(), nullptr );
    std::set<GAP>            asked;

    std::function<bool( size_t )> settle = [&]( size_t aBall )
    {
        for( const bool turning : { false, true } )
        {
            for( const WISH& wish : wishes[aBall] )
            {
                const auto at = owner.find( wish.gap );

                if( turning ? !asked.insert( wish.gap ).second || !settle( at->second ) : at != owner.end() )
                    continue;

                owner[wish.gap] = aBall;
                has[aBall] = &wish;
                return true;
            }
        }

        return false;
    };

    std::vector<PIN_EXIT> exits;

    for( size_t i = 0; i < aBalls.size(); ++i )
    {
        asked.clear();
        settle( i );
    }

    for( const WISH* wish : has )
    {
        if( wish )
            exits.push_back( wish->exit );
    }

    return exits;
}


std::vector<BALL_VIA> BallVias( BOARD& aBoard )
{
    const BOARD_DESIGN_SETTINGS& settings = aBoard.GetDesignSettings();
    DRC_ENGINE*                  drc = settings.m_DRCEngine.get();
    std::vector<BALL_VIA>        found;

    if( !drc )
        return found;

    for( FOOTPRINT* part : aBoard.Footprints() )
    {
        const std::optional<BALL_GRID> grid = gridOf( *part );

        if( !grid )
            continue;

        const VECTOR2I half = grid->pitch / 2;
        PAD*           ball = grid->balls.begin()->first;
        BOX2I          field( ball->GetPosition() );

        for( const auto& [pad, cell] : grid->balls )
            field.Merge( pad->GetPosition() );

        field.Inflate( std::max( half.x, half.y ) );

        // The rules may be for an area, so each place gets its own via: the engine remembers where an item was
        auto least = [&]( DRC_CONSTRAINT_T aType, const BOARD_ITEM* aOther, PCB_LAYER_ID aLayer )
        {
            int most = 0;

            for( const VECTOR2I& at : { field.GetCenter(), field.GetOrigin(), field.GetEnd() } )
            {
                PCB_VIA probe( &aBoard );
                probe.SetPosition( at );
                probe.SetWidth( PADSTACK::ALL_LAYERS, settings.GetCurrentViaSize() );
                probe.SetDrill( settings.GetCurrentViaDrill() );
                most = std::max( most, drc->EvalRules( aType, &probe, aOther, aLayer ).GetValue().Min() );
            }

            return most;
        };

        const PCB_LAYER_ID layer = ball->GetPrincipalLayer();
        const VECTOR2I     size = ball->GetSize( layer );
        const int          room = KiROUND( half.EuclideanNorm() ) - std::max( size.x, size.y ) / 2 - least( CLEARANCE_CONSTRAINT, ball, layer );

        if( settings.GetCurrentViaSize() / 2 <= room )
            continue;

        const int drill = least( HOLE_SIZE_CONSTRAINT, nullptr, UNDEFINED_LAYER );
        const int via = std::max( least( VIA_DIAMETER_CONSTRAINT, nullptr, UNDEFINED_LAYER ), drill + 2 * least( ANNULAR_WIDTH_CONSTRAINT, nullptr, layer ) );

        if( drill > 0 && via / 2 <= room )
            found.push_back( { field, { via, drill } } );
    }

    return found;
}


VIA_DIMENSION ViaAt( const std::vector<BALL_VIA>& aBallVias, const VECTOR2I& aAt, const VIA_DIMENSION& aUsual )
{
    const auto it = std::ranges::find_if( aBallVias, [&]( const BALL_VIA& aOne ) { return aOne.field.Contains( aAt ); } );
    return it == aBallVias.end() ? aUsual : it->via;
}
