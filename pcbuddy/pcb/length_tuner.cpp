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

#include <pcbuddy/pcb/length_tuner.h>

#include <board.h>
#include <math/util.h>
#include <pcb_track.h>

#include <pcbuddy/pcb/clearance_check.h>

#include <algorithm>
#include <cmath>


namespace
{

constexpr int MAX_HEIGHT = 3000000; ///< meanders stand at most 3 mm off the track


double lengthOf( const BUILT& aBuilt )
{
    double length = 0;

    for( const auto& item : aBuilt.items )
    {
        if( item->Type() != PCB_VIA_T )
            length += static_cast<PCB_TRACK*>( item.get() )->GetLength();
    }

    return length;
}

} // namespace


int AddMeanders( BOARD& aBoard, BUILT& aBuilt, int aExtra )
{
    double added = 0;

    for( bool progress = true; progress && added < aExtra; )
    {
        progress = false;

        // The longest straight segment left
        PCB_TRACK* seg = nullptr;
        size_t     at = 0;

        for( size_t i = 0; i < aBuilt.items.size(); ++i )
        {
            auto* t = static_cast<PCB_TRACK*>( aBuilt.items[i].get() );

            if( t->Type() == PCB_TRACE_T && ( !seg || t->GetLength() > seg->GetLength() ) )
                seg = t, at = i;
        }

        if( !seg )
            break;

        PCB_LAYER_ID layer = seg->GetLayer();
        int          width = seg->GetWidth();
        double       space = width + 3.0 * seg->GetOwnClearance( layer ); // between leg centres
        double       c = space / 4;                                        // 45 degree corner run
        double       length = seg->GetLength();
        int          bumps = int( ( length - 2 * space ) / ( 2 * space ) );
        VECTOR2D     u = VECTOR2D( seg->GetEnd() - seg->GetStart() ) / length;
        double       want = aExtra - added;

        if( bumps < 1 )
            break;

        // One bump adds 2 h + 4 c (sqrt 2 - 2); use as few bumps as a height under the cap allows
        auto heightFor = [&]( int n ) { return ( want / n - 4 * c * ( M_SQRT2 - 2 ) ) / 2; };
        int  n = 1;

        while( n < bumps && heightFor( n ) > MAX_HEIGHT )
            ++n;

        double height = std::clamp( heightFor( n ), 3 * c, double( MAX_HEIGHT ) );
        double start = ( length - ( 2 * n - 1 ) * space - 4 * c + 2 * c ) / 2; // centre the bumps

        // Lower the meanders until one side clears the board
        for( ; height >= 3 * c && !progress; height *= 0.7 )
        {
            for( int side : { 1, -1 } )
            {
                VECTOR2D              v( -u.y * side, u.x * side );
                std::vector<VECTOR2I> pts{ seg->GetStart() };

                auto pt = [&]( double x, double y )
                {
                    pts.push_back( seg->GetStart() + VECTOR2I( KiROUND( u.x * x + v.x * y ), KiROUND( u.y * x + v.y * y ) ) );
                };

                for( int i = 0; i < n; ++i )
                {
                    double x = start + i * 2 * space;
                    pt( x, 0 );
                    pt( x + c, c );
                    pt( x + c, height - c );
                    pt( x + 2 * c, height );
                    pt( x + space, height );
                    pt( x + space + c, height - c );
                    pt( x + space + c, c );
                    pt( x + space + 2 * c, 0 );
                }

                pts.push_back( seg->GetEnd() );

                TRACK_REQUEST req;
                req.net = seg->GetNetname();
                req.layer = layer;
                req.widthMm = pcbIUScale.IUTomm( width );
                req.points = pts;
                req.snap45 = false;
                req.arcCorners = false;

                BUILT                    meander = BuildTrack( aBoard, req );
                std::vector<BOARD_ITEM*> items;
                std::vector<UNCHECKED>   unchecked;
                bool                     clear = true;

                for( auto& item : meander.items )
                    items.push_back( item.get() );

                for( const DRC_HIT& hit : CheckItems( aBoard, items, unchecked ) )
                    clear &= hit.kind.EndsWith( wxS( "_margin" ) );

                if( !clear )
                    continue;

                added += lengthOf( meander ) - length;
                aBuilt.items.erase( aBuilt.items.begin() + at );

                for( auto& item : meander.items )
                    aBuilt.items.push_back( std::move( item ) );

                progress = true;
                break;
            }
        }
    }

    return int( added );
}
