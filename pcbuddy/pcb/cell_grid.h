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


#ifndef PCBUDDY_CELL_GRID_H
#define PCBUDDY_CELL_GRID_H

#include <geometry/shape_line_chain.h>
#include <geometry/shape_poly_set.h>

#include <algorithm>
#include <cmath>
#include <vector>


/// How much of each square cell a polygon covers.
struct CELL_GRID
{
    VECTOR2I           org;
    int                nx = 0, ny = 0, h = 0;
    std::vector<float> cover;

    VECTOR2I Centre( int aX, int aY ) const
    {
        return org + VECTOR2I( aX * h + h / 2, aY * h + h / 2 );
    }

    /// aFrame sets the origin and size, so that grids of one frame share cell indices.
    void Fill( const SHAPE_POLY_SET& aPoly, int aCell, const BOX2I& aFrame )
    {
        constexpr int SCANS = 4; // scanlines per cell row

        h = aCell;
        org = aFrame.GetOrigin();
        nx = aFrame.GetWidth() / h + 1;
        ny = aFrame.GetHeight() / h + 1;
        cover.assign( size_t( nx ) * ny, 0 );

        const double                     step = double( h ) / SCANS;
        std::vector<std::vector<double>> hits( size_t( ny ) * SCANS );

        auto addEdges = [&]( const SHAPE_LINE_CHAIN& aChain )
        {
            for( int i = 0; i < aChain.PointCount(); ++i )
            {
                VECTOR2D p( aChain.CPoint( i ) - org );
                VECTOR2D q( aChain.CPoint( ( i + 1 ) % aChain.PointCount() ) - org );

                if( p.y > q.y )
                    std::swap( p, q );

                int last = std::min<int>( hits.size(), std::ceil( q.y / step - 0.5 ) );

                for( int k = std::max<int>( 0, std::ceil( p.y / step - 0.5 ) ); k < last; ++k )
                    hits[k].push_back( p.x + ( q.x - p.x ) * ( ( k + 0.5 ) * step - p.y ) / ( q.y - p.y ) );
            }
        };

        for( int i = 0; i < aPoly.OutlineCount(); ++i )
        {
            addEdges( aPoly.COutline( i ) );

            for( int j = 0; j < aPoly.HoleCount( i ); ++j )
                addEdges( aPoly.CHole( i, j ) );
        }

        for( size_t k = 0; k < hits.size(); ++k )
        {
            std::sort( hits[k].begin(), hits[k].end() );
            float* row = &cover[( k / SCANS ) * nx];

            for( size_t i = 0; i + 1 < hits[k].size(); i += 2 )
            {
                double from = hits[k][i] / h;
                double to = hits[k][i + 1] / h;

                for( int x = std::max( 0, int( from ) ); x < nx && x < to; ++x )
                    row[x] += std::max( 0.0, std::min( to, x + 1.0 ) - std::max( from, double( x ) ) ) / SCANS;
            }
        }
    }
};

#endif
