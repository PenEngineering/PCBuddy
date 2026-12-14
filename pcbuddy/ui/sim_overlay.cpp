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


#include <pcbuddy/ui/sim_overlay.h>

#include <base_units.h>
#include <class_draw_panel_gal.h>
#include <geometry/seg.h>
#include <gal/graphics_abstraction_layer.h>
#include <view/view.h>
#include <view/view_overlay.h>

#include <pcbuddy/pcb/copper_sim.h>
#include <pcbuddy/pcb/heat_sim.h>

#include <algorithm>
#include <cmath>
#include <climits>
#include <vector>


namespace
{

constexpr int SHADES = 128;


/// Blue, through green, to red.
KIGFX::COLOR4D shade( int aShade )
{
    double t = double( aShade ) / ( SHADES - 1 );

    return KIGFX::COLOR4D( std::clamp( 2 * t - 1, 0.0, 1.0 ), 1 - std::abs( 2 * t - 1 ),
                           std::clamp( 1 - 2 * t, 0.0, 1.0 ), 0.85 );
}


/// An overlay on a layer above the general one, so the cursor label is always drawn over the map
class TIP_OVERLAY : public KIGFX::VIEW_OVERLAY
{
public:
    /// The label's background, on a layer between the map and the text so the text quads cannot punch holes in it
    class BOX : public KIGFX::VIEW_OVERLAY
    {
    public:
        std::vector<int> ViewGetLayers() const override { return { LAYER_ROUTER_PREVIEW_COLLISION }; }
    };

    std::shared_ptr<BOX> box;

    std::vector<int> ViewGetLayers() const override { return { LAYER_SELECT_OVERLAY }; }

    /// The label is laid out from its left edge, not centred on its anchor like the GAL's default
    void ViewDraw( int aLayer, KIGFX::VIEW* aView ) const override
    {
        KIGFX::GAL* gal = aView->GetGAL();
        const GR_TEXT_H_ALIGN_T was = gal->GetHorizontalJustify();

        gal->SetHorizontalJustify( GR_TEXT_H_ALIGN_LEFT );
        KIGFX::VIEW_OVERLAY::ViewDraw( aLayer, aView );
        gal->SetHorizontalJustify( was );
    }
};


SIM_OVERLAY newOverlay( EDA_DRAW_PANEL_GAL* aCanvas, bool aTip = false )
{
    SIM_OVERLAY overlay = aTip ? std::make_shared<TIP_OVERLAY>() : std::make_shared<KIGFX::VIEW_OVERLAY>();

    aCanvas->GetView()->Add( overlay.get() );
    overlay->SetIsFill( true );
    overlay->SetIsStroke( false );
    return overlay;
}

} // namespace


void RemoveSimOverlay( EDA_DRAW_PANEL_GAL* aCanvas, SIM_OVERLAY& aOverlay, bool aRefresh )
{
    if( aOverlay && aCanvas )
    {
        if( auto* tip = dynamic_cast<TIP_OVERLAY*>( aOverlay.get() ); tip && tip->box )
        {
            tip->box->Clear();
            aCanvas->GetView()->Remove( tip->box.get() );
        }

        aOverlay->Clear();
        aCanvas->GetView()->Remove( aOverlay.get() );
        if( aRefresh )
            aCanvas->Refresh();
    }

    aOverlay.reset();
}


SIM_OVERLAY DrawHeatMap( EDA_DRAW_PANEL_GAL* aCanvas, const HEAT_SIM_RESULT& aResult, double aAmbientC,
                         PCB_LAYER_ID aLayer, const std::vector<float>* aTemps )
{
    if( aResult.hottest.empty() )
        return nullptr;

    // The layer's cells in a grid, so that each can be looked up beside its neighbours
    int side = 0, minX = INT_MAX, minY = INT_MAX, maxX = INT_MIN, maxY = INT_MIN;
    int count = 0;

    for( const HEAT_CELL& c : aResult.cells )
    {
        if( c.layer != aLayer )
            continue;

        side = c.side;
        minX = std::min( minX, c.pos.x );
        minY = std::min( minY, c.pos.y );
        maxX = std::max( maxX, c.pos.x );
        maxY = std::max( maxY, c.pos.y );
        ++count;
    }

    if( count == 0 )
        return nullptr;

    const int nx = ( maxX - minX ) / side + 1;
    const int ny = ( maxY - minY ) / side + 1;

    std::vector<float> temp( size_t( nx ) * ny, std::nanf( "" ) );

    for( size_t k = 0; k < aResult.cells.size(); ++k )
    {
        const HEAT_CELL& c = aResult.cells[k];

        if( c.layer == aLayer )
            temp[size_t( ( c.pos.y - minY ) / side ) * nx + ( c.pos.x - minX ) / side] = aTemps ? ( *aTemps )[k] : float( c.tempC );
    }

    // Each cell is drawn as sub x sub squares coloured from the four cells around them.  Squares only
    // go where there is a cell, so the edge of the copper stays where it is.
    const int sub = count * 16 > 1500000 ? 2 : 4;
    const double span = std::max( aResult.hottest.front().tempC - aAmbientC, 1e-9 );

    auto at = [&]( int aX, int aY, double aWeight, double& aSum, double& aWeights )
    {
        if( aX < 0 || aY < 0 || aX >= nx || aY >= ny || std::isnan( temp[size_t( aY ) * nx + aX] ) )
            return;

        aSum += aWeight * temp[size_t( aY ) * nx + aX];
        aWeights += aWeight;
    };

    SIM_OVERLAY overlay = newOverlay( aCanvas );
    std::vector<int> row( size_t( nx ) * sub );

    for( int iy = 0; iy < ny; ++iy )
    {
        for( int sy = 0; sy < sub; ++sy )
        {
            // Position among the cell centres, which is where the temperatures are known
            const double fy = iy + ( sy + 0.5 ) / sub - 0.5;
            const int    y0 = int( std::floor( fy ) );
            const double ty = fy - y0;

            for( int ix = 0; ix < nx; ++ix )
            {
                for( int sx = 0; sx < sub; ++sx )
                {
                    int& shadeOut = row[size_t( ix ) * sub + sx];

                    shadeOut = -1;

                    if( std::isnan( temp[size_t( iy ) * nx + ix] ) )
                        continue;

                    const double fx = ix + ( sx + 0.5 ) / sub - 0.5;
                    const int    x0 = int( std::floor( fx ) );
                    const double tx = fx - x0;
                    double       sum = 0, weights = 0;

                    at( x0, y0, ( 1 - tx ) * ( 1 - ty ), sum, weights );
                    at( x0 + 1, y0, tx * ( 1 - ty ), sum, weights );
                    at( x0, y0 + 1, ( 1 - tx ) * ty, sum, weights );
                    at( x0 + 1, y0 + 1, tx * ty, sum, weights );

                    shadeOut = std::clamp( int( ( sum / weights - aAmbientC ) / span * SHADES ), 0, SHADES - 1 );
                }
            }

            const int top = minY - side / 2 + int( ( int64_t( iy ) * sub + sy ) * side / sub );
            const int bottom = minY - side / 2 + int( ( int64_t( iy ) * sub + sy + 1 ) * side / sub );

            // A run of one colour is one rectangle
            for( size_t i = 0; i < row.size(); ++i )
            {
                if( row[i] < 0 )
                    continue;

                size_t last = i;

                while( last + 1 < row.size() && row[last + 1] == row[i] )
                    ++last;

                overlay->SetFillColor( shade( row[i] ) );
                overlay->Rectangle( VECTOR2I( minX - side / 2 + int( int64_t( i ) * side / sub ), top ),
                                    VECTOR2I( minX - side / 2 + int( int64_t( last + 1 ) * side / sub ), bottom ) );
                i = last;
            }
        }
    }

    aCanvas->GetView()->Update( overlay.get() );
    aCanvas->Refresh();
    return overlay;
}


SIM_OVERLAY DrawCopperMap( EDA_DRAW_PANEL_GAL* aCanvas, const COPPER_SIM_RESULT& aResult, bool aDensity,
                           PCB_LAYER_ID aLayer, double& aTop )
{
    std::vector<double> values;

    auto valueOf = [&]( const COPPER_PIECE& p ) { return aDensity ? p.density : p.drop; };

    // One scale for every layer.  The hottest 1 % share the top colour, or a single corner would
    // leave the rest of the board blue.
    for( const COPPER_PIECE& p : aResult.pieces )
    {
        if( valueOf( p ) >= 0 )
            values.push_back( valueOf( p ) );
    }

    if( values.empty() )
        return nullptr;

    size_t rank = ( values.size() - 1 ) * ( aDensity ? 0.99 : 1.0 );
    std::nth_element( values.begin(), values.begin() + rank, values.end() );

    aTop = std::max( values[rank], 1e-12 );

    auto shadeOf = [&]( const COPPER_PIECE& p )
    { return std::clamp( int( valueOf( p ) / aTop * SHADES ), 0, SHADES - 1 ); };

    SIM_OVERLAY overlay = newOverlay( aCanvas );
    const auto& pieces = aResult.pieces;

    // Cells come in rows, so a run of one colour is one rectangle
    for( size_t i = 0; i < pieces.size(); ++i )
    {
        const COPPER_PIECE& p = pieces[i];

        if( p.layer != aLayer || valueOf( p ) < 0 )
            continue;

        overlay->SetFillColor( shade( shadeOf( p ) ) );
        overlay->SetStrokeColor( shade( shadeOf( p ) ) );

        if( p.a != p.b )
        {
            overlay->Segment( p.a, p.b, p.width );
            continue;
        }

        size_t last = i;

        while( last + 1 < pieces.size() && pieces[last + 1].layer == aLayer && pieces[last + 1].a == pieces[last + 1].b
               && pieces[last + 1].a.y == p.a.y && pieces[last + 1].a.x == pieces[last].a.x + p.width
               && valueOf( pieces[last + 1] ) >= 0 && shadeOf( pieces[last + 1] ) == shadeOf( p ) )
        {
            ++last;
        }

        VECTOR2I half( p.width / 2, p.width / 2 );
        overlay->Rectangle( p.a - half, pieces[last].a + half );
        i = last;
    }

    // Red outlines on what carries more than its IPC-2221 rating: tracks on this layer, vias on any
    overlay->SetIsFill( false );
    overlay->SetStrokeColor( KIGFX::COLOR4D( 1.0, 0.0, 0.0, 1.0 ) );
    overlay->SetLineWidth( pcbIUScale.mmToIU( 0.1 ) );

    for( const COPPER_PIECE& p : pieces )
    {
        if( p.layer == aLayer && p.a != p.b && p.rated > 0 && p.amps > p.rated )
            overlay->Segment( p.a, p.b, p.width + pcbIUScale.mmToIU( 0.2 ) );
    }

    for( const COPPER_VIA& via : aResult.vias )
    {
        if( via.rated > 0 && via.amps > via.rated )
            overlay->Circle( via.pos, pcbIUScale.mmToIU( 0.5 ) );
    }

    aCanvas->GetView()->Update( overlay.get() );
    aCanvas->Refresh();
    return overlay;
}


bool HeatAt( const HEAT_SIM_RESULT& aResult, PCB_LAYER_ID aLayer, const VECTOR2I& aPos, double& aTempC,
             const std::vector<float>* aTemps )
{
    for( size_t k = 0; k < aResult.cells.size(); ++k )
    {
        const HEAT_CELL& c = aResult.cells[k];

        if( c.layer == aLayer && std::abs( c.pos.x - aPos.x ) <= c.side / 2 && std::abs( c.pos.y - aPos.y ) <= c.side / 2 )
        {
            aTempC = aTemps ? ( *aTemps )[k] : c.tempC;
            return true;
        }
    }

    return false;
}


const COPPER_PIECE* CopperAt( const COPPER_SIM_RESULT& aResult, PCB_LAYER_ID aLayer, const VECTOR2I& aPos )
{
    const COPPER_PIECE* found = nullptr;

    for( const COPPER_PIECE& p : aResult.pieces )
    {
        if( p.layer != aLayer || p.density < 0 || ( found && found->density >= p.density ) )
            continue;

        const bool inside = p.a == p.b ? std::abs( p.a.x - aPos.x ) <= p.width / 2 && std::abs( p.a.y - aPos.y ) <= p.width / 2
                                       : SEG( p.a, p.b ).Distance( aPos ) <= p.width / 2.0;

        if( inside )
            found = &p;
    }

    return found;
}


SIM_OVERLAY DrawTip( EDA_DRAW_PANEL_GAL* aCanvas, const VECTOR2I& aPos, const std::vector<wxString>& aLines )
{
    SIM_OVERLAY overlay = newOverlay( aCanvas, true );

    // Sized in screen pixels so it reads at any zoom
    const double px = aCanvas->GetView()->ToWorld( 1.0 );
    const int    size = int( 11 * px );
    const int    line = int( 17 * px );
    size_t       chars = 0;

    for( const wxString& text : aLines )
        chars = std::max( chars, text.length() );

    const VECTOR2I origin = aPos + VECTOR2I( int( 22 * px ), int( 20 * px ) );

    // The text is on this overlay; its box is a separate overlay one layer below
    overlay->SetIsStroke( true );
    overlay->SetIsFill( false );
    overlay->SetStrokeColor( KIGFX::COLOR4D( 1, 1, 1, 1 ) );
    overlay->SetGlyphSize( VECTOR2I( int( size * 0.72 ), size ) );
    overlay->SetLineWidth( std::max( 1.0, size / 7.0 ) );

    for( size_t i = 0; i < aLines.size(); ++i )
        overlay->BitmapText( aLines[i] + wxS( "_{}" ), origin + VECTOR2I( 0, int( i ) * line + int( size * 0.6 ) ), ANGLE_0 );

    auto box = std::make_shared<TIP_OVERLAY::BOX>();
    aCanvas->GetView()->Add( box.get() );
    std::static_pointer_cast<TIP_OVERLAY>( overlay )->box = box;

    box->SetIsFill( true );
    box->SetFillColor( KIGFX::COLOR4D( 0.07, 0.08, 0.11, 1.0 ) );
    box->SetIsStroke( true );
    box->SetStrokeColor( KIGFX::COLOR4D( 0.45, 0.5, 0.6, 1 ) );
    box->SetLineWidth( std::max( 1.0, px ) );
    box->Rectangle( origin - VECTOR2I( int( 8 * px ), int( 6 * px ) ),
                        origin + VECTOR2I( int( ( chars * 7.6 + 14 ) * px ), int( ( aLines.size() * 17 + 4 ) * px ) ) );

    aCanvas->GetView()->Update( overlay.get() );
    aCanvas->Refresh();
    return overlay;
}
