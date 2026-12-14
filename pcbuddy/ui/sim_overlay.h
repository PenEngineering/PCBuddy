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


#ifndef PCBUDDY_SIM_OVERLAY_H
#define PCBUDDY_SIM_OVERLAY_H

#include <layer_ids.h>
#include <math/vector2d.h>

#include <wx/string.h>

#include <memory>
#include <vector>

class EDA_DRAW_PANEL_GAL;
struct COPPER_PIECE;
struct COPPER_SIM_RESULT;
struct HEAT_SIM_RESULT;

namespace KIGFX
{
class VIEW_OVERLAY;
}

using SIM_OVERLAY = std::shared_ptr<KIGFX::VIEW_OVERLAY>;


/// Take an overlay off the canvas.  aCanvas may be null, as it is when the editor is closing.
void RemoveSimOverlay( EDA_DRAW_PANEL_GAL* aCanvas, SIM_OVERLAY& aOverlay, bool aRefresh = true );

/// Temperature of one copper layer, blue at aAmbientC and red at the steady hottest cell; aTemps, one per cell, draws a
/// warm-up frame instead.  Null when there is nothing to draw.
SIM_OVERLAY DrawHeatMap( EDA_DRAW_PANEL_GAL* aCanvas, const HEAT_SIM_RESULT& aResult, double aAmbientC,
                         PCB_LAYER_ID aLayer, const std::vector<float>* aTemps = nullptr );

/**
 * Current density or voltage drop of one copper layer.  aTop gets the value drawn red (A/mm2, or volts).  The
 * overlay is null when there is nothing to draw.
 */
SIM_OVERLAY DrawCopperMap( EDA_DRAW_PANEL_GAL* aCanvas, const COPPER_SIM_RESULT& aResult, bool aDensity,
                           PCB_LAYER_ID aLayer, double& aTop );

/// The temperature the solver found for the cell of aLayer under aPos; false when no copper is there.
bool HeatAt( const HEAT_SIM_RESULT& aResult, PCB_LAYER_ID aLayer, const VECTOR2I& aPos, double& aTempC,
             const std::vector<float>* aTemps = nullptr );

/// A small label of text lines beside aPos, drawn as large as the screen needs to read it.
SIM_OVERLAY DrawTip( EDA_DRAW_PANEL_GAL* aCanvas, const VECTOR2I& aPos, const std::vector<wxString>& aLines );

/// The most loaded piece of copper on aLayer under aPos, or null.
const COPPER_PIECE* CopperAt( const COPPER_SIM_RESULT& aResult, PCB_LAYER_ID aLayer, const VECTOR2I& aPos );

#endif
