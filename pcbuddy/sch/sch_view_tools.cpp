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


#include <pcbuddy/sch/sch_view_tools.h>

#include <plotters/plotter_png.h>
#include <sch_plotter.h>
#include <sch_render_settings.h>
#include <sch_screen.h>
#include <sch_sheet.h>
#include <sch_sheet_path.h>
#include <schematic.h>
#include <settings/color_settings.h>
#include <settings/settings_manager.h>

#include <math/util.h>

#include <wx/base64.h>

#include <pcbuddy/agent/tool_registry.h>
#include <pcbuddy/sch/sch_structure_tools.h>

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <iterator>

using json = nlohmann::json;


namespace
{

constexpr int    DEFAULT_PX = 1400;
constexpr int    MIN_PX = 64;
constexpr int    MAX_PX = 1600;
constexpr int    PLOT_DPI = 300; // arbitrary: the viewport scale below absorbs it
constexpr double FRAME_MARGIN_MM = 5;


/// The asked region, else everything drawn on aScreen with a margin.
BOX2I frameOf( SCH_SCREEN& aScreen, const json& aArgs )
{
    if( aArgs.contains( "region" ) )
    {
        const json& r = aArgs["region"];
        double      w = r.at( "width_mm" ).get<double>();
        double      h = r.at( "height_mm" ).get<double>();

        if( w <= 0 || h <= 0 )
            throw TOOL_ERROR( "view_schematic: region width_mm and height_mm must be above zero" );

        return BOX2I( VECTOR2I( schIUScale.mmToIU( r.at( "x_mm" ).get<double>() ),
                                schIUScale.mmToIU( r.at( "y_mm" ).get<double>() ) ),
                      VECTOR2I( schIUScale.mmToIU( w ), schIUScale.mmToIU( h ) ) );
    }

    BOX2I box;
    bool  first = true;

    for( SCH_ITEM* item : aScreen.Items() )
    {
        BOX2I own = item->GetBoundingBox();

        box = first ? own : box.Merge( own );
        first = false;
    }

    if( first )
        throw TOOL_ERROR( "view_schematic: the sheet is empty" );

    box.Inflate( schIUScale.mmToIU( FRAME_MARGIN_MM ) );
    return box;
}


/// aScreen over aFrame as a base64 PNG of aWidth x aHeight, or "" when the plotter failed.
std::string renderPng( SCH_SCREEN& aScreen, const BOX2I& aFrame, int aWidth, int aHeight )
{
    std::filesystem::path file = std::filesystem::temp_directory_path()
                                 / ( "pcbuddy_sch_" + KIID().AsStdString() + ".png" );

    COLOR_SETTINGS*     colors = ::GetColorSettings( DEFAULT_THEME );
    SCH_RENDER_SETTINGS render;
    PNG_PLOTTER         plotter;

    render.LoadColors( colors );
    render.SetDefaultPenWidth( schIUScale.MilsToIU( DEFAULT_LINE_WIDTH_MILS ) );

    plotter.SetPixelSize( aWidth, aHeight );
    plotter.SetResolution( PLOT_DPI );
    plotter.SetAntialias( true );
    plotter.SetBackgroundColor( colors->GetColor( LAYER_SCHEMATIC_BACKGROUND ) );
    plotter.SetRenderSettings( &render );
    plotter.SetColorMode( true );

    // As in view_board: the scale that puts the frame's width on aWidth pixels
    const double iusPerDecimil = schIUScale.IU_PER_MILS / 10;
    const double iuPerDeviceUnit = iusPerDecimil * 10000.0 / PLOT_DPI;

    plotter.SetViewport( aFrame.GetOrigin(), iusPerDecimil, double( aWidth ) / aFrame.GetWidth() * iuPerDeviceUnit,
                         false );

    std::string data;

    if( plotter.OpenFile( wxString::FromUTF8( file.string() ) ) && plotter.StartPlot( wxS( "1" ) ) )
    {
        aScreen.Plot( &plotter, SCH_PLOT_OPTS() );

        if( plotter.EndPlot() )
        {
            std::ifstream in( file, std::ios::binary );
            std::string   bytes( ( std::istreambuf_iterator<char>( in ) ), std::istreambuf_iterator<char>() );

            data = wxBase64Encode( bytes.data(), bytes.size() ).ToStdString();
        }
    }

    std::error_code ec;
    std::filesystem::remove( file, ec );
    return data;
}

} // namespace


void RegisterSchViewTools( TOOL_REGISTRY& aTools, SCH_EDIT_SESSION& aS )
{
    PCBUDDY_TOOL tool;

    tool.name = "view_schematic";
    tool.description =
            "Look at a schematic sheet: returns a PNG picture and the frame it shows in mm. sheet is a path or name "
            "from list_sheets (default the root). Give region {x_mm,y_mm,width_mm,height_mm} to zoom in and read "
            "detail; with none it shows everything drawn on the sheet. width_px defaults to 1400, 64 to 1600. Use it "
            "to judge how the schematic reads: signal flow, grouping and clutter that check_layout cannot see.";
    tool.inputSchema = json::parse( R"({"type":"object","properties":{"sheet":{"type":"string"},
        "region":{"type":"object","properties":{"x_mm":{"type":"number"},"y_mm":{"type":"number"},
                  "width_mm":{"type":"number"},"height_mm":{"type":"number"}},
                  "required":["x_mm","y_mm","width_mm","height_mm"]},
        "width_px":{"type":"integer"}}})" );
    tool.edits = false;
    tool.domain = TOOL_DOMAIN::SCH;
    tool.run = [&aS]( const json& aArgs ) -> json
    {
        try
        {
            int width = aArgs.value( "width_px", DEFAULT_PX );

            if( width < MIN_PX || width > MAX_PX )
                throw TOOL_ERROR( "view_schematic: width_px must be between " + std::to_string( MIN_PX ) + " and "
                                  + std::to_string( MAX_PX ) );

            SCH_SHEET_PATH sheet =
                    PCBuddyFindSheet( *aS.schematic, wxString::FromUTF8( aArgs.value( "sheet", "" ) ) );
            BOX2I frame = frameOf( *sheet.LastScreen(), aArgs );
            int   height = std::max( 1, KiROUND( double( width ) * frame.GetHeight() / frame.GetWidth() ) );

            if( height > MAX_PX )
            {
                width = std::max( 1, KiROUND( double( width ) * MAX_PX / height ) );
                height = MAX_PX;
            }

            // A screen shared by several sheets shows the references of whichever sheet was set last
            sheet.UpdateAllScreenReferences();
            std::string png = renderPng( *sheet.LastScreen(), frame, width, height );
            aS.schematic->CurrentSheet().UpdateAllScreenReferences();

            json result = { { "x_mm", schIUScale.IUTomm( frame.GetX() ) },
                            { "y_mm", schIUScale.IUTomm( frame.GetY() ) },
                            { "width_mm", schIUScale.IUTomm( frame.GetWidth() ) },
                            { "height_mm", schIUScale.IUTomm( frame.GetHeight() ) },
                            { "width_px", width },
                            { "height_px", height } };

            if( png.empty() )
                result["image_error"] = "the picture could not be rendered";
            else
                result["_image"] = { { "media_type", "image/png" }, { "data", png } };

            return result;
        }
        catch( const json::exception& e )
        {
            throw TOOL_ERROR( std::string( "view_schematic: bad arguments: " ) + e.what() );
        }
    };

    aTools.Register( std::move( tool ) );
}
