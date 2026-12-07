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


#include <pcbuddy/pcb/view_tools.h>

#include <board.h>
#include <footprint.h>
#include <pad.h>
#include <pcb_plot_params.h>
#include <pcb_painter.h>
#include <pcb_track.h>
#include <pcbplot.h>
#include <plotters/plotter_png.h>
#include <settings/color_settings.h>
#include <settings/settings_manager.h>
#include <zone.h>

#include <math/util.h>

#include <wx/base64.h>

#include <pcbuddy/agent/tool_registry.h>

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <memory>
#include <set>

using json = nlohmann::json;


namespace
{

constexpr int    DEFAULT_PX = 1024;
constexpr int    MIN_PX = 64;
constexpr int    MAX_PX = 1600;
constexpr size_t LIST_CAP = 60;
constexpr int    PLOT_DPI = 300; // arbitrary: the viewport scale below absorbs it
constexpr double FRAME_MARGIN_MM = 2;


double mmOf( int aIU )
{
    return pcbIUScale.IUTomm( aIU );
}


std::string utf8( const wxString& aText )
{
    return aText.ToUTF8().data();
}


BOX2I ofRegion( const json& aRegion )
{
    double w = aRegion.at( "width_mm" ).get<double>();
    double h = aRegion.at( "height_mm" ).get<double>();

    if( w <= 0 || h <= 0 )
        throw TOOL_ERROR( "view_board: region width_mm and height_mm must be above zero" );

    return BOX2I( VECTOR2I( pcbIUScale.mmToIU( aRegion.at( "x_mm" ).get<double>() ),
                            pcbIUScale.mmToIU( aRegion.at( "y_mm" ).get<double>() ) ),
                  VECTOR2I( pcbIUScale.mmToIU( w ), pcbIUScale.mmToIU( h ) ) );
}


/// The area to show, with a margin around a footprint or net, or the board when nothing is asked.
BOX2I frameOf( BOARD& aBoard, const json& aArgs )
{
    int given = int( aArgs.contains( "region" ) ) + int( aArgs.contains( "ref" ) ) + int( aArgs.contains( "net" ) );

    if( given > 1 )
        throw TOOL_ERROR( "view_board: give only one of region, ref and net" );

    BOX2I box;

    if( aArgs.contains( "region" ) )
        return ofRegion( aArgs["region"] );

    if( aArgs.contains( "ref" ) )
    {
        std::string ref = aArgs["ref"].get<std::string>();
        FOOTPRINT*  fp = aBoard.FindFootprintByReference( wxString::FromUTF8( ref ) );

        if( !fp )
            throw TOOL_ERROR( "view_board: no footprint " + ref );

        box = fp->GetBoundingBox( false );
    }
    else if( aArgs.contains( "net" ) )
    {
        std::string   name = aArgs["net"].get<std::string>();
        NETINFO_ITEM* net = aBoard.FindNet( wxString::FromUTF8( name ) );

        if( !net )
            throw TOOL_ERROR( "view_board: no net " + name );

        for( FOOTPRINT* fp : aBoard.Footprints() )
        {
            for( PAD* pad : fp->Pads() )
            {
                if( pad->GetNetCode() == net->GetNetCode() )
                    box.Merge( pad->GetBoundingBox() );
            }
        }

        for( PCB_TRACK* t : aBoard.Tracks() )
        {
            if( t->GetNetCode() == net->GetNetCode() )
                box.Merge( t->GetBoundingBox() );
        }

        if( box.GetWidth() == 0 && box.GetHeight() == 0 )
            throw TOOL_ERROR( "view_board: net " + name + " has no pads or tracks to frame" );
    }
    else
    {
        box = aBoard.ComputeBoundingBox( false );

        if( box.GetWidth() == 0 || box.GetHeight() == 0 )
            throw TOOL_ERROR( "view_board: the board is empty; give a region" );
    }

    box.Inflate( pcbIUScale.mmToIU( FRAME_MARGIN_MM ) );
    return box;
}


/// The layers to draw, back to front so the front copper and silkscreen end up on top.
LSEQ layersOf( BOARD& aBoard, const json& aArgs )
{
    LSET wanted;

    if( aArgs.contains( "layers" ) )
    {
        for( const json& name : aArgs["layers"] )
        {
            PCB_LAYER_ID layer = aBoard.GetLayerID( wxString::FromUTF8( name.get<std::string>() ) );

            if( layer == UNDEFINED_LAYER )
                throw TOOL_ERROR( "view_board: unknown layer " + name.get<std::string>() );

            wanted.set( layer );
        }

        if( wanted.none() )
            throw TOOL_ERROR( "view_board: layers is empty" );
    }
    else
    {
        wanted = aBoard.GetEnabledLayers() & aBoard.GetVisibleLayers();
    }

    LSEQ order;

    for( PCB_LAYER_ID layer : wanted.Seq() )
    {
        if( layer < PCB_LAYER_ID_COUNT )
            order.push_back( layer );
    }

    // LSET::Seq runs front to back for copper; reverse so later layers are drawn over earlier ones
    std::reverse( order.begin(), order.end() );
    return order;
}


/// The plot of aLayers over aFrame as a PNG of aWidth x aHeight, or "" when the plotter failed.
std::string renderPng( BOARD& aBoard, const LSEQ& aLayers, const BOX2I& aFrame, int aWidth, int aHeight )
{
    PCB_PLOT_PARAMS opts = aBoard.GetPlotOptions();
    COLOR_SETTINGS* colors = ::GetColorSettings( DEFAULT_THEME );

    opts.SetColorSettings( colors );
    opts.SetMirror( false );
    opts.SetNegative( false );
    opts.SetPlotFrameRef( false );

    std::filesystem::path file = std::filesystem::temp_directory_path()
                                 / ( "pcbuddy_view_" + KIID().AsStdString() + ".png" );

    PNG_PLOTTER plotter;

    plotter.SetPixelSize( aWidth, aHeight );
    plotter.SetResolution( PLOT_DPI );
    plotter.SetAntialias( true );
    plotter.SetBackgroundColor( colors->GetColor( LAYER_PCB_BACKGROUND ) );

    KIGFX::PCB_RENDER_SETTINGS renderSettings;

    renderSettings.LoadColors( colors );
    renderSettings.SetDefaultPenWidth( pcbIUScale.mmToIU( 0.0212 ) );
    plotter.SetRenderSettings( &renderSettings );

    // The plotter maps IU to pixels as IU * scale / iuPerDeviceUnit, so pick the scale that puts the frame's width on aWidth
    const double iusPerDecimil = pcbIUScale.IU_PER_MILS / 10;
    const double iuPerDeviceUnit = iusPerDecimil * 10000.0 / PLOT_DPI;
    const double scale = double( aWidth ) / aFrame.GetWidth() * iuPerDeviceUnit;

    plotter.SetColorMode( true );
    plotter.SetViewport( aFrame.GetOrigin(), iusPerDecimil, scale, false );

    std::string data;

    if( plotter.OpenFile( wxString::FromUTF8( file.string() ) ) && plotter.StartPlot( wxS( "1" ) ) )
    {
        PlotBoardLayers( &aBoard, &plotter, aLayers, opts );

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


/// What is inside aFrame, for a model that cannot see the picture and as a legend for one that can.
json summaryOf( BOARD& aBoard, const BOX2I& aFrame )
{
    json                  refs = json::array();
    std::set<std::string> nets;
    size_t                footprints = 0;
    size_t                tracks = 0;
    size_t                vias = 0;
    size_t                zones = 0;

    for( FOOTPRINT* fp : aBoard.Footprints() )
    {
        if( !aFrame.Intersects( fp->GetBoundingBox( false ) ) )
            continue;

        if( footprints++ < LIST_CAP )
            refs.push_back( utf8( fp->GetReference() ) );

        for( PAD* pad : fp->Pads() )
        {
            if( pad->GetNetCode() > 0 && aFrame.Intersects( pad->GetBoundingBox() ) )
                nets.insert( utf8( pad->GetNetname() ) );
        }
    }

    for( PCB_TRACK* t : aBoard.Tracks() )
    {
        if( !aFrame.Intersects( t->GetBoundingBox() ) )
            continue;

        ( t->Type() == PCB_VIA_T ? vias : tracks )++;

        if( t->GetNetCode() > 0 )
            nets.insert( utf8( t->GetNetname() ) );
    }

    for( ZONE* z : aBoard.Zones() )
    {
        if( aFrame.Intersects( z->GetBoundingBox() ) )
            ++zones;
    }

    json netList = json::array();

    for( const std::string& n : nets )
    {
        if( netList.size() < LIST_CAP )
            netList.push_back( n );
    }

    return { { "x_mm", mmOf( aFrame.GetX() ) },
             { "y_mm", mmOf( aFrame.GetY() ) },
             { "width_mm", mmOf( aFrame.GetWidth() ) },
             { "height_mm", mmOf( aFrame.GetHeight() ) },
             { "footprints", footprints },
             { "footprint_refs", refs },
             { "tracks", tracks },
             { "vias", vias },
             { "zones", zones },
             { "net_count", nets.size() },
             { "nets", netList },
             { "truncated", footprints > LIST_CAP || nets.size() > LIST_CAP } };
}

} // namespace


void RegisterViewTools( TOOL_REGISTRY& aTools, PCB_EDIT_SESSION& aS )
{
    PCBUDDY_TOOL tool;

    tool.name = "view_board";
    tool.description =
            "Look at the board: returns a PNG picture plus a JSON summary of the frame (bounding box, footprints, "
            "tracks, vias, zones and nets inside it). Frame it with ONE of region {x_mm,y_mm,width_mm,height_mm}, "
            "ref (a footprint, with a 2 mm margin) or net (all its pads and tracks); with none it shows the whole "
            "board. layers is a list of layer names, default every visible layer. width_px is the picture width, "
            "default 1024, 64 to 1600; the height follows the frame's shape (at most 1600). Zoom into a region or "
            "footprint to read detail. When the model cannot take pictures only the summary is returned. "
            "Layers are drawn opaque, so a copper pour hides what is under it: to inspect one copper layer pass just that "
            "layer plus Edge.Cuts. Zones are shown as last filled; the board is not changed.";
    tool.inputSchema = json::parse( R"({"type":"object","properties":{
        "region":{"type":"object","properties":{"x_mm":{"type":"number"},"y_mm":{"type":"number"},
                  "width_mm":{"type":"number"},"height_mm":{"type":"number"}},
                  "required":["x_mm","y_mm","width_mm","height_mm"]},
        "ref":{"type":"string"},"net":{"type":"string"},
        "layers":{"type":"array","items":{"type":"string"}},
        "width_px":{"type":"integer"}}})" );
    tool.edits = false;
    tool.domain = TOOL_DOMAIN::PCB;
    tool.run = [&aS]( const json& aArgs ) -> json
    {
        try
        {
            BOARD& board = *aS.board;
            int    width = aArgs.value( "width_px", DEFAULT_PX );

            if( width < MIN_PX || width > MAX_PX )
                throw TOOL_ERROR( "view_board: width_px must be between " + std::to_string( MIN_PX ) + " and "
                                  + std::to_string( MAX_PX ) );

            BOX2I frame = frameOf( board, aArgs );
            LSEQ  layers = layersOf( board, aArgs );
            int   height = std::max( 1, KiROUND( double( width ) * frame.GetHeight() / frame.GetWidth() ) );

            if( height > MAX_PX )
            {
                width = std::max( 1, KiROUND( double( width ) * MAX_PX / height ) );
                height = MAX_PX;
            }

            json result = summaryOf( board, frame );
            result["width_px"] = width;
            result["height_px"] = height;

            std::string png = renderPng( board, layers, frame, width, height );

            if( png.empty() )
                result["image_error"] = "the picture could not be rendered; the summary is still valid";
            else
                result["_image"] = { { "media_type", "image/png" }, { "data", png } };

            return result;
        }
        catch( const json::exception& e )
        {
            throw TOOL_ERROR( std::string( "view_board: bad arguments: " ) + e.what() );
        }
    };

    aTools.Register( std::move( tool ) );
}
