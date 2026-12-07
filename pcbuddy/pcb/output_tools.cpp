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

#include <pcbuddy/pcb/output_tools.h>

#include <board.h>
#include <footprint.h>
#include <pcb_field.h>
#include <pcb_plot_params.h>
#include <pcbplot.h>
#include <pcb_plotter.h>
#include <exporters/gendrill_excellon_writer.h>
#include <exporters/place_file_exporter.h>
#include <exporters/step/exporter_step.h>
#include <layer_ids.h>
#include <lset.h>
#include <reporter.h>
#include <wildcards_and_files_ext.h>

#include <wx/dir.h>
#include <wx/ffile.h>
#include <wx/filename.h>
#include <wx/wfstream.h>
#include <wx/zipstrm.h>

#include <pcbuddy/agent/tool_registry.h>

#include <algorithm>
#include <map>
#include <memory>
#include <set>

using json = nlohmann::json;


namespace
{

using FILES = std::vector<wxString>;


std::string utf8( const wxString& aText )
{
    return aText.ToUTF8().data();
}


json filesJson( const FILES& aFiles )
{
    json files = json::array();

    for( const wxString& file : aFiles )
        files.push_back( utf8( file ) );

    return { { "count", files.size() }, { "files", files } };
}


/// The board's file base name; the board must have been saved.
wxString baseName( const OUTPUT_SESSION& aS )
{
    if( !aS.board || aS.board->GetFileName().IsEmpty() )
        throw TOOL_ERROR( "the board has no file: save it first so the project folder is known" );

    return wxFileName( aS.board->GetFileName() ).GetName();
}


/// The output folder, created when absent: the project's "fab" folder unless the session overrides it.
wxString fabDir( const OUTPUT_SESSION& aS )
{
    wxString name = baseName( aS );
    wxString dir;

    if( !aS.outputDir.empty() )
        dir = wxString::FromUTF8( aS.outputDir );
    else
        dir = wxFileName( aS.board->GetFileName() ).GetPath() + wxFileName::GetPathSeparator() + wxS( "fab" );

    if( !wxFileName::Mkdir( dir, wxS_DIR_DEFAULT, wxPATH_MKDIR_FULL ) )
        throw TOOL_ERROR( "cannot create the output folder " + utf8( dir ) );

    return dir;
}


wxString inDir( const wxString& aDir, const wxString& aName )
{
    return wxFileName( aDir, aName ).GetFullPath();
}


FILES doGerbers( OUTPUT_SESSION& aS )
{
    BOARD*   brd = aS.board;
    wxString dir = fabDir( aS );

    PCB_PLOT_PARAMS opts = brd->GetPlotOptions();
    opts.SetFormat( PLOT_FORMAT::GERBER );
    opts.SetUseGerberX2format( true );
    opts.SetIncludeGerberNetlistInfo( true );
    opts.SetUseGerberProtelExtensions( false );
    opts.SetDrillMarksType( DRILL_MARKS::NO_DRILL_SHAPE );

    LSET fab( { F_Mask, B_Mask, F_Paste, B_Paste, F_SilkS, B_SilkS, Edge_Cuts } );
    LSET layers = ( fab | LSET::AllCuMask() ) & brd->GetEnabledLayers();
    FILES files;

    for( PCB_LAYER_ID layer : layers.UIOrder() )
    {
        wxFileName fn( brd->GetFileName() );
        wxString   layerName = brd->GetLayerName( layer );

        PCB_PLOTTER::BuildPlotFileName( &fn, dir, layerName, FILEEXT::GerberFileExtension );

        std::unique_ptr<PLOTTER> plotter( StartPlotBoard( brd, &opts, layer, layerName, fn.GetFullPath(),
                                                          wxEmptyString, wxEmptyString ) );

        if( !plotter )
            throw TOOL_ERROR( "cannot write " + utf8( fn.GetFullPath() ) );

        PlotBoardLayers( brd, plotter.get(), LSEQ{ layer }, opts );
        plotter->EndPlot();
        files.push_back( fn.GetFullPath() );
    }

    return files;
}


FILES doDrill( OUTPUT_SESSION& aS, bool aMap )
{
    wxString dir = fabDir( aS );

    EXCELLON_WRITER writer( aS.board );
    writer.SetFormat( true, EXCELLON_WRITER::DECIMAL_FORMAT, 3, 3 );
    writer.SetOptions( false, false, VECTOR2I( 0, 0 ), false );
    writer.SetMapFileFormat( PLOT_FORMAT::PDF );

    if( !writer.CreateDrillandMapFilesSet( dir, true, aMap, nullptr ) )
        throw TOOL_ERROR( "cannot write the drill files into " + utf8( dir ) );

    return FILES( writer.GetCreatedFiles().begin(), writer.GetCreatedFiles().end() );
}


FILES doPosition( OUTPUT_SESSION& aS, const std::string& aSide )
{
    wxString dir = fabDir( aS );
    wxString base = baseName( aS );
    FILES    files;

    for( bool front : { true, false } )
    {
        if( aSide == ( front ? "back" : "front" ) )
            continue;

        PLACE_FILE_EXPORTER exporter( aS.board, true, false, false, true, false, front, !front, true, false, false );
        std::string         data = exporter.GenPositionData();
        wxString path = inDir( dir, PLACE_FILE_EXPORTER::DecorateFilename( base, front, !front ) + wxS( "-pos.csv" ) );
        wxFFile     file( path, wxS( "wb" ) );

        if( !file.IsOpened() || !file.Write( data.data(), data.size() ) )
            throw TOOL_ERROR( "cannot write " + utf8( path ) );

        files.push_back( path );
    }

    return files;
}


wxString csvCell( const wxString& aText )
{
    wxString text = aText;
    text.Replace( wxS( "\"" ), wxS( "\"\"" ) );
    return wxS( "\"" ) + text + wxS( "\"" );
}


wxString fieldText( const FOOTPRINT* aFp, const wxString& aName )
{
    const PCB_FIELD* field = aFp->GetField( aName );
    return field ? field->GetText() : wxString();
}


FILES doBom( OUTPUT_SESSION& aS )
{
    wxString dir = fabDir( aS );

    struct LINE
    {
        wxString value, footprint, mpn, manufacturer, lcsc;
        std::vector<wxString> refs;
    };

    std::map<std::pair<wxString, wxString>, LINE> lines;

    for( const FOOTPRINT* fp : aS.board->Footprints() )
    {
        if( fp->IsExcludedFromBOM() )
            continue;

        wxString               value = fp->GetValue();
        wxString               fpName = fp->GetFPID().GetLibItemName();
        LINE&                  line = lines[{ value, fpName }];

        if( line.refs.empty() )
        {
            line.value = value;
            line.footprint = fpName;
            line.mpn = fieldText( fp, wxS( "MPN" ) );
            line.manufacturer = fieldText( fp, wxS( "Manufacturer" ) );
            line.lcsc = fieldText( fp, wxS( "LCSC" ) );
        }

        line.refs.push_back( fp->GetReference() );
    }

    wxString csv = wxS( "Refs,Value,Footprint,Qty,MPN,Manufacturer,LCSC\n" );

    for( auto& [key, line] : lines )
    {
        std::sort( line.refs.begin(), line.refs.end(),
                   []( const wxString& a, const wxString& b ) { return a.CmpNoCase( b ) < 0; } );

        wxString refs;

        for( const wxString& ref : line.refs )
            refs += ( refs.empty() ? wxS( "" ) : wxS( " " ) ) + ref;

        csv += csvCell( refs ) + wxS( "," ) + csvCell( line.value ) + wxS( "," ) + csvCell( line.footprint )
               + wxString::Format( wxS( ",%zu," ), line.refs.size() ) + csvCell( line.mpn ) + wxS( "," )
               + csvCell( line.manufacturer ) + wxS( "," ) + csvCell( line.lcsc ) + wxS( "\n" );
    }

    wxString path = inDir( dir, baseName( aS ) + wxS( "-bom.csv" ) );
    wxFFile  file( path, wxS( "wb" ) );
    wxCharBuffer utf = csv.ToUTF8();

    if( !file.IsOpened() || !file.Write( utf.data(), strlen( utf.data() ) ) )
        throw TOOL_ERROR( "cannot write " + utf8( path ) );

    return { path };
}


wxString doStep( OUTPUT_SESSION& aS, bool aBoardOnly )
{
    wxString dir = fabDir( aS );

    EXPORTER_STEP_PARAMS params;
    params.m_Format = EXPORTER_STEP_PARAMS::FORMAT::STEP;
    params.m_Overwrite = true;
    params.m_BoardOnly = aBoardOnly;

    WX_STRING_REPORTER reporter;
    EXPORTER_STEP      exporter( aS.board, params, &reporter );
    exporter.m_outputFile = inDir( dir, baseName( aS ) + wxS( ".step" ) );

    if( !exporter.Export() )
        throw TOOL_ERROR( "STEP export failed: " + utf8( reporter.GetMessages() ) );

    return exporter.m_outputFile;
}


wxString doZip( const FILES& aFiles, const wxString& aPath )
{
    wxFFileOutputStream out( aPath );
    wxZipOutputStream   zip( out );

    if( !out.IsOk() )
        throw TOOL_ERROR( "cannot write " + utf8( aPath ) );

    for( const wxString& file : aFiles )
    {
        wxFFileInputStream in( file );

        if( !in.IsOk() )
            throw TOOL_ERROR( "cannot read " + utf8( file ) );

        zip.PutNextEntry( wxFileName( file ).GetFullName() );
        zip.Write( in );
        zip.CloseEntry();
    }

    if( !zip.Close() )
        throw TOOL_ERROR( "cannot finish " + utf8( aPath ) );

    return aPath;
}


/// The names of the files already in the output folder.
std::set<wxString> existingFiles( const OUTPUT_SESSION& aS )
{
    wxArrayString      paths;
    std::set<wxString> names;

    wxDir::GetAllFiles( fabDir( aS ), &paths, wxEmptyString, wxDIR_FILES );

    for( const wxString& path : paths )
        names.insert( wxFileName( path ).GetFullName() );

    return names;
}


/**
 * Register an export.  It writes files outside the board, so it counts as an edit (not offered in
 * Plan mode), refuses while a Manual review holds changes the user has not kept (the files would
 * carry them), and its result lists under "overwritten" the files that replaced earlier ones.
 */
void add( TOOL_REGISTRY& aTools, OUTPUT_SESSION* aS, const char* aName, const char* aDescription, json aProps,
          std::function<json( const json& )> aRun )
{
    PCBUDDY_TOOL tool;
    tool.name = aName;
    tool.description = aDescription;
    tool.inputSchema = { { "type", "object" }, { "properties", std::move( aProps ) } };
    tool.edits = true;
    tool.domain = TOOL_DOMAIN::PCB;
    tool.run = [aS, aRun = std::move( aRun )]( const json& aArgs )
    {
        if( aS->pending && aS->pending() )
        {
            throw TOOL_ERROR( "the board has changes under review that the user has not kept; ask the user to "
                              "Keep or Undo them (or Accept or Reject the review) before exporting" );
        }

        std::set<wxString> before = existingFiles( *aS );
        json               result = aRun( aArgs );
        json               overwritten = json::array();
        json               written = result["files"];

        if( result.contains( "zip" ) )
            written.push_back( result["zip"] );

        for( const json& file : written )
        {
            if( before.count( wxFileName( wxString::FromUTF8( file.get<std::string>() ) ).GetFullName() ) )
                overwritten.push_back( file );
        }

        result["overwritten"] = overwritten;
        return result;
    };
    aTools.Register( std::move( tool ) );
}

} // namespace


void RegisterOutputTools( TOOL_REGISTRY& aTools, OUTPUT_SESSION& aSession )
{
    OUTPUT_SESSION* s = &aSession;

    add( aTools, s, "export_gerbers",
         "Write Gerber X2 files for the board's fabrication layers (enabled copper layers, front and back mask, "
         "paste and silkscreen, and Edge.Cuts) into the project's fab folder, overwriting earlier files there. "
         "Zones are plotted as currently filled; refill them first if they are stale. The board must be saved. "
         "Returns the file paths.",
         json::object(), [s]( const json& ) { return filesJson( doGerbers( *s ) ); } );

    add( aTools, s, "export_drill",
         "Write the Excellon drill files (plated and non-plated, metric, decimal format) into the project's "
         "fab folder, overwriting earlier files there. The board must be saved. Returns the file paths.",
         { { "map", { { "type", "boolean" }, { "description", "also write a PDF drill map. Default false." } } } },
         [s]( const json& aArgs ) { return filesJson( doDrill( *s, aArgs.value( "map", false ) ) ); } );

    add( aTools, s, "export_position_file",
         "Write the pick-and-place position file as CSV (millimeters, origin at the page origin) into the "
         "project's fab folder, one file per side, overwriting earlier files there. Footprints marked DNP are "
         "left out. The board must be saved. Returns the file paths.",
         { { "side",
             { { "type", "string" },
               { "enum", { "front", "back", "both" } },
               { "description", "which side to write. Default both." } } } },
         [s]( const json& aArgs )
         {
             std::string side = aArgs.value( "side", "both" );

             if( side != "front" && side != "back" && side != "both" )
                 throw TOOL_ERROR( "side must be front, back or both" );

             return filesJson( doPosition( *s, side ) );
         } );

    add( aTools, s, "export_bom",
         "Write the bill of materials as CSV into the project's fab folder, overwriting an earlier file. "
         "Footprints are grouped by value and footprint name; columns are Refs, Value, Footprint, Qty, MPN, "
         "Manufacturer and LCSC (the last three come from fields of those names when the footprint has them). Footprints "
         "excluded from the BOM are left out. The board must be saved. Returns the file path.",
         json::object(), [s]( const json& ) { return filesJson( doBom( *s ) ); } );

    add( aTools, s, "export_step",
         "Write a STEP 3D model of the board into the project's fab folder, overwriting an earlier file. "
         "With components it loads every footprint's 3D model, which can take a minute on a large board. "
         "The board must be saved. Returns the file path.",
         { { "board_only", { { "type", "boolean" }, { "description", "omit the component models. Default false." } } } },
         [s]( const json& aArgs )
         { return filesJson( { doStep( *s, aArgs.value( "board_only", false ) ) } ); } );

    add( aTools, s, "export_fab_zip",
         "Write Gerbers, drill files, position files for both sides and the BOM (as export_gerbers, "
         "export_drill, export_position_file and export_bom do) and pack them into one zip in the project's "
         "fab folder, ready to send to a manufacturer. Returns the zip path and the files it holds.",
         json::object(),
         [s]( const json& )
         {
             FILES files = doGerbers( *s );

             for( const FILES& more : { doDrill( *s, false ), doPosition( *s, "both" ), doBom( *s ) } )
                 files.insert( files.end(), more.begin(), more.end() );

             wxString zip = doZip( files, inDir( fabDir( *s ), baseName( *s ) + wxS( "-fab.zip" ) ) );
             json     result = filesJson( files );
             result["zip"] = utf8( zip );
             return result;
         } );
}
