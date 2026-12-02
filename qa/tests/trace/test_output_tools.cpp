/*
 * This program source code file is part of Trace, a fork of KiCad.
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

#include "akira_fixture.h"

#include <footprint.h>

#include <trace/agent/tool_registry.h>
#include <trace/pcb/output_tools.h>

#include <wx/dir.h>
#include <wx/filefn.h>
#include <wx/filename.h>
#include <wx/wfstream.h>
#include <wx/zipstrm.h>

#include <memory>
#include <set>

using json = nlohmann::json;


namespace
{

struct OUTPUT_TOOLS_FIXTURE : AKIRA_BOARD
{
    OUTPUT_TOOLS_FIXTURE()
    {
        m_dir = wxFileName::CreateTempFileName( wxS( "trace_out" ) );
        wxRemoveFile( m_dir );
        m_dir += wxS( "_d" );
        m_board->SetFileName( TRACE_TEST::AkiraDir() + wxS( "/HWAkiraConsole.kicad_pcb" ) );
        m_session.board = m_board.get();
        m_session.outputDir = m_dir.ToStdString();
        RegisterOutputTools( m_tools, m_session );
    }

    ~OUTPUT_TOOLS_FIXTURE() { wxFileName::Rmdir( m_dir, wxPATH_RMDIR_RECURSIVE ); }

    json call( const std::string& aName, const json& aArgs = json::object() )
    {
        const TRACE_TOOL* tool = m_tools.Find( aName );
        BOOST_REQUIRE_MESSAGE( tool, "no tool " << aName );
        return tool->run( aArgs );
    }

    /// Every file the call named exists and is not empty.
    void CheckFiles( const json& aResult )
    {
        BOOST_REQUIRE( aResult["count"].get<int>() > 0 );

        for( const json& file : aResult["files"] )
        {
            wxFileName fn( wxString::FromUTF8( file.get<std::string>() ) );
            BOOST_CHECK_MESSAGE( fn.FileExists() && fn.GetSize() > 0, file );
            BOOST_CHECK( fn.GetFullPath().StartsWith( m_dir ) );
        }
    }

    wxString         m_dir;
    TOOL_REGISTRY    m_tools;
    OUTPUT_SESSION   m_session;
};


bool hasSuffix( const json& aResult, const std::string& aSuffix )
{
    for( const json& file : aResult["files"] )
    {
        std::string f = file.get<std::string>();

        if( f.size() >= aSuffix.size() && f.compare( f.size() - aSuffix.size(), aSuffix.size(), aSuffix ) == 0 )
            return true;
    }

    return false;
}

} // namespace


BOOST_AUTO_TEST_SUITE( TraceOutputTools )

BOOST_FIXTURE_TEST_CASE( NotOfferedInPlanMode, OUTPUT_TOOLS_FIXTURE )
{
    // Writing fab files is a side effect; Plan mode makes none
    json specs = m_tools.Specs( AGENT_MODE::PLAN );
    std::set<std::string> names;

    for( const json& spec : specs )
        names.insert( spec["name"] );

    for( const char* name : { "export_gerbers", "export_drill", "export_position_file", "export_bom", "export_step",
                              "export_fab_zip" } )
    {
        BOOST_CHECK_MESSAGE( !names.count( name ), name );
        BOOST_CHECK( m_tools.Find( name )->edits );
    }
}


BOOST_FIXTURE_TEST_CASE( RefusedWithPendingChanges, OUTPUT_TOOLS_FIXTURE )
{
    m_session.pending = []() { return true; };

    for( const char* name : { "export_gerbers", "export_drill", "export_position_file", "export_bom", "export_step",
                              "export_fab_zip" } )
    {
        BOOST_CHECK_THROW( call( name ), TOOL_ERROR );
    }

    // Nothing was written
    BOOST_CHECK( !wxDir::Exists( m_dir ) || !wxDir( m_dir ).HasFiles() );
}


BOOST_FIXTURE_TEST_CASE( ReportsOverwrittenFiles, OUTPUT_TOOLS_FIXTURE )
{
    json first = call( "export_bom" );
    BOOST_CHECK( first["overwritten"].empty() );

    json second = call( "export_bom" );
    BOOST_REQUIRE_EQUAL( second["overwritten"].size(), 1u );
    BOOST_CHECK_EQUAL( second["overwritten"][0], second["files"][0] );
}


BOOST_FIXTURE_TEST_CASE( Gerbers, OUTPUT_TOOLS_FIXTURE )
{
    size_t items = m_board->GetItemSet().size();
    json   r = call( "export_gerbers" );

    CheckFiles( r );
    BOOST_CHECK( hasSuffix( r, "-Edge_Cuts.gbr" ) );
    BOOST_CHECK( hasSuffix( r, "-F_Mask.gbr" ) );
    BOOST_CHECK( hasSuffix( r, "-B_Paste.gbr" ) || hasSuffix( r, "-F_Paste.gbr" ) );
    BOOST_CHECK( hasSuffix( r, "-F_Silkscreen.gbr" ) );
    BOOST_CHECK( hasSuffix( r, "-F_Cu.gbr" ) );
    BOOST_CHECK_EQUAL( m_board->GetItemSet().size(), items );

    // X2 attributes are on
    wxFFile file( wxString::FromUTF8( r["files"][0].get<std::string>() ), wxS( "rb" ) );
    wxString text;
    file.ReadAll( &text );
    BOOST_CHECK( text.Contains( wxS( "%TF." ) ) );
}


BOOST_FIXTURE_TEST_CASE( Drill, OUTPUT_TOOLS_FIXTURE )
{
    json r = call( "export_drill" );

    CheckFiles( r );
    BOOST_CHECK( hasSuffix( r, ".drl" ) );
    BOOST_CHECK( !hasSuffix( r, ".pdf" ) );

    json withMap = call( "export_drill", { { "map", true } } );
    BOOST_CHECK( hasSuffix( withMap, ".pdf" ) );
}


BOOST_FIXTURE_TEST_CASE( PositionFile, OUTPUT_TOOLS_FIXTURE )
{
    json both = call( "export_position_file" );
    CheckFiles( both );
    BOOST_CHECK_EQUAL( both["count"].get<int>(), 2 );

    json front = call( "export_position_file", { { "side", "front" } } );
    BOOST_CHECK_EQUAL( front["count"].get<int>(), 1 );
    BOOST_CHECK( hasSuffix( front, "-top-pos.csv" ) );
    BOOST_CHECK_THROW( call( "export_position_file", { { "side", "left" } } ), TOOL_ERROR );
}


BOOST_FIXTURE_TEST_CASE( BomGroupsByValueAndFootprint, OUTPUT_TOOLS_FIXTURE )
{
    json r = call( "export_bom" );
    CheckFiles( r );

    wxFFile  file( wxString::FromUTF8( r["files"][0].get<std::string>() ), wxS( "rb" ) );
    wxString text;
    file.ReadAll( &text );
    BOOST_CHECK( text.StartsWith( wxS( "Refs,Value,Footprint,Qty,MPN,Manufacturer,LCSC\n" ) ) );

    // The quantities add up to the footprints that are on the BOM
    long total = 0;
    long expected = 0;
    wxArrayString lines = wxSplit( text, '\n' );

    for( size_t i = 1; i < lines.size(); ++i )
    {
        // The quantity is the first number between commas after the closing quote of the footprint
        wxArrayString cells = wxSplit( lines[i], ',' );

        if( cells.size() >= 6 )
        {
            long qty = 0;
            cells[cells.size() - 4].ToLong( &qty );
            total += qty;
        }
    }

    for( const FOOTPRINT* fp : m_board->Footprints() )
        expected += fp->IsExcludedFromBOM() ? 0 : 1;

    BOOST_CHECK_EQUAL( total, expected );
    BOOST_CHECK( total > 0 );
}


BOOST_FIXTURE_TEST_CASE( FabZip, OUTPUT_TOOLS_FIXTURE )
{
    json r = call( "export_fab_zip" );
    CheckFiles( r );

    wxFFileInputStream in( wxString::FromUTF8( r["zip"].get<std::string>() ) );
    BOOST_REQUIRE( in.IsOk() );
    wxZipInputStream      zip( in );
    std::set<std::string> entries;

    while( std::unique_ptr<wxZipEntry> entry{ zip.GetNextEntry() } )
        entries.insert( entry->GetName().ToStdString() );

    BOOST_CHECK_EQUAL( entries.size(), r["count"].get<size_t>() );
    BOOST_CHECK( !entries.empty() );
}


BOOST_FIXTURE_TEST_CASE( StepBoardOnly, OUTPUT_TOOLS_FIXTURE )
{
    json r = call( "export_step", { { "board_only", true } } );
    CheckFiles( r );
}


BOOST_AUTO_TEST_CASE( UnsavedBoardIsAnError )
{
    BOARD          board;
    OUTPUT_SESSION session;
    TOOL_REGISTRY  tools;
    session.board = &board;
    RegisterOutputTools( tools, session );

    for( const char* name : { "export_gerbers", "export_drill", "export_position_file", "export_bom", "export_fab_zip" } )
        BOOST_CHECK_THROW( tools.Find( name )->run( json::object() ), TOOL_ERROR );
}

BOOST_AUTO_TEST_SUITE_END()
