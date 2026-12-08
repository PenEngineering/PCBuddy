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

#include <boost/test/unit_test.hpp>

#include <pcbuddy/agent/tool_registry.h>
#include <pcbuddy/core/datasheet_tools.h>

#include <wx/utils.h>

#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <thread>

using json = nlohmann::json;
namespace fs = std::filesystem;


namespace
{

const char* FIXTURE = R"(# LM1117 Low-Dropout Linear Regulator

## 1 Features

- 800 mA output current
- Fixed 3.3 V output

## 6 Pin Configuration and Functions

| Pin | Name | Description |
|-----|------|-------------|
| 1 | GND/ADJ | Ground or adjust |
| 2 | VOUT | Output voltage |
| 3 | VIN | Input voltage |

## 8 Application and Implementation

### 8.2 Typical Application

A 10 uF tantalum capacitor on VOUT is required for stability.
Place a 10 uF input capacitor close to VIN.

## 9 Layout
)";


/// A project folder in the temp dir with one cached datasheet, lm1117.md, newer than its lm1117.pdf.
struct DATASHEET_FIXTURE
{
    DATASHEET_FIXTURE()
    {
        project = fs::temp_directory_path() / ( "pcbuddy_ds_" + std::to_string( wxGetProcessId() ) );
        fs::remove_all( project );
        fs::create_directories( project / ".pcbuddy" / "datasheets" );

        std::ofstream( project / "lm1117.pdf" ) << "%PDF-1.4 fake";
        std::ofstream( project / ".pcbuddy" / "datasheets" / "lm1117.md" ) << FIXTURE;
        fs::last_write_time( project / ".pcbuddy" / "datasheets" / "lm1117.md",
                             fs::last_write_time( project / "lm1117.pdf" ) + std::chrono::seconds( 5 ) );

        // No real conversion is launched by the cases that do not ask for one
        wxSetEnv( "PCBUDDY_DOCLING_PYTHON", "/nonexistent/python" );
        RegisterDatasheetTools( tools, project.string(), hooks() );
    }

    ~DATASHEET_FIXTURE()
    {
        wxUnsetEnv( "PCBUDDY_DOCLING_PYTHON" );
        fs::remove_all( project );
    }

    DATASHEET_HOOKS hooks()
    {
        DATASHEET_HOOKS h;
        h.library = project / "library";
        h.fetch = [this]( const std::string& aUrl )
        {
            ++fetches;

            if( aUrl.find( "wmsc.lcsc.com" ) != std::string::npos )
                return std::string( aUrl.find( "C1" ) != std::string::npos
                                            ? R"({"result":{"pdfUrl":"https://datasheet.lcsc.com/pdf/ams1117.pdf?productCode=C1"}})"
                                            : R"({"result":null})" );

            return body;
        };
        h.lcscOf = []( const std::string& aRef ) { return std::string( aRef == "U3" ? "C1" : aRef == "U1" ? "C9" : "" ); };
        h.datasheetOf = []( const std::string& aRef ) -> std::string
        {
            if( aRef == "U1" )
                return "https://example.com/ds/lm1117.pdf?rev=2";

            if( aRef == "U2" )
                return "~";

            throw TOOL_ERROR( "no symbol " + aRef );
        };
        return h;
    }

    json run( const std::string& aTool, const json& aArgs ) { return tools.Find( aTool )->run( aArgs ); }

    std::string error( const std::string& aTool, const json& aArgs )
    {
        try
        {
            run( aTool, aArgs );
        }
        catch( const TOOL_ERROR& e )
        {
            return e.what();
        }

        return std::string();
    }

    fs::path      project;
    TOOL_REGISTRY tools;
    int           fetches = 0;
    std::string   body = "%PDF-1.7 downloaded";
};

} // namespace


BOOST_FIXTURE_TEST_SUITE( DatasheetTools, DATASHEET_FIXTURE )


BOOST_AUTO_TEST_CASE( CachedIngestReturnsOutline )
{
    json r = run( "ingest_datasheet", { { "path", "lm1117.pdf" } } );

    BOOST_CHECK_EQUAL( r["status"], "ready" );
    BOOST_CHECK_EQUAL( r["name"], "lm1117" );
    BOOST_CHECK_EQUAL( r["lines"], 23 );
    BOOST_REQUIRE_EQUAL( r["outline"].size(), 6u );
    BOOST_CHECK_EQUAL( r["outline"][2]["title"], "6 Pin Configuration and Functions" );
    BOOST_CHECK_EQUAL( r["outline"][2]["line"], 8 );
    BOOST_CHECK_EQUAL( r["outline"][4]["level"], 3 );
}


BOOST_AUTO_TEST_CASE( SearchFindsLinesWithContext )
{
    json r = run( "datasheet_search", { { "name", "lm1117" }, { "query", "VOUT capacitor" } } );

    BOOST_REQUIRE( !r["hits"].empty() );
    BOOST_CHECK_EQUAL( r["hits"][0]["line"], 20 ); // the only line with both words
    BOOST_CHECK_EQUAL( r["hits"][0]["matched_words"], 2 );
    BOOST_CHECK_EQUAL( r["hits"][0]["section"], "8.2 Typical Application" );
    BOOST_CHECK( r["hits"][0]["text"].get<std::string>().find( "18: ### 8.2" ) != std::string::npos );

    BOOST_CHECK( run( "datasheet_search", { { "name", "lm1117" }, { "query", "zzqx" } } )["hits"].empty() );
    BOOST_CHECK( error( "datasheet_search", { { "name", "nope" }, { "query", "x" } } ).find( "no ingested" )
                 != std::string::npos );
}


BOOST_AUTO_TEST_CASE( SectionByHeadingAndLine )
{
    json r = run( "datasheet_section", { { "name", "lm1117.md" }, { "heading", "pin configuration" } } );

    BOOST_CHECK_EQUAL( r["start_line"], 8 );
    BOOST_CHECK_EQUAL( r["end_line"], 15 ); // stops before "## 8 Application"
    BOOST_CHECK( r["text"].get<std::string>().find( "| 3 | VIN |" ) != std::string::npos );
    BOOST_CHECK( !r.contains( "truncated" ) );

    // A level-2 section takes in its level-3 subsections
    r = run( "datasheet_section", { { "name", "lm1117" }, { "heading", "8 Application and Implementation" } } );
    BOOST_CHECK( r["text"].get<std::string>().find( "tantalum" ) != std::string::npos );

    r = run( "datasheet_section", { { "name", "lm1117" }, { "line", 20 }, { "count", 2 } } );
    BOOST_CHECK_EQUAL( r["section"], "8.2 Typical Application" );
    BOOST_CHECK_EQUAL( r["text"].get<std::string>().rfind( "20: A 10 uF", 0 ), 0u );
}


BOOST_AUTO_TEST_CASE( LongSectionIsTruncated )
{
    std::ofstream out( project / ".pcbuddy" / "datasheets" / "big.md" );
    out << "# Registers\n";

    for( int i = 0; i < 2000; ++i )
        out << "| REG" << i << " | 0x" << i << " | some register description text |\n";

    out.close();

    json r = run( "datasheet_section", { { "name", "big" }, { "heading", "Registers" } } );

    BOOST_CHECK( r["truncated"].get<bool>() );
    BOOST_CHECK_LE( r["text"].get<std::string>().size(), 12u * 1024 );
    BOOST_CHECK( r["note"].get<std::string>().find( "line=" ) != std::string::npos );
}


BOOST_AUTO_TEST_CASE( RatingsFlagHeatAndVoltage )
{
    // 10 V to 3.3 V at 0.12 A is 0.8 W: too much for SOT-89, fine for SOT-223
    json r = run( "check_ratings",
                  { { "heat", { { { "ref", "U1" }, { "vin_v", 10 }, { "vout_v", 3.3 }, { "current_a", 0.12 },
                                  { "package", "Package_TO_SOT_SMD:SOT-89-3" } },
                                { { "ref", "U2" }, { "vin_v", 10 }, { "vout_v", 3.3 }, { "current_a", 0.12 },
                                  { "package", "Package_TO_SOT_SMD:SOT-223-3_TabPin2" } } } },
                    { "voltage", { { { "ref", "U3" }, { "applied_v", 45 }, { "rating_v", 36 } } } } } );

    BOOST_CHECK_EQUAL( r["heat"][0]["verdict"], "too_hot" );
    BOOST_CHECK_EQUAL( r["heat"][1]["verdict"], "ok" );
    BOOST_CHECK_EQUAL( r["voltage"][0]["verdict"], "over_rating" );
    BOOST_CHECK( !r["ok"].get<bool>() );
}


BOOST_AUTO_TEST_CASE( ListShowsCachedDatasheets )
{
    json r = run( "list_datasheets", json::object() );

    BOOST_REQUIRE_EQUAL( r["datasheets"].size(), 1u );
    BOOST_CHECK_EQUAL( r["datasheets"][0]["name"], "lm1117" );
}


BOOST_AUTO_TEST_CASE( UrlIsDownloadedOnce )
{
    const std::string url = "https://example.com/files/tps62162.pdf";

    // The download lands in the cache; the conversion cannot start without python
    BOOST_CHECK( error( "ingest_datasheet", { { "url", url } } ).find( "python not found" ) != std::string::npos );
    BOOST_CHECK( fs::exists( project / "library" / "tps62162.pdf" ) );

    error( "ingest_datasheet", { { "url", url } } );
    BOOST_CHECK_EQUAL( fetches, 1 );

    body = "{\"error\":\"not found\"}";
    BOOST_CHECK( error( "ingest_datasheet", { { "url", "https://example.com/x.pdf" } } ).find( "neither" )
                 != std::string::npos );
}


BOOST_AUTO_TEST_CASE( RefUsesDatasheetField )
{
    // U1's field is a URL; the download is named after its last path segment, not the query
    error( "ingest_datasheet", { { "ref", "U1" } } );
    // U1's LCSC number has no datasheet at LCSC, so the field is used after the lookup
    BOOST_CHECK_EQUAL( fetches, 2 );
    BOOST_CHECK( fs::exists( project / "library" / "lm1117.pdf" ) );

    BOOST_CHECK( error( "ingest_datasheet", { { "ref", "U2" } } ).find( "no datasheet" ) != std::string::npos );
    BOOST_CHECK( error( "ingest_datasheet", { { "ref", "U9" } } ).find( "no symbol" ) != std::string::npos );
}


BOOST_AUTO_TEST_CASE( RefPrefersLcscDatasheet )
{
    // U3 has an LCSC number with a datasheet: its link is used, the Datasheet field is never asked
    error( "ingest_datasheet", { { "ref", "U3" } } );
    BOOST_CHECK_EQUAL( fetches, 2 );
    BOOST_CHECK( fs::exists( project / "library" / "ams1117.pdf" ) );
}


BOOST_AUTO_TEST_CASE( IngestRunsOffUiWithUiHook )
{
    BOOST_CHECK( !tools.Find( "ingest_datasheet" )->background ); // no hook: stays on the UI thread

    int             uiCalls = 0;
    int             fetchesOnUi = 0;
    bool            onUi = false;
    DATASHEET_HOOKS h = hooks();
    h.fetch = [&]( const std::string& )
    {
        fetchesOnUi += onUi;
        return body;
    };
    h.onUi = [&]( std::function<json()> aFn )
    {
        ++uiCalls;
        onUi = true;
        json r = aFn();
        onUi = false;
        return r;
    };

    TOOL_REGISTRY bg;
    RegisterDatasheetTools( bg, project.string(), h );
    BOOST_CHECK( bg.Find( "ingest_datasheet" )->background );

    // The LCSC and Datasheet field lookups and the conversion start go to the UI thread; the download does not
    try
    {
        bg.Find( "ingest_datasheet" )->run( { { "ref", "U1" } } );
    }
    catch( const TOOL_ERROR& )
    {
    }

    BOOST_CHECK_EQUAL( uiCalls, 3 );
    BOOST_CHECK_EQUAL( fetchesOnUi, 0 );
    BOOST_CHECK( fs::exists( project / "library" / "lm1117.pdf" ) );
}


BOOST_AUTO_TEST_CASE( LibraryServesOtherProjects )
{
    fs::create_directories( project / "library" );
    std::ofstream( project / "library" / "tps62162.pdf" ) << "%PDF-1.4 fake";
    std::ofstream( project / "library" / "tps62162.md" ) << FIXTURE;
    std::ofstream( project / "library" / "dropped.pdf" ) << "%PDF-1.4 fake";
    fs::last_write_time( project / "library" / "tps62162.md",
                         fs::last_write_time( project / "library" / "tps62162.pdf" ) + std::chrono::seconds( 5 ) );

    json r = run( "list_datasheets", json::object() );
    BOOST_CHECK( r["library"] == json( { "dropped.pdf", "tps62162" } ) );

    BOOST_CHECK( !run( "datasheet_search", { { "name", "tps62162" }, { "query", "capacitor" } } )["hits"].empty() );

    // The same file from a project folder reuses that conversion
    std::ofstream( project / "tps62162.pdf" ) << "%PDF-1.4 fake";
    BOOST_CHECK_EQUAL( run( "ingest_datasheet", { { "path", "tps62162.pdf" } } )["status"], "ready" );
    fs::remove( project / "tps62162.pdf" );

    // A different file under that name is not taken for it
    std::ofstream( project / "tps62162.pdf" ) << "%PDF-1.4 other";
    fs::remove( project / ".pcbuddy" / "datasheets" / "tps62162.md" );
    BOOST_CHECK( error( "ingest_datasheet", { { "path", "tps62162.pdf" } } ).find( "python not found" )
                 != std::string::npos );
    fs::remove( project / "tps62162.pdf" );

    // Ingesting a library file uses the shared conversion and copies it into the project
    BOOST_CHECK_EQUAL( run( "ingest_datasheet", { { "path", "tps62162.pdf" } } )["status"], "ready" );
    BOOST_CHECK( fs::exists( project / ".pcbuddy" / "datasheets" / "tps62162.md" ) );
}


/// A live download with the default fetch, only when PCBUDDY_DATASHEET_LIVE_URL names a small PDF.
BOOST_AUTO_TEST_CASE( LiveDownload )
{
    wxString url;

    if( !wxGetEnv( "PCBUDDY_DATASHEET_LIVE_URL", &url ) || url.IsEmpty() )
    {
        BOOST_TEST_MESSAGE( "PCBUDDY_DATASHEET_LIVE_URL is not set; skipping the live download" );
        return;
    }

    TOOL_REGISTRY   live;
    DATASHEET_HOOKS own;
    own.library.clear();
    RegisterDatasheetTools( live, project.string(), own );

    try
    {
        live.Find( "ingest_datasheet" )->run( { { "url", url.ToStdString() } } );
    }
    catch( const TOOL_ERROR& e )
    {
        BOOST_CHECK( std::string( e.what() ).find( "python not found" ) != std::string::npos );
    }

    json urls = json::parse( std::ifstream( project / ".pcbuddy" / "datasheets" / "urls.json" ) );
    fs::path file = project / ".pcbuddy" / "datasheets" / urls[url.ToStdString()].get<std::string>();

    BOOST_TEST_MESSAGE( "Downloaded " << file.string() << ", " << fs::file_size( file ) << " bytes" );
    BOOST_CHECK_GT( fs::file_size( file ), 0u );
}


/// A real Docling conversion, only when the Docling python is installed and the sample PDF is there.
BOOST_AUTO_TEST_CASE( RealConversion )
{
    wxUnsetEnv( "PCBUDDY_DOCLING_PYTHON" );

    fs::path    sample = fs::path( wxGetHomeDir().ToStdString() ) / "workspace/trace-test/flasher/Flasher_schematic.pdf";
    std::string python = DoclingPython();

    if( !fs::exists( sample ) || std::system( ( "\"" + python + "\" -c \"import docling\" 2>/dev/null" ).c_str() ) != 0 )
    {
        BOOST_TEST_MESSAGE( "Docling or the sample PDF is missing; skipping the real conversion" );
        return;
    }

    fs::copy_file( sample, project / "Flasher_schematic.pdf" );

    auto start = std::chrono::steady_clock::now();
    json r = run( "ingest_datasheet", { { "path", ( project / "Flasher_schematic.pdf" ).string() } } );

    BOOST_CHECK_EQUAL( r["status"], "converting" );

    while( r["status"] == "converting" && std::chrono::steady_clock::now() - start < std::chrono::minutes( 10 ) )
    {
        std::this_thread::sleep_for( std::chrono::seconds( 1 ) );
        r = run( "ingest_datasheet", { { "path", ( project / "Flasher_schematic.pdf" ).string() } } );
    }

    auto seconds = std::chrono::duration_cast<std::chrono::seconds>( std::chrono::steady_clock::now() - start );

    BOOST_TEST_MESSAGE( "Docling converted Flasher_schematic.pdf in " << seconds.count() << " s: " << r.dump() );
    BOOST_CHECK_EQUAL( r["status"], "ready" );
    BOOST_CHECK_GT( r["chars"].get<int>(), 0 );
}


BOOST_AUTO_TEST_SUITE_END()
