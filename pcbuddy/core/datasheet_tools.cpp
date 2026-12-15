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

#include <pcbuddy/core/datasheet_tools.h>

#include <pcbuddy/agent/tool_registry.h>

#include <kicad_curl/kicad_curl_easy.h>

#include <wx/process.h>
#include <wx/stdpaths.h>
#include <wx/utils.h>

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <map>
#include <sstream>
#include <thread>
#include <vector>

using json = nlohmann::json;
namespace fs = std::filesystem;


namespace
{

constexpr size_t MAX_DOWNLOAD = 50 * 1024 * 1024;
constexpr size_t MAX_OUTLINE = 80;
constexpr size_t MAX_SECTION = 6 * 1024; ///< Under the agent's 8 KB result cap once JSON-escaped
constexpr size_t MAX_HIT = 1536;
constexpr size_t MAX_SEARCH = 6 * 1024;
constexpr int    CONTEXT_LINES = 3; ///< Each hit stays in the history, so keep it short; datasheet_section reads on

const std::chrono::minutes CONVERT_TIMEOUT( 15 );
const std::chrono::seconds CONVERT_WAIT( 90 ); ///< How long one ingest_datasheet call waits, so the model does not poll

/// Run as python -c SCRIPT <source> <markdown> <error file>.  The Markdown appears atomically when done;
/// a failure leaves its message in the error file.
const char* CONVERT_SCRIPT = R"(import os, sys
src, out, err = sys.argv[1:4]
devnull = os.open(os.devnull, os.O_WRONLY)
os.dup2(devnull, 1)
os.dup2(devnull, 2)
def fail(msg, code):
    with open(err, 'w', encoding='utf-8') as f:
        f.write(msg)
    sys.exit(code)
try:
    from docling.document_converter import DocumentConverter
except ImportError as e:
    fail('docling is not installed for ' + sys.executable + ': ' + str(e), 2)
try:
    md = DocumentConverter().convert(src).document.export_to_markdown()
    with open(out + '.part', 'w', encoding='utf-8') as f:
        f.write(md)
    os.replace(out + '.part', out)
except Exception as e:
    fail(type(e).__name__ + ': ' + str(e), 1)
)";

/// The default torch runs on an NVIDIA GPU or Apple's, and falls back to the CPU.  On Linux without an
/// NVIDIA card the CPU build is asked for, which saves gigabytes.
std::string installHint()
{
    // python -m pip, not bin/pip: the shortcut breaks when the environment folder is moved
    const std::string pip = "~/.local/share/pcbuddy/docling-venv/bin/python -m pip install ";
    std::string       install = pip + "docling";

#ifdef __linux__
    if( !std::filesystem::exists( "/proc/driver/nvidia/version" ) )
        install = pip + "torch torchvision --index-url https://download.pytorch.org/whl/cpu && " + install;
#endif

    return "Install Docling in its own environment:  python3 -m venv ~/.local/share/pcbuddy/docling-venv && " + install
           + "  (or point PCBUDDY_DOCLING_PYTHON at a python that has it).";
}


fs::path doclingVenv()
{
    return fs::path( wxGetHomeDir().ToStdString() ) / ".local/share/pcbuddy/docling-venv";
}


/// Creates the Docling environment in the background on first use, or again when the CPU/GPU choice
/// changed.  Returns the status to hand back while it runs, or null when Docling is ready (or the user
/// named their own python).  The marker file holds the flavor that was installed; it is written last.
json ensureDocling( const DATASHEET_HOOKS& aHooks )
{
    static long s_pid = 0;

    if( const char* env = std::getenv( "PCBUDDY_DOCLING_PYTHON" ); env && *env )
        return nullptr;

    fs::path    venv = doclingVenv();
    fs::path    log = venv.parent_path() / "docling-install.log";
    std::string flavor = aHooks.doclingGpu && aHooks.doclingGpu() ? "gpu" : "cpu";

    if( s_pid > 0 && wxProcess::Exists( s_pid ) )
        return { { "status", "installing" }, { "note", "Docling is still being installed.  Tell the user and call again later." } };

    s_pid = 0;

    std::string installed;
    std::ifstream( venv / ".docling-ready" ) >> installed;

    if( installed == flavor )
        return nullptr;

    // Paths and the flavor are arguments of the script, never part of it
    const char* script = R"(exec >"$3" 2>&1
set -e
python3 -m venv "$1"
py="$1/bin/python"
"$py" -m pip install --upgrade pip
if [ "$2" = gpu ]; then "$py" -m pip install --force-reinstall torch torchvision
else "$py" -m pip install --force-reinstall torch torchvision --index-url https://download.pytorch.org/whl/cpu; fi
"$py" -m pip install docling
printf %s "$2" > "$1/.docling-ready"
)";

    std::error_code ec;
    fs::create_directories( venv.parent_path(), ec );
    fs::remove( venv / ".docling-ready", ec );

    std::vector<std::string> args = { "sh", "-c", script, "sh", venv.string(), flavor, log.string() };
    std::vector<char*>       argv;

    for( std::string& a : args )
        argv.push_back( a.data() );

    argv.push_back( nullptr );
    s_pid = wxExecute( argv.data(), wxEXEC_ASYNC | wxEXEC_HIDE_CONSOLE );

    if( s_pid <= 0 )
        throw TOOL_ERROR( "could not start the Docling install.  " + installHint() );

    return { { "status", "installing" },
             { "note", std::string( "Docling is not installed; installing it now (" )
                               + ( flavor == "gpu" ? "GPU build, several GB" : "CPU build, about 1 GB" )
                               + ", a few minutes, once).  Tell the user and call ingest_datasheet again later.  Log: "
                               + log.string() } };
}


/// A conversion running in the background, keyed by its Markdown path.
struct JOB
{
    long                                  pid = 0;
    std::chrono::steady_clock::time_point start;
};


std::map<std::string, JOB>& jobs()
{
    static std::map<std::string, JOB> s_jobs;
    return s_jobs;
}


std::string lower( std::string aText )
{
    std::transform( aText.begin(), aText.end(), aText.begin(), []( unsigned char c ) { return std::tolower( c ); } );
    return aText;
}


std::string readFile( const fs::path& aPath )
{
    std::ifstream      in( aPath, std::ios::binary );
    std::ostringstream ss;
    ss << in.rdbuf();
    return ss.str();
}


std::vector<std::string> readLines( const fs::path& aPath )
{
    std::ifstream            in( aPath );
    std::vector<std::string> lines;

    for( std::string line; std::getline( in, line ); )
        lines.push_back( line );

    return lines;
}


/// Markdown heading level of a line ("## Pinout" is 2), or 0.
int headingLevel( const std::string& aLine )
{
    size_t n = aLine.find_first_not_of( '#' );

    if( n == 0 || n > 6 || n == std::string::npos || aLine[n] != ' ' )
        return 0;

    return static_cast<int>( n );
}


std::string headingTitle( const std::string& aLine )
{
    return aLine.substr( headingLevel( aLine ) + 1 );
}


bool fresh( const fs::path& aOut, const fs::path& aSource )
{
    std::error_code ec;
    return fs::exists( aOut ) && fs::last_write_time( aOut, ec ) >= fs::last_write_time( aSource, ec );
}


json summary( const fs::path& aMd, const fs::path& aSource )
{
    std::vector<std::string> lines = readLines( aMd );
    json                     outline = json::array();
    size_t                   headings = 0;

    for( size_t i = 0; i < lines.size(); ++i )
    {
        if( int level = headingLevel( lines[i] ) )
        {
            if( ++headings <= MAX_OUTLINE )
                outline.push_back( { { "line", i + 1 }, { "level", level }, { "title", headingTitle( lines[i] ) } } );
        }
    }

    json out = { { "status", "ready" },
                 { "name", aMd.stem().string() },
                 { "source", aSource.string() },
                 { "chars", fs::file_size( aMd ) },
                 { "lines", lines.size() },
                 { "outline", outline } };

    if( headings > MAX_OUTLINE )
        out["outline_note"] = std::to_string( headings - MAX_OUTLINE ) + " more headings not shown; use datasheet_search";

    return out;
}


std::string defaultFetch( const std::string& aUrl )
{
    KICAD_CURL_EASY curl;

    curl.SetURL( aUrl );
    curl.SetFollowRedirects( true );
    curl.SetConnectTimeout( 30 );
    curl.SetStallTimeout( 1024, 60 );
    curl.SetTransferCallback( []( size_t, size_t aNow, size_t, size_t ) { return aNow > MAX_DOWNLOAD ? 1 : 0; },
                              0 );

    int code = curl.Perform();

    if( code != 0 )
        throw TOOL_ERROR( "download failed: " + curl.GetErrorText( code ) );

    if( int status = curl.GetResponseStatusCode(); status >= 400 )
        throw TOOL_ERROR( "download failed: HTTP " + std::to_string( status ) );

    return curl.GetBuffer();
}


/// File name for a download: the URL's last path segment, without query, extension or odd characters.
std::string urlStem( const std::string& aUrl )
{
    std::string path = aUrl.substr( 0, aUrl.find_first_of( "?#" ) );
    std::string stem = fs::path( path.substr( path.find_last_of( '/' ) + 1 ) ).stem().string();

    for( char& c : stem )
    {
        if( !std::isalnum( static_cast<unsigned char>( c ) ) && c != '-' && c != '_' && c != '.' )
            c = '_';
    }

    return stem.empty() ? std::string( "datasheet" ) : stem;
}


/// Download aUrl into aDir once; later calls reuse the file through urls.json.
fs::path download( const fs::path& aDir, const std::string& aUrl, const DATASHEET_HOOKS& aHooks )
{
    fs::path index = aDir / "urls.json";
    json     urls = json::object();

    if( fs::exists( index ) )
        urls = json::parse( readFile( index ), nullptr, false );

    if( !urls.is_object() )
        urls = json::object();

    if( urls.contains( aUrl ) && fs::exists( aDir / urls[aUrl].get<std::string>() ) )
        return aDir / urls[aUrl].get<std::string>();

    std::string body = aHooks.fetch ? aHooks.fetch( aUrl ) : defaultFetch( aUrl );

    if( body.size() > MAX_DOWNLOAD )
        throw TOOL_ERROR( "download is larger than 50 MB" );

    std::string head = lower( body.substr( 0, 2048 ) );
    std::string ext;

    if( body.rfind( "%PDF-", 0 ) == 0 )
        ext = ".pdf";
    else if( head.find( "<html" ) != std::string::npos || head.find( "<!doctype html" ) != std::string::npos )
        ext = ".html";
    else
        throw TOOL_ERROR( "the URL returned neither a PDF nor an HTML page" );

    std::string name = urlStem( aUrl ) + ext;

    if( fs::exists( aDir / name ) )
    {
        std::ostringstream hash;
        hash << std::hex << ( std::hash<std::string>()( aUrl ) & 0xffffff );
        name = urlStem( aUrl ) + "-" + hash.str() + ext;
    }

    std::ofstream( aDir / name, std::ios::binary ) << body;
    urls[aUrl] = name;
    std::ofstream( index ) << urls.dump( 1 );

    return aDir / name;
}


bool isUrl( const std::string& aText )
{
    return aText.rfind( "http://", 0 ) == 0 || aText.rfind( "https://", 0 ) == 0;
}


/// Start the background conversion of aSource into aMd.
void startConversion( const fs::path& aSource, const fs::path& aMd, const fs::path& aErr )
{
    std::string              python = DoclingPython();
    std::vector<std::string> args = { python, "-c", CONVERT_SCRIPT, aSource.string(), aMd.string(), aErr.string() };
    std::vector<char*>       argv;

    if( fs::path( python ).is_absolute() && !fs::exists( python ) )
        throw TOOL_ERROR( "python not found at " + python + ".  " + installHint() );

    for( std::string& a : args )
        argv.push_back( a.data() );

    argv.push_back( nullptr );

    // The path goes in argv, never through a shell
    long pid = wxExecute( argv.data(), wxEXEC_ASYNC | wxEXEC_HIDE_CONSOLE );

    if( pid <= 0 )
        throw TOOL_ERROR( "could not run " + python + ".  " + installHint() );

    jobs()[aMd.string()] = { pid, std::chrono::steady_clock::now() };
}


json ingest( const fs::path& aProject, const json& aArgs, const DATASHEET_HOOKS& aHooks )
{
    auto onUi = [&]( std::function<json()> aFn ) { return aHooks.onUi ? aHooks.onUi( std::move( aFn ) ) : aFn(); };

    if( aProject.empty() )
        throw TOOL_ERROR( "save the project first; datasheets are cached in its folder" );

    fs::path own = aProject / ".pcbuddy" / "datasheets";
    fs::path shared = aHooks.library.empty() ? own : aHooks.library;
    fs::create_directories( own );
    fs::create_directories( shared );

    std::string source = aArgs.value( "path", "" );

    if( std::string url = aArgs.value( "url", "" ); !url.empty() )
    {
        source = url;
    }
    else if( std::string ref = aArgs.value( "ref", "" ); !ref.empty() )
    {
        if( !aHooks.datasheetOf )
            throw TOOL_ERROR( "this editor cannot look up parts by reference; pass a path or url" );

        // LCSC keeps a working PDF link per part; manufacturer links in the field go stale or refuse bots
        std::string lcsc;

        if( aHooks.lcscOf )
            lcsc = onUi( [&]() { return json( aHooks.lcscOf( ref ) ); } ).get<std::string>();

        if( !lcsc.empty() )
        {
            try
            {
                std::string url = "https://wmsc.lcsc.com/ftps/wm/product/detail?productCode=" + lcsc;
                json detail = json::parse( aHooks.fetch ? aHooks.fetch( url ) : defaultFetch( url ), nullptr, false );

                if( detail.is_object() && detail.value( "result", json() ).is_object()
                    && detail["result"].value( "pdfUrl", json() ).is_string() )
                {
                    source = detail["result"]["pdfUrl"].get<std::string>();
                }
            }
            catch( const TOOL_ERROR& )
            {
            }
        }

        if( source.empty() )
            source = onUi( [&]() { return json( aHooks.datasheetOf( ref ) ); } ).get<std::string>();

        source.erase( 0, source.find_first_not_of( " \t" ) );
        source.erase( source.find_last_not_of( " \t" ) + 1 );

        if( source.empty() || source == "~" )
            throw TOOL_ERROR( ref + " has no datasheet in its Datasheet field; ask the user for a URL or file" );
    }

    if( source.empty() )
        throw TOOL_ERROR( "give one of path, url or ref" );

    fs::path src = isUrl( source ) ? download( shared, source, aHooks ) : fs::path( source );

    if( src.is_relative() )
        src = fs::exists( aProject / src ) || !fs::exists( shared / src ) ? aProject / src : shared / src;

    if( !fs::exists( src ) )
        throw TOOL_ERROR( "no file " + src.string() );

    std::string ext = lower( src.extension().string() );

    if( ext != ".pdf" && ext != ".docx" && ext != ".html" && ext != ".htm" )
        throw TOOL_ERROR( "unsupported file type " + ext + "; give a PDF, DOCX or HTML file" );

    // A local file goes into the library too, so another project with the same one reuses its
    // conversion.  A different file of the same name gets its own, by content.
    if( src.parent_path() != shared && shared != own && !fresh( own / ( src.stem().string() + ".md" ), src ) )
    {
        std::string body = readFile( src );
        fs::path    copy = shared / src.filename();

        if( fs::exists( copy ) && readFile( copy ) != body )
        {
            std::ostringstream hash;
            hash << std::hex << ( std::hash<std::string>()( body ) & 0xffffff );
            copy = shared / ( src.stem().string() + "-" + hash.str() + src.extension().string() );
        }

        if( !fs::exists( copy ) )
            fs::copy_file( src, copy );

        src = copy;
    }

    fs::path dir = src.parent_path() == shared ? shared : own;

    // The job table and wxExecute belong to the UI thread
    return onUi( [&]() -> json
    {
        fs::path md = dir / ( src.stem().string() + ".md" );
        fs::path err = dir / ( src.stem().string() + ".err" );
        auto     job = jobs().find( md.string() );

        if( fresh( md, src ) )
        {
            if( job != jobs().end() )
                jobs().erase( job );

            if( dir != own ) // @mentions and the project's list read the project folder
                fs::copy_file( md, own / md.filename(), fs::copy_options::overwrite_existing );

            return summary( md, src );
        }

        if( job != jobs().end() )
        {
            auto elapsed = std::chrono::steady_clock::now() - job->second.start;
            long pid = job->second.pid;

            if( fs::exists( err ) )
            {
                std::string msg = readFile( err );
                jobs().erase( job );
                fs::remove( err );

                if( msg.find( "not installed" ) != std::string::npos )
                    msg += ".  " + installHint();

                throw TOOL_ERROR( "conversion failed: " + msg );
            }

            if( elapsed > CONVERT_TIMEOUT )
            {
                wxProcess::Kill( pid, wxSIGKILL );
                jobs().erase( job );
                throw TOOL_ERROR( "conversion took over 15 minutes and was stopped" );
            }

            if( !wxProcess::Exists( pid ) )
            {
                jobs().erase( job );
                throw TOOL_ERROR( "the converter exited without output; is python working?  " + installHint() );
            }

            return { { "status", "converting" },
                     { "name", md.stem().string() },
                     { "elapsed_s", std::chrono::duration_cast<std::chrono::seconds>( elapsed ).count() },
                     { "note", "Still converting.  Do other work or tell the user, then call ingest_datasheet again "
                               "with the same arguments." } };
        }

        if( json installing = ensureDocling( aHooks ); !installing.is_null() )
            return installing;

        fs::remove( err );
        startConversion( src, md, err );

        return { { "status", "converting" },
                 { "name", md.stem().string() },
                 { "note", "Conversion started in the background; it can take a few minutes for a long datasheet.  "
                           "Call ingest_datasheet again with the same arguments to get the outline." } };
    } );
}


/// The cached Markdown for a datasheet name (with or without .md): the project's, else the library's.
fs::path cached( const fs::path& aProject, const fs::path& aLibrary, std::string aName )
{
    if( aName.size() > 3 && aName.substr( aName.size() - 3 ) == ".md" )
        aName.resize( aName.size() - 3 );

    if( aName.empty() || aName.find_first_of( "/\\" ) != std::string::npos )
        throw TOOL_ERROR( "bad datasheet name '" + aName + "'" );

    fs::path md = aProject / ".pcbuddy" / "datasheets" / ( aName + ".md" );

    if( !fs::exists( md ) && !aLibrary.empty() )
        md = aLibrary / ( aName + ".md" );

    if( !fs::exists( md ) )
        throw TOOL_ERROR( "no ingested datasheet named " + aName + "; see list_datasheets" );

    return md;
}


/// The title of the heading at or before aLine (0-based), or "".
std::string sectionOf( const std::vector<std::string>& aLines, size_t aLine )
{
    for( size_t i = aLine + 1; i-- > 0; )
    {
        if( headingLevel( aLines[i] ) )
            return headingTitle( aLines[i] );
    }

    return std::string();
}


/// Lines [aFrom, aTo) prefixed with their 1-based numbers, stopping before aCap bytes.  aNext is set to
/// the first line left out (aTo when everything fit).
std::string numbered( const std::vector<std::string>& aLines, size_t aFrom, size_t aTo, size_t aCap, size_t& aNext )
{
    std::string text;

    for( aNext = aFrom; aNext < aTo; ++aNext )
    {
        std::string line = std::to_string( aNext + 1 ) + ": " + aLines[aNext] + "\n";

        if( !text.empty() && text.size() + line.size() > aCap )
            break;

        text += line;
    }

    return text;
}


json search( const fs::path& aProject, const fs::path& aLibrary, const json& aArgs )
{
    fs::path                 md = cached( aProject, aLibrary, aArgs.at( "name" ).get<std::string>() );
    std::vector<std::string> lines = readLines( md );
    std::vector<std::string> words;
    std::istringstream       query( lower( aArgs.at( "query" ).get<std::string>() ) );
    int                      maxHits = std::clamp( aArgs.value( "max_hits", 5 ), 1, 10 );

    for( std::string w; query >> w; )
        words.push_back( w );

    if( words.empty() )
        throw TOOL_ERROR( "datasheet_search: empty query" );

    std::vector<std::pair<int, size_t>> scored;

    for( size_t i = 0; i < lines.size(); ++i )
    {
        std::string l = lower( lines[i] );
        int         score = 0;

        for( const std::string& w : words )
            score += l.find( w ) != std::string::npos ? 1 : 0;

        if( score > 0 )
            scored.push_back( { -score, i } );
    }

    std::sort( scored.begin(), scored.end() );

    json                hits = json::array();
    std::vector<size_t> taken;
    size_t              total = 0;

    for( const auto& [negScore, i] : scored )
    {
        if( hits.size() >= static_cast<size_t>( maxHits ) || total >= MAX_SEARCH )
            break;

        // A line already shown in an earlier hit's context adds nothing
        if( std::any_of( taken.begin(), taken.end(),
                         [i]( size_t t ) { return i + CONTEXT_LINES >= t && i <= t + CONTEXT_LINES; } ) )
            continue;

        size_t      from = i > CONTEXT_LINES ? i - CONTEXT_LINES : 0;
        size_t      to = std::min( lines.size(), i + CONTEXT_LINES + 1 );
        size_t      next = 0;
        std::string text = numbered( lines, from, to, std::min( MAX_HIT, MAX_SEARCH - total ), next );

        taken.push_back( i );
        total += text.size();
        hits.push_back( { { "line", i + 1 }, { "matched_words", -negScore }, { "section", sectionOf( lines, i ) },
                          { "text", text } } );
    }

    return { { "name", md.stem().string() }, { "matching_lines", scored.size() }, { "hits", hits } };
}


json section( const fs::path& aProject, const fs::path& aLibrary, const json& aArgs )
{
    fs::path                 md = cached( aProject, aLibrary, aArgs.at( "name" ).get<std::string>() );
    std::vector<std::string> lines = readLines( md );
    size_t                   from = 0, to = 0;

    if( aArgs.contains( "heading" ) )
    {
        std::string want = lower( aArgs["heading"].get<std::string>() );
        size_t      found = lines.size();

        // An exact title wins over the first one that contains the text
        for( size_t i = 0; i < lines.size(); ++i )
        {
            if( !headingLevel( lines[i] ) )
                continue;

            std::string title = lower( headingTitle( lines[i] ) );

            if( title == want )
            {
                found = i;
                break;
            }

            if( found == lines.size() && title.find( want ) != std::string::npos )
                found = i;
        }

        if( found == lines.size() )
            throw TOOL_ERROR( "no heading matching '" + aArgs["heading"].get<std::string>() + "'" );

        int level = headingLevel( lines[found] );
        from = found;

        for( to = found + 1; to < lines.size(); ++to )
        {
            int l = headingLevel( lines[to] );

            if( l && l <= level )
                break;
        }
    }
    else if( aArgs.contains( "line" ) )
    {
        int line = aArgs["line"].get<int>();

        if( line < 1 || static_cast<size_t>( line ) > lines.size() )
            throw TOOL_ERROR( "line out of range 1.." + std::to_string( lines.size() ) );

        from = line - 1;
        to = std::min( lines.size(), from + std::clamp( aArgs.value( "count", 80 ), 1, 400 ) );
    }
    else
    {
        throw TOOL_ERROR( "datasheet_section: give heading, or line and count" );
    }

    size_t next = 0;
    json   out = { { "name", md.stem().string() },
                   { "start_line", from + 1 },
                   { "section", sectionOf( lines, from ) },
                   { "text", numbered( lines, from, to, MAX_SECTION, next ) },
                   { "end_line", next } };

    if( next < to )
    {
        out["truncated"] = true;
        out["note"] = "Cut at 12 KB; call datasheet_section with line=" + std::to_string( next + 1 )
                      + " to continue (section ends at line " + std::to_string( to ) + ")";
    }

    return out;
}


json list( const fs::path& aProject, const fs::path& aLibrary )
{
    fs::path dir = aProject / ".pcbuddy" / "datasheets";
    json     out = json::array();

    if( !aProject.empty() && fs::is_directory( dir ) )
    {
        for( const fs::directory_entry& e : fs::directory_iterator( dir ) )
        {
            if( e.path().extension() == ".md" )
                out.push_back( { { "name", e.path().stem().string() }, { "chars", e.file_size() } } );
        }
    }

    std::sort( out.begin(), out.end(), []( const json& a, const json& b ) { return a["name"] < b["name"]; } );

    json converting = json::array();

    for( const auto& [md, job] : jobs() )
    {
        if( fs::path( md ).parent_path() == dir || fs::path( md ).parent_path() == aLibrary )
            converting.push_back( fs::path( md ).stem().string() );
    }

    // Shared ones: converted by name, files still to convert with their extension
    json library = json::array();

    if( !aLibrary.empty() && fs::is_directory( aLibrary ) )
    {
        for( const fs::directory_entry& e : fs::directory_iterator( aLibrary ) )
        {
            std::string ext = lower( e.path().extension().string() );

            if( ext == ".md" )
                library.push_back( e.path().stem().string() );
            else if( ( ext == ".pdf" || ext == ".docx" || ext == ".html" || ext == ".htm" )
                     && !fs::exists( aLibrary / ( e.path().stem().string() + ".md" ) ) )
                library.push_back( e.path().filename().string() );
        }
    }

    std::sort( library.begin(), library.end() );

    return { { "datasheets", out }, { "converting", converting }, { "library", library } };
}


json ratings( const json& aArgs )
{
    // Typical junction-to-ambient figures from the MCP1754 datasheet; the part's own figure is better
    static const std::vector<std::pair<std::string, double>> PACKAGES = {
        { "SOT-223", 62 }, { "SOT-89", 153 }, { "SOT-23-5", 256 }, { "SOT-23", 336 }
    };

    double ambient = aArgs.value( "ambient_c", 50.0 );
    json   out = { { "ambient_c", ambient }, { "heat", json::array() }, { "voltage", json::array() } };
    bool   ok = true;

    for( const json& h : aArgs.value( "heat", json::array() ) )
    {
        std::string ref = h.at( "ref" ).get<std::string>();
        double      power = h.value( "power_w", -1.0 );
        double      theta = h.value( "theta_ja", 0.0 );
        double      tjMax = h.value( "tj_max_c", 125.0 );
        std::string source = "given";

        if( power < 0 )
        {
            if( !h.contains( "vin_v" ) || !h.contains( "vout_v" ) || !h.contains( "current_a" ) )
                throw TOOL_ERROR( ref + ": give power_w, or vin_v, vout_v and current_a" );

            power = ( h["vin_v"].get<double>() - h["vout_v"].get<double>() ) * h["current_a"].get<double>();
        }

        if( theta <= 0 )
        {
            std::string package = h.value( "package", "" );

            for( const auto& [name, typical] : PACKAGES )
            {
                if( package.find( name ) != std::string::npos )
                {
                    theta = typical;
                    source = "typical for " + name + "; check the datasheet";
                    break;
                }
            }
        }

        if( theta <= 0 )
            throw TOOL_ERROR( ref + ": give theta_ja from its datasheet" );

        double      tj = ambient + power * theta;
        std::string verdict = tj > tjMax ? "too_hot" : tj > tjMax - 20 ? "marginal" : "ok";
        ok = ok && verdict == "ok";

        out["heat"].push_back( { { "ref", ref },
                                 { "power_w", std::round( power * 100 ) / 100 },
                                 { "theta_ja", theta },
                                 { "theta_ja_source", source },
                                 { "junction_c", std::round( tj ) },
                                 { "max_c", tjMax },
                                 { "verdict", verdict } } );
    }

    for( const json& v : aArgs.value( "voltage", json::array() ) )
    {
        double      applied = v.at( "applied_v" ).get<double>();
        double      rating = v.at( "rating_v" ).get<double>();
        std::string verdict = applied > rating ? "over_rating" : applied > 0.8 * rating ? "marginal" : "ok";
        ok = ok && verdict == "ok";

        out["voltage"].push_back( { { "ref", v.at( "ref" ) },
                                    { "applied_v", applied },
                                    { "rating_v", rating },
                                    { "verdict", verdict } } );
    }

    out["ok"] = ok;
    return out;
}


void add( TOOL_REGISTRY& aTools, const std::string& aName, const std::string& aDescription, const char* aSchema,
          std::function<json( const json& )> aRun, bool aBackground = false )
{
    PCBUDDY_TOOL tool;

    tool.name = aName;
    tool.background = aBackground;
    tool.description = aDescription;
    tool.inputSchema = json::parse( aSchema );
    tool.run = [aName, aRun]( const json& aArgs )
    {
        try
        {
            return aRun( aArgs );
        }
        catch( const json::exception& e )
        {
            throw TOOL_ERROR( aName + ": bad arguments: " + e.what() );
        }
        catch( const fs::filesystem_error& e )
        {
            throw TOOL_ERROR( aName + ": " + e.what() );
        }
    };

    aTools.Register( std::move( tool ) );
}

} // namespace


std::string DoclingPython()
{
    if( const char* env = std::getenv( "PCBUDDY_DOCLING_PYTHON" ); env && *env )
        return env;

    fs::path venv = fs::path( wxGetHomeDir().ToStdString() ) / ".local/share/pcbuddy/docling-venv/bin/python";

    return fs::exists( venv ) ? venv.string() : std::string( "python3" );
}


fs::path DefaultDatasheetLibrary()
{
    return fs::path( std::string( wxStandardPaths::Get().GetDocumentsDir().utf8_string() ) ) / "PCBuddy" / "datasheets";
}


void RegisterDatasheetTools( TOOL_REGISTRY& aTools, const std::string& aProjectDir, DATASHEET_HOOKS aHooks )
{
    fs::path project( aProjectDir );

    add( aTools, "ingest_datasheet",
         "Convert a datasheet (PDF, DOCX or HTML) to Markdown with Docling and cache it in the project.  Give one "
         "of: path (a local file), url (downloaded once, then cached), or ref (uses that part's LCSC number, "
         "else its Datasheet field).  Conversion runs in the background; a call waits up to 90 s for it, then "
         "returns status 'converting' if it is still going: do other work, then call again with the same "
         "arguments.  When done it returns the name, size and the outline of headings with line "
         "numbers.  Then use datasheet_search and datasheet_section.",
         R"({"type":"object","properties":{
             "path":{"type":"string","description":"Datasheet file, absolute or relative to the project"},
             "url":{"type":"string","description":"http(s) link to a PDF or HTML datasheet"},
             "ref":{"type":"string","description":"Part reference whose datasheet to fetch, e.g. U3"}}})",
         [project, aHooks]( const json& a )
         {
             json r = ingest( project, a, aHooks );

             // Off the UI thread it waits for the conversion here instead of being called again and again
             for( auto end = std::chrono::steady_clock::now() + CONVERT_WAIT;
                  aHooks.onUi && r.value( "status", "" ) == "converting" && std::chrono::steady_clock::now() < end; )
             {
                 std::this_thread::sleep_for( std::chrono::seconds( 3 ) );
                 r = ingest( project, a, aHooks );
             }

             return r;
         },
         static_cast<bool>( aHooks.onUi ) ); // without a way back to the UI thread it stays on it

    add( aTools, "datasheet_search",
         "Keyword search in an ingested datasheet.  Returns the best matching lines (most query words first) "
         "with 7 lines of numbered context and the section each is in; read more around a hit with "
         "datasheet_section.",
         R"({"type":"object","properties":{
             "name":{"type":"string","description":"Datasheet name from ingest_datasheet or list_datasheets"},
             "query":{"type":"string","description":"Keywords, e.g. 'pin configuration' or 'typical application'"},
             "max_hits":{"type":"integer","description":"1-10, default 5"}},"required":["name","query"]})",
         [project, library = aHooks.library]( const json& a ) { return search( project, library, a ); } );

    add( aTools, "datasheet_section",
         "Read part of an ingested datasheet: a whole section by heading (up to the next heading of the same "
         "level), or count lines from a line number.  Output is capped at 6 KB with a note on where to continue.",
         R"({"type":"object","properties":{
             "name":{"type":"string"},
             "heading":{"type":"string","description":"Heading title or part of it"},
             "line":{"type":"integer","description":"1-based start line, when no heading is given"},
             "count":{"type":"integer","description":"Lines to read from line, default 80, max 400"}},
             "required":["name"]})",
         [project, library = aHooks.library]( const json& a ) { return section( project, library, a ); } );

    add( aTools, "list_datasheets",
         "List the datasheets ingested for this project, those still converting, and the library shared by all "
         "projects.  A library name works in datasheet_search and datasheet_section; one with an extension is "
         "not converted yet: give it as ingest_datasheet's path.",
         R"({"type":"object","properties":{}})",
         [project, library = aHooks.library]( const json& ) { return list( project, library ); } );

    add( aTools, "check_ratings",
         "Check parts for heat and voltage rating; run it for every linear regulator, and for every part fed from "
         "the input rail (give the worst-case voltage: the TVS clamp voltage when one protects the rail).  Take the "
         "numbers from the datasheets and the design, not from memory.",
         R"({"type":"object","properties":{
             "heat":{"type":"array","items":{"type":"object","properties":{
                 "ref":{"type":"string"},
                 "vin_v":{"type":"number"},"vout_v":{"type":"number"},"current_a":{"type":"number"},
                 "power_w":{"type":"number","description":"Instead of vin_v, vout_v, current_a for other parts"},
                 "theta_ja":{"type":"number","description":"C/W from the datasheet"},
                 "package":{"type":"string","description":"Footprint name; a typical theta_ja when none is given"},
                 "tj_max_c":{"type":"number","description":"default 125"}},"required":["ref"]}},
             "voltage":{"type":"array","items":{"type":"object","properties":{
                 "ref":{"type":"string"},"applied_v":{"type":"number"},
                 "rating_v":{"type":"number","description":"Absolute maximum"}},
                 "required":["ref","applied_v","rating_v"]}},
             "ambient_c":{"type":"number","description":"default 50"}}})",
         []( const json& a ) { return ratings( a ); } );
}
