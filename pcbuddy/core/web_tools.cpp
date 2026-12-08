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

#include <pcbuddy/core/web_tools.h>

#include <pcbuddy/agent/tool_registry.h>

#include <kicad_curl/kicad_curl_easy.h>
#include <curl/curl.h>

#include <wx/datetime.h>

#include <algorithm>
#include <cctype>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <vector>

namespace fs = std::filesystem;
using json = nlohmann::json;


namespace
{

/// Lessons kept per file; the oldest go first.
constexpr size_t MAX_LESSONS = 100;


std::string lower( std::string aText )
{
    std::transform( aText.begin(), aText.end(), aText.begin(),
                    []( unsigned char c ) { return static_cast<char>( std::tolower( c ) ); } );
    return aText;
}


std::string decodeEntities( const std::string& aText )
{
    static const std::vector<std::pair<std::string, std::string>> named = {
        { "&amp;", "&" }, { "&lt;", "<" }, { "&gt;", ">" }, { "&quot;", "\"" }, { "&#x27;", "'" },
        { "&#39;", "'" }, { "&nbsp;", " " }, { "&trade;", "(TM)" }, { "&reg;", "(R)" }, { "&deg;", "deg" },
        { "&micro;", "u" }, { "&mu;", "u" }, { "&Omega;", "Ohm" }, { "&plusmn;", "+/-" }
    };

    std::string out;
    out.reserve( aText.size() );

    for( size_t i = 0; i < aText.size(); )
    {
        bool matched = false;

        if( aText[i] == '&' )
        {
            for( const auto& [from, to] : named )
            {
                if( aText.compare( i, from.size(), from ) == 0 )
                {
                    out += to;
                    i += from.size();
                    matched = true;
                    break;
                }
            }
        }

        if( !matched )
            out += aText[i++];
    }

    return out;
}


std::string percentDecode( const std::string& aText )
{
    std::string out;

    for( size_t i = 0; i < aText.size(); ++i )
    {
        if( aText[i] == '%' && i + 2 < aText.size() && std::isxdigit( (unsigned char) aText[i + 1] )
            && std::isxdigit( (unsigned char) aText[i + 2] ) )
        {
            out += static_cast<char>( std::stoi( aText.substr( i + 1, 2 ), nullptr, 16 ) );
            i += 2;
        }
        else
        {
            out += aText[i] == '+' ? ' ' : aText[i];
        }
    }

    return out;
}


std::string percentEncode( const std::string& aText )
{
    std::ostringstream out;
    out << std::hex << std::uppercase;

    for( unsigned char c : aText )
    {
        if( std::isalnum( c ) || c == '-' || c == '_' || c == '.' || c == '~' )
            out << c;
        else if( c == ' ' )
            out << '+';
        else
            out << '%' << ( c < 16 ? "0" : "" ) << static_cast<int>( c );
    }

    return out.str();
}


std::string stripTags( const std::string& aHtml )
{
    std::string out;
    bool        inTag = false;

    for( char c : aHtml )
    {
        if( c == '<' )
            inTag = true;
        else if( c == '>' )
            inTag = false;
        else if( !inTag )
            out += c;
    }

    return out;
}


std::string squeeze( const std::string& aText )
{
    std::string out;
    bool        space = false;

    for( char c : aText )
    {
        if( std::isspace( (unsigned char) c ) )
        {
            space = true;
            continue;
        }

        if( space && !out.empty() )
            out += ' ';

        space = false;
        out += c;
    }

    return out;
}


/// DuckDuckGo links go through its redirect; the target is in uddg=.
std::string resultUrl( std::string aHref )
{
    aHref = decodeEntities( aHref );

    if( size_t p = aHref.find( "uddg=" ); p != std::string::npos )
    {
        size_t end = aHref.find( '&', p );
        return percentDecode( aHref.substr( p + 5, end == std::string::npos ? std::string::npos : end - p - 5 ) );
    }

    return aHref.rfind( "//", 0 ) == 0 ? "https:" + aHref : aHref;
}


std::vector<std::string> readLessons( const fs::path& aFile )
{
    std::vector<std::string> out;
    std::ifstream            in( aFile );
    std::string              line;

    while( std::getline( in, line ) )
    {
        if( line.rfind( "- ", 0 ) == 0 )
            out.push_back( line );
    }

    return out;
}


json saveLesson( const fs::path& aProject, const fs::path& aGlobal, const json& aArgs )
{
    std::string lesson = squeeze( aArgs.at( "lesson" ).get<std::string>() );
    std::string scope = aArgs.value( "scope", "global" );

    if( lesson.empty() )
        throw TOOL_ERROR( "save_lesson: empty lesson" );

    if( lesson.size() > 400 )
        throw TOOL_ERROR( "save_lesson: keep a lesson under 400 characters; one rule, not a story" );

    fs::path file;

    if( scope == "project" )
    {
        if( aProject.empty() )
            throw TOOL_ERROR( "save_lesson: no saved project; use scope global" );

        file = aProject / ".pcbuddy" / "lessons.md";
    }
    else if( scope == "global" )
    {
        if( aGlobal.empty() )
            throw TOOL_ERROR( "save_lesson: no config folder for global lessons" );

        file = aGlobal;
    }
    else
    {
        throw TOOL_ERROR( "save_lesson: scope is global or project" );
    }

    std::vector<std::string> lessons = readLessons( file );

    for( const std::string& l : lessons )
    {
        if( lower( l ).find( lower( lesson ) ) != std::string::npos )
            return { { "saved", false }, { "note", "already known" } };
    }

    lessons.push_back( "- " + lesson + " (" + wxDateTime::Now().FormatISODate().ToStdString() + ")" );

    if( lessons.size() > MAX_LESSONS )
        lessons.erase( lessons.begin(), lessons.end() - MAX_LESSONS );

    fs::create_directories( file.parent_path() );
    std::ofstream out( file, std::ios::trunc );
    out << "# PCBuddy lessons\n\nWritten by the agent after its mistakes; edit or delete freely.\n\n";

    for( const std::string& l : lessons )
        out << l << "\n";

    if( !out )
        throw TOOL_ERROR( "save_lesson: could not write " + file.string() );

    return { { "saved", true }, { "file", file.string() }, { "count", lessons.size() } };
}


void add( TOOL_REGISTRY& aTools, const std::string& aName, const std::string& aDescription, const char* aSchema,
          std::function<json( const json& )> aRun )
{
    PCBUDDY_TOOL tool;

    tool.name = aName;
    tool.description = aDescription;
    tool.inputSchema = json::parse( aSchema );
    tool.background = true; // network and its own files only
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


json ParseSearchResults( const std::string& aHtml, size_t aLimit )
{
    json   out = json::array();
    size_t pos = 0;

    while( out.size() < aLimit )
    {
        size_t link = aHtml.find( "class='result-link'", pos );

        if( link == std::string::npos )
            break;

        size_t aStart = aHtml.rfind( "<a ", link );
        size_t hrefAt = aHtml.find( "href=\"", aStart );
        size_t hrefEnd = aHtml.find( '"', hrefAt + 6 );
        size_t textStart = aHtml.find( '>', link ) + 1;
        size_t textEnd = aHtml.find( "</a>", textStart );

        if( aStart == std::string::npos || hrefAt == std::string::npos || hrefAt > link || textEnd == std::string::npos )
            break;

        json r = { { "title", squeeze( decodeEntities( stripTags( aHtml.substr( textStart, textEnd - textStart ) ) ) ) },
                   { "url", resultUrl( aHtml.substr( hrefAt + 6, hrefEnd - hrefAt - 6 ) ) },
                   { "snippet", "" } };

        size_t next = aHtml.find( "class='result-link'", textEnd );
        size_t snip = aHtml.find( "class='result-snippet'", textEnd );

        if( snip != std::string::npos && ( next == std::string::npos || snip < next ) )
        {
            size_t s = aHtml.find( '>', snip ) + 1;
            size_t e = aHtml.find( "</td>", s );
            r["snippet"] = squeeze( decodeEntities( stripTags( aHtml.substr( s, e - s ) ) ) );
        }

        // Sponsored results point back into duckduckgo.com
        if( r["url"].get<std::string>().find( "duckduckgo.com/y.js" ) == std::string::npos )
            out.push_back( r );

        pos = textEnd;
    }

    return out;
}


std::string HtmlToText( const std::string& aHtml )
{
    std::string text;
    std::string low = lower( aHtml );
    size_t      pos = 0;

    // Drop script, style and head content; block tags become line breaks
    while( pos < aHtml.size() )
    {
        size_t lt = aHtml.find( '<', pos );
        text += aHtml.substr( pos, lt == std::string::npos ? std::string::npos : lt - pos );

        if( lt == std::string::npos )
            break;

        size_t gt = aHtml.find( '>', lt );

        if( gt == std::string::npos )
            break;

        std::string tag = low.substr( lt + 1, std::min<size_t>( gt - lt - 1, 10 ) );

        for( const char* skip : { "script", "style", "head", "noscript", "svg" } )
        {
            if( tag.rfind( skip, 0 ) == 0 )
            {
                size_t close = low.find( "</" + std::string( skip ), gt );
                gt = close == std::string::npos ? aHtml.size() - 1 : low.find( '>', close );
                break;
            }
        }

        for( const char* block : { "p", "br", "div", "li", "tr", "h1", "h2", "h3", "h4", "h5", "h6", "/p", "/div",
                                   "/li", "/tr", "/h", "table", "/table", "pre", "/pre" } )
        {
            std::string b( block );

            if( tag.rfind( b, 0 ) == 0 && ( tag.size() == b.size() || !std::isalpha( (unsigned char) tag[b.size()] ) ) )
            {
                text += '\n';
                break;
            }
        }

        pos = gt == std::string::npos ? aHtml.size() : gt + 1;
    }

    // Collapse spaces within lines and blank-line runs
    std::istringstream in( decodeEntities( text ) );
    std::string        line;
    std::string        out;

    while( std::getline( in, line ) )
    {
        line = squeeze( line );

        if( !line.empty() )
            out += line + "\n";
    }

    return out;
}


std::string WebHttpGet( const std::string& aUrl )
{
    KICAD_CURL_EASY easy;

    easy.SetURL( aUrl );
    easy.SetUserAgent( "PCBuddy" );
    easy.SetFollowRedirects( true );
    easy.SetTimeout( 20 );

    if( easy.Perform() != CURLE_OK )
        throw TOOL_ERROR( "could not reach " + aUrl );

    if( int status = easy.GetResponseStatusCode(); status >= 400 )
        throw TOOL_ERROR( aUrl + " answered HTTP " + std::to_string( status ) );

    return easy.GetBuffer();
}


void RegisterWebTools( TOOL_REGISTRY& aTools, HTTP_GET aGet )
{
    add( aTools, "web_search",
         "Search the web (DuckDuckGo). Use it when you made a mistake and the right way is not in the design, "
         "the datasheet or lookup_guideline: application notes, errata, reference designs, KiCad how-tos. "
         "Returns title, url and snippet per result; read one with fetch_page. limit defaults to 8, at most 15.",
         R"({"type":"object","properties":{"query":{"type":"string"},"limit":{"type":"integer"}},)"
         R"("required":["query"]})",
         [aGet]( const json& a )
         {
             std::string query = a.at( "query" ).get<std::string>();

             if( squeeze( query ).empty() )
                 throw TOOL_ERROR( "web_search: empty query" );

             size_t limit = std::clamp<long>( a.value( "limit", 8 ), 1, 15 );
             json   results = ParseSearchResults(
                     aGet( "https://lite.duckduckgo.com/lite/?q=" + percentEncode( query ) ), limit );

             return json{ { "results", results },
                          { "note", results.empty() ? "no results; rephrase the query" : "" } };
         } );

    add( aTools, "fetch_page",
         "Read a web page as plain text, e.g. a web_search result. offset and max_chars (default 12000, at most "
         "40000) page through a long one. For a PDF datasheet use ingest_datasheet with the url instead.",
         R"({"type":"object","properties":{"url":{"type":"string"},"offset":{"type":"integer"},)"
         R"("max_chars":{"type":"integer"}},"required":["url"]})",
         [aGet]( const json& a )
         {
             std::string url = a.at( "url" ).get<std::string>();

             if( url.rfind( "http://", 0 ) != 0 && url.rfind( "https://", 0 ) != 0 )
                 throw TOOL_ERROR( "fetch_page: give an http or https url" );

             std::string body = aGet( url );

             if( body.rfind( "%PDF", 0 ) == 0 )
                 throw TOOL_ERROR( "fetch_page: that is a PDF; call ingest_datasheet with this url" );

             std::string text = HtmlToText( body );
             size_t      offset = std::min<size_t>( std::max<long>( a.value( "offset", 0 ), 0 ), text.size() );
             size_t      max = std::clamp<long>( a.value( "max_chars", 12000 ), 500, 40000 );
             size_t      end = std::min( text.size(), offset + max );

             return json{ { "text", text.substr( offset, end - offset ) },
                          { "chars", text.size() },
                          { "next_offset", end < text.size() ? json( end ) : json() } };
         } );
}


void RegisterLessonTools( TOOL_REGISTRY& aTools, const fs::path& aProject, const fs::path& aGlobalFile )
{
    add( aTools, "save_lesson",
         "Write down a lesson after a mistake so later chats avoid it: when the user corrects or rejects your "
         "work, or a check fails because of your own edit. One short general rule in the imperative "
         "(\"Check a footprint's pad side before routing; R87 sat on B.Cu\"), not a log. scope global (default: "
         "true for any design) or project (only this board, e.g. its stackup or naming).",
         R"({"type":"object","properties":{"lesson":{"type":"string"},)"
         R"("scope":{"type":"string","enum":["global","project"]}},"required":["lesson"]})",
         [aProject, aGlobalFile]( const json& a ) { return saveLesson( aProject, aGlobalFile, a ); } );

    aTools.RequireConfirm( "save_lesson", true );
}


std::string LoadLessons( const fs::path& aProject, const fs::path& aGlobalFile )
{
    std::string out;

    for( const auto& [file, title] : { std::pair( aGlobalFile, "From earlier chats" ),
                                       std::pair( aProject.empty() ? fs::path() : aProject / ".pcbuddy" / "lessons.md",
                                                  "For this project" ) } )
    {
        if( file.empty() )
            continue;

        std::vector<std::string> lessons = readLessons( file );

        if( lessons.empty() )
            continue;

        out += std::string( "## " ) + title + "\n\n";

        for( const std::string& l : lessons )
            out += l + "\n";

        out += "\n";
    }

    return out;
}


fs::path GlobalLessonsFile()
{
    if( const char* xdg = std::getenv( "XDG_CONFIG_HOME" ); xdg && *xdg )
        return fs::path( xdg ) / "pcbuddy" / "lessons.md";

    if( const char* home = std::getenv( "HOME" ); home && *home )
        return fs::path( home ) / ".config" / "pcbuddy" / "lessons.md";

    return {};
}
