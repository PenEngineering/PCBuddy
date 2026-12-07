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

#include <pcbuddy/core/guideline_lookup.h>

#include <pcbuddy/agent/tool_registry.h>

#include <paths.h>

#include <algorithm>
#include <cctype>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <memory>
#include <vector>

using json = nlohmann::json;
namespace fs = std::filesystem;


namespace
{

constexpr size_t MAX_MATCHES = 5;


struct RULE
{
    std::string id, topic, rule, why, exception, check;
};


std::string lower( std::string aText )
{
    std::transform( aText.begin(), aText.end(), aText.begin(), []( unsigned char c ) { return std::tolower( c ); } );
    return aText;
}


/// Parse one knowledge file: "# topic" then "- **id** name: rule" entries with "  - key: value" lines.
void parseFile( const fs::path& aPath, std::vector<RULE>& aRules )
{
    std::ifstream in( aPath );
    std::string   topic, line;

    while( std::getline( in, line ) )
    {
        if( line.rfind( "# ", 0 ) == 0 )
        {
            topic = line.substr( 2 );
        }
        else if( line.rfind( "- **id** ", 0 ) == 0 )
        {
            size_t colon = line.find( ": " );

            if( colon == std::string::npos )
                continue;

            aRules.push_back( { line.substr( 9, colon - 9 ), topic, line.substr( colon + 2 ), "", "", "" } );
        }
        else if( line.rfind( "  - ", 0 ) == 0 && !aRules.empty() )
        {
            size_t colon = line.find( ": " );

            if( colon == std::string::npos )
                continue;

            std::string key = line.substr( 4, colon - 4 ), value = line.substr( colon + 2 );
            RULE&       r = aRules.back();

            if( key == "why" )
                r.why = value;
            else if( key == "exception" )
                r.exception = value;
            else if( key == "check" )
                r.check = value;
        }
    }
}


fs::path knowledgeDir( const std::string& aDir )
{
    if( !aDir.empty() )
        return aDir;

    if( const char* env = std::getenv( "PCBUDDY_KNOWLEDGE_DIR" ); env && *env )
        return env;

    wxString stock = PATHS::GetStockDataPath() + wxS( "/pcbuddy/knowledge" );
    fs::path installed( stock.fn_str().data() );

    if( fs::is_directory( installed ) )
        return installed;

    return PCBUDDY_KNOWLEDGE_SOURCE_DIR;
}


std::vector<RULE> loadRules( const std::string& aDir )
{
    std::vector<fs::path> files;
    std::vector<RULE>     rules;
    std::error_code       ec;

    for( const fs::directory_entry& e : fs::directory_iterator( knowledgeDir( aDir ), ec ) )
    {
        if( e.path().extension() == ".md" && e.path().filename() != "README.md" )
            files.push_back( e.path() );
    }

    std::sort( files.begin(), files.end() );

    for( const fs::path& f : files )
        parseFile( f, rules );

    return rules;
}


std::vector<std::string> tokens( const std::string& aQuery )
{
    std::vector<std::string> out;
    std::string              word;

    for( char c : lower( aQuery ) + " " )
    {
        if( std::isalnum( static_cast<unsigned char>( c ) ) )
        {
            word += c;
        }
        else
        {
            if( word.size() >= 2 )
                out.push_back( word );

            word.clear();
        }
    }

    return out;
}

} // namespace


void RegisterGuidelineTool( TOOL_REGISTRY& aTools, const std::string& aDir )
{
    PCBUDDY_TOOL tool;

    tool.name = "lookup_guideline";
    tool.description = "Look up PCB and circuit design guidelines (decoupling, grounding, USB, ESD, crystals, "
                       "thermal, stackup, fab limits, ...) by topic or keywords.  Returns at most five rules "
                       "with the reason, exceptions and how to check them.";
    tool.inputSchema = json::parse( R"({"type":"object","properties":{"query":{"type":"string",
        "description":"Topic or keywords, e.g. 'usb differential pair' or 'decoupling'"}},"required":["query"]})" );

    // Loaded on first use, so the directory is resolved when the model asks, not at startup
    auto rules = std::make_shared<std::vector<RULE>>();
    auto loaded = std::make_shared<bool>( false );

    tool.run = [aDir, rules, loaded]( const json& aArgs )
    {
        if( !aArgs.contains( "query" ) || !aArgs["query"].is_string() )
            throw TOOL_ERROR( "lookup_guideline: query must be a string" );

        if( !*loaded )
        {
            *rules = loadRules( aDir );
            *loaded = true;
        }

        std::vector<std::string>              words = tokens( aArgs["query"].get<std::string>() );
        std::vector<std::pair<int, const RULE*>> hits;

        for( const RULE& r : *rules )
        {
            std::string id = lower( r.id ), topic = lower( r.topic ), text = lower( r.rule );
            std::string rest = lower( r.why + " " + r.exception + " " + r.check );
            int         score = 0;

            for( const std::string& w : words )
            {
                score += ( id.find( w ) != std::string::npos ? 3 : 0 ) + ( topic.find( w ) != std::string::npos ? 3 : 0 )
                         + ( text.find( w ) != std::string::npos ? 2 : 0 ) + ( rest.find( w ) != std::string::npos ? 1 : 0 );
            }

            if( score > 0 )
                hits.push_back( { score, &r } );
        }

        std::stable_sort( hits.begin(), hits.end(), []( const auto& a, const auto& b ) { return a.first > b.first; } );

        json matches = json::array();

        for( size_t i = 0; i < hits.size() && i < MAX_MATCHES; i++ )
        {
            const RULE& r = *hits[i].second;
            json        m = { { "id", r.id }, { "topic", r.topic }, { "rule", r.rule } };

            if( !r.why.empty() )
                m["why"] = r.why;

            if( !r.exception.empty() )
                m["exception"] = r.exception;

            m["check"] = r.check;
            matches.push_back( m );
        }

        json result = { { "matches", matches }, { "total_matches", hits.size() } };

        if( hits.empty() )
            result["note"] = "No guideline matched; try broader or different keywords.";

        return result;
    };

    aTools.Register( std::move( tool ) );
}
