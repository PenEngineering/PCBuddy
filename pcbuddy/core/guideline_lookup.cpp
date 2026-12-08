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
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <memory>
#include <set>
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
    fs::path installed( stock.ToStdWstring() );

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


/// Words that appear in questions but say nothing about the topic
const std::set<std::string> FILLER = { "a",    "an",   "and",  "are",  "as",   "at",  "be",   "can",  "do",
                                       "does", "for",  "from", "get",  "go",   "how", "if",   "in",   "is",
                                       "it",   "much", "many", "my",   "need", "not", "of",   "off",  "on",
                                       "or",   "per",  "put",  "run",  "should", "that", "the", "to", "use",
                                       "what", "when", "where", "which", "with" };


/// Lower-case words with plural and "-ing" endings cut, so they match as word prefixes
std::vector<std::string> tokens( const std::string& aText )
{
    std::vector<std::string> out;
    std::string              word;

    for( char c : lower( aText ) + " " )
    {
        if( std::isalnum( static_cast<unsigned char>( c ) ) )
        {
            word += c;
            continue;
        }

        if( !word.empty() && !FILLER.count( word ) )
        {
            if( word.size() > 5 && word.compare( word.size() - 3, 3, "ing" ) == 0 )
                word.resize( word.size() - 3 );
            else if( word.size() > 3 && word.back() == 's' )
                word.pop_back();

            out.push_back( word );
        }

        word.clear();
    }

    return out;
}


/// True when a word of aText starts with aWord; one and two letter words must match whole
bool hasWord( const std::vector<std::string>& aText, const std::string& aWord )
{
    return std::any_of( aText.begin(), aText.end(),
                        [&]( const std::string& t )
                        {
                            return aWord.size() <= 2 ? t == aWord : t.rfind( aWord, 0 ) == 0;
                        } );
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

        std::vector<std::string> words = tokens( aArgs["query"].get<std::string>() );
        std::vector<double>      score( rules->size(), 0.0 );

        for( const std::string& w : words )
        {
            std::vector<int> found( rules->size(), 0 );
            size_t           count = 0;

            for( size_t i = 0; i < rules->size(); i++ )
            {
                const RULE& r = ( *rules )[i];

                found[i] = ( hasWord( tokens( r.id ), w ) ? 3 : 0 ) + ( hasWord( tokens( r.topic ), w ) ? 3 : 0 )
                           + ( hasWord( tokens( r.rule ), w ) ? 2 : 0 )
                           + ( hasWord( tokens( r.why + " " + r.exception + " " + r.check ), w ) ? 1 : 0 );
                count += found[i] > 0;
            }

            // A word few rules use says more about the question than one most of them use
            for( size_t i = 0; i < rules->size(); i++ )
            {
                if( found[i] )
                    score[i] += found[i] * std::log( 1.0 + double( rules->size() ) / count );
            }
        }

        std::vector<std::pair<double, const RULE*>> hits;

        for( size_t i = 0; i < rules->size(); i++ )
        {
            if( score[i] > 0 )
                hits.push_back( { score[i], &( *rules )[i] } );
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
