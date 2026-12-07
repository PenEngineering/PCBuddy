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

#include <pcbuddy/ui/mentions.h>

#include <pcbuddy/core/chat_store.h>

#include <algorithm>
#include <cctype>
#include <fstream>
#include <set>
#include <vector>


namespace
{
/// How much of a mentioned datasheet goes to the agent
const size_t DATASHEET_BYTES = 6000;

std::filesystem::path datasheetDir( const std::filesystem::path& aProjectDir )
{
    return aProjectDir / ".pcbuddy" / "datasheets";
}


std::string datasheetContext( const std::filesystem::path& aProjectDir, const std::string& aName )
{
    std::filesystem::path file = datasheetDir( aProjectDir ) / ( aName + ".md" );

    // The name comes from the person's text: it must not reach outside the datasheet folder
    if( aName.empty() || aName.find_first_of( "/\\" ) != std::string::npos || aName.find( ".." ) != std::string::npos )
        return std::string();

    std::ifstream in( file, std::ios::binary );

    if( !in )
        return std::string();

    std::string text( DATASHEET_BYTES + 1, '\0' );
    in.read( text.data(), static_cast<std::streamsize>( text.size() ) );
    text.resize( static_cast<size_t>( in.gcount() ) );

    bool cut = text.size() > DATASHEET_BYTES;
    text.resize( std::min( text.size(), DATASHEET_BYTES ) );

    return "datasheet " + aName + " (" + file.string()
           + ( cut ? ", start only; datasheet_search and datasheet_section read the rest" : "" ) + "):\n" + text
           + ( cut ? "\n[...]" : "" ) + "\n";
}
} // namespace


std::string MentionKey( const std::string& aName )
{
    std::string key = aName;

    for( char& c : key )
    {
        if( std::isspace( static_cast<unsigned char>( c ) ) )
            c = '_';
    }

    return key;
}


nlohmann::json DatasheetMentions( const std::filesystem::path& aProjectDir )
{
    std::vector<std::string> names;
    std::error_code          ec;

    for( const auto& entry : std::filesystem::directory_iterator( datasheetDir( aProjectDir ), ec ) )
    {
        if( entry.path().extension() == ".md" )
            names.push_back( entry.path().stem().string() );
    }

    std::sort( names.begin(), names.end() );

    nlohmann::json list = nlohmann::json::array();

    for( const std::string& name : names )
        list.push_back( { { "t", "ds:" + MentionKey( name ) }, { "d", "datasheet" } } );

    return list;
}


std::string ExpandMentions( const std::string& aText, const std::filesystem::path& aProjectDir,
                            const std::function<std::string( const std::string& )>& aDescribe )
{
    std::string           out;
    std::set<std::string> done;

    for( size_t at = aText.find( '@' ); at != std::string::npos; at = aText.find( '@', at + 1 ) )
    {
        if( at > 0 && !std::isspace( static_cast<unsigned char>( aText[at - 1] ) ) )
            continue;

        size_t      end = at + 1;

        while( end < aText.size() && !std::isspace( static_cast<unsigned char>( aText[end] ) ) )
            ++end;

        std::string token = aText.substr( at + 1, end - at - 1 );
        std::string lines;

        while( !token.empty() && !done.count( token ) )
        {
            lines = token.rfind( "ds:", 0 ) == 0 ? datasheetContext( aProjectDir, token.substr( 3 ) )
                                                 : aDescribe( token );

            if( !lines.empty() || std::string( ".,;:!?)'\"" ).find( token.back() ) == std::string::npos )
                break;

            token.pop_back();
        }

        if( lines.empty() || !done.insert( token ).second )
            continue;

        out += "- @" + token + ": " + lines;
    }

    if( out.empty() )
        return out;

    return std::string( CHAT_STORE::SELECTION_MARKER )
           + " The person mentioned these with @ in the message (lengths and positions in mm):\n" + out;
}
