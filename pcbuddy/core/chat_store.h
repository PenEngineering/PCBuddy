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

#ifndef PCBUDDY_CHAT_STORE_H
#define PCBUDDY_CHAT_STORE_H

#include <nlohmann/json.hpp>

#include <filesystem>
#include <fstream>
#include <string>
#include <utility>
#include <vector>


/// Persists the agent's message history as <project>/.pcbuddy/chat.json.
namespace CHAT_STORE
{

/// What history keeps of a picture too big to store, and what Replay shows for one.
inline const char* IMAGE_PLACEHOLDER = "[image]";

/// Pictures with more base64 than this are not written to the chat file.
constexpr size_t MAX_STORED_IMAGE = 1000000;


/// \a aMessages with each image block over MAX_STORED_IMAGE replaced by a text block "[image]".
inline nlohmann::json DropLargeImages( const nlohmann::json& aMessages )
{
    nlohmann::json out = aMessages;

    for( nlohmann::json& message : out )
    {
        if( !message.is_object() || !message.contains( "content" ) || !message["content"].is_array() )
            continue;

        // A tool result's picture sits one level down, in the result's own content array
        std::vector<nlohmann::json*> blocks;

        for( nlohmann::json& block : message["content"] )
        {
            blocks.push_back( &block );

            if( block.is_object() && block.value( "type", "" ) == "tool_result" && block.contains( "content" )
                && block["content"].is_array() )
            {
                for( nlohmann::json& inner : block["content"] )
                    blocks.push_back( &inner );
            }
        }

        for( nlohmann::json* blockPtr : blocks )
        {
            nlohmann::json& block = *blockPtr;

            if( !block.is_object() || block.value( "type", "" ) != "image" )
                continue;

            const nlohmann::json source = block.value( "source", nlohmann::json::object() );
            const nlohmann::json data = source.is_object() ? source.value( "data", nlohmann::json() ) : nlohmann::json();

            if( !data.is_string() || data.get_ref<const std::string&>().size() > MAX_STORED_IMAGE )
                block = { { "type", "text" }, { "text", IMAGE_PLACEHOLDER } };
        }
    }

    return out;
}


/// Atomic: writes a temp file then renames it, so a crash never leaves a half-written chat.
inline bool Save( const std::filesystem::path& aFile, const nlohmann::json& aMessages )
{
    // No chat file yet (no project): never write a stray ".tmp" into the working directory
    if( aFile.empty() )
        return false;

    std::error_code ec;
    std::filesystem::create_directories( aFile.parent_path(), ec );

    std::filesystem::path tmp = aFile;
    tmp += ".tmp";

    {
        std::ofstream out( tmp, std::ios::binary | std::ios::trunc );

        if( !out )
            return false;

        out << DropLargeImages( aMessages ).dump();

        if( !out.good() )
            return false;
    }

    std::filesystem::rename( tmp, aFile, ec );
    return !ec;
}


/// Text the panels append to a user message to tell the agent what the person has selected.  It goes to
/// the agent but is not shown back as part of what the person typed.
inline const char* SELECTION_MARKER = "\n\n[Selection]";


/// What the panel shows for a saved conversation, as (kind, text): what the user said, what the agent
/// answered, and the name of each tool it called.  Tool results are left out.
inline std::vector<std::pair<std::string, std::string>> Replay( const nlohmann::json& aMessages )
{
    std::vector<std::pair<std::string, std::string>> shown;

    for( const nlohmann::json& message : aMessages )
    {
        if( !message.is_object() || !message.contains( "content" ) || !message["content"].is_array() )
            continue;

        const bool user = message.value( "role", "" ) == "user";
        int        userEntry = -1; // this message's entry in shown, which a picture is added to
        bool       notes = false;  // text beside tool results is PCBuddy's own (feedback during a run)

        for( const nlohmann::json& block : message["content"] )
            notes |= user && block.is_object() && block.value( "type", "" ) == "tool_result";

        for( const nlohmann::json& block : message["content"] )
        {
            if( !block.is_object() )
                continue;

            const std::string type = block.value( "type", "" );

            if( type == "image"
                || ( user && type == "text" && block.contains( "text" ) && block["text"] == IMAGE_PLACEHOLDER ) )
            {
                if( userEntry >= 0 )
                {
                    shown[userEntry].second += std::string( shown[userEntry].second.empty() ? "" : " " ) + IMAGE_PLACEHOLDER;
                }
                else
                {
                    userEntry = static_cast<int>( shown.size() );
                    shown.emplace_back( user ? "user" : "text", IMAGE_PLACEHOLDER );
                }
            }
            else if( type == "text" && block.contains( "text" ) && block["text"].is_string() )
            {
                // Nor is the mode note sent with each message
                if( user && ( notes || block["text"].get_ref<const std::string&>().rfind( "[Mode: ", 0 ) == 0 ) )
                    continue;

                std::string text = block["text"].get<std::string>();
                size_t      cut = user ? text.find( SELECTION_MARKER ) : std::string::npos;

                userEntry = user ? static_cast<int>( shown.size() ) : -1;
                shown.emplace_back( user ? "user" : "text", cut == std::string::npos ? text : text.substr( 0, cut ) );
            }
            else if( type == "tool_use" && block.contains( "name" ) && block["name"].is_string() )
                shown.emplace_back( "tool", block["name"].get<std::string>() );
        }
    }

    return shown;
}


/// The mode the last message was sent in, from its mode note: 0 Plan, 1 Manual, 2 Auto, or -1 when none has one.
inline int LastMode( const nlohmann::json& aMessages )
{
    if( !aMessages.is_array() )
        return -1;

    for( auto message = aMessages.rbegin(); message != aMessages.rend(); ++message )
    {
        if( !message->is_object() || message->value( "role", "" ) != "user" || !message->contains( "content" )
            || !( *message )["content"].is_array() )
            continue;

        for( const nlohmann::json& block : ( *message )["content"] )
        {
            if( !block.is_object() || !block.contains( "text" ) || !block["text"].is_string() )
                continue;

            const std::string& text = block["text"].get_ref<const std::string&>();

            for( int mode = 0; mode < 3; ++mode )
            {
                static const char* names[] = { "[Mode: Plan", "[Mode: Manual", "[Mode: Auto" };

                if( text.rfind( names[mode], 0 ) == 0 )
                    return mode;
            }
        }
    }

    return -1;
}


/// The first thing the user said, on one line, for the history list.
inline std::string Title( const nlohmann::json& aMessages )
{
    for( const auto& [kind, text] : Replay( aMessages ) )
    {
        if( kind != "user" )
            continue;

        std::string line;

        for( char c : text )
            line += ( c == '\n' || c == '\r' || c == '\t' ) ? ' ' : c;

        if( line.size() > 60 )
        {
            size_t cut = 60;

            while( cut > 0 && ( static_cast<unsigned char>( line[cut] ) & 0xC0 ) == 0x80 )
                --cut; // do not split a UTF-8 character

            line = line.substr( 0, cut ) + "...";
        }

        return line;
    }

    return std::string();
}


/// A missing, unreadable or corrupt file gives an empty history; \a aWarning says why when the
/// file existed but could not be used.
inline nlohmann::json Load( const std::filesystem::path& aFile, std::string* aWarning = nullptr )
{
    std::ifstream in( aFile, std::ios::binary );

    if( !in )
        return nlohmann::json::array();

    nlohmann::json messages = nlohmann::json::parse( in, nullptr, false );

    if( messages.is_discarded() || !messages.is_array() )
    {
        if( aWarning )
            *aWarning = "ignored unreadable chat history " + aFile.string();

        return nlohmann::json::array();
    }

    return messages;
}

} // namespace CHAT_STORE

#endif
