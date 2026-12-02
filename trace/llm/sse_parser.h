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

#ifndef TRACE_SSE_PARSER_H
#define TRACE_SSE_PARSER_H

#include <nlohmann/json.hpp>

#include <functional>
#include <map>
#include <string>


/// Callbacks for a streamed assistant message.  Any may be left empty.
struct LLM_EVENTS
{
    std::function<void( const std::string& )>    onText;     ///< Text delta
    std::function<void( size_t )>                onThinking; ///< Thinking chars so far in the block
    std::function<void( const nlohmann::json& )> onDone;     ///< Complete message, once
};


/**
 * Incremental parser for the Anthropic Messages server-sent-event stream.
 *
 * Feed it raw bytes in any chunking; it rebuilds the final message (content blocks, stop reason,
 * usage) and reports it through LLM_EVENTS::onDone on message_stop.
 */
class SSE_PARSER
{
public:
    explicit SSE_PARSER( LLM_EVENTS& aEvents ) : m_events( aEvents ) {}

    void Feed( const std::string& aBytes )
    {
        m_buffer += aBytes;

        size_t nl;

        while( ( nl = m_buffer.find( '\n' ) ) != std::string::npos )
        {
            std::string line = m_buffer.substr( 0, nl );
            m_buffer.erase( 0, nl + 1 );

            if( !line.empty() && line.back() == '\r' )
                line.pop_back();

            handleLine( line );
        }
    }

    bool               Failed() const { return m_failed; }
    const std::string& Error() const { return m_error; }

private:
    void handleLine( const std::string& aLine )
    {
        if( aLine.empty() )
        {
            if( !m_data.empty() )
                dispatch( m_data );

            m_data.clear();
            return;
        }

        if( aLine.compare( 0, 5, "data:" ) == 0 )
        {
            std::string value = aLine.substr( 5 );

            if( !value.empty() && value[0] == ' ' )
                value.erase( 0, 1 );

            if( !m_data.empty() )
                m_data += '\n';

            m_data += value;
        }
        // "event:" is redundant with the payload's "type"; comments and other fields are ignored
    }

    void dispatch( const std::string& aData )
    {
        nlohmann::json ev = nlohmann::json::parse( aData, nullptr, false );

        if( ev.is_discarded() || !ev.is_object() )
            return;

        const std::string type = ev.value( "type", "" );

        if( type == "message_start" )
        {
            m_message = ev["message"];
            m_message["content"] = nlohmann::json::array();
            m_partialJson.clear();
            m_thinkingChars.clear();
        }
        else if( type == "content_block_start" )
        {
            size_t idx = ev["index"].get<size_t>();
            nlohmann::json& content = m_message["content"];

            while( content.size() <= idx )
                content.push_back( nlohmann::json::object() );

            content[idx] = ev["content_block"];
            m_partialJson[idx].clear();
            m_thinkingChars[idx] = 0;
        }
        else if( type == "content_block_delta" )
        {
            onBlockDelta( ev["index"].get<size_t>(), ev["delta"] );
        }
        else if( type == "content_block_stop" )
        {
            size_t idx = ev["index"].get<size_t>();
            nlohmann::json& block = m_message["content"][idx];

            if( block.value( "type", "" ) == "tool_use" )
            {
                const std::string& json = m_partialJson[idx];

                if( json.empty() )
                    block["input"] = nlohmann::json::object();
                else
                    block["input"] = nlohmann::json::parse( json, nullptr, false );

                if( block["input"].is_discarded() )
                    block["input"] = nlohmann::json::object();
            }
        }
        else if( type == "message_delta" )
        {
            if( ev["delta"].contains( "stop_reason" ) )
                m_message["stop_reason"] = ev["delta"]["stop_reason"];

            if( ev.contains( "usage" ) )
            {
                for( auto& [key, value] : ev["usage"].items() )
                    m_message["usage"][key] = value;
            }
        }
        else if( type == "message_stop" )
        {
            if( m_events.onDone )
                m_events.onDone( m_message );
        }
        else if( type == "error" )
        {
            m_failed = true;
            m_error = ev["error"].value( "message", "stream error" );
        }
    }

    void onBlockDelta( size_t aIdx, const nlohmann::json& aDelta )
    {
        nlohmann::json& block = m_message["content"][aIdx];
        const std::string kind = aDelta.value( "type", "" );

        if( kind == "text_delta" )
        {
            const std::string text = aDelta.value( "text", "" );
            block["text"] = block.value( "text", "" ) + text;

            if( m_events.onText )
                m_events.onText( text );
        }
        else if( kind == "thinking_delta" )
        {
            const std::string text = aDelta.value( "thinking", "" );
            block["thinking"] = block.value( "thinking", "" ) + text;
            m_thinkingChars[aIdx] += text.size();

            if( m_events.onThinking )
                m_events.onThinking( m_thinkingChars[aIdx] );
        }
        else if( kind == "signature_delta" )
        {
            block["signature"] = block.value( "signature", "" ) + aDelta.value( "signature", "" );
        }
        else if( kind == "input_json_delta" )
        {
            m_partialJson[aIdx] += aDelta.value( "partial_json", "" );
        }
    }

    LLM_EVENTS&                 m_events;
    std::string                 m_buffer;
    std::string                 m_data;
    nlohmann::json              m_message = nlohmann::json::object();
    std::map<size_t, std::string> m_partialJson;
    std::map<size_t, size_t>    m_thinkingChars;
    bool                        m_failed = false;
    std::string                 m_error;
};

#endif
