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

#include "llm_client.h"

#include <kicad_curl/kicad_curl_easy.h>

#include <curl/curl.h>


namespace
{

struct TRANSFER
{
    SSE_PARSER*              parser;
    const std::atomic<bool>* cancel;
    CURL*                    curl;
    std::string              errorBody; ///< Body of a non-2xx reply, which is not an event stream
};


size_t onWrite( char* aData, size_t aSize, size_t aCount, void* aUser )
{
    TRANSFER* t = static_cast<TRANSFER*>( aUser );
    size_t    n = aSize * aCount;
    long      status = 0;

    curl_easy_getinfo( t->curl, CURLINFO_RESPONSE_CODE, &status );

    if( status >= 400 )
        t->errorBody.append( aData, n );
    else
        t->parser->Feed( std::string( aData, n ) );

    return n;
}


int onProgress( void* aUser, curl_off_t, curl_off_t, curl_off_t, curl_off_t )
{
    return static_cast<TRANSFER*>( aUser )->cancel->load() ? 1 : 0;
}


/// True for the models whose thinking blocks are bound to the conversation that produced them.  On these
/// an omitted "thinking" already means adaptive, so sending it explicitly changes nothing else.
bool bindsThinking( const std::string& aModel )
{
    for( const char* prefix : { "claude-opus-5-5", "claude-sonnet-5-5", "claude-haiku-5-5", "claude-fable-5-1",
                                "claude-fable-5-2", "claude-mythos-5-1", "claude-mythos-5-2" } )
    {
        if( aModel.rfind( prefix, 0 ) == 0 )
            return true;
    }

    return false;
}

} // namespace


bool LLM_CLIENT::Stream( const nlohmann::json& aRequest, LLM_EVENTS& aEvents,
                         const std::atomic<bool>& aCancel, std::string& aError )
{
    nlohmann::json body = aRequest;
    body["model"] = m_provider.model;
    body["stream"] = true;

    SSE_PARSER      parser( aEvents );
    KICAD_CURL_EASY easy;
    TRANSFER        transfer{ &parser, &aCancel, easy.GetCurl(), "" };

    easy.SetURL( m_provider.baseUrl + "/v1/messages" );
    easy.SetHeader( "x-api-key", m_apiKey );
    easy.SetHeader( "anthropic-version", "2023-06-01" );
    easy.SetHeader( "content-type", "application/json" );

    // These models refuse a replayed thinking block with a 400 when anything before it has changed since
    // it was written.  History trimming can still do that, so have the API drop such a block instead.
    if( m_provider.id == "anthropic" && bindsThinking( m_provider.model ) )
    {
        nlohmann::json& thinking = body["thinking"];

        if( !thinking.is_object() )
            thinking = { { "type", "adaptive" } };

        if( thinking.value( "type", "" ) == "adaptive" )
        {
            thinking["block_binding"] = { { "prefix_mismatch_behavior", "drop_block" } };
            easy.SetHeader( "anthropic-beta", "thinking-binding-controls-2026-08-01" );
        }
    }

    easy.SetPostFields( body.dump( -1, ' ', false, nlohmann::json::error_handler_t::replace ) );

    CURL* curl = easy.GetCurl();
    curl_easy_setopt( curl, CURLOPT_WRITEFUNCTION, onWrite );
    curl_easy_setopt( curl, CURLOPT_WRITEDATA, &transfer );
    curl_easy_setopt( curl, CURLOPT_XFERINFOFUNCTION, onProgress );
    curl_easy_setopt( curl, CURLOPT_XFERINFODATA, &transfer );
    curl_easy_setopt( curl, CURLOPT_NOPROGRESS, 0L );

    easy.SetConnectTimeout( 15 );
    easy.SetStallTimeout( 1, 60 );

    int rc = easy.Perform();

    if( aCancel.load() )
    {
        aError = "cancelled";
        return false;
    }

    if( rc != CURLE_OK )
    {
        aError = easy.GetErrorText( rc );
        return false;
    }

    long status = easy.GetResponseStatusCode();

    if( status >= 400 )
    {
        nlohmann::json err = nlohmann::json::parse( transfer.errorBody, nullptr, false );
        std::string   msg;

        if( err.is_object() && err.contains( "error" ) && err["error"].is_object() )
            msg = err["error"].value( "message", "" );

        aError = "HTTP " + std::to_string( status ) + ( msg.empty() ? "" : ": " + msg );
        return false;
    }

    if( parser.Failed() )
    {
        aError = parser.Error();
        return false;
    }

    return true;
}


namespace
{
size_t onBody( char* aData, size_t aSize, size_t aCount, void* aUser )
{
    static_cast<std::string*>( aUser )->append( aData, aSize * aCount );
    return aSize * aCount;
}
} // namespace


long LLM_CLIENT::ContextWindow()
{
    std::lock_guard<std::mutex> lock( m_windowMutex );

    if( m_window >= 0 )
        return m_window;

    m_window = 0;

    // DeepSeek lists models at the root, beside its /anthropic endpoint
    std::string root = m_provider.baseUrl;
    size_t      cut = root.rfind( "/anthropic" );

    if( cut != std::string::npos && cut + 10 == root.size() )
        root.erase( cut );

    const bool        deepseek = m_provider.id == "deepseek";
    const std::string url = deepseek ? root + "/models" : root + "/v1/models/" + m_provider.model;

    std::string     reply;
    KICAD_CURL_EASY easy;
    easy.SetURL( url );
    easy.SetHeader( "x-api-key", m_apiKey );
    easy.SetHeader( "authorization", "Bearer " + m_apiKey );
    easy.SetHeader( "anthropic-version", "2023-06-01" );
    curl_easy_setopt( easy.GetCurl(), CURLOPT_WRITEFUNCTION, onBody );
    curl_easy_setopt( easy.GetCurl(), CURLOPT_WRITEDATA, &reply );
    easy.SetConnectTimeout( 5 );
    curl_easy_setopt( easy.GetCurl(), CURLOPT_TIMEOUT, 10L );

    if( easy.Perform() != CURLE_OK || easy.GetResponseStatusCode() >= 400 )
        return m_window;

    nlohmann::json json = nlohmann::json::parse( reply, nullptr, false );

    if( json.is_discarded() )
        return m_window;

    if( deepseek )
    {
        for( const nlohmann::json& model : json.value( "data", nlohmann::json::array() ) )
        {
            if( model.value( "id", "" ) == m_provider.model )
                json = model;
        }

        m_window = json.is_object() && json.value( "context_window", 0L ) > 0 ? json.value( "context_window", 0L ) : 0;
    }
    else
        m_window = json.is_object() ? json.value( "max_input_tokens", 0L ) : 0;

    return m_window;
}
