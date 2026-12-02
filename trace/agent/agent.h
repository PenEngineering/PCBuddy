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

#ifndef TRACE_AGENT_H
#define TRACE_AGENT_H

#include <trace/trace_api.h>

#include "tool_registry.h"
#include "ui_dispatcher.h"

#include <trace/llm/llm_client.h>

#include <atomic>
#include <mutex>
#include <string>
#include <vector>


/// Events sent to the UI: user, text{delta}, thinking{tokens}, tool_call{name,input}, ask{name,input},
/// tool_result{name,ok,summary}, notice{text}, error{message}, stopped, done{usage}.
using AGENT_EVENT_SINK = std::function<void( const nlohmann::json& )>;


/// A picture sent with a message: the media type ("image/png", "image/jpeg", "image/gif" or "image/webp")
/// and the file's bytes as base64.
struct AGENT_IMAGE
{
    std::string mediaType;
    std::string data;
};


class TRACE_API AGENT
{
public:
    AGENT( LLM_BACKEND& aBackend, TOOL_REGISTRY& aTools, UI_DISPATCHER& aDispatcher,
           AGENT_EVENT_SINK aSink );

    /// Asked before a tool marked confirm runs; false skips the call.  Called on the worker thread and
    /// may block.  Without one such tools just run.
    using TOOL_APPROVER = std::function<bool( const std::string&, const nlohmann::json& )>;
    void SetApprover( TOOL_APPROVER aApprover ) { m_approver = std::move( aApprover ); }

    void SetSystemPrompt( const std::string& aPrompt ) { m_systemPrompt = aPrompt; }

    /// Blocking; call from a worker thread.  The images go in the user message after the text.
    void Run( const std::string& aUserText, AGENT_MODE aMode, const std::vector<AGENT_IMAGE>& aImages = {} );

    /// Safe from any thread.  The running Run() ends with a "stopped" event.
    void Stop() { m_cancel = true; }

    nlohmann::json Messages() const;
    void           SetMessages( const nlohmann::json& aMessages );

    /// The summary that stands in for the oldest messages, {text, count}, or null when there is none.
    /// Kept beside the chat, so a reopened chat does not resend everything.
    nlohmann::json Summary() const;

    /// Restore a Summary() after SetMessages(); ignored if it does not fit the messages.
    void SetSummary( const nlohmann::json& aSummary );

private:
    void runLoop( const std::string& aUserText, AGENT_MODE aMode, const std::vector<AGENT_IMAGE>& aImages );
    void emit( const nlohmann::json& aEvent ) { m_sink( aEvent ); }
    void rollbackTo( size_t aSize );
    /// aDropped, if given, receives how many of the oldest messages were left out to fit the window.
    nlohmann::json buildRequest( AGENT_MODE aMode, size_t* aDropped = nullptr ) const;

    /// When the request would fill most of the context window, have the model summarize the older
    /// messages; later requests send that summary in their place.  Messages() keeps them all.
    void compact( AGENT_MODE aMode );

    nlohmann::json runTool( const nlohmann::json& aCall, AGENT_MODE aMode );

    LLM_BACKEND&       m_backend;
    TOOL_REGISTRY&     m_tools;
    UI_DISPATCHER&     m_dispatcher;
    AGENT_EVENT_SINK   m_sink;
    TOOL_APPROVER      m_approver;
    std::string        m_systemPrompt;
    std::atomic<bool>  m_cancel{ false };
    mutable std::mutex m_mutex;
    nlohmann::json     m_messages = nlohmann::json::array();
    std::string        m_summary;           ///< Sent instead of m_messages[0, m_summarized); empty: none
    size_t             m_summarized = 0;
};

#endif
