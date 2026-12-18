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



#ifndef PCBUDDY_SESSION_H
#define PCBUDDY_SESSION_H

#include <pcbuddy/pcbuddy_api.h>

#include <pcbuddy/agent/agent.h>
#include <pcbuddy/agent/tool_approval.h>
#include <pcbuddy/core/mcp_client.h>

#include <atomic>
#include <ctime>
#include <filesystem>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>


/**
 * The one agent for a project.  Every editor open on the project shares it: its tool registry, its
 * conversation and its event stream.  The editors register their tool domain on open and unregister
 * it on close.
 *
 * Lives in the shared library so the schematic and PCB kifaces, which each link their own static
 * copies of everything else, still see one session.
 */
class PCBUDDY_API PCBUDDY_SESSION
{
public:
    /// The session for a project folder.  It lives as long as some editor holds it.
    static std::shared_ptr<PCBUDDY_SESSION> Get( const std::string& aProjectPath );

    ~PCBUDDY_SESSION();

    TOOL_REGISTRY& Tools() { return m_tools; }

    bool HasAgent() const { return m_agent != nullptr; }

    /// Create the agent once, with its chat loaded from \a aChatFile (saved there when a run ends).
    /// Returns a warning when the file was unreadable, else an empty string.
    std::string CreateAgent( std::unique_ptr<LLM_BACKEND> aBackend, const std::string& aSystemPrompt,
                             const std::filesystem::path& aChatFile );

    /// Use another backend (provider or model) from the next run on; the conversation stays.  Not while
    /// a run is in progress.  Does nothing before CreateAgent().
    void SetBackend( std::unique_ptr<LLM_BACKEND> aBackend );

    /// Only valid once HasAgent().
    AGENT& Agent() { return *m_agent; }

    /// The question the agent asks before a tool that needs confirmation (see TOOL_REGISTRY::RequireConfirm).
    TOOL_APPROVAL& Approval() { return m_approval; }

    /// Drop the conversation back to its first aCount messages and save it.  Not while a run is in progress.
    void RewindChat( size_t aCount );

    /// One saved conversation, for the history list.
    struct CHAT_INFO
    {
        std::string id;    ///< the file name without .json
        std::string title; ///< the first thing the user said
        std::time_t when = 0;
    };

    /// Keep conversations as files in <aDataDir>/chats, one per chat.  The first call wins, so the
    /// editors sharing the session agree.  A conversation kept before there was a history becomes
    /// the chat "earlier"; the newest chat is the one in use.
    void UseChats( const std::filesystem::path& aDataDir );

    /// Start the MCP servers of <aDataDir>/mcp.json and the user's ~/.config/pcbuddy/mcp.json (the project's
    /// win a name clash) and register their tools.  The first call wins; the servers stop with the session.
    void UseMcp( const std::filesystem::path& aDataDir );

    /// <project>/PCBUDDY.md: rules the team pins for every chat (stackup, clearances, net classes).
    /// Empty when the project has none or UseChats() was not called.
    std::string ProjectRules() const;

    /// The user turned down some of the agent's work (rejected, undid, reverted).  The note rides along
    /// with the next message so the agent can find its mistake and save a lesson.
    void NoteFeedback( const std::string& aText )
    {
        std::lock_guard<std::mutex> lock( m_feedbackMutex );
        m_feedback += "- " + aText + "\n";
    }

    /// The notes since the last run started, as a block for the next message; "" when none.
    std::string Feedback() const
    {
        std::lock_guard<std::mutex> lock( m_feedbackMutex );
        return m_feedback.empty() ? std::string()
                                  : "\n\n[Feedback on your earlier work]\n" + m_feedback
                                            + "Work out what you got wrong; if it is a general mistake, save_lesson "
                                              "(and web_search when the right way is unclear).";
    }

    void ClearFeedback()
    {
        std::lock_guard<std::mutex> lock( m_feedbackMutex );
        m_feedback.clear();
    }

    /// Feedback() and ClearFeedback() in one step; the agent takes it during a run, with its next tool results.
    std::string TakeFeedback()
    {
        std::lock_guard<std::mutex> lock( m_feedbackMutex );
        std::string notes;
        notes.swap( m_feedback );
        return notes.empty() ? std::string() : "[Feedback on your work so far]\n" + notes;
    }

    /// "/name rest" becomes the text of <project>/.pcbuddy/prompts/name.md followed by "rest"; any other
    /// text, and a name with no file, comes back unchanged.
    std::string ExpandPrompt( const std::string& aText ) const;

    /// The file the current chat is saved to, for CreateAgent().
    std::filesystem::path ActiveChatFile() const { return m_chatFile; }

    /// Keep the provider's latest "used/window/compact_at" token report beside the current chat.
    void SaveUsage( const std::string& aUsage ) const;

    /// What the context ring shows for the current chat: the saved report, else an estimate from the
    /// saved messages marked with a trailing "/e"; empty for an empty chat.
    std::string Usage() const;

    /// Saved chats, newest first.  Empty ones are not listed.
    std::vector<CHAT_INFO> Chats() const;

    /// Start a new chat: the agent forgets the conversation, the old one stays in the list.  Not while
    /// a run is in progress.
    void NewChat();

    /// Make a saved chat the current one and return its messages (null when there is no such chat).
    /// Not while a run is in progress.
    nlohmann::json OpenChat( const std::string& aId );

    /// Delete a saved chat; deleting the current one starts a new chat.
    void DeleteChat( const std::string& aId );

    /// Every subscriber sees every agent event, on the agent's worker thread.  Returns a handle.
    int  Subscribe( AGENT_EVENT_SINK aSink );
    void Unsubscribe( int aHandle );

    /// The editor whose UI thread runs the tool calls of a domain.  Set when the editor opens, cleared when
    /// it closes.  A call for a domain with no editor fails with an error naming it.
    void SetDispatcher( TOOL_DOMAIN aDomain, UI_DISPATCHER* aDispatcher );
    void ClearDispatcher( UI_DISPATCHER* aDispatcher );

    /// Cancel or re-arm the calls waiting on every editor, so Stop reaches an editor the run did not start from.
    void CancelDispatchers();
    void ResetDispatchers();

    /// The editor that started the latest run; the others join it when they see the run begin.
    void  SetRunOwner( const void* aOwner ) { m_runOwner = aOwner; }
    const void* RunOwner() const { return m_runOwner; }

    /// The mode of the run in progress, so an editor opened mid-run can join it; empty between runs.
    std::optional<AGENT_MODE> ActiveRun() const
    {
        int mode = m_activeRun;
        return mode < 0 ? std::nullopt : std::optional<AGENT_MODE>( static_cast<AGENT_MODE>( mode ) );
    }

private:
    PCBUDDY_SESSION() = default;

    class FORWARDER;

    void publish( const nlohmann::json& aEvent );
    void makeAgent();

    /// The agent's summary of the chat's oldest messages, kept in a file beside the chat
    void saveSummary();
    void loadSummary();

    TOOL_REGISTRY                  m_tools;
    std::vector<std::unique_ptr<MCP_CLIENT>> m_mcp; ///< the agent, declared later, goes first
    bool                           m_mcpStarted = false;
    TOOL_APPROVAL                  m_approval;
    std::unique_ptr<FORWARDER>     m_forwarder;
    std::unique_ptr<LLM_BACKEND>   m_backend;
    std::unique_ptr<AGENT>         m_agent;
    std::filesystem::path          m_chatFile;
    std::string                    m_feedback; ///< NoteFeedback() lines since the last run started
    mutable std::mutex             m_feedbackMutex;
    std::filesystem::path          m_chatDir; ///< empty: one unnamed chat, not kept in a history
    std::string                    m_systemPrompt;
    std::mutex                     m_mutex;
    std::map<int, AGENT_EVENT_SINK> m_sinks;
    int                            m_nextHandle = 1;
    std::map<TOOL_DOMAIN, UI_DISPATCHER*> m_dispatchers;
    std::atomic<const void*>       m_runOwner{ nullptr };
    std::atomic<int>               m_activeRun{ -1 }; ///< AGENT_MODE of the run in progress, -1 when none
};

#endif
