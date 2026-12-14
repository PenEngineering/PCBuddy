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

#ifndef PCBUDDY_CHAT_VIEW_H
#define PCBUDDY_CHAT_VIEW_H

#include <pcbuddy/agent/agent.h>
#include <pcbuddy/core/pcbuddy_session.h>

#include <wx/panel.h>
#include <wx/timer.h>

#include <functional>
#include <string>
#include <utility>
#include <vector>

class wxWebView;


/**
 * The conversation in the PCBuddy panel, drawn in the style of VS Code Copilot Chat in a web view: the
 * user's messages in a tinted block, the agent's reply as plain text, and each run of tool calls
 * folded into one "N steps" row that opens on click.  Colours follow the system theme.
 */
/// Warn what YOLO mode allows; true only when the user types "I allow YOLO mode".
bool PCBuddyAllowYolo( wxWindow* aParent );


class PCBUDDY_CHAT_VIEW : public wxPanel
{
public:
    enum KIND
    {
        USER,  ///< what the person typed
        TEXT,  ///< a piece of the agent's reply; pieces join into one message
        TOOL,  ///< a tool the agent called
        ERR,   ///< an error from the run
        NOTE,  ///< a status line from PCBuddy itself
        END,   ///< the agent finished a reply; the next TEXT starts a new message
        ASK,   ///< the agent waits for Allow once or Skip before a tool; the text describes the call
        USAGE, ///< tokens now in the conversation, as decimal text, for the context ring
        LIVE,  ///< what the agent is doing right now, for the status line: its latest thought or tool
        FAIL   ///< the latest TOOL failed; the text is unused
    };

    explicit PCBUDDY_CHAT_VIEW( wxWindow* aParent );

    /// Adds a bubble; a USER bubble shows a small thumbnail of each of \a aImages.
    void Add( KIND aKind, const wxString& aText, const std::vector<AGENT_IMAGE>& aImages = {} );

    void Clear();

    /// A tool_call event as the status line shows it: the tool and its first text argument, e.g. "route_net GND".
    static wxString ToolStatus( const nlohmann::json& aCall );

    /// Called with the action name and argument when the person uses the page's composer or review bar
    /// ("send", "stop", "accept", "reject", "revert", "new", "mode", "model").
    void SetHandler( std::function<void( const wxString&, const wxString& )> aHandler ) { m_handler = aHandler; }

    /// Update the page's buttons: run and review state, the (id, description) list of changes under review, mode (0 Plan, 1 Manual, 2 Auto), model label
    /// and the messages waiting to run, shown above the prompt box.
    void SetState( bool aRunning, bool aReview, const std::vector<std::pair<std::string, std::string>>& aChanges, bool aAuto,
                   int aMode, const wxString& aModel, bool aCanRestore, const std::vector<wxString>& aQueue );

    /// Show the simulation bar above the prompt: {"title", "times": seconds of each warm-up frame}; null hides it.
    void SetSim( const nlohmann::json& aSim );

    /// The run was rewound: remove the last message and everything after it and put its text back in the prompt box.
    void Rewind();

    /// Show the context ring for \a aSession's current chat, with the window and auto-compress point as
    /// they are now.  Nothing is shown for an empty chat.
    void ShowUsage( PCBUDDY_SESSION& aSession );

    /// Replace the page's conversation with a saved one.
    void ShowTranscript( const nlohmann::json& aMessages );

    /// Handle the page's history actions ("history", "open", "delete", "new", "compact", "export") against \a aSession.
    /// Returns true when \a aAction was one of them.  Nothing changes while \a aRunning.
    bool HandleHistory( const wxString& aAction, const wxString& aArg, PCBUDDY_SESSION& aSession, bool aRunning );

    /// Show what \a aProvider returns above the prompt box ("Selected: ..."), kept up to date while the
    /// panel lives; an empty string hides it.
    void SetSelectionProvider( std::function<wxString()> aProvider );

    /// Supply what the person can @-mention in the prompt box, as a JSON array of {"t": token after the "@",
    /// "d": short description}; called each time an "@" is typed.
    void SetMentionProvider( std::function<nlohmann::json()> aProvider ) { m_mentions = std::move( aProvider ); }

    /// Put text back in the page's prompt box, e.g. when a send could not start.
    void SetInput( const wxString& aText );

    /// The pictures that came with the last "send", which the page uploaded in pieces beforehand.
    /// Empties the store, so call it once per send.
    std::vector<AGENT_IMAGE> TakeImages() { return std::move( m_images ); }

    ~PCBUDDY_CHAT_VIEW() override;

    /// The page's HTML, which the page's URI scheme serves on GTK.
    const std::string& Page() const { return m_page; }

    /// The scripts queued since the page last asked, as a JSON array of strings; empties the queue.
    std::string TakeQueued();

private:
    /// Run \a aScript in the page, or hold it until the page has loaded
    void run( const wxString& aScript );

    wxWebView*            m_web = nullptr;
    bool                  m_loaded = false;
    std::function<wxString()> m_selection; ///< what is selected in the editor, in a few words
    std::function<nlohmann::json()> m_mentions; ///< what can be @-mentioned
    wxString              m_shownSelection;
    wxTimer               m_selectionTimer;
    std::vector<wxString> m_pending;
    std::string           m_page;   ///< the page's HTML, served by the URI scheme on GTK
    int                   m_id = 0; ///< this view's host in pcbuddychat://<id>/
    std::vector<AGENT_IMAGE> m_images; ///< pictures received for the next send
    std::function<void( const wxString&, const wxString& )> m_handler;
};

#endif
