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

#ifndef PCBUDDY_PANEL_H
#define PCBUDDY_PANEL_H

#include <wx/panel.h>

#include <pcbuddy/agent/agent.h>

#include <deque>
#include <memory>
#include <thread>
#include <utility>
#include <vector>

class PCB_EDIT_FRAME;
class PCBUDDY_CHAT_VIEW;
class PCBUDDY_HOST;
class wxTimer;


/**
 * The docked PCBuddy chat.  The page inside draws the transcript, the prompt box with its Plan / Manual /
 * Auto and model pickers, Send / Stop, and the Keep all / Undo all bar that shows while a Manual run
 * waits for review; this class carries out what the page asks for.
 */
class PCBUDDY_PANEL : public wxPanel
{
public:
    explicit PCBUDDY_PANEL( PCB_EDIT_FRAME* aFrame );
    ~PCBUDDY_PANEL() override;

    /// Stop a running agent and drop an unreviewed proposal (editor closing).
    void Shutdown();

    /// Bind to the frame's current board; the counterpart of Shutdown() once a replacement board is set.
    void Attach();

    bool ReviewActive() const;
    bool HasHost() const { return m_host != nullptr; }

    /// Accept (true) or reject (false) the pending proposal.
    void Resolve( bool aAccept );

private:
    void onAction( const wxString& aAction, const wxString& aArg );
    void onSend( const wxString& aText );
    void onStop();
    void onRevert();
    bool undoRun();
    void restore();
    void append( const wxString& aText );
    void updateButtons();
    bool start( const wxString& aText, const std::vector<AGENT_IMAGE>& aImages = {} );
    void startQueued();
    void wakeOnRf();  ///< hands the agent a finished RF run as its next message
    std::vector<wxString> queued() const; ///< the waiting messages' texts, for the page

    PCB_EDIT_FRAME*             m_frame;
    std::unique_ptr<PCBUDDY_HOST> m_host;
    std::unique_ptr<wxTimer>      m_rfWatch;
    PCBUDDY_CHAT_VIEW*            m_log;
    int                         m_mode = 1;  ///< 0 Plan, 1 Manual, 2 Auto
    std::deque<std::pair<wxString, std::vector<AGENT_IMAGE>>> m_queue;  ///< messages sent during a run, started one by one after it
};

#endif
