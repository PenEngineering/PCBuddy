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


#ifndef PCBUDDY_SCH_PANEL_H
#define PCBUDDY_SCH_PANEL_H

#include <wx/panel.h>

#include <pcbuddy/agent/agent.h>

#include <deque>
#include <memory>
#include <utility>
#include <vector>

class SCH_EDIT_FRAME;
class PCBUDDY_CHAT_VIEW;
class SCH_PCBUDDY_HOST;


/**
 * The PCBuddy chat docked in the schematic editor.  It shows the same per-project conversation as
 * the PCB editor's panel; the tools it offers the agent are the schematic ones.
 */
class SCH_PCBUDDY_PANEL : public wxPanel
{
public:
    explicit SCH_PCBUDDY_PANEL( SCH_EDIT_FRAME* aFrame );
    ~SCH_PCBUDDY_PANEL() override;

    /// Stop a running agent and drop an unreviewed proposal (editor closing or schematic replaced).
    void Shutdown();

    /// Bind to the frame's current schematic; the counterpart of Shutdown().
    void Attach();

    bool HasHost() const { return m_host != nullptr; }

private:
    void onAction( const wxString& aAction, const wxString& aArg );
    void onSend( const wxString& aText );
    void append( const wxString& aText );
    void updateButtons();
    bool start( const wxString& aText, const std::vector<AGENT_IMAGE>& aImages = {} );
    void startQueued();
    std::vector<wxString> queued() const; ///< the waiting messages' texts, for the page

    SCH_EDIT_FRAME*                 m_frame;
    std::unique_ptr<SCH_PCBUDDY_HOST> m_host;
    PCBUDDY_CHAT_VIEW*                m_log;
    int                             m_mode = 1;  ///< 0 Plan, 1 Manual, 2 Auto
    std::deque<std::pair<wxString, std::vector<AGENT_IMAGE>>> m_queue;
};

#endif
