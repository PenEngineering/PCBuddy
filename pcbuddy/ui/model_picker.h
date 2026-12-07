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

#ifndef PCBUDDY_MODEL_PICKER_H
#define PCBUDDY_MODEL_PICKER_H

#include <pcbuddy/llm/llm_client.h>

#include <wx/choice.h>

#include <filesystem>
#include <functional>
#include <memory>
#include <string>


/// <user config>/pcbuddy/providers.json: the providers and the picked model.
std::filesystem::path PCBuddyProvidersFile();

/// A backend for the picked provider and model.  Null, with the reason in \a aWhy, when it has no key.
std::unique_ptr<LLM_BACKEND> PCBuddyMakeBackend( wxString& aWhy );


/// The tokens a request may carry before the chat is summarized, from the settings; 0: never on its own.
long PCBuddyAutoCompact();

/// Saves \a aTokens as the point the chat is summarized at; 0: never on its own.
void PCBuddySetAutoCompact( long aTokens );

/// The picked model as "Provider: model", for the chat's model button.
wxString PCBuddyModelLabel();

/// Pop up the list of models (and Manage Models...) at the pointer; picking one saves it.
void PCBuddyShowModelMenu( wxWindow* aParent );


/**
 * The model drop-down under the chat input: every model of every provider, grouped by provider name,
 * and "Manage Models..." which opens the provider list.  Picking a model saves it; the next run
 * uses it (see PCBuddyMakeBackend).
 */
class MODEL_PICKER : public wxChoice
{
public:
    explicit MODEL_PICKER( wxWindow* aParent );

    /// Fill from providers.json.
    void Reload();

private:
    void onChoice( wxCommandEvent& aEvent );

    int m_selection = 0; ///< the entry to go back to when "Manage Models..." is dismissed
};

#endif
