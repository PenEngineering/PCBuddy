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



#ifndef PCBUDDY_SCH_TOOLS_H
#define PCBUDDY_SCH_TOOLS_H

#include <functional>
#include <string>

class LIB_ID;
class LIB_SYMBOL;
class PROPOSAL;
class SCHEMATIC;
class SCH_ITEM;
class SCH_SCREEN;
class TOOL_REGISTRY;


/// What the schematic tools need from the editor.
struct SCH_EDIT_SESSION
{
    SCHEMATIC* schematic = nullptr;

    /// Optional: load a symbol from the project's libraries when the schematic does not already carry it.
    std::function<const LIB_SYMBOL*( const LIB_ID& )> loadLibSymbol;

    /// Optional: put a new item on a screen (the editor routes this through a commit).  Unset appends directly.
    std::function<void( SCH_ITEM*, SCH_SCREEN* )> addItem;

    /// Manual mode only (null otherwise): the edit tools Record every change here before making it.
    PROPOSAL* proposal = nullptr;

    /// Optional: run aApply, which changes an item already on aScreen (the editor tracks the change for undo).
    /// Unset runs aApply directly.
    std::function<void( SCH_ITEM*, SCH_SCREEN*, const std::function<void()>& )> modifyItem;

    /// Optional: take an item off its screen (the editor tracks it for undo).  Unset removes it from the screen.
    std::function<void( SCH_ITEM*, SCH_SCREEN* )> removeItem;

    /// Optional: open the PCB editor on the Update PCB from Schematic dialog, which is where the user confirms.
    std::function<std::string()> updatePcb; ///< returns the update report, or "" when a dialog was opened

    /// Set by every edit; the next read rebuilds the connection graph so pin nets are current.
    bool dirty = false;
};


/**
 * Register the schematic tools as TOOL_DOMAIN::SCH tools: get_schematic_summary, list_symbols,
 * get_symbol, add_symbol, add_label, connect, run_erc and check_layout.  Symbols are named by reference.  aSession must outlive aTools.
 */
void RegisterSchTools( TOOL_REGISTRY& aTools, SCH_EDIT_SESSION& aSession );

#endif
