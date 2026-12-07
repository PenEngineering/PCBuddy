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

#ifndef PCBUDDY_OUTPUT_TOOLS_H
#define PCBUDDY_OUTPUT_TOOLS_H

#include <functional>
#include <string>

class BOARD;
class TOOL_REGISTRY;


/// What the manufacturing output tools need from the editor.
struct OUTPUT_SESSION
{
    BOARD*      board = nullptr;
    std::string outputDir; ///< overrides "<project dir>/fab"; for tests, empty in the editor

    /// True while a Manual review holds changes the user has not kept; exports refuse then.  Null: never.
    std::function<bool()> pending;
};


/**
 * Register the manufacturing output tools as TOOL_DOMAIN::PCB tools: export_gerbers, export_drill,
 * export_position_file, export_bom, export_step and export_fab_zip.  They do not edit the board
 * and write only into the "fab" folder of the project (the board must be saved), created if absent.
 * Writing files counts as an edit: Plan mode does not offer them.  Each result lists the files it
 * replaced under "overwritten".
 * aSession must outlive aTools.
 */
void RegisterOutputTools( TOOL_REGISTRY& aTools, OUTPUT_SESSION& aSession );

#endif
