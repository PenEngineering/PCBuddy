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


#ifndef TRACE_SCH_STRUCTURE_TOOLS_H
#define TRACE_SCH_STRUCTURE_TOOLS_H

#include <wx/string.h>

#include <math/vector2d.h>
#include <nlohmann/json.hpp>

#include <trace/sch/sch_tools.h>

#include <vector>

class SCH_LABEL_BASE;
class SCH_PIN;
class SCH_SHEET_PATH;
class TOOL_REGISTRY;


/**
 * The unit direction pointing out of the symbol at aPin's connection end ((-1,0) for a pin on the left
 * side of an unrotated symbol).  Zero for a zero-length pin such as a power symbol's.
 */
VECTOR2I TracePinOutward( const SCH_PIN& aPin );


/// Turn aLabel, placed on aPin, so its text runs away from the symbol instead of into its body.
void TraceOrientLabel( SCH_LABEL_BASE& aLabel, const SCH_PIN& aPin );


/**
 * Wires through aPoints in order on aScreen, then a junction wherever they tee into existing wiring.  Every
 * item goes through aSession (recorded in Manual mode).  Returns the wire ids.
 */
nlohmann::json TraceAddWires( SCH_EDIT_SESSION& aSession, SCH_SCREEN* aScreen, const std::vector<VECTOR2I>& aPoints );


/**
 * A sheet of the hierarchy named the way list_sheets reports it: its path ("/", "/Power/") or its sheet
 * name.  An empty aSheet is the root sheet.  Throws TOOL_ERROR when no sheet matches.
 */
SCH_SHEET_PATH TraceFindSheet( SCHEMATIC& aSchematic, const wxString& aSheet );


/**
 * Register the schematic structure tools as TOOL_DOMAIN::SCH tools: list_sheets, add_sheet, add_sheet_pin,
 * add_wire and connect_pins.  Every edit goes through aSession (recorded in Manual mode) and marks the
 * connectivity dirty.  aSession must outlive aTools.
 */
void RegisterSchStructureTools( TOOL_REGISTRY& aTools, SCH_EDIT_SESSION& aSession );

#endif
