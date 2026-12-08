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


#ifndef PCBUDDY_SCH_STRUCTURE_TOOLS_H
#define PCBUDDY_SCH_STRUCTURE_TOOLS_H

#include <wx/string.h>

#include <math/box2.h>
#include <math/vector2d.h>
#include <nlohmann/json.hpp>

#include <pcbuddy/sch/sch_tools.h>

#include <optional>
#include <vector>

class SCH_ITEM;
class SCH_LABEL_BASE;
class SCH_PIN;
class SCH_SCREEN;
class SCH_SYMBOL;
class SCH_SHEET_PATH;
class TOOL_REGISTRY;


/**
 * When aName is a symbol of the power library (GND, +3V3 ...) put that symbol on aPin and return what
 * add_power_symbol returns; a net label must not stand in for it.  Empty otherwise, with nothing placed.
 */
std::optional<nlohmann::json> PCBuddyPowerAtPin( SCH_EDIT_SESSION& aSession, const wxString& aName, SCH_PIN& aPin,
                                                 const SCH_SHEET_PATH& aSheet );


/**
 * The unit direction pointing out of the symbol at aPin's connection end ((-1,0) for a pin on the left
 * side of an unrotated symbol).  Zero for a zero-length pin such as a power symbol's.
 */
VECTOR2I PCBuddyPinOutward( const SCH_PIN& aPin );


/// Turn aLabel, placed on aPin, so its text runs away from the symbol instead of into its body.
void PCBuddyOrientLabel( SCH_LABEL_BASE& aLabel, const SCH_PIN& aPin );


/**
 * Wires through aPoints in order on aScreen, then a junction wherever they tee into existing wiring.  Every
 * item goes through aSession (recorded in Manual mode).  Returns the wire ids.
 */
nlohmann::json PCBuddyAddWires( SCH_EDIT_SESSION& aSession, SCH_SCREEN* aScreen, const std::vector<VECTOR2I>& aPoints );


/**
 * True when wires through aPath (or, for a single point, a pin put there) would join a pin, label or wire
 * on aScreen other than aSkip.  What is already wired to the points of aOwn is meant to join.
 */
bool PCBuddyWouldJoin( SCH_SCREEN* aScreen, const std::vector<VECTOR2I>& aPath, std::vector<VECTOR2I> aOwn,
                       const SCH_ITEM* aSkip = nullptr );


/**
 * True when a label or power symbol called aName already sits on aAt or on wiring from it, as on the pins a
 * connector stacks on one point.  With aGlobalOnly, local and hierarchical labels do not count.
 */
bool PCBuddyPinNamed( SCH_SCREEN* aScreen, const VECTOR2I& aAt, const wxString& aName, bool aGlobalOnly );


/**
 * The L-shaped path from aFrom to aTo, horizontal first when that joins nothing else.  Throws TOOL_ERROR
 * when both ways round would.
 */
std::vector<VECTOR2I> PCBuddyElbow( SCH_SCREEN* aScreen, const VECTOR2I& aFrom, const VECTOR2I& aTo );


/**
 * True when aBox (less 0.1 mm, so touching is fine) clears every symbol body and pin, visible symbol
 * field and label on aScreen, other than aSkip and its own fields.
 */
bool PCBuddyAreaFree( SCH_SCREEN* aScreen, const BOX2I& aBox, const SCH_ITEM* aSkip );


/**
 * Settle a placed or moved symbol so it reads: when aMayMove and its body and pins, with 100 mil to
 * spare, run into anything on aScreen, move it to the nearest free spot on a 100 mil grid (up to 3 inch
 * away); then autoplace its fields clear of the wiring around it.  A part with a pin on a pin, wire or
 * label moves off it, since placing never connects; a power symbol there was put to connect, so it stays.
 * Returns true when it moved.
 */
bool PCBuddySettleSymbol( SCH_SYMBOL& aSymbol, SCH_SCREEN* aScreen, bool aMayMove );


/**
 * Position aLabel for aPin where it reads clear of the symbols, fields and labels on aScreen: on the pin,
 * or failing that at the end of a 100 to 1200 mil stub straight out from it.  Returns the stub's points
 * (empty when the label sits on the pin); the caller adds the wire.
 */
std::vector<VECTOR2I> PCBuddyLabelStub( SCH_LABEL_BASE& aLabel, const SCH_PIN& aPin, SCH_SCREEN* aScreen );


/**
 * A sheet of the hierarchy named the way list_sheets reports it: its path ("/", "/Power/") or its sheet
 * name.  An empty aSheet is the root sheet.  Throws TOOL_ERROR when no sheet matches.
 */
SCH_SHEET_PATH PCBuddyFindSheet( SCHEMATIC& aSchematic, const wxString& aSheet );


/**
 * Register the schematic structure tools as TOOL_DOMAIN::SCH tools: list_sheets, add_sheet, add_sheet_pin,
 * add_wire and connect_pins.  Every edit goes through aSession (recorded in Manual mode) and marks the
 * connectivity dirty.  aSession must outlive aTools.
 */
void RegisterSchStructureTools( TOOL_REGISTRY& aTools, SCH_EDIT_SESSION& aSession );

#endif
