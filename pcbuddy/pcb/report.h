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


#ifndef PCBUDDY_REPORT_H
#define PCBUDDY_REPORT_H

#include <pcbuddy/pcb/finding_store.h>
#include <pcbuddy/pcb/rule_engine.h>
#include <pcbuddy/pcb/track_builder.h>

#include <nlohmann/json.hpp>

#include <optional>
#include <map>
#include <set>
#include <string>
#include <utility>
#include <vector>

class BOARD;
class BOARD_CONNECTED_ITEM;


/// The AI acknowledges every finding of this rule among the items of the call.
struct ACK_REQUEST
{
    std::string rule;
    wxString    reason;
};


/**
 * The open connections of some nets.  edges are the ratsnest edges as sorted pairs of names: a pad
 * is "REF.PIN", a track or via end is its id.  links maps each pad to every pad it is connected to
 * through copper (itself included).
 */
struct RATSNEST_SNAPSHOT
{
    std::set<std::pair<wxString, wxString>> edges;
    std::map<wxString, std::set<wxString>>  links;
};

RATSNEST_SNAPSHOT SnapshotRatsnest( BOARD& aBoard, const std::set<int>& aNetCodes );

/**
 * The report every draw and edit returns.  With aBefore set the items were pushed: connects come
 * from the connectivity data and newly_connected are the pads that are now linked to a pad they were not linked to in aBefore.
 * Without it (a dry run) connects come from hit-testing the endpoints and newly_connected is empty.
 * Mm throughout.  An acknowledged finding stays in its list with an `acknowledged` reason.
 */
nlohmann::json BuildReport( BOARD& aBoard, const std::vector<BOARD_CONNECTED_ITEM*>& aItems,
                            const std::vector<ADJUSTMENT>& aAdjusted, RULE_ENGINE& aEngine, FINDING_STORE& aStore,
                            const std::vector<ACK_REQUEST>& aAcks, const std::optional<RATSNEST_SNAPSHOT>& aBefore );


/// "must", "should" or "nice".
std::string SeverityName( RULE_SEVERITY aSeverity );

/// The JSON of one finding, with `acknowledged` when aStore holds a reason for it.
nlohmann::json FindingToJson( const FINDING& aFinding, const FINDING_STORE& aStore );

/// A finding plus kind, actual_mm and required_mm.
nlohmann::json ViolationToJson( const VIOLATION& aViolation, const FINDING_STORE& aStore );

nlohmann::json UncheckedToJson( const UNCHECKED& aUnchecked );

#endif
