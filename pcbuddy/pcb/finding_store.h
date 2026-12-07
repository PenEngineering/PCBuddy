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


#ifndef PCBUDDY_FINDING_STORE_H
#define PCBUDDY_FINDING_STORE_H

#include <pcbuddy/pcb/clearance_check.h>
#include <pcbuddy/pcb/rules_table.h>

#include <kiid.h>
#include <math/vector2d.h>
#include <wx/string.h>

#include <map>
#include <string>
#include <vector>

class BOARD;
class BOARD_ITEM;


/// One thing the engine wants the AI to look at.
struct FINDING
{
    std::string       id;   ///< FindingId( rule, items )
    std::string       rule; ///< catalog rule id
    RULE_SEVERITY     severity = RULE_SEVERITY::SHOULD;
    VECTOR2I          at;
    std::vector<KIID> items;
    std::string       measured;
    std::string       wanted;
    std::string       suggestedFix;
    bool              unverified = false; ///< built on a threshold the catalog does not verify
};


/// A measured DRC-style violation: the finding plus the hit it came from.
struct VIOLATION
{
    FINDING  finding;
    DRC_HIT  hit;
};


struct EVALUATION
{
    std::vector<VIOLATION> violations;
    std::vector<FINDING>   ruleFindings;
    std::vector<UNCHECKED> unchecked;
};


/// Rule id plus the item ids in sorted order, so the same problem has the same id every turn.
std::string FindingId( const std::string& aRule, std::vector<KIID> aItems );

/**
 * True when any zone has no fill or needs a refill, or a filled zone of another net overlaps one of
 * aItems (the fill predates the item).  Rules that read fills then go to unchecked.
 */
bool FillsStale( const BOARD& aBoard, const std::vector<BOARD_ITEM*>& aItems );


/// Acknowledgements the AI made, kept per board by the agent and keyed by finding id.
class FINDING_STORE
{
public:
    void Acknowledge( const std::string& aId, const wxString& aReason, const std::vector<KIID>& aItems );

    /// Drops every acknowledgement that names one of aItems; a tool edited them.
    void ForgetItems( const std::vector<KIID>& aItems );

    /// nullptr means the finding is open.
    const wxString* AckReason( const std::string& aId ) const;

private:
    struct ACK
    {
        wxString          reason;
        std::vector<KIID> items;
    };

    std::map<std::string, ACK> m_acks;
};

#endif
