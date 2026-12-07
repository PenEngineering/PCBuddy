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


#ifndef PCBUDDY_RULE_ENGINE_H
#define PCBUDDY_RULE_ENGINE_H

#include <pcbuddy/pcb/finding_store.h>

#include <memory>
#include <string>
#include <vector>

class BOARD;
class BOARD_ITEM;
class NETINFO_ITEM;


/// One catalog rule.  Run reads the board and appends findings for aItems; what it cannot measure
/// goes to aUnchecked, never reported clean.
class RULE_CHECK
{
public:
    virtual ~RULE_CHECK() = default;

    virtual std::string RuleId() const = 0;

    virtual void Run( BOARD& aBoard, const std::vector<BOARD_ITEM*>& aItems, std::vector<FINDING>& aFindings,
                      std::vector<UNCHECKED>& aUnchecked ) = 0;
};


/**
 * A DRC hit as a finding: clearance, short, crossing and hole clearance are MFG-002 and MUST; min
 * width MFG-001, annular ring MFG-006, hole to hole MFG-008, edge MFG-009 and keepout RF-001 are
 * SHOULD.
 */
VIOLATION ViolationFromHit( const DRC_HIT& aHit );


class RULE_ENGINE
{
public:
    void Add( std::unique_ptr<RULE_CHECK> aCheck );

    /// CheckItems on aItems, then every check.  A rule finding with the id of a violation is dropped.
    EVALUATION Evaluate( BOARD& aBoard, const std::vector<BOARD_ITEM*>& aItems );

    /// Evaluate every track, arc and via on the board, or of aNet when set.
    EVALUATION ReviewAll( BOARD& aBoard, const NETINFO_ITEM* aNet );

    std::vector<std::string> RuleIds() const;

private:
    std::vector<std::unique_ptr<RULE_CHECK>> m_checks;
};

#endif
