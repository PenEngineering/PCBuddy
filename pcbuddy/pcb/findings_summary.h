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



#ifndef PCBUDDY_FINDINGS_SUMMARY_H
#define PCBUDDY_FINDINGS_SUMMARY_H

#include <pcbuddy/pcb/finding_store.h>
#include <pcbuddy/pcb/rule_engine.h>

#include <string>
#include <vector>

class BOARD;


/**
 * Text for the Manual-mode proposal list and the Auto run summary: for each changed item still on
 * the board, its open must-findings with the fix, then its acknowledged findings with the reason.
 * Items deleted since are skipped.  Empty when nothing is open or acknowledged.
 */
std::string SummarizeFindings( const std::vector<KIID>& aChangedItems, const FINDING_STORE& aStore, RULE_ENGINE& aEngine,
                               BOARD& aBoard );


/// The catalog rules the engine cannot measure, one line each: id, title, threshold.  For the system prompt.
std::string RoutingRulesPrompt();

#endif
