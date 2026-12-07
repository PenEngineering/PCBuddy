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


#ifndef PCBUDDY_RULES_TABLE_H
#define PCBUDDY_RULES_TABLE_H

#include <map>
#include <optional>
#include <string>
#include <vector>


enum class RULE_SEVERITY
{
    MUST,
    SHOULD,
    NICE
};


/// STRAT-001 roles.  "Fast" is not a role: see IsFast().
enum class NET_ROLE
{
    POWER,
    GROUND,
    RF,
    USB,
    CLOCK,
    SDIO,
    QSPI,
    UART,
    ANALOG,
    PROTECTED_IO,
    GENERAL
};


/// A number from the catalog.  unverified: single-source, derived or an engine parameter (catalog (d)).
struct THRESHOLD
{
    double value;
    bool   unverified;
};


/**
 * One rule of the first engine set.  `severity` is the level for roles not named in
 * `severityByRole`, so a rule with no role split uses it for every net.
 */
struct RULE_ENTRY
{
    std::string                  id;
    std::string                  title;
    RULE_SEVERITY                     severity;
    std::map<NET_ROLE, RULE_SEVERITY> severityByRole;
    std::map<std::string, THRESHOLD> thresholds;    ///< Keys carry their unit: _mm, _deg, _factor
};


/// The 22 first-set rules, or nullptr for any other id.
const RULE_ENTRY* FindRule( const std::string& aId );

const std::vector<RULE_ENTRY>& FirstEngineSet();

/// Severity of aRule for a net of aRole; aRole nullopt gives the rule's own level.
RULE_SEVERITY SeverityFor( const RULE_ENTRY& aRule, std::optional<NET_ROLE> aRole );

/// Catalog (a): fast = CLOCK, USB, RF, SDIO, QSPI.
bool IsFast( NET_ROLE aRole );

#endif
