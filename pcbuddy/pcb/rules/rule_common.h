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


#ifndef PCBUDDY_RULES_RULE_COMMON_H
#define PCBUDDY_RULES_RULE_COMMON_H

#include <pcbuddy/pcb/net_roles.h>
#include <pcbuddy/pcb/rule_engine.h>
#include <pcbuddy/pcb/rules_table.h>

#include <functional>
#include <optional>
#include <string>
#include <vector>

#include <wx/string.h>


/// A catalog rule written as one function.
class FUNC_CHECK : public RULE_CHECK
{
public:
    using RUN = std::function<void( BOARD&, const std::vector<BOARD_ITEM*>&, std::vector<FINDING>&,
                                    std::vector<UNCHECKED>& )>;

    FUNC_CHECK( std::string aId, RUN aRun ) : m_id( std::move( aId ) ), m_run( std::move( aRun ) ) {}

    std::string RuleId() const override { return m_id; }

    void Run( BOARD& aBoard, const std::vector<BOARD_ITEM*>& aItems, std::vector<FINDING>& aFindings,
              std::vector<UNCHECKED>& aUnchecked ) override
    {
        m_run( aBoard, aItems, aFindings, aUnchecked );
    }

private:
    std::string m_id;
    RUN         m_run;
};


/// "0.380 mm"
std::string MmText( int aIU );

/// The table's threshold, as board units.
int ThresholdIU( const std::string& aRule, const std::string& aKey );

/// True when the table marks the threshold unverified.
bool ThresholdUnverified( const std::string& aRule, const std::string& aKey );

/**
 * A finding at the catalog severity for aRole.  Pass aSeverity to override it (a margin that is
 * softer than the rule's headline level).
 */
FINDING MakeFinding( const std::string& aRule, std::optional<NET_ROLE> aRole, std::vector<KIID> aItems,
                     const VECTOR2I& aAt, std::string aMeasured, std::string aWanted, std::string aFix,
                     bool aUnverified, std::optional<RULE_SEVERITY> aSeverity = std::nullopt );

/// The rule needs a net role and the net has none.
void AddRoleUnknown( std::vector<UNCHECKED>& aUnchecked, const std::string& aRule, const KIID& aItem );

void RegisterGeometryRules( RULE_ENGINE& aEngine );
void RegisterFootprintRules( RULE_ENGINE& aEngine );
void RegisterPlaneRules( RULE_ENGINE& aEngine );

#endif
