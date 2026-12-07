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

#include <pcbuddy/pcb/review_tools.h>

#include <board.h>
#include <footprint.h>
#include <pad.h>
#include <pcb_track.h>

#include <pcbuddy/agent/tool_registry.h>
#include <pcbuddy/pcb/report.h>
#include <pcbuddy/pcb/rules_table.h>

#include <map>
#include <set>

using json = nlohmann::json;


namespace
{

constexpr size_t GROUP_CAP = 50;


json reviewDesign( ROUTING_SESSION& aS, const json& aArgs )
{
    BOARD&        b = *aS.board;
    std::set<int> nets;

    for( const json& n : aArgs.value( "nets", json::array() ) )
    {
        NETINFO_ITEM* net = b.FindNet( wxString::FromUTF8( n.get<std::string>() ) );

        if( !net )
            throw TOOL_ERROR( "no net " + n.get<std::string>() );

        nets.insert( net->GetNetCode() );
    }

    std::set<std::string> rules;

    for( const json& r : aArgs.value( "rules", json::array() ) )
        rules.insert( r.get<std::string>() );

    for( const std::string& r : rules )
    {
        if( !FindRule( r ) )
            throw TOOL_ERROR( "no coded rule " + r + "; see get_routing_rules" );
    }

    // Tracks, vias and pads: the footprint rules find their caps, crystals and antennas through pad nets
    std::vector<BOARD_ITEM*> items;
    auto                     wanted = [&]( const BOARD_CONNECTED_ITEM* aItem )
    {
        return nets.empty() || nets.count( aItem->GetNetCode() );
    };

    for( PCB_TRACK* t : b.Tracks() )
    {
        if( wanted( t ) )
            items.push_back( t );
    }

    for( FOOTPRINT* fp : b.Footprints() )
    {
        for( PAD* pad : fp->Pads() )
        {
            if( wanted( pad ) )
                items.push_back( pad );
        }
    }

    EVALUATION eval = aS.engine.Evaluate( b, items );

    json                          groups = { { "must", json::array() }, { "should", json::array() }, { "nice", json::array() } };
    json                          acknowledged = json::array();
    std::map<std::string, size_t> counts;

    auto place = [&]( const std::string& aRule, json aEntry )
    {
        if( !rules.empty() && !rules.count( aRule ) )
            return;

        if( const RULE_ENTRY* entry = FindRule( aRule ) )
            aEntry["guideline"] = entry->title;

        if( aEntry.contains( "acknowledged" ) )
        {
            acknowledged.push_back( aEntry );
            return;
        }

        std::string sev = aEntry["severity"];

        if( counts[sev]++ < GROUP_CAP )
            groups[sev].push_back( aEntry );
    };

    for( const VIOLATION& v : eval.violations )
        place( v.finding.rule, ViolationToJson( v, aS.findings ) );

    for( const FINDING& f : eval.ruleFindings )
        place( f.rule, FindingToJson( f, aS.findings ) );

    std::map<std::string, int> unchecked;

    for( const UNCHECKED& u : eval.unchecked )
    {
        if( rules.empty() || rules.count( u.rule ) )
            unchecked[u.rule]++;
    }

    return json{ { "findings", groups },
                 { "counts", counts },
                 { "acknowledged", acknowledged },
                 { "unchecked_by_rule", unchecked },
                 { "items_reviewed", items.size() } };
}

} // namespace


void RegisterReviewTools( TOOL_REGISTRY& aTools, ROUTING_SESSION& aS )
{
    PCBUDDY_TOOL tool;

    tool.name = "review_design";
    tool.description =
            "Run every coded rule over the whole board (tracks, vias and pads), or over the given nets, optionally only "
            "the given rule ids. Findings are grouped by severity (must, should, nice; at most 50 each, counts has the "
            "totals) with rule id, guideline title, item ids, location, measured, wanted and a suggested fix. "
            "Acknowledged findings are listed apart; unchecked_by_rule counts what the engine could not measure.";
    tool.inputSchema = json::parse( R"({"type":"object","properties":{
            "nets":{"type":"array","items":{"type":"string"}},
            "rules":{"type":"array","items":{"type":"string"},"description":"Rule ids such as PWR-020"}}})" );
    tool.domain = TOOL_DOMAIN::PCB;
    tool.run = [&aS]( const json& aArgs )
    {
        try
        {
            return reviewDesign( aS, aArgs );
        }
        catch( const json::exception& e )
        {
            throw TOOL_ERROR( std::string( "review_design: bad arguments: " ) + e.what() );
        }
    };

    aTools.Register( std::move( tool ) );
}
