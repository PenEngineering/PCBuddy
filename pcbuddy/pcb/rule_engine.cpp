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


#include <pcbuddy/pcb/rule_engine.h>

#include <board.h>
#include <netinfo.h>
#include <pcb_track.h>

#include <set>


namespace
{

std::string mmText( int aIU )
{
    return wxString::Format( wxS( "%.3f mm" ), pcbIUScale.IUTomm( aIU ) ).ToStdString();
}

} // namespace


VIOLATION ViolationFromHit( const DRC_HIT& aHit )
{
    VIOLATION v;
    v.hit = aHit;

    FINDING& f = v.finding;
    std::string kind = aHit.kind.ToStdString();

    if( kind == "clearance" || kind == "short" || kind == "crossing" || kind == "hole_clearance" )
    {
        f.rule = "MFG-002";
        f.severity = RULE_SEVERITY::MUST;
    }
    else
    {
        f.severity = RULE_SEVERITY::SHOULD;

        if( kind == "min_width" )
            f.rule = "MFG-001";
        else if( kind == "annular" )
            f.rule = "MFG-006";
        else if( kind == "hole_to_hole" )
            f.rule = "MFG-008";
        else if( kind == "edge" )
            f.rule = "MFG-009";
        else
            f.rule = "RF-001"; // keepout
    }

    f.at = aHit.at;
    f.items = aHit.items;
    f.id = FindingId( f.rule, f.items );
    f.measured = kind + " " + mmText( aHit.actual );
    f.wanted = ">= " + mmText( aHit.required );

    if( kind == "short" || kind == "crossing" )
        f.suggestedFix = "re-route so the two nets do not touch or cross, or move the item to another layer";
    else if( kind == "min_width" )
        f.suggestedFix = "widen the track to at least " + mmText( aHit.required );
    else if( kind == "annular" )
        f.suggestedFix = "enlarge the via pad or reduce its drill";
    else if( kind == "edge" )
        f.suggestedFix = "move the item away from the board edge";
    else
        f.suggestedFix = "move the item away or re-route to gain " + mmText( aHit.required - aHit.actual );

    return v;
}


void RULE_ENGINE::Add( std::unique_ptr<RULE_CHECK> aCheck )
{
    m_checks.push_back( std::move( aCheck ) );
}


EVALUATION RULE_ENGINE::Evaluate( BOARD& aBoard, const std::vector<BOARD_ITEM*>& aItems )
{
    EVALUATION eval;

    for( const DRC_HIT& hit : CheckItems( aBoard, aItems, eval.unchecked ) )
        eval.violations.push_back( ViolationFromHit( hit ) );

    std::set<std::string> violationIds;

    for( const VIOLATION& v : eval.violations )
        violationIds.insert( v.finding.id );

    for( auto& check : m_checks )
    {
        std::vector<FINDING> found;
        check->Run( aBoard, aItems, found, eval.unchecked );

        for( FINDING& f : found )
        {
            if( f.id.empty() )
                f.id = FindingId( f.rule, f.items );

            if( !violationIds.count( f.id ) )
                eval.ruleFindings.push_back( std::move( f ) );
        }
    }

    return eval;
}


EVALUATION RULE_ENGINE::ReviewAll( BOARD& aBoard, const NETINFO_ITEM* aNet )
{
    std::vector<BOARD_ITEM*> items;

    for( PCB_TRACK* t : aBoard.Tracks() )
    {
        if( !aNet || t->GetNetCode() == aNet->GetNetCode() )
            items.push_back( t );
    }

    return Evaluate( aBoard, items );
}


std::vector<std::string> RULE_ENGINE::RuleIds() const
{
    std::vector<std::string> ids;

    for( const auto& check : m_checks )
        ids.push_back( check->RuleId() );

    return ids;
}
