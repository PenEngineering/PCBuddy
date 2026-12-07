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


#include <pcbuddy/pcb/report.h>

#include <board.h>
#include <connectivity/connectivity_algo.h>
#include <connectivity/connectivity_data.h>
#include <footprint.h>
#include <pad.h>
#include <pcb_track.h>
#include <ratsnest/ratsnest_data.h>

#include <algorithm>


namespace
{

double mmOf( int aIU )
{
    return pcbIUScale.IUTomm( aIU );
}


nlohmann::json pointJson( const VECTOR2I& aAt )
{
    return { { "x_mm", mmOf( aAt.x ) }, { "y_mm", mmOf( aAt.y ) } };
}


nlohmann::json idsJson( const std::vector<KIID>& aItems )
{
    nlohmann::json out = nlohmann::json::array();

    for( const KIID& id : aItems )
        out.push_back( id.AsStdString() );

    return out;
}


wxString padName( const PAD& aPad )
{
    return aPad.GetParentFootprint()->GetReference() + wxS( "." ) + aPad.GetNumber();
}


std::vector<wxString> padNames( const std::set<const PAD*>& aPads )
{
    std::set<wxString> names;

    for( const PAD* pad : aPads )
        names.insert( padName( *pad ) );

    return { names.begin(), names.end() };
}


/// Pads the item's endpoints touch: from the connectivity data when the item is on the board,
/// else by hit-testing same-net pads.
std::set<const PAD*> touchedPads( BOARD& aBoard, BOARD_CONNECTED_ITEM* aItem, bool aOnBoard )
{
    std::set<const PAD*> pads;

    if( aOnBoard )
    {
        for( BOARD_CONNECTED_ITEM* other : aBoard.GetConnectivity()->GetConnectedItems( aItem, EXCLUDE_ZONES ) )
        {
            if( other->Type() == PCB_PAD_T )
                pads.insert( static_cast<PAD*>( other ) );
        }

        return pads;
    }

    std::vector<VECTOR2I> ends;

    if( aItem->Type() == PCB_VIA_T )
    {
        ends.push_back( aItem->GetPosition() );
    }
    else
    {
        auto* track = static_cast<PCB_TRACK*>( aItem );
        ends = { track->GetStart(), track->GetEnd() };
    }

    for( FOOTPRINT* fp : aBoard.Footprints() )
    {
        for( PAD* pad : fp->Pads() )
        {
            if( pad->GetNetCode() != aItem->GetNetCode() )
                continue;

            for( const VECTOR2I& end : ends )
            {
                if( pad->IsOnLayer( aItem->GetLayer() ) && pad->HitTest( end, 0 ) )
                    pads.insert( pad );
            }
        }
    }

    return pads;
}

} // namespace


std::string SeverityName( RULE_SEVERITY aSeverity )
{
    switch( aSeverity )
    {
    case RULE_SEVERITY::MUST: return "must";
    case RULE_SEVERITY::SHOULD: return "should";
    default: return "nice";
    }
}


nlohmann::json FindingToJson( const FINDING& aFinding, const FINDING_STORE& aStore )
{
    nlohmann::json j = { { "id", aFinding.id },
                         { "rule", aFinding.rule },
                         { "severity", SeverityName( aFinding.severity ) },
                         { "at", pointJson( aFinding.at ) },
                         { "items", idsJson( aFinding.items ) },
                         { "measured", aFinding.measured },
                         { "wanted", aFinding.wanted },
                         { "suggested_fix", aFinding.suggestedFix },
                         { "unverified", aFinding.unverified } };

    if( const wxString* reason = aStore.AckReason( aFinding.id ) )
        j["acknowledged"] = reason->ToStdString();

    return j;
}


nlohmann::json ViolationToJson( const VIOLATION& aViolation, const FINDING_STORE& aStore )
{
    nlohmann::json j = FindingToJson( aViolation.finding, aStore );

    j["kind"] = aViolation.hit.kind.ToStdString();
    j["actual_mm"] = mmOf( aViolation.hit.actual );
    j["required_mm"] = mmOf( aViolation.hit.required );
    return j;
}


nlohmann::json UncheckedToJson( const UNCHECKED& aUnchecked )
{
    return { { "rule", aUnchecked.rule },
             { "items", idsJson( aUnchecked.items ) },
             { "reason", aUnchecked.reason.ToStdString() } };
}


RATSNEST_SNAPSHOT SnapshotRatsnest( BOARD& aBoard, const std::set<int>& aNetCodes )
{
    RATSNEST_SNAPSHOT snapshot;

    for( int code : aNetCodes )
    {
        RN_NET* rn = aBoard.GetConnectivity()->GetRatsnestForNet( code );

        if( !rn )
            continue;

        for( const CN_EDGE& edge : rn->GetEdges() )
        {
            BOARD_CONNECTED_ITEM* a = edge.GetSourceNode()->Parent();
            BOARD_CONNECTED_ITEM* b = edge.GetTargetNode()->Parent();

            if( !a || !b )
                continue;

            // An edge may end on a via or track after partial routing; name that end by its id
            auto name = [&]( BOARD_CONNECTED_ITEM* aItem )
            {
                return aItem->Type() == PCB_PAD_T ? padName( *static_cast<PAD*>( aItem ) )
                                                  : wxString( aItem->m_Uuid.AsStdString() );
            };

            wxString one = name( a );
            wxString two = name( b );

            snapshot.edges.insert( one < two ? std::make_pair( one, two ) : std::make_pair( two, one ) );
        }
    }

    for( FOOTPRINT* fp : aBoard.Footprints() )
    {
        for( PAD* pad : fp->Pads() )
        {
            if( !aNetCodes.count( pad->GetNetCode() ) )
                continue;

            std::set<wxString>& linked = snapshot.links[padName( *pad )];
            linked.insert( padName( *pad ) );

            for( BOARD_CONNECTED_ITEM* other : aBoard.GetConnectivity()->GetConnectedItems( pad, EXCLUDE_ZONES ) )
            {
                if( other->Type() == PCB_PAD_T )
                    linked.insert( padName( *static_cast<PAD*>( other ) ) );
            }
        }
    }

    return snapshot;
}


nlohmann::json BuildReport( BOARD& aBoard, const std::vector<BOARD_CONNECTED_ITEM*>& aItems,
                            const std::vector<ADJUSTMENT>& aAdjusted, RULE_ENGINE& aEngine, FINDING_STORE& aStore,
                            const std::vector<ACK_REQUEST>& aAcks, const std::optional<RATSNEST_SNAPSHOT>& aBefore )
{
    std::vector<BOARD_ITEM*> items( aItems.begin(), aItems.end() );
    EVALUATION               eval = aEngine.Evaluate( aBoard, items );

    // Acknowledge this call's findings of each named rule before they are listed; a finding that
    // names none of the call's items belongs to something else and stays open
    std::set<KIID> mine;

    for( BOARD_CONNECTED_ITEM* item : aItems )
        mine.insert( item->m_Uuid );

    auto names = [&]( const std::vector<KIID>& aIds )
    {
        return std::any_of( aIds.begin(), aIds.end(), [&]( const KIID& k ) { return mine.count( k ) > 0; } );
    };

    for( const ACK_REQUEST& ack : aAcks )
    {
        for( const VIOLATION& v : eval.violations )
        {
            if( v.finding.rule == ack.rule && names( v.finding.items ) )
                aStore.Acknowledge( v.finding.id, ack.reason, v.finding.items );
        }

        for( const FINDING& f : eval.ruleFindings )
        {
            if( f.rule == ack.rule && names( f.items ) )
                aStore.Acknowledge( f.id, ack.reason, f.items );
        }
    }

    nlohmann::json report;

    report["ids"] = nlohmann::json::array();
    double length = 0;

    for( BOARD_CONNECTED_ITEM* item : aItems )
    {
        report["ids"].push_back( item->m_Uuid.AsStdString() );

        if( item->Type() == PCB_TRACE_T || item->Type() == PCB_ARC_T )
            length += static_cast<PCB_TRACK*>( item )->GetLength();
    }

    report["length_mm"] = mmOf( static_cast<int>( length ) );

    report["adjusted"] = nlohmann::json::array();

    for( const ADJUSTMENT& a : aAdjusted )
        report["adjusted"].push_back( { { "what", a.what.ToStdString() }, { "from", pointJson( a.from ) },
                                        { "to", pointJson( a.to ) } } );

    report["violations"] = nlohmann::json::array();

    for( const VIOLATION& v : eval.violations )
        report["violations"].push_back( ViolationToJson( v, aStore ) );

    report["rule_findings"] = nlohmann::json::array();

    for( const FINDING& f : eval.ruleFindings )
        report["rule_findings"].push_back( FindingToJson( f, aStore ) );

    report["unchecked"] = nlohmann::json::array();

    for( const UNCHECKED& u : eval.unchecked )
        report["unchecked"].push_back( UncheckedToJson( u ) );

    std::set<const PAD*> pads;

    for( BOARD_CONNECTED_ITEM* item : aItems )
    {
        std::set<const PAD*> touched = touchedPads( aBoard, item, aBefore.has_value() );
        pads.insert( touched.begin(), touched.end() );
    }

    report["connects"] = nlohmann::json::array();

    for( const wxString& name : padNames( pads ) )
        report["connects"].push_back( name.ToStdString() );

    report["newly_connected"] = nlohmann::json::array();

    if( aBefore )
    {
        std::set<int> nets;

        for( BOARD_CONNECTED_ITEM* item : aItems )
            nets.insert( item->GetNetCode() );

        RATSNEST_SNAPSHOT  after = SnapshotRatsnest( aBoard, nets );
        std::set<wxString> gone;

        // A pad is newly connected when it is now linked through copper to a pad it was not linked to
        for( const auto& [pad, linked] : after.links )
        {
            auto was = aBefore->links.find( pad );

            for( const wxString& other : linked )
            {
                if( was == aBefore->links.end() || !was->second.count( other ) )
                    gone.insert( pad );
            }
        }

        for( const wxString& name : gone )
            report["newly_connected"].push_back( name.ToStdString() );
    }

    return report;
}
