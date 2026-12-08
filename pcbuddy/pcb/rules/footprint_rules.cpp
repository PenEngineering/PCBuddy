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


#include <pcbuddy/pcb/rules/rule_common.h>

#include <board.h>
#include <footprint.h>
#include <geometry/shape_rect.h>
#include <netinfo.h>
#include <pad.h>
#include <pcb_track.h>
#include <zone.h>

#include <pcbuddy/pcb/finding_store.h>

#include <algorithm>
#include <climits>
#include <functional>
#include <map>
#include <set>

// Windows headers define these as empty macros
#undef near
#undef far

namespace
{

const int FAR_AWAY = 100000000; // 100 mm, beyond every distance a rule here asks about

using ITEMS = std::vector<BOARD_ITEM*>;


std::set<int> netsOf( const ITEMS& aItems )
{
    std::set<int> nets;

    for( BOARD_ITEM* item : aItems )
    {
        if( item->IsConnected() && static_cast<BOARD_CONNECTED_ITEM*>( item )->GetNetCode() > 0 )
            nets.insert( static_cast<BOARD_CONNECTED_ITEM*>( item )->GetNetCode() );
    }

    return nets;
}


/// aFp is what aItems are about: they share a net with one of its pads, or sit within aReach of it.
bool concerns( const ITEMS& aItems, const std::set<int>& aNets, FOOTPRINT* aFp, int aReach )
{
    for( PAD* pad : aFp->Pads() )
    {
        if( aNets.count( pad->GetNetCode() ) )
            return true;
    }

    BOX2I box = aFp->GetBoundingBox( false );
    box.Inflate( aReach );

    return std::any_of( aItems.begin(), aItems.end(),
                        [&]( BOARD_ITEM* i ) { return box.Intersects( i->GetBoundingBox() ); } );
}


/// Edge to edge distance between two pads, or INT_MAX beyond FAR_AWAY.
int padGap( PAD* aA, PAD* aB )
{
    int actual = 0;

    if( aA->GetEffectiveShape( aA->GetLayer() )->Collide( aB->GetEffectiveShape( aB->GetLayer() ).get(), FAR_AWAY, &actual ) )
        return actual;

    return INT_MAX;
}


std::string padName( PAD* aPad )
{
    return ( aPad->GetParentFootprint()->GetReference() + wxS( "." ) + aPad->GetNumber() ).ToStdString();
}


bool isPowerPin( PAD* aPad )
{
    return aPad->GetPinType().StartsWith( wxS( "power_" ) ) && aPad->GetNetCode() > 0;
}


// PWR-020: each IC power pin has a decoupling cap near it.
void checkCapDistance( BOARD& aBoard, const ITEMS& aItems, std::vector<FINDING>& aFindings, std::vector<UNCHECKED>& )
{
    int warn = ThresholdIU( "PWR-020", "warn_mm" );
    int fail = ThresholdIU( "PWR-020", "fail_mm" );

    std::set<int> nets = netsOf( aItems );

    for( FOOTPRINT* ic : aBoard.Footprints() )
    {
        if( IsDecouplingCap( *ic ) )
            continue;

        for( PAD* pin : ic->Pads() )
        {
            // Ground pins are typed power_in too, but a cap is measured from the supply pin
            if( !isPowerPin( pin ) || !nets.count( pin->GetNetCode() )
                || NetRole( aBoard, *pin->GetNet() ) == NET_ROLE::GROUND )
            {
                continue;
            }

            PAD* best = nullptr;
            int  bestGap = INT_MAX;

            for( FOOTPRINT* cap : aBoard.Footprints() )
            {
                if( !IsDecouplingCap( *cap ) )
                    continue;

                for( PAD* capPad : cap->Pads() )
                {
                    int gap = capPad->GetNetCode() == pin->GetNetCode() ? padGap( pin, capPad ) : INT_MAX;

                    if( gap < bestGap )
                    {
                        bestGap = gap;
                        best = capPad;
                    }
                }
            }

            // No cap on the net at all is PWR-022's business (a prompt rule)
            if( !best || bestGap <= warn )
                continue;

            RULE_SEVERITY sev = bestGap > fail ? RULE_SEVERITY::MUST : RULE_SEVERITY::SHOULD;
            FOOTPRINT*    cap = best->GetParentFootprint();

            aFindings.push_back( MakeFinding( "PWR-020", NET_ROLE::POWER, { ic->m_Uuid, cap->m_Uuid }, pin->GetPosition(),
                                              "nearest cap " + MmText( bestGap ) + " from " + padName( pin ),
                                              "<= " + MmText( warn ),
                                              "move " + cap->GetReference().ToStdString() + " within " + MmText( warn )
                                                      + " of " + padName( pin ),
                                              ThresholdUnverified( "PWR-020", "warn_mm" ), sev ) );
        }
    }
}


/// True when a filled zone of aNet covers aPos on aLayer.
bool groundFillAt( BOARD& aBoard, int aNet, PCB_LAYER_ID aLayer, const VECTOR2I& aPos )
{
    for( ZONE* z : aBoard.Zones() )
    {
        if( !z->GetIsRuleArea() && z->GetNetCode() == aNet && z->IsOnLayer( aLayer ) && z->HasFilledPolysForLayer( aLayer )
            && z->GetFilledPolysList( aLayer )->Collide( aPos, 0 ) )
        {
            return true;
        }
    }

    return false;
}


// PWR-021: a ground via near each decoupling cap's ground pad.
void checkGroundVia( BOARD& aBoard, const ITEMS& aItems, std::vector<FINDING>& aFindings,
                     std::vector<UNCHECKED>& aUnchecked )
{
    int maxDistance = ThresholdIU( "PWR-021", "max_via_distance_mm" );

    std::set<int> nets = netsOf( aItems );

    for( FOOTPRINT* cap : aBoard.Footprints() )
    {
        if( !IsDecouplingCap( *cap ) || !concerns( aItems, nets, cap, pcbIUScale.mmToIU( 2 ) ) )
            continue;

        for( PAD* pad : cap->Pads() )
        {
            std::optional<NET_ROLE> role = NetRole( aBoard, *pad->GetNet() );

            if( role != NET_ROLE::GROUND )
                continue;

            bool satisfied = false;

            for( PCB_TRACK* t : aBoard.Tracks() )
            {
                int actual = 0;

                if( t->Type() == PCB_VIA_T && t->GetNetCode() == pad->GetNetCode()
                    && ( pad->GetEffectiveShape( pad->GetLayer() )
                                 ->Collide( t->GetEffectiveShape().get(), maxDistance, &actual ) ) )
                {
                    satisfied = true;
                    break;
                }
            }

            if( satisfied || groundFillAt( aBoard, pad->GetNetCode(), pad->GetLayer(), pad->GetPosition() ) )
                continue;

            if( FillsStale( aBoard, aItems ) )
            {
                aUnchecked.push_back( { "PWR-021", { cap->m_Uuid }, wxS( "zones need refill" ) } );
                continue;
            }

            aFindings.push_back( MakeFinding( "PWR-021", NET_ROLE::GROUND, { cap->m_Uuid }, pad->GetPosition(),
                                              "no ground via within " + MmText( maxDistance ) + " of " + padName( pad ),
                                              "a ground via within " + MmText( maxDistance ),
                                              "place_via{net: " + pad->GetNetname().ToStdString() + "} at the edge of "
                                                      + padName( pad ),
                                              ThresholdUnverified( "PWR-021", "max_via_distance_mm" ) ) );
        }
    }
}


/// Nets on a crystal's pads, and so on the clock path.
std::set<int> crystalNets( BOARD& aBoard )
{
    std::set<int> nets;

    for( FOOTPRINT* fp : aBoard.Footprints() )
    {
        if( !IsCrystal( *fp ) )
            continue;

        for( PAD* pad : fp->Pads() )
        {
            std::optional<NET_ROLE> role = pad->GetNet() && pad->GetNetCode() > 0 ? NetRole( aBoard, *pad->GetNet() )
                                                                                  : std::nullopt;

            if( pad->GetNetCode() > 0 && role != NET_ROLE::GROUND && role != NET_ROLE::POWER )
                nets.insert( pad->GetNetCode() );
        }
    }

    return nets;
}


// HS-030: no vias on crystal or clock nets.
void checkClockVia( BOARD& aBoard, const ITEMS& aItems, std::vector<FINDING>& aFindings, std::vector<UNCHECKED>& )
{
    std::set<int> xtal = crystalNets( aBoard );

    for( BOARD_ITEM* item : aItems )
    {
        if( item->Type() != PCB_VIA_T )
            continue;

        PCB_VIA* via = static_cast<PCB_VIA*>( item );

        if( via->GetNetCode() <= 0 )
            continue;

        bool clock = xtal.count( via->GetNetCode() ) || NetRole( aBoard, *via->GetNet() ) == NET_ROLE::CLOCK;

        if( clock )
        {
            aFindings.push_back( MakeFinding( "HS-030", NET_ROLE::CLOCK, { via->m_Uuid }, via->GetPosition(),
                                              "via on " + via->GetNetname().ToStdString(), "no via on a clock net",
                                              "route the net on one layer and delete the via", false ) );
        }
    }
}


/// The space a crystal reserves: its courtyard, else its pads' box, grown a little.
BOX2I crystalArea( FOOTPRINT* aFp )
{
    BOX2I box = aFp->GetBoundingBox( false );
    return box;
}


// HS-032: nothing but ground under the crystal, on any layer.
void checkUnderCrystal( BOARD& aBoard, const ITEMS& aItems, std::vector<FINDING>& aFindings,
                        std::vector<UNCHECKED>& aUnchecked )
{
    std::set<int> own = crystalNets( aBoard );
    std::set<int> nets = netsOf( aItems );

    for( FOOTPRINT* fp : aBoard.Footprints() )
    {
        if( !IsCrystal( *fp ) || !concerns( aItems, nets, fp, pcbIUScale.mmToIU( 1 ) ) )
            continue;

        BOX2I area = crystalArea( fp );

        for( BOARD_ITEM* item : aItems )
        {
            if( !item->IsConnected() || !area.Intersects( item->GetBoundingBox() ) )
                continue;

            auto* conn = static_cast<BOARD_CONNECTED_ITEM*>( item );

            if( conn->GetNetCode() <= 0 || own.count( conn->GetNetCode() )
                || NetRole( aBoard, *conn->GetNet() ) == NET_ROLE::GROUND )
            {
                continue;
            }

            // a track must actually cross the box, not only have its bounding box there
            SHAPE_RECT rect( area );

            if( !conn->GetEffectiveShape()->Collide( &rect, 0 ) )
                continue;

            aFindings.push_back( MakeFinding( "HS-032", std::nullopt,
                                              { fp->m_Uuid, conn->m_Uuid }, conn->GetPosition(),
                                              conn->GetNetname().ToStdString() + " under " + fp->GetReference().ToStdString(),
                                              "only ground under the crystal",
                                              "reroute " + conn->GetNetname().ToStdString() + " away from "
                                                      + fp->GetReference().ToStdString(),
                                              false ) );
        }

        // Fills of other nets under the crystal
        std::vector<ZONE*> fills;

        for( ZONE* z : aBoard.Zones() )
        {
            if( !z->GetIsRuleArea() && z->GetNetCode() > 0 && NetRole( aBoard, *z->GetNet() ) != NET_ROLE::GROUND
                && !own.count( z->GetNetCode() ) )
            {
                fills.push_back( z );
            }
        }

        if( !fills.empty() && FillsStale( aBoard, aItems ) )
        {
            aUnchecked.push_back( { "HS-032", { fp->m_Uuid }, wxS( "zones need refill" ) } );
            continue;
        }

        SHAPE_RECT rect( area );

        for( ZONE* z : fills )
        {
            for( PCB_LAYER_ID layer : z->GetLayerSet() )
            {
                if( z->HasFilledPolysForLayer( layer ) && z->GetFilledPolysList( layer )->Collide( &rect, 0 ) )
                {
                    aFindings.push_back( MakeFinding( "HS-032", std::nullopt, { fp->m_Uuid, z->m_Uuid }, area.GetCenter(),
                                                      z->GetNetname().ToStdString() + " fill under "
                                                              + fp->GetReference().ToStdString(),
                                                      "only ground under the crystal",
                                                      "pull the zone back from the crystal", false ) );
                    break;
                }
            }
        }
    }
}


bool isOuter( PCB_LAYER_ID aLayer )
{
    return aLayer == F_Cu || aLayer == B_Cu;
}


// RF-007: an RF net has no vias, no branches, one width and stays on an outer layer.
void checkRfTrace( BOARD& aBoard, const ITEMS& aItems, std::vector<FINDING>& aFindings, std::vector<UNCHECKED>& )
{
    std::set<int> nets;

    for( int code : netsOf( aItems ) )
    {
        NETINFO_ITEM* net = aBoard.FindNet( code );

        if( net && NetRole( aBoard, *net ) == NET_ROLE::RF )
            nets.insert( code );
    }

    for( int code : nets )
    {
        std::vector<PCB_TRACK*>  segments;
        std::map<int, int>       widths; // width -> segment count
        std::map<std::pair<int, int>, int> ends;

        for( PCB_TRACK* t : aBoard.Tracks() )
        {
            if( t->GetNetCode() != code )
                continue;

            if( t->Type() == PCB_VIA_T )
            {
                aFindings.push_back( MakeFinding( "RF-007", NET_ROLE::RF, { t->m_Uuid }, t->GetPosition(),
                                                  "via on RF net " + t->GetNetname().ToStdString(), "no vias on RF",
                                                  "delete the via", false ) );
            }
            else
            {
                segments.push_back( t );
                widths[t->GetWidth()]++;
                ends[{ t->GetStart().x, t->GetStart().y }]++;
                ends[{ t->GetEnd().x, t->GetEnd().y }]++;

                if( !isOuter( t->GetLayer() ) )
                {
                    aFindings.push_back( MakeFinding( "RF-007", NET_ROLE::RF, { t->m_Uuid }, t->GetStart(),
                                                      "RF segment on an inner layer", "outer layer",
                                                      "edit_track{layer: F.Cu}", false ) );
                }
            }
        }

        if( widths.size() > 1 )
        {
            int common = std::max_element( widths.begin(), widths.end(),
                                           []( auto& a, auto& b ) { return a.second < b.second; } )->first;

            for( PCB_TRACK* t : segments )
            {
                if( t->GetWidth() != common )
                {
                    aFindings.push_back( MakeFinding( "RF-007", NET_ROLE::RF, { t->m_Uuid }, t->GetStart(),
                                                      "width " + MmText( t->GetWidth() ),
                                                      "constant width " + MmText( common ),
                                                      "width_mm: " + wxString::Format( wxS( "%.3f" ), pcbIUScale.IUTomm( common ) ).ToStdString(),
                                                      false ) );
                }
            }
        }

        for( const auto& [point, count] : ends )
        {
            if( count < 3 )
                continue;

            bool onPad = false;

            for( FOOTPRINT* fp : aBoard.Footprints() )
            {
                for( PAD* pad : fp->Pads() )
                    onPad = onPad || pad->HitTest( VECTOR2I( point.first, point.second ), 0 );
            }

            if( !onPad )
            {
                std::vector<KIID> ids;

                for( PCB_TRACK* t : segments )
                {
                    if( ( t->GetStart().x == point.first && t->GetStart().y == point.second )
                        || ( t->GetEnd().x == point.first && t->GetEnd().y == point.second ) )
                    {
                        ids.push_back( t->m_Uuid );
                    }
                }

                aFindings.push_back( MakeFinding( "RF-007", NET_ROLE::RF, ids, VECTOR2I( point.first, point.second ),
                                                  "branch on RF net", "no branches", "remove the branch", false ) );
            }
        }
    }
}


// RF-001: nothing inside the keep-out of the antenna.
void checkAntennaKeepout( BOARD& aBoard, const ITEMS& aItems, std::vector<FINDING>& aFindings,
                          std::vector<UNCHECKED>& aUnchecked )
{
    int reach = ThresholdIU( "RF-001", "keepout_mm" );

    for( FOOTPRINT* fp : aBoard.Footprints() )
    {
        wxString ref = fp->GetReference().Upper();
        wxString value = fp->GetValue().Upper();

        if( !( ref.StartsWith( wxS( "AE" ) ) || ref.StartsWith( wxS( "ANT" ) ) || value.Contains( wxS( "ESP32" ) ) ) )
            continue;

        BOX2I near = fp->GetBoundingBox( false );
        near.Inflate( reach );

        if( !std::any_of( aItems.begin(), aItems.end(),
                          [&]( BOARD_ITEM* i ) { return near.Intersects( i->GetBoundingBox() ); } ) )
        {
            continue;
        }

        std::vector<ZONE*> areas;

        for( ZONE* z : fp->Zones() )
        {
            if( z->GetIsRuleArea() )
                areas.push_back( z );
        }

        if( areas.empty() )
        {
            aUnchecked.push_back( { "RF-001", { fp->m_Uuid }, wxS( "no keep-out polygon" ) } );
            continue;
        }

        for( ZONE* area : areas )
        {
            for( BOARD_ITEM* item : aItems )
            {
                if( ( item->Type() != PCB_TRACE_T && item->Type() != PCB_ARC_T && item->Type() != PCB_VIA_T )
                    || !( item->GetLayerSet() & area->GetLayerSet() ).any() )
                {
                    continue;
                }

                if( area->GetBoardOutline().Collide( item->GetEffectiveShape().get(), 0 ) )
                {
                    aFindings.push_back( MakeFinding( "RF-001", std::nullopt, { fp->m_Uuid, item->m_Uuid }, item->GetPosition(),
                                                      std::string( item->GetClass().ToStdString() ) + " inside the antenna keep-out",
                                                      "no copper in the keep-out", "reroute away from the antenna",
                                                      ThresholdUnverified( "RF-001", "keepout_mm" ) ) );
                }
            }

            if( FillsStale( aBoard, aItems ) )
            {
                aUnchecked.push_back( { "RF-001", { fp->m_Uuid }, wxS( "zones need refill" ) } );
                continue;
            }

            for( ZONE* z : aBoard.Zones() )
            {
                if( z->GetIsRuleArea() )
                    continue;

                for( PCB_LAYER_ID layer : z->GetLayerSet() )
                {
                    if( !area->IsOnLayer( layer ) || !z->HasFilledPolysForLayer( layer ) )
                        continue;

                    SHAPE_POLY_SET overlap( *z->GetFilledPolysList( layer ) );
                    overlap.BooleanIntersection( area->GetBoardOutline() );

                    if( !overlap.IsEmpty() )
                    {
                        aFindings.push_back( MakeFinding( "RF-001", std::nullopt, { fp->m_Uuid, z->m_Uuid },
                                                          overlap.BBox().GetCenter(), "zone fill inside the antenna keep-out",
                                                          "no copper in the keep-out", "pull the zone back",
                                                          ThresholdUnverified( "RF-001", "keepout_mm" ) ) );
                        break;
                    }
                }
            }
        }
    }
}


// GND-016: on the ESP32-S3 four layer stack, In1.Cu is solid ground.
void checkLayerRoles( BOARD& aBoard, const ITEMS& aItems, std::vector<FINDING>& aFindings, std::vector<UNCHECKED>& )
{
    bool esp32s3 = std::any_of( aBoard.Footprints().begin(), aBoard.Footprints().end(),
                                []( FOOTPRINT* fp ) { return fp->GetValue().Upper().Contains( wxS( "ESP32-S3" ) ); } );

    if( !esp32s3 || aBoard.GetCopperLayerCount() != 4 )
        return;

    for( BOARD_ITEM* item : aItems )
    {
        if( item->Type() != PCB_TRACE_T && item->Type() != PCB_ARC_T )
            continue;

        PCB_TRACK* t = static_cast<PCB_TRACK*>( item );

        if( t->GetLayer() != In1_Cu || t->GetNetCode() <= 0 || NetRole( aBoard, *t->GetNet() ) == NET_ROLE::GROUND )
            continue;

        aFindings.push_back( MakeFinding( "GND-016", std::nullopt, { t->m_Uuid }, t->GetStart(),
                                          "signal track on In1.Cu", "In1.Cu is solid ground",
                                          "edit_track{layer: F.Cu or B.Cu}", false ) );
    }
}


/// A part sold as ESD or surge protection: a protection diode by value, or a known array family.
bool isEsdPart( FOOTPRINT* aFp )
{
    wxString value = aFp->GetValue().Upper();
    wxString ref = aFp->GetReference().Upper();
    wxString text = value + wxS( " " ) + aFp->GetLibDescription().Upper();

    if( value.Contains( wxS( "USBLC" ) ) || value.StartsWith( wxS( "TPD" ) ) || value.StartsWith( wxS( "PESD" ) )
        || value.StartsWith( wxS( "PRTR5V" ) ) || value.StartsWith( wxS( "SRV05" ) ) )
    {
        return true;
    }

    // Only for diodes: a transceiver's description may mention its own ESD rating
    return ( ref.StartsWith( wxS( "D" ) ) || ref.StartsWith( wxS( "TVS" ) ) || ref.StartsWith( wxS( "ESD" ) ) )
           && ( text.Contains( wxS( "TVS" ) ) || text.Contains( wxS( "ESD" ) ) );
}


/// Where two copper items of one net touch, if they do.
std::optional<VECTOR2I> contact( BOARD_CONNECTED_ITEM* aA, BOARD_CONNECTED_ITEM* aB )
{
    auto isTrack = []( BOARD_ITEM* i ) { return i->Type() == PCB_TRACE_T || i->Type() == PCB_ARC_T; };

    if( !isTrack( aA ) )
        std::swap( aA, aB );

    if( !isTrack( aA ) )
    {
        // A via in a pad
        if( aB->Type() == PCB_VIA_T )
            std::swap( aA, aB );

        if( aA->Type() == PCB_VIA_T && aB->Type() == PCB_PAD_T && aB->HitTest( aA->GetPosition() ) )
            return aA->GetPosition();

        return std::nullopt;
    }

    PCB_TRACK* t = static_cast<PCB_TRACK*>( aA );

    if( aB->Type() != PCB_VIA_T && !aB->IsOnLayer( t->GetLayer() ) )
        return std::nullopt;

    for( const VECTOR2I& end : { t->GetStart(), t->GetEnd() } )
    {
        if( aB->HitTest( end ) )
            return end;
    }

    if( isTrack( aB ) )
    {
        PCB_TRACK* other = static_cast<PCB_TRACK*>( aB );

        for( const VECTOR2I& end : { other->GetStart(), other->GetEnd() } )
        {
            if( t->HitTest( end ) )
                return end;
        }
    }

    return std::nullopt;
}


using COPPER = std::vector<BOARD_CONNECTED_ITEM*>;


/// What the copper joins to aFrom, never through a joint that aCut accepts.
std::set<BOARD_CONNECTED_ITEM*> reach( const COPPER& aCopper, const COPPER& aFrom,
                                       const std::function<bool( const VECTOR2I& )>& aCut, bool aThroughVias )
{
    std::set<BOARD_CONNECTED_ITEM*> seen( aFrom.begin(), aFrom.end() );
    COPPER                          queue = aFrom;

    while( !queue.empty() )
    {
        BOARD_CONNECTED_ITEM* item = queue.back();
        queue.pop_back();

        for( BOARD_CONNECTED_ITEM* next : aCopper )
        {
            if( seen.count( next ) || ( !aThroughVias && next->Type() == PCB_VIA_T ) )
                continue;

            std::optional<VECTOR2I> at = contact( item, next );

            if( at && !aCut( *at ) )
            {
                seen.insert( next );
                queue.push_back( next );
            }
        }
    }

    return seen;
}


// RF-017: a protected line passes through the ESD part on its way in, with no via before it.
// Copper zones are not followed.
void checkEsdPath( BOARD& aBoard, const ITEMS& aItems, std::vector<FINDING>& aFindings, std::vector<UNCHECKED>& )
{
    int           maxStub = ThresholdIU( "RF-017", "max_stub_mm" );
    std::set<int> nets = netsOf( aItems );

    for( FOOTPRINT* esd : aBoard.Footprints() )
    {
        if( !isEsdPart( esd ) )
            continue;

        std::set<int> done;

        for( PAD* pad : esd->Pads() )
        {
            int net = pad->GetNetCode();

            if( !nets.count( net ) || !done.insert( net ).second )
                continue;

            // Rail and ground pins of a protection array tap their nets; only signal lines run through
            std::optional<NET_ROLE> role = NetRole( aBoard, *pad->GetNet() );

            if( role == NET_ROLE::GROUND || role == NET_ROLE::POWER )
                continue;

            COPPER copper, connector, clamp, other;

            for( PCB_TRACK* t : aBoard.Tracks() )
            {
                if( t->GetNetCode() == net )
                    copper.push_back( t );
            }

            for( FOOTPRINT* fp : aBoard.Footprints() )
            {
                for( PAD* p : fp->Pads() )
                {
                    if( p->GetNetCode() != net )
                        continue;

                    copper.push_back( p );

                    if( fp == esd )
                        clamp.push_back( p );
                    else if( fp->GetReference().StartsWith( wxS( "J" ) ) && !fp->GetReference().StartsWith( wxS( "JP" ) ) )
                        connector.push_back( p );
                    else
                        other.push_back( p );
                }
            }

            auto none = []( const VECTOR2I& ) { return false; };
            auto atClamp = [&]( const VECTOR2I& aAt )
            {
                return std::any_of( clamp.begin(), clamp.end(),
                                    [&]( BOARD_CONNECTED_ITEM* p ) { return p->HitTest( aAt, maxStub ); } );
            };
            auto hasClamp = [&]( const std::set<BOARD_CONNECTED_ITEM*>& aSet )
            {
                return std::any_of( clamp.begin(), clamp.end(),
                                    [&]( BOARD_CONNECTED_ITEM* p ) { return aSet.count( p ) > 0; } );
            };

            // Nothing to judge until the connector is routed to the ESD part
            if( connector.empty() || !hasClamp( reach( copper, connector, none, true ) ) )
                continue;

            auto add = [&]( std::string aMeasured, std::string aFix )
            {
                aFindings.push_back( MakeFinding( "RF-017", std::nullopt, { esd->m_Uuid }, pad->GetPosition(),
                                                  std::move( aMeasured ), "connector -> " + padName( pad ) + " -> circuit",
                                                  std::move( aFix ), ThresholdUnverified( "RF-017", "max_stub_mm" ) ) );
            };

            if( !hasClamp( reach( copper, connector, none, false ) ) )
                add( "via between the connector and " + padName( pad ),
                     "route connector to " + padName( pad ) + " on one layer; change layer after it" );

            std::set<BOARD_CONNECTED_ITEM*> bypass = reach( copper, connector, atClamp, true );

            for( BOARD_CONNECTED_ITEM* p : other )
            {
                if( bypass.count( p ) )
                {
                    add( padName( static_cast<PAD*>( p ) ) + " is reached without passing " + padName( pad ),
                         "reroute so the line goes through " + padName( pad ) + "; no branch longer than "
                                 + MmText( maxStub ) );
                    break;
                }
            }
        }
    }
}

} // namespace


void RegisterFootprintRules( RULE_ENGINE& aEngine )
{
    struct ENTRY
    {
        const char*     id;
        FUNC_CHECK::RUN run;
    };

    for( ENTRY& e : std::vector<ENTRY>{ { "PWR-020", checkCapDistance },
                                        { "PWR-021", checkGroundVia },
                                        { "HS-030", checkClockVia },
                                        { "HS-032", checkUnderCrystal },
                                        { "RF-007", checkRfTrace },
                                        { "RF-001", checkAntennaKeepout },
                                        { "GND-016", checkLayerRoles },
                                        { "RF-017", checkEsdPath } } )
    {
        aEngine.Add( std::make_unique<FUNC_CHECK>( e.id, e.run ) );
    }
}
