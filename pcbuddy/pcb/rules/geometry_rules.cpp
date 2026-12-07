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
#include <geometry/seg.h>
#include <netinfo.h>
#include <pad.h>
#include <pcb_track.h>
#include <zone.h>

#include <algorithm>
#include <cmath>
#include <map>
#include <set>


std::string MmText( int aIU )
{
    return wxString::Format( wxS( "%.3f mm" ), pcbIUScale.IUTomm( aIU ) ).ToStdString();
}


int ThresholdIU( const std::string& aRule, const std::string& aKey )
{
    return pcbIUScale.mmToIU( FindRule( aRule )->thresholds.at( aKey ).value );
}


bool ThresholdUnverified( const std::string& aRule, const std::string& aKey )
{
    return FindRule( aRule )->thresholds.at( aKey ).unverified;
}


FINDING MakeFinding( const std::string& aRule, std::optional<NET_ROLE> aRole, std::vector<KIID> aItems,
                     const VECTOR2I& aAt, std::string aMeasured, std::string aWanted, std::string aFix,
                     bool aUnverified, std::optional<RULE_SEVERITY> aSeverity )
{
    FINDING f;
    f.rule = aRule;
    f.severity = aSeverity ? *aSeverity : SeverityFor( *FindRule( aRule ), aRole );
    f.at = aAt;
    f.id = FindingId( aRule, aItems );
    f.items = std::move( aItems );
    f.measured = std::move( aMeasured );
    f.wanted = std::move( aWanted );
    f.suggestedFix = std::move( aFix );
    f.unverified = aUnverified;
    return f;
}


void AddRoleUnknown( std::vector<UNCHECKED>& aUnchecked, const std::string& aRule, const KIID& aItem )
{
    aUnchecked.push_back( { aRule, { aItem }, wxS( "net role unknown" ) } );
}


namespace
{

PCB_TRACK* asSegment( BOARD_ITEM* aItem )
{
    return aItem && ( aItem->Type() == PCB_TRACE_T || aItem->Type() == PCB_ARC_T ) ? static_cast<PCB_TRACK*>( aItem )
                                                                                   : nullptr;
}


PCB_VIA* asVia( BOARD_ITEM* aItem )
{
    return aItem && aItem->Type() == PCB_VIA_T ? static_cast<PCB_VIA*>( aItem ) : nullptr;
}


std::optional<NET_ROLE> roleOf( BOARD& aBoard, const BOARD_CONNECTED_ITEM& aItem )
{
    return aItem.GetNet() && aItem.GetNetCode() > 0 ? NetRole( aBoard, *aItem.GetNet() ) : std::nullopt;
}


bool hasNet( const BOARD_CONNECTED_ITEM& aItem )
{
    return aItem.GetNet() && aItem.GetNetCode() > 0;
}


/// Two straight segments of one net and layer that meet at an end point with nothing else there.
struct CORNER
{
    PCB_TRACK* a;
    PCB_TRACK* b;
    VECTOR2I   at;
    double     angleDeg; ///< interior angle between the two legs
};


std::vector<CORNER> cornersOf( BOARD& aBoard, const std::vector<BOARD_ITEM*>& aItems )
{
    std::map<std::tuple<int, int, int, int>, std::vector<PCB_TRACK*>> byPoint; // net, layer, x, y
    std::set<std::pair<int, int>>                                    viaAt;

    for( PCB_TRACK* t : aBoard.Tracks() )
    {
        if( t->Type() == PCB_VIA_T )
        {
            viaAt.insert( { t->GetPosition().x, t->GetPosition().y } );
        }
        else if( t->Type() == PCB_TRACE_T )
        {
            byPoint[{ t->GetNetCode(), t->GetLayer(), t->GetStart().x, t->GetStart().y }].push_back( t );
            byPoint[{ t->GetNetCode(), t->GetLayer(), t->GetEnd().x, t->GetEnd().y }].push_back( t );
        }
    }

    std::vector<CORNER>   out;
    std::set<std::string> seen;

    for( BOARD_ITEM* item : aItems )
    {
        PCB_TRACK* t = item && item->Type() == PCB_TRACE_T ? static_cast<PCB_TRACK*>( item ) : nullptr;

        if( !t || !hasNet( *t ) )
            continue;

        for( const VECTOR2I& p : { t->GetStart(), t->GetEnd() } )
        {
            const auto& here = byPoint[{ t->GetNetCode(), t->GetLayer(), p.x, p.y }];

            if( here.size() != 2 || viaAt.count( { p.x, p.y } ) )
                continue;

            PCB_TRACK* o = here[0] == t ? here[1] : here[0];

            bool onPad = false;

            for( FOOTPRINT* fp : aBoard.Footprints() )
            {
                for( PAD* pad : fp->Pads() )
                {
                    if( pad->HitTest( p, 0, t->GetLayer() ) )
                        onPad = true;
                }
            }

            if( onPad )
                continue;

            VECTOR2D da = VECTOR2D( ( t->GetStart() == p ? t->GetEnd() : t->GetStart() ) - p );
            VECTOR2D db = VECTOR2D( ( o->GetStart() == p ? o->GetEnd() : o->GetStart() ) - p );

            if( da.EuclideanNorm() == 0 || db.EuclideanNorm() == 0 )
                continue;

            double cosA = da.Dot( db ) / ( da.EuclideanNorm() * db.EuclideanNorm() );
            double deg = std::acos( std::clamp( cosA, -1.0, 1.0 ) ) * 180.0 / M_PI;
            std::string id = FindingId( "corner", { t->m_Uuid, o->m_Uuid } );

            if( seen.insert( id ).second )
                out.push_back( { t, o, p, deg } );
        }
    }

    return out;
}


std::string pointText( const VECTOR2I& aP )
{
    return wxString::Format( wxS( "(%.3f, %.3f) mm" ), pcbIUScale.IUTomm( aP.x ), pcbIUScale.IUTomm( aP.y ) ).ToStdString();
}


// MFG-001: width below the fab minimum is MUST, below the recommended margin SHOULD.
void checkTrackWidth( BOARD& aBoard, const std::vector<BOARD_ITEM*>& aItems, std::vector<FINDING>& aFindings,
                      std::vector<UNCHECKED>& )
{
    int fabMin = ThresholdIU( "MFG-001", "min_width_1oz_mm" );
    int margin = ThresholdIU( "MFG-001", "margin_mm" );

    for( BOARD_ITEM* item : aItems )
    {
        PCB_TRACK* t = asSegment( item );

        if( !t || t->GetWidth() >= margin )
            continue;

        RULE_SEVERITY sev = t->GetWidth() < fabMin ? RULE_SEVERITY::MUST : RULE_SEVERITY::SHOULD;
        aFindings.push_back( MakeFinding( "MFG-001", std::nullopt, { t->m_Uuid }, t->GetStart(),
                                          "width " + MmText( t->GetWidth() ), ">= " + MmText( margin ),
                                          "width_mm: " + MmText( margin ).substr( 0, 5 ), ThresholdUnverified( "MFG-001", "margin_mm" ),
                                          sev ) );
    }
}


// PWR-014: a power net narrower than the floor.
void checkPowerFloor( BOARD& aBoard, const std::vector<BOARD_ITEM*>& aItems, std::vector<FINDING>& aFindings,
                      std::vector<UNCHECKED>& aUnchecked )
{
    int floor = ThresholdIU( "PWR-014", "floor_mm" );

    for( BOARD_ITEM* item : aItems )
    {
        PCB_TRACK* t = asSegment( item );

        if( !t || !hasNet( *t ) )
            continue;

        std::optional<NET_ROLE> role = roleOf( aBoard, *t );

        if( !role )
        {
            AddRoleUnknown( aUnchecked, "PWR-014", t->m_Uuid );
            continue;
        }

        // A stub into a small pad need not be wider than the pad
        if( *role != NET_ROLE::POWER || t->GetWidth() >= std::min( floor, StubWidthNear( aBoard, *t ) ) )
            continue;

        aFindings.push_back( MakeFinding( "PWR-014", role, { t->m_Uuid }, t->GetStart(),
                                          "width " + MmText( t->GetWidth() ), ">= " + MmText( floor ),
                                          "width_mm: " + MmText( floor ).substr( 0, 5 ),
                                          ThresholdUnverified( "PWR-014", "floor_mm" ) ) );
    }
}


// PWR-013: ESP32-S3 supply. Segments touching pads 2 and 3 need 0.508 mm; the narrowest other
// segment of the net needs 0.635 mm.
void checkEsp32Supply( BOARD& aBoard, const std::vector<BOARD_ITEM*>& aItems, std::vector<FINDING>& aFindings,
                       std::vector<UNCHECKED>& )
{
    int mainWidth = ThresholdIU( "PWR-013", "main_3v3_mm" );
    int pinWidth = ThresholdIU( "PWR-013", "vdd3p3_mm" );

    std::vector<PAD*> supplyPads;

    for( FOOTPRINT* fp : aBoard.Footprints() )
    {
        if( fp->GetValue().Upper().Find( wxS( "ESP32-S3" ) ) == wxNOT_FOUND )
            continue;

        for( PAD* pad : fp->Pads() )
        {
            if( pad->GetNumber() == wxS( "2" ) || pad->GetNumber() == wxS( "3" ) )
                supplyPads.push_back( pad );
        }
    }

    std::map<int, int> narrowest; // net code -> narrowest segment width on the board

    for( PCB_TRACK* t : aBoard.Tracks() )
    {
        if( asSegment( t ) && t->GetNetCode() > 0 )
        {
            auto it = narrowest.find( t->GetNetCode() );
            narrowest[t->GetNetCode()] = it == narrowest.end() ? t->GetWidth() : std::min( it->second, t->GetWidth() );
        }
    }

    for( BOARD_ITEM* item : aItems )
    {
        PCB_TRACK* t = asSegment( item );

        if( !t || !hasNet( *t ) || !IsEsp32S3SupplyNet( aBoard, *t->GetNet() ) )
            continue;

        bool touches = std::any_of( supplyPads.begin(), supplyPads.end(),
                                    [&]( PAD* pad )
                                    {
                                        return pad->GetNetCode() == t->GetNetCode()
                                               && ( pad->HitTest( t->GetStart(), 0, t->GetLayer() )
                                                    || pad->HitTest( t->GetEnd(), 0, t->GetLayer() ) );
                                    } );

        int  required = std::min( touches ? pinWidth : mainWidth, StubWidthNear( aBoard, *t ) );
        bool subject = touches || t->GetWidth() == narrowest[t->GetNetCode()];

        if( !subject || t->GetWidth() >= required )
            continue;

        aFindings.push_back( MakeFinding( "PWR-013", NET_ROLE::POWER, { t->m_Uuid }, t->GetStart(),
                                          "width " + MmText( t->GetWidth() ), ">= " + MmText( required ),
                                          "width_mm: " + wxString::Format( wxS( "%.3f" ), pcbIUScale.IUTomm( required ) ).ToStdString(),
                                          ThresholdUnverified( "PWR-013", touches ? "vdd3p3_mm" : "main_3v3_mm" ) ) );
    }
}


// MFG-004: via drill and pad minimums.
void checkViaMinimums( BOARD& aBoard, const std::vector<BOARD_ITEM*>& aItems, std::vector<FINDING>& aFindings,
                       std::vector<UNCHECKED>& )
{
    int minDrill = ThresholdIU( "MFG-004", "min_drill_mm" );
    int minPad = ThresholdIU( "MFG-004", "min_pad_mm" );

    for( BOARD_ITEM* item : aItems )
    {
        PCB_VIA* via = asVia( item );

        if( !via )
            continue;

        int  drill = via->GetDrillValue();
        int  size = via->GetWidth( PADSTACK::ALL_LAYERS );
        bool smallDrill = drill < minDrill;
        bool smallPad = size < minPad;

        if( !smallDrill && !smallPad )
            continue;

        std::string measured = "drill " + MmText( drill ) + ", pad " + MmText( size );
        std::string fix;

        if( smallPad )
            fix += "size_mm: " + wxString::Format( wxS( "%.3f" ), pcbIUScale.IUTomm( minPad ) ).ToStdString();

        if( smallDrill )
            fix += std::string( fix.empty() ? "" : ", " ) + "drill_mm: "
                   + wxString::Format( wxS( "%.3f" ), pcbIUScale.IUTomm( minDrill ) ).ToStdString();

        aFindings.push_back( MakeFinding( "MFG-004", std::nullopt, { via->m_Uuid }, via->GetPosition(), measured,
                                          "drill >= " + MmText( minDrill ) + ", pad >= " + MmText( minPad ), fix,
                                          false ) );
    }
}


// MFG-006: via annular ring. PTH pads are measured by the DRC provider (kind "annular").
void checkViaRing( BOARD& aBoard, const std::vector<BOARD_ITEM*>& aItems, std::vector<FINDING>& aFindings,
                   std::vector<UNCHECKED>& )
{
    int must = ThresholdIU( "MFG-006", "via_must_mm" );
    int should = ThresholdIU( "MFG-006", "via_should_mm" );

    for( BOARD_ITEM* item : aItems )
    {
        PCB_VIA* via = asVia( item );

        if( !via )
            continue;

        int drill = via->GetDrillValue();
        int size = via->GetWidth( PADSTACK::ALL_LAYERS );
        int ring = ( size - drill ) / 2;

        if( ring >= should )
            continue;

        RULE_SEVERITY sev = ring < must ? RULE_SEVERITY::MUST : RULE_SEVERITY::SHOULD;
        int           target = drill + 2 * should;

        aFindings.push_back( MakeFinding( "MFG-006", std::nullopt, { via->m_Uuid }, via->GetPosition(),
                                          "ring " + MmText( ring ), ">= " + MmText( should ),
                                          "size_mm: " + wxString::Format( wxS( "%.3f" ), pcbIUScale.IUTomm( target ) ).ToStdString(),
                                          ThresholdUnverified( "MFG-006", "via_should_mm" ), sev ) );
    }
}


std::string cornerFix( const CORNER& aCorner )
{
    return "re-draw the corner at " + pointText( aCorner.at ) + " with snap_45: true or arc_corners: true";
}


// MFG-015: no turn sharper than 90 degrees.
void checkAcute( BOARD& aBoard, const std::vector<BOARD_ITEM*>& aItems, std::vector<FINDING>& aFindings,
                 std::vector<UNCHECKED>& )
{
    const RULE_ENTRY& rule = *FindRule( "MFG-015" );
    double            limit = rule.thresholds.at( "min_angle_deg" ).value - rule.thresholds.at( "angle_tolerance_deg" ).value;

    for( const CORNER& c : cornersOf( aBoard, aItems ) )
    {
        if( c.angleDeg >= limit )
            continue;

        aFindings.push_back( MakeFinding( "MFG-015", roleOf( aBoard, *c.a ), { c.a->m_Uuid, c.b->m_Uuid }, c.at,
                                          wxString::Format( wxS( "angle %.1f deg" ), c.angleDeg ).ToStdString(),
                                          ">= 90 deg", cornerFix( c ),
                                          rule.thresholds.at( "angle_tolerance_deg" ).unverified ) );
    }
}


// HS-028: 90 degree corners, by net role.
void checkRightAngle( BOARD& aBoard, const std::vector<BOARD_ITEM*>& aItems, std::vector<FINDING>& aFindings,
                      std::vector<UNCHECKED>& aUnchecked )
{
    const RULE_ENTRY& rule = *FindRule( "HS-028" );
    double            corner = rule.thresholds.at( "corner_deg" ).value;
    double            tol = rule.thresholds.at( "angle_tolerance_deg" ).value;

    for( const CORNER& c : cornersOf( aBoard, aItems ) )
    {
        if( std::abs( c.angleDeg - corner ) > tol )
            continue;

        std::optional<NET_ROLE> role = roleOf( aBoard, *c.a );

        if( !role )
        {
            AddRoleUnknown( aUnchecked, "HS-028", c.a->m_Uuid );
            continue;
        }

        aFindings.push_back( MakeFinding( "HS-028", role, { c.a->m_Uuid, c.b->m_Uuid }, c.at,
                                          wxString::Format( wxS( "angle %.1f deg" ), c.angleDeg ).ToStdString(),
                                          "45 degree joints or an arc", cornerFix( c ),
                                          rule.thresholds.at( "angle_tolerance_deg" ).unverified ) );
    }
}


/// Hits of one margin kind from CheckItems, for the three margin rules.
void marginRule( BOARD& aBoard, const std::vector<BOARD_ITEM*>& aItems, std::vector<FINDING>& aFindings,
                 const std::string& aRule, const wxString& aKind, const CHECK_MARGINS& aMargins,
                 std::optional<RULE_SEVERITY> aSeverity, const std::string& aFixText, bool aUnverified )
{
    std::vector<UNCHECKED> ignored;

    for( const DRC_HIT& hit : CheckItems( aBoard, aItems, ignored, aMargins ) )
    {
        if( hit.kind != aKind )
            continue;

        aFindings.push_back( MakeFinding( aRule, std::nullopt, hit.items, hit.at,
                                          "gap " + MmText( hit.actual ), ">= " + MmText( hit.required ),
                                          aFixText + " by " + MmText( hit.required - hit.actual ), aUnverified,
                                          aSeverity ) );
    }
}


// MFG-002: spacing above the board rule but below the fab margin.
void checkSpacingMargin( BOARD& aBoard, const std::vector<BOARD_ITEM*>& aItems, std::vector<FINDING>& aFindings,
                         std::vector<UNCHECKED>& )
{
    CHECK_MARGINS m;
    m.clearance = ThresholdIU( "MFG-002", "margin_mm" );
    marginRule( aBoard, aItems, aFindings, "MFG-002", wxS( "clearance_margin" ), m, RULE_SEVERITY::SHOULD,
                "move the points to widen the gap", ThresholdUnverified( "MFG-002", "margin_mm" ) );
}


// MFG-008: hole to hole gap, edge to edge.
void checkHoleToHole( BOARD& aBoard, const std::vector<BOARD_ITEM*>& aItems, std::vector<FINDING>& aFindings,
                      std::vector<UNCHECKED>& )
{
    CHECK_MARGINS m;
    m.holeToHole = ThresholdIU( "MFG-008", "min_gap_mm" );
    marginRule( aBoard, aItems, aFindings, "MFG-008", wxS( "hole_to_hole_margin" ), m, std::nullopt,
                "move the via to widen the gap", ThresholdUnverified( "MFG-008", "min_gap_mm" ) );
}


// MFG-009: copper to board edge, and zone fill to edge when the fills are current.
void checkEdge( BOARD& aBoard, const std::vector<BOARD_ITEM*>& aItems, std::vector<FINDING>& aFindings,
                std::vector<UNCHECKED>& aUnchecked )
{
    CHECK_MARGINS m;
    m.edge = ThresholdIU( "MFG-009", "routed_edge_mm" );
    marginRule( aBoard, aItems, aFindings, "MFG-009", wxS( "edge_margin" ), m, std::nullopt,
                "move the points inward", ThresholdUnverified( "MFG-009", "routed_edge_mm" ) );

    std::vector<KIID> ids;

    for( BOARD_ITEM* item : aItems )
        ids.push_back( item->m_Uuid );

    if( FillsStale( aBoard, aItems ) )
    {
        aUnchecked.push_back( { "MFG-009", ids, wxS( "zones need refill" ) } );
        return;
    }

    int zoneGap = ThresholdIU( "MFG-009", "zone_fill_mm" );

    // Fills are board wide; only report where the evaluated items are, so one new track does not
    // surface every fill gap on the board.
    BOX2I area;

    for( BOARD_ITEM* item : aItems )
        area.Merge( item->GetBoundingBox() );

    area.Inflate( pcbIUScale.mmToIU( 1 ) );

    for( ZONE* zone : aBoard.Zones() )
    {
        if( zone->GetIsRuleArea() )
            continue;

        for( PCB_LAYER_ID layer : zone->GetLayerSet() )
        {
            if( !zone->HasFilledPolysForLayer( layer ) )
                continue;

            for( BOARD_ITEM* edge : aBoard.Drawings() )
            {
                if( edge->GetLayer() != Edge_Cuts )
                    continue;

                int      actual = 0;
                VECTOR2I pos;

                if( zone->GetFilledPolysList( layer )->Collide( edge->GetEffectiveShape( Edge_Cuts ).get(), zoneGap,
                                                                 &actual, &pos )
                    && area.Contains( pos ) )
                {
                    aFindings.push_back( MakeFinding( "MFG-009", std::nullopt, { zone->m_Uuid, edge->m_Uuid }, pos,
                                                      "zone fill gap " + MmText( actual ), ">= " + MmText( zoneGap ),
                                                      "pull the zone back from the edge by "
                                                              + MmText( zoneGap - actual ),
                                                      ThresholdUnverified( "MFG-009", "zone_fill_mm" ),
                                                      RULE_SEVERITY::SHOULD ) );
                }
            }
        }
    }
}

} // namespace


void RegisterGeometryRules( RULE_ENGINE& aEngine )
{
    struct ENTRY
    {
        const char*      id;
        FUNC_CHECK::RUN  run;
    };

    for( ENTRY& e : std::vector<ENTRY>{ { "MFG-001", checkTrackWidth },
                                        { "PWR-014", checkPowerFloor },
                                        { "PWR-013", checkEsp32Supply },
                                        { "MFG-004", checkViaMinimums },
                                        { "MFG-006", checkViaRing },
                                        { "MFG-015", checkAcute },
                                        { "HS-028", checkRightAngle },
                                        { "MFG-002", checkSpacingMargin },
                                        { "MFG-008", checkHoleToHole },
                                        { "MFG-009", checkEdge } } )
    {
        aEngine.Add( std::make_unique<FUNC_CHECK>( e.id, e.run ) );
    }
}
