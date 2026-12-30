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

#include "clearance_check.h"

#include <board.h>
#include <board_design_settings.h>
#include <drc/drc_engine.h>
#include <footprint.h>
#include <pad.h>
#include <pcb_shape.h>
#include <pcb_track.h>
#include <zone.h>

#include <algorithm>
#include <map>
#include <set>


namespace
{

/// Walks the board for one CheckItems call and collects hits without repeating a pair.
class CHECKER
{
public:
    CHECKER( BOARD& aBoard, std::vector<UNCHECKED>& aUnchecked, const CHECK_MARGINS& aMargins ) :
            m_board( aBoard ),
            m_bds( aBoard.GetDesignSettings() ),
            m_drc( aBoard.GetDesignSettings().m_DRCEngine.get() ),
            m_unchecked( aUnchecked ),
            m_epsilon( aBoard.GetDesignSettings().GetDRCEpsilon() ),
            m_margins( aMargins )
    {
        for( PCB_TRACK* t : aBoard.Tracks() )
            m_copper.push_back( t );

        for( FOOTPRINT* fp : aBoard.Footprints() )
        {
            for( PAD* pad : fp->Pads() )
                m_copper.push_back( pad );

            for( BOARD_ITEM* g : fp->GraphicalItems() )
            {
                if( g->GetLayer() == Edge_Cuts )
                    m_edges.push_back( g );
                else if( g->Type() == PCB_SHAPE_T && g->IsOnCopperLayer() )
                    m_copper.push_back( g );
            }
        }

        for( BOARD_ITEM* d : aBoard.Drawings() )
        {
            if( d->GetLayer() == Edge_Cuts )
                m_edges.push_back( d );
            else if( d->Type() == PCB_SHAPE_T && d->IsOnCopperLayer() )
                m_copper.push_back( d );
        }

        for( ZONE* z : aBoard.Zones() )
            m_zones.push_back( z );

        // a module's own keepout (a connector's, an antenna's) binds the same as a board one
        for( FOOTPRINT* fp : aBoard.Footprints() )
        {
            for( ZONE* z : fp->Zones() )
                m_zones.push_back( z );
        }

        DRC_CONSTRAINT worst;

        if( m_drc->QueryWorstConstraint( HOLE_TO_HOLE_CONSTRAINT, worst ) )
            m_holeReach = worst.GetValue().Min();

        m_holeReach = std::max( m_holeReach, m_margins.holeToHole );

        // The board's cached max clearance is only set after the DRC has run; ask the rules directly
        if( m_drc->QueryWorstConstraint( CLEARANCE_CONSTRAINT, worst ) )
            m_clearanceReach = worst.GetValue().Min();

        m_clearanceReach = std::max( m_clearanceReach, aBoard.m_DRCMaxClearance );
    }

    void CheckItem( BOARD_ITEM* aItem )
    {
        checkWidth( aItem );

        if( aItem->Type() == PCB_VIA_T )
            checkAnnular( static_cast<PCB_VIA*>( aItem ) );

        BOX2I reach = aItem->GetBoundingBox();
        reach.Inflate( std::max( { m_clearanceReach, m_margins.clearance, m_margins.edge } ) );

        LSET layers = aItem->GetLayerSet() & LSET::AllCuMask();

        for( PCB_LAYER_ID layer : layers.Seq() )
        {
            if( !flashes( aItem, layer ) )
                continue;

            std::shared_ptr<SHAPE> shape = aItem->GetEffectiveShape( layer );

            for( BOARD_ITEM* other : m_copper )
            {
                // The hole of a pad goes through every layer, whichever ones its copper is on
                const bool drilled = other->Type() == PCB_PAD_T && other->HasHole();

                if( other == aItem || !( drilled || other->IsOnLayer( layer ) ) )
                    continue;

                if( !reach.Intersects( other->GetBoundingBox() ) )
                    continue;

                checkPair( aItem, shape.get(), layer, other );
            }

            checkZones( aItem, layer, reach );
            checkEdges( aItem, layer, shape.get() );
        }

        if( aItem->Type() == PCB_VIA_T )
            checkHoles( aItem );
    }

    std::vector<DRC_HIT> m_hits;

private:
    static bool flashes( BOARD_ITEM* aItem, PCB_LAYER_ID aLayer )
    {
        if( aItem->Type() == PCB_VIA_T )
            return static_cast<PCB_VIA*>( aItem )->FlashLayer( aLayer );

        if( aItem->Type() == PCB_PAD_T )
            return static_cast<PAD*>( aItem )->FlashLayer( aLayer );

        return true;
    }

    int subEpsilon( int aClearance ) const { return std::max( 0, aClearance - m_epsilon ); }

    NETINFO_ITEM* netOf( BOARD_ITEM* aItem ) const
    {
        return aItem->IsConnected() ? static_cast<BOARD_CONNECTED_ITEM*>( aItem )->GetNet() : nullptr;
    }

    void add( const wxString& aKind, std::vector<BOARD_ITEM*> aItems, const VECTOR2I& aAt, int aActual,
              int aRequired )
    {
        std::vector<KIID> ids;

        for( BOARD_ITEM* i : aItems )
            ids.push_back( i->m_Uuid );

        std::sort( ids.begin(), ids.end() );
        std::string key = aKind.ToStdString();

        for( const KIID& id : ids )
            key += "|" + id.AsStdString();

        if( !m_seen.insert( key ).second )
            return;

        m_hits.push_back( { aKind, ids, aAt, aActual, aRequired } );
    }

    void checkWidth( BOARD_ITEM* aItem )
    {
        if( aItem->Type() != PCB_TRACE_T && aItem->Type() != PCB_ARC_T )
            return;

        PCB_TRACK* track = static_cast<PCB_TRACK*>( aItem );
        DRC_CONSTRAINT c = m_drc->EvalRules( TRACK_WIDTH_CONSTRAINT, aItem, nullptr, aItem->GetLayer() );

        if( c.GetSeverity() == RPT_SEVERITY_IGNORE )
            return;

        int actual = track->GetWidth();
        VECTOR2I at = aItem->Type() == PCB_ARC_T ? track->GetStart()
                                                  : ( track->GetStart() + track->GetEnd() ) / 2;

        if( c.Value().HasMin() && actual < c.Value().Min() )
            add( wxS( "min_width" ), { aItem }, at, actual, c.Value().Min() );
        else if( c.Value().HasMax() && actual > c.Value().Max() )
            add( wxS( "min_width" ), { aItem }, at, actual, c.Value().Max() );
    }

    void checkAnnular( PCB_VIA* aVia )
    {
        aVia->Padstack().ForEachUniqueLayer(
                [&]( PCB_LAYER_ID aLayer )
                {
                    if( aVia->IsGhostLayer( aLayer ) )
                        return;

                    DRC_CONSTRAINT c = m_drc->EvalRules( ANNULAR_WIDTH_CONSTRAINT, aVia, nullptr, aLayer );

                    if( c.GetSeverity() == RPT_SEVERITY_IGNORE )
                        return;

                    int width = ( aVia->GetWidth( aLayer ) - aVia->GetDrillValue() ) / 2;
                    bool failMin = c.Value().HasMin() && width < c.Value().Min();
                    bool failMax = c.Value().HasMax() && width > c.Value().Max();

                    if( failMin || failMax )
                    {
                        add( wxS( "annular" ), { aVia }, aVia->GetPosition(), width,
                             failMin ? c.Value().Min() : c.Value().Max() );
                    }
                } );
    }

    /// Copper-to-copper and copper-to-hole, mirroring DRC_TEST_PROVIDER_COPPER_CLEARANCE.
    void checkPair( BOARD_ITEM* aItem, SHAPE* aItemShape, PCB_LAYER_ID aLayer, BOARD_ITEM* aOther )
    {
        BOARD_ITEM*   item = aItem;
        BOARD_ITEM*   other = aOther;
        NETINFO_ITEM* itemNet = netOf( item );
        NETINFO_ITEM* otherNet = netOf( other );
        bool          testClearance = true;
        bool          testShorting = true;

        // The DRC never tests two items of the same net against each other, holes included
        if( aItem->IsConnected() && other->IsConnected()
            && static_cast<BOARD_CONNECTED_ITEM*>( aItem )->GetNetCode()
                       == static_cast<BOARD_CONNECTED_ITEM*>( other )->GetNetCode() )
        {
            return;
        }

        if( other->Type() == PCB_PAD_T && static_cast<PAD*>( other )->IsFreePad() && freePadClaimedBy( aItem, aItemShape, aLayer, other ) )
            return;

        if( itemNet == otherNet )
            testClearance = testShorting = false;

        std::shared_ptr<SHAPE> otherShapeOwner;

        if( other->Type() == PCB_PAD_T )
        {
            PAD* pad = static_cast<PAD*>( other );

            if( !pad->FlashLayer( aLayer ) )
            {
                if( pad->GetAttribute() == PAD_ATTRIB::NPTH )
                    testClearance = testShorting = false;

                otherShapeOwner = pad->GetEffectiveHoleShape( aLayer, HOLE_CLEARANCE_CONSTRAINT );
            }
        }
        else if( other->Type() == PCB_VIA_T )
        {
            PCB_VIA* via = static_cast<PCB_VIA*>( other );

            if( !via->FlashLayer( aLayer ) )
                otherShapeOwner = via->GetEffectiveHoleShape( aLayer, HOLE_CLEARANCE_CONSTRAINT );
        }

        std::shared_ptr<SHAPE> preparedOther;

        if( !otherShapeOwner )
            preparedOther = other->GetEffectiveShape( aLayer );

        SHAPE* itemShape = aItemShape;
        SHAPE* otherShape = otherShapeOwner ? otherShapeOwner.get() : preparedOther.get();

        DRC_CONSTRAINT constraint;
        int            clearance = -1;
        int            actual = 0;
        VECTOR2I       pos;

        if( testClearance || testShorting )
        {
            // Rules see the pair in the order the DRC uses. The hit itself is measured from the checked item:
            // ids are random, so its place would otherwise differ from run to run
            const bool swapped = item->m_Uuid > other->m_Uuid;
            constraint = m_drc->EvalRules( CLEARANCE_CONSTRAINT, swapped ? other : item, swapped ? item : other, aLayer );
            clearance = constraint.GetValue().Min();
        }

        if( constraint.GetSeverity() != RPT_SEVERITY_IGNORE && clearance > 0 )
        {
            if( item->Type() == PCB_TRACE_T && other->Type() == PCB_TRACE_T )
            {
                PCB_TRACK* a = static_cast<PCB_TRACK*>( item );
                PCB_TRACK* b = static_cast<PCB_TRACK*>( other );

                if( OPT_VECTOR2I x = SEG( a->GetStart(), a->GetEnd() ).Intersect( SEG( b->GetStart(), b->GetEnd() ) ) )
                {
                    add( wxS( "crossing" ), { item, other }, *x, 0, clearance );
                    return;
                }
            }

            int effective = std::max( clearance, m_margins.clearance );

            if( itemShape->Collide( otherShape, subEpsilon( effective ), &actual, &pos ) )
            {
                if( ( itemNet && m_drc->IsNetTieExclusion( itemNet->GetNetCode(), aLayer, pos, other ) )
                    || ( otherNet && m_drc->IsNetTieExclusion( otherNet->GetNetCode(), aLayer, pos, item ) ) )
                {
                    // allowed net-tie entry
                }
                else if( actual == 0 && otherNet && testShorting )
                {
                    add( wxS( "short" ), { item, other }, pos, 0, clearance );
                    if( !m_drc->GetReportAllTrackErrors() )
                        return;
                }
                else if( testClearance && actual >= std::max( 0, clearance - m_epsilon ) )
                {
                    add( wxS( "clearance_margin" ), { item, other }, pos, actual, effective );
                }
                else if( testClearance )
                {
                    add( wxS( "clearance" ), { item, other }, pos, actual, clearance );
                    if( !m_drc->GetReportAllTrackErrors() )
                        return;
                }
            }
        }

        std::array<BOARD_ITEM*, 2>   a{ item, other };
        std::array<BOARD_ITEM*, 2>   b{ other, item };
        std::array<NETINFO_ITEM*, 2> bNet{ otherNet, itemNet };
        std::array<SHAPE*, 2>        aShape{ itemShape, otherShape };

        if( !( item->HasHole() || other->HasHole() ) )
            return;

        for( size_t ii = 0; ii < 2; ++ii )
        {
            std::shared_ptr<SHAPE_SEGMENT> hole;

            if( b[ii]->Type() == PCB_VIA_T )
            {
                if( b[ii]->GetLayerSet().Contains( aLayer ) )
                    hole = b[ii]->GetEffectiveHoleShape( aLayer, HOLE_CLEARANCE_CONSTRAINT );
                else
                    continue;
            }
            else if( b[ii]->HasHole() )
            {
                hole = b[ii]->GetEffectiveHoleShape( aLayer, HOLE_CLEARANCE_CONSTRAINT );
            }
            else
            {
                continue;
            }

            int netcode = bNet[ii] ? bNet[ii]->GetNetCode() : 0;

            if( m_drc->IsNetTieExclusion( netcode, aLayer, hole->Centre(), a[ii] ) )
                continue;

            DRC_CONSTRAINT hc = m_drc->EvalRules( HOLE_CLEARANCE_CONSTRAINT, b[ii], a[ii], aLayer );
            int            required = hc.GetValue().Min();

            if( hc.GetSeverity() != RPT_SEVERITY_IGNORE
                && aShape[ii]->Collide( hole.get(), subEpsilon( required ), &actual, &pos ) )
            {
                add( wxS( "hole_clearance" ), { a[ii], b[ii] }, pos, actual, required );
                return;
            }
        }
    }

    /**
     * A pad with no net takes the net of the lowest-id other-net track touching it, as the DRC does.
     * @return true when aItem is that track's net and touches the pad.
     */
    bool freePadClaimedBy( BOARD_ITEM* aItem, SHAPE* aItemShape, PCB_LAYER_ID aLayer, BOARD_ITEM* aPad )
    {
        PAD* pad = static_cast<PAD*>( aPad );

        if( !aItem->IsConnected() )
            return false;

        int  net = static_cast<BOARD_CONNECTED_ITEM*>( aItem )->GetNetCode();
        auto it = m_freePadNets.find( pad );

        if( it == m_freePadNets.end() )
        {
            KIID claimant = niluuid;
            int  claimNet = -1;
            LSET padLayers = ( pad->HasHole() ? LSET::AllCuMask( m_board.GetCopperLayerCount() )
                                              : LSET( pad->GetLayerSet() & LSET::AllCuMask() ) );

            for( PCB_LAYER_ID layer : padLayers.Seq() )
            {
                std::shared_ptr<SHAPE> padShape = pad->GetEffectiveShape( layer );

                for( PCB_TRACK* t : m_board.Tracks() )
                {
                    if( t->GetNetCode() == pad->GetNetCode() || !t->IsOnLayer( layer ) )
                        continue;

                    if( !pad->GetBoundingBox().Intersects( t->GetBoundingBox() ) )
                        continue;

                    if( t->GetEffectiveShape( layer )->Collide( padShape.get() )
                        && ( claimNet < 0 || t->m_Uuid < claimant ) )
                    {
                        claimant = t->m_Uuid;
                        claimNet = t->GetNetCode();
                    }
                }
            }

            it = m_freePadNets.emplace( pad, claimNet ).first;
        }

        if( it->second != net )
            return false;

        std::shared_ptr<SHAPE> padShape = pad->GetEffectiveShape( aLayer );
        return padShape->Collide( aItemShape );
    }

    /// Rule areas are tested by their outline.  Other-net zone fills are not measured; refilling
    /// moves them.
    void checkZones( BOARD_ITEM* aItem, PCB_LAYER_ID aLayer, const BOX2I& aReach )
    {
        NETINFO_ITEM* net = netOf( aItem );
        bool          fills = false;

        for( ZONE* zone : m_zones )
        {
            if( !zone->GetLayerSet().test( aLayer ) || zone->IsTeardropArea() )
                continue;

            if( zone->GetIsRuleArea() )
            {
                bool forbidden = aItem->Type() == PCB_VIA_T ? zone->GetDoNotAllowVias() : zone->GetDoNotAllowTracks();

                if( forbidden && ( aItem->Type() == PCB_VIA_T || aItem->Type() == PCB_TRACE_T
                                   || aItem->Type() == PCB_ARC_T ) )
                {
                    std::shared_ptr<SHAPE> shape = aItem->GetEffectiveShape( aLayer );
                    int                    actual = 0;
                    VECTOR2I               pos;

                    // GetBoardOutline: a footprint's zone is stored relative to the footprint
                    if( zone->GetBoardOutline().Collide( shape.get(), 0, &actual, &pos ) )
                        add( wxS( "keepout" ), { aItem, zone }, pos, 0, 0 );
                }

                continue;
            }

            if( zone->GetNetCode() && net && zone->GetNetCode() == net->GetNetCode() )
                continue;

            if( !aReach.Intersects( zone->GetBoundingBox() ) )
                continue;

            fills = true;
        }

        if( fills )
            m_unchecked.push_back( { "MFG-002", { aItem->m_Uuid }, wxS( "zone fill, refill moves it" ) } );
    }

    void checkEdges( BOARD_ITEM* aItem, PCB_LAYER_ID aLayer, SHAPE* aShape )
    {
        for( BOARD_ITEM* edge : m_edges )
        {
            std::shared_ptr<SHAPE> edgeShape = edge->GetEffectiveShape( Edge_Cuts );
            DRC_CONSTRAINT         c = m_drc->EvalRules( EDGE_CLEARANCE_CONSTRAINT, edge, aItem, UNDEFINED_LAYER );

            if( c.GetSeverity() == RPT_SEVERITY_IGNORE )
                continue;

            int      required = c.GetValue().Min();
            int      actual = 0;
            VECTOR2I pos;

            int effective = std::max( required, m_margins.edge );

            if( aShape->Collide( edgeShape.get(), std::max( 0, effective - m_epsilon ), &actual, &pos ) )
            {
                if( actual >= std::max( 0, required - m_epsilon ) )
                {
                    add( wxS( "edge_margin" ), { edge, aItem }, pos, actual, effective );
                    continue;
                }

                add( wxS( "edge" ), { edge, aItem }, pos, actual, required );

                // The DRC keeps every edge hit for tracks, one for anything else
                if( aItem->Type() != PCB_TRACE_T && aItem->Type() != PCB_ARC_T )
                    return;
            }
        }
    }

    /// Via drill against every other drilled hole, mirroring DRC_TEST_PROVIDER_HOLE_TO_HOLE.
    void checkHoles( BOARD_ITEM* aVia )
    {
        PCB_VIA* via = static_cast<PCB_VIA*>( aVia );

        if( via->GetViaType() == VIATYPE::MICROVIA )
            return;

        std::shared_ptr<SHAPE_SEGMENT> hole = via->GetEffectiveHoleShape( UNDEFINED_LAYER, HOLE_TO_HOLE_CONSTRAINT );
        BOX2I                          reach = via->GetBoundingBox();
        reach.Inflate( m_holeReach );

        for( BOARD_ITEM* other : m_copper )
        {
            if( other == aVia || ( other->Type() != PCB_VIA_T && other->Type() != PCB_PAD_T ) )
                continue;

            if( other->Type() == PCB_PAD_T && !other->HasHole() )
                continue;

            if( !reach.Intersects( other->GetBoundingBox() ) )
                continue;

            if( other->Type() == PCB_VIA_T )
            {
                LSET shared = ( via->GetLayerSet() & LSET::AllCuMask() ) & other->GetLayerSet();

                if( shared.none() )
                    continue;
            }

            std::shared_ptr<SHAPE_SEGMENT> otherHole = other->GetEffectiveHoleShape( UNDEFINED_LAYER, HOLE_TO_HOLE_CONSTRAINT );

            if( ( hole->GetCenter() - otherHole->GetCenter() ).SquaredEuclideanNorm() < SEG::Square( m_epsilon ) )
                continue;   // co-located holes are a separate DRC code

            int actual = hole->GetSeg().Distance( otherHole->GetSeg() );
            actual = std::max( 0, actual - hole->GetWidth() / 2 - otherHole->GetWidth() / 2 );

            DRC_CONSTRAINT c = m_drc->EvalRules( HOLE_TO_HOLE_CONSTRAINT, aVia, other, UNDEFINED_LAYER );
            int            required = c.GetValue().Min();

            if( c.GetSeverity() != RPT_SEVERITY_IGNORE && required >= 0
                && actual < std::max( 0, required - m_epsilon ) )
            {
                add( wxS( "hole_to_hole" ), { aVia, other }, hole->GetCenter(), actual, required );
            }
            else if( actual < std::max( 0, m_margins.holeToHole - m_epsilon ) )
            {
                add( wxS( "hole_to_hole_margin" ), { aVia, other }, hole->GetCenter(), actual, m_margins.holeToHole );
            }
        }
    }

    BOARD&                 m_board;
    BOARD_DESIGN_SETTINGS& m_bds;
    DRC_ENGINE*            m_drc;
    std::vector<UNCHECKED>& m_unchecked;
    int                    m_epsilon;
    CHECK_MARGINS          m_margins;
    int                    m_holeReach = 0;
    int                    m_clearanceReach = 0;
    std::vector<BOARD_ITEM*> m_copper;
    std::vector<BOARD_ITEM*> m_edges;
    std::vector<ZONE*>       m_zones;
    std::set<std::string>    m_seen;
    std::map<PAD*, int>      m_freePadNets;
};

} // namespace


std::vector<DRC_HIT> CheckItems( BOARD& aBoard, const std::vector<BOARD_ITEM*>& aItems,
                                 std::vector<UNCHECKED>& aUnchecked, const CHECK_MARGINS& aMargins )
{
    CHECKER checker( aBoard, aUnchecked, aMargins );

    for( BOARD_ITEM* item : aItems )
        checker.CheckItem( item );

    return checker.m_hits;
}
