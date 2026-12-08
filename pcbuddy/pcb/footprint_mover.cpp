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

#include "footprint_mover.h"

#include <board.h>
#include <board_commit.h>
#include <footprint.h>
#include <pad.h>
#include <pcb_track.h>
#include <zone.h>
#include <router/pns_kicad_iface.h>
#include <router/pns_router.h>
#include <router/pns_routing_settings.h>
#include <router/pns_solid.h>

#include <pcbuddy/core/proposal.h>
#include <pcbuddy/pcb/pcb_tools.h>

#include <algorithm>
#include <deque>
#include <map>
#include <optional>
#include <set>


namespace
{

/**
 * Router interface that stages its result in a caller-owned commit and needs no view or tool.
 */
class COMMIT_PNS_IFACE : public PNS_KICAD_IFACE
{
public:
    explicit COMMIT_PNS_IFACE( BOARD_COMMIT& aCommit ) : m_target( aCommit ) {}

    void EraseView() override {}
    bool IsAnyLayerVisible( const PNS_LAYER_RANGE& aLayer ) const override { return true; }
    bool IsItemVisible( const PNS::ITEM* aItem ) const override { return true; }
    void HideItem( PNS::ITEM* aItem ) override {}
    void DisplayItem( const PNS::ITEM* aItem, int aClearance, bool aEdit = false,
                      int aFlags = 0 ) override {}
    void DisplayPathLine( const SHAPE_LINE_CHAIN& aLine, int aImportance ) override {}
    void DisplayRatline( const SHAPE_LINE_CHAIN& aRatline, PNS::NET_HANDLE aNet ) override {}
    EDA_UNITS GetUnits() const override { return EDA_UNITS::MM; }

    void AddItem( PNS::ITEM* aItem ) override
    {
        if( BOARD_CONNECTED_ITEM* boardItem = createBoardItem( aItem ) )
        {
            aItem->SetParent( boardItem );
            boardItem->ClearFlags();
            m_target.Add( boardItem );
        }
    }

    void UpdateItem( PNS::ITEM* aItem ) override { modifyBoardItem( aItem, m_target ); }

    void RemoveItem( PNS::ITEM* aItem ) override
    {
        BOARD_ITEM* parent = aItem->Parent();

        if( aItem->OfKind( PNS::ITEM::SOLID_T ) && parent && parent->Type() == PCB_PAD_T )
        {
            m_fpOffsets[static_cast<PAD*>( parent )].p_old =
                    static_cast<PNS::SOLID*>( aItem )->Pos();
            return;
        }

        if( parent )
            m_target.Remove( parent );
    }

    void Commit() override
    {
        std::set<FOOTPRINT*> moved;

        for( const auto& [pad, offset] : m_fpOffsets )
        {
            FOOTPRINT* fp = pad->GetParentFootprint();

            if( !fp || !moved.insert( fp ).second )
                continue;

            m_target.Modify( fp );
            fp->SetPosition( fp->GetPosition() + offset.p_new - offset.p_old );
        }

        m_fpOffsets.clear();
    }

private:
    BOARD_COMMIT& m_target;
};


bool tryRouterDrag( BOARD& aBoard, FOOTPRINT& aFp, const VECTOR2I& aNewPos, BOARD_COMMIT& aCommit )
{
    COMMIT_PNS_IFACE       iface( aCommit );
    PNS::ROUTER            router;
    PNS::ROUTING_SETTINGS  settings( nullptr, "" );

    settings.SetMode( PNS::RM_Shove );
    iface.SetBoard( &aBoard );
    router.SetInterface( &iface );
    router.LoadSettings( &settings );
    router.ClearWorld();
    router.SyncWorld();

    PNS::ITEM_SET items;

    for( PAD* pad : aFp.Pads() )
    {
        for( PNS::ITEM* solid : router.GetWorld()->FindItemsByParent( pad ) )
            items.Add( solid );
    }

    if( items.Empty() )
        return false;

    const VECTOR2I start = aFp.GetPosition();

    if( !router.StartDragging( start, items, PNS::DM_COMPONENT ) )
        return false;

    if( !router.Move( aNewPos, nullptr ) || !router.FixRoute( aNewPos, nullptr, false, false ) )
    {
        router.StopRouting();
        return false;
    }

    return aFp.GetPosition() == aNewPos;
}


bool isTrack( const BOARD_ITEM* aItem )
{
    return aItem->Type() == PCB_TRACE_T || aItem->Type() == PCB_ARC_T;
}


/**
 * True when a via still holds copper besides aRemoved: a pad, a same-net zone fill, or two or more
 * other tracks.  With exactly one other track and nothing else, that track is returned in aOnly.
 */
bool viaHeld( BOARD& aBoard, PCB_VIA* aVia, const std::set<PCB_TRACK*>& aRemoved, PCB_TRACK** aOnly )
{
    const VECTOR2I at = aVia->GetPosition();
    int            tracks = 0;

    for( PCB_TRACK* t : aBoard.Tracks() )
    {
        if( t == aVia || aRemoved.count( t ) || !isTrack( t ) || !aVia->IsOnLayer( t->GetLayer() ) )
            continue;

        if( aVia->HitTest( t->GetStart() ) || aVia->HitTest( t->GetEnd() ) )
        {
            tracks++;
            *aOnly = t;
        }
    }

    for( FOOTPRINT* fp : aBoard.Footprints() )
    {
        for( PAD* pad : fp->Pads() )
        {
            if( pad->GetNetCode() == aVia->GetNetCode() && pad->HitTest( at ) )
                return true;
        }
    }

    for( ZONE* zone : aBoard.Zones() )
    {
        if( zone->GetIsRuleArea() || zone->GetNetCode() != aVia->GetNetCode() )
            continue;

        for( PCB_LAYER_ID layer : zone->GetLayerSet().Seq() )
        {
            if( aVia->IsOnLayer( layer ) && zone->HitTestFilledArea( layer, at ) )
                return true;
        }
    }

    if( tracks != 1 )
        *aOnly = nullptr;

    return tracks >= 2;
}


/// True when something other than the tracks being removed holds this point.
bool isAnchored( BOARD& aBoard, const VECTOR2I& aPt, PCB_LAYER_ID aLayer,
                 const std::set<PCB_TRACK*>& aRemoved, PCB_TRACK** aOnlyNeighbour, PCB_TRACK*& aViaBehind )
{
    int        others = 0;
    PCB_TRACK* last = nullptr;

    for( PCB_TRACK* t : aBoard.Tracks() )
    {
        if( aRemoved.count( t ) )
            continue;

        if( t->Type() == PCB_VIA_T )
        {
            if( t->IsOnLayer( aLayer ) && t->HitTest( aPt ) )
            {
                // A via held only by this chain is dead copper too: it goes, and so does a single
                // track behind it, which is now a stub
                PCB_TRACK* behind = nullptr;

                if( viaHeld( aBoard, static_cast<PCB_VIA*>( t ), aRemoved, &behind ) )
                    return true;

                *aOnlyNeighbour = t;
                aViaBehind = behind;
                return false;
            }

            continue;
        }

        if( t->GetLayer() == aLayer && ( t->GetStart() == aPt || t->GetEnd() == aPt ) )
        {
            others++;
            last = t;
        }
    }

    for( FOOTPRINT* fp : aBoard.Footprints() )
    {
        for( PAD* pad : fp->Pads() )
        {
            if( pad->IsOnLayer( aLayer ) && pad->HitTest( aPt, 0, aLayer ) )
                return true;
        }
    }

    *aOnlyNeighbour = ( others == 1 ) ? last : nullptr;
    return others != 1;
}


/// Unlocked tracks and vias of other nets that the pads of aFp, where it now is, would hit.
std::set<PCB_TRACK*> underPads( const BOARD& aBoard, const FOOTPRINT& aFp )
{
    std::set<PCB_TRACK*> hit;

    for( PCB_TRACK* t : aBoard.Tracks() )
    {
        if( t->IsLocked() )
            continue;

        for( const PAD* pad : aFp.Pads() )
        {
            if( pad->GetNetCode() == t->GetNetCode() )
                continue;

            for( PCB_LAYER_ID layer : LSET( pad->GetLayerSet() & t->GetLayerSet() ).CuStack() )
            {
                if( pad->GetEffectiveShape( layer )->Collide( t->GetEffectiveShape( layer ).get(),
                                                              t->GetOwnClearance( layer ) ) )
                {
                    hit.insert( t );
                    break;
                }
            }
        }
    }

    return hit;
}


MOVE_RESULT fallbackMove( BOARD& aBoard, FOOTPRINT& aFp, const VECTOR2I& aNewPos,
                          const EDA_ANGLE& aNewAngle, BOARD_COMMIT& aCommit )
{
    // Tracks ending on the footprint's pads, found before the pads move
    std::set<PCB_TRACK*> removed;

    for( PCB_TRACK* t : aBoard.Tracks() )
    {
        if( !isTrack( t ) )
            continue;

        for( PAD* pad : aFp.Pads() )
        {
            if( pad->HitTest( t->GetStart(), 0, t->GetLayer() )
                || pad->HitTest( t->GetEnd(), 0, t->GetLayer() ) )
            {
                removed.insert( t );
                break;
            }
        }
    }

    aCommit.Modify( &aFp );
    aFp.SetPosition( aNewPos );
    aFp.SetOrientation( aNewAngle );

    // Copper the pads landed on would short them
    std::set<PCB_TRACK*> covered = underPads( aBoard, aFp );
    removed.insert( covered.begin(), covered.end() );

    // Follow each removed track's free end and remove what is left hanging
    std::deque<PCB_TRACK*> queue( removed.begin(), removed.end() );

    while( !queue.empty() )
    {
        PCB_TRACK* t = queue.front();
        queue.pop_front();

        for( const VECTOR2I& pt : { t->GetStart(), t->GetEnd() } )
        {
            PCB_TRACK* next = nullptr;
            PCB_TRACK* behind = nullptr;

            if( t->Type() == PCB_VIA_T || isAnchored( aBoard, pt, t->GetLayer(), removed, &next, behind ) || !next )
                continue;

            if( removed.insert( next ).second && isTrack( next ) )
                queue.push_back( next );

            if( behind && removed.insert( behind ).second )
                queue.push_back( behind );
        }
    }

    for( PCB_TRACK* t : removed )
        aCommit.Remove( t );

    MOVE_RESULT result;
    result.outcome = MOVE_OUTCOME::FALLBACK_UNROUTED;
    result.removedTracks = static_cast<int>( removed.size() );
    result.message = wxString::Format( wxS( "Moved %s; removed %d tracks and vias left hanging or under its pads, left unrouted" ),
                                       aFp.GetReference(), result.removedTracks );
    return result;
}


constexpr double NO_COURTYARD_MARGIN_MM = 0.25; ///< around pads and graphics when there is no courtyard
constexpr double FREE_STEP_MM = 0.25;           ///< grid of the nearest-free-position search
constexpr double FREE_RADIUS_MM = 20.0;         ///< how far that search looks


/// aShape, owned by aFp, after aFp moves to aPos and turns to aAngle.
SHAPE_POLY_SET placed( SHAPE_POLY_SET aShape, const FOOTPRINT& aFp, const VECTOR2I& aPos, const EDA_ANGLE& aAngle )
{
    aShape.Rotate( aAngle - aFp.GetOrientation(), aFp.GetPosition() );
    aShape.Move( aPos - aFp.GetPosition() );
    return aShape;
}


/// True when the two shapes share area; shapes that only touch do not overlap.
bool shapesOverlap( const SHAPE_POLY_SET& aA, const SHAPE_POLY_SET& aB )
{
    if( !aA.BBox().Intersects( aB.BBox() ) )
        return false;

    SHAPE_POLY_SET common = aA;
    common.BooleanIntersection( aB );
    return common.OutlineCount() > 0 && common.Area() > 0;
}


wxString mmPoint( const VECTOR2I& aAt )
{
    return wxString::Format( wxS( "(%.3f, %.3f) mm" ), pcbIUScale.IUTomm( aAt.x ), pcbIUScale.IUTomm( aAt.y ) );
}

} // namespace


SHAPE_POLY_SET FootprintKeepout( const FOOTPRINT& aFp )
{
    const SHAPE_POLY_SET& courtyard = aFp.GetCourtyard( aFp.IsFlipped() ? B_CrtYd : F_CrtYd );

    if( courtyard.OutlineCount() > 0 )
        return courtyard;

    BOX2I box = aFp.GetBoundingBox( false );
    box.Inflate( pcbIUScale.mmToIU( NO_COURTYARD_MARGIN_MM ) );

    SHAPE_POLY_SET poly;
    poly.NewOutline();
    poly.Append( box.GetLeft(), box.GetTop() );
    poly.Append( box.GetRight(), box.GetTop() );
    poly.Append( box.GetRight(), box.GetBottom() );
    poly.Append( box.GetLeft(), box.GetBottom() );
    return poly;
}


wxString CheckPlacement( BOARD& aBoard, const std::vector<PLACEMENT>& aPlan )
{
    SHAPE_POLY_SET outline;
    bool           hasOutline = aBoard.GetBoardPolygonOutlines( outline, false ) && outline.OutlineCount() > 0;

    // Every footprint's keep-out where it will be once the plan is done
    std::map<const FOOTPRINT*, SHAPE_POLY_SET> keep;

    for( FOOTPRINT* fp : aBoard.Footprints() )
        keep[fp] = FootprintKeepout( *fp );

    for( const PLACEMENT& p : aPlan )
        keep[p.fp] = placed( keep[p.fp], *p.fp, p.pos, p.angle );

    wxString msg;

    for( const PLACEMENT& p : aPlan )
    {
        SHAPE_POLY_SET own = FootprintKeepout( *p.fp );
        SHAPE_POLY_SET pads;

        for( PAD* pad : p.fp->Pads() )
        {
            BOX2I box = pad->GetBoundingBox();
            pads.NewOutline();
            pads.Append( box.GetLeft(), box.GetTop() );
            pads.Append( box.GetRight(), box.GetTop() );
            pads.Append( box.GetRight(), box.GetBottom() );
            pads.Append( box.GetLeft(), box.GetBottom() );
        }

        // Refs aPos would overlap; aOutside says whether the pads would leave the outline
        auto hits = [&]( const VECTOR2I& aPos, bool& aOutside )
        {
            SHAPE_POLY_SET at = placed( own, *p.fp, aPos, p.angle );
            wxArrayString  refs;

            for( FOOTPRINT* fp : aBoard.Footprints() )
            {
                if( fp != p.fp && fp->IsFlipped() == p.fp->IsFlipped() && shapesOverlap( at, keep[fp] ) )
                    refs.Add( fp->GetReference() );
            }

            aOutside = false;

            if( hasOutline )
            {
                SHAPE_POLY_SET padsAt = placed( pads, *p.fp, aPos, p.angle );

                for( auto it = padsAt.CIterate(); it && !aOutside; it++ )
                    aOutside = !outline.Contains( *it );
            }

            return refs;
        };

        bool          outside = false;
        wxArrayString refs = hits( p.pos, outside );

        if( refs.empty() && !outside )
            continue;

        msg << p.fp->GetReference() << wxS( " at " ) << mmPoint( p.pos ) << wxS( ":" );

        if( !refs.empty() )
            msg << wxS( " courtyard overlaps " ) << wxJoin( refs, ',' ) << wxS( ";" );

        if( outside )
            msg << wxS( " pads outside the board outline;" );

        // Nearest grid spot, by distance from the asked position, where nothing collides
        int                   step = pcbIUScale.mmToIU( FREE_STEP_MM );
        int                   n = KiROUND( FREE_RADIUS_MM / FREE_STEP_MM );
        std::vector<VECTOR2I> offsets;

        for( int i = -n; i <= n; ++i )
        {
            for( int j = -n; j <= n; ++j )
            {
                if( i * i + j * j <= n * n )
                    offsets.emplace_back( i * step, j * step );
            }
        }

        std::stable_sort( offsets.begin(), offsets.end(),
                          []( const VECTOR2I& a, const VECTOR2I& b ) { return a.SquaredEuclideanNorm() < b.SquaredEuclideanNorm(); } );

        std::optional<VECTOR2I> free;

        for( const VECTOR2I& v : offsets )
        {
            if( hits( p.pos + v, outside ).empty() && !outside )
            {
                free = p.pos + v;
                break;
            }
        }

        if( free )
            msg << wxS( " nearest free position " ) << mmPoint( *free ) << wxS( ". " );
        else
            msg << wxString::Format( wxS( " no free position within %g mm. " ), FREE_RADIUS_MM );
    }

    return msg.Trim();
}


MOVE_RESULT MoveFootprint( BOARD& aBoard, FOOTPRINT& aFp, const VECTOR2I& aNewPos,
                           const EDA_ANGLE& aNewAngle, BOARD_COMMIT& aCommit )
{
    // Already there: a zero-length drag fails, and the fallback would unroute the part for nothing
    if( aFp.GetPosition() == aNewPos && ( aNewAngle - aFp.GetOrientation() ).Normalize().IsZero() )
    {
        MOVE_RESULT result;
        result.outcome = MOVE_OUTCOME::DRAGGED;
        result.message = aFp.GetReference() + wxS( " is already there" );
        return result;
    }

    // The drag does not see copper under the pads' new places
    FOOTPRINT probe( aFp );
    probe.SetPosition( aNewPos );

    // The router only translates footprints
    if( aFp.GetOrientation() == aNewAngle && underPads( aBoard, probe ).empty()
        && tryRouterDrag( aBoard, aFp, aNewPos, aCommit ) )
    {
        MOVE_RESULT result;
        result.outcome = MOVE_OUTCOME::DRAGGED;
        result.message = wxString::Format( wxS( "Dragged %s with its tracks" ),
                                           aFp.GetReference() );
        return result;
    }

    return fallbackMove( aBoard, aFp, aNewPos, aNewAngle, aCommit );
}


namespace
{

/// Run aChange on the session's commit and push it, recording for Reject what it touched.
MOVE_RESULT recorded( PCB_EDIT_SESSION& aSession, FOOTPRINT& aFp,
                      const std::function<MOVE_RESULT( BOARD_COMMIT& )>& aChange )
{
    BOARD& board = *aSession.board;

    if( aFp.IsLocked() )
    {
        MOVE_RESULT locked;
        locked.outcome = MOVE_OUTCOME::FAILED;
        locked.message = aFp.GetReference() + wxS( " is locked; unlock it with lock_footprint first" );
        return locked;
    }

    // What a move can touch is the footprint and the copper of its nets; snapshot them before
    std::vector<BOARD_ITEM*> touched = { &aFp };

    if( aSession.proposal )
    {
        std::set<int> nets;

        for( PAD* pad : aFp.Pads() )
            nets.insert( pad->GetNetCode() );

        for( PCB_TRACK* t : board.Tracks() )
        {
            if( nets.count( t->GetNetCode() ) )
                touched.push_back( t );
        }

        // Earlier calls' records stay; only what this call adds can be taken back
        std::vector<BOARD_ITEM*> fresh;

        for( BOARD_ITEM* item : touched )
        {
            if( !aSession.proposal->Contains( item->m_Uuid ) )
                fresh.push_back( item );
        }

        // The footprint is named; the copper that follows it is "track of J2", not "J2"
        for( BOARD_ITEM* item : fresh )
            aSession.proposal->Record( item, CHT_MODIFY,
                                       item == &aFp ? aFp.GetReference() : wxS( "track of " ) + aFp.GetReference() );

        touched = fresh;
    }

    BOARD_COMMIT& commit = aSession.commit();
    MOVE_RESULT   result = aChange( commit );

    if( result.outcome == MOVE_OUTCOME::FAILED )
    {
        if( aSession.proposal )
        {
            for( BOARD_ITEM* item : touched )
                aSession.proposal->Release( item->m_Uuid );
        }

        return result;
    }

    if( aSession.proposal )
    {
        // Keep what the move really changed; staged removals and additions fix the record
        std::map<EDA_ITEM*, int> staged;

        for( const auto& [item, type] : commit.StagedItems() )
            staged[item] = type & CHT_TYPE;

        for( BOARD_ITEM* item : touched )
        {
            auto it = staged.find( item );

            if( it == staged.end() )
                aSession.proposal->Drop( item->m_Uuid );
            else if( it->second == CHT_REMOVE )
                aSession.proposal->Record( item, CHT_REMOVE, wxEmptyString );
        }

        for( const auto& [item, type] : staged )
        {
            if( type == CHT_ADD )
                aSession.proposal->Record( item, CHT_ADD, wxS( "track of " ) + aFp.GetReference() );

            else if( type == CHT_REMOVE && !aSession.proposal->Contains( item->m_Uuid ) )
                aSession.proposal->Record( item, CHT_REMOVE, wxS( "cleared for " ) + aFp.GetReference() );

            // Copper of other nets the router shoved aside was not snapshot before the move
            else if( type == CHT_MODIFY && !aSession.proposal->Contains( item->m_Uuid ) && commit.StagedCopy( item ) )
                aSession.proposal->Record( item, CHT_MODIFY, wxS( "shoved by " ) + aFp.GetReference(),
                                           commit.StagedCopy( item ) );
        }
    }

    aSession.push();
    return result;
}

} // namespace


MOVE_RESULT MoveFootprintRecorded( PCB_EDIT_SESSION& aSession, FOOTPRINT& aFp, const VECTOR2I& aNewPos,
                                   const EDA_ANGLE& aNewAngle )
{
    return recorded( aSession, aFp,
                     [&]( BOARD_COMMIT& aCommit )
                     { return MoveFootprint( *aSession.board, aFp, aNewPos, aNewAngle, aCommit ); } );
}


MOVE_RESULT FlipFootprintRecorded( PCB_EDIT_SESSION& aSession, FOOTPRINT& aFp )
{
    return recorded( aSession, aFp,
                     [&]( BOARD_COMMIT& aCommit )
                     {
                         // "Moving" it nowhere removes the tracks on its pads, which the flip strands
                         MOVE_RESULT result = fallbackMove( *aSession.board, aFp, aFp.GetPosition(),
                                                            aFp.GetOrientation(), aCommit );
                         aFp.Flip( aFp.GetPosition(), FLIP_DIRECTION::LEFT_RIGHT );

                         // The mirrored pads may sit on other copper
                         for( PCB_TRACK* t : underPads( *aSession.board, aFp ) )
                         {
                             if( !aCommit.GetStatus( t ) )
                             {
                                 aCommit.Remove( t );
                                 result.removedTracks++;
                             }
                         }

                         return result;
                     } );
}
