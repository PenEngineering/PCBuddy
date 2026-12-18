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

#include <pcbuddy/pcb/placement_tools.h>

#include <board.h>
#include <footprint.h>
#include <geometry/shape_poly_set.h>
#include <pad.h>
#include <pcb_track.h>
#include <trigo.h>

#include <pcbuddy/agent/tool_registry.h>
#include <pcbuddy/pcb/footprint_mover.h>
#include <pcbuddy/pcb/net_roles.h>
#include <pcbuddy/pcb/rules/rule_common.h>

#include <algorithm>
#include <climits>
#include <cmath>
#include <map>
#include <set>

using json = nlohmann::json;


namespace
{

constexpr double DEFAULT_GAP_MM = 0.5;          ///< between arranged keep-outs when no pitch is given
constexpr double SEARCH_STEP_MM = 0.1;          ///< place_decoupling candidate grid
constexpr size_t LIST_CAP = 100;


int iu( double aMm )
{
    return pcbIUScale.mmToIU( aMm );
}


double mmOf( double aIU )
{
    return std::round( pcbIUScale.IUTomm( aIU ) * 1000.0 ) / 1000.0;
}


json pointJson( const VECTOR2I& aAt )
{
    return { { "x_mm", mmOf( aAt.x ) }, { "y_mm", mmOf( aAt.y ) } };
}


std::string refOf( const FOOTPRINT& aFp )
{
    return aFp.GetReference().ToStdString();
}


std::string padName( const PAD& aPad )
{
    return refOf( *aPad.GetParentFootprint() ) + "." + aPad.GetNumber().ToStdString();
}


FOOTPRINT& findRef( BOARD& aBoard, const std::string& aRef )
{
    FOOTPRINT* fp = aBoard.FindFootprintByReference( wxString::FromUTF8( aRef ) );

    if( !fp )
        throw TOOL_ERROR( "no footprint " + aRef );

    return *fp;
}


/// The footprints named in aArgs["refs"], in order; at least aMin, no repeats.
std::vector<FOOTPRINT*> refsOf( BOARD& aBoard, const json& aArgs, size_t aMin )
{
    std::vector<FOOTPRINT*> out;

    for( const json& r : aArgs.at( "refs" ) )
    {
        FOOTPRINT* fp = &findRef( aBoard, r.get<std::string>() );

        if( std::find( out.begin(), out.end(), fp ) != out.end() )
            throw TOOL_ERROR( "footprint " + refOf( *fp ) + " is listed twice" );

        out.push_back( fp );
    }

    if( out.size() < aMin )
        throw TOOL_ERROR( "refs needs at least " + std::to_string( aMin ) + " footprints" );

    return out;
}


BOX2I keepBox( const FOOTPRINT& aFp )
{
    return FootprintKeepout( aFp ).BBox();
}


/// Board sides, indexed counter-clockwise on screen so a +90 degree footprint turn is +1.
const char* const SIDE_NAMES[4] = { "right", "up", "left", "down" };


/**
 * The side a connector's plug opening faces, as a SIDE_NAMES index, or -1 when unclear.
 *
 * A right-angle connector has its SMD signal pads at the rear and its body reaching forward
 * to the opening, so the opening is the way from the pads' centroid to the keep-out's centre.
 * Vertical or symmetric parts, whose pads sit near the centre, return -1.
 */
int connectorOpening( const FOOTPRINT& aFp )
{
    VECTOR2D sum;
    int      n = 0;

    for( PAD* pad : aFp.Pads() )
    {
        if( pad->GetAttribute() == PAD_ATTRIB::SMD )
        {
            sum += VECTOR2D( pad->GetPosition() );
            ++n;
        }
    }

    if( n == 0 )
        return -1;

    BOX2I    box = keepBox( aFp );
    VECTOR2D v = VECTOR2D( box.Centre() ) - sum / n;

    // The offset must be a clear share of the body along its axis
    if( std::abs( v.x ) >= std::abs( v.y ) )
        return std::abs( v.x ) < 0.2 * box.GetWidth() ? -1 : ( v.x > 0 ? 0 : 2 );

    return std::abs( v.y ) < 0.2 * box.GetHeight() ? -1 : ( v.y < 0 ? 1 : 3 );
}


/// Strict overlap: boxes that only touch do not overlap.
bool boxesOverlap( const BOX2I& aA, const BOX2I& aB )
{
    return aA.GetLeft() < aB.GetRight() && aB.GetLeft() < aA.GetRight() && aA.GetTop() < aB.GetBottom()
           && aB.GetTop() < aA.GetBottom();
}


/// aBox, owned by a footprint anchored at aFrom, after the footprint moves to aTo and turns by aTurn.
BOX2I boxAfter( const BOX2I& aBox, const VECTOR2I& aFrom, const VECTOR2I& aTo, const EDA_ANGLE& aTurn )
{
    VECTOR2I corners[4] = { aBox.GetOrigin(), VECTOR2I( aBox.GetRight(), aBox.GetTop() ), aBox.GetEnd(),
                            VECTOR2I( aBox.GetLeft(), aBox.GetBottom() ) };
    BOX2I    out;

    for( int i = 0; i < 4; ++i )
    {
        VECTOR2I p = corners[i] - aFrom;
        RotatePoint( p, aTurn );

        if( i == 0 )
            out = BOX2I( p + aTo );
        else
            out.Merge( p + aTo );
    }

    return out;
}


/// Keep-out boxes of the footprints on aSide, skipping aSkip.
std::vector<BOX2I> obstacles( BOARD& aBoard, bool aFlipped, const std::set<const FOOTPRINT*>& aSkip )
{
    std::vector<BOX2I> out;

    for( FOOTPRINT* fp : aBoard.Footprints() )
    {
        if( fp->IsFlipped() == aFlipped && !aSkip.count( fp ) )
            out.push_back( keepBox( *fp ) );
    }

    return out;
}


bool blocked( const BOX2I& aBox, const std::vector<BOX2I>& aObstacles )
{
    return std::any_of( aObstacles.begin(), aObstacles.end(),
                        [&]( const BOX2I& o ) { return boxesOverlap( aBox, o ); } );
}


/// The room chip pins on aSide need to get out: each pad's box stretched 1 mm away from its part,
/// except pads on a net of aFor, which it connects to.
std::vector<BOX2I> pinExits( BOARD& aBoard, const FOOTPRINT& aFor )
{
    std::vector<BOX2I> out;
    int                len = pcbIUScale.mmToIU( 1.0 );

    for( FOOTPRINT* fp : aBoard.Footprints() )
    {
        if( fp->IsFlipped() != aFor.IsFlipped() || fp == &aFor || fp->Pads().size() <= 2 )
            continue;

        VECTOR2I centre = keepBox( *fp ).Centre();

        for( PAD* pad : fp->Pads() )
        {
            BOX2I    box = pad->GetBoundingBox();
            VECTOR2I d = pad->GetPosition() - centre;
            bool     ownNet = std::any_of( aFor.Pads().begin(), aFor.Pads().end(),
                                           [&]( PAD* p ) { return p->GetNetCode() == pad->GetNetCode(); } );

            // A pad over the middle of its part has no side to leave by
            if( ownNet || box.Contains( centre ) )
                continue;

            BOX2I moved = box;
            moved.Move( std::abs( d.x ) > std::abs( d.y ) ? VECTOR2I( d.x > 0 ? len : -len, 0 )
                                                          : VECTOR2I( 0, d.y > 0 ? len : -len ) );
            box.Merge( moved );
            out.push_back( box );
        }
    }

    return out;
}


/// Two footprints on the same side whose keep-outs share area.
bool keepoutsOverlap( const FOOTPRINT& aA, const FOOTPRINT& aB )
{
    if( aA.IsFlipped() != aB.IsFlipped() )
        return false;

    SHAPE_POLY_SET a = FootprintKeepout( aA );
    SHAPE_POLY_SET b = FootprintKeepout( aB );

    if( !boxesOverlap( a.BBox(), b.BBox() ) )
        return false;

    a.BooleanIntersection( b );
    return a.OutlineCount() > 0 && a.Area() > 0;
}


bool isPowerNet( const BOARD& aBoard, const PAD& aPad )
{
    return aPad.GetNet() && aPad.GetNetCode() > 0 && NetRole( aBoard, *aPad.GetNet() ) == NET_ROLE::POWER;
}


/// The pad nearest aFrom on aFrom's net that belongs to a footprint other than a decoupling cap.
PAD* nearestIcPin( BOARD& aBoard, const PAD& aFrom )
{
    PAD*   best = nullptr;
    double bestDist = 0;

    for( FOOTPRINT* fp : aBoard.Footprints() )
    {
        if( fp == aFrom.GetParentFootprint() || IsDecouplingCap( *fp ) )
            continue;

        for( PAD* pad : fp->Pads() )
        {
            double d = ( pad->GetPosition() - aFrom.GetPosition() ).EuclideanNorm();

            if( pad->GetNetCode() == aFrom.GetNetCode() && ( !best || d < bestDist ) )
            {
                best = pad;
                bestDist = d;
            }
        }
    }

    return best;
}


/// The cap's pad on aNetCode, or null.
PAD* padOnNet( FOOTPRINT& aFp, int aNetCode )
{
    for( PAD* pad : aFp.Pads() )
    {
        if( pad->GetNetCode() == aNetCode )
            return pad;
    }

    return nullptr;
}


double dist( const VECTOR2I& aA, const VECTOR2I& aB )
{
    return ( aA - aB ).EuclideanNorm();
}


json moveJson( FOOTPRINT& aFp, const MOVE_RESULT& aResult )
{
    return { { "ref", refOf( aFp ) },
             { "at", pointJson( aFp.GetPosition() ) },
             { "rotation_deg", aFp.GetOrientationDegrees() },
             { "outcome", aResult.outcome == MOVE_OUTCOME::DRAGGED ? "dragged" : "fallback_unrouted" },
             { "removed_tracks", aResult.removedTracks } };
}


/// Throw, moving nothing, when CheckPlacement refuses aPlan and aArgs does not allow overlaps.
void refuseBlocked( BOARD& aBoard, const std::vector<PLACEMENT>& aPlan, const json& aArgs )
{
    if( aArgs.value( "allow_overlap", false ) )
        return;

    wxString refused = CheckPlacement( aBoard, aPlan );

    if( !refused.empty() )
        throw TOOL_ERROR( "refused, nothing was moved: " + refused.ToStdString() + " Pass allow_overlap: true to move anyway." );
}


/// Grid offsets within aRadius, nearest first.
std::vector<VECTOR2I> searchOffsets( int aRadius )
{
    int                   step = iu( SEARCH_STEP_MM );
    int                   n = aRadius / step;
    std::vector<VECTOR2I> out;

    for( int i = -n; i <= n; ++i )
    {
        for( int j = -n; j <= n; ++j )
        {
            VECTOR2I v( i * step, j * step );

            if( v.EuclideanNorm() <= aRadius )
                out.push_back( v );
        }
    }

    std::stable_sort( out.begin(), out.end(),
                      []( const VECTOR2I& a, const VECTOR2I& b ) { return a.EuclideanNorm() < b.EuclideanNorm(); } );
    return out;
}


json placeDecoupling( PCB_EDIT_SESSION& aS, const json& aArgs )
{
    BOARD&     b = *aS.board;
    FOOTPRINT& ic = findRef( b, aArgs.at( "ic_ref" ).get<std::string>() );
    int        maxDist = aArgs.contains( "max_distance_mm" ) ? iu( aArgs["max_distance_mm"].get<double>() )
                                                             : ThresholdIU( "PWR-020", "warn_mm" );

    if( maxDist <= 0 )
        throw TOOL_ERROR( "max_distance_mm must be above zero" );

    std::vector<PAD*> pins;

    for( PAD* pad : ic.Pads() )
    {
        if( isPowerNet( b, *pad ) )
            pins.push_back( pad );
    }

    if( pins.empty() )
        throw TOOL_ERROR( refOf( ic ) + " has no pin on a power net" );

    std::set<FOOTPRINT*> wanted;

    if( aArgs.contains( "caps" ) )
    {
        for( const json& r : aArgs["caps"] )
            wanted.insert( &findRef( b, r.get<std::string>() ) );
    }

    // Candidate (cap, pin) pairs: a decoupling cap with a pad on the pin's net
    struct PAIR
    {
        FOOTPRINT* cap;
        PAD*       pin;
        double     d;
    };

    std::vector<PAIR> pairs;
    json              skipped = json::array();

    // A cap outside the outline has not been placed yet, so where it lies says nothing about its chip
    SHAPE_POLY_SET outline;
    bool           hasOutline = b.GetBoardPolygonOutlines( outline, false ) && outline.OutlineCount() > 0;
    auto           parked = [&]( FOOTPRINT* aCap ) { return hasOutline && !outline.Collide( aCap->GetPosition() ); };

    auto covered = [&]( PAD* aPin )
    {
        for( FOOTPRINT* cap : b.Footprints() )
        {
            PAD* pad = IsDecouplingCap( *cap ) && !parked( cap ) ? padOnNet( *cap, aPin->GetNetCode() ) : nullptr;

            if( pad && dist( pad->GetPosition(), aPin->GetPosition() ) <= maxDist )
                return true;
        }

        return false;
    };

    // No other part with more than two pads is on the rail, so no later call will want its spare caps
    auto onlyChip = [&]( PAD* aPin )
    {
        for( FOOTPRINT* fp : b.Footprints() )
        {
            if( fp != &ic && fp->Pads().size() > 2 && padOnNet( *fp, aPin->GetNetCode() ) )
                return false;
        }

        return true;
    };

    for( FOOTPRINT* cap : b.Footprints() )
    {
        if( cap == &ic || !IsDecouplingCap( *cap ) || ( !wanted.empty() && !wanted.count( cap ) ) )
            continue;

        for( PAD* pin : pins )
        {
            PAD* capPad = padOnNet( *cap, pin->GetNetCode() );

            // Without an explicit list, a placed cap belongs to the IC whose pin on that net is nearest
            if( capPad && ( !wanted.empty() || parked( cap ) || nearestIcPin( b, *capPad )->GetParentFootprint() == &ic ) )
                pairs.push_back( { cap, pin, dist( capPad->GetPosition(), pin->GetPosition() ) } );
        }
    }

    for( FOOTPRINT* cap : wanted )
    {
        if( std::none_of( pairs.begin(), pairs.end(), [&]( const PAIR& p ) { return p.cap == cap; } ) )
            skipped.push_back( { { "ref", refOf( *cap ) }, { "reason", "not a decoupling cap on a power net of " + refOf( ic ) } } );
    }

    std::sort( pairs.begin(), pairs.end(), []( const PAIR& a, const PAIR& b ) { return a.d < b.d; } );

    // Nearest first, each cap gets a pin of its own while there are free pins on its net, else its nearest pin
    std::map<FOOTPRINT*, PAD*> assigned;
    std::set<PAD*>             taken;
    std::vector<FOOTPRINT*>    order;

    for( int pass = 0; pass < 2; ++pass )
    {
        for( const PAIR& p : pairs )
        {
            if( assigned.count( p.cap ) || ( pass == 0 && taken.count( p.pin ) ) )
                continue;

            // A parked cap only fills a pin that has none: the next chip on the rail may need it
            if( wanted.empty() && parked( p.cap ) && ( pass == 0 ? covered( p.pin ) : !onlyChip( p.pin ) ) )
                continue;

            assigned[p.cap] = p.pin;
            taken.insert( p.pin );
            order.push_back( p.cap );
        }
    }

    std::stable_sort( order.begin(), order.end(),
                      [&]( FOOTPRINT* a, FOOTPRINT* c )
                      {
                          PAD* pa = assigned[a];
                          PAD* pc = assigned[c];
                          return dist( padOnNet( *a, pa->GetNetCode() )->GetPosition(), pa->GetPosition() )
                                 < dist( padOnNet( *c, pc->GetNetCode() )->GetPosition(), pc->GetPosition() );
                      } );

    // A parked cap left off the board is worse than one a little far: it may take up to twice the distance
    std::vector<VECTOR2I> tight = searchOffsets( maxDist );
    std::vector<VECTOR2I> wide = searchOffsets( 2 * maxDist );
    const EDA_ANGLE       turns[] = { ANGLE_0, ANGLE_90, ANGLE_180, ANGLE_270 };
    json                  moved = json::array();
    json                  already = json::array();
    json                  notPlaced = json::array();

    for( FOOTPRINT* cap : order )
    {
        PAD*        pin = assigned[cap];
        PAD*        capPad = padOnNet( *cap, pin->GetNetCode() );
        std::string pinName = padName( *pin );
        double      now = dist( capPad->GetPosition(), pin->GetPosition() );

        if( cap->IsFlipped() != ic.IsFlipped() )
        {
            notPlaced.push_back( { { "ref", refOf( *cap ) }, { "pin", pinName }, { "reason", "on the other side of the board" } } );
            continue;
        }

        if( now <= maxDist )
        {
            already.push_back( { { "ref", refOf( *cap ) }, { "pin", pinName }, { "distance_mm", mmOf( now ) } } );
            continue;
        }

        std::vector<BOX2I> blocks = obstacles( b, cap->IsFlipped(), { cap } );
        BOX2I              capBox = keepBox( *cap );
        VECTOR2I           from = cap->GetPosition();
        VECTOR2I           padOffset = capPad->GetPosition() - from;
        std::optional<std::pair<VECTOR2I, EDA_ANGLE>> spot;

        std::vector<BOX2I> exits = pinExits( b, *cap );

        // First a spot that leaves the pins a way out, else any clear one
        for( bool keepExits : { true, false } )
        {
            for( const VECTOR2I& v : parked( cap ) ? wide : tight )
            {
                for( const EDA_ANGLE& turn : turns )
                {
                    VECTOR2I off = padOffset;
                    RotatePoint( off, turn );

                    VECTOR2I to = pin->GetPosition() + v - off;
                    BOX2I    box = boxAfter( capBox, from, to, turn );

                    if( !spot && !blocked( box, blocks ) && !( keepExits && blocked( box, exits ) ) )
                        spot = std::make_pair( to, turn );
                }

                if( spot )
                    break;
            }

            if( spot )
                break;
        }

        if( !spot )
        {
            notPlaced.push_back( { { "ref", refOf( *cap ) }, { "pin", pinName },
                                   { "reason", "no free spot within " + MmText( maxDist ) + " of the pin" } } );
            continue;
        }

        EDA_ANGLE angle = cap->GetOrientation() + spot->second;
        wxString  refused = aArgs.value( "allow_overlap", false ) ? wxString() : CheckPlacement( b, { { cap, spot->first, angle } } );

        if( !refused.empty() )
        {
            notPlaced.push_back( { { "ref", refOf( *cap ) }, { "pin", pinName }, { "reason", refused.ToStdString() } } );
            continue;
        }

        MOVE_RESULT result = MoveFootprintRecorded( aS, *cap, spot->first, angle );

        if( result.outcome == MOVE_OUTCOME::FAILED )
        {
            notPlaced.push_back( { { "ref", refOf( *cap ) }, { "pin", pinName }, { "reason", result.message.ToStdString() } } );
            continue;
        }

        json m = moveJson( *cap, result );
        m["pin"] = pinName;
        m["net"] = pin->GetNetname().ToStdString();
        m["distance_mm"] = mmOf( dist( padOnNet( *cap, pin->GetNetCode() )->GetPosition(), pin->GetPosition() ) );
        moved.push_back( m );
    }

    return json{ { "moved", moved }, { "already_close", already }, { "not_placed", notPlaced }, { "skipped", skipped },
                 { "max_distance_mm", mmOf( maxDist ) } };
}


json arrangeFootprints( PCB_EDIT_SESSION& aS, const json& aArgs )
{
    BOARD&                  b = *aS.board;
    std::vector<FOOTPRINT*> fps = refsOf( b, aArgs, 1 );
    bool                    hasRegion = aArgs.contains( "region" );

    if( hasRegion == aArgs.contains( "anchor" ) )
        throw TOOL_ERROR( "give one of region or anchor" );

    // Each keep-out box at its final rotation, relative to the footprint's anchor
    std::vector<EDA_ANGLE> angles;
    std::vector<BOX2I>     rel;
    int                    cellW = 0, cellH = 0;

    for( FOOTPRINT* fp : fps )
    {
        EDA_ANGLE angle = aArgs.contains( "rotation_deg" ) ? EDA_ANGLE( aArgs["rotation_deg"].get<double>(), DEGREES_T )
                                                           : fp->GetOrientation();
        BOX2I     box = boxAfter( keepBox( *fp ), fp->GetPosition(), VECTOR2I( 0, 0 ), angle - fp->GetOrientation() );

        angles.push_back( angle );
        rel.push_back( box );
        cellW = std::max( cellW, static_cast<int>( box.GetWidth() ) );
        cellH = std::max( cellH, static_cast<int>( box.GetHeight() ) );
    }

    int pitchX = cellW + iu( DEFAULT_GAP_MM );
    int pitchY = cellH + iu( DEFAULT_GAP_MM );

    if( aArgs.contains( "pitch_mm" ) )
    {
        int pitch = iu( aArgs["pitch_mm"].get<double>() );
        pitchX = std::max( pitch, cellW );
        pitchY = std::max( pitch, cellH );
    }

    BOX2I    region;
    VECTOR2I first;

    if( hasRegion )
    {
        const json& r = aArgs["region"];
        region = BOX2I( VECTOR2I( iu( r.at( "x_mm" ).get<double>() ), iu( r.at( "y_mm" ).get<double>() ) ),
                        VECTOR2L( iu( r.at( "w_mm" ).get<double>() ), iu( r.at( "h_mm" ).get<double>() ) ) );

        if( region.GetWidth() < cellW || region.GetHeight() < cellH )
            throw TOOL_ERROR( "the region is smaller than one footprint" );

        first = region.GetOrigin() + VECTOR2I( pitchX / 2, pitchY / 2 );
    }
    else
    {
        first = VECTOR2I( iu( aArgs["anchor"].at( "x_mm" ).get<double>() ), iu( aArgs["anchor"].at( "y_mm" ).get<double>() ) );
    }

    int n = static_cast<int>( fps.size() );
    int cols = 0;

    if( aArgs.contains( "cols" ) )
        cols = aArgs["cols"].get<int>();
    else if( aArgs.contains( "rows" ) )
        cols = ( n + aArgs["rows"].get<int>() - 1 ) / std::max( 1, aArgs["rows"].get<int>() );
    else if( hasRegion )
        cols = std::max( 1, static_cast<int>( region.GetWidth() / pitchX ) );
    else
        cols = static_cast<int>( std::ceil( std::sqrt( n ) ) );

    if( cols <= 0 )
        throw TOOL_ERROR( "cols and rows must be above zero" );

    // Plan every spot before moving anything; a cell another footprint blocks is skipped
    std::set<const FOOTPRINT*> mine( fps.begin(), fps.end() );
    std::vector<VECTOR2I>      spots;
    int                        cell = 0;
    int                        skippedCells = 0;

    for( int i = 0; i < n; ++i )
    {
        std::vector<BOX2I> blocks = obstacles( b, fps[i]->IsFlipped(), mine );

        for( ;; ++cell )
        {
            VECTOR2I centre = first + VECTOR2I( ( cell % cols ) * pitchX, ( cell / cols ) * pitchY );
            VECTOR2I to = centre - rel[i].Centre();
            BOX2I    box = rel[i];
            box.Move( to );

            if( hasRegion && box.GetBottom() > region.GetBottom() )
                throw TOOL_ERROR( "the footprints do not fit in the region; nothing was moved" );

            if( cell > 4 * n + 1000 )
                throw TOOL_ERROR( "no free cells near the anchor; nothing was moved" );

            if( !blocked( box, blocks ) )
            {
                spots.push_back( to );
                ++cell;
                break;
            }

            ++skippedCells;
        }
    }

    std::vector<PLACEMENT> plan;

    for( int i = 0; i < n; ++i )
        plan.push_back( { fps[i], spots[i], angles[i] } );

    refuseBlocked( b, plan, aArgs );

    json moved = json::array();
    json failed = json::array();

    for( int i = 0; i < n; ++i )
    {
        MOVE_RESULT result = MoveFootprintRecorded( aS, *fps[i], spots[i], angles[i] );

        if( result.outcome == MOVE_OUTCOME::FAILED )
            failed.push_back( { { "ref", refOf( *fps[i] ) }, { "reason", result.message.ToStdString() } } );
        else
            moved.push_back( moveJson( *fps[i], result ) );
    }

    return json{ { "moved", moved }, { "failed", failed }, { "cols", cols }, { "pitch_x_mm", mmOf( pitchX ) },
                 { "pitch_y_mm", mmOf( pitchY ) }, { "blocked_cells_skipped", skippedCells } };
}


json alignFootprints( PCB_EDIT_SESSION& aS, const json& aArgs )
{
    BOARD&                  b = *aS.board;
    std::vector<FOOTPRINT*> fps = refsOf( b, aArgs, 2 );
    std::string             mode = aArgs.at( "mode" ).get<std::string>();
    std::string             axis = aArgs.value( "axis", "" );
    std::vector<BOX2I>      boxes;

    for( FOOTPRINT* fp : fps )
        boxes.push_back( keepBox( *fp ) );

    std::vector<VECTOR2I> delta( fps.size() );
    auto                  each = [&]( auto aFn )
    {
        for( size_t i = 0; i < fps.size(); ++i )
            delta[i] = aFn( boxes[i] );
    };

    auto minOf = [&]( auto aGet )
    {
        int v = INT_MAX;

        for( const BOX2I& box : boxes )
            v = std::min( v, aGet( box ) );

        return v;
    };

    auto maxOf = [&]( auto aGet ) { return -minOf( [&]( const BOX2I& box ) { return -aGet( box ); } ); };

    if( ( mode == "center" || mode == "distribute" ) && axis != "x" && axis != "y" )
        throw TOOL_ERROR( "mode " + mode + " needs axis x or y" );

    if( mode == "left" )
    {
        int v = minOf( []( const BOX2I& box ) { return box.GetLeft(); } );
        each( [&]( const BOX2I& box ) { return VECTOR2I( v - box.GetLeft(), 0 ); } );
    }
    else if( mode == "right" )
    {
        int v = maxOf( []( const BOX2I& box ) { return box.GetRight(); } );
        each( [&]( const BOX2I& box ) { return VECTOR2I( v - box.GetRight(), 0 ); } );
    }
    else if( mode == "top" )
    {
        int v = minOf( []( const BOX2I& box ) { return box.GetTop(); } );
        each( [&]( const BOX2I& box ) { return VECTOR2I( 0, v - box.GetTop() ); } );
    }
    else if( mode == "bottom" )
    {
        int v = maxOf( []( const BOX2I& box ) { return box.GetBottom(); } );
        each( [&]( const BOX2I& box ) { return VECTOR2I( 0, v - box.GetBottom() ); } );
    }
    else if( mode == "center" )
    {
        long long sum = 0;

        for( const BOX2I& box : boxes )
            sum += axis == "x" ? box.Centre().x : box.Centre().y;

        int v = static_cast<int>( sum / static_cast<long long>( boxes.size() ) );

        each( [&]( const BOX2I& box )
              { return axis == "x" ? VECTOR2I( v - box.Centre().x, 0 ) : VECTOR2I( 0, v - box.Centre().y ); } );
    }
    else if( mode == "distribute" )
    {
        // Keep the two outermost in place and give every neighbour pair the same gap
        bool                x = axis == "x";
        std::vector<size_t> idx( fps.size() );

        for( size_t i = 0; i < idx.size(); ++i )
            idx[i] = i;

        auto lo = [&]( size_t i ) { return x ? boxes[i].GetLeft() : boxes[i].GetTop(); };
        auto len = [&]( size_t i ) { return static_cast<int>( x ? boxes[i].GetWidth() : boxes[i].GetHeight() ); };

        std::sort( idx.begin(), idx.end(), [&]( size_t a, size_t c ) { return lo( a ) < lo( c ); } );

        long long span = lo( idx.back() ) + len( idx.back() ) - lo( idx.front() );
        long long sum = 0;

        for( size_t i : idx )
            sum += len( i );

        double gap = double( span - sum ) / double( idx.size() - 1 );

        if( gap < 0 )
            throw TOOL_ERROR( "the footprints are wider than the span between the outermost two" );

        double at = lo( idx.front() );

        for( size_t i : idx )
        {
            int d = static_cast<int>( std::lround( at ) ) - lo( i );
            delta[i] = x ? VECTOR2I( d, 0 ) : VECTOR2I( 0, d );
            at += len( i ) + gap;
        }
    }
    else
    {
        throw TOOL_ERROR( "unknown mode " + mode );
    }

    std::vector<PLACEMENT> plan;

    for( size_t i = 0; i < fps.size(); ++i )
    {
        if( delta[i] != VECTOR2I( 0, 0 ) )
            plan.push_back( { fps[i], fps[i]->GetPosition() + delta[i], fps[i]->GetOrientation() } );
    }

    refuseBlocked( b, plan, aArgs );

    json moved = json::array();
    json failed = json::array();

    for( size_t i = 0; i < fps.size(); ++i )
    {
        if( delta[i] == VECTOR2I( 0, 0 ) )
            continue;

        MOVE_RESULT result = MoveFootprintRecorded( aS, *fps[i], fps[i]->GetPosition() + delta[i], fps[i]->GetOrientation() );

        if( result.outcome == MOVE_OUTCOME::FAILED )
            failed.push_back( { { "ref", refOf( *fps[i] ) }, { "reason", result.message.ToStdString() } } );
        else
            moved.push_back( moveJson( *fps[i], result ) );
    }

    // With allow_overlap, aligning can push parts into each other or into their neighbours; say so
    json overlaps = json::array();

    for( FOOTPRINT* fp : fps )
    {
        for( FOOTPRINT* other : b.Footprints() )
        {
            bool bothMine = std::find( fps.begin(), fps.end(), other ) != fps.end();

            if( other == fp || ( bothMine && other < fp ) || !keepoutsOverlap( *fp, *other ) )
                continue;

            overlaps.push_back( json::array( { refOf( *fp ), refOf( *other ) } ) );
        }
    }

    return json{ { "moved", moved }, { "failed", failed }, { "overlaps", overlaps } };
}


/// Self inductance in nH of a straight strip aLenMm long and aWidthMm wide of 35 um copper (Grover).
double stripNh( double aLenMm, double aWidthMm )
{
    double wt = aWidthMm + 0.035;

    return 0.2 * aLenMm * ( std::log( 2 * aLenMm / wt ) + 0.5 + 0.2235 * wt / aLenMm );
}


/// Mutual inductance in nH of two parallel strips aLenMm long, aSepMm apart; 0 once they are farther apart than long.
double mutualNh( double aLenMm, double aSepMm )
{
    return std::max( 0.0, 0.2 * aLenMm * ( std::log( 2 * aLenMm / aSepMm ) - 1 + aSepMm / aLenMm ) );
}


json decouplingLoops( PCB_EDIT_SESSION& aS, const json& aArgs )
{
    BOARD& b = *aS.board;
    double maxNh = aArgs.value( "max_nh", 2.0 );
    auto   rounded = []( double aValue ) { return std::round( aValue * 100 ) / 100; };

    if( maxNh <= 0 )
        throw TOOL_ERROR( "decoupling_loops: max_nh must be above 0" );

    json caps = json::array(), high = json::array();

    for( FOOTPRINT* cap : b.Footprints() )
    {
        PAD* power = nullptr;
        PAD* ground = nullptr;

        if( !IsDecouplingCap( *cap ) )
            continue;

        for( PAD* pad : cap->Pads() )
        {
            if( isPowerNet( b, *pad ) )
                power = pad;
            else if( pad->GetNet() && NetRole( b, *pad->GetNet() ) == NET_ROLE::GROUND )
                ground = pad;
        }

        PAD* powerPin = power ? nearestIcPin( b, *power ) : nullptr;
        PAD* groundPin = ground ? nearestIcPin( b, *ground ) : nullptr;

        if( !powerPin || !groundPin )
            continue;

        // The current goes cap to IC on the supply and back on the ground: two legs side by side
        double l1 = std::max( 0.1, mmOf( dist( power->GetPosition(), powerPin->GetPosition() ) ) );
        double l2 = std::max( 0.1, mmOf( dist( ground->GetPosition(), groundPin->GetPosition() ) ) );
        double w1 = mmOf( std::min( power->GetSize( F_Cu ).x, power->GetSize( F_Cu ).y ) );
        double w2 = mmOf( std::min( ground->GetSize( F_Cu ).x, ground->GetSize( F_Cu ).y ) );
        double sep = std::max( 0.1, mmOf( dist( power->GetPosition(), ground->GetPosition() ) ) );
        double nh = stripNh( l1, w1 ) + stripNh( l2, w2 ) - 2 * mutualNh( std::min( l1, l2 ), sep );
        json   row = { { "ref", refOf( *cap ) }, { "power_pin", padName( *powerPin ) },
                       { "power_pin_ref", refOf( *powerPin->GetParentFootprint() ) },
                       { "supply_leg_mm", rounded( l1 ) }, { "ground_leg_mm", rounded( l2 ) },
                       { "loop_nh", rounded( nh ) } };

        caps.push_back( row );

        if( nh > maxNh )
            high.push_back( row );
    }

    std::sort( caps.begin(), caps.end(), []( const json& x, const json& y ) { return x["loop_nh"] > y["loop_nh"]; } );
    std::sort( high.begin(), high.end(), []( const json& x, const json& y ) { return x["loop_nh"] > y["loop_nh"]; } );

    return json{ { "caps", caps }, { "above_max", high } };
}


json placementReport( PCB_EDIT_SESSION& aS, const json& aArgs )
{
    BOARD& b = *aS.board;
    int    capDist = aArgs.contains( "cap_distance_mm" ) ? iu( aArgs["cap_distance_mm"].get<double>() )
                                                         : ThresholdIU( "PWR-020", "warn_mm" );
    int    edgeDist = iu( aArgs.value( "edge_distance_mm", 1.0 ) );

    std::map<std::string, size_t> counts;
    json                          out = json::object();

    auto add = [&]( const char* aList, json aEntry )
    {
        if( counts[aList]++ < LIST_CAP )
            out[aList].push_back( std::move( aEntry ) );
    };

    for( const char* list : { "off_board", "overlapping", "far_decoupling", "uncovered_supply_pins",
                              "connectors_off_edge", "connector_facing_inward", "pads_over_tracks" } )
    {
        out[list] = json::array();
    }

    // One cap per supply pin: far_decoupling passes a cap near any chip on its rail, so pair them up,
    // closest first, and report the pins left without a cap of their own
    std::vector<std::tuple<double, PAD*, FOOTPRINT*>> pairs;
    std::vector<PAD*>                                 supplyPins;

    for( FOOTPRINT* ic : b.Footprints() )
    {
        std::set<wxString> numbers; // a pin split over several pads counts once

        for( PAD* pin : ic->Pads() )
        {
            if( IsDecouplingCap( *ic ) || !pin->GetPinType().StartsWith( wxS( "power_" ) ) || !isPowerNet( b, *pin )
                || NetRole( b, *pin->GetNet() ) == NET_ROLE::GROUND || !numbers.insert( pin->GetNumber() ).second )
            {
                continue;
            }

            supplyPins.push_back( pin );

            for( FOOTPRINT* cap : b.Footprints() )
            {
                for( PAD* pad : cap->Pads() )
                {
                    if( IsDecouplingCap( *cap ) && pad->GetNetCode() == pin->GetNetCode()
                        && dist( pad->GetPosition(), pin->GetPosition() ) <= capDist )
                    {
                        pairs.emplace_back( dist( pad->GetPosition(), pin->GetPosition() ), pin, cap );
                    }
                }
            }
        }
    }

    std::stable_sort( pairs.begin(), pairs.end(),
                      []( const auto& x, const auto& y ) { return std::get<0>( x ) < std::get<0>( y ); } );

    std::set<PAD*>       covered;
    std::set<FOOTPRINT*> used;

    for( auto& [d, pin, cap] : pairs )
    {
        if( !covered.count( pin ) && used.insert( cap ).second )
            covered.insert( pin );
    }

    for( PAD* pin : supplyPins )
    {
        if( !covered.count( pin ) )
        {
            add( "uncovered_supply_pins", { { "ref", refOf( *pin->GetParentFootprint() ) },
                                            { "pin", padName( *pin ) } } );
        }
    }

    SHAPE_POLY_SET outline;
    bool           hasOutline = b.GetBoardPolygonOutlines( outline, false ) && outline.OutlineCount() > 0;
    BOX2I          outlineBox = hasOutline ? outline.BBox() : BOX2I();

    auto inside = [&]( const VECTOR2I& aP ) { return outline.Contains( aP ); };

    auto allInside = [&]( const BOX2I& aBox )
    {
        return inside( aBox.GetOrigin() ) && inside( aBox.GetEnd() ) && inside( VECTOR2I( aBox.GetRight(), aBox.GetTop() ) )
               && inside( VECTOR2I( aBox.GetLeft(), aBox.GetBottom() ) );
    };

    std::vector<FOOTPRINT*>        fps( b.Footprints().begin(), b.Footprints().end() );
    std::set<std::pair<PAD*, int>> shorted;

    for( size_t i = 0; i < fps.size(); ++i )
    {
        FOOTPRINT* fp = fps[i];
        BOX2I      box = keepBox( *fp );

        if( hasOutline && !allInside( box ) )
            add( "off_board", { { "ref", refOf( *fp ) }, { "at", pointJson( fp->GetPosition() ) },
                                { "partly", inside( box.Centre() ) } } );

        for( size_t j = i + 1; j < fps.size(); ++j )
        {
            if( keepoutsOverlap( *fp, *fps[j] ) )
                add( "overlapping", { { "refs", { refOf( *fp ), refOf( *fps[j] ) } },
                                      { "at", { pointJson( fp->GetPosition() ), pointJson( fps[j]->GetPosition() ) } } } );
        }

        if( IsDecouplingCap( *fp ) )
        {
            for( PAD* pad : fp->Pads() )
            {
                PAD* pin = isPowerNet( b, *pad ) ? nearestIcPin( b, *pad ) : nullptr;

                if( pin && dist( pad->GetPosition(), pin->GetPosition() ) > capDist )
                {
                    add( "far_decoupling", { { "ref", refOf( *fp ) }, { "pin", padName( *pin ) },
                                             { "distance_mm", mmOf( dist( pad->GetPosition(), pin->GetPosition() ) ) } } );
                }
            }
        }

        if( hasOutline && fp->GetReference().Upper().StartsWith( wxS( "J" ) ) && allInside( box.GetInflated( edgeDist, edgeDist ) ) )
            add( "connectors_off_edge", { { "ref", refOf( *fp ) }, { "at", pointJson( fp->GetPosition() ) } } );

        int opening = hasOutline && fp->GetReference().Upper().StartsWith( wxS( "J" ) ) ? connectorOpening( *fp ) : -1;

        if( opening >= 0 )
        {
            // The nearest side of the outline's bounding box is the edge the opening should face
            VECTOR2I c = box.Centre();
            int      gaps[4] = { outlineBox.GetRight() - c.x, c.y - outlineBox.GetTop(), c.x - outlineBox.GetLeft(),
                                 outlineBox.GetBottom() - c.y };
            int      edge = int( std::min_element( gaps, gaps + 4 ) - gaps );

            if( edge != opening )
            {
                EDA_ANGLE turn( 90.0 * ( ( edge - opening + 4 ) % 4 ), DEGREES_T );
                add( "connector_facing_inward",
                     { { "ref", refOf( *fp ) }, { "opening", SIDE_NAMES[opening] }, { "edge", SIDE_NAMES[edge] },
                       { "rotation_deg", ( fp->GetOrientation() + turn ).Normalize().AsDegrees() } } );
            }
        }
    }

    // A pad on another net's track or via shorts them; one entry per pad and net
    for( PCB_TRACK* t : b.Tracks() )
    {
        for( FOOTPRINT* fp : fps )
        {
            if( !fp->GetBoundingBox( false ).Intersects( t->GetBoundingBox() ) )
                continue;

            for( PAD* pad : fp->Pads() )
            {
                PCB_LAYER_ID layer = t->Type() == PCB_VIA_T ? pad->GetPrincipalLayer() : t->GetLayer();

                if( pad->GetNetCode() == t->GetNetCode() || !pad->IsOnLayer( layer ) || !t->IsOnLayer( layer )
                    || !pad->GetEffectiveShape( layer )->Collide( t->GetEffectiveShape( layer ).get() ) )
                {
                    continue;
                }

                if( shorted.insert( { pad, t->GetNetCode() } ).second )
                    add( "pads_over_tracks", { { "pad", padName( *pad ) }, { "at", pointJson( pad->GetPosition() ) },
                                               { "net", pad->GetNetname().ToStdString() },
                                               { "track_net", t->GetNetname().ToStdString() } } );
            }
        }
    }

    for( const auto& [list, n] : counts )
    {
        if( n > LIST_CAP )
            out[list + std::string( "_total" )] = n;
    }

    if( !hasOutline )
        out["note"] = "no closed board outline: off_board, connectors_off_edge and connector_facing_inward were not checked";

    out["cap_distance_mm"] = mmOf( capDist );
    return out;
}


void add( TOOL_REGISTRY& aTools, const std::string& aName, const std::string& aDescription, const std::string& aSchema,
          bool aEdits, std::function<json( const json& )> aRun )
{
    PCBUDDY_TOOL tool;

    tool.name = aName;
    tool.description = aDescription;
    tool.inputSchema = json::parse( aSchema );
    tool.edits = aEdits;
    tool.domain = TOOL_DOMAIN::PCB;
    tool.run = [aName, aRun]( const json& aArgs )
    {
        try
        {
            return aRun( aArgs );
        }
        catch( const json::exception& e )
        {
            throw TOOL_ERROR( aName + ": bad arguments: " + e.what() );
        }
    };

    aTools.Register( std::move( tool ) );
}

} // namespace


void RegisterPlacementTools( TOOL_REGISTRY& aTools, PCB_EDIT_SESSION& aS )
{
    add( aTools, "place_decoupling",
         "Place an IC's decoupling caps: each cap on one of the IC's power nets goes next to a power pin on that net, "
         "same side as the IC, nearest first, at the closest spot (centre of cap pad to centre of pin, up to "
         "max_distance_mm, default the PWR-020 warn distance) where its keep-out (courtyard) overlaps nothing. "
         "Without caps, takes the caps whose nearest IC pin on the net is this IC's. Caps already within the distance "
         "stay; not_placed says why a cap did not fit. A spot whose pads leave the board outline is refused unless "
         "allow_overlap is true.",
         R"({"type":"object","properties":{"ic_ref":{"type":"string"},"max_distance_mm":{"type":"number"},
            "caps":{"type":"array","items":{"type":"string"},"description":"Only these caps"},
            "allow_overlap":{"type":"boolean"}},"required":["ic_ref"]})",
         true, [&aS]( const json& a ) { return placeDecoupling( aS, a ); } );

    add( aTools, "arrange_footprints",
         "Lay footprints out in a grid in refs order, left to right then down, so their keep-outs do not overlap each "
         "other or other footprints (blocked cells are skipped). Give region (top-left x/y, w, h) or anchor (centre of "
         "the first cell). pitch_mm is centre to centre and is raised to the largest keep-out; cols, rows or neither "
         "(region width, or a square). rotation_deg sets every footprint's rotation. Nothing moves if they do not fit, or "
         "if a courtyard would overlap or pads leave the board outline (the error names refs and the nearest free "
         "position) unless allow_overlap is true.",
         R"({"type":"object","properties":{"refs":{"type":"array","items":{"type":"string"}},
            "region":{"type":"object","properties":{"x_mm":{"type":"number"},"y_mm":{"type":"number"},
              "w_mm":{"type":"number"},"h_mm":{"type":"number"}},"required":["x_mm","y_mm","w_mm","h_mm"]},
            "anchor":{"type":"object","properties":{"x_mm":{"type":"number"},"y_mm":{"type":"number"}},"required":["x_mm","y_mm"]},
            "pitch_mm":{"type":"number"},"cols":{"type":"integer"},"rows":{"type":"integer"},
            "rotation_deg":{"type":"number"},"allow_overlap":{"type":"boolean"}},"required":["refs"]})",
         true, [&aS]( const json& a ) { return arrangeFootprints( aS, a ); } );

    add( aTools, "align_footprints",
         "Align footprints by their keep-out boxes: left, right, top or bottom edge to the outermost one; center puts "
         "every centre on the mean (axis x: same x, axis y: same y); distribute keeps the outermost two and spaces the "
         "rest with equal gaps along axis. Rotation is unchanged. Nothing moves if a courtyard would overlap another or "
         "pads leave the board outline (the error names refs and the nearest free position) unless allow_overlap is "
         "true; then overlaps lists keep-outs that now overlap.",
         R"({"type":"object","properties":{"refs":{"type":"array","items":{"type":"string"}},
            "mode":{"type":"string","enum":["left","right","top","bottom","center","distribute"]},
            "axis":{"type":"string","enum":["x","y"]},"allow_overlap":{"type":"boolean"}},"required":["refs","mode"]})",
         true, [&aS]( const json& a ) { return alignFootprints( aS, a ); } );

    add( aTools, "placement_report",
         "Placement problems: footprints off or partly off the board outline, footprints whose keep-outs (courtyards) "
         "overlap on the same side, decoupling caps farther than cap_distance_mm (default the PWR-020 warn distance, "
         "pad centre to nearest IC pin on the net), uncovered_supply_pins: IC supply pins with no cap of their own "
         "within that distance (one cap serves one pin), J connectors more than edge_distance_mm (default 1) from the "
         "board edge, connector_facing_inward: right-angle J connectors whose plug opening (the side away from their "
         "SMD pads) does not face the nearest board edge, with the rotation_deg that turns it outward, "
         "and pads_over_tracks: pads that touch a track or via of another net on their layer (a short). "
         "Run it before routing. Each list holds at most 100 entries.",
         R"({"type":"object","properties":{"cap_distance_mm":{"type":"number"},"edge_distance_mm":{"type":"number"}}})",
         false, [&aS]( const json& a ) { return placementReport( aS, a ); } );

    add( aTools, "decoupling_loops",
         "Estimated loop inductance in nH of each decoupling cap: the supply leg and the ground leg, each a straight "
         "strip from the cap pad to the nearest IC pin on its net (Grover self inductance, less their mutual "
         "inductance), so only the placement counts, not the routing. It leaves out vias and any plane under the legs, "
         "which lower it, so read it as a bound on how good the placement can be. caps lists them worst first, "
         "above_max those over max_nh (default 2). A cap with no power and ground pad, or no IC pin on either net, "
         "is skipped. Run it after placement_report.",
         R"({"type":"object","properties":{"max_nh":{"type":"number"}}})", false,
         [&aS]( const json& a ) { return decouplingLoops( aS, a ); } );
}
