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

#include <pcbuddy/pcb/pcb_tools.h>

#include <board.h>
#include <board_commit.h>
#include <board_design_settings.h>
#include <connectivity/connectivity_data.h>
#include <drc/drc_engine.h>
#include <drc/drc_item.h>
#include <footprint.h>
#include <pad.h>
#include <pcb_track.h>

#include <pcbuddy/agent/tool_registry.h>
#include <pcbuddy/core/guideline_lookup.h>
#include <pcbuddy/core/proposal.h>
#include <pcbuddy/pcb/footprint_mover.h>

#include <algorithm>
#include <map>
#include <set>

using json = nlohmann::json;


namespace
{

constexpr size_t LIST_CAP = 200;
constexpr size_t DRC_PER_KIND = 5; ///< Violations run_drc lists per kind; the rest are only counted


double mmOf( int aIU )
{
    return pcbIUScale.IUTomm( aIU );
}


json pointJson( const VECTOR2I& aAt )
{
    return { { "x_mm", mmOf( aAt.x ) }, { "y_mm", mmOf( aAt.y ) } };
}


std::string utf8( const wxString& aText )
{
    return aText.ToUTF8().data();
}


bool matches( const wxString& aText, const std::string& aFilter )
{
    return aFilter.empty() || aText.Lower().Contains( wxString::FromUTF8( aFilter ).Lower() );
}


std::string filterOf( const json& aArgs )
{
    return aArgs.contains( "filter" ) ? aArgs["filter"].get<std::string>() : std::string();
}


FOOTPRINT& findFootprint( BOARD& aBoard, const json& aArgs, const char* aKey = "ref" )
{
    std::string ref = aArgs.at( aKey ).get<std::string>();
    FOOTPRINT*  fp = aBoard.FindFootprintByReference( wxString::FromUTF8( ref ) );

    if( !fp )
        throw TOOL_ERROR( "no footprint " + ref );

    return *fp;
}


NETINFO_ITEM& findNet( BOARD& aBoard, const std::string& aName )
{
    NETINFO_ITEM* net = aBoard.FindNet( wxString::FromUTF8( aName ) );

    if( !net )
        throw TOOL_ERROR( "no net " + aName );

    return *net;
}


json footprintJson( const FOOTPRINT& aFp )
{
    json j = { { "ref", utf8( aFp.GetReference() ) },
               { "value", utf8( aFp.GetValue() ) },
               { "footprint", utf8( aFp.GetFPIDAsString() ) },
               { "at", pointJson( aFp.GetPosition() ) },
               { "rotation_deg", aFp.GetOrientationDegrees() },
               { "layer", utf8( aFp.GetLayerName() ) } };

    if( aFp.IsLocked() )
        j["locked"] = true;

    return j;
}


std::string padName( const PAD& aPad )
{
    return utf8( aPad.GetParentFootprint()->GetReference() + wxS( "." ) + aPad.GetNumber() );
}


/// Every track, arc and via of a net, or of the pads of two footprints joined by copper.
std::vector<PCB_TRACK*> tracksOfNet( BOARD& aBoard, int aNetCode )
{
    std::vector<PCB_TRACK*> out;

    for( PCB_TRACK* t : aBoard.Tracks() )
    {
        if( t->GetNetCode() == aNetCode )
            out.push_back( t );
    }

    return out;
}


/// Items of aTracks connected through copper to a pad of aA and to a pad of aB.
std::vector<PCB_TRACK*> tracksBetween( BOARD& aBoard, FOOTPRINT& aA, FOOTPRINT& aB )
{
    auto reach = [&]( FOOTPRINT& aFp )
    {
        std::set<PCB_TRACK*> found;

        for( PAD* pad : aFp.Pads() )
        {
            for( BOARD_CONNECTED_ITEM* item : aBoard.GetConnectivity()->GetConnectedItems( pad, EXCLUDE_ZONES ) )
            {
                if( item->Type() == PCB_TRACE_T || item->Type() == PCB_ARC_T || item->Type() == PCB_VIA_T )
                    found.insert( static_cast<PCB_TRACK*>( item ) );
            }
        }

        return found;
    };

    std::set<PCB_TRACK*>    fromA = reach( aA );
    std::set<PCB_TRACK*>    fromB = reach( aB );
    std::vector<PCB_TRACK*> out;

    std::set_intersection( fromA.begin(), fromA.end(), fromB.begin(), fromB.end(), std::back_inserter( out ) );
    return out;
}


json runDrc( BOARD& aBoard )
{
    BOARD_DESIGN_SETTINGS&       bds = aBoard.GetDesignSettings();
    std::shared_ptr<DRC_ENGINE>  engine = bds.m_DRCEngine;

    if( !engine )
        throw TOOL_ERROR( "the DRC engine is not initialised" );

    int  total = 0;
    json kinds = json::object();

    engine->SetViolationHandler(
            [&]( const std::shared_ptr<DRC_ITEM>& aItem, const VECTOR2I& aPos, int,
                 const std::function<void( PCB_MARKER* )>& )
            {
                if( bds.GetSeverity( aItem->GetErrorCode() ) == RPT_SEVERITY_IGNORE )
                    return;

                json& kind = kinds[utf8( aItem->GetErrorText( false ) )];

                if( kind.is_null() )
                    kind = { { "count", 0 }, { "first", json::array() } };

                kind["count"] = kind["count"].get<int>() + 1;
                total++;

                if( kind["first"].size() < DRC_PER_KIND )
                {
                    json items = json::array( { aItem->GetMainItemID().AsStdString() } );

                    if( aItem->GetAuxItemID() != niluuid )
                        items.push_back( aItem->GetAuxItemID().AsStdString() );

                    kind["first"].push_back( { { "message", utf8( aItem->GetErrorMessage( false ) ) },
                                               { "at", pointJson( aPos ) },
                                               { "items", items } } );
                }
            } );

    engine->RunTests( EDA_UNITS::MM, true, false );
    engine->ClearViolationHandler();

    return { { "total", total }, { "kinds", kinds } };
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


void RegisterPcbTools( TOOL_REGISTRY& aTools, PCB_EDIT_SESSION& aS )
{
    add( aTools, "get_board_summary", "Counts and extent of the board: footprints, nets, copper layers, tracks, vias.",
         R"({"type":"object","properties":{}})", false,
         [&aS]( const json& )
         {
             BOARD& b = *aS.board;
             int    tracks = 0, vias = 0;

             for( PCB_TRACK* t : b.Tracks() )
                 ( t->Type() == PCB_VIA_T ? vias : tracks )++;

             BOX2I box = b.GetBoardEdgesBoundingBox();

             return json{ { "footprints", static_cast<int>( b.Footprints().size() ) },
                          { "nets", static_cast<int>( b.GetNetCount() ) },
                          { "copper_layers", b.GetCopperLayerCount() },
                          { "tracks", tracks },
                          { "vias", vias },
                          { "zones", static_cast<int>( b.Zones().size() ) },
                          { "outline", { { "min", pointJson( box.GetOrigin() ) }, { "max", pointJson( box.GetEnd() ) } } } };
         } );

    add( aTools, "list_footprints",
         "Footprints with position and rotation, optionally filtered by a substring of the designator or value. "
         "At most 200 are returned; \"truncated\" says if more matched.",
         R"({"type":"object","properties":{"filter":{"type":"string"}}})", false,
         [&aS]( const json& a )
         {
             std::string filter = filterOf( a );
             json        list = json::array();
             bool        truncated = false;

             for( FOOTPRINT* fp : aS.board->Footprints() )
             {
                 if( !matches( fp->GetReference(), filter ) && !matches( fp->GetValue(), filter ) )
                     continue;

                 if( list.size() >= LIST_CAP )
                 {
                     truncated = true;
                     break;
                 }

                 list.push_back( footprintJson( *fp ) );
             }

             return json{ { "footprints", list }, { "truncated", truncated } };
         } );

    add( aTools, "get_footprint", "One footprint by designator, with its pads and their nets.",
         R"({"type":"object","properties":{"ref":{"type":"string"}},"required":["ref"]})", false,
         [&aS]( const json& a )
         {
             FOOTPRINT& fp = findFootprint( *aS.board, a );
             json       j = footprintJson( fp );

             j["pads"] = json::array();

             for( PAD* pad : fp.Pads() )
             {
                 j["pads"].push_back( { { "pad", padName( *pad ) },
                                        { "net", utf8( pad->GetNetname() ) },
                                        { "at", pointJson( pad->GetPosition() ) } } );
             }

             return j;
         } );

    add( aTools, "list_nets",
         "Nets with their pad count, optionally filtered by a substring of the name. At most 200 are returned.",
         R"({"type":"object","properties":{"filter":{"type":"string"}}})", false,
         [&aS]( const json& a )
         {
             std::string        filter = filterOf( a );
             std::map<int, int> padCount;

             for( FOOTPRINT* fp : aS.board->Footprints() )
             {
                 for( PAD* pad : fp->Pads() )
                     padCount[pad->GetNetCode()]++;
             }

             json list = json::array();
             bool truncated = false;

             for( NETINFO_ITEM* net : aS.board->GetNetInfo() )
             {
                 if( net->GetNetCode() <= 0 || !matches( net->GetNetname(), filter ) )
                     continue;

                 if( list.size() >= LIST_CAP )
                 {
                     truncated = true;
                     break;
                 }

                 list.push_back( { { "name", utf8( net->GetNetname() ) }, { "pads", padCount[net->GetNetCode()] } } );
             }

             return json{ { "nets", list }, { "truncated", truncated } };
         } );

    add( aTools, "get_net", "One net: its pads, track and via counts and routed length.",
         R"({"type":"object","properties":{"name":{"type":"string"}},"required":["name"]})", false,
         [&aS]( const json& a )
         {
             NETINFO_ITEM& net = findNet( *aS.board, a.at( "name" ).get<std::string>() );
             json          pads = json::array();

             for( FOOTPRINT* fp : aS.board->Footprints() )
             {
                 for( PAD* pad : fp->Pads() )
                 {
                     if( pad->GetNetCode() == net.GetNetCode() )
                         pads.push_back( padName( *pad ) );
                 }
             }

             int    tracks = 0, vias = 0;
             double length = 0;

             for( PCB_TRACK* t : tracksOfNet( *aS.board, net.GetNetCode() ) )
             {
                 if( t->Type() == PCB_VIA_T )
                 {
                     ++vias;
                 }
                 else
                 {
                     ++tracks;
                     length += t->GetLength();
                 }
             }

             return json{ { "name", utf8( net.GetNetname() ) },
                          { "pads", pads },
                          { "tracks", tracks },
                          { "vias", vias },
                          { "length_mm", mmOf( static_cast<int>( length ) ) } };
         } );

    // move_footprint's work; copy_layout hands it the moves it computed
    auto moveMany = [&aS]( const json& a )
    {
        BOARD&                 b = *aS.board;
        std::vector<PLACEMENT> plan;

        for( const json& m : a.contains( "moves" ) ? a["moves"] : json::array( { a } ) )
        {
            FOOTPRINT& fp = findFootprint( b, m );

            // Before anything moves, so a batch is not left half done
            if( fp.IsLocked() )
                throw TOOL_ERROR( utf8( fp.GetReference() ) + " is locked; unlock it with lock_footprint first" );

            VECTOR2I  to( pcbIUScale.mmToIU( m.at( "x_mm" ).get<double>() ),
                          pcbIUScale.mmToIU( m.at( "y_mm" ).get<double>() ) );
            EDA_ANGLE angle = m.contains( "rotation_deg" ) ? EDA_ANGLE( m["rotation_deg"].get<double>(), DEGREES_T )
                                                           : fp.GetOrientation();
            plan.push_back( { &fp, to, angle } );
        }

        if( !a.value( "allow_overlap", false ) )
        {
            wxString blocked = CheckPlacement( b, plan );

            if( !blocked.empty() )
                throw TOOL_ERROR( "refused, " + utf8( blocked ) + " Pass allow_overlap: true to move anyway." );
        }

        json results = json::array();

        for( const PLACEMENT& p : plan )
        {
            MOVE_RESULT result = MoveFootprintRecorded( aS, *p.fp, p.pos, p.angle );

            if( result.outcome == MOVE_OUTCOME::FAILED )
                throw TOOL_ERROR( "move of " + utf8( p.fp->GetReference() ) + " failed: " + utf8( result.message ) );

            const char* outcome = result.outcome == MOVE_OUTCOME::DRAGGED ? "dragged" : "fallback_unrouted";
            results.push_back( { { "ref", utf8( p.fp->GetReference() ) },
                                 { "outcome", outcome },
                                 { "removed_tracks", result.removedTracks } } );
        }

        if( !a.contains( "moves" ) )
        {
            results[0].erase( "ref" );
            return results[0];
        }

        return json{ { "moved", results } };
    };

    add( aTools, "copy_layout",
         "Repeat a placed block (a motor channel, an amplifier stage, a column of LEDs) for its twins. parts lists "
         "the references of the block you already placed, the first one being its anchor. Each copy lists the "
         "matching references in the same order, where its anchor goes, and how far the whole block turns "
         "(rotation_deg, counter-clockwise). Every part keeps its place relative to the anchor. Places footprints "
         "only, no tracks; refuses (moving nothing) on overlap, as move_footprint does.",
         R"({"type":"object","properties":{"parts":{"type":"array","items":{"type":"string"}},
            "copies":{"type":"array","items":{"type":"object","properties":{
              "refs":{"type":"array","items":{"type":"string"}},"x_mm":{"type":"number"},"y_mm":{"type":"number"},
              "rotation_deg":{"type":"number"}},"required":["refs","x_mm","y_mm"]}},
            "allow_overlap":{"type":"boolean"}},"required":["parts","copies"]})",
         true,
         [&aS, moveMany]( const json& a )
         {
             BOARD&      b = *aS.board;
             const json& parts = a.at( "parts" );
             json        moves = json::array();

             for( const json& copy : a.at( "copies" ) )
             {
                 const json& refs = copy.at( "refs" );

                 if( parts.empty() || refs.size() != parts.size() )
                     throw TOOL_ERROR( "copy_layout: each copy needs one ref per entry of parts, in the same order" );

                 VECTOR2I  anchor = findFootprint( b, { { "ref", parts[0] } } ).GetPosition();
                 VECTOR2I  to( pcbIUScale.mmToIU( copy.at( "x_mm" ).get<double>() ),
                               pcbIUScale.mmToIU( copy.at( "y_mm" ).get<double>() ) );
                 EDA_ANGLE turn( copy.value( "rotation_deg", 0.0 ), DEGREES_T );

                 for( size_t i = 0; i < parts.size(); ++i )
                 {
                     FOOTPRINT& from = findFootprint( b, { { "ref", parts[i] } } );
                     FOOTPRINT& fp = findFootprint( b, { { "ref", refs[i] } } );

                     // A swapped list would put a capacitor where a transistor belongs
                     if( fp.GetFPID() != from.GetFPID() )
                     {
                         throw TOOL_ERROR( "copy_layout: " + utf8( fp.GetReference() ) + " is not the same footprint as "
                                           + utf8( from.GetReference() ) );
                     }

                     if( fp.IsFlipped() != from.IsFlipped() )
                     {
                         throw TOOL_ERROR( "copy_layout: flip " + utf8( fp.GetReference() ) + " to the side of "
                                           + utf8( from.GetReference() ) + " first" );
                     }

                     VECTOR2I offset = from.GetPosition() - anchor;
                     RotatePoint( offset, turn );
                     VECTOR2I at = to + offset;

                     moves.push_back( { { "ref", refs[i] },
                                        { "x_mm", pcbIUScale.IUTomm( at.x ) },
                                        { "y_mm", pcbIUScale.IUTomm( at.y ) },
                                        { "rotation_deg", ( from.GetOrientation() + turn ).AsDegrees() } } );
                 }
             }

             return moveMany( { { "moves", moves }, { "allow_overlap", a.value( "allow_overlap", false ) } } );
         } );

    add( aTools, "move_footprint",
         "Move a footprint, optionally rotating it, or several at once with moves: [{ref,x_mm,y_mm,rotation_deg}]. "
         "Moves in one call are checked together, each part at its new spot, so a group can swap or shift into "
         "room the others are leaving; rearranging many parts, send them in one call rather than one by one. "
         "The router first tries to drag the attached tracks along; "
         "outcome is \"dragged\", or \"fallback_unrouted\" when the footprint moved and the tracks that no longer "
         "reach it were removed (removed_tracks), leaving those connections unrouted. Refuses (moving nothing) when "
         "a courtyard would overlap another footprint's on the same side or pads would leave the board outline; "
         "the error names the refs and the nearest free position. allow_overlap: true moves anyway.",
         R"({"type":"object","properties":{"ref":{"type":"string"},"x_mm":{"type":"number"},"y_mm":{"type":"number"},
            "rotation_deg":{"type":"number"},"allow_overlap":{"type":"boolean"},
            "moves":{"type":"array","items":{"type":"object","properties":{"ref":{"type":"string"},
            "x_mm":{"type":"number"},"y_mm":{"type":"number"},"rotation_deg":{"type":"number"}},
            "required":["ref","x_mm","y_mm"]}}}})",
         true, moveMany );

    add( aTools, "flip_footprint",
         "Put a footprint on the front or back side of the board, flipped in place; move_footprint moves it "
         "afterwards. Tracks on its pads are removed (removed_tracks). Refuses when its courtyard would overlap "
         "a footprint on that side; allow_overlap: true flips anyway.",
         R"({"type":"object","properties":{"ref":{"type":"string"},"side":{"type":"string","enum":["front","back"]},
            "allow_overlap":{"type":"boolean"}},"required":["ref","side"]})",
         true,
         [&aS]( const json& a )
         {
             FOOTPRINT&  fp = findFootprint( *aS.board, a );
             std::string side = a.at( "side" ).get<std::string>();

             if( side != "front" && side != "back" )
                 throw TOOL_ERROR( "flip_footprint: side must be front or back" );

             if( fp.IsFlipped() == ( side == "back" ) )
                 return json{ { "side", side }, { "removed_tracks", 0 } };

             if( !a.value( "allow_overlap", false ) )
             {
                 // Check it as it would sit on the other side, then put it back
                 fp.Flip( fp.GetPosition(), FLIP_DIRECTION::LEFT_RIGHT );
                 wxString blocked = CheckPlacement( *aS.board, { { &fp, fp.GetPosition(), fp.GetOrientation() } } );
                 fp.Flip( fp.GetPosition(), FLIP_DIRECTION::LEFT_RIGHT );

                 if( !blocked.empty() )
                     throw TOOL_ERROR( "refused, " + utf8( blocked ) + " Pass allow_overlap: true to flip anyway." );
             }

             MOVE_RESULT result = FlipFootprintRecorded( aS, fp );

             if( result.outcome == MOVE_OUTCOME::FAILED )
                 throw TOOL_ERROR( utf8( result.message ) );

             return json{ { "side", side }, { "removed_tracks", result.removedTracks } };
         } );

    add( aTools, "lock_footprint",
         "Lock or unlock footprints. A locked part keeps its place: the move, flip, arrange and delete tools refuse "
         "it. Lock connectors, mounting parts and anything the user placed by hand before rearranging around them.",
         R"({"type":"object","properties":{"refs":{"type":"array","items":{"type":"string"}},
            "locked":{"type":"boolean"}},"required":["refs","locked"]})",
         true,
         [&aS]( const json& a )
         {
             bool                    locked = a.at( "locked" ).get<bool>();
             std::vector<FOOTPRINT*> fps;

             for( const json& ref : a.at( "refs" ) )
                 fps.push_back( &findFootprint( *aS.board, json{ { "ref", ref } } ) );

             for( FOOTPRINT* fp : fps )
             {
                 if( fp->IsLocked() == locked )
                     continue;

                 if( aS.proposal )
                     aS.proposal->Record( fp, CHT_MODIFY, fp->GetReference() );

                 aS.commit().Modify( fp );
                 fp->SetLocked( locked );
             }

             aS.push();
             return json{ { "locked", locked }, { "refs", a["refs"] } };
         } );

    add( aTools, "delete_tracks",
         "Delete the tracks and vias of a net, or the copper joining two footprints (between_refs: [\"U1\",\"R5\"]). "
         "Give one of net or between_refs.",
         R"({"type":"object","properties":{"net":{"type":"string"},
            "between_refs":{"type":"array","items":{"type":"string"},"minItems":2,"maxItems":2}}})",
         true,
         [&aS]( const json& a )
         {
             BOARD&                  b = *aS.board;
             std::vector<PCB_TRACK*> doomed;

             if( a.contains( "net" ) )
             {
                 doomed = tracksOfNet( b, findNet( b, a["net"].get<std::string>() ).GetNetCode() );
             }
             else if( a.contains( "between_refs" ) )
             {
                 json refs = a["between_refs"];
                 doomed = tracksBetween( b, findFootprint( b, { { "r", refs.at( 0 ) } }, "r" ),
                                         findFootprint( b, { { "r", refs.at( 1 ) } }, "r" ) );
             }
             else
             {
                 throw TOOL_ERROR( "delete_tracks needs net or between_refs" );
             }

             BOARD_COMMIT& commit = aS.commit();

             for( PCB_TRACK* t : doomed )
             {
                 if( aS.proposal )
                     aS.proposal->Record( t, CHT_REMOVE, wxS( "delete tracks" ) );

                 commit.Remove( t );
             }

             aS.push();
             return json{ { "deleted", doomed.size() } };
         } );

    add( aTools, "run_drc",
         "Run the design rule check. Returns the total and, per violation kind, its count and the first 5 "
         "violations (message, position, item ids). It runs "
         "on the current board state; zones are not refilled, call refill_zones first if zones changed.",
         R"({"type":"object","properties":{}})", false, [&aS]( const json& ) { return runDrc( *aS.board ); } );

    add( aTools, "zoom_to", "Centre the view on a footprint (ref) or on all of a net's pads (net).",
         R"({"type":"object","properties":{"ref":{"type":"string"},"net":{"type":"string"}}})", false,
         [&aS]( const json& a )
         {
             if( !aS.zoom )
                 throw TOOL_ERROR( "no editor view to zoom" );

             BOARD& b = *aS.board;
             BOX2I  box;

             if( a.contains( "ref" ) )
             {
                 box = findFootprint( b, a ).GetBoundingBox();
             }
             else if( a.contains( "net" ) )
             {
                 int code = findNet( b, a["net"].get<std::string>() ).GetNetCode();

                 for( FOOTPRINT* fp : b.Footprints() )
                 {
                     for( PAD* pad : fp->Pads() )
                     {
                         if( pad->GetNetCode() == code )
                             box.Merge( pad->GetBoundingBox() );
                     }
                 }
             }
             else
             {
                 throw TOOL_ERROR( "zoom_to needs ref or net" );
             }

             aS.zoom( box );
             return json{ { "zoomed", true } };
         } );

    aTools.RequireConfirm( "delete_tracks" );
    RegisterGuidelineTool( aTools );
}
