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

#include <pcbuddy/pcb/library_tools.h>

#include <board.h>
#include <board_commit.h>
#include <footprint.h>
#include <footprint_library_adapter.h>
#include <ki_exception.h>
#include <pad.h>
#include <pcb_track.h>
#include <project_pcb.h>

#include <pcbuddy/agent/tool_registry.h>
#include <pcbuddy/core/proposal.h>

#include <algorithm>
#include <map>
#include <memory>
#include <set>

using json = nlohmann::json;


namespace
{

constexpr size_t SEARCH_CAP = 100;


double mmOf( int aIU )
{
    return pcbIUScale.IUTomm( aIU );
}


std::string utf8( const wxString& aText )
{
    return aText.ToUTF8().data();
}


FOOTPRINT_LIBRARY_ADAPTER& adapterOf( BOARD& aBoard )
{
    FOOTPRINT_LIBRARY_ADAPTER* adapter = PROJECT_PCB::FootprintLibAdapter( aBoard.GetProject() );

    if( !adapter )
        throw TOOL_ERROR( "the footprint libraries are not available" );

    return *adapter;
}


/// Make sure the library is loaded and say so if it cannot be.
void ensureLoaded( FOOTPRINT_LIBRARY_ADAPTER& aAdapter, const wxString& aNickname )
{
    std::optional<LIBRARY_TABLE_ROW*> row = aAdapter.GetRow( aNickname );

    if( !row || ( *row )->Disabled() )
        throw TOOL_ERROR( "no enabled footprint library " + utf8( aNickname ) );

    if( !aAdapter.IsLibraryLoaded( aNickname ) && !aAdapter.LoadEnabledLibrary( aNickname ) )
        throw TOOL_ERROR( "footprint library " + utf8( aNickname ) + " could not be loaded" );
}


/// A fresh copy of the library footprint "library:name", not yet on any board.
std::unique_ptr<FOOTPRINT> loadFootprint( BOARD& aBoard, const std::string& aId )
{
    size_t colon = aId.find( ':' );

    if( colon == std::string::npos || colon == 0 || colon + 1 == aId.size() )
        throw TOOL_ERROR( "footprint id must be library:name, got \"" + aId + "\"" );

    FOOTPRINT_LIBRARY_ADAPTER& adapter = adapterOf( aBoard );
    wxString                   nick = wxString::FromUTF8( aId.substr( 0, colon ) );
    wxString                   name = wxString::FromUTF8( aId.substr( colon + 1 ) );

    ensureLoaded( adapter, nick );

    FOOTPRINT* fp = nullptr;

    try
    {
        fp = adapter.LoadFootprint( nick, name, false );
    }
    catch( const IO_ERROR& e )
    {
        throw TOOL_ERROR( "cannot read " + aId + ": " + utf8( e.What() ) );
    }

    if( !fp )
        throw TOOL_ERROR( "no footprint " + aId + "; use search_footprints to find the name" );

    return std::unique_ptr<FOOTPRINT>( fp );
}


FOOTPRINT& findFootprint( BOARD& aBoard, const json& aArgs )
{
    std::string ref = aArgs.at( "ref" ).get<std::string>();
    FOOTPRINT*  fp = aBoard.FindFootprintByReference( wxString::FromUTF8( ref ) );

    if( !fp )
        throw TOOL_ERROR( "no footprint " + ref );

    return *fp;
}


const char* shapeName( PAD_SHAPE aShape )
{
    switch( aShape )
    {
    case PAD_SHAPE::CIRCLE:    return "circle";
    case PAD_SHAPE::RECTANGLE: return "rect";
    case PAD_SHAPE::OVAL:      return "oval";
    case PAD_SHAPE::ROUNDRECT: return "roundrect";
    default:                   return "other";
    }
}


const char* attribName( PAD_ATTRIB aAttrib )
{
    switch( aAttrib )
    {
    case PAD_ATTRIB::PTH:  return "thru_hole";
    case PAD_ATTRIB::SMD:  return "smd";
    case PAD_ATTRIB::CONN: return "connector";
    case PAD_ATTRIB::NPTH: return "np_thru_hole";
    default:               return "other";
    }
}


json placedJson( const FOOTPRINT& aFp )
{
    return { { "ref", utf8( aFp.GetReference() ) },
             { "value", utf8( aFp.GetValue() ) },
             { "footprint", utf8( aFp.GetFPIDAsString() ) },
             { "x_mm", mmOf( aFp.GetPosition().x ) },
             { "y_mm", mmOf( aFp.GetPosition().y ) },
             { "rotation_deg", aFp.GetOrientationDegrees() },
             { "layer", utf8( aFp.GetLayerName() ) },
             { "pads", aFp.Pads().size() } };
}


/// Set aFp (fresh from a library) at aAt on aLayer, mirrored to the back for B.Cu.
void place( FOOTPRINT& aFp, const VECTOR2I& aAt, double aDegrees, PCB_LAYER_ID aLayer )
{
    aFp.SetPosition( aAt );

    if( aLayer == B_Cu )
        aFp.Flip( aAt, FLIP_DIRECTION::LEFT_RIGHT );

    aFp.SetOrientationDegrees( aDegrees );
}


/// Tracks and vias whose end lies on a pad of aFp in the same net: the copper that touches it.
std::vector<PCB_TRACK*> touchingTracks( BOARD& aBoard, const FOOTPRINT& aFp )
{
    std::vector<PCB_TRACK*> out;

    for( PCB_TRACK* t : aBoard.Tracks() )
    {
        for( PAD* pad : aFp.Pads() )
        {
            bool isVia = t->Type() == PCB_VIA_T;

            if( t->GetNetCode() != pad->GetNetCode() || pad->GetNetCode() <= 0 )
                continue;

            if( !isVia && !pad->IsOnLayer( t->GetLayer() ) )
                continue;

            if( pad->HitTest( t->GetStart() ) || pad->HitTest( t->GetEnd() ) )
            {
                out.push_back( t );
                break;
            }
        }
    }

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


void RegisterLibraryTools( TOOL_REGISTRY& aTools, PCB_EDIT_SESSION& aS )
{
    add( aTools, "list_footprint_libraries",
         "The footprint libraries available to this project (project and global library tables): nickname, "
         "description and whether the library is enabled. Use a nickname as the library part of a \"library:name\" "
         "footprint id.",
         R"({"type":"object","properties":{}})", false,
         [&aS]( const json& )
         {
             json list = json::array();

             for( LIBRARY_TABLE_ROW* row : adapterOf( *aS.board ).Rows() )
             {
                 list.push_back( { { "library", utf8( row->Nickname() ) },
                                   { "description", utf8( row->Description() ) },
                                   { "enabled", !row->Disabled() } } );
             }

             return json{ { "libraries", list } };
         } );

    add( aTools, "search_footprints",
         "Search the footprint libraries. query is a case-insensitive substring of \"library:name\"; library "
         "optionally limits the search to one library nickname. At most 100 are returned (\"truncated\" says if "
         "more matched). Each hit has the id library:name, and the pad count. The first search may be slow while "
         "libraries load.",
         R"({"type":"object","properties":{"query":{"type":"string"},"library":{"type":"string"}},
            "required":["query"]})",
         false,
         [&aS]( const json& a )
         {
             wxString query = wxString::FromUTF8( a.at( "query" ).get<std::string>() ).Lower();

             if( query.IsEmpty() )
                 throw TOOL_ERROR( "search_footprints: query is empty" );

             FOOTPRINT_LIBRARY_ADAPTER& adapter = adapterOf( *aS.board );
             std::vector<wxString>      nicks;

             if( a.contains( "library" ) )
             {
                 nicks.push_back( wxString::FromUTF8( a["library"].get<std::string>() ) );
             }
             else
             {
                 for( LIBRARY_TABLE_ROW* row : adapter.Rows() )
                 {
                     if( !row->Disabled() )
                         nicks.push_back( row->Nickname() );
                 }
             }

             json list = json::array();
             bool truncated = false;

             for( const wxString& nick : nicks )
             {
                 if( a.contains( "library" ) )
                     ensureLoaded( adapter, nick );
                 else if( !adapter.IsLibraryLoaded( nick ) && !adapter.LoadEnabledLibrary( nick ) )
                     continue;

                 for( FOOTPRINT* fp : adapter.GetFootprints( nick, true ) )
                 {
                     wxString name = fp->GetFPID().GetLibItemName().wx_str();

                     if( !( nick + wxS( ":" ) + name ).Lower().Contains( query ) )
                         continue;

                     if( list.size() >= SEARCH_CAP )
                     {
                         truncated = true;
                         break;
                     }

                     list.push_back( { { "id", utf8( nick + wxS( ":" ) + name ) },
                                       { "pads", fp->Pads().size() } } );
                 }
             }

             return json{ { "footprints", list }, { "truncated", truncated } };
         } );

    add( aTools, "get_library_footprint",
         "Describe a library footprint without touching the board: description, keywords, size, and every pad "
         "(number, position relative to the footprint origin, size, shape, type, drill). id is \"library:name\" "
         "from search_footprints. Use it to check a pinout before replace_footprint.",
         R"({"type":"object","properties":{"id":{"type":"string"}},"required":["id"]})", false,
         [&aS]( const json& a )
         {
             std::string                id = a.at( "id" ).get<std::string>();
             std::unique_ptr<FOOTPRINT> fp = loadFootprint( *aS.board, id );
             json                       pads = json::array();

             for( PAD* pad : fp->Pads() )
             {
                 json p = { { "number", utf8( pad->GetNumber() ) },
                            { "type", attribName( pad->GetAttribute() ) },
                            { "shape", shapeName( pad->GetShape( PADSTACK::ALL_LAYERS ) ) },
                            { "x_mm", mmOf( pad->GetFPRelativePosition().x ) },
                            { "y_mm", mmOf( pad->GetFPRelativePosition().y ) },
                            { "width_mm", mmOf( pad->GetSize( PADSTACK::ALL_LAYERS ).x ) },
                            { "height_mm", mmOf( pad->GetSize( PADSTACK::ALL_LAYERS ).y ) } };

                 if( pad->HasHole() )
                     p["drill_mm"] = mmOf( pad->GetDrillSize().x );

                 pads.push_back( p );
             }

             BOX2I box = fp->GetBoundingBox( false );

             return json{ { "id", id },
                          { "description", utf8( fp->GetLibDescription() ) },
                          { "keywords", utf8( fp->GetKeywords() ) },
                          { "width_mm", mmOf( box.GetWidth() ) },
                          { "height_mm", mmOf( box.GetHeight() ) },
                          { "pads", pads } };
         } );

    add( aTools, "replace_footprint",
         "Exchange the footprint of a placed part for another library footprint (id \"library:name\"), for example "
         "to fix a wrong package or pinout. Position, orientation, side, reference, value and schematic link are "
         "kept; each pad keeps its net by pad NUMBER. The tracks stay where they are, so check them afterwards. "
         "Returns \"lost_nets\" (old pads whose number has no pad in the new footprint) and \"unconnected_pads\" "
         "(new copper pads that got no net): a non-empty list means the pinouts differ and the copper or the "
         "schematic needs fixing. Other fields of the old footprint are not carried over.",
         R"({"type":"object","properties":{"ref":{"type":"string"},"footprint":{"type":"string"}},
            "required":["ref","footprint"]})",
         true,
         [&aS]( const json& a )
         {
             BOARD&                     b = *aS.board;
             FOOTPRINT&                 old = findFootprint( b, a );
             std::string                id = a.at( "footprint" ).get<std::string>();
             std::unique_ptr<FOOTPRINT> fresh = loadFootprint( b, id );

             PCB_LAYER_ID layer = old.GetLayer() == B_Cu ? B_Cu : F_Cu;

             place( *fresh, old.GetPosition(), old.GetOrientationDegrees(), layer );
             fresh->SetReference( old.GetReference() );
             fresh->SetValue( old.GetValue() );
             fresh->SetPath( old.GetPath() );
             fresh->SetSheetname( old.GetSheetname() );
             fresh->SetSheetfile( old.GetSheetfile() );
             fresh->SetLocked( old.IsLocked() );

             // A pad finds its net through the board, so the footprint needs its parent first
             fresh->SetParent( &b );

             // Net by pad number: the first old pad of a number that has a net decides
             std::map<wxString, PAD*> oldByNumber;

             for( PAD* pad : old.Pads() )
             {
                 if( pad->GetNetCode() > 0 && !oldByNumber.count( pad->GetNumber() ) )
                     oldByNumber[pad->GetNumber()] = pad;
             }

             std::set<wxString> newNumbers;
             json               unconnected = json::array();

             for( PAD* pad : fresh->Pads() )
             {
                 newNumbers.insert( pad->GetNumber() );
                 auto match = oldByNumber.find( pad->GetNumber() );

                 if( match != oldByNumber.end() && pad->IsOnCopperLayer() )
                 {
                     pad->SetNetCode( match->second->GetNetCode() );
                     pad->SetPinFunction( match->second->GetPinFunction() );
                     pad->SetPinType( match->second->GetPinType() );
                 }
                 else if( pad->IsOnCopperLayer() )
                 {
                     pad->SetNetCode( NETINFO_LIST::UNCONNECTED );
                     unconnected.push_back( utf8( pad->GetNumber() ) );
                 }
             }

             json lost = json::array();

             for( const auto& [number, pad] : oldByNumber )
             {
                 if( !newNumbers.count( number ) )
                     lost.push_back( { { "pad", utf8( number ) }, { "net", utf8( pad->GetNetname() ) } } );
             }

             wxString label = wxString::FromUTF8( "footprint " + utf8( old.GetReference() ) );
             FOOTPRINT* raw = fresh.get();

             if( aS.proposal )
             {
                 aS.proposal->Record( &old, CHT_REMOVE, label );
                 aS.proposal->Record( raw, CHT_ADD, label );
             }

             aS.commit().Remove( &old );
             aS.commit().Add( fresh.release() );
             aS.push();

             json r = placedJson( *raw );
             r["lost_nets"] = lost;
             r["unconnected_pads"] = unconnected;
             return r;
         } );

    add( aTools, "add_footprint",
         "Place a library footprint (id \"library:name\") on the board with reference ref (must be unused) at "
         "x_mm, y_mm. Defaults: rotation_deg 0, layer F.Cu (or B.Cu for the back). The pads have no nets; assign "
         "the footprint in the schematic and update the PCB to connect it. Returns the placed footprint.",
         R"({"type":"object","properties":{"footprint":{"type":"string"},"ref":{"type":"string"},
            "x_mm":{"type":"number"},"y_mm":{"type":"number"},"rotation_deg":{"type":"number"},
            "layer":{"type":"string","enum":["F.Cu","B.Cu"]}},"required":["footprint","ref","x_mm","y_mm"]})",
         true,
         [&aS]( const json& a )
         {
             BOARD&      b = *aS.board;
             std::string ref = a.at( "ref" ).get<std::string>();
             std::string layerName = a.value( "layer", "F.Cu" );

             if( ref.empty() )
                 throw TOOL_ERROR( "add_footprint: ref is empty" );

             if( b.FindFootprintByReference( wxString::FromUTF8( ref ) ) )
                 throw TOOL_ERROR( "add_footprint: reference " + ref + " is already used" );

             if( layerName != "F.Cu" && layerName != "B.Cu" )
                 throw TOOL_ERROR( "add_footprint: layer must be F.Cu or B.Cu" );

             std::unique_ptr<FOOTPRINT> fp = loadFootprint( b, a.at( "footprint" ).get<std::string>() );
             VECTOR2I                   at( pcbIUScale.mmToIU( a.at( "x_mm" ).get<double>() ),
                                            pcbIUScale.mmToIU( a.at( "y_mm" ).get<double>() ) );

             place( *fp, at, a.value( "rotation_deg", 0.0 ), layerName == "B.Cu" ? B_Cu : F_Cu );
             fp->SetReference( wxString::FromUTF8( ref ) );

             FOOTPRINT* raw = fp.get();

             if( aS.proposal )
                 aS.proposal->Record( raw, CHT_ADD, wxString::FromUTF8( "footprint " + ref ) );

             aS.commit().Add( fp.release() );
             aS.push();
             return placedJson( *raw );
         } );

    add( aTools, "delete_footprint",
         "Remove a footprint from the board by reference. Copper is NOT removed: tracks and vias that touched its "
         "pads stay and become orphaned. Returns \"orphaned_tracks\" (how many) and their \"nets\"; remove them "
         "with delete_tracks if they are not wanted.",
         R"({"type":"object","properties":{"ref":{"type":"string"}},"required":["ref"]})", true,
         [&aS]( const json& a )
         {
             BOARD&                  b = *aS.board;
             FOOTPRINT&              fp = findFootprint( b, a );
             std::string             ref = utf8( fp.GetReference() );

             if( fp.IsLocked() )
                 throw TOOL_ERROR( ref + " is locked; unlock it with lock_footprint first" );

             std::vector<PCB_TRACK*> orphans = touchingTracks( b, fp );
             std::set<std::string>   nets;

             for( PCB_TRACK* t : orphans )
                 nets.insert( utf8( t->GetNetname() ) );

             if( aS.proposal )
                 aS.proposal->Record( &fp, CHT_REMOVE, wxString::FromUTF8( "footprint " + ref ) );

             aS.commit().Remove( &fp );
             aS.push();
             return json{ { "deleted", ref }, { "orphaned_tracks", orphans.size() }, { "nets", nets } };
         } );
}
