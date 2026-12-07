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

#include <pcbuddy/pcb/board_tools.h>

#include <board.h>
#include <board_commit.h>
#include <footprint.h>
#include <pad.h>
#include <pcb_field.h>
#include <pcb_shape.h>
#include <pcb_text.h>
#include <pcb_track.h>

#include <pcbuddy/agent/tool_registry.h>
#include <pcbuddy/core/proposal.h>

#include <algorithm>

using json = nlohmann::json;


namespace
{

constexpr size_t LIST_CAP = 200;
constexpr double MAX_BOARD_MM = 2000;


int iu( double aMm )
{
    return pcbIUScale.mmToIU( aMm );
}


double mmOf( int aIU )
{
    return pcbIUScale.IUTomm( aIU );
}


std::string utf8( const wxString& aText )
{
    return aText.ToUTF8().data();
}


json pointJson( const VECTOR2I& aAt )
{
    return { { "x_mm", mmOf( aAt.x ) }, { "y_mm", mmOf( aAt.y ) } };
}


PCB_LAYER_ID parseLayer( BOARD& aBoard, const std::string& aName )
{
    PCB_LAYER_ID layer = aBoard.GetLayerID( wxString::FromUTF8( aName ) );

    if( layer == UNDEFINED_LAYER )
        throw TOOL_ERROR( "unknown layer " + aName );

    return layer;
}


double positive( const json& aArgs, const char* aKey )
{
    double v = aArgs.at( aKey ).get<double>();

    if( v <= 0 )
        throw TOOL_ERROR( std::string( aKey ) + " must be above zero" );

    return v;
}


const char* kindOf( const PCB_TEXT& aText )
{
    if( aText.Type() != PCB_FIELD_T )
        return "board";

    const PCB_FIELD& field = static_cast<const PCB_FIELD&>( aText );
    return field.IsReference() ? "reference" : field.IsValue() ? "value" : "field";
}


json textJson( const PCB_TEXT& aText )
{
    json j = { { "id", aText.m_Uuid.AsStdString() },
               { "kind", kindOf( aText ) },
               { "text", utf8( aText.GetText() ) },
               { "layer", utf8( aText.GetLayerName() ) },
               { "at", pointJson( aText.GetPosition() ) },
               { "size_mm", mmOf( aText.GetTextHeight() ) },
               { "thickness_mm", mmOf( aText.GetTextThickness() ) },
               { "rotation_deg", aText.GetTextAngleDegrees() },
               { "mirrored", aText.IsMirrored() },
               { "visible", aText.IsVisible() } };

    if( aText.GetParentFootprint() )
        j["footprint"] = utf8( aText.GetParentFootprint()->GetReference() );

    return j;
}


/// The board text or footprint field with aId.
PCB_TEXT& resolveText( BOARD& aBoard, const std::string& aId )
{
    BOARD_ITEM* item = nullptr;

    try
    {
        item = aBoard.ResolveItem( KIID( aId ), true );
    }
    catch( const std::exception& )
    {
    }

    if( !item || ( item->Type() != PCB_TEXT_T && item->Type() != PCB_FIELD_T ) )
        throw TOOL_ERROR( "no text with id " + aId );

    return *static_cast<PCB_TEXT*>( item );
}


/// Copper-quality default: stroke a sixth of the height, never under 0.15 mm.
double defaultThickness( double aSizeMm )
{
    return std::max( 0.15, aSizeMm / 6 );
}


std::vector<PCB_SHAPE*> outlineShapes( BOARD& aBoard )
{
    std::vector<PCB_SHAPE*> out;

    for( BOARD_ITEM* item : aBoard.Drawings() )
    {
        if( item->Type() == PCB_SHAPE_T && item->GetLayer() == Edge_Cuts )
            out.push_back( static_cast<PCB_SHAPE*>( item ) );
    }

    return out;
}


json outlineJson( BOARD& aBoard )
{
    std::vector<PCB_SHAPE*> shapes = outlineShapes( aBoard );
    BOX2I                   box;

    for( PCB_SHAPE* s : shapes )
        box.Merge( s->GetBoundingBox() );

    json j = { { "shapes", shapes.size() } };

    if( !shapes.empty() )
    {
        j["x_mm"] = mmOf( box.GetX() );
        j["y_mm"] = mmOf( box.GetY() );
        j["width_mm"] = mmOf( box.GetWidth() );
        j["height_mm"] = mmOf( box.GetHeight() );
    }

    return j;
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

constexpr double SILK_GAP_MM = 0.16; // over the 0.15 mm fabs ask for


/// The area the strokes of a text cover; GetBoundingBox() adds margins that waste room.
BOX2I inkBox( const PCB_TEXT& aText )
{
    return aText.GetEffectiveTextShape( false )->BBox();
}


/// Move every visible silkscreen reference name that collides with something to the first free spot around its part.
json tidySilkscreen( PCB_EDIT_SESSION& aS )
{
    BOARD&         b = *aS.board;
    SHAPE_POLY_SET outline;
    bool           hasOutline = b.GetBoardPolygonOutlines( outline, false ) && outline.OutlineCount() > 0;
    int            gap = iu( SILK_GAP_MM );

    auto onSilk = []( const PCB_TEXT& aText )
    {
        return aText.IsVisible() && ( aText.GetLayer() == F_SilkS || aText.GetLayer() == B_SilkS );
    };

    // Everything a name must stay clear of, per side: pads, vias, part bodies, other silk
    std::vector<BOX2I> taken[2];

    auto side = []( PCB_LAYER_ID aLayer ) { return IsBackLayer( aLayer ) ? 1 : 0; };

    auto occupy = [&]( const BOARD_ITEM& aItem )
    {
        if( aItem.GetLayer() == F_SilkS || aItem.GetLayer() == B_SilkS )
        {
            const PCB_TEXT* text = dynamic_cast<const PCB_TEXT*>( &aItem );
            taken[side( aItem.GetLayer() )].push_back( text ? inkBox( *text ) : aItem.GetBoundingBox() );
        }
    };

    std::vector<std::pair<FOOTPRINT*, PCB_FIELD*>> names;

    for( FOOTPRINT* fp : b.Footprints() )
    {
        for( PAD* pad : fp->Pads() )
        {
            if( pad->IsOnLayer( F_Cu ) || pad->IsOnLayer( F_Mask ) )
                taken[0].push_back( pad->GetBoundingBox() );

            if( pad->IsOnLayer( B_Cu ) || pad->IsOnLayer( B_Mask ) )
                taken[1].push_back( pad->GetBoundingBox() );
        }

        fp->BuildCourtyardCaches();

        for( PCB_LAYER_ID courtyard : { F_CrtYd, B_CrtYd } )
        {
            const SHAPE_POLY_SET& body = fp->GetCourtyard( courtyard );

            if( body.OutlineCount() > 0 )
                taken[side( courtyard )].push_back( body.BBox() );
        }

        for( BOARD_ITEM* item : fp->GraphicalItems() )
        {
            if( item->Type() != PCB_TEXT_T || onSilk( *static_cast<PCB_TEXT*>( item ) ) )
                occupy( *item );
        }

        for( PCB_FIELD* field : fp->GetFields() )
        {
            if( !onSilk( *field ) )
                continue;

            if( field->IsReference() )
                names.push_back( { fp, field } );
            else
                occupy( *field );
        }
    }

    for( PCB_TRACK* track : b.Tracks() )
    {
        if( track->Type() == PCB_VIA_T )
        {
            taken[0].push_back( track->GetBoundingBox() );
            taken[1].push_back( track->GetBoundingBox() );
        }
    }

    for( BOARD_ITEM* item : b.Drawings() )
    {
        if( item->Type() != PCB_TEXT_T || onSilk( *static_cast<PCB_TEXT*>( item ) ) )
            occupy( *item );
    }

    auto isFree = [&]( const PCB_TEXT& aText )
    {
        BOX2I box = inkBox( aText );
        box.Inflate( gap );

        if( hasOutline )
        {
            for( const VECTOR2I& corner : { VECTOR2I( box.GetLeft(), box.GetTop() ), VECTOR2I( box.GetRight(), box.GetTop() ),
                                            VECTOR2I( box.GetLeft(), box.GetBottom() ),
                                            VECTOR2I( box.GetRight(), box.GetBottom() ) } )
            {
                if( !outline.Contains( corner ) )
                    return false;
            }
        }

        const std::vector<BOX2I>& list = taken[side( aText.GetLayer() )];

        return std::none_of( list.begin(), list.end(), [&]( const BOX2I& o ) { return box.Intersects( o ); } );
    };

    int  moved = 0, kept = 0;
    json hidden = json::array();

    // Names already clear keep their place; the rest are placed around them
    std::vector<std::pair<FOOTPRINT*, PCB_FIELD*>> blocked;

    for( const auto& [fp, name] : names )
    {
        if( isFree( *name ) )
        {
            occupy( *name );
            kept++;
        }
        else
        {
            blocked.push_back( { fp, name } );
        }
    }

    for( const auto& [fp, name] : blocked )
    {
        const SHAPE_POLY_SET& courtyard = fp->GetCourtyard( fp->IsFlipped() ? B_CrtYd : F_CrtYd );
        BOX2I                 body = courtyard.OutlineCount() > 0 ? courtyard.BBox() : fp->GetBoundingBox( false );
        PCB_FIELD             trial( *name );
        bool                  found = false;

        trial.SetHorizJustify( GR_TEXT_H_ALIGN_CENTER );
        trial.SetVertJustify( GR_TEXT_V_ALIGN_CENTER );

        for( double away : { 0.0, 0.6, 1.4 } )
        {
            for( int dir = 0; dir < 4 && !found; dir++ ) // above, below, left, right
            {
                for( double angle : { 0.0, 90.0 } )
                {
                    trial.SetTextAngleDegrees( angle );
                    trial.SetPosition( body.Centre() );

                    BOX2I    text = inkBox( trial );
                    VECTOR2I step( ( body.GetWidth() + text.GetWidth() ) / 2 + 2 * gap + iu( away ),
                                   ( body.GetHeight() + text.GetHeight() ) / 2 + 2 * gap + iu( away ) );
                    VECTOR2I at = body.Centre();

                    if( dir < 2 )
                        at.y += dir == 0 ? -step.y : step.y;
                    else
                        at.x += dir == 2 ? -step.x : step.x;

                    trial.SetPosition( at );

                    if( ( found = isFree( trial ) ) )
                        break;
                }
            }

            if( found )
                break;
        }

        if( aS.proposal )
            aS.proposal->Record( name, CHT_MODIFY, wxString::FromUTF8( "text \"" + utf8( name->GetText() ) + "\"" ) );

        aS.commit().Modify( name );

        if( found )
        {
            name->SetHorizJustify( GR_TEXT_H_ALIGN_CENTER );
            name->SetVertJustify( GR_TEXT_V_ALIGN_CENTER );
            name->SetTextAngle( trial.GetTextAngle() );
            name->SetPosition( trial.GetPosition() );
            occupy( *name );
            moved++;
        }
        else
        {
            name->SetVisible( false );
            hidden.push_back( utf8( fp->GetReference() ) );
        }
    }

    if( !blocked.empty() )
        aS.push();

    return { { "moved", moved }, { "kept", kept }, { "hidden", hidden } };
}

} // namespace


void RegisterBoardTools( TOOL_REGISTRY& aTools, PCB_EDIT_SESSION& aS )
{
    add( aTools, "list_text",
         "Text on the board: free text and every footprint's reference, value and other fields, with id, layer, "
         "position, size and visibility. Optional filter (substring of the text) and layer. Hidden fields other "
         "than reference and value are listed only with a filter. At most 200 are returned; \"truncated\" says "
         "if more matched.",
         R"({"type":"object","properties":{"filter":{"type":"string"},"layer":{"type":"string"}}})", false,
         [&aS]( const json& a )
         {
             BOARD&       b = *aS.board;
             wxString     filter = wxString::FromUTF8( a.value( "filter", "" ) ).Lower();
             PCB_LAYER_ID layer = a.contains( "layer" ) ? parseLayer( b, a["layer"].get<std::string>() ) : UNDEFINED_LAYER;
             json         list = json::array();
             bool         truncated = false;

             auto consider = [&]( PCB_TEXT& aText )
             {
                 if( layer != UNDEFINED_LAYER && aText.GetLayer() != layer )
                     return;

                 if( !filter.IsEmpty() && !aText.GetText().Lower().Contains( filter ) )
                     return;

                 // Datasheet, description and the like: hidden, rarely wanted, and most of an unfiltered list
                 if( filter.IsEmpty() && !aText.IsVisible() && std::string( kindOf( aText ) ) == "field" )
                     return;

                 if( list.size() >= LIST_CAP )
                     truncated = true;
                 else
                     list.push_back( textJson( aText ) );
             };

             for( BOARD_ITEM* item : b.Drawings() )
             {
                 if( item->Type() == PCB_TEXT_T )
                     consider( *static_cast<PCB_TEXT*>( item ) );
             }

             for( FOOTPRINT* fp : b.Footprints() )
             {
                 for( PCB_FIELD* field : fp->GetFields() )
                     consider( *field );
             }

             return json{ { "text", list }, { "truncated", truncated } };
         } );

    add( aTools, "add_text",
         "Add free text to the board, for example silkscreen labels. Defaults: layer F.SilkS, size 1 mm, stroke "
         "size/6 (at least 0.15 mm), no rotation; text on a back layer is mirrored. Keep silkscreen text at least "
         "1 mm high and clear of pads. Returns the new text's id.",
         R"({"type":"object","properties":{"text":{"type":"string"},"x_mm":{"type":"number"},"y_mm":{"type":"number"},
            "layer":{"type":"string"},"size_mm":{"type":"number"},"thickness_mm":{"type":"number"},
            "rotation_deg":{"type":"number"}},"required":["text","x_mm","y_mm"]})",
         true,
         [&aS]( const json& a )
         {
             BOARD&       b = *aS.board;
             std::string  text = a.at( "text" ).get<std::string>();
             PCB_LAYER_ID layer = a.contains( "layer" ) ? parseLayer( b, a["layer"].get<std::string>() ) : F_SilkS;
             double       size = a.contains( "size_mm" ) ? positive( a, "size_mm" ) : 1.0;
             double       thickness = a.contains( "thickness_mm" ) ? positive( a, "thickness_mm" ) : defaultThickness( size );

             if( text.empty() )
                 throw TOOL_ERROR( "add_text: text is empty" );

             auto item = std::make_unique<PCB_TEXT>( &b );

             item->SetText( wxString::FromUTF8( text ) );
             item->SetLayer( layer );
             item->SetTextSize( VECTOR2I( iu( size ), iu( size ) ) );
             item->SetTextThickness( iu( thickness ) );
             item->SetTextAngleDegrees( a.value( "rotation_deg", 0.0 ) );
             item->SetMirrored( IsBackLayer( layer ) );
             item->SetPosition( VECTOR2I( iu( a.at( "x_mm" ).get<double>() ), iu( a.at( "y_mm" ).get<double>() ) ) );

             PCB_TEXT* raw = item.get();

             if( aS.proposal )
                 aS.proposal->Record( raw, CHT_ADD, wxString::FromUTF8( "text \"" + text + "\"" ) );

             aS.commit().Add( item.release() );
             aS.push();
             return json{ { "text", textJson( *raw ) } };
         } );

    add( aTools, "edit_text",
         "Change a text by id (from list_text): text, x_mm and y_mm (together), layer, size_mm, thickness_mm, "
         "rotation_deg, visible. Works on free text and on footprint reference and value fields.",
         R"({"type":"object","properties":{"id":{"type":"string"},"text":{"type":"string"},"x_mm":{"type":"number"},
            "y_mm":{"type":"number"},"layer":{"type":"string"},"size_mm":{"type":"number"},
            "thickness_mm":{"type":"number"},"rotation_deg":{"type":"number"},"visible":{"type":"boolean"}},
            "required":["id"]})",
         true,
         [&aS]( const json& a )
         {
             BOARD&    b = *aS.board;
             PCB_TEXT& item = resolveText( b, a.at( "id" ).get<std::string>() );

             // Everything is checked before the first change, a throw leaves the board as it was
             PCB_LAYER_ID layer = a.contains( "layer" ) ? parseLayer( b, a["layer"].get<std::string>() ) : item.GetLayer();
             double       size = a.contains( "size_mm" ) ? positive( a, "size_mm" ) : mmOf( item.GetTextHeight() );
             double       thickness = a.contains( "thickness_mm" ) ? positive( a, "thickness_mm" ) : mmOf( item.GetTextThickness() );

             if( a.contains( "x_mm" ) != a.contains( "y_mm" ) )
                 throw TOOL_ERROR( "edit_text: give x_mm and y_mm together" );

             static const char* keys[] = { "text", "x_mm", "layer", "size_mm", "thickness_mm", "rotation_deg", "visible" };

             if( std::none_of( std::begin( keys ), std::end( keys ), [&]( const char* k ) { return a.contains( k ); } ) )
                 throw TOOL_ERROR( "edit_text: nothing to change" );

             if( aS.proposal )
                 aS.proposal->Record( &item, CHT_MODIFY, wxString::FromUTF8( "text \"" + utf8( item.GetText() ) + "\"" ) );

             aS.commit().Modify( &item );

             if( a.contains( "text" ) )
                 item.SetText( wxString::FromUTF8( a["text"].get<std::string>() ) );

             if( a.contains( "layer" ) && layer != item.GetLayer() )
             {
                 item.SetLayer( layer );
                 item.SetMirrored( IsBackLayer( layer ) );
             }

             if( a.contains( "size_mm" ) )
                 item.SetTextSize( VECTOR2I( iu( size ), iu( size ) ) );

             if( a.contains( "size_mm" ) || a.contains( "thickness_mm" ) )
                 item.SetTextThickness( iu( thickness ) );

             if( a.contains( "rotation_deg" ) )
                 item.SetTextAngleDegrees( a["rotation_deg"].get<double>() );

             if( a.contains( "visible" ) )
                 item.SetVisible( a["visible"].get<bool>() );

             if( a.contains( "x_mm" ) )
                 item.SetPosition( VECTOR2I( iu( a["x_mm"].get<double>() ), iu( a["y_mm"].get<double>() ) ) );

             aS.push();
             return json{ { "text", textJson( item ) } };
         } );

    add( aTools, "delete_text",
         "Delete free board text by id. Footprint reference and value fields cannot be deleted; hide them with "
         "edit_text visible=false.",
         R"({"type":"object","properties":{"id":{"type":"string"}},"required":["id"]})", true,
         [&aS]( const json& a )
         {
             std::string id = a.at( "id" ).get<std::string>();
             PCB_TEXT&   item = resolveText( *aS.board, id );

             if( item.Type() != PCB_TEXT_T )
                 throw TOOL_ERROR( "item " + id + " is a footprint field; hide it with edit_text visible=false" );

             if( aS.proposal )
                 aS.proposal->Record( &item, CHT_REMOVE, wxString::FromUTF8( "text \"" + utf8( item.GetText() ) + "\"" ) );

             aS.commit().Remove( &item );
             aS.push();
             return json{ { "deleted", id } };
         } );

    add( aTools, "tidy_silkscreen",
         "Arrange the silkscreen reference names: any name over a pad, via, part body, other silk or the board edge "
         "moves to a free spot beside its part, and is hidden if there is none. Sizes are unchanged. Run it after "
         "placement and routing. Returns moved, kept and the hidden refs.",
         R"({"type":"object","properties":{}})", true,
         [&aS]( const json& ) { return tidySilkscreen( aS ); } );

    add( aTools, "get_board_outline",
         "The board outline (Edge.Cuts): number of shapes and the bounding box x_mm, y_mm (top-left), width_mm, "
         "height_mm.",
         R"({"type":"object","properties":{}})", false, [&aS]( const json& ) { return outlineJson( *aS.board ); } );

    add( aTools, "set_board_outline",
         "Replace the board outline with a rectangle: x_mm, y_mm of the top-left corner, width_mm, height_mm, and "
         "optional corner_radius_mm for rounded corners. Every existing Edge.Cuts shape is removed, so a non-rectangular outline is lost. Returns the footprints "
         "left outside the new outline (outside_refs); move them or choose a larger board.",
         R"({"type":"object","properties":{"x_mm":{"type":"number"},"y_mm":{"type":"number"},
            "width_mm":{"type":"number"},"height_mm":{"type":"number"},"corner_radius_mm":{"type":"number"}},
            "required":["x_mm","y_mm","width_mm","height_mm"]})",
         true,
         [&aS]( const json& a )
         {
             BOARD& b = *aS.board;
             double x = a.at( "x_mm" ).get<double>();
             double y = a.at( "y_mm" ).get<double>();
             double w = positive( a, "width_mm" );
             double h = positive( a, "height_mm" );

             if( w > MAX_BOARD_MM || h > MAX_BOARD_MM )
                 throw TOOL_ERROR( "set_board_outline: a side above 2000 mm is not a board" );

             double radius = a.value( "corner_radius_mm", 0.0 );

             if( radius < 0 || radius > std::min( w, h ) / 2 )
                 throw TOOL_ERROR( "set_board_outline: corner_radius_mm must be between 0 and half the shorter side" );

             std::vector<PCB_SHAPE*> old = outlineShapes( b );
             int                     lineWidth = old.empty() ? iu( 0.05 ) : old.front()->GetWidth();

             for( PCB_SHAPE* s : old )
             {
                 if( aS.proposal )
                     aS.proposal->Record( s, CHT_REMOVE, wxS( "board outline" ) );

                 aS.commit().Remove( s );
             }

             auto rect = std::make_unique<PCB_SHAPE>( &b, SHAPE_T::RECTANGLE );

             rect->SetLayer( Edge_Cuts );
             rect->SetStart( VECTOR2I( iu( x ), iu( y ) ) );
             rect->SetEnd( VECTOR2I( iu( x + w ), iu( y + h ) ) );
             rect->SetCornerRadius( iu( radius ) );
             rect->SetWidth( lineWidth );
             rect->SetFilled( false );

             if( aS.proposal )
                 aS.proposal->Record( rect.get(), CHT_ADD, wxS( "board outline" ) );

             BOX2I area( VECTOR2I( iu( x ), iu( y ) ), VECTOR2I( iu( w ), iu( h ) ) );

             aS.commit().Add( rect.release() );
             aS.push();

             json outside = json::array();

             for( FOOTPRINT* fp : b.Footprints() )
             {
                 if( !area.Contains( fp->GetPosition() ) )
                     outside.push_back( utf8( fp->GetReference() ) );
             }

             json r = outlineJson( b );
             r["removed_shapes"] = old.size();
             r["outside_refs"] = outside;
             return r;
         } );
}
