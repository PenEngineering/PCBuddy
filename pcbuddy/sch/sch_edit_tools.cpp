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


#include <pcbuddy/sch/sch_edit_tools.h>

#include <lib_symbol.h>
#include <sch_label.h>
#include <sch_line.h>
#include <sch_no_connect.h>
#include <sch_pin.h>
#include <sch_reference_list.h>
#include <sch_screen.h>
#include <sch_sheet_path.h>
#include <sch_symbol.h>
#include <schematic.h>

#include <pcbuddy/agent/tool_registry.h>
#include <pcbuddy/core/proposal.h>
#include <pcbuddy/sch/sch_structure_tools.h>

#include <algorithm>
#include <cmath>
#include <map>

using json = nlohmann::json;


namespace
{

constexpr size_t LIST_CAP = 200;


std::string utf8( const wxString& aText )
{
    return std::string( aText.ToUTF8() );
}


wxString wx( const json& aArgs, const char* aKey )
{
    return wxString::FromUTF8( aArgs.at( aKey ).get<std::string>() );
}


void add( TOOL_REGISTRY& aTools, const std::string& aName, const std::string& aDescription, const std::string& aSchema,
          std::function<json( const json& )> aRun )
{
    PCBUDDY_TOOL tool;

    tool.name = aName;
    tool.description = aDescription;
    tool.inputSchema = json::parse( aSchema );
    tool.edits = !aName.starts_with( "list_" );
    tool.domain = TOOL_DOMAIN::SCH;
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


/// Snap to the 50 mil schematic grid so pins land where wires can reach them.
int gridIU( double aMm )
{
    return KiROUND( aMm / 1.27 ) * schIUScale.MilsToIU( 50 );
}


double mmOf( int aIU )
{
    return schIUScale.IUTomm( aIU );
}


VECTOR2I pointArg( const json& aArgs, const char* aX, const char* aY )
{
    return VECTOR2I( gridIU( aArgs.at( aX ).get<double>() ), gridIU( aArgs.at( aY ).get<double>() ) );
}


/// A symbol instance found by reference, with the sheet it sits on.
struct FOUND_SYMBOL
{
    SCH_SYMBOL*    symbol;
    SCH_SHEET_PATH sheet;
    int            unit;
};


wxString refName( const SCH_REFERENCE& aRef )
{
    return aRef.GetSymbol()->GetRef( &aRef.GetSheetPath(), false );
}


/// Every instance carrying a reference (one per unit of a multi-unit part), power symbols included.
std::vector<FOUND_SYMBOL> findSymbols( SCHEMATIC& aSchematic, const wxString& aRef )
{
    SCH_REFERENCE_LIST        refs;
    std::vector<FOUND_SYMBOL> found;

    aSchematic.Hierarchy().GetSymbols( refs, SYMBOL_FILTER_ALL );

    for( size_t i = 0; i < refs.GetCount(); ++i )
    {
        if( refName( refs[i] ) == aRef )
            found.push_back( { refs[i].GetSymbol(), refs[i].GetSheetPath(), refs[i].GetUnit() } );
    }

    if( found.empty() )
        throw TOOL_ERROR( "no symbol " + utf8( aRef ) );

    return found;
}


/// The one instance a tool acts on; a multi-unit part needs "unit" to say which.
FOUND_SYMBOL findOne( SCHEMATIC& aSchematic, const json& aArgs )
{
    wxString                  ref = wx( aArgs, "ref" );
    std::vector<FOUND_SYMBOL> found = findSymbols( aSchematic, ref );

    if( aArgs.contains( "unit" ) )
    {
        int unit = aArgs["unit"].get<int>();

        for( const FOUND_SYMBOL& f : found )
        {
            if( f.unit == unit )
                return f;
        }

        throw TOOL_ERROR( utf8( ref ) + " has no unit " + std::to_string( unit ) );
    }

    if( found.size() > 1 )
        throw TOOL_ERROR( utf8( ref ) + " has " + std::to_string( found.size() ) + " units; give \"unit\"" );

    return found[0];
}


/// A pin by {ref,pin,unit?}; aSheet, when given, gets the sheet its symbol sits on.
SCH_PIN* findPin( SCHEMATIC& aSchematic, const json& aArgs, SCH_SHEET_PATH* aSheet = nullptr )
{
    FOUND_SYMBOL f = findOne( aSchematic, aArgs );
    wxString     number = wx( aArgs, "pin" );

    for( SCH_PIN* pin : f.symbol->GetPins( &f.sheet ) )
    {
        if( pin->GetNumber() != number )
            continue;

        if( aSheet )
            *aSheet = f.sheet;

        return pin;
    }

    throw TOOL_ERROR( "no pin " + utf8( number ) + " on " + utf8( wx( aArgs, "ref" ) ) );
}


/// Change an item already in the schematic: recorded first in Manual mode, tracked by the editor in Auto.
void edit( SCH_EDIT_SESSION& aS, SCH_ITEM* aItem, SCH_SCREEN* aScreen, const wxString& aLabel,
           const std::function<void()>& aApply )
{
    if( aS.proposal )
        aS.proposal->Record( aItem, CHT_MODIFY, aLabel );

    if( aS.modifyItem )
        aS.modifyItem( aItem, aScreen, aApply );
    else
        aApply();

    aS.dirty = true;
}


void erase( SCH_EDIT_SESSION& aS, SCH_ITEM* aItem, SCH_SCREEN* aScreen, const wxString& aLabel )
{
    if( aS.proposal )
        aS.proposal->Record( aItem, CHT_REMOVE, aLabel );

    if( aS.removeItem )
        aS.removeItem( aItem, aScreen );
    else
        aScreen->Remove( aItem );

    aS.dirty = true;
}


/// Put a new item on aScreen, recorded first in Manual mode.
void place( SCH_EDIT_SESSION& aS, SCH_ITEM* aItem, SCH_SCREEN* aScreen, const wxString& aLabel )
{
    if( aS.proposal )
        aS.proposal->Record( aItem, CHT_ADD, aLabel );

    if( aS.addItem )
        aS.addItem( aItem, aScreen );
    else
        aScreen->Append( aItem );

    aS.dirty = true;
}


/// An item of one of the given types on any screen, with the screen that holds it.
std::pair<SCH_ITEM*, SCH_SCREEN*> findItem( SCHEMATIC& aSchematic, const std::string& aId,
                                            std::initializer_list<KICAD_T> aTypes )
{
    SCH_SCREENS screens( aSchematic.Root() );

    for( SCH_SCREEN* screen = screens.GetFirst(); screen; screen = screens.GetNext() )
    {
        for( KICAD_T type : aTypes )
        {
            for( SCH_ITEM* item : screen->Items().OfType( type ) )
            {
                if( item->m_Uuid.AsStdString() == aId )
                    return { item, screen };
            }
        }
    }

    return { nullptr, nullptr };
}


bool isWire( const SCH_ITEM* aItem )
{
    return aItem->Type() == SCH_LINE_T && static_cast<const SCH_LINE*>( aItem )->IsWire();
}


/// Find a label or wire by id; throws if there is none.
std::pair<SCH_ITEM*, SCH_SCREEN*> requireItem( SCHEMATIC& aSchematic, const json& aArgs, bool aWire )
{
    std::string id = aArgs.at( "id" ).get<std::string>();
    auto        found = aWire ? findItem( aSchematic, id, { SCH_LINE_T } )
                              : findItem( aSchematic, id, { SCH_LABEL_T, SCH_GLOBAL_LABEL_T, SCH_HIER_LABEL_T } );

    if( !found.first || ( aWire && !isWire( found.first ) ) )
        throw TOOL_ERROR( std::string( "no " ) + ( aWire ? "wire" : "label" ) + " with id " + id );

    return found;
}


const char* labelKind( const SCH_ITEM& aItem )
{
    return aItem.Type() == SCH_GLOBAL_LABEL_T ? "global" : aItem.Type() == SCH_HIER_LABEL_T ? "hierarchical" : "local";
}


json pointJson( const VECTOR2I& aAt )
{
    return { { "x_mm", mmOf( aAt.x ) }, { "y_mm", mmOf( aAt.y ) } };
}


json labelJson( const SCH_ITEM& aItem, const SCH_SCREEN& aScreen )
{
    json j = { { "id", aItem.m_Uuid.AsStdString() },
               { "kind", labelKind( aItem ) },
               { "text", utf8( static_cast<const SCH_TEXT&>( aItem ).GetText() ) },
               { "sheet_file", utf8( aScreen.GetFileName() ) } };

    j.update( pointJson( aItem.GetPosition() ) );
    return j;
}


json wireJson( const SCH_LINE& aLine )
{
    return { { "id", aLine.m_Uuid.AsStdString() },
             { "from", pointJson( aLine.GetStartPoint() ) },
             { "to", pointJson( aLine.GetEndPoint() ) } };
}


/// The highest number in use for each reference prefix, over every symbol including power ones.
std::map<wxString, int> highestNumbers( SCHEMATIC& aSchematic )
{
    SCH_REFERENCE_LIST      refs;
    std::map<wxString, int> highest;

    aSchematic.Hierarchy().GetSymbols( refs, SYMBOL_FILTER_ALL );

    for( size_t i = 0; i < refs.GetCount(); ++i )
    {
        wxString name = refName( refs[i] );
        int      digits = 0;

        while( digits < (int) name.length() && wxIsdigit( name[name.length() - 1 - digits] ) )
            ++digits;

        long n = 0;

        if( digits > 0 && name.Right( digits ).ToLong( &n ) )
        {
            int& h = highest[name.Left( name.length() - digits )];
            h = std::max( h, static_cast<int>( n ) );
        }
    }

    return highest;
}


/// A library symbol by id: the schematic's own cache first, then the project libraries.
const LIB_SYMBOL* findLibSymbol( SCH_EDIT_SESSION& aS, const LIB_ID& aId )
{
    SCH_SCREENS screens( aS.schematic->Root() );
    wxString    key = aId.Format().wx_str();

    for( SCH_SCREEN* screen = screens.GetFirst(); screen; screen = screens.GetNext() )
    {
        auto it = screen->GetLibSymbols().find( key );

        if( it != screen->GetLibSymbols().end() )
            return it->second;
    }

    return aS.loadLibSymbol ? aS.loadLibSymbol( aId ) : nullptr;
}


/// The mandatory field a name stands for, if any.
bool mandatoryField( const wxString& aName, FIELD_T& aOut )
{
    static const std::map<wxString, FIELD_T> names = { { wxS( "value" ), FIELD_T::VALUE },
                                                       { wxS( "footprint" ), FIELD_T::FOOTPRINT },
                                                       { wxS( "datasheet" ), FIELD_T::DATASHEET },
                                                       { wxS( "description" ), FIELD_T::DESCRIPTION } };
    auto it = names.find( aName.Lower() );

    if( it == names.end() )
        return false;

    aOut = it->second;
    return true;
}


/**
 * True when the straight wire aFrom..aTo touches a pin of aPin's part placed anywhere but aFrom.
 */
bool crossesPin( const SCH_PIN& aPin, const VECTOR2I& aFrom, const VECTOR2I& aTo )
{
    const SCH_SYMBOL* symbol = dynamic_cast<const SCH_SYMBOL*>( aPin.GetParentSymbol() );

    if( !symbol )
        return false;

    BOX2I span = BOX2I( aFrom, aTo - aFrom ).Normalize();

    for( const SCH_PIN* pin : symbol->GetPins( nullptr ) )
    {
        VECTOR2I p = pin->GetPosition();

        if( p != aFrom && span.Contains( p ) )
            return true;
    }

    return false;
}


/**
 * The wire from aPin to where aPower (still at the pin, unrotated) should sit so it points its own way,
 * down for ground and up for a supply, and moves aPower there.  Empty when it fits right on the pin.  A
 * pin facing sideways or the symbol's own way gets a stub of 100 mil steps (up to 1200, outward or, for an
 * up or down pin, sideways) until the symbol and its text clear everything else on aScreen; a pin facing
 * the opposite way goes out 100 mil, then
 * round the left of its part.
 */
std::vector<VECTOR2I> powerStub( const SCH_PIN& aPin, SCH_SYMBOL& aPower, SCH_SCREEN* aScreen )
{
    VECTOR2I at = aPin.GetPosition();
    VECTOR2I out = PCBuddyPinOutward( aPin );
    int      body = aPower.GetBodyBoundingBox().Centre().y - at.y;
    VECTOR2I want( 0, ( body > 0 ) - ( body < 0 ) );
    int      step = schIUScale.MilsToIU( 100 );

    if( want == VECTOR2I() || out == VECTOR2I() )
        return {};

    if( out == -want )
    {
        int grid = schIUScale.MilsToIU( 50 );
        int left = aPin.GetParentSymbol()->GetBoundingBox().GetLeft() - step;

        std::vector<VECTOR2I> path = { at, at + out * step };
        path.push_back( VECTOR2I( (int) std::floor( (double) left / grid ) * grid, path.back().y ) );
        aPower.SetPosition( path.back() );
        return path;
    }

    int first = out == want ? 0 : 1;

    // A pin facing up or down can also go sideways, past a neighbour facing it
    std::vector<VECTOR2I> dirs = { out };

    if( out.x == 0 )
        dirs.insert( dirs.end(), { VECTOR2I( 1, 0 ), VECTOR2I( -1, 0 ) } );

    for( int k = first; k <= 12; ++k )
    {
        for( const VECTOR2I& dir : dirs )
        {
            if( k == 0 && dir != out )
                continue;

            aPower.SetPosition( at + dir * ( step * k ) );
            aPower.AutoplaceFields( aScreen, AUTOPLACE_MANUAL );

            // A sideways stub must not run onto another pin of the same part: that would short the nets
            if( dir != out && crossesPin( aPin, at, aPower.GetPosition() ) )
                continue;

            if( PCBuddyAreaFree( aScreen, aPower.GetBoundingBox(), aPin.GetParentSymbol() ) )
                return k ? std::vector<VECTOR2I>{ at, aPower.GetPosition() } : std::vector<VECTOR2I>();
        }
    }

    aPower.SetPosition( at + out * ( step * first ) );
    return first ? std::vector<VECTOR2I>{ at, aPower.GetPosition() } : std::vector<VECTOR2I>();
}


void deleteSymbol( SCH_EDIT_SESSION& aS, const json& aArgs )
{
    FOUND_SYMBOL f = findOne( *aS.schematic, aArgs );

    erase( aS, f.symbol, f.sheet.LastScreen(), f.symbol->GetRef( &f.sheet, false ) );
}


void setFlags( SCH_EDIT_SESSION& aS, const json& aArgs )
{
    std::optional<bool> dnp, noBom, noBoard;

    if( aArgs.contains( "dnp" ) )
        dnp = aArgs["dnp"].get<bool>();

    if( aArgs.contains( "exclude_from_bom" ) )
        noBom = aArgs["exclude_from_bom"].get<bool>();

    if( aArgs.contains( "exclude_from_board" ) )
        noBoard = aArgs["exclude_from_board"].get<bool>();

    if( aArgs.contains( "in_bom" ) )
    {
        if( noBom && *noBom == aArgs["in_bom"].get<bool>() )
            throw TOOL_ERROR( "set_symbol_flags: in_bom contradicts exclude_from_bom" );

        noBom = !aArgs["in_bom"].get<bool>();
    }

    if( !dnp && !noBom && !noBoard )
        throw TOOL_ERROR( "set_symbol_flags: give at least one flag" );

    for( FOUND_SYMBOL& f : findSymbols( *aS.schematic, wx( aArgs, "ref" ) ) )
    {
        edit( aS, f.symbol, f.sheet.LastScreen(), wx( aArgs, "ref" ),
              [&]()
              {
                  if( dnp )
                      f.symbol->SetDNP( *dnp );

                  if( noBom )
                      f.symbol->SetExcludedFromBOM( *noBom );

                  if( noBoard )
                      f.symbol->SetExcludedFromBoard( *noBoard );
              } );
    }
}

} // namespace


void RegisterSchEditTools( TOOL_REGISTRY& aTools, SCH_EDIT_SESSION& aS )
{
    add( aTools, "delete_symbol",
         "Delete a symbol (power symbols too) by reference. Wires and labels on its pins stay. For a multi-unit "
         "part give \"unit\" to delete one unit. Returns the reference deleted.",
         R"({"type":"object","properties":{"ref":{"type":"string"},"unit":{"type":"integer"}},"required":["ref"]})",
         [&aS]( const json& a )
         {
             deleteSymbol( aS, a );
             return json{ { "deleted", a["ref"] } };
         } );

    add( aTools, "move_symbol",
         "Move and/or reorient a symbol; its fields move with it. Give x_mm and y_mm together for the new "
         "position of the symbol origin (snapped to the 50 mil grid), rotation_deg (0, 90, 180 or 270, absolute, "
         "counterclockwise) and/or mirror (none, x = mirrored about the horizontal axis, y = about the vertical "
         "axis). Anything omitted is kept. Wires do not follow the symbol. For a multi-unit part give \"unit\".",
         R"({"type":"object","properties":{"ref":{"type":"string"},"unit":{"type":"integer"},"x_mm":{"type":"number"},)"
         R"("y_mm":{"type":"number"},"rotation_deg":{"type":"number"},)"
         R"("mirror":{"type":"string","enum":["none","x","y"]}},"required":["ref"]})",
         [&aS]( const json& a )
         {
             FOUND_SYMBOL f = findOne( *aS.schematic, a );

             if( a.contains( "x_mm" ) != a.contains( "y_mm" ) )
                 throw TOOL_ERROR( "move_symbol: give x_mm and y_mm together" );

             if( !a.contains( "x_mm" ) && !a.contains( "rotation_deg" ) && !a.contains( "mirror" ) )
                 throw TOOL_ERROR( "move_symbol: nothing to change" );

             int orientation = f.symbol->GetOrientation();
             int mirror = orientation & ( SYM_MIRROR_X | SYM_MIRROR_Y );
             int angle = orientation & ~( SYM_MIRROR_X | SYM_MIRROR_Y );

             if( a.contains( "rotation_deg" ) )
             {
                 double deg = a["rotation_deg"].get<double>();
                 int    quarters = static_cast<int>( std::lround( deg / 90 ) );

                 if( std::abs( deg - quarters * 90 ) > 1e-6 )
                     throw TOOL_ERROR( "move_symbol: rotation_deg must be a multiple of 90" );

                 static const int angles[] = { SYM_ORIENT_0, SYM_ORIENT_90, SYM_ORIENT_180, SYM_ORIENT_270 };
                 angle = angles[( ( quarters % 4 ) + 4 ) % 4];
             }

             if( a.contains( "mirror" ) )
             {
                 std::string m = a["mirror"].get<std::string>();

                 if( m != "none" && m != "x" && m != "y" )
                     throw TOOL_ERROR( "move_symbol: mirror must be none, x or y" );

                 mirror = m == "x" ? SYM_MIRROR_X : m == "y" ? SYM_MIRROR_Y : 0;
             }

             VECTOR2I at = a.contains( "x_mm" ) ? pointArg( a, "x_mm", "y_mm" ) : f.symbol->GetPosition();
             bool     moved = false;

             edit( aS, f.symbol, f.sheet.LastScreen(), f.symbol->GetRef( &f.sheet, false ),
                   [&]()
                   {
                       f.symbol->SetOrientation( angle | mirror );
                       f.symbol->SetPosition( at );
                       moved = PCBuddySettleSymbol( *f.symbol, f.sheet.LastScreen(), true );
                   } );

             json out = { { "ref", a["ref"] }, { "at", pointJson( f.symbol->GetPosition() ) } };

             if( moved )
                 out["note"] = "the spot asked for ran into other items, so it went to the nearest free one";

             return out;
         } );

    add( aTools, "set_symbol_field",
         "Set a field of a symbol by reference: Value, Footprint (library:name, this is how a footprint is "
         "assigned), Datasheet, Description, or any custom field such as MPN or Manufacturer. A custom field "
         "that does not exist yet is created (hidden); custom names are case sensitive. Reference cannot be set "
         "here (use annotate). An empty value clears the field. Applies to every unit of a multi-unit part.",
         R"({"type":"object","properties":{"ref":{"type":"string"},"field":{"type":"string"},)"
         R"("value":{"type":"string"}},"required":["ref","field","value"]})",
         [&aS]( const json& a )
         {
             wxString name = wx( a, "field" ).Trim().Trim( false );
             wxString value = wx( a, "value" );
             FIELD_T  id = FIELD_T::USER;
             bool     known = mandatoryField( name, id );

             if( name.IsEmpty() )
                 throw TOOL_ERROR( "set_symbol_field: empty field name" );

             if( name.Lower() == wxS( "reference" ) )
                 throw TOOL_ERROR( "set_symbol_field: use annotate to change references" );

             bool created = false;

             for( FOUND_SYMBOL& f : findSymbols( *aS.schematic, wx( a, "ref" ) ) )
             {
                 created |= !known && !f.symbol->GetField( name );

                 edit( aS, f.symbol, f.sheet.LastScreen(), wx( a, "ref" ),
                       [&]()
                       {
                           if( known )
                           {
                               f.symbol->GetField( id )->SetText( value );
                           }
                           else if( SCH_FIELD* field = f.symbol->GetField( name ) )
                           {
                               field->SetText( value );
                           }
                           else
                           {
                               SCH_FIELD fresh( f.symbol, FIELD_T::USER, name );

                               fresh.SetText( value );
                               fresh.SetVisible( false );
                               f.symbol->AddField( fresh );
                           }
                       } );
             }

             return json{ { "ref", a["ref"] }, { "field", utf8( name ) }, { "created", created } };
         } );

    add( aTools, "set_symbol_flags",
         "Set flags of a symbol by reference: dnp (do not populate), exclude_from_bom, exclude_from_board and "
         "in_bom (the inverse of exclude_from_bom). Give at least one; omitted flags are kept. Applies to every "
         "unit of a multi-unit part.",
         R"({"type":"object","properties":{"ref":{"type":"string"},"dnp":{"type":"boolean"},)"
         R"("exclude_from_bom":{"type":"boolean"},"exclude_from_board":{"type":"boolean"},)"
         R"("in_bom":{"type":"boolean"}},"required":["ref"]})",
         [&aS]( const json& a )
         {
             setFlags( aS, a );

             FOUND_SYMBOL f = findSymbols( *aS.schematic, wx( a, "ref" ) )[0];

             return json{ { "ref", a["ref"] },
                          { "dnp", f.symbol->GetDNP() },
                          { "exclude_from_bom", f.symbol->GetExcludedFromBOM() },
                          { "exclude_from_board", f.symbol->GetExcludedFromBoard() } };
         } );

    add( aTools, "annotate",
         "Give every unannotated symbol (reference ending in ?, such as R? or #PWR?) the next free number for its "
         "prefix. Order is deterministic: by sheet, then top to bottom, then left to right. Existing references "
         "are never changed. Each unit of a multi-unit part counts as a separate symbol. Returns the new "
         "references.",
         R"({"type":"object","properties":{}})",
         [&aS]( const json& )
         {
             SCH_REFERENCE_LIST refs;
             aS.schematic->Hierarchy().GetSymbols( refs, SYMBOL_FILTER_ALL );

             std::vector<SCH_REFERENCE> todo;

             for( size_t i = 0; i < refs.GetCount(); ++i )
             {
                 if( refName( refs[i] ).EndsWith( wxS( "?" ) ) )
                     todo.push_back( refs[i] );
             }

             std::sort( todo.begin(), todo.end(),
                        []( const SCH_REFERENCE& l, const SCH_REFERENCE& r )
                        {
                            int sheet = l.GetSheetPath().PathAsString().Cmp( r.GetSheetPath().PathAsString() );
                            VECTOR2I lp = l.GetSymbol()->GetPosition(), rp = r.GetSymbol()->GetPosition();

                            if( sheet != 0 )
                                return sheet < 0;

                            if( lp.y != rp.y )
                                return lp.y < rp.y;

                            if( lp.x != rp.x )
                                return lp.x < rp.x;

                            return l.GetSymbol()->m_Uuid < r.GetSymbol()->m_Uuid;
                        } );

             std::map<wxString, int> next = highestNumbers( *aS.schematic );
             json                    out = json::array();

             for( SCH_REFERENCE& r : todo )
             {
                 SCH_SYMBOL* symbol = r.GetSymbol();
                 wxString    prefix = refName( r );
                 prefix.RemoveLast();

                 wxString ref = prefix + wxString::Format( wxS( "%d" ), ++next[prefix] );

                 edit( aS, symbol, r.GetSheetPath().LastScreen(), ref,
                       [&]() { symbol->SetRef( &r.GetSheetPath(), ref ); } );
                 out.push_back( { { "id", symbol->m_Uuid.AsStdString() }, { "ref", utf8( ref ) } } );
             }

             return json{ { "annotated", out } };
         } );

    add( aTools, "list_labels",
         "Local, global and hierarchical labels with id, kind, text and position in mm, optionally filtered by "
         "a substring of the text. At most 200 are returned; \"truncated\" says if more matched. Use the id with "
         "edit_label and delete_label.",
         R"({"type":"object","properties":{"filter":{"type":"string"}}})",
         [&aS]( const json& a )
         {
             wxString    filter = wxString::FromUTF8( a.value( "filter", "" ) ).Lower();
             SCH_SCREENS screens( aS.schematic->Root() );
             json        out = json::array();
             bool        truncated = false;

             for( SCH_SCREEN* screen = screens.GetFirst(); screen && !truncated; screen = screens.GetNext() )
             {
                 for( KICAD_T type : { SCH_LABEL_T, SCH_GLOBAL_LABEL_T, SCH_HIER_LABEL_T } )
                 {
                     for( SCH_ITEM* item : screen->Items().OfType( type ) )
                     {
                         if( !filter.IsEmpty()
                             && !static_cast<SCH_TEXT*>( item )->GetText().Lower().Contains( filter ) )
                             continue;

                         if( out.size() >= LIST_CAP )
                         {
                             truncated = true;
                             break;
                         }

                         out.push_back( labelJson( *item, *screen ) );
                     }
                 }
             }

             return json{ { "labels", out }, { "truncated", truncated } };
         } );

    add( aTools, "edit_label",
         "Rename and/or move a label by id (from list_labels). Give text and/or x_mm and y_mm together "
         "(snapped to the 50 mil grid). Renaming a label changes the net of everything it touches.",
         R"({"type":"object","properties":{"id":{"type":"string"},"text":{"type":"string"},)"
         R"("x_mm":{"type":"number"},"y_mm":{"type":"number"}},"required":["id"]})",
         [&aS]( const json& a )
         {
             auto [item, screen] = requireItem( *aS.schematic, a, false );

             if( a.contains( "x_mm" ) != a.contains( "y_mm" ) )
                 throw TOOL_ERROR( "edit_label: give x_mm and y_mm together" );

             if( !a.contains( "text" ) && !a.contains( "x_mm" ) )
                 throw TOOL_ERROR( "edit_label: nothing to change" );

             if( a.contains( "text" ) && a["text"].get<std::string>().empty() )
                 throw TOOL_ERROR( "edit_label: empty text" );

             SCH_TEXT* label = static_cast<SCH_TEXT*>( item );

             edit( aS, item, screen, label->GetText(),
                   [&]()
                   {
                       if( a.contains( "text" ) )
                           label->SetText( wx( a, "text" ) );

                       if( a.contains( "x_mm" ) )
                           label->SetPosition( pointArg( a, "x_mm", "y_mm" ) );
                   } );

             return labelJson( *item, *screen );
         } );

    add( aTools, "delete_label", "Delete a label by id (from list_labels).",
         R"({"type":"object","properties":{"id":{"type":"string"}},"required":["id"]})",
         [&aS]( const json& a )
         {
             auto [item, screen] = requireItem( *aS.schematic, a, false );

             erase( aS, item, screen, static_cast<SCH_TEXT*>( item )->GetText() );
             return json{ { "deleted", a["id"] } };
         } );

    add( aTools, "add_power_symbol",
         "Place a power symbol (GND, +3V3, +5V ...) from the power library at a pin ({ref,pin}, which connects "
         "it, on the pin's sheet; ground always points down and supplies up, so when the pin faces another "
         "way a short wire stub joins it to the symbol and its ids come back as \"wires\") or at "
         "x_mm/y_mm (snapped to the 50 mil grid) on sheet (a path or name from list_sheets; default the root). "
         "When the power library "
         "has no symbol of that name a global label of that name is placed instead. Returns \"kind\" "
         "(power_symbol or global_label) and the reference or label id.",
         R"({"type":"object","properties":{"name":{"type":"string"},"ref":{"type":"string"},)"
         R"("pin":{"type":"string"},"x_mm":{"type":"number"},"y_mm":{"type":"number"},)"
         R"("sheet":{"type":"string"}},"required":["name"]})",
         [&aS]( const json& a )
         {
             wxString name = wx( a, "name" );

             if( name.IsEmpty() )
                 throw TOOL_ERROR( "add_power_symbol: empty name" );

             VECTOR2I       at;
             SCH_SHEET_PATH sheet;
             SCH_PIN*       pin = nullptr;

             if( a.contains( "ref" ) )
             {
                 pin = findPin( *aS.schematic, a, &sheet );
                 at = pin->GetPosition();
             }
             else if( a.contains( "x_mm" ) && a.contains( "y_mm" ) )
             {
                 at = pointArg( a, "x_mm", "y_mm" );
                 sheet = PCBuddyFindSheet( *aS.schematic, wxString::FromUTF8( a.value( "sheet", "" ) ) );
             }
             else
                 throw TOOL_ERROR( "add_power_symbol: give ref and pin, or x_mm and y_mm" );

             LIB_ID id( wxS( "power" ), name );
             const LIB_SYMBOL* lib = findLibSymbol( aS, id );

             if( !lib || !lib->IsPower() )
             {
                 SCH_GLOBALLABEL* label = new SCH_GLOBALLABEL( at, name );

                 if( pin )
                     PCBuddyOrientLabel( *label, *pin );

                 place( aS, label, sheet.LastScreen(), name );
                 return json{ { "kind", "global_label" }, { "id", label->m_Uuid.AsStdString() } };
             }

             SCH_SYMBOL* symbol = new SCH_SYMBOL( *lib, id, &sheet, 1, 0, at );
             std::vector<VECTOR2I> path = pin ? powerStub( *pin, *symbol, sheet.LastScreen() )
                                                       : std::vector<VECTOR2I>();
             json                  wires = json::array();

             if( !path.empty() )
             {
                 wires = PCBuddyAddWires( aS, sheet.LastScreen(), path );
                 symbol->SetPosition( path.back() );
             }

             // At a pin it must stay put to connect
             bool moved = PCBuddySettleSymbol( *symbol, sheet.LastScreen(), !pin );

             wxString    ref = wxString::Format( wxS( "#PWR%02d" ),
                                                 highestNumbers( *aS.schematic )[wxS( "#PWR" )] + 1 );

             symbol->SetRef( &sheet, ref );
             place( aS, symbol, sheet.LastScreen(), ref );

             json out = { { "kind", "power_symbol" }, { "ref", utf8( ref ) } };

             if( !wires.empty() )
                 out["wires"] = wires;

             if( moved )
                 out["at"] = pointJson( symbol->GetPosition() );

             return out;
         } );

    add( aTools, "add_no_connect",
         "Put a no-connect flag on a pin, by reference and pin number, to mark it deliberately unconnected. "
         "Returns the flag's id.",
         R"({"type":"object","properties":{"ref":{"type":"string"},"pin":{"type":"string"},"unit":{"type":"integer"}},)"
         R"("required":["ref","pin"]})",
         [&aS]( const json& a )
         {
             SCH_SHEET_PATH  sheet;
             SCH_NO_CONNECT* flag = new SCH_NO_CONNECT( findPin( *aS.schematic, a, &sheet )->GetPosition() );

             place( aS, flag, sheet.LastScreen(), wx( a, "ref" ) + wxS( " pin " ) + wx( a, "pin" ) );
             return json{ { "id", flag->m_Uuid.AsStdString() } };
         } );

    add( aTools, "list_wires",
         "Wires with id and endpoints in mm. With {ref,pin} only the wires touching that pin; otherwise all wires "
         "of the schematic. At most 200 are returned; \"truncated\" says if more matched. Use the id with "
         "move_wire and delete_wire.",
         R"({"type":"object","properties":{"ref":{"type":"string"},"pin":{"type":"string"},"unit":{"type":"integer"}}})",
         [&aS]( const json& a )
         {
             std::optional<VECTOR2I> at;

             if( a.contains( "ref" ) && !a.contains( "pin" ) )
                 throw TOOL_ERROR( "list_wires: give pin with ref, or neither for all wires" );

             if( a.contains( "ref" ) )
                 at = findPin( *aS.schematic, a )->GetPosition();

             SCH_SCREENS screens( aS.schematic->Root() );
             json        out = json::array();
             bool        truncated = false;

             for( SCH_SCREEN* screen = screens.GetFirst(); screen && !truncated; screen = screens.GetNext() )
             {
                 for( SCH_ITEM* item : screen->Items().OfType( SCH_LINE_T ) )
                 {
                     SCH_LINE* line = static_cast<SCH_LINE*>( item );

                     if( !isWire( line ) )
                         continue;

                     if( at && line->GetStartPoint() != *at && line->GetEndPoint() != *at )
                         continue;

                     if( out.size() >= LIST_CAP )
                     {
                         truncated = true;
                         break;
                     }

                     out.push_back( wireJson( *line ) );
                 }
             }

             return json{ { "wires", out }, { "truncated", truncated } };
         } );

    add( aTools, "move_wire",
         "Set both endpoints of a wire by id (from list_wires), x1_mm,y1_mm to x2_mm,y2_mm, snapped to the 50 mil "
         "grid. Wires join whatever they touch, so a moved wire can short or open nets; check with run_erc.",
         R"({"type":"object","properties":{"id":{"type":"string"},"x1_mm":{"type":"number"},"y1_mm":{"type":"number"},)"
         R"("x2_mm":{"type":"number"},"y2_mm":{"type":"number"}},"required":["id","x1_mm","y1_mm","x2_mm","y2_mm"]})",
         [&aS]( const json& a )
         {
             auto     [item, screen] = requireItem( *aS.schematic, a, true );
             VECTOR2I p1 = pointArg( a, "x1_mm", "y1_mm" );
             VECTOR2I p2 = pointArg( a, "x2_mm", "y2_mm" );

             if( p1 == p2 )
                 throw TOOL_ERROR( "move_wire: a wire needs two different endpoints" );

             SCH_LINE* line = static_cast<SCH_LINE*>( item );

             edit( aS, item, screen, wxS( "wire" ),
                   [&]()
                   {
                       line->SetStartPoint( p1 );
                       line->SetEndPoint( p2 );
                   } );

             return wireJson( *line );
         } );

    add( aTools, "delete_wire", "Delete a wire by id (from list_wires).",
         R"({"type":"object","properties":{"id":{"type":"string"}},"required":["id"]})",
         [&aS]( const json& a )
         {
             auto [item, screen] = requireItem( *aS.schematic, a, true );

             erase( aS, item, screen, wxS( "wire" ) );
             return json{ { "deleted", a["id"] } };
         } );
}
