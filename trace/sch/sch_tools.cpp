/*
 * This program source code file is part of Trace, a fork of KiCad.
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



#include <trace/sch/sch_tools.h>

#include <connection_graph.h>
#include <erc/erc.h>
#include <sch_label.h>
#include <sch_marker.h>
#include <lib_symbol.h>
#include <sch_screen.h>
#include <sch_pin.h>
#include <sch_reference_list.h>
#include <sch_sheet_path.h>
#include <sch_symbol.h>
#include <schematic.h>

#include <trace/agent/tool_registry.h>
#include <trace/core/guideline_lookup.h>
#include <trace/core/proposal.h>
#include <trace/sch/sch_structure_tools.h>

#include <algorithm>
#include <cmath>
#include <set>

using json = nlohmann::json;


namespace
{

constexpr size_t LIST_CAP = 200;


std::string utf8( const wxString& aText )
{
    return std::string( aText.ToUTF8() );
}


void add( TOOL_REGISTRY& aTools, const std::string& aName, const std::string& aDescription, const std::string& aSchema,
          bool aEdits, std::function<json( const json& )> aRun )
{
    TRACE_TOOL tool;

    tool.name = aName;
    tool.description = aDescription;
    tool.inputSchema = json::parse( aSchema );
    tool.edits = aEdits;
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


/// The reference as the editor shows it ("U1"), not SCH_REFERENCE's split prefix and number.
wxString refName( const SCH_REFERENCE& aRef )
{
    return aRef.GetSymbol()->GetRef( &aRef.GetSheetPath(), false );
}


SCH_REFERENCE_LIST symbols( SCHEMATIC& aSchematic )
{
    SCH_REFERENCE_LIST refs;
    aSchematic.Hierarchy().GetSymbols( refs, SYMBOL_FILTER_NON_POWER );
    return refs;
}

/// Rebuild the connection graph if an edit has changed the wiring since the last read.
void refresh( SCH_EDIT_SESSION& aS )
{
    if( !aS.dirty )
        return;

    aS.schematic->ConnectionGraph()->Recalculate( aS.schematic->Hierarchy(), true );
    aS.dirty = false;
}


/// Put a new item on aScreen, recorded first in Manual mode.
void place( SCH_EDIT_SESSION& aS, SCH_ITEM* aItem, SCH_SCREEN* aScreen )
{
    if( aS.proposal )
        aS.proposal->Record( aItem, CHT_ADD, wxS( "agent" ) );

    if( aS.addItem )
        aS.addItem( aItem, aScreen );
    else
        aScreen->Append( aItem );

    aS.dirty = true;
}


/// A pin of a symbol on any sheet, by reference and pin number.  aScreen gets the screen holding it.
SCH_PIN* findPin( SCH_EDIT_SESSION& aS, const json& aEnd, SCH_SCREEN*& aScreen )
{
    wxString           want = wxString::FromUTF8( aEnd.at( "ref" ).get<std::string>() );
    wxString           number = wxString::FromUTF8( aEnd.at( "pin" ).get<std::string>() );
    SCH_REFERENCE_LIST refs = symbols( *aS.schematic );

    for( size_t i = 0; i < refs.GetCount(); ++i )
    {
        if( refName( refs[i] ) != want )
            continue;

        for( SCH_PIN* pin : refs[i].GetSymbol()->GetPins( &refs[i].GetSheetPath() ) )
        {
            if( pin->GetNumber() == number )
            {
                aScreen = refs[i].GetSheetPath().LastScreen();
                return pin;
            }
        }

        throw TOOL_ERROR( "no pin " + utf8( number ) + " on " + utf8( want ) );
    }

    throw TOOL_ERROR( "no symbol " + utf8( want ) );
}


void addLabel( SCH_EDIT_SESSION& aS, const wxString& aName, const SCH_PIN& aPin, SCH_SCREEN* aScreen, bool aGlobal )
{
    if( aName.IsEmpty() )
        throw TOOL_ERROR( "empty net name" );

    SCH_LABEL_BASE* label = aGlobal ? static_cast<SCH_LABEL_BASE*>( new SCH_GLOBALLABEL( aPin.GetPosition(), aName ) )
                                    : new SCH_LABEL( aPin.GetPosition(), aName );

    TraceOrientLabel( *label, aPin );
    place( aS, label, aScreen );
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


/// The next free number for a reference prefix, over every symbol including power and unannotated ones.
int nextNumber( SCHEMATIC& aSchematic, const wxString& aPrefix )
{
    SCH_REFERENCE_LIST refs;
    aSchematic.Hierarchy().GetSymbols( refs, SYMBOL_FILTER_ALL );

    int highest = 0;

    for( size_t i = 0; i < refs.GetCount(); ++i )
    {
        wxString name = refName( refs[i] );
        long     n = 0;

        if( name.StartsWith( aPrefix ) && name.Mid( aPrefix.length() ).ToLong( &n ) )
            highest = std::max( highest, static_cast<int>( n ) );
    }

    return highest + 1;
}


/// Snap to the 50 mil schematic grid so pins land where wires can reach them.
int gridIU( double aMm )
{
    return KiROUND( aMm / 1.27 ) * schIUScale.MilsToIU( 50 );
}


/// [x, y] in mm, to 0.01 mm.
json mmPoint( const VECTOR2I& aAt )
{
    return { std::round( schIUScale.IUTomm( aAt.x ) * 100 ) / 100,
             std::round( schIUScale.IUTomm( aAt.y ) * 100 ) / 100 };
}


/// A symbol body or a piece of drawn text, for check_layout.
struct LAYOUT_ITEM
{
    BOX2I           box;
    json            name;  ///< "R1" for a body, "R1 Value" for a field, {label,id} for a label
    const SCH_ITEM* owner; ///< the symbol a body or field belongs to, or the label itself
};


/**
 * Overlapping symbol bodies, colliding text (visible fields and labels, with each other or with another
 * symbol's body) and labels whose anchor touches nothing, on every sheet.  Each list holds at most
 * LAYOUT_CAP findings.
 */
json checkLayout( SCH_EDIT_SESSION& aS )
{
    constexpr size_t LAYOUT_CAP = 50;
    const int        shrink = -schIUScale.mmToIU( 0.1 ); // touching is fine, overlapping is not

    json                 bodies = json::array(), texts = json::array(), dangling = json::array();
    bool                 truncated = false;
    std::set<SCH_SCREEN*> seen;

    auto finding = [&]( json& aList, const LAYOUT_ITEM& aA, const LAYOUT_ITEM& aB, const SCH_SHEET_PATH& aPath )
    {
        if( aList.size() >= LAYOUT_CAP )
        {
            truncated = true;
            return;
        }

        VECTOR2I meet = BOX2I( aA.box ).Intersect( aB.box ).Centre();
        json     j = { { "a", aA.name }, { "b", aB.name }, { "at", mmPoint( meet ) } };

        if( aPath.size() > 1 )
            j["sheet"] = utf8( aPath.PathHumanReadable() );

        aList.push_back( j );
    };

    for( const SCH_SHEET_PATH& path : aS.schematic->Hierarchy() )
    {
        SCH_SCREEN* screen = path.LastScreen();

        if( !seen.insert( screen ).second )
            continue;

        std::vector<LAYOUT_ITEM> body, text;

        for( SCH_ITEM* item : screen->Items().OfType( SCH_SYMBOL_T ) )
        {
            SCH_SYMBOL* symbol = static_cast<SCH_SYMBOL*>( item );
            wxString    ref = symbol->GetRef( &path, false );

            body.push_back( { symbol->GetBodyBoundingBox(), utf8( ref ), symbol } );

            for( const SCH_FIELD& field : symbol->GetFields() )
            {
                if( field.IsVisible() && !field.GetText().IsEmpty() )
                    text.push_back( { field.GetBoundingBox(), utf8( ref + wxS( " " ) + field.GetName() ), symbol } );
            }
        }

        screen->TestDanglingEnds( &path );

        for( KICAD_T type : { SCH_LABEL_T, SCH_GLOBAL_LABEL_T, SCH_HIER_LABEL_T } )
        {
            for( SCH_ITEM* item : screen->Items().OfType( type ) )
            {
                SCH_LABEL_BASE* label = static_cast<SCH_LABEL_BASE*>( item );
                json            name = { { "label", utf8( label->GetText() ) }, { "id", item->m_Uuid.AsStdString() } };

                text.push_back( { label->GetBoundingBox(), name, item } );

                if( label->IsDangling() )
                {
                    if( dangling.size() < LAYOUT_CAP )
                    {
                        name["at"] = mmPoint( label->GetPosition() );
                        dangling.push_back( name );
                    }
                    else
                    {
                        truncated = true;
                    }
                }
            }
        }

        for( std::vector<LAYOUT_ITEM>* items : { &body, &text } )
        {
            for( LAYOUT_ITEM& i : *items )
                i.box.Normalize().Inflate( shrink );
        }

        for( size_t i = 0; i < body.size(); ++i )
        {
            for( size_t j = i + 1; j < body.size(); ++j )
            {
                if( body[i].box.Intersects( body[j].box ) )
                    finding( bodies, body[i], body[j], path );
            }
        }

        for( size_t i = 0; i < text.size(); ++i )
        {
            for( size_t j = i + 1; j < text.size(); ++j )
            {
                if( text[i].box.Intersects( text[j].box ) )
                    finding( texts, text[i], text[j], path );
            }

            for( const LAYOUT_ITEM& b : body )
            {
                if( b.owner != text[i].owner && text[i].box.Intersects( b.box ) )
                    finding( texts, text[i], b, path );
            }
        }
    }

    return json{ { "overlapping_symbols", bodies },
                 { "text_collisions", texts },
                 { "dangling_labels", dangling },
                 { "truncated", truncated } };
}

} // namespace


void RegisterSchTools( TOOL_REGISTRY& aTools, SCH_EDIT_SESSION& aS )
{
    add( aTools, "get_schematic_summary", "Counts for the schematic: sheets and symbols.",
         R"({"type":"object","properties":{}})",
         false,
         [&aS]( const json& )
         {
             SCH_REFERENCE_LIST refs = symbols( *aS.schematic );

             return json{ { "sheets", static_cast<int>( aS.schematic->Hierarchy().size() ) },
                          { "symbols", static_cast<int>( refs.GetCount() ) } };
         } );

    add( aTools, "list_symbols",
         "Symbols with reference, value, footprint and library id, optionally filtered by a substring of the "
         "reference or value. At most 200 are returned; \"truncated\" says if more matched.",
         R"({"type":"object","properties":{"filter":{"type":"string"}}})", false,
         [&aS]( const json& a )
         {
             wxString           filter = wxString::FromUTF8( a.value( "filter", "" ) ).Lower();
             SCH_REFERENCE_LIST refs = symbols( *aS.schematic );
             json               out = json::array();
             bool               truncated = false;

             for( size_t i = 0; i < refs.GetCount(); ++i )
             {
                 const SCH_REFERENCE& ref = refs[i];
                 wxString             name = refName( ref );
                 wxString             value = ref.GetValue();

                 if( !filter.IsEmpty() && !name.Lower().Contains( filter ) && !value.Lower().Contains( filter ) )
                     continue;

                 if( out.size() >= LIST_CAP )
                 {
                     truncated = true;
                     break;
                 }

                 out.push_back( { { "ref", utf8( name ) },
                                  { "value", utf8( value ) },
                                  { "footprint", utf8( ref.GetFootprint() ) },
                                  { "lib_id", utf8( ref.GetSymbol()->GetLibId().Format() ) } } );
             }

             return json{ { "symbols", out }, { "truncated", truncated } };
         } );

    add( aTools, "get_symbol", "One symbol by reference, with each pin's number, name and net.",
         R"({"type":"object","properties":{"ref":{"type":"string"}},"required":["ref"]})", false,
         [&aS]( const json& a )
         {
             refresh( aS );

             wxString           want = wxString::FromUTF8( a.at( "ref" ).get<std::string>() );
             SCH_REFERENCE_LIST refs = symbols( *aS.schematic );

             for( size_t i = 0; i < refs.GetCount(); ++i )
             {
                 const SCH_REFERENCE& ref = refs[i];

                 if( refName( ref ) != want )
                     continue;

                 json pins = json::array();

                 for( SCH_PIN* pin : ref.GetSymbol()->GetPins( &ref.GetSheetPath() ) )
                 {
                     SCH_CONNECTION* conn = pin->Connection( &ref.GetSheetPath() );

                     pins.push_back( { { "number", utf8( pin->GetNumber() ) },
                                       { "name", utf8( pin->GetShownName() ) },
                                       { "net", conn ? utf8( conn->Name() ) : std::string() } } );
                 }

                 return json{ { "ref", utf8( want ) },
                              { "value", utf8( ref.GetValue() ) },
                              { "footprint", utf8( ref.GetFootprint() ) },
                              { "lib_id", utf8( ref.GetSymbol()->GetLibId().Format() ) },
                              { "pins", pins } };
             }

             throw TOOL_ERROR( "get_symbol: no symbol " + utf8( want ) );
         } );

    add( aTools, "add_symbol",
         "Place a library symbol on sheet (a path or name from list_sheets; default the root) at a position in mm "
         "(snapped to the 50 mil grid) and give it the next free reference. Returns the reference. Fails if lib_id "
         "is not in the schematic or the libraries.",
         R"({"type":"object","properties":{"lib_id":{"type":"string"},"value":{"type":"string"},)"
         R"("footprint":{"type":"string"},"x_mm":{"type":"number"},"y_mm":{"type":"number"},)"
         R"("sheet":{"type":"string"}},"required":["lib_id","x_mm","y_mm"]})",
         true,
         [&aS]( const json& a )
         {
             LIB_ID id;

             if( id.Parse( wxString::FromUTF8( a.at( "lib_id" ).get<std::string>() ) ) >= 0 )
                 throw TOOL_ERROR( "add_symbol: bad lib_id" );

             const LIB_SYMBOL* lib = findLibSymbol( aS, id );

             if( !lib )
                 throw TOOL_ERROR( "add_symbol: unknown symbol " + a.at( "lib_id" ).get<std::string>() );

             SCH_SHEET_PATH sheet = TraceFindSheet( *aS.schematic, wxString::FromUTF8( a.value( "sheet", "" ) ) );
             VECTOR2I       at( gridIU( a.at( "x_mm" ).get<double>() ), gridIU( a.at( "y_mm" ).get<double>() ) );

             auto symbol = std::make_unique<SCH_SYMBOL>( *lib, id, &sheet, 1, 0, at );

             wxString prefix = lib->GetReferenceField().GetText();

             while( prefix.EndsWith( wxS( "?" ) ) )
                 prefix.RemoveLast();

             wxString ref = prefix + wxString::Format( wxS( "%d" ), nextNumber( *aS.schematic, prefix ) );

             symbol->SetRef( &sheet, ref );

             if( a.contains( "value" ) )
                 symbol->SetValueFieldText( wxString::FromUTF8( a["value"].get<std::string>() ), &sheet );

             if( a.contains( "footprint" ) )
                 symbol->SetFootprintFieldText( wxString::FromUTF8( a["footprint"].get<std::string>() ) );

             SCH_SYMBOL* placed = symbol.release();

             if( aS.addItem )
                 aS.addItem( placed, sheet.LastScreen() );
             else
                 sheet.LastScreen()->Append( placed );

             return json{ { "ref", utf8( ref ) } };
         } );

    add( aTools, "add_label",
         "Put a net label on a pin. A local label joins nets only on its own sheet; global=true also joins power "
         "nets such as GND and +3.3V by name.",
         R"({"type":"object","properties":{"name":{"type":"string"},"ref":{"type":"string"},)"
         R"("pin":{"type":"string"},"global":{"type":"boolean"}},"required":["name","ref","pin"]})",
         true,
         [&aS]( const json& a )
         {
             SCH_SCREEN* screen = nullptr;
             SCH_PIN*    pin = findPin( aS, a, screen );

             addLabel( aS, wxString::FromUTF8( a.at( "name" ).get<std::string>() ), *pin, screen,
                       a.value( "global", false ) );
             return json{ { "labelled", true } };
         } );

    add( aTools, "connect",
         "Join a pin {ref,pin} to another pin {ref,pin} with an L-shaped wire, or to a named net {net,global?} "
         "with a label on the pin. Wires run horizontally then vertically; they join whatever they touch, so "
         "prefer nets for anything far away.",
         R"({"type":"object","properties":{"from":{"type":"object"},"to":{"type":"object"}},)"
         R"("required":["from","to"]})",
         true,
         [&aS]( const json& a )
         {
             SCH_SCREEN* fromScreen = nullptr;
             SCH_PIN*    from = findPin( aS, a.at( "from" ), fromScreen );
             json        to = a.at( "to" );

             if( to.contains( "net" ) )
             {
                 addLabel( aS, wxString::FromUTF8( to["net"].get<std::string>() ), *from, fromScreen,
                           to.value( "global", false ) );
                 return json{ { "connected", "net" } };
             }

             SCH_SCREEN* toScreen = nullptr;
             VECTOR2I    p1 = from->GetPosition();
             VECTOR2I    p2 = findPin( aS, to, toScreen )->GetPosition();

             if( toScreen != fromScreen )
                 throw TOOL_ERROR( "connect: a wire cannot cross sheets; connect to a net instead" );

             TraceAddWires( aS, fromScreen, { p1, VECTOR2I( p2.x, p1.y ), p2 } );
             return json{ { "connected", "wire" } };
         } );

    add( aTools, "update_pcb_from_schematic",
         "Bring the PCB in line with this schematic (new footprints, values, nets). Creates the board when the "
         "project has none. In Auto mode it applies at once and returns the update report; otherwise it opens the "
         "Update PCB dialog for the user to confirm.",
         R"({"type":"object","properties":{}})", true,
         [&aS]( const json& )
         {
             if( !aS.updatePcb )
                 throw TOOL_ERROR( "no schematic editor is available to update the PCB" );

             std::string report = aS.updatePcb();

             if( report.empty() )
                 return json{ { "opened", "update dialog" } };

             return json{ { "updated", true }, { "report", report.substr( 0, 4000 ) } };
         } );

    add( aTools, "run_erc",
         "Run the electrical rules check on the whole schematic. Replaces earlier ERC markers. Returns error "
         "and warning counts and the first 50 messages.",
         R"({"type":"object","properties":{}})", false,
         [&aS]( const json& )
         {
             refresh( aS );

             SCH_SCREENS screens( aS.schematic->Root() );
             screens.DeleteAllMarkers( MARKER_BASE::MARKER_ERC, false );

             ERC_TESTER tester( aS.schematic );
             tester.RunTests( nullptr, nullptr, nullptr, &aS.schematic->Project(), nullptr );

             int  errors = 0;
             int  warnings = 0;
             json messages = json::array();

             for( SCH_SCREEN* screen = screens.GetFirst(); screen; screen = screens.GetNext() )
             {
                 for( SCH_ITEM* item : screen->Items().OfType( SCH_MARKER_T ) )
                 {
                     SCH_MARKER* marker = static_cast<SCH_MARKER*>( item );

                     if( marker->IsExcluded() )
                         continue;

                     if( marker->GetSeverity() == RPT_SEVERITY_ERROR )
                         ++errors;
                     else
                         ++warnings;

                     if( messages.size() < 50 )
                         messages.push_back( utf8( marker->GetRCItem()->GetErrorMessage( false ) ) );
                 }
             }

             return json{ { "errors", errors }, { "warnings", warnings }, { "messages", messages } };
         } );

    add( aTools, "check_layout",
         "Check how the schematic reads: overlapping symbol bodies, colliding text (visible reference, value "
         "and other fields, and labels, with each other or running into another symbol's body) and dangling "
         "labels (anchor touching no pin or wire). Each finding names both items (ref, \"ref Field\" or "
         "{label,id}) and where they meet as [x_mm, y_mm]. Run it after placing and connecting, and fix "
         "everything it reports with move_symbol, edit_label or delete_label.",
         R"({"type":"object","properties":{}})", false,
         [&aS]( const json& ) { return checkLayout( aS ); } );

    aTools.RequireConfirm( "update_pcb_from_schematic" );
    RegisterGuidelineTool( aTools );
}
