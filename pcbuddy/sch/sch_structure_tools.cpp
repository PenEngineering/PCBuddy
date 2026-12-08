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


#include <pcbuddy/sch/sch_structure_tools.h>

#include <sch_io/sch_io.h>
#include <sch_io/sch_io_mgr.h>
#include <connection_graph.h>
#include <sch_connection.h>
#include <sch_junction.h>
#include <sch_label.h>
#include <sch_line.h>
#include <sch_pin.h>
#include <sch_reference_list.h>
#include <sch_screen.h>
#include <sch_sheet.h>
#include <sch_sheet_path.h>
#include <sch_sheet_pin.h>
#include <sch_symbol.h>
#include <schematic.h>
#include <trigo.h>
#include <project/net_settings.h>
#include <wildcards_and_files_ext.h>

#include <wx/filename.h>

#include <pcbuddy/agent/tool_registry.h>
#include <pcbuddy/core/proposal.h>

#include <deque>
#include <map>
#include <set>

using json = nlohmann::json;


namespace
{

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


json pointJson( const VECTOR2I& aAt )
{
    return { { "x_mm", schIUScale.IUTomm( aAt.x ) }, { "y_mm", schIUScale.IUTomm( aAt.y ) } };
}


VECTOR2I pointArg( const json& aArgs )
{
    return VECTOR2I( gridIU( aArgs.at( "x_mm" ).get<double>() ), gridIU( aArgs.at( "y_mm" ).get<double>() ) );
}


SCH_SHEET_PATH sheetArg( SCH_EDIT_SESSION& aS, const json& aArgs, const char* aKey )
{
    return PCBuddyFindSheet( *aS.schematic, aArgs.contains( aKey ) ? wx( aArgs, aKey ) : wxString() );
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


/// A pin named "REF.PIN" (U3.7), with the sheet its symbol sits on.
std::pair<SCH_PIN*, SCH_SHEET_PATH> findPin( SCHEMATIC& aSchematic, const wxString& aName )
{
    wxString ref = aName.BeforeFirst( '.' );
    wxString number = aName.AfterFirst( '.' );

    if( ref.IsEmpty() || number.IsEmpty() )
        throw TOOL_ERROR( "pin " + utf8( aName ) + " is not REF.PIN, e.g. U3.7" );

    SCH_REFERENCE_LIST refs;
    bool               found = false;

    aSchematic.Hierarchy().GetSymbols( refs, SYMBOL_FILTER_ALL );

    for( size_t i = 0; i < refs.GetCount(); ++i )
    {
        SCH_SYMBOL*           symbol = refs[i].GetSymbol();
        const SCH_SHEET_PATH& sheet = refs[i].GetSheetPath();

        if( symbol->GetRef( &sheet, false ) != ref )
            continue;

        found = true;

        for( SCH_PIN* pin : symbol->GetPins( &sheet ) )
        {
            if( pin->GetNumber() == number )
                return { pin, sheet };
        }
    }

    throw TOOL_ERROR( found ? "no pin " + utf8( number ) + " on " + utf8( ref ) : "no symbol " + utf8( ref ) );
}


LABEL_FLAG_SHAPE shapeArg( const json& aArgs )
{
    static const std::map<std::string, LABEL_FLAG_SHAPE> shapes = { { "input", L_INPUT },
                                                                    { "output", L_OUTPUT },
                                                                    { "bidirectional", L_BIDI },
                                                                    { "tri_state", L_TRISTATE },
                                                                    { "passive", L_UNSPECIFIED } };
    auto it = shapes.find( aArgs.value( "shape", "passive" ) );

    if( it == shapes.end() )
        throw TOOL_ERROR( "shape must be input, output, bidirectional, tri_state or passive" );

    return it->second;
}


json sheetJson( const SCH_SHEET_PATH& aPath )
{
    json j = { { "path", utf8( aPath.PathHumanReadable() ) },
               { "page", utf8( aPath.GetPageNumber() ) },
               { "file_name", utf8( wxFileName( aPath.LastScreen()->GetFileName() ).GetFullName() ) } };

    if( aPath.size() < 2 )
    {
        j["name"] = "root";
        return j;
    }

    SCH_SHEET* sheet = aPath.Last();
    json       pins = json::array();

    for( SCH_SHEET_PIN* pin : sheet->GetPins() )
        pins.push_back( { { "name", utf8( pin->GetText() ) }, { "at", pointJson( pin->GetPosition() ) } } );

    j["name"] = utf8( sheet->GetName() );
    j["at"] = pointJson( sheet->GetPosition() );
    j["size"] = pointJson( sheet->GetSize() );
    j["pins"] = pins;
    return j;
}


json addSheet( SCH_EDIT_SESSION& aS, const json& aArgs )
{
    wxString name = wx( aArgs, "name" );
    wxString file = wx( aArgs, "file_name" );
    wxString ext = wxS( "." ) + wxString( FILEEXT::KiCadSchematicFileExtension );

    if( name.IsEmpty() || file.IsEmpty() )
        throw TOOL_ERROR( "add_sheet: name and file_name must not be empty" );

    if( file.Contains( wxS( "/" ) ) || file.Contains( wxS( "\\" ) ) )
        throw TOOL_ERROR( "add_sheet: file_name is a plain file name, not a path" );

    if( !file.EndsWith( ext ) )
        file += ext;

    SCH_SHEET_PATH parent = sheetArg( aS, aArgs, "parent_sheet" );
    SCH_SCREEN*    parentScreen = parent.LastScreen();
    wxString       path = wxFileName( wxFileName( parentScreen->GetFileName() ).GetPath(), file ).GetFullPath();

    if( wxFileExists( path ) )
        throw TOOL_ERROR( "add_sheet: " + utf8( file ) + " already exists; choose another file_name" );

    for( SCH_ITEM* item : parentScreen->Items().OfType( SCH_SHEET_T ) )
    {
        if( static_cast<SCH_SHEET*>( item )->GetName() == name )
            throw TOOL_ERROR( "add_sheet: a sheet named " + utf8( name ) + " is already there" );
    }

    VECTOR2I size( gridIU( aArgs.value( "w_mm", 50.8 ) ), gridIU( aArgs.value( "h_mm", 50.8 ) ) );

    if( size.x <= 0 || size.y <= 0 )
        throw TOOL_ERROR( "add_sheet: w_mm and h_mm must be positive" );

    auto sheet = std::make_unique<SCH_SHEET>( parent.Last(), pointArg( aArgs ), size );

    sheet->GetField( FIELD_T::SHEET_NAME )->SetText( name );
    sheet->GetField( FIELD_T::SHEET_FILENAME )->SetText( file );

    SCH_SCREEN* screen = new SCH_SCREEN( aS.schematic );
    screen->SetFileName( path );
    sheet->SetScreen( screen );

    SCH_SHEET_PATH child = parent;
    child.push_back( sheet.get() );
    child.SetPageNumber( aS.schematic->Hierarchy().GetNextPageNumber() );

    // The new sheet's file exists from the start, so the project opens even before it is saved
    try
    {
        IO_RELEASER<SCH_IO> io( SCH_IO_MGR::FindPlugin( SCH_IO_MGR::SCH_KICAD ) );
        io->SaveSchematicFile( path, sheet.get(), aS.schematic );
    }
    catch( const IO_ERROR& e )
    {
        throw TOOL_ERROR( "add_sheet: cannot write " + utf8( path ) + ": " + utf8( e.What() ) );
    }

    sheet->AutoplaceFields( parentScreen, AUTOPLACE_AUTO );

    SCH_SHEET* placed = sheet.release();

    place( aS, placed, parentScreen, name );
    aS.schematic->RefreshHierarchy();

    return sheetJson( child );
}


json addSheetPin( SCH_EDIT_SESSION& aS, const json& aArgs )
{
    SCH_SHEET_PATH path = sheetArg( aS, aArgs, "sheet" );
    wxString       name = wx( aArgs, "name" );

    if( path.size() < 2 )
        throw TOOL_ERROR( "add_sheet_pin: the root sheet has no sheet symbol; give a sub-sheet" );

    if( name.IsEmpty() )
        throw TOOL_ERROR( "add_sheet_pin: empty name" );

    SCH_SHEET* sheet = path.Last();

    if( sheet->HasPin( name ) )
        throw TOOL_ERROR( "add_sheet_pin: " + utf8( name ) + " already has a pin on that sheet" );

    LABEL_FLAG_SHAPE shape = shapeArg( aArgs );
    SCH_SCREEN*      inner = path.LastScreen();
    VECTOR2I         labelAt;
    SCH_PIN*         labelPin = nullptr;

    if( aArgs.contains( "pin" ) )
    {
        auto [pin, pinSheet] = findPin( *aS.schematic, wx( aArgs, "pin" ) );

        if( pinSheet.LastScreen() != inner )
            throw TOOL_ERROR( "add_sheet_pin: " + aArgs["pin"].get<std::string>() + " is not on that sheet" );

        labelAt = pin->GetPosition();
        labelPin = pin;
    }
    else if( aArgs.contains( "x_mm" ) && aArgs.contains( "y_mm" ) )
    {
        labelAt = pointArg( aArgs );
    }
    else
    {
        throw TOOL_ERROR( "add_sheet_pin: give pin (REF.PIN inside the sheet) or x_mm and y_mm" );
    }

    // Inputs stack down the left edge, everything else down the right, 100 mil apart
    bool       left = shape == L_INPUT;
    SHEET_SIDE side = left ? SHEET_SIDE::LEFT : SHEET_SIDE::RIGHT;
    int        onSide = 0;

    for( SCH_SHEET_PIN* existing : sheet->GetPins() )
        onSide += existing->GetSide() == side;

    VECTOR2I origin = sheet->GetPosition();
    VECTOR2I at( left ? origin.x : origin.x + sheet->GetSize().x,
                 origin.y + ( onSide + 1 ) * schIUScale.MilsToIU( 100 ) );

    if( at.y >= origin.y + sheet->GetSize().y )
        throw TOOL_ERROR( "add_sheet_pin: the sheet is too small for another pin on that side" );

    SCH_SHEET_PIN* sheetPin = new SCH_SHEET_PIN( sheet, at, name );

    sheetPin->SetShape( shape );
    sheetPin->SetSide( side );

    SCH_SHEET_PATH parent = path;
    parent.pop_back();
    edit( aS, sheet, parent.LastScreen(), name, [&]() { sheet->AddPin( sheetPin ); } );

    SCH_HIERLABEL* label = new SCH_HIERLABEL( labelAt, name );

    label->SetShape( shape );

    if( labelPin )
        PCBuddyOrientLabel( *label, *labelPin );

    place( aS, label, inner, name );

    return json{ { "sheet_pin_at", pointJson( sheetPin->GetPosition() ) },
                 { "label_id", label->m_Uuid.AsStdString() } };
}


/// Throw when a wire through aPath would touch two differently named nets, which shorts them.
void rejectShort( SCH_EDIT_SESSION& aS, const SCH_SHEET_PATH& aSheet, const std::vector<VECTOR2I>& aPath,
                  const char* aTool )
{
    if( aS.dirty )
    {
        aS.schematic->ConnectionGraph()->Recalculate( aS.schematic->Hierarchy(), true );
        aS.dirty = false;
    }

    std::set<wxString> nets;

    auto take = [&]( SCH_ITEM* aItem )
    {
        SCH_CONNECTION* conn = aItem->Connection( &aSheet );
        wxString        name = conn ? conn->Name() : wxString();

        if( !name.IsEmpty() && !name.StartsWith( wxS( "Net-(" ) ) && !name.StartsWith( wxS( "unconnected-" ) ) )
            nets.insert( name );
    };

    auto onPath = [&]( const VECTOR2I& aAt )
    {
        for( size_t i = 1; i < aPath.size(); ++i )
        {
            if( TestSegmentHit( aAt, aPath[i - 1], aPath[i], 0 ) )
                return true;
        }

        return false;
    };

    for( SCH_ITEM* item : aSheet.LastScreen()->Items() )
    {
        if( item->Type() == SCH_SYMBOL_T )
        {
            for( SCH_PIN* pin : static_cast<SCH_SYMBOL*>( item )->GetPins( &aSheet ) )
            {
                if( onPath( pin->GetPosition() ) )
                    take( pin );
            }

            continue;
        }

        std::vector<VECTOR2I> points = item->GetConnectionPoints();
        bool                  touches = std::any_of( points.begin(), points.end(), onPath );

        // A corner or end of the new wire landing along an old one joins it too
        if( !touches && item->Type() == SCH_LINE_T && static_cast<SCH_LINE*>( item )->IsWire() )
        {
            SCH_LINE* line = static_cast<SCH_LINE*>( item );

            for( const VECTOR2I& at : aPath )
                touches |= TestSegmentHit( at, line->GetStartPoint(), line->GetEndPoint(), 0 );
        }

        if( touches )
            take( item );
    }

    if( nets.size() > 1 )
    {
        throw TOOL_ERROR( std::string( aTool ) + ": the wire would join " + utf8( *nets.begin() ) + " and "
                          + utf8( *std::next( nets.begin() ) ) + ", shorting them; route it around, or delete the "
                          "label or power symbol you meant to replace" );
    }
}


json connectPins( SCH_EDIT_SESSION& aS, const json& aArgs )
{
    auto [a, aSheet] = findPin( *aS.schematic, wx( aArgs, "a" ) );
    auto [b, bSheet] = findPin( *aS.schematic, wx( aArgs, "b" ) );
    std::string mode = aArgs.value( "mode", "label" );
    bool        sameSheet = aSheet.LastScreen() == bSheet.LastScreen();

    if( mode == "wire" )
    {
        if( !sameSheet )
            throw TOOL_ERROR( "connect_pins: a wire cannot cross sheets; use mode label" );

        VECTOR2I p1 = a->GetPosition();
        VECTOR2I p2 = b->GetPosition();

        std::vector<VECTOR2I> path = PCBuddyElbow( aSheet.LastScreen(), p1, p2 );
        rejectShort( aS, aSheet, path, "connect_pins" );

        json ids = PCBuddyAddWires( aS, aSheet.LastScreen(), path );
        return json{ { "connected", "wire" }, { "wires", ids } };
    }

    if( mode != "label" )
        throw TOOL_ERROR( "connect_pins: mode must be label or wire" );

    wxString net = aArgs.contains( "net" ) ? wx( aArgs, "net" ) : wxString();

    if( net.IsEmpty() )
        throw TOOL_ERROR( "connect_pins: give net, the label name both pins get" );

    // A local label only joins its own sheet; pins on different sheets need a global one
    bool power = false;

    for( auto& [pin, sheet] : { std::pair( a, aSheet ), std::pair( b, bSheet ) } )
    {
        if( PCBuddyPowerAtPin( aS, net, *pin, sheet ) )
        {
            power = true;
            continue;
        }

        SCH_LABEL_BASE* label = sameSheet ? static_cast<SCH_LABEL_BASE*>( new SCH_LABEL( pin->GetPosition(), net ) )
                                          : new SCH_GLOBALLABEL( pin->GetPosition(), net );

        PCBuddyOrientLabel( *label, *pin );
        place( aS, label, sheet.LastScreen(), net );
    }

    if( power )
        return json{ { "connected", "power_symbol" }, { "net", utf8( net ) } };

    return json{ { "connected", sameSheet ? "local_label" : "global_label" }, { "net", utf8( net ) } };
}


/// Draw a bus through the points and name it with a label at its start, e.g. D[0..7] or USB{DP DM}.
json addBus( SCH_EDIT_SESSION& aS, const json& aArgs )
{
    SCH_SHEET_PATH        sheet = sheetArg( aS, aArgs, "sheet" );
    std::vector<VECTOR2I> points;

    for( const json& p : aArgs.at( "points" ) )
        points.push_back( pointArg( p ) );

    if( points.size() < 2 )
        throw TOOL_ERROR( "add_bus: give at least two points" );

    wxString name = aArgs.contains( "name" ) ? wx( aArgs, "name" ) : wxString();

    if( !name.IsEmpty() && !SCH_CONNECTION::IsBusLabel( name ) )
        throw TOOL_ERROR( "add_bus: name must be bus notation, D[0..7] or USB{DP DM}" );

    json ids = json::array();

    for( size_t i = 1; i < points.size(); ++i )
    {
        if( points[i - 1] == points[i] )
            continue;

        SCH_LINE* bus = new SCH_LINE( points[i - 1], LAYER_BUS );
        bus->SetEndPoint( points[i] );
        place( aS, bus, sheet.LastScreen(), wxS( "bus" ) );
        ids.push_back( bus->m_Uuid.AsStdString() );
    }

    if( !name.IsEmpty() )
        place( aS, new SCH_LABEL( points.front(), name ), sheet.LastScreen(), name );

    return json{ { "buses", ids } };
}


/// Give each pin a net label with the matching member of a vector bus: pins[0] gets D0 for D[0..7].
json labelBusPins( SCH_EDIT_SESSION& aS, const json& aArgs )
{
    wxString              bus = wx( aArgs, "bus" );
    std::vector<wxString> members;

    if( !NET_SETTINGS::ParseBusVector( bus, nullptr, &members ) )
        throw TOOL_ERROR( "label_bus_pins: bus must be a vector like D[0..7]" );

    const json& pins = aArgs.at( "pins" );

    if( pins.size() != members.size() )
    {
        throw TOOL_ERROR( "label_bus_pins: " + utf8( bus ) + " has " + std::to_string( members.size() )
                          + " members but " + std::to_string( pins.size() ) + " pins were given" );
    }

    bool global = aArgs.value( "global", false );
    json out = json::array();

    for( size_t i = 0; i < members.size(); ++i )
    {
        auto [pin, sheet] = findPin( *aS.schematic, wxString::FromUTF8( pins[i].get<std::string>() ) );
        SCH_LABEL_BASE* label = global ? static_cast<SCH_LABEL_BASE*>( new SCH_GLOBALLABEL( pin->GetPosition(),
                                                                                          members[i] ) )
                                       : new SCH_LABEL( pin->GetPosition(), members[i] );

        PCBuddyOrientLabel( *label, *pin );

        if( std::vector<VECTOR2I> stub = PCBuddyLabelStub( *label, *pin, sheet.LastScreen() ); !stub.empty() )
            PCBuddyAddWires( aS, sheet.LastScreen(), stub );

        place( aS, label, sheet.LastScreen(), members[i] );
        out.push_back( { { "pin", pins[i] }, { "net", utf8( members[i] ) } } );
    }

    return json{ { "labelled", out } };
}

} // namespace


VECTOR2I PCBuddyPinOutward( const SCH_PIN& aPin )
{
    VECTOR2I d = aPin.GetPosition() - aPin.GetPinRoot();

    return VECTOR2I( ( d.x > 0 ) - ( d.x < 0 ), ( d.y > 0 ) - ( d.y < 0 ) );
}


void PCBuddyOrientLabel( SCH_LABEL_BASE& aLabel, const SCH_PIN& aPin )
{
    VECTOR2I d = PCBuddyPinOutward( aPin );

    if( d.x < 0 )
        aLabel.SetSpinStyle( SPIN_STYLE::LEFT );
    else if( d.x > 0 )
        aLabel.SetSpinStyle( SPIN_STYLE::RIGHT );
    else if( d.y < 0 )
        aLabel.SetSpinStyle( SPIN_STYLE::UP );
    else if( d.y > 0 )
        aLabel.SetSpinStyle( SPIN_STYLE::BOTTOM );
}


json PCBuddyAddWires( SCH_EDIT_SESSION& aS, SCH_SCREEN* aScreen, const std::vector<VECTOR2I>& aPoints )
{
    std::deque<EDA_ITEM*> added;
    json                  ids = json::array();

    for( size_t i = 1; i < aPoints.size(); ++i )
    {
        if( aPoints[i - 1] == aPoints[i] )
            continue;

        SCH_LINE* line = new SCH_LINE( aPoints[i - 1], LAYER_WIRE );
        line->SetEndPoint( aPoints[i] );
        place( aS, line, aScreen, wxS( "wire" ) );
        added.push_back( line );
        ids.push_back( line->m_Uuid.AsStdString() );
    }

    for( const VECTOR2I& at : aScreen->GetNeededJunctions( added ) )
        place( aS, new SCH_JUNCTION( at ), aScreen, wxS( "junction" ) );

    return ids;
}


bool PCBuddyWouldJoin( SCH_SCREEN* aScreen, const std::vector<VECTOR2I>& aPath, std::vector<VECTOR2I> aOwn,
                       const SCH_ITEM* aSkip )
{
    auto on = []( const VECTOR2I& aAt, const SCH_LINE* aLine )
    {
        return TestSegmentHit( aAt, aLine->GetStartPoint(), aLine->GetEndPoint(), 0 );
    };

    std::set<const SCH_ITEM*> mine; // wires of the nets meant to join

    for( size_t i = 0; i < aOwn.size(); ++i )
    {
        for( SCH_ITEM* item : aScreen->Items().OfType( SCH_LINE_T ) )
        {
            SCH_LINE* line = static_cast<SCH_LINE*>( item );

            if( line->IsWire() && on( aOwn[i], line ) && mine.insert( line ).second )
                aOwn.insert( aOwn.end(), { line->GetStartPoint(), line->GetEndPoint() } );
        }
    }

    auto own = [&]( const VECTOR2I& aAt )
    {
        return std::find( aOwn.begin(), aOwn.end(), aAt ) != aOwn.end()
               || std::any_of( mine.begin(), mine.end(),
                               [&]( const SCH_ITEM* w ) { return on( aAt, static_cast<const SCH_LINE*>( w ) ); } );
    };

    auto onPath = [&]( const VECTOR2I& aAt )
    {
        for( size_t i = 0; i < aPath.size(); ++i )
        {
            if( TestSegmentHit( aAt, aPath[i ? i - 1 : 0], aPath[i], 0 ) )
                return true;
        }

        return false;
    };

    for( SCH_ITEM* item : aScreen->Items() )
    {
        if( item == aSkip || mine.count( item ) )
            continue;

        for( const VECTOR2I& p : item->GetConnectionPoints() )
        {
            if( !own( p ) && onPath( p ) )
                return true;
        }

        if( item->Type() == SCH_LINE_T && static_cast<SCH_LINE*>( item )->IsWire() )
        {
            for( const VECTOR2I& at : aPath )
            {
                if( !own( at ) && on( at, static_cast<SCH_LINE*>( item ) ) )
                    return true;
            }
        }
    }

    return false;
}


std::vector<VECTOR2I> PCBuddyElbow( SCH_SCREEN* aScreen, const VECTOR2I& aFrom, const VECTOR2I& aTo )
{
    for( const VECTOR2I& corner : { VECTOR2I( aTo.x, aFrom.y ), VECTOR2I( aFrom.x, aTo.y ) } )
    {
        std::vector<VECTOR2I> path = { aFrom, corner, aTo };

        if( !PCBuddyWouldJoin( aScreen, path, { aFrom, aTo } ) )
            return path;
    }

    throw TOOL_ERROR( "a wire between these pins would run onto another net; connect them with labels, or move "
                      "the parts" );
}


bool PCBuddyAreaFree( SCH_SCREEN* aScreen, const BOX2I& aBox, const SCH_ITEM* aSkip )
{
    BOX2I box = aBox;
    box.Normalize().Inflate( -schIUScale.mmToIU( 0.1 ) );

    for( SCH_ITEM* item : aScreen->Items().Overlapping( box ) )
    {
        if( item == aSkip )
            continue;

        if( item->Type() == SCH_SYMBOL_T )
        {
            SCH_SYMBOL* symbol = static_cast<SCH_SYMBOL*>( item );

            if( symbol->GetBodyAndPinsBoundingBox().Intersects( box ) )
                return false;

            for( const SCH_FIELD& field : symbol->GetFields() )
            {
                if( field.IsVisible() && !field.GetText().IsEmpty() && field.GetBoundingBox().Intersects( box ) )
                    return false;
            }
        }
        else if( item->IsType( { SCH_LABEL_T, SCH_GLOBAL_LABEL_T, SCH_HIER_LABEL_T } )
                 && item->GetBoundingBox().Intersects( box ) )
        {
            return false;
        }
    }

    return true;
}


bool PCBuddySettleSymbol( SCH_SYMBOL& aSymbol, SCH_SCREEN* aScreen, bool aMayMove )
{
    const int step = schIUScale.MilsToIU( 100 );
    VECTOR2I  start = aSymbol.GetPosition();
    bool      moved = false;

    // Fields included, as autoplace puts them at this spot
    auto isFree = [&]()
    {
        aSymbol.AutoplaceFields( aScreen, AUTOPLACE_MANUAL );

        BOX2I box = aSymbol.GetBodyAndPinsBoundingBox().Inflate( step );
        return PCBuddyAreaFree( aScreen, box.Merge( aSymbol.GetBoundingBox() ), &aSymbol );
    };

    auto connects = [&]()
    {
        for( const VECTOR2I& p : aSymbol.GetConnectionPoints() )
        {
            if( PCBuddyWouldJoin( aScreen, { p }, {}, &aSymbol ) )
                return true;
        }

        return false;
    };

    // A part that lands on wiring is an accidental short; a power symbol put there was meant to connect
    if( aMayMove && ( aSymbol.IsPower() ? !connects() && !isFree() : connects() || !isFree() ) )
    {
        for( int r = 1; r <= 30 && !moved; ++r )
        {
            std::vector<VECTOR2I> ring;

            for( int dx = -r; dx <= r; ++dx )
            {
                for( int dy = -r; dy <= r; ++dy )
                {
                    if( std::max( std::abs( dx ), std::abs( dy ) ) == r )
                        ring.emplace_back( dx, dy );
                }
            }

            std::stable_sort( ring.begin(), ring.end(),
                              []( const VECTOR2I& aA, const VECTOR2I& aB )
                              { return aA.SquaredEuclideanNorm() < aB.SquaredEuclideanNorm(); } );

            for( const VECTOR2I& d : ring )
            {
                aSymbol.SetPosition( start + d * step );

                if( isFree() && !connects() )
                {
                    moved = true;
                    break;
                }
            }
        }

        if( !moved )
            aSymbol.SetPosition( start );
    }

    aSymbol.AutoplaceFields( aScreen, AUTOPLACE_MANUAL );
    return moved;
}


bool PCBuddyPinNamed( SCH_SCREEN* aScreen, const VECTOR2I& aAt, const wxString& aName, bool aGlobalOnly )
{
    std::vector<VECTOR2I> points = { aAt };
    std::set<SCH_ITEM*>   walked;

    for( size_t i = 0; i < points.size(); ++i )
    {
        for( SCH_ITEM* item : aScreen->Items() )
        {
            if( item->Type() == SCH_LINE_T )
            {
                SCH_LINE* wire = static_cast<SCH_LINE*>( item );

                if( wire->IsWire() && wire->IsEndPoint( points[i] ) && walked.insert( item ).second )
                {
                    points.push_back( wire->GetStartPoint() == points[i] ? wire->GetEndPoint()
                                                                         : wire->GetStartPoint() );
                }
            }
            else if( item->GetPosition() == points[i] )
            {
                if( item->Type() == SCH_SYMBOL_T )
                {
                    SCH_SYMBOL* symbol = static_cast<SCH_SYMBOL*>( item );

                    if( symbol->IsPower() && symbol->GetField( FIELD_T::VALUE )->GetText() == aName )
                        return true;
                }
                else if( item->Type() == SCH_GLOBAL_LABEL_T
                         || ( !aGlobalOnly && item->IsType( { SCH_LABEL_T, SCH_HIER_LABEL_T } ) ) )
                {
                    if( static_cast<SCH_LABEL_BASE*>( item )->GetText() == aName )
                        return true;
                }
            }
        }
    }

    return false;
}


std::vector<VECTOR2I> PCBuddyLabelStub( SCH_LABEL_BASE& aLabel, const SCH_PIN& aPin, SCH_SCREEN* aScreen )
{
    const int step = schIUScale.MilsToIU( 100 );
    VECTOR2I  at = aPin.GetPosition();
    VECTOR2I  out = PCBuddyPinOutward( aPin );

    for( int k = 0; k <= 12; ++k ) // up to 30 mm out: past a long label running the same way
    {
        aLabel.SetPosition( at + out * ( step * k ) );

        if( k )
        {
            // Never run the stub across or into other wiring: better a crowded label at its pin
            bool crosses = PCBuddyWouldJoin( aScreen, { at, aLabel.GetPosition() }, { at } );

            for( SCH_ITEM* item : aScreen->Items().OfType( SCH_LINE_T ) )
            {
                SCH_LINE* wire = static_cast<SCH_LINE*>( item );

                crosses |= wire->IsWire() && !TestSegmentHit( at, wire->GetStartPoint(), wire->GetEndPoint(), 0 )
                           && SEG( at, aLabel.GetPosition() )
                                      .Intersects( SEG( wire->GetStartPoint(), wire->GetEndPoint() ) );
            }

            if( crosses )
                break;
        }

        if( PCBuddyAreaFree( aScreen, aLabel.GetBoundingBox(), aPin.GetParentSymbol() ) )
            return k ? std::vector<VECTOR2I>{ at, aLabel.GetPosition() } : std::vector<VECTOR2I>();

        if( out == VECTOR2I() )
            break;
    }

    aLabel.SetPosition( at );
    return {};
}


SCH_SHEET_PATH PCBuddyFindSheet( SCHEMATIC& aSchematic, const wxString& aSheet )
{
    SCH_SHEET_LIST sheets = aSchematic.Hierarchy();

    if( aSheet.IsEmpty() )
        return sheets.at( 0 );

    for( const SCH_SHEET_PATH& path : sheets )
    {
        if( path.PathHumanReadable() == aSheet || path.PathHumanReadable( true, true ) == aSheet
            || ( path.size() > 1 && path.Last()->GetName() == aSheet ) )
        {
            return path;
        }
    }

    throw TOOL_ERROR( "no sheet " + utf8( aSheet ) + "; list_sheets names them" );
}


void RegisterSchStructureTools( TOOL_REGISTRY& aTools, SCH_EDIT_SESSION& aS )
{
    add( aTools, "list_sheets",
         "Every sheet of the hierarchy: path (\"/\" is the root, use it or the name as \"sheet\" in other tools), "
         "name, page, file_name and, for sub-sheets, position, size and sheet pins in mm.",
         R"({"type":"object","properties":{}})",
         [&aS]( const json& )
         {
             json out = json::array();

             for( const SCH_SHEET_PATH& path : aS.schematic->Hierarchy() )
                 out.push_back( sheetJson( path ) );

             return json{ { "sheets", out } };
         } );

    add( aTools, "set_page_size",
         "Set the paper size of sheet (default the root): A4 (297x210 mm), A3 (420x297), A2 (594x420), landscape. "
         "Use it before placing a design too big for the page, or when check_layout reports off_page.",
         R"({"type":"object","properties":{"size":{"type":"string","enum":["A4","A3","A2","A1"]},)"
         R"("sheet":{"type":"string"}},"required":["size"]})",
         [&aS]( const json& a )
         {
             SCH_SCREEN* screen = sheetArg( aS, a, "sheet" ).LastScreen();
             PAGE_INFO   page = screen->GetPageSettings();

             if( !page.SetType( wx( a, "size" ) ) )
                 throw TOOL_ERROR( "set_page_size: unknown size" );

             screen->SetPageSettings( page );
             screen->SetContentModified();
             return json{ { "size", utf8( page.GetTypeAsString() ) } };
         } );

    add( aTools, "add_sheet",
         "Create a hierarchical sheet:a sheet symbol named name at x_mm,y_mm (top-left, snapped to the 50 mil "
         "grid) of w_mm by h_mm (default 50.8) on parent_sheet (default the root), and a new empty file_name "
         "(.kicad_sch) next to the parent's file. Use one sheet per functional block. Place parts in it with "
         "add_symbol sheet=name and bring nets out with add_sheet_pin.",
         R"({"type":"object","properties":{"name":{"type":"string"},"file_name":{"type":"string"},)"
         R"("x_mm":{"type":"number"},"y_mm":{"type":"number"},"w_mm":{"type":"number"},"h_mm":{"type":"number"},)"
         R"("parent_sheet":{"type":"string"}},"required":["name","file_name","x_mm","y_mm"]})",
         [&aS]( const json& a ) { return addSheet( aS, a ); } );

    add( aTools, "add_sheet_pin",
         "Bring a net out of a sub-sheet: adds a sheet pin named name on the sheet symbol (inputs on the left "
         "edge, others on the right) and the matching hierarchical label inside the sheet, on pin (REF.PIN of a "
         "symbol in that sheet) or at x_mm,y_mm. shape: input, output, bidirectional, tri_state or passive "
         "(default). Returns where the sheet pin is so it can be wired or labelled on the parent sheet.",
         R"({"type":"object","properties":{"sheet":{"type":"string"},"name":{"type":"string"},)"
         R"("shape":{"type":"string","enum":["input","output","bidirectional","tri_state","passive"]},)"
         R"("pin":{"type":"string"},"x_mm":{"type":"number"},"y_mm":{"type":"number"}},"required":["sheet","name"]})",
         [&aS]( const json& a ) { return addSheetPin( aS, a ); } );

    add( aTools, "add_wire",
         "Draw a wire through points [{x_mm,y_mm},...] (at least two, snapped to the 50 mil grid) on sheet "
         "(default the root). Keep segments horizontal or vertical. Junctions are added where the wire tees into "
         "existing wiring. Wires join whatever they touch; prefer connect_pins with a label for anything not "
         "adjacent. Returns the wire ids.",
         R"({"type":"object","properties":{"points":{"type":"array","items":{"type":"object","properties":)"
         R"({"x_mm":{"type":"number"},"y_mm":{"type":"number"}},"required":["x_mm","y_mm"]}},)"
         R"("sheet":{"type":"string"}},"required":["points"]})",
         [&aS]( const json& a )
         {
             SCH_SHEET_PATH        sheet = sheetArg( aS, a, "sheet" );
             std::vector<VECTOR2I> points;

             for( const json& p : a.at( "points" ) )
                 points.push_back( pointArg( p ) );

             if( points.size() < 2 )
                 throw TOOL_ERROR( "add_wire: give at least two points" );

             rejectShort( aS, sheet, points, "add_wire" );

             return json{ { "wires", PCBuddyAddWires( aS, sheet.LastScreen(), points ) } };
         } );

    add( aTools, "connect_pins",
         "Connect pin a to pin b, each REF.PIN (U3.7), on any sheet. mode wire: an L-shaped wire, horizontal then "
         "vertical (or the other way round), for pins near each other on one sheet (the clearest drawing; refused "
         "when it would run onto another net). mode label (default): a net label named "
         "net on both pins, text turned away from the symbol, global when the pins are on different sheets; use "
         "it for long or cross-block nets.",
         R"({"type":"object","properties":{"a":{"type":"string"},"b":{"type":"string"},"net":{"type":"string"},)"
         R"("mode":{"type":"string","enum":["label","wire"]}},"required":["a","b"]})",
         [&aS]( const json& a ) { return connectPins( aS, a ); } );

    add( aTools, "add_bus",
         "Draw a bus through points [{x_mm,y_mm},...] (snapped to the 50 mil grid) on sheet (default the root) "
         "and name it with a label at the first point: name D[0..7] for a vector, USB{DP DM} for a group. A bus "
         "only groups nets visually; members connect through labels with the member names (label_bus_pins).",
         R"({"type":"object","properties":{"points":{"type":"array","items":{"type":"object","properties":)"
         R"({"x_mm":{"type":"number"},"y_mm":{"type":"number"}},"required":["x_mm","y_mm"]}},)"
         R"("name":{"type":"string"},"sheet":{"type":"string"}},"required":["points"]})",
         [&aS]( const json& a ) { return addBus( aS, a ); } );

    add( aTools, "label_bus_pins",
         "Put the members of a vector bus on pins, in order: bus D[0..7] with pins [U1.3,...,U1.10] labels U1.3 "
         "D0 through U1.10 D7. Give exactly one pin (REF.PIN) per member. global true uses global labels, for "
         "pins on several sheets.",
         R"({"type":"object","properties":{"bus":{"type":"string"},"pins":{"type":"array","items":{"type":"string"}},)"
         R"("global":{"type":"boolean"}},"required":["bus","pins"]})",
         [&aS]( const json& a ) { return labelBusPins( aS, a ); } );
}
