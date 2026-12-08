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

#include <connection_graph.h>
#include <lib_symbol.h>
#include <sch_label.h>
#include <sch_line.h>
#include <sch_no_connect.h>
#include <sch_pin.h>
#include <sch_reference_list.h>
#include <sch_screen.h>
#include <sch_sheet_path.h>
#include <sch_sheet_pin.h>
#include <sch_symbol.h>
#include <schematic.h>
#include <set>
#include <trigo.h>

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

        // A second symbol on the same pin (PWR_FLAG) goes further along, not on top of the first
        auto taken = [&]()
        {
            for( SCH_ITEM* item : aScreen->Items().OfType( SCH_SYMBOL_T ) )
            {
                if( item->GetPosition() == path.back() )
                    return true;
            }

            return false;
        };

        while( taken() )
            path.back().x -= step * 4;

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

            if( !PCBuddyWouldJoin( aScreen, { at, aPower.GetPosition() }, { at } )
                && PCBuddyAreaFree( aScreen, aPower.GetBoundingBox(), aPin.GetParentSymbol() ) )
                return k ? std::vector<VECTOR2I>{ at, aPower.GetPosition() } : std::vector<VECTOR2I>();
        }
    }

    aPower.SetPosition( at + out * ( step * first ) );
    return first ? std::vector<VECTOR2I>{ at, aPower.GetPosition() } : std::vector<VECTOR2I>();
}


/**
 * What would be left dangling without aSymbol: labels, no-connect flags and power symbols on its pins, and
 * the unbranched wire stubs from them that reach nothing but such items.  Wires to other parts stay.
 */
std::set<SCH_ITEM*> pinStubs( SCH_SYMBOL& aSymbol, const SCH_SHEET_PATH& aSheet )
{
    SCH_SCREEN*         screen = aSheet.LastScreen();
    std::set<SCH_ITEM*> found;

    for( SCH_PIN* pin : aSymbol.GetPins( &aSheet ) )
    {
        VECTOR2I            at = pin->GetPosition();
        std::set<SCH_ITEM*> chain;

        while( true )
        {
            std::vector<SCH_LINE*> wires;
            bool                   anchored = false;

            for( SCH_ITEM* item : screen->Items() )
            {
                if( item == &aSymbol || chain.count( item ) )
                    continue;

                if( isWire( item ) )
                {
                    SCH_LINE* line = static_cast<SCH_LINE*>( item );

                    if( line->IsEndPoint( at ) )
                        wires.push_back( line );
                    else if( TestSegmentHit( at, line->GetStartPoint(), line->GetEndPoint(), 0 ) )
                        anchored = true;

                    continue;
                }

                std::vector<VECTOR2I> points = item->GetConnectionPoints();

                if( std::find( points.begin(), points.end(), at ) == points.end() )
                    continue;

                bool power = item->Type() == SCH_SYMBOL_T && static_cast<SCH_SYMBOL*>( item )->IsPower();

                if( power || item->IsType( { SCH_LABEL_T, SCH_GLOBAL_LABEL_T, SCH_HIER_LABEL_T, SCH_NO_CONNECT_T,
                                             SCH_JUNCTION_T } ) )
                {
                    chain.insert( item );
                }
                else
                {
                    anchored = true;
                }
            }

            // Another part or a branch here: what leads to it is in use
            if( anchored || wires.size() > 1 )
            {
                chain.clear();
                break;
            }

            if( wires.empty() )
                break;

            chain.insert( wires[0] );
            at = wires[0]->GetStartPoint() == at ? wires[0]->GetEndPoint() : wires[0]->GetStartPoint();
        }

        found.insert( chain.begin(), chain.end() );
    }

    return found;
}


void deleteSymbol( SCH_EDIT_SESSION& aS, const json& aArgs )
{
    FOUND_SYMBOL        f = findOne( *aS.schematic, aArgs );
    wxString            ref = f.symbol->GetRef( &f.sheet, false );
    std::set<SCH_ITEM*> stubs;

    if( !f.symbol->IsPower() )
        stubs = pinStubs( *f.symbol, f.sheet );

    for( SCH_ITEM* item : stubs )
        erase( aS, item, f.sheet.LastScreen(), ref );

    erase( aS, f.symbol, f.sheet.LastScreen(), ref );
}


void setFlags( SCH_EDIT_SESSION& aS, const json& aArgs )
{
    std::optional<bool> dnp, noBom, noBoard, noSim;

    if( aArgs.contains( "exclude_from_sim" ) )
        noSim = aArgs["exclude_from_sim"].get<bool>();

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

    if( !dnp && !noBom && !noBoard && !noSim )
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

                  if( noSim )
                      f.symbol->SetExcludedFromSim( *noSim );
              } );
    }
}

/// Rename the net aFrom (as get_symbol reports it, or without its leading slash) to aTo.
json renameNet( SCH_EDIT_SESSION& aS, const wxString& aFrom, const wxString& aTo )
{
    if( aTo.IsEmpty() )
        throw TOOL_ERROR( "rename_net: empty name" );

    CONNECTION_GRAPH* graph = aS.schematic->ConnectionGraph();
    graph->Recalculate( aS.schematic->Hierarchy(), true );

    const std::vector<CONNECTION_SUBGRAPH*>* net = nullptr;

    for( const auto& [key, subgraphs] : graph->GetNetMap() )
    {
        // Two nets of one name would merge, so a name used on any sheet counts as taken
        if( key.Name == aTo || key.Name.EndsWith( wxS( "/" ) + aTo ) )
            throw TOOL_ERROR( "rename_net: " + utf8( key.Name ) + " already exists" );

        if( key.Name == aFrom || key.Name == wxS( "/" ) + aFrom )
            net = &subgraphs;
    }

    if( !net )
        throw TOOL_ERROR( "rename_net: no net " + utf8( aFrom ) );

    std::map<SCH_ITEM*, SCH_SCREEN*> names; // labels and sheet pins carrying the net's name
    SCH_PIN*                         first = nullptr;
    SCH_SCREEN*                      firstScreen = nullptr;

    for( const CONNECTION_SUBGRAPH* subgraph : *net )
    {
        SCH_SCREEN* screen = subgraph->GetSheet().LastScreen();

        if( !subgraph->GetBusParents().empty() )
            throw TOOL_ERROR( "rename_net: " + utf8( aFrom ) + " is a bus member; rename it with the bus" );

        for( SCH_ITEM* item : subgraph->GetItems() )
        {
            if( item->Type() == SCH_PIN_T )
            {
                SCH_PIN* pin = static_cast<SCH_PIN*>( item );

                if( pin->IsPower() )
                    throw TOOL_ERROR( "rename_net: " + utf8( aFrom ) + " is named by a power symbol; replace the "
                                      "symbol with add_power_symbol" );

                if( !first )
                {
                    first = pin;
                    firstScreen = screen;
                }
            }
            else if( item->IsType( { SCH_LABEL_T, SCH_GLOBAL_LABEL_T, SCH_HIER_LABEL_T, SCH_SHEET_PIN_T } ) )
            {
                if( screen->GetRefCount() > 1 )
                    throw TOOL_ERROR( "rename_net: the net runs through a sheet used more than once" );

                names[item] = screen;
            }
        }
    }

    for( auto [item, screen] : names )
    {
        SCH_TEXT* text = static_cast<SCH_LABEL_BASE*>( item );
        SCH_ITEM* owner = item->Type() == SCH_SHEET_PIN_T ? static_cast<SCH_ITEM*>( item->GetParent() ) : item;

        edit( aS, owner, screen, text->GetText(), [&]() { text->SetText( aTo ); } );
    }

    if( names.empty() )
    {
        if( !first )
            throw TOOL_ERROR( "rename_net: nothing on " + utf8( aFrom ) + " to label" );

        auto* label = new SCH_LABEL( first->GetPosition(), aTo );

        PCBuddyOrientLabel( *label, *first );

        if( std::vector<VECTOR2I> stub = PCBuddyLabelStub( *label, *first, firstScreen ); !stub.empty() )
            PCBuddyAddWires( aS, firstScreen, stub );

        place( aS, label, firstScreen, aTo );
    }

    graph->Recalculate( aS.schematic->Hierarchy(), true );
    aS.dirty = false;

    for( const auto& [key, subgraphs] : graph->GetNetMap() )
    {
        if( key.Name == aTo || key.Name.EndsWith( wxS( "/" ) + aTo ) )
            return json{ { "net", utf8( key.Name ) }, { "renamed", names.size() }, { "added_label", names.empty() } };
    }

    return json{ { "renamed", names.size() }, { "added_label", names.empty() } };
}

/// Repeat everything inside a rectangle of a sheet at each offset, with new references and renamed labels.
json copyBlock( SCH_EDIT_SESSION& aS, const json& a )
{
    SCH_SHEET_PATH sheet = PCBuddyFindSheet( *aS.schematic, wxString::FromUTF8( a.value( "sheet", "" ) ) );
    SCH_SCREEN*    screen = sheet.LastScreen();
    const json&    r = a.at( "area" );

    auto iu = []( const json& aMm ) { return schIUScale.mmToIU( aMm.get<double>() ); };

    BOX2I area( VECTOR2I( iu( r.at( "x1_mm" ) ), iu( r.at( "y1_mm" ) ) ), VECTOR2I( 0, 0 ) );
    area.SetEnd( VECTOR2I( iu( r.at( "x2_mm" ) ), iu( r.at( "y2_mm" ) ) ) );
    area.Normalize();

    std::vector<SCH_ITEM*> block;
    bool                   hasSymbol = false;

    for( SCH_ITEM* item : screen->Items() )
    {
        bool inside = area.Contains( item->GetPosition() );

        if( item->Type() == SCH_LINE_T )
            inside = inside && area.Contains( static_cast<SCH_LINE*>( item )->GetEndPoint() );

        if( !inside )
            continue;

        if( item->Type() == SCH_SHEET_T )
            throw TOOL_ERROR( "copy_schematic_block: the area holds a sub-sheet; copy symbols and wiring only" );

        hasSymbol = hasSymbol || item->Type() == SCH_SYMBOL_T;
        block.push_back( item );
    }

    if( !hasSymbol )
        throw TOOL_ERROR( "copy_schematic_block: no symbol inside the area; list_symbols gives positions in mm" );

    // New numbers follow the old ones (R1, R2, R10 stay in that order), which copy_layout's lists rely on
    auto refOf = [&]( SCH_ITEM* aItem )
    {
        return aItem->Type() == SCH_SYMBOL_T ? static_cast<SCH_SYMBOL*>( aItem )->GetRef( &sheet ) : wxString();
    };

    std::stable_sort( block.begin(), block.end(),
                      [&]( SCH_ITEM* l, SCH_ITEM* r ) { return StrNumCmp( refOf( l ), refOf( r ) ) < 0; } );

    // Offsets snap to the 50 mil grid so copied pins stay connectable.  Every destination is checked first.
    const int             grid = schIUScale.MilsToIU( 50 );
    std::vector<VECTOR2I> offsets;
    std::vector<BOX2I>    taken{ area };

    for( const json& copy : a.at( "copies" ) )
    {
        VECTOR2I by( KiROUND( (double) iu( copy.at( "dx_mm" ) ) / grid ) * grid,
                     KiROUND( (double) iu( copy.at( "dy_mm" ) ) / grid ) * grid );
        BOX2I    dest( area.GetPosition() + by, area.GetSize() );
        bool     free = PCBuddyAreaFree( screen, dest, nullptr );

        for( SCH_ITEM* wire : screen->Items().OfType( SCH_LINE_T ) )
            free = free && !dest.Intersects( wire->GetBoundingBox() );

        for( const BOX2I& other : taken )
            free = free && !dest.Intersects( other );

        if( !free )
        {
            throw TOOL_ERROR( "copy_schematic_block: copy " + std::to_string( offsets.size() + 1 )
                              + " lands on existing items or another copy; use a larger offset" );
        }

        offsets.push_back( by );
        taken.push_back( dest );
    }

    std::map<wxString, int> highest = highestNumbers( *aS.schematic );
    json                    copies = json::array();

    for( size_t n = 0; n < offsets.size(); ++n )
    {
        json                                 rename = a["copies"][n].value( "rename", json::object() );
        std::map<wxString, wxString>         refs; // old to new, so the units of a part stay one part
        std::set<wxString>                   shared;
        json                                 added = json::object();

        for( SCH_ITEM* item : block )
        {
            SCH_ITEM* copy = item->Duplicate( false );
            copy->Move( offsets[n] );

            if( auto* label = dynamic_cast<SCH_LABEL_BASE*>( copy ) )
            {
                wxString text = label->GetText();

                for( const auto& [from, to] : rename.items() )
                    text.Replace( wxString::FromUTF8( from ), wxString::FromUTF8( to.get<std::string>() ) );

                if( text == label->GetText() )
                    shared.insert( text );

                label->SetText( text );
            }

            if( copy->Type() == SCH_SYMBOL_T )
            {
                // A sheet used more than once gives each of its instances its own reference
                for( const SCH_SHEET_PATH& path : aS.schematic->Hierarchy() )
                {
                    if( path.LastScreen() != screen )
                        continue;

                    wxString old = static_cast<SCH_SYMBOL*>( item )->GetRef( &path );
                    size_t   end = old.length();

                    while( end > 0 && wxIsdigit( old[end - 1] ) )
                        --end;

                    wxString prefix = old.Left( end );
                    wxString key = path.PathAsString() + old;

                    if( !refs.count( key ) )
                    {
                        refs[key] = end == old.length() ? old
                                                        : prefix + wxString::Format( wxS( "%d" ), ++highest[prefix] );
                    }

                    static_cast<SCH_SYMBOL*>( copy )->SetRef( &path, refs[key] );

                    if( path.Path() == sheet.Path() && !old.StartsWith( wxS( "#" ) ) )
                        added[utf8( old )] = utf8( refs[key] );
                }
            }

            place( aS, copy, screen, wxS( "block copy" ) );
        }

        json names = json::array();

        for( const wxString& name : shared )
            names.push_back( utf8( name ) );

        copies.push_back( { { "refs", added }, { "labels_left_on_the_same_net", names } } );
    }

    return json{ { "copies", copies } };
}

/// A power symbol named aName at aPin, or at aAt when there is no pin; a global label when the library has none.
json placePower( SCH_EDIT_SESSION& aS, const wxString& name, SCH_PIN* pin, const SCH_SHEET_PATH& sheet,
                 const VECTOR2I& at )
{
    if( pin && PCBuddyPinNamed( sheet.LastScreen(), at, name, true ) )
        return json{ { "kind", "already_connected" } };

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

    SCH_SYMBOL* symbol = new SCH_SYMBOL( *lib, id, &sheet, 1, BODY_STYLE::BASE, at );
    std::vector<VECTOR2I> path = pin ? powerStub( *pin, *symbol, sheet.LastScreen() )
                                              : std::vector<VECTOR2I>();
    json                  wires = json::array();

    if( !path.empty() && PCBuddyWouldJoin( sheet.LastScreen(), path, { at } ) )
    {
        delete symbol;
        throw TOOL_ERROR( "add_power_symbol: every stub from that pin would run onto another net; move the "
                          "part or what is next to it" );
    }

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
}


} // namespace


std::optional<json> PCBuddyPowerAtPin( SCH_EDIT_SESSION& aSession, const wxString& aName, SCH_PIN& aPin,
                                       const SCH_SHEET_PATH& aSheet )
{
    const LIB_SYMBOL* lib = findLibSymbol( aSession, LIB_ID( wxS( "power" ), aName ) );

    if( !lib || !lib->IsPower() )
        return std::nullopt;

    return placePower( aSession, aName, &aPin, aSheet, aPin.GetPosition() );
}


void RegisterSchEditTools( TOOL_REGISTRY& aTools, SCH_EDIT_SESSION& aS )
{
    add( aTools, "copy_schematic_block",
         "Repeat a finished block (one motor channel, one identical stage): every symbol, wire, label, junction and "
         "no-connect inside area is copied at each offset, symbols take the next free references, and rename "
         "replaces text in label names (e.g. {\"M1_\":\"M2_\"}). Returns old to new references per copy and the "
         "labels whose names did not change, which stay connected to the original's net.",
         R"({"type":"object","properties":{"sheet":{"type":"string"},)"
         R"("area":{"type":"object","properties":{"x1_mm":{"type":"number"},"y1_mm":{"type":"number"},)"
         R"("x2_mm":{"type":"number"},"y2_mm":{"type":"number"}},"required":["x1_mm","y1_mm","x2_mm","y2_mm"]},)"
         R"("copies":{"type":"array","items":{"type":"object","properties":{"dx_mm":{"type":"number"},)"
         R"("dy_mm":{"type":"number"},"rename":{"type":"object"}},"required":["dx_mm","dy_mm"]}}},)"
         R"("required":["area","copies"]})",
         [&aS]( const json& a ) { return copyBlock( aS, a ); } );

    add( aTools, "rename_net",
         "Rename a net (name as get_symbol reports it): renames all its labels and sheet pins, or adds a label to an "
         "unnamed net such as Net-(R1-Pad1). Refuses power nets, bus members and a name already in use. Run "
         "update_pcb_from_schematic afterwards to carry the name to the board.",
         R"({"type":"object","properties":{"net":{"type":"string"},"name":{"type":"string"}},)"
         R"("required":["net","name"]})",
         [&aS]( const json& a ) { return renameNet( aS, wx( a, "net" ), wx( a, "name" ) ); } );

    add( aTools, "delete_symbol",
         "Delete a symbol (power symbols too) by reference. Labels, no-connect flags, power symbols and wire "
         "stubs on its pins go with it; wires to other parts stay. For a multi-unit part give \"unit\" to delete one unit. Returns the reference deleted.",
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
         "axis). Anything omitted is kept. Labels, no-connect flags and power symbols sitting on its pins move with "
         "their pins; wires do not follow. The part goes exactly there, even over text (check_layout reports it); a "
         "move whose pins would connect to something is refused. For a multi-unit part give \"unit\".",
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

             SCH_SCREEN*           screen = f.sheet.LastScreen();
             std::vector<SCH_PIN*> pins = f.symbol->GetPins( &f.sheet );

             // What sits on a pin with no wire there belongs to that pin and goes where it goes
             std::vector<std::pair<SCH_ITEM*, SCH_PIN*>> riders;

             for( SCH_PIN* pin : pins )
             {
                 VECTOR2I               p = pin->GetPosition();
                 std::vector<SCH_ITEM*> here;
                 bool                   wired = false;

                 for( SCH_ITEM* item : screen->Items() )
                 {
                     if( isWire( item ) )
                     {
                         wired |= static_cast<SCH_LINE*>( item )->IsEndPoint( p );
                         continue;
                     }

                     bool power = item != f.symbol && item->Type() == SCH_SYMBOL_T
                                  && static_cast<SCH_SYMBOL*>( item )->IsPower();

                     if( item->GetPosition() == p
                         && ( power || item->IsType( { SCH_LABEL_T, SCH_GLOBAL_LABEL_T, SCH_HIER_LABEL_T,
                                                       SCH_NO_CONNECT_T } ) ) )
                     {
                         here.push_back( item );
                     }
                 }

                 for( SCH_ITEM* item : here )
                 {
                     if( !wired )
                         riders.emplace_back( item, pin );
                 }
             }

             // A part goes exactly where asked, unless a pin would join something there.  A power
             // symbol is placed to join, so it is only nudged off other drawing.
             if( a.contains( "x_mm" ) && !f.symbol->IsPower() )
             {
                 std::vector<VECTOR2I> before = f.symbol->GetConnectionPoints();
                 VECTOR2I              was = f.symbol->GetPosition();
                 bool                  joins = false;

                 for( auto& [item, pin] : riders )
                     screen->Remove( item );

                 f.symbol->SetOrientation( angle | mirror );
                 f.symbol->SetPosition( at );

                 for( const VECTOR2I& p : f.symbol->GetConnectionPoints() )
                 {
                     if( std::find( before.begin(), before.end(), p ) == before.end() )
                         joins |= PCBuddyWouldJoin( screen, { p }, {}, f.symbol );
                 }

                 f.symbol->SetOrientation( orientation );
                 f.symbol->SetPosition( was );

                 for( auto& [item, pin] : riders )
                     screen->Append( item );

                 if( joins )
                 {
                     throw TOOL_ERROR( "move_symbol: a pin would land on other wiring or a pin there and connect to "
                                       "it; pick a spot clear of both" );
                 }
             }

             edit( aS, f.symbol, screen, f.symbol->GetRef( &f.sheet, false ),
                   [&]()
                   {
                       f.symbol->SetOrientation( angle | mirror );
                       f.symbol->SetPosition( at );
                       moved = PCBuddySettleSymbol( *f.symbol, screen, a.contains( "x_mm" ) && f.symbol->IsPower() );
                   } );

             for( auto [item, pin] : riders )
             {
                 edit( aS, item, screen, wxS( "moved with its pin" ),
                       [&, item = item, pin = pin]()
                       {
                           item->SetPosition( pin->GetPosition() );

                           if( SCH_LABEL_BASE* label = dynamic_cast<SCH_LABEL_BASE*>( item ) )
                               PCBuddyOrientLabel( *label, *pin );
                       } );
             }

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
         "Set flags of a symbol by reference: dnp (do not populate), exclude_from_bom, exclude_from_board, "
         "exclude_from_sim and in_bom (the inverse of exclude_from_bom). Give at least one; omitted flags are kept. Applies to every "
         "unit of a multi-unit part.",
         R"({"type":"object","properties":{"ref":{"type":"string"},"dnp":{"type":"boolean"},)"
         R"("exclude_from_bom":{"type":"boolean"},"exclude_from_board":{"type":"boolean"},)"
         R"("in_bom":{"type":"boolean"},"exclude_from_sim":{"type":"boolean"}},"required":["ref"]})",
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

             return placePower( aS, name, pin, sheet, at );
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

    add( aTools, "delete_no_connect", "Delete the no-connect flag on a pin, by reference and pin number.",
         R"({"type":"object","properties":{"ref":{"type":"string"},"pin":{"type":"string"},"unit":{"type":"integer"}},)"
         R"("required":["ref","pin"]})",
         [&aS]( const json& a )
         {
             SCH_SHEET_PATH sheet;
             VECTOR2I       at = findPin( *aS.schematic, a, &sheet )->GetPosition();

             for( SCH_ITEM* item : sheet.LastScreen()->Items().OfType( SCH_NO_CONNECT_T ) )
             {
                 if( item->GetPosition() == at )
                 {
                     erase( aS, item, sheet.LastScreen(), wx( a, "ref" ) + wxS( " pin " ) + wx( a, "pin" ) );
                     return json{ { "deleted", true } };
                 }
             }

             throw TOOL_ERROR( "delete_no_connect: that pin has no no-connect flag" );
         } );

    add( aTools, "delete_sheet_pin",
         "Delete a sheet pin from a sub-sheet's symbol, with the hierarchical labels of that name inside the sheet "
         "(they stay when several sheets share the file). Wires on the parent sheet stay.",
         R"({"type":"object","properties":{"sheet":{"type":"string"},"name":{"type":"string"}},)"
         R"("required":["sheet","name"]})",
         [&aS]( const json& a )
         {
             SCH_SHEET_PATH path = PCBuddyFindSheet( *aS.schematic, wx( a, "sheet" ) );
             wxString       name = wx( a, "name" );
             SCH_SHEET_PIN* found = nullptr;

             if( path.size() >= 2 )
             {
                 for( SCH_SHEET_PIN* pin : path.Last()->GetPins() )
                 {
                     if( pin->GetText() == name )
                         found = pin;
                 }
             }

             if( !found )
                 throw TOOL_ERROR( "delete_sheet_pin: no pin " + utf8( name ) + " on that sheet" );

             SCH_SHEET*     sheet = path.Last();
             SCH_SCREEN*    inner = path.LastScreen();
             SCH_SHEET_PATH parent = path;
             parent.pop_back();

             // The removed pin is not deleted: the connection graph points at it until it is rebuilt
             edit( aS, sheet, parent.LastScreen(), name, [&]() { sheet->RemovePin( found ); } );

             std::vector<SCH_ITEM*> labels;

             for( SCH_ITEM* item : inner->Items().OfType( SCH_HIER_LABEL_T ) )
             {
                 if( inner->GetRefCount() == 1 && static_cast<SCH_TEXT*>( item )->GetText() == name )
                     labels.push_back( item );
             }

             for( SCH_ITEM* label : labels )
                 erase( aS, label, inner, name );

             return json{ { "deleted", utf8( name ) }, { "labels_deleted", labels.size() } };
         } );

    add( aTools, "delete_sheet",
         "Delete a sub-sheet's symbol, and with it everything on that sheet, from the schematic. Its file stays on "
         "disk, so add_sheet cannot reuse that file_name. Wires and labels on the parent sheet stay.",
         R"({"type":"object","properties":{"sheet":{"type":"string"}},"required":["sheet"]})",
         [&aS]( const json& a )
         {
             SCH_SHEET_PATH path = PCBuddyFindSheet( *aS.schematic, wx( a, "sheet" ) );

             if( path.size() < 2 )
                 throw TOOL_ERROR( "delete_sheet: the root sheet cannot be deleted" );

             SCH_SHEET*            sheet = path.Last();
             const SCH_SHEET_PATH& open = aS.schematic->CurrentSheet();

             for( size_t i = 0; i < open.size(); ++i )
             {
                 if( open.at( i ) == sheet )
                     throw TOOL_ERROR( "delete_sheet: that sheet is open in the editor; go up to its parent first" );
             }

             SCH_SHEET_PATH parent = path;
             parent.pop_back();

             wxString name = sheet->GetName();

             erase( aS, sheet, parent.LastScreen(), name );
             aS.schematic->RefreshHierarchy();
             return json{ { "deleted", utf8( name ) } };
         } );

    add( aTools, "delete_wire", "Delete a wire by id (from list_wires), or a bus by an id add_bus returned.",
         R"({"type":"object","properties":{"id":{"type":"string"}},"required":["id"]})",
         [&aS]( const json& a )
         {
             auto [item, screen] = findItem( *aS.schematic, a.at( "id" ).get<std::string>(), { SCH_LINE_T } );

             if( !item || !( isWire( item ) || static_cast<SCH_LINE*>( item )->IsBus() ) )
                 throw TOOL_ERROR( "no wire or bus with id " + a["id"].get<std::string>() );

             erase( aS, item, screen, wxS( "wire" ) );
             return json{ { "deleted", a["id"] } };
         } );
}
