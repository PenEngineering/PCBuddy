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



#include <pcbuddy/sch/sch_library_tools.h>

#include <wx/ffile.h>
#include <wx/filename.h>

#include <ki_exception.h>
#include <lib_id.h>
#include <lib_symbol.h>
#include <pgm_base.h>
#include <pin_type.h>
#include <project.h>
#include <project_sch.h>
#include <sch_pin.h>
#include <sch_shape.h>
#include <schematic.h>
#include <wildcards_and_files_ext.h>
#include <libraries/library_manager.h>
#include <libraries/library_table.h>
#include <libraries/symbol_library_adapter.h>
#include <sch_io/sch_io.h>
#include <sch_io/sch_io_mgr.h>

#include <pcbuddy/agent/tool_registry.h>

#include <algorithm>
#include <cmath>

using json = nlohmann::json;


namespace
{

constexpr int    SEARCH_CAP = 100;
constexpr double GRID_MM = 2.54;
const wxString   PCBUDDY_LIB = wxS( "PCBuddy" );


std::string utf8( const wxString& aText )
{
    return std::string( aText.ToUTF8() );
}


void add( TOOL_REGISTRY& aTools, const std::string& aName, const std::string& aDescription, const std::string& aSchema,
          bool aEdits, std::function<json( const json& )> aRun )
{
    PCBUDDY_TOOL tool;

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
        catch( const IO_ERROR& e )
        {
            throw TOOL_ERROR( aName + ": " + utf8( e.What() ) );
        }
    };

    aTools.Register( std::move( tool ) );
}


SYMBOL_LIBRARY_ADAPTER& adapterOf( SCH_EDIT_SESSION& aS )
{
    SYMBOL_LIBRARY_ADAPTER* adapter = PROJECT_SCH::SymbolLibAdapter( &aS.schematic->Project() );

    if( !adapter )
        throw TOOL_ERROR( "the symbol libraries are not available" );

    return *adapter;
}


/// A library symbol by "library:name", from the project's libraries.
LIB_SYMBOL* loadSymbol( SCH_EDIT_SESSION& aS, const std::string& aId )
{
    LIB_ID id;

    if( id.Parse( wxString::FromUTF8( aId ) ) >= 0 || id.GetLibNickname().empty() )
        throw TOOL_ERROR( "lib_id must be library:name, got \"" + aId + "\"" );

    SYMBOL_LIBRARY_ADAPTER& adapter = adapterOf( aS );
    wxString                nick = id.GetLibNickname().wx_str();

    if( !adapter.IsLibraryLoaded( nick ) && !adapter.LoadEnabledLibrary( nick ) )
        throw TOOL_ERROR( "no loadable symbol library " + utf8( nick ) );

    LIB_SYMBOL* symbol = adapter.LoadSymbol( id );

    if( !symbol )
        throw TOOL_ERROR( "no symbol " + aId );

    return symbol;
}


ELECTRICAL_PINTYPE pinType( const std::string& aName )
{
    for( int i = 0; i < ELECTRICAL_PINTYPES_TOTAL; ++i )
    {
        ELECTRICAL_PINTYPE type = static_cast<ELECTRICAL_PINTYPE>( i );

        if( utf8( GetCanonicalElectricalTypeName( type ) ) == aName )
            return type;
    }

    throw TOOL_ERROR( "unknown pin type \"" + aName + "\"" );
}


/// aMm rounded up to a whole number of aStepMm.
double ceilTo( double aMm, double aStepMm )
{
    return std::ceil( aMm / aStepMm - 1e-9 ) * aStepMm;
}


/**
 * A rectangular symbol from aArgs (see create_symbol): pins grouped by side in the order given, on the
 * 2.54 mm grid, the body sized to the pin count and the pin names.
 */
std::unique_ptr<LIB_SYMBOL> buildSymbol( const json& aArgs )
{
    wxString name = wxString::FromUTF8( aArgs.at( "name" ).get<std::string>() );

    if( name.IsEmpty() || LIB_ID::HasIllegalChars( UTF8( name ) ) >= 0 )
        throw TOOL_ERROR( "bad symbol name \"" + utf8( name ) + "\"" );

    const char* sides[] = { "left", "right", "top", "bottom" };
    std::vector<json> bySide[4];
    size_t            longest[4] = { 0, 0, 0, 0 };

    for( const json& pin : aArgs.at( "pins" ) )
    {
        std::string side = pin.value( "side", "left" );
        auto        it = std::find( std::begin( sides ), std::end( sides ), side );

        if( it == std::end( sides ) )
            throw TOOL_ERROR( "pin side must be left, right, top or bottom, got \"" + side + "\"" );

        int s = static_cast<int>( it - std::begin( sides ) );
        bySide[s].push_back( pin );
        longest[s] = std::max( longest[s], pin.value( "name", "" ).size() );
    }

    if( bySide[0].empty() && bySide[1].empty() && bySide[2].empty() && bySide[3].empty() )
        throw TOOL_ERROR( "a symbol needs at least one pin" );

    // Pin names sit inside the body, about one text height wide per character.
    double rows = std::max( bySide[0].size(), bySide[1].size() );
    double cols = std::max( bySide[2].size(), bySide[3].size() );
    double w = ceilTo( std::max( ( cols + 1 ) * GRID_MM, ( longest[0] + longest[1] ) * 1.27 + GRID_MM ), 2 * GRID_MM );
    double h = ceilTo( std::max( ( rows + 1 ) * GRID_MM, ( longest[2] + longest[3] ) * 1.27 + GRID_MM ), 2 * GRID_MM );
    double len = GRID_MM;

    auto iu = []( double aMm ) { return schIUScale.mmToIU( aMm ); };

    auto symbol = std::make_unique<LIB_SYMBOL>( name );

    symbol->SetLibId( LIB_ID( PCBUDDY_LIB, name ) );

    SCH_SHAPE* body = new SCH_SHAPE( SHAPE_T::RECTANGLE, LAYER_DEVICE );
    body->SetStart( VECTOR2I( iu( -w / 2 ), iu( -h / 2 ) ) );
    body->SetEnd( VECTOR2I( iu( w / 2 ), iu( h / 2 ) ) );
    body->SetStroke( STROKE_PARAMS( iu( 0.254 ), LINE_STYLE::SOLID ) );
    body->SetFillMode( FILL_T::FILLED_WITH_BG_BODYCOLOR );
    symbol->AddDrawItem( body );

    for( int s = 0; s < 4; ++s )
    {
        for( size_t i = 0; i < bySide[s].size(); ++i )
        {
            const json& p = bySide[s][i];
            double      along = ( i + 1 ) * GRID_MM;
            VECTOR2I    at;
            PIN_ORIENTATION orient;

            // The pin position is its free end, where a wire connects.
            switch( s )
            {
            case 0: at = { iu( -w / 2 - len ), iu( -h / 2 + along ) }; orient = PIN_ORIENTATION::PIN_RIGHT; break;
            case 1: at = { iu( w / 2 + len ), iu( -h / 2 + along ) };  orient = PIN_ORIENTATION::PIN_LEFT;  break;
            case 2: at = { iu( -w / 2 + along ), iu( -h / 2 - len ) }; orient = PIN_ORIENTATION::PIN_DOWN;  break;
            default: at = { iu( -w / 2 + along ), iu( h / 2 + len ) }; orient = PIN_ORIENTATION::PIN_UP;    break;
            }

            SCH_PIN* pin = new SCH_PIN( symbol.get(), wxString::FromUTF8( p.value( "name", "" ) ),
                                        wxString::FromUTF8( p.at( "number" ).get<std::string>() ), orient,
                                        pinType( p.value( "type", "passive" ) ), iu( len ), iu( 1.27 ),
                                        iu( 1.27 ), 0, at, 0 );
            symbol->AddDrawItem( pin );
        }
    }

    wxString prefix = wxString::FromUTF8( aArgs.value( "reference", "U" ) );
    double   above = h / 2 + ( bySide[2].empty() ? 0 : len ) + 1.27;
    double   below = h / 2 + ( bySide[3].empty() ? 0 : len ) + 1.27;

    symbol->GetReferenceField().SetText( prefix );
    symbol->GetReferenceField().SetPosition( VECTOR2I( 0, iu( -above ) ) );
    symbol->GetValueField().SetText( name );
    symbol->GetValueField().SetPosition( VECTOR2I( 0, iu( below ) ) );
    symbol->GetFootprintField().SetText( wxString::FromUTF8( aArgs.value( "footprint", "" ) ) );
    symbol->GetDatasheetField().SetText( wxString::FromUTF8( aArgs.value( "datasheet", "" ) ) );
    symbol->SetDescription( wxString::FromUTF8( aArgs.value( "description", "" ) ) );

    return symbol;
}


/// Make sure the project symbol library table in aDir has the "PCBuddy" row.  Returns true if it was added.
bool ensureTableRow( SYMBOL_LIBRARY_ADAPTER& aAdapter, const wxString& aDir )
{
    LIBRARY_MANAGER& manager = Pgm().GetLibraryManager();

    if( !aAdapter.ProjectTable().value_or( nullptr ) )
    {
        wxFileName tableFile( aDir, FILEEXT::SymbolLibraryTableFileName );

        if( !tableFile.FileExists() )
        {
            wxFFile out( tableFile.GetFullPath(), wxS( "w" ) );

            if( !out.IsOpened() || !out.Write( wxS( "(sym_lib_table\n  (version 7)\n)\n" ) ) )
                throw TOOL_ERROR( "cannot write " + utf8( tableFile.GetFullPath() ) );
        }

        manager.LoadProjectTables( aDir, { LIBRARY_TABLE_TYPE::SYMBOL } );
    }

    LIBRARY_TABLE* table = aAdapter.ProjectTable().value_or( nullptr );

    if( !table )
        throw TOOL_ERROR( "the project symbol library table could not be loaded" );

    if( table->HasRow( PCBUDDY_LIB ) )
        return false;

    LIBRARY_TABLE_ROW& row = table->InsertRow();

    row.SetNickname( PCBUDDY_LIB );
    row.SetURI( wxS( "${KIPRJMOD}/" ) + PCBUDDY_LIB + wxS( "." )
                + wxString( FILEEXT::KiCadSymbolLibFileExtension ) );
    row.SetType( wxS( "KiCad" ) );
    row.SetDescription( wxS( "Symbols made by PCBuddy" ) );
    row.SetScope( LIBRARY_TABLE_SCOPE::PROJECT );

    if( !table->Save() )
        throw TOOL_ERROR( "cannot save the project symbol library table" );

    manager.LoadProjectTables( aDir, { LIBRARY_TABLE_TYPE::SYMBOL } );
    return true;
}


/// Write the symbol described by aArgs into <project>/PCBuddy.kicad_sym and register the library.
json saveSymbol( SCH_EDIT_SESSION& aS, const json& aArgs, bool aOverwrite )
{
    std::unique_ptr<LIB_SYMBOL> symbol = buildSymbol( aArgs );
    wxString                    name = symbol->GetName();
    int                         pins = symbol->GetPinCount();
    wxString                    dir = aS.schematic->Project().GetProjectPath();
    wxString                    path = wxFileName( dir, PCBUDDY_LIB, FILEEXT::KiCadSymbolLibFileExtension ).GetFullPath();

    IO_RELEASER<SCH_IO> pi( SCH_IO_MGR::FindPlugin( SCH_IO_MGR::SCH_KICAD ) );

    if( !wxFileExists( path ) )
        pi->CreateLibrary( path );
    else if( !aOverwrite && pi->LoadSymbol( path, name ) )
        throw TOOL_ERROR( "pcbuddy:" + utf8( name ) + " already exists; use replace_symbol to overwrite it" );

    pi->SaveSymbol( path, std::move( symbol ) );
    pi->SaveLibrary( path );

    SYMBOL_LIBRARY_ADAPTER& adapter = adapterOf( aS );
    bool                    added = ensureTableRow( adapter, dir );

    // A fresh plugin, so a library loaded before this write sees the new symbol
    adapter.ReloadLibraryEntry( PCBUDDY_LIB, LIBRARY_TABLE_SCOPE::PROJECT );
    adapter.LoadOne( PCBUDDY_LIB );

    return json{ { "lib_id", utf8( PCBUDDY_LIB + wxS( ":" ) + name ) },
                 { "pins", pins },
                 { "library_file", utf8( path ) },
                 { "table_row_added", added } };
}


const char* const CREATE_SCHEMA =
        R"({"type":"object","properties":{"name":{"type":"string"},)"
        R"("pins":{"type":"array","items":{"type":"object","properties":{"number":{"type":"string"},)"
        R"("name":{"type":"string"},"type":{"type":"string"},)"
        R"("side":{"type":"string","enum":["left","right","top","bottom"]}},"required":["number"]}},)"
        R"("reference":{"type":"string"},"footprint":{"type":"string"},"description":{"type":"string"},)"
        R"("datasheet":{"type":"string"}},"required":["name","pins"]})";

} // namespace


void RegisterSchLibraryTools( TOOL_REGISTRY& aTools, SCH_EDIT_SESSION& aS )
{
    add( aTools, "search_symbols",
         "Search the symbol libraries (global and project tables) for a part to place with add_symbol. Every "
         "whitespace-separated word of query must appear, case-insensitively, in the library:name, description "
         "or keywords; name matches come first. Returns lib_id, description, pin count and default footprint. "
         "limit defaults to 20, at most 100. The first search may be slow while libraries load.",
         R"({"type":"object","properties":{"query":{"type":"string"},"limit":{"type":"integer"}},)"
         R"("required":["query"]})",
         false,
         [&aS]( const json& a )
         {
             wxString query = wxString::FromUTF8( a.at( "query" ).get<std::string>() ).Lower().Trim().Trim( false );
             int      limit = std::clamp( a.value( "limit", 20 ), 1, SEARCH_CAP );

             if( query.IsEmpty() )
                 throw TOOL_ERROR( "search_symbols: query is empty" );

             std::vector<wxString> words;

             for( const wxString& word : wxSplit( query, ' ' ) )
             {
                 if( !word.IsEmpty() )
                     words.push_back( word );
             }

             SYMBOL_LIBRARY_ADAPTER&                 adapter = adapterOf( aS );
             std::vector<std::pair<bool, LIB_SYMBOL*>> hits; // (name matches the whole query, symbol)

             for( LIBRARY_TABLE_ROW* row : adapter.Rows() )
             {
                 wxString nick = row->Nickname();

                 if( row->Disabled() || ( !adapter.IsLibraryLoaded( nick ) && !adapter.LoadEnabledLibrary( nick ) ) )
                     continue;

                 for( LIB_SYMBOL* symbol : adapter.GetSymbols( nick ) )
                 {
                     wxString id = ( nick + wxS( ":" ) + symbol->GetName() ).Lower();
                     wxString text = id + wxS( " " ) + symbol->GetDescription().Lower() + wxS( " " )
                                     + symbol->GetKeyWords().Lower();

                     if( std::all_of( words.begin(), words.end(),
                                      [&]( const wxString& aWord ) { return text.Contains( aWord ); } ) )
                     {
                         hits.emplace_back( id.Contains( query ), symbol );
                     }
                 }
             }

             std::stable_partition( hits.begin(), hits.end(), []( const auto& aHit ) { return aHit.first; } );

             json list = json::array();

             for( size_t i = 0; i < hits.size() && static_cast<int>( i ) < limit; ++i )
             {
                 LIB_SYMBOL* symbol = hits[i].second;

                 list.push_back( { { "lib_id", utf8( symbol->GetLibId().Format() ) },
                                   { "description", utf8( symbol->GetDescription() ) },
                                   { "pins", symbol->GetPinCount() },
                                   { "footprint", utf8( symbol->GetFootprint() ) } } );
             }

             return json{ { "symbols", list }, { "truncated", static_cast<int>( hits.size() ) > limit } };
         } );

    add( aTools, "symbol_pins",
         "Every pin of a library symbol (lib_id \"library:name\"): number, name, electrical type and unit "
         "(0 = shared by all units).",
         R"({"type":"object","properties":{"lib_id":{"type":"string"}},"required":["lib_id"]})", false,
         [&aS]( const json& a )
         {
             LIB_SYMBOL* symbol = loadSymbol( aS, a.at( "lib_id" ).get<std::string>() );
             json        pins = json::array();

             for( const SCH_PIN* pin : symbol->GetGraphicalPins( 0, 1 ) )
             {
                 pins.push_back( { { "number", utf8( pin->GetNumber() ) },
                                   { "name", utf8( pin->GetName() ) },
                                   { "type", utf8( pin->GetCanonicalElectricalTypeName() ) },
                                   { "unit", pin->GetUnit() } } );
             }

             return json{ { "lib_id", a["lib_id"] }, { "units", symbol->GetUnitCount() }, { "pins", pins } };
         } );

    std::string pinHelp =
            "Each pin has number, name, type (input, output, bidirectional, tri_state, passive, free, unspecified, "
            "power_in, power_out, open_collector, open_emitter, no_connect; default passive) and side (left, right, "
            "top, bottom; default left). reference is the prefix (default U). Returns the lib_id for add_symbol.";

    add( aTools, "create_symbol",
         "Make a rectangular schematic symbol, pins on the 2.54 mm grid grouped by side in the order given, and "
         "save it to the project library \"PCBuddy\" (<project>/PCBuddy.kicad_sym, added to the project symbol "
         "library table if missing). Use only for an IC when search_symbols finds nothing fitting, never for "
         "resistors, capacitors, LEDs, diodes or power symbols (use Device: and power:); take the pins from the "
         "datasheet pin table. Fails if PCBuddy:name already exists. " + pinHelp,
         CREATE_SCHEMA, true,
         [&aS]( const json& a ) { return saveSymbol( aS, a, false ); } );

    add( aTools, "replace_symbol",
         "Like create_symbol, but overwrites an existing symbol of the same name in the \"PCBuddy\" library. "
         "The user confirms. " + pinHelp,
         CREATE_SCHEMA, true,
         [&aS]( const json& a ) { return saveSymbol( aS, a, true ); } );

    aTools.RequireConfirm( "replace_symbol" );
}
