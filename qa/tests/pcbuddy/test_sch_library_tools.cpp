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


#include <qa_utils/wx_utils/unit_test_utils.h>

#include <lib_symbol.h>
#include <pgm_base.h>
#include <project.h>
#include <sch_pin.h>
#include <schematic.h>
#include <libraries/library_manager.h>
#include <sch_io/sch_io.h>
#include <sch_io/sch_io_mgr.h>
#include <settings/settings_manager.h>

#include <pcbuddy/agent/tool_registry.h>
#include <pcbuddy/sch/sch_library_tools.h>

#include <array>
#include <filesystem>
#include <fstream>
#include <map>
#include <set>
#include <sstream>

using json = nlohmann::json;


namespace
{

/// One symbol in .kicad_sym text, its pins given as (type, number, name).
std::string symbolText( const std::string& aName, const std::string& aDescription, const std::string& aKeywords,
                        const std::vector<std::array<std::string, 3>>& aPins )
{
    auto prop = [&]( const std::string& aKey, const std::string& aValue )
    {
        return "(property \"" + aKey + "\" \"" + aValue + "\" (at 0 0 0) (effects (font (size 1.27 1.27))))\n";
    };

    std::string text = "(symbol \"" + aName + "\" (in_bom yes) (on_board yes)\n" + prop( "Reference", "U" )
                       + prop( "Value", aName ) + prop( "Footprint", "Package_TO_SOT_SMD:SOT-23" )
                       + prop( "Datasheet", "" ) + prop( "Description", aDescription )
                       + prop( "ki_keywords", aKeywords ) + "(symbol \"" + aName + "_1_1\"\n";
    int y = 0;

    for( const auto& [type, number, name] : aPins )
    {
        text += "(pin " + type + " line (at -5.08 " + std::to_string( y ) + " 0) (length 2.54) (name \"" + name
                + "\" (effects (font (size 1.27 1.27)))) (number \"" + number
                + "\" (effects (font (size 1.27 1.27)))))\n";
        y += 2;
    }

    return text + "))\n";
}


/// A temporary project with library TestLib (LDO_3V3, OPAMP) in its symbol library table.
struct SCH_LIBRARY_TOOLS_FIXTURE
{
    SCH_LIBRARY_TOOLS_FIXTURE()
    {
        m_dir = std::filesystem::temp_directory_path() / ( "pcbuddy_schlib_" + std::to_string( getpid() ) );
        std::filesystem::create_directories( m_dir );

        std::ofstream( m_dir / "test.kicad_sym" )
                << "(kicad_symbol_lib (version 20231120) (generator \"pcbuddy_test\")\n"
                << symbolText( "LDO_3V3", "Low dropout regulator 3.3V", "regulator ldo",
                               { { { "power_in", "1", "VIN" } },
                                 { { "power_in", "2", "GND" } },
                                 { { "power_out", "3", "VOUT" } } } )
                << symbolText( "OPAMP", "Operational amplifier", "amp",
                               { { { "input", "1", "+" } }, { { "input", "2", "-" } }, { { "output", "3", "OUT" } } } )
                << ")\n";

        std::ofstream( m_dir / "sym-lib-table" )
                << "(sym_lib_table\n  (version 7)\n  (lib (name \"TestLib\")(type \"KiCad\")(uri \""
                << ( m_dir / "test.kicad_sym" ).string() << "\")(options \"\")(descr \"\"))\n)\n";

        std::ofstream( m_dir / "test.kicad_pro" ) << "{}\n";

        Pgm().GetSettingsManager().LoadProject( wxString( ( m_dir / "test.kicad_pro" ).string() ) );
        Pgm().GetLibraryManager().LoadProjectTables( wxString( m_dir.string() ), { LIBRARY_TABLE_TYPE::SYMBOL } );

        m_schematic = std::make_unique<SCHEMATIC>( &Pgm().GetSettingsManager().Prj() );
        m_session.schematic = m_schematic.get();
        RegisterSchLibraryTools( m_tools, m_session );
    }

    ~SCH_LIBRARY_TOOLS_FIXTURE()
    {
        m_schematic.reset();
        Pgm().GetSettingsManager().UnloadProject( &Pgm().GetSettingsManager().Prj(), false );
        Pgm().GetSettingsManager().LoadProject( "" );
        Pgm().GetLibraryManager().LoadProjectTables( wxEmptyString, { LIBRARY_TABLE_TYPE::SYMBOL } );
        std::filesystem::remove_all( m_dir );
    }

    json call( const std::string& aName, const json& aArgs = json::object() )
    {
        const PCBUDDY_TOOL* tool = m_tools.Find( aName );
        BOOST_REQUIRE_MESSAGE( tool, "no tool " << aName );
        return tool->run( aArgs );
    }

    /// The lib_ids search_symbols returns for aQuery.
    std::set<std::string> found( const std::string& aQuery )
    {
        std::set<std::string> ids;

        json out = call( "search_symbols", { { "query", aQuery } } );

        for( const json& s : out["symbols"] )
            ids.insert( s["lib_id"].get<std::string>() );

        return ids;
    }

    json chip( const std::string& aName )
    {
        return { { "name", aName },
                 { "reference", "IC" },
                 { "footprint", "Package_SO:SOIC-8" },
                 { "description", "test chip" },
                 { "pins",
                   { { { "number", "1" }, { "name", "VCC" }, { "type", "power_in" }, { "side", "top" } },
                     { { "number", "2" }, { "name", "IN" }, { "type", "input" }, { "side", "left" } },
                     { { "number", "3" }, { "name", "OUT" }, { "type", "output" }, { "side", "right" } },
                     { { "number", "4" }, { "name", "GND" }, { "type", "power_in" }, { "side", "bottom" } },
                     { { "number", "5" }, { "name", "EN" } } } } };
    }

    std::filesystem::path      m_dir;
    std::unique_ptr<SCHEMATIC> m_schematic;
    SCH_EDIT_SESSION           m_session;
    TOOL_REGISTRY              m_tools;
};

} // namespace


BOOST_FIXTURE_TEST_SUITE( SchLibraryTools, SCH_LIBRARY_TOOLS_FIXTURE )


BOOST_AUTO_TEST_CASE( SearchMatchesNameDescriptionAndKeywords )
{
    BOOST_CHECK( found( "ldo_3v3" ).count( "TestLib:LDO_3V3" ) );
    BOOST_CHECK( found( "dropout 3.3V" ).count( "TestLib:LDO_3V3" ) );
    BOOST_CHECK( found( "amp" ).count( "TestLib:OPAMP" ) );
    BOOST_CHECK( !found( "amp" ).count( "TestLib:LDO_3V3" ) );
    BOOST_CHECK( found( "no-such-part-anywhere" ).empty() );

    json hit = call( "search_symbols", { { "query", "regulator" } } )["symbols"][0];

    BOOST_CHECK_EQUAL( hit["lib_id"], "TestLib:LDO_3V3" );
    BOOST_CHECK_EQUAL( hit["pins"], 3 );
    BOOST_CHECK_EQUAL( hit["footprint"], "Package_TO_SOT_SMD:SOT-23" );
}


BOOST_AUTO_TEST_CASE( SymbolPinsListsTypes )
{
    json out = call( "symbol_pins", { { "lib_id", "TestLib:LDO_3V3" } } );

    BOOST_REQUIRE_EQUAL( out["pins"].size(), 3 );

    std::map<std::string, std::string> types;

    for( const json& p : out["pins"] )
        types[p["name"].get<std::string>()] = p["type"].get<std::string>();

    BOOST_CHECK_EQUAL( types["VIN"], "power_in" );
    BOOST_CHECK_EQUAL( types["VOUT"], "power_out" );
    BOOST_CHECK_THROW( call( "symbol_pins", { { "lib_id", "TestLib:NOPE" } } ), TOOL_ERROR );
}


BOOST_AUTO_TEST_CASE( CreateSymbolRoundTrips )
{
    json out = call( "create_symbol", chip( "MYCHIP" ) );

    BOOST_CHECK_EQUAL( out["lib_id"], "PCBuddy:MYCHIP" );
    BOOST_CHECK_EQUAL( out["table_row_added"], true );

    // Read the file back with a fresh plugin
    IO_RELEASER<SCH_IO> pi( SCH_IO_MGR::FindPlugin( SCH_IO_MGR::SCH_KICAD ) );
    LIB_SYMBOL*         symbol = pi->LoadSymbol( wxString( ( m_dir / "PCBuddy.kicad_sym" ).string() ), wxS( "MYCHIP" ) );

    BOOST_REQUIRE( symbol );
    BOOST_CHECK_EQUAL( symbol->GetReferenceField().GetText(), wxS( "IC" ) );
    BOOST_CHECK_EQUAL( symbol->GetFootprint(), wxS( "Package_SO:SOIC-8" ) );

    std::vector<SCH_PIN*> pins = symbol->GetGraphicalPins( 0, 0 );
    BOOST_REQUIRE_EQUAL( pins.size(), 5 );

    int grid = schIUScale.mmToIU( 2.54 );

    for( SCH_PIN* pin : pins )
    {
        BOOST_CHECK_EQUAL( pin->GetPosition().x % grid, 0 );
        BOOST_CHECK_EQUAL( pin->GetPosition().y % grid, 0 );

        if( pin->GetNumber() == wxS( "3" ) )
        {
            BOOST_CHECK_EQUAL( pin->GetName(), wxS( "OUT" ) );
            BOOST_CHECK( pin->GetType() == ELECTRICAL_PINTYPE::PT_OUTPUT );
            BOOST_CHECK( pin->GetOrientation() == PIN_ORIENTATION::PIN_LEFT );
        }
        else if( pin->GetNumber() == wxS( "1" ) )
        {
            BOOST_CHECK( pin->GetOrientation() == PIN_ORIENTATION::PIN_DOWN );
        }
        else if( pin->GetNumber() == wxS( "5" ) )
        {
            BOOST_CHECK( pin->GetType() == ELECTRICAL_PINTYPE::PT_PASSIVE );
            BOOST_CHECK( pin->GetOrientation() == PIN_ORIENTATION::PIN_RIGHT );
        }
    }

    // And through the library table, as add_symbol will see it
    BOOST_CHECK_EQUAL( call( "symbol_pins", { { "lib_id", "PCBuddy:MYCHIP" } } )["pins"].size(), 5 );
    BOOST_CHECK( found( "test chip" ).count( "PCBuddy:MYCHIP" ) );
}


BOOST_AUTO_TEST_CASE( TableRowAddedOnceAndOverwriteNeedsReplace )
{
    std::filesystem::remove( m_dir / "sym-lib-table" );
    Pgm().GetLibraryManager().LoadProjectTables( wxString( m_dir.string() ), { LIBRARY_TABLE_TYPE::SYMBOL } );

    BOOST_CHECK_EQUAL( call( "create_symbol", chip( "A" ) )["table_row_added"], true );
    BOOST_CHECK_EQUAL( call( "create_symbol", chip( "B" ) )["table_row_added"], false );
    BOOST_CHECK_THROW( call( "create_symbol", chip( "A" ) ), TOOL_ERROR );

    BOOST_CHECK( m_tools.Find( "replace_symbol" )->confirm );
    BOOST_CHECK( !m_tools.Find( "create_symbol" )->confirm );
    BOOST_CHECK_NO_THROW( call( "replace_symbol", chip( "A" ) ) );

    std::stringstream table;
    table << std::ifstream( m_dir / "sym-lib-table" ).rdbuf();

    std::string text = table.str();
    size_t      rows = 0;

    for( size_t at = text.find( "(name \"PCBuddy\")" ); at != std::string::npos; at = text.find( "(name \"PCBuddy\")", at + 1 ) )
        ++rows;

    BOOST_CHECK_EQUAL( rows, 1 );
    BOOST_CHECK( found( "test chip" ).count( "PCBuddy:A" ) );
    BOOST_CHECK( found( "test chip" ).count( "PCBuddy:B" ) );
}


BOOST_AUTO_TEST_SUITE_END()
