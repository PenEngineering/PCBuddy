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
#include <eeschema_test_utils.h>

#include <commit.h>
#include <sch_junction.h>
#include <sch_label.h>
#include <sch_line.h>
#include <sch_no_connect.h>
#include <sch_pin.h>
#include <sch_reference_list.h>
#include <sch_screen.h>
#include <sch_sheet.h>
#include <sch_symbol.h>
#include <schematic.h>
#include <wx/filename.h>

#include <pcbuddy/agent/tool_registry.h>
#include <pcbuddy/core/proposal.h>
#include <pcbuddy/sch/sch_edit_tools.h>
#include <pcbuddy/sch/sch_structure_tools.h>
#include <pcbuddy/sch/sch_tools.h>

#include "test_data_dir.h"

#include <filesystem>
#include <unistd.h>

using json = nlohmann::json;
namespace fs = std::filesystem;


namespace
{

/// A commit that applies at once: enough for a proposal to take items back off one screen.
class DIRECT_COMMIT : public COMMIT
{
public:
    explicit DIRECT_COMMIT( SCH_SCREEN* aScreen ) : m_screen( aScreen ) {}

    COMMIT& Stage( EDA_ITEM* aItem, CHANGE_TYPE aType, BASE_SCREEN*, RECURSE_MODE ) override
    {
        if( ( aType & CHT_TYPE ) == CHT_ADD )
            m_screen->Append( static_cast<SCH_ITEM*>( aItem ) );
        else if( ( aType & CHT_TYPE ) == CHT_REMOVE )
            m_screen->Remove( static_cast<SCH_ITEM*>( aItem ) );

        return *this;
    }

    void      Push( const wxString&, int ) override {}
    void      Revert() override {}
    void      RevertToCheckpoint( int ) override {}
    EDA_ITEM* ResolveItem( KIID& ) override { return nullptr; }

protected:
    EDA_ITEM* undoLevelItem( EDA_ITEM* aItem ) const override { return aItem; }
    EDA_ITEM* makeImage( EDA_ITEM* aItem ) const override { return aItem->Clone(); }

private:
    SCH_SCREEN* m_screen;
};


/// The EarPetal schematic, copied to a scratch directory since add_sheet writes files beside it.
struct SCH_STRUCTURE_FIXTURE : public KI_TEST::SCHEMATIC_TEST_FIXTURE
{
    SCH_STRUCTURE_FIXTURE() :
            m_proposal( { [this]( const KIID& aId ) -> EDA_ITEM*
                          { return m_schematic->ResolveItem( aId, nullptr, true ); },
                          []( EDA_ITEM* aLive, EDA_ITEM* aImage )
                          { static_cast<SCH_ITEM*>( aLive )->SwapItemData( static_cast<SCH_ITEM*>( aImage ) ); } } )
    {
        fs::path from( PCBUDDY_TEST::EarPetalDir().ToStdString() );

        m_dir = from.parent_path() / ( "tmp-structure-" + std::to_string( getpid() ) );
        fs::remove_all( m_dir );
        fs::create_directories( m_dir );

        for( const char* name : { "AkiraEarPetal.kicad_sch", "AkiraEarPetal.kicad_pro" } )
            fs::copy_file( from / name, m_dir / name );

        LoadSchematic( wxFileName( wxString( ( m_dir / "AkiraEarPetal.kicad_sch" ).string() ) ) );
        m_session.schematic = m_schematic.get();
        RegisterSchTools( m_tools, m_session );
        RegisterSchEditTools( m_tools, m_session );
        RegisterSchStructureTools( m_tools, m_session );
    }

    ~SCH_STRUCTURE_FIXTURE()
    {
        m_schematic.reset();
        m_manager.UnloadProject( &m_manager.Prj(), false );

        std::error_code ec;
        fs::remove_all( m_dir, ec );
    }

    json call( const std::string& aName, const json& aArgs = json::object() )
    {
        const PCBUDDY_TOOL* tool = m_tools.Find( aName );
        BOOST_REQUIRE_MESSAGE( tool, aName );
        return tool->run( aArgs );
    }

    /// The net of one pin, as get_symbol reports it.
    std::string net( const std::string& aRef, const std::string& aPin )
    {
        json symbol = call( "get_symbol", { { "ref", aRef } } );

        for( const json& p : symbol["pins"] )
        {
            if( p["number"] == aPin )
                return p["net"];
        }

        BOOST_FAIL( "no pin " + aRef + "." + aPin );
        return {};
    }

    std::string newCap( double aX, double aY, const std::string& aSheet = "" )
    {
        json args = { { "lib_id", "Device:C" }, { "x_mm", aX }, { "y_mm", aY } };

        if( !aSheet.empty() )
            args["sheet"] = aSheet;

        return call( "add_symbol", args )["ref"];
    }

    /// Where a pin is, in mm.
    json pinAt( const std::string& aRef, const std::string& aPin )
    {
        SCH_REFERENCE_LIST refs;
        m_schematic->Hierarchy().GetSymbols( refs, SYMBOL_FILTER_ALL );

        for( size_t i = 0; i < refs.GetCount(); ++i )
        {
            if( refs[i].GetSymbol()->GetRef( &refs[i].GetSheetPath(), false ) != wxString( aRef ) )
                continue;

            for( SCH_PIN* pin : refs[i].GetSymbol()->GetPins( &refs[i].GetSheetPath() ) )
            {
                if( pin->GetNumber() == wxString( aPin ) )
                    return { { "x_mm", schIUScale.IUTomm( pin->GetPosition().x ) },
                             { "y_mm", schIUScale.IUTomm( pin->GetPosition().y ) } };
            }
        }

        BOOST_FAIL( "no pin " + aRef + "." + aPin );
        return {};
    }

    SCH_SCREEN* rootScreen() { return m_schematic->Hierarchy().at( 0 ).LastScreen(); }

    /// A new sub-sheet "Block" with one cap on it; returns the cap's reference.
    std::string capInBlock()
    {
        call( "add_sheet", { { "name", "Block" }, { "file_name", "block" }, { "x_mm", 400 }, { "y_mm", 400 } } );
        return newCap( 100, 100, "Block" );
    }

    SCH_SCREEN* blockScreen() { return PCBuddyFindSheet( *m_schematic, wxS( "Block" ) ).LastScreen(); }

    template <typename T>
    int count( SCH_SCREEN* aScreen, KICAD_T aType )
    {
        int n = 0;

        for( SCH_ITEM* item : aScreen->Items().OfType( aType ) )
            n += dynamic_cast<T*>( item ) != nullptr;

        return n;
    }

    fs::path         m_dir;
    SCH_EDIT_SESSION m_session;
    TOOL_REGISTRY    m_tools;
    PROPOSAL         m_proposal;
};

} // namespace


BOOST_FIXTURE_TEST_SUITE( SchStructureTools, SCH_STRUCTURE_FIXTURE )


BOOST_AUTO_TEST_CASE( AddSheetCreatesFileAndSheetSymbol )
{
    int sheetsBefore = count<SCH_SHEET>( rootScreen(), SCH_SHEET_T );

    json s = call( "add_sheet", { { "name", "Power" }, { "file_name", "power" }, { "x_mm", 400 }, { "y_mm", 400 } } );

    BOOST_CHECK_EQUAL( s["name"], "Power" );
    BOOST_CHECK_EQUAL( s["file_name"], "power.kicad_sch" );
    BOOST_CHECK( fs::exists( m_dir / "power.kicad_sch" ) );
    BOOST_CHECK_EQUAL( count<SCH_SHEET>( rootScreen(), SCH_SHEET_T ), sheetsBefore + 1 );

    json list = call( "list_sheets" )["sheets"];

    BOOST_REQUIRE_EQUAL( list.size(), 2u );
    BOOST_CHECK_EQUAL( list[1]["path"], "/Power/" );

    // The same file again is refused rather than overwritten
    BOOST_CHECK_THROW( call( "add_sheet", { { "name", "Other" }, { "file_name", "power.kicad_sch" },
                                            { "x_mm", 500 }, { "y_mm", 400 } } ),
                       TOOL_ERROR );
}


BOOST_AUTO_TEST_CASE( LabelOnBothPinsGivesSameNet )
{
    std::string a = newCap( 400, 400 );
    std::string b = newCap( 500, 450 );

    json r = call( "connect_pins", { { "a", a + ".1" }, { "b", b + ".2" }, { "net", "PCBUDDY_TEST" } } );

    BOOST_CHECK_EQUAL( r["connected"], "local_label" );
    BOOST_CHECK( net( a, "1" ).find( "PCBUDDY_TEST" ) != std::string::npos );
    BOOST_CHECK_EQUAL( net( a, "1" ), net( b, "2" ) );
    BOOST_CHECK_NE( net( a, "2" ), net( b, "2" ) );
}


BOOST_AUTO_TEST_CASE( LabelAcrossSheetsIsGlobal )
{
    call( "add_sheet", { { "name", "Block" }, { "file_name", "block" }, { "x_mm", 400 }, { "y_mm", 400 } } );

    std::string inner = newCap( 100, 100, "Block" );
    std::string outer = newCap( 500, 450 );

    json r = call( "connect_pins", { { "a", inner + ".1" }, { "b", outer + ".1" }, { "net", "PCBUDDY_X" } } );

    BOOST_CHECK_EQUAL( r["connected"], "global_label" );
    BOOST_CHECK_EQUAL( net( inner, "1" ), net( outer, "1" ) );
    BOOST_CHECK( net( inner, "1" ).find( "PCBUDDY_X" ) != std::string::npos );
}


BOOST_AUTO_TEST_CASE( WireConnectsTwoPins )
{
    std::string a = newCap( 400, 400 );
    std::string b = newCap( 420, 400 );

    json r = call( "connect_pins", { { "a", a + ".2" }, { "b", b + ".2" }, { "mode", "wire" } } );

    BOOST_CHECK_EQUAL( r["connected"], "wire" );
    BOOST_CHECK( !net( a, "2" ).empty() );
    BOOST_CHECK_EQUAL( net( a, "2" ), net( b, "2" ) );
    BOOST_CHECK_NE( net( a, "1" ), net( a, "2" ) );
}


BOOST_AUTO_TEST_CASE( WireTeeGetsJunction )
{
    int before = count<SCH_JUNCTION>( rootScreen(), SCH_JUNCTION_T );

    call( "add_wire", { { "points", { { { "x_mm", 400 }, { "y_mm", 400 } }, { { "x_mm", 420 }, { "y_mm", 400 } } } } } );
    call( "add_wire", { { "points", { { { "x_mm", 410 }, { "y_mm", 400 } }, { { "x_mm", 410 }, { "y_mm", 420 } } } } } );

    BOOST_CHECK_EQUAL( count<SCH_JUNCTION>( rootScreen(), SCH_JUNCTION_T ), before + 1 );
}


BOOST_AUTO_TEST_CASE( BusPinsGetMemberNets )
{
    std::string a = newCap( 400, 400 );
    std::string b = newCap( 500, 450 );

    json r = call( "label_bus_pins", { { "bus", "TD[0..1]" }, { "pins", { a + ".1", b + ".1" } } } );

    BOOST_REQUIRE_EQUAL( r["labelled"].size(), 2u );
    BOOST_CHECK_EQUAL( r["labelled"][1]["net"], "TD1" );
    BOOST_CHECK( net( a, "1" ).find( "TD0" ) != std::string::npos );
    BOOST_CHECK( net( b, "1" ).find( "TD1" ) != std::string::npos );

    BOOST_CHECK_THROW( call( "label_bus_pins", { { "bus", "TD[0..2]" }, { "pins", { a + ".2" } } } ), TOOL_ERROR );
    BOOST_CHECK_THROW( call( "label_bus_pins", { { "bus", "TD" }, { "pins", { a + ".2" } } } ), TOOL_ERROR );
}


BOOST_AUTO_TEST_CASE( AddBusDrawsBusAndLabel )
{
    int buses = 0;
    int labels = count<SCH_LABEL>( rootScreen(), SCH_LABEL_T );

    json r = call( "add_bus", { { "points", { { { "x_mm", 400 }, { "y_mm", 400 } }, { { "x_mm", 440 }, { "y_mm", 400 } },
                                              { { "x_mm", 440 }, { "y_mm", 420 } } } },
                                { "name", "TD[0..7]" } } );

    for( SCH_ITEM* item : rootScreen()->Items().OfType( SCH_LINE_T ) )
        buses += static_cast<SCH_LINE*>( item )->IsBus();

    BOOST_CHECK_EQUAL( r["buses"].size(), 2u );
    BOOST_CHECK_EQUAL( buses, 2 );
    BOOST_CHECK_EQUAL( count<SCH_LABEL>( rootScreen(), SCH_LABEL_T ), labels + 1 );
    BOOST_CHECK_THROW( call( "add_bus", { { "points", { { { "x_mm", 1 }, { "y_mm", 1 } }, { { "x_mm", 9 }, { "y_mm", 1 } } } },
                                          { "name", "TD" } } ),
                       TOOL_ERROR );
}


BOOST_AUTO_TEST_CASE( SheetPinJoinsInsideAndOutside )
{
    call( "add_sheet", { { "name", "Block" }, { "file_name", "block" }, { "x_mm", 400 }, { "y_mm", 400 } } );

    std::string inner = newCap( 100, 100, "Block" );
    std::string outer = newCap( 380, 420 );

    json pin = call( "add_sheet_pin", { { "sheet", "Block" }, { "name", "SIG" }, { "shape", "input" },
                                        { "pin", inner + ".1" } } );

    BOOST_CHECK_EQUAL( call( "list_sheets" )["sheets"][1]["pins"].size(), 1u );
    BOOST_CHECK_NE( net( inner, "1" ), net( outer, "1" ) );

    // On the root, wire the outer cap's pin to the sheet pin
    json at = pin["sheet_pin_at"];
    json to = pinAt( outer, "1" );

    call( "add_wire", { { "points", { at, { { "x_mm", to["x_mm"] }, { "y_mm", at["y_mm"] } }, to } } } );

    BOOST_CHECK_EQUAL( net( inner, "1" ), net( outer, "1" ) );
    BOOST_CHECK_NE( net( inner, "1" ), net( inner, "2" ) );
}


BOOST_AUTO_TEST_CASE( ManualRejectRestores )
{
    std::string a = newCap( 400, 400 );
    std::string b = newCap( 500, 450 );

    call( "add_sheet", { { "name", "Kept" }, { "file_name", "kept" }, { "x_mm", 300 }, { "y_mm", 300 } } );

    int labels = count<SCH_LABEL>( rootScreen(), SCH_LABEL_T );
    int sheets = count<SCH_SHEET>( rootScreen(), SCH_SHEET_T );

    m_session.proposal = &m_proposal;

    call( "add_sheet", { { "name", "Gone" }, { "file_name", "gone" }, { "x_mm", 400 }, { "y_mm", 300 } } );
    call( "add_sheet_pin", { { "sheet", "Kept" }, { "name", "IN" }, { "shape", "input" }, { "x_mm", 50 },
                             { "y_mm", 50 } } );
    call( "connect_pins", { { "a", a + ".1" }, { "b", b + ".1" }, { "net", "PCBUDDY_R" } } );

    BOOST_CHECK_EQUAL( count<SCH_SHEET>( rootScreen(), SCH_SHEET_T ), sheets + 1 );
    BOOST_CHECK_EQUAL( count<SCH_LABEL>( rootScreen(), SCH_LABEL_T ), labels + 2 );
    BOOST_CHECK_EQUAL( net( a, "1" ), net( b, "1" ) );

    DIRECT_COMMIT undo( rootScreen() );
    m_proposal.RejectAll( undo );
    m_schematic->RefreshHierarchy();
    m_session.dirty = true;

    BOOST_CHECK_EQUAL( count<SCH_SHEET>( rootScreen(), SCH_SHEET_T ), sheets );
    BOOST_CHECK_EQUAL( count<SCH_LABEL>( rootScreen(), SCH_LABEL_T ), labels );
    BOOST_CHECK_NE( net( a, "1" ), net( b, "1" ) );

    json list = call( "list_sheets" )["sheets"];

    BOOST_REQUIRE_EQUAL( list.size(), 2u );
    BOOST_CHECK_EQUAL( list[1]["name"], "Kept" );
    BOOST_CHECK( list[1]["pins"].empty() );
}


BOOST_AUTO_TEST_CASE( AddLabelOnSubSheetPin )
{
    std::string inner = capInBlock();
    int         rootLabels = count<SCH_LABEL>( rootScreen(), SCH_LABEL_T );

    call( "add_label", { { "name", "PCBUDDY_SUB" }, { "ref", inner }, { "pin", "1" } } );

    BOOST_CHECK_EQUAL( count<SCH_LABEL>( blockScreen(), SCH_LABEL_T ), 1 );
    BOOST_CHECK_EQUAL( count<SCH_LABEL>( rootScreen(), SCH_LABEL_T ), rootLabels );
    BOOST_CHECK( net( inner, "1" ).find( "PCBUDDY_SUB" ) != std::string::npos );
}


BOOST_AUTO_TEST_CASE( ConnectOnSubSheetPins )
{
    std::string a = capInBlock();
    std::string b = newCap( 120, 100, "Block" );
    std::string outer = newCap( 500, 450 );

    json r = call( "connect", { { "from", { { "ref", a }, { "pin", "2" } } },
                                { "to", { { "ref", b }, { "pin", "2" } } } } );

    BOOST_CHECK_EQUAL( r["connected"], "wire" );
    BOOST_CHECK_GT( count<SCH_LINE>( blockScreen(), SCH_LINE_T ), 0 );
    BOOST_CHECK( !net( a, "2" ).empty() );
    BOOST_CHECK_EQUAL( net( a, "2" ), net( b, "2" ) );

    r = call( "connect", { { "from", { { "ref", a }, { "pin", "1" } } },
                           { "to", { { "net", "PCBUDDY_C" } } } } );

    BOOST_CHECK_EQUAL( r["connected"], "net" );
    BOOST_CHECK_EQUAL( count<SCH_LABEL>( blockScreen(), SCH_LABEL_T ), 1 );
    BOOST_CHECK( net( a, "1" ).find( "PCBUDDY_C" ) != std::string::npos );

    // A wire cannot cross sheets
    BOOST_CHECK_THROW( call( "connect", { { "from", { { "ref", a }, { "pin", "1" } } },
                                          { "to", { { "ref", outer }, { "pin", "1" } } } } ),
                       TOOL_ERROR );
}


BOOST_AUTO_TEST_CASE( NoConnectOnSubSheetPin )
{
    std::string inner = capInBlock();
    int         rootFlags = count<SCH_NO_CONNECT>( rootScreen(), SCH_NO_CONNECT_T );

    call( "add_no_connect", { { "ref", inner }, { "pin", "1" } } );

    BOOST_CHECK_EQUAL( count<SCH_NO_CONNECT>( blockScreen(), SCH_NO_CONNECT_T ), 1 );
    BOOST_CHECK_EQUAL( count<SCH_NO_CONNECT>( rootScreen(), SCH_NO_CONNECT_T ), rootFlags );
}


BOOST_AUTO_TEST_CASE( PowerSymbolOnSubSheetPin )
{
    std::string inner = capInBlock();
    int         rootSymbols = count<SCH_SYMBOL>( rootScreen(), SCH_SYMBOL_T );

    json r = call( "add_power_symbol", { { "name", "GND" }, { "ref", inner }, { "pin", "2" } } );

    BOOST_REQUIRE_EQUAL( r["kind"].get<std::string>(), "power_symbol" );
    BOOST_CHECK_EQUAL( count<SCH_SYMBOL>( blockScreen(), SCH_SYMBOL_T ), 2 );
    BOOST_CHECK_EQUAL( count<SCH_SYMBOL>( rootScreen(), SCH_SYMBOL_T ), rootSymbols );
    BOOST_CHECK( net( inner, "2" ).find( "GND" ) != std::string::npos );

    // At a position, on the sheet named
    call( "add_power_symbol", { { "name", "GND" }, { "x_mm", 50 }, { "y_mm", 50 }, { "sheet", "Block" } } );

    BOOST_CHECK_EQUAL( count<SCH_SYMBOL>( blockScreen(), SCH_SYMBOL_T ), 3 );
    BOOST_CHECK_EQUAL( count<SCH_SYMBOL>( rootScreen(), SCH_SYMBOL_T ), rootSymbols );
}


BOOST_AUTO_TEST_SUITE_END()
