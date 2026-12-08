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
#include <sch_label.h>
#include <sch_reference_list.h>
#include <sch_no_connect.h>
#include <sch_line.h>
#include <sch_pin.h>
#include <sch_screen.h>
#include <sch_symbol.h>
#include <schematic.h>
#include <wx/filename.h>

#include <pcbuddy/agent/tool_registry.h>
#include <pcbuddy/core/proposal.h>
#include <pcbuddy/sch/sch_edit_tools.h>
#include <pcbuddy/sch/sch_structure_tools.h>
#include <pcbuddy/sch/sch_tools.h>
#include <pcbuddy/sch/sch_view_tools.h>
#include <pcbuddy/sch/sch_sim_tools.h>

#include <wx/base64.h>

#include "test_data_dir.h"

using json = nlohmann::json;


namespace
{

/// A commit that applies at once: enough for a proposal to put items back on one screen.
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


struct SCH_EDIT_FIXTURE : public KI_TEST::SCHEMATIC_TEST_FIXTURE
{
    SCH_EDIT_FIXTURE() :
            m_proposal( { [this]( const KIID& aId ) -> EDA_ITEM*
                          { return m_schematic->ResolveItem( aId, nullptr, true ); },
                          []( EDA_ITEM* aLive, EDA_ITEM* aImage )
                          { static_cast<SCH_ITEM*>( aLive )->SwapItemData( static_cast<SCH_ITEM*>( aImage ) ); } } )
    {
        LoadSchematic( wxFileName( PCBUDDY_TEST::EarPetalDir() + wxS( "/AkiraEarPetal.kicad_sch" ) ) );
        m_session.schematic = m_schematic.get();
        RegisterSchTools( m_tools, m_session );
        RegisterSchEditTools( m_tools, m_session );
        RegisterSchStructureTools( m_tools, m_session );
        RegisterSchViewTools( m_tools, m_session );
        RegisterSchSimTools( m_tools, m_session );
    }

    json call( const std::string& aName, const json& aArgs = json::object() )
    {
        const PCBUDDY_TOOL* tool = m_tools.Find( aName );
        BOOST_REQUIRE_MESSAGE( tool, aName );
        return tool->run( aArgs );
    }

    json symbol( const std::string& aRef ) { return call( "get_symbol", { { "ref", aRef } } ); }

    int symbolCount() { return call( "get_schematic_summary" )["symbols"].get<int>(); }

    SCH_SYMBOL* live( const wxString& aRef )
    {
        SCH_REFERENCE_LIST refs;
        m_schematic->Hierarchy().GetSymbols( refs, SYMBOL_FILTER_ALL );

        for( size_t i = 0; i < refs.GetCount(); ++i )
        {
            if( refs[i].GetSymbol()->GetRef( &refs[i].GetSheetPath(), false ) == aRef )
                return refs[i].GetSymbol();
        }

        return nullptr;
    }

    size_t wireCount()
    {
        size_t n = 0;

        for( SCH_ITEM* item : rootScreen()->Items().OfType( SCH_LINE_T ) )
            n += static_cast<SCH_LINE*>( item )->IsWire();

        return n;
    }

    int noConnects()
    {
        int n = 0;

        for( SCH_ITEM* item : rootScreen()->Items().OfType( SCH_NO_CONNECT_T ) )
        {
            (void) item;
            ++n;
        }

        return n;
    }

    SCH_SCREEN* rootScreen() { return m_schematic->Hierarchy().at( 0 ).LastScreen(); }

    /// Put the user in front of the agent's Manual-mode changes and reject them all.
    void rejectAll( SCH_SCREEN* aScreen )
    {
        DIRECT_COMMIT undo( aScreen );
        m_proposal.RejectAll( undo );
    }

    /// A capacitor placed on the root sheet, the way the agent would.
    std::string newCap( double aX, double aY )
    {
        return call( "add_symbol", { { "lib_id", "Device:C" }, { "x_mm", aX }, { "y_mm", aY } } )["ref"];
    }

    SCH_EDIT_SESSION m_session;
    TOOL_REGISTRY    m_tools;
    PROPOSAL         m_proposal;
};

} // namespace


BOOST_FIXTURE_TEST_SUITE( SchEditTools, SCH_EDIT_FIXTURE )


BOOST_AUTO_TEST_CASE( SimulateSchematicRcLowPass )
{
    SCH_REFERENCE_LIST refs;
    m_schematic->Hierarchy().GetSymbols( refs, SYMBOL_FILTER_ALL );

    for( size_t i = 0; i < refs.GetCount(); ++i )
        refs[i].GetSymbol()->SetExcludedFromSim( true );

    // Clear of the fixture's wiring: a pin landing on it would be taken as meant to connect
    std::string src = newCap( 600, 600 );
    std::string res = call( "add_symbol", { { "lib_id", "Device:R" }, { "x_mm", 620 }, { "y_mm", 600 } } )["ref"];
    std::string cap = newCap( 640, 600 );

    auto field = [&]( const std::string& aRef, const char* aName, const char* aValue )
    {
        call( "set_symbol_field", { { "ref", aRef }, { "field", aName }, { "value", aValue } } );
    };

    auto net = [&]( const char* aName, const std::string& aRef, const char* aPin, bool aGlobal = false )
    {
        call( "add_label", { { "name", aName }, { "ref", aRef }, { "pin", aPin }, { "global", aGlobal } } );
    };

    field( src, "Sim.Device", "V" );
    field( src, "Sim.Type", "SIN" );
    field( src, "Sim.Params", "dc=2 ampl=1 f=1k ac=1" );
    field( src, "Sim.Pins", "1=+ 2=-" );
    field( res, "Value", "1k" );
    field( cap, "Value", "159.155n" ); // 1 kHz corner with 1k

    net( "SIM_IN", src, "1" );
    net( "SIM_IN", res, "1" );
    net( "SIM_OUT", res, "2" );
    net( "SIM_OUT", cap, "1" );
    net( "GND", src, "2", true );
    net( "GND", cap, "2", true );

    json op = call( "simulate_schematic", { { "command", ".op" }, { "signals", { "SIM_OUT" } } } );
    BOOST_REQUIRE_EQUAL( op["signals"].size(), 1u );
    BOOST_CHECK_CLOSE( op["signals"][0]["value"].get<double>(), 2.0, 0.1 );

    json ac = call( "simulate_schematic",
                    { { "command", ".ac lin 1 1000 1000" }, { "signals", { "V(/SIM_OUT)" } } } );
    BOOST_CHECK_CLOSE( ac["signals"][0]["gain_db"][0].get<double>(), -3.0103, 0.5 );
    BOOST_CHECK_CLOSE( ac["signals"][0]["phase_deg"][0].get<double>(), -45.0, 0.5 );

    json tran = call( "simulate_schematic", { { "command", ".tran 10u 5m" } } );
    BOOST_CHECK_EQUAL( tran["x"].size(), 21u );
    BOOST_CHECK_EQUAL( tran["signals"].size(), 2u );

    BOOST_CHECK_THROW( call( "simulate_schematic", { { "command", ".control" } } ), TOOL_ERROR );
    field( src, "Sim.Device", "D" ); // a diode with source parameters cannot run
    field( src, "Sim.Type", "nonsense" );
    BOOST_CHECK_THROW( call( "simulate_schematic", { { "command", ".op" } } ), TOOL_ERROR );
}


BOOST_AUTO_TEST_CASE( DeleteSymbolRemovesIt )
{
    std::string ref = newCap( 100, 100 );
    int         before = symbolCount();

    call( "delete_symbol", { { "ref", ref } } );

    BOOST_CHECK_EQUAL( symbolCount(), before - 1 );
    BOOST_CHECK_THROW( symbol( ref ), TOOL_ERROR );
}


BOOST_AUTO_TEST_CASE( DeleteSymbolManualRejectRestores )
{
    std::string ref = newCap( 100, 100 );
    int         before = symbolCount();

    m_session.proposal = &m_proposal;
    call( "delete_symbol", { { "ref", ref } } );
    BOOST_REQUIRE_EQUAL( m_proposal.Changes().size(), 1u );
    BOOST_CHECK_EQUAL( symbolCount(), before - 1 );

    rejectAll( rootScreen() );

    BOOST_CHECK_EQUAL( symbolCount(), before );
    BOOST_CHECK_NO_THROW( symbol( ref ) );
}


BOOST_AUTO_TEST_CASE( DeleteSymbolUnknownErrors )
{
    BOOST_CHECK_THROW( call( "delete_symbol", { { "ref", "ZZ99" } } ), TOOL_ERROR );
}


BOOST_AUTO_TEST_CASE( MoveSymbolChangesPositionAndOrientation )
{
    std::string ref = newCap( 100, 100 );

    call( "move_symbol", { { "ref", ref }, { "x_mm", 304.8 }, { "y_mm", 279.4 }, { "rotation_deg", 90 }, { "mirror", "x" } } );

    SCH_SYMBOL* s = live( wxString::FromUTF8( ref ) );

    BOOST_CHECK_EQUAL( s->GetPosition(), VECTOR2I( schIUScale.mmToIU( 304.8 ), schIUScale.mmToIU( 279.4 ) ) );
    BOOST_CHECK_EQUAL( s->GetOrientation(), SYM_ORIENT_90 | SYM_MIRROR_X );

    // Rotation alone keeps the mirror
    call( "move_symbol", { { "ref", ref }, { "rotation_deg", 180 } } );

    SCH_SYMBOL expected( *s );
    expected.SetOrientation( SYM_ORIENT_180 | SYM_MIRROR_X );
    BOOST_CHECK( s->GetTransform() == expected.GetTransform() );
}


BOOST_AUTO_TEST_CASE( MoveSymbolManualRejectRestores )
{
    std::string ref = newCap( 100, 100 );
    SCH_SYMBOL* s = live( wxString::FromUTF8( ref ) );
    VECTOR2I    at = s->GetPosition();
    int         orientation = s->GetOrientation();

    m_session.proposal = &m_proposal;
    call( "move_symbol", { { "ref", ref }, { "x_mm", 20 }, { "y_mm", 20 }, { "rotation_deg", 270 } } );
    BOOST_CHECK( s->GetPosition() != at );

    rejectAll( rootScreen() );

    BOOST_CHECK_EQUAL( s->GetPosition(), at );
    BOOST_CHECK_EQUAL( s->GetOrientation(), orientation );
}


BOOST_AUTO_TEST_CASE( MoveSymbolBadArgumentsChangeNothing )
{
    std::string ref = newCap( 100, 100 );
    VECTOR2I    at = live( wxString::FromUTF8( ref ) )->GetPosition();

    BOOST_CHECK_THROW( call( "move_symbol", { { "ref", ref }, { "x_mm", 20 } } ), TOOL_ERROR );
    BOOST_CHECK_THROW( call( "move_symbol", { { "ref", ref } } ), TOOL_ERROR );
    BOOST_CHECK_THROW( call( "move_symbol", { { "ref", ref }, { "x_mm", 20 }, { "y_mm", 20 }, { "rotation_deg", 45 } } ),
                       TOOL_ERROR );
    BOOST_CHECK_THROW( call( "move_symbol", { { "ref", ref }, { "x_mm", 20 }, { "y_mm", 20 }, { "mirror", "z" } } ),
                       TOOL_ERROR );
    BOOST_CHECK_EQUAL( live( wxString::FromUTF8( ref ) )->GetPosition(), at );
}


BOOST_AUTO_TEST_CASE( SetFieldChangesValueAndFootprint )
{
    std::string ref = newCap( 100, 100 );

    call( "set_symbol_field", { { "ref", ref }, { "field", "Value" }, { "value", "4.7uF" } } );
    call( "set_symbol_field", { { "ref", ref }, { "field", "footprint" }, { "value", "Capacitor_SMD:C_0603_1608Metric" } } );

    BOOST_CHECK_EQUAL( symbol( ref )["value"].get<std::string>(), "4.7uF" );
    BOOST_CHECK_EQUAL( symbol( ref )["footprint"].get<std::string>(), "Capacitor_SMD:C_0603_1608Metric" );
}


BOOST_AUTO_TEST_CASE( SetFieldCreatesCustomField )
{
    std::string ref = newCap( 100, 100 );

    json r = call( "set_symbol_field", { { "ref", ref }, { "field", "MPN" }, { "value", "GRM155" } } );
    BOOST_CHECK( r["created"].get<bool>() );

    SCH_SYMBOL* s = live( wxString::FromUTF8( ref ) );
    BOOST_REQUIRE( s->GetField( wxS( "MPN" ) ) );
    BOOST_CHECK_EQUAL( s->GetField( wxS( "MPN" ) )->GetText(), wxS( "GRM155" ) );

    r = call( "set_symbol_field", { { "ref", ref }, { "field", "MPN" }, { "value", "GRM188" } } );
    BOOST_CHECK( !r["created"].get<bool>() );
    BOOST_CHECK_EQUAL( s->GetField( wxS( "MPN" ) )->GetText(), wxS( "GRM188" ) );
}


BOOST_AUTO_TEST_CASE( SetFieldManualRejectRestores )
{
    std::string ref = newCap( 100, 100 );
    SCH_SYMBOL* s = live( wxString::FromUTF8( ref ) );
    size_t      fields = s->GetFields().size();

    m_session.proposal = &m_proposal;
    call( "set_symbol_field", { { "ref", ref }, { "field", "Value" }, { "value", "9pF" } } );
    call( "set_symbol_field", { { "ref", ref }, { "field", "MPN" }, { "value", "X" } } );
    BOOST_CHECK_EQUAL( m_proposal.Changes().size(), 1u );

    rejectAll( rootScreen() );

    BOOST_CHECK_NE( symbol( ref )["value"].get<std::string>(), "9pF" );
    BOOST_CHECK( !s->GetField( wxS( "MPN" ) ) );
    BOOST_CHECK_EQUAL( s->GetFields().size(), fields );
}


BOOST_AUTO_TEST_CASE( SetFieldBadArgumentsError )
{
    std::string ref = newCap( 100, 100 );

    BOOST_CHECK_THROW( call( "set_symbol_field", { { "ref", ref }, { "field", "Reference" }, { "value", "R9" } } ),
                       TOOL_ERROR );
    BOOST_CHECK_THROW( call( "set_symbol_field", { { "ref", ref }, { "field", "  " }, { "value", "x" } } ), TOOL_ERROR );
    BOOST_CHECK_THROW( call( "set_symbol_field", { { "ref", "ZZ99" }, { "field", "MPN" }, { "value", "x" } } ),
                       TOOL_ERROR );
    BOOST_CHECK_THROW( call( "set_symbol_field", { { "ref", ref }, { "field", "MPN" } } ), TOOL_ERROR );
}


BOOST_AUTO_TEST_CASE( SetFlagsSetsAndKeeps )
{
    std::string ref = newCap( 100, 100 );
    SCH_SYMBOL* s = live( wxString::FromUTF8( ref ) );

    json r = call( "set_symbol_flags", { { "ref", ref }, { "dnp", true }, { "in_bom", false } } );

    BOOST_CHECK( s->GetDNP() );
    BOOST_CHECK( s->GetExcludedFromBOM() );
    BOOST_CHECK( r["dnp"].get<bool>() && r["exclude_from_bom"].get<bool>() );

    call( "set_symbol_flags", { { "ref", ref }, { "exclude_from_board", true } } );

    BOOST_CHECK( s->GetDNP() );
    BOOST_CHECK( s->GetExcludedFromBoard() );

    call( "set_symbol_flags", { { "ref", ref }, { "exclude_from_bom", false } } );
    BOOST_CHECK( !s->GetExcludedFromBOM() );
}


BOOST_AUTO_TEST_CASE( SetFlagsManualRejectRestores )
{
    std::string ref = newCap( 100, 100 );
    SCH_SYMBOL* s = live( wxString::FromUTF8( ref ) );

    m_session.proposal = &m_proposal;
    call( "set_symbol_flags", { { "ref", ref }, { "dnp", true }, { "exclude_from_board", true } } );
    BOOST_CHECK( s->GetDNP() );

    rejectAll( rootScreen() );

    BOOST_CHECK( !s->GetDNP() );
    BOOST_CHECK( !s->GetExcludedFromBoard() );
}


BOOST_AUTO_TEST_CASE( SetFlagsBadArgumentsError )
{
    std::string ref = newCap( 100, 100 );

    BOOST_CHECK_THROW( call( "set_symbol_flags", { { "ref", ref } } ), TOOL_ERROR );
    BOOST_CHECK_THROW( call( "set_symbol_flags", { { "ref", ref }, { "in_bom", true }, { "exclude_from_bom", true } } ),
                       TOOL_ERROR );
    BOOST_CHECK( !live( wxString::FromUTF8( ref ) )->GetDNP() );
}


BOOST_AUTO_TEST_CASE( CopySchematicBlockRenumbersAndRenames )
{
    std::string cap = newCap( 300, 300 );
    SCH_SYMBOL* symbol = live( wxString::FromUTF8( cap ) );
    SCH_SHEET_PATH root = m_schematic->Hierarchy().at( 0 );
    VECTOR2I       pin = symbol->GetPins( &root ).front()->GetPosition();
    rootScreen()->Append( new SCH_LABEL( pin, wxS( "M1_OUT" ) ) );

    int  before = symbolCount();
    auto mm = []( int aIU ) { return schIUScale.IUTomm( aIU ); };
    json area = { { "x1_mm", mm( symbol->GetPosition().x ) - 5 }, { "y1_mm", mm( symbol->GetPosition().y ) - 5 },
                  { "x2_mm", mm( symbol->GetPosition().x ) + 5 }, { "y2_mm", mm( symbol->GetPosition().y ) + 5 } };

    json r = call( "copy_schematic_block",
                   { { "area", area },
                     { "copies", { { { "dx_mm", 50.8 }, { "dy_mm", 0 }, { "rename", { { "M1_", "M2_" } } } } } } } );

    std::string copy = r["copies"][0]["refs"][cap];

    BOOST_CHECK_NE( copy, cap );
    BOOST_CHECK_EQUAL( symbolCount(), before + 1 );
    BOOST_REQUIRE( live( wxString::FromUTF8( copy ) ) );
    BOOST_CHECK( r["copies"][0]["labels_left_on_the_same_net"].empty() );

    // Onto the original: refused, nothing added
    BOOST_CHECK_THROW( call( "copy_schematic_block",
                             { { "area", area }, { "copies", { { { "dx_mm", 0 }, { "dy_mm", 0 } } } } } ),
                       TOOL_ERROR );
    BOOST_CHECK_EQUAL( symbolCount(), before + 1 );
}


BOOST_AUTO_TEST_CASE( AnnotateNumbersUnannotatedInReadingOrder )
{
    std::string a = newCap( 300, 320 );
    std::string b = newCap( 300, 300 );
    std::string c = newCap( 350, 300 );
    SCH_SHEET_PATH sheet = m_schematic->Hierarchy().at( 0 );

    for( const std::string& ref : { a, b, c } )
        live( wxString::FromUTF8( ref ) )->SetRef( &sheet, wxS( "C?" ) );

    int highest = 0;
    SCH_REFERENCE_LIST refs;
    m_schematic->Hierarchy().GetSymbols( refs, SYMBOL_FILTER_ALL );

    for( size_t i = 0; i < refs.GetCount(); ++i )
    {
        wxString name = refs[i].GetSymbol()->GetRef( &refs[i].GetSheetPath(), false );
        long     n = 0;

        if( name.StartsWith( wxS( "C" ) ) && name.Mid( 1 ).ToLong( &n ) )
            highest = std::max( highest, static_cast<int>( n ) );
    }

    json r = call( "annotate" );

    BOOST_REQUIRE_EQUAL( r["annotated"].size(), 3u );

    // Top to bottom, then left to right: (300,300), (350,300), (300,320)
    std::vector<std::string> order;

    for( const auto& e : r["annotated"] )
        order.push_back( e["ref"] );

    BOOST_CHECK_EQUAL( order[0], "C" + std::to_string( highest + 1 ) );
    BOOST_CHECK_EQUAL( order[1], "C" + std::to_string( highest + 2 ) );
    BOOST_CHECK_EQUAL( order[2], "C" + std::to_string( highest + 3 ) );
    BOOST_CHECK( live( wxString::FromUTF8( order[0] ) )->GetPosition().x
                 < live( wxString::FromUTF8( order[1] ) )->GetPosition().x );
    BOOST_CHECK( live( wxString::FromUTF8( order[2] ) )->GetPosition().y
                 > live( wxString::FromUTF8( order[0] ) )->GetPosition().y );

    BOOST_CHECK( call( "annotate" )["annotated"].empty() );
}


BOOST_AUTO_TEST_CASE( AnnotateManualRejectRestores )
{
    std::string    a = newCap( 100, 100 );
    SCH_SHEET_PATH sheet = m_schematic->Hierarchy().at( 0 );
    SCH_SYMBOL*    s = live( wxString::FromUTF8( a ) );

    s->SetRef( &sheet, wxS( "C?" ) );
    m_session.proposal = &m_proposal;
    call( "annotate" );
    BOOST_CHECK( !s->GetRef( &sheet, false ).EndsWith( wxS( "?" ) ) );

    rejectAll( rootScreen() );

    BOOST_CHECK_EQUAL( s->GetRef( &sheet, false ), wxS( "C?" ) );
}


BOOST_AUTO_TEST_CASE( LabelsListEditAndDelete )
{
    json before = call( "list_labels" );

    call( "add_label", { { "name", "TESTNET" }, { "ref", newCap( 100, 100 ) }, { "pin", "1" } } );

    json labels = call( "list_labels", { { "filter", "testnet" } } )["labels"];
    BOOST_REQUIRE_EQUAL( labels.size(), 1u );
    BOOST_CHECK_EQUAL( labels[0]["kind"].get<std::string>(), "local" );
    BOOST_CHECK_EQUAL( call( "list_labels" )["labels"].size(), before["labels"].size() + 1 );

    std::string id = labels[0]["id"];

    json moved = call( "edit_label", { { "id", id }, { "text", "RENAMED" }, { "x_mm", 25.4 }, { "y_mm", 50.8 } } );
    BOOST_CHECK_EQUAL( moved["text"].get<std::string>(), "RENAMED" );
    BOOST_CHECK_CLOSE( moved["x_mm"].get<double>(), 25.4, 1e-6 );
    BOOST_CHECK( call( "list_labels", { { "filter", "TESTNET" } } )["labels"].empty() );

    call( "delete_label", { { "id", id } } );
    BOOST_CHECK( call( "list_labels", { { "filter", "RENAMED" } } )["labels"].empty() );
}


BOOST_AUTO_TEST_CASE( LabelEditManualRejectRestores )
{
    call( "add_label", { { "name", "KEEPME" }, { "ref", newCap( 100, 100 ) }, { "pin", "1" } } );

    json        label = call( "list_labels", { { "filter", "KEEPME" } } )["labels"][0];
    std::string id = label["id"];

    m_session.proposal = &m_proposal;
    call( "edit_label", { { "id", id }, { "text", "OTHER" }, { "x_mm", 0 }, { "y_mm", 0 } } );
    rejectAll( rootScreen() );

    json restored = call( "list_labels", { { "filter", "KEEPME" } } )["labels"];
    BOOST_REQUIRE_EQUAL( restored.size(), 1u );
    BOOST_CHECK_EQUAL( restored[0]["x_mm"], label["x_mm"] );

    m_session.proposal = &m_proposal;
    call( "delete_label", { { "id", id } } );
    BOOST_CHECK( call( "list_labels", { { "filter", "KEEPME" } } )["labels"].empty() );
    rejectAll( rootScreen() );
    BOOST_CHECK_EQUAL( call( "list_labels", { { "filter", "KEEPME" } } )["labels"].size(), 1u );
}


BOOST_AUTO_TEST_CASE( LabelBadArgumentsError )
{
    BOOST_CHECK_THROW( call( "edit_label", { { "id", "nope" }, { "text", "x" } } ), TOOL_ERROR );
    BOOST_CHECK_THROW( call( "delete_label", { { "id", "nope" } } ), TOOL_ERROR );

    call( "add_label", { { "name", "N1" }, { "ref", newCap( 100, 100 ) }, { "pin", "1" } } );
    std::string id = call( "list_labels", { { "filter", "N1" } } )["labels"][0]["id"];

    BOOST_CHECK_THROW( call( "edit_label", { { "id", id } } ), TOOL_ERROR );
    BOOST_CHECK_THROW( call( "edit_label", { { "id", id }, { "x_mm", 5 } } ), TOOL_ERROR );
    BOOST_CHECK_THROW( call( "edit_label", { { "id", id }, { "text", "" } } ), TOOL_ERROR );
    BOOST_CHECK_EQUAL( call( "list_labels", { { "filter", "N1" } } )["labels"].size(), 1u );
}


BOOST_AUTO_TEST_CASE( RenameNetRenamesEveryLabel )
{
    std::string a = newCap( 100, 100 ), b = newCap( 130, 100 );

    call( "add_label", { { "name", "OLDSIG" }, { "ref", a }, { "pin", "1" } } );
    call( "add_label", { { "name", "OLDSIG" }, { "ref", b }, { "pin", "1" } } );
    call( "add_label", { { "name", "TAKEN" }, { "ref", a }, { "pin", "2" } } );

    BOOST_CHECK_THROW( call( "rename_net", { { "net", "OLDSIG" }, { "name", "TAKEN" } } ), TOOL_ERROR );
    BOOST_CHECK_THROW( call( "rename_net", { { "net", "NOSUCH" }, { "name", "X" } } ), TOOL_ERROR );
    BOOST_CHECK_THROW( call( "rename_net", { { "net", "OLDSIG" }, { "name", "" } } ), TOOL_ERROR );

    json r = call( "rename_net", { { "net", "OLDSIG" }, { "name", "NEWSIG" } } );

    BOOST_CHECK_EQUAL( r["net"].get<std::string>(), "/NEWSIG" );
    BOOST_CHECK_EQUAL( symbol( a )["pins"][0]["net"].get<std::string>(), "/NEWSIG" );
    BOOST_CHECK_EQUAL( symbol( b )["pins"][0]["net"].get<std::string>(), "/NEWSIG" );
    BOOST_CHECK( call( "list_labels", { { "filter", "OLDSIG" } } )["labels"].empty() );
}


BOOST_AUTO_TEST_CASE( RenameNetLabelsAnUnnamedNet )
{
    std::string a = newCap( 100, 100 ), b = newCap( 130, 100 );

    call( "connect", { { "from", { { "ref", a }, { "pin", "1" } } }, { "to", { { "ref", b }, { "pin", "1" } } } } );

    std::string old = symbol( a )["pins"][0]["net"];
    call( "rename_net", { { "net", old }, { "name", "NAMED" } } );

    BOOST_CHECK_EQUAL( symbol( b )["pins"][0]["net"].get<std::string>(), "/NAMED" );
}


BOOST_AUTO_TEST_CASE( DeleteSheetPinSheetNoConnectAndBus )
{
    size_t sheets = call( "list_sheets" )["sheets"].size();

    call( "add_sheet", { { "name", "TMPDEL" }, { "file_name", "tmp_delete_me" }, { "x_mm", 330 }, { "y_mm", 30 } } );
    wxString file = wxFileName( m_schematic->Hierarchy().back().LastScreen()->GetFileName() ).GetFullPath();

    call( "add_sheet_pin", { { "sheet", "TMPDEL" }, { "name", "SIG" }, { "x_mm", 50.8 }, { "y_mm", 50.8 } } );
    json r = call( "delete_sheet_pin", { { "sheet", "TMPDEL" }, { "name", "SIG" } } );
    BOOST_CHECK_EQUAL( r["labels_deleted"], 1 );
    BOOST_CHECK_THROW( call( "delete_sheet_pin", { { "sheet", "TMPDEL" }, { "name", "SIG" } } ), TOOL_ERROR );

    call( "delete_sheet", { { "sheet", "TMPDEL" } } );
    BOOST_CHECK_EQUAL( call( "list_sheets" )["sheets"].size(), sheets );
    wxRemoveFile( file );

    SCH_SYMBOL* r1 = live( wxS( "R1" ) );
    BOOST_REQUIRE( r1 );
    int flags = noConnects();
    call( "add_no_connect", { { "ref", "R1" }, { "pin", "1" } } );
    call( "delete_no_connect", { { "ref", "R1" }, { "pin", "1" } } );
    BOOST_CHECK_EQUAL( noConnects(), flags );

    json bus = call( "add_bus", { { "points", { { { "x_mm", 330 }, { "y_mm", 150 } },
                                                { { "x_mm", 350 }, { "y_mm", 150 } } } } } );
    call( "delete_wire", { { "id", bus["buses"][0] } } );
    BOOST_CHECK_THROW( call( "delete_wire", { { "id", bus["buses"][0] } } ), TOOL_ERROR );
}


BOOST_AUTO_TEST_CASE( ViewSchematicReturnsPicture )
{
    json r = call( "view_schematic", { { "width_px", 800 } } );

    BOOST_REQUIRE( r.contains( "_image" ) );
    BOOST_CHECK_EQUAL( r["width_px"], 800 );

    wxMemoryBuffer png = wxBase64Decode( wxString::FromUTF8( r["_image"]["data"].get<std::string>() ) );
    BOOST_REQUIRE_GT( png.GetDataLen(), 8u );
    BOOST_CHECK( std::string( static_cast<char*>( png.GetData() ) + 1, 3 ) == "PNG" );

    json zoom = call( "view_schematic",
                      { { "region", { { "x_mm", 50 }, { "y_mm", 50 }, { "width_mm", 40 }, { "height_mm", 20 } } } } );
    BOOST_CHECK_EQUAL( zoom["height_px"].get<int>(), zoom["width_px"].get<int>() / 2 );

    BOOST_CHECK_THROW( call( "view_schematic", { { "width_px", 5000 } } ), TOOL_ERROR );
    BOOST_CHECK_THROW( call( "view_schematic", { { "sheet", "nope" } } ), TOOL_ERROR );
}


BOOST_AUTO_TEST_CASE( RenameNetRefusesPowerAndManualRejectRestores )
{
    std::string a = newCap( 100, 100 );

    call( "add_power_symbol", { { "name", "GND" }, { "ref", a }, { "pin", "2" } } );
    BOOST_CHECK_THROW( call( "rename_net", { { "net", "GND" }, { "name", "AGND" } } ), TOOL_ERROR );

    call( "add_label", { { "name", "KEEPNET" }, { "ref", a }, { "pin", "1" } } );

    m_session.proposal = &m_proposal;
    call( "rename_net", { { "net", "KEEPNET" }, { "name", "OTHERNET" } } );
    rejectAll( rootScreen() );

    BOOST_CHECK_EQUAL( call( "list_labels", { { "filter", "KEEPNET" } } )["labels"].size(), 1u );
}


BOOST_AUTO_TEST_CASE( PowerSymbolFallsBackToGlobalLabel )
{
    std::string ref = newCap( 100, 100 );
    int         symbols = symbolCount();

    json r = call( "add_power_symbol", { { "name", "NOSUCH_RAIL" }, { "ref", ref }, { "pin", "1" } } );

    BOOST_CHECK_EQUAL( r["kind"].get<std::string>(), "global_label" );
    BOOST_CHECK_EQUAL( symbolCount(), symbols );
    BOOST_CHECK_EQUAL( symbol( ref )["pins"][0]["net"].get<std::string>(), "NOSUCH_RAIL" );
}


BOOST_AUTO_TEST_CASE( PowerSymbolPlacesLibrarySymbolOnPin )
{
    std::string ref = newCap( 100, 100 );

    // power:GND is cached in the schematic when the design uses it
    json r = call( "add_power_symbol", { { "name", "GND" }, { "ref", ref }, { "pin", "2" } } );

    if( r["kind"].get<std::string>() != "power_symbol" )
        BOOST_TEST_MESSAGE( "power:GND is not in this schematic's cache" );

    BOOST_REQUIRE_EQUAL( r["kind"].get<std::string>(), "power_symbol" );
    BOOST_CHECK( r["ref"].get<std::string>().starts_with( "#PWR" ) );
    BOOST_CHECK_EQUAL( symbol( ref )["pins"][1]["net"].get<std::string>(), "GND" );
}


BOOST_AUTO_TEST_CASE( PowerNameLabelBecomesPowerSymbol )
{
    std::string ref = newCap( 100, 100 );

    json r = call( "add_label", { { "name", "GND" }, { "ref", ref }, { "pin", "2" } } );

    BOOST_CHECK_EQUAL( r.value( "kind", "" ), "power_symbol" );
    BOOST_CHECK_EQUAL( symbol( ref )["pins"][1]["net"].get<std::string>(), "GND" );
}


BOOST_AUTO_TEST_CASE( PowerSymbolManualRejectRestores )
{
    std::string ref = newCap( 100, 100 );
    int         symbols = symbolCount();
    size_t      labels = call( "list_labels" )["labels"].size();

    m_session.proposal = &m_proposal;
    call( "add_power_symbol", { { "name", "GND" }, { "x_mm", 20 }, { "y_mm", 20 } } );
    call( "add_power_symbol", { { "name", "NOSUCH_RAIL" }, { "x_mm", 30 }, { "y_mm", 30 } } );
    BOOST_CHECK_EQUAL( m_proposal.Changes().size(), 2u );

    rejectAll( rootScreen() );

    BOOST_CHECK_EQUAL( symbolCount() + 0, symbols );
    BOOST_CHECK_EQUAL( call( "list_labels" )["labels"].size(), labels );
    (void) ref;
}


BOOST_AUTO_TEST_CASE( PowerSymbolBadArgumentsError )
{
    BOOST_CHECK_THROW( call( "add_power_symbol", { { "name", "GND" } } ), TOOL_ERROR );
    BOOST_CHECK_THROW( call( "add_power_symbol", { { "name", "" }, { "x_mm", 1 }, { "y_mm", 1 } } ), TOOL_ERROR );
    BOOST_CHECK_THROW( call( "add_power_symbol", { { "name", "GND" }, { "ref", "ZZ99" }, { "pin", "1" } } ), TOOL_ERROR );
}


BOOST_AUTO_TEST_CASE( NoConnectPlacedOnPin )
{
    std::string ref = newCap( 100, 100 );
    int         before = noConnects();

    json r = call( "add_no_connect", { { "ref", ref }, { "pin", "2" } } );

    BOOST_CHECK( !r["id"].get<std::string>().empty() );
    BOOST_CHECK_EQUAL( noConnects(), before + 1 );

    BOOST_CHECK_THROW( call( "add_no_connect", { { "ref", ref }, { "pin", "9" } } ), TOOL_ERROR );
    BOOST_CHECK_THROW( call( "add_no_connect", { { "ref", "ZZ99" }, { "pin", "1" } } ), TOOL_ERROR );
}


BOOST_AUTO_TEST_CASE( NoConnectManualRejectRestores )
{
    std::string ref = newCap( 100, 100 );
    int         before = noConnects();

    m_session.proposal = &m_proposal;
    call( "add_no_connect", { { "ref", ref }, { "pin", "2" } } );
    rejectAll( rootScreen() );

    BOOST_CHECK_EQUAL( noConnects(), before );
}


BOOST_AUTO_TEST_CASE( WiresListMoveAndDelete )
{
    std::string a = newCap( 100, 100 );
    std::string b = newCap( 120, 100 );

    call( "connect", { { "from", { { "ref", a }, { "pin", "1" } } }, { "to", { { "ref", b }, { "pin", "1" } } } } );

    json wires = call( "list_wires", { { "ref", a }, { "pin", "1" } } )["wires"];
    BOOST_REQUIRE( !wires.empty() );

    std::string id = wires[0]["id"];

    json moved = call( "move_wire", { { "id", id }, { "x1_mm", 0 }, { "y1_mm", 0 }, { "x2_mm", 25.4 }, { "y2_mm", 0 } } );
    BOOST_CHECK_CLOSE( moved["to"]["x_mm"].get<double>(), 25.4, 1e-6 );

    size_t all = wireCount();
    call( "delete_wire", { { "id", id } } );
    BOOST_CHECK_EQUAL( wireCount(), all - 1 );
}


BOOST_AUTO_TEST_CASE( WireManualRejectRestores )
{
    std::string a = newCap( 100, 100 );
    std::string b = newCap( 120, 100 );

    call( "connect", { { "from", { { "ref", a }, { "pin", "1" } } }, { "to", { { "ref", b }, { "pin", "1" } } } } );

    json        wire = call( "list_wires", { { "ref", a }, { "pin", "1" } } )["wires"][0];
    std::string id = wire["id"];
    size_t      all = wireCount();

    m_session.proposal = &m_proposal;
    call( "move_wire", { { "id", id }, { "x1_mm", 0 }, { "y1_mm", 0 }, { "x2_mm", 25.4 }, { "y2_mm", 0 } } );
    call( "delete_wire", { { "id", id } } );
    BOOST_CHECK_EQUAL( wireCount(), all - 1 );

    rejectAll( rootScreen() );

    BOOST_CHECK_EQUAL( wireCount(), all );

    bool found = false;

    json after = call( "list_wires", { { "ref", a }, { "pin", "1" } } )["wires"];

    for( const auto& w : after )
        found |= w["id"] == id && w["from"] == wire["from"] && w["to"] == wire["to"];

    BOOST_CHECK( found );
}


BOOST_AUTO_TEST_CASE( WireBadArgumentsError )
{
    BOOST_CHECK_THROW( call( "delete_wire", { { "id", "nope" } } ), TOOL_ERROR );
    BOOST_CHECK_THROW( call( "move_wire", { { "id", "nope" }, { "x1_mm", 0 }, { "y1_mm", 0 }, { "x2_mm", 1 }, { "y2_mm", 1 } } ),
                       TOOL_ERROR );

    std::string a = newCap( 100, 100 );
    std::string b = newCap( 120, 100 );
    call( "connect", { { "from", { { "ref", a }, { "pin", "1" } } }, { "to", { { "ref", b }, { "pin", "1" } } } } );

    json wire = call( "list_wires", { { "ref", a }, { "pin", "1" } } )["wires"][0];

    BOOST_CHECK_THROW( call( "move_wire", { { "id", wire["id"] }, { "x1_mm", 5 }, { "y1_mm", 5 }, { "x2_mm", 5 }, { "y2_mm", 5 } } ),
                       TOOL_ERROR );
    BOOST_CHECK( call( "list_wires", { { "ref", a }, { "pin", "1" } } )["wires"][0] == wire );

    // A label id is not a wire id
    call( "add_label", { { "name", "N2" }, { "ref", a }, { "pin", "2" } } );
    BOOST_CHECK_THROW( call( "delete_wire", { { "id", call( "list_labels", { { "filter", "N2" } } )["labels"][0]["id"] } } ),
                       TOOL_ERROR );
}


BOOST_AUTO_TEST_CASE( ReadToolsDoNotEditEditToolsDo )
{
    for( const char* name : { "list_labels", "list_wires" } )
        BOOST_CHECK( !m_tools.Find( name )->edits );

    for( const char* name : { "delete_symbol", "move_symbol", "set_symbol_field", "set_symbol_flags", "annotate",
                              "edit_label", "delete_label", "add_power_symbol", "add_no_connect", "move_wire",
                              "delete_wire" } )
        BOOST_CHECK( m_tools.Find( name )->edits );
}


/// check_layout says nothing about any of aRefs or their fields.
static bool layoutClean( json aLayout, const std::vector<std::string>& aRefs )
{
    aLayout.erase( "off_page" ); // these tests place off the page on purpose
    std::string text = aLayout.dump();

    for( const std::string& ref : aRefs )
    {
        if( text.find( "\"" + ref + "\"" ) != std::string::npos
            || text.find( "\"" + ref + " " ) != std::string::npos )
        {
            return false;
        }
    }

    return true;
}


BOOST_AUTO_TEST_CASE( PowerSymbolPointsItsOwnWay )
{
    // Off the page, clear of the design's own parts; pin 1 faces up, pin 2 down
    std::string facing = newCap( 300, 300 );
    std::string against = newCap( 330, 300 );
    std::vector<std::string> refs = { facing, against };

    // GND on the down pin and +3.3V on the up pin sit right on the pin; the other way round needs a stub
    for( auto [ref, name, number, stub] :
         { std::tuple( facing, "GND", "2", false ), std::tuple( facing, "+3.3V", "1", false ),
           std::tuple( against, "GND", "1", true ), std::tuple( against, "+3.3V", "2", true ) } )
    {
        SCH_SYMBOL* cap = live( wxString::FromUTF8( ref ) );
        json r = call( "add_power_symbol", { { "name", name }, { "ref", ref }, { "pin", number } } );
        BOOST_REQUIRE_EQUAL( r["kind"].get<std::string>(), "power_symbol" );
        BOOST_CHECK_EQUAL( r.contains( "wires" ), stub );
        refs.push_back( r["ref"] );

        SCH_SYMBOL* power = live( wxString::FromUTF8( r["ref"].get<std::string>() ) );
        int         body = power->GetBodyBoundingBox().Centre().y - power->GetPosition().y;

        if( std::string( name ) == "GND" )
            BOOST_CHECK_GT( body, 0 );
        else
            BOOST_CHECK_LT( body, 0 );

        BOOST_CHECK( !power->GetBodyBoundingBox().Intersects( cap->GetBodyBoundingBox() ) );
        BOOST_CHECK_EQUAL( symbol( ref )["pins"][std::stoi( number ) - 1]["net"].get<std::string>(), name );
    }

    BOOST_CHECK( layoutClean( call( "check_layout" ), refs ) );
}


BOOST_AUTO_TEST_CASE( PowerSymbolOnSidewaysPinGetsAStub )
{
    std::string ref = newCap( 320, 300 );
    call( "move_symbol", { { "ref", ref }, { "rotation_deg", 90 } } );

    SCH_SYMBOL* cap = live( wxString::FromUTF8( ref ) );
    SCH_PIN*    pin = nullptr;

    for( SCH_PIN* p : cap->GetPins( &m_schematic->Hierarchy().at( 0 ) ) )
    {
        if( p->GetNumber() == wxS( "1" ) )
            pin = p;
    }

    BOOST_REQUIRE( pin );
    BOOST_REQUIRE_EQUAL( PCBuddyPinOutward( *pin ).y, 0 );

    json r = call( "add_power_symbol", { { "name", "GND" }, { "ref", ref }, { "pin", "1" } } );
    BOOST_REQUIRE_EQUAL( r["kind"].get<std::string>(), "power_symbol" );
    BOOST_REQUIRE( r.contains( "wires" ) );

    // The stub runs straight out of the pin, on the grid, and the GND hangs down from its end
    SCH_SYMBOL* gnd = live( wxString::FromUTF8( r["ref"].get<std::string>() ) );
    VECTOR2I    end = gnd->GetPosition();
    int         grid = schIUScale.MilsToIU( 50 );

    BOOST_CHECK_EQUAL( end.y, pin->GetPosition().y );
    BOOST_CHECK_GT( ( end.x - pin->GetPosition().x ) * PCBuddyPinOutward( *pin ).x, 0 );
    BOOST_CHECK_EQUAL( end.x % grid, 0 );
    BOOST_CHECK_EQUAL( end.y % grid, 0 );
    BOOST_CHECK_GT( gnd->GetBodyBoundingBox().Centre().y, end.y );
    BOOST_CHECK( !gnd->GetBodyBoundingBox().Intersects( cap->GetBodyBoundingBox() ) );
    BOOST_CHECK_EQUAL( symbol( ref )["pins"][0]["net"].get<std::string>(), "GND" );
    BOOST_CHECK( layoutClean( call( "check_layout" ), { ref, r["ref"] } ) );
}


BOOST_AUTO_TEST_CASE( LabelTextRunsAwayFromThePin )
{
    std::string ref = newCap( 100, 100 );

    call( "add_label", { { "name", "TOPNET" }, { "ref", ref }, { "pin", "1" } } );
    call( "add_label", { { "name", "BOTNET" }, { "ref", ref }, { "pin", "2" } } );

    SCH_SYMBOL* cap = live( wxString::FromUTF8( ref ) );

    for( SCH_ITEM* item : rootScreen()->Items().OfType( SCH_LABEL_T ) )
    {
        SCH_LABEL* label = static_cast<SCH_LABEL*>( item );

        if( label->GetText() != wxS( "TOPNET" ) && label->GetText() != wxS( "BOTNET" ) )
            continue;

        // The text box lies on the far side of the anchor from the capacitor body
        VECTOR2I away = label->GetBoundingBox().Centre() - label->GetPosition();
        VECTOR2I toBody = cap->GetBodyBoundingBox().Centre() - label->GetPosition();

        BOOST_CHECK_LT( (long long) away.x * toBody.x + (long long) away.y * toBody.y, 0 );
        BOOST_CHECK( !label->GetBoundingBox().Intersects( cap->GetBodyBoundingBox() ) );
    }
}


BOOST_AUTO_TEST_CASE( CheckLayoutReportsOverlapsCollisionsAndDangling )
{
    auto mentions = []( const json& aList, const std::string& aName )
    {
        for( const json& f : aList )
        {
            for( const json& item : { f["a"], f["b"] } )
            {
                if( item.is_string() ? item == aName : item["label"] == aName )
                    return true;
            }
        }

        return false;
    };

    // Off the page, clear of the design's own parts
    // The tools keep parts apart, so stack two by hand
    std::string a = newCap( 400, 400 );
    std::string b = newCap( 420, 400 );
    std::string lone = newCap( 450, 400 );

    live( wxString::FromUTF8( b ) )->SetPosition( live( wxString::FromUTF8( a ) )->GetPosition() );

    json clean = call( "check_layout" );
    BOOST_CHECK( !clean["clean"].get<bool>() );
    BOOST_CHECK( mentions( clean["overlapping_symbols"], a ) && mentions( clean["overlapping_symbols"], b ) );
    BOOST_CHECK( !mentions( clean["overlapping_symbols"], lone ) );

    // Two labels moved onto one spot write over each other
    call( "add_label", { { "name", "LAYOUTNET" }, { "ref", lone }, { "pin", "1" } } );
    call( "add_label", { { "name", "LAYOUTNET2" }, { "ref", lone }, { "pin", "2" } } );
    call( "add_label", { { "name", "LAYOUTLOOSE" }, { "ref", lone }, { "pin", "2" } } );

    std::string loose = call( "list_labels", { { "filter", "LAYOUTLOOSE" } } )["labels"][0]["id"];
    std::string second = call( "list_labels", { { "filter", "LAYOUTNET2" } } )["labels"][0]["id"];
    SCH_ITEM*   net1 = nullptr;

    for( SCH_ITEM* item : rootScreen()->Items().OfType( SCH_LABEL_T ) )
    {
        if( static_cast<SCH_LABEL*>( item )->GetText() == wxS( "LAYOUTNET" ) )
            net1 = item;
    }

    BOOST_REQUIRE( net1 );
    call( "edit_label", { { "id", second }, { "x_mm", schIUScale.IUTomm( net1->GetPosition().x ) },
                          { "y_mm", schIUScale.IUTomm( net1->GetPosition().y ) } } );
    call( "edit_label", { { "id", loose }, { "x_mm", 500 }, { "y_mm", 500 } } );

    json r = call( "check_layout" );
    BOOST_CHECK( mentions( r["text_collisions"], "LAYOUTNET2" ) );

    bool found = false;

    for( const json& d : r["dangling_labels"] )
    {
        if( d["id"] == loose )
        {
            found = true;
            BOOST_CHECK_CLOSE( d["at"][0].get<double>(), 500.38, 1e-6 );
        }

        BOOST_CHECK( d["label"] != "LAYOUTNET" );
    }

    BOOST_CHECK( found );
    BOOST_CHECK( !m_tools.Find( "check_layout" )->edits );
    BOOST_CHECK( m_tools.Find( "check_layout" )->finishCheck );
}


BOOST_AUTO_TEST_CASE( PlacementKeepsPartsAndLabelsApart )
{
    // A second part on a taken spot goes to the nearest free one
    std::string a = newCap( 400, 400 );
    json        r = call( "add_symbol", { { "lib_id", "Device:C" }, { "x_mm", 400 }, { "y_mm", 400 } } );
    std::string b = r["ref"];

    BOOST_REQUIRE( r.contains( "moved_to" ) );
    BOOST_CHECK( !live( wxString::FromUTF8( a ) )->GetBodyAndPinsBoundingBox().Intersects(
            live( wxString::FromUTF8( b ) )->GetBodyAndPinsBoundingBox() ) );

    // A move goes exactly where asked, so one that would join pins is refused
    VECTOR2I was = live( wxString::FromUTF8( b ) )->GetPosition();
    BOOST_CHECK_THROW( call( "move_symbol", { { "ref", b }, { "x_mm", 400 }, { "y_mm", 400 } } ), TOOL_ERROR );
    BOOST_CHECK( live( wxString::FromUTF8( b ) )->GetPosition() == was );
    // add_symbol may leave the second part's text against the first; tidy_fields is the agent's fix
    call( "tidy_fields", json::object() );

    // A second label on a pin goes out on a stub instead of over the first
    size_t wires = wireCount();

    call( "add_label", { { "name", "CROWD1" }, { "ref", a }, { "pin", "1" } } );
    call( "add_label", { { "name", "CROWD2" }, { "ref", a }, { "pin", "1" } } );

    std::vector<SCH_LABEL*> labels;

    for( SCH_ITEM* item : rootScreen()->Items().OfType( SCH_LABEL_T ) )
    {
        if( static_cast<SCH_LABEL*>( item )->GetText().StartsWith( wxS( "CROWD" ) ) )
            labels.push_back( static_cast<SCH_LABEL*>( item ) );
    }

    BOOST_REQUIRE_EQUAL( labels.size(), 2u );
    BOOST_CHECK( !labels[0]->GetBoundingBox().Intersects( labels[1]->GetBoundingBox() ) );
    BOOST_CHECK_EQUAL( wireCount(), wires + 1 );
    BOOST_CHECK( symbol( a )["pins"][0]["net"].get<std::string>().find( "CROWD" ) != std::string::npos );
    BOOST_CHECK( layoutClean( call( "check_layout" ), { a, b, "CROWD1", "CROWD2" } ) );
}


BOOST_AUTO_TEST_CASE( PowerSymbolsOnFacingPinsStayApart )
{
    // Two caps stacked close: ground under the top one, supply over the bottom one
    std::string a = newCap( 400, 400 );
    std::string b = newCap( 450, 400 );

    live( wxString::FromUTF8( b ) )->SetPosition( VECTOR2I( schIUScale.mmToIU( 400 ), schIUScale.mmToIU( 411.43 ) ) );

    std::string gnd = call( "add_power_symbol", { { "name", "GND" }, { "ref", a }, { "pin", "2" } } )["ref"];
    std::string vcc = call( "add_power_symbol", { { "name", "+3.3V" }, { "ref", b }, { "pin", "1" } } )["ref"];

    BOOST_CHECK( !live( wxString::FromUTF8( gnd ) )->GetBoundingBox().Intersects(
            live( wxString::FromUTF8( vcc ) )->GetBoundingBox() ) );
    BOOST_CHECK_EQUAL( symbol( b )["pins"][0]["net"], "+3.3V" );

    // Without a pin it says what is missing
    BOOST_CHECK_THROW( call( "list_wires", { { "ref", a } } ), TOOL_ERROR );
}


BOOST_AUTO_TEST_CASE( CheckLayoutFlagsTextOnAWire )
{
    std::string a = newCap( 400, 400 );

    call( "add_label", { { "name", "WIRENET" }, { "ref", a }, { "pin", "1" } } );
    call( "add_wire", { { "points", { { { "x_mm", 380 }, { "y_mm", 450 } }, { { "x_mm", 420 }, { "y_mm", 450 } } } } } );

    std::string id = call( "list_labels", { { "filter", "WIRENET" } } )["labels"][0]["id"];
    call( "edit_label", { { "id", id }, { "x_mm", 390 }, { "y_mm", 450 } } );

    bool found = false;

    for( const json& f : json( call( "check_layout" )["text_collisions"] ) )
    {
        if( f["a"].is_object() && f["a"].value( "label", "" ) == "WIRENET" && f["b"].contains( "wire" ) )
            found = true;
    }

    // The label sits on the wire's run, so that one counts as touching, not hiding
    BOOST_CHECK( !found );

    // Off the wire, with the text running up across it
    call( "edit_label", { { "id", id }, { "x_mm", 390 }, { "y_mm", 455 } } );

    for( const json& f : json( call( "check_layout" )["text_collisions"] ) )
    {
        if( f["a"].is_object() && f["a"].value( "label", "" ) == "WIRENET" && f["b"].contains( "wire" ) )
            found = true;
    }

    BOOST_CHECK( found );
}


BOOST_AUTO_TEST_CASE( ErcNamesItemsAndPowerSymbolsResolve )
{
    // A lone power symbol: ERC flags its pin, and the finding names it so get_symbol can find it
    std::string pwr = call( "add_power_symbol", { { "name", "GND" }, { "x_mm", 400 }, { "y_mm", 400 } } )["ref"];

    BOOST_CHECK_EQUAL( call( "get_symbol", { { "ref", pwr } } )["pins"].size(), 1u );

    bool named = false;
    json erc = call( "run_erc" ); // held: a range-for over a temporary's member would dangle

    for( const json& m : erc["messages"] )
    {
        BOOST_CHECK( m["at"].is_array() && m["message"].is_string() );

        for( const json& item : m["items"] )
            named |= item.is_string() && item.get<std::string>().rfind( pwr + ".", 0 ) == 0;
    }

    BOOST_CHECK_MESSAGE( named, "no ERC finding names " << pwr );
}


BOOST_AUTO_TEST_CASE( WireBetweenTwoNamedNetsIsRefused )
{
    std::string a = call( "add_symbol", { { "lib_id", "Device:R" }, { "x_mm", 400 }, { "y_mm", 500 } } )["ref"];
    std::string b = call( "add_symbol", { { "lib_id", "Device:R" }, { "x_mm", 430 }, { "y_mm", 500 } } )["ref"];

    call( "add_label", { { "name", "NETA" }, { "ref", a }, { "pin", "1" } } );
    call( "add_label", { { "name", "NETB" }, { "ref", b }, { "pin", "1" } } );

    size_t wires = wireCount();

    BOOST_CHECK_THROW( call( "connect_pins", { { "a", a + ".1" }, { "b", b + ".1" }, { "mode", "wire" } } ),
                       TOOL_ERROR );
    BOOST_CHECK_EQUAL( wireCount(), wires );

    // Pins on unnamed nets still wire up
    call( "connect_pins", { { "a", a + ".2" }, { "b", b + ".2" }, { "mode", "wire" } } );
    BOOST_CHECK_GT( wireCount(), wires );
}


BOOST_AUTO_TEST_CASE( MirrorCarriesLabels )
{
    std::string r = call( "add_symbol", { { "lib_id", "Device:R" }, { "x_mm", 400 }, { "y_mm", 400 } } )["ref"];

    call( "add_label", { { "name", "TOP" }, { "ref", r }, { "pin", "1" } } );
    call( "add_label", { { "name", "BOT" }, { "ref", r }, { "pin", "2" } } );

    VECTOR2I at = live( wxString( r ) )->GetPosition();

    // Mirrored in place the two pins swap spots; each keeps its own net
    call( "move_symbol", { { "ref", r }, { "mirror", "x" } } );

    BOOST_CHECK( live( wxString( r ) )->GetPosition() == at );
    BOOST_CHECK_EQUAL( symbol( r )["pins"][0]["net"], "/TOP" );
    BOOST_CHECK_EQUAL( symbol( r )["pins"][1]["net"], "/BOT" );

    call( "move_symbol", { { "ref", r }, { "x_mm", 450 }, { "y_mm", 400 }, { "rotation_deg", 90 } } );

    BOOST_CHECK_EQUAL( symbol( r )["pins"][0]["net"], "/TOP" );
    BOOST_CHECK_EQUAL( symbol( r )["pins"][1]["net"], "/BOT" );
}


BOOST_AUTO_TEST_CASE( DeleteTakesStubs )
{
    auto count = [&]()
    {
        int items = 0;

        for( [[maybe_unused]] SCH_ITEM* item : m_schematic->Hierarchy()[0].LastScreen()->Items() )
            ++items;

        return items;
    };

    int         before = count();
    std::string a = call( "add_symbol", { { "lib_id", "Device:R" }, { "x_mm", 635 }, { "y_mm", 635 } } )["ref"];

    call( "add_label", { { "name", "SIG" }, { "ref", a }, { "pin", "1" } } );
    call( "add_wire", { { "points", { { { "x_mm", 635 }, { "y_mm", 638.81 } },
                                      { { "x_mm", 635 }, { "y_mm", 643.89 } },
                                      { { "x_mm", 642.62 }, { "y_mm", 643.89 } } } } } );
    call( "delete_symbol", { { "ref", a } } );

    BOOST_CHECK_EQUAL( count(), before );
}


BOOST_AUTO_TEST_CASE( TidyFieldsClearsWires )
{
    std::string r = call( "add_symbol", { { "lib_id", "Device:R" }, { "x_mm", 762 }, { "y_mm", 762 } } )["ref"];
    SCH_SYMBOL* s = live( wxString( r ) );
    VECTOR2I    at = s->GetField( FIELD_T::VALUE )->GetBoundingBox().Centre();
    double      x = schIUScale.IUTomm( at.x ), y = schIUScale.IUTomm( at.y );

    call( "add_wire", { { "points", { { { "x_mm", x }, { "y_mm", y - 7.62 } },
                                      { { "x_mm", x }, { "y_mm", y + 7.62 } } } } } );

    auto flagged = [&]()
    {
        return call( "check_layout" )["text_collisions"].dump().find( r + " Value" ) != std::string::npos;
    };

    BOOST_REQUIRE( flagged() );
    BOOST_CHECK( call( "tidy_fields" )["moved"].get<int>() > 0 );
    BOOST_CHECK( !flagged() );
}


BOOST_AUTO_TEST_CASE( SameNameIsAddedOnce )
{
    // A second call on the same point, as for a connector's stacked pins, adds nothing
    std::string r = call( "add_symbol", { { "lib_id", "Device:R" }, { "x_mm", 889 }, { "y_mm", 889 } } )["ref"];

    call( "add_label", { { "name", "SIG" }, { "ref", r }, { "pin", "1" } } );
    call( "add_power_symbol", { { "name", "GND" }, { "ref", r }, { "pin", "2" } } );

    auto count = [&]()
    {
        int items = 0;

        for( [[maybe_unused]] SCH_ITEM* item : m_schematic->Hierarchy()[0].LastScreen()->Items() )
            ++items;

        return items;
    };

    int before = count();

    call( "add_label", { { "name", "SIG" }, { "ref", r }, { "pin", "1" } } );
    call( "add_power_symbol", { { "name", "GND" }, { "ref", r }, { "pin", "2" } } );

    BOOST_CHECK_EQUAL( count(), before );
}


BOOST_AUTO_TEST_CASE( ElbowDoesNotShortAResistor )
{
    // From a bottom pin to the neighbour's top pin: either L runs over a resistor's other pin
    std::string a = call( "add_symbol", { { "lib_id", "Device:R" }, { "x_mm", 939.8 }, { "y_mm", 939.8 } } )["ref"];
    std::string b = call( "add_symbol", { { "lib_id", "Device:R" }, { "x_mm", 952.5 }, { "y_mm", 939.8 } } )["ref"];

    call( "add_label", { { "name", "SNS" }, { "ref", b }, { "pin", "1" } } );
    call( "add_power_symbol", { { "name", "GND" }, { "ref", b }, { "pin", "2" } } );
    BOOST_CHECK_THROW( call( "connect_pins", { { "a", a + ".2" }, { "b", b + ".1" }, { "mode", "wire" } } ),
                       TOOL_ERROR );

    json pins = call( "get_symbol", { { "ref", b } } )["pins"];

    BOOST_CHECK_MESSAGE( pins[0]["net"] != pins[1]["net"], pins.dump() );
}


BOOST_AUTO_TEST_CASE( NewPartMovesOffWiring )
{
    call( "add_wire", { { "points", { { { "x_mm", 698.5 }, { "y_mm", 703.81 } },
                                      { { "x_mm", 711.2 }, { "y_mm", 703.81 } } } } } );

    // Pin 2 would land in the middle of that wire
    json r = call( "add_symbol", { { "lib_id", "Device:R" }, { "x_mm", 703.58 }, { "y_mm", 700 } } );

    BOOST_CHECK( r.contains( "moved_to" ) );
}


BOOST_AUTO_TEST_CASE( NewWiresDoNotShortNets )
{
    std::string a = call( "add_symbol", { { "lib_id", "Device:R" }, { "x_mm", 381 }, { "y_mm", 381 } } )["ref"];

    // A foreign rail right below pin 2, where the GND symbol would otherwise sit
    double x = 381, y = 381 + 3.81 + 2.54;

    std::string e = call( "add_symbol", { { "lib_id", "Device:R" }, { "x_mm", x + 7.62 }, { "y_mm", y + 3.81 } } )["ref"];
    double      ex = schIUScale.IUTomm( live( wxString( e ) )->GetPosition().x );

    call( "add_wire", { { "points", { { { "x_mm", x - 5.08 }, { "y_mm", y } },
                                      { { "x_mm", ex }, { "y_mm", y } } } } } );
    call( "add_power_symbol", { { "name", "GND" }, { "ref", a }, { "pin", "2" } } );

    BOOST_CHECK_EQUAL( symbol( a )["pins"][1]["net"], "GND" );
    BOOST_CHECK( symbol( e )["pins"][0]["net"] != "GND" );

    // A resistor in the way of the first L: the wire goes the other way round
    std::string b = call( "add_symbol", { { "lib_id", "Device:R" }, { "x_mm", 508 }, { "y_mm", 508 } } )["ref"];
    std::string c = call( "add_symbol", { { "lib_id", "Device:R" }, { "x_mm", 533.4 }, { "y_mm", 533.4 } } )["ref"];
    std::string d = call( "add_symbol", { { "lib_id", "Device:R" }, { "x_mm", 520.7 }, { "y_mm", 508 } } )["ref"];

    call( "connect_pins", { { "a", b + ".2" }, { "b", c + ".1" }, { "mode", "wire" } } );

    BOOST_CHECK_EQUAL( symbol( b )["pins"][1]["net"], symbol( c )["pins"][0]["net"] );
    BOOST_CHECK( symbol( d )["pins"][1]["net"] != symbol( b )["pins"][1]["net"] );
}


BOOST_AUTO_TEST_SUITE_END()
