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
#include <sch_reference_list.h>
#include <sch_screen.h>
#include <sch_symbol.h>
#include <schematic.h>
#include <wx/filename.h>

#include <pcbuddy/agent/tool_registry.h>
#include <pcbuddy/core/proposal.h>
#include <pcbuddy/core/sourcing_tools.h>
#include <pcbuddy/sch/sch_part_tools.h>
#include <pcbuddy/sch/sch_tools.h>

#include "test_data_dir.h"

using json = nlohmann::json;


namespace
{

/// Two parts in the shape the catalog returns them.
const char* const CANNED = R"json({"components":[
  {"lcsc":2969777,"mfr":"STM32F103C8T6TR","package":"LQFP-48(7x7)","description":"MCU","stock":0,
   "price":"1-9:2.1703,1000-:1.256","category":"Embedded","subcategory":"MCU","is_basic":false,"is_preferred":false},
  {"lcsc":8734,"mfr":"STM32F103C8T6","package":"LQFP-48(7x7)","description":"ARM Cortex-M3 MCU","stock":195030,
   "price":"1-9:1.4415,10-29:1.2527,1000-:0.9192","category":"Embedded","subcategory":"MCU","is_basic":false,
   "is_preferred":true},
  {"lcsc":25744,"mfr":"0402WGF1002TCE","package":"0402","description":"10k resistor","stock":null,
   "price":"","is_basic":true,"is_preferred":false}]})json";


struct SOURCING_FIXTURE
{
    SOURCING_FIXTURE()
    {
        RegisterSourcingTools( m_tools,
                               [this]( const std::string& aUrl )
                               {
                                   m_urls.push_back( aUrl );
                                   return aUrl.find( "lcsc.com" ) != std::string::npos ? m_lcsc : m_reply;
                               } );
    }

    json call( const std::string& aName, const json& aArgs )
    {
        const PCBUDDY_TOOL* tool = m_tools.Find( aName );
        BOOST_REQUIRE_MESSAGE( tool, aName );
        return tool->run( aArgs );
    }

    TOOL_REGISTRY            m_tools;
    std::string              m_reply = CANNED;
    std::string              m_lcsc; ///< LCSC's own detail reply; empty is skipped
    std::vector<std::string> m_urls;
};


/// A commit that applies at once: enough for a proposal to put items back on one screen.
class DIRECT_COMMIT : public COMMIT
{
public:
    COMMIT& Stage( EDA_ITEM*, CHANGE_TYPE, BASE_SCREEN*, RECURSE_MODE ) override { return *this; }
    void      Push( const wxString&, int ) override {}
    void      Revert() override {}
    void      RevertToCheckpoint( int ) override {}
    EDA_ITEM* ResolveItem( KIID& ) override { return nullptr; }

protected:
    EDA_ITEM* undoLevelItem( EDA_ITEM* aItem ) const override { return aItem; }
    EDA_ITEM* makeImage( EDA_ITEM* aItem ) const override { return aItem->Clone(); }
};


struct PART_FIELDS_FIXTURE : public KI_TEST::SCHEMATIC_TEST_FIXTURE
{
    PART_FIELDS_FIXTURE() :
            m_proposal( { [this]( const KIID& aId ) -> EDA_ITEM*
                          { return m_schematic->ResolveItem( aId, nullptr, true ); },
                          []( EDA_ITEM* aLive, EDA_ITEM* aImage )
                          { static_cast<SCH_ITEM*>( aLive )->SwapItemData( static_cast<SCH_ITEM*>( aImage ) ); } } )
    {
        LoadSchematic( wxFileName( PCBUDDY_TEST::EarPetalDir() + wxS( "/AkiraEarPetal.kicad_sch" ) ) );
        m_session.schematic = m_schematic.get();
        RegisterSchPartTools( m_tools, m_session );
    }

    json call( const json& aArgs ) { return m_tools.Find( "set_part_fields" )->run( aArgs ); }

    /// The first ordinary (non-power) symbol, and its reference.
    SCH_SYMBOL* first( wxString& aRef )
    {
        SCH_REFERENCE_LIST refs;
        m_schematic->Hierarchy().GetSymbols( refs, SYMBOL_FILTER_NON_POWER );
        BOOST_REQUIRE( refs.GetCount() > 0 );
        aRef = refs[0].GetSymbol()->GetRef( &refs[0].GetSheetPath(), false );
        return refs[0].GetSymbol();
    }

    SCH_EDIT_SESSION m_session;
    TOOL_REGISTRY    m_tools;
    PROPOSAL         m_proposal;
};

} // namespace


BOOST_FIXTURE_TEST_SUITE( SourcingTools, SOURCING_FIXTURE )


BOOST_AUTO_TEST_CASE( SearchParsesRowsAndFilters )
{
    json r = call( "search_parts", { { "query", "STM32F103 C8T6" }, { "package", "LQFP-48(7x7)" } } );

    BOOST_REQUIRE_EQUAL( m_urls.size(), 1u );
    BOOST_CHECK_EQUAL( m_urls[0], "https://jlcsearch.tscircuit.com/components/list.json?search=STM32F103%20C8T6"
                                  "&package=LQFP-48%287x7%29" );

    // Zero and unknown stock are dropped by default
    BOOST_REQUIRE_EQUAL( r["parts"].size(), 1u );
    json p = r["parts"][0];
    BOOST_CHECK_EQUAL( p["lcsc"], "C8734" );
    BOOST_CHECK_EQUAL( p["mpn"], "STM32F103C8T6" );
    BOOST_CHECK_EQUAL( p["type"], "preferred" );
    BOOST_CHECK_EQUAL( p["stock"].get<int>(), 195030 );
    BOOST_REQUIRE_EQUAL( p["price_breaks"].size(), 3u );
    BOOST_CHECK_EQUAL( p["price_breaks"][0]["min_qty"].get<int>(), 1 );
    BOOST_CHECK_EQUAL( p["price_breaks"][0]["max_qty"].get<int>(), 9 );
    BOOST_CHECK_CLOSE( p["price_breaks"][0]["unit_price_usd"].get<double>(), 1.4415, 1e-6 );
    BOOST_CHECK( !p["price_breaks"][2].contains( "max_qty" ) );
}


BOOST_AUTO_TEST_CASE( SearchBasicFirstAndLimit )
{
    json r = call( "search_parts", { { "query", "x" }, { "in_stock_only", false } } );

    BOOST_REQUIRE_EQUAL( r["parts"].size(), 3u );
    BOOST_CHECK_EQUAL( r["parts"][0]["type"], "basic" );
    BOOST_CHECK( r["parts"][0]["stock"].is_null() );
    BOOST_CHECK_EQUAL( r["parts"][1]["type"], "preferred" );

    r = call( "search_parts", { { "query", "x" }, { "in_stock_only", false }, { "limit", 1 } } );
    BOOST_CHECK_EQUAL( r["parts"].size(), 1u );
    BOOST_CHECK_EQUAL( r["matches"].get<int>(), 3 );
}


BOOST_AUTO_TEST_CASE( DetailsExactMatch )
{
    json p = call( "part_details", { { "mpn", "stm32f103c8t6" } } );

    BOOST_CHECK_EQUAL( p["lcsc"], "C8734" );
    BOOST_CHECK_EQUAL( p["subcategory"], "MCU" );

    p = call( "part_details", { { "lcsc", "C2969777" } } );
    BOOST_CHECK_EQUAL( p["mpn"], "STM32F103C8T6TR" );

    BOOST_CHECK_THROW( call( "part_details", { { "mpn", "STM32" } } ), TOOL_ERROR );
    BOOST_CHECK_THROW( call( "part_details", json::object() ), TOOL_ERROR );
}


BOOST_AUTO_TEST_CASE( DetailsRefetchesStockByMpn )
{
    m_reply = R"({"components":[{"lcsc":8734,"mfr":"STM32F103C8T6","stock":null,"price":""}]})";
    call( "part_details", { { "lcsc", "C8734" } } );

    BOOST_REQUIRE_EQUAL( m_urls.size(), 3u );
    BOOST_CHECK( m_urls[1].ends_with( "search=STM32F103C8T6" ) );
    BOOST_CHECK( m_urls[2].ends_with( "productCode=C8734" ) );
}


BOOST_AUTO_TEST_CASE( DetailsAddLcscManufacturer )
{
    json p = call( "part_details", { { "mpn", "stm32f103c8t6" } } );
    BOOST_CHECK( !p.contains( "manufacturer" ) ); // LCSC did not answer: the catalog row alone

    m_lcsc = R"({"code":200,"result":{"brandNameEn":"ST","stockNumber":59967,"pdfUrl":"https://x/ds.pdf"}})";
    p = call( "part_details", { { "mpn", "stm32f103c8t6" } } );

    BOOST_CHECK_EQUAL( p["manufacturer"], "ST" );
    BOOST_CHECK_EQUAL( p["lcsc_stock"], 59967 );
    BOOST_CHECK_EQUAL( p["datasheet_url"], "https://x/ds.pdf" );
}


BOOST_AUTO_TEST_CASE( Errors )
{
    m_reply = "<html>busy</html>";
    BOOST_CHECK_THROW( call( "search_parts", { { "query", "x" } } ), TOOL_ERROR );

    m_reply = R"({"error":"x"})";
    BOOST_CHECK_THROW( call( "search_parts", { { "query", "x" } } ), TOOL_ERROR );

    m_reply = CANNED;
    BOOST_CHECK_THROW( call( "search_parts", { { "query", "  " } } ), TOOL_ERROR );
    BOOST_CHECK_THROW( call( "search_parts", { { "query", 5 } } ), TOOL_ERROR );

    // A failing fetch reaches the model as a tool error
    TOOL_REGISTRY tools;
    RegisterSourcingTools( tools, []( const std::string& ) -> std::string { throw TOOL_ERROR( "offline" ); } );
    BOOST_CHECK_THROW( tools.Find( "search_parts" )->run( { { "query", "x" } } ), TOOL_ERROR );

    BOOST_CHECK( !m_tools.Find( "search_parts" )->edits );
    BOOST_CHECK( !m_tools.Find( "part_details" )->edits );
}


BOOST_AUTO_TEST_SUITE_END()


BOOST_FIXTURE_TEST_SUITE( SchPartTools, PART_FIELDS_FIXTURE )


BOOST_AUTO_TEST_CASE( SetPartFieldsWrites )
{
    wxString    ref;
    SCH_SYMBOL* s = first( ref );

    call( { { "ref", ref.ToStdString() }, { "fields", { { "MPN", "STM32F103C8T6" }, { "LCSC", "C8734" } } } } );

    BOOST_REQUIRE( s->GetField( wxS( "MPN" ) ) );
    BOOST_CHECK_EQUAL( s->GetField( wxS( "MPN" ) )->GetText(), wxS( "STM32F103C8T6" ) );
    BOOST_CHECK_EQUAL( s->GetField( wxS( "LCSC" ) )->GetText(), wxS( "C8734" ) );
    BOOST_CHECK( m_session.dirty );
}


BOOST_AUTO_TEST_CASE( SetPartFieldsManualRejectRestores )
{
    wxString    ref;
    SCH_SYMBOL* s = first( ref );
    size_t      fields = s->GetFields().size();
    wxString    value = s->GetField( FIELD_T::VALUE )->GetText();
    wxString    mpn = s->GetField( wxS( "MPN" ) ) ? s->GetField( wxS( "MPN" ) )->GetText() : wxString();

    BOOST_REQUIRE( !s->GetField( wxS( "PCBuddyTestLCSC" ) ) );

    m_session.proposal = &m_proposal;
    call( { { "ref", ref.ToStdString() }, { "fields", { { "MPN", "X" }, { "PCBuddyTestLCSC", "C1" } } } } );
    BOOST_CHECK( m_proposal.Changes().size() >= 1u );
    BOOST_CHECK_EQUAL( s->GetField( wxS( "MPN" ) )->GetText(), wxS( "X" ) );

    DIRECT_COMMIT undo;
    m_proposal.RejectAll( undo );

    BOOST_CHECK( !s->GetField( wxS( "PCBuddyTestLCSC" ) ) );
    BOOST_CHECK_EQUAL( s->GetField( wxS( "MPN" ) ) ? s->GetField( wxS( "MPN" ) )->GetText() : wxString(), mpn );
    BOOST_CHECK_EQUAL( s->GetFields().size(), fields );
    BOOST_CHECK_EQUAL( s->GetField( FIELD_T::VALUE )->GetText(), value );
}


BOOST_AUTO_TEST_CASE( SetPartFieldsBadArguments )
{
    wxString ref;
    first( ref );

    BOOST_CHECK_THROW( call( { { "ref", ref.ToStdString() }, { "fields", { { "Value", "1k" } } } } ), TOOL_ERROR );
    BOOST_CHECK_THROW( call( { { "ref", ref.ToStdString() }, { "fields", json::object() } } ), TOOL_ERROR );
    BOOST_CHECK_THROW( call( { { "ref", "ZZ99" }, { "fields", { { "MPN", "x" } } } } ), TOOL_ERROR );
    BOOST_CHECK_THROW( call( { { "ref", ref.ToStdString() }, { "fields", { { "MPN", 3 } } } } ), TOOL_ERROR );
}


BOOST_AUTO_TEST_SUITE_END()
