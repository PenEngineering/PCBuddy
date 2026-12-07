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

#include <pcbuddy/agent/tool_registry.h>
#include <pcbuddy/core/digikey_tools.h>

#include <nlohmann/json.hpp>

#include <wx/utils.h>

#include <algorithm>
#include <filesystem>
#include <fstream>

namespace fs = std::filesystem;
using json = nlohmann::json;


namespace
{

const char* SEARCH_REPLY = R"JSON({"ProductsCount":42,"Products":[{
  "ManufacturerProductNumber":"TPS62162DSGR","Manufacturer":{"Id":296,"Name":"Texas Instruments"},
  "Description":{"ProductDescription":"IC REG BUCK 3.3V 1A 8WSON"},"QuantityAvailable":12000,"UnitPrice":1.62,
  "ProductStatus":{"Status":"Active"},"ProductUrl":"https://www.digikey.com/p/1","DatasheetUrl":"https://ti.com/ds.pdf",
  "ProductVariations":[{"DigiKeyProductNumber":"296-1-ND","PackageType":{"Name":"Cut Tape (CT)"},
    "StandardPricing":[{"BreakQuantity":1,"UnitPrice":1.62},{"BreakQuantity":10,"UnitPrice":1.45}]}]}]})JSON";


struct DIGIKEY_FIXTURE
{
    DIGIKEY_FIXTURE()
    {
        RegisterDigiKeyTools( tools, { "id", "s&cret" },
                              [this]( const std::string& aUrl, const std::string& aBody, const HTTP_HEADERS& aHeaders )
                              {
                                  calls.push_back( { aUrl, aBody, aHeaders } );

                                  if( aUrl.find( "oauth2" ) != std::string::npos )
                                      return tokenReply;

                                  return std::string( SEARCH_REPLY );
                              } );
    }

    json run( const json& aArgs ) { return tools.Find( "search_digikey" )->run( aArgs ); }

    struct CALL
    {
        std::string  url;
        std::string  body;
        HTTP_HEADERS headers;
    };

    TOOL_REGISTRY     tools;
    std::vector<CALL> calls;
    std::string       tokenReply = R"({"access_token":"tok","expires_in":599})";
};

} // namespace


BOOST_FIXTURE_TEST_SUITE( DigiKeyTools, DIGIKEY_FIXTURE )


BOOST_AUTO_TEST_CASE( SearchSignsInOnceAndParses )
{
    json r = run( { { "query", "TPS62162" }, { "limit", 5 } } );

    BOOST_REQUIRE_EQUAL( calls.size(), 2u );
    BOOST_CHECK_EQUAL( calls[0].body, "client_id=id&client_secret=s%26cret&grant_type=client_credentials" );
    BOOST_CHECK_EQUAL( json::parse( calls[1].body )["Keywords"], "TPS62162" );
    BOOST_CHECK_EQUAL( json::parse( calls[1].body )["Limit"], 5 );
    BOOST_CHECK( std::find( calls[1].headers.begin(), calls[1].headers.end(),
                            std::pair<std::string, std::string>( "Authorization", "Bearer tok" ) )
                 != calls[1].headers.end() );

    BOOST_CHECK_EQUAL( r["matches"], 42 );
    BOOST_REQUIRE_EQUAL( r["parts"].size(), 1u );

    const json& p = r["parts"][0];
    BOOST_CHECK_EQUAL( p["mpn"], "TPS62162DSGR" );
    BOOST_CHECK_EQUAL( p["manufacturer"], "Texas Instruments" );
    BOOST_CHECK_EQUAL( p["stock"], 12000 );
    BOOST_CHECK_EQUAL( p["digikey_pn"], "296-1-ND" );
    BOOST_CHECK_EQUAL( p["price_breaks"].size(), 2u );
    BOOST_CHECK_EQUAL( p["price_breaks"][1]["min_qty"], 10 );

    run( { { "query", "LM1117" } } ); // the token is reused
    BOOST_CHECK_EQUAL( calls.size(), 3u );

    BOOST_CHECK( tools.Find( "search_digikey" )->background );
    BOOST_CHECK( !tools.Find( "search_digikey" )->edits );
}


BOOST_AUTO_TEST_CASE( BadKeysAndQueries )
{
    BOOST_CHECK_THROW( run( { { "query", " " } } ), TOOL_ERROR );
    BOOST_CHECK( calls.empty() );

    tokenReply = R"({"ErrorMessage":"Invalid clientId"})";
    BOOST_CHECK_THROW( run( { { "query", "x" } } ), TOOL_ERROR );
}


BOOST_AUTO_TEST_CASE( KeysFile )
{
    fs::path file = fs::temp_directory_path() / ( "pcbuddy_dk_" + std::to_string( wxGetProcessId() ) + ".json" );

    BOOST_CHECK( LoadDigiKeyKeys( file ).clientId.empty() );

    std::ofstream( file ) << R"({"client_id":"a","client_secret":"b"})";
    DIGIKEY_KEYS keys = LoadDigiKeyKeys( file );
    BOOST_CHECK_EQUAL( keys.clientId, "a" );
    BOOST_CHECK_EQUAL( keys.clientSecret, "b" );

    std::ofstream( file ) << R"({"client_id":"a"})";
    BOOST_CHECK( LoadDigiKeyKeys( file ).clientId.empty() );

    fs::remove( file );
}


BOOST_AUTO_TEST_SUITE_END()
