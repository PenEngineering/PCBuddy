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

#include <pcbuddy/core/digikey_tools.h>

#include <kicad_curl/kicad_curl_easy.h>
#include <curl/curl.h>

#include <nlohmann/json.hpp>

#include <pcbuddy/agent/tool_registry.h>

#include <algorithm>
#include <cctype>
#include <chrono>
#include <fstream>
#include <memory>
#include <mutex>

using json = nlohmann::json;


namespace
{

const char* const TOKEN_URL = "https://api.digikey.com/v1/oauth2/token";
const char* const SEARCH_URL = "https://api.digikey.com/products/v4/search/keyword";


std::string formEncode( const std::string& aText )
{
    static const char hex[] = "0123456789ABCDEF";
    std::string       out;

    for( unsigned char c : aText )
    {
        if( std::isalnum( c ) || c == '-' || c == '_' || c == '.' || c == '~' )
            out += static_cast<char>( c );
        else
            out += std::string( "%" ) + hex[c >> 4] + hex[c & 15];
    }

    return out;
}


/// The bearer token, shared by every call of one registration and renewed a minute before it expires.
struct TOKEN
{
    std::mutex                            mutex;
    std::string                           value;
    std::chrono::steady_clock::time_point expires;
};


std::string token( TOKEN& aToken, const DIGIKEY_KEYS& aKeys, const HTTP_POST& aPost )
{
    std::lock_guard<std::mutex> lock( aToken.mutex );

    if( !aToken.value.empty() && std::chrono::steady_clock::now() < aToken.expires )
        return aToken.value;

    json reply = json::parse( aPost( TOKEN_URL,
                                     "client_id=" + formEncode( aKeys.clientId ) + "&client_secret="
                                             + formEncode( aKeys.clientSecret ) + "&grant_type=client_credentials",
                                     { { "Content-Type", "application/x-www-form-urlencoded" } } ),
                              nullptr, false );

    if( !reply.is_object() || !reply.value( "access_token", json() ).is_string() )
        throw TOOL_ERROR( "search_digikey: DigiKey refused the keys in ~/.config/pcbuddy/digikey.json" );

    aToken.value = reply["access_token"];
    aToken.expires = std::chrono::steady_clock::now()
                     + std::chrono::seconds( std::max( 0, reply.value( "expires_in", 600 ) - 60 ) );
    return aToken.value;
}


std::string text( const json& aObj, const char* aKey, const char* aInner = nullptr )
{
    const json& v = aObj.contains( aKey ) ? aObj[aKey] : json();

    if( aInner )
        return v.is_object() && v.value( aInner, json() ).is_string() ? v[aInner].get<std::string>() : "";

    return v.is_string() ? v.get<std::string>() : "";
}


/// One DigiKey product as a tool row: the fields a designer compares, priced in USD.
json productRow( const json& aProduct )
{
    json row = { { "mpn", text( aProduct, "ManufacturerProductNumber" ) },
                 { "manufacturer", text( aProduct, "Manufacturer", "Name" ) },
                 { "description", text( aProduct, "Description", "ProductDescription" ) },
                 { "stock", aProduct.value( "QuantityAvailable", json() ) },
                 { "unit_price_usd", aProduct.value( "UnitPrice", json() ) },
                 { "status", text( aProduct, "ProductStatus", "Status" ) },
                 { "url", text( aProduct, "ProductUrl" ) },
                 { "datasheet_url", text( aProduct, "DatasheetUrl" ) } };

    // The first variation (cut tape, reel...) carries the DigiKey part number and price breaks
    if( aProduct.contains( "ProductVariations" ) && aProduct["ProductVariations"].is_array()
        && !aProduct["ProductVariations"].empty() )
    {
        const json& v = aProduct["ProductVariations"][0];
        json        breaks = json::array();

        row["digikey_pn"] = text( v, "DigiKeyProductNumber" );
        row["packaging"] = text( v, "PackageType", "Name" );

        if( v.contains( "StandardPricing" ) && v["StandardPricing"].is_array() )
        {
            for( const json& b : v["StandardPricing"] )
                breaks.push_back( { { "min_qty", b.value( "BreakQuantity", 0 ) },
                                    { "unit_price_usd", b.value( "UnitPrice", 0.0 ) } } );
        }

        row["price_breaks"] = breaks;
    }

    return row;
}

} // namespace


std::string CurlHttpPost( const std::string& aUrl, const std::string& aBody, const HTTP_HEADERS& aHeaders )
{
    KICAD_CURL_EASY easy;

    easy.SetURL( aUrl );
    easy.SetUserAgent( "PCBuddy" );
    easy.SetTimeout( 20 );

    for( const auto& [name, value] : aHeaders )
        easy.SetHeader( name, value );

    easy.SetPostFields( aBody );

    if( easy.Perform() != CURLE_OK )
        throw TOOL_ERROR( "DigiKey could not be reached" );

    if( int status = easy.GetResponseStatusCode(); status >= 400 )
        throw TOOL_ERROR( "DigiKey answered HTTP " + std::to_string( status ) );

    return easy.GetBuffer();
}


DIGIKEY_KEYS LoadDigiKeyKeys( const std::filesystem::path& aFile )
{
    std::ifstream in( aFile );
    json          keys = json::parse( in, nullptr, false );

    if( !keys.is_object() || !keys.value( "client_id", json() ).is_string()
        || !keys.value( "client_secret", json() ).is_string() )
    {
        return {};
    }

    return { keys["client_id"], keys["client_secret"] };
}


void RegisterDigiKeyTools( TOOL_REGISTRY& aTools, const DIGIKEY_KEYS& aKeys, HTTP_POST aPost )
{
    auto       cache = std::make_shared<TOKEN>();
    PCBUDDY_TOOL tool;

    tool.name = "search_digikey";
    tool.description =
            "Search DigiKey by keyword (MPN or text such as \"buck 3.3V 2A\"): mpn, manufacturer, description, "
            "stock, unit price and price breaks in USD, lifecycle status, DigiKey part number, product and "
            "datasheet urls. Use it for parts JLCPCB does not stock or to compare distributors. limit defaults "
            "to 10, at most 50.";
    tool.inputSchema = json::parse( R"({"type":"object","properties":{"query":{"type":"string"},)"
                                    R"("limit":{"type":"integer"}},"required":["query"]})" );
    tool.background = true; // network only
    tool.run = [aKeys, aPost, cache]( const json& aArgs )
    {
        if( !aArgs.contains( "query" ) || !aArgs["query"].is_string() )
            throw TOOL_ERROR( "search_digikey: give query" );

        std::string query = aArgs["query"];

        if( query.find_first_not_of( " \t" ) == std::string::npos )
            throw TOOL_ERROR( "search_digikey: query is empty" );

        int  limit = std::clamp( aArgs.value( "limit", 10 ), 1, 50 );
        json body = { { "Keywords", query }, { "Limit", limit }, { "Offset", 0 } };

        json reply = json::parse( aPost( SEARCH_URL, body.dump(),
                                         { { "Content-Type", "application/json" },
                                           { "X-DIGIKEY-Client-Id", aKeys.clientId },
                                           { "X-DIGIKEY-Locale-Currency", "USD" },
                                           { "Authorization", "Bearer " + token( *cache, aKeys, aPost ) } } ),
                                  nullptr, false );

        if( !reply.is_object() || !reply.value( "Products", json() ).is_array() )
            throw TOOL_ERROR( "search_digikey: DigiKey sent an unexpected reply" );

        json rows = json::array();

        for( const json& p : reply["Products"] )
        {
            if( p.is_object() )
                rows.push_back( productRow( p ) );
        }

        return json{ { "parts", rows }, { "matches", reply.value( "ProductsCount", json( rows.size() ) ) } };
    };

    aTools.Register( std::move( tool ) );
}
