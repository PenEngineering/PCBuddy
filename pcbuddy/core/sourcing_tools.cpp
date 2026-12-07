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

#include <pcbuddy/core/sourcing_tools.h>

#include <kicad_curl/kicad_curl_easy.h>
#include <curl/curl.h>

#include <pcbuddy/agent/tool_registry.h>

#include <algorithm>
#include <cctype>
#include <sstream>

using json = nlohmann::json;


namespace
{

const char* const CATALOG = "https://jlcsearch.tscircuit.com/components/list.json";

/// LCSC's own product page data: the manufacturer, live stock and datasheet the catalog lacks.
const char* const LCSC_DETAIL = "https://wmsc.lcsc.com/ftps/wm/product/detail?productCode=";


std::string urlEncode( const std::string& aText )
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


std::string lower( std::string aText )
{
    std::transform( aText.begin(), aText.end(), aText.begin(), []( unsigned char c ) { return std::tolower( c ); } );
    return aText;
}


/// "1-9:1.44,10-29:1.25,1000-:0.91" as [{min_qty, max_qty (absent for the last), unit_price_usd}].
json priceBreaks( const std::string& aPrice )
{
    json              breaks = json::array();
    std::stringstream in( aPrice );
    std::string       item;

    while( std::getline( in, item, ',' ) )
    {
        size_t dash = item.find( '-' );
        size_t colon = item.find( ':' );

        if( dash == std::string::npos || colon == std::string::npos || dash > colon )
            continue;

        try
        {
            json b = { { "min_qty", std::stoi( item.substr( 0, dash ) ) },
                       { "unit_price_usd", std::stod( item.substr( colon + 1 ) ) } };

            if( colon > dash + 1 )
                b["max_qty"] = std::stoi( item.substr( dash + 1, colon - dash - 1 ) );

            breaks.push_back( b );
        }
        catch( const std::exception& )
        {
            // a malformed break is skipped
        }
    }

    return breaks;
}


/// One catalog component as a tool row.  Stock is null when the catalog does not say.
json partRow( const json& aComp, bool aDetails )
{
    bool basic = aComp.value( "is_basic", false );
    bool preferred = aComp.value( "is_preferred", false );
    json row = { { "lcsc", "C" + std::to_string( aComp.at( "lcsc" ).get<long long>() ) },
                 { "mpn", aComp.value( "mfr", "" ) },
                 { "package", aComp.value( "package", "" ) },
                 { "description", aComp.value( "description", "" ) },
                 { "stock", aComp.contains( "stock" ) ? aComp["stock"] : json() },
                 { "type", basic ? "basic" : preferred ? "preferred" : "extended" },
                 { "price_breaks", priceBreaks( aComp.value( "price", "" ) ) } };

    if( aDetails )
    {
        row["category"] = aComp.value( "category", "" );
        row["subcategory"] = aComp.value( "subcategory", "" );
    }

    return row;
}


/// The catalog's components for a search, as returned.
json query( const HTTP_GET& aGet, const std::string& aSearch, const std::string& aPackage )
{
    std::string url = std::string( CATALOG ) + "?search=" + urlEncode( aSearch );

    if( !aPackage.empty() )
        url += "&package=" + urlEncode( aPackage );

    json reply = json::parse( aGet( url ), nullptr, false );

    if( reply.is_discarded() || !reply.contains( "components" ) || !reply["components"].is_array() )
        throw TOOL_ERROR( "the parts catalog returned an unreadable reply" );

    return reply["components"];
}


int typeRank( const json& aRow )
{
    return aRow["type"] == "basic" ? 0 : aRow["type"] == "preferred" ? 1 : 2;
}


json searchParts( const HTTP_GET& aGet, const json& aArgs )
{
    std::string text = aArgs.at( "query" ).get<std::string>();
    bool        inStockOnly = aArgs.value( "in_stock_only", true );
    int         limit = std::clamp( aArgs.value( "limit", 10 ), 1, 50 );

    if( text.find_first_not_of( " \t" ) == std::string::npos )
        throw TOOL_ERROR( "search_parts: empty query" );

    json rows = json::array();

    for( const json& comp : query( aGet, text, aArgs.value( "package", "" ) ) )
    {
        json row = partRow( comp, false );

        if( inStockOnly && !( row["stock"].is_number() && row["stock"].get<long long>() > 0 ) )
            continue;

        rows.push_back( row );
    }

    std::stable_sort( rows.begin(), rows.end(),
                      []( const json& a, const json& b ) { return typeRank( a ) < typeRank( b ); } );

    size_t total = rows.size();

    if( rows.size() > static_cast<size_t>( limit ) )
        rows.erase( rows.begin() + limit, rows.end() );

    return json{ { "parts", rows }, { "matches", total } };
}


/// The one component whose LCSC number or MPN equals aKey, or null.
json exactMatch( const json& aComps, const std::string& aKey )
{
    std::string key = lower( aKey );

    for( const json& comp : aComps )
    {
        if( "c" + std::to_string( comp.at( "lcsc" ).get<long long>() ) == key || lower( comp.value( "mfr", "" ) ) == key )
            return comp;
    }

    return json();
}


json partDetails( const HTTP_GET& aGet, const json& aArgs )
{
    std::string key = aArgs.value( "lcsc", aArgs.value( "mpn", "" ) );

    if( key.empty() )
        throw TOOL_ERROR( "part_details: give lcsc or mpn" );

    json comp = exactMatch( query( aGet, key, "" ), key );

    if( comp.is_null() )
        throw TOOL_ERROR( "part_details: no part " + key + " in the catalog; try search_parts" );

    // A search by LCSC number leaves stock out; the same part found by its MPN carries it
    if( comp.value( "stock", json() ).is_null() && !comp.value( "mfr", "" ).empty() )
    {
        std::string lcsc = "C" + std::to_string( comp["lcsc"].get<long long>() );
        json        again = exactMatch( query( aGet, comp["mfr"].get<std::string>(), "" ), lcsc );

        if( !again.is_null() )
            comp = again;
    }

    json row = partRow( comp, true );

    // Best effort: the part is still useful without LCSC's extra fields
    try
    {
        json lcsc = json::parse( aGet( LCSC_DETAIL + row["lcsc"].get<std::string>() ), nullptr, false );

        if( lcsc.is_object() && lcsc.value( "result", json() ).is_object() )
        {
            const json& r = lcsc["result"];

            if( r.value( "brandNameEn", json() ).is_string() )
                row["manufacturer"] = r["brandNameEn"];

            if( r.value( "stockNumber", json() ).is_number() )
                row["lcsc_stock"] = r["stockNumber"];

            if( r.value( "pdfUrl", json() ).is_string() )
                row["datasheet_url"] = r["pdfUrl"];
        }
    }
    catch( const TOOL_ERROR& )
    {
    }

    return row;
}

} // namespace


std::string CurlHttpGet( const std::string& aUrl )
{
    KICAD_CURL_EASY easy;

    easy.SetURL( aUrl );
    easy.SetUserAgent( "PCBuddy" );
    easy.SetFollowRedirects( true );
    easy.SetTimeout( 15 );

    if( easy.Perform() != CURLE_OK )
        throw TOOL_ERROR( "the parts catalog could not be reached" );

    if( int status = easy.GetResponseStatusCode(); status >= 400 )
        throw TOOL_ERROR( "the parts catalog answered HTTP " + std::to_string( status ) );

    return easy.GetBuffer();
}


void RegisterSourcingTools( TOOL_REGISTRY& aTools, HTTP_GET aGet )
{
    auto add = [&]( const std::string& aName, const std::string& aDescription, const std::string& aSchema,
                    std::function<json( const HTTP_GET&, const json& )> aRun )
    {
        PCBUDDY_TOOL tool;

        tool.name = aName;
        tool.description = aDescription;
        tool.inputSchema = json::parse( aSchema );
        tool.background = true; // network only
        tool.run = [aName, aRun, aGet]( const json& aArgs )
        {
            try
            {
                return aRun( aGet, aArgs );
            }
            catch( const json::exception& e )
            {
                throw TOOL_ERROR( aName + ": bad arguments: " + e.what() );
            }
        };

        aTools.Register( std::move( tool ) );
    };

    add( "search_parts",
         "Search the LCSC/JLCPCB parts catalog (JLCPCB assembly stock). query is free text such as an MPN or "
         "\"10k 0402\"; package filters by exact package name (0402, SOT-23-5, LQFP-48(7x7)). Returns parts with "
         "lcsc id, mpn, package, description, stock, type (basic, preferred or extended: basic parts have no "
         "JLCPCB loading fee) and price breaks in USD, basic first. part_details adds the manufacturer. "
         "in_stock_only (default true) drops parts with no stock; limit defaults to 10, at most 50.",
         R"({"type":"object","properties":{"query":{"type":"string"},"package":{"type":"string"},)"
         R"("in_stock_only":{"type":"boolean"},"limit":{"type":"integer"}},"required":["query"]})",
         searchParts );

    add( "part_details",
         "One part of the LCSC/JLCPCB catalog by its LCSC id (C8734) or exact MPN: mpn, package, description, "
         "stock, type (basic, preferred or extended), price breaks in USD, category and subcategory, and from LCSC "
         "itself manufacturer, lcsc_stock and datasheet_url (feed that to ingest_datasheet) when it answers.",
         R"({"type":"object","properties":{"lcsc":{"type":"string"},"mpn":{"type":"string"}}})", partDetails );
}
