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

#include <boost/test/unit_test.hpp>

#include <pcbuddy/core/api_key.h>
#include <pcbuddy/core/provider_store.h>
#include <pcbuddy/llm/llm_client.h>

#include <cstdlib>
#include <filesystem>
#include <fstream>


BOOST_AUTO_TEST_SUITE( ProviderStoreTests )


BOOST_AUTO_TEST_CASE( MissingFileGivesBuiltIns )
{
    PROVIDER_SETTINGS s = LoadProviderSettings( "/nonexistent/pcbuddy/providers.json" );

    BOOST_REQUIRE_EQUAL( s.providers.size(), 2u );
    BOOST_CHECK_EQUAL( s.providers[0].id, "anthropic" );
    BOOST_CHECK_EQUAL( s.providers[1].id, "deepseek" );
    BOOST_CHECK_EQUAL( s.selectedId, "anthropic" );
    BOOST_CHECK_EQUAL( s.selectedModel, s.providers[0].model );
}


BOOST_AUTO_TEST_CASE( CustomProviderAndSelectionRoundTrip )
{
    std::filesystem::path file = std::filesystem::temp_directory_path() / "pcbuddy_providers_test.json";

    PROVIDER_SETTINGS s = LoadProviderSettings( file );
    s.providers.push_back( PROVIDER{ "ollama", "http://localhost:11434", "qwen3", "Ollama", { "qwen3", "llama4" } } );
    s.selectedId = "ollama";
    s.selectedModel = "llama4";
    BOOST_REQUIRE( SaveProviderSettings( file, s ) );

    PROVIDER_SETTINGS back = LoadProviderSettings( file );
    BOOST_REQUIRE_EQUAL( back.providers.size(), 3u );
    BOOST_CHECK_EQUAL( back.providers[2].baseUrl, "http://localhost:11434" );
    BOOST_CHECK_EQUAL( back.providers[2].models.size(), 2u );
    BOOST_CHECK_EQUAL( back.selectedId, "ollama" );
    BOOST_CHECK_EQUAL( back.selectedModel, "llama4" );
    std::filesystem::remove( file );
}


BOOST_AUTO_TEST_CASE( CorruptFileFallsBackToBuiltIns )
{
    std::filesystem::path file = std::filesystem::temp_directory_path() / "pcbuddy_providers_bad.json";
    std::ofstream( file ) << "{ not json";

    BOOST_CHECK_EQUAL( LoadProviderSettings( file ).providers.size(), 2u );
    std::filesystem::remove( file );
}


BOOST_AUTO_TEST_CASE( SelectionOfRemovedProviderFallsBack )
{
    std::filesystem::path file = std::filesystem::temp_directory_path() / "pcbuddy_providers_gone.json";
    std::ofstream( file ) << R"({"providers":[{"id":"x","baseUrl":"http://x","model":"m"}],"selected":{"id":"gone","model":"q"}})";

    PROVIDER_SETTINGS s = LoadProviderSettings( file );
    BOOST_CHECK_EQUAL( s.selectedId, "x" );
    BOOST_CHECK_EQUAL( s.selectedModel, "m" );
    std::filesystem::remove( file );
}


BOOST_AUTO_TEST_CASE( EmptyProviderListFallsBackToBuiltIns )
{
    std::filesystem::path file = std::filesystem::temp_directory_path() / "pcbuddy_providers_empty.json";
    std::ofstream( file ) << R"({"providers":[]})";

    BOOST_CHECK_EQUAL( LoadProviderSettings( file ).providers.size(), 2u );
    std::filesystem::remove( file );
}


BOOST_AUTO_TEST_CASE( ApiKeyEnvNameFollowsProviderId )
{
    setenv( "MY_HOST_API_KEY", "k", 1 );
    BOOST_CHECK_EQUAL( ResolveApiKey( "my-host", nullptr ), "k" );
    unsetenv( "MY_HOST_API_KEY" );
}


// Sends "hi" to the saved provider with its saved key.  Skipped unless PCBUDDY_LIVE=1.
BOOST_AUTO_TEST_CASE( LiveHiToSelectedProvider )
{
    if( !std::getenv( "PCBUDDY_LIVE" ) )
        return;

    std::filesystem::path dir = std::filesystem::path( std::getenv( "HOME" ) ) / ".config/kicad/10.99/pcbuddy";
    PROVIDER_SETTINGS     s = LoadProviderSettings( ( dir / "providers.json" ).string() );
    PROVIDER              p = GetProvider( s.selectedId );

    for( const PROVIDER& q : s.providers )
        if( q.id == s.selectedId )
            p = q;

    std::string key = ResolveApiKey( p.id, [&]( const std::string& id )
            {
                std::ifstream f( dir / "keys" / id );
                std::string   line;
                std::getline( f, line );
                return line;
            } );

    BOOST_TEST_MESSAGE( p.id << " " << p.baseUrl << " model=" << s.selectedModel << " keylen=" << key.size() );

    p.model = s.selectedModel;
    LLM_CLIENT   client( p, key );
    LLM_EVENTS   ev;
    std::string  text, err;
    std::atomic<bool> cancel( false );
    ev.onText = [&]( const std::string& t ) { text += t; };

    nlohmann::json req = { { "model", p.model }, { "max_tokens", 64 },
                           { "messages", { { { "role", "user" }, { "content", "hi" } } } } };
    bool ok = client.Stream( req, ev, cancel, err );

    BOOST_TEST_MESSAGE( "ok=" << ok << " err=" << err << " text=" << text );
    BOOST_CHECK( ok );
}


BOOST_AUTO_TEST_SUITE_END()
