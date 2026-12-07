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
#include <pcbuddy/core/chat_store.h>

#include <cstdlib>


namespace
{

struct TMP_DIR
{
    TMP_DIR()
    {
        path = std::filesystem::temp_directory_path() / "pcbuddy_chat_store_test";
        std::filesystem::remove_all( path );
    }

    ~TMP_DIR() { std::filesystem::remove_all( path ); }

    std::filesystem::path path;
};

} // namespace


BOOST_FIXTURE_TEST_SUITE( ChatStoreTests, TMP_DIR )


BOOST_AUTO_TEST_CASE( ChatStoreRoundTrip )
{
    nlohmann::json msgs = nlohmann::json::array(
            { { { "role", "user" }, { "content", "héllo Привет" } },
              { { "role", "assistant" }, { "content", nlohmann::json::array( { { { "type", "text" }, { "text", "hi" } } } ) } } } );

    BOOST_REQUIRE( CHAT_STORE::Save( path / ".pcbuddy" / "chat.json", msgs ) );
    BOOST_CHECK_EQUAL( CHAT_STORE::Load( path / ".pcbuddy" / "chat.json" ), msgs );
    BOOST_CHECK( !std::filesystem::exists( path / ".pcbuddy" / "chat.json.tmp" ) );
}


BOOST_AUTO_TEST_CASE( ChatStoreIgnoresCorruptFile )
{
    std::filesystem::create_directories( path );
    std::ofstream( path / "chat.json" ) << "{not json";

    std::string warning;
    nlohmann::json loaded = CHAT_STORE::Load( path / "chat.json", &warning );

    BOOST_CHECK( loaded.is_array() );
    BOOST_CHECK( loaded.empty() );
    BOOST_CHECK( !warning.empty() );
}


BOOST_AUTO_TEST_CASE( ChatStoreMissingFileIsEmptyWithoutWarning )
{
    std::string warning;

    BOOST_CHECK( CHAT_STORE::Load( path / "nope.json", &warning ).empty() );
    BOOST_CHECK( warning.empty() );
}


namespace
{

nlohmann::json imageMessage( const std::string& aData )
{
    return { { "role", "user" },
             { "content", nlohmann::json::array( { { { "type", "text" }, { "text", "what is this?" } },
                                                   { { "type", "image" },
                                                     { "source", { { "type", "base64" },
                                                                   { "media_type", "image/png" },
                                                                   { "data", aData } } } } } ) } };
}

} // namespace


BOOST_AUTO_TEST_CASE( ReplayShowsImageAsPlaceholder )
{
    nlohmann::json msgs = nlohmann::json::array( { imageMessage( "AAAA" ) } );
    auto           shown = CHAT_STORE::Replay( msgs );

    BOOST_REQUIRE_EQUAL( shown.size(), 1u );
    BOOST_CHECK_EQUAL( shown[0].first, "user" );
    BOOST_CHECK_EQUAL( shown[0].second, "what is this? [image]" );

    // A picture sent alone, and a malformed image block, must not crash
    msgs.push_back( { { "role", "user" },
                      { "content", nlohmann::json::array( { { { "type", "image" } }, "junk", { { "type", "image" } } } ) } } );
    shown = CHAT_STORE::Replay( msgs );

    BOOST_REQUIRE_EQUAL( shown.size(), 2u );
    BOOST_CHECK_EQUAL( shown[1].second, "[image] [image]" );
}


BOOST_AUTO_TEST_CASE( LastModeIsTheNewestMessagesNote )
{
    auto said = []( const char* aNote )
    {
        return nlohmann::json{ { "role", "user" },
                               { "content", nlohmann::json::array( { { { "type", "text" }, { "text", "hi" } },
                                                                     { { "type", "text" }, { "text", aNote } } } ) } };
    };

    nlohmann::json msgs = nlohmann::json::array();
    BOOST_CHECK_EQUAL( CHAT_STORE::LastMode( msgs ), -1 );

    msgs.push_back( said( "[Mode: Auto. Your edits apply at once.]" ) );
    msgs.push_back( { { "role", "assistant" }, { "content", nlohmann::json::array( { { { "type", "text" }, { "text", "ok" } } } ) } } );
    BOOST_CHECK_EQUAL( CHAT_STORE::LastMode( msgs ), 2 );

    msgs.push_back( said( "[Mode: Plan. Read and answer only; tools that edit are refused.]" ) );
    BOOST_CHECK_EQUAL( CHAT_STORE::LastMode( msgs ), 0 );
}


BOOST_AUTO_TEST_CASE( SmallImageIsStoredLargeOneBecomesPlaceholder )
{
    const std::string small( 1000, 'A' );
    const std::string big( CHAT_STORE::MAX_STORED_IMAGE + 1, 'A' );
    nlohmann::json    msgs = nlohmann::json::array( { imageMessage( small ), imageMessage( big ) } );

    BOOST_REQUIRE( CHAT_STORE::Save( path / "chat.json", msgs ) );

    nlohmann::json loaded = CHAT_STORE::Load( path / "chat.json" );

    BOOST_REQUIRE_EQUAL( loaded.size(), 2u );
    BOOST_CHECK_EQUAL( loaded[0], msgs[0] );
    BOOST_CHECK_EQUAL( loaded[1]["content"][1], ( nlohmann::json{ { "type", "text" }, { "text", "[image]" } } ) );
    BOOST_CHECK_EQUAL( loaded[1]["content"][0], msgs[1]["content"][0] );

    // The saved placeholder reads back as the same line the picture showed
    BOOST_CHECK_EQUAL( CHAT_STORE::Replay( loaded )[1].second, "what is this? [image]" );
    BOOST_CHECK_EQUAL( CHAT_STORE::Title( loaded ), "what is this? [image]" );

    // Saving must not change the messages in memory
    BOOST_CHECK_EQUAL( msgs[1]["content"][1]["source"]["data"].get<std::string>().size(), big.size() );
}


BOOST_AUTO_TEST_CASE( SettingsEnvOverridesSecret )
{
    auto secret = []( const std::string& p ) { return "stored-" + p; };

    setenv( "DEEPSEEK_API_KEY", "from-env", 1 );
    BOOST_CHECK_EQUAL( ResolveApiKey( "deepseek", secret ), "from-env" );

    unsetenv( "DEEPSEEK_API_KEY" );
    BOOST_CHECK_EQUAL( ResolveApiKey( "deepseek", secret ), "stored-deepseek" );
    BOOST_CHECK_EQUAL( ResolveApiKey( "deepseek", nullptr ), "" );
}


BOOST_AUTO_TEST_SUITE_END()
