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
#include <pcbuddy/core/web_tools.h>

#include <wx/utils.h>

#include <filesystem>

namespace fs = std::filesystem;
using json = nlohmann::json;


namespace
{

// Two results and an ad, as DuckDuckGo lite serves them
const char* RESULTS = R"(<table>
<tr><td><a rel="nofollow" href="//duckduckgo.com/l/?uddg=https%3A%2F%2Fwww.ti.com%2Fproduct%2FTPS62162&amp;rut=8d" class='result-link'>TPS62162 data sheet | TI.com</a></td></tr>
<tr><td class='result-snippet'>
  TI&#x27;s <b>TPS62162</b> is a 3V-17V 1A Step-Down Converter.
</td></tr>
<tr><td><a rel="nofollow" href="https://duckduckgo.com/y.js?ad=1" class='result-link'>Buy parts</a></td></tr>
<tr><td><a rel="nofollow" href="//duckduckgo.com/l/?uddg=https%3A%2F%2Fexample.com%2Fan%3Fx%3D1" class='result-link'>App note</a></td></tr>
</table>)";


struct WEB_FIXTURE
{
    WEB_FIXTURE()
    {
        dir = fs::temp_directory_path() / ( "pcbuddy_web_" + std::to_string( wxGetProcessId() ) );
        fs::remove_all( dir );
        fs::create_directories( dir / "project" );

        RegisterWebTools( tools,
                          [this]( const std::string& aUrl )
                          {
                              urls.push_back( aUrl );
                              return body;
                          } );
        RegisterLessonTools( tools, dir / "project", dir / "config" / "lessons.md" );
    }

    ~WEB_FIXTURE() { fs::remove_all( dir ); }

    json run( const std::string& aTool, const json& aArgs ) { return tools.Find( aTool )->run( aArgs ); }

    fs::path                 dir;
    TOOL_REGISTRY            tools;
    std::vector<std::string> urls;
    std::string              body;
};

} // namespace


BOOST_FIXTURE_TEST_SUITE( WebTools, WEB_FIXTURE )


BOOST_AUTO_TEST_CASE( ParsesDuckDuckGoLite )
{
    json r = ParseSearchResults( RESULTS, 10 );

    BOOST_REQUIRE_EQUAL( r.size(), 2u ); // the ad is dropped
    BOOST_CHECK_EQUAL( r[0]["url"], "https://www.ti.com/product/TPS62162" );
    BOOST_CHECK_EQUAL( r[0]["title"], "TPS62162 data sheet | TI.com" );
    BOOST_CHECK_EQUAL( r[0]["snippet"], "TI's TPS62162 is a 3V-17V 1A Step-Down Converter." );
    BOOST_CHECK_EQUAL( r[1]["url"], "https://example.com/an?x=1" );
    BOOST_CHECK_EQUAL( r[1]["snippet"], "" );

    BOOST_CHECK_EQUAL( ParseSearchResults( RESULTS, 1 ).size(), 1u );
    BOOST_CHECK( ParseSearchResults( "<html>no results</html>", 5 ).empty() );
}


BOOST_AUTO_TEST_CASE( SearchEncodesQueryAndRunsInBackground )
{
    body = RESULTS;
    json r = run( "web_search", { { "query", "ESP32-S3 strapping & boot" } } );

    BOOST_REQUIRE_EQUAL( urls.size(), 1u );
    BOOST_CHECK_EQUAL( urls[0], "https://lite.duckduckgo.com/lite/?q=ESP32-S3+strapping+%26+boot" );
    BOOST_CHECK_EQUAL( r["results"].size(), 2u );
    BOOST_CHECK( tools.Find( "web_search" )->background );
    BOOST_CHECK( !tools.Find( "web_search" )->edits );
    BOOST_CHECK_THROW( run( "web_search", { { "query", "  " } } ), TOOL_ERROR );
}


BOOST_AUTO_TEST_CASE( FetchPageGivesTextInPages )
{
    body = "<html><head><title>x</title><style>p{}</style></head><body><script>var a=1;</script>"
           "<h1>Layout</h1><p>Keep the&nbsp;loop   small.</p><p>Use 10 &micro;F.</p></body></html>";

    json r = run( "fetch_page", { { "url", "https://example.com/an" } } );
    BOOST_CHECK_EQUAL( r["text"], "Layout\nKeep the loop small.\nUse 10 uF.\n" );
    BOOST_CHECK( r["next_offset"].is_null() );

    body = std::string( "<p>" ) + std::string( 1500, 'a' ) + "</p>";
    r = run( "fetch_page", { { "url", "https://example.com/long" }, { "max_chars", 500 } } );
    BOOST_CHECK_EQUAL( r["text"].get<std::string>().size(), 500u );
    BOOST_CHECK_EQUAL( r["next_offset"], 500 );

    body = "%PDF-1.7";
    BOOST_CHECK_THROW( run( "fetch_page", { { "url", "https://example.com/ds.pdf" } } ), TOOL_ERROR );
    BOOST_CHECK_THROW( run( "fetch_page", { { "url", "file:///etc/passwd" } } ), TOOL_ERROR );
}


BOOST_AUTO_TEST_CASE( LessonsAreSavedOnceAndLoaded )
{
    BOOST_CHECK( LoadLessons( dir / "project", dir / "config" / "lessons.md" ).empty() );

    BOOST_CHECK_EQUAL( run( "save_lesson", { { "lesson", "Check the pad side before routing." } } )["saved"], true );
    BOOST_CHECK_EQUAL( run( "save_lesson", { { "lesson", "check the pad side before routing." } } )["saved"],
                       false );
    run( "save_lesson", { { "lesson", "USB D+/D- on this board are 90 ohm." }, { "scope", "project" } } );

    BOOST_CHECK( fs::exists( dir / "project" / ".pcbuddy" / "lessons.md" ) );

    std::string all = LoadLessons( dir / "project", dir / "config" / "lessons.md" );
    BOOST_CHECK( all.find( "- Check the pad side before routing." ) != std::string::npos );
    BOOST_CHECK( all.find( "## For this project" ) != std::string::npos );
    BOOST_CHECK( all.find( "90 ohm" ) > all.find( "pad side" ) ); // global first

    BOOST_CHECK_THROW( run( "save_lesson", { { "lesson", std::string( 500, 'x' ) } } ), TOOL_ERROR );
    BOOST_CHECK_THROW( run( "save_lesson", { { "lesson", "x" }, { "scope", "team" } } ), TOOL_ERROR );
}


BOOST_AUTO_TEST_CASE( LessonsKeepTheNewestHundred )
{
    for( int i = 0; i < 105; ++i )
        run( "save_lesson", { { "lesson", "Rule number " + std::to_string( i ) + "." } } );

    std::string all = LoadLessons( {}, dir / "config" / "lessons.md" );
    BOOST_CHECK( all.find( "Rule number 4." ) == std::string::npos );
    BOOST_CHECK( all.find( "Rule number 5." ) != std::string::npos );
    BOOST_CHECK( all.find( "Rule number 104." ) != std::string::npos );
}


BOOST_AUTO_TEST_SUITE_END()
