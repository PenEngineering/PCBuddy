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

#include <pcbuddy/agent/tool_registry.h>
#include <pcbuddy/core/guideline_lookup.h>

#include <paths.h>

#include <filesystem>
#include <fstream>


BOOST_AUTO_TEST_SUITE( GuidelineLookup )


BOOST_AUTO_TEST_CASE( DecouplingReturnsDecouplingRules )
{
    TOOL_REGISTRY tools;
    RegisterGuidelineTool( tools );

    const PCBUDDY_TOOL* tool = tools.Find( "lookup_guideline" );
    BOOST_REQUIRE( tool );

    nlohmann::json result = tool->run( { { "query", "decoupling" } } );

    BOOST_REQUIRE( !result["matches"].empty() );
    BOOST_CHECK_LE( result["matches"].size(), 5u );

    for( const nlohmann::json& m : result["matches"] )
        BOOST_CHECK_EQUAL( m["id"].get<std::string>().rfind( "dec-", 0 ), 0u );
}


BOOST_AUTO_TEST_CASE( GibberishReturnsNothing )
{
    TOOL_REGISTRY tools;
    RegisterGuidelineTool( tools );

    nlohmann::json result = tools.Find( "lookup_guideline" )->run( { { "query", "qzxjv wplk" } } );

    BOOST_CHECK( result["matches"].empty() );
}


// An installed app reads its knowledge from the stock data folder (the build root here)
BOOST_AUTO_TEST_CASE( ReadsFromStockDataFolder )
{
    std::filesystem::path root( PATHS::GetStockDataPath().fn_str().data() );
    std::filesystem::create_directories( root / "pcbuddy" / "knowledge" );
    std::ofstream( root / "pcbuddy" / "knowledge" / "zz.md" ) << "# Installed\n- **id** zz-installed: qzxinstalled rule.\n";

    TOOL_REGISTRY tools;
    RegisterGuidelineTool( tools );
    nlohmann::json result = tools.Find( "lookup_guideline" )->run( { { "query", "qzxinstalled" } } );

    std::filesystem::remove_all( root / "pcbuddy" / "knowledge" );

    BOOST_REQUIRE_EQUAL( result["matches"].size(), 1u );
    BOOST_CHECK_EQUAL( result["matches"][0]["id"], "zz-installed" );
}


BOOST_AUTO_TEST_SUITE_END()
