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
#include <pcbuddy/pcb/power_sim.h>


BOOST_AUTO_TEST_SUITE( PcbuddyPowerSim )


BOOST_AUTO_TEST_CASE( Budget )
{
    POWER_BUDGET b = PowerBudget( 12, { { "motor", 20, 0.5 }, { "mcu", 0.1, 0.01 } } );

    BOOST_CHECK_CLOSE( b.drawW, 241.2, 1e-6 );
    BOOST_CHECK_CLOSE( b.standingW, 6.12, 1e-6 );
    BOOST_REQUIRE_EQUAL( b.loadW.size(), size_t( 2 ) );
    BOOST_CHECK_CLOSE( b.loadW[0], 240, 1e-6 );
    BOOST_CHECK_THROW( PowerBudget( 12, { { "x", -1, 0 } } ), TOOL_ERROR );
}


BOOST_AUTO_TEST_CASE( SeriesChain )
{
    std::vector<SERIES_PART> parts( 2 );
    parts[0].name = "Q1";
    parts[0].ohms = 0.002;
    parts[1].name = "F1";
    parts[1].ohms = 0.005;

    SeriesDrop( 12, 20, parts );

    // 20 A through 2 mohm is 40 mV and 0.8 W
    BOOST_CHECK_CLOSE( parts[0].dropV, 0.04, 1e-6 );
    BOOST_CHECK_CLOSE( parts[0].powerW, 0.8, 1e-6 );
    BOOST_CHECK_CLOSE( parts[0].voltsAfter, 11.96, 1e-6 );
    BOOST_CHECK_CLOSE( parts[1].voltsAfter, 11.86, 1e-6 );
}


BOOST_AUTO_TEST_CASE( Tools )
{
    TOOL_REGISTRY tools;
    RegisterPowerSimTools( tools );

    nlohmann::json out = tools.Find( "series_drop" )->run( { { "volts", 12 },
                                                            { "amps", 20 },
                                                            { "parts", { { { "name", "Q1" }, { "ohms", 0.002 } } } } } );
    BOOST_CHECK_CLOSE( out.at( "parts" ).at( 0 ).at( "drop_mv" ).get<double>(), 40, 1e-6 );
    BOOST_CHECK_THROW( tools.Find( "series_drop" )->run( { { "volts", 12 } } ), TOOL_ERROR );

    out = tools.Find( "power_budget" )->run( { { "volts", 5 }, { "loads", { { { "name", "a" }, { "amps", 2 } } } } } );
    BOOST_CHECK_CLOSE( out.at( "draw_w" ).get<double>(), 10, 1e-6 );
}


BOOST_AUTO_TEST_SUITE_END()
