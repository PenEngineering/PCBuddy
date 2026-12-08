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


// Questions the agent would ask, each with a rule that answers it: ranking must keep finding them
BOOST_AUTO_TEST_CASE( FindsTheRuleForTypicalQuestions )
{
    const std::vector<std::pair<std::string, std::string>> cases = {
        { "where to place decoupling capacitor for IC power pin", "dec-cap-per-ic" },
        { "how many capacitors per supply pin", "dec-two-caps-min" },
        { "mixing capacitor values anti-resonance", "dec-same-value" },
        { "usb differential pair impedance", "usb-diff-impedance" },
        { "usb c connector cc resistors", "usb-c-cc-pulldown" },
        { "esd protection placement on usb connector", "usb-esd-at-connector" },
        { "where to put the TVS diode", "esd-tvs-near-connector" },
        { "crystal load capacitor value", "xtal-load-cap-formula" },
        { "can I route signals under the crystal", "xtal-no-signals-below" },
        { "buck converter input capacitor placement", "psu-hot-loop-input-cap" },
        { "switching node copper area", "psu-switch-node-copper" },
        { "feedback trace routing for switching regulator", "psu-feedback-keepout" },
        { "choose inductor value for buck converter", "psu-inductor-ripple-ratio" },
        { "mosfet gate resistor", "psu-gate-resistor" },
        { "trace width for 2 A current", "ipc-current-table-1oz" },
        { "clearance for 230V mains", "ipc-spacing-table-highv" },
        { "minimum trace and space at JLCPCB", "jlc-trace-space-1oz" },
        { "thermal vias under exposed pad", "therm-via-array" },
        { "should I split analog and digital ground", "emc-solid-ground" },
        { "AGND DGND pins of ADC", "ms-separate-grounds-pins" },
        { "i2c pull-up resistor value", "i2c-pullup-max" },
        { "rs485 termination resistor", "rs485-termination" },
        { "antenna keepout for ESP32 module", "esp-antenna-keepout" },
        { "ESP32 strapping pins", "esp-strapping" },
        { "50 ohm RF trace to antenna", "rf-line-gcpw" },
        { "series termination for clock signal", "dig-clock-series-r" },
        { "trace crossing a split in the plane", "pair-no-plane-crossing" },
        { "layer order for a 4 layer board", "stack-4layer-order" },
        { "ethernet MDI pair routing", "eth-mdi-pairs" },
        { "relay coil flyback diode", "emc-inductive-clamp" },
        { "unused microcontroller pins", "emc-unused-pins" },
        { "crosstalk spacing between traces", "nc-spacing-2w" },
        { "op amp driving capacitive load oscillates", "ap-cap-load-isolation" },
        { "via current capacity", "ipc-via-current" },
        { "my regulator gets hot, how much copper do I need", "therm-copper-area" },
        { "protecting a button input that goes off board from zaps", "esd-series-clamp" },
        { "emissions from the cables", "emc-cm-radiation" },
        { "ringing on a long SPI clock line", "dig-series-termination" },
        { "noisy ADC readings on a microcontroller", "esp-adc-filter" },
        { "board does not start, boot mode pins", "esp-strapping" },
        { "how far apart should the D+ and D- pair be from other signals", "usb-3w-spacing" },
        { "plugging in the power cable causes a voltage spike", "psu-input-ceramic-overshoot" },
        { "quartz oscillator not starting", "xtal-safety-factor" },
        { "measuring a small voltage across a shunt resistor", "gnd-kelvin-sense" },
        { "can I run copper pour on unused areas", "place-fill-unused" },
        { "where does the return current go at high frequency", "gnd-plane" },
        { "can capacitors for a regulator be low ESR ceramic", "psu-ldo-cap-esr" },
        { "long i2c wires to a sensor", "i2c-wiring-long" },
        { "how close can components be to the board edge", "jlc-edge-clearance" },
        { "test points on high speed signals", "usb-no-stubs-testpoints" },
    };

    TOOL_REGISTRY tools;
    RegisterGuidelineTool( tools );
    const PCBUDDY_TOOL* tool = tools.Find( "lookup_guideline" );
    size_t              found = 0;

    for( const auto& [query, id] : cases )
    {
        bool hit = false;

        const nlohmann::json result = tool->run( { { "query", query } } );

        for( const nlohmann::json& m : result["matches"] )
            hit |= m["id"] == id;

        found += hit;

        if( !hit )
            BOOST_TEST_MESSAGE( "missed " << id << " for: " << query );
    }

    BOOST_TEST_MESSAGE( "found " << found << " of " << cases.size() );
    BOOST_CHECK_GE( found, cases.size() * 9 / 10 );
}


BOOST_AUTO_TEST_SUITE_END()
