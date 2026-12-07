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



#include "tools_fixture.h"


namespace
{

const std::set<int> DRC_CODES = { DRCE_CLEARANCE, DRCE_SHORTING_ITEMS, DRCE_TRACKS_CROSSING, DRCE_HOLE_CLEARANCE };

} // namespace


BOOST_FIXTURE_TEST_SUITE( RoutingAcceptance, TOOLS_FIXTURE )


/// Two free pads joined with tool calls only; the full DRC, zones refilled, finds nothing new.
BOOST_AUTO_TEST_CASE( RouteShortNetClean )
{
    NETINFO_ITEM* n = newNet( wxS( "TEST_N" ) );

    addPart( wxS( "R98" ), wxS( "1k" ), VECTOR2I( mm( OX ), mm( OY ) ), { { "1", n, "passive", { 0, 0 } } } );
    addPart( wxS( "R99" ), wxS( "1k" ), VECTOR2I( mm( OX + 10 ), mm( OY + 4 ) ), { { "1", n, "passive", { 0, 0 } } } );

    auto baseline = DrcViolations( DRC_CODES );

    auto track = [&]( const char* aLayer, double aX0, double aY0, double aX1, double aY1 )
    {
        return call( "draw_track", { { "net", "TEST_N" }, { "layer", aLayer }, { "width_mm", 0.25 }, { "snap_45", false },
                                     { "points", { pt( OX + aX0, OY + aY0 ), pt( OX + aX1, OY + aY1 ) } } } );
    };

    auto via = [&]( double aX, double aY )
    {
        return call( "place_via", { { "net", "TEST_N" }, { "x_mm", OX + aX }, { "y_mm", OY + aY } } );
    };

    nlohmann::json reports[] = { track( "F.Cu", 0, 0, 3, 0 ), via( 3, 0 ), track( "B.Cu", 3, 0, 7, 4 ), via( 7, 4 ),
                                 track( "F.Cu", 7, 4, 10, 4 ) };

    for( const nlohmann::json& r : reports )
        BOOST_CHECK_MESSAGE( r["violations"].empty(), r.dump() );

    BOOST_CHECK_MESSAGE( !reports[4]["newly_connected"].empty(), reports[4].dump() );

    for( const auto& v : DrcViolations( DRC_CODES ) )
        BOOST_CHECK_MESSAGE( baseline.count( v ), "new DRC error code " << std::get<0>( v ) );
}


/// A violation the AI draws on purpose is drawn, reported by the tool, and seen by the full DRC.
BOOST_AUTO_TEST_CASE( DeliberateViolationInDrc )
{
    NETINFO_ITEM* a = newNet( wxS( "TEST_A" ) );
    newNet( wxS( "TEST_B" ) );
    addPart( wxS( "R98" ), wxS( "1k" ), VECTOR2I( mm( OX ), mm( OY ) ), { { "1", a, "passive", { 0, 0 } } } );

    nlohmann::json report = call( "draw_track", { { "net", "TEST_B" }, { "layer", "F.Cu" }, { "width_mm", 0.25 },
                                                  { "snap_45", false },
                                                  { "points", { pt( OX - 3, OY + 0.475 ), pt( OX + 3, OY + 0.475 ) } } } );

    BOOST_REQUIRE( !report["ids"].empty() );

    KIID track( report["ids"][0].get<std::string>() );
    auto reported = std::find_if( report["violations"].begin(), report["violations"].end(),
                                  []( const nlohmann::json& v ) { return v["kind"] == "clearance"; } );

    BOOST_CHECK( reported != report["violations"].end() );

    bool inDrc = false;

    for( const auto& v : DrcViolations( DRC_CODES ) )
        inDrc |= std::get<0>( v ) == DRCE_CLEARANCE && ( std::get<1>( v ) == track || std::get<2>( v ) == track );

    BOOST_CHECK( inDrc );
}


BOOST_AUTO_TEST_SUITE_END()
