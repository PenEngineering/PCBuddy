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

#include "akira_fixture.h"

#include <board_commit.h>
#include <netinfo.h>
#include <pcb_track.h>
#include <project/net_settings.h>

#include <pcbuddy/agent/tool_registry.h>
#include <pcbuddy/core/proposal.h>
#include <pcbuddy/pcb/pcb_tools.h>
#include <pcbuddy/pcb/rules_edit_tools.h>

using json = nlohmann::json;


namespace
{

struct RULES_EDIT_FIXTURE : AKIRA_BOARD
{
    RULES_EDIT_FIXTURE()
    {
        m_session.board = m_board.get();
        RegisterRulesEditTools( m_tools, m_session );
    }

    json call( const std::string& aName, const json& aArgs = json::object() )
    {
        const PCBUDDY_TOOL* tool = m_tools.Find( aName );
        BOOST_REQUIRE_MESSAGE( tool, "no tool " << aName );
        return tool->run( aArgs );
    }

    NETCLASS* netSettingsClass( const wxString& aName )
    {
        auto& classes = m_board->GetDesignSettings().m_NetSettings->GetNetclasses();
        auto  it = classes.find( aName );

        return it == classes.end() ? nullptr : it->second.get();
    }

    /// The tool must throw a TOOL_ERROR.
    void fails( const std::string& aName, const json& aArgs )
    {
        BOOST_CHECK_THROW( call( aName, aArgs ), TOOL_ERROR );
    }

    TOOL_REGISTRY    m_tools;
    PCB_EDIT_SESSION m_session;
};

} // namespace


BOOST_FIXTURE_TEST_SUITE( RulesEditTools, RULES_EDIT_FIXTURE )


BOOST_AUTO_TEST_CASE( ListNetClassesStartsWithDefault )
{
    json list = call( "list_net_classes" )["net_classes"];

    BOOST_REQUIRE( !list.empty() );
    BOOST_CHECK_EQUAL( list[0]["name"], "Default" );
    BOOST_CHECK( list[0]["track_width_mm"].is_number() );
}


BOOST_AUTO_TEST_CASE( SetNetClassCreatesAndEdits )
{
    json r = call( "set_net_class", { { "name", "PCBUDDY_PWR" }, { "track_width_mm", 0.5 }, { "clearance_mm", 0.25 } } );

    BOOST_CHECK( r["created"].get<bool>() );
    BOOST_CHECK_CLOSE( r["net_class"]["track_width_mm"].get<double>(), 0.5, 1e-6 );
    BOOST_CHECK( r["net_class"]["via_drill_mm"].is_null() );

    json e = call( "set_net_class", { { "name", "PCBUDDY_PWR" }, { "via_diameter_mm", 0.8 }, { "via_drill_mm", 0.4 } } );

    BOOST_CHECK( !e["created"].get<bool>() );
    BOOST_CHECK_CLOSE( e["previous"]["track_width_mm"].get<double>(), 0.5, 1e-6 );
    BOOST_CHECK_CLOSE( e["net_class"]["track_width_mm"].get<double>(), 0.5, 1e-6 );

    NETCLASS* nc = netSettingsClass( "PCBUDDY_PWR" );
    BOOST_REQUIRE( nc );
    BOOST_CHECK_EQUAL( nc->GetViaDiameter(), pcbIUScale.mmToIU( 0.8 ) );
}


BOOST_AUTO_TEST_CASE( SetNetClassBadArgumentsChangeNothing )
{
    call( "set_net_class", { { "name", "PCBUDDY_PWR" }, { "track_width_mm", 0.5 } } );

    fails( "set_net_class", { { "name", "PCBUDDY_PWR" } } );
    fails( "set_net_class", { { "name", "PCBUDDY_PWR" }, { "track_width_mm", -1 } } );
    fails( "set_net_class", { { "name", "PCBUDDY_PWR" }, { "track_width_mm", 0.9 }, { "clearance_mm", 500 } } );
    fails( "set_net_class", { { "name", "PCBUDDY_PWR" }, { "via_diameter_mm", 0.4 }, { "via_drill_mm", 0.5 } } );
    fails( "set_net_class", { { "name", "" }, { "track_width_mm", 0.3 } } );
    fails( "set_net_class", { { "track_width_mm", 0.3 } } );

    BOOST_CHECK_EQUAL( netSettingsClass( "PCBUDDY_PWR" )->GetTrackWidth(), pcbIUScale.mmToIU( 0.5 ) );
    BOOST_CHECK( !netSettingsClass( "PCBUDDY_PWR" )->HasViaDrill() );
}


BOOST_AUTO_TEST_CASE( SetNetClassCanBeRevertedFromPrevious )
{
    NETCLASS* def = m_board->GetDesignSettings().m_NetSettings->GetDefaultNetclass().get();
    int       before = def->GetClearance();

    json r = call( "set_net_class", { { "name", "Default" }, { "clearance_mm", 0.33 } } );
    BOOST_CHECK_EQUAL( def->GetClearance(), pcbIUScale.mmToIU( 0.33 ) );

    call( "set_net_class", { { "name", "Default" }, { "clearance_mm", r["previous"]["clearance_mm"] } } );
    BOOST_CHECK_EQUAL( def->GetClearance(), before );
}


/// Every change the settings tools can make, on a fresh board: an existing class edited twice, a new
/// class, a pattern assignment to it, a design rule and a stackup layer.
void changeEverySetting( RULES_EDIT_FIXTURE& aF )
{
    aF.call( "set_net_class", { { "name", "Default" }, { "clearance_mm", 0.33 } } );
    aF.call( "set_net_class", { { "name", "Default" }, { "clearance_mm", 0.34 } } );
    aF.call( "set_net_class", { { "name", "PCBUDDY_PWR" }, { "track_width_mm", 0.5 } } );
    aF.call( "assign_net_class", { { "class", "PCBUDDY_PWR" }, { "pattern", "*GND*" } } );
    aF.call( "set_design_rules", { { "min_clearance_mm", 0.17 } } );
    aF.call( "set_stackup_layer", { { "layer", "F.Cu" }, { "thickness_mm", 0.07 } } );
}


bool hasPatternFor( BOARD& aBoard, const wxString& aClass )
{
    for( const auto& [matcher, name] : aBoard.GetDesignSettings().m_NetSettings->GetNetclassPatternAssignments() )
    {
        if( name == aClass )
            return true;
    }

    return false;
}


BOOST_AUTO_TEST_CASE( SetCopperLayersAndReject )
{
    PROPOSAL proposal( { []( const KIID& ) -> EDA_ITEM* { return nullptr; }, []( EDA_ITEM*, EDA_ITEM* ) {} } );

    m_session.proposal = &proposal;
    m_session.settings = &proposal.Settings();

    json      before = call( "get_stackup" );
    const int count = before["copper_layers"].get<int>();

    call( "set_copper_layers", { { "count", count + 2 } } );

    BOOST_CHECK_EQUAL( m_board->GetCopperLayerCount(), count + 2 );
    BOOST_CHECK( call( "get_stackup" )["stackup_defined"].get<bool>() );

    BOARD_COMMIT commit( &m_toolMgr, true, false );
    proposal.RejectAll( commit );

    BOOST_CHECK_EQUAL( call( "get_stackup" ), before );
}


BOOST_AUTO_TEST_CASE( ManualRejectRestoresSettings )
{
    PROPOSAL proposal( { []( const KIID& ) -> EDA_ITEM* { return nullptr; }, []( EDA_ITEM*, EDA_ITEM* ) {} } );
    int      modified = 0;

    m_session.proposal = &proposal;
    m_session.settings = &proposal.Settings();
    m_session.modified = [&]() { ++modified; };

    NETCLASS* def = m_board->GetDesignSettings().m_NetSettings->GetDefaultNetclass().get();
    int       clearance = def->GetClearance();
    json      rules = call( "get_design_rules" );
    json      stackup = call( "get_stackup" );

    changeEverySetting( *this );

    // One row per class, assignment, rule and stackup layer; the two Default edits share theirs
    std::vector<std::pair<std::string, std::string>> rows = proposal.Summary();
    std::set<std::string>                            labels;

    for( const auto& [id, label] : rows )
        labels.insert( label );

    BOOST_CHECK_EQUAL( rows.size(), 5u );
    BOOST_CHECK( labels.count( "Net class PCBUDDY_PWR: track width 0.5 mm" ) );
    BOOST_CHECK( labels.count( "Design rule min clearance: 0.17 mm" ) );
    BOOST_CHECK_EQUAL( modified, 6 );
    BOOST_CHECK( hasPatternFor( *m_board, wxS( "PCBUDDY_PWR" ) ) );

    BOARD_COMMIT commit( &m_toolMgr, true, false );
    proposal.RejectAll( commit );

    BOOST_CHECK( proposal.Empty() );
    BOOST_CHECK_EQUAL( def->GetClearance(), clearance );
    BOOST_CHECK( !netSettingsClass( "PCBUDDY_PWR" ) );
    BOOST_CHECK( !hasPatternFor( *m_board, wxS( "PCBUDDY_PWR" ) ) );
    BOOST_CHECK_EQUAL( call( "get_design_rules" ), rules );
    BOOST_CHECK_EQUAL( call( "get_stackup" ), stackup );
}


BOOST_AUTO_TEST_CASE( ManualUndoOneSettingKeepsTheOthers )
{
    PROPOSAL proposal( { []( const KIID& ) -> EDA_ITEM* { return nullptr; }, []( EDA_ITEM*, EDA_ITEM* ) {} } );

    m_session.proposal = &proposal;
    m_session.settings = &proposal.Settings();

    json rules = call( "get_design_rules" );

    call( "set_net_class", { { "name", "PCBUDDY_PWR" }, { "track_width_mm", 0.5 } } );
    call( "set_design_rules", { { "min_clearance_mm", 0.17 } } );

    const std::vector<SETTINGS_CHANGE>& changes = proposal.Settings().Changes();
    BOOST_REQUIRE_EQUAL( changes.size(), 2u );

    KIID classRow = changes[0].id;
    KIID ruleRow = changes[1].id;

    BOARD_COMMIT commit( &m_toolMgr, true, false );
    proposal.RejectOne( ruleRow, commit );
    proposal.Release( classRow );

    BOOST_CHECK( proposal.Empty() );
    BOOST_CHECK_EQUAL( call( "get_design_rules" ), rules );
    BOOST_CHECK( netSettingsClass( "PCBUDDY_PWR" ) );
}


BOOST_AUTO_TEST_CASE( AutoRunUndoRestoresSettings )
{
    // Auto records into the run's checkpoint; undoing the run restores it
    SETTINGS_CHECKPOINT run;

    m_session.settings = &run;

    NETCLASS* def = m_board->GetDesignSettings().m_NetSettings->GetDefaultNetclass().get();
    int       clearance = def->GetClearance();
    json      rules = call( "get_design_rules" );
    json      stackup = call( "get_stackup" );

    changeEverySetting( *this );

    BOOST_CHECK_EQUAL( run.RestoreAll(), 5 );
    BOOST_CHECK( run.Changes().empty() );
    BOOST_CHECK_EQUAL( def->GetClearance(), clearance );
    BOOST_CHECK( !netSettingsClass( "PCBUDDY_PWR" ) );
    BOOST_CHECK( !hasPatternFor( *m_board, wxS( "PCBUDDY_PWR" ) ) );
    BOOST_CHECK_EQUAL( call( "get_design_rules" ), rules );
    BOOST_CHECK_EQUAL( call( "get_stackup" ), stackup );
}


BOOST_AUTO_TEST_CASE( AssignNetClassByNameAndPattern )
{
    call( "set_net_class", { { "name", "PCBUDDY_PWR" }, { "track_width_mm", 0.5 } } );

    std::string name;

    for( NETINFO_ITEM* net : m_board->GetNetInfo() )
    {
        if( net->GetNetCode() > 0 && net->GetNetname().Contains( wxS( "GND" ) ) )
        {
            name = net->GetNetname().ToStdString();
            break;
        }
    }

    BOOST_REQUIRE( !name.empty() );

    json r = call( "assign_net_class", { { "class", "PCBUDDY_PWR" }, { "net", name } } );
    BOOST_CHECK_EQUAL( r["matched"].get<int>(), 1 );
    BOOST_CHECK( r["nets"][0]["class"].get<std::string>().find( "PCBUDDY_PWR" ) != std::string::npos );

    NETINFO_ITEM* net = m_board->FindNet( wxString::FromUTF8( name ) );
    BOOST_REQUIRE( net );
    BOOST_CHECK( net->GetNetClass()->ContainsNetclassWithName( wxS( "PCBUDDY_PWR" ) ) );

    json p = call( "assign_net_class", { { "class", "PCBUDDY_PWR" }, { "pattern", "*GND*" } } );
    BOOST_CHECK_GE( p["matched"].get<int>(), 1 );

    json listed = call( "list_net_classes" )["net_classes"];
    auto it = std::find_if( listed.begin(), listed.end(), []( const json& c ) { return c["name"] == "PCBUDDY_PWR"; } );
    BOOST_REQUIRE( it != listed.end() );
    BOOST_CHECK_EQUAL( (*it)["patterns"].size(), 2u );
    BOOST_CHECK_GE( (*it)["nets"].get<int>(), 1 );
}


BOOST_AUTO_TEST_CASE( AssignNetClassBadArguments )
{
    call( "set_net_class", { { "name", "PCBUDDY_PWR" }, { "track_width_mm", 0.5 } } );

    fails( "assign_net_class", { { "class", "NOPE" }, { "net", "GND" } } );
    fails( "assign_net_class", { { "class", "PCBUDDY_PWR" } } );
    fails( "assign_net_class", { { "class", "PCBUDDY_PWR" }, { "net", "GND" }, { "pattern", "*" } } );
    fails( "assign_net_class", { { "class", "PCBUDDY_PWR" }, { "net", "NO_SUCH_NET_XYZ" } } );
    fails( "assign_net_class", { { "class", "PCBUDDY_PWR" }, { "pattern", "NO_SUCH_NET_XYZ*" } } );

    json listed = call( "list_net_classes" )["net_classes"];
    auto it = std::find_if( listed.begin(), listed.end(), []( const json& c ) { return c["name"] == "PCBUDDY_PWR"; } );
    BOOST_REQUIRE( it != listed.end() );
    BOOST_CHECK( (*it)["patterns"].empty() );
}


BOOST_AUTO_TEST_CASE( DesignRulesReadAndWrite )
{
    json before = call( "get_design_rules" );
    BOOST_CHECK( before.contains( "min_track_width_mm" ) );

    json r = call( "set_design_rules", { { "min_track_width_mm", 0.13 }, { "min_through_hole_mm", 0.25 } } );

    BOOST_CHECK_CLOSE( r["rules"]["min_track_width_mm"].get<double>(), 0.13, 1e-6 );
    BOOST_CHECK_EQUAL( r["previous"]["min_track_width_mm"], before["min_track_width_mm"] );
    BOOST_CHECK_EQUAL( r["rules"]["min_clearance_mm"], before["min_clearance_mm"] );
    BOOST_CHECK_EQUAL( m_board->GetDesignSettings().m_TrackMinWidth, pcbIUScale.mmToIU( 0.13 ) );
    BOOST_CHECK_EQUAL( m_board->GetDesignSettings().m_MinThroughDrill, pcbIUScale.mmToIU( 0.25 ) );
}


BOOST_AUTO_TEST_CASE( DesignRulesBadArgumentsChangeNothing )
{
    json before = call( "get_design_rules" );

    fails( "set_design_rules", json::object() );
    fails( "set_design_rules", { { "min_clearance_mm", 0.1 }, { "min_track_width_mm", -0.1 } } );
    fails( "set_design_rules", { { "min_clearance_mm", 0.1 }, { "bogus_mm", 0.1 } } );
    fails( "set_design_rules", { { "min_clearance_mm", 1000 } } );

    BOOST_CHECK_EQUAL( call( "get_design_rules" ), before );
}


BOOST_AUTO_TEST_CASE( GetStackup )
{
    json s = call( "get_stackup" );

    BOOST_CHECK( s["stackup_defined"].get<bool>() );
    BOOST_CHECK_EQUAL( s["copper_layers"].get<int>(), 4 );
    BOOST_CHECK_GT( s["thickness_mm"].get<double>(), 0.5 );

    int copper = 0;

    for( const json& l : s["layers"] )
        copper += l["type"] == "copper";

    BOOST_CHECK_EQUAL( copper, 4 );
}


BOOST_AUTO_TEST_CASE( SetStackupLayerEditsDielectricAndRestores )
{
    json s = call( "get_stackup" );
    int  idx = -1;

    for( const json& l : s["layers"] )
    {
        if( l["type"] == "dielectric" )
        {
            idx = l["index"];
            break;
        }
    }

    BOOST_REQUIRE_GE( idx, 0 );

    json r = call( "set_stackup_layer", { { "index", idx }, { "thickness_mm", 0.3 }, { "epsilon_r", 3.9 }, { "material", "Test" } } );

    BOOST_CHECK_CLOSE( r["layer"]["sublayers"][0]["thickness_mm"].get<double>(), 0.3, 1e-6 );
    BOOST_CHECK_CLOSE( r["layer"]["sublayers"][0]["epsilon_r"].get<double>(), 3.9, 1e-6 );
    BOOST_CHECK_EQUAL( r["layer"]["sublayers"][0]["material"], "Test" );
    BOOST_CHECK_EQUAL( r["previous"]["thickness_mm"], s["layers"][idx]["sublayers"][0]["thickness_mm"] );

    json back = call( "get_stackup" );
    BOOST_CHECK_EQUAL( back["copper_layers"].get<int>(), 4 );
    BOOST_CHECK_CLOSE( back["layers"][idx]["sublayers"][0]["thickness_mm"].get<double>(), 0.3, 1e-6 );

    call( "set_stackup_layer", { { "index", idx }, { "thickness_mm", r["previous"]["thickness_mm"] } } );
    BOOST_CHECK_EQUAL( call( "get_stackup" )["layers"][idx]["sublayers"][0]["thickness_mm"],
                       s["layers"][idx]["sublayers"][0]["thickness_mm"] );
}


BOOST_AUTO_TEST_CASE( SetStackupCopperThicknessByName )
{
    json r = call( "set_stackup_layer", { { "layer", "F.Cu" }, { "thickness_mm", 0.07 } } );

    BOOST_CHECK_CLOSE( r["layer"]["sublayers"][0]["thickness_mm"].get<double>(), 0.07, 1e-6 );
    BOOST_CHECK_EQUAL( r["layer"]["type"], "copper" );
}


BOOST_AUTO_TEST_CASE( SetStackupBadArgumentsChangeNothing )
{
    json before = call( "get_stackup" );

    fails( "set_stackup_layer", { { "thickness_mm", 0.1 } } );
    fails( "set_stackup_layer", { { "index", 99 }, { "thickness_mm", 0.1 } } );
    fails( "set_stackup_layer", { { "layer", "NoSuchLayer" }, { "thickness_mm", 0.1 } } );
    fails( "set_stackup_layer", { { "layer", "F.Cu" } } );
    fails( "set_stackup_layer", { { "layer", "F.Cu" }, { "epsilon_r", 4.0 } } );
    fails( "set_stackup_layer", { { "layer", "F.Cu" }, { "material", "x" } } );
    fails( "set_stackup_layer", { { "layer", "F.Cu" }, { "thickness_mm", -1 } } );
    fails( "set_stackup_layer", { { "layer", "F.Cu" }, { "sublayer", 5 }, { "thickness_mm", 0.1 } } );
    fails( "set_stackup_layer", { { "layer", "F.Cu" }, { "thickness_mm", 0.1 }, { "epsilon_r", 4.0 } } );

    BOOST_CHECK_EQUAL( call( "get_stackup" ), before );
}


BOOST_AUTO_TEST_CASE( ImpedanceAirMicrostripMatchesTextbook )
{
    // Hammerstad air line: Z0 is 126.5 ohm at w/h = 1 and 89.1 ohm at w/h = 2
    json one = call( "calc_impedance", { { "type", "microstrip" }, { "width_mm", 1.0 }, { "height_mm", 1.0 },
                                         { "epsilon_r", 1.0 }, { "copper_thickness_mm", 0 } } );
    json two = call( "calc_impedance", { { "type", "microstrip" }, { "width_mm", 2.0 }, { "height_mm", 1.0 },
                                         { "epsilon_r", 1.0 }, { "copper_thickness_mm", 0 } } );

    BOOST_CHECK_CLOSE( one["z0_ohm"].get<double>(), 126.5, 2.0 );
    BOOST_CHECK_CLOSE( two["z0_ohm"].get<double>(), 89.1, 2.0 );
}


BOOST_AUTO_TEST_CASE( ImpedanceFr4MicrostripIsAbout50Ohm )
{
    // The classic: er 4.2, w/h about 2 gives 50 ohm
    json r = call( "calc_impedance", { { "type", "microstrip" }, { "width_mm", 2.0 }, { "height_mm", 1.0 },
                                       { "epsilon_r", 4.2 }, { "copper_thickness_mm", 0 } } );

    BOOST_CHECK_CLOSE( r["z0_ohm"].get<double>(), 50.0, 5.0 );

    // Copper thickness lowers the impedance
    json t = call( "calc_impedance", { { "type", "microstrip" }, { "width_mm", 2.0 }, { "height_mm", 1.0 },
                                       { "epsilon_r", 4.2 }, { "copper_thickness_mm", 0.1 } } );
    BOOST_CHECK_LT( t["z0_ohm"].get<double>(), r["z0_ohm"].get<double>() );
}


BOOST_AUTO_TEST_CASE( ImpedanceCpwg )
{
    json base = { { "type", "cpwg" }, { "height_mm", 1.6 }, { "epsilon_r", 4.3 }, { "copper_thickness_mm", 0.035 } };
    json ms = call( "calc_impedance", { { "type", "microstrip" }, { "width_mm", 3.0 }, { "height_mm", 1.6 },
                                        { "epsilon_r", 4.3 }, { "copper_thickness_mm", 0.035 } } );
    json far = base, near = base, solve = base;

    // A far-away pour leaves a microstrip
    far["width_mm"] = 3.0;
    far["gap_mm"] = 10.0;
    BOOST_CHECK_CLOSE( call( "calc_impedance", far )["z0_ohm"].get<double>(), ms["z0_ohm"].get<double>(), 10.0 );

    // A close pour lowers the impedance
    near["width_mm"] = 3.0;
    near["gap_mm"] = 0.2;
    BOOST_CHECK_LT( call( "calc_impedance", near )["z0_ohm"].get<double>(), ms["z0_ohm"].get<double>() - 3 );

    // Width for 50 ohm round-trips
    solve["target_z0_ohm"] = 50.0;
    solve["gap_mm"] = 0.2;
    json r = call( "calc_impedance", solve );
    BOOST_CHECK_CLOSE( r["z0_ohm"].get<double>(), 50.0, 1.0 );
    BOOST_CHECK_LT( r["width_mm"].get<double>(), 3.0 );

    json noGap = base;
    noGap["width_mm"] = 1.0;
    fails( "calc_impedance", noGap );
}


BOOST_AUTO_TEST_CASE( ImpedanceStriplineMatchesCohn )
{
    // Cohn / Pozar: Z0 = 30 pi / sqrt(er) * b / (We + 0.441 b) = 64.5 ohm for w 0.1, b 0.36, er 4.2
    json r = call( "calc_impedance", { { "type", "stripline" }, { "width_mm", 0.1 }, { "height_mm", 0.36 },
                                       { "epsilon_r", 4.2 }, { "copper_thickness_mm", 0 } } );

    BOOST_CHECK_CLOSE( r["z0_ohm"].get<double>(), 64.5, 5.0 );
}


BOOST_AUTO_TEST_CASE( ImpedanceDifferential )
{
    json single = call( "calc_impedance", { { "type", "microstrip" }, { "width_mm", 0.2 }, { "height_mm", 0.15 },
                                            { "epsilon_r", 4.2 } } );
    json tight = call( "calc_impedance", { { "type", "microstrip" }, { "differential", true }, { "width_mm", 0.2 },
                                           { "gap_mm", 0.1 }, { "height_mm", 0.15 }, { "epsilon_r", 4.2 } } );
    json loose = call( "calc_impedance", { { "type", "microstrip" }, { "differential", true }, { "width_mm", 0.2 },
                                           { "gap_mm", 5.0 }, { "height_mm", 0.15 }, { "epsilon_r", 4.2 } } );

    BOOST_CHECK_LT( tight["zdiff_ohm"].get<double>(), 2 * single["z0_ohm"].get<double>() );
    BOOST_CHECK_CLOSE( loose["zdiff_ohm"].get<double>(), 2 * single["z0_ohm"].get<double>(), 1.0 );
}


BOOST_AUTO_TEST_CASE( ImpedanceInverseRoundTrips )
{
    for( const char* type : { "microstrip", "stripline" } )
    {
        for( bool diff : { false, true } )
        {
            json args = { { "type", type }, { "differential", diff }, { "height_mm", 0.4 }, { "epsilon_r", 4.3 },
                          { "gap_mm", 0.15 }, { "target_z0_ohm", diff ? 90.0 : 50.0 } };
            json w = call( "calc_impedance", args );

            args.erase( "target_z0_ohm" );
            args["width_mm"] = w["width_mm"];

            BOOST_CHECK_CLOSE( call( "calc_impedance", args )[diff ? "zdiff_ohm" : "z0_ohm"].get<double>(),
                               diff ? 90.0 : 50.0, 0.01 );
        }
    }

    // 50 ohm microstrip on er 4.2 is about twice the dielectric height wide
    json w = call( "calc_impedance", { { "type", "microstrip" }, { "height_mm", 1.0 }, { "epsilon_r", 4.2 },
                                       { "copper_thickness_mm", 0 }, { "target_z0_ohm", 50.0 } } );
    BOOST_CHECK_CLOSE( w["width_mm"].get<double>(), 1.95, 6.0 );
}


BOOST_AUTO_TEST_CASE( ImpedanceDefaultsFromStackup )
{
    json s = call( "get_stackup" );
    json r = call( "calc_impedance", { { "type", "microstrip" }, { "layer", "F.Cu" }, { "width_mm", 0.2 } } );

    // The dielectric under F.Cu is the first dielectric of the list
    for( const json& l : s["layers"] )
    {
        if( l["type"] == "dielectric" )
        {
            BOOST_CHECK_CLOSE( r["height_mm"].get<double>(), l["sublayers"][0]["thickness_mm"].get<double>(), 1e-6 );
            BOOST_CHECK_CLOSE( r["epsilon_r"].get<double>(), l["sublayers"][0]["epsilon_r"].get<double>(), 1e-6 );
            break;
        }
    }

    // An explicit value wins
    json o = call( "calc_impedance", { { "type", "microstrip" }, { "layer", "F.Cu" }, { "width_mm", 0.2 }, { "height_mm", 0.5 } } );
    BOOST_CHECK_CLOSE( o["height_mm"].get<double>(), 0.5, 1e-6 );

    json in = call( "calc_impedance", { { "type", "stripline" }, { "layer", "In1.Cu" }, { "width_mm", 0.1 } } );
    BOOST_CHECK_GT( in["height_mm"].get<double>(), 0 );
}


BOOST_AUTO_TEST_CASE( ImpedanceBadArguments )
{
    fails( "calc_impedance", { { "type", "coax" }, { "width_mm", 0.2 }, { "height_mm", 0.2 } } );
    fails( "calc_impedance", { { "type", "microstrip" }, { "width_mm", 0.2 } } );
    fails( "calc_impedance", { { "type", "microstrip" }, { "height_mm", 0.2 } } );
    fails( "calc_impedance", { { "type", "microstrip" }, { "width_mm", 0.2 }, { "target_z0_ohm", 50 }, { "height_mm", 0.2 } } );
    fails( "calc_impedance", { { "type", "microstrip" }, { "width_mm", -0.2 }, { "height_mm", 0.2 } } );
    fails( "calc_impedance", { { "type", "microstrip" }, { "width_mm", 0.2 }, { "height_mm", 0.2 }, { "epsilon_r", 0.5 } } );
    fails( "calc_impedance", { { "type", "microstrip" }, { "differential", true }, { "width_mm", 0.2 }, { "height_mm", 0.2 } } );
    fails( "calc_impedance", { { "type", "microstrip" }, { "target_z0_ohm", 1000 }, { "height_mm", 0.2 } } );
    fails( "calc_impedance", { { "type", "stripline" }, { "layer", "F.Cu" }, { "width_mm", 0.2 } } );
    fails( "calc_impedance", { { "type", "microstrip" }, { "layer", "In1.Cu" }, { "width_mm", 0.2 } } );
    fails( "calc_impedance", { { "type", "microstrip" }, { "layer", "F.SilkS" }, { "width_mm", 0.2 } } );
}


BOOST_AUTO_TEST_CASE( CheckImpedanceFlagsOffTargetWidth )
{
    NETINFO_ITEM* net = new NETINFO_ITEM( m_board.get(), wxS( "SIG" ), 1 );
    m_board->Add( net );

    PCB_TRACK* t = new PCB_TRACK( m_board.get() );
    t->SetStart( { 0, 0 } );
    t->SetEnd( { pcbIUScale.mmToIU( 10 ), 0 } );
    t->SetWidth( pcbIUScale.mmToIU( 0.2 ) );
    t->SetLayer( F_Cu );
    t->SetNet( net );
    m_board->Add( t );

    double z = call( "calc_impedance", { { "type", "microstrip" }, { "layer", "F.Cu" }, { "width_mm", 0.2 } } )["z0_ohm"];

    json ok = call( "check_impedance", { { "net", "SIG" }, { "target_z0_ohm", z } } );
    BOOST_REQUIRE_EQUAL( ok["groups"].size(), 1u );
    BOOST_CHECK_CLOSE( ok["groups"][0]["z0_ohm"].get<double>(), z, 0.2 );
    BOOST_CHECK_CLOSE( ok["groups"][0]["length_mm"].get<double>(), 10, 1e-3 );
    BOOST_CHECK( ok["off_target"].empty() );

    // A 30 percent higher target is out of the 10 percent band and the width that reaches it is given
    json off = call( "check_impedance", { { "net", "SIG" }, { "target_z0_ohm", z * 1.3 } } );
    BOOST_REQUIRE_EQUAL( off["off_target"].size(), 1u );
    BOOST_CHECK_LT( off["off_target"][0]["width_mm_for_target"].get<double>(), 0.2 );

    fails( "check_impedance", { { "net", "NOPE" }, { "target_z0_ohm", 50 } } );
    fails( "check_impedance", { { "net", "SIG" }, { "target_z0_ohm", 90 }, { "differential", true } } );
}


BOOST_AUTO_TEST_SUITE_END()
