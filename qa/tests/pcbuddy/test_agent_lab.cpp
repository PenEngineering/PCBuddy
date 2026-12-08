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

/**
 * Agent lab, board side: open the board PCBUDDY_AGENT_PCB (a new one if the file is missing), apply
 * the netlist PCBUDDY_AGENT_NET if given the way Update PCB from Schematic does, run the tool calls in
 * PCBUDDY_AGENT_SCRIPT (a JSON array of {"tool": name, "args": {...}}) with the board tools the PCBuddy
 * agent gets, print each result and save the board.  view_board images are written next to the
 * board as <name>.<n>.png.  Without PCBUDDY_AGENT_PCB the case does nothing.
 */

#include <qa_utils/wx_utils/unit_test_utils.h>
#include <pcbnew_utils/board_test_utils.h>
#include <pcbnew_utils/board_file_utils.h>

#include <board.h>
#include <board_commit.h>
#include <board_design_settings.h>
#include <drc/drc_engine.h>
#include <footprint.h>
#include <libraries/library_manager.h>
#include <netlist_reader/board_netlist_updater.h>
#include <netlist_reader/netlist_reader.h>
#include <netlist_reader/pcb_netlist.h>
#include <netlist_reader/pcb_netlist_utils.h>
#include <pgm_base.h>
#include <reporter.h>
#include <settings/settings_manager.h>
#include <autorouter/spread_footprints.h>
#include <tool/tool_manager.h>

#include <pcbuddy/agent/tool_registry.h>
#include <pcbuddy/pcb/board_tools.h>
#include <pcbuddy/pcb/diff_pair_router.h>
#include <pcbuddy/pcb/feature_tools.h>
#include <pcbuddy/pcb/footprint_gen.h>
#include <pcbuddy/pcb/library_tools.h>
#include <pcbuddy/pcb/pcb_tools.h>
#include <pcbuddy/pcb/placement_tools.h>
#include <pcbuddy/pcb/review_tools.h>
#include <pcbuddy/pcb/routing_tools.h>
#include <pcbuddy/pcb/rules/register_first_set.h>
#include <pcbuddy/pcb/rules_edit_tools.h>
#include <pcbuddy/pcb/view_tools.h>
#include <pcbuddy/pcb/zone_tools.h>

#include <wx/base64.h>
#include <wx/ffile.h>
#include <wx/filename.h>

#include <fstream>


BOOST_AUTO_TEST_SUITE( AgentLab )


BOOST_AUTO_TEST_CASE( RunScript )
{
    const char* pcbPath = std::getenv( "PCBUDDY_AGENT_PCB" );
    const char* scriptPath = std::getenv( "PCBUDDY_AGENT_SCRIPT" );

    if( !pcbPath || !scriptPath )
        return;

    wxFileName       fn( wxString::FromUTF8( pcbPath ) );
    SETTINGS_MANAGER settings;
    wxFileName       pro( fn );
    pro.SetExt( wxS( "kicad_pro" ) );

    if( pro.FileExists() )
        settings.LoadProject( pro.GetFullPath() );

    Pgm().GetLibraryManager().LoadGlobalTables( { LIBRARY_TABLE_TYPE::FOOTPRINT } );
    Pgm().GetLibraryManager().LoadProjectTables(fn.GetPath(), { LIBRARY_TABLE_TYPE::FOOTPRINT } );

    std::unique_ptr<BOARD> board = fn.FileExists() ? KI_TEST::ReadBoardFromFileOrStream( pcbPath )
                                                   : std::make_unique<BOARD>();
    BOOST_REQUIRE( board );
    board->SetProject( &settings.Prj() );

    auto drc = std::make_shared<DRC_ENGINE>( board.get(), &board->GetDesignSettings() );
    drc->InitEngine( wxFileName() );
    board->GetDesignSettings().m_DRCEngine = drc;
    board->BuildListOfNets();
    board->BuildConnectivity();

    TOOL_MANAGER toolMgr;
    toolMgr.SetEnvironment( board.get(), nullptr, nullptr, nullptr, nullptr );
    toolMgr.RegisterTool( new KI_TEST::DUMMY_TOOL() );

    // Update PCB from Schematic: read the netlist, load its footprints, apply it, spread new parts
    if( const char* netPath = std::getenv( "PCBUDDY_AGENT_NET" ) )
    {
        NETLIST          netlist;
        WX_STRING_REPORTER reporter;
        std::unique_ptr<NETLIST_READER> reader(
                NETLIST_READER::GetNetlistReader( &netlist, wxString::FromUTF8( netPath ) ) );
        BOOST_REQUIRE( reader );
        reader->LoadNetlist();
        LoadNetlistFootprints( board.get(), netlist, reporter );

        BOARD_NETLIST_UPDATER updater( &toolMgr, board.get() );
        updater.SetReporter( &reporter );
        updater.SetIsDryRun( false );
        updater.SetLookupByTimestamp( false );
        updater.SetDeleteUnusedFootprints( true );
        updater.SetReplaceFootprints( true );
        updater.SetUpdateFields( true );
        updater.UpdateNetlist( netlist );

        board->SynchronizeNetsAndNetClasses( false );
        std::vector<FOOTPRINT*> added = updater.GetAddedFootprints();
        SpreadFootprints( &added, { 0, 0 }, true );
        board->BuildConnectivity();

        BOOST_TEST_MESSAGE( "NETLIST errors " << updater.GetErrorCount() << " warnings "
                                              << updater.GetWarningCount() << " new "
                                              << updater.GetNewFootprintCount() << "\n"
                                              << reporter.GetMessages().ToStdString() );
    }

    BOARD_COMMIT     commit( &toolMgr, true, false );
    PCB_EDIT_SESSION edit;
    ROUTING_SESSION  routing;
    TOOL_REGISTRY    tools;

    edit.board = board.get();
    edit.commit = [&]() -> BOARD_COMMIT& { return commit; };
    edit.push = [&]() { commit.Push( wxS( "Agent lab" ), SKIP_UNDO ); };
    routing.board = board.get();
    routing.commit = edit.commit;
    routing.push = edit.push;
    RegisterFirstSet( routing.engine );

    // The panel's board tool set, less the ones needing a frame or a network
    RegisterPcbTools( tools, edit );
    RegisterBoardTools( tools, edit );
    RegisterRulesEditTools( tools, edit );
    RegisterFeatureTools( tools, edit );
    RegisterLibraryTools( tools, edit );
    RegisterFootprintGenTools( tools, edit, std::filesystem::path( fn.GetPath().ToStdString() ) );
    RegisterViewTools( tools, edit );
    RegisterZoneTools( tools, edit );
    RegisterRoutingTools( tools, routing );
    RegisterDiffPairTools( tools, routing );
    RegisterPlacementTools( tools, edit );
    RegisterReviewTools( tools, routing );

    nlohmann::json script = nlohmann::json::parse( std::ifstream( scriptPath ) );
    int            n = 0;

    for( const nlohmann::json& call : script )
    {
        std::string    name = call.at( "tool" ).get<std::string>();
        nlohmann::json args = call.value( "args", nlohmann::json::object() );
        nlohmann::json out;

        try
        {
            const PCBUDDY_TOOL* tool = tools.Find( name );
            out = tool ? tool->run( args ) : nlohmann::json( { { "error", "no tool " + name } } );
        }
        catch( const std::exception& e )
        {
            out = { { "error", e.what() } };
        }

        if( out.contains( "_image" ) )
        {
            wxMemoryBuffer png = wxBase64Decode( wxString( out["_image"]["data"].get<std::string>() ) );
            wxFileName     img( fn );
            img.SetName( fn.GetName() + wxString::Format( wxS( ".%d" ), n ) );
            img.SetExt( wxS( "png" ) );
            wxFFile f( img.GetFullPath(), wxS( "wb" ) );
            f.Write( png.GetData(), png.GetDataLen() );
            out["_image"] = img.GetFullPath().ToStdString();
        }

        BOOST_TEST_MESSAGE( "[" << n++ << "] " << name << " " << args.dump() << "\n  -> " << out.dump() );
    }

    KI_TEST::DumpBoardToFile( *board, fn.GetFullPath().ToStdString() );

    // Net classes live in the project file: keep them for the next run, as saving in the editor does
    if( pro.FileExists() )
    {
        board->SynchronizeNetsAndNetClasses( false );
        settings.SaveProject();
    }

    board->SetProject( nullptr );
}


BOOST_AUTO_TEST_SUITE_END()
