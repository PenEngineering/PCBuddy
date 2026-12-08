/*
 * This program source code file is part of KiCad, a free EDA CAD application.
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
 * Routing lab: route a board named by PCBUDDY_LAB_BOARD from scratch and write the result next to it
 * as <name>.routed.kicad_pcb and <name>.routed.png. PCBUDDY_LAB_PLANES lists plane nets (comma
 * separated). Without PCBUDDY_LAB_BOARD the case does nothing.
 */

#include <qa_utils/wx_utils/unit_test_utils.h>
#include <pcbnew_utils/board_test_utils.h>
#include <pcbnew_utils/board_file_utils.h>

#include <board.h>
#include <board_commit.h>
#include <board_design_settings.h>
#include <drc/drc_engine.h>
#include <footprint.h>
#include <pad.h>
#include <pcb_track.h>
#include <settings/settings_manager.h>
#include <tool/tool_manager.h>

#include <pcbuddy/agent/tool_registry.h>
#include <pcbuddy/pcb/diff_pair_router.h>
#include <pcbuddy/pcb/pcb_tools.h>
#include <pcbuddy/pcb/routing_tools.h>
#include <pcbuddy/pcb/rules/register_first_set.h>
#include <pcbuddy/pcb/view_tools.h>

#include <wx/base64.h>
#include <wx/ffile.h>
#include <wx/filename.h>
#include <wx/tokenzr.h>


BOOST_AUTO_TEST_SUITE( RoutingLab )


BOOST_AUTO_TEST_CASE( RouteLabBoard )
{
    const char* path = std::getenv( "PCBUDDY_LAB_BOARD" );

    if( !path )
        return;

    wxFileName       fn( wxString::FromUTF8( path ) );
    SETTINGS_MANAGER settings;
    wxFileName       pro( fn );
    pro.SetExt( wxS( "kicad_pro" ) );

    if( pro.FileExists() )
        settings.LoadProject( pro.GetFullPath() );

    std::unique_ptr<BOARD> board = KI_TEST::ReadBoardFromFileOrStream( path );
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

    BOARD_COMMIT    commit( &toolMgr, true, false );
    ROUTING_SESSION session;
    TOOL_REGISTRY   tools;

    RegisterFirstSet( session.engine );
    session.board = board.get();
    session.commit = [&]() -> BOARD_COMMIT& { return commit; };
    session.push = [&]() { commit.Push( wxS( "Routing lab" ), SKIP_UNDO ); };
    RegisterRoutingTools( tools, session );
    RegisterDiffPairTools( tools, session );
    PCB_EDIT_SESSION viewSession;
    viewSession.board = board.get();
    RegisterViewTools( tools, viewSession );

    nlohmann::json args = { { "mode", "from_scratch" }, { "time_s", 60 } };

    if( const char* t = std::getenv( "PCBUDDY_LAB_TIME" ) )
        args["time_s"] = std::atoi( t );

    if( const char* mode = std::getenv( "PCBUDDY_LAB_MODE" ) )
        args["mode"] = mode;

    if( std::getenv( "PCBUDDY_LAB_PLANE_LAYERS" ) )
        args["use_plane_layers"] = true;

    if( const char* planes = std::getenv( "PCBUDDY_LAB_PLANES" ) )
    {
        args["plane_nets"] = nlohmann::json::array();

        for( const wxString& n : wxSplit( wxString::FromUTF8( planes ), ',' ) )
            args["plane_nets"].push_back( n.ToStdString() );
    }

    // PCBUDDY_LAB_PAIRS=<from>><to>,...: differential pairs, routed first with route_diff_pair
    if( const char* pairs = std::getenv( "PCBUDDY_LAB_PAIRS" ) )
    {
        for( const wxString& pair : wxSplit( wxString::FromUTF8( pairs ), ',' ) )
        {
            nlohmann::json dp = tools.Find( "route_diff_pair" )->run(
                    { { "from", pair.BeforeFirst( '>' ).ToStdString() }, { "to", pair.AfterFirst( '>' ).ToStdString() } } );
            BOOST_TEST_MESSAGE( "PAIR " << dp.dump() );
        }
    }

    nlohmann::json report = tools.Find( "route_board" )->run( args );
    BOOST_TEST_MESSAGE( "ROUTE " << report.dump() );

    // Metrics a reviewer looks at: vias crowding another net's pad, and each net's track length
    int crowded = 0;
    int vias = 0;
    std::map<wxString, double> length;

    for( PCB_TRACK* t : board->Tracks() )
    {
        if( t->Type() != PCB_VIA_T )
        {
            length[t->GetNetname()] += t->GetLength() / pcbIUScale.IU_PER_MM;
            continue;
        }

        ++vias;

        for( FOOTPRINT* fp : board->Footprints() )
        {
            for( PAD* p : fp->Pads() )
            {
                if( p->GetNetCode() == t->GetNetCode() || !p->IsOnCopperLayer() )
                    continue;

                int gap = p->GetEffectiveShape( F_Cu )->Collide( t->GetEffectiveShape( F_Cu ).get(),
                                                                pcbIUScale.mmToIU( 0.3 ) )
                                  ? 1 : 0;
                crowded += gap;
            }
        }
    }

    nlohmann::json lengths = nlohmann::json::object();

    for( const auto& [net, len] : length )
        lengths[net.ToStdString()] = std::round( len * 100 ) / 100;

    BOOST_TEST_MESSAGE( "METRICS " << nlohmann::json( { { "vias", vias }, { "vias_within_0.3mm_of_other_pad", crowded },
                                                       { "length_mm", lengths } } ).dump() );

    wxFileName out( fn );
    out.SetName( fn.GetName() + wxS( ".routed" ) );
    KI_TEST::DumpBoardToFile( *board, out.GetFullPath().ToStdString() );

    nlohmann::json view = tools.Find( "view_board" )->run( { { "width_px", 1600 } } );

    if( view.contains( "_image" ) )
    {
        wxMemoryBuffer png = wxBase64Decode( wxString( view["_image"]["data"].get<std::string>() ) );
        out.SetExt( wxS( "png" ) );
        wxFFile f( out.GetFullPath(), wxS( "wb" ) );
        f.Write( png.GetData(), png.GetDataLen() );
    }

    // PCBUDDY_LAB_ZOOM=<ref>: a close-up of one part as <name>.routed.zoom.png
    if( const char* zoom = std::getenv( "PCBUDDY_LAB_ZOOM" ) )
    {
        nlohmann::json close = tools.Find( "view_board" )->run( { { "width_px", 1600 }, { "ref", zoom } } );

        if( close.contains( "_image" ) )
        {
            wxMemoryBuffer png = wxBase64Decode( wxString( close["_image"]["data"].get<std::string>() ) );
            out.SetName( fn.GetName() + wxS( ".routed.zoom" ) );
            wxFFile f( out.GetFullPath(), wxS( "wb" ) );
            f.Write( png.GetData(), png.GetDataLen() );
        }
    }

    board->SetProject( nullptr );
}


BOOST_AUTO_TEST_SUITE_END()
