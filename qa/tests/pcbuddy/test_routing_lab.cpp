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
#include <zone.h>
#include <tool/tool_manager.h>

#include <pcbuddy/agent/tool_registry.h>
#include <pcbuddy/pcb/diff_pair_router.h>
#include <pcbuddy/pcb/net_roles.h>
#include <pcbuddy/pcb/pcb_tools.h>
#include <pcbuddy/pcb/placement_tools.h>
#include <pcbuddy/pcb/routing_tools.h>
#include <pcbuddy/pcb/zone_tools.h>
#include <pcbuddy/pcb/rules/register_first_set.h>
#include <pcbuddy/pcb/view_tools.h>

#include <fstream>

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

    // New items get ids from a seeded generator, so a run gives the same board each time
    KIID::SeedGenerator( 1 );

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
    PCB_EDIT_SESSION zoneSession;
    zoneSession.board = board.get();
    zoneSession.commit = session.commit;
    zoneSession.push = session.push;
    RegisterZoneTools( tools, zoneSession );

    nlohmann::json args = { { "mode", "from_scratch" }, { "time_s", 60 } };

    if( const char* t = std::getenv( "PCBUDDY_LAB_TIME" ) )
        args["time_s"] = std::atoi( t );

    if( const char* mode = std::getenv( "PCBUDDY_LAB_MODE" ) )
        args["mode"] = mode;

    if( const char* lanes = std::getenv( "PCBUDDY_LAB_LANES" ) )
    {
        args["place_lanes"] = std::string( lanes ) == "place";
        args["plan_lanes"] = std::string( lanes ) == "plan";
    }

    // PCBUDDY_LAB_ROADS=<file>: the roads argument, as JSON
    if( const char* roads = std::getenv( "PCBUDDY_LAB_ROADS" ) )
        args["roads"] = nlohmann::json::parse( std::ifstream( roads ) );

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

        // PCBUDDY_LAB_PAIRS_ONLY: the board with only the pairs, as <name>.pairs.kicad_pcb, and no routing
        if( std::getenv( "PCBUDDY_LAB_PAIRS_ONLY" ) )
        {
            wxFileName out( fn );
            out.SetName( fn.GetName() + wxS( ".pairs" ) );
            KI_TEST::DumpBoardToFile( *board, out.GetFullPath().ToStdString() );
            return;
        }
    }

    // PCBUDDY_LAB_PLACE: park every decoupling cap off the board and let place_decoupling put it back
    if( std::getenv( "PCBUDDY_LAB_PLACE" ) )
    {
        PCB_EDIT_SESSION placeSession;
        placeSession.board = board.get();
        placeSession.commit = session.commit;
        placeSession.push = session.push;
        TOOL_REGISTRY placeTools;
        RegisterPlacementTools( placeTools, placeSession );

        for( PCB_TRACK* t : std::vector<PCB_TRACK*>( board->Tracks().begin(), board->Tracks().end() ) )
        {
            board->Remove( t );
            delete t;
        }

        // Each cap's distance from the nearest IC pin on its supply net
        auto distances = [&]()
        {
            std::map<wxString, double> out;

            for( FOOTPRINT* cap : board->Footprints() )
            {
                if( !IsDecouplingCap( *cap ) )
                    continue;

                double best = 1e9;

                for( PAD* own : cap->Pads() )
                {
                    for( FOOTPRINT* ic : board->Footprints() )
                    {
                        for( PAD* pin : ic->Pads() )
                        {
                            if( ic->GetReference().StartsWith( wxS( "U" ) ) && pin->GetNetCode() == own->GetNetCode()
                                && NetRole( *board, *own->GetNet() ) == NET_ROLE::POWER )
                            {
                                best = std::min( best, ( pin->GetPosition() - own->GetPosition() ).EuclideanNorm()
                                                               / pcbIUScale.IU_PER_MM );
                            }
                        }
                    }
                }

                out[cap->GetReference()] = best;
            }

            return out;
        };

        std::map<wxString, double> human = distances();
        BOX2I                      all = board->GetBoundingBox();
        int                        n = 0;
        std::map<FOOTPRINT*, VECTOR2I> home;

        for( FOOTPRINT* cap : board->Footprints() )
        {
            if( IsDecouplingCap( *cap ) )
            {
                home[cap] = cap->GetPosition();
                cap->SetPosition( VECTOR2I( all.GetRight() + pcbIUScale.mmToIU( 20 ),
                                            all.GetTop() + pcbIUScale.mmToIU( 4 ) * n++ ) );
            }
        }

        board->BuildConnectivity();

        for( FOOTPRINT* ic : board->Footprints() )
        {
            if( !ic->GetReference().StartsWith( wxS( "U" ) ) )
                continue;

            try
            {
                nlohmann::json r = placeTools.Find( "place_decoupling" )
                                           ->run( { { "ic_ref", ic->GetReference().ToStdString() } } );
                BOOST_TEST_MESSAGE( "PLACE " << ic->GetReference() << " " << r.dump() );
            }
            catch( const std::exception& e )
            {
                BOOST_TEST_MESSAGE( "PLACE " << ic->GetReference() << " " << e.what() );
            }
        }

        for( const auto& [ref, mm] : distances() )
            BOOST_TEST_MESSAGE( "CAP " << ref << " human " << human[ref] << " ours " << mm );

        // Caps no chip took go back where the human had them, so routing compares like with like
        for( const auto& [cap, at] : home )
        {
            if( cap->GetPosition().x > all.GetRight() )
                cap->SetPosition( at );
        }

        board->BuildConnectivity();
    }

    if( std::getenv( "PCBUDDY_LAB_UNFILL" ) )
    {
        for( ZONE* z : board->Zones() )
            z->UnFill();

        board->BuildConnectivity();
    }

    // PCBUDDY_LAB_SOLO=1: route every net on its own on the board without tracks; the vias each
    // needs when nothing is in its way
    if( std::getenv( "PCBUDDY_LAB_SOLO" ) )
    {
        auto clear = [&]()
        {
            for( PCB_TRACK* t : std::vector<PCB_TRACK*>( board->Tracks().begin(), board->Tracks().end() ) )
            {
                board->Remove( t );
                delete t;
            }

            board->BuildConnectivity();
        };

        for( NETINFO_ITEM* net : board->GetNetInfo() )
        {
            if( net->GetNetCode() <= 0 )
                continue;

            clear();
            nlohmann::json r = tools.Find( "route_net" )->run( { { "net", net->GetNetname().ToStdString() } } );
            int            vias = 0;

            for( PCB_TRACK* t : board->Tracks() )
                vias += t->Type() == PCB_VIA_T;

            BOOST_TEST_MESSAGE( "SOLO " << net->GetNetname() << " vias " << vias << " completed "
                                        << r.value( "completed", false ) );
        }

        board->SetProject( nullptr );
        return;
    }

    // PCBUDDY_LAB_REROUTE=<net>,...: take up each net's human copper and route it alone, everything
    // else as the human left it; vias and length before and after
    if( const char* only = std::getenv( "PCBUDDY_LAB_REROUTE" ) )
    {
        for( const wxString& n : wxSplit( wxString::FromUTF8( only ), ',' ) )
        {
            auto count = [&]( int& aVias, double& aLen )
            {
                aVias = 0;
                aLen = 0;

                for( PCB_TRACK* t : board->Tracks() )
                {
                    if( t->GetNetname() != n )
                        continue;

                    t->Type() == PCB_VIA_T ? ++aVias : aLen += t->GetLength() / pcbIUScale.IU_PER_MM;
                }
            };

            int    hv, rv;
            double hl, rl;
            count( hv, hl );

            std::vector<PCB_TRACK*> human;

            for( PCB_TRACK* t : std::vector<PCB_TRACK*>( board->Tracks().begin(), board->Tracks().end() ) )
            {
                if( t->GetNetname() == n )
                {
                    board->Remove( t );
                    human.push_back( t );
                }
            }

            board->BuildConnectivity();
            nlohmann::json r = tools.Find( "route_net" )->run( { { "net", n.ToStdString() } } );
            count( rv, rl );
            BOOST_TEST_MESSAGE( "REROUTE " << n << " human vias " << hv << " len " << hl << " ours vias " << rv
                                           << " len " << rl << " completed " << r.value( "completed", false ) );

            // The human copper goes back, so each net is tried against all of it
            for( PCB_TRACK* t : std::vector<PCB_TRACK*>( board->Tracks().begin(), board->Tracks().end() ) )
            {
                if( t->GetNetname() == n )
                {
                    board->Remove( t );
                    delete t;
                }
            }

            for( PCB_TRACK* t : human )
                board->Add( t );

            board->BuildConnectivity();
        }

        if( const char* zoom = std::getenv( "PCBUDDY_LAB_ZOOM" ) )
        {
            nlohmann::json close = tools.Find( "view_board" )->run( { { "width_px", 1600 }, { "ref", zoom } } );
            wxMemoryBuffer png = wxBase64Decode( wxString( close["_image"]["data"].get<std::string>() ) );
            wxFileName     out( fn );
            out.SetName( fn.GetName() + wxS( ".reroute.zoom" ) );
            out.SetExt( wxS( "png" ) );
            wxFFile f( out.GetFullPath(), wxS( "wb" ) );
            f.Write( png.GetData(), png.GetDataLen() );
        }

        board->SetProject( nullptr );
        return;
    }

    nlohmann::json report = tools.Find( "route_board" )->run( args );
    BOOST_TEST_MESSAGE( "ROUTE " << report.dump() );

    // The pours the router asks for: one on each outer layer over the board outline, then filled
    for( const nlohmann::json& net : report.value( "pour_needed", nlohmann::json::array() ) )
    {
        for( const char* layer : { "B.Cu", "F.Cu" } )
            tools.Find( "add_zone" )->run( { { "net", net }, { "layer", layer }, { "use_board_outline", true } } );

        tools.Find( "refill_zones" )->run( { { "net", net } } );
    }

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
