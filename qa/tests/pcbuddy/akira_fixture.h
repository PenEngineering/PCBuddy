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

#ifndef PCBUDDY_QA_AKIRA_FIXTURE_H
#define PCBUDDY_QA_AKIRA_FIXTURE_H

#include <qa_utils/wx_utils/unit_test_utils.h>
#include <pcbnew_utils/board_test_utils.h>
#include <pcbnew_utils/board_file_utils.h>

#include <board.h>
#include <board_commit.h>
#include <board_design_settings.h>
#include <drc/drc_engine.h>
#include <drc/drc_item.h>
#include <settings/settings_manager.h>
#include <tool/tool_manager.h>

#include <set>
#include <tuple>

#include "test_data_dir.h"


/// The Akira board copy with a DRC engine, connectivity and a tool manager for commits.
struct AKIRA_BOARD
{
    AKIRA_BOARD()
    {
        wxString base = PCBUDDY_TEST::AkiraDir() + wxS( "/HWAkiraConsole" );

        m_settingsManager.LoadProject( base + wxS( ".kicad_pro" ) );
        m_board = KI_TEST::ReadBoardFromFileOrStream( ( base + wxS( ".kicad_pcb" ) ).ToStdString() );
        BOOST_REQUIRE( m_board );
        m_board->SetProject( &m_settingsManager.Prj() );

        auto drc = std::make_shared<DRC_ENGINE>( m_board.get(), &m_board->GetDesignSettings() );
        drc->InitEngine( wxFileName() );
        m_board->GetDesignSettings().m_DRCEngine = drc;
        m_board->BuildListOfNets();
        m_board->BuildConnectivity();

        m_toolMgr.SetEnvironment( m_board.get(), nullptr, nullptr, nullptr, nullptr );
        m_tool = new KI_TEST::DUMMY_TOOL();
        m_toolMgr.RegisterTool( m_tool );
    }

    ~AKIRA_BOARD() { m_board->SetProject( nullptr ); }

    /**
     * Refill zones, run DRC with only aCodes at error severity and return
     * (error code, main item id, aux item id) with the two ids sorted.
     */
    std::set<std::tuple<int, KIID, KIID>> DrcViolations( const std::set<int>& aCodes )
    {
        KI_TEST::FillZones( m_board.get() );
        m_board->BuildConnectivity();

        BOARD_DESIGN_SETTINGS& bds = m_board->GetDesignSettings();

        for( int code = 0; code < DRCE_LAST; ++code )
        {
            bds.m_DRCSeverities[code] =
                    aCodes.count( code ) ? RPT_SEVERITY_ERROR : RPT_SEVERITY_IGNORE;
        }

        std::set<std::tuple<int, KIID, KIID>> found;

        bds.m_DRCEngine->SetViolationHandler(
                [&]( const std::shared_ptr<DRC_ITEM>& aItem, const VECTOR2I&, int,
                     const std::function<void( PCB_MARKER* )>& )
                {
                    int  code = aItem->GetErrorCode();
                    KIID a = aItem->GetMainItemID();
                    KIID b = aItem->GetAuxItemID();

                    if( aCodes.count( code ) )
                        found.insert( { code, std::min( a, b ), std::max( a, b ) } );
                } );

        bds.m_DRCEngine->RunTests( EDA_UNITS::MM, true, false );
        bds.m_DRCEngine->ClearViolationHandler();
        return found;
    }

    SETTINGS_MANAGER       m_settingsManager;
    std::unique_ptr<BOARD> m_board;
    TOOL_MANAGER           m_toolMgr;
    KI_TEST::DUMMY_TOOL*   m_tool = nullptr;
};

#endif
