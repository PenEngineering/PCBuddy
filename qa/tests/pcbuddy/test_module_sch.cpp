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
 * Main file for the schematic tool tests; the pcbnew side lives in test_module.cpp.
 */
#include <boost/test/unit_test.hpp>

#include <wx/app.h>
#include <wx/init.h>

#include <mock_pgm_base.h>
#include <qa_utils/error_handlers.h>
#include <qa_utils/file_utils.h>
#include <qa_utils/wx_utils/wx_assert.h>
#include <qa_utils/wx_utils/wx_log.h>

#include <kiplatform/app.h>

#include <eeschema_settings.h>
#include <kiface_base.h>
#include <pgm_base.h>
#include <settings/kicad_settings.h>
#include <settings/settings_manager.h>
#include <symbol_editor/symbol_editor_settings.h>


bool init_unit_test()
{
    KI_TEST::SetMockConfigDir();
    SetPgm( new MOCK_PGM_BASE() );
    KIPLATFORM::APP::Init();
    boost::unit_test::framework::master_test_suite().p_name.value = "PCBuddy schematic tests";

    wxApp::SetInstance( new wxAppConsole );

    bool ok = wxInitialize( boost::unit_test::framework::master_test_suite().argc,
                            boost::unit_test::framework::master_test_suite().argv );

    wxSetAssertHandler( &KI_TEST::wxAssertThrower );
    delete wxLog::SetActiveTarget( new KI_TEST::QUIET_LOG );

    Pgm().InitPgm( true, true );
    Pgm().GetSettingsManager().RegisterSettings( new KICAD_SETTINGS, false );
    Kiface().InitSettings( Pgm().GetSettingsManager().RegisterSettings( new EESCHEMA_SETTINGS, false ) );
    Pgm().GetSettingsManager().RegisterSettings( new SYMBOL_EDITOR_SETTINGS, false );
    Pgm().GetSettingsManager().Load();
    Pgm().GetSettingsManager().LoadProject( "" );
    return ok;
}


int main( int argc, char* argv[] )
{
    KI_TEST::SCOPED_PROCESS_TEMP_DIR scopedTempDir( "kicad_qa_pcbuddy_sch" );

    int ret = boost::unit_test::unit_test_main( &init_unit_test, argc, argv );

    Pgm().Destroy();

    wxUninitialize();

    return ret;
}
