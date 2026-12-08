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
 * Agent lab, schematic side: run the tool calls in PCBUDDY_AGENT_SCRIPT (a JSON array of
 * {"tool": name, "args": {...}}) against the schematic PCBUDDY_AGENT_SCH with the same schematic
 * tools the PCBuddy agent gets, print each result, and save the schematic.  The project's own
 * library tables are used.  Without PCBUDDY_AGENT_SCH the case does nothing.
 */

#include <qa_utils/wx_utils/unit_test_utils.h>
#include <eeschema_test_utils.h>

#include <libraries/library_manager.h>
#include <libraries/symbol_library_adapter.h>
#include <pgm_base.h>
#include <project_sch.h>
#include <sch_io/sch_io.h>
#include <sch_io/sch_io_mgr.h>
#include <schematic.h>
#include <wx/filename.h>

#include <fstream>

#include <pcbuddy/agent/tool_registry.h>
#include <pcbuddy/sch/sch_edit_tools.h>
#include <pcbuddy/sch/sch_library_tools.h>
#include <pcbuddy/sch/sch_part_tools.h>
#include <pcbuddy/sch/sch_structure_tools.h>
#include <pcbuddy/sch/sch_tools.h>


BOOST_FIXTURE_TEST_SUITE( AgentLabSch, KI_TEST::SCHEMATIC_TEST_FIXTURE )


BOOST_AUTO_TEST_CASE( RunScript )
{
    const char* schPath = std::getenv( "PCBUDDY_AGENT_SCH" );
    const char* scriptPath = std::getenv( "PCBUDDY_AGENT_SCRIPT" );

    if( !schPath || !scriptPath )
        return;

    wxFileName fn( wxString::FromUTF8( schPath ) );
    LoadSchematic( fn );
    Pgm().GetLibraryManager().LoadGlobalTables( { LIBRARY_TABLE_TYPE::SYMBOL } );
    Pgm().GetLibraryManager().LoadProjectTables(fn.GetPath(), { LIBRARY_TABLE_TYPE::SYMBOL } );

    SCH_EDIT_SESSION session;
    TOOL_REGISTRY    tools;

    session.schematic = m_schematic.get();
    session.loadLibSymbol = [&]( const LIB_ID& aId ) -> const LIB_SYMBOL*
    {
        SYMBOL_LIBRARY_ADAPTER* adapter = PROJECT_SCH::SymbolLibAdapter( &m_schematic->Project() );
        wxString                nick = aId.GetLibNickname().wx_str();

        if( !adapter || ( !adapter->IsLibraryLoaded( nick ) && !adapter->LoadEnabledLibrary( nick ) ) )
            return nullptr;

        return adapter->LoadSymbol( aId );
    };

    RegisterSchTools( tools, session );
    RegisterSchEditTools( tools, session );
    RegisterSchStructureTools( tools, session );
    RegisterSchLibraryTools( tools, session );
    RegisterSchPartTools( tools, session );

    nlohmann::json script = nlohmann::json::parse( std::ifstream( scriptPath ) );
    int            n = 0;

    for( const nlohmann::json& call : script )
    {
        std::string    name = call.at( "tool" ).get<std::string>();
        nlohmann::json out;

        try
        {
            const PCBUDDY_TOOL* tool = tools.Find( name );
            out = tool ? tool->run( call.value( "args", nlohmann::json::object() ) )
                       : nlohmann::json( { { "error", "no tool " + name } } );
        }
        catch( const std::exception& e )
        {
            out = { { "error", e.what() } };
        }

        BOOST_TEST_MESSAGE( "[" << n++ << "] " << name << " " << call.value( "args", nlohmann::json::object() ).dump()
                                << "\n  -> " << out.dump() );
    }

    std::unique_ptr<SCH_IO> io( SCH_IO_MGR::FindPlugin( SCH_IO_MGR::SCH_KICAD ) );

    for( const SCH_SHEET_PATH& path : m_schematic->Hierarchy() )
    {
        io->SaveSchematicFile( path.LastScreen()->GetFileName(), path.Last(), m_schematic.get() );
    }
}


BOOST_AUTO_TEST_SUITE_END()
