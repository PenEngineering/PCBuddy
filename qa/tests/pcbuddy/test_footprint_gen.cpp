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

#include <footprint.h>
#include <pad.h>
#include <pcb_shape.h>
#include <pgm_base.h>
#include <libraries/library_manager.h>
#include <qa_utils/wx_utils/unit_test_utils.h>

#include <pcbuddy/agent/tool_registry.h>
#include <pcbuddy/pcb/footprint_gen.h>
#include <pcbuddy/pcb/library_tools.h>

#include <filesystem>
#include <fstream>
#include <sstream>

using json = nlohmann::json;


namespace
{

/// An SOIC-8 land pattern with a thermal pad.
json soic8()
{
    return { { "name", "TT_SOIC8" },
             { "pattern",
               { { "kind", "dual" }, { "pins", 8 }, { "pitch_mm", 1.27 }, { "span_mm", 5.4 },
                 { "pad_l_mm", 1.5 }, { "pad_w_mm", 0.6 }, { "ep", { { "w_mm", 2.0 }, { "h_mm", 3.0 } } } } },
             { "body_w_mm", 3.9 }, { "body_h_mm", 4.9 } };
}


VECTOR2I at( double aX, double aY )
{
    return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
}


VECTOR2I padAt( FOOTPRINT& aFp, const char* aNumber )
{
    PAD* pad = aFp.FindPadByNumber( wxString( aNumber ) );
    BOOST_REQUIRE_MESSAGE( pad, "no pad " << aNumber );
    return pad->GetPosition();
}


int shapesOn( FOOTPRINT& aFp, PCB_LAYER_ID aLayer )
{
    int n = 0;

    for( BOARD_ITEM* item : aFp.GraphicalItems() )
        n += item->GetLayer() == aLayer;

    return n;
}


/// A project directory with an empty footprint table, and the board and library tools on the Akira board.
struct FOOTPRINT_GEN_FIXTURE : AKIRA_BOARD
{
    FOOTPRINT_GEN_FIXTURE()
    {
        m_dir = std::filesystem::temp_directory_path() / ( "pcbuddy_fpgen_" + std::to_string( getpid() ) );
        std::filesystem::create_directories( m_dir );
        std::ofstream( m_dir / "fp-lib-table" ) << "(fp_lib_table\n  (version 7)\n)\n";

        // ${KIPRJMOD} in the table resolves against the global (null) project, which falls back to the variable
        wxGetEnv( wxS( "KIPRJMOD" ), &m_oldPrjMod );
        wxSetEnv( wxS( "KIPRJMOD" ), wxString( m_dir.string() ) );
        Pgm().GetLibraryManager().LoadProjectTables( wxString( m_dir.string() ), { LIBRARY_TABLE_TYPE::FOOTPRINT } );

        m_session.board = m_board.get();
        m_session.commit = [this]() -> BOARD_COMMIT&
        {
            if( !m_commit )
                m_commit = std::make_unique<BOARD_COMMIT>( &m_toolMgr, true, false );

            return *m_commit;
        };
        m_session.push = [this]()
        {
            if( m_commit )
                m_commit->Push( wxS( "PCBuddy test" ), SKIP_UNDO );

            m_commit.reset();
        };

        RegisterLibraryTools( m_tools, m_session );
        RegisterFootprintGenTools( m_tools, m_session, m_dir );
    }

    ~FOOTPRINT_GEN_FIXTURE()
    {
        wxSetEnv( wxS( "KIPRJMOD" ), m_oldPrjMod );
        std::filesystem::remove_all( m_dir );
    }

    json call( const std::string& aName, const json& aArgs )
    {
        const PCBUDDY_TOOL* tool = m_tools.Find( aName );
        BOOST_REQUIRE_MESSAGE( tool, "no tool " << aName );
        return tool->run( aArgs );
    }

    std::filesystem::path        m_dir;
    wxString                     m_oldPrjMod;
    PCB_EDIT_SESSION             m_session;
    std::unique_ptr<BOARD_COMMIT> m_commit;
    TOOL_REGISTRY                m_tools;
};

} // namespace


BOOST_FIXTURE_TEST_SUITE( FootprintGen, FOOTPRINT_GEN_FIXTURE )


BOOST_AUTO_TEST_CASE( DualPatternIsNumberedDownLeftThenUpRight )
{
    std::unique_ptr<FOOTPRINT> fp = BuildFootprint( soic8() );

    BOOST_CHECK_EQUAL( fp->Pads().size(), 9u );
    BOOST_CHECK_EQUAL( padAt( *fp, "1" ), at( -2.7, -1.905 ) );
    BOOST_CHECK_EQUAL( padAt( *fp, "4" ), at( -2.7, 1.905 ) );
    BOOST_CHECK_EQUAL( padAt( *fp, "5" ), at( 2.7, 1.905 ) );
    BOOST_CHECK_EQUAL( padAt( *fp, "8" ), at( 2.7, -1.905 ) );
    BOOST_CHECK_EQUAL( padAt( *fp, "9" ), at( 0, 0 ) );

    PAD* p1 = fp->FindPadByNumber( wxS( "1" ) );
    BOOST_CHECK_EQUAL( p1->GetSize( F_Cu ), at( 1.5, 0.6 ) );
    BOOST_CHECK( p1->GetAttribute() == PAD_ATTRIB::SMD );
    BOOST_CHECK( fp->GetAttributes() & FP_SMD );
    BOOST_CHECK_EQUAL( fp->GetFPIDAsString(), "PCBuddy:TT_SOIC8" );

    BOOST_CHECK_EQUAL( shapesOn( *fp, F_CrtYd ), 1 );
    BOOST_CHECK_EQUAL( shapesOn( *fp, F_Fab ), 1 );
    BOOST_CHECK_EQUAL( shapesOn( *fp, F_SilkS ), 1 );
}


BOOST_AUTO_TEST_CASE( QuadPatternGoesCounterClockwise )
{
    std::unique_ptr<FOOTPRINT> fp = BuildFootprint(
            { { "name", "TT_QFN16" },
              { "pattern",
                { { "kind", "quad" }, { "pins", 16 }, { "pitch_mm", 0.5 }, { "span_mm", 4.0 }, { "pad_l_mm", 0.8 },
                  { "pad_w_mm", 0.25 } } } } );

    BOOST_CHECK_EQUAL( fp->Pads().size(), 16u );
    BOOST_CHECK_EQUAL( padAt( *fp, "1" ), at( -2, -0.75 ) );
    BOOST_CHECK_EQUAL( padAt( *fp, "5" ), at( -0.75, 2 ) );
    BOOST_CHECK_EQUAL( padAt( *fp, "9" ), at( 2, 0.75 ) );
    BOOST_CHECK_EQUAL( padAt( *fp, "13" ), at( 0.75, -2 ) );
    BOOST_CHECK_EQUAL( fp->FindPadByNumber( wxS( "5" ) )->GetSize( F_Cu ), at( 0.25, 0.8 ) );
}


BOOST_AUTO_TEST_CASE( ThroughHoleMarksPinOneSquare )
{
    std::unique_ptr<FOOTPRINT> fp = BuildFootprint(
            { { "name", "TT_DIP8" },
              { "pattern",
                { { "kind", "dual" }, { "pins", 8 }, { "pitch_mm", 2.54 }, { "span_mm", 7.62 }, { "pad_l_mm", 1.6 },
                  { "pad_w_mm", 1.6 }, { "type", "tht" }, { "drill_mm", 0.8 } } } } );

    BOOST_CHECK( fp->FindPadByNumber( wxS( "1" ) )->GetShape( F_Cu ) == PAD_SHAPE::RECTANGLE );
    BOOST_CHECK( fp->FindPadByNumber( wxS( "2" ) )->GetShape( F_Cu ) == PAD_SHAPE::CIRCLE );
    BOOST_CHECK( fp->FindPadByNumber( wxS( "2" ) )->GetAttribute() == PAD_ATTRIB::PTH );
    BOOST_CHECK_EQUAL( fp->FindPadByNumber( wxS( "2" ) )->GetDrillSize(), at( 0.8, 0.8 ) );
    BOOST_CHECK( fp->GetAttributes() & FP_THROUGH_HOLE );
}


BOOST_AUTO_TEST_CASE( ExplicitPadsAndMountingHole )
{
    std::unique_ptr<FOOTPRINT> fp = BuildFootprint(
            { { "name", "TT_CONN" },
              { "pads",
                { { { "number", "1" }, { "x_mm", -1.0 }, { "y_mm", 0.0 }, { "w_mm", 0.6 }, { "h_mm", 1.2 } },
                  { { "number", "2" }, { "x_mm", 1.0 }, { "y_mm", 0.0 }, { "w_mm", 0.6 }, { "h_mm", 1.2 },
                    { "shape", "rect" } },
                  { { "x_mm", 0.0 }, { "y_mm", 2.0 }, { "w_mm", 1.0 }, { "h_mm", 1.0 }, { "type", "npth" },
                    { "drill_mm", 1.0 } } } } } );

    BOOST_CHECK_EQUAL( fp->Pads().size(), 3u );
    BOOST_CHECK( fp->FindPadByNumber( wxS( "2" ) )->GetShape( F_Cu ) == PAD_SHAPE::RECTANGLE );
    BOOST_CHECK( fp->Pads().back()->GetAttribute() == PAD_ATTRIB::NPTH );
    BOOST_CHECK( fp->Pads().back()->GetNumber().IsEmpty() );
}


BOOST_AUTO_TEST_CASE( BadArgumentsAreRefused )
{
    json touching = soic8();
    touching["pattern"]["pad_w_mm"] = 1.27;
    BOOST_CHECK_THROW( BuildFootprint( touching ), TOOL_ERROR );

    json odd = soic8();
    odd["pattern"]["pins"] = 7;
    BOOST_CHECK_THROW( BuildFootprint( odd ), TOOL_ERROR );

    json bigEp = soic8();
    bigEp["pattern"]["ep"]["w_mm"] = 5.0; // reaches the pad rows
    BOOST_CHECK_THROW( BuildFootprint( bigEp ), TOOL_ERROR );

    json badName = soic8();
    badName["name"] = "a/b";
    BOOST_CHECK_THROW( BuildFootprint( badName ), TOOL_ERROR );

    BOOST_CHECK_THROW( BuildFootprint( { { "name", "TT_NONE" } } ), TOOL_ERROR );

    json noDrill = { { "name", "TT_X" },
                     { "pads", { { { "number", "1" }, { "x_mm", 0 }, { "y_mm", 0 }, { "w_mm", 1 }, { "h_mm", 1 },
                                   { "type", "tht" } } } } };
    BOOST_CHECK_THROW( BuildFootprint( noDrill ), TOOL_ERROR );
}


BOOST_AUTO_TEST_CASE( CreateSavesToProjectLibraryAndPlaces )
{
    json r = call( "create_footprint", soic8() );

    BOOST_CHECK_EQUAL( r["footprint"], "PCBuddy:TT_SOIC8" );
    BOOST_CHECK_EQUAL( r["pads"], 9 );
    BOOST_CHECK( r["library_added"].get<bool>() );
    BOOST_CHECK( std::filesystem::exists( m_dir / "PCBuddy.pretty" / "TT_SOIC8.kicad_mod" ) );

    std::stringstream table;
    table << std::ifstream( m_dir / "fp-lib-table" ).rdbuf();
    BOOST_CHECK_MESSAGE( table.str().find( "${KIPRJMOD}/PCBuddy.pretty" ) != std::string::npos, table.str() );

    call( "add_footprint", { { "footprint", "PCBuddy:TT_SOIC8" }, { "ref", "TT9" }, { "x_mm", 10.0 }, { "y_mm", 10.0 } } );
    m_session.push();

    FOOTPRINT* placed = m_board->FindFootprintByReference( wxS( "TT9" ) );
    BOOST_REQUIRE( placed );
    BOOST_CHECK_EQUAL( placed->Pads().size(), 9u );

    BOOST_CHECK_THROW( call( "create_footprint", soic8() ), TOOL_ERROR );

    json again = soic8();
    again["overwrite"] = true;
    BOOST_CHECK( !call( "create_footprint", again )["library_added"].get<bool>() );

    BOOST_CHECK( m_tools.Find( "create_footprint" )->edits );
}


BOOST_AUTO_TEST_SUITE_END()
