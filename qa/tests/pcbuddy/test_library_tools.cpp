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
#include <pcb_track.h>
#include <pgm_base.h>
#include <libraries/library_manager.h>
#include <qa_utils/wx_utils/unit_test_utils.h>

#include <pcbuddy/agent/tool_registry.h>
#include <pcbuddy/core/proposal.h>
#include <pcbuddy/pcb/library_tools.h>

#include <filesystem>
#include <fstream>

using json = nlohmann::json;


namespace
{

const char* const LIB_NICK = "PCBuddyTestLib";

/// A two-pad footprint with the given pad numbers.
std::string footprintText( const std::string& aName, const std::string& aPad1, const std::string& aPad2 )
{
    auto pad = [&]( const std::string& aNumber, double aX )
    {
        return "(pad \"" + aNumber + "\" smd rect (at " + std::to_string( aX ) + " 0) (size 1 1) "
               "(layers \"F.Cu\" \"F.Paste\" \"F.Mask\"))\n";
    };

    return "(footprint \"" + aName + "\" (version 20240108) (generator \"pcbnew\") (layer \"F.Cu\")\n"
           "(descr \"trace test part\") (tags \"pcbuddytest\")\n" + pad( aPad1, -1 ) + pad( aPad2, 1 ) + ")\n";
}


/// A temporary library of R_A (pads 1, 2), R_B (pads 1, 3) and R_C (pads 2, 1) behind a project table.
struct LIBRARY_TOOLS_FIXTURE : AKIRA_BOARD
{
    LIBRARY_TOOLS_FIXTURE() :
            m_proposal( { [this]( const KIID& aId ) -> EDA_ITEM* { return m_board->ResolveItem( aId, true ); },
                          []( EDA_ITEM* aLive, EDA_ITEM* aImage )
                          {
                              static_cast<BOARD_ITEM*>( aLive )->SwapItemData( static_cast<BOARD_ITEM*>( aImage ) );
                          } } )
    {
        m_dir = std::filesystem::temp_directory_path() / ( "pcbuddy_libtools_" + std::to_string( getpid() ) );
        std::filesystem::create_directories( m_dir / "lib.pretty" );

        std::ofstream( m_dir / "lib.pretty" / "R_A.kicad_mod" ) << footprintText( "R_A", "1", "2" );
        std::ofstream( m_dir / "lib.pretty" / "R_B.kicad_mod" ) << footprintText( "R_B", "1", "3" );
        std::ofstream( m_dir / "lib.pretty" / "R_C.kicad_mod" ) << footprintText( "R_C", "2", "1" );
        std::ofstream( m_dir / "fp-lib-table" )
                << "(fp_lib_table\n  (version 7)\n  (lib (name \"" << LIB_NICK << "\")(type \"KiCad\")(uri \""
                << ( m_dir / "lib.pretty" ).string() << "\")(options \"\")(descr \"PCBuddy test\"))\n)\n";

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
    }

    ~LIBRARY_TOOLS_FIXTURE() { std::filesystem::remove_all( m_dir ); }

    json call( const std::string& aName, const json& aArgs = json::object() )
    {
        const PCBUDDY_TOOL* tool = m_tools.Find( aName );
        BOOST_REQUIRE_MESSAGE( tool, "no tool " << aName );
        return tool->run( aArgs );
    }

    /// The footprint ref with pads "1" and "2" both on nets, and the nets.
    FOOTPRINT* twoNetPartWithTracks()
    {
        for( FOOTPRINT* fp : m_board->Footprints() )
        {
            if( fp->Pads().size() != 2 || fp->GetReference().StartsWith( wxS( "REF" ) ) )
                continue;

            PAD* p1 = fp->FindPadByNumber( wxS( "1" ) );
            PAD* p2 = fp->FindPadByNumber( wxS( "2" ) );

            if( p1 && p2 && p1->GetNetCode() > 0 && p2->GetNetCode() > 0 && p1->GetNetCode() != p2->GetNetCode()
                && !touching( fp ).empty() )
            {
                return fp;
            }
        }

        BOOST_FAIL( "no suitable part on the board" );
        return nullptr;
    }

    std::vector<PCB_TRACK*> touching( FOOTPRINT* aFp )
    {
        std::vector<PCB_TRACK*> out;

        for( PCB_TRACK* t : m_board->Tracks() )
        {
            for( PAD* pad : aFp->Pads() )
            {
                if( pad->GetNetCode() == t->GetNetCode() && ( pad->HitTest( t->GetStart() ) || pad->HitTest( t->GetEnd() ) ) )
                {
                    out.push_back( t );
                    break;
                }
            }
        }

        return out;
    }

    void rejectAll()
    {
        BOARD_COMMIT undo( &m_toolMgr, true, false );
        m_proposal.RejectAll( undo );
        undo.Push( wxS( "Reject" ), SKIP_UNDO );
    }

    std::filesystem::path         m_dir;
    TOOL_REGISTRY                 m_tools;
    PCB_EDIT_SESSION              m_session;
    PROPOSAL                      m_proposal;
    std::unique_ptr<BOARD_COMMIT> m_commit;
};


/// The error text a call throws, or empty if it did not throw.
#define ERROR_OF( aCall ) [&]() -> std::string                      \
    {                                                               \
        try                                                         \
        {                                                           \
            aCall;                                                  \
        }                                                           \
        catch( const TOOL_ERROR& e )                                \
        {                                                           \
            return e.what();                                        \
        }                                                           \
        return std::string();                                       \
    }()

} // namespace


BOOST_FIXTURE_TEST_SUITE( LibraryTools, LIBRARY_TOOLS_FIXTURE )


BOOST_AUTO_TEST_CASE( ListLibrariesShowsProjectTable )
{
    json libs = call( "list_footprint_libraries" )["libraries"];

    bool found = std::any_of( libs.begin(), libs.end(),
                              []( const json& l ) { return l["library"] == LIB_NICK && l["enabled"] == true; } );
    BOOST_CHECK( found );
}


BOOST_AUTO_TEST_CASE( SearchMatchesNicknameAndName )
{
    json r = call( "search_footprints", { { "query", "pcbuddytestlib:r_" }, { "library", LIB_NICK } } );
    BOOST_CHECK_EQUAL( r["footprints"].size(), 3u );
    BOOST_CHECK_EQUAL( r["footprints"][0]["pads"].get<int>(), 2 );

    json one = call( "search_footprints", { { "query", "R_B" }, { "library", LIB_NICK } } );
    BOOST_REQUIRE_EQUAL( one["footprints"].size(), 1u );
    BOOST_CHECK_EQUAL( one["footprints"][0]["id"], std::string( LIB_NICK ) + ":R_B" );

    BOOST_CHECK( call( "search_footprints", { { "query", "nosuchpart" }, { "library", LIB_NICK } } )["footprints"].empty() );
}


BOOST_AUTO_TEST_CASE( SearchBadArguments )
{
    BOOST_CHECK( !ERROR_OF( call( "search_footprints", { { "query", "" } } ) ).empty() );
    BOOST_CHECK( !ERROR_OF( call( "search_footprints", { { "query", "x" }, { "library", "NoLib" } } ) ).empty() );
    BOOST_CHECK( !ERROR_OF( call( "search_footprints" ) ).empty() );
}


BOOST_AUTO_TEST_CASE( GetLibraryFootprintDescribesPads )
{
    json r = call( "get_library_footprint", { { "id", std::string( LIB_NICK ) + ":R_B" } } );

    BOOST_CHECK_EQUAL( r["description"], "trace test part" );
    BOOST_REQUIRE_EQUAL( r["pads"].size(), 2u );
    BOOST_CHECK_EQUAL( r["pads"][0]["number"], "1" );
    BOOST_CHECK_EQUAL( r["pads"][1]["number"], "3" );
    BOOST_CHECK_EQUAL( r["pads"][0]["shape"], "rect" );
    BOOST_CHECK_CLOSE( r["pads"][0]["width_mm"].get<double>(), 1.0, 0.001 );
    BOOST_CHECK_EQUAL( m_board->Footprints().size(), 274u );
}


BOOST_AUTO_TEST_CASE( GetLibraryFootprintBadIds )
{
    BOOST_CHECK( !ERROR_OF( call( "get_library_footprint", { { "id", "nocolon" } } ) ).empty() );
    BOOST_CHECK( !ERROR_OF( call( "get_library_footprint", { { "id", "NoLib:R_A" } } ) ).empty() );
    BOOST_CHECK( !ERROR_OF( call( "get_library_footprint", { { "id", std::string( LIB_NICK ) + ":Nope" } } ) ).empty() );
}


BOOST_AUTO_TEST_CASE( ReplaceKeepsPlacementAndNets )
{
    FOOTPRINT*  old = twoNetPartWithTracks();
    wxString    ref = old->GetReference();
    VECTOR2I    at = old->GetPosition();
    double      angle = old->GetOrientationDegrees();
    int         net1 = old->FindPadByNumber( wxS( "1" ) )->GetNetCode();
    int         net2 = old->FindPadByNumber( wxS( "2" ) )->GetNetCode();
    size_t      count = m_board->Footprints().size();
    std::string id = std::string( LIB_NICK ) + ":R_A";

    json r = call( "replace_footprint", { { "ref", ref.ToStdString() }, { "footprint", id } } );

    FOOTPRINT* now = m_board->FindFootprintByReference( ref );
    BOOST_REQUIRE( now );
    BOOST_CHECK_EQUAL( now->GetFPIDAsString().ToStdString(), id );
    BOOST_CHECK_EQUAL( m_board->Footprints().size(), count );
    BOOST_CHECK_EQUAL( now->GetPosition(), at );
    BOOST_CHECK_CLOSE( now->GetOrientationDegrees() + 1000, angle + 1000, 0.001 );
    BOOST_CHECK_EQUAL( now->FindPadByNumber( wxS( "1" ) )->GetNetCode(), net1 );
    BOOST_CHECK_EQUAL( now->FindPadByNumber( wxS( "2" ) )->GetNetCode(), net2 );
    BOOST_CHECK( r["lost_nets"].empty() );
    BOOST_CHECK( r["unconnected_pads"].empty() );
}


BOOST_AUTO_TEST_CASE( ReplaceReportsPinoutMismatch )
{
    FOOTPRINT* old = twoNetPartWithTracks();
    wxString   ref = old->GetReference();
    wxString   net2 = old->FindPadByNumber( wxS( "2" ) )->GetNetname();
    int        net1 = old->FindPadByNumber( wxS( "1" ) )->GetNetCode();

    json r = call( "replace_footprint",
                   { { "ref", ref.ToStdString() }, { "footprint", std::string( LIB_NICK ) + ":R_B" } } );

    // R_B has pads 1 and 3: pad 2's net has nowhere to go and pad 3 gets nothing
    BOOST_REQUIRE_EQUAL( r["lost_nets"].size(), 1u );
    BOOST_CHECK_EQUAL( r["lost_nets"][0]["pad"], "2" );
    BOOST_CHECK_EQUAL( r["lost_nets"][0]["net"], net2.ToStdString() );
    BOOST_REQUIRE_EQUAL( r["unconnected_pads"].size(), 1u );
    BOOST_CHECK_EQUAL( r["unconnected_pads"][0], "3" );

    FOOTPRINT* now = m_board->FindFootprintByReference( ref );
    BOOST_CHECK_EQUAL( now->FindPadByNumber( wxS( "1" ) )->GetNetCode(), net1 );
    BOOST_CHECK_EQUAL( now->FindPadByNumber( wxS( "3" ) )->GetNetCode(), 0 );
}


BOOST_AUTO_TEST_CASE( ReplaceMatchesByNumberNotPosition )
{
    FOOTPRINT* old = twoNetPartWithTracks();
    wxString   ref = old->GetReference();
    int        net1 = old->FindPadByNumber( wxS( "1" ) )->GetNetCode();
    int        net2 = old->FindPadByNumber( wxS( "2" ) )->GetNetCode();

    // R_C lists pad 2 first, but the nets still follow the numbers
    call( "replace_footprint", { { "ref", ref.ToStdString() }, { "footprint", std::string( LIB_NICK ) + ":R_C" } } );

    FOOTPRINT* now = m_board->FindFootprintByReference( ref );
    BOOST_CHECK_EQUAL( now->FindPadByNumber( wxS( "1" ) )->GetNetCode(), net1 );
    BOOST_CHECK_EQUAL( now->FindPadByNumber( wxS( "2" ) )->GetNetCode(), net2 );
}


BOOST_AUTO_TEST_CASE( ReplaceBadArgumentsLeaveBoard )
{
    FOOTPRINT* old = twoNetPartWithTracks();
    wxString   ref = old->GetReference();
    KIID       id = old->m_Uuid;

    BOOST_CHECK( !ERROR_OF( call( "replace_footprint", { { "ref", "NOPE" }, { "footprint", std::string( LIB_NICK ) + ":R_A" } } ) ).empty() );
    BOOST_CHECK( !ERROR_OF( call( "replace_footprint", { { "ref", ref.ToStdString() }, { "footprint", "NoLib:R_A" } } ) ).empty() );
    BOOST_CHECK( !ERROR_OF( call( "replace_footprint", { { "ref", ref.ToStdString() }, { "footprint", std::string( LIB_NICK ) + ":Nope" } } ) ).empty() );
    BOOST_CHECK( !ERROR_OF( call( "replace_footprint", { { "ref", ref.ToStdString() } } ) ).empty() );

    BOOST_CHECK( m_board->FindFootprintByReference( ref )->m_Uuid == id );
    BOOST_CHECK_EQUAL( m_board->Footprints().size(), 274u );
}


BOOST_AUTO_TEST_CASE( ReplaceRejectRestores )
{
    m_session.proposal = &m_proposal;

    FOOTPRINT* old = twoNetPartWithTracks();
    wxString   ref = old->GetReference();
    KIID       id = old->m_Uuid;
    wxString   fpid = old->GetFPIDAsString();

    call( "replace_footprint", { { "ref", ref.ToStdString() }, { "footprint", std::string( LIB_NICK ) + ":R_B" } } );
    BOOST_CHECK( m_board->FindFootprintByReference( ref )->m_Uuid != id );

    rejectAll();

    FOOTPRINT* back = m_board->FindFootprintByReference( ref );
    BOOST_REQUIRE( back );
    BOOST_CHECK( back->m_Uuid == id );
    BOOST_CHECK_EQUAL( back->GetFPIDAsString(), fpid );
    BOOST_CHECK_EQUAL( m_board->Footprints().size(), 274u );
}


BOOST_AUTO_TEST_CASE( AddPlacesFootprintWithoutNets )
{
    json r = call( "add_footprint", { { "footprint", std::string( LIB_NICK ) + ":R_A" }, { "ref", "TT1" },
                                      { "x_mm", 10.0 }, { "y_mm", 20.0 }, { "rotation_deg", 90.0 } } );

    FOOTPRINT* fp = m_board->FindFootprintByReference( wxS( "TT1" ) );
    BOOST_REQUIRE( fp );
    BOOST_CHECK_EQUAL( m_board->Footprints().size(), 275u );
    BOOST_CHECK_EQUAL( fp->GetPosition(), VECTOR2I( pcbIUScale.mmToIU( 10 ), pcbIUScale.mmToIU( 20 ) ) );
    BOOST_CHECK_CLOSE( fp->GetOrientationDegrees(), 90.0, 0.001 );
    BOOST_CHECK_EQUAL( fp->GetLayer(), F_Cu );
    BOOST_CHECK_EQUAL( fp->Pads().front()->GetNetCode(), 0 );
    BOOST_CHECK_EQUAL( r["ref"], "TT1" );

    call( "add_footprint", { { "footprint", std::string( LIB_NICK ) + ":R_A" }, { "ref", "TT2" },
                             { "x_mm", 30.0 }, { "y_mm", 20.0 }, { "layer", "B.Cu" } } );
    BOOST_CHECK_EQUAL( m_board->FindFootprintByReference( wxS( "TT2" ) )->GetLayer(), B_Cu );
}


BOOST_AUTO_TEST_CASE( AddBadArgumentsLeaveBoard )
{
    std::string id = std::string( LIB_NICK ) + ":R_A";
    json        ok = { { "footprint", id }, { "ref", "TT1" }, { "x_mm", 1.0 }, { "y_mm", 1.0 } };

    json dup = ok;
    dup["ref"] = m_board->Footprints().front()->GetReference().ToStdString();
    BOOST_CHECK( !ERROR_OF( call( "add_footprint", dup ) ).empty() );

    json emptyRef = ok;
    emptyRef["ref"] = "";
    BOOST_CHECK( !ERROR_OF( call( "add_footprint", emptyRef ) ).empty() );

    json badLayer = ok;
    badLayer["layer"] = "In1.Cu";
    BOOST_CHECK( !ERROR_OF( call( "add_footprint", badLayer ) ).empty() );

    json badFp = ok;
    badFp["footprint"] = "NoLib:X";
    BOOST_CHECK( !ERROR_OF( call( "add_footprint", badFp ) ).empty() );

    json missing = ok;
    missing.erase( "x_mm" );
    BOOST_CHECK( !ERROR_OF( call( "add_footprint", missing ) ).empty() );

    BOOST_CHECK_EQUAL( m_board->Footprints().size(), 274u );
}


BOOST_AUTO_TEST_CASE( AddRejectRestores )
{
    m_session.proposal = &m_proposal;

    call( "add_footprint", { { "footprint", std::string( LIB_NICK ) + ":R_A" }, { "ref", "TT1" },
                             { "x_mm", 10.0 }, { "y_mm", 20.0 } } );
    BOOST_CHECK_EQUAL( m_board->Footprints().size(), 275u );

    rejectAll();
    BOOST_CHECK_EQUAL( m_board->Footprints().size(), 274u );
    BOOST_CHECK( !m_board->FindFootprintByReference( wxS( "TT1" ) ) );
}


BOOST_AUTO_TEST_CASE( DeleteLeavesCopperAndReportsIt )
{
    FOOTPRINT* fp = twoNetPartWithTracks();
    wxString   ref = fp->GetReference();
    size_t     touching_ = touching( fp ).size();
    size_t     tracks = m_board->Tracks().size();

    json r = call( "delete_footprint", { { "ref", ref.ToStdString() } } );

    BOOST_CHECK( !m_board->FindFootprintByReference( ref ) );
    BOOST_CHECK_EQUAL( m_board->Footprints().size(), 273u );
    BOOST_CHECK_EQUAL( m_board->Tracks().size(), tracks );
    BOOST_CHECK_EQUAL( r["orphaned_tracks"].get<size_t>(), touching_ );
    BOOST_CHECK( !r["nets"].empty() );
}


BOOST_AUTO_TEST_CASE( DeleteBadRefAndReject )
{
    BOOST_CHECK( !ERROR_OF( call( "delete_footprint", { { "ref", "NOPE" } } ) ).empty() );
    BOOST_CHECK_EQUAL( m_board->Footprints().size(), 274u );

    m_session.proposal = &m_proposal;

    FOOTPRINT* fp = twoNetPartWithTracks();
    wxString   ref = fp->GetReference();
    KIID       id = fp->m_Uuid;

    call( "delete_footprint", { { "ref", ref.ToStdString() } } );
    BOOST_CHECK_EQUAL( m_board->Footprints().size(), 273u );

    rejectAll();
    BOOST_CHECK_EQUAL( m_board->Footprints().size(), 274u );
    BOOST_REQUIRE( m_board->FindFootprintByReference( ref ) );
    BOOST_CHECK( m_board->FindFootprintByReference( ref )->m_Uuid == id );
}


BOOST_AUTO_TEST_SUITE_END()
