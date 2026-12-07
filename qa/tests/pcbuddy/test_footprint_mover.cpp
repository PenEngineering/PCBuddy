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

#include <qa_utils/wx_utils/unit_test_utils.h>
#include <pcbnew_utils/board_test_utils.h>
#include <pcbnew_utils/board_file_utils.h>

#include <board.h>
#include <board_commit.h>
#include <board_design_settings.h>
#include <drc/drc_engine.h>
#include <drc/drc_item.h>
#include <footprint.h>
#include <pad.h>
#include <pcb_track.h>
#include <settings/settings_manager.h>
#include <tool/tool_manager.h>

#include <set>

#include "test_data_dir.h"
#include <pcbuddy/pcb/footprint_mover.h>


namespace
{

struct AKIRA_FIXTURE
{
    AKIRA_FIXTURE()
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

    ~AKIRA_FIXTURE() { m_board->SetProject( nullptr ); }

    FOOTPRINT& fp( const wxString& aRef )
    {
        FOOTPRINT* fp = m_board->FindFootprintByReference( aRef );
        BOOST_REQUIRE_MESSAGE( fp, "No footprint " << aRef );
        return *fp;
    }

    /// Shorts and clearance errors after refilling zones.
    std::multiset<std::string> copperViolationList()
    {
        KI_TEST::FillZones( m_board.get() );
        m_board->BuildConnectivity();

        BOARD_DESIGN_SETTINGS& bds = m_board->GetDesignSettings();

        for( int code = 0; code < DRCE_LAST; ++code )
            bds.m_DRCSeverities[code] = RPT_SEVERITY_IGNORE;

        bds.m_DRCSeverities[DRCE_CLEARANCE] = RPT_SEVERITY_ERROR;
        bds.m_DRCSeverities[DRCE_SHORTING_ITEMS] = RPT_SEVERITY_ERROR;

        std::multiset<std::string> found;

        bds.m_DRCEngine->SetViolationHandler(
                [&]( const std::shared_ptr<DRC_ITEM>& aItem, const VECTOR2I& aPos, int,
                     const std::function<void( PCB_MARKER* )>& )
                {
                    if( aItem->GetErrorCode() == DRCE_CLEARANCE
                        || aItem->GetErrorCode() == DRCE_SHORTING_ITEMS )
                    {
                        found.insert( aItem->GetErrorMessage( false ).ToStdString() + " @"
                                      + std::to_string( aPos.x ) + "," + std::to_string( aPos.y ) );
                    }
                } );

        bds.m_DRCEngine->RunTests( EDA_UNITS::MM, true, false );
        bds.m_DRCEngine->ClearViolationHandler();
        return found;
    }

    int copperViolations() { return static_cast<int>( copperViolationList().size() ); }

    /// Print violations present now but not in aBefore.
    void reportNew( const std::multiset<std::string>& aBefore )
    {
        std::multiset<std::string> after = copperViolationList();

        for( const std::string& v : after )
        {
            if( aBefore.count( v ) < after.count( v ) )
                BOOST_TEST_MESSAGE( "NEW: " << v );
        }
    }

    MOVE_RESULT move( FOOTPRINT& aFp, const VECTOR2I& aPos, const EDA_ANGLE& aAngle )
    {
        BOARD_COMMIT commit( &m_toolMgr, true, false );
        MOVE_RESULT  result = MoveFootprint( *m_board, aFp, aPos, aAngle, commit );
        commit.Push( wxS( "PCBuddy test move" ), SKIP_UNDO );
        BOOST_TEST_MESSAGE( aFp.GetReference() << ": " << result.message );
        return result;
    }

    SETTINGS_MANAGER       m_settingsManager;
    std::unique_ptr<BOARD> m_board;
    TOOL_MANAGER           m_toolMgr;
    KI_TEST::DUMMY_TOOL*   m_tool = nullptr;
};


/// A footprint with attached tracks and no other footprint within 1 mm of its bounding box.
FOOTPRINT* isolatedRoutedFootprint( BOARD& aBoard )
{
    for( FOOTPRINT* fp : aBoard.Footprints() )
    {
        BOX2I box = fp->GetBoundingBox( false );
        box.Inflate( pcbIUScale.mmToIU( 0.3 ) );
        bool alone = true;

        for( FOOTPRINT* other : aBoard.Footprints() )
        {
            if( other != fp && box.Intersects( other->GetBoundingBox( false ) ) )
                alone = false;
        }

        if( !alone || fp->Pads().size() < 2 )
            continue;

        int attached = 0;

        for( PCB_TRACK* t : aBoard.Tracks() )
        {
            if( t->Type() == PCB_VIA_T )
                continue;

            for( PAD* pad : fp->Pads() )
            {
                if( pad->HitTest( t->GetStart(), 0, t->GetLayer() )
                    || pad->HitTest( t->GetEnd(), 0, t->GetLayer() ) )
                {
                    attached++;
                }
            }
        }

        if( attached >= 1 )
            return fp;
    }

    return nullptr;
}


bool trackEndsOnPad( BOARD& aBoard, FOOTPRINT& aFp )
{
    for( PCB_TRACK* t : aBoard.Tracks() )
    {
        if( t->Type() == PCB_VIA_T )
            continue;

        for( PAD* pad : aFp.Pads() )
        {
            if( pad->HitTest( t->GetStart(), 0, t->GetLayer() )
                || pad->HitTest( t->GetEnd(), 0, t->GetLayer() ) )
            {
                return true;
            }
        }
    }

    return false;
}

} // namespace


BOOST_FIXTURE_TEST_SUITE( FootprintMover, AKIRA_FIXTURE )


/// J2 sits in a dense USB-C fanout: PNS finds no collision-free shove, so the move falls back.
/// The mover reports it; keeping DRC clean there is not promised.
BOOST_AUTO_TEST_CASE( DenseFootprintStillMoves )
{
    FOOTPRINT& j2 = fp( wxS( "J2" ) );
    VECTOR2I   target = j2.GetPosition() + VECTOR2I( 0, pcbIUScale.mmToIU( 0.5 ) );

    MOVE_RESULT result = move( j2, target, j2.GetOrientation() );

    BOOST_CHECK( result.outcome != MOVE_OUTCOME::FAILED );
    BOOST_CHECK_EQUAL( j2.GetPosition(), target );
}


BOOST_AUTO_TEST_CASE( IsolatedFootprintDrags )
{
    FOOTPRINT* part = isolatedRoutedFootprint( *m_board );
    BOOST_REQUIRE_MESSAGE( part, "no isolated routed footprint on the board" );
    BOOST_TEST_MESSAGE( "isolated: " << part->GetReference() );

    std::multiset<std::string> before = copperViolationList();
    VECTOR2I target = part->GetPosition() + VECTOR2I( pcbIUScale.mmToIU( 0.5 ), 0 );

    MOVE_RESULT result = move( *part, target, part->GetOrientation() );
    reportNew( before );

    BOOST_CHECK( result.outcome == MOVE_OUTCOME::DRAGGED );
    BOOST_CHECK_EQUAL( part->GetPosition(), target );
    BOOST_CHECK_LE( copperViolations(), static_cast<int>( before.size() ) );
}


BOOST_AUTO_TEST_CASE( LargeMoveFallsBack )
{
    FOOTPRINT& j2 = fp( wxS( "J2" ) );
    BOX2I      edges = m_board->ComputeBoundingBox( true );
    VECTOR2I   target( edges.GetLeft() + pcbIUScale.mmToIU( 3 ), j2.GetPosition().y );

    MOVE_RESULT result = move( j2, target, j2.GetOrientation() );

    BOOST_CHECK( result.outcome != MOVE_OUTCOME::FAILED );
    BOOST_CHECK_EQUAL( j2.GetPosition(), target );

    if( result.outcome == MOVE_OUTCOME::FALLBACK_UNROUTED )
        BOOST_CHECK_GT( result.removedTracks, 0 );
}


/// A fallback move also removes a via and the stub behind it when nothing else holds them.
BOOST_AUTO_TEST_CASE( FallbackRemovesOrphanedViaChain )
{
    FOOTPRINT* part = isolatedRoutedFootprint( *m_board );
    BOOST_REQUIRE( part );

    // A net of its own, so no zone fill holds the via
    NETINFO_ITEM* net = new NETINFO_ITEM( m_board.get(), wxS( "TEST_ORPHAN" ) );
    m_board->Add( net );

    PAD* pad = part->Pads().front();
    pad->SetNet( net );

    // The part may sit on either side; the stub starts on the pad's own copper
    PCB_LAYER_ID near = pad->GetPrincipalLayer();
    PCB_LAYER_ID far = near == F_Cu ? B_Cu : F_Cu;

    // pad -> 2 mm stub -> via -> 2 mm stub on the other side, ending in the air
    VECTOR2I a = pad->GetPosition();
    VECTOR2I b = a + VECTOR2I( 0, pcbIUScale.mmToIU( 2 ) );
    VECTOR2I c = b + VECTOR2I( pcbIUScale.mmToIU( 2 ), 0 );

    auto addTrack = [&]( VECTOR2I s, VECTOR2I e, PCB_LAYER_ID l )
    {
        PCB_TRACK* t = new PCB_TRACK( m_board.get() );
        t->SetStart( s );
        t->SetEnd( e );
        t->SetLayer( l );
        t->SetWidth( pcbIUScale.mmToIU( 0.2 ) );
        t->SetNet( net );
        m_board->Add( t );
        return t;
    };

    PCB_TRACK* top = addTrack( a, b, near );
    PCB_VIA*   via = new PCB_VIA( m_board.get() );
    via->SetPosition( b );
    via->SetLayerPair( F_Cu, B_Cu );
    via->SetWidth( PADSTACK::ALL_LAYERS, pcbIUScale.mmToIU( 0.6 ) );
    via->SetDrill( pcbIUScale.mmToIU( 0.3 ) );
    via->SetNet( net );
    m_board->Add( via );
    PCB_TRACK* bottom = addTrack( b, c, far );

    BOX2I    edges = m_board->ComputeBoundingBox( true );
    VECTOR2I target( edges.GetLeft() + pcbIUScale.mmToIU( 3 ), part->GetPosition().y );
    MOVE_RESULT result = move( *part, target, part->GetOrientation() );

    BOOST_REQUIRE( result.outcome == MOVE_OUTCOME::FALLBACK_UNROUTED );

    for( PCB_TRACK* t : m_board->Tracks() )
    {
        BOOST_CHECK( t != top );
        BOOST_CHECK( t != via );
        BOOST_CHECK( t != bottom );
    }
}


BOOST_AUTO_TEST_CASE( RotationOnly )
{
    FOOTPRINT& j3 = fp( wxS( "J3" ) );

    MOVE_RESULT result = move( j3, j3.GetPosition(), j3.GetOrientation() + ANGLE_90 );

    BOOST_CHECK( result.outcome != MOVE_OUTCOME::FAILED );
}


BOOST_AUTO_TEST_SUITE_END()
