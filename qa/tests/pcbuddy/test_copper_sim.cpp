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

#include <board.h>
#include <board_design_settings.h>
#include <board_stackup_manager/board_stackup.h>
#include <footprint.h>
#include <geometry/shape_poly_set.h>
#include <netinfo.h>
#include <pad.h>
#include <pcb_track.h>
#include <zone.h>

#include <pcbuddy/agent/tool_registry.h>
#include <pcbuddy/pcb/copper_sim.h>

#include <numbers>


namespace
{

constexpr double SHEET = 1.72e-5 / 0.035; // ohm per square

int mm( double aMm )
{
    return pcbIUScale.mmToIU( aMm );
}

} // namespace


struct COPPER_FIXTURE
{
    COPPER_FIXTURE()
    {
        m_board.SetCopperLayerCount( 2 );
        BOARD_DESIGN_SETTINGS& bds = m_board.GetDesignSettings();
        bds.GetStackupDescriptor().RemoveAll();
        bds.GetStackupDescriptor().BuildDefaultStackupList( &bds, 2 );
        bds.m_HasStackup = true;

        m_net = new NETINFO_ITEM( &m_board, wxS( "+5V" ) );
        m_board.Add( m_net );
    }

    void pad( const wxString& aRef, VECTOR2I aAt, VECTOR2I aSize = VECTOR2I( mm( 0.5 ), mm( 0.5 ) ) )
    {
        FOOTPRINT* fp = new FOOTPRINT( &m_board );
        fp->SetReference( aRef );
        fp->SetPosition( aAt );

        PAD* pad = new PAD( fp );
        pad->SetNumber( wxS( "1" ) );
        pad->SetAttribute( PAD_ATTRIB::SMD );
        pad->SetLayerSet( LSET( { F_Cu } ) );
        pad->SetShape( PADSTACK::ALL_LAYERS, PAD_SHAPE::RECTANGLE );
        pad->SetSize( PADSTACK::ALL_LAYERS, aSize );
        pad->SetPosition( aAt );
        pad->SetNet( m_net );
        fp->Add( pad );
        m_board.Add( fp );
    }

    void track( VECTOR2I aFrom, VECTOR2I aTo, double aWidth, PCB_LAYER_ID aLayer = F_Cu )
    {
        PCB_TRACK* t = new PCB_TRACK( &m_board );
        t->SetStart( aFrom );
        t->SetEnd( aTo );
        t->SetWidth( mm( aWidth ) );
        t->SetLayer( aLayer );
        t->SetNet( m_net );
        m_board.Add( t );
    }

    void via( VECTOR2I aAt )
    {
        PCB_VIA* v = new PCB_VIA( &m_board );
        v->SetPosition( aAt );
        v->SetWidth( PADSTACK::ALL_LAYERS, mm( 0.6 ) );
        v->SetDrill( mm( 0.3 ) );
        v->SetLayerPair( F_Cu, B_Cu );
        v->SetNet( m_net );
        m_board.Add( v );
    }

    void zone( VECTOR2I aAt, VECTOR2I aSize, PCB_LAYER_ID aLayer = F_Cu, bool aFilled = true )
    {
        ZONE*            z = new ZONE( &m_board );
        SHAPE_LINE_CHAIN box;

        box.Append( aAt );
        box.Append( aAt.x + aSize.x, aAt.y );
        box.Append( aAt + aSize );
        box.Append( aAt.x, aAt.y + aSize.y );
        box.SetClosed( true );
        z->SetLayer( aLayer );
        z->SetNet( m_net );
        z->Outline()->AddOutline( box );

        if( aFilled )
            z->SetFilledPolysList( aLayer, SHAPE_POLY_SET( box ) );

        z->SetIsFilled( aFilled );
        z->SetNeedRefill( !aFilled );
        m_board.Add( z );
    }

    COPPER_SIM_RESULT run( std::vector<COPPER_LOAD> aLoads = { { "U1.1", 2.0 } } )
    {
        return SimulateCopper( m_board, { "+5V", "J1.1", std::move( aLoads ) } );
    }

    /// Ohms of one via barrel through the default board.
    double barrel()
    {
        double height = double( m_board.GetDesignSettings().GetStackupDescriptor().GetLayerDistance( F_Cu, B_Cu ) )
                        / pcbIUScale.IU_PER_MM;
        return 1.72e-5 * height / ( std::numbers::pi * 0.32 * 0.02 );
    }

    BOARD         m_board;
    NETINFO_ITEM* m_net = nullptr;
};


BOOST_FIXTURE_TEST_SUITE( CopperSim, COPPER_FIXTURE )


BOOST_AUTO_TEST_CASE( StraightAndDiagonalTracks )
{
    for( VECTOR2I end : { VECTOR2I( mm( 40 ), 0 ), VECTOR2I( mm( 30 ), mm( 30 ) ) } )
    {
        COPPER_FIXTURE f;
        f.pad( wxS( "J1" ), { 0, 0 } );
        f.pad( wxS( "U1" ), end );
        f.track( { 0, 0 }, end, 0.25 );

        // The pads hide the track's ends: half a pad, or half its diagonal, at each
        double length = end.EuclideanNorm() / pcbIUScale.IU_PER_MM - ( end.y ? 0.5 * std::numbers::sqrt2 : 0.5 );
        auto   r = f.run();

        BOOST_CHECK_CLOSE( r.loads[0].drop, 2 * SHEET * length / 0.25, 2 );
        BOOST_REQUIRE( !r.hottest.empty() );
        BOOST_CHECK_CLOSE( r.hottest[0].density, 2 / ( 0.25 * 0.035 ), 0.1 );
        BOOST_CHECK_CLOSE( r.lossW, 2 * r.loads[0].drop, 0.01 );
    }
}


BOOST_AUTO_TEST_CASE( TracksMeetingMidway )
{
    pad( wxS( "J1" ), { 0, 0 } );
    pad( wxS( "U1" ), { mm( 40 ), 0 } );
    pad( wxS( "U2" ), { mm( 20 ), mm( 20 ) } );
    track( { 0, 0 }, { mm( 40 ), 0 }, 0.25 );
    track( { mm( 20 ), 0 }, { mm( 20 ), mm( 20 ) }, 0.25 );

    auto r = run( { { "U1.1", 1.0 }, { "U2.1", 1.0 } } );

    // 2 A over the first 19.75 mm, then 1 A over each 19.75 mm branch
    BOOST_CHECK_CLOSE( r.loads[0].drop, SHEET * 3 * 19.75 / 0.25, 2 );
    BOOST_CHECK_CLOSE( r.loads[1].drop, SHEET * 3 * 19.75 / 0.25, 2 );
}


BOOST_AUTO_TEST_CASE( ViasShareTheCurrent )
{
    for( int count : { 1, 4 } )
    {
        COPPER_FIXTURE f;
        f.pad( wxS( "J1" ), { 0, 0 } );
        f.pad( wxS( "U1" ), { mm( 20 ), 0 } );

        // Vias in each pad, so that only barrels and the bottom tracks between them carry current
        for( int i = 0; i < count; ++i )
        {
            int y = mm( 0.1 * i - 0.05 * ( count - 1 ) );
            f.via( { 0, y } );
            f.via( { mm( 20 ), y } );
        }

        f.zone( { -mm( 0.4 ), -mm( 1 ) }, { mm( 20.8 ), mm( 2 ) }, B_Cu );

        auto   r = f.run();
        double barrels = 2 * 2 * f.barrel() / count;

        BOOST_REQUIRE_EQUAL( r.vias.size(), size_t( 2 * count ) );
        BOOST_CHECK_CLOSE( r.vias[0].amps, 2.0 / count, 10 );

        // The pour adds about 19.4 mm of 2 mm wide copper, plus some crowding round the vias
        double rest = ( r.loads[0].drop - barrels ) / 2 / SHEET;
        BOOST_CHECK_GT( rest, 9.5 );
        BOOST_CHECK_LT( rest, 11.5 );
    }
}


BOOST_AUTO_TEST_CASE( ViaBarrel )
{
    pad( wxS( "J1" ), { 0, 0 } );
    pad( wxS( "U1" ), { mm( 20 ), 0 } );
    via( { 0, 0 } );
    via( { mm( 20 ), 0 } );
    track( { 0, 0 }, { mm( 20 ), 0 }, 1.0, B_Cu );

    BOOST_CHECK_CLOSE( run().loads[0].drop, 2 * ( 2 * barrel() + SHEET * 19.4 / 1.0 ), 2 );
}


BOOST_AUTO_TEST_CASE( IpcRatings )
{
    // 1 mm of 35 um copper on an outer layer: about 2.4 A for a 10 C rise
    BOOST_CHECK_CLOSE( IpcRatedAmps( 0.035, true ), 2.39, 2 );
    BOOST_CHECK_CLOSE( IpcRatedAmps( 0.035, false ), 1.195, 2 );

    pad( wxS( "J1" ), { 0, 0 } );
    pad( wxS( "U1" ), { mm( 20 ), 0 } );
    track( { 0, 0 }, { mm( 20 ), 0 }, 1.0, F_Cu );

    auto r = run();
    BOOST_REQUIRE( !r.pieces.empty() );
    BOOST_CHECK_CLOSE( r.pieces[0].amps, 2.0, 1 );
    BOOST_CHECK_CLOSE( r.pieces[0].rated, 2.39, 5 );

    // Each piece names its track, so a fix can be made with edit_track
    BOOST_CHECK_EQUAL( r.pieces[0].id, m_board.Tracks().front()->m_Uuid.AsStdString() );
}


BOOST_AUTO_TEST_CASE( PourIsASheet )
{
    // A pad across the whole of each end makes it a plain strip, off the cell grid on purpose
    pad( wxS( "J1" ), { 0, 0 }, { mm( 1 ), mm( 8 ) } );
    pad( wxS( "U1" ), { mm( 30 ), 0 }, { mm( 1 ), mm( 8 ) } );
    zone( { 0, -mm( 2.53 ) }, { mm( 30 ), mm( 5.06 ) } );

    auto r = run();

    BOOST_CHECK_CLOSE( r.loads[0].drop, 2 * SHEET * 29 / 5.06, 2 );
    BOOST_REQUIRE( !r.hottest.empty() );
    BOOST_CHECK_CLOSE( r.hottest[0].density, 2 / ( 5.06 * 0.035 ), 3 );
}


BOOST_AUTO_TEST_CASE( TrackInsidePourIsNotCountedTwice )
{
    pad( wxS( "J1" ), { 0, 0 }, { mm( 1 ), mm( 8 ) } );
    pad( wxS( "U1" ), { mm( 30 ), 0 }, { mm( 1 ), mm( 8 ) } );
    zone( { 0, -mm( 2.5 ) }, { mm( 30 ), mm( 5 ) } );

    double before = run().loads[0].drop;
    track( { 0, 0 }, { mm( 30 ), 0 }, 1.0 );

    BOOST_CHECK_CLOSE( run().loads[0].drop, before, 0.1 );
}


BOOST_AUTO_TEST_CASE( TrackIntoPour )
{
    pad( wxS( "J1" ), { 0, 0 } );
    pad( wxS( "U1" ), { mm( 40 ), 0 }, { mm( 1 ), mm( 8 ) } );
    track( { 0, 0 }, { mm( 25 ), 0 }, 0.5 );
    zone( { mm( 20 ), -mm( 4 ) }, { mm( 20 ), mm( 8 ) } );

    // 19.75 mm of track, 19.5 mm of 8 mm pour, and up to 2 squares where the current spreads out
    double squares = run().loads[0].drop / 2 / SHEET;
    BOOST_CHECK_GT( squares, 39.5 + 2.44 );
    BOOST_CHECK_LT( squares, 39.5 + 2.44 + 2 );
}


BOOST_AUTO_TEST_CASE( Errors )
{
    pad( wxS( "J1" ), { 0, 0 } );
    pad( wxS( "U1" ), { mm( 20 ), 0 } );

    BOOST_CHECK_THROW( run(), TOOL_ERROR ); // not routed
    track( { 0, 0 }, { mm( 20 ), 0 }, 0.5 );
    BOOST_CHECK_NO_THROW( run() );

    BOOST_CHECK_THROW( run( {} ), TOOL_ERROR );
    BOOST_CHECK_THROW( run( { { "U1.1", 0.0 } } ), TOOL_ERROR );
    BOOST_CHECK_THROW( run( { { "U9.1", 1.0 } } ), TOOL_ERROR );
    BOOST_CHECK_THROW( run( { { "J1.1", 1.0 } } ), TOOL_ERROR );
    BOOST_CHECK_THROW( SimulateCopper( m_board, { "+9V", "J1.1", { { "U1.1", 1.0 } } } ), TOOL_ERROR );

    zone( { 0, 0 }, { mm( 5 ), mm( 5 ) }, F_Cu, false );
    BOOST_CHECK_THROW( run(), TOOL_ERROR );
}


BOOST_AUTO_TEST_SUITE_END()
