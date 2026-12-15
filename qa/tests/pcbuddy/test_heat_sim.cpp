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

#include <algorithm>

#include <board.h>
#include <board_design_settings.h>
#include <board_stackup_manager/board_stackup.h>
#include <footprint.h>
#include <geometry/shape_poly_set.h>
#include <pad.h>
#include <pcb_shape.h>
#include <pcb_track.h>
#include <zone.h>

#include <pcbuddy/agent/tool_registry.h>
#include <pcbuddy/pcb/heat_sim.h>
#include <pcbuddy/pcb/routing_tools.h>


namespace
{

int mm( double aMm )
{
    return pcbIUScale.mmToIU( aMm );
}


struct HEAT_FIXTURE
{
    HEAT_FIXTURE() { layers( 2 ); }

    void layers( int aCount )
    {
        m_board.SetCopperLayerCount( aCount );
        BOARD_DESIGN_SETTINGS& bds = m_board.GetDesignSettings();
        bds.GetStackupDescriptor().RemoveAll();
        bds.GetStackupDescriptor().BuildDefaultStackupList( &bds, aCount );
        bds.m_HasStackup = true;
    }

    void outline( double aX, double aY, double aW, double aH )
    {
        PCB_SHAPE* s = new PCB_SHAPE( &m_board, SHAPE_T::RECTANGLE );
        s->SetStart( { mm( aX ), mm( aY ) } );
        s->SetEnd( { mm( aX + aW ), mm( aY + aH ) } );
        s->SetLayer( Edge_Cuts );
        m_board.Add( s );
    }

    FOOTPRINT* part( const wxString& aRef )
    {
        FOOTPRINT* fp = new FOOTPRINT( &m_board );
        fp->SetReference( aRef );
        m_board.Add( fp );
        return fp;
    }

    /// An SMD pad by its top left corner.
    void pad( FOOTPRINT* aFp, double aX, double aY, double aW, double aH, PCB_LAYER_ID aLayer = F_Cu )
    {
        PAD* p = new PAD( aFp );
        p->SetNumber( wxS( "1" ) );
        p->SetAttribute( PAD_ATTRIB::SMD );
        p->SetLayerSet( LSET( { aLayer } ) );
        p->SetShape( PADSTACK::ALL_LAYERS, PAD_SHAPE::RECTANGLE );
        p->SetSize( PADSTACK::ALL_LAYERS, { mm( aW ), mm( aH ) } );
        p->SetPosition( { mm( aX + aW / 2 ), mm( aY + aH / 2 ) } );
        aFp->Add( p );
    }

    void zone( double aX, double aY, double aW, double aH, PCB_LAYER_ID aLayer, bool aFilled = true )
    {
        ZONE*            z = new ZONE( &m_board );
        SHAPE_LINE_CHAIN box;

        box.Append( mm( aX ), mm( aY ) );
        box.Append( mm( aX + aW ), mm( aY ) );
        box.Append( mm( aX + aW ), mm( aY + aH ) );
        box.Append( mm( aX ), mm( aY + aH ) );
        box.SetClosed( true );
        z->SetLayer( aLayer );
        z->Outline()->AddOutline( box );

        if( aFilled )
            z->SetFilledPolysList( aLayer, SHAPE_POLY_SET( box ) );

        z->SetIsFilled( aFilled );
        z->SetNeedRefill( !aFilled );
        m_board.Add( z );
    }

    void via( double aX, double aY )
    {
        PCB_VIA* v = new PCB_VIA( &m_board );
        v->SetPosition( { mm( aX ), mm( aY ) } );
        v->SetWidth( PADSTACK::ALL_LAYERS, mm( 0.6 ) );
        v->SetDrill( mm( 0.3 ) );
        v->SetLayerPair( F_Cu, B_Cu );
        m_board.Add( v );
    }

    HEAT_SIM_RESULT run( std::vector<HEAT_PART> aParts = { { "U1", 1.0 } }, double aGrid = 0.5 )
    {
        return SimulateHeat( m_board, { 25, std::move( aParts ), aGrid } );
    }

    BOARD m_board;
};

} // namespace


BOOST_FIXTURE_TEST_SUITE( HeatSim, HEAT_FIXTURE )


BOOST_AUTO_TEST_CASE( SpreadHeatOverBareBoard )
{
    outline( 0, 0, 50, 50 );
    FOOTPRINT* u1 = part( wxS( "U1" ) );
    pad( u1, 0, 0, 50, 50, F_Cu );
    pad( u1, 0, 0, 50, 50, B_Cu );

    auto r = run( { { "U1", 1.0, 8 } } );

    BOOST_CHECK_CLOSE( r.parts[0].boardC[0] - 25, 1 / ( 2 * 12 * 0.0025 ), 1 );
    BOOST_CHECK_CLOSE( r.parts[0].boardC[1] - 25, 1 / ( 2 * 8 * 0.0025 ), 1 );
    BOOST_CHECK_CLOSE( r.parts[0].junctionC[1], r.parts[0].boardC[1] + 8, 0.01 );
    BOOST_CHECK_CLOSE( r.outW, 1.0, 0.1 );
}


BOOST_AUTO_TEST_CASE( StripIsAFin )
{
    outline( 0, 0, 100, 10 );
    zone( 0, 0, 100, 10, F_Cu );
    zone( 0, 0, 100, 10, B_Cu );
    FOOTPRINT* u1 = part( wxS( "U1" ) );
    pad( u1, 0, 0, 1, 10, F_Cu );
    pad( u1, 0, 0, 1, 10, B_Cu );

    auto   r = run( { { "U1", 0.5 } } );
    double gap = m_board.GetDesignSettings().GetStackupDescriptor().GetLayerDistance( F_Cu, B_Cu )
                 / pcbIUScale.IU_PER_MM / 1000.0;
    double kt = 2 * ( 390 * 35e-6 + 0.3 * gap / 2 );
    double m = std::sqrt( 2 * 10 / kt );
    double base = 0.5 / ( std::sqrt( 2 * 10 * 0.01 * kt * 0.01 ) * std::tanh( m * 0.1 ) );
    double sum = 0;
    int    n = 0;

    for( const HEAT_CELL& c : r.cells )
    {
        if( c.pos.x < mm( 1 ) )
        {
            sum += c.tempC - 25;
            ++n;
        }
    }

    BOOST_REQUIRE_GT( n, 0 );
    BOOST_CHECK_CLOSE( sum / n, base, 3 );
}


BOOST_AUTO_TEST_CASE( ViasConduct )
{
    outline( 0, 0, 40, 40 );
    zone( 0, 0, 40, 40, B_Cu );
    pad( part( wxS( "U1" ) ), 18, 18, 4, 4 );

    double before = run().parts[0].boardC[1];

    for( int x = 0; x < 3; ++x )
    {
        for( int y = 0; y < 3; ++y )
            via( 19 + x, 19 + y );
    }

    BOOST_CHECK_LT( run().parts[0].boardC[1], before );
}


BOOST_AUTO_TEST_CASE( HeatDoesNotCrossAGap )
{
    outline( 0, 0, 40, 10 );
    outline( 42, 0, 20, 10 );
    zone( 0, 0, 62, 10, F_Cu );
    pad( part( wxS( "U1" ) ), 0, 0, 2, 10 );

    for( const HEAT_CELL& c : run().cells )
    {
        if( c.pos.x > mm( 42 ) )
            BOOST_REQUIRE_SMALL( c.tempC - 25, 0.01 );
    }
}


BOOST_AUTO_TEST_CASE( PadOverTheEdge )
{
    outline( 0, 0, 20, 20 );
    pad( part( wxS( "U1" ) ), -2, 5, 4, 4 );

    BOOST_CHECK_CLOSE( run().outW, 1.0, 0.1 );
}


BOOST_AUTO_TEST_CASE( ExposedPad )
{
    for( int count : { 4, 2 } )
    {
        HEAT_FIXTURE f;
        f.layers( count );
        // The size of the JEDEC board that datasheet figures are measured on; a smaller one runs hotter
        f.outline( 0, 0, 76.2, 114.3 );

        for( PCB_LAYER_ID layer : f.m_board.GetEnabledLayers().CuStack() )
            f.zone( 0, 0, 76.2, 114.3, layer );

        f.pad( f.part( wxS( "U1" ) ), 36.6, 55.65, 3, 3 );

        for( int x = -1; x <= 1; ++x )
        {
            for( int y = -1; y <= 1; ++y )
                f.via( 38.1 + x, 57.15 + y );
        }

        auto   r = f.run( { { "U1", 1.0, 3 } } );
        double rise = ( r.parts[0].junctionC[0] + r.parts[0].junctionC[1] ) / 2 - 25;

        BOOST_TEST_MESSAGE( count << " layers: " << rise << " C/W" );
        BOOST_CHECK_GT( rise, count == 4 ? 15 : 27 );
        BOOST_CHECK_LT( rise, count == 4 ? 35 : 63 );
    }
}


BOOST_AUTO_TEST_CASE( WarmUp )
{
    outline( 0, 0, 30, 30 );
    pad( part( wxS( "U1" ) ), 10, 10, 2, 2 );

    HEAT_SIM_RESULT r = run( { { "U1", 1.0, -1 } } );

    BOOST_REQUIRE( r.warmup.size() > 10 );
    BOOST_CHECK_GT( r.timeConstantS, 0 );

    float hottest = 0, steady = 0;

    for( const HEAT_CELL& c : r.cells )
        steady = std::max( steady, float( c.tempC ) );

    float previous = 25;

    for( const HEAT_FRAME& f : r.warmup )
    {
        BOOST_REQUIRE_EQUAL( f.tempC.size(), r.cells.size() );
        hottest = *std::max_element( f.tempC.begin(), f.tempC.end() );
        BOOST_CHECK_GE( hottest, previous ); // heating, never cooling
        previous = hottest;
    }

    BOOST_CHECK_LT( r.warmup.front().seconds, r.timeConstantS / 10 );
    BOOST_CHECK_LT( *std::max_element( r.warmup.front().tempC.begin(), r.warmup.front().tempC.end() ), steady - 1 );

    // Five time constants on, the rise is within 3 % of the steady rise (25 C ambient)
    BOOST_CHECK_CLOSE( hottest - 25, steady - 25, 3 );
}


BOOST_AUTO_TEST_CASE( Tool )
{
    outline( 0, 0, 20, 20 );
    pad( part( wxS( "U1" ) ), 5, 5, 2, 2 );

    ROUTING_SESSION session;
    TOOL_REGISTRY   tools;
    session.board = &m_board;
    RegisterHeatSimTools( tools, session );

    nlohmann::json out = tools.Find( "simulate_heat" )->run( { { "parts", { { { "ref", "U1" }, { "watts", 1.0 } } } } } );
    nlohmann::json part = out.at( "parts" ).at( 0 );

    BOOST_CHECK_LT( part.at( "board_c" ).at( 0 ).get<double>(), part.at( "board_c" ).at( 1 ).get<double>() );
    BOOST_CHECK( !part.contains( "junction_c" ) );
    BOOST_CHECK( !out.at( "hottest" ).empty() );
    BOOST_CHECK_THROW( tools.Find( "simulate_heat" )->run( { { "parts", 3 } } ), TOOL_ERROR );
}


BOOST_AUTO_TEST_CASE( Errors )
{
    pad( part( wxS( "U1" ) ), 5, 5, 2, 2 );
    BOOST_CHECK_THROW( run(), TOOL_ERROR ); // no outline

    outline( 0, 0, 20, 20 );
    BOOST_CHECK_NO_THROW( run() );

    part( wxS( "U2" ) );
    pad( part( wxS( "U3" ) ), 100, 100, 2, 2 );

    BOOST_CHECK_THROW( run( {} ), TOOL_ERROR );
    BOOST_CHECK_THROW( run( { { "U9", 1.0 } } ), TOOL_ERROR );
    BOOST_CHECK_THROW( run( { { "U1", 0.0 } } ), TOOL_ERROR );
    BOOST_CHECK_THROW( run( { { "U1", 1.0 }, { "U1", 1.0 } } ), TOOL_ERROR );
    BOOST_CHECK_THROW( run( { { "U2", 1.0 } } ), TOOL_ERROR );
    BOOST_CHECK_THROW( run( { { "U3", 1.0 } } ), TOOL_ERROR );
    BOOST_CHECK_THROW( run( { { "U1", 1.0 } }, 0.05 ), TOOL_ERROR );

    zone( 0, 0, 5, 5, F_Cu, false );
    BOOST_CHECK_THROW( run(), TOOL_ERROR );
}


BOOST_AUTO_TEST_CASE( CouplingAddsUp )
{
    outline( 0, 0, 60, 60 );
    zone( 0, 0, 60, 60, B_Cu );
    pad( part( wxS( "U1" ) ), 5, 5, 4, 4 );
    pad( part( wxS( "U2" ) ), 50, 50, 4, 4 );

    const double watts[] = { 2.0, 0.5 };
    auto         r = run( { { "U1", watts[0] }, { "U2", watts[1] } } );

    BOOST_REQUIRE_EQUAL( r.coupling.size(), 2u );

    // A part warms its own pads more than a distant one's, and heat flows the same way both ways
    BOOST_CHECK_GT( r.coupling[0][0], r.coupling[0][1] );
    BOOST_CHECK_GT( r.coupling[1][1], r.coupling[1][0] );
    BOOST_CHECK_CLOSE( r.coupling[0][1], r.coupling[1][0], 0.01 );

    // The middle air figure lies between the cool and warm ends
    for( size_t q = 0; q < 2; ++q )
    {
        double rise = watts[0] * r.coupling[q][0] + watts[1] * r.coupling[q][1];

        BOOST_CHECK_GE( rise, r.parts[q].boardC[0] - 25 - 1e-9 );
        BOOST_CHECK_LE( rise, r.parts[q].boardC[1] - 25 + 1e-9 );
    }
}


BOOST_AUTO_TEST_CASE( HeatLeavesThroughTheTop )
{
    outline( 0, 0, 50, 50 );
    FOOTPRINT* u1 = part( wxS( "U1" ) );
    pad( u1, 0, 0, 50, 50, F_Cu );
    pad( u1, 0, 0, 50, 50, B_Cu );

    auto r = run( { { "U1", 1.0, 8, 20 } } );

    // Junction to air through the top, beside junction to board then both faces of the board (warm end)
    double air = 2 * 8 * 0.0025;
    double viaBoard = 1 / ( 8 + 1 / air );
    double junction = 1 / ( 1 / 20.0 + viaBoard );

    BOOST_CHECK_CLOSE( r.parts[0].junctionC[1] - 25, junction, 1 );
    BOOST_CHECK_CLOSE( r.parts[0].boardC[1] - 25, junction * viaBoard / air, 1 );
    BOOST_CHECK_CLOSE( r.outW, 1.0, 0.1 );

    // The top path is only defined next to the board path
    BOOST_CHECK_THROW( run( { { "U1", 1.0, -1, 20 } } ), TOOL_ERROR );
}


BOOST_AUTO_TEST_CASE( CellSizeFollowsTheBoard )
{
    outline( 0, 0, 20, 20 );
    pad( part( wxS( "U1" ) ), 5, 5, 4, 4 );

    BOOST_CHECK_CLOSE( run( { { "U1", 1.0 } }, 0 ).gridMm, 0.25, 0.01 );
    BOOST_CHECK_CLOSE( run( { { "U1", 1.0 } }, 0.4 ).gridMm, 0.4, 0.01 );
}


BOOST_AUTO_TEST_SUITE_END()
