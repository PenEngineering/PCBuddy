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
 * The topological mesh checked on the board named by PCBUDDY_MESH_BOARD (a hand-routed one, so its
 * own tracks must fit the mesh).  Without the variable the cases do nothing.
 */

#include <boost/test/data/test_case.hpp>
#include <qa_utils/wx_utils/unit_test_utils.h>
#include <pcbnew_utils/board_file_utils.h>

#include <board.h>
#include <board_design_settings.h>
#include <footprint.h>
#include <geometry/seg.h>
#include <geometry/shape_poly_set.h>
#include <pad.h>
#include <pcb_track.h>
#include <pcb_shape.h>
#include <zone.h>
#include <pcbuddy/pcb/topo/plan.h>
#include <pcbuddy/pcb/topo/topo_mesh.h>
#include <project/net_settings.h>

#include <iostream>
#include <set>


static std::unique_ptr<BOARD> labBoard()
{
    const char* path = std::getenv( "PCBUDDY_MESH_BOARD" );
    return path ? KI_TEST::ReadBoardFromFileOrStream( path ) : nullptr;
}


BOOST_AUTO_TEST_SUITE( TopoMesh )


BOOST_AUTO_TEST_CASE( MeshCoversBoard )
{
    std::unique_ptr<BOARD> board = labBoard();

    if( !board )
        return;

    TOPO_MESH mesh( *board );

    for( FOOTPRINT* fp : board->Footprints() )
    {
        for( PAD* pad : fp->Pads() )
            BOOST_CHECK_MESSAGE( mesh.Locate( pad->GetPosition() ) >= 0, "pad outside mesh at " << pad->GetPosition() );
    }
}


BOOST_AUTO_TEST_CASE( PasteOpeningsAndPadsInsidePadsWallNothingIn )
{
    BOARD      board;
    FOOTPRINT* fp = new FOOTPRINT( &board );
    board.Add( fp );

    const int MM = pcbIUScale.mmToIU( 1 );

    auto pad = [&]( double aX, double aY, double aSize, const LSET& aLayers )
    {
        PAD* p = new PAD( fp );
        p->SetAttribute( PAD_ATTRIB::SMD );
        p->SetLayerSet( aLayers );
        p->SetSize( PADSTACK::ALL_LAYERS, VECTOR2I( int( aSize * MM ), int( aSize * MM ) ) );
        p->SetPosition( VECTOR2I( int( aX * MM ), int( aY * MM ) ) );
        fp->Add( p );
    };

    pad( 0, 0, 4, LSET( { F_Cu } ) );
    pad( 1, 0, 0.5, LSET( { F_Cu } ) );      // inside the big one
    pad( 0, 0.03, 0.4, LSET( { F_Paste } ) );
    pad( 6, 0, 1, LSET( { F_Cu } ) );

    for( int x : { -8, 8 } )
    {
        pad( x, -8, 1, LSET( { F_Cu } ) );
        pad( x, 8, 1, LSET( { F_Cu } ) );
    }

    TOPO_MESH mesh( board );
    int       checked = 0;

    for( const TOPO_NODE& n : mesh.Nodes() )
        BOOST_CHECK( n.pos != VECTOR2I( 0, int( 0.03 * MM ) ) );

    for( int e = 0; e < int( mesh.Edges().size() ); ++e )
    {
        std::set<VECTOR2I> ends = { mesh.Nodes()[mesh.Edges()[e].a].pos, mesh.Nodes()[mesh.Edges()[e].b].pos };

        if( ends == std::set<VECTOR2I>{ VECTOR2I( MM, 0 ), VECTOR2I( 6 * MM, 0 ) } )
        {
            checked++;
            BOOST_CHECK( !mesh.Blocked( e, 0 ) );
            BOOST_CHECK_EQUAL( mesh.Gap( e, 0 ), int( 3.5 * MM ) ); // from the big pad's side at 2 to 5.5
        }
    }

    BOOST_CHECK_EQUAL( checked, 1 );

    // Mapped in part, the mesh has what lies there and nothing of the rest
    const TOPO_MESH part( board, {}, TOPO_MESH::SAMPLE, BOX2I( VECTOR2I( -3 * MM, -6 * MM ), VECTOR2I( 12 * MM, 12 * MM ) ) );
    auto            has = [&]( int aX, int aY ) { return std::ranges::any_of( part.Nodes(), [&]( const TOPO_NODE& n ) { return n.layers.any() && n.pos == VECTOR2I( aX * MM, aY * MM ); } ); };

    BOOST_CHECK( has( 0, 0 ) && has( 6, 0 ) );
    BOOST_CHECK( !has( -8, -8 ) && !has( 8, 8 ) );
    BOOST_CHECK( !part.Edges().empty() );
}


BOOST_AUTO_TEST_CASE( CopperDrawingsWallOthersOutAndJoinTheirOwnPins )
{
    enum { OWN = 1, OTHER };

    BOARD      board;
    FOOTPRINT* fp = new FOOTPRINT( &board );
    board.Add( fp );
    board.Add( new NETINFO_ITEM( &board, wxS( "OWN" ), OWN ) );
    board.Add( new NETINFO_ITEM( &board, wxS( "OTHER" ), OTHER ) );

    const int MM = pcbIUScale.mmToIU( 1 );
    auto      at = [&]( int aX, int aY ) { return VECTOR2I( aX * MM, aY * MM ); };

    for( const auto& [x, y, net] : { std::tuple{ 0, 0, OWN }, { 6, 0, OWN }, { 3, -8, OTHER }, { 3, 8, OTHER } } )
    {
        PAD* p = new PAD( fp );
        p->SetAttribute( PAD_ATTRIB::SMD );
        p->SetLayerSet( LSET( { F_Cu } ) );
        p->SetSize( PADSTACK::ALL_LAYERS, VECTOR2I( MM / 2, MM / 2 ) );
        p->SetPosition( at( x, y ) );
        p->SetNetCode( net );
        fp->Add( p );
    }

    PCB_SHAPE* pour = new PCB_SHAPE( &board, SHAPE_T::POLY );
    pour->SetPolyPoints( { at( -1, -1 ), at( 6, -1 ) - VECTOR2I( MM / 8, 0 ), at( 6, 1 ) - VECTOR2I( MM / 8, 0 ), at( -1, 1 ) } ); // the second pin only touches it
    pour->SetFilled( true );
    pour->SetWidth( 0 );
    pour->SetLayer( F_Cu );
    pour->SetNetCode( OWN );
    board.Add( pour );

    TOPO_MESH mesh( board );
    const int back = mesh.LayerCount() - 1;
    int       inside = 0;

    for( int e = 0; e < int( mesh.Edges().size() ); ++e )
    {
        const VECTOR2I mid = ( mesh.Nodes()[mesh.Edges()[e].a].pos + mesh.Nodes()[mesh.Edges()[e].b].pos ) / 2;

        if( !BOX2I( at( -1, -1 ), VECTOR2I( 7 * MM - MM / 8, 2 * MM ) ).Contains( mid ) )
            continue;

        ++inside;
        BOOST_CHECK( mesh.Blocked( e, 0, { OTHER } ) );
        BOOST_CHECK( !mesh.Blocked( e, 0, { OWN } ) );
        BOOST_CHECK( !mesh.Blocked( e, back, { OTHER } ) );
    }

    BOOST_CHECK_GT( inside, 0 );

    for( const BUNDLE& bus : FindBuses( board ) )
        BOOST_CHECK_EQUAL( std::ranges::count( bus.nets, int( OWN ) ), 0 );
}


BOOST_AUTO_TEST_CASE( CustomPadIsWhereItsCopperIs )
{
    enum { RING = 1, OTHER };

    BOARD      board;
    FOOTPRINT* fp = new FOOTPRINT( &board );
    board.Add( fp );
    board.Add( new NETINFO_ITEM( &board, wxS( "RING" ), RING ) );
    board.Add( new NETINFO_ITEM( &board, wxS( "OTHER" ), OTHER ) );

    const int MM = pcbIUScale.mmToIU( 1 );

    auto pad = [&]( const VECTOR2I& aPos, int aNet )
    {
        PAD* p = new PAD( fp );
        p->SetAttribute( PAD_ATTRIB::SMD );
        p->SetLayerSet( LSET( { F_Cu } ) );
        p->SetSize( PADSTACK::ALL_LAYERS, VECTOR2I( MM / 4, MM / 4 ) );
        p->SetPosition( aPos );
        p->SetNetCode( aNet );
        fp->Add( p );
        return p;
    };

    // Its pin at the origin, its copper 1 to 3 mm above
    PAD* custom = pad( { 0, 0 }, RING );
    custom->SetShape( PADSTACK::ALL_LAYERS, PAD_SHAPE::CUSTOM );
    custom->AddPrimitivePoly( PADSTACK::ALL_LAYERS, { { -MM, -3 * MM }, { MM, -3 * MM }, { MM, -MM }, { -MM, -MM } }, 0, true );

    for( int x : { -4, 4 } )
    {
        for( int y : { -5, 5 } )
            pad( { x * MM, y * MM }, OTHER );
    }

    TOPO_MESH mesh( board );
    int       copper = 0, below = 0;

    for( int e = 0; e < int( mesh.Edges().size() ); ++e )
    {
        const VECTOR2I mid = ( mesh.Nodes()[mesh.Edges()[e].a].pos + mesh.Nodes()[mesh.Edges()[e].b].pos ) / 2;

        if( std::abs( mid.x ) < MM && mid.y > -3 * MM && mid.y < -MM )
        {
            ++copper;
            BOOST_CHECK( mesh.Blocked( e, 0, { OTHER } ) );
        }
        else if( mid.y > MM )
        {
            ++below;
            BOOST_CHECK( !mesh.Blocked( e, 0, { OTHER } ) );
        }
    }

    BOOST_CHECK_GT( copper, 0 );
    BOOST_CHECK_GT( below, 0 );
}


BOOST_AUTO_TEST_CASE( LongWallsAreFollowedFromEndToEnd )
{
    BOARD     board;
    const int MM = pcbIUScale.mmToIU( 1 );

    const std::vector<VECTOR2I> edge = { { 0, 0 }, { 100 * MM, 0 }, { 100 * MM, 80 * MM }, { 0, 80 * MM } };
    const std::vector<VECTOR2I> closed = { { 40 * MM, 20 * MM }, { 90 * MM, 20 * MM }, { 90 * MM, 50 * MM }, { 40 * MM, 50 * MM } };

    for( size_t i = 0; i < edge.size(); ++i )
    {
        PCB_SHAPE* line = new PCB_SHAPE( &board, SHAPE_T::SEGMENT );
        line->SetLayer( Edge_Cuts );
        line->SetStart( edge[i] );
        line->SetEnd( edge[( i + 1 ) % edge.size()] );
        board.Add( line );
    }

    ZONE* area = new ZONE( &board );
    area->SetIsRuleArea( true );
    area->SetDoNotAllowTracks( true );
    area->SetLayerSet( LSET::AllCuMask() );
    area->AddPolygon( SHAPE_LINE_CHAIN( closed, true ) );
    board.Add( area );

    const int SAMPLE = MM / 4;
    TOPO_MESH mesh( board, {}, SAMPLE );

    for( const std::vector<VECTOR2I>& walls : { edge, closed } )
    {
        for( size_t i = 0; i < walls.size(); ++i )
        {
            const SEG        wall( walls[i], walls[( i + 1 ) % walls.size()] );
            std::vector<int> along;

            // On the wall's line there are its own points only, at most a sample apart
            for( const TOPO_NODE& n : mesh.Nodes() )
            {
                if( !n.open && wall.LineDistance( n.pos ) <= 1 )
                    along.push_back( KiROUND( VECTOR2D( n.pos - wall.A ).Dot( wall.B - wall.A ) / wall.Length() ) );
            }

            std::ranges::sort( along );

            BOOST_REQUIRE( !along.empty() );
            BOOST_CHECK_EQUAL( along.front(), 0 );
            BOOST_CHECK_EQUAL( along.back(), wall.Length() );

            for( size_t k = 1; k < along.size(); ++k )
                BOOST_CHECK_LE( along[k] - along[k - 1], SAMPLE );
        }
    }
}


BOOST_AUTO_TEST_CASE( ClearanceOfTheNetclassCountsWhereTheBoardAsksLess )
{
    BOARD                  board;
    BOARD_DESIGN_SETTINGS& settings = board.GetDesignSettings();

    const int NETCLASS = pcbIUScale.mmToIU( 0.2 );
    const int MINIMUM = pcbIUScale.mmToIU( 0.3 );

    settings.m_NetSettings->GetDefaultNetclass()->SetClearance( NETCLASS );

    settings.m_MinClearance = 0;
    BOOST_CHECK_EQUAL( TrackClearance( board ), NETCLASS );

    settings.m_MinClearance = MINIMUM;
    BOOST_CHECK_EQUAL( TrackClearance( board ), MINIMUM );
}


BOOST_AUTO_TEST_CASE( NoViaFindsAPlaceOnAPadOfItsOwnNet )
{
    // Two pads of one net side by side, a via does not fit between them; one beside the pair has the room
    const int    NET = 1, VIA = pcbIUScale.mmToIU( 0.5 ), CLEARANCE = pcbIUScale.mmToIU( 0.15 );
    const double SIDE = 1.0, NEAR = 1.2, FAR = 6.0; // mm

    BOARD board;
    board.SetCopperLayerCount( 2 );

    auto at = []( double aX, double aY ) { return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) ); };

    FOOTPRINT* fp = new FOOTPRINT( &board );
    board.Add( fp );
    NETINFO_ITEM* net = new NETINFO_ITEM( &board, wxS( "N1" ), NET );
    board.Add( net );

    for( double x : { 0.0, NEAR, FAR } )
    {
        PAD* pad = new PAD( fp );
        pad->SetAttribute( PAD_ATTRIB::SMD );
        pad->SetLayerSet( LSET( { F_Cu } ) );
        pad->SetSize( PADSTACK::ALL_LAYERS, at( SIDE, SIDE ) );
        pad->SetNet( net );
        pad->SetPosition( at( x, 0 ) );
        fp->Add( pad );
    }

    const TOPO_MESH                          mesh( board );
    const std::vector<std::vector<VIA_SPOT>> spots = mesh.ViaSpots( VIA, CLEARANCE );

    auto takes = [&]( double aFrom, double aTo )
    {
        for( size_t e = 0; e < mesh.Edges().size(); ++e )
        {
            const VECTOR2I a = mesh.Nodes()[mesh.Edges()[e].a].pos, b = mesh.Nodes()[mesh.Edges()[e].b].pos;

            if( std::minmax( a.x, b.x ) == std::minmax( at( aFrom, 0 ).x, at( aTo, 0 ).x ) && a.y == 0 && b.y == 0 )
                return std::ranges::any_of( spots[e], []( const VIA_SPOT& s ) { return s.net == 0 || s.net == NET; } );
        }

        BOOST_FAIL( "no edge between the pads" );
        return false;
    };

    BOOST_CHECK( !takes( 0, NEAR ) );
    BOOST_CHECK( takes( NEAR, FAR ) );
}


BOOST_DATA_TEST_CASE( TheEdgeAndHolesAskTheirOwnRoom, boost::unit_test::data::make( { 0, 300000 } ), lineWidth )
{
    // The board wants more room at its edge and at holes than tracks keep from each other
    BOARD                  board;
    BOARD_DESIGN_SETTINGS& settings = board.GetDesignSettings();
    const int              MM = pcbIUScale.mmToIU( 1 );
    const int              CLEARANCE = pcbIUScale.mmToIU( 0.15 );
    const int              RULE = pcbIUScale.mmToIU( 0.25 );
    const int              EDGE = RULE + lineWidth / 2; // from the side of the line that draws it
    const int              HOLE = pcbIUScale.mmToIU( 0.2 );
    const int              TOLERANCE = 10; // nm

    settings.m_NetSettings->GetDefaultNetclass()->SetClearance( CLEARANCE );
    settings.m_CopperEdgeClearance = RULE;
    settings.m_HoleClearance = HOLE;

    PCB_SHAPE* outline = new PCB_SHAPE( &board, SHAPE_T::RECTANGLE );
    outline->SetLayer( Edge_Cuts );
    outline->SetWidth( lineWidth );
    outline->SetStart( { 0, 0 } );
    outline->SetEnd( { 10 * MM, 10 * MM } );
    board.Add( outline );

    FOOTPRINT* fp = new FOOTPRINT( &board );
    PAD*       hole = new PAD( fp );
    hole->SetAttribute( PAD_ATTRIB::NPTH );
    hole->SetLayerSet( PAD::UnplatedHoleMask() );
    hole->SetSize( PADSTACK::ALL_LAYERS, { MM, MM } );
    hole->SetDrillSize( { MM, MM } );
    hole->SetPosition( { 5 * MM, 5 * MM } );
    fp->Add( hole );
    board.Add( fp );

    const TOPO_MESH mesh( board );
    int             samples = 0;

    for( const TOPO_NODE& n : mesh.Nodes() )
    {
        if( n.pos == hole->GetPosition() )
            BOOST_CHECK_LE( std::abs( n.half.x - ( MM / 2 + HOLE - CLEARANCE ) ), TOLERANCE );

        if( n.pos.x == 0 )
        {
            BOOST_CHECK_EQUAL( n.half.x, EDGE - CLEARANCE );
            ++samples;
        }
    }

    BOOST_CHECK_GT( samples, 0 );

    // An edge of the mesh from the outline has that much less room
    for( size_t e = 0; e < mesh.Edges().size(); ++e )
    {
        const TOPO_NODE& a = mesh.Nodes()[mesh.Edges()[e].a];
        const TOPO_NODE& b = mesh.Nodes()[mesh.Edges()[e].b];

        if( a.pos.x == 0 && b.open && a.pos.y == b.pos.y )
            BOOST_CHECK_EQUAL( mesh.Gap( int( e ), 0, { 1, 0 } ), b.pos.x - ( EDGE - CLEARANCE ) );
    }
}


// A hole goes through the whole board, whatever layers its pad names
BOOST_AUTO_TEST_CASE( AHoleIsInTheWayOnEveryLayer )
{
    BOARD      board;
    const int  MM = pcbIUScale.mmToIU( 1 );
    PCB_SHAPE* outline = new PCB_SHAPE( &board, SHAPE_T::RECTANGLE );
    outline->SetLayer( Edge_Cuts );
    outline->SetStart( { 0, 0 } );
    outline->SetEnd( { 10 * MM, 10 * MM } );
    board.Add( outline );

    FOOTPRINT* fp = new FOOTPRINT( &board );
    PAD*       hole = new PAD( fp );
    hole->SetAttribute( PAD_ATTRIB::NPTH );
    hole->SetLayerSet( LSET( { F_Cu } ) );
    hole->SetSize( PADSTACK::ALL_LAYERS, { MM, MM } );
    hole->SetDrillSize( { MM, MM } );
    hole->SetPosition( { 5 * MM, 5 * MM } );
    fp->Add( hole );
    board.Add( fp );

    const TOPO_MESH mesh( board );
    const auto      node = std::ranges::find( mesh.Nodes(), hole->GetPosition(), &TOPO_NODE::pos );

    BOOST_REQUIRE( node != mesh.Nodes().end() );
    BOOST_CHECK( node->layers.Contains( B_Cu ) );
}


// A long pad beside an edge of the mesh pokes over it: there is still room between its tip and the end
// of the edge
BOOST_AUTO_TEST_CASE( APadFacingAnEdgeLeavesTheRoomBesideIt )
{
    BOARD board;
    auto  at = []( double aX, double aY ) { return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) ); };

    PCB_SHAPE* outline = new PCB_SHAPE( &board, SHAPE_T::RECTANGLE );
    outline->SetLayer( Edge_Cuts );
    outline->SetStart( at( -20, -20 ) );
    outline->SetEnd( at( 30, 30 ) );
    board.Add( outline );

    FOOTPRINT* fp = new FOOTPRINT( &board );
    board.Add( fp );

    auto pad = [&]( const VECTOR2I& aAt, const VECTOR2I& aSize )
    {
        PAD* p = new PAD( fp );
        p->SetNumber( wxString::Format( wxS( "%d" ), int( fp->Pads().size() ) + 1 ) );
        p->SetAttribute( PAD_ATTRIB::SMD );
        p->SetLayerSet( LSET( { F_Cu } ) );
        p->SetShape( PADSTACK::ALL_LAYERS, PAD_SHAPE::RECTANGLE );
        p->SetSize( PADSTACK::ALL_LAYERS, aSize );
        p->SetPosition( aAt );
        fp->Add( p );
    };

    const VECTOR2I top = at( 5, 2 ), bottom = at( 5, 8 );

    pad( top, at( 0.5, 0.5 ) );
    pad( bottom, at( 0.5, 0.5 ) );
    pad( at( 8.5, 5 ), at( 8, 0.5 ) ); // its tip is at x = 4.5

    const TOPO_MESH mesh( board );
    bool            seen = false;

    for( int e = 0; e < int( mesh.Edges().size() ); ++e )
    {
        const VECTOR2I a = mesh.Nodes()[mesh.Edges()[e].a].pos, b = mesh.Nodes()[mesh.Edges()[e].b].pos;

        if( ( a == top && b == bottom ) || ( a == bottom && b == top ) )
        {
            BOOST_CHECK( !mesh.Blocked( e, 0 ) );
            seen = true;
        }
    }

    BOOST_CHECK( seen );
}


// A via in the middle of a pad on the back: on the front only the via is in the way, not the size of the pad
BOOST_AUTO_TEST_CASE( AViaInAPadTakesOnlyItsOwnRoomOnOtherLayers )
{
    BOARD board;
    auto  at = []( double aX, double aY ) { return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) ); };

    PCB_SHAPE* outline = new PCB_SHAPE( &board, SHAPE_T::RECTANGLE );
    outline->SetLayer( Edge_Cuts );
    outline->SetStart( at( -20, -20 ) );
    outline->SetEnd( at( 30, 30 ) );
    board.Add( outline );

    FOOTPRINT* fp = new FOOTPRINT( &board );
    board.Add( fp );

    auto pad = [&]( const VECTOR2I& aAt, const VECTOR2I& aSize, const LSET& aLayers )
    {
        PAD* p = new PAD( fp );
        p->SetNumber( wxString::Format( wxS( "%d" ), int( fp->Pads().size() ) + 1 ) );
        p->SetAttribute( PAD_ATTRIB::SMD );
        p->SetLayerSet( aLayers );
        p->SetShape( PADSTACK::ALL_LAYERS, PAD_SHAPE::RECTANGLE );
        p->SetSize( PADSTACK::ALL_LAYERS, aSize );
        p->SetPosition( aAt );
        fp->Add( p );
    };

    const VECTOR2I middle = at( 5, 5 ), beside = at( 8, 5 );

    pad( middle, at( 3, 1 ), LSET( { B_Cu } ) );
    pad( beside, at( 0.5, 0.5 ), LSET( { F_Cu, B_Cu } ) );

    PCB_VIA* via = new PCB_VIA( &board );
    via->SetPosition( middle );
    via->SetWidth( PADSTACK::ALL_LAYERS, pcbIUScale.mmToIU( 0.5 ) );
    via->SetDrill( pcbIUScale.mmToIU( 0.3 ) );
    board.Add( via );

    const TOPO_MESH mesh( board );
    bool            seen = false;

    for( int e = 0; e < int( mesh.Edges().size() ); ++e )
    {
        const VECTOR2I a = mesh.Nodes()[mesh.Edges()[e].a].pos, b = mesh.Nodes()[mesh.Edges()[e].b].pos;

        if( ( a == middle && b == beside ) || ( a == beside && b == middle ) )
        {
            BOOST_CHECK_EQUAL( mesh.Gap( e, 0 ), pcbIUScale.mmToIU( 3 - 0.25 - 0.25 ) );
            BOOST_CHECK_EQUAL( mesh.Gap( e, mesh.LayerCount() - 1 ), pcbIUScale.mmToIU( 3 - 1.5 - 0.25 ) );
            seen = true;
        }
    }

    BOOST_CHECK( seen );
}


// A track that ends in a pad beside its middle closes the way between the two pads it joins
BOOST_AUTO_TEST_CASE( ATrackEndingBesideAPadsMiddleClosesTheWayToIt )
{
    BOARD board;
    auto  at = []( double aX, double aY ) { return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) ); };

    PCB_SHAPE* outline = new PCB_SHAPE( &board, SHAPE_T::RECTANGLE );
    outline->SetLayer( Edge_Cuts );
    outline->SetStart( at( -20, -20 ) );
    outline->SetEnd( at( 30, 30 ) );
    board.Add( outline );

    NETINFO_ITEM* ground = new NETINFO_ITEM( &board, wxS( "GND" ) );
    board.Add( ground );

    FOOTPRINT* fp = new FOOTPRINT( &board );
    board.Add( fp );

    const VECTOR2I top = at( 5, 5 ), bottom = at( 4.85, 6.5 ), knee = at( 5, 6.35 );

    for( const VECTOR2I& pos : { top, bottom } )
    {
        PAD* p = new PAD( fp );
        p->SetNumber( wxString::Format( wxS( "%d" ), int( fp->Pads().size() ) + 1 ) );
        p->SetAttribute( PAD_ATTRIB::SMD );
        p->SetLayerSet( LSET( { F_Cu } ) );
        p->SetShape( PADSTACK::ALL_LAYERS, PAD_SHAPE::RECTANGLE );
        p->SetSize( PADSTACK::ALL_LAYERS, at( 0.4, 0.8 ) );
        p->SetPosition( pos );
        fp->Add( p );
        p->SetNet( ground );
    }

    for( const auto& [from, to] : { std::pair( top, knee ), std::pair( knee, bottom ) } )
    {
        PCB_TRACK* track = new PCB_TRACK( &board );
        track->SetStart( from );
        track->SetEnd( to );
        track->SetWidth( pcbIUScale.mmToIU( 0.2 ) );
        track->SetLayer( F_Cu );
        track->SetNet( ground );
        board.Add( track );
    }

    const TOPO_MESH mesh( board );
    bool            seen = false;

    for( int e = 0; e < int( mesh.Edges().size() ); ++e )
    {
        const VECTOR2I a = mesh.Nodes()[mesh.Edges()[e].a].pos, b = mesh.Nodes()[mesh.Edges()[e].b].pos;

        if( ( a == top && b == bottom ) || ( a == bottom && b == top ) )
        {
            BOOST_CHECK( mesh.Blocked( e, 0 ) );
            BOOST_CHECK( !mesh.Blocked( e, mesh.LayerCount() - 1 ) );
            seen = true;
        }
    }

    BOOST_CHECK( seen );
}



// The other end of a short track beside the one a gap ends at: the gap is narrower by it, not shut
BOOST_AUTO_TEST_CASE( ABodyBesideItsOwnNetsEndNarrowsTheGap )
{
    BOARD board;
    auto  at = []( double aX, double aY ) { return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) ); };

    PCB_SHAPE* outline = new PCB_SHAPE( &board, SHAPE_T::RECTANGLE );
    outline->SetLayer( Edge_Cuts );
    outline->SetStart( at( -20, -20 ) );
    outline->SetEnd( at( 30, 30 ) );
    board.Add( outline );

    NETINFO_ITEM* one = new NETINFO_ITEM( &board, wxS( "ONE" ) );
    NETINFO_ITEM* other = new NETINFO_ITEM( &board, wxS( "OTHER" ) );
    board.Add( one );
    board.Add( other );

    // The track runs from its far end back over the way to the via; a pin between the two faces the gap
    const VECTOR2I far = at( 6.58, 5 ), nearer = at( 6.25, 5 ), hole = at( 5.03, 6.14 );

    PCB_TRACK* track = new PCB_TRACK( &board );
    track->SetStart( far );
    track->SetEnd( nearer );
    track->SetWidth( pcbIUScale.mmToIU( 0.3 ) );
    track->SetLayer( F_Cu );
    track->SetNet( one );
    board.Add( track );

    PCB_VIA* via = new PCB_VIA( &board );
    via->SetPosition( hole );
    via->SetWidth( PADSTACK::ALL_LAYERS, pcbIUScale.mmToIU( 0.5 ) );
    via->SetDrill( pcbIUScale.mmToIU( 0.3 ) );
    via->SetNet( other );
    board.Add( via );

    FOOTPRINT* fp = new FOOTPRINT( &board );
    board.Add( fp );

    // The others only keep the mesh free of points of its own there
    for( const auto& [pos, size] : { std::pair( at( 5.5, 5.39 ), at( 0.3, 0.3 ) ), std::pair( at( 6.5, 8.5 ), at( 4, 0.3 ) ),
                                     std::pair( at( 8.5, 6.5 ), at( 0.3, 0.3 ) ) } )
    {
        PAD* pin = new PAD( fp );
        pin->SetAttribute( PAD_ATTRIB::SMD );
        pin->SetLayerSet( LSET( { F_Cu } ) );
        pin->SetShape( PADSTACK::ALL_LAYERS, PAD_SHAPE::RECTANGLE );
        pin->SetSize( PADSTACK::ALL_LAYERS, size );
        pin->SetPosition( pos );
        fp->Add( pin );
    }

    const TOPO_MESH mesh( board );
    bool            seen = false;

    for( int e = 0; e < int( mesh.Edges().size() ); ++e )
    {
        const VECTOR2I a = mesh.Nodes()[mesh.Edges()[e].a].pos, b = mesh.Nodes()[mesh.Edges()[e].b].pos;

        if( ( a == far && b == hole ) || ( a == hole && b == far ) )
        {
            BOOST_CHECK( !mesh.Blocked( e, 0 ) );
            BOOST_CHECK( !mesh.Blocked( e, 0, { 0 } ) );
            BOOST_CHECK_GT( mesh.Gap( e, 0 ), pcbIUScale.mmToIU( 0.5 ) );
            BOOST_CHECK_LT( mesh.Gap( e, 0 ), pcbIUScale.mmToIU( 1.3 ) ); // 1.5 to the far end
            seen = true;
        }
    }

    BOOST_CHECK( seen );
}



BOOST_AUTO_TEST_CASE( DuplicatePadsDedupe )
{
    std::unique_ptr<BOARD> board = labBoard();

    if( !board )
        return;

    TOPO_MESH                     mesh( *board );
    std::set<std::pair<int, int>> seen;

    for( const TOPO_NODE& n : mesh.Nodes() )
        BOOST_CHECK( seen.insert( { n.pos.x, n.pos.y } ).second );
}


BOOST_AUTO_TEST_CASE( OutlineIsConstrained )
{
    std::unique_ptr<BOARD> board = labBoard();

    if( !board )
        return;

    TOPO_MESH      mesh( *board );
    SHAPE_POLY_SET outline;
    BOOST_REQUIRE( board->GetBoardPolygonOutlines( outline, true ) );

    int crossing = 0;

    for( int o = 0; o < outline.OutlineCount(); ++o )
    {
        for( int c = 0; c < outline.HoleCount( o ) + 1; ++c )
        {
            const SHAPE_LINE_CHAIN& chain = c == 0 ? outline.Outline( o ) : outline.Hole( o, c - 1 );

            for( int i = 0; i < chain.PointCount(); ++i )
            {
                SEG wall( chain.CPoint( i ), chain.CPoint( ( i + 1 ) % chain.PointCount() ) );

                for( const TOPO_EDGE& e : mesh.Edges() )
                {
                    SEG edge( mesh.Nodes()[e.a].pos, mesh.Nodes()[e.b].pos );

                    // An edge lying along the wall between two samples is on the outline, not across it
                    // Samples sit on the wall to the nearest nm, so an edge that starts on it is not across it
                    if( !wall.ApproxCollinear( edge, 2000 ) && wall.Distance( edge.A ) > 1000
                        && wall.Distance( edge.B ) > 1000 )
                        crossing += wall.Intersect( edge, true, false ).has_value();
                }
            }
        }
    }

    BOOST_CHECK_EQUAL( crossing, 0 );
}


BOOST_AUTO_TEST_CASE( HumanTracksFit )
{
    std::unique_ptr<BOARD> board = labBoard();

    if( !board )
        return;

    TOPO_MESH mesh( *board );
    auto      crossings = mesh.Crossings();

    std::cout << "MESH nodes " << mesh.Nodes().size() << " edges " << mesh.Edges().size() << " triangles "
              << mesh.Triangles().size() << " crossings " << crossings.size() << " overflows "
              << mesh.Overflows( crossings ) << std::endl;

    BOOST_CHECK_EQUAL( mesh.Overflows( crossings ), 0 );
}


BOOST_AUTO_TEST_SUITE_END()
