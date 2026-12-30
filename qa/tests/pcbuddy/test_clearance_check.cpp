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

#include <pcb_track.h>
#include <zone.h>

#include <drc/drc_engine.h>
#include <footprint.h>
#include <pad.h>
#include <pcbuddy/pcb/clearance_check.h>

#include <algorithm>
#include <map>
#include <random>


namespace
{

int drcCodeOf( const wxString& aKind )
{
    static const std::map<wxString, int> codes = {
        { wxS( "clearance" ), DRCE_CLEARANCE },
        { wxS( "short" ), DRCE_SHORTING_ITEMS },
        { wxS( "crossing" ), DRCE_TRACKS_CROSSING },
        { wxS( "hole_clearance" ), DRCE_HOLE_CLEARANCE },
        { wxS( "min_width" ), DRCE_TRACK_WIDTH },
        { wxS( "annular" ), DRCE_ANNULAR_WIDTH },
        { wxS( "hole_to_hole" ), DRCE_DRILLED_HOLES_TOO_CLOSE },
        { wxS( "edge" ), DRCE_EDGE_CLEARANCE },
    };

    return codes.at( aKind );
}

} // namespace


BOOST_FIXTURE_TEST_SUITE( ClearanceCheck, AKIRA_BOARD )


/// The milled oval of a slot keeps its shape: a via beside its long side is far enough away
BOOST_AUTO_TEST_CASE( AViaBesideASlotKeepsOffItsRealShape )
{
    BOARD     board;
    const int MM = pcbIUScale.mmToIU( 1 );

    board.GetDesignSettings().m_HoleToHoleMin = pcbIUScale.mmToIU( 0.25 );

    FOOTPRINT* fp = new FOOTPRINT( &board );
    PAD*       slot = new PAD( fp );
    slot->SetAttribute( PAD_ATTRIB::NPTH );
    slot->SetLayerSet( PAD::UnplatedHoleMask() );
    slot->SetDrillShape( PAD_DRILL_SHAPE::OBLONG );
    slot->SetDrillSize( { 12 * MM, 2 * MM } );
    fp->Add( slot );
    board.Add( fp );

    const std::shared_ptr<SHAPE_SEGMENT> hole = slot->GetEffectiveHoleShape( UNDEFINED_LAYER, HOLE_TO_HOLE_CONSTRAINT );

    BOOST_CHECK_EQUAL( hole->GetWidth(), 2 * MM );
    BOOST_CHECK_EQUAL( hole->GetSeg().Length(), 10 * MM );
}


/// A hole goes through the whole board, also where its pad is on the front only
BOOST_AUTO_TEST_CASE( AHoleIsInTheWayOnTheLayersItsPadIsNotOn )
{
    BOARD     board;
    const int MM = pcbIUScale.mmToIU( 1 );

    FOOTPRINT* fp = new FOOTPRINT( &board );
    PAD*       slot = new PAD( fp );
    slot->SetAttribute( PAD_ATTRIB::NPTH );
    slot->SetLayerSet( { F_Cu, F_Mask } );
    slot->SetSize( PADSTACK::ALL_LAYERS, { MM, MM } );
    slot->SetDrillShape( PAD_DRILL_SHAPE::OBLONG );
    slot->SetDrillSize( { 12 * MM, 2 * MM } );
    fp->Add( slot );
    board.Add( fp );

    NETINFO_ITEM* sig = new NETINFO_ITEM( &board, wxS( "SIG" ) );
    board.Add( sig );

    auto track = [&]( int aX )
    {
        PCB_TRACK* made = new PCB_TRACK( &board );
        made->SetLayer( B_Cu );
        made->SetNet( sig );
        made->SetWidth( MM / 5 );
        made->SetStart( { aX, -3 * MM } );
        made->SetEnd( { aX, 3 * MM } );
        board.Add( made );
        return made;
    };

    PCB_TRACK* across = track( 4 * MM );
    PCB_TRACK* beside = track( 7 * MM );

    auto drc = std::make_shared<DRC_ENGINE>( &board, &board.GetDesignSettings() );
    drc->InitEngine( wxFileName() );
    board.GetDesignSettings().m_DRCEngine = drc;

    auto holeHits = [&]( PCB_TRACK* aTrack )
    {
        std::vector<UNCHECKED> unchecked;
        return std::ranges::count( CheckItems( board, { aTrack }, unchecked ), wxString( wxS( "hole_clearance" ) ), &DRC_HIT::kind );
    };

    BOOST_CHECK_EQUAL( holeHits( across ), 1 );
    BOOST_CHECK_EQUAL( holeHits( beside ), 0 );
}


/// A pour of another net in the way must not hide the keepout of a footprint behind it
BOOST_AUTO_TEST_CASE( AFootprintKeepoutUnderAPourIsSeen )
{
    BOARD     board;
    const int MM = pcbIUScale.mmToIU( 1 );

    auto square = [&]( BOARD_ITEM_CONTAINER* aParent )
    {
        ZONE* zone = new ZONE( aParent );
        zone->SetLayer( F_Cu );

        for( const VECTOR2I& corner : { VECTOR2I( 0, 0 ), VECTOR2I( 10, 0 ), VECTOR2I( 10, 10 ), VECTOR2I( 0, 10 ) } )
            zone->AppendCorner( corner * MM, -1 );

        aParent->Add( zone );
        return zone;
    };

    auto net = [&]( const wxString& aName )
    {
        NETINFO_ITEM* made = new NETINFO_ITEM( &board, aName );
        board.Add( made );
        return made;
    };

    square( &board )->SetNet( net( wxS( "GND" ) ) );

    FOOTPRINT* fp = new FOOTPRINT( &board );
    board.Add( fp );
    ZONE* keepout = square( fp );
    keepout->SetIsRuleArea( true );
    keepout->SetDoNotAllowTracks( true );

    PCB_TRACK* track = new PCB_TRACK( &board );
    track->SetLayer( F_Cu );
    track->SetNet( net( wxS( "SIG" ) ) );
    track->SetWidth( MM / 5 );
    track->SetStart( { 2 * MM, 5 * MM } );
    track->SetEnd( { 8 * MM, 5 * MM } );
    board.Add( track );

    auto drc = std::make_shared<DRC_ENGINE>( &board, &board.GetDesignSettings() );
    drc->InitEngine( wxFileName() );
    board.GetDesignSettings().m_DRCEngine = drc;

    std::vector<UNCHECKED> unchecked;
    const auto             hits = CheckItems( board, { track }, unchecked );

    BOOST_CHECK_EQUAL( std::ranges::count( hits, wxString( wxS( "keepout" ) ), &DRC_HIT::kind ), 1 );
}


/// The measurement must find exactly what a full DRC run finds for the items it was given.
BOOST_AUTO_TEST_CASE( AgreesWithFullDrc )
{
    BOARD_DESIGN_SETTINGS& bds = m_board->GetDesignSettings();
    std::mt19937           rng( 42 );
    auto                   mm = []( double v ) { return pcbIUScale.mmToIU( v ); };

    std::vector<PCB_TRACK*> segments;
    std::vector<PCB_VIA*>   vias;

    for( PCB_TRACK* t : m_board->Tracks() )
    {
        if( t->Type() == PCB_TRACE_T )
            segments.push_back( t );
        else if( t->Type() == PCB_VIA_T )
            vias.push_back( static_cast<PCB_VIA*>( t ) );
    }

    std::shuffle( segments.begin(), segments.end(), rng );
    std::shuffle( vias.begin(), vias.end(), rng );
    BOOST_REQUIRE_GE( segments.size(), 200u );
    BOOST_REQUIRE_GE( vias.size(), 20u );

    std::vector<BOARD_ITEM*> perturbed;
    std::set<KIID>           perturbedIds;
    std::uniform_real_distribution<double> shift( -0.3, 0.3 );

    for( int i = 0; i < 200; ++i )
    {
        PCB_TRACK* t = segments[i];
        VECTOR2I   dir = t->GetEnd() - t->GetStart();
        VECTOR2I   normal = VECTOR2I( -dir.y, dir.x ).Resize( mm( shift( rng ) ) );

        t->SetStart( t->GetStart() + normal );
        t->SetEnd( t->GetEnd() + normal );

        if( i < 20 )
            t->SetWidth( std::max( 1, bds.m_TrackMinWidth / 2 ) );

        perturbed.push_back( t );
    }

    BOX2I edges = m_board->ComputeBoundingBox( true );

    for( int i = 0; i < 20; ++i )
    {
        PCB_VIA* v = static_cast<PCB_VIA*>( vias[i]->Clone() );
        v->ResetUuid();

        if( i < 5 )
            v->SetPosition( VECTOR2I( edges.GetLeft() + mm( 0.1 ), vias[i]->GetPosition().y ) );
        else
            v->SetPosition( vias[i]->GetPosition() + VECTOR2I( mm( 0.25 ), 0 ) );

        if( i % 2 == 0 )
            v->SetDrill( v->GetWidth( F_Cu ) - mm( 0.1 ) );

        m_board->Add( v );
        perturbed.push_back( v );
    }

    for( BOARD_ITEM* i : perturbed )
        perturbedIds.insert( i->m_Uuid );

    const std::set<int> codes = { DRCE_CLEARANCE, DRCE_SHORTING_ITEMS, DRCE_TRACKS_CROSSING,
                                  DRCE_HOLE_CLEARANCE, DRCE_TRACK_WIDTH, DRCE_ANNULAR_WIDTH,
                                  DRCE_DRILLED_HOLES_TOO_CLOSE, DRCE_EDGE_CLEARANCE };

    std::set<std::tuple<int, KIID, KIID>> drc;

    for( const auto& v : DrcViolations( codes ) )
    {
        if( perturbedIds.count( std::get<1>( v ) ) || perturbedIds.count( std::get<2>( v ) ) )
            drc.insert( v );
    }

    std::vector<UNCHECKED> unchecked;
    std::set<std::tuple<int, KIID, KIID>> mine;
    std::map<std::tuple<int, KIID, KIID>, DRC_HIT> detail;

    for( const DRC_HIT& hit : CheckItems( *m_board, perturbed, unchecked ) )
    {
        KIID a = hit.items.front();
        KIID b = hit.items.size() > 1 ? hit.items.back() : niluuid;
        auto key = std::make_tuple( drcCodeOf( hit.kind ), std::min( a, b ), std::max( a, b ) );
        mine.insert( key );
        detail[key] = hit;
    }

    std::set<KIID> uncheckedIds;

    for( const UNCHECKED& u : unchecked )
        uncheckedIds.insert( u.items.begin(), u.items.end() );

    // DRC entries against a zone fill are excused only for items the check said it skipped
    auto excused = [&]( const std::tuple<int, KIID, KIID>& aV )
    {
        for( const KIID& id : { std::get<1>( aV ), std::get<2>( aV ) } )
        {
            BOARD_ITEM* item = m_board->ResolveItem( id, true );

            if( item && item->Type() == PCB_ZONE_T )
            {
                const KIID& other = id == std::get<1>( aV ) ? std::get<2>( aV ) : std::get<1>( aV );
                return uncheckedIds.count( other ) > 0;
            }
        }

        return false;
    };

    std::map<int, int> perCode;

    for( const auto& v : drc )
        perCode[std::get<0>( v )]++;

    for( const auto& [code, n] : perCode )
        BOOST_TEST_MESSAGE( "DRC code " << code << ": " << n );

    BOOST_CHECK_GE( drc.size(), 20u );

    for( int code : { DRCE_CLEARANCE, DRCE_TRACK_WIDTH, DRCE_ANNULAR_WIDTH, DRCE_DRILLED_HOLES_TOO_CLOSE,
                      DRCE_EDGE_CLEARANCE } )
    {
        BOOST_CHECK_MESSAGE( perCode[code] > 0, "no DRC violation of code " << code << " to compare" );
    }

    int missing = 0;
    int extra = 0;

    for( const auto& v : drc )
    {
        if( !mine.count( v ) && !excused( v ) )
        {
            missing++;
            BOOST_TEST_MESSAGE( "MISSING code " << std::get<0>( v ) << " " << std::get<1>( v ).AsString()
                                                << " " << std::get<2>( v ).AsString() );
            for( const KIID& id : { std::get<1>( v ), std::get<2>( v ) } )
            {
                BOARD_ITEM* it = m_board->ResolveItem( id, true );
                BOOST_TEST_MESSAGE( "   type " << ( it ? it->GetClass().ToStdString() : "?" )
                                                << ( perturbedIds.count( id ) ? " perturbed" : "" ) );

                if( it && it->IsConnected() )
                    BOOST_TEST_MESSAGE( "   net " << static_cast<BOARD_CONNECTED_ITEM*>( it )->GetNetname() );
            }
        }
    }

    for( const auto& v : mine )
    {
        if( !drc.count( v ) )
        {
            extra++;
            BOOST_TEST_MESSAGE( "EXTRA code " << std::get<0>( v ) << " " << std::get<1>( v ).AsString()
                                              << " " << std::get<2>( v ).AsString() );
            const DRC_HIT& h = detail[v];
            for( const KIID& id : h.items )
            {
                BOARD_ITEM* it = m_board->ResolveItem( id, true );
                BOOST_TEST_MESSAGE( "   item type " << ( it ? it->Type() : -1 ) << " actual " << h.actual
                                                      << " required " << h.required );
            }
        }
    }

    BOOST_CHECK_EQUAL( missing, 0 );
    BOOST_CHECK_EQUAL( extra, 0 );
}


/// A track through a "no tracks" rule area is a keepout hit; one beside it is not.
BOOST_AUTO_TEST_CASE( KeepoutOutlineChecked )
{
    auto mm = []( double v ) { return pcbIUScale.mmToIU( v ); };

    ZONE* area = new ZONE( m_board.get() );
    area->SetIsRuleArea( true );
    area->SetDoNotAllowTracks( true );
    area->SetLayerSet( LSET( { F_Cu } ) );
    area->AppendCorner( VECTOR2I( mm( 340 ), mm( 300 ) ), -1 );
    area->AppendCorner( VECTOR2I( mm( 345 ), mm( 300 ) ), -1 );
    area->AppendCorner( VECTOR2I( mm( 345 ), mm( 305 ) ), -1 );
    area->AppendCorner( VECTOR2I( mm( 340 ), mm( 305 ) ), -1 );
    m_board->Add( area );

    auto track = [&]( double aY )
    {
        PCB_TRACK* t = new PCB_TRACK( m_board.get() );
        t->SetStart( VECTOR2I( mm( 338 ), mm( aY ) ) );
        t->SetEnd( VECTOR2I( mm( 347 ), mm( aY ) ) );
        t->SetLayer( F_Cu );
        t->SetWidth( mm( 0.25 ) );
        m_board->Add( t );
        return t;
    };

    PCB_TRACK* through = track( 302.5 );
    PCB_TRACK* beside = track( 310 );

    auto keepoutHits = [&]( PCB_TRACK* aTrack )
    {
        std::vector<UNCHECKED> unchecked;
        size_t                 n = 0;

        for( const DRC_HIT& h : CheckItems( *m_board, { aTrack }, unchecked ) )
            n += h.kind == wxS( "keepout" ) ? 1 : 0;

        return n;
    };

    BOOST_CHECK_EQUAL( keepoutHits( through ), 1u );
    BOOST_CHECK_EQUAL( keepoutHits( beside ), 0u );
}


BOOST_AUTO_TEST_SUITE_END()
