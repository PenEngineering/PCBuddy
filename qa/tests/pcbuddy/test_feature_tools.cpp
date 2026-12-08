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
#include <pcb_track.h>
#include <zone.h>
#include <connectivity/connectivity_data.h>
#include <ratsnest/ratsnest_data.h>

#include <pcbuddy/agent/tool_registry.h>
#include <pcbuddy/core/proposal.h>
#include <pcbuddy/pcb/clearance_check.h>
#include <pcbuddy/pcb/feature_tools.h>

using json = nlohmann::json;


namespace
{

/// A 10 mm long, 2 mm wide slot starting at the origin
const char* SLOT = R"({"slot":{"from":{"x_mm":0,"y_mm":0},"to":{"x_mm":10,"y_mm":0},"width_mm":2}})";


struct FEATURE_FIXTURE : AKIRA_BOARD
{
    FEATURE_FIXTURE() :
            m_proposal( { [this]( const KIID& aId ) -> EDA_ITEM* { return m_board->ResolveItem( aId, true ); },
                          []( EDA_ITEM* aLive, EDA_ITEM* aImage )
                          {
                              static_cast<BOARD_ITEM*>( aLive )->SwapItemData( static_cast<BOARD_ITEM*>( aImage ) );
                          } } )
    {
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

        RegisterFeatureTools( m_tools, m_session );
    }

    json call( const std::string& aName, const json& aArgs = json::object() )
    {
        const PCBUDDY_TOOL* tool = m_tools.Find( aName );
        BOOST_REQUIRE_MESSAGE( tool, "no tool " << aName );
        return tool->run( aArgs );
    }

    void expectError( const std::string& aName, const json& aArgs )
    {
        BOOST_CHECK_THROW( call( aName, aArgs ), TOOL_ERROR );
    }

    void rejectAll()
    {
        BOARD_COMMIT undo( &m_toolMgr, true, false );
        m_proposal.RejectAll( undo );
        undo.Push( wxS( "Reject" ), SKIP_UNDO );
    }

    size_t drawings() { return m_board->Drawings().size(); }

    size_t tracks() { return m_board->Tracks().size(); }

    /// A net with exactly two pads, copper and no ratsnest.
    bool routedTwoPadNet( std::string& aNet, std::string& aA, std::string& aB )
    {
        for( NETINFO_ITEM* net : m_board->GetNetInfo() )
        {
            if( net->GetNetCode() <= 0 )
                continue;

            std::vector<PAD*> pads;

            for( FOOTPRINT* fp : m_board->Footprints() )
            {
                for( PAD* pad : fp->Pads() )
                {
                    if( pad->GetNetCode() == net->GetNetCode() )
                        pads.push_back( pad );
                }
            }

            RN_NET* rn = m_board->GetConnectivity()->GetRatsnestForNet( net->GetNetCode() );
            bool    hasTrack = false;

            for( PCB_TRACK* t : m_board->Tracks() )
                hasTrack |= t->GetNetCode() == net->GetNetCode() && t->Type() == PCB_TRACE_T;

            if( pads.size() == 2 && hasTrack && rn && rn->GetEdges().empty() )
            {
                aNet = net->GetNetname().ToStdString();
                aA = ( pads[0]->GetParentFootprint()->GetReference() + wxS( "." ) + pads[0]->GetNumber() ).ToStdString();
                aB = ( pads[1]->GetParentFootprint()->GetReference() + wxS( "." ) + pads[1]->GetNumber() ).ToStdString();
                return true;
            }
        }

        return false;
    }

    TOOL_REGISTRY                 m_tools;
    PCB_EDIT_SESSION              m_session;
    PROPOSAL                      m_proposal;
    std::unique_ptr<BOARD_COMMIT> m_commit;
};

} // namespace


BOOST_FIXTURE_TEST_SUITE( FeatureTools, FEATURE_FIXTURE )


BOOST_AUTO_TEST_CASE( MountingHoleAddEditDelete )
{
    size_t before = m_board->Footprints().size();

    json h = call( "add_mounting_hole", { { "x_mm", 10 }, { "y_mm", 20 }, { "drill_mm", 3.2 } } );

    BOOST_CHECK_EQUAL( m_board->Footprints().size(), before + 1 );
    BOOST_CHECK( !h["plated"].get<bool>() );

    FOOTPRINT* fp = static_cast<FOOTPRINT*>( m_board->ResolveItem( KIID( h["id"].get<std::string>() ), true ) );
    BOOST_REQUIRE( fp );
    BOOST_CHECK( fp->Pads().front()->GetAttribute() == PAD_ATTRIB::NPTH );
    BOOST_CHECK_EQUAL( fp->Pads().front()->GetDrillSize().x, pcbIUScale.mmToIU( 3.2 ) );

    json e = call( "edit_mounting_hole",
                   { { "id", h["id"] }, { "x_mm", 12 }, { "y_mm", 22 }, { "drill_mm", 2.0 }, { "pad_diameter_mm", 4.0 } } );

    BOOST_CHECK( e["plated"].get<bool>() );
    BOOST_CHECK_EQUAL( fp->GetPosition(), VECTOR2I( pcbIUScale.mmToIU( 12 ), pcbIUScale.mmToIU( 22 ) ) );
    BOOST_CHECK( fp->Pads().front()->GetAttribute() == PAD_ATTRIB::PTH );
    BOOST_CHECK_EQUAL( fp->Pads().front()->GetSize( F_Cu ).x, pcbIUScale.mmToIU( 4.0 ) );

    call( "delete_mounting_hole", { { "id", h["id"] } } );
    BOOST_CHECK_EQUAL( m_board->Footprints().size(), before );
}


BOOST_AUTO_TEST_CASE( MountingHoleBadArguments )
{
    size_t before = m_board->Footprints().size();

    expectError( "add_mounting_hole", { { "x_mm", 1 }, { "y_mm", 1 }, { "drill_mm", 0 } } );
    expectError( "add_mounting_hole", { { "x_mm", 1 }, { "y_mm", 1 }, { "drill_mm", 3 }, { "pad_diameter_mm", 2 } } );
    BOOST_CHECK_THROW( call( "add_mounting_hole", { { "x_mm", 1 } } ), TOOL_ERROR );
    BOOST_CHECK_EQUAL( m_board->Footprints().size(), before );

    // An ordinary footprint is not a mounting hole
    expectError( "delete_mounting_hole", { { "id", m_board->Footprints().front()->m_Uuid.AsStdString() } } );
    expectError( "edit_mounting_hole", { { "id", "nonsense" }, { "drill_mm", 1 } } );

    json h = call( "add_mounting_hole", { { "x_mm", 10 }, { "y_mm", 20 }, { "drill_mm", 3.2 } } );
    expectError( "edit_mounting_hole", { { "id", h["id"] } } );
    expectError( "edit_mounting_hole", { { "id", h["id"] }, { "x_mm", 1 } } );
    expectError( "edit_mounting_hole", { { "id", h["id"] }, { "pad_diameter_mm", 1 } } );
    BOOST_CHECK_EQUAL( call( "edit_mounting_hole", { { "id", h["id"] }, { "drill_mm", 3.2 } } )["drill_mm"].get<double>(), 3.2 );
}


BOOST_AUTO_TEST_CASE( MountingHoleManualRejectRestores )
{
    m_session.proposal = &m_proposal;
    size_t before = m_board->Footprints().size();

    json h = call( "add_mounting_hole", { { "x_mm", 10 }, { "y_mm", 20 }, { "drill_mm", 3.2 } } );
    BOOST_CHECK_EQUAL( m_board->Footprints().size(), before + 1 );
    rejectAll();
    BOOST_CHECK_EQUAL( m_board->Footprints().size(), before );

    // Edit and delete of a hole that exists before the proposal
    m_session.proposal = nullptr;
    h = call( "add_mounting_hole", { { "x_mm", 10 }, { "y_mm", 20 }, { "drill_mm", 3.2 } } );
    m_proposal.Drop( KIID( h["id"].get<std::string>() ) );
    m_session.proposal = &m_proposal;

    FOOTPRINT* fp = static_cast<FOOTPRINT*>( m_board->ResolveItem( KIID( h["id"].get<std::string>() ), true ) );
    VECTOR2I   at = fp->GetPosition();

    call( "edit_mounting_hole", { { "id", h["id"] }, { "x_mm", 50 }, { "y_mm", 50 }, { "drill_mm", 1.0 } } );
    rejectAll();
    fp = static_cast<FOOTPRINT*>( m_board->ResolveItem( KIID( h["id"].get<std::string>() ), true ) );
    BOOST_CHECK_EQUAL( fp->GetPosition(), at );
    BOOST_CHECK_EQUAL( fp->Pads().front()->GetDrillSize().x, pcbIUScale.mmToIU( 3.2 ) );

    call( "delete_mounting_hole", { { "id", h["id"] } } );
    BOOST_CHECK_EQUAL( m_board->Footprints().size(), before );
    rejectAll();
    BOOST_CHECK_EQUAL( m_board->Footprints().size(), before + 1 );
}


BOOST_AUTO_TEST_CASE( CutoutPolygonAndSlot )
{
    size_t before = drawings();

    json p = call( "add_cutout", json::parse( R"({"polygon":[{"x_mm":0,"y_mm":0},{"x_mm":5,"y_mm":0},{"x_mm":5,"y_mm":3}]})" ) );

    BOOST_CHECK_EQUAL( p["ids"].size(), 1u );
    BOOST_CHECK_EQUAL( drawings(), before + 1 );

    json s = call( "add_cutout", json::parse( SLOT ) );

    BOOST_CHECK_EQUAL( s["ids"].size(), 4u );
    BOOST_CHECK_EQUAL( drawings(), before + 5 );

    // The slot's bounding box is the stadium: length + width by width
    BOX2I box;

    for( const json& id : s["ids"] )
    {
        BOARD_ITEM* item = m_board->ResolveItem( KIID( id.get<std::string>() ), true );
        BOOST_REQUIRE( item );
        BOOST_CHECK( item->GetLayer() == Edge_Cuts );
        box.Merge( item->GetBoundingBox() );
    }

    BOOST_CHECK_CLOSE( pcbIUScale.IUTomm( box.GetWidth() ), 12.05, 2 );
    BOOST_CHECK_CLOSE( pcbIUScale.IUTomm( box.GetHeight() ), 2.05, 3 );
}


BOOST_AUTO_TEST_CASE( CutoutBadArguments )
{
    size_t before = drawings();

    expectError( "add_cutout", json::object() );
    expectError( "add_cutout", json::parse( R"({"polygon":[{"x_mm":0,"y_mm":0},{"x_mm":5,"y_mm":0}]})" ) );

    // A bow tie crosses itself
    expectError( "add_cutout",
                 json::parse( R"({"polygon":[{"x_mm":0,"y_mm":0},{"x_mm":4,"y_mm":4},{"x_mm":4,"y_mm":0},{"x_mm":0,"y_mm":4}]})" ) );
    expectError( "add_cutout", json::parse( R"({"slot":{"from":{"x_mm":1,"y_mm":1},"to":{"x_mm":1,"y_mm":1},"width_mm":2}})" ) );
    expectError( "add_cutout", json::parse( R"({"slot":{"from":{"x_mm":1,"y_mm":1},"to":{"x_mm":5,"y_mm":1},"width_mm":0}})" ) );
    BOOST_CHECK_EQUAL( drawings(), before );
}


BOOST_AUTO_TEST_CASE( CutoutManualRejectRestores )
{
    m_session.proposal = &m_proposal;
    size_t before = drawings();

    call( "add_cutout", json::parse( SLOT ) );
    BOOST_CHECK_EQUAL( drawings(), before + 4 );
    rejectAll();
    BOOST_CHECK_EQUAL( drawings(), before );
}


namespace
{

json rectArea( const BOARD& aBoard )
{
    // The area around J2, where copper is dense
    FOOTPRINT* j2 = aBoard.FindFootprintByReference( wxS( "J2" ) );
    BOX2I      box = j2->GetBoundingBox();

    return { { "x_mm", pcbIUScale.IUTomm( box.GetX() ) - 3 },
             { "y_mm", pcbIUScale.IUTomm( box.GetY() ) - 3 },
             { "width_mm", pcbIUScale.IUTomm( box.GetWidth() ) + 6 },
             { "height_mm", pcbIUScale.IUTomm( box.GetHeight() ) + 6 } };
}

} // namespace


BOOST_AUTO_TEST_CASE( ViaStitchPlacesAndSkips )
{
    size_t before = tracks();
    json   r = call( "via_stitch", { { "net", "GND" }, { "rect", rectArea( *m_board ) }, { "pitch_mm", 1.5 }, { "size_mm", 0.6 }, { "drill_mm", 0.3 } } );

    BOOST_CHECK_GT( r["placed"].get<int>(), 0 );
    BOOST_CHECK_GT( r["skipped"].get<int>(), 0 );
    BOOST_CHECK_EQUAL( tracks(), before + r["placed"].get<size_t>() );
    BOOST_CHECK_EQUAL( r["ids"].size(), r["placed"].get<size_t>() );

    for( const json& id : r["ids"] )
    {
        auto* via = static_cast<PCB_VIA*>( m_board->ResolveItem( KIID( id.get<std::string>() ), true ) );
        BOOST_REQUIRE( via );
        BOOST_CHECK( via->Type() == PCB_VIA_T );
        BOOST_CHECK_EQUAL( via->GetNetname(), wxS( "GND" ) );
    }

    // Placed vias are clean against the rest of the board
    std::vector<BOARD_ITEM*> placed;

    for( const json& id : r["ids"] )
        placed.push_back( m_board->ResolveItem( KIID( id.get<std::string>() ), true ) );

    std::vector<UNCHECKED> unchecked;
    BOOST_CHECK_EQUAL( CheckItems( *m_board, placed, unchecked ).size(), 0u );
}


BOOST_AUTO_TEST_CASE( ViaStitchKeepsHolesApartAndOutOfFootprintKeepouts )
{
    // a footprint with a via keepout covering the stitched area, then without it
    FOOTPRINT* fp = m_board->FindFootprintByReference( wxS( "J2" ) );
    BOOST_REQUIRE( fp );
    json args = { { "net", "GND" }, { "rect", rectArea( *m_board ) }, { "pitch_mm", 0.5 }, { "size_mm", 0.5 },
                  { "drill_mm", 0.3 } }; // before the zone grows J2's bounding box
    ZONE* keepout = new ZONE( fp );
    BOX2I box = fp->GetBoundingBox();
    box.Inflate( pcbIUScale.mmToIU( 4 ) );

    keepout->SetIsRuleArea( true );
    keepout->SetDoNotAllowVias( true );
    keepout->SetLayerSet( LSET( { F_Cu } ) );
    keepout->Outline()->NewOutline();

    // a footprint zone's outline is stored relative to its footprint
    for( VECTOR2I corner : { box.GetOrigin(), VECTOR2I( box.GetRight(), box.GetTop() ), box.GetEnd(),
                             VECTOR2I( box.GetLeft(), box.GetBottom() ) } )
        keepout->Outline()->Append( fp->GetTransform().InverseApply( corner ) );

    fp->Add( keepout );

    BOOST_CHECK_EQUAL( call( "via_stitch", args )["placed"].get<int>(), 0 );

    fp->Remove( keepout );
    delete keepout;

    json r = call( "via_stitch", args );
    BOOST_REQUIRE_GT( r["placed"].get<int>(), 1 );

    std::vector<BOARD_ITEM*> placed;

    for( const json& id : r["ids"] )
        placed.push_back( m_board->ResolveItem( KIID( id.get<std::string>() ), true ) );

    std::vector<UNCHECKED> unchecked;
    BOOST_CHECK_EQUAL( CheckItems( *m_board, placed, unchecked ).size(), 0u );
}


BOOST_AUTO_TEST_CASE( ViaFenceLinesTracks )
{
    std::string net, a, b;
    BOOST_REQUIRE( routedTwoPadNet( net, a, b ) );

    size_t before = tracks();
    json   r = call( "via_fence", { { "net", net }, { "pitch_mm", 1.0 }, { "size_mm", 0.6 }, { "drill_mm", 0.3 } } );

    BOOST_CHECK_GT( r["placed"].get<int>(), 0 );
    BOOST_CHECK_EQUAL( tracks(), before + r["placed"].get<size_t>() );

    std::vector<BOARD_ITEM*> placed;

    for( const json& id : r["ids"] )
    {
        auto* via = static_cast<PCB_VIA*>( m_board->ResolveItem( KIID( id.get<std::string>() ), true ) );
        BOOST_REQUIRE( via );
        BOOST_CHECK_EQUAL( via->GetNetname(), wxS( "GND" ) );
        placed.push_back( via );
    }

    std::vector<UNCHECKED> unchecked;
    BOOST_CHECK_EQUAL( CheckItems( *m_board, placed, unchecked ).size(), 0u );

    // lambda/20 in FR4 at 868 MHz
    rejectAll();
    json f = call( "via_fence", { { "net", net }, { "frequency_mhz", 868 } } );
    BOOST_CHECK_CLOSE( f["pitch_mm"].get<double>(), 299792.458 / 868 / std::sqrt( 2.65 ) / 20, 0.1 );

    expectError( "via_fence", { { "net", net } } );
    expectError( "via_fence", { { "net", net }, { "pitch_mm", 1 }, { "frequency_mhz", 868 } } );
    expectError( "via_fence", { { "net", "NOPE" }, { "pitch_mm", 1 } } );
    expectError( "via_fence", { { "net", net }, { "pitch_mm", 0.1 } } );
}


BOOST_AUTO_TEST_CASE( PrintedAntennaTypes )
{
    m_session.proposal = &m_proposal;

    auto antenna = [&]( const json& aArgs ) -> FOOTPRINT*
    {
        json r = call( "add_printed_antenna", aArgs );
        return m_board->FindFootprintByReference( wxString::FromUTF8( r["ref"].get<std::string>() ) );
    };

    // 868 MHz meandered inverted-F: 20 % more than a 0.8 velocity-factor quarter wave of wire
    json mifa = call( "add_printed_antenna", { { "type", "meander_ifa" }, { "frequency_mhz", 868 }, { "x_mm", 0 },
                                               { "y_mm", 0 }, { "feed_net", "GND" } } );
    BOOST_CHECK_CLOSE( mifa["wire_length_mm"].get<double>(), 299792.458 / 868 / 4 * 0.8 * 1.2, 1.0 );
    BOOST_CHECK_EQUAL( mifa["pads"].size(), 2u );
    BOOST_CHECK_EQUAL( mifa["pads"][1]["net"], "GND" );

    wxString   mifaRef = wxString::FromUTF8( mifa["ref"].get<std::string>() );
    FOOTPRINT* fp = m_board->FindFootprintByReference( mifaRef );
    BOOST_REQUIRE( fp );
    BOOST_CHECK( fp->IsBoardOnly() );
    BOOST_CHECK_EQUAL( fp->GetNetTiePadGroups().size(), 1u );
    BOOST_CHECK( fp->Zones().front()->GetIsRuleArea() );

    // Tracks also stay off the ground side of the radiator (vias and the pour may go there), except at the feed
    PAD*     feedPad = fp->FindPadByNumber( wxS( "1" ) );
    BOOST_REQUIRE( feedPad );
    VECTOR2I feed = feedPad->GetPosition();
    bool     strip = false, feedBlocked = false;

    for( ZONE* z : fp->Zones() )
    {
        BOOST_CHECK( z->GetIsRuleArea() );

        if( !z->GetDoNotAllowTracks() )
            continue;

        strip |= !z->GetDoNotAllowVias() && z->Outline()->Contains( feed + VECTOR2I( pcbIUScale.mmToIU( 5 ), pcbIUScale.mmToIU( 1 ) ) );
        feedBlocked |= z->Outline()->Contains( feed + VECTOR2I( 0, pcbIUScale.mmToIU( 1 ) ) );
    }

    BOOST_CHECK_MESSAGE( strip, "no track keep-out on the ground side of the radiator" );
    BOOST_CHECK_MESSAGE( !feedBlocked, "the feed cannot be reached" );
    BOOST_CHECK_LT( mifa["extent_mm"]["from_ground"].get<double>(), 10.01 );

    // 2.4 GHz inverted-F, straight: a quarter wave
    json ifa = call( "add_printed_antenna", { { "type", "ifa" }, { "frequency_mhz", 2450 }, { "x_mm", 20 }, { "y_mm", 0 } } );
    BOOST_CHECK_CLOSE( ifa["wire_length_mm"].get<double>(), 299792.458 / 2450 / 4 * 0.8, 1.0 );
    BOOST_CHECK_NE( ifa["ref"], mifa["ref"] );

    // Rotation turns the footprint, mirror flips the run
    FOOTPRINT* rot = antenna( { { "type", "monopole" }, { "frequency_mhz", 2450 }, { "x_mm", 40 }, { "y_mm", 0 },
                                { "rotation_deg", 90 }, { "mirror", true } } );
    BOOST_REQUIRE( rot );
    BOOST_CHECK_CLOSE( rot->GetOrientation().AsDegrees(), 90.0, 0.01 );

    FOOTPRINT* dip = antenna( { { "type", "dipole" }, { "frequency_mhz", 2450 }, { "x_mm", 60 }, { "y_mm", 0 } } );
    BOOST_REQUIRE( dip );
    BOOST_CHECK_EQUAL( dip->Pads().size(), 2u );
    BOOST_CHECK( dip->GetNetTiePadGroups().empty() );

    // Patch at 2.45 GHz on 1.6 mm FR4: W = c / 2f * sqrt(2 / (er + 1))
    json patch = call( "add_printed_antenna", { { "type", "patch" }, { "frequency_mhz", 2450 }, { "x_mm", 80 }, { "y_mm", 0 } } );
    BOOST_CHECK_CLOSE( patch["patch_mm"]["width"].get<double>(), 37.58, 0.5 );
    BOOST_CHECK_GT( patch["patch_mm"]["inset"].get<double>(), 0 );
    BOOST_CHECK_LT( patch["patch_mm"]["length"].get<double>(), 30.6 );

    expectError( "add_printed_antenna", { { "type", "yagi" }, { "frequency_mhz", 868 }, { "x_mm", 0 }, { "y_mm", 0 } } );
    expectError( "add_printed_antenna", { { "type", "ifa" }, { "frequency_mhz", 0 }, { "x_mm", 0 }, { "y_mm", 0 } } );
    expectError( "add_printed_antenna", { { "type", "meander_ifa" }, { "frequency_mhz", 868 }, { "x_mm", 0 }, { "y_mm", 0 },
                                          { "max_length_mm", 5 } } );
    expectError( "add_printed_antenna", { { "type", "ifa" }, { "frequency_mhz", 868 }, { "x_mm", 0 }, { "y_mm", 0 },
                                          { "feed_net", "NOPE" } } );

    // Manual reject removes them all
    rejectAll();
    BOOST_CHECK( !m_board->FindFootprintByReference( mifaRef ) );
}


BOOST_AUTO_TEST_CASE( ViaStitchPolygonMatchesRect )
{
    json rect = rectArea( *m_board );
    double x = rect["x_mm"], y = rect["y_mm"], w = rect["width_mm"], h = rect["height_mm"];
    json poly = { { { "x_mm", x }, { "y_mm", y } }, { { "x_mm", x + w }, { "y_mm", y } },
                  { { "x_mm", x + w }, { "y_mm", y + h } }, { { "x_mm", x }, { "y_mm", y + h } } };

    json a = call( "via_stitch", { { "net", "GND" }, { "polygon", poly }, { "pitch_mm", 2.0 } } );
    BOOST_CHECK_GT( a["placed"].get<int>() + a["skipped"].get<int>(), 0 );
}


BOOST_AUTO_TEST_CASE( ViaStitchBadArguments )
{
    size_t before = tracks();
    json   rect = rectArea( *m_board );

    expectError( "via_stitch", { { "net", "NOPE" }, { "rect", rect }, { "pitch_mm", 2 } } );
    expectError( "via_stitch", { { "net", "GND" }, { "pitch_mm", 2 } } );
    expectError( "via_stitch", { { "net", "GND" }, { "rect", rect }, { "pitch_mm", 0 } } );
    expectError( "via_stitch", { { "net", "GND" }, { "rect", rect }, { "pitch_mm", 0.1 } } );
    expectError( "via_stitch", { { "net", "GND" }, { "rect", rect }, { "pitch_mm", 2 }, { "size_mm", 0.3 }, { "drill_mm", 0.4 } } );
    expectError( "via_stitch", { { "net", "GND" }, { "rect", rect }, { "pitch_mm", 2 }, { "from_layer", "Nope.Cu" } } );
    expectError( "via_stitch", { { "net", "GND" }, { "rect", { { "x_mm", 0 }, { "y_mm", 0 }, { "width_mm", 1000 }, { "height_mm", 1000 } } }, { "pitch_mm", 1 } } );
    BOOST_CHECK_EQUAL( tracks(), before );
}


BOOST_AUTO_TEST_CASE( ViaStitchManualRejectRestores )
{
    m_session.proposal = &m_proposal;
    size_t before = tracks();

    json r = call( "via_stitch", { { "net", "GND" }, { "rect", rectArea( *m_board ) }, { "pitch_mm", 1.5 }, { "size_mm", 0.6 }, { "drill_mm", 0.3 } } );
    BOOST_REQUIRE_GT( r["placed"].get<int>(), 0 );
    rejectAll();
    BOOST_CHECK_EQUAL( tracks(), before );
}


BOOST_AUTO_TEST_CASE( NetLengthMatchesTracks )
{
    std::string net, a, b;
    BOOST_REQUIRE( routedTwoPadNet( net, a, b ) );

    double sum = 0;
    int    vias = 0;

    for( PCB_TRACK* t : m_board->Tracks() )
    {
        if( t->GetNetname().ToStdString() != net )
            continue;

        if( t->Type() == PCB_VIA_T )
            ++vias;
        else
            sum += pcbIUScale.IUTomm( static_cast<int>( t->GetLength() ) );
    }

    json r = call( "net_length", { { "net", net } } );

    BOOST_CHECK_GT( r["length_mm"].get<double>(), 0 );
    BOOST_CHECK_CLOSE( r["length_mm"].get<double>(), sum, 0.01 );
    BOOST_CHECK_EQUAL( r["vias"].get<int>(), vias );
    BOOST_CHECK( !r["has_unrouted"].get<bool>() );

    // Between the only two pads of a routed net the path is at most the whole net
    json p = call( "net_length", { { "pad_a", a }, { "pad_b", b } } );

    BOOST_CHECK( p["connected"].get<bool>() );
    BOOST_CHECK_LE( p["length_mm"].get<double>(), r["length_mm"].get<double>() + 0.01 );
    BOOST_CHECK_GT( p["length_mm"].get<double>(), 0 );
}


BOOST_AUTO_TEST_CASE( NetLengthUnroutedNetFlagsAndDisconnects )
{
    std::string net, a, b;
    BOOST_REQUIRE( routedTwoPadNet( net, a, b ) );

    // With its copper gone the same two pads are no longer joined
    call( "net_length", { { "net", net } } );

    std::vector<PCB_TRACK*> doomed;

    for( PCB_TRACK* t : m_board->Tracks() )
    {
        if( t->GetNetname().ToStdString() == net )
            doomed.push_back( t );
    }

    BOARD_COMMIT c( &m_toolMgr, true, false );

    for( PCB_TRACK* t : doomed )
        c.Remove( t );

    c.Push( wxS( "strip" ), SKIP_UNDO );
    m_board->BuildConnectivity();

    json p = call( "net_length", { { "pad_a", a }, { "pad_b", b } } );
    BOOST_CHECK( !p["connected"].get<bool>() );
    BOOST_CHECK( !p.contains( "length_mm" ) );
    BOOST_CHECK( call( "net_length", { { "net", net } } )["has_unrouted"].get<bool>() );
}


BOOST_AUTO_TEST_CASE( NetLengthBadArguments )
{
    std::string net, a, b;
    BOOST_REQUIRE( routedTwoPadNet( net, a, b ) );

    expectError( "net_length", json::object() );
    expectError( "net_length", { { "net", "NOPE" } } );
    expectError( "net_length", { { "pad_a", a } } );
    expectError( "net_length", { { "pad_a", a }, { "pad_b", a } } );
    expectError( "net_length", { { "pad_a", "ZZ99.1" }, { "pad_b", b } } );
    expectError( "net_length", { { "net", net }, { "pad_a", a }, { "pad_b", b } } );
}


BOOST_AUTO_TEST_CASE( DiffPairSkew )
{
    std::string net, a, b;
    BOOST_REQUIRE( routedTwoPadNet( net, a, b ) );

    // Pair a net with itself: zero skew; with a second net, skew is the difference
    json same = call( "diff_pair_skew", { { "net_a", net }, { "net_b", net } } );
    BOOST_CHECK_SMALL( same["skew_mm"].get<double>(), 1e-9 );
    BOOST_CHECK_CLOSE( same["ps_per_mm"].get<double>(), 6.7, 1e-6 );

    std::string other;

    for( PCB_TRACK* t : m_board->Tracks() )
    {
        if( t->Type() == PCB_TRACE_T && t->GetNetCode() > 0 && t->GetNetname().ToStdString() != net )
        {
            other = t->GetNetname().ToStdString();
            break;
        }
    }

    BOOST_REQUIRE( !other.empty() );

    json r = call( "diff_pair_skew", { { "net_a", net }, { "net_b", other }, { "ps_per_mm", 5.0 } } );
    double la = r["net_a"]["length_mm"], lb = r["net_b"]["length_mm"];

    BOOST_CHECK_CLOSE( r["skew_mm"].get<double>(), la - lb, 1e-6 );
    BOOST_CHECK_CLOSE( r["skew_ps"].get<double>(), ( la - lb ) * 5.0, 1e-6 );

    expectError( "diff_pair_skew", { { "net_a", net }, { "net_b", "NOPE" } } );
    expectError( "diff_pair_skew", { { "net_a", net }, { "net_b", other }, { "ps_per_mm", 0 } } );
}


BOOST_AUTO_TEST_SUITE_END()
