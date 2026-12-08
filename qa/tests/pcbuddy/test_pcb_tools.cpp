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

#include <footprint.h>
#include <pcb_track.h>

#include <pcbuddy/agent/tool_registry.h>
#include <pcbuddy/core/proposal.h>
#include <pcbuddy/pcb/board_tools.h>
#include <pcbuddy/pcb/pcb_tools.h>

using json = nlohmann::json;


namespace
{

struct PCB_TOOLS_FIXTURE : AKIRA_BOARD
{
    PCB_TOOLS_FIXTURE() :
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

        RegisterPcbTools( m_tools, m_session );
        RegisterBoardTools( m_tools, m_session );
    }

    json call( const std::string& aName, const json& aArgs = json::object() )
    {
        const PCBUDDY_TOOL* tool = m_tools.Find( aName );
        BOOST_REQUIRE_MESSAGE( tool, "no tool " << aName );
        return tool->run( aArgs );
    }

    TOOL_REGISTRY                  m_tools;
    PCB_EDIT_SESSION               m_session;
    PROPOSAL                       m_proposal;
    std::unique_ptr<BOARD_COMMIT>  m_commit;
};

} // namespace


BOOST_FIXTURE_TEST_SUITE( PcbTools, PCB_TOOLS_FIXTURE )


BOOST_AUTO_TEST_CASE( GetBoardSummary )
{
    json s = call( "get_board_summary" );

    BOOST_CHECK_EQUAL( s["footprints"].get<int>(), 274 );
    BOOST_CHECK_EQUAL( s["copper_layers"].get<int>(), 4 );
}


BOOST_AUTO_TEST_CASE( ListAndGetFootprint )
{
    json one = call( "list_footprints", { { "filter", "J2" } } );
    BOOST_REQUIRE( !one["footprints"].empty() );

    json j2 = call( "get_footprint", { { "ref", "J2" } } );
    BOOST_CHECK_EQUAL( j2["ref"], "J2" );
    BOOST_CHECK( !j2["pads"].empty() );
}


BOOST_AUTO_TEST_CASE( ListAndGetNet )
{
    json nets = call( "list_nets", { { "filter", "GND" } } );
    BOOST_REQUIRE( !nets["nets"].empty() );

    std::string name = nets["nets"][0]["name"];
    json        net = call( "get_net", { { "name", name } } );
    BOOST_CHECK_EQUAL( net["name"], name );
    BOOST_CHECK( net.contains( "pads" ) );
    BOOST_CHECK( net.contains( "length_mm" ) );
}


BOOST_AUTO_TEST_CASE( MoveFootprintReportsOutcome )
{
    FOOTPRINT* j2 = m_board->FindFootprintByReference( wxS( "J2" ) );
    BOOST_REQUIRE( j2 );
    VECTOR2I at = j2->GetPosition();

    json r = call( "move_footprint",
                   { { "ref", "J2" },
                     { "x_mm", pcbIUScale.IUTomm( at.x ) },
                     { "y_mm", pcbIUScale.IUTomm( at.y ) + 0.5 },
                     { "allow_overlap", true } } );

    BOOST_CHECK( r["outcome"] == "dragged" || r["outcome"] == "fallback_unrouted" );
    BOOST_CHECK( r.contains( "removed_tracks" ) );
}


BOOST_AUTO_TEST_CASE( MoveToWhereItIsKeepsTheTracks )
{
    VECTOR2I at = m_board->FindFootprintByReference( wxS( "J2" ) )->GetPosition();
    size_t   tracks = m_board->Tracks().size();

    json r = call( "move_footprint", { { "ref", "J2" },
                                       { "x_mm", pcbIUScale.IUTomm( at.x ) },
                                       { "y_mm", pcbIUScale.IUTomm( at.y ) },
                                       { "allow_overlap", true } } );

    BOOST_CHECK_EQUAL( r["removed_tracks"], 0 );
    BOOST_CHECK_EQUAL( m_board->Tracks().size(), tracks );
}


BOOST_AUTO_TEST_CASE( MoveClearsOtherNetsCopperUnderThePads )
{
    m_session.proposal = &m_proposal;

    FOOTPRINT* j2 = m_board->FindFootprintByReference( wxS( "J2" ) );
    PAD*       pad = j2->Pads().front();
    VECTOR2I   at = j2->GetPosition();
    VECTOR2I   by( 0, pcbIUScale.mmToIU( 3 ) );

    // A via of another net, where that pad will land
    NETINFO_ITEM* other = new NETINFO_ITEM( m_board.get(), wxS( "TEST_UNDER" ) );
    m_board->Add( other );

    PCB_VIA* via = new PCB_VIA( m_board.get() );
    via->SetNet( other );
    via->SetPosition( pad->GetPosition() + by );
    via->SetWidth( PADSTACK::ALL_LAYERS, pcbIUScale.mmToIU( 0.6 ) );
    via->SetDrill( pcbIUScale.mmToIU( 0.3 ) );
    m_board->Add( via );
    KIID id = via->m_Uuid;

    call( "move_footprint", { { "ref", "J2" },
                              { "x_mm", pcbIUScale.IUTomm( at.x ) },
                              { "y_mm", pcbIUScale.IUTomm( at.y + by.y ) },
                              { "allow_overlap", true } } );

    BOOST_CHECK( std::none_of( m_board->Tracks().begin(), m_board->Tracks().end(),
                               [&]( PCB_TRACK* t ) { return t->m_Uuid == id; } ) );

    // Reject brings it back
    BOARD_COMMIT undo( &m_toolMgr, true, false );
    m_proposal.RejectAll( undo );
    undo.Push( wxS( "Reject" ), SKIP_UNDO );

    BOOST_CHECK( std::any_of( m_board->Tracks().begin(), m_board->Tracks().end(),
                              [&]( PCB_TRACK* t ) { return t->m_Uuid == id; } ) );
}


BOOST_AUTO_TEST_CASE( CopyLayoutKeepsTheBlocksShape )
{
    // Two pairs of identical footprints: J2 and a duplicate of it make the block
    FOOTPRINT* j2 = m_board->FindFootprintByReference( wxS( "J2" ) );

    auto clone = [&]( const wxString& aRef, VECTOR2I aBy )
    {
        FOOTPRINT* fp = static_cast<FOOTPRINT*>( j2->Duplicate( false ) );
        fp->SetReference( aRef );
        fp->SetPosition( j2->GetPosition() + aBy );
        m_board->Add( fp );
        return fp;
    };

    int        step = pcbIUScale.mmToIU( 20 );
    FOOTPRINT* b = clone( wxS( "J90" ), { step, 0 } );
    FOOTPRINT* c = clone( wxS( "J91" ), { 0, 5 * step } );
    FOOTPRINT* d = clone( wxS( "J92" ), { step, 5 * step } );

    call( "copy_layout", { { "parts", { "J2", "J90" } },
                           { "copies", { { { "refs", { "J91", "J92" } },
                                           { "x_mm", 300 }, { "y_mm", 300 }, { "rotation_deg", 90 } } } },
                           { "allow_overlap", true } } );

    // 90 degrees counter-clockwise on screen: the offset to the right now points up
    BOOST_CHECK_EQUAL( c->GetPosition(), VECTOR2I( pcbIUScale.mmToIU( 300 ), pcbIUScale.mmToIU( 300 ) ) );
    BOOST_CHECK_EQUAL( d->GetPosition(), c->GetPosition() + VECTOR2I( 0, -step ) );
    BOOST_CHECK_CLOSE( d->GetOrientation().Normalize().AsDegrees() + 1,
                       ( b->GetOrientation() + ANGLE_90 ).Normalize().AsDegrees() + 1, 0.01 );

    BOOST_CHECK_THROW( call( "copy_layout", { { "parts", { "J2" } },
                                              { "copies", { { { "refs", json::array() },
                                                              { "x_mm", 0 }, { "y_mm", 0 } } } } } ),
                       TOOL_ERROR );
}


BOOST_AUTO_TEST_CASE( FlipFootprintChangesSide )
{
    FOOTPRINT* j2 = m_board->FindFootprintByReference( wxS( "J2" ) );
    BOOST_REQUIRE( j2 );

    bool        back = j2->IsFlipped();
    VECTOR2I    at = j2->GetPosition();
    std::string other = back ? "front" : "back";

    BOOST_CHECK_THROW( call( "flip_footprint", { { "ref", "J2" }, { "side", "left" } } ), TOOL_ERROR );

    json r = call( "flip_footprint", { { "ref", "J2" }, { "side", other }, { "allow_overlap", true } } );

    BOOST_CHECK( r.contains( "removed_tracks" ) );
    BOOST_CHECK_EQUAL( j2->IsFlipped(), !back );
    BOOST_CHECK( j2->GetPosition() == at );

    // Already there: nothing happens
    BOOST_CHECK_EQUAL( call( "flip_footprint", { { "ref", "J2" }, { "side", other } } )["removed_tracks"], 0 );
    BOOST_CHECK_EQUAL( j2->IsFlipped(), !back );
}


BOOST_AUTO_TEST_CASE( LockedFootprintStaysPut )
{
    FOOTPRINT* j2 = m_board->FindFootprintByReference( wxS( "J2" ) );
    BOOST_REQUIRE( j2 );
    VECTOR2I at = j2->GetPosition();
    bool     back = j2->IsFlipped();

    call( "lock_footprint", { { "refs", { "J2" } }, { "locked", true } } );
    BOOST_CHECK( j2->IsLocked() );

    BOOST_CHECK_THROW( call( "move_footprint",
                             { { "ref", "J2" }, { "x_mm", 0 }, { "y_mm", 0 }, { "allow_overlap", true } } ),
                       TOOL_ERROR );
    BOOST_CHECK_THROW( call( "flip_footprint", { { "ref", "J2" }, { "side", back ? "front" : "back" },
                                                 { "allow_overlap", true } } ),
                       TOOL_ERROR );
    BOOST_CHECK( j2->GetPosition() == at );
    BOOST_CHECK_EQUAL( j2->IsFlipped(), back );

    call( "lock_footprint", { { "refs", { "J2" } }, { "locked", false } } );
    BOOST_CHECK( !j2->IsLocked() );
}


BOOST_AUTO_TEST_CASE( MoveUnknownRefErrors )
{
    try
    {
        call( "move_footprint", { { "ref", "J99" }, { "x_mm", 0 }, { "y_mm", 0 } } );
        BOOST_FAIL( "expected TOOL_ERROR" );
    }
    catch( const TOOL_ERROR& e )
    {
        BOOST_CHECK( std::string( e.what() ).find( "J99" ) != std::string::npos );
    }
}


BOOST_AUTO_TEST_CASE( ManualRecordsIntoProposal )
{
    m_session.proposal = &m_proposal;

    FOOTPRINT* j2 = m_board->FindFootprintByReference( wxS( "J2" ) );
    VECTOR2I   at = j2->GetPosition();
    call( "move_footprint",
          { { "ref", "J2" }, { "x_mm", pcbIUScale.IUTomm( at.x ) }, { "y_mm", pcbIUScale.IUTomm( at.y ) + 0.5 },
            { "allow_overlap", true } } );

    BOOST_CHECK( m_proposal.Contains( j2->m_Uuid ) );

    // Reject puts it back
    BOARD_COMMIT undo( &m_toolMgr, true, false );
    m_proposal.RejectAll( undo );
    undo.Push( wxS( "Reject" ), SKIP_UNDO );
    BOOST_CHECK_EQUAL( j2->GetPosition(), at );
}


BOOST_AUTO_TEST_CASE( LaterMoveKeepsEarlierRecords )
{
    m_session.proposal = &m_proposal;

    FOOTPRINT* j2 = m_board->FindFootprintByReference( wxS( "J2" ) );
    PCB_TRACK* track = nullptr;

    for( PCB_TRACK* t : m_board->Tracks() )
    {
        for( PAD* pad : j2->Pads() )
        {
            if( pad->GetNetCode() > 0 && t->GetNetCode() == pad->GetNetCode() )
                track = t;
        }
    }

    BOOST_REQUIRE( track );

    // An earlier call recorded this track; a later move that leaves it alone must not erase that
    m_proposal.Record( track, CHT_MODIFY, wxS( "earlier" ) );

    VECTOR2I at = j2->GetPosition();
    call( "move_footprint",
          { { "ref", "J2" }, { "x_mm", pcbIUScale.IUTomm( at.x ) }, { "y_mm", pcbIUScale.IUTomm( at.y ) } } );

    BOOST_CHECK( m_proposal.Contains( track->m_Uuid ) );
}


BOOST_AUTO_TEST_CASE( DeleteTracksOfNetIsRecordedAndRejectable )
{
    m_session.proposal = &m_proposal;

    // A net with few tracks: take the first routed net
    std::string net;
    size_t      count = 0;

    for( PCB_TRACK* t : m_board->Tracks() )
    {
        if( t->Type() == PCB_TRACE_T && t->GetNetCode() > 0 )
        {
            net = t->GetNetname().ToStdString();
            break;
        }
    }

    BOOST_REQUIRE( !net.empty() );

    for( PCB_TRACK* t : m_board->Tracks() )
    {
        if( t->GetNetname().ToStdString() == net )
            ++count;
    }

    json r = call( "delete_tracks", { { "net", net } } );

    BOOST_CHECK_EQUAL( r["deleted"].get<size_t>(), count );

    size_t left = 0;

    for( PCB_TRACK* t : m_board->Tracks() )
    {
        if( t->GetNetname().ToStdString() == net )
            ++left;
    }

    BOOST_CHECK_EQUAL( left, 0u );

    BOARD_COMMIT undo( &m_toolMgr, true, false );
    m_proposal.RejectAll( undo );
    undo.Push( wxS( "Reject" ), SKIP_UNDO );

    left = 0;

    for( PCB_TRACK* t : m_board->Tracks() )
    {
        if( t->GetNetname().ToStdString() == net )
            ++left;
    }

    BOOST_CHECK_EQUAL( left, count );
}


BOOST_AUTO_TEST_CASE( RunDrcGroupsViolationsByKind )
{
    json r = call( "run_drc" );

    int sum = 0;

    for( const auto& [name, kind] : r["kinds"].items() )
    {
        sum += kind["count"].get<int>();
        BOOST_CHECK_LE( kind["first"].size(), 5u );
    }

    BOOST_CHECK_EQUAL( sum, r["total"].get<int>() );
}


BOOST_AUTO_TEST_CASE( ZoomNeedsAFrame )
{
    BOOST_CHECK_THROW( call( "zoom_to", { { "ref", "J2" } } ), TOOL_ERROR );
}


BOOST_AUTO_TEST_CASE( SilkTextAddEditDelete )
{
    json added = call( "add_text", { { "text", "REV A" }, { "x_mm", 400.0 }, { "y_mm", 300.0 } } );
    std::string id = added["text"]["id"];

    BOOST_CHECK_EQUAL( added["text"]["layer"], "F.Silkscreen" );
    BOOST_CHECK_EQUAL( added["text"]["size_mm"].get<double>(), 1.0 );
    BOOST_CHECK( !added["text"]["mirrored"].get<bool>() );

    json found = call( "list_text", { { "filter", "REV A" } } );
    BOOST_REQUIRE_EQUAL( found["text"].size(), 1u );

    json edited = call( "edit_text", { { "id", id }, { "text", "REV B" }, { "size_mm", 1.5 }, { "layer", "B.SilkS" } } );
    BOOST_CHECK_EQUAL( edited["text"]["text"], "REV B" );
    BOOST_CHECK_EQUAL( edited["text"]["size_mm"].get<double>(), 1.5 );
    BOOST_CHECK( edited["text"]["mirrored"].get<bool>() );

    call( "delete_text", { { "id", id } } );
    BOOST_CHECK( call( "list_text", { { "filter", "REV B" } } )["text"].empty() );
}


BOOST_AUTO_TEST_CASE( FootprintFieldsListedAndHidden )
{
    json refs = call( "list_text", { { "filter", "J2" }, { "layer", "F.Fab" } } );
    json all = call( "list_text", { { "filter", "J2" } } );
    BOOST_REQUIRE( !all["text"].empty() );

    std::string id;

    for( const json& t : all["text"] )
    {
        if( t["kind"] == "reference" && t["footprint"] == "J2" )
            id = t["id"];
    }

    BOOST_REQUIRE( !id.empty() );
    call( "edit_text", { { "id", id }, { "visible", false } } );
    BOOST_CHECK( !m_board->FindFootprintByReference( wxS( "J2" ) )->Reference().IsVisible() );

    BOOST_CHECK_THROW( call( "delete_text", { { "id", id } } ), TOOL_ERROR );
}


BOOST_AUTO_TEST_CASE( HiddenFieldsListedOnlyWithFilter )
{
    // On a layer of their own, so the list stays under its cap
    FOOTPRINT* fp = m_board->FindFootprintByReference( wxS( "J2" ) );
    PCB_FIELD* field = new PCB_FIELD( fp, FIELD_T::USER, wxS( "MPN" ) );
    field->SetText( wxS( "HIDDENMPN" ) );
    field->SetLayer( Eco1_User );
    field->SetVisible( false );
    fp->Add( field );

    std::string refId = fp->Reference().m_Uuid.AsStdString();
    call( "edit_text", { { "id", refId }, { "visible", false }, { "layer", "Eco1.User" } } );

    // A hidden reference stays listed, so it can be shown again; other hidden fields need a filter
    bool hiddenRef = false;
    bool hiddenField = false;

    json list = call( "list_text", { { "layer", "Eco1.User" } } );

    for( const json& t : list["text"] )
    {
        hiddenRef = hiddenRef || ( t["id"] == refId && !t["visible"].get<bool>() );
        hiddenField = hiddenField || t["text"] == "HIDDENMPN";
    }

    BOOST_CHECK( hiddenRef );
    BOOST_CHECK( !hiddenField );
    BOOST_CHECK_EQUAL( call( "list_text", { { "filter", "hiddenmpn" } } )["text"].size(), 1u );
}


BOOST_AUTO_TEST_CASE( BadTextArgumentsAreRefused )
{
    BOOST_CHECK_THROW( call( "add_text", { { "text", "" }, { "x_mm", 1.0 }, { "y_mm", 1.0 } } ), TOOL_ERROR );
    BOOST_CHECK_THROW( call( "add_text", { { "text", "x" }, { "x_mm", 1.0 }, { "y_mm", 1.0 }, { "layer", "Nope" } } ),
                       TOOL_ERROR );
    BOOST_CHECK_THROW( call( "add_text", { { "text", "x" }, { "x_mm", 1.0 }, { "y_mm", 1.0 }, { "size_mm", 0 } } ),
                       TOOL_ERROR );
}


BOOST_AUTO_TEST_CASE( ManualTextRejectRestores )
{
    m_session.proposal = &m_proposal;

    std::string id = call( "add_text", { { "text", "TMP" }, { "x_mm", 400.0 }, { "y_mm", 300.0 } } )["text"]["id"];
    call( "edit_text", { { "id", id }, { "text", "TMP2" } } );

    BOARD_COMMIT undo( &m_toolMgr, true, false );
    m_proposal.RejectAll( undo );
    undo.Push( wxS( "Reject" ), SKIP_UNDO );

    BOOST_CHECK( call( "list_text", { { "filter", "TMP" } } )["text"].empty() );
}


BOOST_AUTO_TEST_CASE( TidySilkscreenClearsNames )
{
    auto onSilk = []( const FOOTPRINT& aFp )
    {
        const PCB_FIELD& ref = aFp.Reference();
        return ref.IsVisible() && ( ref.GetLayer() == F_SilkS || ref.GetLayer() == B_SilkS );
    };

    // Number of visible reference names lying on a pad or on another name of the same side
    auto clashes = [&]()
    {
        int count = 0;

        for( FOOTPRINT* fp : m_board->Footprints() )
        {
            if( !onSilk( *fp ) )
                continue;

            BOX2I        box = fp->Reference().GetEffectiveTextShape( false )->BBox();
            PCB_LAYER_ID copper = fp->Reference().GetLayer() == F_SilkS ? F_Cu : B_Cu;

            for( FOOTPRINT* other : m_board->Footprints() )
            {
                for( PAD* pad : other->Pads() )
                    count += pad->IsOnLayer( copper ) && box.Intersects( pad->GetBoundingBox() );

                if( other != fp && onSilk( *other ) && other->Reference().GetLayer() == fp->Reference().GetLayer() )
                    count += box.Intersects( other->Reference().GetEffectiveTextShape( false )->BBox() );
            }
        }

        return count;
    };

    BOOST_REQUIRE( clashes() > 0 );

    json r = call( "tidy_silkscreen" );

    BOOST_CHECK_EQUAL( clashes(), 0 );
    BOOST_CHECK( r["moved"].get<int>() > 0 );
    BOOST_CHECK_EQUAL( call( "tidy_silkscreen" )["moved"].get<int>(), 0 );
}


BOOST_AUTO_TEST_CASE( BoardOutlineResized )
{
    json before = call( "get_board_outline" );
    BOOST_REQUIRE( before["shapes"].get<int>() > 0 );

    json r = call( "set_board_outline", { { "x_mm", 10.0 }, { "y_mm", 20.0 }, { "width_mm", 50.0 }, { "height_mm", 40.0 } } );
    BOOST_CHECK_EQUAL( r["shapes"].get<int>(), 1 );
    BOOST_CHECK_EQUAL( r["removed_shapes"].get<int>(), before["shapes"].get<int>() );
    BOOST_CHECK_CLOSE( r["width_mm"].get<double>(), 50.0, 0.5 );
    BOOST_CHECK_CLOSE( r["height_mm"].get<double>(), 40.0, 0.5 );
    BOOST_CHECK( !r["outside_refs"].empty() );

    BOOST_CHECK_THROW( call( "set_board_outline", { { "x_mm", 0 }, { "y_mm", 0 }, { "width_mm", -1 }, { "height_mm", 5 } } ),
                       TOOL_ERROR );
}


BOOST_AUTO_TEST_CASE( BoardOutlineRoundedCorners )
{
    json args = { { "x_mm", 10.0 }, { "y_mm", 20.0 }, { "width_mm", 50.0 }, { "height_mm", 40.0 } };
    args["corner_radius_mm"] = 3.0;
    call( "set_board_outline", args );

    SHAPE_POLY_SET outline;
    BOOST_REQUIRE( m_board->GetBoardPolygonOutlines( outline, false ) );
    BOOST_CHECK( !outline.Collide( VECTOR2I( pcbIUScale.mmToIU( 10.2 ), pcbIUScale.mmToIU( 20.2 ) ) ) );
    BOOST_CHECK( outline.Collide( VECTOR2I( pcbIUScale.mmToIU( 35.0 ), pcbIUScale.mmToIU( 20.2 ) ) ) );

    args["corner_radius_mm"] = 21.0; // over half the shorter side
    BOOST_CHECK_THROW( call( "set_board_outline", args ), TOOL_ERROR );
}


BOOST_AUTO_TEST_CASE( ManualOutlineRejectRestores )
{
    m_session.proposal = &m_proposal;

    json before = call( "get_board_outline" );
    call( "set_board_outline", { { "x_mm", 10.0 }, { "y_mm", 20.0 }, { "width_mm", 50.0 }, { "height_mm", 40.0 } } );

    BOARD_COMMIT undo( &m_toolMgr, true, false );
    m_proposal.RejectAll( undo );
    undo.Push( wxS( "Reject" ), SKIP_UNDO );

    json after = call( "get_board_outline" );
    BOOST_CHECK_EQUAL( after["shapes"], before["shapes"] );
    BOOST_CHECK_CLOSE( after["width_mm"].get<double>(), before["width_mm"].get<double>(), 0.01 );
}


BOOST_AUTO_TEST_SUITE_END()
