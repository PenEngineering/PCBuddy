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

#include <wx/image.h>
#include <wx/mstream.h>
#include <wx/base64.h>

#include <pcbuddy/agent/agent.h>
#include <pcbuddy/agent/tool_registry.h>
#include <pcbuddy/core/chat_store.h>
#include <pcbuddy/pcb/pcb_tools.h>
#include <pcbuddy/pcb/view_tools.h>

using json = nlohmann::json;


namespace
{

struct VIEW_FIXTURE : AKIRA_BOARD
{
    VIEW_FIXTURE()
    {
        m_session.board = m_board.get();
        RegisterViewTools( m_tools, m_session );
    }

    json call( const json& aArgs = json::object() )
    {
        const PCBUDDY_TOOL* tool = m_tools.Find( "view_board" );
        BOOST_REQUIRE( tool );
        return tool->run( aArgs );
    }

    /// The picture of a result decoded, with its pixel colours counted.
    static wxImage decode( const json& aResult, size_t* aColors = nullptr )
    {
        BOOST_REQUIRE( aResult.contains( "_image" ) );
        BOOST_CHECK_EQUAL( aResult["_image"]["media_type"].get<std::string>(), "image/png" );

        wxMemoryBuffer bytes = wxBase64Decode( wxString( aResult["_image"]["data"].get<std::string>() ) );
        wxMemoryInputStream in( bytes.GetData(), bytes.GetDataLen() );
        wxImage             image;

        static bool once = ( wxInitAllImageHandlers(), true );
        (void) once;
        BOOST_REQUIRE( image.LoadFile( in, wxBITMAP_TYPE_PNG ) );

        if( aColors )
        {
            std::set<unsigned> colors;
            const unsigned char* d = image.GetData();

            for( int i = 0; i < image.GetWidth() * image.GetHeight(); ++i )
                colors.insert( ( d[3 * i] << 16 ) | ( d[3 * i + 1] << 8 ) | d[3 * i + 2] );

            *aColors = colors.size();
        }

        return image;
    }

    TOOL_REGISTRY    m_tools;
    PCB_EDIT_SESSION m_session;
};

} // namespace


BOOST_FIXTURE_TEST_SUITE( ViewTools, VIEW_FIXTURE )


BOOST_AUTO_TEST_CASE( WholeBoardIsARealPictureOfTheRequestedWidth )
{
    json   r = call( { { "width_px", 800 } } );
    size_t colors = 0;
    wxImage image = decode( r, &colors );

    BOOST_CHECK_EQUAL( image.GetWidth(), 800 );
    BOOST_CHECK_EQUAL( image.GetWidth(), r["width_px"].get<int>() );
    BOOST_CHECK_EQUAL( image.GetHeight(), r["height_px"].get<int>() );
    BOOST_CHECK_GT( colors, 8u ); // not a blank canvas
    BOOST_CHECK_GT( r["footprints"].get<int>(), 0 );
    BOOST_CHECK_GT( r["tracks"].get<int>(), 0 );
    BOOST_CHECK( r["width_mm"].get<double>() > 10 );
}


BOOST_AUTO_TEST_CASE( DefaultWidthIs1024AndHeightIsCapped )
{
    BOOST_CHECK_EQUAL( decode( call() ).GetWidth(), 1024 );

    // A tall thin frame would be over 1600 px high at 1600 wide
    json r = call( { { "region", { { "x_mm", 380 }, { "y_mm", 300 }, { "width_mm", 5 }, { "height_mm", 50 } } },
                     { "width_px", 1600 } } );
    wxImage image = decode( r );

    BOOST_CHECK_EQUAL( image.GetHeight(), 1600 );
    BOOST_CHECK_LT( image.GetWidth(), 1600 );
}


BOOST_AUTO_TEST_CASE( FootprintFrameListsItAndIsSmallerThanTheBoard )
{
    FOOTPRINT* fp = m_board->Footprints().front();
    std::string ref = fp->GetReference().ToStdString();

    json whole = call();
    json framed = call( { { "ref", ref } } );

    BOOST_CHECK( std::find( framed["footprint_refs"].begin(), framed["footprint_refs"].end(), ref )
                 != framed["footprint_refs"].end() );
    BOOST_CHECK_LT( framed["width_mm"].get<double>(), whole["width_mm"].get<double>() );
    decode( framed );
}


BOOST_AUTO_TEST_CASE( NetFrameAndLayerSubsetWork )
{
    json r = call( { { "net", "GND" }, { "layers", json::array( { "F.Cu", "Edge.Cuts" } ) } } );

    decode( r );
    BOOST_CHECK_GT( r["net_count"].get<int>(), 0 );
}


BOOST_AUTO_TEST_CASE( RegionOutsideTheBoardIsEmptyButNotAnError )
{
    json r = call( { { "region", { { "x_mm", 5000 }, { "y_mm", 5000 }, { "width_mm", 10 }, { "height_mm", 10 } } } } );

    BOOST_CHECK_EQUAL( r["footprints"].get<int>(), 0 );
    BOOST_CHECK_EQUAL( r["tracks"].get<int>(), 0 );
}


BOOST_AUTO_TEST_CASE( BadArguments )
{
    BOOST_CHECK_THROW( call( { { "ref", "NOPE999" } } ), TOOL_ERROR );
    BOOST_CHECK_THROW( call( { { "net", "NoSuchNet" } } ), TOOL_ERROR );
    BOOST_CHECK_THROW( call( { { "ref", "R1" }, { "net", "GND" } } ), TOOL_ERROR );
    BOOST_CHECK_THROW( call( { { "width_px", 5000 } } ), TOOL_ERROR );
    BOOST_CHECK_THROW( call( { { "width_px", 10 } } ), TOOL_ERROR );
    BOOST_CHECK_THROW( call( { { "layers", json::array( { "Nope.Layer" } ) } } ), TOOL_ERROR );
    BOOST_CHECK_THROW( call( { { "layers", json::array() } } ), TOOL_ERROR );
    BOOST_CHECK_THROW( call( { { "region", { { "x_mm", 0 }, { "y_mm", 0 }, { "width_mm", 0 }, { "height_mm", 5 } } } } ),
                       TOOL_ERROR );
    BOOST_CHECK_THROW( call( { { "region", { { "x_mm", 0 } } } } ), TOOL_ERROR );
    BOOST_CHECK_THROW( call( { { "width_px", "wide" } } ), TOOL_ERROR );
}


BOOST_AUTO_TEST_SUITE_END()


namespace
{

class SCRIPTED_BACKEND : public LLM_BACKEND
{
public:
    explicit SCRIPTED_BACKEND( bool aImages ) : m_images( aImages ) {}

    bool Stream( const json& aRequest, LLM_EVENTS& aEvents, const std::atomic<bool>&, std::string& ) override
    {
        requests.push_back( aRequest );

        json message = { { "role", "assistant" }, { "usage", json::object() } };

        if( requests.size() == 1 )
        {
            message["content"] = json::array(
                    { { { "type", "tool_use" }, { "id", "t1" }, { "name", "look" }, { "input", json::object() } } } );
            message["stop_reason"] = "tool_use";
        }
        else
        {
            message["content"] = json::array( { { { "type", "text" }, { "text", "done" } } } );
            message["stop_reason"] = "end_turn";
        }

        aEvents.onDone( message );
        return true;
    }

    bool SupportsToolImages() override { return m_images; }

    std::vector<json> requests;

private:
    bool m_images;
};


class SYNC : public UI_DISPATCHER
{
public:
    json Run( std::function<json()> aFn, std::chrono::seconds ) override { return aFn(); }
};


/// The tool_result block the agent sent back after calling a tool that returns a picture.
json toolResultSent( bool aImages )
{
    SCRIPTED_BACKEND backend( aImages );
    TOOL_REGISTRY    tools;
    SYNC             dispatcher;
    std::vector<json> events;

    tools.Register( { "look", "Look", json::object(), false, TOOL_DOMAIN::PCB,
                      []( const json& ) {
                          return json{ { "items", 3 }, { "_image", { { "media_type", "image/png" }, { "data", "QUJD" } } } };
                      } } );

    AGENT agent( backend, tools, dispatcher, [&]( const json& e ) { events.push_back( e ); } );
    agent.Run( "look", AGENT_MODE::AUTO );

    BOOST_REQUIRE_EQUAL( backend.requests.size(), 2u );

    for( const json& e : events )
    {
        if( e["type"] == "tool_result" )
            BOOST_CHECK( e["summary"].get<std::string>().find( "QUJD" ) == std::string::npos );
    }

    return backend.requests[1]["messages"].back()["content"][0];
}

} // namespace


BOOST_AUTO_TEST_SUITE( ViewToolResults )


BOOST_AUTO_TEST_CASE( ImageGoesIntoTheToolResultNextToTheText )
{
    json block = toolResultSent( true );

    BOOST_REQUIRE( block["content"].is_array() );
    BOOST_CHECK_EQUAL( block["content"][0]["type"].get<std::string>(), "text" );
    BOOST_CHECK( block["content"][0]["text"].get<std::string>().find( "\"items\":3" ) != std::string::npos );
    BOOST_CHECK_EQUAL( block["content"][1]["type"].get<std::string>(), "image" );
    BOOST_CHECK_EQUAL( block["content"][1]["source"]["data"].get<std::string>(), "QUJD" );
}


BOOST_AUTO_TEST_CASE( BackendWithoutImagesGetsTheTextOnly )
{
    json block = toolResultSent( false );

    BOOST_REQUIRE( block["content"].is_string() );
    BOOST_CHECK( block["content"].get<std::string>().find( "_image" ) == std::string::npos );
    BOOST_CHECK( block["content"].get<std::string>().find( "\"items\":3" ) != std::string::npos );
}


BOOST_AUTO_TEST_CASE( LargeToolResultImageIsNotPersisted )
{
    json big = { { "type", "tool_result" },
                 { "tool_use_id", "t1" },
                 { "content", json::array( { { { "type", "text" }, { "text", "x" } },
                                             { { "type", "image" },
                                               { "source", { { "type", "base64" },
                                                             { "media_type", "image/png" },
                                                             { "data", std::string( CHAT_STORE::MAX_STORED_IMAGE + 1, 'A' ) } } } } } ) } };
    json small = big;
    small["content"][1]["source"]["data"] = "QUJD";

    json out = CHAT_STORE::DropLargeImages( json::array( { { { "role", "user" }, { "content", json::array( { big, small } ) } } } ) );

    BOOST_CHECK_EQUAL( out[0]["content"][0]["content"][1]["type"].get<std::string>(), "text" );
    BOOST_CHECK_EQUAL( out[0]["content"][0]["content"][1]["text"].get<std::string>(), CHAT_STORE::IMAGE_PLACEHOLDER );
    BOOST_CHECK_EQUAL( out[0]["content"][1]["content"][1]["type"].get<std::string>(), "image" );
}


BOOST_AUTO_TEST_SUITE_END()
