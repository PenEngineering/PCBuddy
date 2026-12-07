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

#include <boost/test/unit_test.hpp>

#include <pcbuddy/llm/sse_parser.h>

#include <random>
#include <string>
#include <vector>


namespace
{

std::string frame( const std::string& aEvent, const std::string& aData )
{
    return "event: " + aEvent + "\ndata: " + aData + "\n\n";
}


const std::string START = frame( "message_start",
        R"({"type":"message_start","message":{"id":"m1","role":"assistant","content":[],"usage":{"input_tokens":12,"output_tokens":1}}})" );

const std::string PING = frame( "ping", R"({"type":"ping"})" );


std::string blockStart( int aIdx, const std::string& aBlock )
{
    return frame( "content_block_start",
                  R"({"type":"content_block_start","index":)" + std::to_string( aIdx )
                          + R"(,"content_block":)" + aBlock + "}" );
}


std::string delta( int aIdx, const std::string& aDelta )
{
    return frame( "content_block_delta",
                  R"({"type":"content_block_delta","index":)" + std::to_string( aIdx )
                          + R"(,"delta":)" + aDelta + "}" );
}


std::string blockStop( int aIdx )
{
    return frame( "content_block_stop",
                  R"({"type":"content_block_stop","index":)" + std::to_string( aIdx ) + "}" );
}


std::string finish( const std::string& aStopReason, int aOutputTokens )
{
    return frame( "message_delta",
                  R"({"type":"message_delta","delta":{"stop_reason":")" + aStopReason
                          + R"("},"usage":{"output_tokens":)" + std::to_string( aOutputTokens )
                          + "}}" )
           + frame( "message_stop", R"({"type":"message_stop"})" );
}


struct COLLECTOR
{
    COLLECTOR()
    {
        events.onText = [this]( const std::string& aText ) { text += aText; };
        events.onThinking = [this]( const std::string& aText ) { thinking.push_back( aText.size() ); };
        events.onDone = [this]( const nlohmann::json& aMsg ) { done.push_back( aMsg ); };
    }

    /// Feed the stream in pieces that ignore line boundaries.
    void feed( const std::string& aStream, unsigned aSeed )
    {
        SSE_PARSER                          parser( events );
        std::mt19937                        rng( aSeed );
        std::uniform_int_distribution<int>  size( 1, 17 );

        for( size_t pos = 0; pos < aStream.size(); )
        {
            size_t n = std::min<size_t>( size( rng ), aStream.size() - pos );
            parser.Feed( aStream.substr( pos, n ) );
            pos += n;
        }

        failed = parser.Failed();
        error = parser.Error();
    }

    LLM_EVENTS                  events;
    std::string                 text;
    std::vector<size_t>         thinking;
    std::vector<nlohmann::json> done;
    bool                        failed = false;
    std::string                 error;
};

} // namespace


BOOST_AUTO_TEST_SUITE( SseParser )


BOOST_AUTO_TEST_CASE( TextOnly )
{
    std::string stream = START + blockStart( 0, R"({"type":"text","text":""})" ) + PING
                         + delta( 0, R"({"type":"text_delta","text":"Hel"})" )
                         + delta( 0, R"({"type":"text_delta","text":"lo"})" ) + blockStop( 0 )
                         + finish( "end_turn", 5 );

    for( unsigned seed = 0; seed < 20; seed++ )
    {
        COLLECTOR c;
        c.feed( stream, seed );

        BOOST_CHECK_EQUAL( c.text, "Hello" );
        BOOST_REQUIRE_EQUAL( c.done.size(), 1u );
        BOOST_CHECK_EQUAL( c.done[0]["stop_reason"], "end_turn" );
        BOOST_CHECK_EQUAL( c.done[0]["content"][0]["text"], "Hello" );
        BOOST_CHECK_EQUAL( c.done[0]["usage"]["output_tokens"], 5 );
        BOOST_CHECK( !c.failed );
    }
}


BOOST_AUTO_TEST_CASE( ThinkingThenText )
{
    std::string stream = START + blockStart( 0, R"({"type":"thinking","thinking":""})" )
                         + delta( 0, R"({"type":"thinking_delta","thinking":"abcd"})" )
                         + delta( 0, R"({"type":"thinking_delta","thinking":"efghij"})" )
                         + delta( 0, R"({"type":"signature_delta","signature":"SIG"})" )
                         + blockStop( 0 ) + blockStart( 1, R"({"type":"text","text":""})" )
                         + delta( 1, R"({"type":"text_delta","text":"ok"})" ) + blockStop( 1 )
                         + finish( "end_turn", 9 );

    COLLECTOR c;
    c.feed( stream, 3 );

    BOOST_REQUIRE_EQUAL( c.thinking.size(), 2u );
    BOOST_CHECK_EQUAL( c.thinking[0], 4u );
    BOOST_CHECK_EQUAL( c.thinking[1], 10u );
    BOOST_REQUIRE_EQUAL( c.done.size(), 1u );
    BOOST_CHECK_EQUAL( c.done[0]["content"][0]["type"], "thinking" );
    BOOST_CHECK_EQUAL( c.done[0]["content"][0]["thinking"], "abcdefghij" );
    BOOST_CHECK_EQUAL( c.done[0]["content"][0]["signature"], "SIG" );
    BOOST_CHECK_EQUAL( c.done[0]["content"][1]["text"], "ok" );
}


BOOST_AUTO_TEST_CASE( ToolUse )
{
    std::string stream =
            START + blockStart( 0, R"({"type":"text","text":""})" )
            + delta( 0, R"({"type":"text_delta","text":"Moving."})" ) + blockStop( 0 )
            + blockStart( 1, R"({"type":"tool_use","id":"t1","name":"move_footprint","input":{}})" )
            + delta( 1, R"({"type":"input_json_delta","partial_json":""})" )
            + delta( 1, R"({"type":"input_json_delta","partial_json":"{\"ref\":\"J2\","})" )
            + delta( 1, R"({"type":"input_json_delta","partial_json":"\"x_mm\":10.0}"})" )
            + blockStop( 1 ) + finish( "tool_use", 20 );

    for( unsigned seed = 0; seed < 20; seed++ )
    {
        COLLECTOR c;
        c.feed( stream, seed );

        BOOST_REQUIRE_EQUAL( c.done.size(), 1u );
        BOOST_CHECK_EQUAL( c.done[0]["stop_reason"], "tool_use" );

        const nlohmann::json& tool = c.done[0]["content"][1];
        BOOST_CHECK_EQUAL( tool["id"], "t1" );
        BOOST_CHECK_EQUAL( tool["name"], "move_footprint" );
        BOOST_CHECK_EQUAL( tool["input"]["ref"], "J2" );
        BOOST_CHECK_EQUAL( tool["input"]["x_mm"], 10.0 );
    }
}


BOOST_AUTO_TEST_CASE( ToolUseWithNoArguments )
{
    std::string stream =
            START + blockStart( 0, R"({"type":"tool_use","id":"t2","name":"get_board_summary","input":{}})" )
            + blockStop( 0 ) + finish( "tool_use", 4 );

    COLLECTOR c;
    c.feed( stream, 1 );

    BOOST_REQUIRE_EQUAL( c.done.size(), 1u );
    BOOST_CHECK( c.done[0]["content"][0]["input"].is_object() );
    BOOST_CHECK( c.done[0]["content"][0]["input"].empty() );
}


BOOST_AUTO_TEST_CASE( MaxTokensStop )
{
    std::string stream = START + blockStart( 0, R"({"type":"text","text":""})" )
                         + delta( 0, R"({"type":"text_delta","text":"cut"})" ) + blockStop( 0 )
                         + finish( "max_tokens", 32000 );

    COLLECTOR c;
    c.feed( stream, 7 );

    BOOST_REQUIRE_EQUAL( c.done.size(), 1u );
    BOOST_CHECK_EQUAL( c.done[0]["stop_reason"], "max_tokens" );
    BOOST_CHECK_EQUAL( c.done[0]["usage"]["output_tokens"], 32000 );
}


BOOST_AUTO_TEST_CASE( ErrorEvent )
{
    std::string stream = START
                         + frame( "error", R"({"type":"error","error":{"type":"overloaded_error","message":"Overloaded"}})" );

    COLLECTOR c;
    c.feed( stream, 2 );

    BOOST_CHECK( c.failed );
    BOOST_CHECK_EQUAL( c.error, "Overloaded" );
    BOOST_CHECK( c.done.empty() );
}


BOOST_AUTO_TEST_CASE( CarriageReturnLineEndings )
{
    std::string stream = START + blockStart( 0, R"({"type":"text","text":""})" )
                         + delta( 0, R"({"type":"text_delta","text":"hi"})" ) + blockStop( 0 )
                         + finish( "end_turn", 2 );

    std::string crlf;

    for( char ch : stream )
    {
        if( ch == '\n' )
            crlf += '\r';

        crlf += ch;
    }

    COLLECTOR c;
    c.feed( crlf, 5 );

    BOOST_CHECK_EQUAL( c.text, "hi" );
    BOOST_CHECK_EQUAL( c.done.size(), 1u );
}


BOOST_AUTO_TEST_SUITE_END()
