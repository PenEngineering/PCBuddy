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

#include <pcbuddy/agent/agent.h>
#include <pcbuddy/agent/tool_approval.h>
#include <pcbuddy/core/chat_store.h>

#include <algorithm>
#include <deque>
#include <thread>


namespace
{

using json = nlohmann::json;


/// One scripted reply: either a final message (with optional streamed pieces) or an error.
struct REPLY
{
    json        message;
    std::string error;       ///< non-empty: Stream() fails with this
    size_t      thinkingChars = 0;
    std::function<void()> duringStream;
};


class FAKE_BACKEND : public LLM_BACKEND
{
public:
    bool Stream( const json& aRequest, LLM_EVENTS& aEvents, const std::atomic<bool>& aCancel,
                 std::string& aError ) override
    {
        requests.push_back( aRequest );
        BOOST_REQUIRE( !script.empty() );

        REPLY reply = script.front();
        script.pop_front();

        for( size_t c = 100; c <= reply.thinkingChars; c += 100 )
            aEvents.onThinking( std::string( c - 1, 'x' ) + "\n" + "Checking the clearance" );

        if( reply.duringStream )
            reply.duringStream();

        if( aCancel )
        {
            aError = "cancelled";
            return false;
        }

        if( !reply.error.empty() )
        {
            aError = reply.error;
            return false;
        }

        for( const json& block : reply.message["content"] )
        {
            if( block["type"] == "text" )
                aEvents.onText( block["text"] );
        }

        aEvents.onDone( reply.message );
        return true;
    }

    long ContextWindow() override { return window; }

    bool SupportsToolImages() override { return vision; }

    std::deque<REPLY> script;
    std::vector<json> requests;
    long              window = 0;
    bool              vision = true;
};


class SYNC_DISPATCHER : public UI_DISPATCHER
{
public:
    json Run( std::function<json()> aFn, std::chrono::seconds ) override
    {
        ++runs;
        return aFn();
    }

    int runs = 0;
};


json textMessage( const std::string& aText, const std::string& aStop = "end_turn", int aOut = 10 )
{
    return { { "role", "assistant" },
             { "content", json::array( { { { "type", "text" }, { "text", aText } } } ) },
             { "stop_reason", aStop },
             { "usage", { { "output_tokens", aOut } } } };
}


json toolUseMessage( const std::string& aName, const json& aInput )
{
    return { { "role", "assistant" },
             { "content", json::array( { { { "type", "tool_use" },
                                           { "id", "t1" },
                                           { "name", aName },
                                           { "input", aInput } } } ) },
             { "stop_reason", "tool_use" },
             { "usage", { { "output_tokens", 5 } } } };
}


struct AGENT_FIXTURE
{
    AGENT_FIXTURE() : agent( backend, tools, dispatcher, [this]( const json& e ) { events.push_back( e ); } )
    {
        tools.Register( { "get_board_summary", "Summary", json::object(), false, TOOL_DOMAIN::PCB,
                          [this]( const json& ) { summaryRuns++; return json{ { "footprints", 3 } }; } } );
        tools.Register( { "move_footprint", "Move", json::object(), true, TOOL_DOMAIN::PCB,
                          [this]( const json& ) { moveRuns++; return json{ { "ok", true } }; } } );
    }

    std::vector<std::string> types() const
    {
        std::vector<std::string> out;

        for( const json& e : events )
            out.push_back( e["type"] );

        return out;
    }

    bool has( const std::string& aType ) const
    {
        for( const json& e : events )
        {
            if( e["type"] == aType )
                return true;
        }

        return false;
    }

    FAKE_BACKEND    backend;
    TOOL_REGISTRY   tools;
    SYNC_DISPATCHER dispatcher;
    AGENT           agent;
    std::vector<json> events;
    int             summaryRuns = 0;
    int             moveRuns = 0;
};

/// \a aTurns finished exchanges: question, tool call, a long tool result, answer.
json longHistory( int aTurns, size_t aResultChars )
{
    json messages = json::array();

    for( int i = 0; i < aTurns; i++ )
    {
        std::string id = "c" + std::to_string( i );

        messages.push_back( { { "role", "user" }, { "content", json::array( { { { "type", "text" }, { "text", "question " + id } } } ) } } );
        messages.push_back( { { "role", "assistant" },
                              { "content", json::array( { { { "type", "tool_use" }, { "id", id },
                                                            { "name", "get_board_summary" }, { "input", json::object() } } } ) } } );
        messages.push_back( { { "role", "user" },
                              { "content", json::array( { { { "type", "tool_result" }, { "tool_use_id", id },
                                                            { "content", std::string( aResultChars, 'x' ) } } } ) } } );
        messages.push_back( textMessage( "answer " + id ) );
        messages.back().erase( "stop_reason" );
        messages.back().erase( "usage" );
    }

    return messages;
}


/// Messages start with the user, alternate, and every tool result follows the call it answers.
void checkPairing( const json& aMessages )
{
    BOOST_REQUIRE( !aMessages.empty() );
    BOOST_CHECK_EQUAL( aMessages[0]["role"], "user" );

    for( size_t i = 0; i < aMessages.size(); i++ )
    {
        if( i > 0 )
            BOOST_CHECK_NE( aMessages[i]["role"], aMessages[i - 1]["role"] );

        for( const json& block : aMessages[i]["content"] )
        {
            if( block["type"] != "tool_result" )
                continue;

            bool found = false;

            for( const json& call : aMessages[i - 1]["content"] )
                found |= call["type"] == "tool_use" && call["id"] == block["tool_use_id"];

            BOOST_CHECK_MESSAGE( found, "tool_result " << block["tool_use_id"] << " without its call" );
        }
    }
}

} // namespace


BOOST_FIXTURE_TEST_SUITE( AgentLoop, AGENT_FIXTURE )


BOOST_AUTO_TEST_CASE( UserMessageCarriesImages )
{
    backend.script = { { textMessage( "A resistor." ) } };

    agent.Run( "what is this?", AGENT_MODE::PLAN, { { "image/png", "QUJD" }, { "image/jpeg", "REVG" } } );

    json content = agent.Messages()[0]["content"];

    BOOST_REQUIRE_EQUAL( content.size(), 4u ); // text, two pictures, mode note
    BOOST_CHECK_EQUAL( content[0], ( json{ { "type", "text" }, { "text", "what is this?" } } ) );
    BOOST_CHECK_EQUAL( content[1], ( json{ { "type", "image" },
                                           { "source", { { "type", "base64" }, { "media_type", "image/png" }, { "data", "QUJD" } } } } ) );
    BOOST_CHECK_EQUAL( content[2]["source"]["media_type"], "image/jpeg" );

    // Sent as kept, apart from the cache breakpoint on the last block
    json sent = backend.requests[0]["messages"][0]["content"];
    sent.back().erase( "cache_control" );
    BOOST_CHECK_EQUAL( sent, content );
}


BOOST_AUTO_TEST_CASE( ImageWithoutTextHasNoEmptyTextBlock )
{
    backend.script = { { textMessage( "ok" ) } };

    agent.Run( "", AGENT_MODE::PLAN, { { "image/png", "QUJD" } } );

    BOOST_REQUIRE_EQUAL( agent.Messages()[0]["content"].size(), 2u ); // picture, mode note
    BOOST_CHECK_EQUAL( agent.Messages()[0]["content"][0]["type"], "image" );
}


BOOST_AUTO_TEST_CASE( ImageRejectedByModelSaysSo )
{
    backend.script = { { json(), "HTTP 400: unsupported content type: image" } };

    agent.Run( "look", AGENT_MODE::PLAN, { { "image/png", "QUJD" } } );

    BOOST_REQUIRE( has( "error" ) );
    BOOST_CHECK( events.back()["message"].get<std::string>().find( "read images" ) != std::string::npos );
    BOOST_CHECK( agent.Messages().empty() );

    // Without a picture the error is passed on unchanged
    backend.script = { { json(), "HTTP 400: bad" } };
    agent.Run( "look", AGENT_MODE::PLAN );
    BOOST_CHECK_EQUAL( events.back()["message"], "HTTP 400: bad" );
}


BOOST_AUTO_TEST_CASE( ToolRoundTrip )
{
    backend.script = { { toolUseMessage( "get_board_summary", json::object() ) },
                       { textMessage( "Three footprints." ) } };

    agent.Run( "what is on the board?", AGENT_MODE::MANUAL );

    BOOST_CHECK_EQUAL( summaryRuns, 1 );

    std::vector<std::string> expected = { "user", "usage", "tool_call", "tool_result", "checkpoint", "text", "usage", "done" };
    std::vector<std::string> actual = types();
    BOOST_CHECK_EQUAL_COLLECTIONS( actual.begin(), actual.end(), expected.begin(), expected.end() );

    // The second request carries the assistant tool_use and the user tool_result
    const json& msgs = backend.requests[1]["messages"];
    BOOST_REQUIRE_EQUAL( msgs.size(), 3u );
    BOOST_CHECK_EQUAL( msgs[1]["content"][0]["type"], "tool_use" );
    BOOST_CHECK_EQUAL( msgs[2]["content"][0]["type"], "tool_result" );
    BOOST_CHECK_EQUAL( msgs[2]["content"][0]["tool_use_id"], "t1" );
}


BOOST_AUTO_TEST_CASE( BackgroundToolSkipsUiDispatcher )
{
    PCBUDDY_TOOL search{ "search_parts", "Search", json::object(), false, TOOL_DOMAIN::ANY,
                       []( const json& ) { return json{ { "parts", 0 } }; } };
    search.background = true;
    tools.Register( search );

    backend.script = { { toolUseMessage( "search_parts", json::object() ) }, { textMessage( "None." ) } };
    agent.Run( "find a part", AGENT_MODE::MANUAL );

    BOOST_CHECK_EQUAL( dispatcher.runs, 0 );
    BOOST_CHECK( backend.requests[1].dump().find( "parts" ) != std::string::npos );
}


BOOST_AUTO_TEST_CASE( FinishCheckSendsFindingsBack )
{
    int checkRuns = 0;

    tools.Register( { "check_board", "Check", json::object(), false, TOOL_DOMAIN::PCB,
                      [&]( const json& ) { return json{ { "clean", ++checkRuns > 1 }, { "issue", "U1 on U2" } }; } } );
    tools.SetFinishCheck( "check_board" );

    // An edit, a finish with findings, a fix and a clean finish
    backend.script = { { toolUseMessage( "move_footprint", json::object() ) },
                       { textMessage( "Moved." ) },
                       { toolUseMessage( "move_footprint", json::object() ) },
                       { textMessage( "Fixed." ) } };

    agent.Run( "move it", AGENT_MODE::AUTO );

    BOOST_CHECK_EQUAL( checkRuns, 2 );
    BOOST_CHECK_EQUAL( backend.requests.size(), 4u );
    BOOST_CHECK( has( "notice" ) && has( "done" ) );
    BOOST_CHECK( backend.requests[2]["messages"].back().dump().find( "U1 on U2" ) != std::string::npos );
    checkPairing( agent.Messages() );
}


BOOST_AUTO_TEST_CASE( FinishCheckSkippedWithoutEdits )
{
    int checkRuns = 0;

    tools.Register( { "check_board", "Check", json::object(), false, TOOL_DOMAIN::PCB,
                      [&]( const json& ) { checkRuns++; return json{ { "clean", false } }; } } );
    tools.SetFinishCheck( "check_board" );

    backend.script = { { toolUseMessage( "get_board_summary", json::object() ) }, { textMessage( "Three." ) } };
    agent.Run( "what is there?", AGENT_MODE::AUTO );

    BOOST_CHECK_EQUAL( checkRuns, 0 );
    BOOST_CHECK_EQUAL( backend.requests.size(), 2u );
}


BOOST_AUTO_TEST_CASE( LongToolResultKeepsHeadAndTail )
{
    tools.Register( { "big", "Big", json::object(), false, TOOL_DOMAIN::PCB,
                      []( const json& ) { return json{ { "text", std::string( 20000, 'x' ) + "END" } }; } } );

    backend.script = { { toolUseMessage( "big", json::object() ) }, { textMessage( "ok" ) } };
    agent.Run( "go", AGENT_MODE::AUTO );

    std::string sent = backend.requests[1]["messages"][2]["content"][0]["content"];
    BOOST_CHECK_LT( sent.size(), 6000u );
    BOOST_CHECK( sent.find( "characters cut" ) != std::string::npos );
    BOOST_CHECK( sent.find( "END" ) != std::string::npos );
}


BOOST_AUTO_TEST_CASE( ThinkingDroppedAfterTheTurnItBelongsTo )
{
    json thought = { { "type", "thinking" }, { "thinking", "hmm" }, { "signature", "s" } };
    json first = textMessage( "One." );
    json call = toolUseMessage( "get_board_summary", json::object() );

    first["content"].insert( first["content"].begin(), thought );
    call["content"].insert( call["content"].begin(), thought );
    backend.script = { { first }, { call }, { textMessage( "Two." ) } };

    agent.Run( "first", AGENT_MODE::AUTO );
    agent.Run( "second", AGENT_MODE::AUTO );

    // The open tool loop keeps its thinking; the earlier turn's is gone
    const json& msgs = backend.requests[2]["messages"];
    BOOST_CHECK( msgs[1].dump().find( "thinking" ) == std::string::npos );
    BOOST_CHECK( msgs[3].dump().find( "thinking" ) != std::string::npos );
}


BOOST_AUTO_TEST_CASE( EveryModeSendsTheSameTools )
{
    // Same tools, so a mode switch keeps the cached prefix; the mode goes with the message instead
    backend.script = { { textMessage( "ok" ) }, { textMessage( "ok" ) } };

    agent.Run( "plan", AGENT_MODE::PLAN );
    agent.Run( "now do it", AGENT_MODE::AUTO );

    BOOST_REQUIRE_EQUAL( backend.requests.size(), 2u );
    BOOST_CHECK_EQUAL( backend.requests[0]["tools"], backend.requests[1]["tools"] );
    BOOST_CHECK_GT( backend.requests[0]["tools"].size(), 1u );

    const json& asked = backend.requests[0]["messages"][0]["content"];
    BOOST_CHECK_EQUAL( asked.back()["text"].get<std::string>().rfind( "[Mode: Plan.", 0 ), 0u );

    // The note is not shown as something the user typed
    auto shown = CHAT_STORE::Replay( agent.Messages() );
    BOOST_REQUIRE_GE( shown.size(), 1u );
    BOOST_CHECK_EQUAL( shown[0].second, "plan" );
    BOOST_CHECK( std::none_of( shown.begin(), shown.end(), []( const auto& s ) { return s.second.rfind( "[Mode", 0 ) == 0; } ) );
}


BOOST_AUTO_TEST_CASE( PlanModeRejectsEditCall )
{
    backend.script = { { toolUseMessage( "move_footprint", json::object() ) },
                       { textMessage( "sorry" ) } };

    agent.Run( "plan", AGENT_MODE::PLAN );

    BOOST_CHECK_EQUAL( moveRuns, 0 );

    const json& result = backend.requests[1]["messages"][2]["content"][0];
    BOOST_CHECK_EQUAL( result["type"], "tool_result" );
    BOOST_CHECK( result["is_error"] == true );
}


BOOST_AUTO_TEST_CASE( BatchRunsCallsInOrderAndStopsAtTheFirstError )
{
    json calls = json::array( { { { "tool", "move_footprint" } },
                                { { "tool", "get_board_summary" } },
                                { { "tool", "nope" } },
                                { { "tool", "move_footprint" } } } );

    backend.script = { { toolUseMessage( "batch", { { "calls", calls } } ) }, { textMessage( "done" ) } };

    agent.Run( "go", AGENT_MODE::AUTO );

    BOOST_CHECK_EQUAL( moveRuns, 1 );
    BOOST_CHECK_EQUAL( summaryRuns, 1 );

    const json& result = backend.requests[1]["messages"][2]["content"][0];
    BOOST_CHECK( result["is_error"] == true );

    json out = json::parse( result["content"].get<std::string>() );
    BOOST_CHECK_EQUAL( out["results"].size(), 3u );
    BOOST_CHECK_EQUAL( out["not_run"], 1 );
}


BOOST_AUTO_TEST_CASE( BatchKeepsPlanModeRules )
{
    json calls = json::array( { { { "tool", "move_footprint" } } } );

    backend.script = { { toolUseMessage( "batch", { { "calls", calls } } ) }, { textMessage( "sorry" ) } };

    agent.Run( "plan", AGENT_MODE::PLAN );

    BOOST_CHECK_EQUAL( moveRuns, 0 );
}


BOOST_AUTO_TEST_CASE( ScriptNeedsYolo )
{
    backend.script = { { toolUseMessage( "run_script", { { "code", "tool('move_footprint')" } } ) },
                       { textMessage( "sorry" ) } };

    agent.Run( "go", AGENT_MODE::AUTO );

    BOOST_CHECK_EQUAL( moveRuns, 0 );
    BOOST_CHECK( backend.requests[1]["messages"][2]["content"][0]["is_error"] == true );
}


#ifndef _WIN32
BOOST_AUTO_TEST_CASE( YoloScriptCallsToolsAndPrints )
{
    tools.SetYolo( true );

    std::string code = "for i in range(3):\n    tool('move_footprint')\n"
                       "print('seen', tool('get_board_summary')['footprints'])";

    backend.script = { { toolUseMessage( "run_script", { { "code", code } } ) },
                       { textMessage( "done" ) } };

    agent.Run( "go", AGENT_MODE::AUTO );

    BOOST_CHECK_EQUAL( moveRuns, 3 );

    const json& result = backend.requests[1]["messages"][2]["content"][0];
    BOOST_CHECK( !result.contains( "is_error" ) );
    BOOST_CHECK_EQUAL( result["content"], "seen 3\n" );
}


BOOST_AUTO_TEST_CASE( YoloScriptReportsItsFailure )
{
    tools.SetYolo( true );

    backend.script = { { toolUseMessage( "run_script", { { "code", "tool('nope')" } } ) },
                       { textMessage( "done" ) } };

    agent.Run( "go", AGENT_MODE::AUTO );

    const json& result = backend.requests[1]["messages"][2]["content"][0];
    BOOST_CHECK( result["is_error"] == true );
    BOOST_CHECK( result["content"].get<std::string>().find( "RuntimeError" ) != std::string::npos );
}
#endif


BOOST_AUTO_TEST_CASE( MaxTokensEmitsError )
{
    // Two cut-off replies are continued; the third ends the run
    backend.script = { { textMessage( "cut", "max_tokens", 32000 ) },
                       { textMessage( "cut", "max_tokens", 32000 ) },
                       { textMessage( "cut", "max_tokens", 32000 ) } };

    agent.Run( "write a lot", AGENT_MODE::MANUAL );

    BOOST_CHECK_EQUAL( backend.requests.size(), 3u );
    BOOST_CHECK( has( "error" ) );
    BOOST_CHECK( !has( "done" ) );

    for( const json& e : events )
    {
        if( e["type"] == "error" )
            BOOST_CHECK_NE( e["message"].get<std::string>().find( "32000" ), std::string::npos );
    }
}


BOOST_AUTO_TEST_CASE( CutOffReplyContinuesWithoutItsToolCall )
{
    json cut = toolUseMessage( "read_thing", json::object() );
    cut["content"].insert( cut["content"].begin(), json::object( { { "type", "text" }, { "text", "placing" } } ) );
    cut["stop_reason"] = "max_tokens";

    backend.script = { { cut }, { textMessage( "done" ) } };

    agent.Run( "place everything", AGENT_MODE::MANUAL );

    BOOST_CHECK( has( "done" ) );
    BOOST_CHECK( !has( "error" ) );
    BOOST_REQUIRE_EQUAL( backend.requests.size(), 2u );

    // The second request carries the kept text, no tool call, and the note to continue
    const json& sent = backend.requests[1]["messages"];
    const json& assistant = sent[sent.size() - 2];
    BOOST_CHECK_EQUAL( assistant["content"][0]["text"], "placing" );

    for( const json& block : assistant["content"] )
        BOOST_CHECK_NE( block["type"], "tool_use" );

    BOOST_CHECK_NE( sent.back()["content"][0]["text"].get<std::string>().find( "output limit" ), std::string::npos );
}


BOOST_AUTO_TEST_CASE( StreamEndingWithoutMessageIsAnError )
{
    REPLY empty;
    empty.message = json::object();
    backend.script = { empty, { textMessage( "again" ) } };

    agent.Run( "hello", AGENT_MODE::MANUAL );

    BOOST_CHECK( has( "error" ) );
    BOOST_CHECK( !has( "done" ) );

    // History stayed valid, so the next run works
    events.clear();
    agent.Run( "hello again", AGENT_MODE::MANUAL );
    BOOST_CHECK( has( "done" ) );
}


BOOST_AUTO_TEST_CASE( MalformedToolCallIsReportedNotThrown )
{
    json call = { { "role", "assistant" },
                  { "content", json::array( { { { "type", "tool_use" }, { "id", "t1" }, { "input", json::object() } } } ) },
                  { "stop_reason", "tool_use" } };
    backend.script = { { call } };

    BOOST_CHECK_NO_THROW( agent.Run( "go", AGENT_MODE::MANUAL ) );
    BOOST_CHECK( has( "error" ) );
}



BOOST_AUTO_TEST_CASE( ThinkingProgressThrottled )
{
    REPLY reply{ textMessage( "ok" ) };
    reply.thinkingChars = 5000;
    backend.script = { reply };

    agent.Run( "think", AGENT_MODE::MANUAL );

    int    count = 0;
    double last = -1;

    for( const json& e : events )
    {
        if( e["type"] != "thinking" )
            continue;

        count++;
        BOOST_CHECK_EQUAL( e["line"], "Checking the clearance" );
        BOOST_CHECK_GE( e["tokens"].get<double>(), last );
        last = e["tokens"].get<double>();
    }

    BOOST_CHECK_GE( count, 1 );
    BOOST_CHECK_LE( count, 13 );
}


BOOST_AUTO_TEST_CASE( StopMidStream )
{
    REPLY reply{ toolUseMessage( "get_board_summary", json::object() ) };
    reply.duringStream = [this]() { agent.Stop(); };
    backend.script = { reply };

    agent.Run( "go", AGENT_MODE::MANUAL );

    BOOST_CHECK( has( "stopped" ) );
    BOOST_CHECK( !has( "done" ) );

    // Only the user message remains; no tool_use without its tool_result
    json msgs = agent.Messages();
    BOOST_REQUIRE_EQUAL( msgs.size(), 1u );
    BOOST_CHECK_EQUAL( msgs[0]["role"], "user" );
}


BOOST_AUTO_TEST_CASE( BackendErrorKeepsAgentUsable )
{
    REPLY bad;
    bad.error = "401";
    backend.script = { bad, { textMessage( "hi" ) } };

    agent.Run( "first", AGENT_MODE::MANUAL );
    BOOST_CHECK( has( "error" ) );
    BOOST_CHECK_EQUAL( agent.Messages().size(), 0u );

    events.clear();
    agent.Run( "second", AGENT_MODE::MANUAL );
    BOOST_CHECK( has( "done" ) );
}


BOOST_AUTO_TEST_CASE( ToolExceptionReported )
{
    tools.Register( { "find", "Find", json::object(), false, TOOL_DOMAIN::PCB,
                      []( const json& ) -> json { throw TOOL_ERROR( "no footprint J9" ); } } );
    backend.script = { { toolUseMessage( "find", json::object() ) }, { textMessage( "ok" ) } };

    agent.Run( "find J9", AGENT_MODE::MANUAL );

    const json& result = backend.requests[1]["messages"][2]["content"][0];
    BOOST_CHECK( result["is_error"] == true );
    BOOST_CHECK_NE( result["content"].get<std::string>().find( "no footprint J9" ), std::string::npos );
    BOOST_CHECK( has( "done" ) );
}


BOOST_AUTO_TEST_CASE( UnknownToolNamesTheEditor )
{
    // Only the schematic editor is open; the model asks for a PCB tool
    tools.Unregister( TOOL_DOMAIN::PCB );
    tools.Register( { "add_symbol", "Add", json::object(), true, TOOL_DOMAIN::SCH,
                      []( const json& ) { return json::object(); } } );
    backend.script = { { toolUseMessage( "set_board_outline", json::object() ) }, { textMessage( "ok" ) } };

    agent.Run( "make the board", AGENT_MODE::AUTO );

    const json&  result = backend.requests[1]["messages"][2]["content"][0];
    std::string  text = result["content"].get<std::string>();

    BOOST_CHECK( result["is_error"] == true );
    BOOST_CHECK_NE( text.find( "Unknown tool: set_board_outline" ), std::string::npos );
    BOOST_CHECK_NE( text.find( "never report it as done" ), std::string::npos );
    BOOST_CHECK_NE( text.find( "schematic editor" ), std::string::npos );
    BOOST_CHECK_NE( text.find( "switch to the PCB editor" ), std::string::npos );
}


BOOST_AUTO_TEST_CASE( ConfirmToolAsksFirst )
{
    tools.RequireConfirm( "move_footprint" );
    std::vector<std::string> asked;
    agent.SetApprover( [&]( const std::string& aName, const json& ) { asked.push_back( aName ); return false; } );
    backend.script = { { toolUseMessage( "move_footprint", json::object() ) }, { textMessage( "ok" ) } };

    agent.Run( "move it", AGENT_MODE::MANUAL );

    BOOST_CHECK_EQUAL( moveRuns, 0 );
    BOOST_REQUIRE_EQUAL( asked.size(), 1u );
    BOOST_CHECK_EQUAL( asked[0], "move_footprint" );
    BOOST_CHECK( backend.requests[1]["messages"][2]["content"][0]["is_error"] == true );

    // Allowed: the tool runs.  A tool not marked confirm never asks.
    asked.clear();
    agent.SetApprover( [&]( const std::string& aName, const json& ) { asked.push_back( aName ); return true; } );
    backend.script = { { toolUseMessage( "move_footprint", json::object() ) }, { textMessage( "ok" ) },
                       { toolUseMessage( "get_board_summary", json::object() ) }, { textMessage( "ok" ) } };
    agent.Run( "move it", AGENT_MODE::MANUAL );
    agent.Run( "look", AGENT_MODE::MANUAL );

    BOOST_CHECK_EQUAL( moveRuns, 1 );
    BOOST_CHECK_EQUAL( asked.size(), 1u );
}


BOOST_AUTO_TEST_CASE( AutoModeNeverAsks )
{
    tools.RequireConfirm( "move_footprint" );
    std::vector<std::string> asked;
    agent.SetApprover( [&]( const std::string& aName, const json& ) { asked.push_back( aName ); return false; } );
    backend.script = { { toolUseMessage( "move_footprint", json::object() ) }, { textMessage( "ok" ) } };

    agent.Run( "move it", AGENT_MODE::AUTO );

    BOOST_CHECK( asked.empty() );
    BOOST_CHECK_EQUAL( moveRuns, 1 );

    // Unless the tool asks in Auto too
    tools.RequireConfirm( "move_footprint", true );
    backend.script = { { toolUseMessage( "move_footprint", json::object() ) }, { textMessage( "ok" ) } };
    agent.Run( "move it", AGENT_MODE::AUTO );

    BOOST_CHECK_EQUAL( asked.size(), 1u );
    BOOST_CHECK_EQUAL( moveRuns, 1 );
}


BOOST_AUTO_TEST_CASE( ApprovalAnswerAndCancel )
{
    TOOL_APPROVAL approval;
    bool          result = false;
    std::thread   asker( [&]() { result = approval.Ask( [] {} ); } );

    // Answer() is ignored until the question is open; retry until the asker has it
    for( int i = 0; i < 200 && asker.joinable(); i++ )
    {
        approval.Answer( true );
        std::this_thread::sleep_for( std::chrono::milliseconds( 5 ) );

        if( result )
            break;
    }

    asker.join();
    BOOST_CHECK( result );

    bool        second = true;
    std::thread waiter( [&]() { second = approval.Ask( [] {} ); } );
    std::this_thread::sleep_for( std::chrono::milliseconds( 50 ) );
    approval.Cancel();
    waiter.join();
    BOOST_CHECK( !second );
}


BOOST_AUTO_TEST_CASE( NoImagesSentWithoutVision )
{
    tools.Register( { "view_board", "View", json::object(), false, TOOL_DOMAIN::PCB,
                      []( const json& ) { return json{ { "ok", true }, { "_image", { { "media_type", "image/png" }, { "data", "QUJD" } } } }; } } );

    // A tool picture enters the history while the model can see, then the user switches model and pastes one
    backend.script = { { toolUseMessage( "view_board", json::object() ) }, { textMessage( "seen" ) },
                       { textMessage( "blind" ) } };

    agent.Run( "look", AGENT_MODE::PLAN );
    backend.vision = false;
    agent.Run( "and this", AGENT_MODE::PLAN, { { "image/png", "UEFTVEVE" } } );

    std::string sent = backend.requests.back()["messages"].dump();
    BOOST_CHECK( sent.find( "\"image\"" ) == std::string::npos );
    BOOST_CHECK( sent.find( "QUJD" ) == std::string::npos );
    BOOST_CHECK( sent.find( "UEFTVEVE" ) == std::string::npos );
    BOOST_CHECK( sent.find( "this model cannot read pictures" ) != std::string::npos );

    // The history keeps them, for a switch back
    std::string kept = agent.Messages().dump();
    BOOST_CHECK( kept.find( "QUJD" ) != std::string::npos );
    BOOST_CHECK( kept.find( "UEFTVEVE" ) != std::string::npos );
}


BOOST_AUTO_TEST_CASE( OnlyLastTwoImagesSent )
{
    tools.Register( { "view_board", "View", json::object(), false, TOOL_DOMAIN::PCB,
                      []( const json& ) { return json{ { "ok", true }, { "_image", { { "media_type", "image/png" }, { "data", "QUJD" } } } }; } } );

    backend.script = { { toolUseMessage( "view_board", json::object() ) },
                       { toolUseMessage( "view_board", json::object() ) },
                       { toolUseMessage( "view_board", json::object() ) },
                       { textMessage( "done" ) },
                       { textMessage( "ok" ) } };

    agent.Run( "look three times", AGENT_MODE::PLAN );

    auto count = []( const json& aMessages, const std::string& aType, const std::string& aText )
    {
        int n = 0;

        for( const json& message : aMessages )
        {
            for( const json& block : message["content"] )
            {
                if( block["type"] != "tool_result" || !block["content"].is_array() )
                    continue;

                for( const json& inner : block["content"] )
                    n += inner["type"] == aType && ( aText.empty() || inner.value( "text", "" ) == aText );
            }
        }

        return n;
    };

    // Inside the open tool loop nothing is swapped out: the thinking sent back depends on it staying the same
    const json& inLoop = backend.requests[3]["messages"];
    BOOST_CHECK_EQUAL( count( inLoop, "image", "" ), 3 );
    BOOST_CHECK_EQUAL( count( inLoop, "text", "[image from earlier, omitted]" ), 0 );
    checkPairing( inLoop );

    // Once the user writes again, the finished loop keeps only its last two
    agent.Run( "thanks", AGENT_MODE::PLAN );

    const json& nextTurn = backend.requests[4]["messages"];
    BOOST_CHECK_EQUAL( count( nextTurn, "image", "" ), 2 );
    BOOST_CHECK_EQUAL( count( nextTurn, "text", "[image from earlier, omitted]" ), 1 );
    checkPairing( nextTurn );

    // The history itself keeps every picture
    BOOST_CHECK_EQUAL( count( agent.Messages(), "image", "" ), 3 );
}


BOOST_AUTO_TEST_CASE( LongHistoryIsSummarized )
{
    agent.SetAutoCompact( 300000 );
    backend.window = 3000;
    agent.SetMessages( longHistory( 6, 3000 ) );

    backend.script = { { textMessage( "Board has 3 footprints; user wants 0.2 mm tracks." ) },
                       { textMessage( "ok" ) } };

    agent.Run( "next", AGENT_MODE::PLAN );

    BOOST_REQUIRE_EQUAL( backend.requests.size(), 2u );

    // The summary request ends with the instruction, after a user message
    const json& asked = backend.requests[0]["messages"];
    BOOST_CHECK( asked.back()["content"].back()["text"].get<std::string>().find( "summary" ) != std::string::npos );
    checkPairing( asked );

    // The real request opens with the summary and is shorter than the history
    const json& sent = backend.requests[1]["messages"];
    BOOST_CHECK( sent[0]["content"][0]["text"].get<std::string>().find( "0.2 mm tracks" ) != std::string::npos );
    BOOST_CHECK_LT( sent.size(), agent.Messages().size() - 1 );
    BOOST_CHECK_EQUAL( sent.back()["content"][0]["text"], "next" );
    checkPairing( sent );

    BOOST_CHECK( has( "notice" ) );
    BOOST_CHECK_EQUAL( agent.Messages().size(), 6u * 4 + 2 );

    // The next run reuses the summary instead of asking again while under the threshold
    backend.window = 1000000;
    backend.script = { { textMessage( "fine" ) } };
    agent.Run( "again", AGENT_MODE::PLAN );
    BOOST_REQUIRE_EQUAL( backend.requests.size(), 3u );
    BOOST_CHECK_EQUAL( backend.requests[2]["messages"][0]["content"][0]["text"], sent[0]["content"][0]["text"] );
}


BOOST_AUTO_TEST_CASE( ShortHistoryNotSummarized )
{
    agent.SetMessages( longHistory( 6, 3000 ) );
    backend.script = { { textMessage( "ok" ) } };

    agent.Run( "next", AGENT_MODE::PLAN );

    BOOST_REQUIRE_EQUAL( backend.requests.size(), 1u );
    BOOST_CHECK_EQUAL( backend.requests[0]["messages"].size(), 6u * 4 + 1 );
    BOOST_CHECK( !has( "notice" ) );

    // Nothing was cut either: well under the window
    BOOST_CHECK_EQUAL( backend.requests[0]["messages"][2]["content"][0]["content"].get<std::string>().size(), 3000u );
}


BOOST_AUTO_TEST_CASE( OldToolResultsCutNearTheWindow )
{
    // 6 results of 3000 chars is ~4700 tokens: over 60% of 7000 but, once cut, under 75%
    backend.window = 7000;
    agent.SetMessages( longHistory( 6, 3000 ) );
    backend.script = { { textMessage( "ok" ) } };

    agent.Run( "next", AGENT_MODE::PLAN );

    BOOST_REQUIRE_EQUAL( backend.requests.size(), 1u );
    const json& sent = backend.requests[0]["messages"];
    BOOST_CHECK_LT( sent[2]["content"][0]["content"].get<std::string>().size(), 500u );
    BOOST_CHECK_EQUAL( sent[sent.size() - 3]["content"][0]["content"].get<std::string>().size(), 3000u );
    checkPairing( sent );
}


/// The indices of the messages carrying a cache breakpoint, and \a aMessages without them.
std::vector<size_t> cacheBreakpoints( json& aMessages )
{
    std::vector<size_t> out;

    for( size_t i = 0; i < aMessages.size(); i++ )
    {
        for( json& block : aMessages[i]["content"] )
        {
            if( block.contains( "cache_control" ) )
            {
                out.push_back( i );
                block.erase( "cache_control" );
            }
        }
    }

    return out;
}


BOOST_AUTO_TEST_CASE( HistoryCarriesCacheBreakpoints )
{
    // Cut near the window, as in OldToolResultsCutNearTheWindow, so the cut moves on between the requests
    backend.window = 7000;
    agent.SetMessages( longHistory( 6, 3000 ) );
    backend.script = { { toolUseMessage( "get_board_summary", json::object() ) }, { textMessage( "ok" ) } };

    agent.Run( "next", AGENT_MODE::PLAN );

    BOOST_REQUIRE_EQUAL( backend.requests.size(), 2u );
    json first = backend.requests[0]["messages"];
    json second = backend.requests[1]["messages"];

    // The last message, and the newest user message old enough to be cut
    std::vector<size_t> marks = cacheBreakpoints( first );
    BOOST_REQUIRE_EQUAL( marks.size(), 2u );
    BOOST_CHECK_EQUAL( marks[1], first.size() - 1 );
    BOOST_CHECK_LT( marks[0] + 6, first.size() );
    BOOST_CHECK_EQUAL( first[marks[0]]["role"], "user" );
    BOOST_CHECK_EQUAL( cacheBreakpoints( second ).size(), 2u );

    // With the system prompt and the tools that is at most four
    BOOST_CHECK( backend.requests[0]["tools"].back().contains( "cache_control" ) );

    // The next request repeats everything up to the earlier breakpoint, so its cache entry is read
    BOOST_REQUIRE_GT( second.size(), marks[0] );

    for( size_t i = 0; i <= marks[0]; i++ )
        BOOST_CHECK_EQUAL( second[i], first[i] );

    // The history itself has no breakpoints
    json kept = agent.Messages();
    BOOST_CHECK( cacheBreakpoints( kept ).empty() );
}


BOOST_AUTO_TEST_CASE( HistoryOverTheWindowIsNeverSent )
{
    // A reopened chat of ~1M tokens: the summary request fails, the request must still fit
    backend.window = 1000000;
    // Long questions, which cutting old tool results does not shorten
    json history = longHistory( 60, 10 );

    for( size_t i = 0; i < history.size(); i += 4 )
        history[i]["content"][0]["text"] = std::string( 70000, 'q' );

    agent.SetMessages( history );
    backend.script = { { json(), "HTTP 400" }, { textMessage( "ok" ) } };

    agent.Run( "next", AGENT_MODE::PLAN );

    for( const json& request : backend.requests )
    {
        BOOST_CHECK_LT( request.dump().size() / 4, 1000000u );
        BOOST_CHECK( request["messages"][0]["role"] == "user" );
        checkPairing( request["messages"] );
    }
}


BOOST_AUTO_TEST_CASE( SummaryRestoresAfterReload )
{
    agent.SetAutoCompact( 300000 );
    backend.window = 3000;
    agent.SetMessages( longHistory( 6, 3000 ) );
    backend.script = { { textMessage( "Summary of the board." ) }, { textMessage( "ok" ) } };
    agent.Run( "next", AGENT_MODE::PLAN );

    json summary = agent.Summary();
    BOOST_REQUIRE( summary.is_object() );

    AGENT reopened( backend, tools, dispatcher, [&]( const json& ) {} );
    reopened.SetMessages( agent.Messages() );
    reopened.SetSummary( summary );
    BOOST_CHECK_EQUAL( reopened.Summary(), summary );

    // A summary that covers more than the chat holds is ignored
    reopened.SetMessages( longHistory( 1, 10 ) );
    reopened.SetSummary( summary );
    BOOST_CHECK( reopened.Summary().is_null() );
}


BOOST_AUTO_TEST_CASE( UsageAfterEveryModelCall )
{
    backend.window = 1000000;
    backend.script = { { toolUseMessage( "get_board_summary", json::object() ) }, { textMessage( "done" ) } };

    agent.Run( "go", AGENT_MODE::PLAN );

    int usage = 0;

    for( const json& e : events )
    {
        if( e["type"] == "usage" )
        {
            usage++;
            BOOST_CHECK_EQUAL( e["window"], 1000000 );
            BOOST_CHECK_EQUAL( e["compact_at"], 0 );
        }
    }

    BOOST_CHECK_EQUAL( usage, 2 );
}


BOOST_AUTO_TEST_CASE( ResultsCutBeforeAutoCompact )
{
    // ~255k tokens: far under a 1M window, but past 80% of the default 300k auto-compress point
    agent.SetAutoCompact( 300000 );
    backend.window = 1000000;
    agent.SetMessages( longHistory( 6, 170000 ) );
    backend.script = { { textMessage( "ok" ) } };

    agent.Run( "next", AGENT_MODE::PLAN );

    BOOST_REQUIRE_EQUAL( backend.requests.size(), 1u );
    const json& sent = backend.requests[0]["messages"];
    BOOST_CHECK_LT( sent[2]["content"][0]["content"].get<std::string>().size(), 500u );
    checkPairing( sent );
}


BOOST_AUTO_TEST_CASE( FeedbackMidRunGoesWithToolResults )
{
    int asked = 0;
    agent.SetFeedbackSource( [&]() { return asked++ == 0 ? std::string( "The user undid R1" ) : std::string(); } );
    backend.script = { { toolUseMessage( "get_board_summary", json::object() ) }, { textMessage( "done" ) } };

    agent.Run( "go", AGENT_MODE::PLAN );

    BOOST_REQUIRE_EQUAL( backend.requests.size(), 2u );
    const json& results = backend.requests[1]["messages"].back()["content"];
    BOOST_CHECK_EQUAL( results.front()["type"], "tool_result" );
    BOOST_CHECK_EQUAL( results.back()["type"], "text" );
    BOOST_CHECK_EQUAL( results.back()["text"], "The user undid R1" );
}


BOOST_AUTO_TEST_CASE( AutoCompactFollowsTheSetting )
{
    // ~9k tokens of history in a 1M window
    backend.window = 1000000;
    agent.SetMessages( longHistory( 6, 6000 ) );

    // Off: no summary call, however full
    agent.SetAutoCompact( 0 );
    backend.script = { { textMessage( "ok" ) } };
    agent.Run( "next", AGENT_MODE::PLAN );
    BOOST_CHECK_EQUAL( backend.requests.size(), 1u );
    BOOST_CHECK( agent.Summary().is_null() );

    // Set low: summarized before the turn
    agent.SetAutoCompact( 2000 );
    backend.requests.clear();
    backend.script = { { textMessage( "Summary of the board." ) }, { textMessage( "ok" ) } };
    agent.Run( "again", AGENT_MODE::PLAN );
    BOOST_CHECK_EQUAL( backend.requests.size(), 2u );
    BOOST_CHECK( agent.Summary().is_object() );
}


BOOST_AUTO_TEST_CASE( AutoCompactTrustsTheModelsCount )
{
    // The estimate stays far under the setting; the model says the request was over it
    backend.window = 1000000;
    agent.SetMessages( longHistory( 6, 6000 ) );
    agent.SetAutoCompact( 100000 );

    backend.script = { { textMessage( "ok", "end_turn", 120000 ) } };
    agent.Run( "next", AGENT_MODE::PLAN );
    BOOST_CHECK( agent.Summary().is_null() );

    backend.script = { { textMessage( "Summary of the board." ) }, { textMessage( "ok" ) } };
    agent.Run( "again", AGENT_MODE::PLAN );
    BOOST_CHECK( agent.Summary().is_object() );
}


BOOST_AUTO_TEST_SUITE_END()
