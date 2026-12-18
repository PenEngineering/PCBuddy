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

#include <pcbuddy/core/chat_store.h>
#include <pcbuddy/core/pcbuddy_session.h>

#include <filesystem>
#include <fstream>
#include <memory>


namespace
{

/// Fails every request, so a run ends with one "error" event and no network.
class FAILING_BACKEND : public LLM_BACKEND
{
public:
    bool Stream( const nlohmann::json&, LLM_EVENTS&, const std::atomic<bool>&, std::string& aError ) override
    {
        aError = "offline";
        return false;
    }
};


class OTHER_BACKEND : public LLM_BACKEND
{
public:
    bool Stream( const nlohmann::json&, LLM_EVENTS&, const std::atomic<bool>&, std::string& aError ) override
    {
        aError = "other";
        return false;
    }
};


/// Asks for one tool, then ends the turn once it has the result.
class CALLING_BACKEND : public LLM_BACKEND
{
public:
    explicit CALLING_BACKEND( std::string aTool ) : m_tool( std::move( aTool ) ) {}

    bool Stream( const nlohmann::json&, LLM_EVENTS& aEvents, const std::atomic<bool>&, std::string& ) override
    {
        nlohmann::json message;

        if( !m_asked )
        {
            m_asked = true;
            message = { { "role", "assistant" },
                        { "content", nlohmann::json::array( { { { "type", "tool_use" }, { "id", "t1" },
                                                                { "name", m_tool }, { "input", nlohmann::json::object() } } } ) },
                        { "stop_reason", "tool_use" },
                        { "usage", { { "output_tokens", 1 } } } };
        }
        else
        {
            message = { { "role", "assistant" },
                        { "content", nlohmann::json::array( { { { "type", "text" }, { "text", "ok" } } } ) },
                        { "stop_reason", "end_turn" },
                        { "usage", { { "output_tokens", 1 } } } };
        }

        aEvents.onDone( message );
        return true;
    }

private:
    std::string m_tool;
    bool        m_asked = false;
};


/// Runs a call at once and counts it, standing in for one editor's UI thread.
class COUNTING_DISPATCHER : public UI_DISPATCHER
{
public:
    nlohmann::json Run( std::function<nlohmann::json()> aFn, std::chrono::seconds ) override
    {
        calls++;
        return aFn();
    }

    void Cancel() override { cancelled++; }

    int calls = 0;
    int cancelled = 0;
};


nlohmann::json userSays( const std::string& aText )
{
    return nlohmann::json::array( { { { "role", "user" },
                                      { "content", nlohmann::json::array( { { { "type", "text" }, { "text", aText } } } ) } } } );
}


std::filesystem::path freshDir( const std::string& aName )
{
    std::filesystem::path dir = std::filesystem::temp_directory_path() / ( "pcbuddy_hist_" + aName );
    std::filesystem::remove_all( dir );
    return dir;
}


PCBUDDY_TOOL toolIn( TOOL_DOMAIN aDomain, const std::string& aName )
{
    PCBUDDY_TOOL tool;
    tool.name = aName;
    tool.description = aName;
    tool.inputSchema = nlohmann::json::parse( R"({"type":"object","properties":{}})" );
    tool.domain = aDomain;
    tool.run = []( const nlohmann::json& ) { return nlohmann::json::object(); };
    return tool;
}

} // namespace


BOOST_AUTO_TEST_SUITE( PCBuddySession )


BOOST_AUTO_TEST_CASE( SameProjectSameSession )
{
    auto a = PCBUDDY_SESSION::Get( "/proj/one" );
    auto b = PCBUDDY_SESSION::Get( "/proj/one" );

    BOOST_CHECK( a == b );
}


BOOST_AUTO_TEST_CASE( DifferentProjectsDifferentSessions )
{
    auto a = PCBUDDY_SESSION::Get( "/proj/one" );
    auto b = PCBUDDY_SESSION::Get( "/proj/two" );

    BOOST_CHECK( a != b );
}


BOOST_AUTO_TEST_CASE( SessionEndsWithItsLastEditor )
{
    {
        auto a = PCBUDDY_SESSION::Get( "/proj/three" );
        a->Tools().Register( toolIn( TOOL_DOMAIN::PCB, "pcb_thing" ) );
    }

    auto fresh = PCBUDDY_SESSION::Get( "/proj/three" );

    BOOST_CHECK( !fresh->Tools().Find( "pcb_thing" ) );
}


BOOST_AUTO_TEST_CASE( UnregisterOnFrameClose )
{
    auto s = PCBUDDY_SESSION::Get( "/proj/four" );
    s->Tools().Register( toolIn( TOOL_DOMAIN::PCB, "pcb_thing" ) );
    s->Tools().Register( toolIn( TOOL_DOMAIN::SCH, "sch_thing" ) );

    s->Tools().Unregister( TOOL_DOMAIN::PCB );

    BOOST_CHECK( !s->Tools().Find( "pcb_thing" ) );
    BOOST_CHECK( s->Tools().Find( "sch_thing" ) );
}


BOOST_AUTO_TEST_CASE( EverySubscriberSeesTheEvents )
{
    auto s = PCBUDDY_SESSION::Get( "/proj/five" );
    s->CreateAgent( std::make_unique<FAILING_BACKEND>(), "", "" );

    int pcbSaw = 0;
    int schSaw = 0;
    int pcb = s->Subscribe( [&]( const nlohmann::json& e ) { pcbSaw += e["type"] == "error"; } );
    s->Subscribe( [&]( const nlohmann::json& e ) { schSaw += e["type"] == "error"; } );

    s->Agent().Run( "hi", AGENT_MODE::PLAN );

    BOOST_CHECK_EQUAL( pcbSaw, 1 );
    BOOST_CHECK_EQUAL( schSaw, 1 );

    s->Unsubscribe( pcb );
    s->Agent().Run( "again", AGENT_MODE::PLAN );

    BOOST_CHECK_EQUAL( pcbSaw, 1 );
    BOOST_CHECK_EQUAL( schSaw, 2 );
}


BOOST_AUTO_TEST_CASE( ActiveRunLetsALateEditorJoin )
{
    auto s = PCBUDDY_SESSION::Get( "/proj/late" );
    s->CreateAgent( std::make_unique<FAILING_BACKEND>(), "", "" );

    std::optional<AGENT_MODE> during;
    s->Subscribe( [&]( const nlohmann::json& e ) { if( e["type"] == "user" ) during = s->ActiveRun(); } );

    BOOST_CHECK( !s->ActiveRun() );
    s->Agent().Run( "hi", AGENT_MODE::AUTO );

    BOOST_CHECK( during == AGENT_MODE::AUTO );
    BOOST_CHECK( !s->ActiveRun() );
}


BOOST_AUTO_TEST_CASE( SetBackendKeepsTheConversationAndUsesTheNewBackend )
{
    auto s = PCBUDDY_SESSION::Get( "/proj/six" );
    s->CreateAgent( std::make_unique<FAILING_BACKEND>(), "", "" );
    s->Agent().SetMessages( nlohmann::json::array( { { { "role", "user" }, { "content", "earlier" } } } ) );

    std::string error;
    s->Subscribe( [&]( const nlohmann::json& e ) { if( e["type"] == "error" ) error = e["message"]; } );

    s->SetBackend( std::make_unique<OTHER_BACKEND>() );
    s->Agent().Run( "hi", AGENT_MODE::PLAN );

    BOOST_CHECK_EQUAL( error, "other" );
    BOOST_CHECK_EQUAL( s->Agent().Messages()[0]["content"], "earlier" );
}


BOOST_AUTO_TEST_CASE( RewindChatKeepsTheFirstMessages )
{
    auto s = PCBUDDY_SESSION::Get( "/proj/rewind" );
    s->CreateAgent( std::make_unique<FAILING_BACKEND>(), "", "" );
    s->Agent().SetMessages( nlohmann::json::array( { { { "role", "user" } }, { { "role", "assistant" } }, { { "role", "user" } } } ) );

    s->RewindChat( 2 );
    BOOST_CHECK_EQUAL( s->Agent().Messages().size(), 2u );

    // Asking for more than there is changes nothing
    s->RewindChat( 5 );
    BOOST_CHECK_EQUAL( s->Agent().Messages().size(), 2u );
}


BOOST_AUTO_TEST_CASE( ToolCallsGoToTheEditorOfTheirDomain )
{
    auto s = PCBUDDY_SESSION::Get( "/proj/route" );
    COUNTING_DISPATCHER pcb;
    COUNTING_DISPATCHER sch;
    s->SetDispatcher( TOOL_DOMAIN::PCB, &pcb );
    s->SetDispatcher( TOOL_DOMAIN::SCH, &sch );
    s->Tools().Register( toolIn( TOOL_DOMAIN::SCH, "sch_thing" ) );
    s->CreateAgent( std::make_unique<CALLING_BACKEND>( "sch_thing" ), "", "" );

    s->Agent().Run( "change the schematic", AGENT_MODE::AUTO );

    BOOST_CHECK_EQUAL( sch.calls, 1 );
    BOOST_CHECK_EQUAL( pcb.calls, 0 );

    s->CancelDispatchers();
    BOOST_CHECK_EQUAL( pcb.cancelled, 1 );
    BOOST_CHECK_EQUAL( sch.cancelled, 1 );
}


BOOST_AUTO_TEST_CASE( ClosedEditorNamesItsDomainInTheError )
{
    auto s = PCBUDDY_SESSION::Get( "/proj/closed" );
    COUNTING_DISPATCHER pcb;
    s->SetDispatcher( TOOL_DOMAIN::PCB, &pcb );
    s->Tools().Register( toolIn( TOOL_DOMAIN::SCH, "sch_thing" ) );
    s->CreateAgent( std::make_unique<CALLING_BACKEND>( "sch_thing" ), "", "" );

    s->Agent().Run( "change the schematic", AGENT_MODE::AUTO );

    BOOST_CHECK_EQUAL( pcb.calls, 0 );
    BOOST_CHECK( s->Agent().Messages().back()["content"][0]["text"] == "ok" );

    bool told = false;

    for( const nlohmann::json& m : s->Agent().Messages() )
    {
        if( m["role"] == "user" && m["content"][0]["type"] == "tool_result" )
            told = m["content"][0]["content"].dump().find( "schematic editor is not open" ) != std::string::npos;
    }

    BOOST_CHECK( told );
}


BOOST_AUTO_TEST_CASE( ChatsAreKeptAsAHistory )
{
    std::filesystem::path dir = freshDir( "list" );
    auto                  s = PCBUDDY_SESSION::Get( "/proj/history" );

    // The single chat from before there was a history becomes the first entry
    std::filesystem::create_directories( dir );
    CHAT_STORE::Save( dir / "chat.json", userSays( "route the USB pair" ) );

    s->UseChats( dir );
    BOOST_REQUIRE_EQUAL( s->Chats().size(), 1u );
    BOOST_CHECK_EQUAL( s->Chats()[0].id, "earlier" );
    BOOST_CHECK_EQUAL( s->Chats()[0].title, "route the USB pair" );
    BOOST_CHECK_EQUAL( s->ActiveChatFile().stem().string(), "earlier" );

    // A new chat is a different file, and an empty one is not listed
    s->NewChat();
    BOOST_CHECK_NE( s->ActiveChatFile().stem().string(), "earlier" );
    BOOST_CHECK_EQUAL( s->Chats().size(), 1u );

    CHAT_STORE::Save( s->ActiveChatFile(), userSays( "check the LEDs" ) );
    BOOST_CHECK_EQUAL( s->Chats().size(), 2u );

    // Open the old one: its messages come back and it is the current chat
    nlohmann::json messages = s->OpenChat( "earlier" );
    BOOST_CHECK_EQUAL( CHAT_STORE::Replay( messages ).at( 0 ).second, "route the USB pair" );
    BOOST_CHECK_EQUAL( s->ActiveChatFile().stem().string(), "earlier" );

    // The id comes from the page: it must be a file name and nothing else
    BOOST_CHECK( s->OpenChat( "../../etc/passwd" ).is_null() );
    BOOST_CHECK( s->OpenChat( "missing" ).is_null() );

    // Deleting the current chat leaves the other and starts a fresh one
    s->DeleteChat( "earlier" );
    BOOST_CHECK_EQUAL( s->Chats().size(), 1u );
    BOOST_CHECK_NE( s->ActiveChatFile().stem().string(), "earlier" );

    std::filesystem::remove_all( dir );
}


BOOST_AUTO_TEST_CASE( ReplayShowsWhatWasSaidAndDone )
{
    nlohmann::json messages = nlohmann::json::array(
            { { { "role", "user" }, { "content", nlohmann::json::array( { { { "type", "text" }, { "text", "hi" } } } ) } },
              { { "role", "assistant" },
                { "content", nlohmann::json::array( { { { "type", "text" }, { "text", "looking" } },
                                                      { { "type", "tool_use" }, { "name", "run_drc" } } } ) } },
              { { "role", "user" },
                { "content", nlohmann::json::array( { { { "type", "tool_result" }, { "content", "ok" } } } ) } } } );

    auto shown = CHAT_STORE::Replay( messages );

    BOOST_REQUIRE_EQUAL( shown.size(), 3u );
    BOOST_CHECK( shown[0] == std::make_pair( std::string( "user" ), std::string( "hi" ) ) );
    BOOST_CHECK( shown[1] == std::make_pair( std::string( "text" ), std::string( "looking" ) ) );
    BOOST_CHECK( shown[2] == std::make_pair( std::string( "tool" ), std::string( "run_drc" ) ) );
    BOOST_CHECK( CHAT_STORE::Replay( nlohmann::json::parse( "[1,{\"content\":5}]" ) ).empty() );
}


BOOST_AUTO_TEST_CASE( ProjectRulesAndSavedPrompts )
{
    std::filesystem::path dir = freshDir( "rules" );
    std::filesystem::create_directories( dir / ".pcbuddy" / "prompts" );

    auto s = PCBUDDY_SESSION::Get( "/proj/rules" );
    s->UseChats( dir / ".pcbuddy" );
    BOOST_CHECK( s->ProjectRules().empty() );

    { std::ofstream( dir / "PCBUDDY.md" ) << "Use 0.2 mm clearance"; }
    { std::ofstream( dir / ".pcbuddy" / "prompts" / "review.md" ) << "Review the power nets"; }

    BOOST_CHECK_EQUAL( s->ProjectRules(), "Use 0.2 mm clearance" );
    BOOST_CHECK_EQUAL( s->ExpandPrompt( "/review" ), "Review the power nets" );
    BOOST_CHECK_EQUAL( s->ExpandPrompt( "/review the 3V3 rail" ), "Review the power nets\n\nthe 3V3 rail" );
    BOOST_CHECK_EQUAL( s->ExpandPrompt( "/nothere x" ), "/nothere x" );
    BOOST_CHECK_EQUAL( s->ExpandPrompt( "/../PCBUDDY x" ), "/../PCBUDDY x" );
    BOOST_CHECK_EQUAL( s->ExpandPrompt( "plain" ), "plain" );

    std::filesystem::remove_all( dir );
}


BOOST_AUTO_TEST_CASE( SelectionBlockIsNotShownBackAsWhatWasTyped )
{
    auto messages = userSays( std::string( "move this" ) + CHAT_STORE::SELECTION_MARKER + " selected:\n- FOOTPRINT id=1" );

    BOOST_CHECK_EQUAL( CHAT_STORE::Replay( messages ).at( 0 ).second, "move this" );
    BOOST_CHECK_EQUAL( CHAT_STORE::Title( messages ), "move this" );
}


BOOST_AUTO_TEST_SUITE_END()
