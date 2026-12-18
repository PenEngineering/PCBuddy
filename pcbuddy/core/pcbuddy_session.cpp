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



#include <pcbuddy/core/pcbuddy_session.h>

#include <pcbuddy/core/chat_store.h>

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <fstream>
#include <iterator>
#include <stdexcept>
#include <vector>


/// Hands tool calls to whichever editor is currently set, so the agent outlives any one editor.
class PCBUDDY_SESSION::FORWARDER : public UI_DISPATCHER
{
public:
    explicit FORWARDER( PCBUDDY_SESSION& aSession ) : m_session( aSession ) {}

    nlohmann::json Run( std::function<nlohmann::json()> aFn, std::chrono::seconds aTimeout ) override
    {
        return RunFor( TOOL_DOMAIN::ANY, std::move( aFn ), aTimeout );
    }

    nlohmann::json RunFor( TOOL_DOMAIN aDomain, std::function<nlohmann::json()> aFn,
                           std::chrono::seconds aTimeout ) override
    {
        UI_DISPATCHER* target = nullptr;

        {
            std::lock_guard<std::mutex> lock( m_session.m_mutex );
            auto                        it = m_session.m_dispatchers.find( aDomain );

            // A tool for no particular editor runs on whichever is open
            if( it != m_session.m_dispatchers.end() )
                target = it->second;
            else if( aDomain == TOOL_DOMAIN::ANY && !m_session.m_dispatchers.empty() )
                target = m_session.m_dispatchers.begin()->second;
        }

        if( !target )
        {
            throw std::runtime_error( aDomain == TOOL_DOMAIN::SCH ? "the schematic editor is not open; ask the user to open it or call open_schematic"
                                      : aDomain == TOOL_DOMAIN::PCB ? "the PCB editor is not open; ask the user to open it"
                                                                    : "no editor is open for this project" );
        }

        return target->Run( std::move( aFn ), aTimeout );
    }

private:
    PCBUDDY_SESSION& m_session;
};


namespace
{
std::mutex                                       g_registryMutex;
std::map<std::string, std::weak_ptr<PCBUDDY_SESSION>> g_sessions;
} // namespace


std::shared_ptr<PCBUDDY_SESSION> PCBUDDY_SESSION::Get( const std::string& aProjectPath )
{
    std::lock_guard<std::mutex> lock( g_registryMutex );

    if( std::shared_ptr<PCBUDDY_SESSION> existing = g_sessions[aProjectPath].lock() )
        return existing;

    // The constructor is private, so make_shared cannot be used
    std::shared_ptr<PCBUDDY_SESSION> session( new PCBUDDY_SESSION );
    session->m_forwarder = std::make_unique<FORWARDER>( *session );
    g_sessions[aProjectPath] = session;
    return session;
}


PCBUDDY_SESSION::~PCBUDDY_SESSION()
{
    // Stop a run still in flight before the agent and its backend go
    if( m_agent )
        m_agent->Stop();
}


namespace
{
/// A file name that is not taken, from the time: chat-20261202-181530.json
std::filesystem::path freshChatFile( const std::filesystem::path& aDir )
{
    std::time_t now = std::time( nullptr );
    char        stamp[32];
    std::strftime( stamp, sizeof( stamp ), "%Y%m%d-%H%M%S", std::localtime( &now ) );

    std::filesystem::path file = aDir / ( std::string( "chat-" ) + stamp + ".json" );

    for( int n = 2; std::filesystem::exists( file ); ++n )
        file = aDir / ( std::string( "chat-" ) + stamp + "-" + std::to_string( n ) + ".json" );

    return file;
}


/// Beside a chat file, the summary of its oldest messages: chat-20261202-181530.summary
std::filesystem::path summaryFile( const std::filesystem::path& aChat )
{
    std::filesystem::path file = aChat;
    return file.replace_extension( ".summary" );
}


/// Beside a chat file, the provider's last token report: chat-20261202-181530.usage
std::filesystem::path usageFile( const std::filesystem::path& aChat )
{
    std::filesystem::path file = aChat;
    return file.replace_extension( ".usage" );
}


std::time_t modified( const std::filesystem::path& aFile )
{
    std::error_code ec;
    auto            then = std::filesystem::last_write_time( aFile, ec );

    if( ec )
        return 0;

    // file_clock to system_clock without C++20's clock_cast
    // The cast is for libc++, whose file_clock is finer than its system_clock
    auto age = std::chrono::duration_cast<std::chrono::system_clock::duration>( then - decltype( then )::clock::now() );

    return std::chrono::system_clock::to_time_t( std::chrono::system_clock::now() + age );
}


/// A chat id comes from the page, so it must be a bare file name.
bool validId( const std::string& aId )
{
    return !aId.empty() && aId.find_first_of( "/\\" ) == std::string::npos && aId.find( ".." ) == std::string::npos;
}
} // namespace


void PCBUDDY_SESSION::UseChats( const std::filesystem::path& aDataDir )
{
    if( !m_chatDir.empty() )
        return;

    m_chatDir = aDataDir / "chats";

    std::error_code ec;
    std::filesystem::create_directories( m_chatDir, ec );

    std::filesystem::path legacy = aDataDir / "chat.json";
    std::filesystem::path earlier = m_chatDir / "earlier.json";

    if( std::filesystem::exists( legacy, ec ) && !std::filesystem::exists( earlier, ec ) )
        std::filesystem::rename( legacy, earlier, ec );

    std::vector<CHAT_INFO> saved = Chats();
    m_chatFile = saved.empty() ? freshChatFile( m_chatDir ) : m_chatDir / ( saved.front().id + ".json" );
}


namespace
{
std::string slurp( const std::filesystem::path& aFile )
{
    std::ifstream in( aFile, std::ios::binary );
    return std::string( std::istreambuf_iterator<char>( in ), std::istreambuf_iterator<char>() );
}
} // namespace


void PCBUDDY_SESSION::UseMcp( const std::filesystem::path& aDataDir )
{
    if( m_mcpStarted )
        return;

    m_mcpStarted = true;

    std::filesystem::path user;

    if( const char* xdg = std::getenv( "XDG_CONFIG_HOME" ); xdg && *xdg )
        user = std::filesystem::path( xdg ) / "pcbuddy" / "mcp.json";
    else if( const char* home = std::getenv( "HOME" ); home && *home )
        user = std::filesystem::path( home ) / ".config" / "pcbuddy" / "mcp.json";

    // The project's own mcp.json runs only if the user trusted that project in their file
    m_mcp = RegisterMcpTools( m_tools, ReadMcpConfig( McpConfigFiles( user, aDataDir ) ) );
}


std::string PCBUDDY_SESSION::ProjectRules() const
{
    return m_chatDir.empty() ? std::string() : slurp( m_chatDir.parent_path().parent_path() / "PCBUDDY.md" );
}


std::string PCBUDDY_SESSION::ExpandPrompt( const std::string& aText ) const
{
    if( m_chatDir.empty() || aText.size() < 2 || aText[0] != '/' )
        return aText;

    size_t      space = aText.find_first_of( " \n" );
    std::string name = aText.substr( 1, space == std::string::npos ? std::string::npos : space - 1 );

    if( !validId( name ) )
        return aText;

    std::string body = slurp( m_chatDir.parent_path() / "prompts" / ( name + ".md" ) );

    if( body.empty() )
        return aText;

    std::string rest = space == std::string::npos ? std::string() : aText.substr( space + 1 );
    return rest.empty() ? body : body + "\n\n" + rest;
}


std::vector<PCBUDDY_SESSION::CHAT_INFO> PCBUDDY_SESSION::Chats() const
{
    std::vector<CHAT_INFO> chats;

    if( m_chatDir.empty() )
        return chats;

    std::error_code ec;

    for( const auto& entry : std::filesystem::directory_iterator( m_chatDir, ec ) )
    {
        if( entry.path().extension() != ".json" )
            continue;

        std::string title = CHAT_STORE::Title( CHAT_STORE::Load( entry.path() ) );

        if( !title.empty() )
            chats.push_back( { entry.path().stem().string(), title, modified( entry.path() ) } );
    }

    std::sort( chats.begin(), chats.end(), []( const CHAT_INFO& a, const CHAT_INFO& b ) { return a.when > b.when; } );
    return chats;
}


void PCBUDDY_SESSION::NewChat()
{
    if( m_chatDir.empty() )
        return;

    m_chatFile = freshChatFile( m_chatDir );

    if( m_agent )
        m_agent->SetMessages( nlohmann::json::array() );
}


nlohmann::json PCBUDDY_SESSION::OpenChat( const std::string& aId )
{
    if( m_chatDir.empty() || !validId( aId ) )
        return nullptr;

    std::filesystem::path file = m_chatDir / ( aId + ".json" );
    std::error_code       ec;

    if( !std::filesystem::exists( file, ec ) )
        return nullptr;

    nlohmann::json messages = CHAT_STORE::Load( file );
    m_chatFile = file;

    if( m_agent )
    {
        m_agent->SetMessages( messages );
        loadSummary();
    }

    return messages;
}


void PCBUDDY_SESSION::DeleteChat( const std::string& aId )
{
    if( m_chatDir.empty() || !validId( aId ) )
        return;

    std::filesystem::path file = m_chatDir / ( aId + ".json" );
    std::error_code       ec;
    std::filesystem::remove( file, ec );
    std::filesystem::remove( summaryFile( file ), ec );
    std::filesystem::remove( usageFile( file ), ec );

    if( file == m_chatFile )
        NewChat();
}


void PCBUDDY_SESSION::SaveUsage( const std::string& aUsage ) const
{
    if( m_chatFile.empty() )
        return;

    std::error_code ec;
    std::filesystem::create_directories( m_chatFile.parent_path(), ec );
    std::ofstream( usageFile( m_chatFile ), std::ios::binary | std::ios::trunc ) << aUsage;
}


std::string PCBUDDY_SESSION::Usage() const
{
    std::ifstream in( usageFile( m_chatFile ), std::ios::binary );
    std::string   saved;

    if( in && std::getline( in, saved ) && !saved.empty() )
        return saved;

    nlohmann::json messages = CHAT_STORE::DropLargeImages( CHAT_STORE::Load( m_chatFile ) );

    if( !messages.is_array() || messages.empty() )
        return std::string();

    // About four characters to a token
    return std::to_string( messages.dump().size() / 4 ) + "/0/0/e";
}


std::string PCBUDDY_SESSION::CreateAgent( std::unique_ptr<LLM_BACKEND> aBackend, const std::string& aSystemPrompt,
                                        const std::filesystem::path& aChatFile )
{
    m_backend = std::move( aBackend );
    m_chatFile = aChatFile;
    m_systemPrompt = aSystemPrompt;
    makeAgent();

    std::string warning;
    m_agent->SetMessages( CHAT_STORE::Load( m_chatFile, &warning ) );
    loadSummary();
    return warning;
}


void PCBUDDY_SESSION::saveSummary()
{
    if( m_chatFile.empty() || !m_agent )
        return;

    nlohmann::json        summary = m_agent->Summary();
    std::filesystem::path file = summaryFile( m_chatFile );
    std::error_code       ec;

    if( summary.is_null() )
    {
        std::filesystem::remove( file, ec );
        return;
    }

    std::ofstream( file, std::ios::binary | std::ios::trunc ) << summary.dump();
}


void PCBUDDY_SESSION::loadSummary()
{
    std::ifstream in( summaryFile( m_chatFile ), std::ios::binary );

    if( in && m_agent )
        m_agent->SetSummary( nlohmann::json::parse( in, nullptr, false ) );
}


void PCBUDDY_SESSION::makeAgent()
{
    m_agent = std::make_unique<AGENT>( *m_backend, m_tools, *m_forwarder,
                                       [this]( const nlohmann::json& aEvent )
                                       {
                                           const std::string type = aEvent.value( "type", "" );

                                           if( type == "done" || type == "stopped" || type == "checkpoint" )
                                           {
                                               CHAT_STORE::Save( m_chatFile, m_agent->Messages() );
                                               saveSummary();
                                           }

                                           publish( aEvent );
                                       } );
    m_agent->SetSystemPrompt( m_systemPrompt );
    m_agent->SetFeedbackSource( [this]() { return TakeFeedback(); } );
    m_agent->SetApprover(
            [this]( const std::string& aName, const nlohmann::json& aInput )
            {
                return m_approval.Ask( [&]()
                                       { publish( { { "type", "ask" }, { "name", aName }, { "input", aInput } } ); } );
            } );
}


void PCBUDDY_SESSION::RewindChat( size_t aCount )
{
    if( !m_agent )
        return;

    nlohmann::json messages = m_agent->Messages();

    if( aCount >= messages.size() )
        return;

    nlohmann::json kept = nlohmann::json::array();

    for( size_t i = 0; i < aCount; i++ )
        kept.push_back( messages[i] );

    nlohmann::json summary = m_agent->Summary();
    m_agent->SetMessages( kept );
    m_agent->SetSummary( summary ); // dropped if it covered what was rewound
    CHAT_STORE::Save( m_chatFile, kept );
    saveSummary();
}


void PCBUDDY_SESSION::SetBackend( std::unique_ptr<LLM_BACKEND> aBackend )
{
    if( !m_agent )
        return;

    // The agent holds a reference to its backend, so it is rebuilt around the new one
    nlohmann::json messages = m_agent->Messages();
    nlohmann::json summary = m_agent->Summary();

    m_agent.reset();
    m_backend = std::move( aBackend );
    makeAgent();
    m_agent->SetMessages( messages );
    m_agent->SetSummary( summary );
}


int PCBUDDY_SESSION::Subscribe( AGENT_EVENT_SINK aSink )
{
    std::lock_guard<std::mutex> lock( m_mutex );
    int                         handle = m_nextHandle++;
    m_sinks[handle] = std::move( aSink );
    return handle;
}


void PCBUDDY_SESSION::Unsubscribe( int aHandle )
{
    std::lock_guard<std::mutex> lock( m_mutex );
    m_sinks.erase( aHandle );
}


void PCBUDDY_SESSION::SetDispatcher( TOOL_DOMAIN aDomain, UI_DISPATCHER* aDispatcher )
{
    std::lock_guard<std::mutex> lock( m_mutex );
    m_dispatchers[aDomain] = aDispatcher;
}


void PCBUDDY_SESSION::ClearDispatcher( UI_DISPATCHER* aDispatcher )
{
    std::lock_guard<std::mutex> lock( m_mutex );

    for( auto it = m_dispatchers.begin(); it != m_dispatchers.end(); )
        it = ( it->second == aDispatcher ) ? m_dispatchers.erase( it ) : std::next( it );
}


void PCBUDDY_SESSION::CancelDispatchers()
{
    std::vector<UI_DISPATCHER*> all;

    {
        std::lock_guard<std::mutex> lock( m_mutex );

        for( const auto& [domain, dispatcher] : m_dispatchers )
            all.push_back( dispatcher );
    }

    for( UI_DISPATCHER* dispatcher : all )
        dispatcher->Cancel();
}


void PCBUDDY_SESSION::ResetDispatchers()
{
    std::vector<UI_DISPATCHER*> all;

    {
        std::lock_guard<std::mutex> lock( m_mutex );

        for( const auto& [domain, dispatcher] : m_dispatchers )
            all.push_back( dispatcher );
    }

    for( UI_DISPATCHER* dispatcher : all )
        dispatcher->Reset();
}


void PCBUDDY_SESSION::publish( const nlohmann::json& aEvent )
{
    std::vector<AGENT_EVENT_SINK> sinks;
    std::string                   type = aEvent.value( "type", "" );

    if( type == "user" )
        m_activeRun = aEvent.value( "mode", 0 );
    else if( type == "done" || type == "stopped" || type == "error" )
        m_activeRun = -1;

    {
        std::lock_guard<std::mutex> lock( m_mutex );

        for( const auto& [handle, sink] : m_sinks )
            sinks.push_back( sink );
    }

    for( const AGENT_EVENT_SINK& sink : sinks )
        sink( aEvent );
}
