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

#include <pcbuddy/core/mcp_client.h>

#include <wx/log.h>

#include <cstring>
#include <fstream>
#include <stdexcept>

#ifndef _WIN32
#include <csignal>
#include <fcntl.h>
#include <spawn.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <unistd.h>

#ifdef __APPLE__
#include <crt_externs.h>
#define environ ( *_NSGetEnviron() ) // a dylib cannot link to environ
#else
extern char** environ;
#endif

#ifndef MSG_NOSIGNAL
#define MSG_NOSIGNAL 0 // macOS: SO_NOSIGPIPE is set on the socket instead
#endif
#endif


namespace
{
const char* PROTOCOL_VERSION = "2025-06-18";

/// How long a request to a server may take: the handshake blocks the editor opening, a call the UI
const std::chrono::milliseconds REQUEST_TIMEOUT( 30000 );


/// Tool names the API accepts: [a-zA-Z0-9_-], at most 64 characters
std::string toolName( const std::string& aServer, const std::string& aTool )
{
    std::string name = aServer + "__" + aTool;

    for( char& c : name )
    {
        if( !isalnum( static_cast<unsigned char>( c ) ) && c != '_' && c != '-' )
            c = '_';
    }

    return name.substr( 0, 64 );
}
} // namespace


std::vector<std::filesystem::path> McpConfigFiles( const std::filesystem::path& aUserFile,
                                                  const std::filesystem::path& aDataDir )
{
    std::vector<std::filesystem::path> files = { aUserFile };
    std::ifstream                      in( aUserFile );
    nlohmann::json                     config = in ? nlohmann::json::parse( in, nullptr, false ) : nlohmann::json();

    if( aDataDir.empty() || !config.is_object() || !config.contains( "trustedProjects" )
        || !config["trustedProjects"].is_array() )
    {
        return files;
    }

    std::error_code       ec;
    std::filesystem::path project = std::filesystem::weakly_canonical( aDataDir.parent_path(), ec );

    for( const nlohmann::json& entry : config["trustedProjects"] )
    {
        if( entry.is_string() && std::filesystem::weakly_canonical( entry.get<std::string>(), ec ) == project )
        {
            files.push_back( aDataDir / "mcp.json" );
            break;
        }
    }

    return files;
}


std::vector<MCP_SERVER_SPEC> ReadMcpConfig( const std::vector<std::filesystem::path>& aFiles )
{
    std::map<std::string, MCP_SERVER_SPEC> servers;

    for( const std::filesystem::path& file : aFiles )
    {
        std::ifstream in( file );

        if( !in )
            continue;

        nlohmann::json config = nlohmann::json::parse( in, nullptr, false );

        if( !config.is_object() || !config.contains( "mcpServers" ) || !config["mcpServers"].is_object() )
        {
            wxLogTrace( "PCBUDDY_MCP", "%s is not an mcp.json file", file.string() );
            continue;
        }

        for( const auto& [name, entry] : config["mcpServers"].items() )
        {
            if( !entry.is_object() || !entry.contains( "command" ) || !entry["command"].is_string() )
                continue;

            MCP_SERVER_SPEC spec;
            spec.name = name;
            spec.argv.push_back( entry["command"].get<std::string>() );

            if( entry.contains( "args" ) && entry["args"].is_array() )
            {
                for( const nlohmann::json& arg : entry["args"] )
                {
                    if( arg.is_string() )
                        spec.argv.push_back( arg.get<std::string>() );
                }
            }

            if( entry.contains( "env" ) && entry["env"].is_object() )
            {
                for( const auto& [key, value] : entry["env"].items() )
                {
                    if( value.is_string() )
                        spec.env[key] = value.get<std::string>();
                }
            }

            servers[name] = std::move( spec );
        }
    }

    std::vector<MCP_SERVER_SPEC> result;

    for( auto& [name, spec] : servers )
        result.push_back( std::move( spec ) );

    return result;
}


MCP_CLIENT::MCP_CLIENT( MCP_SERVER_SPEC aSpec, std::chrono::milliseconds aTimeout ) :
        m_spec( std::move( aSpec ) ),
        m_timeout( aTimeout )
{
}


MCP_CLIENT::~MCP_CLIENT()
{
#ifndef _WIN32
    // Ending our side of the socket wakes the reader; the server's whole process group goes with it
    if( m_fd >= 0 )
        shutdown( m_fd, SHUT_RDWR );

    if( m_pid > 0 )
    {
        kill( -m_pid, SIGTERM );

        int status = 0;

        for( int i = 0; i < 50 && waitpid( m_pid, &status, WNOHANG ) == 0; ++i )
            std::this_thread::sleep_for( std::chrono::milliseconds( 10 ) );

        if( waitpid( m_pid, &status, WNOHANG ) == 0 )
        {
            kill( -m_pid, SIGKILL );
            waitpid( m_pid, &status, 0 );
        }
    }

    if( m_reader.joinable() )
        m_reader.join();

    if( m_fd >= 0 )
        close( m_fd );
#endif
}


void MCP_CLIENT::Start()
{
#ifdef _WIN32
    throw std::runtime_error( "MCP servers are not supported on Windows yet" );
#else
    int fds[2];

#ifdef SOCK_CLOEXEC
    if( socketpair( AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0, fds ) != 0 )
        throw std::runtime_error( std::string( "socketpair: " ) + strerror( errno ) );
#else
    if( socketpair( AF_UNIX, SOCK_STREAM, 0, fds ) != 0 )
        throw std::runtime_error( std::string( "socketpair: " ) + strerror( errno ) );

    fcntl( fds[0], F_SETFD, FD_CLOEXEC );
    fcntl( fds[1], F_SETFD, FD_CLOEXEC );

    int on = 1;
    setsockopt( fds[0], SOL_SOCKET, SO_NOSIGPIPE, &on, sizeof( on ) );
#endif

    // The inherited environment with the configured values on top
    std::map<std::string, std::string> env;

    for( char** e = environ; *e; ++e )
    {
        std::string entry( *e );
        size_t      eq = entry.find( '=' );

        if( eq != std::string::npos )
            env[entry.substr( 0, eq )] = entry.substr( eq + 1 );
    }

    for( const auto& [key, value] : m_spec.env )
        env[key] = value;

    std::vector<std::string> envStrings;

    for( const auto& [key, value] : env )
        envStrings.push_back( key + "=" + value );

    std::vector<char*> envp;

    for( std::string& s : envStrings )
        envp.push_back( s.data() );

    envp.push_back( nullptr );

    std::vector<char*> argv;

    for( std::string& s : m_spec.argv )
        argv.push_back( s.data() );

    argv.push_back( nullptr );

    posix_spawn_file_actions_t actions;
    posix_spawn_file_actions_init( &actions );
    posix_spawn_file_actions_adddup2( &actions, fds[1], 0 );
    posix_spawn_file_actions_adddup2( &actions, fds[1], 1 );
    posix_spawn_file_actions_addopen( &actions, 2, "/dev/null", O_WRONLY, 0 );

    // Its own process group, so a launcher (npx, uvx) is killed together with the server it starts
    posix_spawnattr_t attr;
    posix_spawnattr_init( &attr );
    posix_spawnattr_setflags( &attr, POSIX_SPAWN_SETPGROUP );
    posix_spawnattr_setpgroup( &attr, 0 );

    pid_t pid = 0;
    int   err = posix_spawnp( &pid, argv[0], &actions, &attr, argv.data(), envp.data() );

    posix_spawn_file_actions_destroy( &actions );
    posix_spawnattr_destroy( &attr );
    close( fds[1] );

    if( err != 0 )
    {
        close( fds[0] );
        throw std::runtime_error( "cannot run " + m_spec.argv[0] + ": " + strerror( err ) );
    }

    m_pid = pid;
    m_fd = fds[0];
    m_alive = true;
    m_reader = std::thread( [this]() { readLoop(); } );

    request( "initialize", { { "protocolVersion", PROTOCOL_VERSION },
                             { "capabilities", nlohmann::json::object() },
                             { "clientInfo", { { "name", "pcbuddy" }, { "version", "1.0" } } } } );

    send( { { "jsonrpc", "2.0" }, { "method", "notifications/initialized" } } );
#endif
}


nlohmann::json MCP_CLIENT::ListTools()
{
    nlohmann::json tools = nlohmann::json::array();
    nlohmann::json params = nlohmann::json::object();

    while( true )
    {
        nlohmann::json page = request( "tools/list", params );

        if( page.contains( "tools" ) && page["tools"].is_array() )
        {
            for( const nlohmann::json& tool : page["tools"] )
                tools.push_back( tool );
        }

        if( !page.contains( "nextCursor" ) || !page["nextCursor"].is_string() )
            return tools;

        params["cursor"] = page["nextCursor"];
    }
}


nlohmann::json MCP_CLIENT::CallTool( const std::string& aTool, const nlohmann::json& aArguments )
{
    nlohmann::json result;

    try
    {
        result = request( "tools/call", { { "name", aTool }, { "arguments", aArguments } } );
    }
    catch( const std::runtime_error& e )
    {
        throw TOOL_ERROR( e.what() );
    }

    std::string    text;
    nlohmann::json out = nlohmann::json::object();

    if( result.contains( "content" ) && result["content"].is_array() )
    {
        for( const nlohmann::json& block : result["content"] )
        {
            std::string type = block.value( "type", "" );

            if( type == "text" )
            {
                text += ( text.empty() ? "" : "\n" ) + block.value( "text", "" );
            }
            else if( type == "image" && !out.contains( "_image" ) )
            {
                out["_image"] = { { "media_type", block.value( "mimeType", "image/png" ) },
                                  { "data", block.value( "data", "" ) } };
            }
        }
    }

    if( result.value( "isError", false ) )
        throw TOOL_ERROR( text.empty() ? "the MCP tool failed" : text );

    out["text"] = text;
    return out;
}


nlohmann::json MCP_CLIENT::request( const std::string& aMethod, const nlohmann::json& aParams )
{
    int id;

    {
        std::lock_guard<std::mutex> lock( m_mutex );

        if( !m_alive )
            throw std::runtime_error( "MCP server " + m_spec.name + " has stopped" );

        id = m_nextId++;
        m_responses[id] = nullptr;
    }

    send( { { "jsonrpc", "2.0" }, { "id", id }, { "method", aMethod }, { "params", aParams } } );

    std::unique_lock<std::mutex> lock( m_mutex );
    bool done = m_cv.wait_for( lock, m_timeout, [&]() { return !m_alive || !m_responses[id].is_null(); } );

    nlohmann::json reply = std::move( m_responses[id] );
    m_responses.erase( id );

    if( !done )
        throw std::runtime_error( "MCP server " + m_spec.name + " did not answer " + aMethod + " in time" );

    if( reply.is_null() )
        throw std::runtime_error( "MCP server " + m_spec.name + " has stopped" );

    if( reply.contains( "error" ) )
    {
        const nlohmann::json& error = reply["error"];
        throw std::runtime_error( "MCP server " + m_spec.name + ": "
                                  + ( error.is_object() ? error.value( "message", "error" ) : "error" ) );
    }

    return reply.value( "result", nlohmann::json::object() );
}


void MCP_CLIENT::send( const nlohmann::json& aMessage )
{
#ifndef _WIN32
    std::string line = aMessage.dump( -1, ' ', false, nlohmann::json::error_handler_t::replace ) + "\n";

    std::lock_guard<std::mutex> lock( m_writeMutex );

    // MSG_NOSIGNAL: a server that died must not take the editor down with SIGPIPE
    for( size_t sent = 0; sent < line.size(); )
    {
        ssize_t n = ::send( m_fd, line.data() + sent, line.size() - sent, MSG_NOSIGNAL );

        if( n < 0 && errno == EINTR )
            continue;

        if( n <= 0 )
            return; // the reader sees the server go and fails the request

        sent += n;
    }
#endif
}


void MCP_CLIENT::readLoop()
{
#ifndef _WIN32
    std::string buffer;
    char        chunk[4096];

    while( true )
    {
        ssize_t n = read( m_fd, chunk, sizeof( chunk ) );

        if( n < 0 && errno == EINTR )
            continue;

        if( n <= 0 )
            break;

        buffer.append( chunk, n );

        for( size_t eol; ( eol = buffer.find( '\n' ) ) != std::string::npos; )
        {
            nlohmann::json message = nlohmann::json::parse( buffer.substr( 0, eol ), nullptr, false );
            buffer.erase( 0, eol + 1 );

            if( !message.is_object() || !message.contains( "id" ) )
                continue; // a notification, or a line that is not JSON

            if( message.contains( "method" ) )
            {
                // A request from the server: answer ping, refuse the rest (sampling, roots, elicitation)
                if( message["method"] == "ping" )
                {
                    send( { { "jsonrpc", "2.0" }, { "id", message["id"] }, { "result", nlohmann::json::object() } } );
                }
                else
                {
                    send( { { "jsonrpc", "2.0" },
                            { "id", message["id"] },
                            { "error", { { "code", -32601 }, { "message", "not supported" } } } } );
                }

                continue;
            }

            if( !message["id"].is_number_integer() )
                continue;

            std::lock_guard<std::mutex> lock( m_mutex );
            auto                        it = m_responses.find( message["id"].get<int>() );

            if( it != m_responses.end() )
            {
                it->second = std::move( message );
                m_cv.notify_all();
            }
        }
    }

    std::lock_guard<std::mutex> lock( m_mutex );
    m_alive = false;
    m_cv.notify_all();
#endif
}


std::vector<std::unique_ptr<MCP_CLIENT>> RegisterMcpTools( TOOL_REGISTRY&                      aRegistry,
                                                           const std::vector<MCP_SERVER_SPEC>& aServers )
{
    std::vector<std::unique_ptr<MCP_CLIENT>> clients;

    for( const MCP_SERVER_SPEC& spec : aServers )
    {
        auto           client = std::make_unique<MCP_CLIENT>( spec, REQUEST_TIMEOUT );
        nlohmann::json tools;

        try
        {
            client->Start();
            tools = client->ListTools();
        }
        catch( const std::exception& e )
        {
            wxLogTrace( "PCBUDDY_MCP", "MCP server %s skipped: %s", spec.name, e.what() );
            continue;
        }

        MCP_CLIENT* raw = client.get();

        for( const nlohmann::json& remote : tools )
        {
            if( !remote.is_object() || !remote.contains( "name" ) || !remote["name"].is_string() )
                continue;

            std::string name = remote["name"];

            PCBUDDY_TOOL tool;
            tool.name = toolName( spec.name, name );
            tool.description = "[MCP " + spec.name + "] " + remote.value( "description", "" );
            tool.inputSchema = remote.contains( "inputSchema" ) && remote["inputSchema"].is_object()
                                       ? remote["inputSchema"]
                                       : nlohmann::json( { { "type", "object" } } );
            tool.edits = false;
            tool.confirm = true;
            tool.background = true; // a server can take its time; it never touches the design
            tool.run = [raw, name]( const nlohmann::json& aInput )
            {
                return raw->CallTool( name, aInput.is_object() ? aInput : nlohmann::json::object() );
            };

            aRegistry.Register( std::move( tool ) );
        }

        clients.push_back( std::move( client ) );
    }

    return clients;
}
