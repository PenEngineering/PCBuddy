/*
 * This program source code file is part of Trace, a fork of KiCad.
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

#include <trace/core/mcp_client.h>

#include <filesystem>
#include <fstream>

#include <unistd.h>


namespace
{

/// A tiny MCP server: two pages of tools, and tools that echo, fail, crash and hang.
const char* FAKE_SERVER = R"PY(
import json, os, sys, time
initialized = False
proto = None
for line in sys.stdin:
    msg = json.loads(line)
    method = msg.get("method")
    if method == "notifications/initialized":
        initialized = True
        continue
    if "id" not in msg:
        continue
    result = None
    if method == "initialize":
        proto = msg["params"]["protocolVersion"]
        result = {"protocolVersion": proto, "capabilities": {"tools": {}}, "serverInfo": {"name": "fake", "version": "1"}}
    elif method == "tools/list":
        if msg["params"].get("cursor") != "p2":
            result = {"tools": [{"name": "echo", "description": "Echo x", "inputSchema": {"type": "object", "properties": {"x": {"type": "string"}}}}], "nextCursor": "p2"}
        else:
            result = {"tools": [{"name": "fail"}, {"name": "crash"}, {"name": "sleep"}, {"name": "pic"}]}
    elif method == "tools/call":
        name = msg["params"]["name"]
        args = msg["params"]["arguments"]
        if name == "echo":
            result = {"content": [{"type": "text", "text": "x=" + args.get("x", "")},
                                  {"type": "text", "text": proto + " " + str(initialized) + " " + os.environ.get("FAKE_KEY", "")}]}
        elif name == "fail":
            result = {"content": [{"type": "text", "text": "part not found"}], "isError": True}
        elif name == "crash":
            sys.exit(3)
        elif name == "sleep":
            time.sleep(5)
            result = {"content": []}
        elif name == "pic":
            result = {"content": [{"type": "image", "data": "AAAA", "mimeType": "image/jpeg"}]}
    if result is None:
        out = {"jsonrpc": "2.0", "id": msg["id"], "error": {"code": -32602, "message": "unknown tool"}}
    else:
        out = {"jsonrpc": "2.0", "id": msg["id"], "result": result}
    sys.stdout.write(json.dumps(out) + "\n")
    sys.stdout.flush()
)PY";


struct MCP_FIXTURE
{
    MCP_FIXTURE()
    {
        m_dir = std::filesystem::temp_directory_path() / ( "trace_mcp_" + std::to_string( getpid() ) );
        std::filesystem::create_directories( m_dir );
        std::ofstream( m_dir / "server.py" ) << FAKE_SERVER;
    }

    ~MCP_FIXTURE() { std::filesystem::remove_all( m_dir ); }

    MCP_SERVER_SPEC spec() const
    {
        return { "fake", { "python3", "-I", ( m_dir / "server.py" ).string() }, { { "FAKE_KEY", "s3cret" } } };
    }

    std::filesystem::path m_dir;
};

} // namespace


BOOST_FIXTURE_TEST_SUITE( McpClient, MCP_FIXTURE )


BOOST_AUTO_TEST_CASE( ReadsConfigLaterFileWins )
{
    std::ofstream( m_dir / "user.json" )
            << R"({"mcpServers": {"a": {"command": "x", "args": ["1"]}, "b": {"command": "y"}, "web": {"url": "http://h"}}})";
    std::ofstream( m_dir / "project.json" )
            << R"({"mcpServers": {"a": {"command": "z", "args": ["2", "3"], "env": {"K": "v"}}}})";

    std::vector<MCP_SERVER_SPEC> servers =
            ReadMcpConfig( { m_dir / "user.json", m_dir / "missing.json", m_dir / "project.json" } );

    BOOST_REQUIRE_EQUAL( servers.size(), 2 );
    BOOST_CHECK_EQUAL( servers[0].name, "a" );
    BOOST_CHECK( servers[0].argv == std::vector<std::string>( { "z", "2", "3" } ) );
    BOOST_CHECK_EQUAL( servers[0].env.at( "K" ), "v" );
    BOOST_CHECK_EQUAL( servers[1].name, "b" );
}


// A project's mcp.json names commands; opening the project must not run them unless the user trusted it
BOOST_AUTO_TEST_CASE( ProjectConfigNeedsUserTrust )
{
    std::filesystem::path traceDir = m_dir / "proj" / ".trace";
    std::filesystem::create_directories( traceDir );

    BOOST_CHECK( McpConfigFiles( m_dir / "none.json", traceDir )
                 == std::vector<std::filesystem::path>( { m_dir / "none.json" } ) );

    std::ofstream( m_dir / "user.json" ) << R"({"mcpServers": {}, "trustedProjects": ["/elsewhere"]})";
    BOOST_CHECK_EQUAL( McpConfigFiles( m_dir / "user.json", traceDir ).size(), 1 );

    std::ofstream( m_dir / "user.json" ) << nlohmann::json( { { "trustedProjects", nlohmann::json::array( { ( m_dir / "proj/" ).string() } ) } } ).dump();
    BOOST_CHECK( McpConfigFiles( m_dir / "user.json", traceDir )
                 == std::vector<std::filesystem::path>( { m_dir / "user.json", traceDir / "mcp.json" } ) );
}


BOOST_AUTO_TEST_CASE( RegistersPagedToolsAndCalls )
{
    TOOL_REGISTRY registry;
    auto          clients = RegisterMcpTools( registry, { spec() } );

    BOOST_REQUIRE_EQUAL( clients.size(), 1 );

    // Both pages of tools/list
    for( const char* name : { "fake__echo", "fake__fail", "fake__crash", "fake__sleep", "fake__pic" } )
        BOOST_CHECK_MESSAGE( registry.Find( name ), name );

    const TRACE_TOOL* echo = registry.Find( "fake__echo" );
    BOOST_REQUIRE( echo );
    BOOST_CHECK( echo->confirm );
    BOOST_CHECK( !echo->edits );
    BOOST_CHECK_EQUAL( echo->description, "[MCP fake] Echo x" );
    BOOST_CHECK_EQUAL( echo->inputSchema["properties"]["x"]["type"], "string" );
    BOOST_CHECK_EQUAL( registry.Find( "fake__fail" )->inputSchema["type"], "object" );

    // Text blocks joined; initialize used our protocol version, initialized was sent, env reached the server
    nlohmann::json out = echo->run( { { "x", "C1" } } );
    BOOST_CHECK_EQUAL( out["text"], "x=C1\n2025-06-18 True s3cret" );

    nlohmann::json pic = registry.Find( "fake__pic" )->run( nlohmann::json::object() );
    BOOST_CHECK_EQUAL( pic["_image"]["media_type"], "image/jpeg" );
    BOOST_CHECK_EQUAL( pic["_image"]["data"], "AAAA" );

    BOOST_CHECK_EXCEPTION( registry.Find( "fake__fail" )->run( nlohmann::json::object() ), TOOL_ERROR,
                           []( const TOOL_ERROR& e ) { return std::string( e.what() ) == "part not found"; } );

    // A JSON-RPC error
    BOOST_CHECK_THROW( clients[0]->CallTool( "nope", nlohmann::json::object() ), TOOL_ERROR );

    // The server dies mid-call: that call and every later one fail
    BOOST_CHECK_THROW( registry.Find( "fake__crash" )->run( nlohmann::json::object() ), TOOL_ERROR );
    BOOST_CHECK_THROW( echo->run( { { "x", "C1" } } ), TOOL_ERROR );
}


BOOST_AUTO_TEST_CASE( TimesOutAndKillsOnShutdown )
{
    auto start = std::chrono::steady_clock::now();

    {
        MCP_CLIENT client( spec(), std::chrono::milliseconds( 300 ) );
        client.Start();
        BOOST_CHECK_THROW( client.CallTool( "sleep", nlohmann::json::object() ), TOOL_ERROR );
    }

    // The server is still sleeping for 5 s when the client goes; it is killed, not waited for
    BOOST_CHECK( std::chrono::steady_clock::now() - start < std::chrono::seconds( 3 ) );
}


BOOST_AUTO_TEST_CASE( MissingCommandIsSkipped )
{
    TOOL_REGISTRY registry;
    auto clients = RegisterMcpTools( registry, { { "gone", { "/nonexistent/mcp-server" }, {} } } );

    BOOST_CHECK( clients.empty() );
    BOOST_CHECK( registry.Specs( AGENT_MODE::AUTO ).empty() );
}


BOOST_AUTO_TEST_SUITE_END()
