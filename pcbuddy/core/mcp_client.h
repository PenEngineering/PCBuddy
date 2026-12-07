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

#ifndef PCBUDDY_MCP_CLIENT_H
#define PCBUDDY_MCP_CLIENT_H

#include <pcbuddy/pcbuddy_api.h>

#include <pcbuddy/agent/tool_registry.h>

#include <nlohmann/json.hpp>

#include <chrono>
#include <condition_variable>
#include <filesystem>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>


/// One stdio MCP server from an mcp.json file.  The env values may be secrets: never log them.
struct MCP_SERVER_SPEC
{
    std::string                        name;
    std::vector<std::string>           argv; ///< command, then its args
    std::map<std::string, std::string> env;  ///< added to the inherited environment
};


/**
 * Read servers from mcp.json files shaped like Cursor's and Claude's:
 * {"mcpServers": {"name": {"command": "...", "args": [...], "env": {...}}}}.
 *
 * A server in a later file replaces one of the same name from an earlier file.  Missing or unreadable
 * files, and servers without a command (HTTP servers), are skipped.
 */
PCBUDDY_API std::vector<MCP_SERVER_SPEC> ReadMcpConfig( const std::vector<std::filesystem::path>& aFiles );

/**
 * The mcp.json files to read for a project: the user's \a aUserFile always, and the project's
 * <\a aDataDir>/mcp.json only when the user file lists that project folder in "trustedProjects".
 *
 * A project's own file names commands to run, so a downloaded project must not start them by being
 * opened; only the user can vouch for it.
 */
PCBUDDY_API std::vector<std::filesystem::path> McpConfigFiles( const std::filesystem::path& aUserFile,
                                                             const std::filesystem::path& aDataDir );


/**
 * A JSON-RPC 2.0 connection to one MCP server over its stdin and stdout, one message per line.  The
 * server runs as a child process (no shell) and is killed when the client goes.  POSIX only.
 */
class PCBUDDY_API MCP_CLIENT
{
public:
    /// @param aTimeout how long any one request may take before it fails.
    MCP_CLIENT( MCP_SERVER_SPEC aSpec, std::chrono::milliseconds aTimeout );
    ~MCP_CLIENT();

    const std::string& Name() const { return m_spec.name; }

    /// Spawn the server and do the initialize handshake.  Throws std::runtime_error.
    void Start();

    /// Every tool the server offers, all pages of tools/list.  Throws std::runtime_error.
    nlohmann::json ListTools();

    /**
     * Call a tool.  Returns {"text": joined text blocks}, plus "_image" for the first image block.
     * Throws TOOL_ERROR for an error result, a JSON-RPC error, a timeout or a server that has stopped.
     */
    nlohmann::json CallTool( const std::string& aTool, const nlohmann::json& aArguments );

private:
    nlohmann::json request( const std::string& aMethod, const nlohmann::json& aParams );
    void           send( const nlohmann::json& aMessage );
    void           readLoop();

    MCP_SERVER_SPEC           m_spec;
    std::chrono::milliseconds m_timeout;
    int                       m_pid = -1;
    int                       m_fd = -1; ///< our end of the socket that is the server's stdin and stdout
    std::thread               m_reader;

    std::mutex                       m_writeMutex;
    std::mutex                       m_mutex; ///< guards everything below
    std::condition_variable          m_cv;
    bool                             m_alive = false;
    int                              m_nextId = 1;
    std::map<int, nlohmann::json>    m_responses; ///< id -> reply; null while still waiting
};


/**
 * Start each server and register its tools as "<server>__<tool>".  The tools ask the user first in Plan
 * and Manual mode, never edit the design and run for any editor.  A server that fails to start is
 * skipped.  The returned clients must outlive the registered tools' use.
 */
PCBUDDY_API std::vector<std::unique_ptr<MCP_CLIENT>> RegisterMcpTools( TOOL_REGISTRY&                      aRegistry,
                                                                     const std::vector<MCP_SERVER_SPEC>& aServers );

#endif
