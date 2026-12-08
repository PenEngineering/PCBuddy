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

#ifndef PCBUDDY_TOOL_REGISTRY_H
#define PCBUDDY_TOOL_REGISTRY_H

#include <nlohmann/json.hpp>

#include <algorithm>
#include <atomic>
#include <functional>
#include <map>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>


enum class AGENT_MODE
{
    PLAN,
    MANUAL,
    AUTO
};


enum class TOOL_DOMAIN
{
    ANY,
    SCH,
    PCB
};


/// Thrown by a tool for a failure the model should see and recover from.
class TOOL_ERROR : public std::runtime_error
{
public:
    using std::runtime_error::runtime_error;
};


struct PCBUDDY_TOOL
{
    std::string    name;
    std::string    description;
    nlohmann::json inputSchema;
    bool           edits = false;
    TOOL_DOMAIN    domain = TOOL_DOMAIN::ANY;

    /// Runs on the UI thread (or the worker when background); throws TOOL_ERROR.
    std::function<nlohmann::json( const nlohmann::json& )> run;

    bool confirm = false; ///< the user is asked before each call in Plan and Manual (bulk or hard-to-review edits); Auto never asks
    bool confirmInAuto = false; ///< asked in Auto too: what outlives the run, such as a saved lesson

    /// Runs on the agent's worker thread instead of the UI thread, so a slow network call does not
    /// freeze the editor.  Only for tools that never touch the design or wx state directly.
    bool background = false;

    /// Run by the agent, without input, when the model ends a turn that edited this tool's domain.  A
    /// result with "clean": false goes back to the model to fix before it finishes.
    bool finishCheck = false;
};


/// Editors register and unregister on the UI thread while an agent run reads from its worker thread,
/// so every access holds the lock.
class TOOL_REGISTRY
{
public:
    void Register( PCBUDDY_TOOL aTool )
    {
        std::lock_guard<std::mutex> lock( m_mutex );
        m_tools[aTool.name] = std::move( aTool );
    }

    /// YOLO: the user typed their consent, and run_script may run.  Set by the editor at each run's start.
    void SetYolo( bool aYolo ) { m_yolo = aYolo; }
    bool Yolo() const { return m_yolo; }

    /// Ask the user before every call of the named tool.  Does nothing for an unknown name.
    void RequireConfirm( const std::string& aName, bool aInAutoToo = false )
    {
        std::lock_guard<std::mutex> lock( m_mutex );
        auto                        it = m_tools.find( aName );

        if( it != m_tools.end() )
        {
            it->second.confirm = true;
            it->second.confirmInAuto = aInAutoToo;
        }
    }

    /// Make the named tool a finish check.  Does nothing for an unknown name.
    void SetFinishCheck( const std::string& aName )
    {
        std::lock_guard<std::mutex> lock( m_mutex );
        auto                        it = m_tools.find( aName );

        if( it != m_tools.end() )
            it->second.finishCheck = true;
    }

    /// Copies of the finish checks of aDomain.
    std::vector<PCBUDDY_TOOL> FinishChecks( TOOL_DOMAIN aDomain ) const
    {
        std::lock_guard<std::mutex> lock( m_mutex );
        std::vector<PCBUDDY_TOOL>     out;

        for( const auto& [name, tool] : m_tools )
        {
            if( tool.finishCheck && tool.domain == aDomain )
                out.push_back( tool );
        }

        return out;
    }

    void Unregister( TOOL_DOMAIN aDomain )
    {
        std::lock_guard<std::mutex> lock( m_mutex );

        for( auto it = m_tools.begin(); it != m_tools.end(); )
            it = ( it->second.domain == aDomain ) ? m_tools.erase( it ) : std::next( it );
    }

    /// True when some tool of aDomain is registered, i.e. that editor is open.
    bool HasDomain( TOOL_DOMAIN aDomain ) const
    {
        std::lock_guard<std::mutex> lock( m_mutex );

        for( const auto& [name, tool] : m_tools )
        {
            if( tool.domain == aDomain )
                return true;
        }

        return false;
    }

    /// Tool specs for the API request: all tools in every mode, so the provider's prefix cache survives a
    /// mode switch.  Plan mode refuses edit tools when they are called (AGENT::runTool).
    nlohmann::json Specs() const
    {
        std::lock_guard<std::mutex> lock( m_mutex );
        nlohmann::json              specs = nlohmann::json::array();

        for( const auto& [name, tool] : m_tools )
        {
            specs.push_back( { { "name", tool.name },
                               { "description", tool.description },
                               { "input_schema", tool.inputSchema } } );
        }

        return specs;
    }

    /// For the UI thread and tests: the pointer is only good until the next Register/Unregister.
    const PCBUDDY_TOOL* Find( const std::string& aName ) const
    {
        std::lock_guard<std::mutex> lock( m_mutex );
        auto                        it = m_tools.find( aName );
        return it == m_tools.end() ? nullptr : &it->second;
    }

    /// A copy of the named tool, safe to call while an editor unregisters its tools.
    std::optional<PCBUDDY_TOOL> Get( const std::string& aName ) const
    {
        std::lock_guard<std::mutex> lock( m_mutex );
        auto                        it = m_tools.find( aName );
        return it == m_tools.end() ? std::nullopt : std::optional<PCBUDDY_TOOL>( it->second );
    }

private:
    mutable std::mutex                m_mutex;
    std::map<std::string, PCBUDDY_TOOL> m_tools;
    std::atomic<bool>                   m_yolo{ false };
};

#endif
