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

#ifndef PCBUDDY_SCRIPT_RUNNER_H
#define PCBUDDY_SCRIPT_RUNNER_H

#include <nlohmann/json.hpp>

#include <atomic>
#include <chrono>
#include <functional>
#include <string>


struct SCRIPT_RESULT
{
    bool        ok = false;
    std::string output; ///< what it printed, and why it ended if it failed
};


/**
 * Run \a aCode with python3 as the user, with no sandbox.  In it, tool( name, **args ) hands
 * {"tool", "args"} to \a aOnCall, which answers {"ok", "result"}; a failed call raises.
 * The script and what it started are killed on \a aCancel or after \a aTimeout.  POSIX only.
 */
SCRIPT_RESULT RunScript( const std::string& aCode,
                         const std::function<nlohmann::json( const nlohmann::json& )>& aOnCall,
                         const std::atomic<bool>& aCancel, std::chrono::seconds aTimeout );

#endif
