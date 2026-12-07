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

#ifndef PCBUDDY_UI_DISPATCHER_H
#define PCBUDDY_UI_DISPATCHER_H

#include <nlohmann/json.hpp>

#include <chrono>
#include <functional>


enum class TOOL_DOMAIN;


/// Hands work from the agent's worker thread to the editor's UI thread.
class UI_DISPATCHER
{
public:
    virtual ~UI_DISPATCHER() = default;

    /// Runs \a aFn on the UI thread when the editor is idle and returns its result.
    /// Throws on timeout or cancel; exceptions from \a aFn propagate.
    virtual nlohmann::json Run( std::function<nlohmann::json()> aFn,
                                std::chrono::seconds             aTimeout ) = 0;

    /// Like Run(), for a tool of the given domain.  A dispatcher that serves several editors sends it to
    /// the editor of that domain; one editor's dispatcher ignores the domain.
    virtual nlohmann::json RunFor( TOOL_DOMAIN, std::function<nlohmann::json()> aFn, std::chrono::seconds aTimeout )
    {
        return Run( std::move( aFn ), aTimeout );
    }

    /// Unblock waiting calls, and allow calls again for the next run.  Nothing to do by default.
    virtual void Cancel() {}
    virtual void Reset() {}
};

#endif
