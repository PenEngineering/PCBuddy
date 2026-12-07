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

#ifndef PCBUDDY_PROVIDERS_H
#define PCBUDDY_PROVIDERS_H

#include <stdexcept>
#include <string>
#include <vector>


struct PROVIDER
{
    std::string id;
    std::string baseUrl; ///< Anthropic Messages-compatible endpoint, no trailing slash
    std::string model;   ///< The model to use when none is picked

    std::string              name;   ///< Shown in the model picker; the id when empty
    std::vector<std::string> models; ///< Models offered in the picker
};


/// The providers PCBuddy ships with.
inline std::vector<PROVIDER> BuiltInProviders()
{
    return { PROVIDER{ "anthropic", "https://api.anthropic.com", "claude-sonnet-5-5", "Anthropic",
                       { "claude-sonnet-5-5", "claude-opus-5-5", "claude-haiku-5-5" } },
             PROVIDER{ "deepseek", "https://api.deepseek.com/anthropic", "deepseek-flash", "DeepSeek",
                       { "deepseek-flash", "deepseek-v4-pro" } } };
}


/// \a aId is "anthropic" or "deepseek".  Throws std::invalid_argument otherwise.
inline PROVIDER GetProvider( const std::string& aId )
{
    for( const PROVIDER& p : BuiltInProviders() )
    {
        if( p.id == aId )
            return p;
    }

    throw std::invalid_argument( "unknown provider: " + aId );
}

#endif
