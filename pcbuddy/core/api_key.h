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

#ifndef PCBUDDY_API_KEY_H
#define PCBUDDY_API_KEY_H

#include <cctype>
#include <cstdlib>
#include <functional>
#include <string>


/// "deepseek" -> DEEPSEEK_API_KEY, "my-host" -> MY_HOST_API_KEY
inline std::string ApiKeyEnvName( const std::string& aProvider )
{
    std::string name;

    for( unsigned char c : aProvider )
        name += std::isalnum( c ) ? static_cast<char>( std::toupper( c ) ) : '_';

    return name + "_API_KEY";
}


/**
 * The API key for a provider: the environment variable wins, then the OS credential store.
 *
 * \a aGetSecret reads the credential store (KIPLATFORM::SECRETS in the editor); it is injected
 * so this stays testable.  Returns an empty string when no key is set.
 */
inline std::string ResolveApiKey( const std::string&                                aProvider,
                                  const std::function<std::string( const std::string& )>& aGetSecret )
{
    if( const char* env = std::getenv( ApiKeyEnvName( aProvider ).c_str() ); env && *env )
        return env;

    return aGetSecret ? aGetSecret( aProvider ) : std::string();
}

#endif
