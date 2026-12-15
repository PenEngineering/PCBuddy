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

#ifndef PCBUDDY_PROVIDER_STORE_H
#define PCBUDDY_PROVIDER_STORE_H

#include <pcbuddy/llm/providers.h>

#include <nlohmann/json.hpp>

#include <algorithm>
#include <filesystem>
#include <fstream>


/// The user's providers and the model they picked.  API keys are not here: they live in the OS
/// credential store, or an environment variable (see ResolveApiKey).
struct PROVIDER_SETTINGS
{
    std::vector<PROVIDER> providers;
    std::string           selectedId;
    std::string           selectedModel;
    long                  autoCompact = 0; ///< Tokens a request may carry before the chat is summarized; 0: never
    bool                  doclingGpu = false; ///< Install the default torch, which uses an NVIDIA GPU, not the CPU build

    const PROVIDER* Find( const std::string& aId ) const
    {
        for( const PROVIDER& p : providers )
        {
            if( p.id == aId )
                return &p;
        }

        return nullptr;
    }
};


/// Read \a aFile.  A missing, unreadable or empty file gives the built-in providers; a selection
/// that names a provider that is gone falls back to the first provider.
inline PROVIDER_SETTINGS LoadProviderSettings( const std::filesystem::path& aFile )
{
    PROVIDER_SETTINGS s;

    try
    {
        std::ifstream  in( aFile );
        nlohmann::json j = nlohmann::json::parse( in, nullptr, true );

        for( const nlohmann::json& e : j.at( "providers" ) )
        {
            PROVIDER p;
            p.id = e.at( "id" ).get<std::string>();
            p.baseUrl = e.at( "baseUrl" ).get<std::string>();
            p.model = e.value( "model", std::string() );
            p.name = e.value( "name", p.id );
            p.models = e.value( "models", std::vector<std::string>() );

            if( p.models.empty() && !p.model.empty() )
                p.models.push_back( p.model );

            s.providers.push_back( p );
        }

        s.autoCompact = std::max( 0L, j.value( "autoCompact", s.autoCompact ) );
        s.doclingGpu = j.value( "doclingGpu", s.doclingGpu );

        if( j.contains( "selected" ) )
        {
            s.selectedId = j["selected"].value( "id", std::string() );
            s.selectedModel = j["selected"].value( "model", std::string() );
        }
    }
    catch( ... )
    {
        s.providers.clear();
        s.selectedId.clear();
        s.selectedModel.clear();
    }

    if( s.providers.empty() )
        s.providers = BuiltInProviders();

    if( !s.Find( s.selectedId ) )
    {
        s.selectedId = s.providers.front().id;
        s.selectedModel = s.providers.front().model;
    }

    if( s.selectedModel.empty() )
        s.selectedModel = s.Find( s.selectedId )->model;

    return s;
}


inline bool SaveProviderSettings( const std::filesystem::path& aFile, const PROVIDER_SETTINGS& aSettings )
{
    nlohmann::json list = nlohmann::json::array();

    for( const PROVIDER& p : aSettings.providers )
    {
        list.push_back( { { "id", p.id },
                          { "name", p.name },
                          { "baseUrl", p.baseUrl },
                          { "model", p.model },
                          { "models", p.models } } );
    }

    nlohmann::json j = { { "providers", list },
                         { "selected", { { "id", aSettings.selectedId }, { "model", aSettings.selectedModel } } },
                         { "autoCompact", aSettings.autoCompact },
                         { "doclingGpu", aSettings.doclingGpu } };

    std::error_code ec;
    std::filesystem::create_directories( aFile.parent_path(), ec );

    std::ofstream out( aFile );
    out << j.dump( 2 );
    return static_cast<bool>( out );
}

#endif
