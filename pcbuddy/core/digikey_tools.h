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

#ifndef PCBUDDY_DIGIKEY_TOOLS_H
#define PCBUDDY_DIGIKEY_TOOLS_H

#include <filesystem>
#include <functional>
#include <string>
#include <utility>
#include <vector>

class TOOL_REGISTRY;


using HTTP_HEADERS = std::vector<std::pair<std::string, std::string>>;

/// POST aBody to aUrl with aHeaders and return the body.  Throws TOOL_ERROR on a network or HTTP failure.
using HTTP_POST = std::function<std::string( const std::string& aUrl, const std::string& aBody,
                                             const HTTP_HEADERS& aHeaders )>;

/// The real POST: KICAD_CURL_EASY, 20 s timeout.
std::string CurlHttpPost( const std::string& aUrl, const std::string& aBody, const HTTP_HEADERS& aHeaders );


/// A DigiKey API application's credentials (developer.digikey.com, Product Information v4).
struct DIGIKEY_KEYS
{
    std::string clientId;
    std::string clientSecret;
};

/// The keys in aFile, {"client_id": ..., "client_secret": ...}; empty when the file is missing or bad.
DIGIKEY_KEYS LoadDigiKeyKeys( const std::filesystem::path& aFile );


/**
 * Register search_digikey, a TOOL_DOMAIN::ANY read-only tool that runs off the UI thread.  It signs in
 * with the client-credentials flow, keeps the token until it expires and searches by keyword.
 */
void RegisterDigiKeyTools( TOOL_REGISTRY& aTools, const DIGIKEY_KEYS& aKeys, HTTP_POST aPost = CurlHttpPost );

#endif
