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

#ifndef PCBUDDY_SOURCING_TOOLS_H
#define PCBUDDY_SOURCING_TOOLS_H

#include <functional>
#include <string>

class TOOL_REGISTRY;


/// GET a URL and return the body.  Throws TOOL_ERROR on a network or HTTP failure.
using HTTP_GET = std::function<std::string( const std::string& aUrl )>;


/// The real fetch: KICAD_CURL_EASY with a generic user agent and a 15 s timeout.
std::string CurlHttpGet( const std::string& aUrl );


/**
 * Register the part sourcing tools as TOOL_DOMAIN::ANY read-only tools: search_parts and part_details.
 * They query the public LCSC/JLCPCB catalog at jlcsearch.tscircuit.com (no key); only the query text
 * leaves the machine.  aGet defaults to CurlHttpGet; tests pass canned replies.
 */
void RegisterSourcingTools( TOOL_REGISTRY& aTools, HTTP_GET aGet = CurlHttpGet );

#endif
