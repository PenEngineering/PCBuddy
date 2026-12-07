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

#ifndef PCBUDDY_WEB_TOOLS_H
#define PCBUDDY_WEB_TOOLS_H

#include <pcbuddy/core/sourcing_tools.h>

#include <nlohmann/json.hpp>

#include <filesystem>
#include <string>

class TOOL_REGISTRY;


/// The results of a DuckDuckGo lite page: [{title, url, snippet}], at most aLimit.
nlohmann::json ParseSearchResults( const std::string& aHtml, size_t aLimit );

/// The readable text of an HTML page: no scripts, styles or tags, entities decoded, blank runs collapsed.
std::string HtmlToText( const std::string& aHtml );

/// The real fetch for web pages: KICAD_CURL_EASY, a generic user agent, 20 s timeout.
std::string WebHttpGet( const std::string& aUrl );

/**
 * Register web_search and fetch_page, TOOL_DOMAIN::ANY read-only tools that run off the UI thread.
 * web_search queries DuckDuckGo (no key); only the query text leaves the machine.
 */
void RegisterWebTools( TOOL_REGISTRY& aTools, HTTP_GET aGet = WebHttpGet );


/**
 * Register save_lesson: the agent writes down what it got wrong so later chats avoid it.
 * Global lessons go to \a aGlobalFile, project lessons to <aProject>/.pcbuddy/lessons.md.
 */
void RegisterLessonTools( TOOL_REGISTRY& aTools, const std::filesystem::path& aProject,
                          const std::filesystem::path& aGlobalFile );

/// The lessons for the system prompt (global then project), or "" when there are none.
std::string LoadLessons( const std::filesystem::path& aProject, const std::filesystem::path& aGlobalFile );

/// ~/.config/pcbuddy/lessons.md (XDG_CONFIG_HOME respected).
std::filesystem::path GlobalLessonsFile();

#endif
