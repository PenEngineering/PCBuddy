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

#ifndef PCBUDDY_MENTIONS_H
#define PCBUDDY_MENTIONS_H

#include <nlohmann/json.hpp>

#include <filesystem>
#include <functional>
#include <string>

class BOARD;
class SCHEMATIC;

/*
 * @-mentions in the chat composer.  The page lists candidates as {"t": token, "d": description}; a picked
 * one is written as "@<token>": "U3" for a part, "net:USB_DP" for a net, "sheet:/Power/" for a sheet and
 * "ds:<name>" for a datasheet ingested into <project>/.pcbuddy/datasheets/<name>.md.  Whitespace in a name
 * becomes '_' in its token.  On send, each mention is expanded into a few lines of context for the agent,
 * appended after CHAT_STORE::SELECTION_MARKER so the person's message is shown as typed.
 */

/// \a aName as it appears in a token: whitespace becomes '_'.
std::string MentionKey( const std::string& aName );

/// Candidates for the datasheets in <aProjectDir>/.pcbuddy/datasheets/*.md, sorted by name.
nlohmann::json DatasheetMentions( const std::filesystem::path& aProjectDir );

/**
 * The context block for the mentions in \a aText, empty when there are none that resolve.
 *
 * @param aDescribe gives the context lines for one token (without the "@"), or an empty string when it
 *                  names nothing; "ds:" tokens are handled here.  A token that does not resolve is
 *                  retried without trailing punctuation, so "@U3," finds U3.
 */
std::string ExpandMentions( const std::string& aText, const std::filesystem::path& aProjectDir,
                            const std::function<std::string( const std::string& )>& aDescribe );

/// Candidates for a board: footprints by reference (value as description), then nets, then datasheets.
nlohmann::json PcbMentions( const BOARD& aBoard, const std::filesystem::path& aProjectDir );

/// Context for the mentions in \a aText: a part's value, footprint, position, layer and pad nets; a net's
/// class, pads and routed length.
std::string PcbMentionContext( const BOARD& aBoard, const std::string& aText,
                               const std::filesystem::path& aProjectDir );

/// Candidates for a schematic: symbols by reference, then nets, sheets and datasheets.
nlohmann::json SchMentions( SCHEMATIC& aSchematic, const std::filesystem::path& aProjectDir );

/// Context for the mentions in \a aText: a symbol's value, footprint, sheet and pin nets; a net's pins;
/// a sheet's symbols.
std::string SchMentionContext( SCHEMATIC& aSchematic, const std::string& aText,
                               const std::filesystem::path& aProjectDir );

#endif
