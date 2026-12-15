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

#ifndef PCBUDDY_DATASHEET_TOOLS_H
#define PCBUDDY_DATASHEET_TOOLS_H

#include <nlohmann/json.hpp>

#include <filesystem>
#include <functional>
#include <string>

class TOOL_REGISTRY;


/// <Documents>/PCBuddy/datasheets
std::filesystem::path DefaultDatasheetLibrary();


/// What the datasheet tools need from the editor and the network.
struct DATASHEET_HOOKS
{
    /// The Datasheet field of the part with reference aRef ("U3"); throws TOOL_ERROR for an unknown ref.
    /// Without it, ingest_datasheet does not accept a ref.
    std::function<std::string( const std::string& aRef )> datasheetOf;

    /// The LCSC field ("C84681") of the part with reference aRef, or "".  When set, ingest_datasheet
    /// by ref asks LCSC for the current datasheet link first and falls back to the Datasheet field.
    std::function<std::string( const std::string& aRef )> lcscOf;

    /// Download aUrl and return the body; throws TOOL_ERROR on failure.  Defaults to KICAD_CURL_EASY.
    std::function<std::string( const std::string& aUrl )> fetch;

    /// Runs aFn on the UI thread and returns its result.  ingest_datasheet runs off the UI thread so a
    /// download does not freeze the editor; the part lookup and the converter process go through this.
    /// Without it aFn runs in place.
    std::function<nlohmann::json( std::function<nlohmann::json()> aFn )> onUi;

    /// Whether Docling's torch should be the default build, which uses an NVIDIA GPU, instead of the
    /// much smaller CPU build.  Read when the converter is installed, which happens on first use.
    std::function<bool()> doclingGpu;

    /// Folder shared by all projects: downloads and their Markdown live here, as does any file the user
    /// drops in.  Empty keeps everything in the project.
    std::filesystem::path library = DefaultDatasheetLibrary();
};


/// The python that runs Docling: PCBUDDY_DOCLING_PYTHON, else ~/.local/share/pcbuddy/docling-venv's python,
/// else python3.
std::string DoclingPython();


/**
 * Register the read-only (TOOL_DOMAIN::ANY) datasheet tools: ingest_datasheet, datasheet_search,
 * datasheet_section and list_datasheets.
 *
 * ingest_datasheet converts a PDF, DOCX or HTML file (a path, a URL or a part's Datasheet field) to
 * Markdown with Docling, run as a background python process, and caches it in
 * <aProjectDir>/.pcbuddy/datasheets/<stem>.md (downloads and library files are also kept in the library).  The call returns at once while the conversion runs; calling
 * it again collects the result.
 */
void RegisterDatasheetTools( TOOL_REGISTRY& aTools, const std::string& aProjectDir,
                             DATASHEET_HOOKS aHooks = DATASHEET_HOOKS() );

#endif
