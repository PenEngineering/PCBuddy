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

#ifndef PCBUDDY_FOOTPRINT_GEN_H
#define PCBUDDY_FOOTPRINT_GEN_H

#include <pcbuddy/pcb/pcb_tools.h>

#include <nlohmann/json.hpp>

#include <filesystem>
#include <memory>

class FOOTPRINT;


/// The library create_footprint saves to: <project>/PCBuddy.pretty, nickname "PCBuddy".
inline const char* const PCBUDDY_FP_LIB = "PCBuddy";

/**
 * Build a footprint from create_footprint's arguments: a dual or quad pattern and/or a list of pads,
 * with a courtyard 0.25 mm around pads and body, a fab outline of the body and a pin 1 mark.
 * Throws TOOL_ERROR on arguments that give no pads, overlapping pads or bad sizes.
 */
std::unique_ptr<FOOTPRINT> BuildFootprint( const nlohmann::json& aArgs );

/**
 * Register create_footprint (TOOL_DOMAIN::PCB): saves the footprint to <aProjectDir>/PCBuddy.pretty and adds
 * that library to the project footprint table when it is not there yet.  aSession must outlive aTools.
 */
void RegisterFootprintGenTools( TOOL_REGISTRY& aTools, PCB_EDIT_SESSION& aSession,
                                const std::filesystem::path& aProjectDir );

#endif
