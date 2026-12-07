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

#ifndef PCBUDDY_GUIDELINE_LOOKUP_H
#define PCBUDDY_GUIDELINE_LOOKUP_H

#include <string>

class TOOL_REGISTRY;


/**
 * Register lookup_guideline (any editor): keyword search over the knowledge files in pcbuddy/knowledge,
 * returning at most a handful of rules with id, topic, rule, why, exception and check.
 *
 * The files are read on first use from aDir, or when it is empty from PCBUDDY_KNOWLEDGE_DIR, then
 * <stock data>/pcbuddy/knowledge, then the source tree copy.
 */
void RegisterGuidelineTool( TOOL_REGISTRY& aTools, const std::string& aDir = std::string() );

#endif
