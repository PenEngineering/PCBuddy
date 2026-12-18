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


#ifndef PCBUDDY_RF_SIM_H
#define PCBUDDY_RF_SIM_H

#include <nlohmann/json.hpp>

#include <string>
#include <vector>

class BOARD;
class TOOL_REGISTRY;
struct ROUTING_SESSION;


/**
 * The openEMS job for the two ports named in aArgs ("ports": ["J1.1", "U1.2"]): the copper of each layer
 * cropped around the ports' nets, the vias, the dielectric slabs between the coppers and where each port sits.
 * Lengths are mm, y up.  Throws TOOL_ERROR.
 */
nlohmann::json RfJobGeometry( BOARD& aBoard, const nlohmann::json& aArgs );

/// What simulate_rf does: starts a run, or returns {status: "installing"} while openEMS is being built.
/// Throws TOOL_ERROR.
nlohmann::json StartRfSim( BOARD& aBoard, const nlohmann::json& aArgs );

/// What rf_sim_status does for {job}.  With "full": true a finished run also carries freq_ghz, s11_db and s21_db
/// in full.  Throws TOOL_ERROR for a run that failed or timed out; finished runs stay listed.
nlohmann::json RfSimStatus( const nlohmann::json& aArgs );

/// What rf_match does for {job, parts: [{how: series|shunt, part: L|C|R, value in nH, pF or ohm}, ...]}: the S11 of a
/// finished one-port run seen through those parts, listed from the antenna outward.  Throws TOOL_ERROR.
nlohmann::json RfMatch( const nlohmann::json& aArgs );

/// Every run this session, as rows of job, ports, f0_ghz, f1_ghz, state (running, done, failed) and what the state
/// has: phase and elapsed_s, or cells and the worst s11_db and s21_db, or error.
nlohmann::json RfJobList();

/// One line for each agent-started run that ended since the last call, to hand back to the agent as a message.
std::vector<std::string> RfTakeFinished();

/// simulate_rf starts a full-wave run in the background and rf_sim_status collects it.  Needs python3 with openEMS.
void RegisterRfSimTools( TOOL_REGISTRY& aTools, ROUTING_SESSION& aSession );

#endif
