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


#include <pcbuddy/pcb/rules_table.h>

#include <algorithm>


namespace
{

using R = NET_ROLE;
using S = RULE_SEVERITY;

constexpr bool V = false;   // verified in the catalog
constexpr bool U = true;    // unverified, single-source or an engine parameter

const std::vector<R> FAST = { R::CLOCK, R::USB, R::RF, R::SDIO, R::QSPI };


/// Every role in aRoles gets aSev.
std::map<R, S> roles( const std::vector<R>& aRoles, S aSev, std::map<R, S> aMore = {} )
{
    for( R r : aRoles )
        aMore[r] = aSev;

    return aMore;
}


std::vector<RULE_ENTRY> build()
{
    std::vector<RULE_ENTRY> t;

    t.push_back( { "MFG-001", "Minimum track width", S::MUST, {},
                   { { "min_width_1oz_mm", { 0.09, V } }, { "min_width_2oz_mm", { 0.15, V } },
                     { "margin_mm", { 0.127, V } } } } );
    t.push_back( { "MFG-002", "Minimum spacing between different nets", S::MUST, {},
                   { { "min_space_1oz_mm", { 0.09, V } }, { "min_space_2oz_mm", { 0.15, V } },
                     { "margin_mm", { 0.127, V } }, { "bga_local_mm", { 0.076, V } } } } );
    t.push_back( { "PWR-014", "Floor width for power nets when the current is unknown", S::SHOULD,
                   {}, { { "floor_mm", { 0.38, U } } } } );
    t.push_back( { "PWR-013", "ESP32-S3 supply widths", S::SHOULD, {},
                   { { "main_3v3_mm", { 0.635, U } }, { "vdd3p3_mm", { 0.508, U } },
                     { "other_mm", { 0.254, U } } } } );
    t.push_back( { "MFG-015", "No acute angles in copper", S::SHOULD, {},
                   { { "min_angle_deg", { 90.0, V } }, { "angle_tolerance_deg", { 1.0, U } } } } );
    t.push_back( { "HS-028", "45 degree joints or arcs instead of 90 degree corners", S::NICE,
                   roles( { R::RF, R::USB }, S::MUST, roles( { R::CLOCK, R::SDIO, R::QSPI }, S::SHOULD ) ),
                   { { "corner_deg", { 90.0, V } }, { "angle_tolerance_deg", { 2.0, U } } } } );
    t.push_back( { "MFG-004", "Via drill and pad minimums", S::MUST, {},
                   { { "min_drill_mm", { 0.15, V } }, { "min_pad_mm", { 0.25, V } },
                     { "default_power_drill_mm", { 0.3, V } }, { "default_power_pad_mm", { 0.6, V } },
                     { "default_signal_drill_mm", { 0.2, V } }, { "default_signal_pad_mm", { 0.4, V } },
                     { "preferred_drill_mm", { 0.2, V } } } } );
    t.push_back( { "MFG-006", "Annular ring", S::MUST, {},
                   { { "pth_must_mm", { 0.15, V } }, { "pth_should_mm", { 0.20, V } },
                     { "via_must_mm", { 0.05, U } }, { "via_should_mm", { 0.075, U } } } } );
    t.push_back( { "MFG-008", "Hole-to-hole spacing", S::MUST, {}, { { "min_gap_mm", { 0.20, V } } } } );
    t.push_back( { "MFG-009", "Copper to board edge", S::MUST, {},
                   { { "routed_edge_mm", { 0.20, V } }, { "vcut_mm", { 0.40, V } },
                     { "zone_fill_mm", { 0.25, U } } } } );
    t.push_back( { "PWR-020", "Decoupling cap close to the IC power pin", S::SHOULD,
                   {}, { { "warn_mm", { 3.0, U } }, { "fail_mm", { 5.0, U } } } } );
    t.push_back( { "PWR-021", "Ground via at each decoupling cap's ground pad", S::SHOULD, {},
                   { { "max_via_distance_mm", { 0.5, U } } } } );
    t.push_back( { "GND-002", "Never cross a gap in the reference plane", S::SHOULD,
                   roles( { R::CLOCK, R::USB, R::RF, R::SDIO, R::QSPI, R::ANALOG }, S::MUST ), {} } );
    t.push_back( { "GND-001", "Continuous reference plane under fast traces", S::SHOULD,
                   roles( FAST, S::MUST ), { { "coverage_margin_mm", { 0.05, U } } } } );
    t.push_back( { "HS-008", "3W/3H spacing on parallel runs", S::NICE, roles( FAST, S::SHOULD ),
                   { { "w_factor", { 3.0, V } }, { "h_factor", { 3.0, V } },
                     { "parallel_tolerance_deg", { 5.0, U } } } } );
    t.push_back( { "GND-008", "Return via at every layer change of a fast signal", S::SHOULD,
                   roles( FAST, S::MUST ),
                   { { "near_mm", { 0.5, U } }, { "far_mm", { 1.6, U } }, { "near_count", { 2.0, V } } } } );
    t.push_back( { "PWR-012", "At least two vias at each power layer change", S::SHOULD, {},
                   { { "min_vias", { 2.0, V } }, { "cluster_radius_factor", { 2.0, U } } } } );
    t.push_back( { "HS-030", "No vias on crystal or clock traces", S::MUST, {}, {} } );
    t.push_back( { "HS-032", "Nothing under the crystal, solid ground below it", S::MUST, {}, {} } );
    t.push_back( { "RF-007", "RF trace: short, constant width, no vias or branches, outer layer", S::MUST,
                   {}, {} } );
    t.push_back( { "RF-001", "Antenna keep-out", S::MUST, {}, { { "keepout_mm", { 15.0, U } } } } );
    t.push_back( { "GND-016", "ESP32-S3 4-layer layer roles", S::MUST, {}, {} } );
    t.push_back( { "RF-017", "Protected line runs straight from connector to TVS: no stub, no via", S::SHOULD, {},
                   { { "max_stub_mm", { 1.0, U } } } } );

    return t;
}

} // namespace


const std::vector<RULE_ENTRY>& FirstEngineSet()
{
    static const std::vector<RULE_ENTRY> table = build();
    return table;
}


const RULE_ENTRY* FindRule( const std::string& aId )
{
    const std::vector<RULE_ENTRY>& table = FirstEngineSet();
    auto it = std::find_if( table.begin(), table.end(), [&]( const RULE_ENTRY& r ) { return r.id == aId; } );
    return it == table.end() ? nullptr : &*it;
}


RULE_SEVERITY SeverityFor( const RULE_ENTRY& aRule, std::optional<NET_ROLE> aRole )
{
    if( aRole )
    {
        auto it = aRule.severityByRole.find( *aRole );

        if( it != aRule.severityByRole.end() )
            return it->second;
    }

    return aRule.severity;
}


bool IsFast( NET_ROLE aRole )
{
    return std::find( FAST.begin(), FAST.end(), aRole ) != FAST.end();
}
