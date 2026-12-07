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



#include <pcbuddy/pcb/findings_summary.h>

#include <sstream>


namespace
{

/// Catalog rules the engine cannot measure yet (first-set rules are enforced, not prompted).
/// Each entry: id, title, threshold.
struct PROMPT_RULE
{
    const char* id;
    const char* title;
    const char* threshold;
};

const PROMPT_RULE PROMPT_RULES[] = {
    { "PWR-001", "Size every power trace from its current and allowed temperature rise", "I = k·ΔT^0.44·A^0.725, with A in mil². ΔT: 10 °C over a 25 °C ambient by default; 10–20 °C typical; 20 °C (U-ALT-CALC, unverified). Checks: 1 A on..." },
    { "PWR-002", "IPC-2221 constants: inner layers need more copper", "k 0.048 / 0.024. Same ΔT and current: ≈2.6× width on an internal layer (derived); \"about 2×\" quick estimate; \"internal carries 50–70 % of..." },
    { "PWR-003", "Copper thickness comes from the stackup", "nominal 1 oz ≈ 1.37 mil (34.8 µm), 0.5 oz ≈ 0.68 mil (derived). JLCPCB finished copper: outer 1 oz = 1.6 mil, inner 0.5 oz = 0.6 mil, inner 1 oz =..." },
    { "PWR-004", "Published width vs current table (sanity check only)", "1 oz, 10 °C: 1 A 10 mil, 2 A 30, 3 A 50, 4 A 80, 5 A 110, 6 A 150, 7 A 180, 8 A 220, 9 A 260, 10 A 300 mil. IPC-2152 internal nomograph examples..." },
    { "PWR-005", "IPC widths are conservative: never flag a trace for being wide", "none stated" },
    { "PWR-006", "Parallel same-net traces run hotter: size them for the summed current", "the combined current; no spacing given." },
    { "PWR-007", "Current density on power segments", "a good layout ran at ≈60 mA/mil²; the failed one at 561 mA/mil² (examples, not a standard)." },
    { "PWR-008", "Voltage drop along the power path", "1 oz sheet resistance ≈ 0.483 mΩ/sq (derived); the rail budget comes from the datasheet." },
    { "PWR-009", "Copper resistance rises with temperature", "≈0.39 %/°C (textbook value, unverified)." },
    { "PWR-010", "Daisy chains carry cumulative current", "none stated" },
    { "PWR-011", "Use a plane or pour for multi-amp rails", "trace ≈5–7 nH/in vs plane spreading ≈100 pH/sq. Applies when the current is above the trace limit of PWR-001." },
    { "PWR-015", "Flank power traces with ground; put power on inner layers where possible", "none." },
    { "PWR-016", "Ground and high-current pads connect straight to the pour, not through traces", "none stated" },
    { "PWR-017", "Tightly coupled power/ground plane pair", "≤0.10 mm (4 mil) ideal, 2–4 mil better; under 10 mil (ALT-DEC, Hubing result). Spreading inductance 130 / 65 / 32 pH/sq at 4 / 2 / 1 mil." },
    { "PWR-018", "Power-plane split: narrow gap, bridged by decoupling", "gap ≤0.254 mm (10 mil). See K1." },
    { "PWR-019", "PDN impedance ≤10 mΩ from DC to about 1 GHz", "none stated" },
    { "PWR-022", "One 100 nF per IC power pin; add 1 µF on sensitive rails", "none stated" },
    { "PWR-023", "Bulk capacitor upstream of the IC", "10 µF + 0.1 µF (1 µF optional) on the supply before the chip. Bulk ≥10 µF (10–47 µF) near the power input or regulator output." },
    { "PWR-024", "Local decoupling on each RF/analog supply pin", "10 µF on each RF supply pin (pins 2–3 on ESP32-S3, 3–4 on ESP32), with 0.1 or 1 µF optional in parallel. LC filter parts in 0201, except the 10..." },
    { "PWR-025", "Size capacitance from the load transient", "none stated" },
    { "PWR-026", "MLCC DC-bias derating", "60–80 % capacitance loss. Use 10 V or 16 V parts on 3.3 V or 5 V rails. Rating ≥2× rail (unverified). No X5R above 85 °C." },
    { "PWR-027", "Avoid caps directly under a large BGA", "none stated" },
    { "PWR-028", "ESP32-S3 exposed pad: at least 9 ground vias", "none stated" },
    { "PWR-029", "Thermal via array under exposed pads, solid connection", "no count sourced (IPC-7093, cited secondhand by JLC-TR). Drill > 0.3 mm on thin boards risks solder loss (U-SLOA122, unverified). Good vias..." },
    { "PWR-030", "Smallest possible input hot loop", "none stated" },
    { "PWR-031", "Input cap terminals at the FETs, or at the VIN and PGND pins", "none stated" },
    { "PWR-032", "Small, short switch node with ground under it", "none stated" },
    { "PWR-033", "Output cap near the inductor; regulator away from analog, RF and high-speed", "none stated" },
    { "PWR-034", "Feedback trace and divider away from SW and the inductor", "none stated" },
    { "PWR-035", "Quiet ground for FB/comp/RT/ILIM, tied to power ground at one point", "none stated" },
    { "PWR-036", "Optional RC snubber from SW to PGND", "costs ≈0.2–0.4 % efficiency." },
    { "PWR-037", "LDO capacitor placement per datasheet", "none stated" },
    { "PWR-038", "Connector and fuse paths rated for the net current", "none stated" },
    { "PWR-040", "Clearance by voltage (IPC-2221B table)", "see K14. Example: 151–300 V, external uncoated: 0.25 mm vs 1.25 mm. Above 500 V: +0.005 mm/V external. Use the more conservative table until..." },
    { "PWR-041", "Clearance tables apply above 15 V; pick the column by layer type", "none stated" },
    { "PWR-042", "Altitude derating; creepage ≥ clearance", "factor 1.14 at 3000 m, 1.48 at 5000 m (IEC 60664-1, via JLC-HV)." },
    { "PWR-043", "Creepage per IEC 60664-1", "none stated" },
    { "PWR-044", "IPC-9592 is stricter than IPC-2221 for internal high voltage below 500 V", "none stated" },
    { "GND-003", "Do not split the ground plane under fast signals", "none stated" },
    { "GND-004", "A gap is acceptable only where it runs parallel to the signals", "none stated" },
    { "GND-005", "Bridging (stitching) cap at each unavoidable split crossing", "one cap per crossing signal, ≤1 µF (0.1 µF in the test), within 2.54 mm (100 mil) of the crossing; ineffective beyond 12.7 mm (0.5 in). Caps are..." },
    { "GND-006", "Do not align slots on adjacent planes", "none stated" },
    { "GND-007", "Keep cutouts and overlapping antipads off fast return paths", "antipad 0.5–0.76 mm (20–30 mil) for a 0.254 mm (10 mil) drill. A single clearance hole is fine; overlapping ones matter." },
    { "GND-009", "Reference planes on different nets: stitching cap at the transition", "none stated" },
    { "GND-010", "Stitching via pitch ≤ λ/20 (fences, edge ring, pours)", "7.1 mm at 1 GHz, 3.0 at 2.4 GHz, 1.2 at 5.8, 0.7 at 10, 0.3 at 24 GHz; 7.5 mm at 1 GHz with εeff 4.0; 3.1 mm at 2.4 GHz (derived, εeff 4.0)...." },
    { "GND-011", "Tie every copper pour to ground", "none stated" },
    { "GND-012", "Remove floating copper islands and dead stubs on fast nets", "none stated" },
    { "GND-013", "Stitching vias between two coupled traces can form a resonant cavity", "none stated" },
    { "GND-014", "Common stitching via size", "typically 0.3 mm drill, ≈0.6 mm pad (0.15 mm ring). Minimum 0.15 mm hole / 0.25 mm pad; 0.2 mm hole preferred for cost-sensitive work. Fab limits..." },
    { "GND-015", "Every signal layer next to a solid reference plane", "none stated" },
    { "GND-017", "Choosing the 4-layer stackup order", "none stated" },
    { "GND-018", "Default to one continuous ground plane, partitioned by placement", "none stated" },
    { "GND-019", "If grounds are split, join them at exactly one point per mixed-signal device", "none stated" },
    { "GND-020", "Keep analog away from switching and digital noise", "none stated" },
    { "GND-021", "Partition analog and digital zones, with separate return paths", "none stated" },
    { "GND-022", "A single-point tie between grounds stops working above a few hundred MHz", "none stated" },
    { "GND-023", "20H rule: do not enforce", "none stated" },
    { "GND-024", "Return current depends on frequency", "≈10 kHz transition; 100 MHz–2 GHz in a geometry-specific simulation; spread at 1 Hz vs under the trace at 100 MHz; f ≈ 0.35/t_r (unverified)." },
    { "GND-025", "Keep the signal/return loop small", "none stated" },
    { "HS-001", "Treat long traces as transmission lines", "delay ≈150 ps/in, or 165 ps/in = 6.5 ps/mm. Flag delay > t_r/3 as a start, > t_r/6 to be conservative. Bogatin: length in inches ≈ t_r in ns...." },
    { "HS-002", "Critical length depends on bandwidth and allowed impedance deviation", "none stated" },
    { "HS-003", "Classify fast nets by edge rate, not clock frequency", "fast = rise under ~1 ns; low speed = tens of ns. Crosstalk happens on edges." },
    { "HS-004", "Series termination near the driver on long fast nets and clocks", "none stated" },
    { "HS-005", "50 Ω single-ended, ±10 %, for RF, SDIO and interfaces that specify it", "50 Ω ±10 %; 50 Ω on QSPI clock and data. JLCPCB standard tolerance ±10 %; ±5 % needs a custom stackup. JLC calculator range: 20–90 Ω single-ended,..." },
    { "HS-006", "Compute controlled widths from the actual stackup", "JLCPCB 4-layer 50 Ω and 90 Ω widths were NOT retrieved. Altium generic 4-layer (7 mil prepreg, Dk 4.1): 50 Ω = 13 mil (ALT-50, not a JLC stackup)...." },
    { "HS-007", "Keep width and layer constant on impedance-controlled nets", "none stated" },
    { "HS-009", "Keep parallel run length short", "none stated" },
    { "HS-010", "Spacing from fast traces to pours and planes on the same layer", "3W (ALT-XTALK, for guard traces and pours); ALT-DEBATE calls 3W \"overly conservative\"; data ≥1W from a copper plane. See K4. Recommended: 3W on..." },
    { "HS-011", "Adjacent signal layers: no broadside overlap; cross at 90°", "none stated" },
    { "HS-012", "Guard traces work only in stripline, grounded at both ends", "guard spacing 3W." },
    { "HS-013", "Spacing from a pair to other pairs and nets", "pair-to-pair ≥5× intra-pair spacing (ALT-DIFFX, see K9); TX to RX pairs ≥5× trace width; USB pair to other traces ≥1.27 mm (50 mil). The 0.002..." },
    { "HS-014", "USB 2.0 D+/D− impedance: 90 Ω differential", "90 Ω ±10 % (ESP-S3, JLC-USBC; ALT-USB2 target); ±15 % (TI-149; X7 snippet), see K8; 85 Ω depending on stackup (JLC-USBC FAQ). Examples: 16 mil..." },
    { "HS-015", "USB pair on one layer, coupled, with constant width and gap", "none stated" },
    { "HS-016", "USB intra-pair length match", "5 mil (JLC-USBC FAQ; ≈5 mil in a USB 3 example, JLC-USB3); 50 mil (JLC-USBC FAQ \"USB 2.0 up to ±50 mil\"; X7; U-TI-SLLA414); 150 mil; 200 mil..." },
    { "HS-017", "USB route length", "< 19 mm (0.75 in) without impedance control; critical length 0.3 in at a 10 % limit, 0.75 in at 25 %. > 203 mm (8 in) needs SI review. ≤4 in..." },
    { "HS-018", "USB vias: as few as possible, at most 2 layer changes, the same count on both members", "minimise; at most 2 per line; matched via counts per pair; ≈2 in of length lost per via (JLC-USB3, unverified as a general number). See K23...." },
    { "HS-019", "USB series resistors and termination", "15, 22 or 45 Ω typical, near the connector; 27 Ω for TUSB2077A. TI-149: no termination or coupling cap is needed on the HS pair. See K26. The..." },
    { "HS-020", "USB coplanar ground pour beside the pair, stitched", "none stated" },
    { "HS-021", "USB-C CC lines wide; 5.1 kΩ pull-down on sink-only devices", "none stated" },
    { "HS-022", "Tune differential pairs with sawtooth or accordion, not trombone", "extension between W and 3W; \"S–2S\" spacing (S not defined). Use trombones only on buses, at the end where the mismatch arises." },
    { "HS-023", "Spacing between serpentine legs", "≥3W centre to centre vs 3W–4W, see K27; runs under 100 mil with 45° arcs. Loosely coupled pairs are less affected." },
    { "HS-024", "Keep stubs short", "under 0.3/Gbps inches (Bogatin, via SIJ-STUB); a quarter-wave stub ≈ 3/Gbps inches. 12 Gbps → 0.025 in; 30 Gbps ≈ 10 mil; USB HS (0.48 Gb/s) →..." },
    { "HS-025", "Point to point: no branches on fast nets", "none stated" },
    { "HS-026", "Via stubs: back-drill on thick boards at high data rates", "stub > 0.3/Gbps inches. Stubs matter from 2.5 Gb/s. At 12 Gbps through a 0.25 in backplane, back-drilling is imperative." },
    { "HS-027", "Minimise layer changes on fast nets", "one layer where possible; > 2 vias per critical net (F's proposal, unverified); per-net cap set by the user. Avoid layer changes on clocks in..." },
    { "HS-029", "Crystal and load caps close to the MCU", "oscillator and load caps within 12 mm (0.5 in) of the MCU pins; crystal \"close to the clock pin\"." },
    { "HS-031", "Crystal at least a minimum distance from the chip clock pin (ESP32)", "≥2.0 mm vs ≥2.7 mm, see K7. Recommended 2.7 mm until the ESP32-S3 PDF is checked." },
    { "HS-033", "Ground guard and stitching around the crystal", "none stated" },
    { "HS-034", "Load caps on the same side as the crystal, one on each side, at the end of the clock trace", "none stated" },
    { "HS-035", "Load cap value: C = 2·(CL − Cstray)", "none stated" },
    { "HS-036", "Clock traces short, direct, away from connectors and I/O", "none stated" },
    { "HS-037", "Match clock lengths across multiple loads", "none stated" },
    { "HS-038", "SDIO on one layer, length-matched to CLK, 50 Ω", "CMD and DATA0–3 within ±1.27 mm (50 mil) of CLK; total GPIO-to-host length ≈ ≤50.8 mm (2000 mil); no layer crossings; 50 Ω ±10 %. 20 ps skew /..." },
    { "HS-039", "QSPI / Octal SPI to flash and PSRAM", "lengths within 0.254 mm (10 mil). Spacing per HS-008 and HS-010. ESP-S3: route SPI on an inner layer, match Octal SPI lengths, put 0 Ω series..." },
    { "HS-040", "UART on the top layer, short and ground-stitched; series resistor near the chip", "none stated" },
    { "HS-041", "SPI length and frequency limits", "none stated" },
    { "HS-042", "I2C limits", "none stated" },
    { "HS-043", "RGB parallel bus length matching", "none stated" },
    { "HS-044", "High-speed LCD bus on inner layers", "none stated" },
    { "RF-002", "Antenna at a board corner, feed near the edge", "none stated" },
    { "RF-003", "Parts below an 8° line from the antenna base", "none stated" },
    { "RF-004", "The antenna's ground-plane needs come from its datasheet", "none stated" },
    { "RF-005", "Multiple antennas on separate corners, rotated 90° or 180°", "isolation at least −10 dB up to 1 GHz. \"−20 dB for 20 GHz\" is likely a typo (unverified)." },
    { "RF-006", "Metal housing parts ≥15 mm from the antenna", "none stated" },
    { "RF-008", "RF pin to matching network under 10 mm", "none stated" },
    { "RF-009", "Nothing under the RF trace on the reference layer; all layers clear under the IPEX connector", "none stated" },
    { "RF-010", "Grounded coplanar waveguide: pour tied down with vias; impedance set by width and gap", "none stated" },
    { "RF-011", "Via-fence resonance outside the operating band", "none stated" },
    { "RF-012", "Use a field solver for CPW; online calculators are approximate", "none stated" },
    { "RF-013", "0201 matching parts close to the chip pin, in a zigzag; antenna-side CLC close to the antenna", "none stated" },
    { "RF-014", "Stub on the shunt-cap ground pad: 15 mil, 100 Ω ±10 %; clear L2 under it", "none stated" },
    { "RF-015", "Keep RF away from digital and switching circuits; keep the antenna away from crystals, DDR, clocks, USB and UART", "none stated" },
    { "RF-016", "TVS as close to the connector as the design rules allow", "good 2 mm vs poor 15 mm (JLC-ESD example; X11 in M)." },
    { "RF-017", "Protected line runs straight from connector to TVS: no stub, no via", "none stated" },
    { "RF-018", "Protected IC farther from the TVS than the TVS is from the connector", "none stated" },
    { "RF-019", "Low-inductance TVS ground", "none stated" },
    { "RF-020", "Corners on protected lines no sharper than 45°; curves preferred", "none stated" },
    { "RF-021", "Fab tolerance on ESD paths", "none stated" },
    { "RF-022", "Thin dielectric to the plane under the ESD path", "none stated" },
    { "RF-023", "Chassis screw connected to ground near the TVS and connector", "none stated" },
    { "RF-024", "TVS capacitance must suit the data rate", "none stated" },
    { "RF-025", "Connectors at the board edge; USB-C body 3–5 mm from the edge", "none stated" },
    { "RF-026", "Order outward from the connector: ESD, then CMC, then filter caps; ESD and CM parts within 1.5 mm", "none stated" },
    { "RF-027", "Regulator near the USB connector in USB PD designs", "none stated" },
    { "RF-028", "Ground pour and stitching around the USB-C connector", "none stated" },
    { "RF-029", "Ferrite at the board exit or at the noise source", "none stated" },
    { "RF-030", "Filter on the input side of a supply", "none stated" },
    { "RF-031", "Ferrites work at ≈100 MHz–1 GHz and saturate at high DC current", "none stated" },
    { "RF-032", "No ferrite between a regulator output and digital supply pins, or on a VRM output", "none stated" },
    { "RF-033", "Never bridge split grounds with a ferrite", "none stated" },
    { "RF-034", "No ferrite between analog and digital supplies while the grounds are split", "none stated" },
    { "RF-035", "A bead plus a cap can resonate (up to ≈10 dB gain): add series resistance", "none stated" },
    { "RF-036", "Shielded display connector; ferrite on the clock and LCD supply", "none stated" },
    { "RF-037", "Ferrite directly on connector pins vs a 0 Ω trial", "none stated" },
    { "RF-038", "Sensor and audio layout", "none stated" },
    { "MFG-003", "Same-net copper spacing ≥0.25 mm", "none stated" },
    { "MFG-005", "Preferred via size", "drill ≥0.20 mm with pad ≥0.40 mm; 0.20/0.45 mm on BGA; 0.3/0.6 mm typical for stitching; 0.7/0.3 mm carries ≈1–2 A, with a 0.2 mm ring." },
    { "MFG-007", "NPTH holes", "hole ≥0.50 mm; NPTH pad ring ≥0.45 mm. Eurocircuits: non-plated connected holes ring ≥0.30 mm (X15, unverified). See K24." },
    { "MFG-010", "Castellated holes ≥1 mm from the edge", "none stated" },
    { "MFG-011", "Solder-mask bridge", "0.10 mm (green, red, yellow, blue, purple) and 0.13 mm (black, white) at 1 oz; 0.20 mm for any colour at 2 oz. Mask expansion 0.05 mm per side." },
    { "MFG-012", "Copper ≥0.09 mm from a solder-mask opening", "none stated" },
    { "MFG-013", "Silkscreen clear of pads and vias", "silk ≥0.15 mm from pads; 0.25 mm preferred. No overlap with pads, vias or mask openings; fab auto-clip at 0.15 mm (unverified). See K25." },
    { "MFG-014", "Silk line width and text size", "line ≥0.15 mm; text ≥1.0 mm high; width:height 1:6." },
    { "MFG-016", "Enter pads on their centreline", "endpoint offset > 25 % of the pad radius (F's proposal, unverified)." },
    { "MFG-017", "Teardrops at weak pad and via junctions", "teardrop length 100–300 % of W; 100 % = 2× W (Autodesk); teardrop every junction when pad − drill < 0.5 mm (low-quality source)." },
    { "MFG-018", "Thermal relief spokes and gap", "4 spokes, no more. Spoke ≈0.2 mm (8 mil) with a 0.254 mm (10 mil) gap. Spoke ≥0.20 mm and ≥30 % above the fab minimum (JLC-TR, citing IPC-2221B..." },
    { "MFG-019", "No thermal relief on vias in a pour; relieve the SMD pad instead", "none stated" },
    { "MFG-020", "Solid connection for high current, thermal pads, thermal vias, and RF/shield grounds", "> 3 A continuous. IPC-7093: direct copper with a via array for bottom-terminated parts (cited by JLC-TR). Thermal vias connect fully, with no..." },
    { "MFG-021", "Tent vias by default", "none stated" },
    { "MFG-022", "Tented via drill ≤0.4 mm preferred, never over 0.5 mm", "none stated" },
    { "MFG-023", "Untented via ≥0.2 mm from other exposed copper (HASL)", "none stated" },
    { "MFG-024", "Via-in-pad must be filled and capped; prefer a dog-bone", "no ink plug within 0.35 mm of a mask opening; epoxy fill suits via-in-pad. The main research found no authoritative via-in-pad specification." },
    { "MFG-025", "Fan-out method by BGA pitch", "none stated" },
    { "MFG-026", "BGA pad-to-trace ≥0.10 mm (0.09 mm locally)", "none stated" },
    { "MFG-027", "ENIG finish for BGA pads of 0.20–0.25 mm", "none stated" },
    { "MFG-028", "Copper balance and a symmetric stackup", "none stated" },
    { "MFG-029", "No thin copper slivers", "< 0.1 mm (unverified). A forum report has a sliver shorting a connector shell." },
    { "MFG-030", "Zero DRC errors; re-run DRC after large routing changes", "none stated" },
    { "MFG-031", "Check the Gerbers in an external viewer", "none stated" },
    { "MFG-032", "Test points reachable and not under parts", "none stated" },
    { "STRAT-001", "Classify every net by role", "none stated" },
    { "STRAT-002", "Width by function, from board rules: never one width for every net", "none stated" },
    { "STRAT-003", "Route power first, highest-current branches first", "none stated" },
    { "STRAT-004", "Then critical signals: clocks, differential pairs, DDR, RF, analog references, other digital, GPIO", "none stated" },
    { "STRAT-005", "Place and lock the critical parts before routing", "none stated" },
    { "STRAT-006", "Place GND vias and BGA/QFN fan-out before routing other nets nearby", "none stated" },
    { "STRAT-007", "One preferred routing direction per signal layer", "none stated" },
    { "STRAT-008", "Rip up and retry with a bounded number of blockers", "none stated" },
    { "STRAT-009", "ESP32 module: follow the vendor's reference layout", "none stated" },
};

} // namespace


std::string RoutingRulesPrompt()
{
    std::ostringstream out;

    out << "Routing rules the engine does not measure. Follow them yourself; threshold in brackets.\n";

    for( const PROMPT_RULE& r : PROMPT_RULES )
        out << r.id << " " << r.title << " [" << r.threshold << "]\n";

    return out.str();
}
