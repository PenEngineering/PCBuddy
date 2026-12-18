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

#include <pcbuddy/pcb/rf_sim.h>

#include <base_units.h>
#include <board.h>
#include <board_design_settings.h>
#include <board_stackup_manager/board_stackup.h>
#include <footprint.h>
#include <geometry/shape_poly_set.h>
#include <pad.h>
#include <pcb_track.h>

#include <wx/process.h>
#include <wx/utils.h>

#include <pcbuddy/agent/tool_registry.h>
#include <pcbuddy/pcb/routing_tools.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <complex>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <map>
#include <set>
#include <sstream>
#include <thread>

namespace fs = std::filesystem;
using json = nlohmann::json;

namespace
{

constexpr auto JOB_TIMEOUT = std::chrono::minutes( 90 );

/// Runs inside python3 with openEMS.  Reads the job, builds the model, runs it and writes result.json, or error.txt.
/// Copper is a zero-thickness sheet at the middle of its layer, as is usual for microstrip work in openEMS.
const char* const RUNNER = R"PY(
import json, os, sys, time, traceback
import numpy as np

job_path, out = sys.argv[1], sys.argv[2]
os.dup2(os.open(out + '/log.txt', os.O_WRONLY | os.O_CREAT | os.O_TRUNC), 1)  # the engine's progress, read back for the status


def status(text):
    open(out + '/status.txt', 'w').write(text)


try:
    from CSXCAD import ContinuousStructure
    from openEMS import openEMS
    from openEMS.physical_constants import C0, EPS0

    t0 = time.time()
    j = json.load(open(job_path))
    f0, f1 = j['f_hz']
    fmid, fspan = (f0 + f1) / 2, (f1 - f0) / 2
    x0, y0, x1, y1 = j['box']
    zs = [l['z'] for l in j['layers']]
    zlo, zhi = min(zs) - j['air_mm'], max(zs) + j['air_mm']
    lat = j['air_mm'] if j.get('far_field_hz') else 0  # air round the board, so the NF2FF box meets no copper or dielectric

    fdtd = openEMS(NrTS=j['max_timesteps'], EndCriteria=j['end_criteria'])
    fdtd.SetGaussExcite(fmid, fspan)
    fdtd.SetBoundaryCond(['PML_8'] * 6)
    csx = ContinuousStructure()
    fdtd.SetCSX(csx)
    mesh = csx.GetGrid()
    mesh.SetDeltaUnit(1e-3)

    for i, d in enumerate(j['dielectrics']):
        m = csx.AddMaterial('d%d' % i, epsilon=d['er'], kappa=2 * np.pi * fmid * EPS0 * d['er'] * d['tand'])
        m.AddBox([x0, y0, d['z0']], [x1, y1, d['z1']], priority=1)

    cu = csx.AddMetal('cu')
    for l in j['layers']:
        for poly in l['polys']:
            cu.AddPolygon(np.array(poly).T, 'z', l['z'], priority=10)
    for v in j['vias']:
        cu.AddCylinder([v['x'], v['y'], v['z0']], [v['x'], v['y'], v['z1']], radius=v['r'], priority=10)

    ports = []
    hx, hy = set(j['hints_x'] + [x0 - lat, x0, x1, x1 + lat]), set(j['hints_y'] + [y0 - lat, y0, y1, y1 + lat])
    for n, p in enumerate(j['ports']):
        wx, wy = p["wx"] / 2, p["wy"] / 2
        start, stop = [p["x"] - wx, p["y"] - wy, p["z0"]], [p["x"] + wx, p["y"] + wy, p["z1"]]
        ports.append(fdtd.AddLumpedPort(n + 1, j['z0_ohm'], start, stop, 'z', 1.0 if n == 0 else 0.0, priority=5))
        hx.update([p["x"] - wx, p["x"], p["x"] + wx])
        hy.update([p["y"] - wy, p["y"], p["y"] + wy])

    er_max = max([d['er'] for d in j['dielectrics']] + [1.0])
    res = C0 / (f1 * np.sqrt(er_max)) / 1e-3 / j['cells_per_wavelength']
    res = min(res, min(d['z1'] - d['z0'] for d in j['dielectrics']) / j['dielectric_cells'])
    # Lines closer than a third of a cell force tiny timesteps for no accuracy: keep the first of each cluster, and always the ports'
    def thin(lines, keep):
        out = []
        for v in sorted(set(lines) | set(keep)):
            if out and v - out[-1] < res / 3 and v not in keep:
                continue
            if out and out[-1] not in keep and v - out[-1] < res / 3:
                out.pop()
            out.append(v)
        return out
    def apart(vs, fixed):  # round pad corners give vertices a hair apart; one line per 0.1 mm is enough
        out = sorted(fixed)
        for v in sorted(set(vs)):
            if min(abs(v - o) for o in out) >= 0.1:
                out.append(v)
        return set(out)
    keep_x, keep_y = {x0 - lat, x0, x1, x1 + lat}, {y0 - lat, y0, y1, y1 + lat}
    for p in j['ports']:
        keep_x.update([p["x"] - p["wx"] / 2, p["x"], p["x"] + p["wx"] / 2])
        keep_y.update([p["y"] - p["wy"] / 2, p["y"], p["y"] + p["wy"] / 2])
    keep_x, keep_y = apart(j['near_x'], keep_x), apart(j['near_y'], keep_y)
    mesh.AddLine('x', thin(hx, keep_x))
    mesh.AddLine('y', thin(hy, keep_y))
    zl = set(zs + [zlo, zhi])
    for d in j['dielectrics']:
        n = max(3, int(np.ceil((d['z1'] - d['z0']) / res)))
        zl.update(np.linspace(d['z0'], d['z1'], n + 1))
    mesh.AddLine('z', sorted(zl))
    for axis in 'xyz':
        mesh.SmoothMeshLines(axis, res, 1.4)

    nf2ff = fdtd.CreateNF2FFBox() if j.get('far_field_hz') else None

    cells = int(np.prod([len(mesh.GetLines(a)) - 1 for a in 'xyz']))
    if cells > j['max_cells']:
        raise RuntimeError('%d cells is over the limit of %d; shrink the region, lower the top frequency or raise max_cells'
                           % (cells, j['max_cells']))
    status('running %d cells' % cells)

    sim = out + '/sim'
    fdtd.Run(sim, cleanup=True, verbose=0, numThreads=j['threads'])

    f = np.linspace(f0, f1, j['points'])
    for p in ports:
        p.CalcPort(sim, f, ref_impedance=j['z0_ohm'])
    s11 = ports[0].uf_ref / ports[0].uf_inc
    db = lambda s: (20 * np.log10(np.maximum(np.abs(s), 1e-12))).tolist()
    res_out = {'freq_ghz': (f / 1e9).tolist(), 's11_db': db(s11), 's11_re': s11.real.tolist(), 's11_im': s11.imag.tolist(),
               'z0_ohm': j['z0_ohm'], 'cells': cells}
    if len(ports) > 1:
        s21 = ports[1].uf_ref / ports[0].uf_inc
        res_out['s21_db'] = db(s21)
        res_out['s21_phase_deg'] = np.degrees(np.angle(s21)).tolist()
    if nf2ff is not None:
        status('far field')
        ff = j['far_field_hz']
        p_sweep = ports[0].P_acc.tolist()
        ports[0].CalcPort(sim, [ff], ref_impedance=j['z0_ohm'])
        p_acc = float(ports[0].P_acc[0])
        theta, phi = np.arange(0.0, 181.0, 5.0), np.arange(0.0, 360.0, 45.0)
        r = nf2ff.CalcNF2FF(sim, ff, theta, phi)
        e2 = np.abs(r.E_norm[0]) ** 2
        eff = float(r.Prad[0]) / p_acc if p_acc > 0 else 0.0
        gain = float(r.Dmax[0]) * eff * e2 / np.max(e2)
        gdb = (10 * np.log10(np.maximum(gain, 1e-4)))
        it, ip = np.unravel_index(np.argmax(e2), e2.shape)
        if not (np.isfinite([eff, float(r.Dmax[0]), p_acc, float(r.Prad[0])]).all() and min(float(r.Dmax[0]), p_acc, float(r.Prad[0])) > 0):
            res_out['far_field_error'] = 'not positive and finite: accepted %g W (sweep max %g W), radiated %g W, Dmax %g' % (p_acc, max(p_sweep), float(r.Prad[0]), float(r.Dmax[0]))
        else:
          res_out['far_field'] = {'ghz': ff / 1e9, 'efficiency': eff, 'directivity_dbi': 10 * np.log10(float(r.Dmax[0])),
                                'accepted_w': p_acc, 'radiated_w': float(r.Prad[0]),
                                'peak_gain_dbi': float(gdb[it, ip]), 'peak_theta_deg': float(theta[it]),
                                'peak_phi_deg': float(phi[ip]), 'theta_deg': theta.tolist(), 'phi_deg': phi.tolist(),
                                'gain_dbi': gdb.T.tolist()}
    res_out['runtime_s'] = round(time.time() - t0, 1)
    json.dump(res_out, open(out + '/result.json', 'w'))
except Exception as e:
    open(out + '/error.txt', 'w').write(('%s: %s' % (type(e).__name__, e)) + '\n' + traceback.format_exc()[-600:])
)PY";


struct JOB
{
    long                                  pid;
    fs::path                              dir;
    std::chrono::steady_clock::time_point start;
    bool                                  stackupAssumed;
    std::string                           label; ///< "C61.2 to C61.1"
    double                                f0 = 0, f1 = 0; ///< GHz
    bool                                  notify = true; ///< wake the agent when it ends
    bool                                  announced = false;
    std::string                           state = "running"; ///< running, done or failed
    std::string                           error;
    json                                  result; ///< the done answer, with the full series
    long                                  runtime = 0;
};


std::map<std::string, JOB>& jobs()
{
    static std::map<std::string, JOB> s_jobs;
    return s_jobs;
}


double mm( int aIU )
{
    return pcbIUScale.IUTomm( aIU );
}


/// A pad by "REF.NUMBER", or an error.
PAD& findPad( BOARD& aBoard, const std::string& aName )
{
    size_t     dot = aName.rfind( '.' );
    FOOTPRINT* fp = dot == std::string::npos ? nullptr
                                             : aBoard.FindFootprintByReference( wxString::FromUTF8( aName.substr( 0, dot ) ) );
    PAD*       pad = fp ? fp->FindPadByNumber( wxString::FromUTF8( aName.substr( dot + 1 ) ) ) : nullptr;

    if( !pad )
        throw TOOL_ERROR( "simulate_rf: no pad " + aName );

    return *pad;
}


/// One copper layer of the stackup, with the height of its middle above the lowest copper.
struct COPPER_AT
{
    PCB_LAYER_ID layer;
    double       z;
};


/// The coppers of the stackup top to bottom, and the dielectric between each pair of them.
/// True when the board has no stackup and the default for its copper count stood in.
bool readStackup( BOARD& aBoard, std::vector<COPPER_AT>& aCoppers, json& aDielectrics )
{
    BOARD_DESIGN_SETTINGS& bds = aBoard.GetDesignSettings();

    BOARD_STACKUP        fallback;
    const BOARD_STACKUP* stackup = &bds.GetStackupDescriptor();
    bool                 assumed = !bds.m_HasStackup || stackup->GetList().empty();

    if( assumed )
    {
        fallback.BuildDefaultStackupList( &bds, aBoard.GetCopperLayerCount() );
        stackup = &fallback;
    }

    struct SLAB
    {
        double thickness = 0, er = 0, tand = 0;
    };

    std::vector<double>              copperT; // mm, in order
    std::vector<std::vector<SLAB>>   between; // between[i] sits under copper i

    for( BOARD_STACKUP_ITEM* item : stackup->GetList() )
    {
        if( item->GetType() == BS_ITEM_TYPE_COPPER )
        {
            aCoppers.push_back( { item->GetBrdLayerId(), 0 } );
            copperT.push_back( mm( item->GetThickness() ) );
            between.emplace_back();
        }
        else if( item->GetType() == BS_ITEM_TYPE_DIELECTRIC && !between.empty() )
        {
            for( int s = 0; s < item->GetSublayersCount(); ++s )
                between.back().push_back( { mm( item->GetThickness( s ) ), item->GetEpsilonR( s ), item->GetLossTangent( s ) } );
        }
    }

    if( aCoppers.size() < 2 )
        throw TOOL_ERROR( "simulate_rf: needs a stackup with at least two copper layers" );

    // Heights go up from the lowest copper's middle, between middles
    std::vector<double> gap( aCoppers.size() - 1, 0 );
    double              z = 0;

    for( int i = int( aCoppers.size() ) - 2; i >= 0; --i )
    {
        double t = 0, er = 0, tand = 0;

        for( const SLAB& s : between[i] )
        {
            t += s.thickness;
            er += s.er * s.thickness;
            tand += s.tand * s.thickness;
        }

        if( t <= 0 )
            throw TOOL_ERROR( "simulate_rf: no dielectric under " + std::string( LSET::Name( aCoppers[i].layer ).utf8_string() ) );

        // Sheets sit at the middle of each copper, so the slab spans that much more than the dielectric
        double span = t + ( copperT[i] + copperT[i + 1] ) / 2;
        double lower = z;

        z += span;
        aCoppers[i + 1].z = lower;
        aCoppers[i].z = z;
        aDielectrics.push_back( { { "z0", lower }, { "z1", z }, { "er", er / t }, { "tand", tand / t } } );
    }

    return assumed;
}


const COPPER_AT& copperOf( const std::vector<COPPER_AT>& aCoppers, PCB_LAYER_ID aLayer )
{
    for( const COPPER_AT& c : aCoppers )
    {
        if( c.layer == aLayer )
            return c;
    }

    throw TOOL_ERROR( "simulate_rf: " + std::string( LSET::Name( aLayer ).utf8_string() ) + " is not a copper layer of the stackup" );
}


double rounded( double aValue )
{
    return std::round( aValue * 1e4 ) / 1e4;
}

} // namespace


json RfJobGeometry( BOARD& aBoard, const json& aArgs )
{
    std::vector<std::string> names = aArgs.at( "ports" ).get<std::vector<std::string>>();

    if( names.empty() || names.size() > 2 )
        throw TOOL_ERROR( "simulate_rf: give one or two ports, as pads like J1.1" );

    double f0 = aArgs.at( "freq_start_ghz" ).get<double>() * 1e9;
    double f1 = aArgs.at( "freq_stop_ghz" ).get<double>() * 1e9;
    double farGhz = aArgs.value( "far_field_ghz", 0.0 );
    bool   quick = aArgs.value( "quick", false );
    // A far-field run needs room for the near field: a tenth of a wavelength unless told otherwise
    double room = farGhz > 0 ? std::max( 3.0, 29.98 / farGhz ) : 3.0;
    double margin = aArgs.value( "margin_mm", room );
    int    points = aArgs.value( "points", 101 );

    if( f0 <= 0 || f1 <= f0 )
        throw TOOL_ERROR( "simulate_rf: freq_stop_ghz must be above freq_start_ghz, which must be above 0" );

    if( farGhz < 0 || ( farGhz > 0 && ( farGhz * 1e9 < f0 || farGhz * 1e9 > f1 ) ) )
        throw TOOL_ERROR( "simulate_rf: far_field_ghz must lie inside the simulated band" );

    if( margin < 0.5 || points < 2 || points > 2001 )
        throw TOOL_ERROR( "simulate_rf: margin_mm must be at least 0.5 and points from 2 to 2001" );

    std::vector<COPPER_AT> coppers;
    json                   dielectrics = json::array();

    bool stackupAssumed = readStackup( aBoard, coppers, dielectrics );

    // The reference plane is the next copper in from the port's outer layer, unless one is named
    PCB_LAYER_ID reference = UNDEFINED_LAYER;

    if( aArgs.contains( "reference_layer" ) )
    {
        reference = aBoard.GetLayerID( wxString::FromUTF8( aArgs["reference_layer"].get<std::string>() ) );
        copperOf( coppers, reference );
    }

    json            ports = json::array();
    std::set<int>   nets;
    BOX2D           box;
    bool            boxed = false;

    auto grow = [&]( const VECTOR2I& aAt )
    {
        VECTOR2D p( mm( aAt.x ), mm( aAt.y ) );

        if( boxed )
            box.Merge( p );
        else
            box = BOX2D( p, VECTOR2D( 0, 0 ) );

        boxed = true;
    };

    for( const std::string& name : names )
    {
        PAD&         pad = findPad( aBoard, name );
        PCB_LAYER_ID layer = pad.IsOnLayer( F_Cu ) ? F_Cu : pad.GetLayer();
        const auto&  at = copperOf( coppers, layer );
        PCB_LAYER_ID ref = reference;

        if( ref == UNDEFINED_LAYER )
        {
            if( layer != coppers.front().layer && layer != coppers.back().layer )
                throw TOOL_ERROR( "simulate_rf: " + name + " is on an inner layer; give reference_layer" );

            ref = layer == coppers.front().layer ? coppers[1].layer : coppers[coppers.size() - 2].layer;
        }

        if( ref == layer )
            throw TOOL_ERROR( "simulate_rf: the reference layer is the signal layer of " + name );

        VECTOR2I size = pad.GetSize( layer );

        ports.push_back( { { "pad", name },
                           { "layer", std::string( LSET::Name( layer ).utf8_string() ) },
                           { "reference", std::string( LSET::Name( ref ).utf8_string() ) },
                           { "x", mm( pad.GetPosition().x ) },
                           { "y", -mm( pad.GetPosition().y ) },
                           { "wx", mm( size.x ) },
                           { "wy", mm( size.y ) },
                           { "z0", copperOf( coppers, ref ).z },
                           { "z1", at.z } } );

        if( pad.GetNetCode() > 0 )
            nets.insert( pad.GetNetCode() );

        grow( pad.GetPosition() );
    }

    // The region is the ports' nets and a margin round them.  The widest track also sets the finest mesh.
    std::set<double> hintX, hintY;

    for( PCB_TRACK* t : aBoard.Tracks() )
    {
        if( !nets.count( t->GetNetCode() ) )
            continue;

        BOX2I b = t->GetBoundingBox();

        grow( b.GetOrigin() );
        grow( b.GetEnd() );

        if( t->Type() == PCB_VIA_T )
            continue;

        double halfW = mm( t->GetWidth() ) / 2;

        for( const VECTOR2I& p : { t->GetStart(), t->GetEnd() } )
        {
            for( double dx : { -halfW, 0.0, halfW } )
                hintX.insert( rounded( mm( p.x ) + dx ) );

            for( double dy : { -halfW, 0.0, halfW } )
                hintY.insert( rounded( -mm( p.y ) + dy ) );
        }
    }

    double x0 = box.GetLeft() - margin, x1 = box.GetRight() + margin;
    double yTop = box.GetTop() - margin, yBot = box.GetBottom() + margin; // board y, down

    SHAPE_POLY_SET crop;

    crop.NewOutline();
    crop.Append( pcbIUScale.mmToIU( x0 ), pcbIUScale.mmToIU( yTop ) );
    crop.Append( pcbIUScale.mmToIU( x1 ), pcbIUScale.mmToIU( yTop ) );
    crop.Append( pcbIUScale.mmToIU( x1 ), pcbIUScale.mmToIU( yBot ) );
    crop.Append( pcbIUScale.mmToIU( x0 ), pcbIUScale.mmToIU( yBot ) );

    json layers = json::array();

    for( const COPPER_AT& c : coppers )
    {
        SHAPE_POLY_SET copper;

        aBoard.ConvertBrdLayerToPolygonalContours( c.layer, copper );
        copper.BooleanIntersection( crop );
        copper.Fracture();

        json polys = json::array();

        for( int i = 0; i < copper.OutlineCount(); ++i )
        {
            json ring = json::array();

            for( const VECTOR2I& p : copper.COutline( i ).CPoints() )
                ring.push_back( { rounded( mm( p.x ) ), rounded( -mm( p.y ) ) } );

            polys.push_back( ring );
        }

        layers.push_back( { { "layer", std::string( LSET::Name( c.layer ).utf8_string() ) }, { "z", c.z }, { "polys", polys } } );
    }

    for( const json& port : ports )
    {
        for( const json& layer : layers )
        {
            if( layer["layer"] == port["reference"] && layer["polys"].empty() )
                throw TOOL_ERROR( "simulate_rf: no copper on " + port["reference"].get<std::string>()
                                  + " near " + port["pad"].get<std::string>() + " to act as the reference plane" );
        }
    }

    // A pour edge a clearance away from a pad must get its own mesh line, or the pour snaps onto the pad and shorts the port
    std::vector<double> nearX, nearY;

    for( const json& port : ports )
    {
        for( const json& layer : layers )
        {
            for( const json& ring : layer["polys"] )
            {
                for( const json& p : ring )
                {
                    if( std::hypot( p[0].get<double>() - port["x"].get<double>(),
                                    p[1].get<double>() - port["y"].get<double>() ) < 2.0 )
                    {
                        nearX.push_back( p[0] );
                        nearY.push_back( p[1] );
                    }
                }
            }
        }
    }

    json vias = json::array();

    for( PCB_TRACK* t : aBoard.Tracks() )
    {
        if( t->Type() != PCB_VIA_T )
            continue;

        PCB_VIA* via = static_cast<PCB_VIA*>( t );
        double   x = mm( via->GetPosition().x ), y = mm( via->GetPosition().y );

        if( x < x0 || x > x1 || y < yTop || y > yBot )
            continue;

        try
        {
            vias.push_back( { { "x", rounded( x ) }, { "y", rounded( -y ) },
                              { "r", mm( via->GetDrillValue() ) / 2 },
                              { "z0", copperOf( coppers, via->BottomLayer() ).z },
                              { "z1", copperOf( coppers, via->TopLayer() ).z } } );
        }
        catch( const TOOL_ERROR& )
        {
            continue; // a via to a layer the stackup lacks cannot be modelled
        }
    }

    return { { "f_hz", { f0, f1 } },
             { "points", points },
             { "z0_ohm", aArgs.value( "z0_ohm", 50.0 ) },
             { "box", { rounded( x0 ), rounded( -yBot ), rounded( x1 ), rounded( -yTop ) } },
             { "air_mm", aArgs.value( "air_mm", room ) },
             { "far_field_hz", farGhz * 1e9 },
             { "cells_per_wavelength", aArgs.value( "cells_per_wavelength", quick ? 10 : 20 ) },
             { "dielectric_cells", quick ? 2 : 4 },
             { "max_cells", aArgs.value( "max_cells", 15000000 ) },
             { "max_timesteps", aArgs.value( "max_timesteps", 300000 ) },
             { "end_criteria", aArgs.value( "end_criteria", 1e-3 ) },
             { "threads", std::max( 1u, std::thread::hardware_concurrency() / 2 ) },
             { "dielectrics", dielectrics },
             { "stackup_assumed", stackupAssumed },
             { "layers", layers },
             { "vias", vias },
             { "ports", ports },
             { "near_x", nearX },
             { "near_y", nearY },
             { "hints_x", std::vector<double>( hintX.begin(), hintX.end() ) },
             { "hints_y", std::vector<double>( hintY.begin(), hintY.end() ) } };
}


namespace
{

fs::path openEmsHome()
{
    return fs::path( wxGetHomeDir().ToStdString() ) / ".local/share/pcbuddy/openems";
}


/// True when aPython can import both openEMS modules.
bool pythonHasOpenEms( const std::string& aPython )
{
    std::vector<std::string> args = { aPython, "-c", "import openEMS, CSXCAD" };
    std::vector<char*>       argv;

    for( std::string& a : args )
        argv.push_back( a.data() );

    argv.push_back( nullptr );

    return wxExecute( argv.data(), wxEXEC_SYNC | wxEXEC_HIDE_CONSOLE ) == 0;
}


/// The python that runs the solver: PCBUDDY_OPENEMS_PYTHON, else the system python3 when it has openEMS,
/// else the one PCBuddy built.
std::string openEmsPython()
{
    if( const char* env = std::getenv( "PCBUDDY_OPENEMS_PYTHON" ); env && *env )
        return env;

    if( fs::exists( openEmsHome() / ".openems-ready" ) )
        return ( openEmsHome() / "venv/bin/python" ).string();

    return "python3";
}


/// Builds openEMS from source in the background on first use, like the Docling install.  Returns the status to
/// hand back while it runs, or null when a python with openEMS is ready.
json ensureOpenEms()
{
    static long s_pid = 0;

    if( const char* env = std::getenv( "PCBUDDY_OPENEMS_PYTHON" ); env && *env )
        return nullptr;

    fs::path home = openEmsHome();
    fs::path log = home.parent_path() / "openems-install.log";

    if( s_pid > 0 && wxProcess::Exists( s_pid ) )
        return { { "status", "installing" }, { "note", "openEMS is still being built.  Tell the user and call again later.  Log: " + log.string() } };

    s_pid = 0;

    if( fs::exists( home / ".openems-ready" ) || pythonHasOpenEms( "python3" ) )
        return nullptr;

    if( fs::exists( home / ".openems-failed" ) )
    {
        std::ifstream     in( log );
        std::stringstream ss;

        ss << in.rdbuf();

        std::string tail = ss.str();

        throw TOOL_ERROR( "the openEMS build failed; delete " + home.string() + " to try again after installing what it asks for, "
                          "or point PCBUDDY_OPENEMS_PYTHON at a python with openEMS.  End of the log:\n"
                          + tail.substr( tail.size() > 1500 ? tail.size() - 1500 : 0 ) );
    }

    // Paths are arguments of the script, never part of it.  The upstream script checks the system
    // libraries first and says what is missing.
    const char* script = R"(exec >"$2" 2>&1
set -e
mkdir -p "$1"
cd "$1"
[ -d src ] || git clone --recursive https://github.com/thliebig/openEMS-Project.git src
cd src
if ./update_openEMS.sh "$1" --python --python-use-network --disable-GUI; then touch "$1/.openems-ready"
else touch "$1/.openems-failed"; fi
)";

    std::error_code ec;
    fs::create_directories( home.parent_path(), ec );

    std::vector<std::string> args = { "sh", "-c", script, "sh", home.string(), log.string() };
    std::vector<char*>       argv;

    for( std::string& a : args )
        argv.push_back( a.data() );

    argv.push_back( nullptr );
    s_pid = wxExecute( argv.data(), wxEXEC_ASYNC | wxEXEC_HIDE_CONSOLE );

    if( s_pid <= 0 )
        throw TOOL_ERROR( "could not start the openEMS build; it needs sh, git and the openEMS build dependencies" );

    return { { "status", "installing" },
             { "note", "openEMS is not installed; building it now (15 to 30 minutes, once; needs git, cmake, a C++ "
                       "compiler, boost, hdf5, vtk, tinyxml and CGAL).  Tell the user and call simulate_rf again later.  Log: "
                           + log.string() } };
}


json startRun( BOARD& aBoard, const json& aArgs )
{
    json job = RfJobGeometry( aBoard, aArgs );

    if( json installing = ensureOpenEms(); !installing.is_null() )
        return installing;

    static int s_count = 0;

    std::string id = "rf" + std::to_string( ++s_count );
    fs::path    dir = fs::temp_directory_path() / ( "pcbuddy_" + id + "_" + std::to_string( wxGetProcessId() ) );

    fs::create_directories( dir );
    std::ofstream( dir / "job.json" ) << job.dump();
    std::ofstream( dir / "runner.py" ) << RUNNER;

    std::vector<std::string> args = { openEmsPython(), ( dir / "runner.py" ).string(), ( dir / "job.json" ).string(), dir.string() };
    std::vector<char*>       argv;

    for( std::string& a : args )
        argv.push_back( a.data() );

    argv.push_back( nullptr );

    // The paths go in argv, never through a shell
    long pid = wxExecute( argv.data(), wxEXEC_ASYNC | wxEXEC_HIDE_CONSOLE );

    if( pid <= 0 )
    {
        fs::remove_all( dir );
        throw TOOL_ERROR( "simulate_rf: could not run python at " + args[0] );
    }

    JOB& entry = jobs()[id];

    entry.pid = pid;
    entry.dir = dir;
    entry.start = std::chrono::steady_clock::now();
    entry.stackupAssumed = job.value( "stackup_assumed", false );
    entry.label = aArgs["ports"][0].get<std::string>();

    if( aArgs["ports"].size() > 1 )
        entry.label += " to " + aArgs["ports"][1].get<std::string>();

    entry.f0 = job["f_hz"][0].get<double>() / 1e9;
    entry.f1 = job["f_hz"][1].get<double>() / 1e9;
    entry.notify = aArgs.value( "notify", true );

    json out = { { "job", id },
                 { "status", "started" },
                 { "note", "Running openEMS in the background; it can take from a minute to an hour.  Call rf_sim_status "
                           "with this job to collect it." } };

    // get_stackup reports none for such a board, so say what the solver is using
    if( entry.stackupAssumed )
    {
        out["stackup"] = { { "assumed", true }, { "dielectrics", job["dielectrics"] } };
        out["note"] = out["note"].get<std::string>() + "  The board has no stackup, so KiCad's default for its copper count is "
                                                        "in use; the dielectrics (mm, er, tand) are in stackup.";
    }

    return out;
}


/// Every n-th point so a long sweep stays readable, always keeping the last.
json thin( const json& aResult )
{
    size_t n = aResult["freq_ghz"].size(), step = std::max<size_t>( 1, n / 20 );
    json   rows = json::array();

    for( size_t i = 0; i < n; i += step )
    {
        json row = { { "ghz", rounded( aResult["freq_ghz"][i].get<double>() ) },
                     { "s11_db", std::round( aResult["s11_db"][i].get<double>() * 10 ) / 10 } };

        if( aResult.contains( "s21_db" ) )
            row["s21_db"] = std::round( aResult["s21_db"][i].get<double>() * 10 ) / 10;

        rows.push_back( row );
    }

    return rows;
}


std::string readFile( const fs::path& aPath )
{
    std::ifstream     in( aPath );
    std::stringstream ss;

    ss << in.rdbuf();
    return ss.str();
}


/// Moves a running job to done or failed once its files, its process or the clock say so.
void advance( JOB& job )
{
    if( job.state != "running" )
        return;

    fs::path result = job.dir / "result.json", err = job.dir / "error.txt";
    auto     elapsed = std::chrono::duration_cast<std::chrono::seconds>( std::chrono::steady_clock::now() - job.start );

    auto fail = [&]( const std::string& aMessage )
    {
        job.state = "failed";
        job.error = aMessage;
        job.runtime = elapsed.count();
        fs::remove_all( job.dir );
    };

    if( fs::exists( err ) )
    {
        fail( "simulate_rf failed: " + readFile( err ) );
        return;
    }

    if( fs::exists( result ) )
    {
        json r = json::parse( readFile( result ) );

        fs::remove_all( job.dir );

        const auto& s11 = r["s11_db"];
        size_t      worst = size_t( std::max_element( s11.begin(), s11.end() ) - s11.begin() );
        size_t      best = size_t( std::min_element( s11.begin(), s11.end() ) - s11.begin() );

        job.result = { { "status", "done" },
                       { "points", thin( r ) },
                       { "worst_return_loss", { { "ghz", rounded( r["freq_ghz"][worst].get<double>() ) }, { "s11_db", s11[worst] } } },
                       { "best_match", { { "ghz", rounded( r["freq_ghz"][best].get<double>() ) }, { "s11_db", s11[best] } } },
                       { "cells", r["cells"] },
                       { "runtime_s", r["runtime_s"] },
                       { "assumed", { "Copper is a zero-thickness sheet in the middle of its layer",
                                      "Solder mask, silk and paste are left out",
                                      "Each port is a lumped source between the pad and its reference plane, so the pad "
                                      "transition is part of the result",
                                      "Open boundaries (PML); the region is cropped around the ports' nets" } },
                       { "freq_ghz", r["freq_ghz"] },
                       { "s11_re", r["s11_re"] },
                       { "s11_im", r["s11_im"] },
                       { "z0_ohm", r["z0_ohm"] },
                       { "s11_db", s11 } };

        if( r.contains( "s21_db" ) )
        {
            const auto& s21 = r["s21_db"];
            size_t      loss = size_t( std::min_element( s21.begin(), s21.end() ) - s21.begin() );

            job.result["s21_db"] = s21;
            job.result["worst_insertion_loss"] = { { "ghz", rounded( r["freq_ghz"][loss].get<double>() ) }, { "s21_db", s21[loss] } };
        }

        if( r.contains( "far_field" ) )
        {
            job.result["far_field"] = r["far_field"];
            job.result["assumed"].push_back( "Far field is sampled every 5 degrees in 8 cuts; efficiency is radiated power over the "
                                             "power the port accepts, so it includes conductor and dielectric loss but not a "
                                             "matching network, enclosure, battery or the rest of the board outside the cropped region" );
        }

        if( r.contains( "far_field_error" ) )
            job.result["far_field_error"] = "The far field could not be computed: " + r["far_field_error"].get<std::string>();

        if( job.stackupAssumed )
            job.result["assumed"].push_back( "The board has no stackup, so KiCad's default for its copper count was used (FR4, 1.6 mm); "
                                             "set one in Board Setup for real thicknesses and er" );

        job.state = "done";
        job.runtime = elapsed.count();
        return;
    }

    if( elapsed > JOB_TIMEOUT )
    {
        wxProcess::Kill( job.pid, wxSIGKILL );
        fail( "rf_sim_status: the run took over 90 minutes and was stopped" );
    }
    else if( !wxProcess::Exists( job.pid ) )
    {
        fail( "rf_sim_status: the solver exited without a result; is openEMS installed for that python?" );
    }
}


/// What the solver is doing; while it steps, how far it has got.  The excitation length is the least it can take: after
/// it the fields still have to die away, which takes as long again or more.
std::string phaseOf( const JOB& job )
{
    std::string phase = fs::exists( job.dir / "status.txt" ) ? readFile( job.dir / "status.txt" ) : "meshing";

    if( phase.rfind( "running", 0 ) != 0 || !fs::exists( job.dir / "log.txt" ) )
        return phase;

    std::string log = readFile( job.dir / "log.txt" );
    auto        after = [&]( const char* aKey ) -> const char*
    {
        size_t at = log.rfind( aKey );

        return at == std::string::npos ? nullptr : log.c_str() + at + std::strlen( aKey );
    };
    const char* step = after( "Timestep:" );
    const char* exc = after( "Excitation signal length is:" );
    const char* energy = after( "Energy:" );
    const char* rate = after( "s/TS" );

    if( !step || !exc )
        return phase;

    long   done = std::atol( step ), need = std::atol( exc );
    double perStep = 0;

    if( rate )
    {
        const char* open = rate;

        while( open > log.c_str() && *open != '(' )
            --open;

        perStep = std::atof( open + 1 );
    }

    phase += ", step " + std::to_string( done ) + " of at least " + std::to_string( need );

    if( done < need && perStep > 0 )
        phase += " (" + std::to_string( long( ( need - done ) * perStep / 60 ) + 1 ) + " min to go at least)";
    else if( energy )
    {
        const char* db = std::strchr( energy, '(' );

        if( db )
        {
            double sign = 1;

            for( ++db; *db == ' ' || *db == '-'; ++db )
                sign = *db == '-' ? -1 : sign;

            phase += ", fields " + std::to_string( long( sign * std::atof( db ) ) ) + " dB from their peak, stopping when they die away";
        }
    }

    return phase;
}


long elapsedOf( const JOB& job )
{
    return std::chrono::duration_cast<std::chrono::seconds>( std::chrono::steady_clock::now() - job.start ).count();
}


json status( const json& aArgs )
{
    std::string id = aArgs.at( "job" ).get<std::string>();
    auto        it = jobs().find( id );

    if( it == jobs().end() )
        throw TOOL_ERROR( "rf_sim_status: no job " + id );

    JOB& job = it->second;

    advance( job );
    job.announced = true;

    if( job.state == "failed" )
        throw TOOL_ERROR( job.error );

    if( job.state == "done" )
    {
        json out = job.result;

        if( !aArgs.value( "full", false ) )
        {
            out.erase( "freq_ghz" );
            out.erase( "s11_db" );
            out.erase( "s11_re" );
            out.erase( "s11_im" );
            out.erase( "s21_db" );

            if( out.contains( "far_field" ) )
            {
                for( const char* key : { "theta_deg", "phi_deg", "gain_dbi" } )
                    out["far_field"].erase( key );
            }
        }

        return out;
    }

    return { { "status", "running" }, { "phase", phaseOf( job ) }, { "elapsed_s", elapsedOf( job ) },
             { "note", "Still running.  Do other work, then call rf_sim_status again." } };
}

} // namespace


json StartRfSim( BOARD& aBoard, const json& aArgs )
{
    return startRun( aBoard, aArgs );
}


/// A finished one-port run seen through lumped parts listed from the antenna outward, so a matching network is tried
/// in a moment instead of in a new run.
json RfMatch( const json& aArgs )
{
    auto it = jobs().find( aArgs.at( "job" ).get<std::string>() );

    if( it == jobs().end() )
        throw TOOL_ERROR( "rf_match: no such job" );

    advance( it->second );

    const json& r = it->second.result;

    if( it->second.state != "done" || !r.contains( "s11_re" ) )
        throw TOOL_ERROR( "rf_match: the job has not finished" );

    if( r.contains( "s21_db" ) )
        throw TOOL_ERROR( "rf_match: the job has two ports; it needs a one-port antenna run" );

    const json& parts = aArgs.at( "parts" );
    double      z0 = r["z0_ohm"].get<double>();
    size_t      n = r["freq_ghz"].size();
    json        out = { { "freq_ghz", r["freq_ghz"] }, { "s11_db", json::array() } };
    size_t      best = 0;

    for( size_t i = 0; i < n; ++i )
    {
        using cplx = std::complex<double>;
        double w = 2 * M_PI * r["freq_ghz"][i].get<double>() * 1e9;
        cplx   g( r["s11_re"][i].get<double>(), r["s11_im"][i].get<double>() );
        cplx   z = z0 * ( 1.0 + g ) / ( 1.0 - g );

        for( const json& p : parts )
        {
            std::string how = p.at( "how" ).get<std::string>(), part = p.at( "part" ).get<std::string>();
            double      v = p.at( "value" ).get<double>();
            cplx        zp = part == "L" ? cplx( 0, w * v * 1e-9 ) : part == "C" ? cplx( 0, -1 / ( w * v * 1e-12 ) ) : cplx( v, 0 );

            if( how == "series" )
                z += zp;
            else
                z = 1.0 / ( 1.0 / z + 1.0 / zp );
        }

        double db = 20 * std::log10( std::max( std::abs( ( z - z0 ) / ( z + z0 ) ), 1e-12 ) );

        out["s11_db"].push_back( db );

        if( db < out["s11_db"][best].get<double>() )
            best = i;
    }

    return { { "points", thin( out ) },
             { "best_match", { { "ghz", rounded( out["freq_ghz"][best].get<double>() ) }, { "s11_db", out["s11_db"][best] } } },
             { "note", "Ideal lossless parts with no parasitics, in the order given from the antenna outward; "
                       "the simulated S11 is seen at the port's pad, so parts already between that pad and the radio belong in the list." } };
}


json RfSimStatus( const json& aArgs )
{
    return status( aArgs );
}


json RfJobList()
{
    json rows = json::array();

    for( auto& [id, job] : jobs() )
    {
        advance( job );

        json row = { { "job", id }, { "ports", job.label }, { "f0_ghz", job.f0 }, { "f1_ghz", job.f1 }, { "state", job.state } };

        if( job.state == "running" )
        {
            row["phase"] = phaseOf( job );
            row["elapsed_s"] = elapsedOf( job );
        }
        else if( job.state == "done" )
        {
            row["elapsed_s"] = job.runtime;
            row["cells"] = job.result["cells"];
            row["s11_db"] = job.result["worst_return_loss"]["s11_db"];

            if( job.result.contains( "worst_insertion_loss" ) )
                row["s21_db"] = job.result["worst_insertion_loss"]["s21_db"];

            if( job.result.contains( "far_field" ) )
                row["efficiency"] = job.result["far_field"]["efficiency"];
        }
        else
        {
            row["elapsed_s"] = job.runtime;
            row["error"] = job.error.substr( 0, job.error.find( '\n' ) );
        }

        rows.push_back( row );
    }

    return rows;
}


std::vector<std::string> RfTakeFinished()
{
    std::vector<std::string> notes;

    for( auto& [id, job] : jobs() )
    {
        advance( job );

        if( job.state == "running" || job.announced || !job.notify )
            continue;

        job.announced = true;

        std::string what = "RF job " + id + " (" + job.label + ", " + std::to_string( job.f0 ).substr( 0, 5 ) + " to "
                           + std::to_string( job.f1 ).substr( 0, 5 ) + " GHz) ";

        if( job.state == "done" )
        {
            const json& r = job.result;

            what += "finished: worst S11 " + std::to_string( r["worst_return_loss"]["s11_db"].get<double>() ).substr( 0, 6 )
                    + " dB at " + std::to_string( r["worst_return_loss"]["ghz"].get<double>() ).substr( 0, 5 ) + " GHz"
                    + ( r.contains( "far_field" ) ? ", radiation efficiency " + std::to_string( 100 * r["far_field"]["efficiency"].get<double>() ).substr( 0, 4 ) + " %. " : ". " )
                    + "Call rf_sim_status for the full result and report it.";
        }
        else
        {
            what += "failed: " + job.error.substr( 0, job.error.find( '\n' ) );
        }

        notes.push_back( what );
    }

    return notes;
}


void RegisterRfSimTools( TOOL_REGISTRY& aTools, ROUTING_SESSION& aSession )
{
    PCBUDDY_TOOL start;

    start.name = "simulate_rf";
    start.description =
            "Full-wave (openEMS FDTD) S-parameters between two pads: S11 return loss and S21 insertion loss over a "
            "frequency range, or with one pad (an antenna feed) S11 alone, and with far_field_ghz the radiation efficiency, "
            "directivity and peak gain at that frequency. Starts a background run and returns a job; collect it with rf_sim_status. The model is "
            "the copper, vias and stackup (permittivity and loss tangent) cropped around the two pads' nets plus "
            "margin_mm. The port is a lumped 50 ohm source between each pad and the reference plane, the next copper "
            "layer in from the pad's layer unless reference_layer names one, so the pad transition is part of the "
            "result. Copper is a zero-thickness sheet; mask and silk are left out. Runs take about a minute for a "
            "short line at 1 to 3 GHz and far longer for a big region or a high top frequency; a model over max_cells "
            "(default 15 million) is refused, so shrink the region or lower the top frequency. The first call "
            "builds openEMS in the background when it is missing (15 to 30 minutes, once); it then returns status "
            "installing, so tell the user and call again later. quick: true meshes coarsely for tuning runs, many times faster and a few percent less exact on resonance; confirm the final design without it. Use it for what calc_impedance cannot give: stubs, vias, bends, coupling, feed "
            "transitions. A straight 50 ohm line reads about -21 dB S11 and -0.2 dB S21; trust S21 to a few tenths of a dB and S11 only down to about -20 dB.";
    start.inputSchema = json::parse( R"({"type":"object","required":["ports","freq_start_ghz","freq_stop_ghz"],"properties":{
            "ports":{"type":"array","items":{"type":"string"},"minItems":1,"maxItems":2,
                     "description":"Two pads like [\"J1.1\",\"U1.2\"] for S11 and S21, or one pad (an antenna feed) for S11 alone"},
            "far_field_ghz":{"type":"number","description":"Also compute the radiation pattern, gain and efficiency at this frequency, inside the band. Gives the region room of a tenth of a wavelength unless margin_mm is set; set margin_mm so the ground plane is included"},
            "freq_start_ghz":{"type":"number"},"freq_stop_ghz":{"type":"number"},
            "points":{"type":"integer","description":"Frequencies reported, default 101"},
            "reference_layer":{"type":"string"},
            "margin_mm":{"type":"number","description":"Copper kept around the nets, default 3"},
            "z0_ohm":{"type":"number","description":"Port impedance, default 50"},
            "max_cells":{"type":"integer"},"cells_per_wavelength":{"type":"integer"},
            "quick":{"type":"boolean","description":"Coarse mesh for tuning: many times faster, resonance a few percent less exact"}}})" );
    start.domain = TOOL_DOMAIN::PCB;
    start.run = [&aSession]( const json& aArgs )
    {
        try
        {
            return StartRfSim( *aSession.board, aArgs );
        }
        catch( const json::exception& e )
        {
            throw TOOL_ERROR( std::string( "simulate_rf: bad arguments: " ) + e.what() );
        }
    };

    aTools.Register( std::move( start ) );

    PCBUDDY_TOOL poll;

    poll.name = "rf_sim_status";
    poll.description = "Collect a simulate_rf run: running with its phase and elapsed time, or done with S11 and S21 "
                       "against frequency, the worst return and insertion loss, and what the model assumed.";
    poll.inputSchema = json::parse( R"({"type":"object","required":["job"],"properties":{"job":{"type":"string"}}})" );
    poll.domain = TOOL_DOMAIN::PCB;
    poll.run = []( const json& aArgs )
    {
        try
        {
            return RfSimStatus( aArgs );
        }
        catch( const json::exception& e )
        {
            throw TOOL_ERROR( std::string( "rf_sim_status: bad arguments: " ) + e.what() );
        }
    };

    aTools.Register( std::move( poll ) );

    PCBUDDY_TOOL match;

    match.name = "rf_match";
    match.description = "Try a matching network on a finished one-port simulate_rf run without simulating again: the "
                        "antenna's S11 seen through lumped parts listed from the antenna outward (series or shunt L in "
                        "nH, C in pF, R in ohm), with the best match in the band.  Instant, so tune values by calling it "
                        "again.  Parts are ideal; list the parts already between the simulated pad and the radio too.";
    match.inputSchema = json::parse( R"({"type":"object","required":["job","parts"],"properties":{
            "job":{"type":"string"},
            "parts":{"type":"array","items":{"type":"object","required":["how","part","value"],"properties":{
                "how":{"type":"string","enum":["series","shunt"]},
                "part":{"type":"string","enum":["L","C","R"]},
                "value":{"type":"number"}}}}}})" );
    match.domain = TOOL_DOMAIN::PCB;
    match.run = []( const json& aArgs )
    {
        try
        {
            return RfMatch( aArgs );
        }
        catch( const json::exception& e )
        {
            throw TOOL_ERROR( std::string( "rf_match: bad arguments: " ) + e.what() );
        }
    };

    aTools.Register( std::move( match ) );
}
