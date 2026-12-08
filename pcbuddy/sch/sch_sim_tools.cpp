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


#include <pcbuddy/sch/sch_sim_tools.h>

#include <connection_graph.h>
#include <project.h>
#include <project/project_file.h>
#include <reporter.h>
#include <richio.h>
#include <schematic.h>
#include <schematic_settings.h>
#include <sim/spice_circuit_model.h>
#include <sim/spice_settings.h>
#include <sim/spice_simulator.h>

#include <wx/tokenzr.h>
#include <wx/utils.h>
#include <wx/window.h>

#include <pcbuddy/agent/tool_registry.h>

#include <algorithm>
#include <cmath>
#include <numbers>

using json = nlohmann::json;


namespace
{

constexpr int    SAMPLES = 21;
constexpr size_t MAX_SIGNALS = 40;
constexpr int    TIMEOUT_MS = 20000;


/// Indices of up to SAMPLES points: evenly spaced in time for a transient (its steps are uneven),
/// else evenly spaced along the sweep.
std::vector<size_t> sampleAt( const std::vector<double>& aX, bool aByValue )
{
    std::vector<size_t> out;

    for( int k = 0; k < SAMPLES && !aX.empty(); ++k )
    {
        double part = double( k ) / ( SAMPLES - 1 );
        size_t i = std::llround( part * ( aX.size() - 1 ) );

        if( aByValue )
        {
            double at = aX.front() + part * ( aX.back() - aX.front() );
            i = std::min<size_t>( std::lower_bound( aX.begin(), aX.end(), at ) - aX.begin(), aX.size() - 1 );
        }

        if( out.empty() || out.back() != i )
            out.push_back( i );
    }

    return out;
}


bool isWanted( const json& aWanted, const wxString& aVector, const wxString& aSignal )
{
    for( const json& w : aWanted )
    {
        wxString name = wxString::FromUTF8( w.get<std::string>() ).Lower();

        if( name == aSignal.Lower() || name == aVector.Lower() || wxS( "/" ) + name == aVector.Lower()
            || wxS( "v(/" ) + name.AfterFirst( '(' ) == aSignal.Lower() )
        {
            return true;
        }
    }

    return false;
}


json simulate( SCH_EDIT_SESSION& aS, const json& aArgs )
{
    // The simulator window owns the one ngspice instance's log and callbacks
    if( wxWindow::FindWindowByName( wxS( "simulator" ) ) )
        throw TOOL_ERROR( "simulate_schematic: close KiCad's simulator window first" );

    SCHEMATIC& schematic = *aS.schematic;

    schematic.ConnectionGraph()->Recalculate( schematic.Hierarchy(), true );

    SPICE_CIRCUIT_MODEL model( &schematic, nullptr );
    WX_STRING_REPORTER  errors;
    STRING_FORMATTER    formatter;
    unsigned            options = NETLIST_EXPORTER_SPICE::OPTION_ADJUST_INCLUDE_PATHS
                       | NETLIST_EXPORTER_SPICE::OPTION_ADJUST_PASSIVE_VALS
                       | NETLIST_EXPORTER_SPICE::OPTION_SAVE_ALL_VOLTAGES
                       | NETLIST_EXPORTER_SPICE::OPTION_SAVE_ALL_CURRENTS;

    if( !model.GetNetlist( wxEmptyString, options, &formatter, errors ) )
        throw TOOL_ERROR( "simulate_schematic: " + std::string( errors.GetMessages().utf8_string() ) );

    wxString command = wxString::FromUTF8( aArgs.value( "command", "" ) );

    if( command.IsEmpty() )
        command = model.GetSchTextSimCommand();

    command.Trim().Trim( false );

    wxString analysis = command.BeforeFirst( ' ' ).Lower();

    if( command.Contains( wxS( "\n" ) )
        || ( analysis != wxS( ".op" ) && analysis != wxS( ".tran" ) && analysis != wxS( ".ac" )
             && analysis != wxS( ".dc" ) ) )
    {
        throw TOOL_ERROR( "simulate_schematic: command must be one .op, .tran, .ac or .dc line" );
    }

    std::string netlist = formatter.GetString();

    // A .control block can run shell commands, and field values end up in this text
    wxStringTokenizer lines( wxString::FromUTF8( netlist ), wxS( "\r\n" ) );

    while( lines.HasMoreTokens() )
    {
        if( lines.GetNextToken().Trim( false ).Lower().StartsWith( wxS( ".control" ) ) )
            throw TOOL_ERROR( "simulate_schematic: the netlist has a .control block; remove it" );
    }

    size_t end = netlist.rfind( ".end" );
    netlist.insert( end == std::string::npos ? netlist.size() : end,
                    std::string( command.utf8_string() ) + "\n" );

    std::shared_ptr<SPICE_SIMULATOR> sim = SIMULATOR::CreateInstance( "ngspice" );

    if( !sim )
        throw TOOL_ERROR( "simulate_schematic: ngspice could not be loaded" );

    WX_STRING_REPORTER log;

    struct REPORTING
    {
        SPICE_SIMULATOR& sim;
        ~REPORTING() { sim.SetReporter( nullptr ); }
    } reporting{ *sim };

    sim->SetReporter( &log );    sim->Settings() = schematic.Project().GetProjectFile().m_SchematicSettings->m_NgspiceSettings;
    sim->Command( "destroy all" ); // or a failed run would return the previous run's results
    sim->Init(); // sets the compatibility mode, which must precede the netlist
    sim->LoadNetlist( netlist );
    sim->Run();

    wxMilliSleep( 100 );

    for( int waited = 0; sim->IsRunning(); waited += 20 )
    {
        if( waited >= TIMEOUT_MS )
        {
            sim->Stop();
            throw TOOL_ERROR( "simulate_schematic: took over 20 s; shorten the run or coarsen the step" );
        }

        wxMilliSleep( 20 );
    }

    const std::vector<std::string> vectors = sim->AllVectors();
    const bool                     ac = analysis == wxS( ".ac" );
    std::string                    xName;

    for( const std::string& v : vectors )
    {
        if( ( analysis == wxS( ".tran" ) && v == "time" ) || ( ac && v == "frequency" )
            || ( analysis == wxS( ".dc" ) && v.ends_with( "-sweep" ) ) )
        {
            xName = v;
        }
    }

    std::vector<double> x;
    std::vector<size_t> picks{ 0 };
    json                out{ { "command", std::string( command.utf8_string() ) } };

    if( analysis != wxS( ".op" ) )
    {
        if( !xName.empty() )
            x = sim->GetRealVector( xName );

        picks = sampleAt( x, analysis == wxS( ".tran" ) );

        for( size_t i : picks )
            out["x"].push_back( x[i] );

        out["x_name"] = xName;
    }

    const json wanted = aArgs.value( "signals", json::array() );
    json       signals = json::array();

    for( const std::string& vector : vectors )
    {
        wxString       signal;
        SIM_TRACE_TYPE type = model.VectorToSignal( vector, signal );

        if( vector == xName || type == SPT_UNKNOWN || signals.size() >= MAX_SIGNALS )
            continue;

        if( wanted.empty() ? type != SPT_VOLTAGE : !isWanted( wanted, wxString::FromUTF8( vector ), signal ) )
            continue;

        std::vector<double> values = ac ? sim->GetGainVector( vector ) : sim->GetRealVector( vector );
        std::vector<double> phase = ac ? sim->GetPhaseVector( vector ) : std::vector<double>();

        if( values.empty() || values.size() <= picks.back() )
            continue;

        json entry{ { "name", std::string( signal.utf8_string() ) } };

        if( analysis == wxS( ".op" ) )
        {
            entry["value"] = values[0];
        }
        else if( ac )
        {
            for( size_t i : picks )
            {
                entry["gain_db"].push_back( 20 * std::log10( std::max( values[i], 1e-20 ) ) );
                entry["phase_deg"].push_back( phase[i] * 180 / std::numbers::pi );
            }
        }
        else
        {
            auto [low, high] = std::minmax_element( values.begin(), values.end() );
            entry["min"] = *low;
            entry["max"] = *high;
            entry["final"] = values.back();

            for( size_t i : picks )
                entry["values"].push_back( values[i] );
        }

        signals.push_back( std::move( entry ) );
    }

    if( signals.empty() )
    {
        wxString messages = log.GetMessages();

        if( !wanted.empty() && !vectors.empty() )
        {
            messages = wxS( "no such signal; there are:" );

            for( const std::string& v : vectors )
                messages << wxS( " " ) << wxString::FromUTF8( v );
        }

        throw TOOL_ERROR( "simulate_schematic: no results. " + std::string( messages.Right( 3000 ).utf8_string() ) );
    }

    out["signals"] = std::move( signals );
    return out;
}

} // namespace


void RegisterSchSimTools( TOOL_REGISTRY& aTools, SCH_EDIT_SESSION& aSession )
{
    aTools.Register( { "simulate_schematic",
                  "Run SPICE (ngspice) on the schematic as drawn, without changing it. command is one .op, .tran "
                  "(\".tran 10u 5m\"), .ac (\".ac dec 10 1 1meg\", results are gain in dB re 1 V and phase) or .dc "
                  "line; default is the one written on the schematic. signals names nets or currents (\"/OUT\", "
                  "\"I(R1)\"); default every node voltage. Returns up to 21 samples per signal.\n"
                  "It needs: a ground net named GND or 0 (power symbol or global label); a source; and a model on "
                  "every part. R, C and L work from their Value. Make a source from a 2-pin symbol with "
                  "set_symbol_field: Sim.Device=V, Sim.Type=DC, Sim.Params=\"dc=5\", Sim.Pins=\"1=+ 2=-\" (Sim.Type "
                  "SIN with \"dc=0 ampl=1 f=1k ac=1\", or PULSE), and keep it off the board and BOM with "
                  "set_symbol_flags. A diode, transistor or IC needs its maker's model (Sim.Library, Sim.Name); "
                  "without one, leave it out with set_symbol_flags exclude_from_sim and say the result ignores it.",
                  json::parse( R"({"type":"object","properties":{"command":{"type":"string"},)"
                               R"("signals":{"type":"array","items":{"type":"string"}}}})" ),
                  false, TOOL_DOMAIN::SCH,
                  [&aSession]( const json& a )
                  {
                      return simulate( aSession, a );
                  } } );
}
