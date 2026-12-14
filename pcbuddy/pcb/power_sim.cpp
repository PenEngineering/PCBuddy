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

#include <pcbuddy/pcb/power_sim.h>

#include <pcbuddy/agent/tool_registry.h>

#include <cmath>

using json = nlohmann::json;


namespace
{

double rounded( double aValue )
{
    return std::round( aValue * 1000.0 ) / 1000.0;
}


void require( bool aOk, const std::string& aWhat )
{
    if( !aOk )
        throw TOOL_ERROR( aWhat + " must be a number of zero or more" );
}

} // namespace


POWER_BUDGET PowerBudget( double aVolts, const std::vector<POWER_LOAD>& aLoads )
{
    require( std::isfinite( aVolts ) && aVolts >= 0, "volts" );

    POWER_BUDGET out;

    for( const POWER_LOAD& load : aLoads )
    {
        require( std::isfinite( load.amps ) && load.amps >= 0, load.name + " amps" );
        require( std::isfinite( load.standingAmps ) && load.standingAmps >= 0, load.name + " standing_amps" );

        out.loadW.push_back( aVolts * load.amps );
        out.drawW += aVolts * load.amps;
        out.standingW += aVolts * load.standingAmps;
    }

    return out;
}


void SeriesDrop( double aVolts, double aAmps, std::vector<SERIES_PART>& aParts )
{
    double rail = aVolts;

    for( SERIES_PART& part : aParts )
    {
        part.dropV = aAmps * part.ohms;
        part.powerW = aAmps * aAmps * part.ohms;
        rail -= part.dropV;
        part.voltsAfter = rail;
    }
}


void RegisterPowerSimTools( TOOL_REGISTRY& aTools )
{
    PCBUDDY_TOOL power;

    power.name = "power_budget";
    power.description =
            "Add up the power a supply rail delivers: each load's running current times the rail voltage, and the "
            "standing power with every load idle. Take each current from its datasheet or the user; never guess it. "
            "Does not read the board.";
    power.inputSchema = json::parse( R"({"type":"object","required":["volts","loads"],"properties":{
            "volts":{"type":"number"},
            "loads":{"type":"array","items":{"type":"object","required":["name","amps"],"properties":{
                "name":{"type":"string"},"amps":{"type":"number"},
                "standing_amps":{"type":"number","description":"Current while idle; 0 if left out"}}}}}})" );
    power.domain = TOOL_DOMAIN::PCB;
    power.run = []( const json& aArgs )
    {
        try
        {
            std::vector<POWER_LOAD> loads;

            for( const json& l : aArgs.at( "loads" ) )
                loads.push_back( { l.at( "name" ).get<std::string>(), l.at( "amps" ).get<double>(),
                                   l.value( "standing_amps", 0.0 ) } );

            POWER_BUDGET b = PowerBudget( aArgs.at( "volts" ).get<double>(), loads );
            json         out = { { "draw_w", rounded( b.drawW ) }, { "standing_w", rounded( b.standingW ) },
                                 { "loads", json::array() } };

            for( size_t i = 0; i < loads.size(); ++i )
            {
                out["loads"].push_back( { { "name", loads[i].name },
                                          { "watts", rounded( b.loadW[i] ) },
                                          { "share", b.drawW > 0 ? rounded( b.loadW[i] / b.drawW ) : 0.0 } } );
            }

            return out;
        }
        catch( const json::exception& e )
        {
            throw TOOL_ERROR( std::string( "power_budget: bad arguments: " ) + e.what() );
        }
    };

    aTools.Register( std::move( power ) );

    PCBUDDY_TOOL series;

    series.name = "series_drop";
    series.description =
            "DC voltage drop and heat of one current through parts in series from a rail, such as a reverse-battery "
            "MOSFET and a fuse. Give each part's resistance in ohms (a MOSFET's Rds(on) at its gate voltage and "
            "temperature, from the datasheet). Returns each drop, its power and the rail after it. Not a circuit "
            "solver: no branches, no switching.";
    series.inputSchema = json::parse( R"({"type":"object","required":["volts","amps","parts"],"properties":{
            "volts":{"type":"number"},"amps":{"type":"number"},
            "parts":{"type":"array","items":{"type":"object","required":["name","ohms"],"properties":{
                "name":{"type":"string"},"ohms":{"type":"number"}}}}}})" );
    series.domain = TOOL_DOMAIN::PCB;
    series.run = []( const json& aArgs )
    {
        try
        {
            std::vector<SERIES_PART> parts;

            for( const json& p : aArgs.at( "parts" ) )
            {
                SERIES_PART part;
                part.name = p.at( "name" ).get<std::string>();
                part.ohms = p.at( "ohms" ).get<double>();
                require( std::isfinite( part.ohms ) && part.ohms >= 0, part.name + " ohms" );
                parts.push_back( std::move( part ) );
            }

            const double volts = aArgs.at( "volts" ).get<double>();
            const double amps = aArgs.at( "amps" ).get<double>();

            require( std::isfinite( volts ) && volts >= 0, "volts" );
            require( std::isfinite( amps ) && amps >= 0, "amps" );
            SeriesDrop( volts, amps, parts );

            json out = { { "parts", json::array() },
                         { "volts_out", rounded( parts.empty() ? volts : parts.back().voltsAfter ) } };

            for( const SERIES_PART& p : parts )
            {
                out["parts"].push_back( { { "name", p.name },
                                          { "drop_mv", rounded( p.dropV * 1e3 ) },
                                          { "power_mw", rounded( p.powerW * 1e3 ) },
                                          { "volts_after", rounded( p.voltsAfter ) } } );
            }

            return out;
        }
        catch( const json::exception& e )
        {
            throw TOOL_ERROR( std::string( "series_drop: bad arguments: " ) + e.what() );
        }
    };

    aTools.Register( std::move( series ) );
}
