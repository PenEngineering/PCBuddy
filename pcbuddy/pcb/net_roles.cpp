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


#include <pcbuddy/pcb/net_roles.h>

#include <board.h>
#include <board_design_settings.h>
#include <footprint.h>
#include <netclass.h>
#include <netinfo.h>
#include <pad.h>
#include <pcb_track.h>
#include <project/net_settings.h>

#include <algorithm>
#include <limits>
#include <set>
#include <sstream>


namespace
{

std::string upper( const wxString& aText )
{
    std::string s = aText.Upper().ToStdString();
    return s;
}


/// Name split at anything that is not a letter, digit or sign: "Net-(U12-RFI_LF)" -> NET U12 RFI LF.
std::set<std::string> tokens( const std::string& aName )
{
    std::set<std::string> out;
    std::string           cur;

    for( char c : aName )
    {
        if( std::isalnum( static_cast<unsigned char>( c ) ) || c == '+' )
        {
            cur += c;
        }
        else if( !cur.empty() )
        {
            out.insert( cur );
            cur.clear();
        }
    }

    if( !cur.empty() )
        out.insert( cur );

    return out;
}


bool hasAny( const std::set<std::string>& aTokens, std::initializer_list<const char*> aWanted )
{
    for( const char* w : aWanted )
    {
        if( aTokens.count( w ) )
            return true;
    }

    return false;
}


bool contains( const std::string& aText, const char* aPart )
{
    return aText.find( aPart ) != std::string::npos;
}


std::optional<NET_ROLE> roleFromClassName( const std::string& aClass )
{
    if( contains( aClass, "GND" ) || contains( aClass, "GROUND" ) )
        return NET_ROLE::GROUND;
    if( contains( aClass, "POWER" ) || contains( aClass, "PWR" ) )
        return NET_ROLE::POWER;
    if( contains( aClass, "USB" ) )
        return NET_ROLE::USB;
    if( contains( aClass, "CLOCK" ) || contains( aClass, "CLK" ) )
        return NET_ROLE::CLOCK;
    if( contains( aClass, "SDIO" ) )
        return NET_ROLE::SDIO;
    if( contains( aClass, "QSPI" ) )
        return NET_ROLE::QSPI;
    if( contains( aClass, "ANALOG" ) )
        return NET_ROLE::ANALOG;
    if( contains( aClass, "ESD" ) || contains( aClass, "PROTECT" ) )
        return NET_ROLE::PROTECTED_IO;
    if( aClass == "RF" || contains( aClass, "ANTENNA" ) || contains( aClass, "_RF" ) || contains( aClass, "RF_" ) )
        return NET_ROLE::RF;

    return std::nullopt;
}


std::optional<NET_ROLE> roleFromName( const std::string& aName )
{
    std::string leaf = aName.substr( aName.find_last_of( '/' ) == std::string::npos ? 0 : aName.find_last_of( '/' ) + 1 );
    std::set<std::string> tok = tokens( leaf );

    if( hasAny( tok, { "GND", "AGND", "DGND", "PGND", "VSS", "GNDA", "GNDD" } ) )
        return NET_ROLE::GROUND;

    // "+3.3V", "+5V", "3V3", "VBUS1": a voltage written as a name, or a supply keyword
    for( const std::string& t : tok )
    {
        bool voltage = t.size() >= 2 && ( t[0] == '+' || std::isdigit( static_cast<unsigned char>( t[0] ) ) )
                       && ( t.back() == 'V' || t.find( 'V' ) != std::string::npos );

        if( voltage || t.rfind( "VBUS", 0 ) == 0 || t.rfind( "VCC", 0 ) == 0 || t.rfind( "VDD", 0 ) == 0
            || t.rfind( "VBAT", 0 ) == 0 || t.rfind( "VSYS", 0 ) == 0 )
        {
            return NET_ROLE::POWER;
        }
    }

    // Substrings, not tokens: "USB.D_P" splits at the underscore
    bool usbName = contains( leaf, "USB" );
    bool dataPin = contains( leaf, "D_P" ) || contains( leaf, "D_N" ) || contains( leaf, "DP" )
                   || contains( leaf, "DM" ) || contains( leaf, "D+" ) || contains( leaf, "D-" );

    if( usbName && dataPin )
        return NET_ROLE::USB;

    // A connector's D+/D- pad nets: "Net-(J2-D+-PadA6)"
    if( leaf.find( "-D+-" ) != std::string::npos || leaf.find( "-D--" ) != std::string::npos )
        return NET_ROLE::USB;

    if( hasAny( tok, { "XTAL", "XTI", "XTO", "XIN", "XOUT", "MCLK", "CLKIN", "CLKOUT" } )
        || leaf.find( "XOSC_Q" ) != std::string::npos )
    {
        return NET_ROLE::CLOCK;
    }

    if( hasAny( tok, { "RFI", "RFO", "ANT", "ANTENNA", "RFIN", "RFOUT" } ) )
        return NET_ROLE::RF;

    if( hasAny( tok, { "SDIO" } ) || ( hasAny( tok, { "SD" } ) && hasAny( tok, { "CMD", "CLK", "D0", "D1", "D2", "D3" } ) ) )
        return NET_ROLE::SDIO;

    if( hasAny( tok, { "QSPI" } ) )
        return NET_ROLE::QSPI;

    if( hasAny( tok, { "UART", "TX", "RX", "TXD", "RXD" } ) )
        return NET_ROLE::UART;

    if( hasAny( tok, { "ADC", "AIN", "VREF", "ANALOG" } ) )
        return NET_ROLE::ANALOG;

    return std::nullopt;
}


} // namespace


bool IsEsp32S3SupplyNet( const BOARD& aBoard, const NETINFO_ITEM& aNet )
{
    for( const FOOTPRINT* fp : aBoard.Footprints() )
    {
        if( fp->GetValue().Upper().Find( wxS( "ESP32-S3" ) ) == wxNOT_FOUND )
            continue;

        for( const PAD* pad : fp->Pads() )
        {
            if( pad->GetNetCode() == aNet.GetNetCode()
                && ( pad->GetPinFunction().Upper().Contains( wxS( "3V3" ) ) || pad->GetNumber() == wxS( "2" ) ) )
            {
                return true;
            }
        }
    }

    return false;
}


std::optional<NET_ROLE> NetRole( const BOARD& aBoard, const NETINFO_ITEM& aNet )
{
    const BOARD_DESIGN_SETTINGS& bds = aBoard.GetDesignSettings();

    // A net the schematic left open carries nothing to route
    if( aNet.GetNetname().StartsWith( wxS( "unconnected-" ) ) )
        return std::nullopt;

    // A net named for ground stays ground when a "Power" netclass pattern also matches it
    if( roleFromName( upper( aNet.GetNetname() ) ) == NET_ROLE::GROUND )
        return NET_ROLE::GROUND;

    if( bds.m_NetSettings )
    {
        std::shared_ptr<NETCLASS> nc = bds.m_NetSettings->GetEffectiveNetClass( aNet.GetNetname() );

        if( nc )
        {
            if( std::optional<NET_ROLE> r = roleFromClassName( upper( nc->GetName() ) ) )
                return r;
        }
    }

    if( std::optional<NET_ROLE> r = roleFromName( upper( aNet.GetNetname() ) ) )
        return r;

    bool signalPin = false;
    bool powerPin = false;
    bool crystal = false;
    bool antenna = false;

    for( const FOOTPRINT* fp : aBoard.Footprints() )
    {
        for( const PAD* pad : fp->Pads() )
        {
            if( pad->GetNetCode() != aNet.GetNetCode() )
                continue;

            std::string type = pad->GetPinType().ToStdString();

            if( type.rfind( "power_", 0 ) == 0 )
                powerPin = true;
            else if( !type.empty() && type != "no_connect" && type != "free" && type != "unspecified" )
                signalPin = true;

            wxString ref = fp->GetReference().Upper();

            if( ref.StartsWith( wxS( "Y" ) ) || ref.StartsWith( wxS( "X" ) ) )
                crystal = true;
            else if( ref.StartsWith( wxS( "AE" ) ) || ref.StartsWith( wxS( "ANT" ) ) )
                antenna = true;
        }
    }

    if( powerPin )
        return NET_ROLE::POWER;
    if( crystal )
        return NET_ROLE::CLOCK;
    if( antenna )
        return NET_ROLE::RF;
    if( signalPin )
        return NET_ROLE::GENERAL;

    return std::nullopt;
}


bool IsFastNet( const BOARD& aBoard, const NETINFO_ITEM& aNet )
{
    std::optional<NET_ROLE> role = NetRole( aBoard, aNet );

    if( role == NET_ROLE::CLOCK || role == NET_ROLE::RF || role == NET_ROLE::USB || role == NET_ROLE::SDIO
        || role == NET_ROLE::QSPI )
    {
        return true;
    }

    wxString name = aNet.GetNetname().AfterLast( '/' ).Upper();

    return name.Contains( wxS( "SCK" ) ) || name.Contains( wxS( "SCLK" ) ) || name.Contains( wxS( "MOSI" ) )
           || name.Contains( wxS( "MISO" ) );
}


bool IsSwitchingNet( const BOARD& aBoard, const NETINFO_ITEM& aNet )
{
    std::optional<NET_ROLE> role = NetRole( aBoard, aNet );

    // A supply rail may be named like a switch pin (VS)
    if( role == NET_ROLE::POWER || role == NET_ROLE::GROUND )
        return false;

    for( const FOOTPRINT* fp : aBoard.Footprints() )
    {
        bool transistor = fp->GetReference().Upper().StartsWith( wxS( "Q" ) );

        for( const PAD* pad : fp->Pads() )
        {
            if( pad->GetNetCode() != aNet.GetNetCode() )
                continue;

            // KiCad appends the pad number: "VS1_18"
            wxString pin = pad->GetPinFunction().Upper().BeforeFirst( '_' );

            if( transistor && ( pin == wxS( "G" ) || pin == wxS( "GATE" ) ) )
                return true;

            if( !pin.empty() && wxIsdigit( pin.Last() ) )
                pin.RemoveLast();

            for( const wxChar* name : { wxS( "HO" ), wxS( "LO" ), wxS( "VB" ), wxS( "VS" ), wxS( "SW" ), wxS( "LX" ),
                                        wxS( "PH" ), wxS( "BST" ), wxS( "BOOT" ) } )
            {
                if( pin == name )
                    return true;
            }
        }
    }

    return false;
}


bool IsCrystal( const FOOTPRINT& aFootprint )
{
    wxString ref = aFootprint.GetReference().Upper();
    wxString lib = aFootprint.GetFPID().GetLibItemName().wx_str().Upper();

    return ref.StartsWith( wxS( "Y" ) ) || ref.StartsWith( wxS( "X" ) ) || lib.Contains( wxS( "CRYSTAL" ) )
           || lib.Contains( wxS( "XTAL" ) );
}


bool IsDecouplingCap( const FOOTPRINT& aFootprint )
{
    const BOARD* board = aFootprint.GetBoard();

    if( !board || !aFootprint.GetReference().Upper().StartsWith( wxS( "C" ) ) || aFootprint.Pads().size() != 2 )
        return false;

    bool power = false;
    bool ground = false;

    for( const PAD* pad : aFootprint.Pads() )
    {
        if( !pad->GetNet() || pad->GetNetCode() <= 0 )
            return false;

        std::optional<NET_ROLE> role = NetRole( *board, *pad->GetNet() );

        power = power || role == NET_ROLE::POWER;
        ground = ground || role == NET_ROLE::GROUND;
    }

    return power && ground;
}


DEFAULTS DefaultsFor( const BOARD& aBoard, const NETINFO_ITEM& aNet, PCB_LAYER_ID )
{
    const BOARD_DESIGN_SETTINGS& bds = aBoard.GetDesignSettings();
    std::optional<NET_ROLE>      role = NetRole( aBoard, aNet );

    auto mm = []( double aMm ) { return pcbIUScale.mmToIU( aMm ); };

    std::shared_ptr<NETCLASS> nc;

    if( bds.m_NetSettings )
        nc = bds.m_NetSettings->GetEffectiveNetClass( aNet.GetNetname() );

    DEFAULTS d{};

    d.widthIU = ( nc && nc->HasTrackWidth() ) ? nc->GetTrackWidth() : bds.GetCurrentTrackWidth();

    if( IsEsp32S3SupplyNet( aBoard, aNet ) )
        d.widthIU = std::max( d.widthIU, mm( FindRule( "PWR-013" )->thresholds.at( "main_3v3_mm" ).value ) );
    else if( role == NET_ROLE::POWER )
        d.widthIU = std::max( d.widthIU, mm( FindRule( "PWR-014" )->thresholds.at( "floor_mm" ).value ) );

    const RULE_ENTRY& via = *FindRule( "MFG-004" );
    bool              heavy = role == NET_ROLE::POWER || role == NET_ROLE::GROUND;

    d.viaSizeIU = mm( via.thresholds.at( heavy ? "default_power_pad_mm" : "default_signal_pad_mm" ).value );
    d.viaDrillIU = mm( via.thresholds.at( heavy ? "default_power_drill_mm" : "default_signal_drill_mm" ).value );

    if( nc && nc->HasViaDiameter() )
        d.viaSizeIU = nc->GetViaDiameter();

    if( nc && nc->HasViaDrill() )
        d.viaDrillIU = nc->GetViaDrill();

    d.viaSizeIU = std::max( d.viaSizeIU, mm( via.thresholds.at( "min_pad_mm" ).value ) );
    d.viaDrillIU = std::max( d.viaDrillIU, mm( via.thresholds.at( "min_drill_mm" ).value ) );

    d.arcCorners = role == NET_ROLE::RF || role == NET_ROLE::USB;
    return d;
}


int StubWidth( const PAD& aPad )
{
    VECTOR2I size = aPad.GetSize( aPad.GetPrincipalLayer() );
    return std::min( size.x, size.y ) / 2;
}


int StubWidthNear( const BOARD& aBoard, const PCB_TRACK& aTrack )
{
    int  out = std::numeric_limits<int>::max();
    SEG  seg( aTrack.GetStart(), aTrack.GetEnd() );

    for( const FOOTPRINT* fp : aBoard.Footprints() )
    {
        for( const PAD* pad : fp->Pads() )
        {
            if( pad->GetNetCode() != aTrack.GetNetCode() || !pad->IsOnLayer( aTrack.GetLayer() ) )
                continue;

            VECTOR2I size = pad->GetSize( pad->GetPrincipalLayer() );

            if( seg.Distance( pad->GetPosition() ) <= STUB_REACH + std::max( size.x, size.y ) / 2 )
                out = std::min( out, StubWidth( *pad ) );
        }
    }

    return out;
}
