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

#include <pcbuddy/pcb/rules_edit_tools.h>

#include <board.h>
#include <board_design_settings.h>
#include <board_stackup_manager/board_stackup.h>
#include <drc/drc_engine.h>
#include <eda_pattern_match.h>
#include <netclass.h>
#include <netinfo.h>
#include <pcb_track.h>
#include <project/net_settings.h>
#include <transline_calculations/coplanar.h>
#include <transline_calculations/units_scales.h>

#include <pcbuddy/agent/tool_registry.h>
#include <pcbuddy/core/proposal.h>
#include <pcbuddy/pcb/pcb_tools.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>
#include <map>
#include <optional>
#include <set>

using json = nlohmann::json;


namespace
{

constexpr double MAX_LENGTH_MM = 100;
constexpr size_t NETS_SHOWN = 20;


int iu( double aMm )
{
    return pcbIUScale.mmToIU( aMm );
}


double mmOf( int aIU )
{
    return pcbIUScale.IUTomm( aIU );
}


std::string utf8( const wxString& aText )
{
    return aText.ToUTF8().data();
}


/// A length argument: above zero (or zero when aAllowZero) and below 100 mm.
double lengthArg( const json& aArgs, const char* aKey, bool aAllowZero = false )
{
    double v = aArgs.at( aKey ).get<double>();

    if( v < 0 || ( v == 0 && !aAllowZero ) || v > MAX_LENGTH_MM )
    {
        throw TOOL_ERROR( std::string( aKey ) + " must be " + ( aAllowZero ? "0" : "above 0" )
                          + " to " + std::to_string( (int) MAX_LENGTH_MM ) + " mm" );
    }

    return v;
}


/// "min_clearance_mm" -> "min clearance": a settings key as the change list shows it.
wxString keyLabel( const char* aKey )
{
    wxString key = wxString::FromUTF8( aKey );
    wxString label = key;

    key.EndsWith( wxS( "_mm" ), &label );
    label.Replace( wxS( "_" ), wxS( " " ) );
    return label;
}


/**
 * A settings change was applied: record it with aRestore, which puts back the state from before it,
 * so Manual Reject/Undo or undoing the Auto run can restore it, and mark the design modified.
 */
void recordSetting( PCB_EDIT_SESSION& aS, const std::string& aKey, const wxString& aLabel,
                    std::function<void()> aRestore )
{
    // The DRC engine compiles net classes and minimums into its constraints when initialised, and
    // routing and DRC resolve clearances through it: recompile, as Board Setup does, after the
    // change and after a restore
    BOARD* board = aS.board;
    auto   recompile = [board]()
    {
        if( std::shared_ptr<DRC_ENGINE> drc = board->GetDesignSettings().m_DRCEngine )
            drc->InitEngine( board->GetDesignRulesPath() );
    };

    recompile();

    if( aS.settings )
    {
        aS.settings->Record( aKey, aLabel,
                             [restore = std::move( aRestore ), recompile]()
                             {
                                 restore();
                                 recompile();
                             } );
    }

    if( aS.modified )
        aS.modified();
}


// ---- Net classes ----

struct CLASS_FIELD
{
    const char*        key;
    std::optional<int> ( NETCLASS::*get )() const;
    void ( NETCLASS::*set )( std::optional<int> );
};

const CLASS_FIELD CLASS_FIELDS[] = {
    { "track_width_mm", &NETCLASS::GetTrackWidthOpt, &NETCLASS::SetTrackWidth },
    { "clearance_mm", &NETCLASS::GetClearanceOpt, &NETCLASS::SetClearance },
    { "via_diameter_mm", &NETCLASS::GetViaDiameterOpt, &NETCLASS::SetViaDiameter },
    { "via_drill_mm", &NETCLASS::GetViaDrillOpt, &NETCLASS::SetViaDrill },
    { "diff_pair_width_mm", &NETCLASS::GetDiffPairWidthOpt, &NETCLASS::SetDiffPairWidth },
    { "diff_pair_gap_mm", &NETCLASS::GetDiffPairGapOpt, &NETCLASS::SetDiffPairGap },
};


NET_SETTINGS& netSettings( BOARD& aBoard )
{
    return *aBoard.GetDesignSettings().m_NetSettings;
}


std::shared_ptr<NETCLASS> findClass( BOARD& aBoard, const std::string& aName )
{
    NET_SETTINGS& ns = netSettings( aBoard );
    wxString      name = wxString::FromUTF8( aName );

    if( name == NETCLASS::Default )
        return ns.GetDefaultNetclass();

    auto it = ns.GetNetclasses().find( name );

    if( it == ns.GetNetclasses().end() )
        throw TOOL_ERROR( "no net class " + aName + "; list_net_classes shows the existing ones" );

    return it->second;
}


/// Values a class does not set are null: they inherit the Default class.
json classValues( const NETCLASS& aClass )
{
    json j = json::object();

    for( const CLASS_FIELD& f : CLASS_FIELDS )
    {
        std::optional<int> v = ( aClass.*f.get )();
        j[f.key] = v ? json( mmOf( *v ) ) : json( nullptr );
    }

    return j;
}


json classJson( BOARD& aBoard, const NETCLASS& aClass )
{
    NET_SETTINGS& ns = netSettings( aBoard );
    json          patterns = json::array();
    int           nets = 0;

    for( const auto& [matcher, name] : ns.GetNetclassPatternAssignments() )
    {
        if( aClass.NameEquals( name ) )
            patterns.push_back( utf8( matcher->GetPattern() ) );
    }

    for( NETINFO_ITEM* net : aBoard.GetNetInfo() )
    {
        if( net->GetNetCode() > 0 && net->GetNetClass() && net->GetNetClass()->ContainsNetclassWithName( aClass.GetName() ) )
            nets++;
    }

    json j = classValues( aClass );

    j["name"] = utf8( aClass.GetName() );
    j["patterns"] = patterns;
    j["nets"] = nets;
    return j;
}


void resyncNets( BOARD& aBoard )
{
    netSettings( aBoard ).ClearAllCaches();
    aBoard.SynchronizeNetsAndNetClasses( false );
}


/// "Net class USB: track width 0.3 mm, clearance 0.2 mm", the values the class sets itself.
wxString classLabel( const NETCLASS& aClass )
{
    wxString values;

    for( const CLASS_FIELD& f : CLASS_FIELDS )
    {
        if( std::optional<int> v = ( aClass.*f.get )() )
            values += ( values.empty() ? wxS( " " ) : wxS( ", " ) ) + wxString::Format( wxS( "%s %g mm" ), keyLabel( f.key ), mmOf( *v ) );
    }

    return wxS( "Net class " ) + aClass.GetName() + wxS( ":" ) + ( values.empty() ? wxString( wxS( " inherits Default" ) ) : values );
}


/// The class named aName, or null; unlike findClass it does not throw.
std::shared_ptr<NETCLASS> classOrNull( BOARD& aBoard, const wxString& aName )
{
    NET_SETTINGS& ns = netSettings( aBoard );

    if( aName == NETCLASS::Default )
        return ns.GetDefaultNetclass();

    auto it = ns.GetNetclasses().find( aName );
    return it == ns.GetNetclasses().end() ? nullptr : it->second;
}


// ---- Board-wide minimums ----

struct RULE_FIELD
{
    const char*                 key;
    int BOARD_DESIGN_SETTINGS::* member;
};

const RULE_FIELD RULE_FIELDS[] = {
    { "min_clearance_mm", &BOARD_DESIGN_SETTINGS::m_MinClearance },
    { "min_track_width_mm", &BOARD_DESIGN_SETTINGS::m_TrackMinWidth },
    { "min_connection_width_mm", &BOARD_DESIGN_SETTINGS::m_MinConn },
    { "min_via_diameter_mm", &BOARD_DESIGN_SETTINGS::m_ViasMinSize },
    { "min_via_annular_width_mm", &BOARD_DESIGN_SETTINGS::m_ViasMinAnnularWidth },
    { "min_through_hole_mm", &BOARD_DESIGN_SETTINGS::m_MinThroughDrill },
    { "min_microvia_diameter_mm", &BOARD_DESIGN_SETTINGS::m_MicroViasMinSize },
    { "min_microvia_drill_mm", &BOARD_DESIGN_SETTINGS::m_MicroViasMinDrill },
    { "copper_to_edge_clearance_mm", &BOARD_DESIGN_SETTINGS::m_CopperEdgeClearance },
    { "copper_to_hole_clearance_mm", &BOARD_DESIGN_SETTINGS::m_HoleClearance },
    { "hole_to_hole_mm", &BOARD_DESIGN_SETTINGS::m_HoleToHoleMin },
    { "silk_clearance_mm", &BOARD_DESIGN_SETTINGS::m_SilkClearance },
    { "min_silk_text_height_mm", &BOARD_DESIGN_SETTINGS::m_MinSilkTextHeight },
    { "min_silk_line_width_mm", &BOARD_DESIGN_SETTINGS::m_MinSilkLineWidth },
};


json designRulesJson( const BOARD_DESIGN_SETTINGS& aBds )
{
    json j = json::object();

    for( const RULE_FIELD& f : RULE_FIELDS )
        j[f.key] = mmOf( aBds.*f.member );

    return j;
}


// ---- Stackup ----

const char* stackupTypeName( BOARD_STACKUP_ITEM_TYPE aType )
{
    switch( aType )
    {
    case BS_ITEM_TYPE_COPPER: return "copper";
    case BS_ITEM_TYPE_DIELECTRIC: return "dielectric";
    case BS_ITEM_TYPE_SOLDERPASTE: return "solder_paste";
    case BS_ITEM_TYPE_SOLDERMASK: return "solder_mask";
    case BS_ITEM_TYPE_SILKSCREEN: return "silkscreen";
    default: return "undefined";
    }
}


/// The name get_stackup shows: the board layer for most items, "dielectric N" for the insulation.
wxString stackupItemName( const BOARD_STACKUP_ITEM& aItem )
{
    if( aItem.GetType() == BS_ITEM_TYPE_DIELECTRIC )
        return wxString::Format( wxS( "dielectric %d" ), aItem.GetDielectricLayerId() );

    return LSET::Name( aItem.GetBrdLayerId() );
}


json stackupItemJson( const BOARD_STACKUP_ITEM& aItem, int aIndex )
{
    json subs = json::array();

    for( int i = 0; i < aItem.GetSublayersCount(); ++i )
    {
        json s = { { "thickness_mm", mmOf( aItem.GetThickness( i ) ) } };

        if( aItem.HasEpsilonRValue() )
        {
            s["epsilon_r"] = aItem.GetEpsilonR( i );
            s["loss_tangent"] = aItem.GetLossTangent( i );
        }

        if( aItem.IsMaterialEditable() )
            s["material"] = utf8( aItem.GetMaterial( i ) );

        subs.push_back( s );
    }

    return { { "index", aIndex },
             { "name", utf8( stackupItemName( aItem ) ) },
             { "type", stackupTypeName( aItem.GetType() ) },
             { "enabled", aItem.IsEnabled() },
             { "sublayers", subs } };
}


/// The stackup, or an error if the board has none defined.
BOARD_STACKUP& requireStackup( BOARD& aBoard )
{
    BOARD_DESIGN_SETTINGS& bds = aBoard.GetDesignSettings();

    if( !bds.m_HasStackup || bds.GetStackupDescriptor().GetList().empty() )
        throw TOOL_ERROR( "the board has no stackup defined" );

    return bds.GetStackupDescriptor();
}


/// Copper, dielectric and where the dielectric between two coppers sits, from the stackup list.
struct STACK_SPAN
{
    double thicknessMm = 0;
    double epsilonR = 0; ///< thickness-weighted
};


/// The dielectric between item aIndex and the next copper in direction aDir (+1 or -1).
STACK_SPAN dielectricRun( const BOARD_STACKUP& aStackup, int aIndex, int aDir )
{
    STACK_SPAN span;
    double     weighted = 0;
    const auto& list = aStackup.GetList();

    for( int i = aIndex + aDir; i >= 0 && i < (int) list.size(); i += aDir )
    {
        const BOARD_STACKUP_ITEM* item = list[i];

        if( item->GetType() == BS_ITEM_TYPE_COPPER )
            return span.thicknessMm > 0 ? STACK_SPAN{ span.thicknessMm, weighted / span.thicknessMm } : span;

        if( item->GetType() != BS_ITEM_TYPE_DIELECTRIC || !item->IsEnabled() )
            continue;

        for( int s = 0; s < item->GetSublayersCount(); ++s )
        {
            double t = mmOf( item->GetThickness( s ) );

            span.thicknessMm += t;
            weighted += t * item->GetEpsilonR( s );
        }
    }

    return span.thicknessMm > 0 ? STACK_SPAN{ span.thicknessMm, weighted / span.thicknessMm } : span;
}


// ---- Impedance ----
// Microstrip: Hammerstad-Jensen (1980) with the Hammerstad thickness correction.  Stripline: IPC-2141.
// Differential: the IPC-2141 coupling factors.  Lengths are in one unit, mm here.

double microstripZ01( double aU )
{
    double f = 6 + ( 2 * std::numbers::pi - 6 ) * std::exp( -std::pow( 30.666 / aU, 0.7528 ) );

    return 60 * std::log( f / aU + std::sqrt( 1 + 4 / ( aU * aU ) ) );
}


double microstripEpsilonEff( double aU, double aEr )
{
    double a = 1 + std::log( ( std::pow( aU, 4 ) + std::pow( aU / 52, 2 ) ) / ( std::pow( aU, 4 ) + 0.432 ) ) / 49
               + std::log( 1 + std::pow( aU / 18.1, 3 ) ) / 18.7;
    double b = 0.564 * std::pow( ( aEr - 0.9 ) / ( aEr + 3 ), 0.053 );

    return ( aEr + 1 ) / 2 + ( aEr - 1 ) / 2 * std::pow( 1 + 10 / aU, -a * b );
}


double microstripZ0( double aW, double aH, double aT, double aEr )
{
    double u = aW / aH;

    if( aT > 0 )
    {
        double coth = 1 / std::tanh( std::sqrt( 6.517 * u ) );
        double du1 = aT / ( std::numbers::pi * aH )
                     * std::log( 1 + 4 * std::numbers::e / ( aT / aH * coth * coth ) );

        u += 0.5 * ( 1 + 1 / std::cosh( std::sqrt( aEr - 1 ) ) ) * du1;
    }

    return microstripZ01( u ) / std::sqrt( microstripEpsilonEff( u, aEr ) );
}


/// aB is the distance between the two reference planes.
double striplineZ0( double aW, double aB, double aT, double aEr )
{
    double ratio = 1.9 * aB / ( 0.8 * aW + aT );

    if( ratio <= 1 )
        throw TOOL_ERROR( "calc_impedance: the trace is too wide for the plane spacing" );

    return 60 / std::sqrt( aEr ) * std::log( ratio );
}


/// Grounded coplanar waveguide: trace with ground pour aGap away on both sides and a plane aH below.
/// KiCad's conformal-mapping COPLANAR calculator with back metal, evaluated at 1 GHz.
double cpwgZ0( double aW, double aGap, double aH, double aT, double aEr )
{
    using TCP = TRANSLINE_PARAMETERS;
    constexpr double MM = TRANSLINE_CALCULATIONS::UNIT_MM;
    COPLANAR         calc;

    calc.SetParameter( TCP::EPSILONR, aEr );
    calc.SetParameter( TCP::TAND, 0.0 );
    calc.SetParameter( TCP::MURC, 1.0 );
    calc.SetParameter( TCP::SIGMA, 5.8e7 );
    calc.SetParameter( TCP::H, aH * MM );
    calc.SetParameter( TCP::T, aT * MM );
    calc.SetParameter( TCP::PHYS_WIDTH, aW * MM );
    calc.SetParameter( TCP::PHYS_S, aGap * MM );
    calc.SetParameter( TCP::PHYS_LEN, 100 * MM );
    calc.SetParameter( TCP::FREQUENCY, 1.0e9 );
    calc.SetParameter( TCP::Z0, 0.0 );
    calc.SetParameter( TCP::ANG_L, 0.0 );
    calc.SetParameter( TCP::CPW_BACKMETAL, 1.0 );
    calc.Analyse();

    double z0 = calc.GetAnalysisResults()[TCP::Z0].first;

    if( !std::isfinite( z0 ) || z0 <= 0 )
        throw TOOL_ERROR( "calc_impedance: no cpwg solution for this geometry" );

    return z0;
}


struct GEOMETRY
{
    bool   cpwg;
    bool   stripline;
    bool   differential;
    double gapMm;    ///< pair: edge to edge.  cpwg: trace edge to ground pour
    double heightMm; ///< microstrip: to the plane.  stripline: plane to plane
    double thicknessMm;
    double epsilonR;
};


/// Single-ended Z0, or the differential impedance when aG.differential.
double impedance( const GEOMETRY& aG, double aWidthMm )
{
    if( aG.cpwg )
        return cpwgZ0( aWidthMm, aG.gapMm, aG.heightMm, aG.thicknessMm, aG.epsilonR );

    double z0 = aG.stripline ? striplineZ0( aWidthMm, aG.heightMm, aG.thicknessMm, aG.epsilonR )
                             : microstripZ0( aWidthMm, aG.heightMm, aG.thicknessMm, aG.epsilonR );

    if( !aG.differential )
        return z0;

    double s = aG.gapMm / aG.heightMm;

    return 2 * z0 * ( aG.stripline ? 1 - 0.347 * std::exp( -2.9 * s ) : 1 - 0.48 * std::exp( -0.96 * s ) );
}


/// Width giving aTarget ohms.  The impedance falls as the trace widens, so bisect.
double solveWidth( const GEOMETRY& aG, double aTarget )
{
    double lo = 0.001 * aG.heightMm;
    double hi = aG.stripline ? ( 1.9 * aG.heightMm - aG.thicknessMm ) / 0.8 * 0.999
                             : ( aG.cpwg ? 5 : 50 ) * aG.heightMm; // past 5 h the coplanar model rounds to 0 ohm

    if( aTarget > impedance( aG, lo ) || aTarget < impedance( aG, hi ) )
        throw TOOL_ERROR( "calc_impedance: no width reaches that impedance with this geometry" );

    for( int i = 0; i < 100; ++i )
    {
        double mid = 0.5 * ( lo + hi );

        if( impedance( aG, mid ) > aTarget )
            lo = mid;
        else
            hi = mid;
    }

    return 0.5 * ( lo + hi );
}


/// Geometry from the stackup for a copper layer: height, epsilon_r and copper thickness.
void geometryFromStackup( BOARD& aBoard, const std::string& aLayer, bool aStripline, GEOMETRY& aG,
                          std::set<std::string>& aTaken )
{
    const BOARD_STACKUP& stackup = requireStackup( aBoard );
    const auto&          list = stackup.GetList();
    wxString             name = wxString::FromUTF8( aLayer );
    int                  at = -1, first = -1, last = -1;

    for( int i = 0; i < (int) list.size(); ++i )
    {
        if( list[i]->GetType() != BS_ITEM_TYPE_COPPER )
            continue;

        first = first < 0 ? i : first;
        last = i;

        if( stackupItemName( *list[i] ) == name )
            at = i;
    }

    if( at < 0 )
        throw TOOL_ERROR( "calc_impedance: " + aLayer + " is not a copper layer of the stackup" );

    bool outer = at == first || at == last;

    if( outer == aStripline )
    {
        throw TOOL_ERROR( std::string( "calc_impedance: " ) + aLayer + ( outer ? " is an outer layer, use microstrip" : " is an inner layer, use stripline" ) );
    }

    STACK_SPAN a = dielectricRun( stackup, at, at == last && !aStripline ? -1 : 1 );
    double     t = mmOf( list[at]->GetThickness() );

    if( aStripline )
    {
        STACK_SPAN b = dielectricRun( stackup, at, -1 );

        if( a.thicknessMm <= 0 || b.thicknessMm <= 0 )
            throw TOOL_ERROR( "calc_impedance: no dielectric next to " + aLayer );

        a = { a.thicknessMm + t + b.thicknessMm,
              ( a.epsilonR * a.thicknessMm + b.epsilonR * b.thicknessMm ) / ( a.thicknessMm + b.thicknessMm ) };
    }
    else if( a.thicknessMm <= 0 )
    {
        throw TOOL_ERROR( "calc_impedance: no dielectric next to " + aLayer );
    }

    if( !aTaken.count( "height_mm" ) )
        aG.heightMm = a.thicknessMm;

    if( !aTaken.count( "epsilon_r" ) )
        aG.epsilonR = a.epsilonR;

    if( !aTaken.count( "copper_thickness_mm" ) )
        aG.thicknessMm = t;
}


void add( TOOL_REGISTRY& aTools, const std::string& aName, const std::string& aDescription, const std::string& aSchema,
          bool aEdits, std::function<json( const json& )> aRun )
{
    PCBUDDY_TOOL tool;

    tool.name = aName;
    tool.description = aDescription;
    tool.inputSchema = json::parse( aSchema );
    tool.edits = aEdits;
    tool.domain = TOOL_DOMAIN::PCB;
    tool.run = [aName, aRun]( const json& aArgs )
    {
        try
        {
            return aRun( aArgs );
        }
        catch( const json::exception& e )
        {
            throw TOOL_ERROR( aName + ": bad arguments: " + e.what() );
        }
    };

    aTools.Register( std::move( tool ) );
}


bool hasAny( const json& aArgs, std::initializer_list<const char*> aKeys )
{
    return std::any_of( aKeys.begin(), aKeys.end(), [&]( const char* k ) { return aArgs.contains( k ); } );
}

} // namespace


void RegisterRulesEditTools( TOOL_REGISTRY& aTools, PCB_EDIT_SESSION& aS )
{
    add( aTools, "list_net_classes",
         "The net classes of the board: Default first, then the named ones. Per class: track_width_mm, "
         "clearance_mm, via_diameter_mm, via_drill_mm, diff_pair_width_mm, diff_pair_gap_mm (null = not set, "
         "inherits Default), the net-name patterns assigned to it and how many nets it applies to.",
         R"({"type":"object","properties":{}})", false,
         [&aS]( const json& )
         {
             BOARD& b = *aS.board;
             json   list = json::array();

             list.push_back( classJson( b, *netSettings( b ).GetDefaultNetclass() ) );

             for( const auto& [name, nc] : netSettings( b ).GetNetclasses() )
                 list.push_back( classJson( b, *nc ) );

             return json{ { "net_classes", list } };
         } );

    add( aTools, "set_net_class",
         "Create or edit a net class by name (\"Default\" edits the default class). Give any of track_width_mm, "
         "clearance_mm, via_diameter_mm, via_drill_mm, diff_pair_width_mm, diff_pair_gap_mm; values you omit are "
         "left as they are (a new class leaves them unset, inheriting Default). Via drill must be below via "
         "diameter. Lengths in mm, above 0 and up to 100. The change is reviewed like a board edit: Manual-mode "
         "Reject and undoing an Auto run put the class back. Returns the class, whether it was created, and "
         "previous (the old values).",
         R"({"type":"object","properties":{"name":{"type":"string"},"track_width_mm":{"type":"number"},
            "clearance_mm":{"type":"number"},"via_diameter_mm":{"type":"number"},"via_drill_mm":{"type":"number"},
            "diff_pair_width_mm":{"type":"number"},"diff_pair_gap_mm":{"type":"number"}},"required":["name"]})",
         true,
         [&aS]( const json& a )
         {
             BOARD&        b = *aS.board;
             NET_SETTINGS& ns = netSettings( b );
             std::string   name = a.at( "name" ).get<std::string>();
             wxString      wname = wxString::FromUTF8( name );

             if( name.empty() )
                 throw TOOL_ERROR( "set_net_class: name is empty" );

             bool                      exists = wname == NETCLASS::Default || ns.HasNetclass( wname );
             std::shared_ptr<NETCLASS> nc = exists ? findClass( b, name ) : nullptr;
             std::map<std::string, int> values;

             for( const CLASS_FIELD& f : CLASS_FIELDS )
             {
                 if( a.contains( f.key ) )
                     values[f.key] = iu( lengthArg( a, f.key ) );
             }

             if( exists && values.empty() )
                 throw TOOL_ERROR( "set_net_class: nothing to change" );

             // Drill against diameter as they will stand, a class without its own value uses Default's
             auto finalValue = [&]( const char* aKey, std::optional<int> ( NETCLASS::*aGet )() const ) -> std::optional<int>
             {
                 if( values.count( aKey ) )
                     return values[aKey];

                 std::optional<int> own = nc ? ( *nc.*aGet )() : std::nullopt;
                 return own ? own : ( *ns.GetDefaultNetclass().*aGet )();
             };

             std::optional<int> dia = finalValue( "via_diameter_mm", &NETCLASS::GetViaDiameterOpt );
             std::optional<int> drill = finalValue( "via_drill_mm", &NETCLASS::GetViaDrillOpt );

             if( dia && drill && *drill >= *dia )
                 throw TOOL_ERROR( "set_net_class: via_drill_mm must be below via_diameter_mm" );

             json previous = nc ? classValues( *nc ) : json( nullptr );
             std::array<std::optional<int>, std::size( CLASS_FIELDS )> before;

             for( size_t i = 0; nc && i < before.size(); ++i )
                 before[i] = ( *nc.*CLASS_FIELDS[i].get )();

             if( !nc )
             {
                 nc = std::make_shared<NETCLASS>( wname, false );
                 nc->SetPriority( (int) ns.GetNetclasses().size() );
                 ns.SetNetclass( wname, nc );
             }

             for( const CLASS_FIELD& f : CLASS_FIELDS )
             {
                 if( values.count( f.key ) )
                     ( *nc.*f.set )( values[f.key] );
             }

             resyncNets( b );

             BOARD* board = &b;

             // A new class is removed again; an existing one gets its own values back
             recordSetting( aS, "netclass:" + name, classLabel( *nc ),
                            [board, wname, exists, before]()
                            {
                                if( !exists )
                                {
                                    auto classes = netSettings( *board ).GetNetclasses();
                                    classes.erase( wname );
                                    netSettings( *board ).SetNetclasses( classes );
                                }
                                else if( std::shared_ptr<NETCLASS> c = classOrNull( *board, wname ) )
                                {
                                    for( size_t i = 0; i < before.size(); ++i )
                                        ( *c.*CLASS_FIELDS[i].set )( before[i] );
                                }

                                resyncNets( *board );
                            } );

             return json{ { "net_class", classJson( b, *nc ) }, { "created", !exists }, { "previous", previous } };
         } );

    add( aTools, "assign_net_class",
         "Assign a net class to one net (\"net\", exact name from list_nets) or to every net matching "
         "\"pattern\" (wildcards * and ?, or a /regex/). Give exactly one of them, plus \"class\" (must exist, "
         "see list_net_classes). It adds a rule: a net that matches several classes gets the combination of "
         "them by class priority, and nets assigned in the schematic keep that assignment too. Fails if "
         "nothing matches. Returns the matched net count and the effective class of up to 20 of them. "
         "Manual-mode Reject and undoing an Auto run remove the assignment again.",
         R"({"type":"object","properties":{"class":{"type":"string"},"net":{"type":"string"},
            "pattern":{"type":"string"}},"required":["class"]})",
         true,
         [&aS]( const json& a )
         {
             BOARD&      b = *aS.board;
             std::string cls = a.at( "class" ).get<std::string>();

             findClass( b, cls );

             if( a.contains( "net" ) == a.contains( "pattern" ) )
                 throw TOOL_ERROR( "assign_net_class: give exactly one of net or pattern" );

             wxString pattern = wxString::FromUTF8( a.contains( "net" ) ? a["net"].get<std::string>()
                                                                          : a["pattern"].get<std::string>() );

             if( pattern.IsEmpty() )
                 throw TOOL_ERROR( "assign_net_class: the net or pattern is empty" );

             std::vector<NETINFO_ITEM*> matched;

             if( a.contains( "net" ) )
             {
                 NETINFO_ITEM* net = b.FindNet( pattern );

                 if( !net || net->GetNetCode() <= 0 )
                     throw TOOL_ERROR( "assign_net_class: no net named " + utf8( pattern ) );

                 matched.push_back( net );
             }
             else
             {
                 EDA_COMBINED_MATCHER matcher( pattern, CTX_NETCLASS );

                 for( NETINFO_ITEM* net : b.GetNetInfo() )
                 {
                     if( net->GetNetCode() > 0 && matcher.Find( net->GetNetname() ) )
                         matched.push_back( net );
                 }

                 if( matched.empty() )
                     throw TOOL_ERROR( "assign_net_class: the pattern matches no net" );
             }

             NET_SETTINGS& ns = netSettings( b );

             using RULE = std::pair<wxString, wxString>;
             std::set<RULE> before;

             for( const auto& [matcher, name] : ns.GetNetclassPatternAssignments() )
                 before.insert( { matcher->GetPattern(), name } );

             ns.SetNetclassPatternAssignment( pattern, wxString::FromUTF8( cls ) );
             resyncNets( b );

             std::set<RULE> added;

             for( const auto& [matcher, name] : ns.GetNetclassPatternAssignments() )
             {
                 if( !before.count( { matcher->GetPattern(), name } ) )
                     added.insert( { matcher->GetPattern(), name } );
             }

             // Undo removes just the rules this call added
             if( !added.empty() )
             {
                 BOARD* board = &b;

                 recordSetting( aS, "assign:" + utf8( pattern ) + ":" + cls,
                                wxString::Format( wxS( "Net class %s assigned to %s (%zu nets)" ),
                                                  wxString::FromUTF8( cls ), pattern, matched.size() ),
                                [board, added]()
                                {
                                    std::erase_if( netSettings( *board ).GetNetclassPatternAssignments(),
                                                   [&]( const auto& r )
                                                   { return added.count( { r.first->GetPattern(), r.second } ) > 0; } );
                                    resyncNets( *board );
                                } );
             }

             json nets = json::array();

             for( NETINFO_ITEM* net : matched )
             {
                 if( nets.size() < NETS_SHOWN )
                     nets.push_back( { { "net", utf8( net->GetNetname() ) },
                                       { "class", utf8( net->GetNetClass()->GetName() ) } } );
             }

             return json{ { "matched", matched.size() }, { "nets", nets } };
         } );

    add( aTools, "get_design_rules",
         "The board-wide design rule minimums in mm: min_clearance_mm, min_track_width_mm, min_connection_width_mm, "
         "min_via_diameter_mm, min_via_annular_width_mm, min_through_hole_mm, min_microvia_diameter_mm, "
         "min_microvia_drill_mm, copper_to_edge_clearance_mm, copper_to_hole_clearance_mm, hole_to_hole_mm, "
         "silk_clearance_mm, min_silk_text_height_mm, min_silk_line_width_mm. DRC checks against these; "
         "net class values are what routing uses (list_net_classes).",
         R"({"type":"object","properties":{}})", false,
         [&aS]( const json& ) { return designRulesJson( aS.board->GetDesignSettings() ); } );

    add( aTools, "set_design_rules",
         "Set board-wide design rule minimums; only the keys given are written (read them first with "
         "get_design_rules, same keys). Each is a length in mm from 0 to 100. These are the DRC minimums, "
         "not the sizes routing uses: change those per net class with set_net_class. Manual-mode Reject and "
         "undoing an Auto run put the old values back. Returns the new rules and previous (the old values of "
         "the changed keys).",
         R"({"type":"object","properties":{"min_clearance_mm":{"type":"number"},"min_track_width_mm":{"type":"number"},
            "min_connection_width_mm":{"type":"number"},"min_via_diameter_mm":{"type":"number"},
            "min_via_annular_width_mm":{"type":"number"},"min_through_hole_mm":{"type":"number"},
            "min_microvia_diameter_mm":{"type":"number"},"min_microvia_drill_mm":{"type":"number"},
            "copper_to_edge_clearance_mm":{"type":"number"},"copper_to_hole_clearance_mm":{"type":"number"},
            "hole_to_hole_mm":{"type":"number"},"silk_clearance_mm":{"type":"number"},
            "min_silk_text_height_mm":{"type":"number"},"min_silk_line_width_mm":{"type":"number"}}})",
         true,
         [&aS]( const json& a )
         {
             BOARD_DESIGN_SETTINGS& bds = aS.board->GetDesignSettings();
             std::map<const RULE_FIELD*, int> values;

             for( const RULE_FIELD& f : RULE_FIELDS )
             {
                 if( a.contains( f.key ) )
                     values[&f] = iu( lengthArg( a, f.key, true ) );
             }

             for( const auto& [key, v] : a.items() )
             {
                 if( std::none_of( std::begin( RULE_FIELDS ), std::end( RULE_FIELDS ),
                                   [&]( const RULE_FIELD& f ) { return key == f.key; } ) )
                     throw TOOL_ERROR( "set_design_rules: unknown rule " + key );
             }

             if( values.empty() )
                 throw TOOL_ERROR( "set_design_rules: nothing to change" );

             json previous = json::object();

             BOARD* board = aS.board;

             for( const auto& [f, v] : values )
             {
                 int old = bds.*f->member;

                 previous[f->key] = mmOf( old );
                 bds.*f->member = v;
                 recordSetting( aS, std::string( "rule:" ) + f->key,
                                wxString::Format( wxS( "Design rule %s: %g mm" ), keyLabel( f->key ), mmOf( v ) ),
                                [board, member = f->member, old]() { board->GetDesignSettings().*member = old; } );
             }

             return json{ { "rules", designRulesJson( bds ) }, { "previous", previous } };
         } );

    add( aTools, "get_stackup",
         "The board stackup from top to bottom: copper_layers, board thickness_mm, and per layer its index "
         "(for set_stackup_layer), name, type (copper, dielectric, solder_mask, silkscreen, solder_paste), "
         "and sublayers with thickness_mm and, for dielectric and solder mask, epsilon_r, loss_tangent and "
         "material. Reports stackup_defined false when the board has none.",
         R"({"type":"object","properties":{}})", false,
         [&aS]( const json& )
         {
             BOARD_DESIGN_SETTINGS& bds = aS.board->GetDesignSettings();
             json                   out = { { "copper_layers", bds.GetCopperLayerCount() } };

             if( !bds.m_HasStackup || bds.GetStackupDescriptor().GetList().empty() )
             {
                 out["stackup_defined"] = false;
                 return out;
             }

             const BOARD_STACKUP& st = bds.GetStackupDescriptor();
             json                 layers = json::array();

             for( int i = 0; i < (int) st.GetList().size(); ++i )
                 layers.push_back( stackupItemJson( *st.GetList()[i], i ) );

             out["stackup_defined"] = true;
             out["thickness_mm"] = mmOf( st.BuildBoardThicknessFromStackup() );
             out["layers"] = layers;
             return out;
         } );

    add( aTools, "set_copper_layers",
         "Add copper layers: count is the new total (4, 6 ... 32), above the current one; removing layers is "
         "left to Board Setup. The stackup is reset to KiCad's default for that count, so set thicknesses and "
         "materials with set_stackup_layer afterwards. Manual-mode Reject and undoing an Auto run put the old "
         "layers and stackup back.",
         R"({"type":"object","properties":{"count":{"type":"integer"}},"required":["count"]})", true,
         [&aS]( const json& a )
         {
             BOARD*                 board = aS.board;
             BOARD_DESIGN_SETTINGS& bds = board->GetDesignSettings();
             const int              old = bds.GetCopperLayerCount();
             const int              count = a.at( "count" ).get<int>();

             if( count <= old || count > 32 || count % 2 )
                 throw TOOL_ERROR( "set_copper_layers: count must be even, above " + std::to_string( old )
                                   + " and at most 32" );

             auto restore = [board, old, stackup = bds.GetStackupDescriptor(), had = bds.m_HasStackup,
                             modified = aS.modified]()
             {
                 board->SetCopperLayerCount( old );
                 board->GetDesignSettings().GetStackupDescriptor() = stackup;
                 board->GetDesignSettings().m_HasStackup = had;

                 if( modified )
                     modified();
             };

             board->SetCopperLayerCount( count );
             board->SetVisibleLayers( board->GetVisibleLayers() | LSET::AllCuMask( count ) );

             BOARD_STACKUP& stackup = bds.GetStackupDescriptor();
             stackup.RemoveAll();
             stackup.BuildDefaultStackupList( &bds, count );
             bds.m_HasStackup = true;

             recordSetting( aS, "copper_layers", wxString::Format( wxS( "Copper layers: %d" ), count ), restore );

             return json{ { "copper_layers", count }, { "previous", old } };
         } );

    add( aTools, "set_stackup_layer",
         "Change one stackup layer, named by \"index\" from get_stackup or by \"layer\" name (copper layers: "
         "F.Cu, In1.Cu ...). Give any of thickness_mm (copper, dielectric, solder mask; 0 to 10, not on a "
         "thickness-locked layer), epsilon_r (dielectric and solder mask; 1 to 100) and material (dielectric, "
         "solder mask, silkscreen). \"sublayer\" picks a sublayer of a multi-part dielectric (default 0). The "
         "copper layer count is set_copper_layers. Manual-mode Reject and undoing an Auto run put the old "
         "values back. Returns the layer, previous (the old values) and the new board thickness_mm.",
         R"({"type":"object","properties":{"index":{"type":"integer"},"layer":{"type":"string"},
            "sublayer":{"type":"integer"},"thickness_mm":{"type":"number"},"epsilon_r":{"type":"number"},
            "material":{"type":"string"}}})",
         true,
         [&aS]( const json& a )
         {
             BOARD&          b = *aS.board;
             BOARD_STACKUP&  st = requireStackup( b );
             const auto&     list = st.GetList();
             int             at = -1;

             if( a.contains( "index" ) == a.contains( "layer" ) )
                 throw TOOL_ERROR( "set_stackup_layer: give exactly one of index or layer" );

             if( a.contains( "index" ) )
             {
                 at = a["index"].get<int>();
             }
             else
             {
                 wxString name = wxString::FromUTF8( a["layer"].get<std::string>() );

                 for( int i = 0; i < (int) list.size(); ++i )
                 {
                     if( stackupItemName( *list[i] ) == name )
                         at = i;
                 }
             }

             if( at < 0 || at >= (int) list.size() )
                 throw TOOL_ERROR( "set_stackup_layer: no such stackup layer" );

             BOARD_STACKUP_ITEM& item = *list[at];
             int                 sub = a.value( "sublayer", 0 );

             if( sub < 0 || sub >= item.GetSublayersCount() )
                 throw TOOL_ERROR( "set_stackup_layer: sublayer out of range" );

             if( !hasAny( a, { "thickness_mm", "epsilon_r", "material" } ) )
                 throw TOOL_ERROR( "set_stackup_layer: nothing to change" );

             std::optional<int>      thickness;
             std::optional<double>   epsilon;
             std::optional<wxString> material;

             if( a.contains( "thickness_mm" ) )
             {
                 double t = a["thickness_mm"].get<double>();

                 if( !item.IsThicknessEditable() )
                     throw TOOL_ERROR( "set_stackup_layer: the thickness of this layer type is fixed" );

                 if( item.IsThicknessLocked( sub ) )
                     throw TOOL_ERROR( "set_stackup_layer: this layer's thickness is locked" );

                 if( t <= 0 || t > 10 )
                     throw TOOL_ERROR( "set_stackup_layer: thickness_mm must be above 0 and up to 10" );

                 thickness = iu( t );
             }

             if( a.contains( "epsilon_r" ) )
             {
                 double e = a["epsilon_r"].get<double>();

                 if( !item.HasEpsilonRValue() )
                     throw TOOL_ERROR( "set_stackup_layer: epsilon_r applies to dielectric and solder mask only" );

                 if( e < 1 || e > 100 )
                     throw TOOL_ERROR( "set_stackup_layer: epsilon_r must be 1 to 100" );

                 epsilon = e;
             }

             if( a.contains( "material" ) )
             {
                 std::string m = a["material"].get<std::string>();

                 if( !item.IsMaterialEditable() )
                     throw TOOL_ERROR( "set_stackup_layer: this layer type has no material" );

                 if( m.empty() )
                     throw TOOL_ERROR( "set_stackup_layer: material is empty" );

                 material = wxString::FromUTF8( m );
             }

             json     previous = stackupItemJson( item, at )["sublayers"][sub];
             int      oldThickness = item.GetThickness( sub );
             double   oldEpsilon = item.HasEpsilonRValue() ? item.GetEpsilonR( sub ) : 0;
             wxString oldMaterial = item.IsMaterialEditable() ? item.GetMaterial( sub ) : wxString();

             if( thickness )
                 item.SetThickness( *thickness, sub );

             if( epsilon )
                 item.SetEpsilonR( *epsilon, sub );

             if( material )
                 item.SetMaterial( *material, sub );

             b.GetDesignSettings().SetBoardThickness( st.BuildBoardThicknessFromStackup() );

             wxString label = wxString::Format( wxS( "Stackup %s: thickness %g mm" ), stackupItemName( item ),
                                                mmOf( item.GetThickness( sub ) ) );

             if( item.HasEpsilonRValue() )
                 label += wxString::Format( wxS( ", epsilon_r %g" ), item.GetEpsilonR( sub ) );

             if( item.IsMaterialEditable() )
                 label += wxS( ", " ) + item.GetMaterial( sub );

             BOARD* board = &b;

             recordSetting( aS, "stackup:" + std::to_string( at ) + ":" + std::to_string( sub ), label,
                            [board, at, sub, oldThickness, oldEpsilon, oldMaterial]()
                            {
                                BOARD_DESIGN_SETTINGS& bds = board->GetDesignSettings();
                                BOARD_STACKUP&         stack = bds.GetStackupDescriptor();

                                if( at >= (int) stack.GetList().size() || sub >= stack.GetList()[at]->GetSublayersCount() )
                                    return;

                                BOARD_STACKUP_ITEM& it = *stack.GetList()[at];

                                it.SetThickness( oldThickness, sub );

                                if( it.HasEpsilonRValue() )
                                    it.SetEpsilonR( oldEpsilon, sub );

                                if( it.IsMaterialEditable() )
                                    it.SetMaterial( oldMaterial, sub );

                                bds.SetBoardThickness( stack.BuildBoardThicknessFromStackup() );
                            } );

             return json{ { "layer", stackupItemJson( item, at ) },
                          { "previous", previous },
                          { "thickness_mm", mmOf( st.BuildBoardThicknessFromStackup() ) } };
         } );

    add( aTools, "calc_impedance",
         "Characteristic impedance by formula; changes nothing. type is microstrip (outer layer, one reference "
         "plane at height_mm), stripline (inner layer, planes height_mm apart, trace centred) or cpwg "
         "(grounded coplanar waveguide, the usual RF feed on 2-layer boards: outer-layer trace with ground pour "
         "gap_mm from each edge and a plane height_mm below; tie the pour down with via_fence). Set "
         "differential true for a pair and give gap_mm (edge to edge). Give width_mm to get the impedance "
         "(z0_ohm, or zdiff_ohm for a pair), or target_z0_ohm to get the width_mm that reaches it (the target "
         "is the differential impedance for a pair; the gap stays as given). Inputs in mm: height_mm, "
         "copper_thickness_mm (default 0.035), epsilon_r (default 4.3). Or pass layer (a copper layer name) "
         "to take height_mm, epsilon_r and copper_thickness_mm from the board stackup; explicit values "
         "override. Method: Hammerstad-Jensen microstrip, IPC-2141 stripline and differential coupling. "
         "cpwg uses KiCad's conformal-mapping coplanar model (about 5 percent). Accuracy: single microstrip about 2 percent, single stripline about 5 percent (w/b below 0.35), "
         "differential about 10 percent. Use the fab's field solver for tight tolerances.",
         R"({"type":"object","properties":{"type":{"type":"string","enum":["microstrip","stripline","cpwg"]},
            "differential":{"type":"boolean"},"width_mm":{"type":"number"},"target_z0_ohm":{"type":"number"},
            "gap_mm":{"type":"number"},"height_mm":{"type":"number"},"epsilon_r":{"type":"number"},
            "copper_thickness_mm":{"type":"number"},"layer":{"type":"string"}},"required":["type"]})",
         false,
         [&aS]( const json& a )
         {
             std::string type = a.at( "type" ).get<std::string>();

             if( type != "microstrip" && type != "stripline" && type != "cpwg" )
                 throw TOOL_ERROR( "calc_impedance: type must be microstrip, stripline or cpwg" );

             GEOMETRY g = { type == "cpwg", type == "stripline", a.value( "differential", false ), 0, 0, 0.035, 4.3 };

             if( g.cpwg )
             {
                 if( g.differential )
                     throw TOOL_ERROR( "calc_impedance: cpwg is single-ended" );

                 if( !a.contains( "gap_mm" ) )
                     throw TOOL_ERROR( "calc_impedance: cpwg needs gap_mm (trace edge to ground pour)" );

                 g.gapMm = lengthArg( a, "gap_mm" );
             }
             std::set<std::string> given;

             if( a.contains( "width_mm" ) == a.contains( "target_z0_ohm" ) )
                 throw TOOL_ERROR( "calc_impedance: give exactly one of width_mm or target_z0_ohm" );

             if( g.differential )
             {
                 if( !a.contains( "gap_mm" ) )
                     throw TOOL_ERROR( "calc_impedance: a differential pair needs gap_mm" );

                 g.gapMm = lengthArg( a, "gap_mm" );
             }

             for( const char* k : { "height_mm", "epsilon_r", "copper_thickness_mm" } )
             {
                 if( a.contains( k ) )
                     given.insert( k );
             }

             if( given.count( "height_mm" ) )
                 g.heightMm = lengthArg( a, "height_mm" );

             if( given.count( "epsilon_r" ) )
             {
                 g.epsilonR = a["epsilon_r"].get<double>();

                 if( g.epsilonR < 1 || g.epsilonR > 100 )
                     throw TOOL_ERROR( "calc_impedance: epsilon_r must be 1 to 100" );
             }

             if( given.count( "copper_thickness_mm" ) )
                 g.thicknessMm = lengthArg( a, "copper_thickness_mm", true );

             if( a.contains( "layer" ) )
                 geometryFromStackup( *aS.board, a["layer"].get<std::string>(), g.stripline, g, given );
             else if( !given.count( "height_mm" ) )
                 throw TOOL_ERROR( "calc_impedance: give height_mm or layer" );

             json out = { { "type", type },
                          { "differential", g.differential },
                          { "height_mm", g.heightMm },
                          { "epsilon_r", g.epsilonR },
                          { "copper_thickness_mm", g.thicknessMm } };

             if( g.differential || g.cpwg )
                 out["gap_mm"] = g.gapMm;

             double width = a.contains( "width_mm" ) ? lengthArg( a, "width_mm" ) : 0;

             if( a.contains( "target_z0_ohm" ) )
             {
                 double target = a["target_z0_ohm"].get<double>();

                 if( target <= 0 )
                     throw TOOL_ERROR( "calc_impedance: target_z0_ohm must be above 0" );

                 width = solveWidth( g, target );
             }

             out["width_mm"] = width;
             out[g.differential ? "zdiff_ohm" : "z0_ohm"] = impedance( g, width );

             if( g.stripline && width / g.heightMm > 0.35 )
                 out["warning"] = "w/b above 0.35: the stripline formula is less accurate here";

             return out;
         } );

    add( aTools, "check_impedance",
         "Check a routed net's characteristic impedance against a target; changes nothing. Takes every track "
         "of the net, groups them by layer and width and gives each group's length and impedance from the board "
         "stackup (calc_impedance's formulas; an outer layer is microstrip, an inner one stripline). Groups off "
         "target_z0_ohm by more than tolerance_pct (default 10) are listed under off_target, with the width_mm "
         "that would hit the target. For a pair set differential true and give gap_mm (edge to edge) and target "
         "the differential impedance. Not modelled: coplanar pour, solder mask, neighbouring copper; a layer "
         "without a reference plane next to it gives a meaningless number, so check the stackup first.",
         R"({"type":"object","required":["net","target_z0_ohm"],"properties":{"net":{"type":"string"},
            "target_z0_ohm":{"type":"number"},"tolerance_pct":{"type":"number"},"differential":{"type":"boolean"},
            "gap_mm":{"type":"number"}}})",
         false,
         [&aS]( const json& a )
         {
             BOARD&      b = *aS.board;
             std::string net = a.at( "net" ).get<std::string>();
             double      target = a.at( "target_z0_ohm" ).get<double>();
             double      tolerance = a.value( "tolerance_pct", 10.0 );
             bool        differential = a.value( "differential", false );

             if( target <= 0 || tolerance <= 0 )
                 throw TOOL_ERROR( "check_impedance: target_z0_ohm and tolerance_pct must be above 0" );

             if( differential && !a.contains( "gap_mm" ) )
                 throw TOOL_ERROR( "check_impedance: a differential pair needs gap_mm" );

             NETINFO_ITEM* item = b.FindNet( wxString::FromUTF8( net ) );

             if( !item )
                 throw TOOL_ERROR( "check_impedance: no net " + net );

             std::map<std::pair<std::string, int>, double> groups; // (layer, width) -> length in IU

             for( PCB_TRACK* t : b.Tracks() )
             {
                 if( t->GetNetCode() == item->GetNetCode() && t->Type() != PCB_VIA_T )
                     groups[{ std::string( LSET::Name( t->GetLayer() ).utf8_string() ), t->GetWidth() }] += t->GetLength();
             }

             if( groups.empty() )
                 throw TOOL_ERROR( "check_impedance: " + net + " has no routed tracks" );

             json   rows = json::array(), off = json::array();
             double gap = differential ? lengthArg( a, "gap_mm" ) : 0;

             for( const auto& [key, length] : groups )
             {
                 const auto& [layer, widthIU] = key;
                 const bool  stripline = !( layer == "F.Cu" || layer == "B.Cu" );
                 GEOMETRY    g = { false, stripline, differential, gap, 0, 0.035, 4.3 };
                 std::set<std::string> none;

                 geometryFromStackup( b, layer, stripline, g, none );

                 double width = mmOf( widthIU );
                 double z = impedance( g, width );
                 json   row = { { "layer", layer }, { "width_mm", width }, { "length_mm", pcbIUScale.IUTomm( length ) },
                                { differential ? "zdiff_ohm" : "z0_ohm", std::round( z * 10 ) / 10 } };

                 rows.push_back( row );

                 if( std::abs( z - target ) > target * tolerance / 100 )
                 {
                     try
                     {
                         row["width_mm_for_target"] = std::round( solveWidth( g, target ) * 1000 ) / 1000;
                     }
                     catch( const TOOL_ERROR& )
                     {
                         row["width_mm_for_target"] = nullptr;
                     }

                     off.push_back( row );
                 }
             }

             return json{ { "net", net }, { "target_ohm", target }, { "groups", rows }, { "off_target", off } };
         } );
}
