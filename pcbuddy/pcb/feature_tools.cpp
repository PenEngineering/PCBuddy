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

#include <pcbuddy/pcb/feature_tools.h>

#include <board.h>
#include <board_commit.h>
#include <board_design_settings.h>
#include <connectivity/connectivity_data.h>
#include <footprint.h>
#include <geometry/shape_line_chain.h>
#include <geometry/shape_poly_set.h>
#include <pad.h>
#include <pcb_shape.h>
#include <pcb_track.h>
#include <ratsnest/ratsnest_data.h>
#include <zone.h>

#include <pcbuddy/agent/tool_registry.h>
#include <pcbuddy/core/proposal.h>
#include <pcbuddy/pcb/clearance_check.h>
#include <pcbuddy/pcb/track_builder.h>

#include <algorithm>
#include <cmath>
#include <map>
#include <optional>
#include <queue>

using json = nlohmann::json;


namespace
{

constexpr size_t MAX_CANDIDATES = 5000;
constexpr double DEFAULT_PS_PER_MM = 6.7;
const char*      HOLE_NAME = "MountingHole";


int iu( double aMm )
{
    return pcbIUScale.mmToIU( aMm );
}


double mmOf( double aIU )
{
    return pcbIUScale.IUTomm( static_cast<int>( aIU ) );
}


double positive( const json& aArgs, const char* aKey )
{
    double v = aArgs.at( aKey ).get<double>();

    if( v <= 0 )
        throw TOOL_ERROR( std::string( aKey ) + " must be above zero" );

    return v;
}


VECTOR2I parsePoint( const json& aPoint )
{
    return VECTOR2I( iu( aPoint.at( "x_mm" ).get<double>() ), iu( aPoint.at( "y_mm" ).get<double>() ) );
}


std::string idOf( const BOARD_ITEM& aItem )
{
    return aItem.m_Uuid.AsStdString();
}


const char* POINT_SCHEMA = R"({"type":"object","properties":{"x_mm":{"type":"number"},"y_mm":{"type":"number"}},
                               "required":["x_mm","y_mm"]})";


/// A mounting hole is a footprint named MountingHole* with a single round pad.
bool isMountingHole( const FOOTPRINT& aFp )
{
    return aFp.GetFPID().GetLibItemName().wx_str().StartsWith( wxString( HOLE_NAME ) ) && aFp.Pads().size() == 1;
}


FOOTPRINT& resolveHole( BOARD& aBoard, const std::string& aId )
{
    BOARD_ITEM* item = nullptr;

    try
    {
        item = aBoard.ResolveItem( KIID( aId ), true );
    }
    catch( const std::exception& )
    {
    }

    if( !item || item->Type() != PCB_FOOTPRINT_T || !isMountingHole( *static_cast<FOOTPRINT*>( item ) ) )
        throw TOOL_ERROR( "no mounting hole with id " + aId );

    return *static_cast<FOOTPRINT*>( item );
}


json holeJson( const FOOTPRINT& aFp )
{
    const PAD& pad = *aFp.Pads().front();
    json       j = { { "id", idOf( aFp ) },
                     { "ref", aFp.GetReference().ToStdString() },
                     { "x_mm", mmOf( aFp.GetPosition().x ) },
                     { "y_mm", mmOf( aFp.GetPosition().y ) },
                     { "drill_mm", mmOf( pad.GetDrillSize().x ) },
                     { "plated", pad.GetAttribute() == PAD_ATTRIB::PTH } };

    if( pad.GetAttribute() == PAD_ATTRIB::PTH )
        j["pad_diameter_mm"] = mmOf( pad.GetSize( F_Cu ).x );

    return j;
}


/// Set a hole pad to aDrill and, when aPadDia is above zero, a plated pad of that diameter.
void shapeHolePad( PAD& aPad, double aDrillMm, double aPadDiaMm )
{
    bool plated = aPadDiaMm > 0;

    aPad.SetAttribute( plated ? PAD_ATTRIB::PTH : PAD_ATTRIB::NPTH );
    aPad.SetLayerSet( plated ? PAD::PTHMask() : PAD::UnplatedHoleMask() );
    aPad.SetShape( PADSTACK::ALL_LAYERS, PAD_SHAPE::CIRCLE );
    aPad.SetDrillShape( PAD_DRILL_SHAPE::CIRCLE );
    aPad.SetDrillSize( VECTOR2I( iu( aDrillMm ), iu( aDrillMm ) ) );
    aPad.SetSize( PADSTACK::ALL_LAYERS, VECTOR2I( iu( plated ? aPadDiaMm : aDrillMm ), iu( plated ? aPadDiaMm : aDrillMm ) ) );
}


/// A pad diameter must leave a copper ring around the drill; zero means unplated.
double padDiameterArg( const json& aArgs, double aDrill )
{
    if( !aArgs.contains( "pad_diameter_mm" ) )
        return 0;

    double dia = aArgs["pad_diameter_mm"].get<double>();

    if( dia != 0 && dia <= aDrill )
        throw TOOL_ERROR( "pad_diameter_mm must be larger than drill_mm (or 0 for an unplated hole)" );

    return dia;
}


/// The width the board's existing Edge.Cuts shapes use, so a new cutout matches.
int edgeWidth( BOARD& aBoard )
{
    for( BOARD_ITEM* item : aBoard.Drawings() )
    {
        if( item->Type() == PCB_SHAPE_T && item->GetLayer() == Edge_Cuts )
            return static_cast<PCB_SHAPE*>( item )->GetWidth();
    }

    return iu( 0.05 );
}


std::unique_ptr<PCB_SHAPE> edgeShape( BOARD& aBoard, SHAPE_T aType, int aWidth )
{
    auto s = std::make_unique<PCB_SHAPE>( &aBoard, aType );

    s->SetLayer( Edge_Cuts );
    s->SetWidth( aWidth );
    s->SetFilled( false );
    return s;
}


std::vector<VECTOR2I> parsePolygon( const json& aPoints, const char* aWhat )
{
    std::vector<VECTOR2I> pts;

    for( const json& p : aPoints )
        pts.push_back( parsePoint( p ) );

    if( pts.size() < 3 )
        throw TOOL_ERROR( std::string( aWhat ) + " needs at least 3 points" );

    SHAPE_LINE_CHAIN chain( pts, true );

    if( chain.SelfIntersecting() || std::abs( chain.Area() ) < 1 )
        throw TOOL_ERROR( std::string( aWhat ) + " must be a simple polygon (no crossing edges, nonzero area)" );

    return pts;
}


/// Wires of one net: a node is a (position, layer) pair; a via joins its layers at its position.
struct NET_GRAPH
{
    using NODE = std::pair<std::pair<int, int>, int>;

    struct EDGE
    {
        NODE   to;
        double len;
        bool   via;
    };

    std::map<NODE, std::vector<EDGE>> adj;

    static NODE node( const VECTOR2I& aAt, int aLayer ) { return { { aAt.x, aAt.y }, aLayer }; }

    void link( const NODE& a, const NODE& b, double aLen, bool aVia )
    {
        adj[a].push_back( { b, aLen, aVia } );
        adj[b].push_back( { a, aLen, aVia } );
    }
};


struct NET_STATS
{
    double length = 0; ///< tracks and arcs only, IU
    int    tracks = 0;
    int    vias = 0;
    bool   unrouted = false;
};


NETINFO_ITEM& findNet( BOARD& aBoard, const std::string& aName )
{
    NETINFO_ITEM* net = aBoard.FindNet( wxString::FromUTF8( aName ) );

    if( !net )
        throw TOOL_ERROR( "no net " + aName );

    return *net;
}


NET_STATS netStats( BOARD& aBoard, const NETINFO_ITEM& aNet )
{
    NET_STATS s;

    for( PCB_TRACK* t : aBoard.Tracks() )
    {
        if( t->GetNetCode() != aNet.GetNetCode() )
            continue;

        if( t->Type() == PCB_VIA_T )
        {
            ++s.vias;
        }
        else
        {
            ++s.tracks;
            s.length += t->GetLength();
        }
    }

    RN_NET* rn = aBoard.GetConnectivity()->GetRatsnestForNet( aNet.GetNetCode() );
    s.unrouted = rn && !rn->GetEdges().empty();
    return s;
}


PAD& findPad( BOARD& aBoard, const std::string& aName )
{
    size_t     dot = aName.rfind( '.' );
    FOOTPRINT* fp = dot == std::string::npos ? nullptr
                                             : aBoard.FindFootprintByReference( wxString::FromUTF8( aName.substr( 0, dot ) ) );
    PAD*       pad = fp ? fp->FindPadByNumber( wxString::FromUTF8( aName.substr( dot + 1 ) ) ) : nullptr;

    if( !pad )
        throw TOOL_ERROR( "no pad " + aName + " (use REF.PIN, e.g. U1.3)" );

    return *pad;
}


/// Shortest copper path between two pads of one net; nullopt when the copper does not join them.
std::optional<std::pair<double, int>> padPathLength( BOARD& aBoard, PAD& aFrom, PAD& aTo )
{
    using NODE = NET_GRAPH::NODE;

    NET_GRAPH g;
    int       code = aFrom.GetNetCode();

    // A track end touches a pad when it lies inside the pad on a layer the pad has copper on
    auto padNodes = [&]( PAD& aPad, const NODE& aPadNode, const VECTOR2I& aEnd, int aLayer )
    {
        if( aPad.IsOnLayer( static_cast<PCB_LAYER_ID>( aLayer ) ) && aPad.HitTest( aEnd ) )
            g.link( aPadNode, NET_GRAPH::node( aEnd, aLayer ), 0, false );
    };

    NODE src = NET_GRAPH::node( aFrom.GetPosition(), -1 );
    NODE dst = NET_GRAPH::node( aTo.GetPosition(), -2 );

    for( PCB_TRACK* t : aBoard.Tracks() )
    {
        if( t->GetNetCode() != code )
            continue;

        if( t->Type() == PCB_VIA_T )
        {
            PCB_VIA* via = static_cast<PCB_VIA*>( t );
            VECTOR2I at = via->GetPosition();
            NODE     hub = NET_GRAPH::node( at, -100 );

            // Entering the hub is what counts as using the via
            for( PCB_LAYER_ID l : via->GetLayerSet().Seq() )
            {
                if( !IsCopperLayer( l ) )
                    continue;

                g.adj[NET_GRAPH::node( at, l )].push_back( { hub, 0, true } );
                g.adj[hub].push_back( { NET_GRAPH::node( at, l ), 0, false } );
                padNodes( aFrom, src, at, l );
                padNodes( aTo, dst, at, l );
            }

            continue;
        }

        int layer = t->GetLayer();

        g.link( NET_GRAPH::node( t->GetStart(), layer ), NET_GRAPH::node( t->GetEnd(), layer ), t->GetLength(), false );

        for( const VECTOR2I& end : { t->GetStart(), t->GetEnd() } )
        {
            padNodes( aFrom, src, end, layer );
            padNodes( aTo, dst, end, layer );
        }
    }

    // Dijkstra over (length, vias); ties do not matter
    std::map<NODE, std::pair<double, int>> best;
    using ITEM = std::pair<double, std::pair<int, NODE>>;
    std::priority_queue<ITEM, std::vector<ITEM>, std::greater<ITEM>> queue;

    best[src] = { 0, 0 };
    queue.push( { 0, { 0, src } } );

    while( !queue.empty() )
    {
        auto [len, rest] = queue.top();
        queue.pop();

        NODE cur = rest.second;

        if( len > best[cur].first )
            continue;

        if( cur == dst )
            return best[cur];

        for( const NET_GRAPH::EDGE& e : g.adj[cur] )
        {
            double nl = len + e.len;
            int    nv = best[cur].second + ( e.via ? 1 : 0 );
            auto   it = best.find( e.to );

            if( it == best.end() || nl < it->second.first )
            {
                best[e.to] = { nl, nv };
                queue.push( { nl, { nv, e.to } } );
            }
        }
    }

    return std::nullopt;
}


json statsJson( const NET_STATS& aStats )
{
    return { { "length_mm", mmOf( aStats.length ) },
             { "tracks", aStats.tracks },
             { "vias", aStats.vias },
             { "has_unrouted", aStats.unrouted } };
}


/**
 * Stage a via of aNet at each of aPoints that passes the board's clearance rules and is at least
 * aMinSpacing from every via placed before it (0 = no spacing check).  With aSteps (one per point),
 * a blocked via is moved by that step, up to three times.  Returns the tool result: placed, skipped,
 * skipped_for, unchecked and ids.
 */
json stageVias( PCB_EDIT_SESSION& aS, const wxString& aNet, const std::vector<VECTOR2I>& aPoints,
                PCB_LAYER_ID aFrom, PCB_LAYER_ID aTo, std::optional<double> aSize, std::optional<double> aDrill,
                int aMinSpacing, const wxString& aLabel, const std::vector<VECTOR2I>& aSteps = {} )
{
    BOARD&                                             b = *aS.board;
    std::vector<std::unique_ptr<BOARD_CONNECTED_ITEM>> placed;
    std::vector<VECTOR2I>                              at;
    int                                                skipped = 0, unchecked = 0;
    json                                               rules = json::object(); // rule broken -> positions

    for( size_t i = 0; i < aPoints.size(); ++i )
    {
        std::string blocked; // empty when only the spacing stopped it

        for( int move = 0; move <= ( aSteps.empty() ? 0 : 3 ); ++move )
        {
            VECTOR2I p = aSteps.empty() ? aPoints[i] : aPoints[i] + aSteps[i] * move;

            bool crowded = std::any_of( at.begin(), at.end(), [&]( const VECTOR2I& q )
                                        { return ( q - p ).EuclideanNorm() < aMinSpacing; } );

            if( crowded )
            {
                blocked.clear();
                break;
            }

            BUILT                  built = BuildVia( b, aNet, p, aFrom, aTo, aSize, aDrill );
            std::vector<UNCHECKED> unc;
            std::vector<DRC_HIT>   hits = CheckItems( b, { built.items.front().get() }, unc );

            // the check above only sees the board, not the vias picked in this call
            int  holeApart = static_cast<PCB_VIA*>( built.items.front().get() )->GetDrillValue()
                             + b.GetDesignSettings().m_HoleToHoleMin;
            bool tooClose = std::any_of( at.begin(), at.end(), [&]( const VECTOR2I& q )
                                         { return ( q - p ).EuclideanNorm() < holeApart; } );

            if( tooClose )
            {
                blocked = "hole_to_hole";
                continue;
            }

            if( !hits.empty() )
            {
                blocked = hits.front().kind.ToStdString();
                continue;
            }

            unchecked += unc.empty() ? 0 : 1;
            at.push_back( p );
            placed.push_back( std::move( built.items.front() ) );
            blocked = "placed";
            break;
        }

        if( blocked != "placed" )
        {
            ++skipped;

            if( !blocked.empty() )
                rules[blocked] = rules.value( blocked, 0 ) + 1;
        }
    }

    json ids = json::array();

    for( auto& v : placed )
    {
        ids.push_back( idOf( *v ) );

        if( aS.proposal )
            aS.proposal->Record( v.get(), CHT_ADD, aLabel );

        aS.commit().Add( v.release() );
    }

    if( !ids.empty() )
        aS.push();

    return json{ { "placed", ids.size() }, { "skipped", skipped }, { "skipped_for", rules },
                 { "unchecked", unchecked }, { "ids", ids } };
}


// ---- Printed antennas ----
// Wire antennas: quarter-wave lengths scaled by a velocity factor (default 0.8, a trace on FR4 at the
// board edge), meanders given 20 % more wire for the coupling between their runs.  Patch: the
// transmission-line model with an inset feed (Balanis, Antenna Theory, 4th ed., section 14.2).
// All of it is a starting point to tune on a VNA, not a solved design.

constexpr double C_MM_MHZ = 299792.458;  ///< speed of light, mm * MHz
constexpr double MEANDER_EXTRA = 1.2;


/// One antenna pad.  Coordinates are mm in the antenna frame: feed at the origin, the board's
/// ground plane at y > 0, the radiator at y < 0 running toward +x.
struct ANT_PAD
{
    wxString                           number;
    VECTOR2D                           at;
    bool                               ground = false; ///< on the ground net, else the feed net
    bool                               via = false;    ///< plated hole down to the bottom ground
    std::vector<std::vector<VECTOR2D>> wires;          ///< polylines, trace width wide
    std::vector<VECTOR2D>              fill;           ///< filled polygon
};


/// Extend aPath toward +x with a meander adding aLength of wire: runs of aPitch along x joined by
/// swings of aAmp toward the ground and back.
void meander( std::vector<VECTOR2D>& aPath, double aLength, double aAmp, double aPitch )
{
    VECTOR2D p = aPath.back();
    bool     along = true;
    int      dir = 1;

    for( double left = aLength; left > 1e-6; along = !along )
    {
        double step = std::min( along ? aPitch : aAmp, left );

        p += along ? VECTOR2D( step, 0 ) : VECTOR2D( 0, dir * step );
        aPath.push_back( p );
        left -= step;

        if( !along )
            dir = -dir;
    }
}


double pathLength( const std::vector<VECTOR2D>& aPath )
{
    double len = 0;

    for( size_t i = 1; i < aPath.size(); ++i )
        len += ( aPath[i] - aPath[i - 1] ).EuclideanNorm();

    return len;
}


double numArg( const json& aArgs, const char* aKey, double aDefault )
{
    return aArgs.contains( aKey ) ? positive( aArgs, aKey ) : aDefault;
}


/// Antenna pads for add_printed_antenna's arguments; aInfo receives the dimensions used.
std::vector<ANT_PAD> buildAntenna( const json& a, json& aInfo )
{
    std::string type = a.at( "type" ).get<std::string>();
    double      f = positive( a, "frequency_mhz" );
    double      w = numArg( a, "trace_width_mm", 0.5 );
    double      vf = numArg( a, "velocity_factor", 0.8 );

    if( vf > 1 )
        throw TOOL_ERROR( "add_printed_antenna: velocity_factor must be at most 1" );

    double               quarter = C_MM_MHZ / f / 4 * vf;
    std::vector<ANT_PAD> pads;

    aInfo = { { "type", type }, { "frequency_mhz", f } };

    if( type == "patch" )
    {
        double er = numArg( a, "epsilon_r", 4.3 );
        double h = numArg( a, "substrate_mm", 1.6 );
        double fw = numArg( a, "feed_width_mm", 1.9 * h );
        double fl = numArg( a, "feed_length_mm", 2.0 );
        double width = C_MM_MHZ / ( 2 * f ) * std::sqrt( 2 / ( er + 1 ) );
        double eEff = ( er + 1 ) / 2 + ( er - 1 ) / 2 / std::sqrt( 1 + 12 * h / width );
        double dL = 0.412 * h * ( eEff + 0.3 ) * ( width / h + 0.264 ) / ( ( eEff - 0.258 ) * ( width / h + 0.8 ) );
        double len = C_MM_MHZ / ( 2 * f * std::sqrt( eEff ) ) - 2 * dL;
        double rEdge = 90 * er * er / ( er - 1 ) * ( len / width ) * ( len / width );
        double inset = rEdge > 50 ? len / M_PI * std::acos( std::sqrt( 50 / rEdge ) ) : 0;
        double nw = fw * 2; // notch: the feed plus a feed width of gap on each side

        ANT_PAD p{ wxS( "1" ), { 0, 0 } };

        p.wires.push_back( { { 0, 0 }, { 0, -fl - inset } } );
        p.fill = { { -width / 2, -fl }, { -nw / 2, -fl }, { -nw / 2, -fl - inset }, { nw / 2, -fl - inset },
                   { nw / 2, -fl }, { width / 2, -fl }, { width / 2, -fl - len }, { -width / 2, -fl - len } };
        pads.push_back( p );

        aInfo["patch_mm"] = { { "width", width }, { "length", len }, { "inset", inset } };
        aInfo["feed_width_mm"] = fw;
        aInfo["needs"] = "ground plane under the whole patch on the next copper layer";
        return pads;
    }

    if( type == "dipole" )
    {
        double g = numArg( a, "feed_gap_mm", 1.0 );
        double arm = quarter * 0.95 - g / 2;

        ANT_PAD p1{ wxS( "1" ), { -g / 2, 0 } }, p2{ wxS( "2" ), { g / 2, 0 } };

        p1.wires.push_back( { { -g / 2, 0 }, { -g / 2 - arm, 0 } } );
        p2.wires.push_back( { { g / 2, 0 }, { g / 2 + arm, 0 } } );
        p2.ground = true;
        pads = { p1, p2 };

        aInfo["arm_mm"] = arm;
        aInfo["needs"] = "balanced feed: a balun, or accept some pattern skew; no ground plane near the arms";
        return pads;
    }

    bool   ifa = type == "ifa" || type == "meander_ifa";
    bool   meandered = type == "meander_ifa" || type == "meander_monopole";
    double height = numArg( a, "height_mm", std::clamp( quarter / 6, 3.0, 10.0 ) );
    double amp = numArg( a, "amplitude_mm", 0.6 * height );
    double pitch = numArg( a, "pitch_mm", std::max( 3 * w, 1.5 ) );
    double feedAt = numArg( a, "feed_offset_mm", std::max( 2 * w + 0.5, height / 2 ) );

    if( type != "monopole" && !ifa && !meandered )
        throw TOOL_ERROR( "add_printed_antenna: type must be ifa, meander_ifa, monopole, meander_monopole, "
                          "dipole or patch" );

    if( meandered && amp > height - 2 * w )
        throw TOOL_ERROR( "add_printed_antenna: amplitude_mm must leave two trace widths above the ground edge" );

    std::vector<VECTOR2D> path = { { 0, 0 } };

    if( type == "monopole" )
    {
        path.push_back( { 0, -quarter } );
    }
    else
    {
        double wire = meandered ? quarter * MEANDER_EXTRA : quarter;
        double lead = ifa ? feedAt + pitch : 0;

        path.push_back( { 0, -height } );

        if( lead > 0 )
            path.push_back( { lead, -height } );

        double left = wire - pathLength( path );

        if( left <= w )
            throw TOOL_ERROR( "add_printed_antenna: height_mm and feed_offset_mm use up the whole quarter wave; "
                              "make them smaller" );

        if( meandered )
            meander( path, left, amp, pitch );
        else
            path.push_back( path.back() + VECTOR2D( left, 0 ) );
    }

    ANT_PAD feed{ wxS( "1" ), { ifa ? feedAt : 0, 0 } };

    feed.wires.push_back( path );

    if( ifa )
    {
        feed.wires.push_back( { { feedAt, 0 }, { feedAt, -height } } );

        ANT_PAD gnd{ wxS( "2" ), { 0, 0 } };

        gnd.ground = true;
        gnd.via = true;
        pads.push_back( gnd );
        aInfo["feed_offset_mm"] = feedAt;
    }

    pads.insert( pads.begin(), feed );

    BOX2D box;

    for( const VECTOR2D& p : path )
        box.Merge( p );

    if( a.contains( "max_length_mm" ) && box.GetWidth() > positive( a, "max_length_mm" ) )
        throw TOOL_ERROR( "add_printed_antenna: needs " + std::to_string( box.GetWidth() ) + " mm along the edge; "
                          "raise height_mm or amplitude_mm, or use a meander type" );

    aInfo["wire_length_mm"] = pathLength( path );
    aInfo["extent_mm"] = { { "along_edge", box.GetWidth() }, { "from_ground", box.GetHeight() } };

    if( type != "monopole" )
        aInfo["height_mm"] = height;

    if( meandered )
        aInfo["meander_mm"] = { { "amplitude", amp }, { "pitch", pitch } };

    aInfo["needs"] = "ground plane on all layers ending at the feed edge (y=0 line); none under the radiator";
    return pads;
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

} // namespace


void RegisterFeatureTools( TOOL_REGISTRY& aTools, PCB_EDIT_SESSION& aS )
{
    const std::string point = POINT_SCHEMA;

    add( aTools, "add_mounting_hole",
         "Add a mounting hole at x_mm, y_mm as a one-pad footprint named MountingHole (reference H<n>). Without "
         "pad_diameter_mm the hole is unplated (NPTH) with a pad the size of the drill; with it, a plated round "
         "pad of that diameter (larger than drill_mm), not connected to any net. drill_mm is required. Keep copper "
         "clear of the hole yourself; run run_drc after. Returns the hole (id, ref, position, drill).",
         R"({"type":"object","properties":{"x_mm":{"type":"number"},"y_mm":{"type":"number"},
            "drill_mm":{"type":"number"},"pad_diameter_mm":{"type":"number"}},
            "required":["x_mm","y_mm","drill_mm"]})",
         true,
         [&aS]( const json& a )
         {
             BOARD&   b = *aS.board;
             double   drill = positive( a, "drill_mm" );
             double   padDia = padDiameterArg( a, drill );
             VECTOR2I at = parsePoint( a );

             // Next free H<n>
             int n = 1;

             while( b.FindFootprintByReference( wxString::Format( wxS( "H%d" ), n ) ) )
                 ++n;

             auto fp = std::make_unique<FOOTPRINT>( &b );

             fp->SetFPID( LIB_ID( wxEmptyString, wxString::FromUTF8( HOLE_NAME ) ) );
             fp->SetReference( wxString::Format( wxS( "H%d" ), n ) );
             fp->SetValue( wxString::FromUTF8( HOLE_NAME ) );
             fp->Reference().SetLayer( F_Fab );
             fp->Reference().SetVisible( false );
             fp->Value().SetLayer( F_Fab );
             fp->Value().SetVisible( false );
             fp->SetPosition( at );

             PAD* pad = new PAD( fp.get() );

             pad->SetNumber( wxS( "" ) );
             shapeHolePad( *pad, drill, padDia );
             fp->Add( pad );

             FOOTPRINT* raw = fp.get();

             if( aS.proposal )
                 aS.proposal->Record( raw, CHT_ADD, wxString::FromUTF8( "mounting hole " + raw->GetReference().ToStdString() ) );

             aS.commit().Add( fp.release() );
             aS.push();
             return holeJson( *raw );
         } );

    add( aTools, "edit_mounting_hole",
         "Change a mounting hole by id (from add_mounting_hole or get_footprint): x_mm and y_mm together, drill_mm, "
         "pad_diameter_mm (0 makes it unplated, above the drill makes it plated). Any footprint whose name starts "
         "with MountingHole and that has one pad can be edited. Returns the hole.",
         R"({"type":"object","properties":{"id":{"type":"string"},"x_mm":{"type":"number"},"y_mm":{"type":"number"},
            "drill_mm":{"type":"number"},"pad_diameter_mm":{"type":"number"}},"required":["id"]})",
         true,
         [&aS]( const json& a )
         {
             FOOTPRINT& fp = resolveHole( *aS.board, a.at( "id" ).get<std::string>() );
             PAD&       pad = *fp.Pads().front();

             if( a.contains( "x_mm" ) != a.contains( "y_mm" ) )
                 throw TOOL_ERROR( "edit_mounting_hole: give x_mm and y_mm together" );

             if( !a.contains( "x_mm" ) && !a.contains( "drill_mm" ) && !a.contains( "pad_diameter_mm" ) )
                 throw TOOL_ERROR( "edit_mounting_hole: nothing to change" );

             bool   plated = pad.GetAttribute() == PAD_ATTRIB::PTH;
             double drill = a.contains( "drill_mm" ) ? positive( a, "drill_mm" ) : mmOf( pad.GetDrillSize().x );
             double padDia = a.contains( "pad_diameter_mm" ) ? padDiameterArg( a, drill )
                                                             : ( plated ? mmOf( pad.GetSize( F_Cu ).x ) : 0 );

             if( padDia != 0 && padDia <= drill )
                 throw TOOL_ERROR( "edit_mounting_hole: pad_diameter_mm must stay larger than drill_mm" );

             if( aS.proposal )
                 aS.proposal->Record( &fp, CHT_MODIFY, wxString::FromUTF8( "mounting hole " + fp.GetReference().ToStdString() ) );

             aS.commit().Modify( &fp );

             if( a.contains( "drill_mm" ) || a.contains( "pad_diameter_mm" ) )
                 shapeHolePad( pad, drill, padDia );

             if( a.contains( "x_mm" ) )
                 fp.SetPosition( parsePoint( a ) );

             aS.push();
             return holeJson( fp );
         } );

    add( aTools, "delete_mounting_hole",
         "Delete a mounting hole by id (a footprint named MountingHole* with one pad).",
         R"({"type":"object","properties":{"id":{"type":"string"}},"required":["id"]})", true,
         [&aS]( const json& a )
         {
             std::string id = a.at( "id" ).get<std::string>();
             FOOTPRINT&  fp = resolveHole( *aS.board, id );

             if( aS.proposal )
                 aS.proposal->Record( &fp, CHT_REMOVE, wxString::FromUTF8( "mounting hole " + fp.GetReference().ToStdString() ) );

             aS.commit().Remove( &fp );
             aS.push();
             return json{ { "deleted", id } };
         } );

    add( aTools, "add_cutout",
         "Cut an opening out of the board on Edge.Cuts, drawn with the existing outline's line width. Give "
         "either \"polygon\" (at least 3 points {x_mm,y_mm} forming a simple closed polygon) or a slot: "
         "\"slot\" = {from:{x_mm,y_mm}, to:{x_mm,y_mm}, width_mm}, a stadium whose ends are semicircles of "
         "diameter width_mm centred on the two points. Place it inside the board outline and clear of copper; "
         "this does not check that. Returns the ids of the shapes created (a slot is two lines and two arcs).",
         R"({"type":"object","properties":{"polygon":{"type":"array","items":)" + point
                 + R"(},"slot":{"type":"object","properties":{"from":)" + point + R"(,"to":)" + point
                 + R"(,"width_mm":{"type":"number"}},"required":["from","to","width_mm"]}}})",
         true,
         [&aS]( const json& a )
         {
             BOARD& b = *aS.board;

             if( a.contains( "polygon" ) == a.contains( "slot" ) )
                 throw TOOL_ERROR( "add_cutout: give exactly one of polygon or slot" );

             int                                     width = edgeWidth( b );
             std::vector<std::unique_ptr<PCB_SHAPE>> shapes;

             if( a.contains( "polygon" ) )
             {
                 auto poly = edgeShape( b, SHAPE_T::POLY, width );

                 poly->SetPolyPoints( parsePolygon( a["polygon"], "polygon" ) );
                 shapes.push_back( std::move( poly ) );
             }
             else
             {
                 const json& s = a["slot"];
                 VECTOR2D    p1 = parsePoint( s.at( "from" ) );
                 VECTOR2D    p2 = parsePoint( s.at( "to" ) );
                 double      r = positive( s, "width_mm" ) * pcbIUScale.IU_PER_MM / 2;
                 double      len = ( p2 - p1 ).EuclideanNorm();

                 if( len < 1 )
                     throw TOOL_ERROR( "add_cutout: slot ends coincide; use add_mounting_hole for a round hole" );

                 VECTOR2D d = ( p2 - p1 ) / len;
                 VECTOR2D n( -d.y, d.x );

                 auto line = [&]( const VECTOR2D& aA, const VECTOR2D& aB )
                 {
                     auto l = edgeShape( b, SHAPE_T::SEGMENT, width );

                     l->SetStart( VECTOR2I( KiROUND( aA.x ), KiROUND( aA.y ) ) );
                     l->SetEnd( VECTOR2I( KiROUND( aB.x ), KiROUND( aB.y ) ) );
                     shapes.push_back( std::move( l ) );
                 };

                 auto cap = [&]( const VECTOR2D& aStart, const VECTOR2D& aMid, const VECTOR2D& aEnd )
                 {
                     auto c = edgeShape( b, SHAPE_T::ARC, width );

                     c->SetArcGeometry( VECTOR2I( KiROUND( aStart.x ), KiROUND( aStart.y ) ),
                                        VECTOR2I( KiROUND( aMid.x ), KiROUND( aMid.y ) ),
                                        VECTOR2I( KiROUND( aEnd.x ), KiROUND( aEnd.y ) ) );
                     shapes.push_back( std::move( c ) );
                 };

                 line( p1 + n * r, p2 + n * r );
                 cap( p2 + n * r, p2 + d * r, p2 - n * r );
                 line( p2 - n * r, p1 - n * r );
                 cap( p1 - n * r, p1 - d * r, p1 + n * r );
             }

             json ids = json::array();

             for( auto& s : shapes )
             {
                 ids.push_back( idOf( *s ) );

                 if( aS.proposal )
                     aS.proposal->Record( s.get(), CHT_ADD, wxS( "cutout" ) );

                 aS.commit().Add( s.release() );
             }

             aS.push();
             return json{ { "ids", ids } };
         } );

    add( aTools, "via_stitch",
         "Fill an area with vias of one net on a square grid, e.g. GND stitching. Area is \"polygon\" (at "
         "least 3 points {x_mm,y_mm}) or \"rect\" {x_mm,y_mm,width_mm,height_mm} (top-left corner). pitch_mm is the "
         "grid spacing and must be at least the via size, leave room for the hole-to-hole rule. size_mm and "
         "drill_mm default to the net's via; from_layer/to_layer default F.Cu/B.Cu. A position is skipped when "
         "the via would violate the board's clearance, hole, annular or edge rules against existing copper, "
         "pads, holes or the outline. Other-net zone fills are not measured: \"unchecked\" counts vias near "
         "one; run run_drc after. Returns placed, skipped, unchecked and the ids of the vias placed.",
         R"({"type":"object","properties":{"net":{"type":"string"},"polygon":{"type":"array","items":)" + point
                 + R"(},"rect":{"type":"object","properties":{"x_mm":{"type":"number"},"y_mm":{"type":"number"},
            "width_mm":{"type":"number"},"height_mm":{"type":"number"}},"required":["x_mm","y_mm","width_mm","height_mm"]},
            "pitch_mm":{"type":"number"},"size_mm":{"type":"number"},"drill_mm":{"type":"number"},
            "from_layer":{"type":"string"},"to_layer":{"type":"string"}},"required":["net","pitch_mm"]})",
         true,
         [&aS]( const json& a )
         {
             BOARD&   b = *aS.board;
             wxString net = wxString::FromUTF8( a.at( "net" ).get<std::string>() );
             double   pitch = positive( a, "pitch_mm" );

             if( a.contains( "polygon" ) == a.contains( "rect" ) )
                 throw TOOL_ERROR( "via_stitch: give exactly one of polygon or rect" );

             SHAPE_POLY_SET area;

             if( a.contains( "polygon" ) )
             {
                 area.AddOutline( SHAPE_LINE_CHAIN( parsePolygon( a["polygon"], "polygon" ), true ) );
             }
             else
             {
                 const json& r = a["rect"];
                 VECTOR2I    o = parsePoint( r );
                 int         w = iu( positive( r, "width_mm" ) ), h = iu( positive( r, "height_mm" ) );

                 area.AddOutline( SHAPE_LINE_CHAIN( { o, o + VECTOR2I( w, 0 ), o + VECTOR2I( w, h ), o + VECTOR2I( 0, h ) }, true ) );
             }

             auto layer = [&]( const char* aKey, PCB_LAYER_ID aDefault )
             {
                 if( !a.contains( aKey ) )
                     return aDefault;

                 PCB_LAYER_ID l = b.GetLayerID( wxString::FromUTF8( a[aKey].get<std::string>() ) );

                 if( l == UNDEFINED_LAYER )
                     throw TOOL_ERROR( "unknown layer " + a[aKey].get<std::string>() );

                 return l;
             };

             PCB_LAYER_ID          from = layer( "from_layer", F_Cu ), to = layer( "to_layer", B_Cu );
             std::optional<double> size, drill;

             if( a.contains( "size_mm" ) )
                 size = a["size_mm"].get<double>();

             if( a.contains( "drill_mm" ) )
                 drill = a["drill_mm"].get<double>();

             // Validates net, layers and sizes before anything is staged
             BUILT probe = BuildVia( b, net, VECTOR2I(), from, to, size, drill );
             int   viaSize = static_cast<PCB_VIA*>( probe.items.front().get() )->GetWidth( PADSTACK::ALL_LAYERS );

             if( iu( pitch ) < viaSize )
                 throw TOOL_ERROR( "via_stitch: pitch_mm is smaller than the via size" );

             BOX2I  box = area.BBox();
             int    step = iu( pitch );
             size_t cols = box.GetWidth() / step + 1, rows = box.GetHeight() / step + 1;

             if( cols * rows > MAX_CANDIDATES )
                 throw TOOL_ERROR( "via_stitch: area and pitch give more than 5000 grid positions; use a larger pitch or a smaller area" );

             std::vector<VECTOR2I> points;

             for( size_t r = 0; r < rows; ++r )
             {
                 for( size_t c = 0; c < cols; ++c )
                 {
                     VECTOR2I at( box.GetX() + step / 2 + int( c ) * step, box.GetY() + step / 2 + int( r ) * step );

                     if( area.Contains( at ) )
                         points.push_back( at );
                 }
             }

             return stageVias( aS, net, points, from, to, size, drill, 0, wxS( "stitching via" ) );
         } );

    add( aTools, "via_fence",
         "Line both sides of an RF net's tracks with ground vias, as for a grounded coplanar waveguide or to "
         "shield a sensitive line. Vias go offset_mm from each track centreline (default: half the track width "
         "+ gap_mm + half the via size, gap_mm default 0.25, so the via lands in the pour just past the CPW "
         "gap), every pitch_mm along the track. Give pitch_mm, or frequency_mhz to use lambda/20 in FR4 "
         "(epsilon_r default 4.3) so the fence does not resonate in band (RF-011). via net default GND; "
         "size_mm/drill_mm default to that net's via. A position is skipped when it would break the clearance, "
         "hole or edge rules (after trying up to 0.75 mm further out, past pads on the line) or sits closer "
         "than half a pitch to a fence via already placed. Arcs are fenced along their chord. Returns placed, "
         "skipped, skipped_for (rule: positions), unchecked, pitch_mm, offset_mm and the via ids.",
         R"({"type":"object","properties":{"net":{"type":"string"},"via_net":{"type":"string"},
            "pitch_mm":{"type":"number"},"frequency_mhz":{"type":"number"},"epsilon_r":{"type":"number"},
            "offset_mm":{"type":"number"},"gap_mm":{"type":"number"},"size_mm":{"type":"number"},
            "drill_mm":{"type":"number"}},"required":["net"]})",
         true,
         [&aS]( const json& a )
         {
             BOARD&        b = *aS.board;
             NETINFO_ITEM& rf = findNet( b, a.at( "net" ).get<std::string>() );
             wxString      viaNet = wxString::FromUTF8( a.value( "via_net", std::string( "GND" ) ) );

             if( a.contains( "pitch_mm" ) == a.contains( "frequency_mhz" ) )
                 throw TOOL_ERROR( "via_fence: give exactly one of pitch_mm or frequency_mhz" );

             std::optional<double> size, drill;

             if( a.contains( "size_mm" ) )
                 size = a["size_mm"].get<double>();

             if( a.contains( "drill_mm" ) )
                 drill = a["drill_mm"].get<double>();

             BUILT  probe = BuildVia( b, viaNet, VECTOR2I(), F_Cu, B_Cu, size, drill );
             int    viaSize = static_cast<PCB_VIA*>( probe.items.front().get() )->GetWidth( PADSTACK::ALL_LAYERS );
             double pitch = 0;

             if( a.contains( "pitch_mm" ) )
             {
                 pitch = positive( a, "pitch_mm" );
             }
             else
             {
                 double er = a.contains( "epsilon_r" ) ? positive( a, "epsilon_r" ) : 4.3;
                 double lambdaMm = 299792.458 / positive( a, "frequency_mhz" ) / std::sqrt( ( er + 1 ) / 2 );

                 pitch = lambdaMm / 20;
             }

             if( iu( pitch ) < viaSize )
                 throw TOOL_ERROR( "via_fence: pitch is smaller than the via size" );

             double gap = a.contains( "gap_mm" ) ? positive( a, "gap_mm" ) : 0.25;
             int    step = iu( pitch );
             double offsetMm = 0;

             std::vector<VECTOR2I> points, steps; // steps: 0.25 mm further from the track

             for( PCB_TRACK* t : b.Tracks() )
             {
                 if( t->Type() == PCB_VIA_T || t->GetNetCode() != rf.GetNetCode() )
                     continue;

                 VECTOR2I d = t->GetEnd() - t->GetStart();
                 double   len = d.EuclideanNorm();

                 if( len <= 0 )
                     continue;

                 int offset = a.contains( "offset_mm" ) ? iu( positive( a, "offset_mm" ) )
                                                        : t->GetWidth() / 2 + iu( gap ) + viaSize / 2;
                 VECTOR2D n( -d.y / len, d.x / len );
                 int      count = std::max( 1, KiROUND( len / step ) );

                 offsetMm = mmOf( offset );

                 for( int i = 0; i <= count; ++i )
                 {
                     VECTOR2D c = VECTOR2D( t->GetStart() ) + VECTOR2D( d ) * ( double( i ) / count );

                     for( int side : { -1, 1 } )
                     {
                         points.emplace_back( KiROUND( c.x + side * n.x * offset ), KiROUND( c.y + side * n.y * offset ) );
                         steps.emplace_back( KiROUND( side * n.x * iu( 0.25 ) ), KiROUND( side * n.y * iu( 0.25 ) ) );
                     }
                 }
             }

             if( points.empty() )
                 throw TOOL_ERROR( "via_fence: net " + a["net"].get<std::string>() + " has no tracks" );

             if( points.size() > MAX_CANDIDATES )
                 throw TOOL_ERROR( "via_fence: more than 5000 positions; use a larger pitch" );

             json r = stageVias( aS, viaNet, points, F_Cu, B_Cu, size, drill, step / 2, wxS( "fence via" ), steps );

             r["pitch_mm"] = pitch;
             r["offset_mm"] = offsetMm;
             return r;
         } );

    add( aTools, "net_length",
         "Routed copper length of a net, or between two pads. Give \"net\" for the whole net: length_mm summed "
         "over every track and arc (vias add no length), tracks, vias, and has_unrouted (true while the net still "
         "has ratsnest lines). Give \"pad_a\" and \"pad_b\" (REF.PIN, same net) for the shortest copper path "
         "between them: length_mm, vias on the path, and connected=false (no length) when the copper does not "
         "join them. Zone fills are not counted.",
         R"({"type":"object","properties":{"net":{"type":"string"},"pad_a":{"type":"string"},"pad_b":{"type":"string"}}})",
         false,
         [&aS]( const json& a )
         {
             BOARD& b = *aS.board;

             if( a.contains( "net" ) )
             {
                 if( a.contains( "pad_a" ) || a.contains( "pad_b" ) )
                     throw TOOL_ERROR( "net_length: give net, or pad_a and pad_b, not both" );

                 NETINFO_ITEM& net = findNet( b, a["net"].get<std::string>() );
                 json          r = statsJson( netStats( b, net ) );

                 r["net"] = a["net"];
                 return r;
             }

             if( !a.contains( "pad_a" ) || !a.contains( "pad_b" ) )
                 throw TOOL_ERROR( "net_length: give net, or both pad_a and pad_b" );

             PAD& pa = findPad( b, a["pad_a"].get<std::string>() );
             PAD& pb = findPad( b, a["pad_b"].get<std::string>() );

             if( &pa == &pb )
                 throw TOOL_ERROR( "net_length: pad_a and pad_b are the same pad" );

             if( pa.GetNetCode() != pb.GetNetCode() || pa.GetNetCode() <= 0 )
                 throw TOOL_ERROR( "net_length: the two pads are not on the same net" );

             auto path = padPathLength( b, pa, pb );
             json r = { { "pad_a", a["pad_a"] }, { "pad_b", a["pad_b"] }, { "connected", path.has_value() } };

             if( path )
             {
                 r["length_mm"] = mmOf( path->first );
                 r["vias"] = path->second;
             }

             return r;
         } );

    add( aTools, "diff_pair_skew",
         "Length skew of a differential pair: routed length of net_a and net_b (see net_length), skew_mm = "
         "length_a - length_b, and skew_ps = skew_mm * ps_per_mm (default 6.7 ps/mm, typical outer-layer FR4; "
         "pass your stackup's value to override). Reports has_unrouted per net: lengths of unfinished nets are "
         "partial. This only measures; it does not tune or meander.",
         R"({"type":"object","properties":{"net_a":{"type":"string"},"net_b":{"type":"string"},
            "ps_per_mm":{"type":"number"}},"required":["net_a","net_b"]})",
         false,
         [&aS]( const json& a )
         {
             BOARD&        b = *aS.board;
             NETINFO_ITEM& na = findNet( b, a.at( "net_a" ).get<std::string>() );
             NETINFO_ITEM& nb = findNet( b, a.at( "net_b" ).get<std::string>() );
             double        ps = a.contains( "ps_per_mm" ) ? positive( a, "ps_per_mm" ) : DEFAULT_PS_PER_MM;
             NET_STATS     sa = netStats( b, na ), sb = netStats( b, nb );
             double        skew = mmOf( sa.length ) - mmOf( sb.length );

             return json{ { "net_a", statsJson( sa ) },
                          { "net_b", statsJson( sb ) },
                          { "skew_mm", skew },
                          { "ps_per_mm", ps },
                          { "skew_ps", skew * ps } };
         } );

    add( aTools, "add_printed_antenna",
         "Generate a printed PCB antenna as a board-only footprint AE<n> (no symbol, out of BOM and "
         "position files). type: ifa (inverted-F, compact for 1.5 GHz and up), meander_ifa (inverted-F "
         "folded to fit sub-GHz bands), monopole, meander_monopole, dipole, or patch (microstrip patch "
         "with inset feed; large below 2 GHz). Sizes come from frequency_mhz: wire types use a quarter "
         "wave times velocity_factor (default 0.8 for a trace on FR4; meanders get 20 percent more wire), "
         "patch uses epsilon_r (4.3) and substrate_mm (1.6). The antenna frame: pad 1 (feed) at x_mm,y_mm "
         "on the ground-plane edge, radiator extending away from the ground; rotation_deg turns it "
         "counter-clockwise from 'radiator toward -y, running toward +x', mirror runs it toward -x. "
         "Place it at a board edge/corner with the radiator overhanging no ground (RF-002). Pads: 1 feed "
         "(feed_net), 2 ground via for ifa types and the second arm for a dipole (ground_net, default "
         "GND). Wire types get an all-layer keep-out (no pours, vias or tracks; dipole allows tracks) "
         "keepout_mm (default 2) around the radiator, plus a strip keepout_mm deep on the ground side where "
         "tracks may not run (pour and via fence may; the feed has a gap). Optional shape inputs: trace_width_mm (0.5), "
         "height_mm (from ground edge), feed_offset_mm, amplitude_mm and pitch_mm (meanders), "
         "max_length_mm (fail if longer along the edge), feed_gap_mm (dipole), feed_width_mm and "
         "feed_length_mm (patch; feed width should be a 50 ohm line, see calc_impedance). Returns the "
         "reference, pads and the dimensions used. The result is an estimate (±15 percent on frequency): "
         "put a pi match (0402 C-L-C) at the feed and tune on a VNA.",
         R"({"type":"object","properties":{"type":{"type":"string","enum":["ifa","meander_ifa","monopole",
            "meander_monopole","dipole","patch"]},"frequency_mhz":{"type":"number"},"x_mm":{"type":"number"},
            "y_mm":{"type":"number"},"rotation_deg":{"type":"number"},"mirror":{"type":"boolean"},
            "feed_net":{"type":"string"},"ground_net":{"type":"string"},"trace_width_mm":{"type":"number"},
            "velocity_factor":{"type":"number"},"height_mm":{"type":"number"},"feed_offset_mm":{"type":"number"},
            "amplitude_mm":{"type":"number"},"pitch_mm":{"type":"number"},"max_length_mm":{"type":"number"},
            "feed_gap_mm":{"type":"number"},"epsilon_r":{"type":"number"},"substrate_mm":{"type":"number"},
            "feed_width_mm":{"type":"number"},"feed_length_mm":{"type":"number"},"keepout_mm":{"type":"number"}},
            "required":["type","frequency_mhz","x_mm","y_mm"]})",
         true,
         [&aS]( const json& a )
         {
             BOARD&               b = *aS.board;
             json                 info;
             std::vector<ANT_PAD> pads = buildAntenna( a, info );
             bool                 mirror = a.value( "mirror", false );
             std::string          type = info["type"];
             double               w = numArg( a, "trace_width_mm", 0.5 );
             NETINFO_ITEM*        feedNet = a.contains( "feed_net" ) ? &findNet( b, a["feed_net"].get<std::string>() ) : nullptr;
             NETINFO_ITEM*        gndNet = &findNet( b, a.value( "ground_net", std::string( "GND" ) ) );

             auto local = [&]( const VECTOR2D& aMm )
             {
                 return VECTOR2I( iu( mirror ? -aMm.x : aMm.x ), iu( aMm.y ) );
             };

             int n = 1;

             while( b.FindFootprintByReference( wxString::Format( wxS( "AE%d" ), n ) ) )
                 ++n;

             auto fp = std::make_unique<FOOTPRINT>( &b );

             fp->SetFPID( LIB_ID( wxEmptyString, wxString::FromUTF8( "Antenna_" + type ) ) );
             fp->SetReference( wxString::Format( wxS( "AE%d" ), n ) );
             fp->SetValue( wxString::Format( wxS( "%s %g MHz" ), type, info["frequency_mhz"].get<double>() ) );
             fp->Reference().SetLayer( F_Fab );
             fp->Value().SetLayer( F_Fab );
             fp->Value().SetVisible( false );
             fp->SetBoardOnly();
             fp->SetExcludedFromBOM();
             fp->SetExcludedFromPosFiles();

             BOX2I radiator;
             json  padsOut = json::array();

             for( const ANT_PAD& p : pads )
             {
                 PAD*     pad = new PAD( fp.get() );
                 VECTOR2I at = local( p.at );

                 pad->SetNumber( p.number );
                 pad->SetPosition( at );

                 if( p.via )
                 {
                     shapeHolePad( *pad, 0.3, 0.6 );
                 }
                 else
                 {
                     pad->SetAttribute( PAD_ATTRIB::SMD );
                     pad->SetLayerSet( LSET( { F_Cu } ) );
                     pad->SetShape( PADSTACK::ALL_LAYERS, PAD_SHAPE::CUSTOM );
                     pad->SetAnchorPadShape( PADSTACK::ALL_LAYERS, PAD_SHAPE::CIRCLE );
                     pad->SetSize( PADSTACK::ALL_LAYERS, VECTOR2I( iu( w ), iu( w ) ) );
                 }

                 for( const std::vector<VECTOR2D>& wire : p.wires )
                 {
                     for( size_t i = 1; i < wire.size(); ++i )
                     {
                         PCB_SHAPE* s = new PCB_SHAPE( nullptr, SHAPE_T::SEGMENT );

                         s->SetStart( local( wire[i - 1] ) - at );
                         s->SetEnd( local( wire[i] ) - at );
                         s->SetWidth( iu( type == "patch" ? numArg( a, "feed_width_mm", 0 ) : w ) );
                         pad->AddPrimitive( PADSTACK::ALL_LAYERS, s );
                         radiator.Merge( local( wire[i - 1] ) );
                         radiator.Merge( local( wire[i] ) );
                     }
                 }

                 if( !p.fill.empty() )
                 {
                     std::vector<VECTOR2I> poly;

                     for( const VECTOR2D& q : p.fill )
                         poly.push_back( local( q ) - at );

                     pad->AddPrimitivePoly( PADSTACK::ALL_LAYERS, poly, 0, true );
                 }

                 if( NETINFO_ITEM* net = p.ground ? gndNet : feedNet )
                     pad->SetNet( net );

                 fp->Add( pad );
             }

             if( pads.size() == 2 && pads[1].via )
                 fp->AddNetTiePadGroup( wxS( "1,2" ) );

             if( type != "patch" )
             {
                 int   k = iu( numArg( a, "keepout_mm", 2.0 ) );
                 int   bottom = type == "dipole" ? radiator.GetBottom() + k : -iu( w );
                 ZONE* z = new ZONE( fp.get() );

                 z->SetIsRuleArea( true );
                 z->SetLayerSet( LSET::AllCuMask() );
                 z->SetDoNotAllowZoneFills( true );
                 z->SetDoNotAllowVias( true );
                 z->SetDoNotAllowTracks( type != "dipole" );
                 z->SetDoNotAllowPads( false );
                 z->SetDoNotAllowFootprints( false );
                 z->Outline()->NewOutline();
                 z->Outline()->Append( radiator.GetLeft() - k, radiator.GetTop() - k );
                 z->Outline()->Append( radiator.GetRight() + k, radiator.GetTop() - k );
                 z->Outline()->Append( radiator.GetRight() + k, bottom );
                 z->Outline()->Append( radiator.GetLeft() - k, bottom );
                 fp->Add( z );

                 // Tracks along the ground edge couple into the radiator: keep them keepout_mm off it on the
                 // ground side too, leaving the pour and the via fence, and a gap for the feed
                 if( type != "dipole" )
                 {
                     int feedX = 0;

                     for( const ANT_PAD& p : pads )
                     {
                         if( !p.ground )
                             feedX = local( p.at ).x;
                     }

                     auto strip = [&]( int aLeft, int aRight )
                     {
                         if( aRight <= aLeft )
                             return;

                         ZONE* s = new ZONE( fp.get() );
                         s->SetIsRuleArea( true );
                         s->SetLayerSet( LSET::AllCuMask() );
                         s->SetDoNotAllowTracks( true );
                         s->SetDoNotAllowVias( false );
                         s->SetDoNotAllowZoneFills( false );
                         s->SetDoNotAllowPads( false );
                         s->SetDoNotAllowFootprints( false );
                         s->Outline()->NewOutline();
                         s->Outline()->Append( aLeft, bottom );
                         s->Outline()->Append( aRight, bottom );
                         s->Outline()->Append( aRight, k );
                         s->Outline()->Append( aLeft, k );
                         fp->Add( s );
                     };

                     strip( radiator.GetLeft() - k, feedX - k );
                     strip( feedX + k, radiator.GetRight() + k );
                 }
             }

             fp->SetPosition( parsePoint( a ) );
             fp->SetOrientationDegrees( a.value( "rotation_deg", 0.0 ) );

             FOOTPRINT* raw = fp.get();

             for( PAD* pad : raw->Pads() )
             {
                 padsOut.push_back( { { "pad", ( raw->GetReference() + wxS( "." ) + pad->GetNumber() ).ToStdString() },
                                      { "x_mm", mmOf( pad->GetPosition().x ) },
                                      { "y_mm", mmOf( pad->GetPosition().y ) },
                                      { "net", pad->GetNetname().ToStdString() } } );
             }

             if( aS.proposal )
                 aS.proposal->Record( raw, CHT_ADD, wxS( "printed antenna " ) + raw->GetReference() );

             aS.commit().Add( fp.release() );
             aS.push();

             info["ref"] = raw->GetReference().ToStdString();
             info["pads"] = padsOut;
             info["next"] = "route the feed as a 50 ohm line (calc_impedance cpwg) with a pi match at pad 1, "
                            "via_fence it, then run_drc";
             return info;
         } );
}
