/*
 * This program source code file is part of Trace, a fork of KiCad.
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

#include <trace/pcb/feature_tools.h>

#include <board.h>
#include <board_commit.h>
#include <connectivity/connectivity_data.h>
#include <footprint.h>
#include <geometry/shape_line_chain.h>
#include <geometry/shape_poly_set.h>
#include <pad.h>
#include <pcb_shape.h>
#include <pcb_track.h>
#include <ratsnest/ratsnest_data.h>

#include <trace/agent/tool_registry.h>
#include <trace/core/proposal.h>
#include <trace/pcb/clearance_check.h>
#include <trace/pcb/track_builder.h>

#include <algorithm>
#include <cmath>
#include <map>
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


void add( TOOL_REGISTRY& aTools, const std::string& aName, const std::string& aDescription, const std::string& aSchema,
          bool aEdits, std::function<json( const json& )> aRun )
{
    TRACE_TOOL tool;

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

             std::vector<std::unique_ptr<BOARD_CONNECTED_ITEM>> placed;
             int                                                skipped = 0, unchecked = 0;

             for( size_t r = 0; r < rows; ++r )
             {
                 for( size_t c = 0; c < cols; ++c )
                 {
                     VECTOR2I at( box.GetX() + step / 2 + int( c ) * step, box.GetY() + step / 2 + int( r ) * step );

                     if( !area.Contains( at ) )
                         continue;

                     BUILT                  built = BuildVia( b, net, at, from, to, size, drill );
                     std::vector<UNCHECKED> unc;

                     if( !CheckItems( b, { built.items.front().get() }, unc ).empty() )
                     {
                         ++skipped;
                         continue;
                     }

                     unchecked += unc.empty() ? 0 : 1;
                     placed.push_back( std::move( built.items.front() ) );
                 }
             }

             json ids = json::array();

             for( auto& v : placed )
             {
                 ids.push_back( idOf( *v ) );

                 if( aS.proposal )
                     aS.proposal->Record( v.get(), CHT_ADD, wxS( "stitching via" ) );

                 aS.commit().Add( v.release() );
             }

             if( !ids.empty() )
                 aS.push();

             return json{ { "placed", ids.size() }, { "skipped", skipped }, { "unchecked", unchecked }, { "ids", ids } };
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
}
