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

#include <pcbuddy/pcb/zone_tools.h>

#include <board.h>
#include <board_commit.h>
#include <connectivity/connectivity_algo.h>
#include <connectivity/connectivity_data.h>
#include <connectivity/connectivity_items.h>
#include <footprint.h>
#include <pad.h>
#include <pcb_shape.h>
#include <pcb_track.h>
#include <zone.h>
#include <zone_filler.h>

#include <pcbuddy/agent/tool_progress.h>
#include <pcbuddy/agent/tool_registry.h>
#include <pcbuddy/core/proposal.h>
#include <pcbuddy/pcb/clearance_check.h>
#include <pcbuddy/pcb/track_builder.h>

#include <algorithm>

using json = nlohmann::json;


namespace
{

constexpr size_t LIST_CAP = 200;
constexpr size_t MAX_POINTS = 10000;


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


const char* connectionName( ZONE_CONNECTION aConnection )
{
    switch( aConnection )
    {
    case ZONE_CONNECTION::NONE:       return "none";
    case ZONE_CONNECTION::THERMAL:    return "thermal";
    case ZONE_CONNECTION::FULL:       return "full";
    case ZONE_CONNECTION::THT_THERMAL: return "tht_thermal";
    default:                          return "inherited";
    }
}


ZONE_CONNECTION parseConnection( const std::string& aName )
{
    if( aName == "full" )
        return ZONE_CONNECTION::FULL;

    if( aName == "thermal" )
        return ZONE_CONNECTION::THERMAL;

    if( aName == "none" )
        return ZONE_CONNECTION::NONE;

    throw TOOL_ERROR( "pad_connection must be full, thermal or none" );
}


double positive( const json& aArgs, const char* aKey )
{
    double v = aArgs.at( aKey ).get<double>();

    if( v <= 0 )
        throw TOOL_ERROR( std::string( aKey ) + " must be above zero" );

    return v;
}


double nonNegative( const json& aArgs, const char* aKey )
{
    double v = aArgs.at( aKey ).get<double>();

    if( v < 0 )
        throw TOOL_ERROR( std::string( aKey ) + " must not be negative" );

    return v;
}


/// The copper layers named by "layer" (string) or "layers" (array); a rule area may also use non-copper layers.
LSET parseLayers( BOARD& aBoard, const json& aArgs, bool aCopperOnly )
{
    std::vector<std::string> names;

    if( aArgs.contains( "layers" ) )
        names = aArgs["layers"].get<std::vector<std::string>>();
    else if( aArgs.contains( "layer" ) )
        names.push_back( aArgs["layer"].get<std::string>() );

    if( names.empty() )
        throw TOOL_ERROR( "give layer or layers" );

    LSET set;

    for( const std::string& name : names )
    {
        PCB_LAYER_ID layer = aBoard.GetLayerID( wxString::FromUTF8( name ) );

        if( layer == UNDEFINED_LAYER )
            throw TOOL_ERROR( "unknown layer " + name );

        if( aCopperOnly && !IsCopperLayer( layer ) )
            throw TOOL_ERROR( "layer " + name + " is not a copper layer" );

        set.set( layer );
    }

    return set;
}


/// The polygon of "points" ([{x_mm,y_mm}]) or the board outline bounding box with "use_board_outline".
std::vector<VECTOR2I> parsePolygon( BOARD& aBoard, const json& aArgs )
{
    std::vector<VECTOR2I> pts;

    if( aArgs.value( "use_board_outline", false ) )
    {
        BOX2I box;

        for( BOARD_ITEM* item : aBoard.Drawings() )
        {
            if( item->Type() == PCB_SHAPE_T && item->GetLayer() == Edge_Cuts )
                box.Merge( item->GetBoundingBox() );
        }

        if( box.GetWidth() <= 0 || box.GetHeight() <= 0 )
            throw TOOL_ERROR( "the board has no outline (Edge.Cuts) to use" );

        pts = { box.GetPosition(), VECTOR2I( box.GetRight(), box.GetTop() ), VECTOR2I( box.GetRight(), box.GetBottom() ),
                VECTOR2I( box.GetLeft(), box.GetBottom() ) };
        return pts;
    }

    if( !aArgs.contains( "points" ) )
        throw TOOL_ERROR( "give points or use_board_outline" );

    const json& list = aArgs["points"];

    if( list.size() < 3 || list.size() > MAX_POINTS )
        throw TOOL_ERROR( "points needs 3 to 10000 vertices" );

    for( const json& p : list )
        pts.emplace_back( iu( p.at( "x_mm" ).get<double>() ), iu( p.at( "y_mm" ).get<double>() ) );

    // Twice the signed area: zero means the points are collinear
    long long area2 = 0;

    for( size_t i = 0; i < pts.size(); ++i )
    {
        const VECTOR2I& a = pts[i];
        const VECTOR2I& b = pts[( i + 1 ) % pts.size()];
        area2 += static_cast<long long>( a.x ) * b.y - static_cast<long long>( b.x ) * a.y;
    }

    if( area2 == 0 )
        throw TOOL_ERROR( "the polygon has no area" );

    return pts;
}


/// The net with the given name; "" is no net.
int parseNet( BOARD& aBoard, const std::string& aName )
{
    if( aName.empty() )
        return 0;

    NETINFO_ITEM* net = aBoard.FindNet( wxString::FromUTF8( aName ) );

    if( !net )
        throw TOOL_ERROR( "unknown net " + aName );

    return net->GetNetCode();
}


ZONE& resolveZone( BOARD& aBoard, const std::string& aId )
{
    for( ZONE* zone : aBoard.Zones() )
    {
        if( zone->m_Uuid.AsStdString() == aId )
            return *zone;
    }

    throw TOOL_ERROR( "no zone with id " + aId );
}


json zoneJson( const ZONE& aZone )
{
    BOX2I  box = aZone.Outline()->BBox();
    json   layers = json::array();

    for( PCB_LAYER_ID layer : aZone.GetLayerSet() )
        layers.push_back( utf8( aZone.GetBoard()->GetLayerName( layer ) ) );

    json j = { { "id", aZone.m_Uuid.AsStdString() },
               { "name", utf8( aZone.GetZoneName() ) },
               { "layers", layers },
               { "bbox", { { "x_mm", mmOf( box.GetX() ) },
                           { "y_mm", mmOf( box.GetY() ) },
                           { "width_mm", mmOf( box.GetWidth() ) },
                           { "height_mm", mmOf( box.GetHeight() ) } } } };

    if( aZone.GetIsRuleArea() )
    {
        j["kind"] = "rule_area";
        j["forbid"] = { { "copper_fill", aZone.GetDoNotAllowZoneFills() },
                        { "vias", aZone.GetDoNotAllowVias() },
                        { "tracks", aZone.GetDoNotAllowTracks() },
                        { "pads", aZone.GetDoNotAllowPads() },
                        { "footprints", aZone.GetDoNotAllowFootprints() } };
        return j;
    }

    j["kind"] = "copper";
    j["net"] = utf8( aZone.GetNetname() );
    j["priority"] = aZone.GetAssignedPriority();
    j["clearance_mm"] = mmOf( aZone.GetLocalClearance().value_or( 0 ) );
    j["min_width_mm"] = mmOf( aZone.GetMinThickness() );
    j["pad_connection"] = connectionName( aZone.GetPadConnection() );
    j["thermal_gap_mm"] = mmOf( aZone.GetThermalReliefGap() );
    j["thermal_spoke_mm"] = mmOf( aZone.GetThermalReliefSpokeWidth() );
    j["filled"] = aZone.IsFilled();
    return j;
}


/// A via inside both aPiece and the fill of aMain on another layer, clear of pads and of other nets.
std::unique_ptr<BOARD_CONNECTED_ITEM> stitchVia( BOARD& aBoard, const wxString& aNet, const CN_ZONE_LAYER& aPiece,
                                                 CN_CLUSTER& aMain )
{
    BOX2I box = aPiece.GetOutline().BBox();
    int   step = iu( 0.3 );
    int   tries = 200; // each is a clearance check

    for( int x = box.GetLeft() + step; x < box.GetRight() && tries > 0; x += step )
    {
        for( int y = box.GetTop() + step; y < box.GetBottom() && tries > 0; y += step )
        {
            VECTOR2I at( x, y );

            bool reaches = aPiece.ContainsPoint( at )
                           && std::any_of( aMain.begin(), aMain.end(),
                                           [&]( CN_ITEM* aItem )
                                           {
                                               auto* fill = dynamic_cast<CN_ZONE_LAYER*>( aItem );
                                               return fill && fill->GetLayer() != aPiece.GetLayer()
                                                      && fill->ContainsPoint( at );
                                           } );

            if( !reaches )
                continue;

            BUILT built = BuildVia( aBoard, aNet, at, F_Cu, B_Cu, std::nullopt, std::nullopt );
            int   radius = static_cast<PCB_VIA*>( built.items.front().get() )->GetWidth( F_Cu ) / 2;
            auto  pads = aBoard.GetPads();

            if( std::any_of( pads.begin(), pads.end(), [&]( PAD* aPad ) { return aPad->HitTest( at, radius ); } ) )
                continue;

            std::vector<UNCHECKED> unchecked;
            --tries;

            if( CheckItems( aBoard, { built.items.front().get() }, unchecked ).empty() )
                return std::move( built.items.front() );
        }
    }

    return nullptr;
}


/**
 * Pieces of aNet's copper the pour leaves apart from the rest: each with its pads, and a via into
 * aVias where one joins it through another layer.
 */
json cutOffPieces( BOARD& aBoard, int aNet, std::vector<std::unique_ptr<BOARD_CONNECTED_ITEM>>& aVias )
{
    auto clusters = aBoard.GetConnectivity()->GetConnectivityAlgo()->SearchClusters(
            CN_CONNECTIVITY_ALGO::CSM_CONNECTIVITY_CHECK, false, aNet );

    auto padCount = []( const std::shared_ptr<CN_CLUSTER>& aCluster )
    {
        return std::count_if( aCluster->begin(), aCluster->end(),
                              []( CN_ITEM* aItem ) { return aItem->Parent()->Type() == PCB_PAD_T; } );
    };

    auto main = std::max_element( clusters.begin(), clusters.end(),
                                  [&]( const auto& a, const auto& b ) { return padCount( a ) < padCount( b ); } );
    json out = json::array();

    for( auto cluster = clusters.begin(); cluster != clusters.end(); ++cluster )
    {
        if( cluster == main )
            continue;

        json                        pads = json::array();
        std::vector<CN_ZONE_LAYER*> fills;

        for( CN_ITEM* item : **cluster )
        {
            if( auto* fill = dynamic_cast<CN_ZONE_LAYER*>( item ) )
            {
                fills.push_back( fill );
            }
            else if( item->Parent()->Type() == PCB_PAD_T )
            {
                PAD* pad = static_cast<PAD*>( item->Parent() );
                pads.push_back( utf8( pad->GetParentFootprint()->GetReference() + wxS( "." ) + pad->GetNumber() ) );
            }
        }

        if( pads.empty() && fills.empty() )
            continue;

        const wxString name = aBoard.FindNet( aNet )->GetNetname();
        json           piece = { { "net", utf8( name ) }, { "pads", pads } };

        for( CN_ZONE_LAYER* fill : fills )
        {
            VECTOR2I at = fill->GetOutline().CPoint( 0 );
            piece["layer"] = utf8( aBoard.GetLayerName( fill->GetLayer() ) );
            piece["at"] = { { "x_mm", mmOf( at.x ) }, { "y_mm", mmOf( at.y ) } };

            if( std::unique_ptr<BOARD_CONNECTED_ITEM> via = stitchVia( aBoard, name, *fill, **main ) )
            {
                VECTOR2I placed = via->GetPosition();
                piece["stitched_at"] = { { "x_mm", mmOf( placed.x ) }, { "y_mm", mmOf( placed.y ) } };
                aVias.push_back( std::move( via ) );
                break;
            }
        }

        out.push_back( piece );
    }

    return out;
}


/// Settings of a copper zone that add_zone and edit_zone share, checked before any change.
struct ZONE_EDIT
{
    explicit ZONE_EDIT( const json& aArgs )
    {
        if( aArgs.contains( "clearance_mm" ) )
            clearance = nonNegative( aArgs, "clearance_mm" );

        if( aArgs.contains( "min_width_mm" ) )
            minWidth = positive( aArgs, "min_width_mm" );

        if( aArgs.contains( "thermal_gap_mm" ) )
            gap = positive( aArgs, "thermal_gap_mm" );

        if( aArgs.contains( "thermal_spoke_mm" ) )
            spoke = positive( aArgs, "thermal_spoke_mm" );

        if( aArgs.contains( "pad_connection" ) )
            connection = parseConnection( aArgs["pad_connection"].get<std::string>() );

        if( aArgs.contains( "priority" ) )
        {
            int p = aArgs["priority"].get<int>();

            if( p < 0 )
                throw TOOL_ERROR( "priority must not be negative" );

            priority = p;
        }

        if( aArgs.contains( "name" ) )
            name = aArgs["name"].get<std::string>();
    }

    void apply( ZONE& aZone ) const
    {
        if( clearance )
            aZone.SetLocalClearance( iu( *clearance ) );

        if( minWidth )
            aZone.SetMinThickness( iu( *minWidth ) );

        if( gap )
            aZone.SetThermalReliefGap( iu( *gap ) );

        if( spoke )
            aZone.SetThermalReliefSpokeWidth( iu( *spoke ) );

        if( connection )
            aZone.SetPadConnection( *connection );

        if( priority )
            aZone.SetAssignedPriority( *priority );

        if( name )
            aZone.SetZoneName( wxString::FromUTF8( *name ) );
    }

    std::optional<double>          clearance, minWidth, gap, spoke;
    std::optional<ZONE_CONNECTION> connection;
    std::optional<int>             priority;
    std::optional<std::string>     name;
};


/// Fill in the polygon and make the zone's outline visible.
void setOutline( ZONE& aZone, std::vector<VECTOR2I>& aPoints )
{
    aZone.AddPolygon( aPoints );
    aZone.SetBorderDisplayStyle( ZONE_BORDER_DISPLAY_STYLE::DIAGONAL_EDGE, ZONE::GetDefaultHatchPitch(), true );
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

const char* POINTS_SCHEMA = R"("points":{"type":"array","items":{"type":"object","properties":{"x_mm":{"type":"number"},
    "y_mm":{"type":"number"}},"required":["x_mm","y_mm"]}},"use_board_outline":{"type":"boolean"})";

} // namespace


void RegisterZoneTools( TOOL_REGISTRY& aTools, PCB_EDIT_SESSION& aS )
{
    add( aTools, "list_zones",
         "Copper zones and rule areas (keepouts) on the board. Copper zones give id, name, net, layers, priority, "
         "clearance_mm, min_width_mm, pad_connection (full/thermal/none), thermal gap and spoke width, whether the "
         "fill is current (filled) and the outline bounding box. Rule areas give the forbid flags. At most 200 are "
         "returned; \"truncated\" says if more exist.",
         R"({"type":"object","properties":{}})", false,
         [&aS]( const json& )
         {
             json list = json::array();

             for( ZONE* zone : aS.board->Zones() )
             {
                 if( list.size() >= LIST_CAP )
                     return json{ { "zones", list }, { "truncated", true } };

                 list.push_back( zoneJson( *zone ) );
             }

             return json{ { "zones", list }, { "truncated", false } };
         } );

    add( aTools, "add_zone",
         std::string( "Add a copper zone on one or more copper layers (layer or layers) for a net, with the outline "
                      "given as points (x_mm, y_mm, at least 3, closed automatically) or use_board_outline=true for the "
                      "Edge.Cuts bounding rectangle. Optional: name, clearance_mm, min_width_mm, thermal_gap_mm, "
                      "thermal_spoke_mm, pad_connection (full, thermal or none), priority (higher wins). Unset values "
                      "take the KiCad zone defaults. The zone is not filled; call refill_zones. Returns the zone." ),
         std::string( R"({"type":"object","properties":{"net":{"type":"string"},"layer":{"type":"string"},
            "layers":{"type":"array","items":{"type":"string"}},)" ) + POINTS_SCHEMA +
                 R"(,"name":{"type":"string"},"clearance_mm":{"type":"number"},"min_width_mm":{"type":"number"},
            "thermal_gap_mm":{"type":"number"},"thermal_spoke_mm":{"type":"number"},
            "pad_connection":{"type":"string"},"priority":{"type":"integer"}},"required":["net"]})",
         true,
         [&aS]( const json& a )
         {
             BOARD&                b = *aS.board;
             int                   net = parseNet( b, a.at( "net" ).get<std::string>() );
             LSET                  layers = parseLayers( b, a, true );
             std::vector<VECTOR2I> pts = parsePolygon( b, a );
             ZONE_EDIT             edit( a );

             if( net == 0 )
                 throw TOOL_ERROR( "add_zone: net is empty; a copper zone needs a net (use add_rule_area for keepouts)" );

             auto zone = std::make_unique<ZONE>( &b );

             zone->SetLayerSet( layers );
             zone->SetNetCode( net );
             setOutline( *zone, pts );
             edit.apply( *zone );

             ZONE* raw = zone.get();

             if( aS.proposal )
                 aS.proposal->Record( raw, CHT_ADD, wxS( "zone" ) );

             aS.commit().Add( zone.release() );
             aS.push();
             return json{ { "zone", zoneJson( *raw ) } };
         } );

    add( aTools, "edit_zone",
         "Change a copper zone by id (from list_zones): net, layer or layers, name, clearance_mm, min_width_mm, "
         "thermal_gap_mm, thermal_spoke_mm, pad_connection (full, thermal or none), priority. The outline cannot be "
         "changed; delete and re-add. Existing fill is kept but stale: call refill_zones. Rejecting the change "
         "restores the settings and outline; filled polygons are regenerated by refill_zones.",
         R"({"type":"object","properties":{"id":{"type":"string"},"net":{"type":"string"},"layer":{"type":"string"},
            "layers":{"type":"array","items":{"type":"string"}},"name":{"type":"string"},
            "clearance_mm":{"type":"number"},"min_width_mm":{"type":"number"},"thermal_gap_mm":{"type":"number"},
            "thermal_spoke_mm":{"type":"number"},"pad_connection":{"type":"string"},"priority":{"type":"integer"}},
            "required":["id"]})",
         true,
         [&aS]( const json& a )
         {
             BOARD& b = *aS.board;
             ZONE&  zone = resolveZone( b, a.at( "id" ).get<std::string>() );

             if( zone.GetIsRuleArea() )
                 throw TOOL_ERROR( "edit_zone: this is a rule area; delete it and add a new one" );

             // Everything is checked before the first change, a throw leaves the board as it was
             ZONE_EDIT edit( a );
             int       net = a.contains( "net" ) ? parseNet( b, a["net"].get<std::string>() ) : zone.GetNetCode();
             LSET      layers = ( a.contains( "layer" ) || a.contains( "layers" ) ) ? parseLayers( b, a, true ) : zone.GetLayerSet();

             if( net == 0 )
                 throw TOOL_ERROR( "edit_zone: a copper zone needs a net" );

             static const char* keys[] = { "net",          "layer",          "layers",           "name",     "clearance_mm",
                                           "min_width_mm", "thermal_gap_mm", "thermal_spoke_mm", "pad_connection", "priority" };

             if( std::none_of( std::begin( keys ), std::end( keys ), [&]( const char* k ) { return a.contains( k ); } ) )
                 throw TOOL_ERROR( "edit_zone: nothing to change" );

             if( aS.proposal )
                 aS.proposal->Record( &zone, CHT_MODIFY, wxString::FromUTF8( "zone " + a["id"].get<std::string>() ) );

             aS.commit().Modify( &zone );

             if( a.contains( "net" ) )
                 zone.SetNetCode( net );

             if( layers != zone.GetLayerSet() )
                 zone.SetLayerSet( layers );

             edit.apply( zone );
             zone.SetNeedRefill( true );
             aS.push();
             return json{ { "zone", zoneJson( zone ) } };
         } );

    add( aTools, "delete_zone", "Delete a copper zone or rule area by id (from list_zones).",
         R"({"type":"object","properties":{"id":{"type":"string"}},"required":["id"]})", true,
         [&aS]( const json& a )
         {
             std::string id = a.at( "id" ).get<std::string>();
             ZONE&       zone = resolveZone( *aS.board, id );

             if( aS.proposal )
                 aS.proposal->Record( &zone, CHT_REMOVE, wxString::FromUTF8( "zone " + id ) );

             aS.commit().Remove( &zone );
             aS.push();
             return json{ { "deleted", id } };
         } );

    add( aTools, "refill_zones",
         "Refill copper zones in-process and rebuild connectivity, so run_drc afterwards sees the new fill. Fills "
         "all copper zones, or only the zone with id, or the zones of one net. Returns zones_filled, zones_skipped "
         "(degenerate outlines) and the zones. A piece of pour cut off from the rest of its net gets a stitching via "
         "where one fits and is listed in cut_off with its pads; one without stitched_at needs a track moved or a "
         "route to its pads, never a reshaped zone. Filling can take seconds on a large board. In a reviewed run the "
         "zone's outline and settings are restored on reject; the filled polygons are regenerated, not restored.",
         R"({"type":"object","properties":{"id":{"type":"string"},"net":{"type":"string"}}})", true,
         [&aS]( const json& a )
         {
             BOARD&             b = *aS.board;
             std::vector<ZONE*> todo;

             if( a.contains( "id" ) && a.contains( "net" ) )
                 throw TOOL_ERROR( "refill_zones: give id or net, not both" );

             if( a.contains( "id" ) )
             {
                 todo.push_back( &resolveZone( b, a["id"].get<std::string>() ) );
             }
             else
             {
                 int net = a.contains( "net" ) ? parseNet( b, a["net"].get<std::string>() ) : -1;

                 for( ZONE* zone : b.Zones() )
                 {
                     if( net < 0 || zone->GetNetCode() == net )
                         todo.push_back( zone );
                 }
             }

             std::vector<ZONE*> fillable;

             for( ZONE* zone : todo )
             {
                 if( !zone->GetIsRuleArea() && zone->GetNumCorners() > 2 )
                     fillable.push_back( zone );
             }

             if( aS.proposal )
             {
                 for( ZONE* zone : fillable )
                     aS.proposal->Record( zone, CHT_MODIFY, wxString::FromUTF8( "zone fill " + zone->m_Uuid.AsStdString() ) );
             }

             ZONE_FILLER filler( &b, &aS.commit() );
             filler.SetProgressReporter( TOOL_PROGRESS::Reporter() ); // keeps the editor painting

             if( !filler.Fill( fillable, false, nullptr ) )
                 throw TOOL_ERROR( "refill_zones: the fill was cancelled or failed" );

             aS.push();
             b.BuildConnectivity();

             json          list = json::array();
             std::set<int> nets;

             for( ZONE* zone : fillable )
             {
                 list.push_back( zoneJson( *zone ) );

                 if( zone->GetNetCode() > 0 )
                     nets.insert( zone->GetNetCode() );
             }

             json                                               cutOff = json::array();
             std::vector<std::unique_ptr<BOARD_CONNECTED_ITEM>> vias;

             for( int net : nets )
             {
                 for( json& piece : cutOffPieces( b, net, vias ) )
                     cutOff.push_back( std::move( piece ) );
             }

             for( std::unique_ptr<BOARD_CONNECTED_ITEM>& via : vias )
             {
                 if( aS.proposal )
                     aS.proposal->Record( via.get(), CHT_ADD, wxS( "stitching via" ) );

                 aS.commit().Add( via.release() );
             }

             if( !vias.empty() )
             {
                 aS.push();
                 b.BuildConnectivity();
             }

             json out = { { "zones_filled", fillable.size() },
                          { "zones_skipped", todo.size() - fillable.size() },
                          { "zones", list } };

             if( !cutOff.empty() )
                 out["cut_off"] = cutOff;

             return out;
         } );

    add( aTools, "add_rule_area",
         std::string( "Add a rule area (keepout) with the outline given as points (x_mm, y_mm, at least 3) or "
                      "use_board_outline=true. layer or layers: any board layers. Forbid flags, each default false: "
                      "no_copper (zone fills only: tracks and vias still pass), no_vias, no_tracks, no_pads, no_footprints; at "
                      "least one must be true. An area nothing may cross, as around an antenna, needs no_copper, "
                      "no_tracks and no_vias. "
                      "Optional name. Returns the rule area (kind rule_area); delete it with delete_zone." ),
         std::string( R"({"type":"object","properties":{"layer":{"type":"string"},"layers":{"type":"array",
            "items":{"type":"string"}},)" ) + POINTS_SCHEMA +
                 R"(,"name":{"type":"string"},"no_copper":{"type":"boolean"},"no_vias":{"type":"boolean"},
            "no_tracks":{"type":"boolean"},"no_pads":{"type":"boolean"},"no_footprints":{"type":"boolean"}}})",
         true,
         [&aS]( const json& a )
         {
             BOARD&                b = *aS.board;
             LSET                  layers = parseLayers( b, a, false );
             std::vector<VECTOR2I> pts = parsePolygon( b, a );
             bool                  copper = a.value( "no_copper", false );
             bool                  vias = a.value( "no_vias", false );
             bool                  tracks = a.value( "no_tracks", false );
             bool                  pads = a.value( "no_pads", false );
             bool                  footprints = a.value( "no_footprints", false );

             if( !copper && !vias && !tracks && !pads && !footprints )
                 throw TOOL_ERROR( "add_rule_area: set at least one of no_copper, no_vias, no_tracks, no_pads, "
                                   "no_footprints" );

             auto zone = std::make_unique<ZONE>( &b );

             zone->SetIsRuleArea( true );
             zone->SetLayerSet( layers );
             zone->SetDoNotAllowZoneFills( copper );
             zone->SetDoNotAllowVias( vias );
             zone->SetDoNotAllowTracks( tracks );
             zone->SetDoNotAllowPads( pads );
             zone->SetDoNotAllowFootprints( footprints );
             setOutline( *zone, pts );

             if( a.contains( "name" ) )
                 zone->SetZoneName( wxString::FromUTF8( a["name"].get<std::string>() ) );

             ZONE* raw = zone.get();

             if( aS.proposal )
                 aS.proposal->Record( raw, CHT_ADD, wxS( "rule area" ) );

             aS.commit().Add( zone.release() );
             aS.push();
             return json{ { "zone", zoneJson( *raw ) } };
         } );

}
