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


#include <pcbuddy/pcb/copper_sim.h>

#include <base_units.h>
#include <board.h>
#include <board_design_settings.h>
#include <board_stackup_manager/board_stackup.h>
#include <footprint.h>
#include <geometry/shape_arc.h>
#include <geometry/shape_line_chain.h>
#include <geometry/shape_poly_set.h>
#include <netinfo.h>
#include <pad.h>
#include <pcb_shape.h>
#include <pcb_track.h>
#include <zone.h>

#include <Eigen/SparseCholesky>

#include <pcbuddy/agent/tool_registry.h>
#include <pcbuddy/pcb/cell_grid.h>
#include <pcbuddy/pcb/routing_tools.h>

#include <algorithm>
#include <cmath>
#include <map>
#include <numbers>

// Windows headers define these as empty macros
#undef near
#undef far

using json = nlohmann::json;


namespace
{

constexpr double RHO = 1.72e-5; // copper, ohm mm
constexpr double PLATING_MM = 0.02;
constexpr int    POLY_ERROR = 5000;
constexpr double AUTO_CELLS = 3e5;
constexpr double MAX_CELLS = 1e6;
constexpr float  MIN_COVER = 0.1f; // a cell less covered than this is not copper


double mmOf( double aIU )
{
    return aIU / pcbIUScale.IU_PER_MM;
}


/// The filled copper of one layer, as square cells.
struct GRID : CELL_GRID
{
    std::vector<int>  node; ///< -1 where there is no copper
    std::vector<char> tied; ///< under a pad, a via or a track's end

    /// The cell's index, or -1 when aPt is off copper.
    int At( const VECTOR2I& aPt ) const
    {
        if( h == 0 || aPt.x < org.x || aPt.y < org.y )
            return -1;

        int x = ( aPt.x - org.x ) / h;
        int y = ( aPt.y - org.y ) / h;

        return x < nx && y < ny && node[y * nx + x] >= 0 ? y * nx + x : -1;
    }

    void Fill( const SHAPE_POLY_SET& aPoly, int aCell )
    {
        CELL_GRID::Fill( aPoly, aCell, aPoly.BBox() );
        tied.assign( cover.size(), 0 );
        node.assign( cover.size(), -1 );
    }
};


class COPPER_NET
{
public:
    COPPER_NET( BOARD& aBoard, const COPPER_SIM_INPUT& aInput ) : m_board( aBoard ), m_in( aInput ) {}

    COPPER_SIM_RESULT Run()
    {
        NETINFO_ITEM* net = m_board.FindNet( wxString::FromUTF8( m_in.net ) );

        if( !net || net->GetNetCode() <= 0 )
            throw TOOL_ERROR( "no net " + m_in.net );

        if( m_in.loads.empty() )
            throw TOOL_ERROR( "no loads given: ask the user which pads draw current, and how much" );

        for( const COPPER_LOAD& load : m_in.loads )
        {
            if( !( load.amps > 0 ) || !std::isfinite( load.amps ) )
                throw TOOL_ERROR( "the current at " + load.pad + " must be above 0 A" );

            if( load.pad == m_in.source )
                throw TOOL_ERROR( load.pad + " is both the source and a load" );
        }

        m_code = net->GetNetCode();
        readStackup();
        addPads();
        addVias();
        addZones();
        tieBodies();
        addTracks();
        noteSkipped();

        return solve();
    }

private:
    struct BODY ///< copper at one voltage: a pad's shape on a layer, or a via's disc
    {
        int            layer;
        int            node;
        BOX2I          box;
        VECTOR2I       pos;
        int            radius = 0; ///< a via's; 0 for a pad
        SHAPE_POLY_SET poly;

        bool Contains( const VECTOR2I& aPt ) const
        {
            return box.Contains( aPt )
                   && ( radius ? ( aPt - pos ).EuclideanNorm() <= radius : poly.Contains( aPt ) );
        }
    };

    struct PAD_NODE
    {
        std::string name;
        int         node;
    };

    struct RESISTOR
    {
        int    a, b;
        double g; ///< siemens
    };

    struct BARREL
    {
        VECTOR2I              pos;
        std::vector<RESISTOR> parts;
        double                rated = 0; ///< see COPPER_VIA
    };

    struct SAMPLE
    {
        VECTOR2I pt;
        int      node;
        int      cell;   ///< zone cell, or -1
        bool     poured; ///< the pour covers this spot, a pad's or not
    };

    struct TRACE
    {
        int                 layer;
        int                 width;
        BOX2I               box;
        std::vector<SAMPLE> samples;
        std::string         id;
    };

    struct TRACE_PART
    {
        int         layer, width;
        VECTOR2I    a, b;
        RESISTOR    r;
        std::string id;
    };

    int newNode()
    {
        m_parent.push_back( static_cast<int>( m_parent.size() ) );
        return m_parent.back();
    }

    int find( int aNode )
    {
        while( m_parent[aNode] != aNode )
            aNode = m_parent[aNode] = m_parent[m_parent[aNode]];

        return aNode;
    }

    void merge( int aA, int aB ) { m_parent[find( aA )] = find( aB ); }

    int layerIndex( PCB_LAYER_ID aLayer ) const
    {
        auto it = std::find( m_layers.begin(), m_layers.end(), aLayer );
        return it == m_layers.end() ? -1 : static_cast<int>( it - m_layers.begin() );
    }

    double sheet( int aLayer ) const { return RHO / m_thick[aLayer]; }

    void readStackup()
    {
        BOARD_DESIGN_SETTINGS& bds = m_board.GetDesignSettings();

        for( PCB_LAYER_ID layer : m_board.GetEnabledLayers().CuStack() )
            m_layers.push_back( layer );

        BOARD_STACKUP standard;
        BOARD_STACKUP* stackup = &bds.GetStackupDescriptor();

        if( !bds.m_HasStackup || stackup->GetList().empty() )
        {
            standard.BuildDefaultStackupList( &bds, static_cast<int>( m_layers.size() ) );
            stackup = &standard;
            m_out.assumed.push_back( "the board has no stackup, so KiCad's default copper and board thickness" );
        }

        for( size_t i = 0; i < m_layers.size(); ++i )
        {
            double thick = 0;

            for( const BOARD_STACKUP_ITEM* item : stackup->GetList() )
            {
                if( item->GetType() == BS_ITEM_TYPE_COPPER && item->GetBrdLayerId() == m_layers[i] )
                    thick = mmOf( item->GetThickness() );
            }

            if( thick <= 0 )
            {
                thick = 0.035;
                m_out.assumed.push_back( "35 um copper on "
                                         + std::string( LSET::Name( m_layers[i] ).utf8_string() ) );
            }

            m_thick.push_back( thick );

            if( i )
                m_gap.push_back( mmOf( stackup->GetLayerDistance( m_layers[i - 1], m_layers[i] ) ) );
        }

        m_out.assumed.push_back( "each pad, including a plated hole, is one voltage throughout" );
        m_out.assumed.push_back( "copper at 20 C; the return path through ground is not included" );
    }

    void addPads()
    {
        for( FOOTPRINT* fp : m_board.Footprints() )
        {
            for( PAD* pad : fp->Pads() )
            {
                if( pad->GetNetCode() != m_code || pad->GetAttribute() == PAD_ATTRIB::NPTH )
                    continue;

                int node = newNode();

                m_pads.push_back( { std::string( ( fp->GetReference() + wxS( "." ) + pad->GetNumber() ).utf8_string() ),
                                    node } );

                for( size_t l = 0; l < m_layers.size(); ++l )
                {
                    if( !pad->IsOnLayer( m_layers[l] ) )
                        continue;

                    BODY body;
                    body.layer = static_cast<int>( l );
                    body.node = node;
                    body.pos = pad->GetPosition();
                    pad->TransformShapeToPolygon( body.poly, m_layers[l], 0, POLY_ERROR, ERROR_OUTSIDE );
                    body.box = body.poly.BBox();
                    m_bodies.push_back( std::move( body ) );
                }
            }
        }
    }

    void addVias()
    {
        for( PCB_TRACK* t : m_board.Tracks() )
        {
            if( t->Type() != PCB_VIA_T || t->GetNetCode() != m_code )
                continue;

            PCB_VIA* via = static_cast<PCB_VIA*>( t );
            BARREL   barrel{ via->GetPosition(), {} };
            double   drill = mmOf( via->GetDrillValue() );
            double   area = std::numbers::pi * ( drill + PLATING_MM ) * PLATING_MM;
            int      last = -1;

            barrel.rated = IpcRatedAmps( area, false );

            for( size_t l = 0; l < m_layers.size(); ++l )
            {
                if( !via->IsOnLayer( m_layers[l] ) )
                    continue;

                BODY body;
                body.layer = static_cast<int>( l );
                body.node = newNode();
                body.pos = via->GetPosition();
                body.radius = via->GetWidth( m_layers[l] ) / 2;
                body.box = BOX2I( body.pos, VECTOR2I( 0, 0 ) ).Inflate( body.radius );

                if( last >= 0 )
                    barrel.parts.push_back( { last, body.node, area / ( RHO * m_gap[l - 1] ) } );

                last = body.node;
                m_bodies.push_back( std::move( body ) );
            }

            m_barrels.push_back( std::move( barrel ) );
        }

        if( !m_barrels.empty() )
            m_out.assumed.push_back( "20 um via plating, rated by IPC-2221 as inner copper for a 10 C rise" );

        // A via in a pad, or a thermal hole in a bigger pad
        for( const BODY& a : m_bodies )
        {
            for( const BODY& b : m_bodies )
            {
                if( &a != &b && a.layer == b.layer && b.Contains( a.pos ) )
                    merge( a.node, b.node );
            }
        }
    }

    void addZones()
    {
        std::vector<SHAPE_POLY_SET> fills( m_layers.size() );
        std::vector<ZONE*>          zones( m_board.Zones().begin(), m_board.Zones().end() );
        double                      areaMm2 = 0;

        for( FOOTPRINT* fp : m_board.Footprints() )
            zones.insert( zones.end(), fp->Zones().begin(), fp->Zones().end() );

        for( ZONE* zone : zones )
        {
            if( zone->GetIsRuleArea() || zone->GetNetCode() != m_code )
                continue;

            if( !zone->IsFilled() || zone->NeedRefill() )
                throw TOOL_ERROR( "a zone on " + m_in.net + " is not filled or is out of date; refill the zones first" );

            for( size_t l = 0; l < m_layers.size(); ++l )
            {
                if( zone->IsOnLayer( m_layers[l] ) && zone->HasFilledPolysForLayer( m_layers[l] ) )
                    fills[l].BooleanAdd( *zone->GetFilledPolysList( m_layers[l] ) );
            }
        }

        for( SHAPE_POLY_SET& fill : fills )
            areaMm2 += fill.Area() / pcbIUScale.IU_PER_MM / pcbIUScale.IU_PER_MM;

        double grid = m_in.gridMm > 0 ? m_in.gridMm : std::max( 0.1, std::sqrt( areaMm2 / AUTO_CELLS ) );

        if( !( grid >= 0.01 && grid <= 5 ) )
            throw TOOL_ERROR( "grid_mm must be from 0.01 to 5" );

        if( areaMm2 / grid / grid > MAX_CELLS )
            throw TOOL_ERROR( "grid_mm is too fine for this much copper; leave it out or make it larger" );

        m_out.gridMm = grid;
        m_h = pcbIUScale.mmToIU( grid );
        m_grids.resize( m_layers.size() );

        for( size_t l = 0; l < m_layers.size(); ++l )
        {
            if( fills[l].OutlineCount() == 0 )
                continue;

            GRID& g = m_grids[l];
            g.Fill( fills[l], m_h );

            for( size_t i = 0; i < g.node.size(); ++i )
            {
                if( g.cover[i] >= MIN_COVER )
                    g.node[i] = newNode();
            }
        }
    }

    /// Join to aNode every zone cell whose centre is in aInside, or failing that the one at aPos.
    template <typename F>
    void tie( int aLayer, const BOX2I& aBox, const VECTOR2I& aPos, int aNode, F aInside )
    {
        GRID& g = m_grids[aLayer];
        bool  any = false;

        if( g.h == 0 )
            return;

        auto join = [&]( int aCell )
        {
            merge( g.node[aCell], aNode );
            g.tied[aCell] = 1;
            any = true;
        };

        int x1 = std::min( g.nx - 1, ( aBox.GetRight() - g.org.x ) / m_h );
        int y1 = std::min( g.ny - 1, ( aBox.GetBottom() - g.org.y ) / m_h );

        for( int y = std::max( 0, ( aBox.GetTop() - g.org.y ) / m_h ); y <= y1; ++y )
        {
            for( int x = std::max( 0, ( aBox.GetLeft() - g.org.x ) / m_h ); x <= x1; ++x )
            {
                if( g.node[y * g.nx + x] >= 0 && aInside( g.Centre( x, y ) ) )
                    join( y * g.nx + x );
            }
        }

        if( int cell = g.At( aPos ); !any && cell >= 0 )
            join( cell );
    }

    void tieBodies()
    {
        for( const BODY& body : m_bodies )
        {
            tie( body.layer, body.box, body.pos, body.node,
                 [&]( const VECTOR2I& aPt ) { return body.Contains( aPt ); } );
        }
    }

    SAMPLE sampleAt( int aLayer, const VECTOR2I& aPt )
    {
        int cell = m_grids[aLayer].At( aPt );

        // Half covered or more; less is the pour's edge, where the track is what carries the current
        bool poured = cell >= 0 && m_grids[aLayer].cover[cell] >= 0.5f;

        for( const BODY& body : m_bodies )
        {
            if( body.layer == aLayer && body.Contains( aPt ) )
                return { aPt, body.node, -1, poured };
        }

        if( poured )
            return { aPt, m_grids[aLayer].node[cell], cell, true };

        return { aPt, newNode(), -1, false };
    }

    void addTracks()
    {
        std::vector<TRACE> traces;

        for( PCB_TRACK* t : m_board.Tracks() )
        {
            if( t->GetNetCode() != m_code || t->Type() == PCB_VIA_T || layerIndex( t->GetLayer() ) < 0 )
                continue;

            std::vector<VECTOR2I> pts{ t->GetStart(), t->GetEnd() };

            if( t->Type() == PCB_ARC_T )
            {
                SHAPE_ARC arc( t->GetStart(), static_cast<PCB_ARC*>( t )->GetMid(), t->GetEnd(), t->GetWidth() );
                pts = arc.ConvertToPolyline( POLY_ERROR ).CPoints();
            }

            TRACE trace{ layerIndex( t->GetLayer() ), t->GetWidth(), t->GetBoundingBox(), {},
                         t->m_Uuid.AsStdString() };

            for( size_t i = 0; i + 1 < pts.size(); ++i )
            {
                VECTOR2D leg( pts[i + 1] - pts[i] );
                int      n = std::max( 1, int( std::ceil( leg.EuclideanNorm() / m_h ) ) );

                for( int k = i ? 1 : 0; k <= n; ++k )
                    trace.samples.push_back( sampleAt( trace.layer, pts[i] + VECTOR2I( leg * ( double( k ) / n ) ) ) );
            }

            addTraceParts( trace );
            traces.push_back( std::move( trace ) );
        }

        // A track that ends on another one joins it there
        for( const TRACE& a : traces )
        {
            for( const SAMPLE* end : { &a.samples.front(), &a.samples.back() } )
            {
                for( const TRACE& b : traces )
                {
                    if( &a == &b || a.layer != b.layer || !b.box.Contains( end->pt ) )
                        continue;

                    const SAMPLE& near = *std::min_element( b.samples.begin(), b.samples.end(),
                            [&]( const SAMPLE& x, const SAMPLE& y )
                            { return ( x.pt - end->pt ).SquaredEuclideanNorm() < ( y.pt - end->pt ).SquaredEuclideanNorm(); } );

                    if( ( near.pt - end->pt ).EuclideanNorm() <= std::max( b.width, m_h ) / 2.0 + 1 )
                        merge( end->node, near.node );
                }
            }
        }
    }

    void addTraceParts( const TRACE& aTrace )
    {
        for( size_t i = 0; i + 1 < aTrace.samples.size(); ++i )
        {
            const SAMPLE& a = aTrace.samples[i];
            const SAMPLE& b = aTrace.samples[i + 1];
            double        length = ( b.pt - a.pt ).EuclideanNorm();

            // Copper inside a pour is already in the pour's cells
            if( a.node == b.node || length <= 0 || ( a.poured && b.poured ) )
                continue;

            m_parts.push_back( { aTrace.layer, aTrace.width, a.pt, b.pt,
                                 { a.node, b.node, aTrace.width / length / sheet( aTrace.layer ) }, aTrace.id } );

            for( const SAMPLE* s : { &a, &b } )
            {
                // The track enters the pour over its full width
                if( s->cell >= 0 )
                {
                    tie( aTrace.layer, BOX2I( s->pt, VECTOR2I( 0, 0 ) ).Inflate( aTrace.width / 2 ), s->pt, s->node,
                         [&]( const VECTOR2I& aPt )
                         { return ( aPt - s->pt ).EuclideanNorm() <= aTrace.width / 2.0; } );
                }
            }
        }
    }

    void noteSkipped()
    {
        int shapes = 0;

        auto count = [&]( BOARD_ITEM* aItem )
        {
            if( aItem->Type() == PCB_SHAPE_T && aItem->IsOnCopperLayer()
                && static_cast<PCB_SHAPE*>( aItem )->GetNetCode() == m_code )
            {
                ++shapes;
            }
        };

        for( BOARD_ITEM* item : m_board.Drawings() )
            count( item );

        for( FOOTPRINT* fp : m_board.Footprints() )
        {
            for( BOARD_ITEM* item : fp->GraphicalItems() )
                count( item );
        }

        if( shapes )
            m_out.skipped.push_back( std::to_string( shapes ) + " copper shapes drawn on the net" );
    }

    /// Call aFn( cell, neighbour cell, siemens, horizontal ) for each joined pair of cells.
    template <typename F>
    void forCells( int aLayer, F aFn ) const
    {
        const GRID& g = m_grids[aLayer];

        for( int i = 0; i < static_cast<int>( g.node.size() ); ++i )
        {
            for( bool across : { true, false } )
            {
                int j = across ? i + 1 : i + g.nx;

                if( g.node[i] < 0 || ( across && j % g.nx == 0 ) || j >= static_cast<int>( g.node.size() )
                    || g.node[j] < 0 )
                {
                    continue;
                }

                double ca = std::min( 1.0f, g.cover[i] );
                double cb = std::min( 1.0f, g.cover[j] );
                aFn( i, j, 2 * ca * cb / ( ca + cb ) / sheet( aLayer ), across );
            }
        }
    }

    /// Every pad of that name is one terminal of the part.
    int terminal( const std::string& aName )
    {
        int node = -1;

        for( const PAD_NODE& pad : m_pads )
        {
            if( pad.name != aName )
                continue;

            if( node >= 0 )
                merge( pad.node, node );

            node = pad.node;
        }

        if( node < 0 )
            throw TOOL_ERROR( "no pad " + aName + " on net " + m_in.net );

        return node;
    }

    COPPER_SIM_RESULT solve()
    {
        int              source = terminal( m_in.source );
        std::vector<int> loadNodes;

        for( const COPPER_LOAD& load : m_in.loads )
            loadNodes.push_back( terminal( load.pad ) );

        source = find( source );

        std::vector<RESISTOR> all;

        auto add = [&]( const RESISTOR& aR )
        {
            RESISTOR r{ find( aR.a ), find( aR.b ), aR.g };

            if( r.a != r.b )
                all.push_back( r );
        };

        for( const TRACE_PART& part : m_parts )
            add( part.r );

        for( const BARREL& barrel : m_barrels )
        {
            for( const RESISTOR& r : barrel.parts )
                add( r );
        }

        for( size_t l = 0; l < m_layers.size(); ++l )
        {
            forCells( static_cast<int>( l ), [&]( int i, int j, double g, bool )
                      { add( { m_grids[l].node[i], m_grids[l].node[j], g } ); } );
        }

        // Only what the source reaches has a voltage
        std::vector<int> group( m_parent.size() );

        for( size_t i = 0; i < group.size(); ++i )
            group[i] = static_cast<int>( i );

        auto groupOf = [&]( int aNode )
        {
            while( group[aNode] != aNode )
                aNode = group[aNode] = group[group[aNode]];

            return aNode;
        };

        for( const RESISTOR& r : all )
            group[groupOf( r.a )] = groupOf( r.b );

        for( size_t i = 0; i < loadNodes.size(); ++i )
        {
            if( groupOf( find( loadNodes[i] ) ) != groupOf( source ) )
                throw TOOL_ERROR( "no copper joins " + m_in.loads[i].pad + " to " + m_in.source );
        }

        std::vector<int> row( m_parent.size(), -1 );
        int              rows = 0;

        for( size_t i = 0; i < m_parent.size(); ++i )
        {
            if( m_parent[i] == static_cast<int>( i ) && static_cast<int>( i ) != source
                && groupOf( static_cast<int>( i ) ) == groupOf( source ) )
            {
                row[i] = rows++;
            }
        }

        std::vector<Eigen::Triplet<double>> entries;

        for( const RESISTOR& r : all )
        {
            int a = row[r.a];
            int b = row[r.b];

            if( a >= 0 )
                entries.emplace_back( a, a, r.g );

            if( b >= 0 )
                entries.emplace_back( b, b, r.g );

            if( a >= 0 && b >= 0 )
                entries.emplace_back( std::max( a, b ), std::min( a, b ), -r.g );
        }

        Eigen::SparseMatrix<double> matrix( rows, rows );
        Eigen::VectorXd             amps = Eigen::VectorXd::Zero( rows );
        Eigen::VectorXd             volts;

        matrix.setFromTriplets( entries.begin(), entries.end() );

        for( size_t i = 0; i < loadNodes.size(); ++i )
        {
            if( int r = row[find( loadNodes[i] )]; r >= 0 )
                amps[r] += m_in.loads[i].amps;
        }

        if( rows )
        {
            Eigen::SimplicialLDLT<Eigen::SparseMatrix<double>> solver( matrix );

            if( solver.info() != Eigen::Success )
                throw TOOL_ERROR( "the copper could not be solved" );

            volts = solver.solve( amps );
        }

        auto live = [&]( int aNode ) { return find( aNode ) == source || row[find( aNode )] >= 0; };
        auto drop = [&]( int aNode )
        {
            int r = row[find( aNode )];
            return r >= 0 ? volts[r] : 0.0;
        };
        auto current = [&]( const RESISTOR& aR ) { return ( drop( aR.b ) - drop( aR.a ) ) * aR.g; };

        m_out.loads = m_in.loads;

        for( size_t i = 0; i < loadNodes.size(); ++i )
        {
            m_out.loads[i].drop = drop( loadNodes[i] );
            m_out.lossW += m_out.loads[i].drop * m_out.loads[i].amps;
        }

        for( const TRACE_PART& part : m_parts )
        {
            if( live( part.r.a ) )
            {
                const double amps = std::abs( current( part.r ) );
                const double area = mmOf( part.width ) * m_thick[part.layer];
                const bool   outer = m_layers[part.layer] == F_Cu || m_layers[part.layer] == B_Cu;

                m_out.pieces.push_back( { m_layers[part.layer], part.a, part.b, part.width,
                                          ( drop( part.r.a ) + drop( part.r.b ) ) / 2, amps / area, amps,
                                          IpcRatedAmps( area, outer ), part.id } );
            }
        }

        for( const BARREL& barrel : m_barrels )
        {
            double most = 0;

            for( const RESISTOR& r : barrel.parts )
                most = std::max( most, std::abs( live( r.a ) ? current( r ) : 0.0 ) );

            m_out.vias.push_back( { barrel.pos, most, barrel.rated } );
        }

        for( size_t l = 0; l < m_layers.size(); ++l )
        {
            const GRID&           g = m_grids[l];
            std::vector<VECTOR2D> flow( g.node.size() ); // each cell's two faces on an axis, summed

            forCells( static_cast<int>( l ),
                      [&]( int i, int j, double s, bool across )
                      {
                          if( !live( g.node[i] ) )
                              return;

                          double amp = current( { g.node[i], g.node[j], s } );
                          ( across ? flow[i].x : flow[i].y ) += amp;
                          ( across ? flow[j].x : flow[j].y ) += amp;
                      } );

            for( int i = 0; i < static_cast<int>( g.node.size() ); ++i )
            {
                if( g.node[i] < 0 || !live( g.node[i] ) )
                    continue;

                // A sliver at the pour's edge has no meaningful cross-section of its own
                bool known = !g.tied[i] && g.cover[i] >= 0.5f;

                m_out.pieces.push_back( { m_layers[l], g.Centre( i % g.nx, i / g.nx ), g.Centre( i % g.nx, i / g.nx ),
                                          m_h, drop( g.node[i] ),
                                          known ? flow[i].EuclideanNorm() / 2 / ( m_out.gridMm * m_thick[l] * g.cover[i] )
                                                : -1.0 } );
            }
        }

        std::sort( m_out.vias.begin(), m_out.vias.end(),
                   []( const COPPER_VIA& a, const COPPER_VIA& b ) { return a.amps > b.amps; } );

        std::vector<const COPPER_PIECE*> order;

        for( const COPPER_PIECE& p : m_out.pieces )
        {
            if( p.density > 0 )
                order.push_back( &p );
        }

        std::sort( order.begin(), order.end(),
                   []( const COPPER_PIECE* a, const COPPER_PIECE* b ) { return a->density > b->density; } );

        for( const COPPER_PIECE* p : order )
        {
            if( m_out.hottest.size() >= 5 )
                break;

            if( std::none_of( m_out.hottest.begin(), m_out.hottest.end(),
                              [&]( const COPPER_PIECE& q )
                              { return p->layer == q.layer && mmOf( ( p->a - q.a ).EuclideanNorm() ) < 1; } ) )
            {
                m_out.hottest.push_back( *p );
            }
        }

        return std::move( m_out );
    }

    BOARD&                  m_board;
    const COPPER_SIM_INPUT& m_in;
    COPPER_SIM_RESULT       m_out;

    int                       m_code = 0;
    int                       m_h = 0; ///< cell side, and the longest piece of track
    std::vector<PCB_LAYER_ID> m_layers; ///< copper, top to bottom
    std::vector<double>       m_thick;  ///< mm
    std::vector<double>       m_gap;    ///< mm between layer i and i + 1

    std::vector<int>        m_parent; ///< nodes; those joined together share a root
    std::vector<PAD_NODE>   m_pads;
    std::vector<BODY>       m_bodies;
    std::vector<BARREL>     m_barrels;
    std::vector<GRID>       m_grids; ///< per layer
    std::vector<TRACE_PART> m_parts;
};


double rounded( double aValue )
{
    return std::round( aValue * 1000 ) / 1000;
}


json simulate( ROUTING_SESSION& aS, const json& aArgs )
{
    COPPER_SIM_INPUT in;

    in.net = aArgs.at( "net" ).get<std::string>();
    in.source = aArgs.at( "source" ).get<std::string>();
    in.gridMm = aArgs.value( "grid_mm", 0.0 );

    for( const json& load : aArgs.value( "loads", json::array() ) )
        in.loads.push_back( { load.at( "pad" ).get<std::string>(), load.at( "amps" ).get<double>() } );

    COPPER_SIM_RESULT r = SimulateCopper( *aS.board, in );

    if( aS.showCopper )
        aS.showCopper( r );

    json out = { { "loads", json::array() }, { "hottest", json::array() },          { "vias", json::array() },
                 { "assumed", r.assumed },   { "loss_mw", rounded( r.lossW * 1e3 ) }, { "grid_mm", rounded( r.gridMm ) } };

    for( const COPPER_LOAD& load : r.loads )
    {
        out["loads"].push_back( { { "pad", load.pad },
                                  { "amps", load.amps },
                                  { "drop_mv", rounded( load.drop * 1e3 ) },
                                  { "path_mohm", rounded( load.drop / load.amps * 1e3 ) } } );
    }

    for( const COPPER_PIECE& p : r.hottest )
    {
        out["hottest"].push_back( { { "layer", std::string( LSET::Name( p.layer ).utf8_string() ) },
                                    { "x_mm", rounded( mmOf( p.a.x ) ) },
                                    { "y_mm", rounded( mmOf( p.a.y ) ) },
                                    { "a_per_mm2", rounded( p.density ) },
                                    { "ma_per_mil2", rounded( p.density * 0.64516 ) } } );
    }

    for( const COPPER_VIA& via : r.vias )
    {
        if( out["vias"].size() < 5 )
        {
            out["vias"].push_back( { { "x_mm", rounded( mmOf( via.pos.x ) ) },
                                     { "y_mm", rounded( mmOf( via.pos.y ) ) },
                                     { "amps", rounded( via.amps ) },
                                     { "rated_a", rounded( via.rated ) } } );
        }
    }

    // What carries more than its IPC-2221 rating, worst overload first
    struct OVER { double ratio; json item; };
    std::vector<OVER> over;

    for( const COPPER_VIA& via : r.vias )
    {
        if( via.rated > 0 && via.amps > via.rated )
        {
            over.push_back( { via.amps / via.rated,
                              { { "what", "via" }, { "x_mm", rounded( mmOf( via.pos.x ) ) },
                                { "y_mm", rounded( mmOf( via.pos.y ) ) }, { "amps", rounded( via.amps ) },
                                { "rated_a", rounded( via.rated ) },
                                { "extra_vias_at_least", static_cast<int>( std::ceil( via.amps / via.rated ) ) - 1 } } } );
        }
    }

    // A track is listed once, at its worst piece.  The rating grows with the 0.725 power of the cross-section,
    // so the width that carries the current is the present one times (amps / rated) ^ (1 / 0.725).
    std::map<std::string, const COPPER_PIECE*> worst;

    for( const COPPER_PIECE& p : r.pieces )
    {
        if( p.rated > 0 && p.amps > p.rated )
        {
            const COPPER_PIECE*& at = worst[p.id];

            if( !at || p.amps / p.rated > at->amps / at->rated )
                at = &p;
        }
    }

    for( const auto& [id, p] : worst )
    {
        const double ratio = p->amps / p->rated;
        const double needed = std::ceil( mmOf( p->width ) * std::pow( ratio, 1 / 0.725 ) * 20 ) / 20;

        over.push_back( { ratio,
                          { { "what", "track" }, { "id", id },
                            { "layer", std::string( LSET::Name( p->layer ).utf8_string() ) },
                            { "x_mm", rounded( mmOf( p->a.x ) ) }, { "y_mm", rounded( mmOf( p->a.y ) ) },
                            { "width_mm", rounded( mmOf( p->width ) ) }, { "amps", rounded( p->amps ) },
                            { "rated_a", rounded( p->rated ) }, { "width_mm_needed", needed } } } );
    }

    std::sort( over.begin(), over.end(), []( const OVER& a, const OVER& b ) { return a.ratio > b.ratio; } );
    out["over_rating"] = json::array();

    for( size_t i = 0; i < over.size() && i < 8; ++i )
        out["over_rating"].push_back( over[i].item );

    out["over_rating_count"] = over.size();

    if( !r.skipped.empty() )
        out["skipped"] = r.skipped;

    return out;
}

} // namespace


double IpcRatedAmps( double aAreaMm2, bool aOuter, double aRiseC )
{
    constexpr double MIL2_PER_MM2 = 1550.0031;

    return ( aOuter ? 0.048 : 0.024 ) * std::pow( aRiseC, 0.44 ) * std::pow( aAreaMm2 * MIL2_PER_MM2, 0.725 );
}


COPPER_SIM_RESULT SimulateCopper( BOARD& aBoard, const COPPER_SIM_INPUT& aInput )
{
    return COPPER_NET( aBoard, aInput ).Run();
}


void RegisterCopperSimTools( TOOL_REGISTRY& aTools, ROUTING_SESSION& aS )
{
    PCBUDDY_TOOL tool;

    tool.name = "simulate_copper";
    tool.description =
            "Calculate the DC voltage drop and current density on one routed net (tracks, vias and filled zones), "
            "without changing the board. source is the pad the current comes from and loads are the pads that draw it, "
            "as reference.number (\"J1.1\"). Take each load's current from its datasheet or the user; never guess it. "
            "Returns each load's drop, the worst current densities and the vias carrying most, with what was assumed "
            "or skipped. over_rating lists what carries more than its IPC-2221 rating: a track comes with its id and "
            "width_mm_needed, which edit_track takes as width_mm (it reports any clearance it breaks; run this again "
            "to confirm the fix), and a via with how many more would share the current. Zones must be filled. The "
            "return path through ground is a separate run on the ground net.";
    tool.inputSchema = json::parse( R"({"type":"object","required":["net","source","loads"],"properties":{
            "net":{"type":"string"},
            "source":{"type":"string"},
            "loads":{"type":"array","items":{"type":"object","required":["pad","amps"],"properties":{
                "pad":{"type":"string"},"amps":{"type":"number"}}}},
            "grid_mm":{"type":"number","description":"Zone cell size; leave out to pick one"}}})" );
    tool.domain = TOOL_DOMAIN::PCB;
    tool.run = [&aS]( const json& aArgs )
    {
        try
        {
            return simulate( aS, aArgs );
        }
        catch( const json::exception& e )
        {
            throw TOOL_ERROR( std::string( "simulate_copper: bad arguments: " ) + e.what() );
        }
    };

    aTools.Register( std::move( tool ) );

    PCBUDDY_TOOL hide;

    hide.name = "hide_simulation_map";
    hide.description = "Take the heatmap that simulate_copper or simulate_heat drew off the board.";
    hide.inputSchema = json::parse( R"({"type":"object","properties":{}})" );
    hide.domain = TOOL_DOMAIN::PCB;
    hide.run = [&aS]( const json& )
    {
        if( aS.hideSim )
            aS.hideSim();

        return json{ { "hidden", true } };
    };

    aTools.Register( std::move( hide ) );
}
