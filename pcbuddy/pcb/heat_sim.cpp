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


#include <pcbuddy/pcb/heat_sim.h>

#include <base_units.h>
#include <board.h>
#include <board_design_settings.h>
#include <board_stackup_manager/board_stackup.h>
#include <footprint.h>
#include <pad.h>
#include <pcb_track.h>
#include <zone.h>

#include <Eigen/SparseCholesky>

#include <pcbuddy/agent/tool_registry.h>
#include <pcbuddy/pcb/cell_grid.h>
#include <pcbuddy/pcb/routing_tools.h>

#include <numbers>
#include <set>

using json = nlohmann::json;


namespace
{

constexpr double K_COPPER = 390;    // W/mK
constexpr double K_LAMINATE = 0.3;  // W/mK
constexpr double C_COPPER = 3.45e6; // J/m3K
constexpr double C_LAMINATE = 1.9e6;
constexpr double AIR[] = { 12, 10, 8 }; // W/m2K per face: cool, middle, warm
constexpr double PLATING_MM = 0.02;
constexpr int    POLY_ERROR = 5000;
constexpr double MAX_CELLS = 1e6;
constexpr double AUTO_CELLS = 4e4; // per layer, when the cell size is left to us


double metres( double aIU )
{
    return aIU / pcbIUScale.IU_PER_MM / 1000;
}


struct SINK ///< where one part's watts enter: (row, share), shares summing to 1
{
    std::vector<std::pair<int, double>> cells;
};


class BOARD_HEAT
{
public:
    BOARD_HEAT( BOARD& aBoard, const HEAT_SIM_INPUT& aInput ) : m_board( aBoard ), m_in( aInput ) {}

    HEAT_SIM_RESULT Run()
    {
        checkInput();
        readStackup();
        readShape();
        readCopper();
        readParts();
        solve();
        return std::move( m_out );
    }

private:
    void checkInput()
    {
        std::set<std::string> seen;

        if( m_in.parts.empty() )
            throw TOOL_ERROR( "no parts given: ask the user which parts give off heat, and how many watts" );

        for( const HEAT_PART& part : m_in.parts )
        {
            if( !( part.watts > 0 ) || !std::isfinite( part.watts ) )
                throw TOOL_ERROR( "the watts of " + part.ref + " must be above 0" );

            if( part.rthJt >= 0 && !( part.rthJt > 0 && part.rthJb > 0 ) )
                throw TOOL_ERROR( "rth_jt of " + part.ref + " needs rth_jb, and both must be above 0" );

            if( !seen.insert( part.ref ).second )
                throw TOOL_ERROR( part.ref + " is given twice" );

            if( !m_board.FindFootprintByReference( wxString::FromUTF8( part.ref ) ) )
                throw TOOL_ERROR( "no part " + part.ref );
        }

        if( m_in.gridMm != 0 && !( m_in.gridMm >= 0.1 && m_in.gridMm <= 5 ) )
            throw TOOL_ERROR( "grid_mm must be from 0.1 to 5, or left out" );
    }

    void readStackup()
    {
        BOARD_DESIGN_SETTINGS& bds = m_board.GetDesignSettings();

        for( PCB_LAYER_ID layer : m_board.GetEnabledLayers().CuStack() )
            m_layers.push_back( layer );

        BOARD_STACKUP  standard;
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
                    thick = metres( item->GetThickness() );
            }

            if( thick <= 0 )
            {
                thick = 35e-6;
                m_out.assumed.push_back( "35 um copper on "
                                         + std::string( LSET::Name( m_layers[i] ).utf8_string() ) );
            }

            m_thick.push_back( thick );

            if( i )
                m_gap.push_back( metres( stackup->GetLayerDistance( m_layers[i - 1], m_layers[i] ) ) );
        }

        m_out.assumed.push_back( "copper 390 W/mK, laminate 0.3 W/mK" );
        m_out.assumed.push_back( "still air: 8 to 12 W/m2K from each face of the board" );
        m_out.assumed.push_back( "board edges and the tops of parts lose no heat; no enclosure" );
    }

    void readShape()
    {
        if( !m_board.GetBoardPolygonOutlines( m_outline, false ) || m_outline.OutlineCount() == 0 )
            throw TOOL_ERROR( "the board has no closed outline on Edge.Cuts" );

        BOX2I box = m_outline.BBox();

        m_gridMm = m_in.gridMm;

        if( m_gridMm == 0 )
        {
            double areaMm2 = m_outline.Area() / pcbIUScale.IU_PER_MM / pcbIUScale.IU_PER_MM;

            m_gridMm = std::clamp( std::sqrt( areaMm2 / AUTO_CELLS ), 0.25, 2.0 );
            m_out.assumed.push_back( "the cell size follows the board size (grid_mm in the result)" );
        }

        m_out.gridMm = m_gridMm;
        m_h = pcbIUScale.mmToIU( m_gridMm );

        if( double( box.GetWidth() / m_h + 1 ) * ( box.GetHeight() / m_h + 1 ) * m_layers.size() > MAX_CELLS )
            throw TOOL_ERROR( "the board is too large for this grid; make grid_mm larger" );

        m_shape.Fill( m_outline, m_h, box );
        m_row.assign( m_shape.cover.size(), -1 );

        for( size_t i = 0; i < m_row.size(); ++i )
        {
            if( m_shape.cover[i] >= 0.5f )
                m_row[i] = m_cells++;
        }
    }

    /// How much of each cell aPoly covers, once cut to the board.
    CELL_GRID raster( SHAPE_POLY_SET& aPoly )
    {
        CELL_GRID grid;
        aPoly.BooleanIntersection( m_outline );
        grid.Fill( aPoly, m_h, m_outline.BBox() );
        return grid;
    }

    void readCopper()
    {
        std::vector<ZONE*> zones( m_board.Zones().begin(), m_board.Zones().end() );

        for( FOOTPRINT* fp : m_board.Footprints() )
            zones.insert( zones.end(), fp->Zones().begin(), fp->Zones().end() );

        for( ZONE* zone : zones )
        {
            if( !zone->GetIsRuleArea() && zone->IsOnCopperLayer() && ( !zone->IsFilled() || zone->NeedRefill() ) )
                throw TOOL_ERROR( "a zone is not filled or is out of date; refill the zones first" );
        }

        for( PCB_LAYER_ID layer : m_layers )
        {
            SHAPE_POLY_SET items;

            for( ZONE* zone : zones )
            {
                if( !zone->GetIsRuleArea() && zone->IsOnLayer( layer ) && zone->HasFilledPolysForLayer( layer ) )
                    items.Append( *zone->GetFilledPolysList( layer ) );
            }

            for( PCB_TRACK* track : m_board.Tracks() )
            {
                if( track->IsOnLayer( layer ) )
                    track->TransformShapeToPolygon( items, layer, 0, POLY_ERROR, ERROR_OUTSIDE );
            }

            for( FOOTPRINT* fp : m_board.Footprints() )
            {
                for( PAD* pad : fp->Pads() )
                {
                    if( pad->IsOnLayer( layer ) && pad->GetAttribute() != PAD_ATTRIB::NPTH )
                        pad->TransformShapeToPolygon( items, layer, 0, POLY_ERROR, ERROR_OUTSIDE );
                }
            }

            // Union, so that overlapping items are counted once
            SHAPE_POLY_SET copper;
            copper.BooleanAdd( items );
            m_copper.push_back( raster( copper ) );
        }

        readBarrels();
    }

    void addBarrel( const VECTOR2I& aPos, int aDrill, size_t aLayer )
    {
        int x = ( aPos.x - m_shape.org.x ) / m_h;
        int y = ( aPos.y - m_shape.org.y ) / m_h;

        if( aPos.x < m_shape.org.x || aPos.y < m_shape.org.y || x >= m_shape.nx || y >= m_shape.ny )
            return;

        double drill = metres( aDrill ) * 1000;
        double area = std::numbers::pi * ( drill + PLATING_MM ) * PLATING_MM * 1e-6; // m2

        m_barrels[aLayer][y * m_shape.nx + x] += K_COPPER * area / m_gap[aLayer];
    }

    void readBarrels()
    {
        m_barrels.assign( m_gap.size(), std::vector<double>( m_row.size(), 0 ) );

        for( size_t l = 0; l < m_gap.size(); ++l )
        {
            for( PCB_TRACK* t : m_board.Tracks() )
            {
                if( t->Type() == PCB_VIA_T && t->IsOnLayer( m_layers[l] ) && t->IsOnLayer( m_layers[l + 1] ) )
                {
                    PCB_VIA* via = static_cast<PCB_VIA*>( t );
                    addBarrel( via->GetPosition(), via->GetDrillValue(), l );
                }
            }

            for( FOOTPRINT* fp : m_board.Footprints() )
            {
                for( PAD* pad : fp->Pads() )
                {
                    if( pad->GetAttribute() == PAD_ATTRIB::PTH && pad->HasHole() )
                        addBarrel( pad->GetPosition(), std::min( pad->GetDrillSize().x, pad->GetDrillSize().y ), l );
                }
            }
        }
    }

    void readParts()
    {
        for( const HEAT_PART& part : m_in.parts )
        {
            FOOTPRINT* fp = m_board.FindFootprintByReference( wxString::FromUTF8( part.ref ) );
            SINK       sink;
            double     total = 0;

            for( size_t l = 0; l < m_layers.size(); ++l )
            {
                SHAPE_POLY_SET items;

                for( PAD* pad : fp->Pads() )
                {
                    if( pad->IsOnLayer( m_layers[l] ) && pad->GetAttribute() != PAD_ATTRIB::NPTH )
                        pad->TransformShapeToPolygon( items, m_layers[l], 0, POLY_ERROR, ERROR_OUTSIDE );
                }

                if( items.OutlineCount() == 0 )
                    continue;

                SHAPE_POLY_SET pads;
                pads.BooleanAdd( items );
                CELL_GRID grid = raster( pads );

                for( size_t i = 0; i < m_row.size(); ++i )
                {
                    if( m_row[i] >= 0 && grid.cover[i] > 0 )
                    {
                        sink.cells.emplace_back( static_cast<int>( l ) * m_cells + m_row[i], grid.cover[i] );
                        total += grid.cover[i];
                    }
                }
            }

            if( total <= 0 )
                throw TOOL_ERROR( part.ref + " has no pad on copper inside the board outline" );

            for( auto& [row, share] : sink.cells )
                share /= total;

            m_sinks.push_back( std::move( sink ) );
        }
    }

    void solve()
    {
        const int    layers = static_cast<int>( m_layers.size() );
        const int    boardRows = layers * m_cells;
        const double side = metres( m_h );

        // A part with a path through its top gets a junction row of its own, after the board's
        std::vector<int> junction( m_sinks.size(), -1 );
        int              rows = boardRows;

        for( size_t p = 0; p < m_sinks.size(); ++p )
        {
            if( m_in.parts[p].rthJt > 0 )
                junction[p] = rows++;
        }

        std::vector<Eigen::Triplet<double>> entries;
        Eigen::VectorXd                     face = Eigen::VectorXd::Zero( rows ); // m2 open to the air
        Eigen::VectorXd                     watts = Eigen::VectorXd::Zero( rows );
        Eigen::VectorXd                     capacity = Eigen::VectorXd::Zero( rows ); // J/K

        auto join = [&]( int aA, int aB, double aG )
        {
            entries.emplace_back( aA, aA, aG );
            entries.emplace_back( aB, aB, aG );
            entries.emplace_back( std::max( aA, aB ), std::min( aA, aB ), -aG );
        };

        for( int l = 0; l < layers; ++l )
        {
            double laminate = ( ( l > 0 ? m_gap[l - 1] : 0 ) + ( l + 1 < layers ? m_gap[l] : 0 ) ) / 2;

            // Sideways conductance of one square of this sheet, W/K
            auto sheet = [&]( int aCell )
            {
                return K_COPPER * m_thick[l] * std::min( 1.0f, m_copper[l].cover[aCell] )
                       + K_LAMINATE * laminate * std::min( 1.0f, m_shape.cover[aCell] );
            };

            for( int i = 0; i < static_cast<int>( m_row.size() ); ++i )
            {
                if( m_row[i] < 0 )
                    continue;

                int    row = l * m_cells + m_row[i];
                double board = std::min( 1.0f, m_shape.cover[i] );

                for( int j : { ( i + 1 ) % m_shape.nx ? i + 1 : -1, i + m_shape.nx } )
                {
                    if( j >= 0 && j < static_cast<int>( m_row.size() ) && m_row[j] >= 0 )
                    {
                        double a = sheet( i );
                        double b = sheet( j );
                        join( row, l * m_cells + m_row[j], 2 * a * b / ( a + b ) );
                    }
                }

                if( l + 1 < layers )
                    join( row, row + m_cells, K_LAMINATE * side * side * board / m_gap[l] + m_barrels[l][i] );

                capacity[row] = side * side * ( C_COPPER * m_thick[l] * std::min( 1.0f, m_copper[l].cover[i] )
                                                + C_LAMINATE * laminate * board );

                // Both outside faces
                if( l == 0 || l == layers - 1 )
                    face[row] = side * side * board;

                // Every row needs a diagonal entry for the air term below
                entries.emplace_back( row, row, 0.0 );
            }
        }

        // Junction to board, spread over the pads, and junction to air through the top
        for( size_t p = 0; p < m_sinks.size(); ++p )
        {
            if( junction[p] < 0 )
                continue;

            entries.emplace_back( junction[p], junction[p], 1 / m_in.parts[p].rthJt );

            for( const auto& [row, share] : m_sinks[p].cells )
                join( junction[p], row, share / m_in.parts[p].rthJb );

            m_out.assumed.push_back( m_in.parts[p].ref + " also loses heat through its top, by rth_jt" );
        }

        // Where a part's watts enter: its junction, or straight into the board under its pads
        auto inject = [&]( size_t aPart, double aWatts, Eigen::VectorXd& aInto )
        {
            if( junction[aPart] >= 0 )
            {
                aInto[junction[aPart]] += aWatts;
                return;
            }

            for( const auto& [row, share] : m_sinks[aPart].cells )
                aInto[row] += aWatts * share;
        };

        for( size_t p = 0; p < m_sinks.size(); ++p )
            inject( p, m_in.parts[p].watts, watts );

        Eigen::SparseMatrix<double> conduction( rows, rows );
        conduction.setFromTriplets( entries.begin(), entries.end() );

        Eigen::SimplicialLDLT<Eigen::SparseMatrix<double>> solver;
        solver.analyzePattern( conduction );

        m_out.parts = m_in.parts;

        for( int run = 0; run < 3; ++run )
        {
            Eigen::SparseMatrix<double> matrix = conduction;

            for( int i = 0; i < rows; ++i )
                matrix.coeffRef( i, i ) += AIR[run] * face[i];

            solver.factorize( matrix );

            if( solver.info() != Eigen::Success )
                throw TOOL_ERROR( "the heat flow could not be solved" );

            Eigen::VectorXd rise = solver.solve( watts );

            if( run == 1 )
            {
                m_out.outW = AIR[run] * face.dot( rise );

                for( size_t p = 0; p < m_sinks.size(); ++p )
                {
                    if( junction[p] >= 0 )
                        m_out.outW += rise[junction[p]] / m_in.parts[p].rthJt;
                }

                // One watt in each part in turn, on the same factorization
                const size_t n = m_sinks.size();

                m_out.coupling.assign( n, std::vector<double>( n, 0.0 ) );

                for( size_t p = 0; p < n; ++p )
                {
                    Eigen::VectorXd unit = Eigen::VectorXd::Zero( rows );
                    inject( p, 1.0, unit );
                    Eigen::VectorXd response = solver.solve( unit );

                    for( size_t q = 0; q < n; ++q )
                    {
                        for( const auto& [row, share] : m_sinks[q].cells )
                            m_out.coupling[q][p] += response[row] * share;
                    }
                }

                keepCells( rise );
                warmUp( conduction, AIR[run] * face, capacity, watts, rise );
                continue;
            }

            const int end = run == 0 ? 0 : 1;

            for( size_t p = 0; p < m_sinks.size(); ++p )
            {
                HEAT_PART& part = m_out.parts[p];
                double     mean = 0;

                for( const auto& [row, share] : m_sinks[p].cells )
                    mean += rise[row] * share;

                part.boardC[end] = m_in.ambientC + mean;

                if( junction[p] >= 0 )
                    part.junctionC[end] = m_in.ambientC + rise[junction[p]];
                else if( part.rthJb >= 0 )
                    part.junctionC[end] = part.boardC[end] + part.watts * part.rthJb;
            }
        }
    }

    void keepCells( const Eigen::VectorXd& aRise )
    {
        for( size_t l = 0; l < m_layers.size(); ++l )
        {
            for( size_t i = 0; i < m_row.size(); ++i )
            {
                if( m_row[i] >= 0 )
                {
                    m_out.cells.push_back( { m_layers[l],
                                             m_shape.Centre( i % m_shape.nx, i / m_shape.nx ), m_h,
                                             m_in.ambientC + aRise[l * m_cells + m_row[i]] } );
                }
            }
        }

        std::vector<HEAT_CELL> order = m_out.cells;

        std::stable_sort( order.begin(), order.end(),
                          []( const HEAT_CELL& a, const HEAT_CELL& b ) { return a.tempC > b.tempC; } );

        for( const HEAT_CELL& c : order )
        {
            if( m_out.hottest.size() >= 5 )
                break;

            if( std::none_of( m_out.hottest.begin(), m_out.hottest.end(),
                              [&]( const HEAT_CELL& q )
                              { return c.layer == q.layer && metres( ( c.pos - q.pos ).EuclideanNorm() ) < 1e-3; } ) )
            {
                m_out.hottest.push_back( c );
            }
        }
    }

    /**
     * The board heating up from ambient with the parts on, by implicit Euler steps: small ones first, where the
     * parts' own corner heats in seconds, then larger ones for the board as a whole.  The time constant is the
     * board's heat capacity over its loss to the air, which sizes the first steps.
     */
    void warmUp( const Eigen::SparseMatrix<double>& aConduction, const Eigen::VectorXd& aAir,
                 const Eigen::VectorXd& aCapacity, const Eigen::VectorXd& aWatts, const Eigen::VectorXd& aSteady )
    {
        const int    rows = static_cast<int>( aWatts.size() );
        const double tau = aCapacity.sum() / aAir.sum();

        m_out.timeConstantS = tau;
        m_out.assumed.push_back( "the warm-up leaves out the parts' own mass, so a real board heats up a little slower" );

        // Steps grow eightfold with every stage, ten to a stage, until the hottest cell is within 1 % of steady
        const double    steadyTop = aSteady.maxCoeff();
        Eigen::VectorXd rise = Eigen::VectorXd::Zero( rows );
        double          now = 0;
        bool            settled = false;

        for( int stage = 0; stage < 8 && !settled; ++stage )
        {
            const double dt = tau / 400 * std::pow( 8.0, stage );
            Eigen::SparseMatrix<double> matrix = aConduction;

            for( int i = 0; i < rows; ++i )
                matrix.coeffRef( i, i ) += aAir[i] + aCapacity[i] / dt;

            Eigen::SimplicialLDLT<Eigen::SparseMatrix<double>> solver( matrix );

            if( solver.info() != Eigen::Success )
                throw TOOL_ERROR( "the warm-up could not be solved" );

            for( int step = 0; step < 10 && !settled; ++step )
            {
                rise = solver.solve( aWatts + aCapacity.cwiseProduct( rise ) / dt );
                now += dt;
                settled = rise.maxCoeff() >= 0.99 * steadyTop;

                HEAT_FRAME frame{ now, {} };

                for( size_t l = 0; l < m_layers.size(); ++l )
                {
                    for( size_t i = 0; i < m_row.size(); ++i )
                    {
                        if( m_row[i] >= 0 )
                            frame.tempC.push_back( float( m_in.ambientC + rise[l * m_cells + m_row[i]] ) );
                    }
                }

                m_out.warmup.push_back( std::move( frame ) );
            }
        }
    }

    BOARD&                m_board;
    const HEAT_SIM_INPUT& m_in;
    HEAT_SIM_RESULT       m_out;

    std::vector<PCB_LAYER_ID> m_layers; ///< copper, top to bottom
    std::vector<double>       m_thick;  ///< m
    std::vector<double>       m_gap;    ///< m between layer i and i + 1

    double                           m_gridMm = 0;
    int                              m_h = 0;     ///< cell side
    int                              m_cells = 0; ///< cells inside the outline, per layer
    SHAPE_POLY_SET                   m_outline;
    CELL_GRID                        m_shape;     ///< how much of each cell is board
    std::vector<int>                 m_row;       ///< -1 outside the board
    std::vector<CELL_GRID>           m_copper;    ///< per layer
    std::vector<std::vector<double>> m_barrels;   ///< W/K per cell, per gap
    std::vector<SINK>                m_sinks;     ///< per input part
};


json rounded( const double ( &aRange )[2] )
{
    return { std::round( aRange[0] * 10 ) / 10, std::round( aRange[1] * 10 ) / 10 };
}


json simulate( ROUTING_SESSION& aS, const json& aArgs )
{
    HEAT_SIM_INPUT in;

    in.ambientC = aArgs.value( "ambient_c", in.ambientC );
    in.gridMm = aArgs.value( "grid_mm", in.gridMm );

    for( const json& part : aArgs.at( "parts" ) )
    {
        in.parts.push_back( { part.at( "ref" ).get<std::string>(), part.at( "watts" ).get<double>(),
                              part.value( "rth_jb", -1.0 ), part.value( "rth_jt", -1.0 ) } );
    }

    HEAT_SIM_RESULT r = SimulateHeat( *aS.board, in );

    if( aS.showHeat )
        aS.showHeat( r, in.ambientC );

    json            out = { { "parts", json::array() }, { "hottest", json::array() }, { "assumed", r.assumed },
                            { "time_constant_s", std::round( r.timeConstantS ) },
                            { "grid_mm", std::round( r.gridMm * 100 ) / 100 }, { "coupling_c_per_w", json::array() } };

    for( const std::vector<double>& row : r.coupling )
    {
        json line = json::array();

        for( double c : row )
            line.push_back( std::round( c * 1000 ) / 1000 );

        out["coupling_c_per_w"].push_back( std::move( line ) );
    }

    for( const HEAT_PART& p : r.parts )
    {
        json part = { { "ref", p.ref }, { "board_c", rounded( p.boardC ) } };

        if( p.rthJb >= 0 )
            part["junction_c"] = rounded( p.junctionC );

        out["parts"].push_back( std::move( part ) );
    }

    for( const HEAT_CELL& c : r.hottest )
    {
        out["hottest"].push_back( { { "layer", std::string( LSET::Name( c.layer ).utf8_string() ) },
                                    { "x_mm", c.pos.x / pcbIUScale.IU_PER_MM },
                                    { "y_mm", c.pos.y / pcbIUScale.IU_PER_MM },
                                    { "c", std::round( c.tempC * 10 ) / 10 } } );
    }

    return out;
}

} // namespace


HEAT_SIM_RESULT SimulateHeat( BOARD& aBoard, const HEAT_SIM_INPUT& aInput )
{
    return BOARD_HEAT( aBoard, aInput ).Run();
}


void RegisterHeatSimTools( TOOL_REGISTRY& aTools, ROUTING_SESSION& aS )
{
    PCBUDDY_TOOL tool;

    tool.name = "simulate_heat";
    tool.description =
            "Estimate the steady temperature of the board and of the parts that give off heat, through this board's "
            "copper, vias and laminate in still air, without changing the board. Take each part's watts from its "
            "datasheet, a calculation or the user; never guess them. rth_jb is the datasheet's junction-to-board "
            "figure and adds junction temperatures; rth_jt, the junction-to-air figure through the package top, "
            "needs rth_jb and lets part of the heat leave through the top. Temperatures come as [low, high] for the "
            "unknown airflow: a screening estimate, not a measurement. coupling_c_per_w[q][p] is the rise in C under "
            "part q per watt in part p, in the order of parts, so a new power for any part needs no new run. Zones "
            "must be filled and the board outline closed.";
    tool.inputSchema = json::parse( R"({"type":"object","required":["parts"],"properties":{
            "ambient_c":{"type":"number","description":"Air temperature, 25 if left out"},
            "parts":{"type":"array","items":{"type":"object","required":["ref","watts"],"properties":{
                "ref":{"type":"string"},"watts":{"type":"number"},"rth_jb":{"type":"number"},"rth_jt":{"type":"number"}}}},
            "grid_mm":{"type":"number","description":"Cell size; leave out to pick one from the board size"}}})" );
    tool.domain = TOOL_DOMAIN::PCB;
    tool.run = [&aS]( const json& aArgs )
    {
        try
        {
            return simulate( aS, aArgs );
        }
        catch( const json::exception& e )
        {
            throw TOOL_ERROR( std::string( "simulate_heat: bad arguments: " ) + e.what() );
        }
    };

    aTools.Register( std::move( tool ) );
}
