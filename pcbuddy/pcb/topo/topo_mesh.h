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

#ifndef PCBUDDY_TOPO_MESH_H
#define PCBUDDY_TOPO_MESH_H

#include <lset.h>
#include <math/vector2d.h>

#include <array>
#include <set>
#include <vector>

class BOARD;

/// A mesh vertex: a pad, a via, or a sample of the board outline (no layers, no size).
struct TOPO_NODE
{
    VECTOR2I pos;
    VECTOR2I half;   ///< half size of the obstacle's box
    LSET     layers; ///< copper layers the obstacle is on
    int      net = 0;
};

struct TOPO_EDGE
{
    int a;
    int b;
};

/// One track passing between the two ends of a mesh edge.
struct TOPO_CROSSING
{
    int edge;
    int layer; ///< index into the copper stack
    int net;
    int width;
    double along; ///< where the track crosses, 0 at the edge's first node and 1 at its second
};


/**
 * The topological router's map of a board: a Delaunay triangulation of the pads and vias, with the
 * board outline sampled densely so that no edge leaves the board.  A route is the sequence of
 * edges it crosses, and each edge has room for only so many tracks per layer.
 */
class TOPO_MESH
{
public:
    /// @param aSample largest spacing of the outline samples, in nm
    explicit TOPO_MESH( BOARD& aBoard, int aSample = 250000 );

    const std::vector<TOPO_NODE>& Nodes() const { return m_nodes; }
    const std::vector<TOPO_EDGE>& Edges() const { return m_edges; }
    const std::vector<std::array<int, 3>>& Triangles() const { return m_triangles; }

    int LayerCount() const { return int( m_layers.size() ); }

    /// The board layer of copper index aLayer, as in TOPO_PLAN::STEP.
    PCB_LAYER_ID LayerId( int aLayer ) const { return m_layers[aLayer]; }

    /// Free length of an edge on a layer: its length less the obstacles at its ends.
    int Gap( int aEdge, int aLayer ) const;

    /// Whether an obstacle other than the edge's ends lies across it on a layer: a large pad whose
    /// centre is far from the edge but whose body is not.
    bool Blocked( int aEdge, int aLayer ) const { return m_blocked[aEdge] >> aLayer & 1; }

    /// As above, for nets aNets: an obstacle of one of them does not block.
    bool Blocked( int aEdge, int aLayer, const std::set<int>& aNets ) const;

    /// Where the board's own tracks cross the mesh.
    std::vector<TOPO_CROSSING> Crossings() const;

    /// Edge-layer pairs whose crossing nets need more than the gap, widths and clearances.
    int Overflows( const std::vector<TOPO_CROSSING>& aCrossings ) const;

    /// The triangle holding aPos, or -1.
    int Locate( const VECTOR2I& aPos ) const;

private:
    /// Half the length of an edge's line that lies inside the node's box.
    int radius( int aNode, const VECTOR2I& aDir, int aLayer ) const;

    BOARD&                          m_board;
    std::vector<PCB_LAYER_ID>       m_layers;
    std::vector<TOPO_NODE>          m_nodes;
    std::vector<TOPO_EDGE>          m_edges;
    std::vector<std::array<int, 3>> m_triangles;
    std::vector<uint32_t>           m_blocked; ///< per edge, a bit per copper layer: see Blocked
    std::vector<uint32_t>           m_trackBlocked; ///< the part of m_blocked from the board's tracks
    std::vector<std::vector<int>>   m_blockers;     ///< per edge, the obstacles lying across it
};

#endif
