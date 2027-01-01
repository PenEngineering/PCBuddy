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

#include <geometry/seg.h>
#include <geometry/shape_poly_set.h>
#include <lset.h>
#include <math/box2.h>
#include <math/vector2d.h>
#include <pcbuddy/pcb/topo/ball_vias.h>

#include <array>
#include <map>
#include <optional>
#include <set>
#include <vector>

class BOARD;

/// How far a box with rounded corners reaches from its centre in a direction, given as a unit vector
double BoxReach( const VECTOR2D& aHalf, double aRound, const VECTOR2D& aDir );


/// A mesh vertex: a pad, a via, a point along a track, or, with no layers, a sample of the board outline,
/// as large as the room it asks beyond the track clearance, or a free point in an open area.
struct TOPO_NODE
{
    VECTOR2I pos;
    VECTOR2I half;   ///< half size of the obstacle's box
    LSET     layers; ///< copper layers the obstacle is on
    int      net = 0;
    bool     open = false; ///< a free point in an open area: nothing to keep clear of
    LSET     turn;         ///< the layers on which a road turns round this free point
    int      round = 0;    ///< radius of the obstacle's corners: a via's own radius

    /// The box on a single layer: a via in the middle of a pad is smaller than the pad on the layers the pad is not on
    struct BODY
    {
        VECTOR2I half;
        int      round = 0;

        void Grow( const VECTOR2I& aHalf, int aRound );
    };

    std::map<PCB_LAYER_ID, BODY> bodies;

    void   Grow( const VECTOR2I& aHalf, int aRound, const LSET& aLayers );
    BODY   Body( PCB_LAYER_ID aLayer ) const;
    BOX2I  Box( PCB_LAYER_ID aLayer ) const;
    bool   Cuts( const SEG& aEdge, PCB_LAYER_ID aLayer ) const; ///< lies across it, with neither end inside
    double Reach( const VECTOR2D& aDir ) const { return BoxReach( VECTOR2D( half ), round, aDir ); }
    double Reach( const VECTOR2D& aDir, PCB_LAYER_ID aLayer ) const;
};

struct TOPO_EDGE
{
    int a;
    int b;
};

/// A stretch of a track on the board, or of the outline of a copper drawing, between two neighbouring nodes
struct TOPO_PIECE
{
    SEG          seg;
    int          net;
    PCB_LAYER_ID layer;
    int          half; ///< half the width of its copper
};

constexpr int VIA_STEP = 50000; ///< from one place for a via tried along an edge to the next, in nm

/// A place on a mesh edge where a via keeps its clearance on every layer
struct VIA_SPOT
{
    double at;  ///< from the edge's first node on
    int    net; ///< the only net whose via does, 0 when any net's does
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


/// The copper of a drawn shape (a printed antenna, an RF pour, a custom pad), per net and layer
std::map<std::pair<int, PCB_LAYER_ID>, SHAPE_POLY_SET> CopperAreas( const BOARD& aBoard );


/// The room tracks of the default netclass keep: its own clearance, or the board's minimum where that is more
int TrackClearance( const BOARD& aBoard );

/// The room tracks keep to the middle of the line that draws the board edge: the rule counts from its side
int EdgeClearance( const BOARD& aBoard );

/**
 * The topological router's map of a board: a Delaunay triangulation of the pads and vias, with the
 * board outline sampled densely so that no edge leaves the board.  A route is the sequence of
 * edges it crosses, and each edge has room for only so many tracks per layer.
 */
class TOPO_MESH
{
public:
    static constexpr int SAMPLE = 250000; ///< usual spacing of the outline samples, in nm

    /// @param aSample largest spacing of the outline samples, in nm
    /// @param aTurns where roads turn, and on which layer: free points of the mesh
    /// @param aWindow the part of the board to map, all of it when not given
    explicit TOPO_MESH( BOARD& aBoard, const std::vector<std::pair<VECTOR2I, PCB_LAYER_ID>>& aTurns = {}, int aSample = SAMPLE, const std::optional<BOX2I>& aWindow = {} );

    const std::vector<TOPO_NODE>& Nodes() const { return m_nodes; }
    const std::vector<TOPO_EDGE>& Edges() const { return m_edges; }
    const std::vector<std::array<int, 3>>& Triangles() const { return m_triangles; }

    const std::vector<TOPO_PIECE>& Pieces() const { return m_pieces; }

    /// Where the balls of each BGA stand: a bus has no room between them, only single tracks do
    const std::vector<BOX2I>& BallFields() const { return m_ballFields; }

    /// The diameter of a via at a place, aUsual but between balls too close for that.
    int ViaAt( const VECTOR2I& aAt, int aUsual ) const { return ::ViaAt( m_ballVias, aAt, { aUsual, 0 } ).m_Diameter; }

    int LayerCount() const { return int( m_layers.size() ); }

    /// The board layer of copper index aLayer, as in TOPO_PLAN::STEP.
    PCB_LAYER_ID LayerId( int aLayer ) const { return m_layers[aLayer]; }

    /// The room between an edge's ends for tracks across it on a layer.  Tracks run at steps of 45 degrees, so
    /// between obstacles that face each other at another angle there is less of it than their distance.
    int Gap( int aEdge, int aLayer ) const;

    /// As above, for tracks at right angles to aAcross only; below 0 where the ends overlap seen that way.
    double Gap( int aEdge, int aLayer, const VECTOR2D& aAcross ) const;

    /// At right angles to the directions tracks run in
    static const std::array<VECTOR2D, 4> ACROSS;

    /// Whether an obstacle other than the edge's ends lies across it on a layer: a large pad whose
    /// centre is far from the edge but whose body is not.  One at a corner of the edge's own triangles does not
    /// block: the edges that end at it have the room beside it.
    bool Blocked( int aEdge, int aLayer ) const { return m_blocked[aEdge] >> aLayer & 1; }

    /// As above, for nets aNets: an obstacle of one of them does not block.
    /// @param aBodies whether bodies across the edge do, which close only a part of it
    bool Blocked( int aEdge, int aLayer, const std::set<int>& aNets, bool aBodies = true ) const;

    /// Per edge the places for a via, aVia wide but between balls too close for that: there it keeps aClearance
    /// from the copper of other nets on every layer, for it goes through them all.
    std::vector<std::vector<VIA_SPOT>> ViaSpots( int aVia, int aClearance ) const;

    /// The obstacles whose bodies lie across an edge.
    const std::vector<int>& Blockers( int aEdge ) const { return m_blockers[aEdge]; }

    /// Where the board's own tracks cross the mesh.
    std::vector<TOPO_CROSSING> Crossings() const;

    /// Edge-layer pairs whose crossing nets need more than the gap, widths and clearances.
    int Overflows( const std::vector<TOPO_CROSSING>& aCrossings ) const;

    /// The triangle holding aPos, or -1.
    int Locate( const VECTOR2I& aPos ) const;

private:
    /// An obstacle that makes an end of an edge wider
    struct COVER
    {
        int                     node;
        std::array<uint32_t, 2> layers = {}; ///< by end of the edge, a bit per copper layer
    };

    /// Half the length of an edge's line that lies inside the node's box.
    int radius( int aNode, const VECTOR2I& aDir, int aLayer ) const;

    BOARD&                          m_board;
    int                             m_clearance; ///< TrackClearance() of the board
    std::vector<BOX2I> m_ballFields;
    std::vector<BALL_VIA> m_ballVias;
    std::vector<PCB_LAYER_ID>       m_layers;
    std::vector<TOPO_NODE>          m_nodes;
    std::vector<TOPO_EDGE>          m_edges;
    std::vector<TOPO_PIECE>         m_pieces;
    std::vector<std::array<int, 3>> m_triangles;
    std::vector<uint32_t>           m_blocked; ///< per edge, a bit per copper layer: see Blocked
    std::vector<uint32_t>           m_trackBlocked; ///< the part of m_blocked from the board's tracks and rule areas
    std::vector<std::vector<int>>   m_blockers;     ///< per edge, the obstacles lying across it
    std::vector<std::vector<std::pair<int, int>>> m_drawn; ///< per edge, layer and net of the copper drawings it lies in
    std::vector<std::vector<COVER>> m_covers;       ///< per edge, the obstacles that widen one of its ends
};

#endif
