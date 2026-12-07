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




#ifndef PCBUDDY_QA_TOOLS_FIXTURE_H
#define PCBUDDY_QA_TOOLS_FIXTURE_H

#include "rules_fixture.h"

#include <pcbuddy/agent/tool_registry.h>
#include <pcbuddy/pcb/report.h>
#include <pcbuddy/pcb/routing_tools.h>

#include <pcb_track.h>

#include <algorithm>


inline const double OX = 360; // empty space far from the Akira outline, mm
inline const double OY = 300;

inline nlohmann::json pt( double aX, double aY )
{
    return { { "x_mm", aX }, { "y_mm", aY } };
}


/// The rules fixture plus the routing tools, wired to a session that pushes straight to the board.
struct TOOLS_FIXTURE : RULES_FIXTURE
{
    TOOLS_FIXTURE() : m_commit( &m_toolMgr, true, false )
    {
        RegisterFirstSet( m_session.engine );

        m_session.board = m_board.get();
        m_session.commit = [this]() -> BOARD_COMMIT& { return m_commit; };
        m_session.push = [this]() { m_commit.Push( wxS( "PCBuddy test tool" ), SKIP_UNDO ); };

        RegisterRoutingTools( m_tools, m_session );
    }

    nlohmann::json call( const std::string& aName, const nlohmann::json& aArgs )
    {
        const PCBUDDY_TOOL* tool = m_tools.Find( aName );
        BOOST_REQUIRE_MESSAGE( tool, "no tool " << aName );
        return tool->run( aArgs );
    }

    /// A horizontal track of aNet at y = OY + aDy from x = OX + aX0 to OX + aX1.
    nlohmann::json drawArgs( const std::string& aNet, double aDy = 0, double aX0 = 0, double aX1 = 10 )
    {
        return { { "net", aNet }, { "layer", "F.Cu" }, { "width_mm", 0.25 }, { "snap_45", false },
                 { "points", { pt( OX + aX0, OY + aDy ), pt( OX + aX1, OY + aDy ) } } };
    }

    void twoPads( NETINFO_ITEM* aNet )
    {
        addPart( wxS( "R98" ), wxS( "1k" ), VECTOR2I( mm( OX ), mm( OY ) ), { { "1", aNet, "passive", { 0, 0 } } } );
        addPart( wxS( "R99" ), wxS( "1k" ), VECTOR2I( mm( OX + 10 ), mm( OY ) ), { { "1", aNet, "passive", { 0, 0 } } } );
    }

    BOARD_ITEM* item( const std::string& aId ) { return m_board->ResolveItem( KIID( aId ), true ); }

    BOARD_COMMIT    m_commit;
    ROUTING_SESSION m_session;
    TOOL_REGISTRY   m_tools;
};


#endif
