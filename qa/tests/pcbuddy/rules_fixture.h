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


#ifndef PCBUDDY_QA_RULES_FIXTURE_H
#define PCBUDDY_QA_RULES_FIXTURE_H

#include "akira_fixture.h"

#include <footprint.h>
#include <netinfo.h>
#include <pad.h>
#include <pcb_track.h>
#include <zone.h>

#include <pcbuddy/pcb/net_roles.h>
#include <pcbuddy/pcb/rule_engine.h>
#include <pcbuddy/pcb/rules/register_first_set.h>
#include <pcbuddy/pcb/track_builder.h>

#include <algorithm>


inline int mm( double aMm )
{
    return pcbIUScale.mmToIU( aMm );
}


/// The Akira board with every first-set rule registered, and helpers that add copper to it.
/// Always reports one finding that names only the item it was built with.
class FIXED_CHECK : public RULE_CHECK
{
public:
    explicit FIXED_CHECK( KIID aItem ) : m_item( aItem ) {}

    std::string RuleId() const override { return "TST-001"; }

    void Run( BOARD&, const std::vector<BOARD_ITEM*>&, std::vector<FINDING>& aFindings,
              std::vector<UNCHECKED>& ) override
    {
        FINDING f;
        f.rule = "TST-001";
        f.items = { m_item };
        aFindings.push_back( f );
    }

private:
    KIID m_item;
};


struct RULES_FIXTURE : AKIRA_BOARD
{
    RULES_FIXTURE() { RegisterFirstSet( m_engine ); }

    /// Name of the first net that has aRole.
    wxString netWith( NET_ROLE aRole )
    {
        for( NETINFO_ITEM* net : m_board->GetNetInfo() )
        {
            if( net->GetNetCode() > 0 && NetRole( *m_board, *net ) == aRole )
                return net->GetNetname();
        }

        BOOST_FAIL( "no net with the wanted role" );
        return wxEmptyString;
    }

    /// Build, add to the board and return the items.
    std::vector<BOARD_ITEM*> draw( const wxString& aNet, std::vector<VECTOR2I> aPoints, double aWidth, bool aSnap = false,
                                  PCB_LAYER_ID aLayer = F_Cu )
    {
        TRACK_REQUEST req;
        req.net = aNet;
        req.layer = aLayer;
        req.widthMm = aWidth;
        req.snap45 = aSnap;
        req.arcCorners = false;
        req.points = std::move( aPoints );

        std::vector<BOARD_ITEM*> out;

        for( auto& item : BuildTrack( *m_board, req ).items )
        {
            out.push_back( item.get() );
            m_board->Add( item.release() );
        }

        m_board->BuildConnectivity();
        return out;
    }

    PCB_VIA* drawVia( const wxString& aNet, VECTOR2I aAt, double aSize, double aDrill )
    {
        BUILT built = BuildVia( *m_board, aNet, aAt, F_Cu, B_Cu, aSize, aDrill );
        PCB_VIA* via = static_cast<PCB_VIA*>( built.items[0].release() );
        m_board->Add( via );
        m_board->BuildConnectivity();
        return via;
    }

    std::vector<FINDING> findings( const std::string& aRule, const std::vector<BOARD_ITEM*>& aItems )
    {
        EVALUATION           eval = m_engine.Evaluate( *m_board, aItems );
        std::vector<FINDING> out;

        // A rule finding with a violation's id is dropped by the engine, so count both.
        for( const FINDING& f : eval.ruleFindings )
        {
            if( f.rule == aRule )
                out.push_back( f );
        }

        for( const VIOLATION& v : eval.violations )
        {
            if( v.finding.rule == aRule )
                out.push_back( v.finding );
        }

        return out;
    }

    bool unchecked( const std::string& aRule, const std::vector<BOARD_ITEM*>& aItems )
    {
        EVALUATION eval = m_engine.Evaluate( *m_board, aItems );

        return std::any_of( eval.unchecked.begin(), eval.unchecked.end(),
                            [&]( const UNCHECKED& u ) { return u.rule == aRule; } );
    }

    /// A net that is not on the board yet.
    NETINFO_ITEM* newNet( const wxString& aName )
    {
        NETINFO_ITEM* net = new NETINFO_ITEM( m_board.get(), aName );
        int           code = 0;

        // Add() does not number the net; two new nets would share a code and read as one net
        for( NETINFO_ITEM* other : m_board->GetNetInfo() )
            code = std::max( code, other->GetNetCode() );

        net->SetNetCode( code + 1 );
        m_board->Add( net );
        m_board->SynchronizeNetsAndNetClasses( false );
        return net;
    }

    struct PART_PAD
    {
        const char*   number;
        NETINFO_ITEM* net;
        const char*   pinType;
        VECTOR2I      at; ///< relative to the footprint
    };

    /// A footprint of 0.6 mm square SMD pads on F.Cu.
    FOOTPRINT* addPart( const wxString& aRef, const wxString& aValue, const VECTOR2I& aAt, std::vector<PART_PAD> aPads )
    {
        FOOTPRINT* fp = new FOOTPRINT( m_board.get() );
        fp->SetReference( aRef );
        fp->SetValue( aValue );
        m_board->Add( fp );

        for( const PART_PAD& p : aPads )
        {
            PAD* pad = new PAD( fp );
            pad->SetNumber( p.number );
            pad->SetShape( PADSTACK::ALL_LAYERS, PAD_SHAPE::RECTANGLE );
            pad->SetSize( PADSTACK::ALL_LAYERS, VECTOR2I( mm( 0.6 ), mm( 0.6 ) ) );
            pad->SetAttribute( PAD_ATTRIB::SMD );
            pad->SetLayerSet( PAD::SMDMask() );
            pad->SetPinType( p.pinType );
            pad->SetNet( p.net );
            pad->SetPosition( p.at );
            fp->Add( pad );
        }

        fp->SetPosition( aAt );

        m_board->BuildConnectivity();
        return fp;
    }

    NETINFO_ITEM* net( const wxString& aName ) { return m_board->FindNet( aName ); }

    RULE_ENGINE m_engine;
};


#endif
