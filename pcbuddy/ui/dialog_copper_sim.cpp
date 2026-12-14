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


#include <pcbuddy/ui/dialog_copper_sim.h>

#include <board.h>
#include <class_draw_panel_gal.h>
#include <dialog_shim.h>
#include <footprint.h>
#include <netinfo.h>
#include <pad.h>
#include <pcb_draw_panel_gal.h>
#include <pcb_edit_frame.h>
#include <view/view.h>
#include <view/view_overlay.h>

#include <wx/button.h>
#include <wx/choice.h>
#include <wx/dataview.h>
#include <wx/notebook.h>
#include <wx/panel.h>
#include <wx/sizer.h>
#include <wx/stattext.h>
#include <wx/textctrl.h>
#include <wx/utils.h>
#include <wx/weakref.h>

#include <pcbuddy/agent/tool_registry.h>
#include <pcbuddy/pcb/copper_sim.h>
#include <pcbuddy/pcb/heat_sim.h>

#include <algorithm>
#include <cmath>
#include <map>
#include <set>


namespace
{

const wxString WINDOW_NAME = wxS( "PCBuddyCopperSim" );
constexpr int  SHADES = 32;

enum COLUMN
{
    COL_PAD,
    COL_AMPS,
    COL_DROP
};


/// Blue, through green, to red.
KIGFX::COLOR4D shade( int aShade )
{
    double t = double( aShade ) / ( SHADES - 1 );

    return KIGFX::COLOR4D( std::clamp( 2 * t - 1, 0.0, 1.0 ), 1 - std::abs( 2 * t - 1 ),
                           std::clamp( 1 - 2 * t, 0.0, 1.0 ), 0.85 );
}


/// A number as typed, with either decimal mark.
bool number( wxString aText, double& aValue )
{
    aText.Replace( wxS( "," ), wxS( "." ) );
    return aText.ToCDouble( &aValue );
}


/// The Heat tab: watts per part in, temperatures and a heatmap out.
class HEAT_PAGE : public wxPanel
{
public:
    HEAT_PAGE( wxWindow* aParent, PCB_EDIT_FRAME* aFrame ) :
            wxPanel( aParent ),
            m_frame( aFrame ),
            m_canvas( aFrame->GetCanvas() )
    {
        wxBoxSizer* main = new wxBoxSizer( wxVERTICAL );
        wxBoxSizer* row = new wxBoxSizer( wxHORIZONTAL );

        row->Add( new wxStaticText( this, wxID_ANY, _( "Air temperature (°C):" ) ), 0,
                  wxALIGN_CENTER_VERTICAL | wxRIGHT, FromDIP( 8 ) );
        m_ambient = new wxTextCtrl( this, wxID_ANY, wxS( "25" ) );
        row->Add( m_ambient, 0 );
        main->Add( row, 0, wxALL, FromDIP( 10 ) );

        main->Add( new wxStaticText( this, wxID_ANY, _( "Heat each part gives off (leave blank for none):" ) ), 0,
                   wxLEFT | wxRIGHT, FromDIP( 10 ) );

        m_parts = new wxDataViewListCtrl( this, wxID_ANY );
        m_parts->AppendTextColumn( _( "Part" ), wxDATAVIEW_CELL_INERT, FromDIP( 70 ) );
        m_parts->AppendTextColumn( _( "Watts" ), wxDATAVIEW_CELL_EDITABLE, FromDIP( 70 ) );
        m_parts->AppendTextColumn( _( "C/W to board" ), wxDATAVIEW_CELL_EDITABLE, FromDIP( 100 ) );
        m_parts->AppendTextColumn( _( "Board °C" ), wxDATAVIEW_CELL_INERT, FromDIP( 100 ) );
        m_parts->AppendTextColumn( _( "Junction °C" ), wxDATAVIEW_CELL_INERT, FromDIP( 100 ) );
        m_parts->SetMinSize( FromDIP( wxSize( 460, 180 ) ) );
        main->Add( m_parts, 1, wxEXPAND | wxALL, FromDIP( 10 ) );

        row = new wxBoxSizer( wxHORIZONTAL );
        row->Add( new wxStaticText( this, wxID_ANY, _( "Layer:" ) ), 0, wxALIGN_CENTER_VERTICAL | wxRIGHT,
                  FromDIP( 8 ) );
        m_layer = new wxChoice( this, wxID_ANY );
        row->Add( m_layer, 1 );
        main->Add( row, 0, wxEXPAND | wxLEFT | wxRIGHT, FromDIP( 10 ) );

        m_status = new wxStaticText( this, wxID_ANY, wxEmptyString );
        main->Add( m_status, 0, wxEXPAND | wxALL, FromDIP( 10 ) );

        wxButton* run = new wxButton( this, wxID_ANY, _( "Run" ) );
        main->Add( run, 0, wxALIGN_RIGHT | wxLEFT | wxRIGHT, FromDIP( 10 ) );

        fillParts();
        setStatus( _( "Enter the watts of the parts that get warm, and press Run." ) );
        SetSizer( main );

        m_layer->Bind( wxEVT_CHOICE, [this]( wxCommandEvent& ) { Draw(); } );
        run->Bind( wxEVT_BUTTON, [this]( wxCommandEvent& ) { simulate(); } );
    }

    ~HEAT_PAGE() override { Erase(); }

    /// Take the heatmap off the board.
    void Erase()
    {
        if( m_overlay && m_canvas )
        {
            m_overlay->Clear();
            m_canvas->GetView()->Remove( m_overlay.get() );
            m_canvas->Refresh();
        }

        m_overlay.reset();
    }

    void Draw()
    {
        Erase();

        if( m_layer->GetSelection() == wxNOT_FOUND )
            return;

        const PCB_LAYER_ID layer = m_layers[m_layer->GetSelection()];
        const double       low = m_ambientC;
        const double       span = std::max( m_result.hottest.front().tempC - low, 1e-9 );

        auto shadeOf = [&]( const HEAT_CELL& c )
        { return std::clamp( int( ( c.tempC - low ) / span * SHADES ), 0, SHADES - 1 ); };

        m_overlay = m_canvas->GetView()->MakeOverlay();
        m_overlay->SetIsFill( true );
        m_overlay->SetIsStroke( false );

        const auto& cells = m_result.cells;

        // Cells come in rows, so a run of one colour is one rectangle
        for( size_t i = 0; i < cells.size(); ++i )
        {
            const HEAT_CELL& c = cells[i];

            if( c.layer != layer )
                continue;

            size_t last = i;

            while( last + 1 < cells.size() && cells[last + 1].layer == layer && cells[last + 1].pos.y == c.pos.y
                   && cells[last + 1].pos.x == cells[last].pos.x + c.side && shadeOf( cells[last + 1] ) == shadeOf( c ) )
            {
                ++last;
            }

            VECTOR2I half( c.side / 2, c.side / 2 );
            m_overlay->SetFillColor( shade( shadeOf( c ) ) );
            m_overlay->Rectangle( c.pos - half, cells[last].pos + half );
            i = last;
        }

        m_canvas->GetView()->Update( m_overlay.get() );
        m_canvas->Refresh();
    }

private:
    enum
    {
        COL_REF,
        COL_WATTS,
        COL_RTH,
        COL_BOARD,
        COL_JUNCTION
    };

    void fillParts()
    {
        std::set<wxString> refs;

        for( FOOTPRINT* fp : m_frame->GetBoard()->Footprints() )
        {
            if( !fp->Pads().empty() )
                refs.insert( fp->GetReference() );
        }

        for( const wxString& ref : refs )
        {
            wxVector<wxVariant> row;
            row.push_back( ref );

            for( int i = COL_WATTS; i <= COL_JUNCTION; ++i )
                row.push_back( wxString() );

            m_parts->AppendItem( row );
        }
    }

    void setStatus( const wxString& aText )
    {
        m_status->SetLabel( aText );
        m_status->Wrap( FromDIP( 460 ) );
        Layout();
    }

    void simulate()
    {
        HEAT_SIM_INPUT in;

        Erase();
        m_result = HEAT_SIM_RESULT();
        m_layer->Clear();
        m_layers.clear();

        for( int i = 0; i < m_parts->GetItemCount(); ++i )
        {
            m_parts->SetTextValue( wxEmptyString, i, COL_BOARD );
            m_parts->SetTextValue( wxEmptyString, i, COL_JUNCTION );
        }

        if( !number( m_ambient->GetValue(), in.ambientC ) )
        {
            setStatus( _( "The air temperature is not a number." ) );
            return;
        }

        for( int i = 0; i < m_parts->GetItemCount(); ++i )
        {
            wxString  watts = m_parts->GetTextValue( i, COL_WATTS ).Trim().Trim( false );
            wxString  rth = m_parts->GetTextValue( i, COL_RTH ).Trim().Trim( false );
            HEAT_PART part;

            if( watts.IsEmpty() )
                continue;

            part.ref = m_parts->GetTextValue( i, COL_REF ).utf8_string();

            if( !number( watts, part.watts ) || ( !rth.IsEmpty() && !number( rth, part.rthJb ) ) )
            {
                setStatus( wxString::Format( _( "A value for %s is not a number." ),
                                             m_parts->GetTextValue( i, COL_REF ) ) );
                return;
            }

            in.parts.push_back( part );
        }

        try
        {
            wxBusyCursor busy;
            m_result = SimulateHeat( *m_frame->GetBoard(), in );
        }
        catch( const TOOL_ERROR& e )
        {
            setStatus( wxString::FromUTF8( e.what() ) );
            return;
        }

        m_ambientC = in.ambientC;

        auto range = []( const double ( &aC )[2] ) { return wxString::Format( _( "%.0f to %.0f" ), aC[0], aC[1] ); };

        for( const HEAT_PART& part : m_result.parts )
        {
            for( int i = 0; i < m_parts->GetItemCount(); ++i )
            {
                if( m_parts->GetTextValue( i, COL_REF ).utf8_string() != part.ref )
                    continue;

                m_parts->SetTextValue( range( part.boardC ), i, COL_BOARD );

                if( part.rthJb >= 0 )
                    m_parts->SetTextValue( range( part.junctionC ), i, COL_JUNCTION );
            }
        }

        const HEAT_CELL& worst = m_result.hottest.front();

        for( PCB_LAYER_ID layer : m_frame->GetBoard()->GetEnabledLayers().CuStack() )
        {
            if( layer == worst.layer )
                m_layer->SetSelection( m_layer->Append( m_frame->GetBoard()->GetLayerName( layer ) ) );
            else
                m_layer->Append( m_frame->GetBoard()->GetLayerName( layer ) );

            m_layers.push_back( layer );
        }

        wxString text = wxString::Format( _( "Blue is %.0f °C, red is %.0f °C, in the middle of the range." ),
                                          m_ambientC, worst.tempC );

        for( const std::string& s : m_result.assumed )
            text << wxS( "\n" ) << _( "Assumed: " ) << wxString::FromUTF8( s ) << wxS( "." );

        setStatus( text );
        Draw();
    }

    PCB_EDIT_FRAME*                      m_frame;
    wxWeakRef<EDA_DRAW_PANEL_GAL>        m_canvas;
    std::shared_ptr<KIGFX::VIEW_OVERLAY> m_overlay;
    HEAT_SIM_RESULT                      m_result;
    double                               m_ambientC = 25; ///< of m_result
    std::vector<PCB_LAYER_ID>            m_layers;        ///< what m_layer lists

    wxTextCtrl*         m_ambient;
    wxDataViewListCtrl* m_parts;
    wxChoice*           m_layer;
    wxStaticText*       m_status;
};


class DIALOG_COPPER_SIM : public DIALOG_SHIM
{
public:
    DIALOG_COPPER_SIM( PCB_EDIT_FRAME* aFrame ) :
            DIALOG_SHIM( aFrame, wxID_ANY, _( "Simulation" ), wxDefaultPosition, wxDefaultSize,
                         wxDEFAULT_DIALOG_STYLE | wxRESIZE_BORDER, WINDOW_NAME ),
            m_frame( aFrame ),
            m_canvas( aFrame->GetCanvas() )
    {
        wxNotebook* tabs = new wxNotebook( this, wxID_ANY );
        wxPanel*    page = new wxPanel( tabs );
        HEAT_PAGE*  heat = new HEAT_PAGE( tabs, aFrame );

        tabs->AddPage( page, _( "Copper" ) );
        tabs->AddPage( heat, _( "Heat" ) );

        wxBoxSizer*      main = new wxBoxSizer( wxVERTICAL );
        wxFlexGridSizer* form = new wxFlexGridSizer( 2, FromDIP( 5 ), FromDIP( 8 ) );

        form->AddGrowableCol( 1 );

        auto choice = [&]( const wxString& aLabel )
        {
            wxChoice* ctrl = new wxChoice( page, wxID_ANY );
            form->Add( new wxStaticText( page, wxID_ANY, aLabel ), 0, wxALIGN_CENTER_VERTICAL );
            form->Add( ctrl, 1, wxEXPAND );
            return ctrl;
        };

        m_net = choice( _( "Net:" ) );
        m_source = choice( _( "Current comes from pad:" ) );
        main->Add( form, 0, wxEXPAND | wxALL, FromDIP( 10 ) );

        main->Add( new wxStaticText( page, wxID_ANY, _( "Current drawn at each pad (leave blank for none):" ) ), 0,
                   wxLEFT | wxRIGHT, FromDIP( 10 ) );

        m_loads = new wxDataViewListCtrl( page, wxID_ANY );
        m_loads->AppendTextColumn( _( "Pad" ), wxDATAVIEW_CELL_INERT, FromDIP( 110 ) );
        m_loads->AppendTextColumn( _( "Amps" ), wxDATAVIEW_CELL_EDITABLE, FromDIP( 80 ) );
        m_loads->AppendTextColumn( _( "Drop (mV)" ), wxDATAVIEW_CELL_INERT, FromDIP( 100 ) );
        m_loads->SetMinSize( FromDIP( wxSize( 340, 180 ) ) );
        main->Add( m_loads, 1, wxEXPAND | wxALL, FromDIP( 10 ) );

        form = new wxFlexGridSizer( 2, FromDIP( 5 ), FromDIP( 8 ) );
        form->AddGrowableCol( 1 );
        m_show = choice( _( "Colour by:" ) );
        m_show->Append( _( "Current density" ) );
        m_show->Append( _( "Voltage drop" ) );
        m_show->SetSelection( 0 );
        m_layer = choice( _( "Layer:" ) );
        main->Add( form, 0, wxEXPAND | wxLEFT | wxRIGHT, FromDIP( 10 ) );

        m_status = new wxStaticText( page, wxID_ANY, wxEmptyString );
        main->Add( m_status, 0, wxEXPAND | wxALL, FromDIP( 10 ) );

        wxButton* run = new wxButton( page, wxID_ANY, _( "Run" ) );
        main->Add( run, 0, wxALIGN_RIGHT | wxLEFT | wxRIGHT, FromDIP( 10 ) );
        page->SetSizer( main );

        wxBoxSizer* outer = new wxBoxSizer( wxVERTICAL );
        wxButton*   close = new wxButton( this, wxID_CANCEL, _( "Close" ) );
        outer->Add( tabs, 1, wxEXPAND | wxALL, FromDIP( 5 ) );
        outer->Add( close, 0, wxALIGN_RIGHT | wxALL, FromDIP( 5 ) );

        fillNets();
        setStatus( _( "Pick a net, enter the currents, and press Run." ) );

        m_net->Bind( wxEVT_CHOICE, [this]( wxCommandEvent& ) { fillPads(); } );
        m_source->Bind( wxEVT_CHOICE, [this]( wxCommandEvent& ) { clearResult(); } );
        m_show->Bind( wxEVT_CHOICE, [this]( wxCommandEvent& ) { draw(); } );
        m_layer->Bind( wxEVT_CHOICE, [this]( wxCommandEvent& ) { draw(); } );
        run->Bind( wxEVT_BUTTON, [this]( wxCommandEvent& ) { simulate(); } );
        close->Bind( wxEVT_BUTTON, [this]( wxCommandEvent& ) { Destroy(); } );
        Bind( wxEVT_CLOSE_WINDOW, [this]( wxCloseEvent& ) { Destroy(); } );

        OptOut( this ); // what it lists belongs to this board
        tabs->Bind( wxEVT_NOTEBOOK_PAGE_CHANGED,
                    [this, heat]( wxBookCtrlEvent& aEvent )
                    {
                        if( aEvent.GetSelection() == 0 )
                        {
                            heat->Erase();
                            draw();
                        }
                        else
                        {
                            removeOverlay();
                            heat->Draw();
                        }
                    } );

        SetSizerAndFit( outer );
        Centre();
    }

    ~DIALOG_COPPER_SIM() override { removeOverlay(); }

private:
    static wxString padName( const PAD* aPad )
    {
        return aPad->GetParentFootprint()->GetReference() + wxS( "." ) + aPad->GetNumber();
    }

    /// Nets with at least two pads, i.e. those that can carry a current somewhere.
    void fillNets()
    {
        std::map<wxString, std::set<wxString>> nets;

        for( FOOTPRINT* fp : m_frame->GetBoard()->Footprints() )
        {
            for( PAD* pad : fp->Pads() )
            {
                if( pad->GetNetCode() > 0 && !pad->GetNumber().IsEmpty() )
                    nets[pad->GetNetname()].insert( padName( pad ) );
            }
        }

        for( const auto& [name, pads] : nets )
        {
            if( pads.size() > 1 )
                m_net->Append( name );
        }

        if( m_net->GetCount() )
            m_net->SetSelection( 0 );

        fillPads();
    }

    void fillPads()
    {
        std::set<wxString> pads;

        m_source->Clear();
        m_loads->DeleteAllItems();
        clearResult();

        for( FOOTPRINT* fp : m_frame->GetBoard()->Footprints() )
        {
            for( PAD* pad : fp->Pads() )
            {
                if( pad->GetNetname() == m_net->GetStringSelection() && !pad->GetNumber().IsEmpty() )
                    pads.insert( padName( pad ) );
            }
        }

        // Current usually comes in at a connector
        int first = wxNOT_FOUND;

        for( const wxString& name : pads )
        {
            int at = m_source->Append( name );

            if( first == wxNOT_FOUND && name.StartsWith( wxS( "J" ) ) )
                first = at;

            wxVector<wxVariant> row;
            row.push_back( name );
            row.push_back( wxString() );
            row.push_back( wxString() );
            m_loads->AppendItem( row );
        }

        if( m_source->GetCount() )
            m_source->SetSelection( std::max( first, 0 ) );
    }

    void setStatus( const wxString& aText )
    {
        m_status->SetLabel( aText );
        m_status->Wrap( FromDIP( 340 ) );
        m_status->GetParent()->Layout();
    }

    void removeOverlay()
    {
        // At exit the canvas can go before this window
        if( m_overlay && m_canvas )
        {
            m_overlay->Clear();
            m_canvas->GetView()->Remove( m_overlay.get() );
            m_canvas->Refresh();
        }

        m_overlay.reset();
    }

    void clearResult()
    {
        removeOverlay();
        m_result = COPPER_SIM_RESULT();
        m_layer->Clear();
        m_layers.clear();

        for( int i = 0; i < m_loads->GetItemCount(); ++i )
            m_loads->SetTextValue( wxEmptyString, i, COL_DROP );
    }

    void simulate()
    {
        COPPER_SIM_INPUT in;

        in.net = m_net->GetStringSelection().utf8_string();
        in.source = m_source->GetStringSelection().utf8_string();

        clearResult();

        for( int i = 0; i < m_loads->GetItemCount(); ++i )
        {
            wxString text = m_loads->GetTextValue( i, COL_AMPS ).Trim().Trim( false );
            double   amps = 0;

            if( text.IsEmpty() )
                continue;

            text.Replace( wxS( "," ), wxS( "." ) );

            if( !text.ToCDouble( &amps ) )
            {
                setStatus( wxString::Format( _( "'%s' is not a number of amps." ), text ) );
                return;
            }

            in.loads.push_back( { m_loads->GetTextValue( i, COL_PAD ).utf8_string(), amps } );
        }

        if( in.loads.empty() )
        {
            setStatus( _( "Enter the current drawn by at least one pad." ) );
            return;
        }

        try
        {
            wxBusyCursor busy;
            m_result = SimulateCopper( *m_frame->GetBoard(), in );
        }
        catch( const TOOL_ERROR& e )
        {
            setStatus( wxString::FromUTF8( e.what() ) );
            return;
        }

        for( const COPPER_LOAD& load : m_result.loads )
        {
            for( int i = 0; i < m_loads->GetItemCount(); ++i )
            {
                if( m_loads->GetTextValue( i, COL_PAD ).utf8_string() == load.pad )
                    m_loads->SetTextValue( wxString::Format( wxS( "%.2f" ), load.drop * 1e3 ), i, COL_DROP );
            }
        }

        for( PCB_LAYER_ID layer : m_frame->GetBoard()->GetEnabledLayers().CuStack() )
        {
            if( std::any_of( m_result.pieces.begin(), m_result.pieces.end(),
                             [&]( const COPPER_PIECE& p ) { return p.layer == layer; } ) )
            {
                m_layers.push_back( layer );
                m_layer->Append( m_frame->GetBoard()->GetLayerName( layer ) );
            }
        }

        // Start on the layer with the worst spot
        if( !m_layers.empty() )
        {
            auto at = m_result.hottest.empty() ? m_layers.begin()
                                               : std::find( m_layers.begin(), m_layers.end(), m_result.hottest[0].layer );
            m_layer->SetSelection( static_cast<int>( at - m_layers.begin() ) );
        }

        draw();
    }

    void draw()
    {
        removeOverlay();

        if( m_layer->GetSelection() == wxNOT_FOUND )
            return;

        const PCB_LAYER_ID  layer = m_layers[m_layer->GetSelection()];
        const bool          density = m_show->GetSelection() == 0;
        std::vector<double> values;

        auto valueOf = [&]( const COPPER_PIECE& p ) { return density ? p.density : p.drop; };

        // One scale for every layer.  The hottest 1 % share the top colour, or a single corner would
        // leave the rest of the board blue.
        for( const COPPER_PIECE& p : m_result.pieces )
        {
            if( valueOf( p ) >= 0 )
                values.push_back( valueOf( p ) );
        }

        if( values.empty() )
            return;

        size_t rank = ( values.size() - 1 ) * ( density ? 0.99 : 1.0 );
        std::nth_element( values.begin(), values.begin() + rank, values.end() );

        const double top = std::max( values[rank], 1e-12 );

        auto shadeOf = [&]( const COPPER_PIECE& p )
        { return std::clamp( int( valueOf( p ) / top * SHADES ), 0, SHADES - 1 ); };

        m_overlay = m_canvas->GetView()->MakeOverlay();
        m_overlay->SetIsFill( true );
        m_overlay->SetIsStroke( false );

        // Cells come in rows, so a run of one colour is one rectangle
        const auto& pieces = m_result.pieces;

        for( size_t i = 0; i < pieces.size(); ++i )
        {
            const COPPER_PIECE& p = pieces[i];

            if( p.layer != layer || valueOf( p ) < 0 )
                continue;

            m_overlay->SetFillColor( shade( shadeOf( p ) ) );
            m_overlay->SetStrokeColor( shade( shadeOf( p ) ) );

            if( p.a != p.b )
            {
                m_overlay->Segment( p.a, p.b, p.width );
                continue;
            }

            size_t last = i;

            while( last + 1 < pieces.size() && pieces[last + 1].layer == layer
                   && pieces[last + 1].a == pieces[last + 1].b && pieces[last + 1].a.y == p.a.y
                   && pieces[last + 1].a.x == pieces[last].a.x + p.width && valueOf( pieces[last + 1] ) >= 0
                   && shadeOf( pieces[last + 1] ) == shadeOf( p ) )
            {
                ++last;
            }

            VECTOR2I half( p.width / 2, p.width / 2 );
            m_overlay->Rectangle( p.a - half, pieces[last].a + half );
            i = last;
        }

        m_canvas->GetView()->Update( m_overlay.get() );
        m_canvas->Refresh();

        wxString text = density ? wxString::Format( _( "Blue is 0, red is %.1f A/mm² or more." ), top )
                                : wxString::Format( _( "Blue is 0, red is %.2f mV lost." ), top * 1e3 );

        if( !m_result.hottest.empty() )
        {
            const COPPER_PIECE& p = m_result.hottest[0];
            text << wxS( "\n" )
                 << wxString::Format( _( "Worst: %.1f A/mm² on %s at X %.2f, Y %.2f mm." ), p.density,
                                      m_frame->GetBoard()->GetLayerName( p.layer ), p.a.x / pcbIUScale.IU_PER_MM,
                                      p.a.y / pcbIUScale.IU_PER_MM );
        }

        if( !m_result.vias.empty() )
            text << wxS( "\n" ) << wxString::Format( _( "Busiest via: %.2f A." ), m_result.vias[0].amps );

        text << wxS( "\n" ) << wxString::Format( _( "Lost as heat: %.1f mW." ), m_result.lossW * 1e3 );

        for( const std::string& s : m_result.assumed )
            text << wxS( "\n" ) << _( "Assumed: " ) << wxString::FromUTF8( s ) << wxS( "." );

        for( const std::string& s : m_result.skipped )
            text << wxS( "\n" ) << _( "Not included: " ) << wxString::FromUTF8( s ) << wxS( "." );

        setStatus( text );
        GetSizer()->SetSizeHints( this );
    }

    PCB_EDIT_FRAME*                      m_frame;
    wxWeakRef<EDA_DRAW_PANEL_GAL>        m_canvas;
    std::shared_ptr<KIGFX::VIEW_OVERLAY> m_overlay;
    COPPER_SIM_RESULT                    m_result;
    std::vector<PCB_LAYER_ID>            m_layers; ///< what m_layer lists

    wxChoice*           m_net;
    wxChoice*           m_source;
    wxDataViewListCtrl* m_loads;
    wxChoice*           m_show;
    wxChoice*           m_layer;
    wxStaticText*       m_status;
};

} // namespace


void ShowCopperSimDialog( PCB_EDIT_FRAME* aFrame )
{
    wxWindow* dialog = wxWindow::FindWindowByName( WINDOW_NAME, aFrame );

    if( !dialog )
        dialog = new DIALOG_COPPER_SIM( aFrame );

    dialog->Show( true );
    dialog->Raise();
}
