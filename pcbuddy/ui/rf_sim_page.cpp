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

#include <pcbuddy/ui/rf_sim_page.h>

#include <board.h>
#include <footprint.h>
#include <pad.h>
#include <pcb_edit_frame.h>

#include <wx/button.h>
#include <wx/choice.h>
#include <wx/dcbuffer.h>
#include <wx/listctrl.h>
#include <wx/panel.h>
#include <wx/settings.h>
#include <wx/sizer.h>
#include <wx/stattext.h>
#include <wx/textctrl.h>
#include <wx/timer.h>
#include <wx/utils.h>

#include <pcbuddy/agent/tool_registry.h>
#include <pcbuddy/pcb/rf_sim.h>

#include <algorithm>
#include <cmath>
#include <map>
#include <set>
#include <vector>


namespace
{

/// A step of 1, 2 or 5 times a power of ten that puts about aTicks marks over aSpan.
double niceStep( double aSpan, int aTicks )
{
    double raw = std::max( aSpan, 1e-9 ) / aTicks;
    double mag = std::pow( 10.0, std::floor( std::log10( raw ) ) );
    double n = raw / mag;

    return mag * ( n < 1.5 ? 1 : n < 3.5 ? 2 : n < 7.5 ? 5 : 10 );
}


/// aA toward aB by aT, 0 to 1.
wxColour mix( const wxColour& aA, const wxColour& aB, double aT )
{
    auto ch = [aT]( int a, int b ) { return static_cast<unsigned char>( a + ( b - a ) * aT ); };

    return wxColour( ch( aA.Red(), aB.Red() ), ch( aA.Green(), aB.Green() ), ch( aA.Blue(), aB.Blue() ) );
}


bool number( wxString aText, double& aValue )
{
    aText.Replace( wxS( "," ), wxS( "." ) );
    return aText.ToCDouble( &aValue );
}


/// S11 and S21 in dB against frequency, with a crosshair that reads both values under the mouse.
class RF_PLOT : public wxPanel
{
public:
    RF_PLOT( wxWindow* aParent ) :
            wxPanel( aParent, wxID_ANY, wxDefaultPosition, wxDefaultSize, wxBORDER_NONE )
    {
        SetBackgroundStyle( wxBG_STYLE_PAINT );
        SetMinSize( FromDIP( wxSize( 460, 260 ) ) );

        Bind( wxEVT_PAINT, &RF_PLOT::onPaint, this );
        Bind( wxEVT_SIZE, [this]( wxSizeEvent& aEvent ) { Refresh(); aEvent.Skip(); } );
        Bind( wxEVT_MOTION, [this]( wxMouseEvent& aEvent ) { m_hover = aEvent.GetX(); Refresh(); } );
        Bind( wxEVT_LEAVE_WINDOW, [this]( wxMouseEvent& ) { m_hover = -1; Refresh(); } );
    }

    void SetData( std::vector<double> aGhz, std::vector<double> aS11, std::vector<double> aS21 )
    {
        m_ghz = std::move( aGhz );
        m_s11 = std::move( aS11 );
        m_s21 = std::move( aS21 );
        Refresh();
    }

    void Clear() { SetData( {}, {}, {} ); }

private:
    struct AXES
    {
        wxRect plot;
        double x0, x1, yTop, yBottom, yStep;
    };

    AXES axes() const
    {
        AXES a;
        wxSize sz = GetClientSize();
        int    left = FromDIP( 52 ), right = FromDIP( 16 ), top = FromDIP( 16 ), bottom = FromDIP( 38 );

        a.plot = wxRect( left, top, std::max( 10, sz.x - left - right ), std::max( 10, sz.y - top - bottom ) );
        a.x0 = m_ghz.front();
        a.x1 = m_ghz.back();

        double hi = 0, lo = 0;

        for( const auto* series : { &m_s11, &m_s21 } )
        {
            if( series->empty() )
                continue;

            hi = std::max( hi, *std::max_element( series->begin(), series->end() ) );
            lo = std::min( lo, *std::min_element( series->begin(), series->end() ) );
        }

        lo = std::max( lo, -100.0 );
        a.yStep = niceStep( hi - lo, 5 );
        a.yTop = std::ceil( ( hi + 0.01 ) / a.yStep ) * a.yStep;
        a.yBottom = std::floor( lo / a.yStep ) * a.yStep;

        if( a.yTop - a.yBottom < a.yStep )
            a.yBottom = a.yTop - a.yStep;

        return a;
    }

    static int px( const AXES& aAxes, double aGhz )
    {
        return aAxes.plot.x + int( ( aGhz - aAxes.x0 ) / std::max( aAxes.x1 - aAxes.x0, 1e-12 ) * aAxes.plot.width );
    }

    static int py( const AXES& aAxes, double aDb )
    {
        double v = std::clamp( aDb, aAxes.yBottom, aAxes.yTop );
        return aAxes.plot.y + int( ( aAxes.yTop - v ) / ( aAxes.yTop - aAxes.yBottom ) * aAxes.plot.height );
    }

    void onPaint( wxPaintEvent& )
    {
        wxAutoBufferedPaintDC dc( this );
        wxColour              bg = wxSystemSettings::GetColour( wxSYS_COLOUR_WINDOW );
        wxColour              fg = wxSystemSettings::GetColour( wxSYS_COLOUR_WINDOWTEXT );
        wxColour              grid = mix( bg, fg, 0.12 );
        wxColour              muted = mix( bg, fg, 0.6 );

        dc.SetBackground( wxBrush( bg ) );
        dc.Clear();
        dc.SetFont( GetFont().Smaller() );

        if( m_ghz.size() < 2 )
        {
            wxString msg = _( "Run a simulation to see S11 and S21" );
            wxSize   sz = GetClientSize(), ext = dc.GetTextExtent( msg );

            dc.SetTextForeground( muted );
            dc.DrawText( msg, ( sz.x - ext.x ) / 2, ( sz.y - ext.y ) / 2 );
            return;
        }

        AXES a = axes();

        // Grid and tick labels
        dc.SetPen( wxPen( grid, 1 ) );
        dc.SetTextForeground( muted );

        for( double v = a.yBottom; v <= a.yTop + a.yStep * 0.01; v += a.yStep )
        {
            int     y = py( a, v );
            wxString label = wxString::Format( wxS( "%g" ), v );
            wxSize   ext = dc.GetTextExtent( label );

            dc.DrawLine( a.plot.x, y, a.plot.GetRight(), y );
            dc.DrawText( label, a.plot.x - ext.x - FromDIP( 6 ), y - ext.y / 2 );
        }

        double xStep = niceStep( a.x1 - a.x0, 6 );

        for( double v = std::ceil( a.x0 / xStep - 1e-9 ) * xStep; v <= a.x1 + xStep * 0.01; v += xStep )
        {
            int      x = px( a, v );
            wxString label = wxString::Format( wxS( "%g" ), std::round( v * 1e6 ) / 1e6 );
            wxSize   ext = dc.GetTextExtent( label );

            dc.DrawLine( x, a.plot.y, x, a.plot.GetBottom() );
            dc.DrawText( label, x - ext.x / 2, a.plot.GetBottom() + FromDIP( 5 ) );
        }

        wxString unit = _( "GHz" );
        dc.DrawText( unit, a.plot.GetRight() - dc.GetTextExtent( unit ).x, a.plot.GetBottom() + FromDIP( 20 ) );
        dc.DrawText( _( "dB" ), FromDIP( 6 ), FromDIP( 2 ) );

        dc.SetPen( wxPen( mix( bg, fg, 0.35 ), 1 ) );
        dc.DrawLine( a.plot.x, a.plot.GetBottom(), a.plot.GetRight(), a.plot.GetBottom() );
        dc.DrawLine( a.plot.x, a.plot.y, a.plot.x, a.plot.GetBottom() );

        // Curves: blue and vermillion stay apart for colour-blind eyes and read on light and dark backgrounds
        const wxColour s11Colour( 230, 120, 40 ), s21Colour( 70, 150, 230 );

        auto curve = [&]( const std::vector<double>& aDb, const wxColour& aColour )
        {
            std::vector<wxPoint> pts;

            for( size_t i = 0; i < m_ghz.size(); ++i )
                pts.emplace_back( px( a, m_ghz[i] ), py( a, aDb[i] ) );

            dc.SetPen( wxPen( aColour, std::max( 2, FromDIP( 2 ) ) ) );
            dc.DrawLines( int( pts.size() ), pts.data() );
        };

        curve( m_s11, s11Colour );

        // A one-port run has no S21
        bool twoPort = !m_s21.empty();

        if( twoPort )
            curve( m_s21, s21Colour );

        // Legend, top right inside the plot
        int lx = a.plot.GetRight() - FromDIP( twoPort ? 120 : 64 ), ly = a.plot.y + FromDIP( 8 );

        for( const auto& [name, colour] : { std::pair<wxString, wxColour>( wxS( "S21" ), s21Colour ),
                                            std::pair<wxString, wxColour>( wxS( "S11" ), s11Colour ) } )
        {
            if( !twoPort && name == wxS( "S21" ) )
                continue;

            dc.SetPen( wxPen( colour, std::max( 2, FromDIP( 2 ) ) ) );
            dc.DrawLine( lx, ly + FromDIP( 6 ), lx + FromDIP( 18 ), ly + FromDIP( 6 ) );
            dc.SetTextForeground( fg );
            dc.DrawText( name, lx + FromDIP( 24 ), ly );
            lx += FromDIP( 56 );
        }

        // Crosshair on the nearest frequency
        if( m_hover >= a.plot.x && m_hover <= a.plot.GetRight() )
        {
            size_t best = 0;

            for( size_t i = 1; i < m_ghz.size(); ++i )
            {
                if( std::abs( px( a, m_ghz[i] ) - m_hover ) < std::abs( px( a, m_ghz[best] ) - m_hover ) )
                    best = i;
            }

            int x = px( a, m_ghz[best] );

            dc.SetPen( wxPen( muted, 1, wxPENSTYLE_SHORT_DASH ) );
            dc.DrawLine( x, a.plot.y, x, a.plot.GetBottom() );

            for( const auto& [db, colour] : { std::pair<double, wxColour>( m_s11[best], s11Colour ),
                                              std::pair<double, wxColour>( twoPort ? m_s21[best] : m_s11[best], s21Colour ) } )
            {
                if( !twoPort && colour == s21Colour )
                    continue;

                dc.SetPen( wxPen( bg, 2 ) );
                dc.SetBrush( wxBrush( colour ) );
                dc.DrawCircle( x, py( a, db ), FromDIP( 4 ) );
            }

            wxString text = wxString::Format( wxS( "%.3f GHz\nS11 %.1f dB" ), m_ghz[best], m_s11[best] );

            if( twoPort )
                text += wxString::Format( wxS( "\nS21 %.2f dB" ), m_s21[best] );

            wxSize   ext = dc.GetMultiLineTextExtent( text );
            int      pad = FromDIP( 6 );
            int      bx = x + FromDIP( 12 ) + ext.x + 2 * pad > a.plot.GetRight() ? x - FromDIP( 12 ) - ext.x - 2 * pad
                                                                                 : x + FromDIP( 12 );
            int      by = a.plot.y + a.plot.height / 2 - ext.y / 2;

            dc.SetPen( wxPen( mix( bg, fg, 0.3 ), 1 ) );
            dc.SetBrush( wxBrush( mix( bg, fg, 0.06 ) ) );
            dc.DrawRoundedRectangle( bx, by, ext.x + 2 * pad, ext.y + 2 * pad, FromDIP( 4 ) );
            dc.SetTextForeground( fg );
            dc.DrawText( text, bx + pad, by + pad );
        }
    }

    std::vector<double> m_ghz, m_s11, m_s21;
    int                 m_hover = -1;
};


class RF_PAGE : public wxPanel
{
public:
    RF_PAGE( wxWindow* aParent, PCB_EDIT_FRAME* aFrame ) :
            wxPanel( aParent ),
            m_frame( aFrame ),
            m_timer( this )
    {
        wxBoxSizer*      main = new wxBoxSizer( wxVERTICAL );
        wxFlexGridSizer* form = new wxFlexGridSizer( 2, FromDIP( 5 ), FromDIP( 8 ) );

        form->AddGrowableCol( 1 );

        auto row = [&]( const wxString& aLabel, wxWindow* aCtrl )
        {
            form->Add( new wxStaticText( this, wxID_ANY, aLabel ), 0, wxALIGN_CENTER_VERTICAL );
            form->Add( aCtrl, 1, wxEXPAND );
        };

        m_net = new wxChoice( this, wxID_ANY );
        m_port1 = new wxChoice( this, wxID_ANY );
        m_port2 = new wxChoice( this, wxID_ANY );
        row( _( "Net:" ), m_net );
        row( _( "Port 1 pad:" ), m_port1 );
        row( _( "Port 2 pad:" ), m_port2 );

        wxBoxSizer* band = new wxBoxSizer( wxHORIZONTAL );

        m_start = new wxTextCtrl( this, wxID_ANY, wxS( "1" ), wxDefaultPosition, FromDIP( wxSize( 70, -1 ) ) );
        m_stop = new wxTextCtrl( this, wxID_ANY, wxS( "3" ), wxDefaultPosition, FromDIP( wxSize( 70, -1 ) ) );
        band->Add( m_start, 0, wxALIGN_CENTER_VERTICAL );
        band->Add( new wxStaticText( this, wxID_ANY, _( "to" ) ), 0, wxALIGN_CENTER_VERTICAL | wxLEFT | wxRIGHT,
                   FromDIP( 8 ) );
        band->Add( m_stop, 0, wxALIGN_CENTER_VERTICAL );
        band->Add( new wxStaticText( this, wxID_ANY, _( "GHz" ) ), 0, wxALIGN_CENTER_VERTICAL | wxLEFT, FromDIP( 8 ) );
        form->Add( new wxStaticText( this, wxID_ANY, _( "Band:" ) ), 0, wxALIGN_CENTER_VERTICAL );
        form->Add( band, 0 );

        main->Add( form, 0, wxEXPAND | wxALL, FromDIP( 10 ) );

        m_jobs = new wxListCtrl( this, wxID_ANY, wxDefaultPosition, wxSize( -1, FromDIP( 96 ) ),
                                 wxLC_REPORT | wxLC_SINGLE_SEL | wxBORDER_THEME );
        m_jobs->AppendColumn( _( "Run" ), wxLIST_FORMAT_LEFT, FromDIP( 46 ) );
        m_jobs->AppendColumn( _( "Ports" ), wxLIST_FORMAT_LEFT, FromDIP( 120 ) );
        m_jobs->AppendColumn( _( "GHz" ), wxLIST_FORMAT_LEFT, FromDIP( 90 ) );
        m_jobs->AppendColumn( _( "Status" ), wxLIST_FORMAT_LEFT, FromDIP( 90 ) );
        m_jobs->AppendColumn( _( "Result" ), wxLIST_FORMAT_LEFT, FromDIP( 200 ) );
        main->Add( m_jobs, 0, wxEXPAND | wxLEFT | wxRIGHT | wxBOTTOM, FromDIP( 10 ) );

        m_plot = new RF_PLOT( this );
        main->Add( m_plot, 1, wxEXPAND | wxLEFT | wxRIGHT, FromDIP( 10 ) );

        m_summary = new wxStaticText( this, wxID_ANY, wxEmptyString );
        main->Add( m_summary, 0, wxEXPAND | wxLEFT | wxTOP | wxRIGHT, FromDIP( 10 ) );

        wxBoxSizer* foot = new wxBoxSizer( wxHORIZONTAL );

        m_status = new wxStaticText( this, wxID_ANY, wxEmptyString );
        m_run = new wxButton( this, wxID_ANY, _( "Run" ) );
        foot->Add( m_status, 1, wxALIGN_CENTER_VERTICAL | wxRIGHT, FromDIP( 8 ) );
        foot->Add( m_run, 0 );
        main->Add( foot, 0, wxEXPAND | wxALL, FromDIP( 10 ) );

        SetSizer( main );
        fillNets();
        setStatus( _( "Pick two pads on a net and press Run." ) );

        m_net->Bind( wxEVT_CHOICE, [this]( wxCommandEvent& ) { fillPads(); } );
        m_run->Bind( wxEVT_BUTTON, [this]( wxCommandEvent& ) { run(); } );
        Bind( wxEVT_TIMER, [this]( wxTimerEvent& ) { tick(); } );
        m_jobs->Bind( wxEVT_LIST_ITEM_SELECTED,
                      [this]( wxListEvent& aEvent )
                      {
                          if( !m_refreshing )
                              open( m_jobs->GetItemText( aEvent.GetIndex() ).utf8_string() );
                      } );

        refresh();
        m_timer.Start( 1500 );
    }

    ~RF_PAGE() override { m_timer.Stop(); }

private:
    static wxString padName( const PAD* aPad )
    {
        return aPad->GetParentFootprint()->GetReference() + wxS( "." ) + aPad->GetNumber();
    }

    void setStatus( const wxString& aText )
    {
        m_status->SetLabel( aText );
        m_status->Wrap( std::max( 200, GetClientSize().x - FromDIP( 120 ) ) );
        Layout();
    }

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

        m_port1->Clear();
        m_port2->Clear();

        for( FOOTPRINT* fp : m_frame->GetBoard()->Footprints() )
        {
            for( PAD* pad : fp->Pads() )
            {
                if( pad->GetNetname() == m_net->GetStringSelection() && !pad->GetNumber().IsEmpty() )
                    pads.insert( padName( pad ) );
            }
        }

        for( const wxString& name : pads )
        {
            m_port1->Append( name );
            m_port2->Append( name );
        }

        if( m_port1->GetCount() > 1 )
        {
            m_port1->SetSelection( 0 );
            m_port2->SetSelection( 1 );
        }
    }

    static wxString clock( long aSeconds )
    {
        return wxString::Format( wxS( "%ld:%02ld" ), aSeconds / 60, aSeconds % 60 );
    }

    void run()
    {
        double f0, f1;

        if( m_port1->GetSelection() < 0 || m_port2->GetSelection() < 0 || m_port1->GetSelection() == m_port2->GetSelection() )
        {
            setStatus( _( "Pick two different pads." ) );
            return;
        }

        if( !number( m_start->GetValue(), f0 ) || !number( m_stop->GetValue(), f1 ) || f0 <= 0 || f1 <= f0 )
        {
            setStatus( _( "The band needs a start above 0 and a stop above the start, in GHz." ) );
            return;
        }

        // The agent is told when its own runs end, not this one: the person is looking at it
        m_args = { { "ports", { m_port1->GetStringSelection().utf8_string(), m_port2->GetStringSelection().utf8_string() } },
                   { "freq_start_ghz", f0 },
                   { "freq_stop_ghz", f1 },
                   { "notify", false } };

        start();
    }

    /// Starts the run, or waits for openEMS to finish building and starts it then.
    void start()
    {
        try
        {
            wxBusyCursor   busyCursor;
            nlohmann::json r = StartRfSim( *m_frame->GetBoard(), m_args );

            m_installing = r["status"] == "installing";

            if( m_installing )
            {
                setStatus( _( "Building openEMS, once, 15 to 30 minutes. The run starts when it is ready." ) );
                return;
            }

            m_watch = m_selected = r["job"].get<std::string>();
            m_plot->Clear();
            m_summary->SetLabel( wxEmptyString );
            setStatus( wxString::Format( _( "Started %s." ), wxString::FromUTF8( m_watch ) ) );
            refresh();
        }
        catch( const TOOL_ERROR& e )
        {
            fail( e.what() );
        }
        catch( const nlohmann::json::exception& e )
        {
            fail( e.what() );
        }
    }

    void fail( const std::string& aMessage )
    {
        // The first line says what went wrong; the rest is a log tail
        m_installing = false;
        setStatus( wxString::FromUTF8( aMessage.substr( 0, aMessage.find( '\n' ) ) ) );
    }

    void tick()
    {
        // A pending install is retried about every ten seconds
        if( m_installing && ++m_waits % 7 == 0 )
            start();

        refresh();
    }

    /// Brings the list up to date with every run, the agent's included, and opens the one this page started when it ends.
    void refresh()
    {
        nlohmann::json rows = RfJobList();
        bool           watched = false;

        m_refreshing = true;

        while( int( rows.size() ) < m_jobs->GetItemCount() )
            m_jobs->DeleteItem( m_jobs->GetItemCount() - 1 );

        for( long i = 0; i < long( rows.size() ); ++i )
        {
            const nlohmann::json& r = rows[i];
            std::string           id = r["job"], state = r["state"];
            wxString              status, detail;

            if( state == "running" )
            {
                status = _( "Running " ) + clock( r["elapsed_s"].get<long>() );
                detail = wxString::FromUTF8( r["phase"].get<std::string>() ).Trim();
            }
            else if( state == "done" )
            {
                status = _( "Done " ) + clock( r["elapsed_s"].get<long>() );
                detail = wxString::Format( wxS( "S11 %.1f dB" ), r["s11_db"].get<double>() );

                if( r.contains( "s21_db" ) )
                    detail += wxString::Format( wxS( "   S21 %.2f dB" ), r["s21_db"].get<double>() );
            }
            else
            {
                status = _( "Failed" );
                detail = wxString::FromUTF8( r["error"].get<std::string>() );
            }

            if( i >= m_jobs->GetItemCount() )
                m_jobs->InsertItem( i, wxString::FromUTF8( id ) );

            m_jobs->SetItem( i, 0, wxString::FromUTF8( id ) );
            m_jobs->SetItem( i, 1, wxString::FromUTF8( r["ports"].get<std::string>() ) );
            m_jobs->SetItem( i, 2, wxString::Format( wxS( "%g – %g" ), r["f0_ghz"].get<double>(), r["f1_ghz"].get<double>() ) );
            m_jobs->SetItem( i, 3, status );
            m_jobs->SetItem( i, 4, detail );
            m_jobs->SetItemState( i, id == m_selected ? wxLIST_STATE_SELECTED : 0, wxLIST_STATE_SELECTED );

            watched = watched || ( id == m_watch && state != "running" );
        }

        m_refreshing = false;

        if( watched )
        {
            std::string id = m_watch;

            m_watch.clear();
            open( id );
        }
    }

    /// Plots a finished run, or says why one failed.
    void open( const std::string& aJob )
    {
        m_selected = aJob;

        try
        {
            show( aJob, RfSimStatus( { { "job", aJob }, { "full", true } } ) );
        }
        catch( const TOOL_ERROR& e )
        {
            m_plot->Clear();
            m_summary->SetLabel( wxEmptyString );
            fail( e.what() );
        }
        catch( const nlohmann::json::exception& e )
        {
            fail( e.what() );
        }
    }

    void show( const std::string& aJob, const nlohmann::json& aResult )
    {
        if( aResult["status"] != "done" )
        {
            m_plot->Clear();
            m_summary->SetLabel( wxEmptyString );
            setStatus( wxString::Format( _( "%s is still running." ), wxString::FromUTF8( aJob ) ) );
            return;
        }

        m_plot->SetData( aResult["freq_ghz"].get<std::vector<double>>(), aResult["s11_db"].get<std::vector<double>>(),
                         aResult.value( "s21_db", std::vector<double>() ) );

        const auto& rl = aResult["worst_return_loss"];

        if( aResult.contains( "worst_insertion_loss" ) )
        {
            const auto& il = aResult["worst_insertion_loss"];

            m_summary->SetLabel( wxString::Format( _( "Worst S11 %.1f dB at %.2f GHz   ·   worst S21 %.2f dB at %.2f GHz" ),
                                                   rl["s11_db"].get<double>(), rl["ghz"].get<double>(),
                                                   il["s21_db"].get<double>(), il["ghz"].get<double>() ) );
        }
        else
        {
            const auto& bm = aResult["best_match"];

            m_summary->SetLabel( wxString::Format( _( "Best match S11 %.1f dB at %.2f GHz" ), bm["s11_db"].get<double>(),
                                                   bm["ghz"].get<double>() ) );
        }

        setStatus( wxString::Format( _( "%s done in %.0f s, %d cells." ), wxString::FromUTF8( aJob ),
                                     aResult["runtime_s"].get<double>(), aResult["cells"].get<int>() ) );
    }

    PCB_EDIT_FRAME* m_frame;
    wxTimer         m_timer;
    bool            m_installing = false;
    bool            m_refreshing = false;
    int             m_waits = 0;
    std::string     m_watch;    ///< the run this page started, opened when it ends
    std::string     m_selected;
    wxListCtrl*     m_jobs;
    nlohmann::json  m_args;
    wxChoice*       m_net;
    wxChoice*       m_port1;
    wxChoice*       m_port2;
    wxTextCtrl*     m_start;
    wxTextCtrl*     m_stop;
    RF_PLOT*        m_plot;
    wxStaticText*   m_summary;
    wxStaticText*   m_status;
    wxButton*       m_run;
};

} // namespace


wxWindow* NewRfSimPage( wxWindow* aParent, PCB_EDIT_FRAME* aFrame )
{
    return new RF_PAGE( aParent, aFrame );
}
