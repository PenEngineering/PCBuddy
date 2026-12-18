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

#include <pcbuddy/ui/pcbuddy_panel.h>

#include <algorithm>
#include <filesystem>

#include <board_commit.h>
#include <pcb_draw_panel_gal.h>
#include <pcb_edit_frame.h>
#include <tool/actions.h>
#include <tool/tool_manager.h>
#include <tools/pcb_actions.h>
#include <tools/pcb_selection_tool.h>
#include <footprint.h>
#include <pad.h>
#include <view/view.h>

#include <pcbuddy/agent/agent.h>
#include <pcbuddy/core/proposal.h>
#include <pcbuddy/editor/frame_dispatcher.h>
#include <pcbuddy/core/chat_store.h>
#include <pcbuddy/core/pcbuddy_session.h>
#include <pcbuddy/ui/chat_view.h>
#include <pcbuddy/core/provider_store.h>
#include <pcbuddy/ui/model_picker.h>
#include <pcbuddy/ui/mentions.h>
#include <pcbuddy/pcb/pcb_review.h>
#include <wx/tokenzr.h>

#include <pcbuddy/pcb/board_tools.h>
#include <pcbuddy/pcb/rules_edit_tools.h>
#include <pcbuddy/pcb/feature_tools.h>
#include <pcbuddy/pcb/diff_pair_router.h>
#include <pcbuddy/pcb/footprint_gen.h>
#include <pcbuddy/pcb/library_tools.h>
#include <pcbuddy/pcb/view_tools.h>
#include <pcbuddy/pcb/zone_tools.h>
#include <pcbuddy/pcb/pcb_tools.h>
#include <pcbuddy/pcb/output_tools.h>
#include <pcbuddy/pcb/routing_tools.h>
#include <pcbuddy/pcb/placement_tools.h>
#include <pcbuddy/pcb/copper_sim.h>
#include <pcbuddy/pcb/rf_sim.h>
#include <pcbuddy/pcb/heat_sim.h>
#include <pcbuddy/pcb/power_sim.h>
#include <pcbuddy/ui/sim_overlay.h>
#include <pcbuddy/pcb/review_tools.h>
#include <pcbuddy/pcb/rules/register_first_set.h>
#include <pcbuddy/core/sourcing_tools.h>
#include <pcbuddy/core/digikey_tools.h>
#include <pcbuddy/core/web_tools.h>
#include <pcbuddy/core/datasheet_tools.h>

#include <wx/button.h>
#include <view/view_controls.h>
#include <wx/timer.h>
#include <wx/choice.h>
#include <wx/msgdlg.h>
#include <wx/sizer.h>
#include <wx/stattext.h>
#include <paths.h>
#include <wx/textctrl.h>

#include <atomic>
#include <fstream>
#include <sstream>


namespace
{
std::string selectionText( PCB_EDIT_FRAME* aFrame );
std::shared_ptr<PCBUDDY_SESSION> sessionOf( PCB_EDIT_FRAME* aFrame );

/// The project folder, which holds .pcbuddy
std::filesystem::path projectDir( PCB_EDIT_FRAME* aFrame )
{
    return std::filesystem::path( std::string( aFrame->Prj().GetProjectPath().ToUTF8() ) );
}
}

/**
 * Everything one editor needs to run the agent: the tools, the proposal under review, the
 * dispatcher onto the UI thread, and the worker thread.  Owned by the panel.
 */

/// Calls a function every time it fires, on the UI thread
class POLL_TIMER : public wxTimer
{
public:
    explicit POLL_TIMER( std::function<void()> aDo ) : m_do( std::move( aDo ) ) {}
    void Notify() override { m_do(); }

private:
    std::function<void()> m_do;
};


/// The simulation drawn on the board: kept so Show can redraw it and the mouse can read values off it
struct SIM_STATE
{
    std::shared_ptr<COPPER_SIM_RESULT> copper;
    std::shared_ptr<HEAT_SIM_RESULT>   heat;
    double                             ambientC = 25;
    PCB_LAYER_ID                       layer = F_Cu;
    std::vector<float>                 blend;      ///< the warm-up temperatures shown, one per cell
    bool                               busy = false; ///< the map is still being drawn
    SIM_OVERLAY                        tip;        ///< the values beside the cursor
    SIM_OVERLAY                        map;
};


class PCBUDDY_HOST
{
public:
    using LOG = std::function<void( PCBUDDY_CHAT_VIEW::KIND, const wxString& )>;

    PCBUDDY_HOST( PCB_EDIT_FRAME* aFrame, LOG aLog, std::function<void()> aChanged ) :
            m_frame( aFrame ),
            m_log( std::move( aLog ) ),
            m_changed( std::move( aChanged ) ),
            m_dispatcher( aFrame ),
            m_proposal( { [this]( const KIID& aId ) -> EDA_ITEM* { return m_frame->GetBoard()->ResolveItem( aId, true ); },
                          []( EDA_ITEM* aLive, EDA_ITEM* aImage )
                          { static_cast<BOARD_ITEM*>( aLive )->SwapItemData( static_cast<BOARD_ITEM*>( aImage ) ); } } ),
            m_session( sessionOf( aFrame ) )
    {
        m_edit.board = m_frame->GetBoard();
        m_edit.commit = [this]() -> BOARD_COMMIT&
        {
            if( !m_commit )
                m_commit = std::make_unique<BOARD_COMMIT>( m_frame );

            return *m_commit;
        };
        m_edit.push = [this]() { push(); };
        m_edit.modified = [this]()
        {
            m_frame->OnModify();
            m_frame->UpdateUserInterface(); // the layer list follows a layer count change
        };
        m_edit.zoom = [this]( const BOX2I& aBox )
        {
            m_frame->GetCanvas()->GetView()->SetViewport( BOX2D( aBox.GetOrigin(), aBox.GetSize() ) );
            m_frame->GetCanvas()->Refresh();
        };

        m_routing.board = m_frame->GetBoard();
        m_routing.commit = m_edit.commit;
        m_routing.push = m_edit.push;

        // The tools run on the agent thread; the canvas belongs to this one
        auto onUi = [this]( std::function<void()> aDo )
        {
            m_frame->CallAfter(
                    [aDo, alive = std::weak_ptr<int>( m_alive )]()
                    {
                        if( !alive.expired() )
                            aDo();
                    } );
        };

        m_routing.showCopper = [this, onUi]( const COPPER_SIM_RESULT& aResult )
        {
            auto result = std::make_shared<COPPER_SIM_RESULT>( aResult );

            onUi( [this, result]()
                  {
                      m_sim = SIM_STATE();
                      m_sim.copper = result;
                      m_sim.layer = result->hottest.empty() ? F_Cu : result->hottest[0].layer;
                      drawBusy();
                  } );
        };
        m_routing.showHeat = [this, onUi]( const HEAT_SIM_RESULT& aResult, double aAmbientC )
        {
            auto result = std::make_shared<HEAT_SIM_RESULT>( aResult );

            onUi( [this, result, aAmbientC]()
                  {
                      m_sim = SIM_STATE();
                      m_sim.heat = result;
                      m_sim.ambientC = aAmbientC;
                      m_sim.layer = result->hottest.empty() ? F_Cu : result->hottest[0].layer;
                      if( !result->warmup.empty() )
                          m_sim.blend = result->warmup.back().tempC;
                      drawBusy();
                  } );
        };
        m_routing.hideSim = [this, onUi]() { onUi( [this]() { CloseSim(); } ); };

        m_poll.Start( 16 );

        // A Manual edit of an existing track is rejectable only if its first image is kept
        m_routing.willModify = [this]( BOARD_ITEM* aItem )
        {
            if( m_edit.proposal )
                m_edit.proposal->Record( aItem, CHT_MODIFY, "routing" );
        };

        RegisterPcbTools( m_session->Tools(), m_edit );
        RegisterBoardTools( m_session->Tools(), m_edit );
        RegisterRulesEditTools( m_session->Tools(), m_edit );
        RegisterFeatureTools( m_session->Tools(), m_edit );
        RegisterLibraryTools( m_session->Tools(), m_edit );
        RegisterFootprintGenTools( m_session->Tools(), m_edit, projectDir( m_frame ) );
        RegisterViewTools( m_session->Tools(), m_edit );
        RegisterZoneTools( m_session->Tools(), m_edit );
        m_output.board = m_frame->GetBoard();
        m_output.pending = [this]() { return m_review->Active() && HasChanges(); };
        RegisterOutputTools( m_session->Tools(), m_output );
        RegisterRoutingTools( m_session->Tools(), m_routing );
        RegisterDiffPairTools( m_session->Tools(), m_routing );
        RegisterPlacementTools( m_session->Tools(), m_edit );

        // The routing reports and review_design run the coded rules; without this the engine holds none
        RegisterFirstSet( m_routing.engine );
        RegisterReviewTools( m_session->Tools(), m_routing );
        RegisterCopperSimTools( m_session->Tools(), m_routing );
        RegisterRfSimTools( m_session->Tools(), m_routing );
        RegisterHeatSimTools( m_session->Tools(), m_routing );
        RegisterPowerSimTools( m_session->Tools() );
        RegisterSourcingTools( m_session->Tools() );
        RegisterWebTools( m_session->Tools() );

        // DigiKey needs the user's own API application; without its keys the tool is left out
        if( DIGIKEY_KEYS keys = LoadDigiKeyKeys( GlobalLessonsFile().parent_path() / "digikey.json" );
            !keys.clientId.empty() )
        {
            RegisterDigiKeyTools( m_session->Tools(), keys );
        }

        RegisterLessonTools( m_session->Tools(), projectDir( m_frame ), GlobalLessonsFile() );

        // Board footprints carry the Datasheet field; the hook is dropped again in Shutdown()
        DATASHEET_HOOKS datasheets;
        datasheets.datasheetOf = [this]( const std::string& aRef )
        {
            FOOTPRINT* fp = m_frame->GetBoard()->FindFootprintByReference( wxString::FromUTF8( aRef ) );

            if( !fp )
                throw TOOL_ERROR( "no footprint " + aRef );

            return std::string( fp->GetField( FIELD_T::DATASHEET )->GetText().ToUTF8() );
        };
        datasheets.lcscOf = [this]( const std::string& aRef )
        {
            FOOTPRINT* fp = m_frame->GetBoard()->FindFootprintByReference( wxString::FromUTF8( aRef ) );
            PCB_FIELD* field = fp ? fp->GetField( wxS( "LCSC" ) ) : nullptr;

            return field ? std::string( wxString( field->GetText() ).Trim().Trim( false ).ToUTF8() ) : std::string();
        };
        datasheets.doclingGpu = []() { return LoadProviderSettings( PCBuddyProvidersFile() ).doclingGpu; };
        datasheets.onUi = [this]( std::function<nlohmann::json()> aFn )
        { return m_dispatcher.Run( std::move( aFn ), std::chrono::seconds( 30 ) ); };
        RegisterDatasheetTools( m_session->Tools(), std::string( m_frame->Prj().GetProjectPath().ToUTF8() ),
                                datasheets );
        m_session->SetDispatcher( TOOL_DOMAIN::PCB, &m_dispatcher );

        // The agent opens the schematic editor when a circuit change is needed; its tools appear with it
        PCBUDDY_TOOL openSch;
        openSch.name = "open_schematic";
        openSch.description = "Open the schematic editor for this project, so the schematic tools become available. "
                              "Call it before changing the circuit when the schematic tools are missing.";
        openSch.inputSchema = nlohmann::json::parse( R"({"type":"object","properties":{}})" );
        openSch.domain = TOOL_DOMAIN::PCB;
        openSch.run = [this]( const nlohmann::json& ) -> nlohmann::json
        {
            m_frame->GetToolManager()->RunAction( PCB_ACTIONS::showEeschema );

            if( !m_session->Tools().Find( "get_schematic_summary" ) )
                throw TOOL_ERROR( "The schematic editor did not open; ask the user to open it." );

            return { { "opened", true } };
        };
        m_session->Tools().Register( std::move( openSch ) );

        // Every editor on the project shows the one conversation
        m_subscription = m_session->Subscribe(
                [this, alive = std::weak_ptr<int>( m_alive )]( const nlohmann::json& aEvent )
                {
                    m_frame->CallAfter(
                            [this, aEvent, alive]()
                            {
                                if( !alive.expired() )
                                    show( aEvent );
                            } );
                } );

        UNDO_ACCESS undo{ [this]() { return static_cast<size_t>( m_frame->GetUndoCommandCount() ); },
                          [this]( size_t aIndex )
                          { return std::string( m_frame->GetUndoCommandDescription( static_cast<int>( aIndex ) ).ToUTF8() ); },
                          [this]() { m_frame->GetToolManager()->RunAction( ACTIONS::undo ); } };

        m_review = std::make_unique<PCB_REVIEW>(
                *m_frame->GetBoard(), [this]() { return std::make_unique<BOARD_COMMIT>( m_frame ); }, undo,
                [this]( const KIID& aId )
                {
                    if( BOARD_ITEM* item = m_frame->GetBoard()->ResolveItem( aId, true ) )
                        m_frame->FocusOnItem( item );
                } );

        // Opened mid-run (the agent opening the board, say): the run's "user" event was missed, so join it now
        m_frame->CallAfter(
                [this, alive = std::weak_ptr<int>( m_alive )]()
                {
                    if( alive.expired() || m_running || m_foreign || m_session->RunOwner() == this )
                        return;

                    if( std::optional<AGENT_MODE> run = m_session->ActiveRun() )
                    {
                        m_foreign = true;
                        beginRun( *run );
                        m_changed();
                    }
                } );
    }

    ~PCBUDDY_HOST() { Shutdown(); }

    /// Start a run; false with a reason in aWhy when it cannot start.
    bool Start( const std::string& aTyped, AGENT_MODE aMode, wxString& aWhy,
                const std::vector<AGENT_IMAGE>& aImages = {} )
    {
        // The agent also sees what the person has selected, as with a selection in a code editor
        const std::string aText = m_session->ExpandPrompt( aTyped ) + selectionText( m_frame )
                                  + PcbMentionContext( *m_frame->GetBoard(), aTyped, projectDir( m_frame ) )
                                  + m_session->Feedback();

        if( Running() )
        {
            aWhy = _( "A run is already in progress." );
            return false;
        }

        // Pending Manual changes stay open and the new run adds to them; only another mode cannot share them
        if( m_review->Active() && aMode != AGENT_MODE::MANUAL )
        {
            aWhy = _( "Accept or reject the pending changes first." );
            return false;
        }

        if( !ensureAgent( aWhy ) )
            return false;

        join();
        m_session->ResetDispatchers();
        beginRun( aMode );
        m_session->ClearFeedback();

        m_runStart = m_session->Agent().Messages().size();
        m_hasRun = true;
        m_session->Approval().Reset();
        m_session->SetRunOwner( this );
        m_running = true;
        m_worker = std::thread(
                [this, aText, aMode, aImages, alive = std::weak_ptr<int>( m_alive )]()
                {
                    m_session->Agent().Run( aText, aMode, aImages );
                    m_running = false;
                    m_frame->CallAfter(
                            [this, alive]()
                            {
                                if( !alive.expired() )
                                    m_changed();
                            } );
                } );
        return true;
    }

    void Stop()
    {
        if( m_session->HasAgent() )
            m_session->Agent().Stop();

        m_session->Approval().Cancel();
        m_session->CancelDispatchers();
    }

    bool HasSim() const { return m_sim.copper || m_sim.heat; }

    /// Called on the UI thread when a simulation arrives or goes, so the chat's bar can follow
    void OnSim( std::function<void()> aChanged ) { m_onSim = std::move( aChanged ); }

    /// The simulation bar's content: its title and the seconds of each warm-up frame; null with no simulation
    nlohmann::json SimBar() const
    {
        if( m_sim.busy )
            return { { "title", m_sim.heat ? "Board temperature" : "Copper current density" }, { "busy", true } };

        if( m_sim.heat )
        {
            return { { "title", "Board temperature" }, { "total", m_sim.heat->warmup.empty() ? 0.0 : m_sim.heat->warmup.back().seconds } };
        }

        if( m_sim.copper )
            return { { "title", "Copper current density" } };

        return nullptr;
    }

    /// Show the bar as "rendering", then draw once the web view has had a turn to paint it
    void drawBusy()
    {
        m_sim.busy = true;
        if( m_onSim )
            m_onSim();

        m_deferred = [this]()
        {
            m_sim.busy = false;
            drawSim();
            if( m_onSim )
                m_onSim();
        };
        m_defer.StartOnce( 300 );
    }

    void CloseSim()
    {
        RemoveSimOverlay( m_frame->GetCanvas(), m_sim.tip );
        RemoveSimOverlay( m_frame->GetCanvas(), m_sim.map );
        m_sim = SIM_STATE();

        if( m_onSim )
            m_onSim();
    }

    /// Show the board as it is aSeconds into the warm-up, blended linearly between the stored steps
    void SetSimTime( double aSeconds )
    {
        if( !m_sim.heat || m_sim.heat->warmup.empty() )
            return;

        const std::vector<HEAT_FRAME>& w = m_sim.heat->warmup;
        size_t                          hi = 0;

        while( hi + 1 < w.size() && w[hi].seconds < aSeconds )
            ++hi;

        const size_t n = w[hi].tempC.size();
        const double t0 = hi ? w[hi - 1].seconds : 0.0;
        const double f = std::clamp( ( aSeconds - t0 ) / std::max( 1e-9, w[hi].seconds - t0 ), 0.0, 1.0 );

        m_sim.blend.resize( n );

        for( size_t k = 0; k < n; ++k )
        {
            const float from = hi ? w[hi - 1].tempC[k] : float( m_sim.ambientC );
            m_sim.blend[k] = from + float( f ) * ( w[hi].tempC[k] - from );
        }

        drawSim();
    }

    const std::vector<float>* simTemps() const { return m_sim.blend.empty() ? nullptr : &m_sim.blend; }

    void drawSim()
    {
        EDA_DRAW_PANEL_GAL* canvas = m_frame->GetCanvas();

        SIM_OVERLAY old = m_sim.map;

        m_sim.map.reset();

        if( m_sim.heat )
        {
            m_sim.map = DrawHeatMap( canvas, *m_sim.heat, m_sim.ambientC, m_sim.layer, simTemps() );
        }
        else if( m_sim.copper )
        {
            double top = 0;

            m_sim.map = DrawCopperMap( canvas, *m_sim.copper, true, m_sim.layer, top );
        }

        RemoveSimOverlay( canvas, old, true );
    }

    /// What is under the mouse, drawn beside the cursor
    void pollMouse()
    {
        EDA_DRAW_PANEL_GAL* canvas = m_frame->GetCanvas();
        VECTOR2D screen = canvas->GetView()->ToScreen( canvas->GetViewControls()->GetRawCursorPosition( false ) );
        wxPoint  mouse( KiROUND( screen.x ), KiROUND( screen.y ) );

        if( !m_sim.map || !canvas->IsShownOnScreen() )
        {
            m_lastMouse = wxPoint( -1, -1 );
            RemoveSimOverlay( canvas, m_sim.tip );
            return;
        }

        const double scale = canvas->GetView()->GetScale();

        if( mouse == m_lastMouse && scale == m_lastScale )
            return;

        m_lastMouse = mouse;
        m_lastScale = scale;
        VECTOR2D at = canvas->GetView()->ToWorld( VECTOR2D( mouse.x, mouse.y ) );
        VECTOR2I pos( KiROUND( at.x ), KiROUND( at.y ) );
        std::vector<wxString> lines;

        if( m_sim.heat )
        {
            double c = 0;

            if( HeatAt( *m_sim.heat, m_sim.layer, pos, c, simTemps() ) )
            {
                lines.push_back( wxString::Format( wxS( "%.1f \u00B0C" ), c ) );

                for( const HEAT_PART& part : m_sim.heat->parts )
                {
                    FOOTPRINT* fp = m_frame->GetBoard()->FindFootprintByReference( wxString::FromUTF8( part.ref ) );

                    if( !fp || !fp->GetBoundingBox( false ).Contains( pos ) )
                        continue;

                    lines.push_back( wxString::Format( wxS( "%s  %.2f W" ), wxString::FromUTF8( part.ref ), part.watts ) );
                    lines.push_back( wxString::Format( wxS( "board %.1f-%.1f \u00B0C" ), part.boardC[0], part.boardC[1] ) );

                    if( part.rthJb >= 0 )
                        lines.push_back( wxString::Format( wxS( "junction %.1f-%.1f \u00B0C" ), part.junctionC[0], part.junctionC[1] ) );

                    break;
                }
            }
        }
        else if( const COPPER_PIECE* p = CopperAt( *m_sim.copper, m_sim.layer, pos ) )
        {
            lines.push_back( wxString::Format( wxS( "%.2f A/mm2" ), p->density ) );
            lines.push_back( wxString::Format( wxS( "%.1f mV drop" ), p->drop * 1000 ) );
        }

        SIM_OVERLAY old = m_sim.tip;

        m_sim.tip.reset();

        if( !lines.empty() )
            m_sim.tip = DrawTip( canvas, pos, lines );

        RemoveSimOverlay( canvas, old, true );
    }

    void Shutdown()
    {
        // Only this editor's own run: another editor's run may be the caller (update_pcb_from_schematic
        // opens this board from inside its tool job), and cancelling it here deadlocks on that job
        if( m_running )
            Stop();

        join();

        // This editor leaves the session; the agent and the other editor's tools stay
        m_poll.Stop();
        m_defer.Stop();
        RemoveSimOverlay( m_frame->GetCanvas(), m_sim.tip );
        RemoveSimOverlay( m_frame->GetCanvas(), m_sim.map );
        m_session->Unsubscribe( m_subscription );
        m_session->ClearDispatcher( &m_dispatcher );
        m_session->Tools().Unregister( TOOL_DOMAIN::PCB );
        RegisterDatasheetTools( m_session->Tools(), std::string( m_frame->Prj().GetProjectPath().ToUTF8() ) );

        m_review->SetAgentEditing( true );

        // The restored items only reach the board and the view when the commit is pushed
        BOARD_COMMIT undo( m_frame );
        m_proposal.RejectAll( undo );
        undo.Push( wxS( "PCBuddy reject" ), SKIP_UNDO );
    }

    /// Answer the agent's open question (Allow once or Skip).
    void Answer( bool aYes ) { m_session->Approval().Answer( aYes ); }

    /// A finished run can be rewound: the chat goes back to before its message.
    bool CanRestore() const { return m_hasRun && !m_running; }
    AGENT_MODE LastMode() const { return m_mode; }

    void Rewind()
    {
        m_session->RewindChat( m_runStart );
        m_hasRun = false;
    }

    bool Running() const { return m_running || m_foreign; }
    PCB_REVIEW& Review() { return *m_review; }

    /// The run changed something, so there is something to accept or reject.
    bool HasChanges() const { return !m_proposal.Empty(); }
    std::vector<std::pair<std::string, std::string>> ChangeList() const { return m_proposal.Summary(); }

    /// Tell the agent, with its next message, which of its changes the user turned down (all when aIds
    /// is empty).
    void NoteTurnedDown( const std::string& aHow, const std::vector<std::string>& aIds = {} )
    {
        std::string what;
        int         shown = 0;

        for( const auto& [id, label] : ChangeList() )
        {
            if( aIds.empty() || std::find( aIds.begin(), aIds.end(), id ) != aIds.end() )
            {
                if( shown++ < 15 )
                    what += ( what.empty() ? ": " : "; " ) + label;
            }
        }

        m_session->NoteFeedback( aHow + what );
    }
    PROPOSAL& Proposal() { return m_proposal; }

    /// Auto: undo the whole run, asking first when the user edited since.
    PCB_REVIEW::REVERT_RESULT Revert( bool aForce )
    {
        PCB_REVIEW::REVERT_RESULT r = m_review->RevertRun( aForce );

        // Board settings are not on KiCad's undo list; the run's checkpoint puts them back
        if( !r.needsConfirm )
        {
            int settings = m_runSettings.RestoreAll();

            if( settings )
                m_frame->OnModify();

            r.undone += settings;
        }

        return r;
    }

    /// The run is over: drop the commit so the next one is fresh.
    void Reset() { m_commit.reset(); }

private:
    bool ensureAgent( wxString& aWhy )
    {
        // The picked provider and model may have changed since the last run
        std::unique_ptr<LLM_BACKEND> backend = PCBuddyMakeBackend( aWhy );

        if( !backend )
            return false;

        if( m_session->HasAgent() )
        {
            m_session->SetBackend( std::move( backend ) );
            m_session->Agent().SetAutoCompact( PCBuddyAutoCompact() );
            return true;
        }

        std::filesystem::path chatFile = m_session->ActiveChatFile();

        std::string prompt = loadPrompt();

        if( std::string rules = m_session->ProjectRules(); !rules.empty() )
            prompt += "\n\n# Project rules (from PCBUDDY.md)\n\n" + rules;

        if( std::string lessons = LoadLessons( projectDir( m_frame ), GlobalLessonsFile() ); !lessons.empty() )
            prompt += "\n\n# Lessons from your earlier mistakes\n\n" + lessons;

        std::string warning = m_session->CreateAgent( std::move( backend ), prompt, chatFile );
        m_session->Agent().SetAutoCompact( PCBuddyAutoCompact() );

        if( !warning.empty() )
            m_log( PCBUDDY_CHAT_VIEW::NOTE, wxString::FromUTF8( warning ) );
        return true;
    }

    /// system.md from the stock data folder (pcbuddy/), or where PCBUDDY_PROMPTS_DIR points.
    static std::string loadPrompt()
    {
        std::vector<wxString> dirs;

        if( const char* env = std::getenv( "PCBUDDY_PROMPTS_DIR" ) )
            dirs.push_back( wxString::FromUTF8( env ) );

        dirs.push_back( PATHS::GetStockDataPath() + wxS( "/pcbuddy" ) );

        for( const wxString& dir : dirs )
        {
            std::ifstream in( std::filesystem::path( ( dir + wxS( "/system.md" ) ).ToStdWstring() ) );

            if( in )
            {
                std::stringstream text;
                text << in.rdbuf();
                return text.str();
            }
        }

        return std::string();
    }

    /// What a run needs from this editor before its first edit: the mode and, in Manual, the proposal.
    void beginRun( AGENT_MODE aMode )
    {
        m_mode = aMode;
        m_edit.proposal = aMode == AGENT_MODE::MANUAL ? &m_proposal : nullptr;

        // An earlier Auto run's settings changes are kept; this run starts its own checkpoint
        m_runSettings.Clear();
        m_edit.settings = aMode == AGENT_MODE::MANUAL ? &m_proposal.Settings()
                          : aMode == AGENT_MODE::AUTO ? &m_runSettings
                                                      : nullptr;

        if( aMode == AGENT_MODE::MANUAL )
        {
            if( !m_review->Active() )
                m_review->Begin( m_proposal );
        }
        else if( aMode == AGENT_MODE::AUTO )
        {
            m_review->BeginRun( ++m_run );
        }
    }

    void push()
    {
        if( !m_commit )
            return;

        if( m_mode == AGENT_MODE::AUTO )
        {
            m_commit->Push( wxString::Format( wxS( "PCBuddy run %d" ), m_run ) );
        }
        else
        {
            m_review->RecordStaged( *m_commit );

            // Manual: the proposal holds the change until Accept; the board change itself is not undoable.
            // The push is the agent's own, so the review must not read it as a hand edit.
            m_review->SetAgentEditing( true );
            m_commit->Push( wxS( "PCBuddy proposal" ), SKIP_UNDO );
            m_review->SetAgentEditing( false );
        }

        m_commit.reset();
        m_frame->GetCanvas()->Refresh();
    }

    void show( const nlohmann::json& aEvent )
    {
        std::string type = aEvent.value( "type", "" );

        // Another editor started this run: join it, so this editor's edits are reviewed like its own
        if( type == "user" && !m_running && !m_foreign && m_session->RunOwner() != this )
        {
            m_foreign = true;
            beginRun( static_cast<AGENT_MODE>( aEvent.value( "mode", 0 ) ) );
            m_changed();
        }
        else if( m_foreign && ( type == "done" || type == "stopped" || type == "error" ) )
        {
            m_foreign = false;
            m_changed();
        }

        if( type == "text" )
            m_log( PCBUDDY_CHAT_VIEW::TEXT, wxString::FromUTF8( aEvent.value( "delta", "" ) ) );
        else if( type == "tool_call" )
        {
            m_log( PCBUDDY_CHAT_VIEW::TOOL, wxString::FromUTF8( aEvent.value( "name", "" ) ) );
            m_log( PCBUDDY_CHAT_VIEW::LIVE, PCBUDDY_CHAT_VIEW::ToolStatus( aEvent ) );
        }
        else if( type == "thinking" && !aEvent.value( "line", "" ).empty() )
            m_log( PCBUDDY_CHAT_VIEW::LIVE, wxString::FromUTF8( aEvent.value( "line", "" ) ) );
        else if( type == "tool_result" )
        {
            if( !aEvent.value( "ok", true ) )
                m_log( PCBUDDY_CHAT_VIEW::FAIL, wxEmptyString );

            m_log( PCBUDDY_CHAT_VIEW::LIVE, wxEmptyString ); // back to thinking
            m_changed();                                  // the review list, live while the run goes on
        }
        else if( type == "error" )
            m_log( PCBUDDY_CHAT_VIEW::ERR, wxString::FromUTF8( aEvent.value( "message", "" ) ) );
        else if( type == "stopped" )
            m_log( PCBUDDY_CHAT_VIEW::NOTE, _( "Stopped." ) );
        else if( type == "notice" )
            m_log( PCBUDDY_CHAT_VIEW::NOTE, wxString::FromUTF8( aEvent.value( "text", "" ) ) );
        else if( type == "ask" )
        {
            wxString detail = wxString::FromUTF8( aEvent.value( "input", nlohmann::json::object() ).dump( -1, ' ', false, nlohmann::json::error_handler_t::replace ) );
            m_log( PCBUDDY_CHAT_VIEW::ASK, wxString::FromUTF8( aEvent.value( "name", "" ) ) + wxS( "\n" ) + detail.Left( 600 ) );
        }
        else if( type == "done" )
        {
            m_log( PCBUDDY_CHAT_VIEW::END, wxEmptyString );
        }
        else if( type == "usage" )
        {
            // What the next request will carry: this one's input and its reply
            const nlohmann::json usage = aEvent.value( "usage", nlohmann::json::object() );
            long used = usage.value( "input_tokens", 0 ) + usage.value( "cache_read_input_tokens", 0 )
                        + usage.value( "cache_creation_input_tokens", 0 ) + usage.value( "output_tokens", 0 );

            if( used > 0 )
            {
                wxString report = wxString::Format( wxS( "%ld/%ld/%ld" ), used, aEvent.value( "window", 0L ),
                                                    aEvent.value( "compact_at", 0L ) );
                m_session->SaveUsage( report.ToStdString() );
                m_log( PCBUDDY_CHAT_VIEW::USAGE, report );
            }
        }
    }

    void join()
    {
        if( m_worker.joinable() )
            m_worker.join();
    }

    PCB_EDIT_FRAME*                m_frame;
    LOG                            m_log;
    std::function<void()>          m_changed;
    FRAME_DISPATCHER               m_dispatcher;
    PROPOSAL                       m_proposal;
    std::shared_ptr<PCBUDDY_SESSION> m_session;
    int                            m_subscription = 0;

    /// Expires with the host, so a CallAfter queued before a board or schematic swap does nothing
    std::shared_ptr<int>           m_alive = std::make_shared<int>( 0 );
    PCB_EDIT_SESSION               m_edit;
    SETTINGS_CHECKPOINT            m_runSettings; ///< the latest Auto run's settings changes, for undoing the run
    ROUTING_SESSION                m_routing;
    SIM_STATE                      m_sim; ///< the simulation the agent last ran
    std::function<void()>          m_onSim;
    wxPoint                        m_lastMouse;
    double                         m_lastScale = 0;
    POLL_TIMER                     m_poll{ [this]() { pollMouse(); } };
    std::function<void()>          m_deferred;
    POLL_TIMER                     m_defer{ [this]()
                                            {
                                                auto f = std::move( m_deferred );
                                                m_deferred = nullptr;

                                                if( f )
                                                    f();
                                            } };
    OUTPUT_SESSION                 m_output;
    std::unique_ptr<BOARD_COMMIT>  m_commit;
    std::unique_ptr<PCB_REVIEW>    m_review;
    std::thread                    m_worker;
    std::atomic<bool>              m_running{ false };
    bool                           m_foreign = false; ///< a run started from the other editor is in progress
    AGENT_MODE                     m_mode = AGENT_MODE::PLAN;
    size_t                         m_runStart = 0; ///< messages in the chat before the latest run
    bool                           m_hasRun = false;
    int                            m_run = 0;
};


namespace
{
/// What is selected, in a few words for the indicator above the prompt box
wxString selectionSummary( PCB_EDIT_FRAME* aFrame )
{
    auto* tool = aFrame->GetToolManager()->GetTool<PCB_SELECTION_TOOL>();

    if( !tool || tool->GetSelection().Empty() )
        return wxString();

    const PCB_SELECTION& selection = tool->GetSelection();

    if( selection.GetSize() > 1 )
        return wxString::Format( _( "%d items" ), static_cast<int>( selection.GetSize() ) );

    BOARD_ITEM* item = dynamic_cast<BOARD_ITEM*>( selection.Front() );

    if( !item )
        return wxString();

    if( FOOTPRINT* fp = dynamic_cast<FOOTPRINT*>( item ) )
        return fp->GetReference() + wxS( " " ) + fp->GetValue();

    if( PAD* pad = dynamic_cast<PAD*>( item ) )
        return pad->GetParentFootprint()->GetReference() + wxS( "." ) + pad->GetNumber();

    if( BOARD_CONNECTED_ITEM* c = dynamic_cast<BOARD_CONNECTED_ITEM*>( item ) )
    {
        wxString net = c->GetNetname();
        return net.IsEmpty() ? item->GetClass() : item->GetClass() + wxS( " " ) + net;
    }

    return item->GetClass();
}


/// What is selected in the editor, worded for the agent; empty when nothing is.
std::string selectionText( PCB_EDIT_FRAME* aFrame )
{
    auto* tool = aFrame->GetToolManager()->GetTool<PCB_SELECTION_TOOL>();

    if( !tool || tool->GetSelection().Empty() )
        return std::string();

    auto utf8 = []( const wxString& aText ) { return std::string( aText.ToUTF8() ); };
    auto mm = []( int aIU ) { return wxString::Format( wxS( "%.3f" ), pcbIUScale.IUTomm( aIU ) ).ToStdString(); };

    const PCB_SELECTION& selection = tool->GetSelection();
    std::string          out = std::string( CHAT_STORE::SELECTION_MARKER )
                      + " The person has these items selected in the PCB editor (positions in mm); "
                        "use the ids with the tools:\n";
    int shown = 0;

    for( EDA_ITEM* e : selection )
    {
        BOARD_ITEM* item = dynamic_cast<BOARD_ITEM*>( e );

        if( !item )
            continue;

        if( ++shown > 25 )
        {
            out += "- and " + std::to_string( selection.GetSize() - 25 ) + " more\n";
            break;
        }

        out += "- " + utf8( item->GetClass() ) + " id=" + item->m_Uuid.AsStdString();

        if( FOOTPRINT* fp = dynamic_cast<FOOTPRINT*>( item ) )
            out += " ref=" + utf8( fp->GetReference() ) + " value=" + utf8( fp->GetValue() );
        else if( PAD* pad = dynamic_cast<PAD*>( item ) )
            out += " pad=" + utf8( pad->GetParentFootprint()->GetReference() + wxS( "." ) + pad->GetNumber() )
                   + " net=" + utf8( pad->GetNetname() );
        else if( BOARD_CONNECTED_ITEM* c = dynamic_cast<BOARD_CONNECTED_ITEM*>( item ) )
            out += " net=" + utf8( c->GetNetname() );

        out += " at (" + mm( item->GetPosition().x ) + ", " + mm( item->GetPosition().y ) + ") layer="
               + utf8( item->GetLayerName() ) + "\n";
    }

    return out;
}


/// The project's shared session, keeping its chats in <project>/.pcbuddy/chats
std::shared_ptr<PCBUDDY_SESSION> sessionOf( PCB_EDIT_FRAME* aFrame )
{
    std::string path( aFrame->Prj().GetProjectPath().ToUTF8() );
    auto        session = PCBUDDY_SESSION::Get( path );

    // Before a project loads there is no folder to keep chats in
    if( !path.empty() )
    {
        session->UseChats( std::filesystem::path( path ) / ".pcbuddy" );
        session->UseMcp( std::filesystem::path( path ) / ".pcbuddy" );
    }

    return session;
}
} // namespace


PCBUDDY_PANEL::PCBUDDY_PANEL( PCB_EDIT_FRAME* aFrame ) :
        wxPanel( aFrame ),
        m_frame( aFrame )
{
    Attach();

    m_log = new PCBUDDY_CHAT_VIEW( this );
    m_log->SetHandler( [this]( const wxString& aAction, const wxString& aArg ) { onAction( aAction, aArg ); } );
    m_log->SetSelectionProvider( [this]() { return selectionSummary( m_frame ); } );
    m_log->SetMentionProvider( [this]() { return PcbMentions( *m_frame->GetBoard(), projectDir( m_frame ) ); } );

    auto* root = new wxBoxSizer( wxVERTICAL );
    root->Add( m_log, 1, wxEXPAND );

    SetSizer( root );

    // Show the conversation this project left off with, in the mode it was last in
    nlohmann::json messages = CHAT_STORE::Load( sessionOf( m_frame )->ActiveChatFile() );
    m_log->ShowTranscript( messages );

    m_log->ShowUsage( *sessionOf( m_frame ) );

    if( int mode = CHAT_STORE::LastMode( messages ); mode >= 0 )
        m_mode = mode;

    m_rfWatch = std::make_unique<POLL_TIMER>( [this]() { wakeOnRf(); } );
    m_rfWatch->Start( 3000 );

    updateButtons();
}


PCBUDDY_PANEL::~PCBUDDY_PANEL()
{
    Shutdown();
}


void PCBUDDY_PANEL::append( const wxString& aText )
{
    m_log->Add( PCBUDDY_CHAT_VIEW::NOTE, aText );
}


bool PCBUDDY_PANEL::ReviewActive() const
{
    return m_host && m_host->Review().Active();
}


void PCBUDDY_PANEL::updateButtons()
{
    bool running = m_host && m_host->Running();

    // A finished run that changed nothing leaves nothing to review; close it so the next message can start
    if( m_host && !running && m_host->Review().Active() && !m_host->HasChanges() )
    {
        m_host->Review().Reject();
        m_host->Reset();
    }

    bool review = m_host && m_host->Review().Active();

    m_log->SetState( running, review, m_host ? m_host->ChangeList() : std::vector<std::pair<std::string, std::string>>(), m_mode >= 2, m_mode, PCBuddyModelLabel(), m_host && m_host->CanRestore(), queued() );
}


void PCBUDDY_PANEL::onAction( const wxString& aAction, const wxString& aArg )
{
    if( !m_host )
        return;

    if( aAction == wxS( "send" ) )
    {
        onSend( aArg );
    }
    else if( aAction == wxS( "stop" ) )
    {
        onStop();
    }
    else if( aAction == wxS( "accept" ) )
    {
        Resolve( true );
    }
    else if( aAction == wxS( "reject" ) )
    {
        Resolve( false );
    }
    else if( aAction == wxS( "simclose" ) )
    {
        m_host->CloseSim();
    }
    else if( aAction == wxS( "simframe" ) )
    {
        double s = -1;

        if( aArg.ToCDouble( &s ) )
            m_host->SetSimTime( s );
    }
    else if( aAction == wxS( "revert" ) )
    {
        onRevert();
    }
    else if( aAction == wxS( "qsend" ) || aAction == wxS( "qdel" ) )
    {
        long i = -1;

        if( !aArg.ToLong( &i ) || i < 0 || i >= static_cast<long>( m_queue.size() ) )
            return;

        auto item = std::move( m_queue[i] );
        m_queue.erase( m_queue.begin() + i );

        // Sending one now puts it first and stops the current run; the run's end starts it
        if( aAction == wxS( "qsend" ) )
        {
            m_queue.push_front( std::move( item ) );

            if( m_host->Running() )
                m_host->Stop();
            else
                startQueued();
        }

        updateButtons();
    }
    else if( aAction == wxS( "allow" ) || aAction == wxS( "skip" ) )
    {
        m_host->Answer( aAction == wxS( "allow" ) );
    }
    else if( aAction == wxS( "restore" ) )
    {
        restore();
    }
    else if( aAction == wxS( "keep" ) || aAction == wxS( "undo" ) )
    {
        if( m_host->Review().Active() )
        {
            // A row that stands for several identical changes carries their ids, comma separated
            wxStringTokenizer ids( aArg, wxS( "," ) );

            if( aAction == wxS( "undo" ) )
            {
                std::vector<std::string> undone;

                for( wxStringTokenizer t( aArg, wxS( "," ) ); t.HasMoreTokens(); )
                    undone.push_back( t.GetNextToken().ToStdString() );

                m_host->NoteTurnedDown( "The user undid some of your changes", undone );
            }

            while( ids.HasMoreTokens() )
            {
                KIID id( ids.GetNextToken() );

                if( aAction == wxS( "keep" ) )
                    m_host->Review().Keep( id );
                else
                    m_host->Review().Undo( id );
            }

            m_frame->GetCanvas()->Refresh();
            updateButtons();
        }
    }
    else if( aAction == wxS( "mode" ) )
    {
        long mode = 1;

        if( aArg.ToLong( &mode ) && mode >= 0 && mode <= 3
            && ( mode != 3 || m_mode == 3 || PCBuddyAllowYolo( this ) ) )
        {
            m_mode = static_cast<int>( mode );
        }

        updateButtons();
    }
    else if( aAction == wxS( "model" ) )
    {
        PCBuddyShowModelMenu( this );
        updateButtons();
    }
    else
    {
        m_log->HandleHistory( aAction, aArg, *sessionOf( m_frame ), m_host->Running() );

        // An opened chat comes back in the mode it was last in
        if( aAction == wxS( "open" ) && !m_host->Running() )
        {
            int mode = CHAT_STORE::LastMode( CHAT_STORE::Load( sessionOf( m_frame )->ActiveChatFile() ) );

            if( mode >= 0 )
                m_mode = mode;

            updateButtons();
        }
    }
}


void PCBUDDY_PANEL::onSend( const wxString& aText )
{
    wxString text = aText;
    text.Trim().Trim( false );

    std::vector<AGENT_IMAGE> images = m_log->TakeImages();

    if( text.IsEmpty() && images.empty() )
        return;

    // A message sent while a run is going waits its turn and starts when that run ends
    if( m_host->Running() )
    {
        m_queue.emplace_back( text, images );
        updateButtons();
        return;
    }

    // A run that cannot start gives the text back so it is not lost
    if( !start( text, images ) )
        m_log->SetInput( text );
}


bool PCBUDDY_PANEL::start( const wxString& aText, const std::vector<AGENT_IMAGE>& aImages )
{
    // YOLO (3) is Auto with scripts allowed
    static const AGENT_MODE modes[] = { AGENT_MODE::PLAN, AGENT_MODE::MANUAL, AGENT_MODE::AUTO, AGENT_MODE::AUTO };
    wxString                why;

    sessionOf( m_frame )->Tools().SetYolo( m_mode == 3 );

    if( !m_host->Start( std::string( aText.ToUTF8() ), modes[m_mode], why, aImages ) )
    {
        append( why );
        return false;
    }

    m_log->Add( PCBUDDY_CHAT_VIEW::USER, aText, aImages );

    updateButtons();
    return true;
}


void PCBUDDY_PANEL::wakeOnRf()
{
    for( const std::string& note : RfTakeFinished() )
    {
        wxString text = wxString::FromUTF8( note );

        // Like a message typed during a run: it waits for the run to end, then starts the next one
        if( m_host->Running() )
        {
            m_queue.emplace_back( text, std::vector<AGENT_IMAGE>{} );
            updateButtons();
        }
        else
        {
            start( text );
        }
    }
}


std::vector<wxString> PCBUDDY_PANEL::queued() const
{
    std::vector<wxString> texts;

    for( const auto& [text, images] : m_queue )
        texts.push_back( images.empty() ? text : text + wxString::Format( _( " (+%zu image)" ), images.size() ) );

    return texts;
}


void PCBUDDY_PANEL::startQueued()
{
    if( m_queue.empty() || m_host->Running() )
        return;

    auto [text, images] = std::move( m_queue.front() );
    m_queue.pop_front();

    if( !start( text, images ) )
        updateButtons();
}


void PCBUDDY_PANEL::onStop()
{
    // Stop means stop: messages waiting behind this run are dropped too
    m_queue.clear();
    m_host->Stop();
}


void PCBUDDY_PANEL::Resolve( bool aAccept )
{
    if( aAccept )
    {
        m_host->Review().Accept();
    }
    else
    {
        m_host->NoteTurnedDown( "The user rejected your changes" );
        m_host->Review().Reject();
    }

    m_host->Reset();
    m_frame->GetCanvas()->Refresh();
    updateButtons();
}


bool PCBUDDY_PANEL::undoRun()
{
    PCB_REVIEW::REVERT_RESULT r = m_host->Revert( false );

    if( r.needsConfirm )
    {
        if( wxMessageBox( _( "You edited the board after the run. Undo those edits too?" ), _( "Revert run" ),
                          wxYES_NO | wxICON_QUESTION, this ) != wxYES )
            return false;

        r = m_host->Revert( true );
    }

    append( wxString::Format( _( "Reverted %d change(s)." ), r.undone ) );
    m_host->NoteTurnedDown( "The user reverted your whole last run (" + std::to_string( r.undone ) + " changes)" );
    return true;
}


void PCBUDDY_PANEL::onRevert()
{
    undoRun();
}


/// Rewind to before the latest message: its unreviewed (Manual) or Auto changes are undone and the chat goes back.
void PCBUDDY_PANEL::restore()
{
    if( !m_host->CanRestore() )
        return;

    m_queue.clear();

    if( m_host->Review().Active() )
        Resolve( false );
    else if( m_host->LastMode() == AGENT_MODE::AUTO && !undoRun() )
        return;

    m_host->Rewind();
    m_log->Rewind();
    updateButtons();
}


void PCBUDDY_PANEL::Attach()
{
    // The host binds the frame's current board, so a new board needs a new host
    m_host = std::make_unique<PCBUDDY_HOST>( m_frame, [this]( PCBUDDY_CHAT_VIEW::KIND aKind, const wxString& aText ) { m_log->Add( aKind, aText ); },
                                           [this]() { updateButtons(); startQueued(); } );
    m_host->OnSim( [this]() { m_log->SetSim( m_host->SimBar() ); } );
}


void PCBUDDY_PANEL::Shutdown()
{
    // Before the frame deletes its board: the host joins the worker, discards an unreviewed
    // proposal and removes its board listener
    m_host.reset();
}
