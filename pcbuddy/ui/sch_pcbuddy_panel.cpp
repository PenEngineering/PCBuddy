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


#include <wx/tokenzr.h>

#include <pcbuddy/ui/sch_pcbuddy_panel.h>

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <tuple>

#include <sch_commit.h>
#include <sch_edit_frame.h>
#include <sch_symbol.h>
#include <tool/tool_manager.h>
#include <tools/sch_selection_tool.h>
#include <sch_painter.h>
#include <view/view.h>

#include <pcbuddy/agent/agent.h>
#include <pcbuddy/core/proposal.h>
#include <pcbuddy/core/chat_store.h>
#include <pcbuddy/core/pcbuddy_session.h>
#include <pcbuddy/editor/frame_dispatcher.h>
#include <pcbuddy/ui/chat_view.h>
#include <pcbuddy/core/provider_store.h>
#include <pcbuddy/ui/model_picker.h>
#include <pcbuddy/ui/mentions.h>
#include <pcbuddy/sch/sch_review.h>
#include <pcbuddy/sch/sch_edit_tools.h>
#include <pcbuddy/sch/sch_structure_tools.h>
#include <pcbuddy/sch/sch_library_tools.h>
#include <pcbuddy/sch/sch_part_tools.h>
#include <pcbuddy/sch/sch_view_tools.h>
#include <pcbuddy/sch/sch_sim_tools.h>
#include <pcbuddy/core/sourcing_tools.h>
#include <pcbuddy/core/digikey_tools.h>
#include <pcbuddy/core/web_tools.h>
#include <pcbuddy/core/datasheet_tools.h>
#include <pcbuddy/sch/sch_tools.h>

#include <wx/button.h>
#include <wx/choice.h>
#include <wx/sizer.h>
#include <wx/stattext.h>
#include <paths.h>
#include <wx/textctrl.h>

#include <atomic>
#include <thread>


namespace
{
std::string selectionText( SCH_EDIT_FRAME* aFrame );
std::shared_ptr<PCBUDDY_SESSION> sessionOf( SCH_EDIT_FRAME* aFrame );

/// The project folder, which holds .pcbuddy
std::filesystem::path projectDir( SCH_EDIT_FRAME* aFrame )
{
    return std::filesystem::path( std::string( aFrame->Prj().GetProjectPath().ToUTF8() ) );
}
}

/**
 * What one schematic editor needs to run the agent: the tools, the proposal under review, the
 * dispatcher onto the UI thread and the worker thread.  Owned by the panel.
 */

class SCH_PCBUDDY_HOST
{
public:
    using LOG = std::function<void( PCBUDDY_CHAT_VIEW::KIND, const wxString& )>;

    SCH_PCBUDDY_HOST( SCH_EDIT_FRAME* aFrame, LOG aLog, std::function<void()> aChanged ) :
            m_frame( aFrame ),
            m_log( std::move( aLog ) ),
            m_changed( std::move( aChanged ) ),
            m_dispatcher( aFrame ),
            m_proposal( { [this]( const KIID& aId ) -> EDA_ITEM*
                          { return m_frame->Schematic().ResolveItem( aId, nullptr, true ); },
                          []( EDA_ITEM* aLive, EDA_ITEM* aImage )
                          { static_cast<SCH_ITEM*>( aLive )->SwapItemData( static_cast<SCH_ITEM*>( aImage ) ); } } ),
            m_session( sessionOf( aFrame ) )
    {
        m_edit.schematic = &m_frame->Schematic();
        m_edit.loadLibSymbol = [this]( const LIB_ID& aId ) -> const LIB_SYMBOL*
        { return m_frame->GetLibSymbol( aId, true ); };

        m_edit.updatePcb = [this]() -> std::string
        {
            if( m_mode != AGENT_MODE::AUTO )
            {
                m_frame->OnUpdatePCB();
                return "";
            }

            std::string report;
            m_frame->OnUpdatePCB( &report );
            return report.empty() ? std::string( "no changes" ) : report;
        };

        // The item goes into the sheet at once so the agent can read its pins and nets.  In Manual
        // mode the proposal holds it until Accept; otherwise it joins the run's undo step.
        m_edit.addItem = [this]( SCH_ITEM* aItem, SCH_SCREEN* aScreen )
        {
            aScreen->Append( aItem );

            // An item on another sheet shows when the user opens that sheet
            if( aScreen == m_frame->GetScreen() )
                m_frame->GetCanvas()->GetView()->Add( aItem );

            if( m_mode == AGENT_MODE::MANUAL )
                m_proposal.Record( aItem, CHT_ADD, wxS( "agent" ) );
            else
                m_runItems.push_back( { aItem, aScreen } );
        };

        // Changes to items already in the sheet: Manual records them in the proposal (the tools do that);
        // Auto stages them in the run's commit
        m_edit.modifyItem = [this]( SCH_ITEM* aItem, SCH_SCREEN* aScreen, const std::function<void()>& aApply )
        {
            bool track = m_mode == AGENT_MODE::AUTO && !runTouched( aItem );
            SCH_ITEM* before = track ? static_cast<SCH_ITEM*>( aItem->Clone() ) : nullptr;

            aApply();
            m_frame->GetCanvas()->GetView()->Update( aItem );

            if( track )
                m_runChanged.push_back( { aItem, before, aScreen } );
        };

        m_edit.removeItem = [this]( SCH_ITEM* aItem, SCH_SCREEN* aScreen )
        {
            aScreen->Remove( aItem );
            m_frame->GetCanvas()->GetView()->Remove( aItem );

            bool added = std::any_of( m_runItems.begin(), m_runItems.end(),
                                      [aItem]( const auto& aEntry ) { return aEntry.first == aItem; } );

            if( m_mode == AGENT_MODE::AUTO && !added )
            {
                // The removal is the run's change to this item; undo restores its state as it is now
                for( auto& [item, before, screen] : m_runChanged )
                {
                    if( item == aItem )
                        delete before;
                }

                std::erase_if( m_runChanged, [aItem]( const auto& aEntry ) { return std::get<0>( aEntry ) == aItem; } );
                m_runRemoved.push_back( { aItem, aScreen } );
            }
            else
            {
                m_discarded.emplace_back( aItem ); // the proposal or the run's own addition holds what is needed
            }

            std::erase_if( m_runItems, [aItem]( const auto& aEntry ) { return aEntry.first == aItem; } );
        };

        RegisterSchTools( m_session->Tools(), m_edit );
        RegisterSchEditTools( m_session->Tools(), m_edit );
        RegisterSchStructureTools( m_session->Tools(), m_edit );
        RegisterSchLibraryTools( m_session->Tools(), m_edit );
        RegisterSchPartTools( m_session->Tools(), m_edit );
        RegisterSchViewTools( m_session->Tools(), m_edit );
        RegisterSchSimTools( m_session->Tools(), m_edit );
        RegisterSourcingTools( m_session->Tools() );
        RegisterWebTools( m_session->Tools() );

        // DigiKey needs the user's own API application; without its keys the tool is left out
        if( DIGIKEY_KEYS keys = LoadDigiKeyKeys( GlobalLessonsFile().parent_path() / "digikey.json" );
            !keys.clientId.empty() )
        {
            RegisterDigiKeyTools( m_session->Tools(), keys );
        }

        RegisterLessonTools( m_session->Tools(), projectDir( m_frame ), GlobalLessonsFile() );

        // The symbol's Datasheet field; the hook is dropped again in Shutdown()
        DATASHEET_HOOKS datasheets;
        datasheets.datasheetOf = [this]( const std::string& aRef )
        {
            SCH_REFERENCE_LIST refs;
            m_frame->Schematic().Hierarchy().GetSymbols( refs, SYMBOL_FILTER_NON_POWER );

            for( size_t i = 0; i < refs.GetCount(); ++i )
            {
                if( refs[i].GetSymbol()->GetRef( &refs[i].GetSheetPath(), false ) == wxString::FromUTF8( aRef ) )
                    return std::string( refs[i].GetSymbol()->GetDatasheet().ToUTF8() );
            }

            throw TOOL_ERROR( "no symbol " + aRef );
        };
        datasheets.lcscOf = [this]( const std::string& aRef )
        {
            SCH_REFERENCE_LIST refs;
            m_frame->Schematic().Hierarchy().GetSymbols( refs, SYMBOL_FILTER_NON_POWER );

            for( size_t i = 0; i < refs.GetCount(); ++i )
            {
                if( refs[i].GetSymbol()->GetRef( &refs[i].GetSheetPath(), false ) == wxString::FromUTF8( aRef ) )
                {
                    const SCH_FIELD* field = refs[i].GetSymbol()->GetField( wxS( "LCSC" ) );
                    return field ? std::string( wxString( field->GetText() ).Trim().Trim( false ).ToUTF8() ) : std::string();
                }
            }

            return std::string();
        };
        datasheets.doclingGpu = []() { return LoadProviderSettings( PCBuddyProvidersFile() ).doclingGpu; };
        datasheets.onUi = [this]( std::function<nlohmann::json()> aFn )
        { return m_dispatcher.Run( std::move( aFn ), std::chrono::seconds( 30 ) ); };
        RegisterDatasheetTools( m_session->Tools(), std::string( m_frame->Prj().GetProjectPath().ToUTF8() ),
                                datasheets );
        m_session->SetDispatcher( TOOL_DOMAIN::SCH, &m_dispatcher );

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

        m_review = std::make_unique<SCH_REVIEW>( m_frame->Schematic(),
                                                 [this]() { return std::make_unique<SCH_COMMIT>( m_frame ); } );

        // Opened mid-run (the agent opening the schematic, say): the run's "user" event was missed, so join it now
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

    ~SCH_PCBUDDY_HOST() { Shutdown(); }

    /// Start a run; false with a reason in aWhy when it cannot start.
    bool Start( const std::string& aTyped, AGENT_MODE aMode, wxString& aWhy,
                const std::vector<AGENT_IMAGE>& aImages = {} )
    {
        // The agent also sees what the person has selected, as with a selection in a code editor
        const std::string aText = m_session->ExpandPrompt( aTyped ) + selectionText( m_frame )
                                  + SchMentionContext( m_frame->Schematic(), aTyped, projectDir( m_frame ) )
                                  + m_session->Feedback();

        if( Running() )
        {
            aWhy = _( "A run is already in progress." );
            return false;
        }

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
                                if( alive.expired() )
                                    return;

                                finishRun();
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

    void Shutdown()
    {
        // Only this editor's own run: cancelling another editor's run from inside its tool job deadlocks
        if( m_running )
            Stop();

        join();

        m_session->Unsubscribe( m_subscription );
        m_session->ClearDispatcher( &m_dispatcher );
        m_session->Tools().Unregister( TOOL_DOMAIN::SCH );
        RegisterDatasheetTools( m_session->Tools(), std::string( m_frame->Prj().GetProjectPath().ToUTF8() ) );

        // An unreviewed proposal is rejected; the removal reaches the view only through a push
        m_review->SetAgentEditing( true );
        SCH_COMMIT undo( m_frame );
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
    bool HasChanges() const { return !m_proposal.Changes().empty(); }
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
    SCH_REVIEW& Review() { return *m_review; }

private:
    /// What a run needs from this editor before its first edit: the mode and, in Manual, the proposal.
    void beginRun( AGENT_MODE aMode )
    {
        m_mode = aMode;
        m_runItems.clear();
        m_runChanged.clear();
        m_runRemoved.clear();
        m_edit.proposal = aMode == AGENT_MODE::MANUAL ? &m_proposal : nullptr;

        if( aMode == AGENT_MODE::MANUAL && !m_review->Active() )
            m_review->Begin( m_proposal );
    }

    /// Auto: the run's additions become one undo step.  Manual items wait for Accept or Reject.
    void finishRun()
    {
        if( m_mode != AGENT_MODE::AUTO || ( m_runItems.empty() && m_runChanged.empty() && m_runRemoved.empty() ) )
            return;

        SCH_COMMIT commit( m_frame );

        for( const auto& [item, screen] : m_runItems )
            commit.Added( item, screen );

        for( const auto& [item, before, screen] : m_runChanged )
            commit.Modified( item, before, screen );

        for( const auto& [item, screen] : m_runRemoved )
            commit.Removed( item, screen );

        commit.Push( wxString::Format( wxS( "PCBuddy run %d" ), ++m_run ) );
        m_runItems.clear();
        m_runChanged.clear();
        m_runRemoved.clear();
    }

    /// An item this run added or already staged a change of: a second change needs no commit entry of its own.
    bool runTouched( SCH_ITEM* aItem ) const
    {
        auto isIt = [aItem]( const auto& aEntry ) { return std::get<0>( aEntry ) == aItem; };

        return std::any_of( m_runItems.begin(), m_runItems.end(), isIt )
               || std::any_of( m_runChanged.begin(), m_runChanged.end(), isIt );
    }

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
            finishRun();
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

    SCH_EDIT_FRAME*                m_frame;
    LOG                            m_log;
    std::function<void()>          m_changed;
    FRAME_DISPATCHER               m_dispatcher;
    PROPOSAL                       m_proposal;
    std::shared_ptr<PCBUDDY_SESSION> m_session;
    int                            m_subscription = 0;

    /// Expires with the host, so a CallAfter queued before a board or schematic swap does nothing
    std::shared_ptr<int>           m_alive = std::make_shared<int>( 0 );
    SCH_EDIT_SESSION               m_edit;
    std::unique_ptr<SCH_REVIEW>    m_review;
    std::vector<std::pair<SCH_ITEM*, SCH_SCREEN*>> m_runItems;
    std::vector<std::tuple<SCH_ITEM*, SCH_ITEM*, SCH_SCREEN*>> m_runChanged; ///< item, copy before the change, screen
    std::vector<std::pair<SCH_ITEM*, SCH_SCREEN*>> m_runRemoved;
    std::vector<std::unique_ptr<SCH_ITEM>> m_discarded; ///< items the agent deleted, kept until the editor closes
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
wxString selectionSummary( SCH_EDIT_FRAME* aFrame )
{
    auto* tool = aFrame->GetToolManager()->GetTool<SCH_SELECTION_TOOL>();

    if( !tool || tool->GetSelection().Empty() )
        return wxString();

    const SCH_SELECTION& selection = tool->GetSelection();

    if( selection.GetSize() > 1 )
        return wxString::Format( _( "%d items" ), static_cast<int>( selection.GetSize() ) );

    SCH_ITEM* item = dynamic_cast<SCH_ITEM*>( selection.Front() );

    if( !item )
        return wxString();

    if( SCH_SYMBOL* sym = dynamic_cast<SCH_SYMBOL*>( item ) )
        return sym->GetRef( &aFrame->GetCurrentSheet(), false ) + wxS( " " ) + sym->GetField( FIELD_T::VALUE )->GetText();

    if( item->Type() == SCH_LABEL_T || item->Type() == SCH_GLOBAL_LABEL_T || item->Type() == SCH_HIER_LABEL_T )
        return item->GetClass() + wxS( " " ) + static_cast<SCH_TEXT*>( item )->GetText();

    return item->GetClass();
}


/// What is selected in the editor, worded for the agent; empty when nothing is.
std::string selectionText( SCH_EDIT_FRAME* aFrame )
{
    auto* tool = aFrame->GetToolManager()->GetTool<SCH_SELECTION_TOOL>();

    if( !tool || tool->GetSelection().Empty() )
        return std::string();

    auto utf8 = []( const wxString& aText ) { return std::string( aText.ToUTF8() ); };
    auto mm = []( int aIU ) { return wxString::Format( wxS( "%.2f" ), schIUScale.IUTomm( aIU ) ).ToStdString(); };

    const SCH_SELECTION& selection = tool->GetSelection();
    std::string          out = std::string( CHAT_STORE::SELECTION_MARKER )
                      + " The person has these items selected in the schematic editor (positions in mm); "
                        "symbols are named by reference:\n";
    int shown = 0;

    for( EDA_ITEM* e : selection )
    {
        SCH_ITEM* item = dynamic_cast<SCH_ITEM*>( e );

        if( !item )
            continue;

        if( ++shown > 25 )
        {
            out += "- and " + std::to_string( selection.GetSize() - 25 ) + " more\n";
            break;
        }

        out += "- " + utf8( item->GetClass() );

        if( SCH_SYMBOL* sym = dynamic_cast<SCH_SYMBOL*>( item ) )
            out += " ref=" + utf8( sym->GetRef( &aFrame->GetCurrentSheet(), false ) )
                   + " value=" + utf8( sym->GetField( FIELD_T::VALUE )->GetText() );
        else if( item->Type() == SCH_LABEL_T || item->Type() == SCH_GLOBAL_LABEL_T
                 || item->Type() == SCH_HIER_LABEL_T )
            out += " text=" + utf8( static_cast<SCH_TEXT*>( item )->GetText() );

        out += " at (" + mm( item->GetPosition().x ) + ", " + mm( item->GetPosition().y ) + ")\n";
    }

    return out;
}


/// The project's shared session, keeping its chats in <project>/.pcbuddy/chats
std::shared_ptr<PCBUDDY_SESSION> sessionOf( SCH_EDIT_FRAME* aFrame )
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


SCH_PCBUDDY_PANEL::SCH_PCBUDDY_PANEL( SCH_EDIT_FRAME* aFrame ) :
        wxPanel( aFrame ),
        m_frame( aFrame )
{
    Attach();

    m_log = new PCBUDDY_CHAT_VIEW( this );
    m_log->SetHandler( [this]( const wxString& aAction, const wxString& aArg ) { onAction( aAction, aArg ); } );
    m_log->SetSelectionProvider( [this]() { return selectionSummary( m_frame ); } );
    m_log->SetMentionProvider( [this]() { return SchMentions( m_frame->Schematic(), projectDir( m_frame ) ); } );

    auto* root = new wxBoxSizer( wxVERTICAL );
    root->Add( m_log, 1, wxEXPAND );
    SetSizer( root );

    // Show the conversation this project left off with, in the mode it was last in
    nlohmann::json messages = CHAT_STORE::Load( sessionOf( m_frame )->ActiveChatFile() );
    m_log->ShowTranscript( messages );

    m_log->ShowUsage( *sessionOf( m_frame ) );

    if( int mode = CHAT_STORE::LastMode( messages ); mode >= 0 )
        m_mode = mode;

    updateButtons();
}


SCH_PCBUDDY_PANEL::~SCH_PCBUDDY_PANEL()
{
    Shutdown();
}


void SCH_PCBUDDY_PANEL::append( const wxString& aText )
{
    m_log->Add( PCBUDDY_CHAT_VIEW::NOTE, aText );
}


void SCH_PCBUDDY_PANEL::updateButtons()
{
    if( !m_host )
        return;

    bool running = m_host->Running();

    // A Manual run that changed nothing leaves no review to show
    if( !running && m_host->Review().Active() && !m_host->HasChanges() )
    {
        m_host->Review().Reject();
    }

    bool review = m_host->Review().Active();

    m_log->SetState( running, review, m_host->ChangeList(), false, m_mode, PCBuddyModelLabel(), m_host && m_host->CanRestore(), queued() );
}


void SCH_PCBUDDY_PANEL::onAction( const wxString& aAction, const wxString& aArg )
{
    if( !m_host )
        return;

    if( aAction == wxS( "send" ) )
    {
        onSend( aArg );
    }
    else if( aAction == wxS( "stop" ) )
    {
        m_queue.clear();
        m_host->Stop();
    }
    else if( aAction == wxS( "accept" ) )
    {
        m_host->Review().Accept();
        m_frame->OnModify();
        updateButtons();
    }
    else if( aAction == wxS( "reject" ) )
    {
        m_host->NoteTurnedDown( "The user rejected your changes" );
        m_host->Review().Reject();
        m_frame->GetCanvas()->Refresh();
        updateButtons();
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
        if( !m_host->CanRestore() )
            return;

        m_queue.clear();

        if( m_host->Review().Active() )
        {
            m_host->NoteTurnedDown( "The user took back their message and rejected your changes" );
            m_host->Review().Reject();
            m_frame->GetCanvas()->Refresh();
        }
        else if( m_host->LastMode() == AGENT_MODE::AUTO )
        {
            append( _( "That run's changes stay in the schematic; use Undo to remove them." ) );
        }

        m_host->Rewind();
        m_log->Rewind();
        updateButtons();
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


void SCH_PCBUDDY_PANEL::onSend( const wxString& aText )
{
    wxString text = aText;
    text.Trim().Trim( false );

    std::vector<AGENT_IMAGE> images = m_log->TakeImages();

    if( text.IsEmpty() && images.empty() )
        return;

    // Enter during a run queues the message; it starts when the current run ends
    if( m_host->Running() )
    {
        m_queue.emplace_back( text, images );
        updateButtons();
        return;
    }

    if( !start( text, images ) )
        m_log->SetInput( text );
}


bool SCH_PCBUDDY_PANEL::start( const wxString& aText, const std::vector<AGENT_IMAGE>& aImages )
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


std::vector<wxString> SCH_PCBUDDY_PANEL::queued() const
{
    std::vector<wxString> texts;

    for( const auto& [text, images] : m_queue )
        texts.push_back( images.empty() ? text : text + wxString::Format( _( " (+%zu image)" ), images.size() ) );

    return texts;
}


void SCH_PCBUDDY_PANEL::startQueued()
{
    if( m_queue.empty() || m_host->Running() )
        return;

    auto [text, images] = std::move( m_queue.front() );
    m_queue.pop_front();
    if( !start( text, images ) )
        updateButtons();
}


void SCH_PCBUDDY_PANEL::Attach()
{
    m_host = std::make_unique<SCH_PCBUDDY_HOST>( m_frame, [this]( PCBUDDY_CHAT_VIEW::KIND aKind, const wxString& aText ) { m_log->Add( aKind, aText ); },
                                               [this]() { updateButtons(); startQueued(); } );
}


void SCH_PCBUDDY_PANEL::Shutdown()
{
    m_host.reset();
}
