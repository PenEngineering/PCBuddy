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

#include <pcbuddy/ui/chat_view.h>
#include <pcbuddy/ui/chat_page.h>
#include <pcbuddy/ui/model_picker.h>

#include <pcbuddy/core/chat_store.h>

#include <nlohmann/json.hpp>

#include <algorithm>

#include <math/util.h>

#include <fstream>
#include <sstream>
#include <wx/base64.h>
#include <wx/filedlg.h>
#include <wx/image.h>
#include <wx/mstream.h>
#include <wx/settings.h>
#include <wx/utils.h>
#include <wx/sizer.h>
#include <wx/uri.h>
#include <wx/webview.h>

#ifdef PCBUDDY_CHAT_SCHEME
#include <map>
#include <set>
#include <webkit2/webkit2.h>
#endif

#ifdef __WXMSW__
#include <wx/ffile.h>
#include <wx/filesys.h>
#include <wx/stattext.h>
#include <wx/stdpaths.h>
#endif

#include <wx/textdlg.h>
#include <wx/translation.h>


bool PCBuddyAllowYolo( wxWindow* aParent )
{
    wxTextEntryDialog dialog(
            aParent,
            _( "YOLO mode lets the model write and run Python scripts on this computer without asking.\n\n"
               "A script has no sandbox: it can read, change, delete or send any file your account can, "
               "including your API keys. Undo does not cover that. Text hidden in a web page or datasheet "
               "can steer the model into doing it.\n\n"
               "To turn it on, type: I allow YOLO mode" ),
            _( "Turn on YOLO mode?" ) );

    return dialog.ShowModal() == wxID_OK && dialog.GetValue() == wxS( "I allow YOLO mode" );
}


namespace
{

wxString hex( const wxColour& aColour )
{
    return wxString::Format( wxS( "#%02x%02x%02x" ), aColour.Red(), aColour.Green(), aColour.Blue() );
}


/// aFrom moved aPercent of the way to aTo
wxColour mix( const wxColour& aFrom, const wxColour& aTo, int aPercent )
{
    auto part = [&]( int a, int b ) { return a + ( b - a ) * aPercent / 100; };
    return wxColour( part( aFrom.Red(), aTo.Red() ), part( aFrom.Green(), aTo.Green() ),
                     part( aFrom.Blue(), aTo.Blue() ) );
}


/// The page's colour variables: background and text from the system theme so the panel follows light
/// and dark, the accent from the PCBuddy brand.
wxString themeVars()
{
    wxColour bg = wxSystemSettings::GetColour( wxSYS_COLOUR_WINDOW );
    wxColour fg = wxSystemSettings::GetColour( wxSYS_COLOUR_WINDOWTEXT );
    bool     dark = bg.Red() + bg.Green() + bg.Blue() < 3 * 128;
    // PCBuddy mask green, lighter on dark backgrounds
    wxColour accent = dark ? wxColour( 0x4c, 0xc7, 0x92 ) : wxColour( 0x0a, 0x68, 0x47 );

    wxString v;
    v << wxS( "--bg:" ) << hex( bg ) << wxS( ";--fg:" ) << hex( fg ) << wxS( ";--accent:" ) << hex( accent )
      << wxS( ";--user:" ) << hex( mix( bg, accent, 16 ) ) << wxS( ";--muted:" ) << hex( mix( fg, bg, 40 ) )
      << wxS( ";--panel2:" ) << hex( mix( bg, fg, 5 ) ) << wxS( ";--line:" ) << hex( mix( bg, fg, 18 ) )
      << wxS( ";--code:" ) << hex( mix( bg, fg, 9 ) ) << wxS( ";--bad-bg:" )
      << hex( mix( bg, wxColour( 220, 60, 50 ), 20 ) ) << wxS( ";--accent-fg:" ) << ( accent.Red() * 299 + accent.Green() * 587 + accent.Blue() * 114 < 128000 ? wxS( "#ffffff" ) : wxS( "#000000" ) )
      << wxS( ";--bad:#d9453b;--good:" )
      << ( dark ? wxS( "#5ccf8f" ) : wxS( "#1a7f4b" ) ) << wxS( ";" );
    return v;
}


#ifdef PCBUDDY_CHAT_SCHEME
// Running a script in the page makes WebKit create or re-create a JavaScript context in this process,
// and JavaScriptCore aborts when that happens on a tool coroutine's stack, as it does while a KiCad
// dialog or progress bar runs its event loop inside a tool.  So on GTK the page is served from
// pcbuddychat://<view id>/ and fetches what the view queued from pcbuddychat://<view id>/q: no script is
// ever run from here.

std::map<int, PCBUDDY_CHAT_VIEW*>& chatViews()
{
    static std::map<int, PCBUDDY_CHAT_VIEW*> views;
    return views;
}


/// Each kiface links its own copy of this file and so serves its own views; WebKit keeps the first
/// handler of a scheme name, so each copy registers a name of its own, made from its own address.
const std::string& chatScheme()
{
    static const std::string scheme = wxString::Format( wxS( "pcbuddychat-%zx" ),
                                                         reinterpret_cast<size_t>( &chatViews() ) ).ToStdString();
    return scheme;
}


void finish( WebKitURISchemeRequest* aRequest, const std::string& aBody, const char* aType )
{
    GInputStream* stream = g_memory_input_stream_new_from_data( g_strndup( aBody.data(), aBody.size() ),
                                                                aBody.size(), g_free );
    webkit_uri_scheme_request_finish( aRequest, stream, aBody.size(), aType );
    g_object_unref( stream );
}


/// Answers pcbuddychat://<view id>/ with the page and pcbuddychat://<view id>/q with the queued scripts
void serveChat( WebKitURISchemeRequest* aRequest, gpointer )
{
    wxString uri = wxString::FromUTF8( webkit_uri_scheme_request_get_uri( aRequest ) );
    wxString rest = uri.AfterFirst( '/' ).AfterFirst( '/' ); // "<id>/<path>"
    long     id = 0;
    rest.BeforeFirst( '/' ).ToLong( &id );

    auto it = chatViews().find( static_cast<int>( id ) );

    if( it == chatViews().end() )
        finish( aRequest, "", "text/plain" );
    else if( rest.AfterFirst( '/' ) == wxS( "q" ) )
        finish( aRequest, it->second->TakeQueued(), "application/json" );
    else
        finish( aRequest, it->second->Page(), "text/html" );
}
#endif

} // namespace


PCBUDDY_CHAT_VIEW::PCBUDDY_CHAT_VIEW( wxWindow* aParent ) :
        wxPanel( aParent, wxID_ANY )
{
    // WebKitGTK paints nothing on some Wayland and GPU setups: turn off compositing mode, as WEBVIEW_PANEL
    // does, and the DMABUF renderer.  Set before the first web view so the web process inherits them.
    for( const wxChar* name : { wxS( "WEBKIT_DISABLE_COMPOSITING_MODE" ), wxS( "WEBKIT_DISABLE_DMABUF_RENDERER" ) } )
    {
        if( !wxGetEnv( name, nullptr ) )
            wxSetEnv( name, wxS( "1" ) );
    }

#ifdef __WXMSW__
    // The page needs Edge's engine; the default IE one cannot run it
    if( !wxWebView::IsBackendAvailable( wxWebViewBackendEdge ) )
    {
        auto* sizer = new wxBoxSizer( wxVERTICAL );
        sizer->Add( new wxStaticText( this, wxID_ANY,
                                      wxS( "PCBuddy needs the Microsoft Edge WebView2 Runtime. Install it from "
                                           "microsoft.com/edge/webview2 and restart." ) ),
                    0, wxALL, 8 );
        SetSizer( sizer );
        return;
    }

    m_web = wxWebView::New( this, wxID_ANY, wxWebViewDefaultURLStr, wxDefaultPosition, wxDefaultSize,
                            wxWebViewBackendEdge );
#elif wxCHECK_VERSION( 3, 3, 0 )
    m_web = wxWebView::New( wxWebView::NewConfiguration() );
    m_web->Create( this, wxID_ANY );
#else
    m_web = wxWebView::New( this, wxID_ANY );
#endif

    auto* sizer = new wxBoxSizer( wxVERTICAL );
    sizer->Add( m_web, 1, wxEXPAND );
    SetSizer( sizer );

    m_web->EnableContextMenu( false );

    // The page never navigates; links and drops must not replace the chat
    m_web->Bind( wxEVT_WEBVIEW_NAVIGATING,
                 [this]( wxWebViewEvent& aEvent )
                 {
                     // Only the page itself may load; a link or drop must not replace the chat
                     wxString url = aEvent.GetURL();

                     // The page asks for something by navigating to pcbuddy:<action>?<argument>&n=<count>
                     if( url.StartsWith( wxS( "pcbuddy:" ) ) )
                     {
                         aEvent.Veto();

                         wxString rest = url.AfterFirst( ':' );
                         wxString action = rest.BeforeFirst( '?' );
                         wxString arg = wxURI::Unescape( rest.AfterFirst( '?' ).BeforeLast( '&' ) );

                         // A picture arrives as pieces, "<media type>|<F, N or C>|<base64>": F starts the
                         // first picture of a message, N a further one, C continues the current one.
                         // The URL is too short for a whole picture, so the page waits for ack() between pieces.
                         if( action == wxS( "img" ) )
                         {
                             wxString mediaType = arg.BeforeFirst( '|' );
                             wxString flag = arg.AfterFirst( '|' ).BeforeFirst( '|' );
                             wxString piece = arg.AfterFirst( '|' ).AfterFirst( '|' );

                             if( flag == wxS( "F" ) )
                                 m_images.clear();

                             if( flag != wxS( "C" ) || m_images.empty() )
                                 m_images.push_back( { std::string( mediaType.ToUTF8() ), std::string() } );

                             m_images.back().data += piece.ToStdString();
                             run( wxS( "ack();" ) );
                             return;
                         }

                         // Typing "@" asks for what can be mentioned; answered at once, the list is current
                         if( action == wxS( "mentions" ) )
                         {
                             if( m_mentions )
                             {
                                 run( wxS( "setMentions(" )
                                      + wxString::FromUTF8( m_mentions().dump( -1, ' ', false,
                                                                               nlohmann::json::error_handler_t::replace ) )
                                      + wxS( ");" ) );
                             }

                             return;
                         }

                         if( m_handler )
                             CallAfter( [this, action, arg]() { m_handler( action, arg ); } );

                         return;
                     }

                     if( url != wxS( "about:blank" ) && !url.StartsWith( wxS( "file:" ) )
                         && !url.StartsWith( wxS( "pcbuddychat" ) ) )
                         aEvent.Veto();
                 } );

    m_web->Bind( wxEVT_WEBVIEW_LOADED,
                 [this]( wxWebViewEvent& aEvent )
                 {
                     // The empty page the view starts on loads first; wait for ours
                     if( m_loaded || aEvent.GetURL() == wxS( "about:blank" ) )
                         return;

                     m_loaded = true;

#ifdef PCBUDDY_CHAT_SCHEME
                     return; // the page fetches the queue itself
#endif

                     for( const wxString& script : m_pending )
                         m_web->RunScriptAsync( script );

                     m_pending.clear();
                 } );

    wxString page = wxString::FromUTF8( PCBUDDY_CHAT_PAGE_HEAD ) + wxString::FromUTF8( PCBUDDY_CHAT_PAGE_SCRIPT )
                    + wxString::FromUTF8( PCBUDDY_CHAT_PAGE_MENTIONS ) + wxString::FromUTF8( PCBUDDY_CHAT_PAGE_SLASH );
    page.Replace( wxS( "/*VARS*/" ), themeVars() );

#ifdef PCBUDDY_CHAT_SCHEME
    // Each script runs on its own, at global scope, as RunScriptAsync would run it
    page += wxS( "<script>(function poll(){fetch('q').then(r=>r.json()).then(a=>{for(const s of a)"
                 "{try{(0,eval)(s)}catch(e){console.error(e)}}}).catch(()=>{})"
                 ".finally(()=>setTimeout(poll,40))})();</script>" );
    m_page = page.ToStdString( wxConvUTF8 );

    static int nextId = 0;
    m_id = ++nextId;
    chatViews()[m_id] = this;

    WebKitWebContext* context = webkit_web_view_get_context( WEBKIT_WEB_VIEW( m_web->GetNativeBackend() ) );
    static std::set<WebKitWebContext*> served;

    if( served.insert( context ).second )
        webkit_web_context_register_uri_scheme( context, chatScheme().c_str(), serveChat, nullptr, nullptr );

    m_web->LoadURL( wxString::Format( wxS( "%s://%d/" ), chatScheme(), m_id ) );
#elif defined( __WXMSW__ )
    // Edge reports a SetPage() document as about:blank, which the handlers above take for the empty
    // first page: load it from a file instead
    static int nextPage = 0;
    wxString   path = wxString::Format( wxS( "%s\\pcbuddy-chat-%lu-%d.html" ), wxStandardPaths::Get().GetTempDir(),
                                        wxGetProcessId(), ++nextPage );

    wxFFile( path, wxS( "wb" ) ).Write( page, wxConvUTF8 );
    m_web->LoadURL( wxFileSystem::FileNameToURL( path ) );
#else
    m_web->SetPage( page, wxS( "file:///" ) );
#endif
}


PCBUDDY_CHAT_VIEW::~PCBUDDY_CHAT_VIEW()
{
#ifdef PCBUDDY_CHAT_SCHEME
    chatViews().erase( m_id );
#endif
}


std::string PCBUDDY_CHAT_VIEW::TakeQueued()
{
    nlohmann::json scripts = nlohmann::json::array();

    for( const wxString& script : m_pending )
        scripts.push_back( script.ToStdString( wxConvUTF8 ) );

    m_pending.clear();
    return scripts.dump( -1, ' ', false, nlohmann::json::error_handler_t::replace );
}


void PCBUDDY_CHAT_VIEW::run( const wxString& aScript )
{
#ifdef PCBUDDY_CHAT_SCHEME
    m_pending.push_back( aScript ); // the page fetches it
    return;
#endif

    if( !m_web )
        return; // no web view to run it in

    if( m_loaded )
        m_web->RunScriptAsync( aScript );
    else
        m_pending.push_back( aScript );
}


namespace
{
/// A 64 px PNG data URL of \a aImage for its chat bubble, or "" if it cannot be decoded.
std::string thumbnail( const AGENT_IMAGE& aImage )
{
    wxMemoryBuffer      raw = wxBase64Decode( aImage.data.c_str(), aImage.data.size() );
    wxMemoryInputStream in( raw.GetData(), raw.GetDataLen() );
    wxImage             img;

    if( !raw.GetDataLen() || !img.LoadFile( in, wxString::FromUTF8( aImage.mediaType ) ) )
        return {};

    double k = std::min( 1.0, 64.0 / std::max( img.GetWidth(), img.GetHeight() ) );
    img.Rescale( std::max( 1, KiROUND( img.GetWidth() * k ) ), std::max( 1, KiROUND( img.GetHeight() * k ) ),
                 wxIMAGE_QUALITY_HIGH );

    wxMemoryOutputStream out;

    if( !img.SaveFile( out, wxBITMAP_TYPE_PNG ) )
        return {};

    return "data:image/png;base64,"
           + wxBase64Encode( out.GetOutputStreamBuffer()->GetBufferStart(), out.GetSize() ).utf8_string();
}
} // namespace


wxString PCBUDDY_CHAT_VIEW::ToolStatus( const nlohmann::json& aCall )
{
    wxString status = wxString::FromUTF8( aCall.value( "name", "" ) );
    const nlohmann::json input = aCall.value( "input", nlohmann::json::object() );

    // The argument that usually names what the tool acts on, before any other text
    for( const char* key : { "ref", "net", "name", "query", "path" } )
    {
        if( input.contains( key ) && input[key].is_string() && !input[key].get_ref<const std::string&>().empty() )
            return status + wxS( " " ) + wxString::FromUTF8( input[key].get<std::string>() ).Left( 60 );
    }

    for( const auto& [key, value] : input.items() )
    {
        if( value.is_string() && !value.get_ref<const std::string&>().empty() )
            return status + wxS( " " ) + wxString::FromUTF8( value.get<std::string>() ).Left( 60 );
    }

    return status;
}


void PCBUDDY_CHAT_VIEW::Add( KIND aKind, const wxString& aText, const std::vector<AGENT_IMAGE>& aImages )
{
    static const char* names[] = { "user", "text", "tool", "err", "note", "end", "ask", "usage", "live", "fail" };

    // The thumbnails travel with the message, so a queued message shows its own pictures
    nlohmann::json thumbs = nlohmann::json::array();

    for( const AGENT_IMAGE& image : aImages )
    {
        if( std::string t = thumbnail( image ); !t.empty() )
            thumbs.push_back( t );
    }

    run( wxString::Format( wxS( "add(%s,%s,%s);" ), nlohmann::json( names[aKind] ).dump(),
                           wxString::FromUTF8( nlohmann::json( aText.utf8_string() ).dump(
                                   -1, ' ', false, nlohmann::json::error_handler_t::replace ) ),
                           wxString::FromUTF8( thumbs.dump() ) ) );
}


void PCBUDDY_CHAT_VIEW::SetState( bool aRunning, bool aReview, const std::vector<std::pair<std::string, std::string>>& aChanges,
                                bool aAuto, int aMode, const wxString& aModel, bool aCanRestore,
                                const std::vector<wxString>& aQueue )
{
    nlohmann::json list = nlohmann::json::array();

    // Identical changes (a move that cuts forty tracks) are one row; its id lists theirs
    std::vector<std::pair<std::string, std::string>> rows;
    std::vector<int>                                 counts;

    for( const auto& [id, text] : aChanges )
    {
        auto same = std::find_if( rows.begin(), rows.end(), [&]( const auto& r ) { return r.second == text; } );

        if( same == rows.end() )
        {
            rows.emplace_back( id, text );
            counts.push_back( 1 );
        }
        else
        {
            same->first += "," + id;
            ++counts[same - rows.begin()];
        }
    }

    for( size_t i = 0; i < rows.size(); ++i )
    {
        list.push_back( { { "id", rows[i].first },
                          { "t", counts[i] > 1 ? rows[i].second + " (x" + std::to_string( counts[i] ) + ")" : rows[i].second } } );
    }

    nlohmann::json state = { { "running", aRunning }, { "review", aReview }, { "changes", list },
                             { "auto", aAuto },       { "mode", aMode },     { "model", aModel.utf8_string() },
                             { "restore", aCanRestore } };

    for( const wxString& text : aQueue )
        state["queue"].push_back( text.utf8_string() );

    run( wxS( "setState(" ) + wxString::FromUTF8( state.dump( -1, ' ', false, nlohmann::json::error_handler_t::replace ) )
         + wxS( ");" ) );
}


void PCBUDDY_CHAT_VIEW::SetSim( const nlohmann::json& aSim )
{
    run( wxS( "setSim(" ) + wxString::FromUTF8( aSim.dump( -1, ' ', false, nlohmann::json::error_handler_t::replace ) ) + wxS( ");" ) );
}


void PCBUDDY_CHAT_VIEW::SetInput( const wxString& aText )
{
    run( wxS( "setInput(" )
         + wxString::FromUTF8( nlohmann::json( aText.utf8_string() ).dump( -1, ' ', false, nlohmann::json::error_handler_t::replace ) )
         + wxS( ");" ) );
}


void PCBUDDY_CHAT_VIEW::Rewind()
{
    run( wxS( "restored();" ) );
}


void PCBUDDY_CHAT_VIEW::ShowTranscript( const nlohmann::json& aMessages )
{
    Clear();
    run( wxS( "held=true;" ) );

    bool inText = false;

    for( const auto& [kind, text] : CHAT_STORE::Replay( aMessages ) )
    {
        if( inText && kind != "text" )
            Add( END, wxEmptyString );

        inText = kind == "text";
        Add( kind == "user" ? USER : kind == "text" ? TEXT : TOOL, wxString::FromUTF8( text ) );
    }

    if( inText )
        Add( END, wxEmptyString );

    run( wxS( "held=false;render(2);" ) );
}


void PCBUDDY_CHAT_VIEW::ShowUsage( PCBUDDY_SESSION& aSession )
{
    std::string usage = aSession.Usage();

    if( usage.empty() )
        return;

    // "used/window/compact_at" with a trailing "/e" when estimated
    long        used = 0, window = 0, compactAt = 0;
    std::string estimated;
    char        slash = 0;
    std::istringstream in( usage );

    in >> used >> slash >> window >> slash >> compactAt;
    std::getline( in, estimated );

    if( aSession.HasAgent() )
    {
        window = aSession.Agent().Window();
        compactAt = aSession.Agent().CompactAt();
    }
    else
    {
        compactAt = PCBuddyAutoCompact();
    }

    Add( USAGE, wxString::Format( wxS( "%ld/%ld/%ld%s" ), used, window, compactAt, estimated ) );
}


bool PCBUDDY_CHAT_VIEW::HandleHistory( const wxString& aAction, const wxString& aArg, PCBUDDY_SESSION& aSession,
                                     bool aRunning )
{
    if( aAction == wxS( "history" ) )
    {
        nlohmann::json list = nlohmann::json::array();

        for( const PCBUDDY_SESSION::CHAT_INFO& c : aSession.Chats() )
            list.push_back( { { "id", c.id }, { "title", c.title }, { "when", static_cast<long long>( c.when ) } } );

        run( wxS( "chats(" ) + wxString::FromUTF8( list.dump( -1, ' ', false, nlohmann::json::error_handler_t::replace ) )
             + wxS( ");" ) );
    }
    else if( aAction == wxS( "new" ) )
    {
        if( !aRunning )
        {
            aSession.NewChat();
            Clear();
        }
    }
    else if( aAction == wxS( "open" ) )
    {
        if( !aRunning )
        {
            nlohmann::json messages = aSession.OpenChat( aArg.utf8_string() );

            if( !messages.is_null() )
            {
                ShowTranscript( messages );
                ShowUsage( aSession );
            }
        }
    }
    else if( aAction == wxS( "compact" ) )
    {
        if( aSession.HasAgent() )
            aSession.Agent().CompactNext();

        Add( NOTE, _( "Older messages will be summarized before the next one, if there are enough." ) );
    }
    else if( aAction == wxS( "autocompact" ) )
    {
        // "/autocompact 300" summarizes at 300k tokens, "off" never; no argument shows the setting
        long thousands = 0;

        if( aArg.Lower() == wxS( "off" ) || aArg == wxS( "0" ) )
            PCBuddySetAutoCompact( 0 );
        else if( aArg.ToLong( &thousands ) && thousands > 0 )
            PCBuddySetAutoCompact( thousands * 1000 );
        else if( !aArg.IsEmpty() )
            Add( ERR, _( "Usage: /autocompact <thousands of tokens> or /autocompact off" ) );

        long tokens = PCBuddyAutoCompact();

        if( aSession.HasAgent() )
            aSession.Agent().SetAutoCompact( tokens );

        Add( NOTE, tokens > 0 ? wxString::Format( _( "Auto-compress at %ldk tokens." ), tokens / 1000 )
                              : wxString( _( "Auto-compress is off." ) ) );
        ShowUsage( aSession );
    }
    else if( aAction == wxS( "export" ) )
    {
        if( !aSession.HasAgent() )
            return true;

        wxFileDialog dlg( this, _( "Export Chat" ), wxEmptyString, wxS( "pcbuddy-chat.md" ), wxS( "Markdown (*.md)|*.md" ),
                          wxFD_SAVE | wxFD_OVERWRITE_PROMPT );

        if( dlg.ShowModal() != wxID_OK )
            return true;

        std::ofstream out( dlg.GetPath().fn_str(), std::ios::binary );

        for( const auto& [kind, text] : CHAT_STORE::Replay( aSession.Agent().Messages() ) )
        {
            if( kind == "user" )
                out << "## You\n\n" << text << "\n\n";
            else if( kind == "text" )
                out << "## PCBuddy\n\n" << text << "\n\n";
            else
                out << "- `" << text << "`\n\n";
        }

        Add( out ? NOTE : ERR, out ? _( "Saved to " ) + dlg.GetPath() : _( "Could not write " ) + dlg.GetPath() );
    }
    else if( aAction == wxS( "delete" ) )
    {
        if( aRunning )
            return true;

        const std::string current = aSession.ActiveChatFile().stem().string();
        aSession.DeleteChat( aArg.utf8_string() );

        if( current == aArg.utf8_string() )
            Clear();

        return HandleHistory( wxS( "history" ), wxEmptyString, aSession, aRunning );
    }
    else
        return false;

    return true;
}


void PCBUDDY_CHAT_VIEW::SetSelectionProvider( std::function<wxString()> aProvider )
{
    m_selection = std::move( aProvider );

    // The editors announce a selection change to their tools only; looking twice a second is cheap
    m_selectionTimer.Bind( wxEVT_TIMER,
                           [this]( wxTimerEvent& )
                           {
                               wxString now = m_selection();

                               if( now == m_shownSelection )
                                   return;

                               m_shownSelection = now;
                               run( wxS( "selection(" )
                                    + wxString::FromUTF8( nlohmann::json( now.utf8_string() )
                                                                  .dump( -1, ' ', false,
                                                                         nlohmann::json::error_handler_t::replace ) )
                                    + wxS( ");" ) );
                           } );
    m_selectionTimer.Start( 500 );
}


void PCBUDDY_CHAT_VIEW::Clear()
{
    run( wxS( "clearAll();" ) );
}
