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

#include <pcbuddy/ui/model_picker.h>

#include <kiplatform/secrets.h>
#include <paths.h>

#include <pcbuddy/core/api_key.h>
#include <pcbuddy/core/provider_store.h>

#include <wx/button.h>
#include <wx/checkbox.h>
#include <wx/dialog.h>
#include <wx/listbox.h>
#include <wx/menu.h>
#include <wx/msgdlg.h>
#include <wx/sizer.h>
#include <wx/spinctrl.h>
#include <wx/stattext.h>
#include <wx/textctrl.h>
#include <wx/translation.h>

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <map>


namespace
{

const wxChar* const KEYRING_SERVICE = wxS( "pcbuddy" );


/// Where a key goes when the machine has no keyring (no Secret Service running).
std::filesystem::path keyFile( const std::string& aProvider )
{
    return PCBuddyProvidersFile().parent_path() / "keys" / aProvider;
}


std::string storedKey( const std::string& aProvider )
{
    return ResolveApiKey( aProvider,
                          []( const std::string& aProv )
                          {
                              wxString secret;

                              if( KIPLATFORM::SECRETS::GetSecretNoPrompt( KEYRING_SERVICE, wxString::FromUTF8( aProv ), secret )
                                  && !secret.IsEmpty() )
                                  return secret.ToStdString();

                              std::ifstream in( keyFile( aProv ) );
                              std::string   key;
                              std::getline( in, key );
                              return key;
                          } );
}


/// Keyring first; if it is unavailable, a file only the user can read.  Returns false on failure.
bool storeKey( const std::string& aProvider, const wxString& aKey, bool& aUsedFile )
{
    aUsedFile = false;

    if( KIPLATFORM::SECRETS::StoreSecret( KEYRING_SERVICE, wxString::FromUTF8( aProvider ), aKey ) )
        return true;

    std::error_code ec;
    std::filesystem::path file = keyFile( aProvider );
    std::filesystem::create_directories( file.parent_path(), ec );
    { std::ofstream create( file, std::ios::trunc ); }
    std::filesystem::permissions( file, std::filesystem::perms::owner_read | std::filesystem::perms::owner_write,
                                  std::filesystem::perm_options::replace, ec );

    std::ofstream out( file, std::ios::trunc );
    out << aKey.ToStdString() << "\n";
    aUsedFile = true;
    return out.good() && !ec;
}


wxString join( const std::vector<std::string>& aModels )
{
    wxString out;

    for( const std::string& m : aModels )
        out += ( out.empty() ? wxS( "" ) : wxS( ", " ) ) + wxString::FromUTF8( m );

    return out;
}


std::vector<std::string> split( const wxString& aText )
{
    std::vector<std::string> out;
    wxString                 rest = aText;

    while( !rest.empty() )
    {
        wxString item = rest.BeforeFirst( ',' ).Trim().Trim( false );
        rest = rest.Contains( "," ) ? rest.AfterFirst( ',' ) : wxString();

        if( !item.empty() )
            out.push_back( item.ToStdString() );
    }

    return out;
}


/// The provider list: edit name, endpoint and models of each, and set its API key.
class PROVIDERS_DIALOG : public wxDialog
{
public:
    PROVIDERS_DIALOG( wxWindow* aParent, PROVIDER_SETTINGS& aSettings ) :
            wxDialog( aParent, wxID_ANY, _( "Manage Models" ) ),
            m_settings( aSettings )
    {
        m_list = new wxListBox( this, wxID_ANY );
        m_name = new wxTextCtrl( this, wxID_ANY );
        m_url = new wxTextCtrl( this, wxID_ANY );
        m_models = new wxTextCtrl( this, wxID_ANY );
        m_key = new wxTextCtrl( this, wxID_ANY, wxEmptyString, wxDefaultPosition, wxDefaultSize, wxTE_PASSWORD );
        auto* add = new wxButton( this, wxID_ANY, _( "Add" ) );
        auto* remove = new wxButton( this, wxID_ANY, _( "Remove" ) );

        auto* fields = new wxFlexGridSizer( 2, 4, 8 );
        fields->AddGrowableCol( 1, 1 );
        auto row = [&]( const wxString& aLabel, wxWindow* aField )
        {
            fields->Add( new wxStaticText( this, wxID_ANY, aLabel ), 0, wxALIGN_CENTER_VERTICAL );
            fields->Add( aField, 1, wxEXPAND );
        };
        row( _( "Name" ), m_name );
        row( _( "Endpoint" ), m_url );
        row( _( "Models" ), m_models );
        row( _( "API key" ), m_key );
        m_keyState = new wxStaticText( this, wxID_ANY, wxEmptyString );
        fields->Add( new wxStaticText( this, wxID_ANY, wxEmptyString ) );
        fields->Add( m_keyState, 1, wxEXPAND );

        auto* buttons = new wxBoxSizer( wxHORIZONTAL );
        buttons->Add( add, 0, wxRIGHT, 4 );
        buttons->Add( remove, 0 );

        auto* left = new wxBoxSizer( wxVERTICAL );
        left->Add( m_list, 1, wxEXPAND | wxBOTTOM, 4 );
        left->Add( buttons, 0 );

        auto* right = new wxBoxSizer( wxVERTICAL );
        right->Add( fields, 0, wxEXPAND );
        right->Add( new wxStaticText( this, wxID_ANY,
                                      _( "The endpoint must speak the Anthropic Messages API.\n"
                                         "A key is stored in the system keyring; leave it empty to keep the stored one.\n"
                                         "An environment variable <ID>_API_KEY overrides it." ) ),
                    0, wxTOP, 8 );

        // For every provider: when the chat is summarized to free context, in thousands of tokens
        m_compact = new wxSpinCtrl( this, wxID_ANY, wxEmptyString, wxDefaultPosition, wxDefaultSize, wxSP_ARROW_KEYS, 0,
                                    10000, static_cast<int>( m_settings.autoCompact / 1000 ) );
        auto* compact = new wxBoxSizer( wxHORIZONTAL );
        compact->Add( new wxStaticText( this, wxID_ANY, _( "Auto-compress chat at" ) ), 0, wxALIGN_CENTER_VERTICAL | wxRIGHT, 4 );
        compact->Add( m_compact, 0, wxRIGHT, 4 );
        compact->Add( new wxStaticText( this, wxID_ANY, _( "k tokens (0 = off; /compact any time)" ) ), 0,
                      wxALIGN_CENTER_VERTICAL );
        right->Add( compact, 0, wxTOP, 12 );

        // Datasheet conversion installs Docling on first use; the GPU build is several GB larger
        m_gpu = new wxCheckBox( this, wxID_ANY, _( "Docling on an NVIDIA GPU (several GB larger; CPU build by default)" ) );
        m_gpu->SetValue( m_settings.doclingGpu );
        right->Add( m_gpu, 0, wxTOP, 8 );

        auto* body = new wxBoxSizer( wxHORIZONTAL );
        body->Add( left, 0, wxEXPAND | wxALL, 8 );
        body->Add( right, 1, wxEXPAND | wxALL, 8 );

        auto* root = new wxBoxSizer( wxVERTICAL );
        root->Add( body, 1, wxEXPAND );
        root->Add( CreateStdDialogButtonSizer( wxOK | wxCANCEL ), 0, wxEXPAND | wxALL, 8 );
        SetSizerAndFit( root );
        SetMinSize( wxSize( 640, 320 ) );

        for( const PROVIDER& p : m_settings.providers )
            m_list->Append( wxString::FromUTF8( p.name.empty() ? p.id : p.name ) );

        m_list->Bind( wxEVT_LISTBOX, [this]( wxCommandEvent& ) { select( m_list->GetSelection() ); } );
        add->Bind( wxEVT_BUTTON, [this]( wxCommandEvent& ) { onAdd(); } );
        remove->Bind( wxEVT_BUTTON, [this]( wxCommandEvent& ) { onRemove(); } );
        Bind( wxEVT_BUTTON, [this]( wxCommandEvent& aEvent ) { onOk( aEvent ); }, wxID_OK );

        int first = 0;

        for( size_t i = 0; i < m_settings.providers.size(); i++ )
        {
            if( m_settings.providers[i].id == m_settings.selectedId )
                first = static_cast<int>( i );
        }

        select( first );
    }

private:
    /// Take the fields into the provider being edited.
    void flush()
    {
        if( m_cur < 0 || m_cur >= static_cast<int>( m_settings.providers.size() ) )
            return;

        PROVIDER& p = m_settings.providers[m_cur];
        p.name = m_name->GetValue().ToStdString();
        p.baseUrl = m_url->GetValue().Trim().ToStdString();
        p.models = split( m_models->GetValue() );

        if( p.models.empty() )
            p.models.push_back( p.model );

        if( std::find( p.models.begin(), p.models.end(), p.model ) == p.models.end() )
            p.model = p.models.front();

        if( !m_key->GetValue().empty() )
            m_newKeys[p.id] = m_key->GetValue();

        m_list->SetString( m_cur, wxString::FromUTF8( p.name.empty() ? p.id : p.name ) );
    }

    void select( int aIndex )
    {
        flush();
        m_cur = aIndex;

        if( aIndex < 0 )
            return;

        m_list->SetSelection( aIndex );
        const PROVIDER& p = m_settings.providers[aIndex];
        m_name->SetValue( wxString::FromUTF8( p.name ) );
        m_url->SetValue( wxString::FromUTF8( p.baseUrl ) );
        m_models->SetValue( join( p.models ) );
        m_key->Clear();
        m_keyState->SetLabel( storedKey( p.id ).empty()
                                      ? wxString::Format( _( "No key saved for %s." ), m_name->GetValue() )
                                      : wxString::Format( _( "A key is saved for %s." ), m_name->GetValue() ) );
    }

    void onAdd()
    {
        flush();
        int n = 1;

        while( m_settings.Find( "custom" + std::to_string( n ) ) )
            n++;

        PROVIDER p;
        p.id = "custom" + std::to_string( n );
        p.name = "Custom " + std::to_string( n );
        m_settings.providers.push_back( p );
        m_list->Append( wxString::FromUTF8( p.name ) );
        select( static_cast<int>( m_settings.providers.size() ) - 1 );
    }

    void onRemove()
    {
        if( m_settings.providers.size() < 2 || m_cur < 0 )
            return;

        m_newKeys.erase( m_settings.providers[m_cur].id );
        m_settings.providers.erase( m_settings.providers.begin() + m_cur );
        m_list->Delete( m_cur );
        m_cur = -1;
        select( 0 );
    }

    void onOk( wxCommandEvent& aEvent )
    {
        flush();
        m_settings.autoCompact = 1000L * m_compact->GetValue();
        m_settings.doclingGpu = m_gpu->GetValue();

        for( const PROVIDER& p : m_settings.providers )
        {
            if( p.baseUrl.empty() || p.models.empty() )
            {
                wxMessageBox( wxString::Format( _( "%s needs an endpoint and at least one model." ), p.name ),
                              _( "Manage Models" ), wxOK | wxICON_WARNING, this );
                return;
            }
        }

        bool fileUsed = false;

        for( const auto& [id, key] : m_newKeys )
        {
            bool used = false;

            if( !storeKey( id, key, used ) )
            {
                wxMessageBox( wxString::Format( _( "Could not save the key for %s." ), id ), _( "Manage Models" ),
                              wxOK | wxICON_ERROR, this );
                return;
            }

            fileUsed |= used;
        }

        if( fileUsed )
        {
            wxMessageBox( _( "No system keyring is running, so the key was saved in a file only your user can "
                             "read, under the PCBuddy settings folder." ),
                          _( "Manage Models" ), wxOK | wxICON_INFORMATION, this );
        }

        aEvent.Skip();
    }

    PROVIDER_SETTINGS&                 m_settings;
    std::map<std::string, wxString>    m_newKeys;
    int                                m_cur = -1;
    wxListBox*                         m_list;
    wxTextCtrl*                        m_name;
    wxTextCtrl*                        m_url;
    wxTextCtrl*                        m_models;
    wxTextCtrl*                        m_key;
    wxStaticText*                      m_keyState;
    wxSpinCtrl*                        m_compact;
    wxCheckBox*                        m_gpu;
};

} // namespace


std::filesystem::path PCBuddyProvidersFile()
{
    return std::filesystem::path( PATHS::GetUserSettingsPath().ToStdString() ) / "pcbuddy" / "providers.json";
}


std::unique_ptr<LLM_BACKEND> PCBuddyMakeBackend( wxString& aWhy )
{
    PROVIDER_SETTINGS s = LoadProviderSettings( PCBuddyProvidersFile() );
    PROVIDER          p = *s.Find( s.selectedId );
    std::string       key = storedKey( p.id );

    if( key.empty() )
    {
        aWhy = wxString::Format( _( "No API key for %s. Add it under Manage Models, or set %s." ), p.name,
                                 ApiKeyEnvName( p.id ) );
        return nullptr;
    }

    p.model = s.selectedModel;
    return std::make_unique<LLM_CLIENT>( p, key );
}


MODEL_PICKER::MODEL_PICKER( wxWindow* aParent ) :
        wxChoice( aParent, wxID_ANY )
{
    Bind( wxEVT_CHOICE, &MODEL_PICKER::onChoice, this );
    Reload();
}


void MODEL_PICKER::Reload()
{
    PROVIDER_SETTINGS s = LoadProviderSettings( PCBuddyProvidersFile() );

    Clear();
    m_selection = 0;

    for( const PROVIDER& p : s.providers )
    {
        for( const std::string& model : p.models )
        {
            Append( wxString::FromUTF8( ( p.name.empty() ? p.id : p.name ) + ": " + model ),
                    new wxStringClientData( wxString::FromUTF8( p.id + "\n" + model ) ) );

            if( p.id == s.selectedId && model == s.selectedModel )
                m_selection = static_cast<int>( GetCount() ) - 1;
        }
    }

    Append( _( "Manage Models..." ) );
    SetSelection( m_selection );
}


void MODEL_PICKER::onChoice( wxCommandEvent& )
{
    int           index = GetSelection();
    PROVIDER_SETTINGS s = LoadProviderSettings( PCBuddyProvidersFile() );

    if( index == static_cast<int>( GetCount() ) - 1 )
    {
        PROVIDER_SETTINGS edited = s;
        PROVIDERS_DIALOG  dialog( GetParent(), edited );

        if( dialog.ShowModal() == wxID_OK )
        {
            if( !edited.Find( edited.selectedId ) )
            {
                edited.selectedId = edited.providers.front().id;
                edited.selectedModel = edited.providers.front().model;
            }

            SaveProviderSettings( PCBuddyProvidersFile(), edited );
            Reload();
        }
        else
        {
            SetSelection( m_selection );
        }

        return;
    }

    wxString data = static_cast<wxStringClientData*>( GetClientObject( index ) )->GetData();
    s.selectedId = data.BeforeFirst( '\n' ).ToStdString();
    s.selectedModel = data.AfterFirst( '\n' ).ToStdString();
    SaveProviderSettings( PCBuddyProvidersFile(), s );
    m_selection = index;
}


long PCBuddyAutoCompact()
{
    return LoadProviderSettings( PCBuddyProvidersFile() ).autoCompact;
}


void PCBuddySetAutoCompact( long aTokens )
{
    PROVIDER_SETTINGS s = LoadProviderSettings( PCBuddyProvidersFile() );
    s.autoCompact = std::max( 0L, aTokens );
    SaveProviderSettings( PCBuddyProvidersFile(), s );
}


wxString PCBuddyModelLabel()
{
    PROVIDER_SETTINGS s = LoadProviderSettings( PCBuddyProvidersFile() );
    const PROVIDER*   p = s.Find( s.selectedId );

    if( !p )
        return wxEmptyString;

    return wxString::FromUTF8( ( p->name.empty() ? p->id : p->name ) + ": " + s.selectedModel );
}


void PCBuddyShowModelMenu( wxWindow* aParent )
{
    PROVIDER_SETTINGS s = LoadProviderSettings( PCBuddyProvidersFile() );
    wxMenu            menu;
    std::vector<std::pair<std::string, std::string>> picks;

    for( const PROVIDER& p : s.providers )
    {
        for( const std::string& model : p.models )
        {
            int id = wxID_HIGHEST + 1 + static_cast<int>( picks.size() );
            wxMenuItem* item = menu.AppendCheckItem( id, wxString::FromUTF8( ( p.name.empty() ? p.id : p.name ) + ": " + model ) );
            item->Check( p.id == s.selectedId && model == s.selectedModel );
            picks.emplace_back( p.id, model );
        }
    }

    const int manage = wxID_HIGHEST + 1 + static_cast<int>( picks.size() );
    menu.AppendSeparator();
    menu.Append( manage, _( "Manage Models..." ) );

    int chosen = 0;
    menu.Bind( wxEVT_MENU, [&chosen]( wxCommandEvent& aEvent ) { chosen = aEvent.GetId(); } );
    aParent->PopupMenu( &menu );

    if( chosen == manage )
    {
        PROVIDER_SETTINGS edited = s;
        PROVIDERS_DIALOG  dialog( aParent, edited );

        if( dialog.ShowModal() == wxID_OK )
        {
            if( !edited.Find( edited.selectedId ) )
            {
                edited.selectedId = edited.providers.front().id;
                edited.selectedModel = edited.providers.front().model;
            }

            SaveProviderSettings( PCBuddyProvidersFile(), edited );
        }
    }
    else if( chosen > wxID_HIGHEST && chosen < manage )
    {
        s.selectedId = picks[chosen - wxID_HIGHEST - 1].first;
        s.selectedModel = picks[chosen - wxID_HIGHEST - 1].second;
        SaveProviderSettings( PCBuddyProvidersFile(), s );
    }
}
