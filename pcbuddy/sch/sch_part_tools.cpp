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

#include <pcbuddy/sch/sch_part_tools.h>

#include <sch_reference_list.h>
#include <sch_screen.h>
#include <sch_sheet_path.h>
#include <sch_symbol.h>
#include <schematic.h>

#include <pcbuddy/agent/tool_registry.h>
#include <pcbuddy/core/proposal.h>

#include <set>

using json = nlohmann::json;


namespace
{

/// Write aFields onto every unit of aRef; each unit is recorded first in Manual mode.
json setPartFields( SCH_EDIT_SESSION& aS, const json& aArgs )
{
    static const std::set<wxString> mandatory = { wxS( "reference" ), wxS( "value" ), wxS( "footprint" ),
                                                  wxS( "datasheet" ), wxS( "description" ) };

    wxString                               ref = wxString::FromUTF8( aArgs.at( "ref" ).get<std::string>() );
    std::vector<std::pair<wxString, wxString>> fields;

    for( const auto& [name, value] : aArgs.at( "fields" ).items() )
    {
        wxString key = wxString::FromUTF8( name ).Trim().Trim( false );

        if( key.IsEmpty() )
            throw TOOL_ERROR( "set_part_fields: empty field name" );

        if( mandatory.count( key.Lower() ) )
            throw TOOL_ERROR( "set_part_fields: " + name + " is a built-in field; use set_symbol_field" );

        fields.emplace_back( key, wxString::FromUTF8( value.get<std::string>() ) );
    }

    if( fields.empty() )
        throw TOOL_ERROR( "set_part_fields: give at least one field" );

    SCH_REFERENCE_LIST refs;
    int                units = 0;

    aS.schematic->Hierarchy().GetSymbols( refs, SYMBOL_FILTER_ALL );

    for( size_t i = 0; i < refs.GetCount(); ++i )
    {
        SCH_SYMBOL* symbol = refs[i].GetSymbol();

        if( symbol->GetRef( &refs[i].GetSheetPath(), false ) != ref )
            continue;

        auto apply = [&]()
        {
            for( const auto& [name, value] : fields )
            {
                if( SCH_FIELD* field = symbol->GetField( name ) )
                {
                    field->SetText( value );
                }
                else
                {
                    SCH_FIELD fresh( symbol, FIELD_T::USER, name );

                    fresh.SetText( value );
                    fresh.SetVisible( false );
                    symbol->AddField( fresh );
                }
            }
        };

        SCH_SCREEN* screen = refs[i].GetSheetPath().LastScreen();

        if( aS.proposal )
            aS.proposal->Record( symbol, CHT_MODIFY, ref );

        if( aS.modifyItem )
            aS.modifyItem( symbol, screen, apply );
        else
            apply();

        aS.dirty = true;
        ++units;
    }

    if( units == 0 )
        throw TOOL_ERROR( "no symbol " + std::string( ref.ToUTF8() ) );

    json written = json::array();

    for( const auto& [name, value] : fields )
        written.push_back( std::string( name.ToUTF8() ) );

    return json{ { "ref", aArgs["ref"] }, { "fields", written } };
}

} // namespace


void RegisterSchPartTools( TOOL_REGISTRY& aTools, SCH_EDIT_SESSION& aS )
{
    PCBUDDY_TOOL tool;

    tool.name = "set_part_fields";
    tool.description = "Write the chosen part onto a symbol by reference in one change: fields is an object of "
                       "custom field names to values, such as {\"MPN\":\"STM32F103C8T6\",\"Manufacturer\":\"ST\","
                       "\"LCSC\":\"C8734\"}. Missing fields are created hidden; names are case sensitive; an empty "
                       "value clears a field. Value, Footprint, Datasheet and Description go through "
                       "set_symbol_field. Applies to every unit of a multi-unit part.";
    tool.inputSchema = json::parse( R"({"type":"object","properties":{"ref":{"type":"string"},)"
                                    R"("fields":{"type":"object","additionalProperties":{"type":"string"}}},)"
                                    R"("required":["ref","fields"]})" );
    tool.edits = true;
    tool.domain = TOOL_DOMAIN::SCH;
    tool.run = [&aS]( const json& aArgs )
    {
        try
        {
            return setPartFields( aS, aArgs );
        }
        catch( const json::exception& e )
        {
            throw TOOL_ERROR( std::string( "set_part_fields: bad arguments: " ) + e.what() );
        }
    };

    aTools.Register( std::move( tool ) );
}
