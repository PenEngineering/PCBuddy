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

#include <pcbuddy/ui/mentions.h>

#include <sch_connection.h>
#include <sch_pin.h>
#include <sch_reference_list.h>
#include <sch_sheet_path.h>
#include <sch_symbol.h>
#include <schematic.h>

#include <algorithm>
#include <set>


namespace
{
/// Pins or symbols listed per mention; the rest are counted
const int LIST_CAP = 48;

std::string utf8( const wxString& aText )
{
    return std::string( aText.ToUTF8() );
}


std::string mm( int aIU )
{
    return utf8( wxString::Format( wxS( "%.2f" ), schIUScale.IUTomm( aIU ) ) );
}


/// The reference as the editor shows it ("U1")
std::string refName( const SCH_REFERENCE& aRef )
{
    return utf8( aRef.GetSymbol()->GetRef( &aRef.GetSheetPath(), false ) );
}


SCH_REFERENCE_LIST symbols( SCHEMATIC& aSchematic )
{
    SCH_REFERENCE_LIST refs;
    aSchematic.Hierarchy().GetSymbols( refs, SYMBOL_FILTER_NON_POWER );
    refs.SortByReferenceOnly();
    return refs;
}


std::string sheetKey( const SCH_SHEET_PATH& aSheet )
{
    return MentionKey( utf8( aSheet.PathHumanReadable() ) );
}


std::string netOf( SCH_PIN* aPin, const SCH_SHEET_PATH& aSheet )
{
    SCH_CONNECTION* conn = aPin->Connection( &aSheet );
    return conn ? utf8( conn->Name() ) : std::string();
}


/// A symbol's units all share its reference; their pins are listed together
std::string describeSymbol( const SCH_REFERENCE_LIST& aRefs, const std::string& aRef )
{
    std::string out, pins;
    int         shown = 0, total = 0;

    for( size_t i = 0; i < aRefs.GetCount(); ++i )
    {
        const SCH_REFERENCE& ref = aRefs[i];

        if( MentionKey( refName( ref ) ) != aRef )
            continue;

        if( out.empty() )
        {
            out = "value " + utf8( ref.GetValue() ) + ", footprint " + utf8( ref.GetFootprint() ) + ", sheet "
                  + utf8( ref.GetSheetPath().PathHumanReadable() ) + ", at ("
                  + mm( ref.GetSymbol()->GetPosition().x ) + ", " + mm( ref.GetSymbol()->GetPosition().y ) + ")";
        }

        for( SCH_PIN* pin : ref.GetSymbol()->GetPins( &ref.GetSheetPath() ) )
        {
            if( ++total > LIST_CAP )
                continue;

            std::string net = netOf( pin, ref.GetSheetPath() );
            pins += " " + utf8( pin->GetNumber() ) + "(" + utf8( pin->GetShownName() ) + ")=" + ( net.empty() ? "-" : net );
            ++shown;
        }
    }

    if( out.empty() )
        return out;

    if( total > shown )
        pins += " and " + std::to_string( total - shown ) + " more";

    return out + "; pins:" + pins + "\n";
}


std::string describeNet( SCHEMATIC& aSchematic, const std::string& aNet )
{
    SCH_REFERENCE_LIST refs;
    aSchematic.Hierarchy().GetSymbols( refs, SYMBOL_FILTER_ALL );

    std::string name, pins;
    int         count = 0;

    for( size_t i = 0; i < refs.GetCount(); ++i )
    {
        for( SCH_PIN* pin : refs[i].GetSymbol()->GetPins( &refs[i].GetSheetPath() ) )
        {
            std::string net = netOf( pin, refs[i].GetSheetPath() );

            if( net.empty() || MentionKey( net ) != aNet )
                continue;

            name = net;

            if( ++count <= LIST_CAP )
                pins += " " + refName( refs[i] ) + "." + utf8( pin->GetNumber() );
        }
    }

    if( name.empty() )
        return name;

    if( count > LIST_CAP )
        pins += " and " + std::to_string( count - LIST_CAP ) + " more";

    return "net " + name + "; " + std::to_string( count ) + " pins:" + pins + "\n";
}


std::string describeSheet( SCHEMATIC& aSchematic, const std::string& aSheet )
{
    for( const SCH_SHEET_PATH& sheet : aSchematic.Hierarchy() )
    {
        if( sheetKey( sheet ) != aSheet )
            continue;

        SCH_REFERENCE_LIST refs;
        sheet.GetSymbols( refs, SYMBOL_FILTER_NON_POWER );
        refs.SortByReferenceOnly();

        std::set<std::string> seen; // one entry per multi-unit symbol
        std::string           out;

        for( size_t i = 0; i < refs.GetCount(); ++i )
        {
            if( !seen.insert( refName( refs[i] ) ).second )
                continue;

            if( seen.size() <= static_cast<size_t>( LIST_CAP ) )
                out += " " + refName( refs[i] ) + " (" + utf8( refs[i].GetValue() ) + ")";
        }

        if( seen.size() > static_cast<size_t>( LIST_CAP ) )
            out += " and " + std::to_string( seen.size() - LIST_CAP ) + " more";

        return "sheet " + utf8( sheet.PathHumanReadable() ) + " (page " + utf8( sheet.GetPageNumber() ) + "); "
               + std::to_string( seen.size() ) + " symbols:" + out + "\n";
    }

    return std::string();
}
} // namespace


nlohmann::json SchMentions( SCHEMATIC& aSchematic, const std::filesystem::path& aProjectDir )
{
    SCH_REFERENCE_LIST    refs = symbols( aSchematic );
    std::set<std::string> seen, nets;
    nlohmann::json        list = nlohmann::json::array();

    for( size_t i = 0; i < refs.GetCount(); ++i )
    {
        std::string ref = MentionKey( refName( refs[i] ) );

        if( seen.insert( ref ).second )
            list.push_back( { { "t", ref }, { "d", utf8( refs[i].GetValue() ) } } );

        for( SCH_PIN* pin : refs[i].GetSymbol()->GetPins( &refs[i].GetSheetPath() ) )
        {
            std::string net = netOf( pin, refs[i].GetSheetPath() );

            // Unconnected pins get a net of their own each; they are not worth listing
            if( !net.empty() && net.rfind( "unconnected-", 0 ) != 0 )
                nets.insert( MentionKey( net ) );
        }
    }

    for( const std::string& net : nets )
        list.push_back( { { "t", "net:" + net }, { "d", "net" } } );

    for( const SCH_SHEET_PATH& sheet : aSchematic.Hierarchy() )
        list.push_back( { { "t", "sheet:" + sheetKey( sheet ) }, { "d", "page " + utf8( sheet.GetPageNumber() ) } } );

    for( const nlohmann::json& ds : DatasheetMentions( aProjectDir ) )
        list.push_back( ds );

    return list;
}


std::string SchMentionContext( SCHEMATIC& aSchematic, const std::string& aText,
                               const std::filesystem::path& aProjectDir )
{
    SCH_REFERENCE_LIST refs = symbols( aSchematic );

    return ExpandMentions( aText, aProjectDir,
                           [&]( const std::string& aToken ) -> std::string
                           {
                               if( aToken.rfind( "net:", 0 ) == 0 )
                                   return describeNet( aSchematic, aToken.substr( 4 ) );

                               if( aToken.rfind( "sheet:", 0 ) == 0 )
                                   return describeSheet( aSchematic, aToken.substr( 6 ) );

                               return describeSymbol( refs, aToken );
                           } );
}
