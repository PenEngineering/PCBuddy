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

#include <board.h>
#include <footprint.h>
#include <netclass.h>
#include <netinfo.h>
#include <pad.h>
#include <pcb_track.h>
#include <string_utils.h>

#include <algorithm>


namespace
{
/// Pads listed per mentioned part or net; the rest are counted
const int PAD_CAP = 48;

std::string utf8( const wxString& aText )
{
    return std::string( aText.ToUTF8() );
}


std::string mm( int aIU )
{
    return utf8( wxString::Format( wxS( "%.3f" ), pcbIUScale.IUTomm( aIU ) ) );
}


std::string describeFootprint( const FOOTPRINT& aFp )
{
    std::string out = "value " + utf8( aFp.GetValue() ) + ", footprint " + utf8( aFp.GetFPIDAsString() )
                      + ", at (" + mm( aFp.GetPosition().x ) + ", " + mm( aFp.GetPosition().y ) + "), rotation "
                      + utf8( wxString::Format( wxS( "%g" ), aFp.GetOrientationDegrees() ) ) + " deg, layer "
                      + utf8( aFp.GetLayerName() ) + "; pads:";
    int shown = 0;

    std::vector<const PAD*> pads( aFp.Pads().begin(), aFp.Pads().end() );

    std::sort( pads.begin(), pads.end(),
               []( const PAD* a, const PAD* b ) { return StrNumCmp( a->GetNumber(), b->GetNumber() ) < 0; } );

    for( const PAD* pad : pads )
    {
        if( ++shown > PAD_CAP )
        {
            out += " and " + std::to_string( aFp.Pads().size() - PAD_CAP ) + " more";
            break;
        }

        out += " " + utf8( pad->GetNumber() ) + "=" + ( pad->GetNetname().IsEmpty() ? "-" : utf8( pad->GetNetname() ) );
    }

    return out + "\n";
}


std::string describeNet( const BOARD& aBoard, const NETINFO_ITEM& aNet )
{
    std::string pads;
    int         padCount = 0, tracks = 0, vias = 0;
    double      length = 0;

    for( const FOOTPRINT* fp : aBoard.Footprints() )
    {
        for( const PAD* pad : fp->Pads() )
        {
            if( pad->GetNetCode() != aNet.GetNetCode() )
                continue;

            if( ++padCount <= PAD_CAP )
                pads += " " + utf8( fp->GetReference() ) + "." + utf8( pad->GetNumber() );
        }
    }

    if( padCount > PAD_CAP )
        pads += " and " + std::to_string( padCount - PAD_CAP ) + " more";

    for( const PCB_TRACK* t : aBoard.Tracks() )
    {
        if( t->GetNetCode() != aNet.GetNetCode() )
            continue;

        if( t->Type() == PCB_VIA_T )
        {
            ++vias;
        }
        else
        {
            ++tracks;
            length += t->GetLength();
        }
    }

    const NETCLASS* netclass = aNet.GetNetClass();

    return "net " + utf8( aNet.GetNetname() ) + ", class "
           + ( netclass ? utf8( netclass->GetName() ) : std::string( "Default" ) ) + "; "
           + std::to_string( padCount ) + " pads:" + pads + "; " + std::to_string( tracks ) + " tracks, "
           + std::to_string( vias ) + " vias, routed length " + mm( static_cast<int>( length ) ) + "\n";
}


/// Nets worth mentioning: named ones, not the unconnected placeholders KiCad makes per pad
bool mentionable( const NETINFO_ITEM& aNet )
{
    return aNet.GetNetCode() > 0 && !aNet.GetNetname().StartsWith( wxS( "unconnected-" ) );
}
} // namespace


nlohmann::json PcbMentions( const BOARD& aBoard, const std::filesystem::path& aProjectDir )
{
    std::vector<const FOOTPRINT*> fps( aBoard.Footprints().begin(), aBoard.Footprints().end() );

    std::sort( fps.begin(), fps.end(),
               []( const FOOTPRINT* a, const FOOTPRINT* b )
               { return StrNumCmp( a->GetReference(), b->GetReference(), CMP_T::IGNORE_CASE ) < 0; } );

    nlohmann::json list = nlohmann::json::array();

    for( const FOOTPRINT* fp : fps )
        list.push_back( { { "t", MentionKey( utf8( fp->GetReference() ) ) }, { "d", utf8( fp->GetValue() ) } } );

    std::vector<std::string> nets;

    for( const NETINFO_ITEM* net : aBoard.GetNetInfo() )
    {
        if( mentionable( *net ) )
            nets.push_back( MentionKey( utf8( net->GetNetname() ) ) );
    }

    std::sort( nets.begin(), nets.end() );

    for( const std::string& net : nets )
        list.push_back( { { "t", "net:" + net }, { "d", "net" } } );

    for( const nlohmann::json& ds : DatasheetMentions( aProjectDir ) )
        list.push_back( ds );

    return list;
}


std::string PcbMentionContext( const BOARD& aBoard, const std::string& aText,
                               const std::filesystem::path& aProjectDir )
{
    return ExpandMentions( aText, aProjectDir,
                           [&]( const std::string& aToken ) -> std::string
                           {
                               if( aToken.rfind( "net:", 0 ) == 0 )
                               {
                                   std::string name = aToken.substr( 4 );

                                   for( const NETINFO_ITEM* net : aBoard.GetNetInfo() )
                                   {
                                       if( net->GetNetCode() > 0 && MentionKey( utf8( net->GetNetname() ) ) == name )
                                           return describeNet( aBoard, *net );
                                   }

                                   return std::string();
                               }

                               for( const FOOTPRINT* fp : aBoard.Footprints() )
                               {
                                   if( MentionKey( utf8( fp->GetReference() ) ) == aToken )
                                       return describeFootprint( *fp );
                               }

                               return std::string();
                           } );
}
