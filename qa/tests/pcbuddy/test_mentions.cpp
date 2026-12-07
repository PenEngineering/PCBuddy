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

#include <qa_utils/wx_utils/unit_test_utils.h>

#include <board.h>
#include <footprint.h>
#include <netinfo.h>
#include <pad.h>
#include <pcb_track.h>

#include <pcbuddy/core/chat_store.h>
#include <pcbuddy/ui/mentions.h>

#include <algorithm>
#include <filesystem>
#include <fstream>


namespace
{
/// A bare board: U3 (STM32) with pads 1 on USB_DP and 2 on GND, and 10 mm of USB_DP track.
struct MENTION_BOARD
{
    MENTION_BOARD() : m_board( std::make_unique<BOARD>() )
    {
        NETINFO_ITEM* usb = new NETINFO_ITEM( m_board.get(), wxS( "USB_DP" ), 1 );
        NETINFO_ITEM* gnd = new NETINFO_ITEM( m_board.get(), wxS( "GND" ), 2 );
        m_board->Add( usb );
        m_board->Add( gnd );

        FOOTPRINT* fp = new FOOTPRINT( m_board.get() );
        fp->SetReference( wxS( "U3" ) );
        fp->SetValue( wxS( "STM32" ) );
        m_board->Add( fp );

        int n = 0;

        for( NETINFO_ITEM* net : { usb, gnd } )
        {
            PAD* pad = new PAD( fp );
            pad->SetNumber( wxString::Format( wxS( "%d" ), ++n ) );
            pad->SetNet( net );
            fp->Add( pad );
        }

        PCB_TRACK* track = new PCB_TRACK( m_board.get() );
        track->SetStart( VECTOR2I( 0, 0 ) );
        track->SetEnd( VECTOR2I( pcbIUScale.mmToIU( 10 ), 0 ) );
        track->SetLayer( F_Cu );
        track->SetNet( usb );
        m_board->Add( track );

        m_dir = std::filesystem::temp_directory_path() / "pcbuddy_mentions_test";
        std::filesystem::remove_all( m_dir );
    }

    ~MENTION_BOARD() { std::filesystem::remove_all( m_dir ); }

    std::unique_ptr<BOARD> m_board;
    std::filesystem::path  m_dir; ///< a project folder, empty unless a test adds datasheets
};


bool listed( const nlohmann::json& aList, const nlohmann::json& aItem )
{
    return std::find( aList.begin(), aList.end(), aItem ) != aList.end();
}


bool has( const std::string& aText, const std::string& aPart )
{
    return aText.find( aPart ) != std::string::npos;
}
} // namespace


BOOST_FIXTURE_TEST_SUITE( Mentions, MENTION_BOARD )


BOOST_AUTO_TEST_CASE( CandidatesListPartsAndNets )
{
    nlohmann::json list = PcbMentions( *m_board, m_dir );

    BOOST_CHECK( listed( list, nlohmann::json( { { "t", "U3" }, { "d", "STM32" } } ) ) );
    BOOST_CHECK( listed( list, nlohmann::json( { { "t", "net:USB_DP" }, { "d", "net" } } ) ) );
    BOOST_CHECK( listed( list, nlohmann::json( { { "t", "net:GND" }, { "d", "net" } } ) ) );
    BOOST_CHECK_EQUAL( list.size(), 3 ); // not the unconnected net 0
}


BOOST_AUTO_TEST_CASE( ExpandsPartAndNet )
{
    std::string text = PcbMentionContext( *m_board, "check @U3 and @net:USB_DP, please", m_dir );

    BOOST_CHECK_EQUAL( text.rfind( CHAT_STORE::SELECTION_MARKER, 0 ), 0 );
    BOOST_CHECK( has( text, "- @U3: value STM32" ) );
    BOOST_CHECK( has( text, "pads: 1=USB_DP 2=GND" ) );
    BOOST_CHECK( has( text, "layer F.Cu" ) );
    BOOST_CHECK( has( text, "- @net:USB_DP: net USB_DP" ) );
    BOOST_CHECK( has( text, "1 pads: U3.1" ) );
    BOOST_CHECK( has( text, "1 tracks, 0 vias, routed length 10.000" ) );
}


BOOST_AUTO_TEST_CASE( IgnoresUnknownAndEmbedded )
{
    BOOST_CHECK( PcbMentionContext( *m_board, "no mentions here", m_dir ).empty() );
    BOOST_CHECK( PcbMentionContext( *m_board, "mail me at bob@U3 or @R7", m_dir ).empty() );

    // A part mentioned twice is described once
    std::string text = PcbMentionContext( *m_board, "@U3 then @U3.", m_dir );
    BOOST_CHECK_EQUAL( text.find( "@U3:" ), text.rfind( "@U3:" ) );
}


BOOST_AUTO_TEST_CASE( Datasheets )
{
    std::filesystem::create_directories( m_dir / ".pcbuddy" / "datasheets" );
    std::ofstream( m_dir / ".pcbuddy" / "datasheets" / "stm32f4.md" ) << "# STM32F4\nPin 1 is PA0\n";
    std::ofstream( m_dir / "secret.md" ) << "outside";

    nlohmann::json list = PcbMentions( *m_board, m_dir );
    BOOST_CHECK( listed( list, nlohmann::json( { { "t", "ds:stm32f4" }, { "d", "datasheet" } } ) ) );

    std::string text = PcbMentionContext( *m_board, "see @ds:stm32f4", m_dir );
    BOOST_CHECK( has( text, "- @ds:stm32f4: datasheet stm32f4" ) );
    BOOST_CHECK( has( text, "Pin 1 is PA0" ) );

    BOOST_CHECK( PcbMentionContext( *m_board, "@ds:../../secret", m_dir ).empty() );
}


BOOST_AUTO_TEST_SUITE_END()
