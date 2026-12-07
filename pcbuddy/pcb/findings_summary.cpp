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



#include <pcbuddy/pcb/findings_summary.h>

#include <board.h>

#include <sstream>


std::string SummarizeFindings( const std::vector<KIID>& aChangedItems, const FINDING_STORE& aStore, RULE_ENGINE& aEngine,
                               BOARD& aBoard )
{
    std::ostringstream out;

    for( const KIID& kiid : aChangedItems )
    {
        BOARD_ITEM* item = aBoard.ResolveItem( kiid, true );

        if( !item )
            continue;

        EVALUATION               eval = aEngine.Evaluate( aBoard, { item } );
        std::vector<const FINDING*> all;

        for( const VIOLATION& v : eval.violations )
            all.push_back( &v.finding );

        for( const FINDING& f : eval.ruleFindings )
            all.push_back( &f );

        std::ostringstream lines;

        for( const FINDING* f : all )
        {
            if( const wxString* reason = aStore.AckReason( f->id ) )
            {
                lines << "  acknowledged " << f->rule << ": " << reason->ToStdString() << "\n";
            }
            else if( f->severity == RULE_SEVERITY::MUST )
            {
                lines << "  must " << f->rule << " " << f->measured << ", wanted " << f->wanted;

                if( !f->suggestedFix.empty() )
                    lines << ". Fix: " << f->suggestedFix;

                lines << "\n";
            }
        }

        if( !lines.str().empty() )
            out << kiid.AsStdString() << ":\n" << lines.str();
    }

    return out.str();
}
