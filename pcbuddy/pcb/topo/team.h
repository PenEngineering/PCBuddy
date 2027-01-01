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

#ifndef PCBUDDY_TOPO_TEAM_H
#define PCBUDDY_TOPO_TEAM_H

#include <atomic>
#include <barrier>
#include <functional>
#include <vector>


// Planners that plan the same board in step, each with a board of its own.  They share out what can be tried side by
// side and all go on with the same outcome, so what comes out does not depend on how many they are
class TEAM
{
public:
    explicit TEAM( int aCount ) : m_count( aCount ), m_shown( aCount, nullptr ), m_trying( aCount, -1 ), m_gate( aCount ) {}

    int Count() const { return m_count; }

    // Until every planner is there
    void Wait() { m_gate.arrive_and_wait(); }

    // Every planner shows the others what it found, and looks at theirs
    template <typename T>
    void Share( int aMe, const T& aMine, const std::function<void( const std::vector<const T*>& )>& aLook )
    {
        m_shown[aMe] = &aMine;
        m_gate.arrive_and_wait();

        std::vector<const T*> all;

        for( const void* shown : m_shown )
            all.push_back( static_cast<const T*>( shown ) );

        aLook( all );
        m_gate.arrive_and_wait();
    }

    // An earlier change than the one the planner is at was kept already, so whatever it still finds counts for nothing
    bool Beaten( int aMe ) const { return m_trying[aMe] > m_kept; }

    // Tries so many changes one after another until one is kept, and tells which: the first that would be, whoever
    // tried it
    int FirstKept( int aMe, int aFrom, int aTo, const std::function<bool( int )>& aTry )
    {
        m_gate.arrive_and_wait();

        if( aMe == 0 )
        {
            m_next = aFrom;
            m_kept = aTo;
        }

        m_gate.arrive_and_wait();

        for( int i = m_next++; i < m_kept; i = m_next++ )
        {
            m_trying[aMe] = i;
            const bool keeps = aTry( i );
            m_trying[aMe] = -1;

            if( !keeps || i > m_kept )
                continue;

            for( int kept = m_kept; i < kept && !m_kept.compare_exchange_weak( kept, i ); )
                ;

            break;
        }

        m_gate.arrive_and_wait();
        return m_kept;
    }

private:
    int                      m_count;
    std::vector<const void*> m_shown;
    std::vector<int>         m_trying; ///< the change each planner is at, -1 for none
    std::barrier<>           m_gate;
    std::atomic<int>         m_next = 0;
    std::atomic<int>         m_kept = 0;
};

#endif
