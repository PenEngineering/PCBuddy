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

#ifndef PCBUDDY_TOOL_APPROVAL_H
#define PCBUDDY_TOOL_APPROVAL_H

#include <condition_variable>
#include <functional>
#include <mutex>


/**
 * One question to the user at a time: the agent's worker thread asks and waits, the UI thread answers.
 * Cancel() (the user pressed Stop) ends a wait with "no".
 */
class TOOL_APPROVAL
{
public:
    /// Block until Answer() or Cancel().  aShown runs once the question is open, so an answer can
    /// never arrive before the wait starts.  True only for an answer of yes.
    bool Ask( const std::function<void()>& aShown )
    {
        std::unique_lock<std::mutex> lock( m_mutex );
        m_open = true;
        m_answer = false;
        m_answered = false;
        lock.unlock();

        aShown();

        lock.lock();
        m_cv.wait( lock, [&]() { return m_answered || m_cancelled; } );
        m_open = false;
        return m_answered && m_answer && !m_cancelled;
    }

    /// Ignored when no question is open.
    void Answer( bool aYes )
    {
        std::lock_guard<std::mutex> lock( m_mutex );

        if( !m_open )
            return;

        m_answer = aYes;
        m_answered = true;
        m_cv.notify_all();
    }

    void Cancel()
    {
        std::lock_guard<std::mutex> lock( m_mutex );
        m_cancelled = true;
        m_cv.notify_all();
    }

    /// Clears a previous Cancel() for the next run.
    void Reset()
    {
        std::lock_guard<std::mutex> lock( m_mutex );
        m_cancelled = false;
    }

private:
    std::mutex              m_mutex;
    std::condition_variable m_cv;
    bool                    m_open = false;
    bool                    m_answer = false;
    bool                    m_answered = false;
    bool                    m_cancelled = false;
};

#endif
