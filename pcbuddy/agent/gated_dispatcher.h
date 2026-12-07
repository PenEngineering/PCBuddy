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

#ifndef PCBUDDY_GATED_DISPATCHER_H
#define PCBUDDY_GATED_DISPATCHER_H

#include "tool_registry.h"
#include "ui_dispatcher.h"

#include <atomic>
#include <condition_variable>
#include <memory>
#include <mutex>


/**
 * UI_DISPATCHER that runs work only while the editor is idle.
 *
 * The UI toolkit is injected: \a aPost queues a task on the UI thread, \a aPostLater queues one
 * after a delay, and \a aBusy is asked on the UI thread whether the user is mid-action (an
 * interactive tool, a modal dialog, a drag).  A frame adapter supplies wx implementations.
 */
class GATED_DISPATCHER : public UI_DISPATCHER
{
public:
    using TASK = std::function<void()>;

    GATED_DISPATCHER( std::function<void( TASK )>                          aPost,
                      std::function<void( TASK, std::chrono::milliseconds )> aPostLater,
                      std::function<bool()>                                aBusy ) :
            m_post( std::move( aPost ) ),
            m_postLater( std::move( aPostLater ) ),
            m_busy( std::move( aBusy ) )
    {
    }

    /// Unblocks every waiting Run(); each throws TOOL_ERROR( "cancelled" ).
    void Cancel() override
    {
        m_cancelled = true;
        std::lock_guard<std::mutex> lock( m_mutex );

        for( auto& job : m_jobs )
        {
            std::lock_guard<std::mutex> jobLock( job->mutex );
            job->cv.notify_all();
        }
    }

    /// Clears a previous Cancel() so the dispatcher can be used for the next run.
    void Reset() override { m_cancelled = false; }

    nlohmann::json Run( std::function<nlohmann::json()> aFn, std::chrono::seconds aTimeout ) override
    {
        auto job = std::make_shared<JOB>();
        job->fn = std::move( aFn );

        {
            std::lock_guard<std::mutex> lock( m_mutex );
            m_jobs.push_back( job );
        }

        m_post( [this, job, alive = std::weak_ptr<int>( m_alive )]() { attempt( job, alive ); } );

        std::unique_lock<std::mutex> lock( job->mutex );
        job->cv.wait_for( lock, aTimeout, [&]() { return job->done || m_cancelled; } );

        bool finished = job->done;
        job->abandoned = !finished; // a later attempt must not run it
        lock.unlock();

        {
            std::lock_guard<std::mutex> g( m_mutex );
            std::erase( m_jobs, job );
        }

        if( !finished )
            throw TOOL_ERROR( m_cancelled ? "cancelled"
                                          : "editor busy: the user is mid-action, nothing ran. Call this "
                                            "again; never fill in its result from memory" );

        if( job->error )
            std::rethrow_exception( job->error );

        return job->result;
    }

private:
    struct JOB
    {
        std::function<nlohmann::json()> fn;
        nlohmann::json                  result;
        std::exception_ptr              error;
        std::mutex                      mutex;
        std::condition_variable         cv;
        bool                            done = false;
        bool                            abandoned = false;
    };

    /// Runs on the UI thread.  The work runs under the job's lock, so a Run() that times out
    /// either sees it finished or stops it before it starts; it is never half-applied.
    /// A task still queued when the dispatcher (and the editor behind it) is gone is dropped by the
    /// alive token before it touches anything.
    void attempt( const std::shared_ptr<JOB>& aJob, const std::weak_ptr<int>& aAlive )
    {
        if( aAlive.expired() )
            return;

        {
            std::lock_guard<std::mutex> lock( aJob->mutex );

            if( aJob->abandoned )
                return;
        }

        if( m_busy() )
        {
            m_postLater( [this, aJob, aAlive]() { attempt( aJob, aAlive ); }, std::chrono::milliseconds( 100 ) );
            return;
        }

        std::lock_guard<std::mutex> lock( aJob->mutex );

        if( aJob->abandoned )
            return;

        try
        {
            aJob->result = aJob->fn();
        }
        catch( ... )
        {
            aJob->error = std::current_exception();
        }

        aJob->done = true;
        aJob->cv.notify_all();
    }

    std::function<void( TASK )>                            m_post;
    std::function<void( TASK, std::chrono::milliseconds )> m_postLater;
    std::function<bool()>                                  m_busy;
    std::shared_ptr<int>                                   m_alive = std::make_shared<int>( 0 );
    std::atomic<bool>                                      m_cancelled{ false };
    std::mutex                                             m_mutex;
    std::vector<std::shared_ptr<JOB>>                      m_jobs;
};

#endif
