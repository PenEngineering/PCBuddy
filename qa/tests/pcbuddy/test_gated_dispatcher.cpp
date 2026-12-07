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

#include <boost/test/unit_test.hpp>

#include <pcbuddy/agent/gated_dispatcher.h>

#include <chrono>
#include <condition_variable>
#include <deque>
#include <thread>

using namespace std::chrono;


namespace
{

/// A stand-in UI thread: runs posted tasks in order, delayed ones when due.
class FAKE_UI
{
public:
    FAKE_UI() : m_thread( [this]() { loop(); } ) {}

    ~FAKE_UI()
    {
        {
            std::lock_guard<std::mutex> lock( m_mutex );
            m_quit = true;
        }

        m_cv.notify_all();
        m_thread.join();
    }

    void Post( std::function<void()> aTask ) { PostLater( std::move( aTask ), milliseconds( 0 ) ); }

    void PostLater( std::function<void()> aTask, milliseconds aDelay )
    {
        {
            std::lock_guard<std::mutex> lock( m_mutex );
            m_tasks.push_back( { steady_clock::now() + aDelay, std::move( aTask ) } );
        }

        m_cv.notify_all();
    }

    std::thread::id Id() const { return m_thread.get_id(); }

private:
    void loop()
    {
        std::unique_lock<std::mutex> lock( m_mutex );

        while( !m_quit )
        {
            auto now = steady_clock::now();
            auto it = std::find_if( m_tasks.begin(), m_tasks.end(),
                                    [&]( const auto& t ) { return t.first <= now; } );

            if( it == m_tasks.end() )
            {
                m_cv.wait_for( lock, milliseconds( 10 ) );
                continue;
            }

            auto task = std::move( it->second );
            m_tasks.erase( it );
            lock.unlock();
            task();
            lock.lock();
        }
    }

    std::mutex                                                m_mutex;
    std::condition_variable                                   m_cv;
    std::deque<std::pair<steady_clock::time_point, std::function<void()>>> m_tasks;
    bool                                                      m_quit = false;
    std::thread                                               m_thread;
};


struct DISPATCH_FIXTURE
{
    DISPATCH_FIXTURE() :
            dispatcher( [this]( auto t ) { ui.Post( std::move( t ) ); },
                        [this]( auto t, auto d ) { ui.PostLater( std::move( t ), d ); },
                        [this]() { return busy.load(); } )
    {
    }

    std::atomic<bool> busy{ false };
    FAKE_UI           ui;
    GATED_DISPATCHER  dispatcher;
};

} // namespace


BOOST_FIXTURE_TEST_SUITE( GatedDispatcher, DISPATCH_FIXTURE )


BOOST_AUTO_TEST_CASE( RunsOnUiThreadWhenIdle )
{
    std::thread::id where;
    nlohmann::json  r = dispatcher.Run( [&]() { where = std::this_thread::get_id(); return nlohmann::json( 7 ); },
                                       seconds( 2 ) );

    BOOST_CHECK_EQUAL( r, 7 );
    BOOST_CHECK( where == ui.Id() );
}


BOOST_AUTO_TEST_CASE( WaitsWhileBusy )
{
    busy = true;
    std::atomic<bool> ran{ false };

    std::thread unblock( [&]() {
        std::this_thread::sleep_for( milliseconds( 250 ) );
        BOOST_CHECK( !ran );
        busy = false;
    } );

    auto start = steady_clock::now();
    dispatcher.Run( [&]() { ran = true; return nlohmann::json( 1 ); }, seconds( 3 ) );
    auto took = duration_cast<milliseconds>( steady_clock::now() - start ).count();
    unblock.join();

    BOOST_CHECK( ran );
    BOOST_CHECK_GE( took, 240 );
    BOOST_CHECK_LE( took, 550 ); // within 300 ms of becoming idle
}


BOOST_AUTO_TEST_CASE( TimesOutAndNeverRunsLate )
{
    busy = true;
    std::atomic<bool> ran{ false };

    BOOST_CHECK_THROW( dispatcher.Run( [&]() { ran = true; return nlohmann::json(); }, seconds( 1 ) ),
                       TOOL_ERROR );

    busy = false;
    std::this_thread::sleep_for( milliseconds( 300 ) );
    BOOST_CHECK( !ran ); // an abandoned call must not apply after the model was told it failed
}


BOOST_AUTO_TEST_CASE( QueuedWorkAfterDestructionTouchesNothing )
{
    std::vector<std::function<void()>> queued;
    std::atomic<int>                   busyCalls{ 0 };

    {
        GATED_DISPATCHER d( [&]( auto t ) { queued.push_back( std::move( t ) ); },
                            [&]( auto t, auto ) { queued.push_back( std::move( t ) ); },
                            [&]() { ++busyCalls; return true; } );

        // Times out with its attempt still queued
        BOOST_CHECK_THROW( d.Run( []() { return nlohmann::json(); }, seconds( 1 ) ), TOOL_ERROR );
    }

    // The host is gone; a task the UI thread still holds must do nothing, not even ask the frame
    for( auto& task : queued )
        task();

    BOOST_CHECK_EQUAL( busyCalls.load(), 0 );
}


BOOST_AUTO_TEST_CASE( CancelUnblocks )
{
    busy = true;

    std::thread cancel( [&]() {
        std::this_thread::sleep_for( milliseconds( 100 ) );
        dispatcher.Cancel();
    } );

    auto start = steady_clock::now();
    BOOST_CHECK_THROW( dispatcher.Run( []() { return nlohmann::json(); }, seconds( 10 ) ), TOOL_ERROR );
    cancel.join();

    BOOST_CHECK_LT( duration_cast<milliseconds>( steady_clock::now() - start ).count(), 1000 );
}


BOOST_AUTO_TEST_CASE( ToolExceptionPropagates )
{
    BOOST_CHECK_THROW( dispatcher.Run( []() -> nlohmann::json { throw TOOL_ERROR( "no J9" ); }, seconds( 2 ) ),
                       TOOL_ERROR );
}


BOOST_AUTO_TEST_SUITE_END()
