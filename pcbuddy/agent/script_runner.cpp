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

#include <pcbuddy/agent/script_runner.h>

#ifndef _WIN32
#include <cerrno>
#include <csignal>
#include <cstring>
#include <poll.h>
#include <spawn.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <unistd.h>

#ifdef __APPLE__
#include <crt_externs.h>
#define environ ( *_NSGetEnviron() ) // a dylib cannot link to environ
#else
extern char** environ;
#endif

#ifndef MSG_NOSIGNAL
#define MSG_NOSIGNAL 0 // macOS: SO_NOSIGPIPE is set on the socket instead
#endif


namespace
{
const size_t OUTPUT_MAX = 65536;

/// Defines tool() and runs the script.  A line starting with \x01 is a tool call; the rest is output.
const char* PRELUDE = R"(import sys, json
def tool(name, **args):
    sys.__stdout__.write("\x01" + json.dumps({"tool": name, "args": args}) + "\n")
    sys.__stdout__.flush()
    reply = json.loads(sys.stdin.readline())
    if not reply["ok"]:
        raise RuntimeError(reply["result"])
    result = reply["result"]
    try:
        return json.loads(result)
    except ValueError:
        return result
exec(compile(sys.argv[1], "script", "exec"), {"tool": tool, "__name__": "__main__"})
)";
} // namespace
#endif


SCRIPT_RESULT RunScript( const std::string& aCode,
                         const std::function<nlohmann::json( const nlohmann::json& )>& aOnCall,
                         const std::atomic<bool>& aCancel, std::chrono::seconds aTimeout )
{
#ifdef _WIN32
    return { false, "Scripts are not supported on Windows yet" };
#else
    int fds[2];

    if( socketpair( AF_UNIX, SOCK_STREAM, 0, fds ) != 0 )
        return { false, std::string( "socketpair: " ) + strerror( errno ) };

#ifdef SO_NOSIGPIPE
    int on = 1;
    setsockopt( fds[0], SOL_SOCKET, SO_NOSIGPIPE, &on, sizeof( on ) );
#endif

    std::string python = "python3", unbuffered = "-u", flag = "-c", prelude = PRELUDE, code = aCode;
    char*       argv[] = { python.data(), unbuffered.data(), flag.data(), prelude.data(), code.data(), nullptr };

    posix_spawn_file_actions_t actions;
    posix_spawn_file_actions_init( &actions );

    for( int fd = 0; fd <= 2; fd++ )
        posix_spawn_file_actions_adddup2( &actions, fds[1], fd );

    posix_spawn_file_actions_addclose( &actions, fds[0] );
    posix_spawn_file_actions_addclose( &actions, fds[1] );

    // Its own process group, so what it starts is killed with it
    posix_spawnattr_t attr;
    posix_spawnattr_init( &attr );
    posix_spawnattr_setflags( &attr, POSIX_SPAWN_SETPGROUP );
    posix_spawnattr_setpgroup( &attr, 0 );

    pid_t pid = 0;
    int   err = posix_spawnp( &pid, argv[0], &actions, &attr, argv, environ );

    posix_spawn_file_actions_destroy( &actions );
    posix_spawnattr_destroy( &attr );
    close( fds[1] );

    if( err != 0 )
    {
        close( fds[0] );
        return { false, std::string( "cannot run python3: " ) + strerror( err ) };
    }

    auto          deadline = std::chrono::steady_clock::now() + aTimeout;
    SCRIPT_RESULT result;
    std::string   line;
    std::string   stopped;

    auto keep = [&]( const std::string& aText )
    {
        result.output += aText;

        if( result.output.size() > OUTPUT_MAX )
            result.output.erase( 0, result.output.size() - OUTPUT_MAX );
    };

    while( true )
    {
        if( aCancel )
            stopped = "stopped by the user";
        else if( std::chrono::steady_clock::now() > deadline )
            stopped = "timed out";

        if( !stopped.empty() )
            break;

        pollfd wait = { fds[0], POLLIN, 0 };

        if( poll( &wait, 1, 100 ) <= 0 )
            continue;

        char    buffer[4096];
        ssize_t n = read( fds[0], buffer, sizeof( buffer ) );

        if( n <= 0 )
            break;

        for( ssize_t i = 0; i < n; i++ )
        {
            line += buffer[i];

            if( buffer[i] != '\n' && line.size() < OUTPUT_MAX )
                continue;

            nlohmann::json call = line[0] == '\x01' ? nlohmann::json::parse( line.substr( 1 ), nullptr, false )
                                                    : nlohmann::json();

            if( call.is_object() )
            {
                std::string reply = aOnCall( call ).dump( -1, ' ', false,
                                                          nlohmann::json::error_handler_t::replace ) + "\n";

                for( size_t sent = 0; sent < reply.size(); )
                {
                    ssize_t m = send( fds[0], reply.data() + sent, reply.size() - sent, MSG_NOSIGNAL );

                    if( m <= 0 )
                        break;

                    sent += m;
                }
            }
            else
            {
                keep( line );
            }

            line.clear();
        }
    }

    keep( line );
    close( fds[0] );

    int   status = 0;
    pid_t done = 0;

    // The socket closed, so the script is ending: give it a moment to say how
    for( int i = 0; stopped.empty() && i < 100 && done == 0; i++ )
    {
        done = waitpid( pid, &status, WNOHANG );

        if( done == 0 )
            usleep( 10000 );
    }

    kill( -pid, SIGKILL ); // ends what the script left running, too

    if( done == 0 )
        waitpid( pid, &status, 0 );

    result.ok = stopped.empty() && WIFEXITED( status ) && WEXITSTATUS( status ) == 0;

    if( !stopped.empty() )
        keep( "\n[script " + stopped + "]" );

    return result;
#endif
}
