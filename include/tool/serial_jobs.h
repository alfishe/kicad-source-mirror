/*
 * This program source code file is part of KiCad, a free EDA CAD application.
 *
 * Copyright The KiCad Developers, see AUTHORS.txt for contributors.
 *
 * This program is free software; you can redistribute it and/or
 * modify it under the terms of the GNU General Public License
 * as published by the Free Software Foundation; either version 2
 * of the License, or (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <https://www.gnu.org/licenses/>.
 */

#ifndef TOOL_SERIAL_JOBS_H
#define TOOL_SERIAL_JOBS_H

#include <deque>
#include <functional>
#include <utility>

/**
 * Runs jobs one after the other.
 *
 * A job that sends a tool event also runs the actions waiting in the tool queue, inside itself.  A job
 * given while another one runs waits here until that one has ended.
 */
class SERIAL_JOBS
{
public:
    void Run( std::function<void()> aJob )
    {
        m_jobs.push_back( std::move( aJob ) );

        if( m_running )
            return;

        struct RUNNING
        {
            SERIAL_JOBS& jobs;

            RUNNING( SERIAL_JOBS& aJobs ) : jobs( aJobs ) { jobs.m_running = true; }

            ~RUNNING()
            {
                jobs.m_running = false;
                jobs.m_jobs.clear();
            }
        } running( *this );

        while( !m_jobs.empty() )
        {
            std::function<void()> job = std::move( m_jobs.front() );
            m_jobs.pop_front();
            job();
        }
    }

private:
    std::deque<std::function<void()>> m_jobs;
    bool                              m_running = false;
};

#endif // TOOL_SERIAL_JOBS_H
