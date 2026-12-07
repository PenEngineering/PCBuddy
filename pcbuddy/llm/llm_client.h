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

#ifndef PCBUDDY_LLM_CLIENT_H
#define PCBUDDY_LLM_CLIENT_H

#include "providers.h"
#include "sse_parser.h"

#include <pcbuddy/pcbuddy_api.h>

#include <atomic>
#include <mutex>


/// A streaming chat backend.  The agent depends on this so tests can script it.
class LLM_BACKEND
{
public:
    virtual ~LLM_BACKEND() = default;

    /**
     * Send \a aRequest and stream the reply through \a aEvents.
     *
     * @return false and set \a aError on an HTTP or network error, a stream error event, or
     *         when \a aCancel becomes true ("cancelled").
     */
    virtual bool Stream( const nlohmann::json& aRequest, LLM_EVENTS& aEvents,
                         const std::atomic<bool>& aCancel, std::string& aError ) = 0;

    /// The model's context window in tokens as the provider reports it, or 0 when unknown.
    virtual long ContextWindow() { return 0; }

    /// Whether a tool result may carry an image block.  Anthropic does; DeepSeek's endpoint does not.
    virtual bool SupportsToolImages() { return true; }
};


/// Anthropic Messages API over libcurl.
class PCBUDDY_API LLM_CLIENT : public LLM_BACKEND
{
public:
    LLM_CLIENT( const PROVIDER& aProvider, const std::string& aApiKey ) :
            m_provider( aProvider ),
            m_apiKey( aApiKey )
    {
    }

    bool Stream( const nlohmann::json& aRequest, LLM_EVENTS& aEvents,
                 const std::atomic<bool>& aCancel, std::string& aError ) override;

    /// Asked of the provider once per client: Anthropic's models endpoint (max_input_tokens) or
    /// DeepSeek's (context_window).  0 when the provider does not say or cannot be reached.
    long ContextWindow() override;

    bool SupportsToolImages() override { return m_provider.id != "deepseek"; }

private:
    std::mutex  m_windowMutex;
    long        m_window = -1; ///< -1: not asked yet
    PROVIDER    m_provider;
    std::string m_apiKey;
};

#endif
