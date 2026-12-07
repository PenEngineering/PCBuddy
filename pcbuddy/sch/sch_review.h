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


#ifndef PCBUDDY_SCH_REVIEW_H
#define PCBUDDY_SCH_REVIEW_H

#include <schematic.h>

#include <functional>
#include <memory>
#include <string>
#include <vector>

class COMMIT;
class PROPOSAL;


/**
 * Review of what the agent added to a schematic in Manual mode.  The items are already in the
 * sheet; Accept keeps them as one undo step, Reject takes them out.  Listens to the schematic
 * so an item the user edits or deletes during the review stops being the agent's.
 */
class SCH_REVIEW : public SCHEMATIC_LISTENER
{
public:
    using COMMIT_MAKER = std::function<std::unique_ptr<COMMIT>()>;

    SCH_REVIEW( SCHEMATIC& aSchematic, COMMIT_MAKER aMakeCommit );
    ~SCH_REVIEW() override;

    /// Start reviewing aProposal, which must outlive the review.
    void Begin( PROPOSAL& aProposal );

    /// Keep the changes as one undo step.
    void Accept();

    /// Remove every item still in the proposal.
    void Reject();

    /// Keep one change as it is (it leaves the proposal) or take just that item out.
    void Keep( const KIID& aId );
    void Undo( const KIID& aId );

    bool Active() const { return m_proposal != nullptr; }

    /// While true the listener ignores schematic changes: they are the agent's own.
    void SetAgentEditing( bool aOn ) { m_agentEditing = aOn; }

    /// What the user did to the proposal since the last call, for the agent's next message.
    std::vector<std::string> TakeNotes();

    void OnSchItemsChanged( SCHEMATIC& aSch, std::vector<SCH_ITEM*>& aItems ) override;
    void OnSchItemsRemoved( SCHEMATIC& aSch, std::vector<SCH_ITEM*>& aItems ) override;

private:
    SCHEMATIC&   m_schematic;
    COMMIT_MAKER m_makeCommit;
    PROPOSAL*    m_proposal = nullptr;
    bool         m_agentEditing = false;
    std::vector<std::string> m_notes;
};

#endif
