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

#ifndef PCBUDDY_PCB_REVIEW_H
#define PCBUDDY_PCB_REVIEW_H

#include <board.h>
#include <kiid.h>

#include <functional>
#include <memory>
#include <string>
#include <vector>

class BOARD_COMMIT;
class PROPOSAL;


/// The editor's undo list as the review sees it; index 0 is the oldest entry.
struct UNDO_ACCESS
{
    std::function<size_t()>                depth;
    std::function<std::string( size_t )>   label;
    std::function<void()>                  undoOne;
};


/// The label prefix of every undo entry the agent makes in Auto mode.
inline const std::string PCBUDDY_RUN_PREFIX = "PCBuddy run ";


/**
 * The review of an agent run on a board, without a UI: the proposal being reviewed, the hand-edit
 * rules, and the undo marker of an Auto run.  The editor draws the highlights and the Accept/Reject
 * bar from this.
 */
class PCB_REVIEW : public BOARD_LISTENER
{
public:
    using COMMIT_MAKER = std::function<std::unique_ptr<BOARD_COMMIT>()>;
    using FOCUS = std::function<void( const KIID& )>;

    PCB_REVIEW( BOARD& aBoard, COMMIT_MAKER aMakeCommit, UNDO_ACCESS aUndo, FOCUS aFocus = nullptr );
    ~PCB_REVIEW() override;

    /// Start reviewing aProposal, which must outlive the review.
    void Begin( PROPOSAL& aProposal );

    /// Keep the changes as one undo step.
    void Accept();

    /// Put every item still in the proposal back.
    void Reject();

    /// Keep one change as it is (it leaves the proposal) or put just that item back.
    void Keep( const KIID& aId );
    void Undo( const KIID& aId );

    /// Record what aCommit has staged as additions and removals, before it is pushed, so copper
    /// the routing tools draw or delete can be rejected.  Items the proposal already holds are kept.
    void RecordStaged( BOARD_COMMIT& aCommit );

    /// Move the focus to the next (+1) or previous (-1) change and tell the editor.
    void Step( int aDir );

    bool Active() const { return m_proposal != nullptr; }

    /// While true the listener ignores board changes: they are the agent's own.
    void SetAgentEditing( bool aOn ) { m_agentEditing = aOn; }

    /// What the user did to the proposal since the last call, for the agent's next message.
    std::vector<std::string> TakeNotes();

    /// Auto mode: remember where run aRun starts in the undo list.
    void BeginRun( int aRun );

    struct REVERT_RESULT
    {
        bool needsConfirm = false; ///< entries that are not the agent's lie above the marker; nothing was undone
        int  undone = 0;
    };

    /// Undo back to the run's marker.  With aForce false it undoes nothing and asks first if the
    /// user's own edits lie above the marker.
    REVERT_RESULT RevertRun( bool aForce );

    void OnBoardItemChanged( BOARD& aBoard, BOARD_ITEM* aItem ) override;
    void OnBoardItemRemoved( BOARD& aBoard, BOARD_ITEM* aItem ) override;

    /// A commit reports its changes only here, so this is where the user's own edits arrive.
    void OnBoardCompositeUpdate( BOARD& aBoard, std::vector<BOARD_ITEM*>& aAdded, std::vector<BOARD_ITEM*>& aRemoved,
                                 std::vector<BOARD_ITEM*>& aChanged ) override;

private:
    void end();

    BOARD&       m_board;
    COMMIT_MAKER m_makeCommit;
    UNDO_ACCESS  m_undo;
    FOCUS        m_focus;
    PROPOSAL*    m_proposal = nullptr;
    bool         m_agentEditing = false;
    int          m_cursor = -1;
    int          m_run = 0;
    size_t       m_markerDepth = 0;
    bool         m_runStarted = false; ///< Revert is only defined for a run that began
    std::vector<std::string> m_notes;
};

#endif
