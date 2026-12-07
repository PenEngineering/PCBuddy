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

#ifndef PCBUDDY_PROPOSAL_H
#define PCBUDDY_PROPOSAL_H

#include <commit.h>
#include <kiid.h>
#include <wx/string.h>

#include <functional>
#include <string>
#include <memory>
#include <vector>

class EDA_ITEM;


/// What the model gives the proposal: find a live item by id, and swap its editable data with an image.
struct PROPOSAL_MODEL
{
    std::function<EDA_ITEM*( const KIID& )>         resolve;
    std::function<void( EDA_ITEM* aLive, EDA_ITEM* aImage )> swap;
};


/// One change the agent made.  before is the item as it was (null for an added item).
struct PROPOSED_CHANGE
{
    KIID                      id;
    CHANGE_TYPE               type;
    std::unique_ptr<EDA_ITEM> before;
    wxString                  label;
};


/// One change to settings that are not board items: a net class, a design rule, a stackup layer.
struct SETTINGS_CHANGE
{
    KIID                  id;
    std::string           key;     ///< what was changed; later changes of the same key share this row
    wxString              label;   ///< the change list row, e.g. "Net class USB: track width 0.3 mm"
    std::function<void()> restore; ///< puts the settings back as they were before the first change
};


/**
 * The settings changes of a run, kept so they can be put back.  KiCad's undo list holds board items
 * only, so settings are undone from here: in Manual by Reject or by Undo of their row (the proposal
 * owns one), in Auto by undoing the run.
 */
class SETTINGS_CHECKPOINT
{
public:
    /// Call after applying the change, with aRestore holding the state from before it.  The first
    /// record of aKey keeps its restore; a later one only updates the label.
    void Record( const std::string& aKey, const wxString& aLabel, std::function<void()> aRestore );

    const std::vector<SETTINGS_CHANGE>& Changes() const { return m_changes; }

    /// Keep the change as it is: it leaves the checkpoint.
    void Release( const KIID& aId );

    void RestoreOne( const KIID& aId );

    /// Put every change back, newest first, and return how many there were.
    int RestoreAll();

    /// Keep every change.
    void Clear() { m_changes.clear(); }

private:
    std::vector<SETTINGS_CHANGE> m_changes;
};


/**
 * The changes of one agent run, applied to the live board and still open to review.  Reject puts
 * the items back, Accept turns the run into one commit.  An item the user took over is released and
 * left as it is.  Settings changes ride along in Settings() and are put back or kept with the items.
 */
class PROPOSAL
{
public:
    explicit PROPOSAL( PROPOSAL_MODEL aModel ) : m_model( std::move( aModel ) ) {}

    /// Call before applying the change.  The first record of an item keeps its original state.
    /// When the change is already applied, \a aBefore is the item's state from before it.
    void Record( EDA_ITEM* aItem, CHANGE_TYPE aType, const wxString& aLabel, const EDA_ITEM* aBefore = nullptr );

    const std::vector<PROPOSED_CHANGE>& Changes() const { return m_changes; }

    SETTINGS_CHECKPOINT& Settings() { return m_settings; }

    /// No item and no settings change is left to review.
    bool Empty() const { return m_changes.empty() && m_settings.Changes().empty(); }

    bool Contains( const KIID& aId ) const;

    /// One (id, description) pair per change, for the review list.
    std::vector<std::pair<std::string, std::string>> Summary() const;

    /// The user took the item over: drop it from the proposal and keep its current state.
    void Release( const KIID& aId );

    /// A dependency of the item was deleted: drop it and restore nothing.
    void Drop( const KIID& aId );

    /// Restore every remaining change into aCommit; the caller pushes it.
    void RejectAll( COMMIT& aCommit );
    void RejectOne( const KIID& aId, COMMIT& aCommit );

    /// Stage every remaining change, already applied, in aCommit so one push is one undo step.
    void AcceptAll( COMMIT& aCommit );

private:
    void reject( PROPOSED_CHANGE& aChange, COMMIT& aCommit );

    PROPOSAL_MODEL               m_model;
    std::vector<PROPOSED_CHANGE> m_changes;
    SETTINGS_CHECKPOINT          m_settings;
    std::vector<std::unique_ptr<EDA_ITEM>> m_spent; ///< swapped-out images, kept until the proposal ends
};

#endif
