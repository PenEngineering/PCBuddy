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

#ifndef PCBUDDY_LENGTH_TUNER_H
#define PCBUDDY_LENGTH_TUNER_H

#include <pcbuddy/pcb/track_builder.h>


/**
 * Lengthen new tracks by about aExtra with trombone meanders: one-sided bumps with 45 degree
 * corners and legs at least three clearances apart, on the longest straight segments first, their
 * height limited to what clears the board (CheckItems), trying either side.  Segments of aBuilt are
 * replaced in place.  Returns the length added, which falls short of aExtra when there is no room.
 */
int AddMeanders( BOARD& aBoard, BUILT& aBuilt, int aExtra );

#endif
