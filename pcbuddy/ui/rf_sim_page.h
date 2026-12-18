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


#ifndef PCBUDDY_RF_SIM_PAGE_H
#define PCBUDDY_RF_SIM_PAGE_H

class PCB_EDIT_FRAME;
class wxWindow;


/// The RF tab of the simulation window: pick two pads and a band, run openEMS, read S11 and S21 off a plot.
wxWindow* NewRfSimPage( wxWindow* aParent, PCB_EDIT_FRAME* aFrame );

#endif
