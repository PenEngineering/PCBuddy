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


#ifndef PCBUDDY_NET_ROLES_H
#define PCBUDDY_NET_ROLES_H

#include <pcbuddy/pcb/rules_table.h>

#include <layer_ids.h>

#include <optional>

class BOARD;
class FOOTPRINT;
class NETINFO_ITEM;
class PAD;
class PCB_TRACK;


/**
 * STRAT-001: the role of a net, from its net class name, its name, its pad pin types and the
 * footprints it touches, in that order.  nullopt means the role is unknown, so the rules that
 * need one go to `unchecked`.
 */
std::optional<NET_ROLE> NetRole( const BOARD& aBoard, const NETINFO_ITEM& aNet );

/// A net whose return current must not meet a cut plane: clock, RF, USB, SDIO, QSPI or SPI.
bool IsFastNet( const BOARD& aBoard, const NETINFO_ITEM& aNet );

/// A hard-switched node (FET gate, bridge phase, bootstrap, converter SW): it stays off plane layers.
bool IsSwitchingNet( const BOARD& aBoard, const NETINFO_ITEM& aNet );

/// True when aNet reaches the supply pins (pin function 3V3, or pad 2) of an ESP32-S3 module (PWR-013).
bool IsEsp32S3SupplyNet( const BOARD& aBoard, const NETINFO_ITEM& aNet );

/// A two-pad capacitor (reference C*) between a power net and a ground net, on a board.
bool IsDecouplingCap( const FOOTPRINT& aFootprint );

/// A crystal or oscillator: reference Y* or X*, or a library name with CRYSTAL or XTAL.
bool IsCrystal( const FOOTPRINT& aFootprint );

/// What the engine uses when the AI leaves a width or via size out.
struct DEFAULTS
{
    int  widthIU;
    int  viaSizeIU;
    int  viaDrillIU;
    bool arcCorners;
};

/**
 * STRAT-002: width is the larger of the net class width (or the board default) and the role floor
 * (PWR-013 on the ESP32-S3 supply, PWR-014 on other power nets); vias are the net class via, else
 * 0.3/0.6 mm for power and ground and 0.2/0.4 mm for signals, never below MFG-004; arcCorners on
 * RF and USB nets (HS-028).
 */
DEFAULTS DefaultsFor( const BOARD& aBoard, const NETINFO_ITEM& aNet, PCB_LAYER_ID aLayer );

/// Within this reach (1 mm) of a pad of its net, a track may narrow to that pad's StubWidth.
constexpr int STUB_REACH = 1000000;

/// The widest track that joins aPad without reading as a bar of pad width: half the pad's narrow side.
int StubWidth( const PAD& aPad );

/**
 * The narrowest StubWidth among the pads of aTrack's net within STUB_REACH of it, or INT_MAX: a
 * width rule asks no more than this of a stub into a small pad.
 */
int StubWidthNear( const BOARD& aBoard, const PCB_TRACK& aTrack );

#endif
