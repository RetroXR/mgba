/* Copyright (c) 2013-2026 Jeffrey Pfau
 *
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at http://mozilla.org/MPL/2.0/. */
#ifndef GB_IR_NETLINK_H
#define GB_IR_NETLINK_H

#include <mgba-util/common.h>

CXX_GUARD_START

#include <mgba/core/timing.h>
#include <mgba/gb/interface.h>

#include "libretro.h"
#include "gb_link_ports.h"

/* A Game Boy Color's infrared port carried by the frontend's link bus, as
 * "gbc-ir", on a port of its own beside the cable's: what a lead joins and
 * what two units facing each other join are different things.
 *
 * WHAT CROSSES. One message, LEVEL: this machine's LED changed, and when,
 * laid out as libretro-common/link/PROTOCOLS.md gives it and shared byte for
 * byte with gambatte. RP is a lamp and an eye, and every protocol over it is
 * the game flashing the one and timing the other, so the one thing this must
 * not do is move two edges by different amounts: every edge of a burst is
 * stamped the same distance after it happened, never before the promise, and
 * applied at its landing tick.
 *
 * HOW MANY. Light is not a cable: every unit on the bus sees every other, and
 * the receiver reads lit while any of them is.
 *
 * WHAT DOES NOT. The receiver's warm-up and its fading on a light that stays
 * on, a unit seeing its own LED, and the port a HuC1 or HuC3 cartridge carries.
 */

/* Room for a peer toggling its LED as fast as a Game Boy can write a register,
 * for as long as an idle horizon lasts. */
enum { GBIR_EDGE_MAX = 1024 };

struct GBIRNetlinkEdge {
	uint64_t tick;
	uint8_t from;
	uint8_t on;
};

struct GBIRNetlink {
	struct GBInfraredDriver d;
	struct GBLinkPort port;

	const struct retro_link_interface* link;
	unsigned portNumber;

	int selfId;
	unsigned peers;

	/* The highest promise published and the last stamp. */
	uint64_t promise;
	uint64_t lastStamp;

	/* RP as last written, the LED out of it, and the LED as the peers last
	 * heard it. */
	uint8_t rp;
	bool led;
	bool told;

	/* How far after it happened an edge is stamped: the latency, unless a
	 * promise made while idle reaches further, and then it stays further
	 * for the rest of that burst. */
	uint64_t delay;
	uint64_t lastEdge;
	bool edgeSeen;

	/* Which peers' LEDs are lit, one bit a peer. */
	uint32_t lit;

	/* Peers' edges, in landing order, not yet landed. */
	struct GBIRNetlinkEdge edges[GBIR_EDGE_MAX];
	unsigned edgeHead;
	unsigned edgeCount;
	bool overflowed;
};

void GBIRNetlinkCreate(struct GBIRNetlink*, const struct retro_link_interface* link, unsigned port);
void GBIRNetlinkDestroy(struct GBIRNetlink*);
bool GBIRNetlinkAttached(const struct GBIRNetlink*);

/* The port's record in a state, at a frame edge: fixed size. */
size_t GBIRNetlinkStateSize(void);
void GBIRNetlinkSave(struct GBIRNetlink*, uint8_t* out);
void GBIRNetlinkLoad(struct GBIRNetlink*, const uint8_t* in);
/* A state with no record of the port was loaded: forget the peers. */
void GBIRNetlinkForget(struct GBIRNetlink*);

CXX_GUARD_END

#endif
