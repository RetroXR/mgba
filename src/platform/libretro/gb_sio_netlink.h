/* Copyright (c) 2013-2026 Jeffrey Pfau
 *
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at http://mozilla.org/MPL/2.0/. */
#ifndef GB_SIO_NETLINK_H
#define GB_SIO_NETLINK_H

#include <mgba-util/common.h>

CXX_GUARD_START

#include <mgba/core/timing.h>
#include <mgba/internal/gb/sio.h>

#include "libretro.h"
#include "gb_link_ports.h"

/* A Game Boy link cable carried by the frontend's link bus, as "gb-sio".
 *
 * A Game Boy's serial port is two machines and one wire, and unlike a GBA's it
 * has no notion of a parent: whichever unit selects the internal clock (SC bit
 * 0) drives the transfer, and that is a choice the GUEST makes. So there are
 * two messages, laid out as libretro-common/link/PROTOCOLS.md gives them and
 * shared byte for byte with gambatte. A machine says what its serial register
 * holds and whether it is armed (STATE), and a machine that clocks a transfer
 * says so (CLOCK). Both are stamped at the sender's promise and acted on at
 * their landing ticks.
 *
 * The four-player adapter and the Game Boy Printer are not carried, and
 * anything past a pair is refused. */

enum { GBNL_PENDING_MAX = 16 };

struct GBSIONetlinkMessage {
	uint64_t tick;
	uint8_t type;
	uint8_t sb;
	uint8_t flags;
};

struct GBSIONetlink {
	struct GBSIODriver d;
	struct GBLinkPort port;

	const struct retro_link_interface* link;
	unsigned portNumber;

	int selfId;
	unsigned peers;

	/* The highest promise published, below which nothing is stamped, and the
	 * last stamp, below which nothing later is. */
	uint64_t promise;
	uint64_t lastStamp;

	/* Short while the cable is in use or ran at the fast rate. */
	uint64_t horizon;
	bool fastSeen;
	uint64_t lastClock;
	bool clockSeen;

	/* The peer's serial register, as of its last STATE that has landed. */
	uint8_t peerSb;
	bool peerArmed;

	/* What this machine last told the bus. */
	uint8_t lastSb;
	uint8_t lastFlags;
	bool published;

	/* A transfer this machine is in the middle of. */
	uint64_t busyUntil;
	bool busy;

	/* A CLOCK that has landed, waiting for this machine to be armed. */
	bool clockReady;
	uint64_t clockAt;
	uint8_t clockSb;
	bool clockFast;

	/* Taken off the bus, in landing order, not yet landed. */
	struct GBSIONetlinkMessage pending[GBNL_PENDING_MAX];
	unsigned pendingCount;
};

void GBSIONetlinkCreate(struct GBSIONetlink*, const struct retro_link_interface* link, unsigned port);
void GBSIONetlinkDestroy(struct GBSIONetlink*);
bool GBSIONetlinkAttached(const struct GBSIONetlink*);

/* The port's record in a state, at a frame edge: fixed size. It holds the
 * serial port's transfer too, which mGBA's own state leaves out. */
size_t GBSIONetlinkStateSize(void);
void GBSIONetlinkSave(struct GBSIONetlink*, uint8_t* out);
void GBSIONetlinkLoad(struct GBSIONetlink*, const uint8_t* in);
/* A state with no record of the port was loaded: forget the other end. */
void GBSIONetlinkForget(struct GBSIONetlink*);

CXX_GUARD_END

#endif
