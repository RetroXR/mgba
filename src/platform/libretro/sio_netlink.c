/* Copyright (c) 2013-2026 Jeffrey Pfau
 *
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at http://mozilla.org/MPL/2.0/. */
#include "sio_netlink.h"

#include <mgba/internal/gba/gba.h>
#include <mgba/internal/gba/io.h>

#define NETLINK_PROTOCOL "gba-sio"

/* The GameCube lead. A different conversation entirely from the link cable, so a
 * different name: the bus refuses to join two ports that do not agree on one,
 * which is what stops a link lead being pushed into a GameCube socket. */
#define JOYLINK_PROTOCOL "gba-joy"

/* How long the GBA takes to answer a JOY bus command, from the command's
 * landing: its reply bytes at 250000 bits per second, then a 14 us stop bit.
 * These are the hardware figures Dolphin times the whole exchange with
 * (SIDevice_GetGBATransferTime), and it reads the reply at the exchange's end.
 * Each term is rounded down on its own, as Dolphin rounds its terms: rounding
 * the sum once is one cycle more, which lands some replies after Dolphin reads.
 * 1844 cycles for three bytes, 2918 for five and 770 for one. */
#define JOY_GBA_BITS_PER_SECOND 250000
#define JOY_GBA_STOP_BIT_NS 14000
#define JOY_REPLY_CYCLES(BYTES) \
	((uint64_t) (BYTES) * 8 * GBA_ARM7TDMI_FREQUENCY / JOY_GBA_BITS_PER_SECOND + \
	 (uint64_t) JOY_GBA_STOP_BIT_NS * GBA_ARM7TDMI_FREQUENCY / 1000000000)
/* The shortest reply, and so how far past a command's landing this port
 * promises to send nothing. */
#define JOY_REPLY_MIN_CYCLES JOY_REPLY_CYCLES(1)

/* Floor for the rendezvous grain, and what is used before a party is known.
 *
 * The floor is cost: every grain is a rendezvous between threads, so this cannot
 * go lower without the cores spending their time synchronising rather than
 * emulating. Measured on a four-handheld Quest session, the host coordinator's
 * wake path was 23.67% of all CPU cycles against 6.49% for the four emulators
 * put together, and a bench over that bus puts the cost dead linear in the
 * rendezvous RATE: at four machines, 27.5 ms of bus time at grain 256 against
 * 4.0 ms at 2048, with every other measured number unchanged.
 *
 * This is no longer the multiplayer ceiling as well; see _grainForMulti.
 *
 * The comment replaced here stated a quarter of the shortest transfer as the
 * rule and then used 256, which is a TWENTY-SECOND of a two-unit transfer, on
 * the strength of "at 1024 a good share of transfers completed with only one
 * half present". That measurement does not survive its own history. It was
 * written 2026-08-20 09:23, in the same commit as the first "get both halves of
 * a transfer" fix, and two more landed after it: the monotonic clock at 09:33,
 * and at 09:38 the one that matters -- a child latched its word when the start
 * MESSAGE arrived rather than when the master's clock reached the transfer,
 * which that commit describes as "a whole commit horizon earlier". That bug grew
 * WITH the horizon, so a larger grain made it worse, which is exactly what was
 * seen and blamed on the grain. Nobody re-measured after the fix. */
#define NETLINK_GRAIN 256
#define NETLINK_NEGOTIATING_GRAIN 512

/* And how often to look when there is nothing to look FOR.
 *
 * The grain above is sized so that the two halves of a transfer meet inside the
 * horizon. That constraint only exists while a transfer can actually happen: a
 * port with nobody on the far end has nothing to be late for, and the fine
 * grain is then pure overhead paid every 256 cycles for ever.
 *
 * Measured, on Four Swords Adventures with four handhelds: each machine's SIO
 * port made 9.8 MILLION calls into the bus over one run and blocked for zero
 * milliseconds in all of them, because no link lead was in it. Across four
 * handhelds that is 39 million round trips through the coordinator's lock,
 * competing with the ports that had real work to do. The audio crackled.
 *
 * One nominal video frame is still much faster than a person can seat a cable,
 * while reducing an uncabled port's membership polling by another factor of
 * about 68 compared with the former 4096-cycle interval. _refreshPeers returns
 * to the active grain as soon as a peer appears. */
#define NETLINK_IDLE_GRAIN (GBA_ARM7TDMI_FREQUENCY / 60)
#define NETLINK_CONNECTED_IDLE_GRAIN 4096
#define NETLINK_ACTIVE_HOLD GBA_ARM7TDMI_FREQUENCY
/* Once per video frame until acknowledged. Fast enough to repair an attachment
 * race before a person can reach the menu, without flooding a partially
 * populated four-seat bus whose live indices are temporarily sparse. */
#define STATE_ANNOUNCE_RETRY (GBA_ARM7TDMI_FREQUENCY / 60)
#define STATE_TOKEN_CARTRIDGE 0x80000000u
#define STATE_TOKEN_MULTIBOOT_READY 0x40000000u
#define STATE_TOKEN_FLAGS (STATE_TOKEN_CARTRIDGE | STATE_TOKEN_MULTIBOOT_READY)


/* Multiplayer's grain, which depends on how many machines are on the wire.
 *
 * A multiplayer transfer gets LONGER as the party grows -- 5755 cycles for two
 * units, 10486 for four -- so the constraint loosens with every handheld that
 * joins, while a constant tightens it for nobody's benefit. The party is the
 * only input: the BAUD is deliberately not consulted, and the fastest one is
 * assumed instead. A game may change baud at any time, and a horizon sized to a
 * slow baud would be invalidated by that write; sizing to the fastest means the
 * real transfer is only ever longer than the one planned for.
 *
 * One sixteenth of the shortest. The mechanism only needs the horizon to fit
 * inside the transfer: the master announces at commit = now + horizon, and a
 * peer reaches that horizon before latching its word. The master can only reach
 * the transfer's finish once the child has published far enough for it to,
 * which is commit + cycles - horizon >= commit whenever horizon <= cycles.
 * Half was fast, but it added 50 percent to every back-to-back transfer. The
 * e-Reader protocol has a fixed receive deadline and consistently aborted an
 * otherwise correct 999-word card at word 863; one eighth still reached only
 * word 984. One sixteenth keeps the commit delay inside that deadline while
 * retaining a useful rendezvous grain.
 *
 * Never below NETLINK_GRAIN, so a pair can never end up finer than it is today.
 */
static uint64_t _grainForMulti(struct GBASIONetlink* nl) {
	int32_t cycles;
	uint64_t grain;
	unsigned i;

	if (nl->peers < 2 || nl->peers > MAX_GBAS) {
		return NETLINK_GRAIN;
	}

	/* Only while the whole party is actually IN multiplayer.
	 *
	 * A coarse grain is a blind window: this machine looks at the wire once per
	 * grain and sees nothing in between. That is fine when everyone is settled in
	 * multiplayer and the only thing happening is transfers, and it is wrong
	 * during single-cartridge boot, where the machines flip between MULTI and
	 * NORMAL_32 repeatedly while the host hands the client a program. At a
	 * quarter of a multiplayer transfer the driver missed those turns and the
	 * upload never started: measured, the probe fell from 164258 messages and a
	 * busiest second of 11206 to 902 and 156, which is a handshake and nothing
	 * else.
	 *
	 * So the scaled grain is claimed only when every peer has announced the same
	 * mode this machine is in. Unseen counts as disagreement: a peer that has not
	 * spoken yet is not known to be anywhere.
	 *
	 * Mode agreement alone is insufficient for a three- or four-machine
	 * single-pak upload: long stretches of the BIOS protocol keep every machine
	 * in MULTI. Cartridge-less peers therefore also announce when their PC has
	 * left the BIOS for downloaded EWRAM. Keep the fine grain until every blank
	 * peer reaches that point; four-cartridge games qualify immediately. */
	for (i = 0; i < nl->peers && i < MAX_GBAS; ++i) {
		if ((int) i == nl->selfId) {
			continue;
		}
		if (!(nl->peerModesSeen & (1u << i)) || nl->peerModes[i] != nl->mode) {
			return NETLINK_NEGOTIATING_GRAIN;
		}
	}

	{
		uint32_t expected = (1u << nl->peers) - 1u;
		expected &= ~(1u << nl->selfId);
		bool localCart = nl->d.p && nl->d.p->p && nl->d.p->p->memory.romSize > 0;
		bool localReady = localCart || nl->multibootReady;
		bool peersReady = (nl->peerCartridgesSeen & expected) == expected &&
		                  ((nl->peerCartridges | nl->peerMultibootReady) & expected) == expected;
		if (!localReady || !peersReady) {
			return NETLINK_NEGOTIATING_GRAIN;
		}
	}

	/* Baud 3 is 115200, the fastest and so the shortest transfer. */
	cycles = GBASIOTransferCycles(GBA_SIO_MULTI, 0x0003, (int) nl->peers - 1);
	if (cycles <= 0) {
		return NETLINK_GRAIN;
	}

	grain = (uint64_t) cycles / 16;
	return grain < NETLINK_GRAIN ? NETLINK_GRAIN : grain;
}

/* Rendezvous grain for a mode, in cycles.
 *
 * Normal mode's shortest transfers are far shorter than multiplayer's: 64
 * cycles for 8-bit and 256 for 32-bit with the fast internal clock. The slow
 * clock takes 512 and 2048 cycles respectively. The grains below use the whole
 * shortest case, so either clock remains safe while avoiding intermediate
 * rendezvous inside a transfer. This is a
 * real cost paid while a game is in normal mode; single-cartridge play returns
 * to the coarse multiplayer grain after its upload completes. */
static uint64_t _grainForMode(struct GBASIONetlink* nl, enum GBASIOMode mode) {
	switch (mode) {
	case GBA_SIO_NORMAL_8:
		return 64;
	case GBA_SIO_NORMAL_32:
		return 256;
	case GBA_SIO_MULTI:
		return _grainForMulti(nl);
	default:
		return NETLINK_GRAIN;
	}
}

/* Whether this mode is one whose transfers cross the wire. */
static bool _carried(enum GBASIOMode mode) {
	return mode == GBA_SIO_MULTI || mode == GBA_SIO_NORMAL_8 || mode == GBA_SIO_NORMAL_32;
}

/* Bus message. Packed by hand rather than shipped as a struct: both ends are
 * the same build today, but protocol_id exists so that a GameCube core could
 * speak this later, and by then a shared struct layout would be an assumption
 * nobody remembers having made.
 *
 * APPEND ONLY. Dolphin hardcodes the NUMERIC value of NL_JOY_CMD and
 * NL_JOY_REPLY in its GBALink.cpp, in another repository, because it cannot
 * include this file. Inserting a kind renumbers everything after it and
 * silently breaks the GameCube lead: mGBA reads the console's now-stale
 * command byte as some other kind, drops it as not-a-JOY-command, and never
 * replies. Not hypothetical -- adding NL_STATE_ACK here (0192b7b7f,
 * 2026-08-24) did exactly that. It went unnoticed because both ends still
 * reported two peers, and the only thing checking was checking peers. */
enum {
	NL_MODE = 1,
	NL_XFER_START,
	NL_XFER_DATA,
	NL_LINES,
	NL_STATE_ACK,

	/* The GameCube lead's two. It asks, this answers; nothing else crosses.
	 * Dolphin's GBALink.cpp must agree on these numbers: 6 and 7. */
	NL_JOY_CMD,
	NL_JOY_REPLY
};
#define NL_MSG_SIZE GBA_NETLINK_MESSAGE_SIZE

static void _write32(uint8_t* p, uint32_t v) {
	p[0] = v & 0xFF;
	p[1] = (v >> 8) & 0xFF;
	p[2] = (v >> 16) & 0xFF;
	p[3] = (v >> 24) & 0xFF;
}

static uint32_t _read32(const uint8_t* p) {
	return (uint32_t) p[0] | ((uint32_t) p[1] << 8) | ((uint32_t) p[2] << 16) | ((uint32_t) p[3] << 24);
}

/* The driver's block in a save state, little-endian: the version, then the
 * fields in the order GBASIONetlinkSaveState writes them. The queues and the
 * held list take their whole length, so the block's size is fixed. The
 * GameCube port's part comes next: its index and peers, promise, grant,
 * whether its event is booked and the cycles until it, then its queue. Last
 * is the advance the state was saved inside, if any: each port's entry, the
 * link event's tick and lateness, and the CPU's next event then. */
#define STATE_VERSION 3
#define STATE_ENTRY_SIZE (8 + 4 + NL_MSG_SIZE)
#define STATE_HEAD_SIZE 201
#define STATE_QUEUE_OFFSET STATE_HEAD_SIZE
#define STATE_HELD_OFFSET (STATE_QUEUE_OFFSET + 4 + GBA_NETLINK_MAX_QUEUED * STATE_ENTRY_SIZE)
#define STATE_JOY_OFFSET (STATE_HELD_OFFSET + 4 + GBA_NETLINK_MAX_HELD * STATE_ENTRY_SIZE)
#define STATE_JOY_QUEUE_OFFSET (STATE_JOY_OFFSET + 4 + 4 + 8 + 8 + 1 + 4)
#define STATE_ADVANCE_OFFSET (STATE_JOY_QUEUE_OFFSET + 4 + GBA_NETLINK_MAX_QUEUED * STATE_ENTRY_SIZE)
#define STATE_ADVANCE_ENTRY_SIZE (8 + 8 + 8 + 4)
#define STATE_ADVANCE_EVENT_OFFSET (STATE_ADVANCE_OFFSET + 1 + 4 + 2 * STATE_ADVANCE_ENTRY_SIZE)
#define STATE_SIZE (STATE_ADVANCE_EVENT_OFFSET + 8 + 4 + 4)
#define STATE_BOOKED_LINK 1
#define STATE_BOOKED_QUEUE 2
#define STATE_BOOKED_COMPLETE 4

static void _put8(uint8_t** p, uint8_t v) {
	*(*p)++ = v;
}

static void _put16(uint8_t** p, uint16_t v) {
	_put8(p, v & 0xFF);
	_put8(p, v >> 8);
}

static void _put32(uint8_t** p, uint32_t v) {
	_write32(*p, v);
	*p += 4;
}

static void _put64(uint8_t** p, uint64_t v) {
	_put32(p, (uint32_t) v);
	_put32(p, (uint32_t) (v >> 32));
}

static uint8_t _take8(const uint8_t** p) {
	return *(*p)++;
}

static uint16_t _take16(const uint8_t** p) {
	uint16_t v = _take8(p);
	return v | (uint16_t) (_take8(p) << 8);
}

static uint32_t _take32(const uint8_t** p) {
	uint32_t v = _read32(*p);
	*p += 4;
	return v;
}

static uint64_t _take64(const uint8_t** p) {
	uint64_t v = _take32(p);
	return v | ((uint64_t) _take32(p) << 32);
}

static bool GBASIONetlinkInit(struct GBASIODriver* driver);
static void GBASIONetlinkDeinit(struct GBASIODriver* driver);
static void GBASIONetlinkReset(struct GBASIODriver* driver);
static void GBASIONetlinkSetMode(struct GBASIODriver* driver, enum GBASIOMode mode);
static bool GBASIONetlinkHandlesMode(struct GBASIODriver* driver, enum GBASIOMode mode);
static int GBASIONetlinkConnectedDevices(struct GBASIODriver* driver);
static int GBASIONetlinkDeviceId(struct GBASIODriver* driver);
static uint16_t GBASIONetlinkWriteSIOCNT(struct GBASIODriver* driver, uint16_t value);
static uint16_t GBASIONetlinkWriteRCNT(struct GBASIODriver* driver, uint16_t value);
static bool GBASIONetlinkStart(struct GBASIODriver* driver);
static void GBASIONetlinkFinishMultiplayer(struct GBASIODriver* driver, uint16_t data[4]);
static uint8_t GBASIONetlinkFinishNormal8(struct GBASIODriver* driver);
static uint32_t GBASIONetlinkFinishNormal32(struct GBASIODriver* driver);
static uint32_t GBASIONetlinkDriverId(const struct GBASIODriver* driver);
static bool GBASIONetlinkLoadState(struct GBASIODriver* driver, const void* state, size_t size);
static void GBASIONetlinkSaveState(struct GBASIODriver* driver, void** state, size_t* size);
static void _netlinkEvent(struct mTiming* timing, void* context, uint32_t cyclesLate);
static void _joyQueueEvent(struct mTiming* timing, void* context, uint32_t cyclesLate);
static void _frameEndEvent(struct mTiming* timing, void* context, uint32_t cyclesLate);
static void _queueEvent(struct mTiming* timing, void* context, uint32_t cyclesLate);
static void _updateReady(struct GBASIONetlink* nl);
static void _send(struct GBASIONetlink* nl, uint64_t tick, uint8_t type, uint32_t a, uint32_t b);
static void _sendTo(struct GBASIONetlink* nl, uint64_t tick, unsigned to, uint8_t type, uint32_t a, uint32_t b);
static uint32_t _stateToken(struct GBASIONetlink* nl);
static void _updateMultibootReady(struct GBASIONetlink* nl);
static uint64_t _commitTick(struct GBASIONetlink* nl);
static uint64_t _schedulingGrain(struct GBASIONetlink* nl, enum GBASIOMode mode, uint64_t now);
static void _finishEvent(struct GBASIONetlink* nl, uint64_t now, uint32_t cyclesLate);

static uint64_t _now(struct GBASIONetlink* nl) {
	int32_t raw = mTimingCurrentTime(&nl->d.p->p->timing);
	int32_t delta;

	if (!nl->haveRaw) {
		nl->haveRaw = true;
		nl->lastRaw = raw;
		return nl->nowBase;
	}

	/* Signed difference, so the int32 wrapping round is just another step
	 * forward. Called at least once a grain, so a delta can never come close to
	 * needing more room than this. */
	delta = raw - nl->lastRaw;
	nl->lastRaw = raw;
	if (delta > 0) {
		nl->nowBase += (uint64_t) delta;
	}
	return nl->nowBase;
}

/* React to the cable's membership having changed.
 *
 * Split out because _refreshPeers is called from seven places and the reaction
 * used to live in only one of them, the driver's own event. Every other caller
 * updated the count silently, so whichever ran first swallowed the change and
 * the event then saw nothing to react to.
 *
 * That is not a rare race. GBASIOWriteSIOCNT asks the driver for deviceId and
 * connectedDevices on EVERY write, and a game in multiplayer writes SIOCNT
 * constantly, so the silent path nearly always won. Plugging a lead into two
 * machines that were already running left both of them reading "all GBAs ready"
 * as false for ever, and the game refuses multiplayer with a rejection noise.
 * It only appeared to work when the cable was already seated at boot, because
 * then setMode did the announcing instead. */
static void _peersChanged(struct GBASIONetlink* nl) {
	/* Forget the other end. What was on the wire a moment ago is not evidence
	 * about what is on it now: a lead that has moved may be joining two different
	 * machines, and these arrays are indexed by the bus slot, which a frontend is
	 * free to hand to whoever plugs in next. Left standing, a departed machine's
	 * SC/SD/SI would go on colouring what _wireLines gives the guest out of RCNT
	 * until its replacement happened to write that register -- and a GBA writes
	 * RCNT while it boots and then leaves it alone for the rest of the session. */
	memset(nl->peerModes, 0, sizeof(nl->peerModes));
	nl->peerModesSeen = 0;
	memset(nl->peerLines, 0, sizeof(nl->peerLines));
	nl->peerLinesSeen = 0;
	nl->peerModeAcks = 0;
	nl->peerLineAcks = 0;
	nl->peerCartridges = 0;
	nl->peerCartridgesSeen = 0;
	nl->peerMultibootReady = 0;
	nl->multibootReady = false;
	nl->stateGeneration = (nl->stateGeneration + 1) & ~STATE_TOKEN_FLAGS;
	if (nl->stateGeneration == 0) {
		++nl->stateGeneration;
	}
	nl->nextStateAnnounce = 0;

	if (nl->attached) {
		/* Say everything again. Both are announced when they CHANGE, so a machine
		 * plugged in after the last change would otherwise never hear one, and
		 * both ends would sit waiting to be told the other was ready. The peers
		 * this machine just forgot are owed the same, and cannot be relied on to
		 * volunteer it: they are subject to the RCNT silence above too. */
		_send(nl, _commitTick(nl), NL_MODE, (uint32_t) nl->mode, _stateToken(nl));
		_send(nl, _commitTick(nl), NL_LINES, nl->lines, _stateToken(nl));
	}

	/* A multiplayer transfer's length depends on how many machines are on the
	 * wire, so the horizon it has to fit inside just moved. Only while nothing is
	 * in flight: a transfer announced under the old horizon has to complete under
	 * it, or the peers would be looking for it at a tick this machine no longer
	 * means. Whatever is in flight finishes first and the next one is planned at
	 * the new grain -- the event is left alone rather than re-booked, because it
	 * is at most one old grain away and re-booking it mid-transfer is the very
	 * thing being avoided. */
	if (!nl->transferActive && !nl->pendingStart) {
		nl->syncGrain = _schedulingGrain(nl, nl->mode, _now(nl));
	}

	_updateReady(nl);
}

/* The word this machine is offering, read from whichever register the current
 * mode sends from. Latched at the transfer's start rather than kept up to date,
 * because that is when the hardware takes it. */
static uint32_t _localWord(struct GBASIONetlink* nl) {
	struct GBA* gba = nl->d.p->p;
	switch (nl->mode) {
	case GBA_SIO_NORMAL_8:
		return gba->memory.io[GBA_REG(SIODATA8)] & 0xFF;
	case GBA_SIO_NORMAL_32:
		return (uint32_t) gba->memory.io[GBA_REG(SIODATA32_LO)] |
		       ((uint32_t) gba->memory.io[GBA_REG(SIODATA32_HI)] << 16);
	default:
		return gba->memory.io[GBA_REG(SIOMLT_SEND)];
	}
}

/* Where this machine's word is kept, and where a peer's arrives. */
static void _storeWord(struct GBASIONetlink* nl, unsigned index, uint32_t word) {
	if (index >= MAX_GBAS) {
		return;
	}
	if (nl->mode == GBA_SIO_MULTI) {
		nl->multiData[index] = (uint16_t) word;
	} else {
		nl->normalData[index] = word;
	}
	nl->received |= 1u << index;
}

/* Reads the membership; true when it changed. */
static bool _readPeers(struct GBASIONetlink* nl) {
	unsigned was = nl->peers;
	/* And who this machine WAS, which moves without the count moving.
	 *
	 * Seats change on their own. Two cabled pairs merging into one wider bus
	 * renumbers machines that were already playing, so a machine can go from
	 * player one to player three while the number of machines it can see never
	 * changes at all. Watching only the count misses every one of those. */
	int was_id = nl->selfId;
	unsigned count = 0;
	int id = nl->link->peers(nl->handle, &count);
	if (id < 0) {
		nl->selfId = 0;
		nl->peers = 0;
		return was != 0;
	}
	nl->selfId = id;
	nl->peers = count;

	/* The bus is protocol-agnostic and will happily join five machines; a GBA
	 * multiplayer link carries four. Refuse the extra rather than indexing off
	 * the end of multiData or asking GBASIOTransferCycles for a device count it
	 * rejects, both of which turn a mis-cabled room into corrupt transfers. */
	if (nl->peers > MAX_GBAS || nl->selfId >= MAX_GBAS) {
		mLOG(GBA_SIO, WARN, "Link has %u machines on it; a GBA link cable carries %i", nl->peers, MAX_GBAS);
		nl->peers = 0;
		nl->selfId = 0;
	}

	/* Either one. A renumber changes no count and everything else:
	 *
	 * - SIOCNT's id and slave bits are maintained in _updateReady, which only
	 *   runs from here and from setMode. Miss the renumber and the machine that
	 *   just BECAME the parent still reads back "slave", so its game never takes
	 *   the clock, while the one that became a child correctly refuses to. Then
	 *   nobody originates and the wire goes silent with both counts still
	 *   reading two, which is exactly what a seat swap did to a running game:
	 *   5110 messages before it, 5110 three watch steps later.
	 * - peerModes and peerLines are indexed BY BUS SLOT, and this function's
	 *   caller is free to hand a slot to somebody else. After a renumber they
	 *   describe the wrong machines until each of them happens to speak again.
	 *   _peersChanged forgets them and asks everyone to say it all again, which
	 *   is precisely the repair a renumber needs. */
	return nl->peers != was || nl->selfId != was_id;
}

static void _refreshPeers(struct GBASIONetlink* nl) {
	if (_readPeers(nl)) {
		_peersChanged(nl);
	}
}

/* The GameCube port's membership: whether a GameCube is on its lead, and
 * this port's index there, which a reply carries. Returns whether either
 * changed. */
static bool _readJoyPeers(struct GBASIONetlink* nl) {
	unsigned wasIndex = nl->joyIndex;
	unsigned wasPeers = nl->joyPeers;
	unsigned count = 0;
	int id = nl->joyAttached ? nl->link->peers(nl->joyHandle, &count) : -1;
	if (id < 0) {
		nl->joyIndex = 0;
		nl->joyPeers = 0;
	} else {
		nl->joyIndex = (unsigned) id;
		nl->joyPeers = count;
	}
	return nl->joyIndex != wasIndex || nl->joyPeers != wasPeers;
}

static void _send(struct GBASIONetlink* nl, uint64_t tick, uint8_t type, uint32_t a, uint32_t b) {
	_sendTo(nl, tick, RETRO_LINK_BROADCAST, type, a, b);
}

static bool _transferPhaseActive(struct GBASIONetlink* nl, uint64_t now) {
	return nl->transferActive || nl->pendingStart || now < nl->activeUntil;
}

static uint64_t _schedulingGrain(struct GBASIONetlink* nl, enum GBASIOMode mode, uint64_t now) {
	if (nl->peers >= 2 && !_transferPhaseActive(nl, now)) {
		return NETLINK_CONNECTED_IDLE_GRAIN;
	}
	return _grainForMode(nl, mode);
}

static uint32_t _stateToken(struct GBASIONetlink* nl) {
	uint32_t token = nl->stateGeneration & ~STATE_TOKEN_FLAGS;
	if (nl->d.p && nl->d.p->p && nl->d.p->p->memory.romSize > 0) {
		token |= STATE_TOKEN_CARTRIDGE;
	}
	if (nl->multibootReady) {
		token |= STATE_TOKEN_MULTIBOOT_READY;
	}
	return token;
}

static void _updateMultibootReady(struct GBASIONetlink* nl) {
	if (nl->multibootReady || !nl->attached || !nl->d.p || !nl->d.p->p ||
	    nl->d.p->p->memory.romSize > 0 || !nl->d.p->p->cpu) {
		return;
	}
	uint32_t pc = nl->d.p->p->cpu->gprs[ARM_PC];
	if (pc < GBA_BASE_EWRAM || pc >= GBA_BASE_ROM0) {
		return;
	}
	nl->multibootReady = true;
	nl->stateGeneration = (nl->stateGeneration + 1) & ~STATE_TOKEN_FLAGS;
	if (nl->stateGeneration == 0) {
		nl->stateGeneration = 1;
	}
	nl->peerModeAcks = 0;
	nl->peerLineAcks = 0;
	_send(nl, _commitTick(nl), NL_MODE, (uint32_t) nl->mode, _stateToken(nl));
	_send(nl, _commitTick(nl), NL_LINES, nl->lines, _stateToken(nl));
}

/* A call on the port where the header allows none. Logged as an error, which
 * fails a harness run. */
static void _outsideFrame(const char* call) {
	mLOG(GBA_SIO, ERROR, "netlink: %s outside the frame", call);
}

static void _hold(struct GBASIONetlink* nl, uint64_t tick, unsigned to, const uint8_t* msg) {
	struct GBASIONetlinkHeldSend* held;
	if (nl->heldCount >= GBA_NETLINK_MAX_HELD) {
		mLOG(GBA_SIO, ERROR, "netlink: more than %i sends held outside the frame", GBA_NETLINK_MAX_HELD);
		return;
	}
	held = &nl->held[nl->heldCount++];
	held->tick = tick;
	held->to = to;
	memcpy(held->message, msg, NL_MSG_SIZE);
}

static void _sendTo(struct GBASIONetlink* nl, uint64_t tick, unsigned to, uint8_t type, uint32_t a, uint32_t b) {
	uint8_t msg[NL_MSG_SIZE];
	memset(msg, 0, sizeof(msg));
	msg[0] = type;
	msg[1] = (uint8_t) nl->selfId;
	_write32(&msg[4], a);
	_write32(&msg[8], b);
	/* Asked for in retro_load_game, retro_reset or retro_unserialize, or past
	 * the frame-end tick: the header allows no send there, so it waits for
	 * the next frame-start advance. */
	if (nl->frame != GBA_NETLINK_IN_FRAME) {
		_hold(nl, tick, to, msg);
		return;
	}
	if (tick < nl->publishedSafeUntil) {
		mLOG(GBA_SIO, ERROR, "netlink: stamp %" PRIu64 " below the promise, %" PRIu64, tick, nl->publishedSafeUntil);
	}
	nl->link->send_msg(nl->handle, tick, to, msg, sizeof(msg));
}

/* In the order asked, none below the promise just published. */
static void _sendHeld(struct GBASIONetlink* nl) {
	unsigned i;
	for (i = 0; i < nl->heldCount; ++i) {
		struct GBASIONetlinkHeldSend* held = &nl->held[i];
		uint64_t tick = held->tick < nl->publishedSafeUntil ? nl->publishedSafeUntil : held->tick;
		nl->link->send_msg(nl->handle, tick, held->to, held->message, NL_MSG_SIZE);
	}
	nl->heldCount = 0;
}

/* The lower of the two ports' latest grants, which is how far the machine
 * may run. */
static uint64_t _lowGrant(const struct GBASIONetlink* nl) {
	return nl->joyGrant < nl->grant ? nl->joyGrant : nl->grant;
}

/* Where the ports stand for an advance: the machine's tick, but never past
 * the latest grant or the frame-end tick. An instruction finished past either
 * counts as having stopped there, and the time beyond is carried. */
static uint64_t _reported(const struct GBASIONetlink* nl, uint64_t now) {
	uint64_t local = now < nl->frameEnd ? now : nl->frameEnd;
	uint64_t grant = _lowGrant(nl);
	if (grant != RETRO_LINK_UNBOUNDED && grant < local) {
		local = grant;
	}
	return local;
}

/* The GameCube port's promise. A command not yet received lands at or after
 * the port's latest grant, or where the port stands when nothing bounds it,
 * and one received lands at its landing tick. None is answered sooner than
 * the shortest reply after it lands. */
static uint64_t _joySafe(const struct GBASIONetlink* nl, uint64_t local) {
	uint64_t from = nl->joyGrant == RETRO_LINK_UNBOUNDED ? local : nl->joyGrant;
	uint64_t safe;
	if (nl->joyQueueCount && nl->joyQueue[0].tick < from) {
		from = nl->joyQueue[0].tick;
	}
	safe = from + JOY_REPLY_MIN_CYCLES;
	return safe > nl->joyPublishedSafeUntil ? safe : nl->joyPublishedSafeUntil;
}

/* Makes the advance nl->advance holds and takes its grants. Returns the
 * lower grant. */
static uint64_t _makeAdvance(struct GBASIONetlink* nl, uint32_t* wakeFlags) {
	struct retro_link_wait waits[2];
	struct retro_link_wait* list[2];
	uint64_t grant;
	unsigned i;

	for (i = 0; i < nl->advanceCount; ++i) {
		waits[i].handle = i ? nl->joyHandle : nl->handle;
		waits[i].local_tick = nl->advance[i].local;
		waits[i].safe_tick = nl->advance[i].safe;
		waits[i].request_tick = nl->advance[i].request;
		waits[i].grant = RETRO_LINK_UNBOUNDED;
		waits[i].wake_flags = nl->advance[i].wake;
		list[i] = &waits[i];
	}
	nl->advancing = true;
	nl->link->advance_multi(list, nl->advanceCount);
	nl->advancing = false;

	nl->grant = waits[0].grant;
	nl->joyGrant = nl->advanceCount > 1 ? waits[1].grant : RETRO_LINK_UNBOUNDED;
	if (wakeFlags) {
		*wakeFlags = waits[0].wake_flags | (nl->advanceCount > 1 ? waits[1].wake_flags : RETRO_LINK_WAKE_NONE);
	}
	grant = _lowGrant(nl);
	if (grant == RETRO_LINK_UNBOUNDED) {
		nl->eventLimit = RETRO_LINK_UNBOUNDED;
	} else {
		uint64_t now = _now(nl);
		nl->eventLimit = grant > now ? grant : now + 1;
	}
	return grant;
}

/* Every attached port in one advance_multi, so that waiting on one bus never
 * keeps this machine from the consoles waiting for it on the other. `sioSafe`
 * is never below the link cable's promise, and becomes it; the GameCube
 * port's promise follows its rule. Each port asks for `request`, but never
 * past the frame-end tick, its own promise or the promise of either port
 * that is on a bus: the machine runs to the lower grant, so asking further
 * on one port gains nothing. Returns the lower grant. */
static uint64_t _advanceAll(struct GBASIONetlink* nl, uint64_t local, uint64_t sioSafe, uint64_t request, uint32_t* wakeFlags) {
	uint32_t ask = wakeFlags ? RETRO_LINK_WAKE_MESSAGE | RETRO_LINK_WAKE_TOPOLOGY | RETRO_LINK_WAKE_DETACHED : RETRO_LINK_WAKE_NONE;
	uint64_t bound;

	if (nl->frame == GBA_NETLINK_AT_EDGE) {
		_outsideFrame("advance");
	}
	if (nl->reportedLocalKnown && local < nl->reportedLocal) {
		mLOG(GBA_SIO, ERROR, "netlink: local tick %" PRIu64 " below the last, %" PRIu64, local, nl->reportedLocal);
	}
	if (sioSafe < nl->publishedSafeUntil) {
		mLOG(GBA_SIO, ERROR, "netlink: safe tick %" PRIu64 " below the promise, %" PRIu64, sioSafe, nl->publishedSafeUntil);
	} else {
		nl->publishedSafeUntil = sioSafe;
	}
	if (request > nl->frameEnd) {
		mLOG(GBA_SIO, ERROR, "netlink: request %" PRIu64 " past %" PRIu64, request, nl->frameEnd);
	}
	nl->reportedLocal = local;
	nl->reportedLocalKnown = true;
	if (nl->joyAttached) {
		nl->joyPublishedSafeUntil = _joySafe(nl, local);
	}

	bound = request < nl->frameEnd ? request : nl->frameEnd;
	if (nl->peers > 0 && nl->publishedSafeUntil < bound) {
		bound = nl->publishedSafeUntil;
	}
	if (nl->joyAttached && nl->joyPeers > 0 && nl->joyPublishedSafeUntil < bound) {
		bound = nl->joyPublishedSafeUntil;
	}

	nl->advance[0].local = local;
	nl->advance[0].safe = sioSafe;
	nl->advance[0].request = nl->publishedSafeUntil < bound ? nl->publishedSafeUntil : bound;
	nl->advance[0].wake = ask;
	nl->advanceCount = 1;
	if (nl->joyAttached) {
		nl->advance[1].local = local;
		nl->advance[1].safe = nl->joyPublishedSafeUntil;
		nl->advance[1].request = nl->joyPublishedSafeUntil < bound ? nl->joyPublishedSafeUntil : bound;
		nl->advance[1].wake = ask;
		nl->advanceCount = 2;
	}
	return _makeAdvance(nl, wakeFlags);
}

/* The machine runs on to the link event, so while a frame runs it falls due
 * at the lower latest grant at most, or one cycle on when the machine already
 * stands past it. */
static void _bookLinkEvent(struct GBASIONetlink* nl, int32_t step) {
	struct mTiming* timing = &nl->d.p->p->timing;
	uint64_t grant = _lowGrant(nl);
	if (nl->frame == GBA_NETLINK_IN_FRAME && grant != RETRO_LINK_UNBOUNDED) {
		uint64_t now = _now(nl);
		if (grant <= now) {
			/* Finishing an instruction past the grant. */
			step = 1;
			if (nl->eventLimit < now + 1) {
				nl->eventLimit = now + 1;
			}
		} else if (grant - now < (uint64_t) step) {
			step = (int32_t) (grant - now);
		}
	}
	mTimingDeschedule(timing, &nl->event);
	mTimingSchedule(timing, &nl->event, step);
}

/* The earliest tick this core may make something happen at. Deferring an
 * originated event to the horizon, rather than firing it the instant the guest
 * asked, is what makes the promise published to the bus true. */
static uint64_t _commitTick(struct GBASIONetlink* nl) {
	uint64_t commit = _now(nl) + nl->syncGrain;
	return commit < nl->publishedSafeUntil ? nl->publishedSafeUntil : commit;
}

static void _scheduleFinish(struct GBASIONetlink* nl, uint64_t finishTick) {
	struct GBASIO* sio = nl->d.p;
	uint64_t now = _now(nl);
	int32_t delay = (finishTick > now) ? (int32_t) (finishTick - now) : 1;

	nl->transferActive = true;
	nl->finishTick = finishTick;
	sio->siocnt |= 0x80; /* busy */
	mTimingDeschedule(&sio->p->timing, &sio->completeEvent);
	mTimingSchedule(&sio->p->timing, &sio->completeEvent, delay);
}

static void _handleMessage(struct GBASIONetlink* nl, const uint8_t* msg, uint64_t tick, unsigned from) {

	switch (msg[0]) {
	case NL_MODE:
		if (from < MAX_GBAS) {
			uint32_t token = _read32(&msg[8]);
			nl->peerModes[from] = (enum GBASIOMode) _read32(&msg[4]);
			nl->peerModesSeen |= 1u << from;
			nl->peerCartridgesSeen |= 1u << from;
			if (token & STATE_TOKEN_CARTRIDGE) {
				nl->peerCartridges |= 1u << from;
			} else {
				nl->peerCartridges &= ~(1u << from);
			}
			if (token & STATE_TOKEN_MULTIBOOT_READY) {
				nl->peerMultibootReady |= 1u << from;
			} else {
				nl->peerMultibootReady &= ~(1u << from);
			}
			_sendTo(nl, _commitTick(nl), from, NL_STATE_ACK, 1, token);
			_updateReady(nl);

			/* The party's agreement is what licenses the coarse grain, and this
			 * is where that agreement changes. Without recomputing here, a
			 * machine keeps whatever grain it claimed when the modes last
			 * matched -- the blind window single-cartridge boot cannot survive.
			 * Only while nothing is in flight, for the same reason
			 * _peersChanged is careful: a transfer announced under one horizon
			 * has to complete under it. */
			if (!nl->transferActive && !nl->pendingStart) {
				nl->syncGrain = _grainForMode(nl, nl->mode);
			}
		}
		break;
	case NL_XFER_START:
		nl->activeUntil = _now(nl) + NETLINK_ACTIVE_HOLD;
		if (nl->mode == GBA_SIO_MULTI && nl->selfId == 0) {
			/* In multiplayer only the clock owner starts transfers, so this is
			 * not ours. Normal mode has no such rule: the clock belongs to
			 * whichever unit is driving SC, which is a choice the GUEST makes in
			 * SIOCNT and need not be the machine at the head of the cable. */
			break;
		}
		nl->received = 0;
		memset(nl->multiData, 0xFF, sizeof(nl->multiData));
		memset(nl->normalData, 0xFF, sizeof(nl->normalData));

		/* The word is NOT latched here. On hardware a child's SIOMLT_SEND is
		 * taken when the master clocks it, at the transfer's start; this message
		 * can arrive up to a whole horizon before that moment, and latching on
		 * arrival hands over whatever the child had written for the PREVIOUS
		 * round. That reads as a child repeating itself for ever while the
		 * master waits for it to move on. */
		nl->pendingStart = true;
		nl->pendingTick = tick;
		_scheduleFinish(nl, tick + (uint64_t) _read32(&msg[4]));
		break;
	case NL_LINES:
		if (from < MAX_GBAS) {
			nl->peerLines[from] = (uint8_t) _read32(&msg[4]);
			nl->peerLinesSeen |= 1u << from;
			_sendTo(nl, _commitTick(nl), from, NL_STATE_ACK, 2, _read32(&msg[8]));
		}
		break;
	case NL_STATE_ACK:
		if (from < MAX_GBAS && _read32(&msg[8]) == _stateToken(nl)) {
			if (_read32(&msg[4]) & 1) {
				nl->peerModeAcks |= 1u << from;
			}
			if (_read32(&msg[4]) & 2) {
				nl->peerLineAcks |= 1u << from;
			}
		}
		break;
	case NL_XFER_DATA:
		nl->activeUntil = _now(nl) + NETLINK_ACTIVE_HOLD;
		_storeWord(nl, from, _read32(&msg[4]));
		break;
	default:
		break;
	}
}

/* Keep SIOCNT's "all GBAs ready" flag true, and RCNT's SD line with it.
 *
 * GBATEK: SIOCNT bit 3 reads "0=Bad connection, 1=All GBAs Ready" and is
 * read-only, driven by hardware. A game selects multiplayer mode and then READS
 * that bit to find out whether anyone is on the other end. Nothing ever writes
 * it, so a driver that does not maintain it leaves it reading zero for ever, and
 * the game refuses to start multiplayer -- with a rejection noise, and without
 * touching the port again, which makes it look from the outside as though it
 * never asked.
 *
 * The line is shared and pulled up, so it reads high unless a unit drags it low.
 * Nothing here ever does, which is what mGBA reports with no driver installed and
 * what its own lockstep driver reports for a lone player.
 */
static void _updateReady(struct GBASIONetlink* nl) {
	struct GBASIO* sio = nl->d.p;
	bool ready;

	if (!sio || nl->mode != GBA_SIO_MULTI) {
		return;
	}

	/* High, the way an undriven open-collector line reads.
	 *
	 * SD is shared down the whole cable and pulled up: a unit drags it LOW to say
	 * it is not ready, and nothing dragging it means ready. A machine with no
	 * cable in the socket therefore reads ready, which is exactly what mGBA does
	 * with no driver installed at all (GBASIOMultiplayerFillReady on the dummy
	 * path) and what its own lockstep driver reports for a lone player.
	 *
	 * This used to be "someone else is on the cable", which is stricter than both
	 * and than the hardware, and it cost the feature its worst bug. A GBA reads
	 * this bit once, while it boots, and caches the answer; machines in a room are
	 * switched on one at a time, so the first one always read a zero no peer could
	 * afterwards undo, and refused multiplayer for the rest of its session while
	 * every count in the room said two. The only repair was to throw its game away
	 * and boot it again.
	 *
	 * Pulling the line low would mean knowing a peer is in another mode, and a
	 * peer's mode is only known as of its last announcement -- stale by a commit
	 * horizon at the exact moment the guest samples this, which reads as a bad
	 * connection when the peer is a microsecond behind on its way to the same
	 * mode. An unanswered transfer already fills with 0xFFFF, which is how a cable
	 * with nobody listening behaves on hardware too, so nothing is lost by
	 * leaving the line where hardware leaves it.
	 */
	ready = true;

	mLOG(GBA_SIO, DEBUG, "netlink: ready=%i (mode %i, peers %u, id %i)",
	     (int) ready, (int) nl->mode, nl->peers, nl->selfId);
	sio->siocnt = GBASIOMultiplayerSetReady(sio->siocnt, ready);
	sio->rcnt = GBASIORegisterRCNTSetSd(sio->rcnt, ready);

	/* And WHO this machine is on the cable, for exactly the same reason.
	 *
	 * SIOCNT's id and slave bits are hardware-driven just like the ready bit
	 * above: the cable decides them and the game only reads them. mGBA does
	 * derive them, in GBASIOWriteSIOCNT, from `id || !connected` -- but only on a
	 * WRITE, and a game sitting on a menu waiting for a partner does not write
	 * SIOCNT. So a machine that booted with nothing in its socket computed
	 * connected = 0, marked itself a SLAVE, and kept that answer after a cable
	 * arrived. A slave never originates a transfer, so with both machines holding
	 * a stale slave bit neither ever clocked the other: the party sat trading
	 * nothing while every peer count in the room correctly read two.
	 *
	 * That is what made a lead seated mid-session look like a dead cable, and it
	 * is what the room was papering over by power-cycling any machine that first
	 * saw a cable. A Game Boy Advance does not need that -- the cable is sampled
	 * continuously on hardware -- and it threw away whatever the player was doing.
	 *
	 * Same expression mGBA's own in-process lockstep driver maintains on every
	 * membership change, and the same one GBASIOWriteSIOCNT would reach on its
	 * next write. This only stops the answer going stale in between. */
	sio->siocnt = GBASIOMultiplayerSetId(sio->siocnt, nl->selfId);
	sio->siocnt = GBASIOMultiplayerSetSlave(sio->siocnt, nl->selfId || nl->peers < 2);
}

/* Answer one JOY bus command from the GameCube.
 *
 * mGBA already knows how: GBASIOJOYSendCommand takes the command byte and a
 * four-byte payload, updates JOYCNT/JOYSTAT, raises the interrupt the game is
 * waiting on, and hands back the reply to send. All that is missing is a way for
 * the two machines to reach each other, which is what the bus is.
 *
 * The reply is stamped where the GBA finishes sending it: the command's landing
 * tick plus the reply's time on the wire, which the GameCube waits out before
 * it reads. From the landing tick, not from where the command was applied,
 * which is later for one that landed inside an instruction. An unknown command
 * gets an empty reply, after the shortest reply time. */
static void _answerJoy(struct GBASIONetlink* nl, const uint8_t* msg, uint64_t landing) {
	uint8_t buffer[8];
	uint8_t reply[NL_MSG_SIZE];
	uint8_t command = msg[4];
	uint64_t stamp;
	int sent;

	memset(buffer, 0, sizeof(buffer));
	memcpy(buffer, &msg[5], 4);

	switch (command) {
	case JOY_RESET:
	case JOY_POLL:
		stamp = landing + JOY_REPLY_CYCLES(3);
		break;
	case JOY_TRANS:
		stamp = landing + JOY_REPLY_CYCLES(5);
		break;
	case JOY_RECV:
		stamp = landing + JOY_REPLY_CYCLES(1);
		break;
	default:
		stamp = landing + JOY_REPLY_MIN_CYCLES;
		break;
	}

	sent = GBASIOJOYSendCommand(&nl->d, (enum GBASIOJOYCommand) command, buffer);
	if (sent < 0) {
		sent = 0;
	}
	if (sent > 5) {
		sent = 5;
	}

	memset(reply, 0, sizeof(reply));
	reply[0] = NL_JOY_REPLY;
	reply[1] = (uint8_t) nl->joyIndex;
	reply[4] = (uint8_t) sent;
	memcpy(&reply[5], buffer, (size_t) sent);
	if (stamp < nl->joyPublishedSafeUntil) {
		mLOG(GBA_SIO, ERROR, "netlink: JOY reply stamp %" PRIu64 " below the promise, %" PRIu64, stamp, nl->joyPublishedSafeUntil);
	}
	nl->link->send_msg(nl->joyHandle, stamp, RETRO_LINK_BROADCAST, reply, sizeof(reply));
}

static void _latchPendingStart(struct GBASIONetlink* nl) {
	uint32_t word;
	uint64_t now = _now(nl);
	if (!nl->pendingStart || now < nl->pendingTick || now < nl->wordReadyTick) {
		return;
	}

	nl->pendingStart = false;
	word = _localWord(nl);
	_storeWord(nl, (unsigned) nl->selfId, word);
	_send(nl, _commitTick(nl), NL_XFER_DATA, word, 0);
}


/* Books a queue's event at its earliest landing, or right away for one the
 * machine has already run past. */
static void _bookQueue(struct GBASIONetlink* nl, struct mTimingEvent* event, const struct GBASIONetlinkQueued* queue, unsigned count) {
	struct mTiming* timing = &nl->d.p->p->timing;
	uint64_t now;
	mTimingDeschedule(timing, event);
	if (!count) {
		return;
	}
	now = _now(nl);
	mTimingSchedule(timing, event, queue[0].tick > now ? (int32_t) (queue[0].tick - now) : 0);
}

/* Behind every message that lands no later, so equal ones keep the order
 * they were received in. */
static void _queueMessage(struct GBASIONetlinkQueued* queue, unsigned* count, uint64_t tick, unsigned from, const uint8_t* msg) {
	unsigned i;
	if (*count >= GBA_NETLINK_MAX_QUEUED) {
		mLOG(GBA_SIO, ERROR, "netlink: more than %i messages waiting to land", GBA_NETLINK_MAX_QUEUED);
		return;
	}
	i = *count;
	while (i > 0 && (queue[i - 1].tick > tick || (queue[i - 1].tick == tick && queue[i - 1].from > from))) {
		queue[i] = queue[i - 1];
		--i;
	}
	queue[i].tick = tick;
	queue[i].from = from;
	memcpy(queue[i].message, msg, NL_MSG_SIZE);
	++*count;
}

/* Takes every message the last advance made receivable. Each is applied at
 * its landing tick, not now. */
static void _pump(struct GBASIONetlink* nl) {
	uint8_t msg[NL_MSG_SIZE];
	uint64_t tick;
	unsigned from;
	size_t len;
	bool queued = false;

	if (nl->frame == GBA_NETLINK_AT_EDGE) {
		_outsideFrame("recv_msg");
		return;
	}

	for (;;) {
		len = sizeof(msg);
		if (!nl->link->recv_msg(nl->handle, &tick, &from, msg, &len)) {
			if (!len) {
				break;
			}
			/* Longer than anything this driver sends: dropped, so it does not
			 * hold up the messages behind it. */
			if (!nl->link->recv_msg(nl->handle, &tick, &from, NULL, &len)) {
				break;
			}
			continue;
		}
		if (len == NL_MSG_SIZE) {
			_queueMessage(nl->queue, &nl->queueCount, tick, from, msg);
			queued = true;
		}
	}
	if (queued) {
		_bookQueue(nl, &nl->queueEvent, nl->queue, nl->queueCount);
	}
}

/* The same for the GameCube port, kept apart because the two ports carry
 * different protocols and must never be read as one another. Each command is
 * answered at its landing tick. */
static void _pumpJoy(struct GBASIONetlink* nl) {
	uint8_t msg[NL_MSG_SIZE];
	uint64_t tick;
	unsigned from;
	size_t len;
	bool queued = false;

	if (!nl->joyAttached) {
		return;
	}
	if (nl->frame == GBA_NETLINK_AT_EDGE) {
		_outsideFrame("recv_msg");
		return;
	}

	for (;;) {
		len = sizeof(msg);
		if (!nl->link->recv_msg(nl->joyHandle, &tick, &from, msg, &len)) {
			if (!len) {
				break;
			}
			mLOG(GBA_SIO, WARN, "netlink: dropped a %u-byte message on the GameCube port", (unsigned) len);
			if (!nl->link->recv_msg(nl->joyHandle, &tick, &from, NULL, &len)) {
				break;
			}
			continue;
		}
		if (len == NL_MSG_SIZE && msg[0] == NL_JOY_CMD) {
			_queueMessage(nl->joyQueue, &nl->joyQueueCount, tick, from, msg);
			queued = true;
		}
	}
	if (queued) {
		_bookQueue(nl, &nl->joyQueueEvent, nl->joyQueue, nl->joyQueueCount);
	}
}

static void _queueEvent(struct mTiming* timing, void* context, uint32_t cyclesLate) {
	struct GBASIONetlink* nl = context;
	uint64_t now;
	UNUSED(cyclesLate);

	if (!nl->attached) {
		return;
	}
	/* Applying a message may send, which waits for the next frame. */
	if (nl->frame != GBA_NETLINK_IN_FRAME) {
		if (nl->frame == GBA_NETLINK_AT_EDGE) {
			_outsideFrame("message event");
		}
		mTimingSchedule(timing, &nl->queueEvent, 1);
		return;
	}

	/* Each one that has landed, those inside the instruction just finished
	 * included. */
	now = _now(nl);
	while (nl->queueCount && nl->queue[0].tick <= now) {
		struct GBASIONetlinkQueued landed = nl->queue[0];
		--nl->queueCount;
		memmove(&nl->queue[0], &nl->queue[1], nl->queueCount * sizeof(nl->queue[0]));
		_handleMessage(nl, landed.message, landed.tick, landed.from);
		_latchPendingStart(nl);
	}
	_bookQueue(nl, &nl->queueEvent, nl->queue, nl->queueCount);
}

static void _joyQueueEvent(struct mTiming* timing, void* context, uint32_t cyclesLate) {
	struct GBASIONetlink* nl = context;
	uint64_t now;
	UNUSED(cyclesLate);

	if (!nl->joyAttached) {
		return;
	}
	/* A command is answered by a send, which waits for the next frame. */
	if (nl->frame != GBA_NETLINK_IN_FRAME) {
		if (nl->frame == GBA_NETLINK_AT_EDGE) {
			_outsideFrame("JOY command event");
		}
		mTimingSchedule(timing, &nl->joyQueueEvent, 1);
		return;
	}

	now = _now(nl);
	while (nl->joyQueueCount && nl->joyQueue[0].tick <= now) {
		struct GBASIONetlinkQueued landed = nl->joyQueue[0];
		--nl->joyQueueCount;
		memmove(&nl->joyQueue[0], &nl->joyQueue[1], nl->joyQueueCount * sizeof(nl->joyQueue[0]));
		_answerJoy(nl, landed.message, landed.tick);
	}
	_bookQueue(nl, &nl->joyQueueEvent, nl->joyQueue, nl->joyQueueCount);
}

/* This machine's four data lines as the cable leaves them.
 *
 * SO of one unit goes to SI of the next, so SI is read from the peer that
 * drives SO. SC and SD are common lines shared down the whole cable, so they
 * read low if ANY unit pulls them low and high otherwise, which is what an open
 * collector bus does. A line nobody drives floats high, exactly as it does with
 * no cable in the socket, so an unlinked machine is unaffected.
 */
static uint16_t _wireLines(struct GBASIONetlink* nl, uint16_t value) {
	unsigned i;
	bool sc = true;
	bool sd = true;
	bool si = true;

	/* This machine's own contribution to the shared lines. */
	if (value & (1 << 4)) {         /* SC driven */
		sc = sc && !!(value & (1 << 0));
	}
	if (value & (1 << 5)) {         /* SD driven */
		sd = sd && !!(value & (1 << 1));
	}

	for (i = 0; i < MAX_GBAS; ++i) {
		uint8_t peer;
		if (!(nl->peerLinesSeen & (1u << i)) || (int) i == nl->selfId) {
			continue;
		}
		peer = nl->peerLines[i];
		if (peer & (1 << 4)) {
			sc = sc && !!(peer & (1 << 0));
		}
		if (peer & (1 << 5)) {
			sd = sd && !!(peer & (1 << 1));
		}
		/* SI comes from whoever is driving SO into it. With two machines that is
		 * simply the other one. */
		if (peer & (1 << 7)) {
			si = si && !!(peer & (1 << 3));
		}
	}

	/* Only the lines this machine is READING are replaced; the ones it drives
	 * read back what it wrote, as they do on hardware. */
	if (!(value & (1 << 4))) {
		value = (value & ~(uint16_t) (1 << 0)) | (sc ? (1 << 0) : 0);
	}
	if (!(value & (1 << 5))) {
		value = (value & ~(uint16_t) (1 << 1)) | (sd ? (1 << 1) : 0);
	}
	if (!(value & (1 << 6))) {
		value = (value & ~(uint16_t) (1 << 2)) | (si ? (1 << 2) : 0);
	}
	return value;
}

void GBASIONetlinkCreate(struct GBASIONetlink* nl, const struct retro_link_interface* link, unsigned port) {
	memset(nl, 0, sizeof(*nl));
	nl->d.init = GBASIONetlinkInit;
	nl->d.deinit = GBASIONetlinkDeinit;
	nl->d.reset = GBASIONetlinkReset;
	nl->d.setMode = GBASIONetlinkSetMode;
	nl->d.handlesMode = GBASIONetlinkHandlesMode;
	nl->d.connectedDevices = GBASIONetlinkConnectedDevices;
	nl->d.deviceId = GBASIONetlinkDeviceId;
	nl->d.writeSIOCNT = GBASIONetlinkWriteSIOCNT;
	nl->d.writeRCNT = GBASIONetlinkWriteRCNT;
	nl->d.start = GBASIONetlinkStart;
	nl->d.finishMultiplayer = GBASIONetlinkFinishMultiplayer;
	nl->d.finishNormal8 = GBASIONetlinkFinishNormal8;
	nl->d.finishNormal32 = GBASIONetlinkFinishNormal32;
	nl->d.driverId = GBASIONetlinkDriverId;
	nl->d.loadState = GBASIONetlinkLoadState;
	nl->d.saveState = GBASIONetlinkSaveState;

	nl->event.context = nl;
	nl->event.name = "GBA SIO Netlink";
	nl->event.callback = _netlinkEvent;
	nl->event.priority = 0x80;

	/* Priority 0: the other events due at the frame-end tick belong to the
	 * next frame. */
	nl->frameEndEvent.context = nl;
	nl->frameEndEvent.name = "GBA SIO Netlink Frame End";
	nl->frameEndEvent.callback = _frameEndEvent;
	nl->frameEndEvent.priority = 0;
	/* A message landing at the link event's tick is applied before it. */
	nl->queueEvent.context = nl;
	nl->queueEvent.name = "GBA SIO Netlink Messages";
	nl->queueEvent.callback = _queueEvent;
	nl->queueEvent.priority = 0x7F;
	nl->joyQueueEvent.context = nl;
	nl->joyQueueEvent.name = "GBA JOY Netlink Commands";
	nl->joyQueueEvent.callback = _joyQueueEvent;
	nl->joyQueueEvent.priority = 0x7F;
	nl->frame = GBA_NETLINK_AT_EDGE;
	nl->grant = RETRO_LINK_UNBOUNDED;
	nl->joyGrant = RETRO_LINK_UNBOUNDED;
	nl->eventLimit = RETRO_LINK_UNBOUNDED;

	nl->link = link;
	nl->port = port;
	/* The GameCube lead's port sits beside the link cable's. */
	nl->joyPort = port + 1;
	nl->syncGrain = NETLINK_GRAIN;
	nl->publishedSafeUntil = 0;
	nl->activeUntil = 0;
	nl->wordReadyTick = 0;
	nl->mode = (enum GBASIOMode) -1;
	memset(nl->multiData, 0xFF, sizeof(nl->multiData));
}

void GBASIONetlinkDestroy(struct GBASIONetlink* nl) {
	if (nl->attached && nl->link) {
		nl->link->detach(nl->handle);
		nl->attached = false;
	}
	if (nl->joyAttached && nl->link) {
		nl->link->detach(nl->joyHandle);
		nl->joyAttached = false;
	}
}

static bool GBASIONetlinkInit(struct GBASIODriver* driver) {
	struct GBASIONetlink* nl = (struct GBASIONetlink*) driver;
	if (!nl->link) {
		return false;
	}

	nl->handle = nl->link->attach(nl->port, NETLINK_PROTOCOL, GBA_ARM7TDMI_FREQUENCY);
	if (!nl->handle) {
		return false;
	}
	nl->attached = true;
	_refreshPeers(nl);

	/* The GameCube lead's port, alongside the link cable's. Attaching costs
	 * nothing while nothing is cabled to it: an unjoined port bounds no one and
	 * carries nothing, so a handheld that never meets a GameCube is unaffected. */
	nl->joyHandle = nl->link->attach(nl->joyPort, JOYLINK_PROTOCOL, GBA_ARM7TDMI_FREQUENCY);
	if (nl->joyHandle) {
		nl->joyAttached = true;
		_readJoyPeers(nl);
	}

	mTimingSchedule(&driver->p->p->timing, &nl->event, (int32_t) nl->syncGrain);
	return true;
}

static void GBASIONetlinkDeinit(struct GBASIODriver* driver) {
	struct GBASIONetlink* nl = (struct GBASIONetlink*) driver;
	mTimingDeschedule(&driver->p->p->timing, &nl->event);
	mTimingDeschedule(&driver->p->p->timing, &nl->frameEndEvent);
	mTimingDeschedule(&driver->p->p->timing, &nl->queueEvent);
	mTimingDeschedule(&driver->p->p->timing, &nl->joyQueueEvent);
	GBASIONetlinkDestroy(nl);
}

static void GBASIONetlinkReset(struct GBASIODriver* driver) {
	struct GBASIONetlink* nl = (struct GBASIONetlink*) driver;
	nl->transferActive = false;
	nl->pendingStart = false;
	nl->resume = false;
	nl->wordReadyTick = 0;
	nl->received = 0;
	memset(nl->multiData, 0xFF, sizeof(nl->multiData));

	/* A reset puts mGBA's cycle counter back to zero, which would read as an
	 * enormous jump backwards. Re-anchor instead, keeping the accumulated total
	 * moving forward so the bus never sees this machine's clock go back.
	 */
	nl->haveRaw = false;
	nl->linesPublished = false;

	/* The edge is taken from the clock again at the next frame-start advance,
	 * where the port's ticks may move on. Held sends stay held. */
	nl->frameEdgeKnown = false;
	nl->reportedLocalKnown = false;
	nl->grant = RETRO_LINK_UNBOUNDED;
	nl->joyGrant = RETRO_LINK_UNBOUNDED;
	nl->eventLimit = RETRO_LINK_UNBOUNDED;

	/* Put the pump back on the schedule.
	 *
	 * GBAReset calls mTimingClear before it gets here, so every event booked in
	 * init is already gone. Miss this and the link looks perfect from outside:
	 * the port is attached, the bus reports both machines, and not one byte ever
	 * crosses, because nothing is left to call advance or drain the inbox.
	 * GBASIODolphinReset does the same thing for the same reason. */
	mTimingDeschedule(&driver->p->p->timing, &nl->event);
	mTimingSchedule(&driver->p->p->timing, &nl->event, (int32_t) nl->syncGrain);

	/* Messages for this console are applied after its reset. Every one has
	 * landed already, and the clock is left to anchor at its next reading. */
	mTimingDeschedule(&driver->p->p->timing, &nl->queueEvent);
	if (nl->queueCount) {
		mTimingSchedule(&driver->p->p->timing, &nl->queueEvent, 0);
	}
	mTimingDeschedule(&driver->p->p->timing, &nl->joyQueueEvent);
	if (nl->joyQueueCount) {
		mTimingSchedule(&driver->p->p->timing, &nl->joyQueueEvent, 0);
	}
}

static void GBASIONetlinkSetMode(struct GBASIODriver* driver, enum GBASIOMode mode) {
	struct GBASIONetlink* nl = (struct GBASIONetlink*) driver;
	nl->mode = mode;

	/* The horizon follows the mode, because the shortest transfer does. Nothing
	 * may be in flight across the change: a transfer announced under the old
	 * horizon would complete under the new one, and the peer would be looking
	 * for it at a different tick.
	 *
	 * The event is re-booked at the new grain straight away rather than at the
	 * end of the one already scheduled. A machine dropping from multiplayer's
	 * 256 into normal mode's 64 would otherwise spend its first three grains
	 * blind, which is a whole normal-mode transfer. */
	nl->transferActive = false;
	nl->pendingStart = false;
	nl->wordReadyTick = 0;
	nl->received = 0;
	nl->syncGrain = _schedulingGrain(nl, mode, _now(nl));
	if (nl->d.p && nl->d.p->p) {
		_bookLinkEvent(nl, (int32_t) nl->syncGrain);
	}

	mLOG(GBA_SIO, DEBUG, "netlink: mode -> %i (peers %u, id %i)", (int) mode, nl->peers, nl->selfId);
	if (nl->attached) {
		_refreshPeers(nl);
		_send(nl, _commitTick(nl), NL_MODE, (uint32_t) mode, _stateToken(nl));
		_updateReady(nl);
	}
}

static bool GBASIONetlinkHandlesMode(struct GBASIODriver* driver, enum GBASIOMode mode) {
	UNUSED(driver);
	UNUSED(mode);
	/* Every mode, as the in-process lockstep driver also answers.
	 *
	 * Tempting to claim only GBA_SIO_MULTI, since that is the only one this
	 * actually carries, but handlesMode is not only about carrying:
	 * GBASIOWriteSIOCNT consults the driver for deviceId and connectedDevices
	 * ONLY when it returns true. Say no for the mode a game happens to be in
	 * when it first probes the port, and it reads back a connected count of
	 * zero, decides there is no one on the other end, and never switches to
	 * multiplayer -- so the one mode this does carry is never reached.
	 *
	 * Declining to carry a transfer belongs in start() instead, where saying so
	 * costs nothing. */
	return true;
}

static int GBASIONetlinkConnectedDevices(struct GBASIODriver* driver) {
	struct GBASIONetlink* nl = (struct GBASIONetlink*) driver;
	if (nl->mode == GBA_SIO_JOYBUS) {
		/* A GameCube is one device on the other end, however many handhelds are
		 * on the link cable. */
		return nl->joyPeers >= 2 ? 1 : 0;
	}
	/* Membership is cached by the netlink timing event. GBASIOWriteSIOCNT calls
	 * connectedDevices and deviceId on every guest write, and multiplayer games
	 * write SIOCNT continuously. Refreshing here made each write take the
	 * frontend's global link mutex twice, in addition to the regular rendezvous.
	 *
	 * The event polls membership once per grain and is explicitly woken by a
	 * topology change, so the cached values are both timely and the same values
	 * these two callbacks would obtain back-to-back. */
	/* mGBA counts the other machines on the cable, not including this one. */
	return nl->peers > 0 ? (int) (nl->peers - 1) : 0;
}

static int GBASIONetlinkDeviceId(struct GBASIODriver* driver) {
	struct GBASIONetlink* nl = (struct GBASIONetlink*) driver;
	return nl->selfId;
}

/* Present but pass-through, exactly as the lockstep driver's are. What matters
 * is that they EXIST: GBASIOWriteSIOCNT treats a driver without them as one that
 * does not handle the write, and the value the guest reads back is decided by
 * that path rather than by this one. */
static uint16_t GBASIONetlinkWriteSIOCNT(struct GBASIODriver* driver, uint16_t value) {
	struct GBASIONetlink* nl = (struct GBASIONetlink*) driver;

	/* An unlinked machine in normal mode reads SI high, which is what mGBA does
	 * with no driver installed. Worth restoring by hand because installing this
	 * driver takes that dummy path away, and with the link option now on by
	 * default that would reach every Game Boy Advance in the room rather than
	 * only the cabled ones. */
	if ((nl->mode == GBA_SIO_NORMAL_8 || nl->mode == GBA_SIO_NORMAL_32) && nl->peers < 2) {
		value = GBASIONormalFillSi(value);
	}
	return value;
}

static uint16_t GBASIONetlinkWriteRCNT(struct GBASIODriver* driver, uint16_t value) {
	struct GBASIONetlink* nl = (struct GBASIONetlink*) driver;
	uint8_t mine = (uint8_t) (value & 0xFF);

	if (!nl->attached) {
		return value;
	}

	/* Publish only when something actually changed. A game polling this line in
	 * a tight loop would otherwise flood the bus with identical states.
	 *
	 * The first write is always published, changed or not. A GBA boots by
	 * writing RCNT with every line an input, whose low byte is zero, and zero
	 * is also what this field starts at, so on the one reading either machine
	 * actually performs, "nothing changed" was true and neither ever heard
	 * from the other at all. */
	if (mine != nl->lines || !nl->linesPublished) {
		nl->lines = mine;
		nl->linesPublished = true;
		_send(nl, _commitTick(nl), NL_LINES, mine, _stateToken(nl));
	}

	_refreshPeers(nl);

	if (nl->peers < 2) {
		/* Nothing on the other end, so nothing to wire: the guest reads back what
		 * it wrote, which is what mGBA does in this mode with no driver at all.
		 *
		 * Floating the lines high here instead was tried, on the grounds that an
		 * undriven line is pulled up and that is the more faithful reading. It
		 * makes no difference to a game picking a cable up mid-session, so it is
		 * not worth departing from the behavior every unlinked machine has had.
		 */
		return value;
	}
	return _wireLines(nl, value);
}

static bool GBASIONetlinkStart(struct GBASIODriver* driver) {
	struct GBASIONetlink* nl = (struct GBASIONetlink*) driver;
	uint64_t commit;
	uint64_t finish;
	int32_t cycles;

	/* Without a port no frame ever starts, so frame stays at the edge: let
	 * mGBA time the transfer, as it does with no driver. */
	if (!nl->attached) {
		return true;
	}
	/* Attached, the guest runs only inside a frame, so at an edge only a
	 * state load restores a busy SIOCNT, and the state books the transfer's
	 * end. */
	if (nl->frame == GBA_NETLINK_AT_EDGE) {
		return false;
	}
	_refreshPeers(nl);

	if (!_carried(nl->mode)) {
		/* UART and JOY are not carried. Let mGBA time them and hand the guest the
		 * 0xFFFF of an unanswered cable, which is more honest than carrying them
		 * badly. */
		return true;
	}

	if (nl->peers < 2) {
		/* Nothing on the other end. Let mGBA time the transfer itself and read
		 * back the 0xFFFF an unanswered cable gives. */
		return true;
	}

	if (nl->mode == GBA_SIO_MULTI) {
		if (nl->selfId != 0) {
			mLOG(GBA_SIO, DEBUG, "Secondary player attempted to start a transfer");
			return false;
		}
	} else {
		/* Normal mode's clock owner is whichever unit is driving SC, which the
		 * GUEST chooses in SIOCNT. It is NOT the machine at the head of the
		 * cable: on a single-cartridge link the host drives the clock wherever it
		 * happens to be plugged in, and the client has no cartridge to have an
		 * opinion with.
		 *
		 * A unit on the external clock that reaches here has armed itself and is
		 * waiting to be clocked. Nothing is scheduled for it: the master's start
		 * message books its completion when it arrives, exactly as a multiplayer
		 * child's is. */
		/* Bit 0, SC, not bit 1.
		 *
		 * mGBA's names for these two do not line up with what they select.
		 * GetSc is bit 0 and is the one that says "this unit drives the clock";
		 * IsInternalSc is bit 1 and picks how FAST the internal clock runs, 256
		 * kHz or 2 MHz, which is why GBASIOTransferCycles consults it and this
		 * must not. Gating on the speed bit meant the clock owner was never
		 * recognised: the host set SC and start, this armed it as a listener
		 * instead and scheduled no completion at all, the transfer never
		 * finished, and the game spun writing SIOCNT 0x1081 sixty-seven thousand
		 * times waiting for a transfer that could not end. */
		if (!GBASIONormalGetSc(nl->d.p->siocnt)) {
			return false;
		}
		/* Any party, not just a pair.
		 *
		 * Refusing above two was wrong about what single-cartridge boot is. A
		 * host sends to up to three clients at once, and the protocol drops into
		 * normal mode partway through however many are listening; declining
		 * there let mGBA time the transfer locally and hand back the 0xFFFFFFFF
		 * of an unanswered cable, so a party of three transferred the program
		 * and then stalled with ERROR! on every screen.
		 *
		 * How the words are read is what changes with the party, and that is
		 * _peerWord's business rather than this one's. */
	}
	if (nl->transferActive) {
		mLOG(GBA_SIO, GAME_ERROR, "Transfer restarted unexpectedly");
		return false;
	}
	nl->activeUntil = _now(nl) + NETLINK_ACTIVE_HOLD;
	nl->syncGrain = _grainForMode(nl, nl->mode);

	commit = _commitTick(nl);
	cycles = GBASIOTransferCycles(nl->mode, nl->d.p->siocnt, (int) nl->peers - 1);
	finish = commit + (uint64_t) cycles;

	nl->received = 0;
	memset(nl->multiData, 0xFF, sizeof(nl->multiData));
	memset(nl->normalData, 0xFF, sizeof(nl->normalData));
	_storeWord(nl, (unsigned) nl->selfId, _localWord(nl));

	/* The finish time rides as the message's TICK, not in its body.
	 *
	 * Ticks are counted from each machine's own power-on, so an absolute one put
	 * in the payload means nothing at the other end: the bus converts the tick
	 * FIELD between timelines and cannot convert bytes it is only carrying. Sent
	 * as a raw number it had every transfer completing at a meaningless moment,
	 * and every one of them finished without the other half's data. So the start
	 * is stamped at the transfer's finish and the body carries only how long the
	 * transfer takes, which is a duration and means the same on both machines. */
	/* Both stamped at the commit tick, start first.
	 *
	 * The inbox is ordered by tick, so stamping the start at the FINISH tick put
	 * it behind the data: the slave stored the master's half, then processed the
	 * start, which resets the transfer and threw that half away. Every transfer
	 * then finished a player short.
	 *
	 * The duration goes in the body instead. It is a count of cycles rather than
	 * a moment, so unlike an absolute tick it means the same thing on both
	 * machines, and the slave gets its finish by adding it to the converted tick
	 * the start arrived on. */
	_send(nl, commit, NL_XFER_START, (uint32_t) cycles, 0);
	_send(nl, commit, NL_XFER_DATA,
	      nl->mode == GBA_SIO_MULTI ? nl->multiData[nl->selfId] : nl->normalData[nl->selfId], 0);

	/* Completion is scheduled here rather than left to mGBA, because it has to
	 * land on the horizon the peers were told about and not at the instant the
	 * guest wrote the start bit. */
	_scheduleFinish(nl, finish);
	return false;
}

static void GBASIONetlinkFinishMultiplayer(struct GBASIODriver* driver, uint16_t data[4]) {
	struct GBASIONetlink* nl = (struct GBASIONetlink*) driver;
	unsigned i;

	if (nl->peers < 2) {
		nl->transferActive = false;
		memset(data, 0xFF, sizeof(uint16_t) * 4);
		return;
	}

	for (i = 0; i < 4; ++i) {
		bool have = i < MAX_GBAS && (nl->received & (1u << i));
		data[i] = have ? nl->multiData[i] : 0xFFFF;
	}

	mLOG(GBA_SIO, DEBUG, "netlink: id %i siocnt %04X irq %i busy %i ready %i si %i xfer %04X %04X",
	     nl->selfId, driver->p->siocnt,
	     (int) !!(driver->p->siocnt & 0x4000), (int) !!(driver->p->siocnt & 0x0080),
	     (int) !!(driver->p->siocnt & 0x0008), (int) !!(driver->p->siocnt & 0x0004),
	     data[0], data[1]);

	if (nl->received != ((1u << nl->peers) - 1)) {
		mLOG(GBA_SIO, DEBUG, "netlink: id %i short: got %02X want %02X", nl->selfId, nl->received, (1u << nl->peers) - 1);
	}

	nl->transferActive = false;
	/* The serial IRQ raised by this completion is what prompts a child to write
	 * its next SIOMLT_SEND word. Do not let a future-stamped START latch that
	 * register until the CPU has had one scheduling grain to run the handler. */
	if (nl->selfId != 0) {
		nl->wordReadyTick = _now(nl) + nl->syncGrain;
	}
	nl->received = 0;
	memset(nl->multiData, 0xFF, sizeof(nl->multiData));
}

/* What the other unit put on the wire, in normal mode.
 *
 * Normal mode is point to point: SO of one goes to SI of the other, both ways at
 * once, so with two machines each simply reads the other's word. mGBA's own
 * lockstep driver hands the clock owner nothing at all here, which is fine for a
 * game that only ever talks downstream and useless for single-cartridge boot,
 * where the host reads the client's answers the whole way through.
 */
static uint32_t _peerWord(struct GBASIONetlink* nl, uint32_t empty) {
	unsigned other;

	if (nl->peers < 2 || nl->mode == GBA_SIO_MULTI) {
		return empty;
	}

	if (nl->peers == 2) {
		/* A pair is crossed: each unit's SO goes to the other's SI, so each
		 * simply reads the other's word. */
		other = nl->selfId == 0 ? 1u : 0u;
	} else {
		/* More than two is a CHAIN. SO goes to the next unit's SI down the
		 * cable, so a unit reads the one before it, and the clock owner at the
		 * head has nothing feeding its SI at all -- the last unit's output goes
		 * nowhere. mGBA's own lockstep driver reads the same way. */
		if (nl->selfId == 0) {
			return empty;
		}
		other = (unsigned) nl->selfId - 1u;
	}
	if (!(nl->received & (1u << other))) {
		mLOG(GBA_SIO, DEBUG, "netlink: normal transfer finished with no answer");
		return empty;
	}
	return nl->normalData[other];
}

static uint8_t GBASIONetlinkFinishNormal8(struct GBASIODriver* driver) {
	struct GBASIONetlink* nl = (struct GBASIONetlink*) driver;
	uint8_t data = (uint8_t) _peerWord(nl, 0xFF);
	nl->transferActive = false;
	nl->received = 0;
	return data;
}

static uint32_t GBASIONetlinkFinishNormal32(struct GBASIODriver* driver) {
	struct GBASIONetlink* nl = (struct GBASIONetlink*) driver;
	uint32_t data = _peerWord(nl, 0xFFFFFFFF);
	nl->transferActive = false;
	nl->received = 0;
	return data;
}

static uint32_t GBASIONetlinkDriverId(const struct GBASIODriver* driver) {
	UNUSED(driver);
	return GBA_NETLINK_DRIVER_ID;
}

bool GBASIONetlinkStateValid(const void* state, size_t size) {
	const uint8_t* block = state;
	return size == STATE_SIZE && _read32(block) == STATE_VERSION &&
	       _read32(&block[STATE_QUEUE_OFFSET]) <= GBA_NETLINK_MAX_QUEUED &&
	       _read32(&block[STATE_HELD_OFFSET]) <= GBA_NETLINK_MAX_HELD &&
	       _read32(&block[STATE_JOY_QUEUE_OFFSET]) <= GBA_NETLINK_MAX_QUEUED &&
	       _read32(&block[STATE_ADVANCE_OFFSET + 1]) <= 2;
}

/* States are taken at frame edges, or inside the link event's advance. The
 * frame-end event is never saved, nor are the link cable's grant and the last
 * local tick reported, which the next advance sets again. The GameCube port's
 * grant is kept: a frame-start advance reckons the port's promise from it.
 * Nothing here calls the port or books an event. */
static void GBASIONetlinkSaveState(struct GBASIODriver* driver, void** state, size_t* size) {
	struct GBASIONetlink* nl = (struct GBASIONetlink*) driver;
	struct mTiming* timing = &driver->p->p->timing;
	uint32_t booked = 0;
	bool joyBooked;
	bool inAdvance;
	uint8_t* block;
	uint8_t* p;
	unsigned i;

	*state = NULL;
	*size = 0;
	if (!nl->attached) {
		return;
	}
	block = calloc(1, STATE_SIZE);
	if (!block) {
		return;
	}
	p = block;
	_put32(&p, STATE_VERSION);
	_put64(&p, nl->nowBase);
	_put32(&p, (uint32_t) nl->lastRaw);
	_put8(&p, nl->haveRaw);
	_put64(&p, nl->frameEdge);
	_put8(&p, nl->frameEdgeKnown);
	_put64(&p, nl->publishedSafeUntil);
	_put64(&p, nl->syncGrain);
	_put32(&p, (uint32_t) nl->mode);
	/* The membership the state was saved under, compared on a load. */
	_put32(&p, (uint32_t) nl->selfId);
	_put32(&p, nl->peers);
	_put8(&p, nl->lines);
	_put8(&p, nl->linesPublished);
	_put8(&p, nl->transferActive);
	_put8(&p, nl->pendingStart);
	_put64(&p, nl->pendingTick);
	_put64(&p, nl->finishTick);
	_put64(&p, nl->wordReadyTick);
	_put64(&p, nl->activeUntil);
	_put32(&p, nl->received);
	for (i = 0; i < MAX_GBAS; ++i) {
		_put16(&p, nl->multiData[i]);
	}
	for (i = 0; i < MAX_GBAS; ++i) {
		_put32(&p, nl->normalData[i]);
	}
	for (i = 0; i < MAX_GBAS; ++i) {
		_put32(&p, (uint32_t) nl->peerModes[i]);
	}
	_put32(&p, nl->peerModesSeen);
	for (i = 0; i < MAX_GBAS; ++i) {
		_put8(&p, nl->peerLines[i]);
	}
	_put32(&p, nl->peerLinesSeen);
	_put32(&p, nl->peerModeAcks);
	_put32(&p, nl->peerLineAcks);
	_put32(&p, nl->peerCartridges);
	_put32(&p, nl->peerCartridgesSeen);
	_put32(&p, nl->peerMultibootReady);
	_put8(&p, nl->multibootReady);
	_put32(&p, nl->stateGeneration);
	_put64(&p, nl->nextStateAnnounce);
	/* A load sets these through the driver before its block is read, and
	 * mGBA's state leaves out the word a child or a normal-mode unit sends. */
	_put16(&p, driver->p->rcnt);
	_put16(&p, driver->p->siocnt);
	_put16(&p, driver->p->p->memory.io[GBA_REG(SIOMLT_SEND)]);
	/* The cycles until each event falls due; one may be overdue. */
	if (mTimingIsScheduled(timing, &nl->event)) {
		booked |= STATE_BOOKED_LINK;
	}
	if (mTimingIsScheduled(timing, &nl->queueEvent)) {
		booked |= STATE_BOOKED_QUEUE;
	}
	if (mTimingIsScheduled(timing, &driver->p->completeEvent)) {
		booked |= STATE_BOOKED_COMPLETE;
	}
	_put32(&p, booked);
	_put32(&p, (booked & STATE_BOOKED_LINK) ? (uint32_t) mTimingUntil(timing, &nl->event) : 0);
	_put32(&p, (booked & STATE_BOOKED_QUEUE) ? (uint32_t) mTimingUntil(timing, &nl->queueEvent) : 0);
	/* mGBA saves this one booked or not, so its tick is kept either way. */
	_put32(&p, (uint32_t) mTimingUntil(timing, &driver->p->completeEvent));
	if (p - block != STATE_QUEUE_OFFSET) {
		mLOG(GBA_SIO, ERROR, "netlink: state head is %i bytes, not %i", (int) (p - block), STATE_QUEUE_OFFSET);
	}

	_put32(&p, nl->queueCount);
	for (i = 0; i < nl->queueCount; ++i) {
		_put64(&p, nl->queue[i].tick);
		_put32(&p, nl->queue[i].from);
		memcpy(p, nl->queue[i].message, NL_MSG_SIZE);
		p += NL_MSG_SIZE;
	}
	p = &block[STATE_HELD_OFFSET];
	_put32(&p, nl->heldCount);
	for (i = 0; i < nl->heldCount; ++i) {
		_put64(&p, nl->held[i].tick);
		_put32(&p, nl->held[i].to);
		memcpy(p, nl->held[i].message, NL_MSG_SIZE);
		p += NL_MSG_SIZE;
	}

	p = &block[STATE_JOY_OFFSET];
	_put32(&p, nl->joyIndex);
	_put32(&p, nl->joyPeers);
	_put64(&p, nl->joyPublishedSafeUntil);
	_put64(&p, nl->joyGrant);
	joyBooked = mTimingIsScheduled(timing, &nl->joyQueueEvent);
	_put8(&p, joyBooked);
	_put32(&p, joyBooked ? (uint32_t) mTimingUntil(timing, &nl->joyQueueEvent) : 0);
	_put32(&p, nl->joyQueueCount);
	for (i = 0; i < nl->joyQueueCount; ++i) {
		_put64(&p, nl->joyQueue[i].tick);
		_put32(&p, nl->joyQueue[i].from);
		memcpy(p, nl->joyQueue[i].message, NL_MSG_SIZE);
		p += NL_MSG_SIZE;
	}

	/* Saved while the advance waits, or loaded and not yet made again. The
	 * CPU's next event is mid-update inside an event, so it is kept as it
	 * stands. */
	inAdvance = nl->advancing || nl->resume;
	p = &block[STATE_ADVANCE_OFFSET];
	_put8(&p, inAdvance);
	if (inAdvance) {
		_put32(&p, nl->advanceCount);
		for (i = 0; i < nl->advanceCount; ++i) {
			_put64(&p, nl->advance[i].local);
			_put64(&p, nl->advance[i].safe);
			_put64(&p, nl->advance[i].request);
			_put32(&p, nl->advance[i].wake);
		}
		p = &block[STATE_ADVANCE_EVENT_OFFSET];
		_put64(&p, nl->eventNow);
		_put32(&p, nl->eventLate);
		_put32(&p, (uint32_t) driver->p->p->cpu->nextEvent);
	}

	*state = block;
	*size = STATE_SIZE;
}

static void _bookSaved(struct mTiming* timing, struct mTimingEvent* event, bool booked, int32_t until) {
	mTimingDeschedule(timing, event);
	if (booked) {
		mTimingSchedule(timing, event, until);
	}
}

/* Called after the machine's own state is loaded, which may have called the
 * driver: every saved field, the queues and the held list replace what is
 * there. */
static bool GBASIONetlinkLoadState(struct GBASIODriver* driver, const void* state, size_t size) {
	struct GBASIONetlink* nl = (struct GBASIONetlink*) driver;
	struct mTiming* timing = &driver->p->p->timing;
	const uint8_t* block = state;
	const uint8_t* p;
	uint32_t booked;
	int32_t linkUntil;
	int32_t queueUntil;
	int32_t completeUntil;
	bool joyBooked;
	int32_t joyUntil;
	int32_t cpuNextEvent;
	unsigned i;

	if (!GBASIONetlinkStateValid(state, size)) {
		return false;
	}
	if (!nl->attached) {
		return true;
	}
	p = &block[4];
	nl->nowBase = _take64(&p);
	nl->lastRaw = (int32_t) _take32(&p);
	nl->haveRaw = _take8(&p);
	nl->frameEdge = _take64(&p);
	nl->frameEdgeKnown = _take8(&p);
	nl->publishedSafeUntil = _take64(&p);
	nl->syncGrain = _take64(&p);
	nl->mode = (enum GBASIOMode) (int32_t) _take32(&p);
	nl->selfId = (int) (int32_t) _take32(&p);
	nl->peers = _take32(&p);
	nl->lines = _take8(&p);
	nl->linesPublished = _take8(&p);
	nl->transferActive = _take8(&p);
	nl->pendingStart = _take8(&p);
	nl->pendingTick = _take64(&p);
	nl->finishTick = _take64(&p);
	nl->wordReadyTick = _take64(&p);
	nl->activeUntil = _take64(&p);
	nl->received = _take32(&p);
	for (i = 0; i < MAX_GBAS; ++i) {
		nl->multiData[i] = _take16(&p);
	}
	for (i = 0; i < MAX_GBAS; ++i) {
		nl->normalData[i] = _take32(&p);
	}
	for (i = 0; i < MAX_GBAS; ++i) {
		nl->peerModes[i] = (enum GBASIOMode) (int32_t) _take32(&p);
	}
	nl->peerModesSeen = _take32(&p);
	for (i = 0; i < MAX_GBAS; ++i) {
		nl->peerLines[i] = _take8(&p);
	}
	nl->peerLinesSeen = _take32(&p);
	nl->peerModeAcks = _take32(&p);
	nl->peerLineAcks = _take32(&p);
	nl->peerCartridges = _take32(&p);
	nl->peerCartridgesSeen = _take32(&p);
	nl->peerMultibootReady = _take32(&p);
	nl->multibootReady = _take8(&p);
	nl->stateGeneration = _take32(&p);
	nl->nextStateAnnounce = _take64(&p);
	driver->p->rcnt = _take16(&p);
	driver->p->siocnt = _take16(&p);
	driver->p->p->memory.io[GBA_REG(SIOMLT_SEND)] = _take16(&p);
	booked = _take32(&p);
	linkUntil = (int32_t) _take32(&p);
	queueUntil = (int32_t) _take32(&p);
	completeUntil = (int32_t) _take32(&p);

	p = &block[STATE_QUEUE_OFFSET];
	nl->queueCount = _take32(&p);
	for (i = 0; i < nl->queueCount; ++i) {
		nl->queue[i].tick = _take64(&p);
		nl->queue[i].from = _take32(&p);
		memcpy(nl->queue[i].message, p, NL_MSG_SIZE);
		p += NL_MSG_SIZE;
	}
	p = &block[STATE_HELD_OFFSET];
	nl->heldCount = _take32(&p);
	for (i = 0; i < nl->heldCount; ++i) {
		nl->held[i].tick = _take64(&p);
		nl->held[i].to = _take32(&p);
		memcpy(nl->held[i].message, p, NL_MSG_SIZE);
		p += NL_MSG_SIZE;
	}
	p = &block[STATE_JOY_OFFSET];
	nl->joyIndex = _take32(&p);
	nl->joyPeers = _take32(&p);
	nl->joyPublishedSafeUntil = _take64(&p);
	nl->joyGrant = _take64(&p);
	joyBooked = _take8(&p);
	joyUntil = (int32_t) _take32(&p);
	nl->joyQueueCount = _take32(&p);
	for (i = 0; i < nl->joyQueueCount; ++i) {
		nl->joyQueue[i].tick = _take64(&p);
		nl->joyQueue[i].from = _take32(&p);
		memcpy(nl->joyQueue[i].message, p, NL_MSG_SIZE);
		p += NL_MSG_SIZE;
	}
	p = &block[STATE_ADVANCE_OFFSET];
	nl->resume = _take8(&p);
	nl->advanceCount = _take32(&p);
	for (i = 0; i < nl->advanceCount; ++i) {
		nl->advance[i].local = _take64(&p);
		nl->advance[i].safe = _take64(&p);
		nl->advance[i].request = _take64(&p);
		nl->advance[i].wake = _take32(&p);
	}
	p = &block[STATE_ADVANCE_EVENT_OFFSET];
	nl->eventNow = _take64(&p);
	nl->eventLate = _take32(&p);
	cpuNextEvent = (int32_t) _take32(&p);

	/* The first advance of the next frame may report any local tick. */
	nl->frame = GBA_NETLINK_AT_EDGE;
	nl->reportedLocalKnown = false;
	nl->grant = RETRO_LINK_UNBOUNDED;
	nl->eventLimit = RETRO_LINK_UNBOUNDED;
	mTimingDeschedule(timing, &nl->frameEndEvent);
	_bookSaved(timing, &nl->event, booked & STATE_BOOKED_LINK, linkUntil);
	_bookSaved(timing, &nl->queueEvent, booked & STATE_BOOKED_QUEUE, queueUntil);
	_bookSaved(timing, &driver->p->completeEvent, booked & STATE_BOOKED_COMPLETE, completeUntil);
	if (!(booked & STATE_BOOKED_COMPLETE)) {
		driver->p->completeEvent.when = mTimingCurrentTime(timing) + completeUntil;
	}

	/* As with the link cable's messages below, the GameCube's commands are
	 * answered only under the membership they came in under. */
	if (_readJoyPeers(nl)) {
		nl->joyQueueCount = 0;
		joyBooked = false;
	}
	_bookSaved(timing, &nl->joyQueueEvent, joyBooked, joyUntil);

	/* Membership is the bus's, not the state's. Each queued message names its
	 * sender in the membership the state was saved under, and a message
	 * applied under another would be taken for, or answered to, the wrong
	 * machine; every peer says it all again instead. */
	if (_readPeers(nl)) {
		nl->queueCount = 0;
		mTimingDeschedule(timing, &nl->queueEvent);
		_peersChanged(nl);
	}

	/* The next retro_run makes the saved advance again, from its local tick,
	 * and the bookings above leave the CPU's next event as it stood. */
	if (nl->resume) {
		nl->reportedLocal = nl->advance[0].local;
		nl->reportedLocalKnown = true;
		driver->p->p->cpu->nextEvent = cpuNextEvent;
	}
	return true;
}

void GBASIONetlinkForget(struct GBASIONetlink* nl) {
	struct mTiming* timing;

	if (!nl->attached) {
		return;
	}
	timing = &nl->d.p->p->timing;
	nl->transferActive = false;
	nl->pendingStart = false;
	nl->resume = false;
	nl->wordReadyTick = 0;
	nl->activeUntil = 0;
	nl->received = 0;
	memset(nl->multiData, 0xFF, sizeof(nl->multiData));
	memset(nl->normalData, 0xFF, sizeof(nl->normalData));
	nl->queueCount = 0;
	nl->heldCount = 0;
	nl->linesPublished = false;

	/* The ticks go on from where they stood, and the edge is taken from
	 * the clock again at the next frame-start advance. */
	nl->haveRaw = false;
	nl->frame = GBA_NETLINK_AT_EDGE;
	nl->frameEdgeKnown = false;
	nl->reportedLocalKnown = false;
	nl->grant = RETRO_LINK_UNBOUNDED;
	nl->joyGrant = RETRO_LINK_UNBOUNDED;
	nl->eventLimit = RETRO_LINK_UNBOUNDED;
	nl->joyQueueCount = 0;
	mTimingDeschedule(timing, &nl->frameEndEvent);
	mTimingDeschedule(timing, &nl->queueEvent);
	mTimingDeschedule(timing, &nl->joyQueueEvent);

	_readPeers(nl);
	_peersChanged(nl);
	_readJoyPeers(nl);
	mTimingDeschedule(timing, &nl->event);
	mTimingSchedule(timing, &nl->event, (int32_t) nl->syncGrain);
}

/* One advance of the link event, and the messages it made receivable. */
static uint64_t _eventAdvance(struct GBASIONetlink* nl, uint64_t now) {
	uint64_t local = _reported(nl, now);
	uint64_t safe = local + nl->syncGrain;
	uint64_t grant;
	if (safe < nl->publishedSafeUntil) {
		safe = nl->publishedSafeUntil;
	}
	grant = _advanceAll(nl, local, safe, nl->frameEnd, NULL);
	_pump(nl);
	_pumpJoy(nl);
	return grant;
}

/* Asked again while the machine stands at or past the grant, never past the
 * frame-end tick. */
static void _eventAdvanceOn(struct GBASIONetlink* nl, uint64_t now, uint64_t grant) {
	while (grant != RETRO_LINK_UNBOUNDED && grant <= now && grant < nl->frameEnd) {
		grant = _eventAdvance(nl, now);
	}
}

static void _netlinkEvent(struct mTiming* timing, void* context, uint32_t cyclesLate) {
	struct GBASIONetlink* nl = context;
	uint64_t now;
	uint64_t due;
	uint64_t grant;

	if (!nl->attached) {
		return;
	}

	/* The machine runs on to this event, so it must not fall due past the
	 * grant. Its own tick: an earlier event of this tick may have run the
	 * machine on already, as an interrupt's entry does, which is the
	 * instruction in progress. */
	now = _now(nl);
	due = now - cyclesLate;
	if (*timing->relativeCycles > 0) {
		due -= (uint64_t) *timing->relativeCycles;
	}
	if (nl->frame == GBA_NETLINK_IN_FRAME && due > nl->eventLimit) {
		mLOG(GBA_SIO, ERROR, "netlink: link event due at %" PRIu64 ", past %" PRIu64, due, nl->eventLimit);
	}

	/* Due at or after the frame-end tick, this waits for the next frame. */
	if (nl->frame != GBA_NETLINK_IN_FRAME || now - cyclesLate >= nl->frameEnd) {
		if (nl->frame == GBA_NETLINK_AT_EDGE) {
			_outsideFrame("link event");
		}
		mTimingSchedule(timing, &nl->event, 1);
		return;
	}
	_updateMultibootReady(nl);

	/* Publish before reading. A peer parked on this core's horizon cannot move
	 * until it has been told the horizon moved, and it may be sitting on the
	 * very message this core is about to want. */
	/* Only when somebody is on either wire. An uncabled port's advance returns
	 * unbounded every time, and the only thing it costs is the lock it takes to
	 * say so -- millions of times over a session. */
	grant = _lowGrant(nl);
	if (nl->peers >= 2 || nl->joyPeers >= 2 || nl->transferActive || nl->pendingStart || grant != RETRO_LINK_UNBOUNDED) {
		nl->eventNow = now;
		nl->eventLate = cyclesLate;
		_eventAdvanceOn(nl, now, _eventAdvance(nl, now));
	} else {
		_pump(nl);
		_pumpJoy(nl);
	}

	_finishEvent(nl, now, cyclesLate);
}

/* The link event's work after its advances. */
static void _finishEvent(struct GBASIONetlink* nl, uint64_t now, uint32_t cyclesLate) {
	int32_t step;

	/* Latch this machine's half once its clock reaches the transfer's start. */
	_latchPendingStart(nl);

	/* Membership is checked here as well as on the paths the guest drives,
	 * because a cable seated while the game is not touching its serial port has
	 * to be noticed too. _refreshPeers itself announces any change. */
	_refreshPeers(nl);

	/* A newly attached core is not immediately a valid message destination: it
	 * first has to publish its clock. If a membership-change announcement lands
	 * in that window the frontend drops it, so retry both pieces until every
	 * current peer has explicitly acknowledged this topology generation. */
	if (nl->attached && nl->peers >= 2 && nl->peers <= MAX_GBAS && nl->selfId < (int) nl->peers) {
		uint32_t expected = (1u << nl->peers) - 1u;
		expected &= ~(1u << nl->selfId);
		if (((nl->peerModeAcks & expected) != expected ||
		     (nl->peerLineAcks & expected) != expected) && now >= nl->nextStateAnnounce) {
			_send(nl, _commitTick(nl), NL_MODE, (uint32_t) nl->mode, _stateToken(nl));
			_send(nl, _commitTick(nl), NL_LINES, nl->lines, _stateToken(nl));
			nl->nextStateAnnounce = now + STATE_ANNOUNCE_RETRY;
		}
	}

	/* Select the next step only after pumping and refreshing membership: either
	 * path may have changed the mode, readiness phase, or party size and thus the
	 * grain. Keeping the value captured at entry would leave one stale coarse
	 * blind window on a coarse-to-fine transition. */
	nl->syncGrain = _schedulingGrain(nl, nl->mode, now);
	step = (int32_t) nl->syncGrain;

	/* Coarsen while there is nothing on either wire and nothing in flight. The
	 * checks are cheap and local; the thing being avoided is not. */
	if (!nl->transferActive && !nl->pendingStart && nl->peers < 2) {
		step = NETLINK_IDLE_GRAIN;
	}

	if (nl->pendingStart && nl->wordReadyTick > now &&
	    nl->wordReadyTick - now < (uint64_t) step) {
		step = (int32_t) (nl->wordReadyTick - now);
	}

	/* A GameCube on the other lead: each advance moves that port's promise
	 * on by at most the shortest reply, so ask again at least that often. */
	if (nl->joyPeers >= 2 && step > (int32_t) JOY_REPLY_MIN_CYCLES) {
		step = (int32_t) JOY_REPLY_MIN_CYCLES;
	}

	step -= (int32_t) cyclesLate;
	if (step < 1) {
		step = 1;
	}

	/* Counted from where the machine stands: time an instruction ran past an
	 * earlier grant is carried, not run again. */
	_bookLinkEvent(nl, step);
}

static void _frameEndEvent(struct mTiming* timing, void* context, uint32_t cyclesLate) {
	struct GBASIONetlink* nl = context;
	UNUSED(timing);
	UNUSED(cyclesLate);
	nl->frame = GBA_NETLINK_FRAME_ENDED;
	/* Stop here, a halted CPU too. */
	GBAInterrupt(nl->d.p->p);
}

bool GBASIONetlinkAttached(const struct GBASIONetlink* nl) {
	return nl->attached;
}

void GBASIONetlinkFrameStart(struct GBASIONetlink* nl) {
	struct mTiming* timing;
	uint64_t now;
	uint64_t safe;
	uint32_t wakeFlags = RETRO_LINK_WAKE_NONE;

	if (!nl->attached) {
		return;
	}
	timing = &nl->d.p->p->timing;
	now = _now(nl);
	if (!nl->frameEdgeKnown) {
		nl->frameEdge = now;
		nl->frameEdgeKnown = true;
	}
	nl->frameEnd = nl->frameEdge + GBA_NETLINK_FRAME_SPAN;

	/* Before any other call on the port. It asks for nothing past the edge,
	 * so it returns without waiting. */
	nl->frame = GBA_NETLINK_IN_FRAME;
	safe = nl->publishedSafeUntil > nl->frameEdge ? nl->publishedSafeUntil : nl->frameEdge;
	_advanceAll(nl, nl->frameEdge, safe, nl->frameEdge, &wakeFlags);

	_sendHeld(nl);
	/* Membership changes only at a frame edge. */
	_refreshPeers(nl);
	_readJoyPeers(nl);
	_pump(nl);
	_pumpJoy(nl);

	/* The link event was booked under an earlier grant, or none. */
	if (mTimingIsScheduled(timing, &nl->event)) {
		int32_t until = mTimingUntil(timing, &nl->event);
		if (until > 0 && now + (uint64_t) until > nl->eventLimit) {
			_bookLinkEvent(nl, until);
		}
	}

	mTimingDeschedule(timing, &nl->frameEndEvent);
	mTimingSchedule(timing, &nl->frameEndEvent, now < nl->frameEnd ? (int32_t) (nl->frameEnd - now) : 1);
}

bool GBASIONetlinkInAdvance(const struct GBASIONetlink* nl) {
	return nl->resume;
}

void GBASIONetlinkFrameResume(struct GBASIONetlink* nl) {
	struct mTiming* timing;
	struct ARMCore* cpu;
	uint64_t grant;

	if (!nl->attached || !nl->resume) {
		GBASIONetlinkFrameStart(nl);
		return;
	}
	timing = &nl->d.p->p->timing;
	nl->resume = false;
	nl->frameEnd = nl->frameEdge + GBA_NETLINK_FRAME_SPAN;
	nl->frame = GBA_NETLINK_IN_FRAME;
	grant = _makeAdvance(nl, NULL);
	_pump(nl);
	_pumpJoy(nl);
	_eventAdvanceOn(nl, nl->eventNow, grant);
	_finishEvent(nl, nl->eventNow, nl->eventLate);

	/* Signed: a late link event may stand past the frame-end tick. */
	mTimingDeschedule(timing, &nl->frameEndEvent);
	mTimingSchedule(timing, &nl->frameEndEvent, (int32_t) (int64_t) (nl->frameEnd - nl->eventNow));

	/* The timing tick the link event ran in goes on: the other events due
	 * then, and a halted CPU's wait. */
	cpu = nl->d.p->p->cpu;
	cpu->nextEvent = cpu->cycles;
}

bool GBASIONetlinkFrameDone(const struct GBASIONetlink* nl) {
	return nl->frame != GBA_NETLINK_IN_FRAME;
}

void GBASIONetlinkFrameEnd(struct GBASIONetlink* nl) {
	uint64_t safe;

	if (!nl->attached) {
		return;
	}
	/* At the frame-end tick even when the last instruction ran past it: the
	 * time beyond is carried into the next frame. */
	safe = nl->publishedSafeUntil > nl->frameEnd ? nl->publishedSafeUntil : nl->frameEnd;
	_advanceAll(nl, nl->frameEnd, safe, nl->frameEnd, NULL);
	_pump(nl);
	_pumpJoy(nl);

	nl->frameEdge = nl->frameEnd;
	nl->frameEdgeKnown = true;
	nl->frame = GBA_NETLINK_AT_EDGE;
	/* Read the clock where the machine stopped, so a reset at this edge
	 * carries the ticks on from there. */
	_now(nl);
}
