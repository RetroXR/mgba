/* Copyright (c) 2013-2026 Jeffrey Pfau
 *
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at http://mozilla.org/MPL/2.0/. */
#ifndef SIO_NETLINK_H
#define SIO_NETLINK_H

#include <mgba-util/common.h>

CXX_GUARD_START

#include <mgba/core/timing.h>
#include <mgba/internal/gba/sio.h>

#include "libretro.h"

/* One retro_run of a linked GBA, in link ticks: mGBA's VIDEO_TOTAL_LENGTH, so
 * the consoles on a bus reach every frame edge at the same instant. */
#define GBA_NETLINK_FRAME_SPAN 280896

/* Sends asked for outside the frame, where the header allows none, are held
 * and sent after the next frame-start advance. */
#define GBA_NETLINK_MAX_HELD 16
#define GBA_NETLINK_MESSAGE_SIZE 12

/* The most messages taken off the bus and waiting for their landing ticks. */
#define GBA_NETLINK_MAX_QUEUED 64

struct GBASIONetlinkHeldSend {
	uint64_t tick;
	unsigned to;
	uint8_t message[GBA_NETLINK_MESSAGE_SIZE];
};

struct GBASIONetlinkQueued {
	uint64_t tick;
	unsigned from;
	uint8_t message[GBA_NETLINK_MESSAGE_SIZE];
};

/* One port's entry in an advance, as it was asked. */
struct GBASIONetlinkAdvance {
	uint64_t local;
	uint64_t safe;
	uint64_t request;
	uint32_t wake;
};

enum GBASIONetlinkFrame {
	/* Between two retro_run calls, as in retro_load_game, retro_reset and
	 * retro_unserialize. */
	GBA_NETLINK_AT_EDGE,
	/* From the frame-start advance until the frame-end event. */
	GBA_NETLINK_IN_FRAME,
	/* From the frame-end event until the frame-end publish. */
	GBA_NETLINK_FRAME_ENDED
};

/* A GBA link cable carried by the frontend's link bus.
 *
 * This is GBASIOLockstepCoordinator's job done one level up. The coordinator
 * is a shared structure behind a mutex, which works when several GBAs run
 * inside one program, but a libretro frontend running two cores at once
 * generally loads each from its own copy of the shared library. Two instances
 * then share no globals whatsoever and cannot find each other, so the bus has
 * to live in the frontend and the cores have to reach it through
 * RETRO_ENVIRONMENT_GET_LINK_INTERFACE.
 *
 * Multiplayer AND normal mode are carried, and JOY on a port of its own;
 * UART is not.
 *
 * Normal mode is what single-cartridge play runs over: the host sends a client
 * with no cartridge at all a program to run out of its RAM, in 32-bit words.
 * At the fast internal clock those words take 256 cycles against multiplayer's
 * 5755; the slow clock takes 2048. The shortest case sets the safe bound, so
 * normal mode cannot share multiplayer's commit horizon and the horizon follows
 * the mode rather than being one constant. */

struct GBASIONetlink {
	struct GBASIODriver d;
	struct mTimingEvent event;

	const struct retro_link_interface* link;
	unsigned port;

	/* What the frontend gave back at attach, and what every later call takes.
	 *
	 * Not a port number: the frontend has no way to tell one core from another
	 * from a bare port, and working it out from the calling thread only holds
	 * for a core that does everything on one. This holds for any of them. */
	retro_link_port_t *handle;
	bool attached;

	/* The GameCube cable, on a port of its own.
	 *
	 * A GBA has one EXT socket and what is in it decides who it talks to: a link
	 * lead to another handheld, or a GameCube lead to a console that treats it as
	 * a controller with a screen. The two speak nothing in common -- one is a
	 * symmetric exchange between equals, the other is a bus where the GameCube
	 * asks and the GBA answers -- so they carry different protocol ids and the
	 * bus refuses to join one to the other, which is the same refusal the room's
	 * plug groups make with the sockets.
	 *
	 * Two bus ports rather than one because the id is fixed at attach and this
	 * machine cannot know which lead someone is about to push in. The room picks
	 * by seating a cable against one port or the other. */
	unsigned joyPort;
	retro_link_port_t *joyHandle;
	bool joyAttached;
	unsigned joyPeers;
	/* This port's index on its bus, which a reply carries. */
	unsigned joyIndex;
	/* The port's promise, never lowered, and its latest grant. Both ports
	 * advance together, and the machine runs to the lower grant. */
	uint64_t joyPublishedSafeUntil;
	uint64_t joyGrant;
	/* The GameCube's commands taken off the bus, in landing order, and the
	 * event that answers each at its landing tick. */
	struct mTimingEvent joyQueueEvent;
	struct GBASIONetlinkQueued joyQueue[GBA_NETLINK_MAX_QUEUED];
	unsigned joyQueueCount;

	/* Index on the bus. Player 0 owns the clock and is the only one that may
	 * originate a transfer, matching real hardware. */
	int selfId;
	unsigned peers;

	/* How far ahead of itself this core promises not to originate anything.
	 * Must stay below the shortest transfer it will carry, or a peer could
	 * still be short of the point where it publishes its half of a transfer
	 * when the transfer is due to complete. */
	/* A monotonic 64-bit clock, accumulated from mGBA's 32-bit one.
	 *
	 * NOT mTimingGlobalTime, which looks like exactly the right thing and is a
	 * trap: mTimingTick only advances globalCycles under ENABLE_DEBUGGERS, so in
	 * a release core it reads zero for ever. mTimingCurrentTime is what mGBA's
	 * own SIO drivers use, and it is an int32 that wraps, so the wraps are
	 * accumulated here into something the bus can compare across machines. */
	int32_t lastRaw;
	bool haveRaw;
	uint64_t nowBase;

	/* This implementation intentionally uses one value for both the lookahead
	 * promise and event cadence. Keeping two always-equal fields only allowed
	 * transitions to update one without the other. */
	uint64_t syncGrain;
	/* The promise: the highest safe tick published, never lowered. */
	uint64_t publishedSafeUntil;
	uint64_t activeUntil;

	enum GBASIOMode mode;

	/* What each machine on the cable is doing, this one included.
	 *
	 * SIOCNT bit 3 is the "all GBAs ready" flag, and GBATEK is explicit that it
	 * is hardware-driven and read-only: a game selects multiplayer mode and then
	 * READS that bit to decide whether anyone is out there. Nothing writes it, so
	 * the driver has to keep it true, which means knowing what every peer is up
	 * to. Ready means all of them are in the same mode as this one. */
	enum GBASIOMode peerModes[MAX_GBAS];
	uint32_t peerModesSeen;

	/* General-purpose line state, which is how a game finds out whether anything
	 * is on the other end at all. A GBA boots into GPIO mode, drives SO and reads
	 * SI, and decides from that; without the peer's lines it only ever reads back
	 * its own and concludes it is alone. Low byte of RCNT: bits 0-3 the SC, SD,
	 * SI and SO data, bits 4-7 their directions, 1 meaning driven. */
	uint8_t lines;
	bool linesPublished;
	uint8_t peerLines[MAX_GBAS];
	uint32_t peerLinesSeen;

	/* A topology announcement is repeated until every current peer acknowledges
	 * both halves. Cores attach asynchronously, so the first broadcast can reach
	 * the frontend before a new peer has published a timeline and be dropped. */
	uint32_t stateGeneration;
	uint32_t peerModeAcks;
	uint32_t peerLineAcks;
	uint64_t nextStateAnnounce;
	uint32_t peerCartridges;
	uint32_t peerCartridgesSeen;
	uint32_t peerMultibootReady;
	bool multibootReady;

	/* A transfer the master has announced but whose start tick this machine has
	 * not reached yet. Its word is latched when it gets there, not when the
	 * message arrives. */
	bool pendingStart;
	uint64_t pendingTick;

	bool transferActive;
	uint64_t finishTick;
	/* After a child's multiplayer completion, allow its serial IRQ handler one
	 * scheduler grain to publish the next SIOMLT_SEND word. */
	uint64_t wordReadyTick;
	uint16_t multiData[MAX_GBAS];

	/* Normal mode's words, indexed the same way. Kept apart from multiData
	 * because they are 32 bits wide and because a mode change must never have
	 * one read as the other. */
	uint32_t normalData[MAX_GBAS];

	uint32_t received;

	/* The frame. Its edge is the tick the previous frame-end publish gave, and
	 * is unknown after an attach or a reset until the next frame-start
	 * advance takes it from the clock. */
	struct mTimingEvent frameEndEvent;
	enum GBASIONetlinkFrame frame;
	uint64_t frameEdge;
	bool frameEdgeKnown;
	uint64_t frameEnd;

	/* The link cable port's latest grant, and the local tick the latest
	 * advance reported for both ports, which may only go back across a reset. */
	uint64_t grant;
	uint64_t reportedLocal;
	bool reportedLocalKnown;
	/* The latest tick the link event may fall due at: the lower grant, or one
	 * cycle on when the machine already stands past it. */
	uint64_t eventLimit;

	/* The advance being made, the link cable's entry first. A state saved
	 * while it waits holds it, with the tick and lateness of the link event
	 * that made it, whose work goes on after it; a load of that state sets
	 * resume until the next retro_run makes the advance again. */
	struct GBASIONetlinkAdvance advance[2];
	unsigned advanceCount;
	bool advancing;
	bool resume;
	uint64_t eventNow;
	uint32_t eventLate;

	struct GBASIONetlinkHeldSend held[GBA_NETLINK_MAX_HELD];
	unsigned heldCount;

	/* The pending queue, in landing order and then by sender, and the event
	 * that applies each message at its landing tick. */
	struct mTimingEvent queueEvent;
	struct GBASIONetlinkQueued queue[GBA_NETLINK_MAX_QUEUED];
	unsigned queueCount;
};

void GBASIONetlinkCreate(struct GBASIONetlink*, const struct retro_link_interface* link, unsigned port);
void GBASIONetlinkDestroy(struct GBASIONetlink*);

/* The driver's id on its block in a save state. */
#define GBA_NETLINK_DRIVER_ID 0x4B4E4C4E
/* Whether a block saved by this driver, after its id, is one it can load. */
bool GBASIONetlinkStateValid(const void* state, size_t size);
/* A state with no block for this driver was loaded while a port is
 * attached: the link keeps its ticks and forgets the frame edge, any
 * transfer and what its peers sent. */
void GBASIONetlinkForget(struct GBASIONetlink*);

/* While a port is attached, retro_run calls GBASIONetlinkFrameStart, or
 * GBASIONetlinkFrameResume after a load of a state saved inside an advance,
 * runs the core until GBASIONetlinkFrameDone, then calls
 * GBASIONetlinkFrameEnd. */
bool GBASIONetlinkAttached(const struct GBASIONetlink*);
/* The frame-start advance, then the held sends, the membership and the
 * messages it made receivable; books the frame-end event a span after the
 * edge. */
void GBASIONetlinkFrameStart(struct GBASIONetlink*);
/* The state loaded last was saved inside an advance. */
bool GBASIONetlinkInAdvance(const struct GBASIONetlink*);
/* In place of the frame-start advance: makes the saved advance again, takes
 * the messages it made receivable and finishes the link event's work, then
 * books the frame-end event at the saved frame's end. */
void GBASIONetlinkFrameResume(struct GBASIONetlink*);
/* The frame-end event has fired. */
bool GBASIONetlinkFrameDone(const struct GBASIONetlink*);
/* The frame-end publish and the messages it made receivable; the frame-end
 * tick becomes the next edge. */
void GBASIONetlinkFrameEnd(struct GBASIONetlink*);

CXX_GUARD_END

#endif
