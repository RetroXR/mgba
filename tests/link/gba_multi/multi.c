/* A two-GBA multiplayer exchange for the link harness: each console sends a
 * word that counts its frames, the parent clocks one transfer a frame, and
 * each shows what it received as its backdrop colour and keeps the last
 * words in EWRAM, at 0x02000000 SIOMULTI0-3 and at 0x02000008 the count of
 * transfers it saw complete. No BIOS call, no interrupt. */
typedef unsigned short u16;
typedef unsigned int u32;

#define REG16(a) (*(volatile u16*) (a))
#define REG32(a) (*(volatile u32*) (a))
#define DISPCNT REG16(0x04000000)
#define VCOUNT REG16(0x04000006)
#define SIOMULTI(n) REG16(0x04000120 + 2 * (n))
#define SIOCNT REG16(0x04000128)
#define SIOMLT_SEND REG16(0x0400012A)
#define RCNT REG16(0x04000134)
#define KEYINPUT REG16(0x04000130)
#define BACKDROP REG16(0x05000000)
#define LOG ((volatile u16*) 0x02000000)
#define DONE REG32(0x02000008)

static void waitVBlank(void) {
	while (VCOUNT >= 160);
	while (VCOUNT < 160);
}

int main(void) {
	u32 frame = 0;
	u32 done = 0;
	DISPCNT = 0x0080; /* forced blank off below once set up */
	RCNT = 0;
	SIOCNT = 0x2003; /* multiplayer, 115200 bit/s */
	DISPCNT = 0;
	for (;;) {
		u16 keys = ~KEYINPUT & 0x3FF;
		waitVBlank();
		SIOMLT_SEND = (u16) ((frame & 0x0FFF) | (keys & 1) << 15);
		/* SD high and this unit the parent (SI low): clock a transfer. */
		if ((SIOCNT & 0x000C) == 0x0008 && !(SIOCNT & 0x0080)) {
			SIOCNT |= 0x0080;
		}
		/* A transfer takes well under a line; wait up to a few lines. */
		{
			u16 start = VCOUNT;
			while ((SIOCNT & 0x0080) && (u16) (VCOUNT - start) < 8);
		}
		if (!(SIOCNT & 0x0080)) {
			LOG[0] = SIOMULTI(0);
			LOG[1] = SIOMULTI(1);
			LOG[2] = SIOMULTI(2);
			LOG[3] = SIOMULTI(3);
			if (SIOMULTI(1) != 0xFFFF) {
				++done;
			}
			DONE = done;
		}
		BACKDROP = (u16) ((LOG[0] ^ (LOG[1] << 5)) & 0x7FFF);
		++frame;
	}
}
