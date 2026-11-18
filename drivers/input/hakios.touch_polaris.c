/*
 * The touch screen of the Xiaomi MIX 2S (polaris): the FocalTech controller of the EBBG panel
 * on the SoC's I2C bus 14 (i2c@a98000, gpio33 = data, gpio34 = clock), its report line on
 * gpio31, its reset on gpio32, its I/O supply switched by gpio23. Only with boot-arg
 * touch_i2c=1: every pin and address below is this phone's, and is the device tree's
 * (soc/i2c@a98000/fts@49, soc/pinctrl@03400000/{qupv3_se14_i2c_pins,ts_mux}).
 *
 * There is no I2C framework in this kernel, so the bus is driven by hand, the way the
 * speaker amplifiers' driver does it (drivers/audio/hakios.speaker.c): a pin is either
 * pulled low or let go, and the pull-ups raise it, at 100 kHz.
 *
 *   power   gpio23 high (disp_vddio_vreg, the panel's I/O rail, 4 ms to come up); the analog
 *           rail is pm8998's L28, which the firmware leaves on (regulator-boot-on)
 *   reset   gpio32 low 20 ms, then high, then 200 ms for the chip's own firmware
 *   report  register 0x02 is how many fingers are in the report, and the fingers follow at
 *           0x03: six bytes each, XH XL YH YL (id << 4 | event) weight, the usual FocalTech
 *           layout (drivers/input/touchscreen/ft5x46 of the phone's own kernel)
 *   pool    the report line is looked at every touch_poll_us (4000 by default); a report is
 *           read when the line is low or a finger is down, and every 16 ms otherwise
 *
 * What the boot arguments do:
 *   touch_i2c=1        start (anything else: the chip is left alone)
 *   touch_poll_us=N    look at the report line every N microseconds (4000)
 *   touch_swap=1       x and y exchanged (a panel mounted the other way round)
 *   touch_flip=N       1 mirrors left-right, 2 mirrors top-bottom
 *   touch_width=N      the panel's width in the chip's own units (1080)
 *   touch_height=N     ... and its height (2160)
 *   touch_verbose=1    say what the driver finds (the console is shared with the rest of the
 *                      kernel, so by default the driver says nothing at all)
 */
#include <kern/clock.h>
#include <kern/debug.h>
#include <kern/locks.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <pexpert/pexpert.h>
#include <sys/hakios.input.h>
#include <sys/systm.h>

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern vm_offset_t ml_io_map_unmappable(vm_offset_t phys_addr, vm_size_t size, unsigned int flags);
extern vm_offset_t ml_io_map_wcomb(vm_offset_t phys_addr, vm_size_t size);
extern uint64_t kvtophys(vm_offset_t va);
extern vm_offset_t phystokv(uint64_t pa);
extern uint64_t gDramBase, gDramSize;
extern kern_return_t thread_terminate(thread_t thread);

/* ---- pins (TLMM) ------------------------------------------------------------------------------- */

#define PIN_SLOTS               128
/*
 * Where the five pins this driver needs actually are.
 *
 * The device tree names one node -- pinctrl@03400000, twelve megabytes -- and that node covers
 * three register tiles. A pin's config word sits at  tile + 0x1000 * pin, with the offset counted
 * from the tile's own base, so the address is the sum of both. The pinning is per pin, not per
 * range: Linux's table for this SoC (drivers/pinctrl/qcom/pinctrl-sdm845.c) reads
 *
 *   PINGROUP(23, SOUTH, ...)   .ctl_reg = SOUTH + 0x1000 * 23 = 0x03D17000
 *   PINGROUP(31, NORTH, ...)   .ctl_reg = NORTH + 0x1000 * 31 = 0x0391F000
 *
 * with NORTH 0x00500000, SOUTH 0x00900000, EAST 0x00100000 -- all three added to the node's base.
 * Pins 32, 33 and 34 follow 31 in the north tile, 0x1000 apart.
 *
 * Two wrong readings of that map cost this driver three runs. 0x1000 * pin from the node's base
 * lands in a hole for every one of these five: the hole reads zero and swallows writes, so the
 * pins looked unconfigured while the chip was in fact muxed to its I2C engine. Dropping the pin
 * term and using the tile base alone (0x03900000, 0x03D00000) lands below the tile's first
 * register: those addresses decode nothing, and a load from there does not come back at all --
 * the two runs that asked ended in a reset with an empty log.
 */
#define PIN_SOUTH_23            0x03D17000UL
#define PIN_NORTH_31            0x0391F000UL
#define PIN_NORTH_32            0x03920000UL
#define PIN_NORTH_33            0x03921000UL
#define PIN_NORTH_34            0x03922000UL
/*
 * Two pins outside the touch's five, taken from the same table of PINGROUP(id, tile, ...) that gave
 * the other five: 35 is in the south tile (SOUTH + 0x1000 * 35), 99 in the north (NORTH + 0x1000 * 99).
 * A pin whose tile is guessed is a load that does not come back, so both are read from
 * drivers/pinctrl/qcom/pinctrl-sdm845.c and not assumed.
 */
#define PIN_SOUTH_35            0x03D23000UL
#define PIN_NORTH_99            0x03963000UL
#define PIN_EAST_125            0x0357D000UL     /* PINGROUP(125, EAST): EAST 0x00100000 + 0x1000 * 125 */
#define GPIO_CFG(n)             pin_at(n)                       /* [1:0] pull, [5:2] function, [8:6] drive, [9] output */
#define GPIO_IO(n)              pin_at(n) ? pin_at(n) + 4 : 0   /* bit 0 in, bit 1 out */

#define PULL_NONE               0
#define PULL_UP                 3
#define I2C_MA                  8      /* push-pull drive for the two bus lines: 2 mA is thin for a wire with a chip on it */
#define PIN_SDA                 33      /* qupv3_se14_i2c: one of the two wires */
#define PIN_SCL                 34      /* ... and the other one */
#define PIN_INT                 31      /* low = a report waits */
#define PIN_RESET               32      /* low = in reset */
#define PIN_VDD                 23      /* high = the panel's I/O rail on */
#define PIN_VCI                 35      /* high = the panel's 3.3 V switch: the touch's analog side may hang off it */
#define PIN_OTHER_RESET         99      /* the reset of the touch the other polaris panel carries */
#define PIN_IRQ_OTHER           125     /* ... and its report line */

/*
 * Which of the two wires is which.
 *
 * A device tree names the pair, never the direction: qup14 has two pads and the engine decides
 * inside itself which one it drives the clock on. Five runs have now pulled one pad low and
 * released it, found both idle high with the board's pull-ups, and heard nothing from any address
 * in the range -- which is exactly what a bus looks like when the two wires are the wrong way
 * round: the chip sees a clock edge on its data pin and never a start condition. So the pair is
 * not assumed: every probe below is made twice, once in each arrangement, and the driver keeps
 * the one that answers.
 */
static bool bus_swapped;
#define SDA_PIN                 (bus_swapped ? PIN_SCL : PIN_SDA)
#define SCL_PIN                 (bus_swapped ? PIN_SDA : PIN_SCL)

#define FTS_ADDRESS             0x49    /* the device tree's fts@49 */
#define ATMEL_ADDRESS           0x4a    /* ... and the atmel_mxt_ts_640u@4a beside it */
#define RMI_ADDRESS             0x20    /* the Synaptics controller the mainline tree for this phone names */

static vm_offset_t pin_va[PIN_SLOTS];
static uint32_t pin_map_failures, pin_map_goods;

/* The five pins, each with the address its tile puts it at. Nothing else is ever mapped: an
 * address that decodes nothing is not a quiet read on this chip, it is a lost run. */
static const struct {
	unsigned pin;
	uint64_t phys;
	const char *tile;
} pin_where[] = {
	{ 23, PIN_SOUTH_23, "south" },  /* the panel I/O rail switch */
	{ 31, PIN_NORTH_31, "north" },  /* interrupt */
	{ 32, PIN_NORTH_32, "north" },  /* reset */
	{ 33, PIN_NORTH_33, "north" },  /* sda */
	{ 34, PIN_NORTH_34, "north" },  /* scl */
	{ 35, PIN_SOUTH_35, "south" },  /* the panel's 3.3 V switch */
	{ 99, PIN_NORTH_99, "north" },  /* the other panel's reset */
	{ 125, PIN_EAST_125, "east" },  /* ... and its report line */
};

static const char *
pin_tile_name(unsigned n)
{
	for (unsigned i = 0; i < sizeof(pin_where) / sizeof(pin_where[0]); i++) {
		if (pin_where[i].pin == n) {
			return pin_where[i].tile;
		}
	}
	return "none";
}

static inline uint32_t rd(vm_offset_t address);   /* the definition is below; the tile probe reads first */

/* One 4 KB window per pin, mapped on first use; a pin outside the table is not this driver's. */
static vm_offset_t
pin_at(unsigned n)
{
	vm_offset_t va;

	if (n >= PIN_SLOTS) {
		return 0;
	}
	if (pin_va[n] != 0) {
		return pin_va[n];
	}
	for (unsigned i = 0; i < sizeof(pin_where) / sizeof(pin_where[0]); i++) {
		if (pin_where[i].pin != n) {
			continue;
		}
		va = ml_io_map((vm_offset_t)pin_where[i].phys, 0x1000);
		if (va == 0) {
			pin_map_failures++;
			return 0;
		}
		pin_map_goods++;
		pin_va[n] = va;
		return va;
	}
	return 0;
}
static uint32_t was_cfg[5];             /* the pin controller's own words, read before anything is written */
static bool verbose;                    /* touch_verbose=1: say what the driver finds. Silent by default */
/*
 * Said at most this many times, and then never again. The panel belongs to the kernel until
 * SpringBoard takes it at about nineteen seconds; a driver still writing to it after that is a
 * driver that panics the machine it was meant to help. A dozen lines fit in the first second
 * and the rest of the run is silent either way.
 */
static uint32_t verbose_budget = 40;
#define SAY(...) do { if (verbose && verbose_budget > 0) { verbose_budget--; printf(__VA_ARGS__); } } while (0)

/*
 * A failed map reads as zero rather than through address zero: the low megabytes are the kernel's
 * own text, and reading them as registers is how this driver spent a whole evening being wrong.
 */
static inline uint32_t
rd(vm_offset_t address)
{
	return address ? *(volatile uint32_t *)address : 0;
}

static inline void
wr(vm_offset_t address, uint32_t value)
{
	if (address) {
		*(volatile uint32_t *)address = value;
		/*
		 * The write must be complete before the next instruction reads the same word or drives
		 * the next edge of the bus. Device-nGnRnE memory orders this by itself; the barrier costs
		 * nothing at a hundred kilohertz and does not depend on the attribute being the one asked for.
		 */
		__asm__ volatile ("dsb sy" ::: "memory");
	}
}

/*
 * The time base: no clock at all, just the CPU.
 *
 * Three runs have now been dated by three different clocks, and none of them agrees with the wire.
 * mach_absolute_time() and nanoseconds_to_absolutetime() served a three-hundred-millisecond wait in
 * twenty-eight. The architectural counter was meant to settle it -- cntfrq_el0 reads 19200000, and
 * cntpct_el0 answered "not counting" after sixty-five milliseconds of asking. Then power_on reported
 * thirty-one milliseconds counted between two lines the kernel's own timestamps put two hundred
 * microseconds apart. A kernel whose clock cannot tell two hundred microseconds from thirty-one
 * milliseconds is not a clock to build a bus on.
 *
 * So the bus is not built on one. Both waits below are loops of `yield`: the CPU executes them, so
 * they take time on any machine that runs them at all, and the only thing that changes when the CPU
 * is clocked differently is that the bus gets slower. That is the direction that costs nothing --
 * I2C has a maximum clock, not a minimum, and a part that answers at a hundred kilohertz answers at
 * ten. A part that does not answer is not being asked too slowly.
 *
 * The two constants are deliberately generous and deliberately different: the bus half-period wants
 * to be tens of microseconds and never less, while the supply waits want seconds where the code asks
 * for milliseconds, because a rail that came up early is a chip that has not booted yet.
 */
#define LOOPS_PER_US_BUS        4000u           /* one half clock period: >= 4 us at any clock this phone runs */
#define LOOPS_PER_MS_WAIT       1000000u        /* one millisecond of waiting: one to three in practice */

static void
cpu_spin(uint64_t loops)
{
	while (loops-- != 0) {
		__asm__ volatile ("yield" ::: "memory");
	}
}

static unsigned bus_slow;               /* > 1 while a read is being asked again at a slower clock */

static void
spin_us(uint32_t us)
{
	cpu_spin((uint64_t)us * LOOPS_PER_US_BUS * (bus_slow ? bus_slow : 1));
}

static void
wait_ms(uint32_t ms)
{
	cpu_spin((uint64_t)ms * LOOPS_PER_MS_WAIT);
}

/* ---- the analog rail (RPMh) ----------------------------------------------------------------------- */

/*
 * L28, the controller's analog rail, is not on when this driver starts.
 *
 * The device tree says "regulator-boot-on", and that is a statement about what the firmware was
 * configured to do, not about what it did: with the I/O rail up and the reset released, this chip
 * answers nothing at any address and its report line never goes low -- which is a part with no
 * supply, and the bus cannot tell that apart from a part that is merely quiet. The Mi 8 port of
 * this same SoC, same controller and same five pins, turns the rail on itself before it says a
 * word to the chip, through the always-on processor's command slots: a request is written into a
 * slot of the RSC's command set and the AOP carries it to the PMIC. The resource's address is
 * looked up by name in the command database the firmware leaves in memory, so no PMIC register
 * number is guessed here.
 */
#define RSC_PHYS                0x179e0000UL
#define RSC_SIZE                0x10000UL
#define CMD_DB_PHYS             0x85fe0000UL
#define CMD_DB_SIZE             0x20000UL
#define TCS_OFFSET              0xd00           /* command slot set 0, the "active" one */
#define TCS_IRQ_ENABLE          0x00
#define TCS_IRQ_STATUS          0x04
#define TCS_IRQ_CLEAR           0x08
#define TCS_WAIT_FOR_COMPLETION 0x10
#define TCS_CONTROL             0x14
#define TCS_CONTROL_ENABLE      (1u << 16)
#define TCS_CONTROL_TRIGGER     (1u << 24)
#define TCS_STATUS              0x18
#define TCS_CMD_ENABLE          0x1c
#define TCS_CMD_MSGID(n)        (0x30 + 20 * (n))
#define TCS_CMD_ADDR(n)         (0x34 + 20 * (n))
#define TCS_CMD_DATA(n)         (0x38 + 20 * (n))
#define MSGID_WRITE_4_BYTES     0x10008
#define MSGID_RESPONSE          0x100
#define VRM_VOLTAGE             0               /* a regulator's registers, from its address */
#define VRM_ENABLE              4
#define VRM_MODE                8
#define VRM_MODE_LDO_HPM        7

static vm_offset_t rsc, cmd_db_map;

struct cmd_db_slave {
	uint16_t id, header_offset, data_offset, count, version, reserved[3];
};

struct cmd_db_header {
	uint32_t version;
	uint8_t magic[4];
	struct cmd_db_slave slave[8];
	uint32_t checksum, reserved;
	uint8_t data[];
};

struct cmd_db_entry {
	char id[8];
	uint32_t priority[2];
	uint32_t address;
	uint16_t length, offset;
};

static inline uint32_t
tcs_rd(uint32_t reg)
{
	return rsc ? *(volatile uint32_t *)(rsc + TCS_OFFSET + reg) : 0;
}

static inline void
tcs_wr(uint32_t reg, uint32_t value)
{
	if (rsc) {
		*(volatile uint32_t *)(rsc + TCS_OFFSET + reg) = value;
		__asm__ volatile ("dsb sy" ::: "memory");
	}
}

/* The RPMh address of a resource by its name in the command database; 0 = none. */
static uint32_t
rpmh_address(const char *name)
{
	const struct cmd_db_header *db = (const struct cmd_db_header *)cmd_db_map;
	char id[8] = { 0 };
	unsigned i;

	if (db == NULL) {
		return 0;
	}
	if (db->magic[0] != 0xdb || db->magic[1] != 0x30 || db->magic[2] != 0x03 || db->magic[3] != 0x0c) {
		printf("touchdbg: rpmh: no command database at %lx (magic %02x %02x %02x %02x)\n",
		    (unsigned long)CMD_DB_PHYS, db->magic[0], db->magic[1], db->magic[2], db->magic[3]);
		return 0;
	}
	for (i = 0; name[i] && i < sizeof(id) - 1; i++) {
		id[i] = name[i];
	}
	for (unsigned s = 0; s < 8; s++) {
		const struct cmd_db_slave *slave = &db->slave[s];
		const struct cmd_db_entry *entry = (const struct cmd_db_entry *)(db->data + slave->header_offset);

		if (slave->id == 0 || slave->header_offset >= CMD_DB_SIZE - 0x1000 || slave->count > 512) {
			continue;
		}
		for (unsigned e = 0; e < slave->count; e++) {
			if (memcmp(entry[e].id, id, sizeof(id)) == 0) {
				return entry[e].address;
			}
		}
	}
	return 0;
}

static bool
rpmh_wait(uint32_t reg, uint32_t mask, uint32_t value)
{
	for (int i = 0; i < 2000; i++) {
		if ((tcs_rd(reg) & mask) == value) {
			return true;
		}
		spin_us(100);
	}
	printf("touchdbg: rpmh: timeout (register %x = %x)\n", reg, tcs_rd(reg));
	return false;
}

/* One request of `count` commands through the first command slot set. */
static bool
rpmh_write(const uint32_t *address, const uint32_t *data, unsigned count)
{
	uint32_t irq_enable;
	bool done;

	if (rsc == 0) {
		return false;
	}
	irq_enable = tcs_rd(TCS_IRQ_ENABLE);
	for (int i = 0; tcs_rd(TCS_STATUS) == 0; i++) {
		if (i > 2000) {
			printf("touchdbg: rpmh: the command slots stay busy\n");
			return false;
		}
		spin_us(100);
	}
	tcs_wr(TCS_CONTROL, tcs_rd(TCS_CONTROL) & ~TCS_CONTROL_TRIGGER);
	tcs_wr(TCS_CONTROL, tcs_rd(TCS_CONTROL) & ~TCS_CONTROL_ENABLE);
	tcs_wr(TCS_IRQ_CLEAR, 1);
	for (unsigned i = 0; i < count; i++) {
		tcs_wr(TCS_CMD_MSGID(i), MSGID_WRITE_4_BYTES | MSGID_RESPONSE);
		tcs_wr(TCS_CMD_ADDR(i), address[i]);
		tcs_wr(TCS_CMD_DATA(i), data[i]);
	}
	tcs_wr(TCS_WAIT_FOR_COMPLETION, (1u << count) - 1);
	tcs_wr(TCS_CMD_ENABLE, (1u << count) - 1);
	tcs_wr(TCS_IRQ_ENABLE, irq_enable | 1);
	tcs_wr(TCS_CONTROL, TCS_CONTROL_ENABLE);
	tcs_wr(TCS_CONTROL, TCS_CONTROL_ENABLE | TCS_CONTROL_TRIGGER);
	done = rpmh_wait(TCS_IRQ_STATUS, 1, 1);
	printf("touchdbg: rpmh: %u command(s) %s: %x <- %u, response %x\n", count,
	    done ? "complete" : "did not complete", tcs_rd(TCS_CMD_ADDR(0)), tcs_rd(TCS_CMD_DATA(0)),
	    tcs_rd(TCS_CMD_ADDR(0) + 12));
	tcs_wr(TCS_CONTROL, tcs_rd(TCS_CONTROL) & ~TCS_CONTROL_TRIGGER);
	tcs_wr(TCS_CONTROL, tcs_rd(TCS_CONTROL) & ~TCS_CONTROL_ENABLE);
	tcs_wr(TCS_CMD_ENABLE, 0);
	tcs_wr(TCS_WAIT_FOR_COMPLETION, 0);
	tcs_wr(TCS_IRQ_CLEAR, 1);
	tcs_wr(TCS_IRQ_ENABLE, irq_enable);
	return done;
}

/*
 * The 3.3 V rail the controller's analog side runs from. Three commands, in one request: the
 * voltage, the enable, the mode. A regulator is one resource with three words, and the AOP takes
 * them together -- a voltage written without the enable is a rail that is still off.
 */
static bool
l28_set(bool on)
{
	uint32_t address[3], data[3] = { 3300, on ? 1u : 0u, VRM_MODE_LDO_HPM };
	uint32_t base;

	if (rsc == 0) {
		rsc = ml_io_map(RSC_PHYS, RSC_SIZE);
	}
	if (rsc == 0) {
		printf("touchdbg: rpmh: cannot map the command slots at %lx\n", (unsigned long)RSC_PHYS);
		return false;
	}
	if (cmd_db_map == 0) {
		cmd_db_map = ml_io_map(CMD_DB_PHYS, CMD_DB_SIZE);
		if (cmd_db_map == 0) {
			cmd_db_map = ml_io_map_wcomb(CMD_DB_PHYS, CMD_DB_SIZE);
		}
	}
	base = rpmh_address("ldoa28");
	if (base == 0) {
		printf("touchdbg: rpmh: no \"ldoa28\" in the command database\n");
		return false;
	}
	if (on) {
		printf("touchdbg: rpmh: ldoa28 at %x; slot status %x control %x, irq enable %x status %x\n", base,
		    tcs_rd(TCS_STATUS), tcs_rd(TCS_CONTROL), tcs_rd(TCS_IRQ_ENABLE), tcs_rd(TCS_IRQ_STATUS));
	}
	address[0] = base + VRM_VOLTAGE;
	address[1] = base + VRM_ENABLE;
	address[2] = base + VRM_MODE;
	if (!rpmh_write(address, data, 3)) {
		printf("touchdbg: rpmh: the request to turn L28 %s did not complete\n", on ? "on" : "off");
		return false;
	}
	printf("touchdbg: rpmh: L28 %s, 3300 mV\n", on ? "on" : "off");
	return true;
}

static void
gpio_configure(unsigned pin, unsigned function, unsigned pull, unsigned ma, bool output)
{
	wr(GPIO_CFG(pin), pull | function << 2 | (ma / 2 - 1) << 6 | (output ? 1u << 9 : 0));
}

static void
gpio_set(unsigned pin, bool high)
{
	wr(GPIO_IO(pin), high ? 2 : 0);
}

static bool
gpio_get(unsigned pin)
{
	return rd(GPIO_IO(pin)) & 1;
}

static void
gpio_output(unsigned pin, bool high, unsigned pull, unsigned ma)
{
	gpio_set(pin, high);            /* the level first, so that the pin never drives the wrong one */
	gpio_configure(pin, 0, pull, ma, true);
}

static void
gpio_input(unsigned pin, unsigned pull)
{
	gpio_configure(pin, 0, pull, 2, false);
}

/*
 * Whether a store to this window reaches the pad at all.
 *
 * The five config words read back as values the firmware left, which says the window answers a
 * load. It says nothing about stores: a window can serve reads and drop writes, and then every
 * line this driver pulls low is pulled low nowhere, no start condition ever appears on the wire,
 * and "the chip is silent" is the honest report of a bus that was never driven. So one pin is
 * driven low and read back, then put back exactly as it was found -- the same word, the same
 * level -- before the bus is touched.
 */
static void
pad_test(unsigned pin)
{
	vm_offset_t cfg = GPIO_CFG(pin);
	vm_offset_t io = GPIO_IO(pin);
	uint32_t was_config, was_io;

	if (cfg == 0) {
		printf("touchdbg: pad %u: not mapped\n", pin);
		return;
	}
	was_config = rd(cfg);
	was_io = rd(io);
	wr(io, 0);              /* the level first, so the pin never drives high */
	wr(cfg, 0x2c3);         /* function 0 (gpio), pull-up, 8 mA, output */
	__asm__ volatile ("dsb sy" ::: "memory");
	printf("touchdbg: pad %u: cfg %08x -> %08x (wrote 000002c3), io %08x -> %08x\n",
	    pin, was_config, rd(cfg), was_io, rd(io));
	wr(cfg, was_config);
	wr(io, was_io);
	__asm__ volatile ("dsb sy" ::: "memory");
}

/* ---- I2C by hand --------------------------------------------------------------------------------- */

/*
 * Open drain, the way the bus is built: a line is pulled low by driving it, and let go -- not
 * driven high -- to release it, with the board's pull-ups doing the rest. Driving a line high
 * while the chip is holding it low is two outputs fighting, and this chip does hold the clock:
 * the FTS parts stretch SCL for tens of milliseconds when they are not ready.
 */
static void
sda_low(void)
{
	gpio_output(SDA_PIN, false, PULL_NONE, I2C_MA);
}

static void
sda_release(void)
{
	gpio_input(SDA_PIN, PULL_UP);   /* the board's pull-ups do the work; ours only makes sure */
}

static void
scl_low(void)
{
	gpio_output(SCL_PIN, false, PULL_NONE, I2C_MA);
}

static uint32_t stretch_waits, stretch_timeouts;

/*
 * Letting go of the clock is not the same as the clock being high. The line rises in microseconds
 * unless the chip is stretching it, so it is spun on for 200 us and then waited on in 10 us steps
 * for a tenth of a second -- the slowest stretch this part has been seen to make is tens of
 * milliseconds. A release that never rises is a bus with no pull-up or a chip holding it forever;
 * either way the transfer is over, and saying so once is worth more than a hang.
 */
static bool
scl_release(void)
{
	gpio_input(SCL_PIN, PULL_UP);
	for (int i = 0; i < 200 && !gpio_get(SCL_PIN); i++) {
		spin_us(1);
	}
	for (int i = 0; i < 10000; i++) {
		if (gpio_get(SCL_PIN)) {
			if (i > 20) {
				stretch_waits++;
			}
			return true;
		}
		spin_us(10);
	}
	stretch_timeouts++;
	return false;
}

static void
bus_init(void)
{
	sda_release();
	scl_release();
	spin_us(50);
}

/*
 * A slave interrupted mid-byte holds the data line down, and no start can be made while it does.
 * Nine clocks let it finish the byte it believes it is in; the stop after them puts the bus back
 * to idle.
 */
static void
bus_recover(void)
{
	for (int i = 0; i < 9 && !gpio_get(SDA_PIN); i++) {
		scl_low();
		spin_us(5);
		scl_release();
		spin_us(5);
	}
	/* the stop: data rises while the clock is high */
	scl_low();
	spin_us(5);
	sda_low();
	spin_us(5);
	scl_release();
	spin_us(5);
	sda_release();
	spin_us(5);
}

static bool
i2c_start(void)
{
	sda_release();
	if (!scl_release()) {
		return false;
	}
	spin_us(5);
	if (!gpio_get(SDA_PIN)) {
		return false;           /* somebody holds the data line low: no start */
	}
	sda_low();
	spin_us(5);
	scl_low();
	spin_us(5);
	return true;
}

static void
i2c_stop(void)
{
	sda_low();
	spin_us(5);
	scl_release();
	spin_us(5);
	sda_release();
	spin_us(5);
}

static bool
i2c_write(uint8_t byte)
{
	bool acked;

	for (unsigned bit = 0; bit < 8; bit++) {
		if (byte & 0x80) {
			sda_release();
		} else {
			sda_low();
		}
		byte = (uint8_t)(byte << 1);
		spin_us(5);
		if (!scl_release()) {
			return false;
		}
		spin_us(5);
		scl_low();
	}
	sda_release();
	spin_us(5);
	if (!scl_release()) {
		return false;
	}
	acked = !gpio_get(SDA_PIN);
	spin_us(5);
	scl_low();
	return acked;
}

static uint8_t
i2c_read(bool more)
{
	uint8_t byte = 0;

	sda_release();
	for (unsigned bit = 0; bit < 8; bit++) {
		if (!scl_release()) {
			break;
		}
		spin_us(5);
		byte = (uint8_t)(byte << 1 | (gpio_get(SDA_PIN) ? 1 : 0));
		scl_low();
		spin_us(5);
	}
	if (more) {
		sda_low();              /* acknowledge all but the last byte */
	} else {
		sda_release();
	}
	spin_us(5);
	scl_release();
	spin_us(5);
	scl_low();
	spin_us(5);
	sda_release();
	return byte;
}

static bool
i2c_read_registers(uint8_t address, uint8_t reg, uint8_t *buffer, unsigned length)
{
	if (!i2c_start()) {
		return false;
	}
	if (!i2c_write((uint8_t)(address << 1)) || !i2c_write(reg)) {
		i2c_stop();
		return false;
	}
	if (!i2c_start()) {
		i2c_stop();
		return false;
	}
	if (!i2c_write((uint8_t)(address << 1 | 1))) {
		i2c_stop();
		return false;
	}
	for (unsigned i = 0; i < length; i++) {
		buffer[i] = i2c_read(i + 1 < length);
	}
	i2c_stop();
	return true;
}

static bool
i2c_write_register(uint8_t address, uint8_t reg, uint8_t value)
{
	if (!i2c_start()) {
		return false;
	}
	bool ok = i2c_write((uint8_t)(address << 1)) && i2c_write(reg) && i2c_write(value);
	i2c_stop();
	return ok;
}

/*
 * One word out of each block the touch driver would need, in one line: which of them answer at all.
 * The interrupt controller and the memory the kernel already wrote to are the controls; the serial
 * engine is where the touch controller sits; the flash controller, the clock controller and the
 * power manager's bus are blocks the kernel has never touched. A block that reads zero after all of
 * that is a block this side of the phone cannot reach.
 */
static uint32_t
word_at(uint64_t pa)
{
	vm_offset_t m = ml_io_map((vm_offset_t)pa, 0x1000);

	return m ? rd(m) : 0xdead0000;
}

static void
region_map(void)
{
	SAY("touchdbg: region qup %x/%x ufs %x/%x gcc %x spmi %x\n",
	    word_at(0x000a98068ULL), word_at(0x000a98040ULL), word_at(0x01d84000ULL),
	    word_at(0x01d84008ULL), word_at(0x00100000ULL), word_at(0x0c440000ULL));
}

/*
 * The same physical page reached two ways: through the mapping a driver uses for a device, and
 * through the kernel's own. A pattern written through the device mapping and read back out of
 * memory says whether that mapping can be written at all -- which is the difference between a pin
 * controller that does not answer and a page table that quietly refuses every store.
 */
static void
memory_probe(void)
{
	static volatile uint32_t cell[1024] __attribute__((aligned(4096)));
	uint64_t pa = (uint64_t)kvtophys((vm_offset_t)&cell[0]);
	vm_offset_t m = ml_io_map((vm_offset_t)pa, 0x1000);
	uint32_t through_io = 0;
	uint32_t through_cpu;

	cell[0] = 0x11223344;
	__asm__ volatile ("dc civac, %0" :: "r" ((vm_offset_t)&cell[0]) : "memory");
	__asm__ volatile ("dsb sy" ::: "memory");
	if (m) {
		wr(m, 0xdeadbeef);
		__asm__ volatile ("dsb sy" ::: "memory");
		through_io = rd(m);
		__asm__ volatile ("dc ivac, %0" :: "r" ((vm_offset_t)&cell[0]) : "memory");
		__asm__ volatile ("dsb sy" ::: "memory");
	}
	through_cpu = cell[0];
	SAY("touchdbg: ram %llx as io %x: wrote deadbeef, io reads %x, cpu reads %x\n",
	    pa, (unsigned)m, through_io, through_cpu);
}

/*
 * Which mode the kernel is actually running in, what its translation registers hold, whether a
 * store through a device mapping lands anywhere at all, and whether the two device blocks that
 * matter take a write. Each line is one answer, because the screen is photographed rather than
 * read.
 */
static void
probe_blocks(void)
{
	vm_offset_t g = ml_io_map(0x17a00000UL, 0x1000);
	vm_offset_t t = pin_at(PIN_RESET);
	uint64_t el = 0, sctlr = 0, hcr = 0, ttbr0 = 0, ttbr1 = 0, tcr = 0;
	uint32_t priority = 0, gic_kept = 0;

	__asm__ volatile ("mrs %0, CurrentEL" : "=r" (el));
	__asm__ volatile ("mrs %0, sctlr_el1" : "=r" (sctlr));
	__asm__ volatile ("mrs %0, ttbr0_el1" : "=r" (ttbr0));
	__asm__ volatile ("mrs %0, ttbr1_el1" : "=r" (ttbr1));
	__asm__ volatile ("mrs %0, tcr_el1" : "=r" (tcr));
	if (((el >> 2) & 3) == 2) {
		__asm__ volatile ("mrs %0, hcr_el2" : "=r" (hcr));
	}
	SAY("touchdbg: el %d sctlr %llx hcr %llx\n", (int)((el >> 2) & 3), sctlr, hcr);
	SAY("touchdbg: ttbr0 %llx ttbr1 %llx tcr %llx\n", ttbr0, ttbr1, tcr);

	region_map();
	memory_probe();

	if (g) {
		volatile uint8_t *p = (volatile uint8_t *)(g + 0x400 + 200);   /* the priority of an interrupt nobody uses */

		priority = *p;
		*p = 0x5a;
		gic_kept = *p;
		*p = (uint8_t)priority;
	}
	SAY("touchdbg: gic priority was %x, wrote 5a, reads %x\n", priority, gic_kept);

	/* Read, never write: this pin is the controller's reset line and the chip is expected to answer
	 * as the bootloader left it. The word is the proof that the tile found is the tile that answers. */
	SAY("touchdbg: pin32 config %08x from the tile that answers\n", rd(t));
}

static void
say_pin_windows(void)
{
	SAY("touchdbg: pin32 at %x reads %08x; pin23 at %x reads %08x\n",
	    pin_at(PIN_RESET), rd(pin_at(PIN_RESET)), pin_at(PIN_VDD), rd(pin_at(PIN_VDD)));
}

static void
diagnose_and_panic(void)
{
	static const char hex[] = "0123456789abcdef";
	char found[56];
	char line[200];
	bool sda_up, scl_up, sda_down, scl_down;
	uint32_t cfg_up_sda, cfg_up_scl;
	unsigned n = 0;

	/* first, because every line after it is meaningless if these addresses are not the registers */
	probe_blocks();
	say_pin_windows();

	gpio_input(SDA_PIN, PULL_UP);
	gpio_input(SCL_PIN, PULL_UP);
	spin_us(100);
	sda_up = gpio_get(SDA_PIN);
	scl_up = gpio_get(SCL_PIN);
	/* read back what the pull-up attempt wrote: a word that comes back unchanged was never written */
	cfg_up_sda = rd(GPIO_CFG(SDA_PIN));
	cfg_up_scl = rd(GPIO_CFG(SCL_PIN));
	sda_low();
	scl_low();
	spin_us(100);
	sda_down = !gpio_get(SDA_PIN);
	scl_down = !gpio_get(SCL_PIN);
	sda_release();
	scl_release();
	spin_us(100);
	bus_init();

	/*
	 * The words, not the pads. A config that reads back as the value just written says the pin
	 * controller took the write and the pad is being held by something outside; one that reads
	 * back as something else says the write never landed, and no amount of driving will help.
	 */
	SAY("touchdbg: pins as found 23=%08x 31=%08x 32=%08x 33=%08x 34=%08x\n",
	    was_cfg[0], was_cfg[1], was_cfg[2], was_cfg[3], was_cfg[4]);
	SAY("touchdbg: after a pull-up write 33=%08x 34=%08x; released %d/%d, driven low %d/%d\n",
	    cfg_up_sda, cfg_up_scl, sda_up ? 1 : 0, scl_up ? 1 : 0, sda_down ? 1 : 0, scl_down ? 1 : 0);

	/* Every address that acknowledges, so that a chip which moved does not read as one that is absent. */
	found[0] = 0;
	for (unsigned a = 0x08; a <= 0x77 && n + 4 < sizeof(found); a++) {
		bool acked;

		if (!i2c_start()) {
			break;
		}
		acked = i2c_write((uint8_t)(a << 1));
		i2c_stop();
		if (acked) {
			found[n++] = hex[a >> 4];
			found[n++] = hex[a & 0xf];
			found[n++] = ' ';
			found[n] = 0;
		}
	}
	snprintf(line, sizeof(line),
	    "touchdbg: 0x%02x silent. released sda%d scl%d, low sda%d scl%d; reset%d int%d; stretch %u/%u; ack: %s",
	    FTS_ADDRESS, sda_up ? 1 : 0, scl_up ? 1 : 0, sda_down ? 1 : 0, scl_down ? 1 : 0,
	    gpio_get(PIN_RESET) ? 1 : 0, gpio_get(PIN_INT) ? 1 : 0, stretch_waits, stretch_timeouts,
	    n ? found : "none");
	panic("%s", line);
}

/* ---- the chip ------------------------------------------------------------------------------------ */

#define FTS_REG_MODE            0x00    /* 0x00 = working */
#define FTS_REG_TOUCH_COUNT     0x02    /* low nibble: how many fingers the report holds */
#define FTS_REG_TOUCHES         0x03    /* six bytes each */
#define FTS_REG_CHIP_ID         0xA3
#define FTS_REG_FIRMWARE        0xA6

#define FTS_MAX_FINGERS         5
#define FINGERS                 10

struct finger {
	bool down;
	uint32_t x, y;
};

static struct finger fingers[FINGERS];
static uint32_t flip, swap;
static uint32_t panel_width = 1080, panel_height = 2160;
static uint32_t poll_us = 4000;
static uint32_t chip_id, chip_firmware, chip_mode, chip_status;
static bool verbose;                    /* touch_verbose=1: say what the driver finds. Silent by default */
static int touch_pins;                  /* touch_pins=1: print the five pins and drive the two bus pads */
static int touch_panic;                 /* touch_panic=1: end a failed probe with the bus diagnosis and a panic */
static uint32_t reports, samples, failures, posts;
static uint32_t last_x, last_y;
static bool last_probe_ok;

static unsigned count_int_lows(unsigned ms);

/*
 * What the firmware left on the pins this driver is about to take over, in two lines: the config
 * word and the level, for the five the touch needs and the two a different panel's touch would
 * need. A reset the bootloader had already left configured as an output, or a bus it had already
 * muxed to qup14, would say the firmware has been talking to this chip; the config words are
 * therefore read before the first write, not after.
 */
static void
pins_as_found(void)
{
	static const unsigned pins[8] = { PIN_VDD, PIN_INT, PIN_RESET, PIN_SDA, PIN_SCL, PIN_VCI,
		PIN_OTHER_RESET, PIN_IRQ_OTHER };

	printf("touchdbg: as found cfg");
	for (unsigned i = 0; i < 8; i++) {
		printf(" %u %x", pins[i], (unsigned)rd(GPIO_CFG(pins[i])));
	}
	printf("\n");
	printf("touchdbg: as found io ");
	for (unsigned i = 0; i < 8; i++) {
		printf(" %u %u", pins[i], gpio_get(pins[i]) ? 1u : 0u);
	}
	printf("\n");
}

/*
 * A power cycle in the order the part asks for, not in the order this driver first wrote it.
 *
 * Every run so far raised the I/O rail, let the reset go, and only then asked the always-on
 * processor for the analog rail: the controller saw its reset released with no 3.3 V behind it,
 * which is the one supply order a touch controller is specified never to see. A reset pulse after
 * the rail arrives is not the same thing -- a part that latched wants its supplies to fall and come
 * back -- so this takes the analog rail down, brings both rails up with the reset still held, and
 * lets go of the reset last.
 */
static void
power_cycle(void)
{
	uint32_t vdd_before;

	printf("touchdbg: power cycle: reset low, report line an input, analog rail down\n");
	gpio_output(PIN_RESET, false, PULL_NONE, 2);
	gpio_input(PIN_INT, PULL_UP);
	bus_init();
	vdd_before = gpio_get(PIN_VDD) ? 1u : 0u;
	(void)l28_set(false);
	wait_ms(80);
	gpio_output(PIN_VDD, true, PULL_NONE, 2);
	gpio_output(PIN_VCI, true, PULL_NONE, 2);
	wait_ms(20);
	(void)l28_set(true);
	wait_ms(60);
	gpio_output(PIN_RESET, true, PULL_NONE, 2);
	wait_ms(250);
	printf("touchdbg: power cycle done: gpio%u %u->%u, gpio%u %u, sda %u, reset %u, report line low %u of 200 ms\n",
	    (unsigned)PIN_VDD, vdd_before, gpio_get(PIN_VDD) ? 1u : 0u,
	    (unsigned)PIN_VCI, gpio_get(PIN_VCI) ? 1u : 0u, gpio_get(PIN_SDA) ? 1u : 0u,
	    gpio_get(PIN_RESET) ? 1u : 0u, count_int_lows(200));
	bus_init();
	bus_recover();
}

/*
 * Whether the controller is alive at all, asked without the bus: the report line is the chip's own
 * output, and a part that has just come out of reset drives it low before it has anything to say.
 * A line that stays high for a third of a second after a reset is a part with no power, or one
 * still held in reset -- two things the bus cannot tell apart from a part that is simply quiet.
 */
static unsigned
count_int_lows(unsigned ms)
{
	unsigned lows = 0;

	for (unsigned i = 0; i < ms; i++) {
		if (!gpio_get(PIN_INT)) {
			lows++;
		}
		wait_ms(1);
	}
	return lows;
}

static bool
fts_probe(void){
	uint8_t id = 0, firmware = 0, mode = 0, status = 0;

	last_probe_ok = i2c_read_registers(FTS_ADDRESS, FTS_REG_CHIP_ID, &id, 1);
	if (last_probe_ok) {
		i2c_read_registers(FTS_ADDRESS, FTS_REG_FIRMWARE, &firmware, 1);
		i2c_read_registers(FTS_ADDRESS, FTS_REG_MODE, &mode, 1);
		i2c_read_registers(FTS_ADDRESS, FTS_REG_TOUCH_COUNT, &status, 1);
	}
	chip_id = id;
	chip_firmware = firmware;
	chip_mode = mode;
	chip_status = status;
	return last_probe_ok;
}

/* The other controller the phone's tree names, at 0x4a: only asked who it is, so that the log says. */
static void
atmel_probe(void)
{
	uint8_t info[7] = { 0 };

	if (!i2c_read_registers(ATMEL_ADDRESS, 0x00, info, sizeof(info))) {
		SAY("touchdbg: no answer at 0x%02x either\n", ATMEL_ADDRESS);
		return;
	}
	SAY("touchdbg: at 0x%02x: family %02x variant %02x version %02x build %02x matrix %ux%u objects %u\n",
	    ATMEL_ADDRESS, info[0], info[1], info[2], info[3], info[4], info[5], info[6]);
}

/*
 * Every address the bus answers, so that "nothing at 0x49" can be told apart from "nothing at all".
 * A bus that answers somewhere is a bus with a chip on it and a wiring mistake to find; a bus that
 * answers nowhere is a bus this side cannot drive -- and those two want different work next.
 */
static unsigned
scan_bus(char *found, unsigned size)
{
	unsigned n = 0;

	found[0] = 0;
	for (unsigned a = 0x08; a < 0x78; a++) {
		bool acked;

		sda_release();
		if (!i2c_start()) {
			break;
		}
		acked = i2c_write((uint8_t)(a << 1));
		i2c_stop();
		if (acked && n + 4 < size) {
			static const char hex[] = "0123456789abcdef";

			found[n++] = hex[a >> 4];
			found[n++] = hex[a & 0xf];
			found[n++] = ' ';
			found[n] = 0;
		}
	}
	return n;
}

/*
 * The whole question, asked in both arrangements of the two wires: does anything answer, and is
 * the controller the chip at 0x49. Returns true the moment the chip says who it is.
 */
static bool
try_both_roles(const char *when)
{
	for (unsigned swapped = 0; swapped < 2; swapped++) {
		char found[48];
		unsigned n;
		bool got;

		bus_swapped = swapped != 0;
		bus_init();
		n = scan_bus(found, sizeof(found));
		got = fts_probe();
		/*
		 * One line per arrangement: what the scan heard, what the two wires read, how often the
		 * clock was held down, and whether the chip answered. The section on the screen is capped,
		 * so a line that leaves something out is a line that costs another run.
		 */
		printf("touchdbg: %s: sda %u scl %u: %s; lines %d%d, stretch %u/%u; 0x%02x %s\n", when,
		    (unsigned)SDA_PIN, (unsigned)SCL_PIN, n ? found : "nobody",
		    gpio_get(SDA_PIN) ? 1 : 0, gpio_get(SCL_PIN) ? 1 : 0, stretch_waits, stretch_timeouts,
		    FTS_ADDRESS, got ? "answers" : "silent");
		if (got) {
			return true;
		}
	}
	bus_swapped = false;
	bus_init();
	return false;
}

/*
 * The one-byte question every I2C controller answers without being asked anything else: does a
 * device with this address pull the data line down on the ninth clock. Its own function, because
 * both the scan and the check below ask it, and a scan that is the only caller cannot be repeated
 * twenty times without twenty scans.
 */
static bool
probe_address(unsigned a)
{
	bool acked;

	sda_release();
	if (!i2c_start()) {
		return false;
	}
	acked = i2c_write((uint8_t)(a << 1));
	i2c_stop();
	return acked;
}

/*
 * The register number goes out as one byte, and the evidence is on the screen from the run that
 * asked both ways: read 0x00E9 with two address bytes and the part returns `00 0b 00 41 34 00`,
 * read it with one and it returns `24 00 0b 00 41 34` -- the same bytes, one register later. The
 * second address byte is not an address to this part; it is data written over the register that
 * was about to be served, and the read pointer ends one past where it was sent. Every map this
 * driver printed through the sixteen-bit form was therefore shifted by one register, and the
 * function table at 0x00E9 read as an empty grid while a valid one -- F12, F01, F34 in order --
 * sat one register below every place the grid was laid. The short form is what the part speaks;
 * every read and write below uses it and nothing else.
 */
static bool
rmi_read(uint8_t address, uint16_t reg, uint8_t *buffer, unsigned length)
{
	if (!i2c_start()) {
		return false;
	}
	if (!i2c_write((uint8_t)(address << 1)) || !i2c_write((uint8_t)(reg & 0xff))) {
		i2c_stop();
		return false;
	}
	if (!i2c_start()) {
		i2c_stop();
		return false;
	}
	if (!i2c_write((uint8_t)(address << 1 | 1))) {
		i2c_stop();
		return false;
	}
	for (unsigned i = 0; i < length; i++) {
		buffer[i] = i2c_read(i + 1 < length);
	}
	i2c_stop();
	return true;
}

static void post(uint32_t type, uint32_t finger, uint32_t x, uint32_t y); /* defined below */

/*
 * The other touch this phone ships with: a Synaptics RMI4 controller, at 0x20 on these same two
 * wires, let out of reset on gpio99 and reporting on gpio125.
 *
 * The run that first asked found it the way a device is found: 0x20 answered twenty times out of
 * twenty, 0x49 not once, and register 0000 read back as the same eight zero bytes twice. So what
 * follows is not a search. RMI4 is a register map that describes itself -- a table of six-byte
 * entries read downward from 0x00E9, one per function, each naming that function's query, command,
 * control and data bases. Every address below comes out of that table; none of them is a constant
 * from the specification, so a part with a different map is read rather than misread.
 *
 * The one layout taken on trust is inside function 12: its first data register holds one eight-byte
 * record per object -- type, x (two bytes, little endian), y (two bytes), pressure, width, height.
 * That is Data1, it is the same in every version of the function that reports absolute positions,
 * and a finger on the glass is exactly one of those records.
 */
#define PDT_START               0x00E9          /* the first entry; the table runs downward */
#define PDT_TOP                 0x00EF          /* one entry higher, if the table starts there */
#define PDT_STEP                6
#define RMI_OBJECT_BYTES        8
#define RMI_OBJECTS             5               /* records in one attention block */
#define RMI_PROBE_BYTES         (RMI_OBJECT_BYTES * (RMI_OBJECTS + 1))

static struct rmi_function {
	unsigned number;
	unsigned version;
	unsigned irqs;
	uint16_t query, command, control, data;
} f01, f12;

static bool have_f01, have_f12;

static bool
rmi_write(uint8_t address, uint16_t reg, uint8_t value)
{
	if (!i2c_start()) {
		return false;
	}
	if (!i2c_write((uint8_t)(address << 1)) || !i2c_write((uint8_t)(reg & 0xff)) ||
	    !i2c_write(value)) {
		i2c_stop();
		return false;
	}
	i2c_stop();
	return true;
}

/*
 * Sixteen registers on one line, because the section of the screen this driver prints to is capped
 * and a map read out one register per line would be a map nobody gets to see.
 */
static void
rmi_map_line(uint16_t at, const uint8_t *b, unsigned n)
{
	static const char hex[] = "0123456789abcdef";
	char line[64];
	unsigned w = 0;

	for (unsigned i = 0; i < n && w + 4 < sizeof(line); i++) {
		line[w++] = hex[b[i] >> 4];
		line[w++] = hex[b[i] & 0xf];
		line[w++] = ' ';
	}
	line[w > 0 ? w - 1 : 0] = 0;
	printf("touchdbg: map %04x: %s\n", at, line);
}

/*
 * The same sixteen-register line with a name in front of it, so one screenful can hold the PDT,
 * the query block, the control block and the attention block without the reader having to guess
 * which row is which.
 */
static void
rmi_hex_line(const char *tag, uint16_t at, const uint8_t *b, unsigned n)
{
	static const char hex[] = "0123456789abcdef";
	char line[64];
	unsigned w = 0;

	for (unsigned i = 0; i < n && w + 4 < sizeof(line); i++) {
		line[w++] = hex[b[i] >> 4];
		line[w++] = hex[b[i] & 0xf];
		line[w++] = ' ';
	}
	line[w > 0 ? w - 1 : 0] = 0;
	printf("touchdbg: %s %04x: %s\n", tag, at, line);
}

static void
rmi_hex_block(const char *tag, uint16_t at, unsigned length)
{
	uint8_t b[16];

	for (unsigned off = 0; off < length; off += 16) {
		unsigned n = length - off < 16 ? length - off : 16;

		if (!rmi_read(RMI_ADDRESS, (uint16_t)(at + off), b, n)) {
			printf("touchdbg: %s %04x: read failed\n", tag, at + off);
			return;
		}
		rmi_hex_line(tag, (uint16_t)(at + off), b, n);
	}
}

/*
 * The register map itself, read in both byte orders, before anything is assumed about where the
 * function table is. A working part answers with a table of six-byte entries near the top of the
 * map -- query, command, control and data bases, then the version and the function number -- and
 * the highest entry of all is almost always 0x01 (the function that owns the device), which reads
 * back as six bytes ending in 01. Zeroes from 0x00E0 to 0x00FF in one order and a table in the
 * other is the whole answer; zeroes in both means the data phase is not working at all, which is a
 * different repair.
 */
static void
rmi_survey(void)
{
	uint8_t b[16];
	uint8_t was = 0xff, now = 0xff, restored = 0xff;
	bool wrote;

	/*
	 * The page register first, written and read back: it is the one register whose value coming
	 * back over the wire proves the write half of the bus works, and the write half is what puts
	 * this part into its reporting state. The rest of the survey is short on purpose -- every
	 * line spent on a static map is a line the attention data does not get.
	 */
	rmi_read(RMI_ADDRESS, 0x00FF, &was, 1);
	wrote = rmi_write(RMI_ADDRESS, 0x00FF, 0x01);
	rmi_read(RMI_ADDRESS, 0x00FF, &now, 1);
	rmi_write(RMI_ADDRESS, 0x00FF, 0x00);
	rmi_read(RMI_ADDRESS, 0x00FF, &restored, 1);
	printf("touchdbg: rmi: page: was %02x, wrote 1 %s, reads %02x, restored %02x\n",
	    was, wrote ? "acked" : "nacked", now, restored);
	if (rmi_read(RMI_ADDRESS, 0x0000, b, 16))
		rmi_map_line(0x0000, b, 16);
	rmi_hex_block("pdt", 0x00DD, 32);
}

/*
 * The table, walked downward from wherever it starts. Both 0x00E9 and 0x00EF are tried because
 * the entry one step above 0x00E9 read non-zero on the corrected addressing and a table that
 * starts there is a table the specification does not describe.
 */
static unsigned
rmi_pdt_scan(uint16_t start, char *names, unsigned size)
{
	unsigned count = 0, written = 0;
	uint8_t entry[PDT_STEP];

	have_f01 = have_f12 = false;
	f01.query = f01.command = f01.control = f01.data = 0;
	f12.query = f12.command = f12.control = f12.data = 0;
	names[0] = 0;
	for (unsigned i = 0; i < 16; i++) {
		uint16_t at = (uint16_t)(start - i * PDT_STEP);
		struct rmi_function f;

		if (!rmi_read(RMI_ADDRESS, at, entry, PDT_STEP)) {
			break;
		}
		if (entry[5] == 0) {
			break;                  /* a zero function number ends the table */
		}
		count++;
		if (written + 4 < size) {
			static const char hex[] = "0123456789abcdef";

			names[written++] = hex[entry[5] >> 4];
			names[written++] = hex[entry[5] & 0xf];
			names[written++] = ' ';
			names[written] = 0;
		}
		f.number = entry[5];
		f.query = entry[0];
		f.command = entry[1];
		f.control = entry[2];
		f.data = entry[3];
		f.irqs = entry[4] & 0x07;
		f.version = (entry[4] >> 5) & 0x03;
		if (f.number == 0x01) {
			f01 = f;
			have_f01 = true;
		} else if (f.number == 0x12) {
			f12 = f;
			have_f12 = true;
		}
	}
	return count;
}

/*
 * Where Data1 starts in the attention block. The Linux F12 driver does not read from the data base
 * itself: it reads data_pkt[data1_offset], because the data registers begin with Data0 (a status
 * byte or a small bitmap) and only then the eight-byte object records. PDT gives the data base, not
 * that offset. Reading at zero last time produced a stream of 32757,0 -- the signature of every
 * record shifted by one byte -- so the offset is now found from the data itself: whichever starting
 * point yields an object array with legal types and legal coordinates, while a finger is down.
 */
static int data1_off = -1;
static int candidate_off = -1, candidate_hits;
static unsigned raw_said, alive_said;

static void
rmi_poll_once(void)
{
	bool present[FINGERS] = { false };
	uint8_t b[RMI_PROBE_BYTES];

	reports++;
	if (!rmi_read(RMI_ADDRESS, f12.data, b, sizeof(b))) {
		/* Some parts stop a burst at a register boundary; fall back to one record at a time. */
		for (unsigned i = 0; i < RMI_OBJECTS + 1; i++) {
			if (!rmi_read(RMI_ADDRESS, (uint16_t)(f12.data + i * RMI_OBJECT_BYTES),
			    b + i * RMI_OBJECT_BYTES, RMI_OBJECT_BYTES)) {
				failures++;
				return;
			}
		}
	}
	if (data1_off < 0) {
		int best = -1, best_score = 0, best_objects = 0;

		for (int off = 0; off <= 8; off++) {
			int score = 0, objects = 0;

			for (unsigned i = 0; i < RMI_OBJECTS; i++) {
				const uint8_t *o = b + off + i * RMI_OBJECT_BYTES;
				unsigned x = o[1] | (unsigned)o[2] << 8;
				unsigned y = o[3] | (unsigned)o[4] << 8;

				if (o[0] == 0 || o[0] > 4) {
					score += 1;             /* empty, or an object we would not post */
				} else if (x <= 4095 && y <= 4095) {
					score += 10;            /* a plausible finger */
					objects++;
				} else {
					score -= 4;            /* a legal type with impossible coordinates */
				}
			}
			if (score > best_score) {
				best_score = score;
				best = off;
				best_objects = objects;
			}
		}
		if (best >= 0 && best_score >= 12 && best_objects > 0) {
			/* Three consecutive frames of the same answer, not one lucky alignment. */
			if (best == candidate_off) {
				candidate_hits++;
			} else {
				candidate_off = best;
				candidate_hits = 1;
			}
			if (candidate_hits >= 3) {
				data1_off = best;
				printf("touchdbg: rmi: data1 at +%d: %02x %02x %02x %02x %02x %02x %02x %02x\n",
				    best, b[best], b[best + 1], b[best + 2], b[best + 3],
				    b[best + 4], b[best + 5], b[best + 6], b[best + 7]);
			}
		} else {
			candidate_hits = 0;
		}
	}
	{
		int off = data1_off >= 0 ? data1_off : 0;

		for (unsigned i = 0; i < RMI_OBJECTS && i < FINGERS; i++) {
			const uint8_t *o = b + off + i * RMI_OBJECT_BYTES;
			unsigned type = o[0], x, y;

			if (type == 0 || type > 4) {
				continue;               /* empty slot, palm, stylus or unclassified */
			}
			x = o[1] | (unsigned)o[2] << 8;
			y = o[3] | (unsigned)o[4] << 8;
			if (x > 4095 || y > 4095) {
				continue;               /* the "no finger" sentinel and shifted bytes */
			}
			if ((x > panel_width || y > panel_height) && panel_width == 1080) {
				/*
				 * The panel is 1080x2160, but some parts of this family report in sensor
				 * units instead of pixels. One reading past the panel edge is enough to say
				 * which scale this is; say it once, then stop squashing every point onto the
				 * right and bottom borders.
				 */
				panel_width = panel_height = 4096;
				printf("touchdbg: rmi: sensor units, scaling from 4096\n");
			}
			if (raw_said < 4 && !fingers[i].down) {
				raw_said++;
				printf("touchdbg: rmi: slot%u %02x %02x %02x %02x %02x %02x %02x %02x -> %u,%u\n",
				    i, o[0], o[1], o[2], o[3], o[4], o[5], o[6], o[7], x, y);
			}
			present[i] = true;
			if (!fingers[i].down) {
				fingers[i].down = true;
				post(HAKIOS_TOUCH_DOWN, i, x, y);
			} else {
				post(HAKIOS_TOUCH_MOVE, i, x, y);
			}
			fingers[i].x = x;
			fingers[i].y = y;
			samples++;
		}
	}
	for (unsigned id = 0; id < FINGERS; id++) {
		if (fingers[id].down && !present[id]) {
			fingers[id].down = false;
			post(HAKIOS_TOUCH_UP, id, fingers[id].x, fingers[id].y);
		}
	}
}

static void
rmi_run(void)
{
	char names[64];
	uint8_t query[21] = { 0 }, status = 0, control = 0, irq_mask = 0;
	unsigned count, said = 0, last_count = 0, tick = 0;

	rmi_survey();
	count = rmi_pdt_scan(PDT_START, names, sizeof(names));
	if (count == 0) {
		count = rmi_pdt_scan(PDT_TOP, names, sizeof(names));
	}
	printf("touchdbg: rmi: %u function(s): %s\n", count, names);
	if (!have_f01 || !have_f12) {
		printf("touchdbg: rmi: f01 %d, f12 %d: a touch needs both\n", have_f01 ? 1 : 0, have_f12 ? 1 : 0);
		thread_terminate(current_thread());
		return;
	}
	printf("touchdbg: rmi: f01 q%03x c%03x d%03x; f12 q%03x c%03x d%03x, %u irq\n",
	    f01.query, f01.control, f01.data, f12.query, f12.control, f12.data, f12.irqs);
	rmi_read(RMI_ADDRESS, f01.data, &status, 1);
	rmi_read(RMI_ADDRESS, f01.control, &control, 1);
	printf("touchdbg: rmi: status %02x, control %02x\n", status, control);
	/*
	 * Two writes, not one. Bit 7 of F01's first control register is "configured"; the byte just
	 * above it is the interrupt enable mask. The Linux F01 driver writes both as one block. A
	 * part with its sources masked never has a reason to fill the attention data, which is worth
	 * ruling out here rather than after another flash.
	 */
	rmi_write(RMI_ADDRESS, f01.control, (uint8_t)(control | 0x80));
	rmi_write(RMI_ADDRESS, (uint16_t)(f01.control + 1), 0x07);
	rmi_read(RMI_ADDRESS, f01.control, &control, 1);
	rmi_read(RMI_ADDRESS, (uint16_t)(f01.control + 1), &irq_mask, 1);
	printf("touch_ft: rmi: configured c%02x irq%02x\n", control, irq_mask);
	wait_ms(50);
	if (rmi_read(RMI_ADDRESS, f01.query, query, sizeof(query))) {
		char product[11];

		for (unsigned i = 0; i < 10; i++) {
			uint8_t c = query[11 + i];

			product[i] = (c >= 0x20 && c < 0x7f) ? (char)c : '.';
		}
		product[10] = 0;
		printf("touchdbg: rmi: manufacturer %02x, product %s\n", query[0], product);
	}
	/* Three blocks that say what the report looks like, printed once. */
	rmi_hex_block("q12", f12.query, 32);
	rmi_hex_block("c12", f12.control, 16);
	rmi_hex_block("d12", f12.data, 48);
	/*
	 * Polled, not interrupted: the report line is a real interrupt and the port has been proven,
	 * but a first working touch should not also depend on a mask of interrupt bits whose count is
	 * a property of a table. Reading the registers is what the interrupt is for.
	 */
	for (;;) {
		unsigned now = 0;

		rmi_poll_once();
		for (unsigned id = 0; id < FINGERS; id++) {
			if (fingers[id].down) {
				now++;
			}
		}
		if (now != last_count && said < 6) {
			said++;
			last_count = now;
			printf("touchdbg: rmi: %u finger(s), last %u,%u; %u reports, %u posts, %u failed\n",
			    now, last_x, last_y, reports, posts, failures);
		}
		if (++tick % 400 == 0 && alive_said < 8) {
			alive_said++;
			printf("touchdbg: rmi: alive %u: %u reports, %u posts, %u samples, last %u,%u, off %d, line %s\n",
			    alive_said, reports, posts, samples, last_x, last_y, data1_off,
			    gpio_get(PIN_IRQ_OTHER) ? "high" : "low");
		}
		wait_ms(2);
	}
}

static void
enter_working_mode(void)
{
	uint8_t mode = 0;

	if (i2c_read_registers(FTS_ADDRESS, FTS_REG_MODE, &mode, 1) && mode != 0) {
		i2c_write_register(FTS_ADDRESS, FTS_REG_MODE, 0x00);
		wait_ms(50);
		SAY("touchdbg: the chip was in mode %#x; put into 0\n", mode);
	}
}

static uint32_t
scale(uint32_t value, uint32_t from, uint32_t to)
{
	if (from == 0 || value >= from) {
		return 65535;
	}
	return value * 65535 / (from - 1);
}

static void
post(uint32_t type, uint32_t finger, uint32_t x, uint32_t y)
{
	uint32_t sx = scale(x, panel_width, 65535);
	uint32_t sy = scale(y, panel_height, 65535);

	if (swap) {
		uint32_t t = sx; sx = sy; sy = t;
	}
	if (flip & 1) {
		sx = 65535 - sx;
	}
	if (flip & 2) {
		sy = 65535 - sy;
	}
	last_x = x;
	last_y = y;
	posts++;
	hakios_touch_post(type, finger, sx, sy);
}

static void
poll_once(void)
{
	uint8_t status = 0, report[6 * FTS_MAX_FINGERS];
	bool present[FINGERS] = { false };
	unsigned count;

	reports++;
	if (!i2c_read_registers(FTS_ADDRESS, FTS_REG_TOUCH_COUNT, &status, 1)) {
		failures++;
		return;
	}
	chip_status = status;
	count = status & 0x0f;
	if (count > FTS_MAX_FINGERS) {
		count = FTS_MAX_FINGERS;
	}
	if (count != 0 && !i2c_read_registers(FTS_ADDRESS, FTS_REG_TOUCHES, report, 6 * count)) {
		failures++;
		return;
	}
	for (unsigned i = 0; i < count; i++) {
		const uint8_t *point = report + 6 * i;
		uint32_t x = (uint32_t)(point[0] & 0x0f) << 8 | point[1];
		uint32_t y = (uint32_t)(point[2] & 0x0f) << 8 | point[3];
		uint32_t id = point[4] >> 4;
		uint32_t event = point[4] & 0x0f;

		if (id >= FINGERS) {
			continue;
		}
		present[id] = true;
		switch (event) {
		case 0:                 /* put down */
			fingers[id].down = true;
			fingers[id].x = x;
			fingers[id].y = y;
			post(HAKIOS_TOUCH_DOWN, id, x, y);
			samples++;
			break;
		case 1:                 /* lifted */
			if (fingers[id].down) {
				fingers[id].down = false;
				post(HAKIOS_TOUCH_UP, id, x, y);
			}
			break;
		default:                /* contact */
			fingers[id].down = true;
			fingers[id].x = x;
			fingers[id].y = y;
			post(HAKIOS_TOUCH_MOVE, id, x, y);
			samples++;
			break;
		}
	}
	/* a finger the report stopped mentioning has lifted, whether the chip said so or not */
	for (unsigned id = 0; id < FINGERS; id++) {
		if (fingers[id].down && !present[id]) {
			fingers[id].down = false;
			post(HAKIOS_TOUCH_UP, id, fingers[id].x, fingers[id].y);
		}
	}
}

static bool
touching(void)
{
	for (unsigned id = 0; id < FINGERS; id++) {
		if (fingers[id].down) {
			return true;
		}
	}
	return false;
}

static void
touch_thread(__unused void *parameter, __unused wait_result_t result)
{
	unsigned tick_count = 0;
	unsigned idle_looks;

	PE_parse_boot_argn("touch_poll_us", &poll_us, sizeof(poll_us));
	if (poll_us < 1000 || poll_us > 100000) {
		poll_us = 4000;
	}
	idle_looks = 16000 / poll_us;
	/*
	 * Said without asking touch_verbose: a run whose only evidence is a photograph of the last
	 * screen cannot afford a driver that stays quiet when its own boot argument did not arrive.
	 * Six lines in all, once each.
	 */
	printf("touch_ft: thread up: poll %u us, verbose %d\n", poll_us, verbose ? 1 : 0);
	/*
	 * Each pin in a line of its own, and the address printed before its word is read: a load
	 * from a window that does not decode does not return on this chip, and then the line that
	 * is missing its value names the pin it happened on. Kept for touch_pins=1: the addresses
	 * and the pads have been proven, and the section on the screen is capped at fourteen lines.
	 */
	if (touch_pins) {
		static const unsigned pins[5] = { PIN_VDD, PIN_INT, PIN_RESET, PIN_SDA, PIN_SCL };
		bool mapped = true;

		for (unsigned i = 0; i < 5; i++) {
			vm_offset_t va = pin_at(pins[i]);

			if (va == 0) {
				printf("touchdbg: pin %u did not map\n", pins[i]);
				mapped = false;
				continue;
			}
			was_cfg[i] = rd(va);
			printf("touchdbg: pin %u at %x (pa %x, %s) cfg %08x io %08x\n", pins[i], (uint32_t)va,
			    (uint32_t)kvtophys(va), pin_tile_name(pins[i]), was_cfg[i], rd(va + 4));
		}
		if (!mapped) {
			SAY("touchdbg: cannot map the pin controller (%u good, %u failed)\n", pin_map_goods, pin_map_failures);
			thread_terminate(current_thread());
			return;
		}
		/*
		 * Two of the five pins are the bus. Drive them once, before anything is asked of the chip:
		 * if a store does not reach the pad, everything below it is a driver talking to itself.
		 */
		pad_test(PIN_SDA);
		pad_test(PIN_SCL);
	}
	/*
	 * The chip has not answered, and there are three things it could be, in the order that costs
	 * least to rule out:
	 *
	 *   1  the two wires the wrong way round -- the one mistake a device tree cannot rule out,
	 *      and the one that looks exactly like a dead part, so every probe is made twice;
	 *   2  the part still in reset -- the I/O rail is up (gpio23 reads high) but nothing says the
	 *      controller was ever let out of reset after the firmware parked it;
	 *   3  no analog rail -- L28, which the working Mi 8 port of this SoC asks the always-on
	 *      processor for, because "regulator-boot-on" is what the firmware was configured to do,
	 *      not what it did.
	 *
	 * Every step says what it is about to do before it does it, so a photograph names the step
	 * that ended the log instead of showing a log that merely stops.
	 */
	pins_as_found();
	/*
	 * The phone ships with two touches, and only one of them is at the FocalTech address. The
	 * other one's reset is a pin nothing else uses, and it is low at boot: that part has been
	 * held in reset since the firmware parked it, which is the whole reason nothing ever answered
	 * at 0x49. Letting the pin go and asking the one address its tree names costs a few
	 * milliseconds and decides which driver the rest of this thread is.
	 */
	gpio_output(PIN_OTHER_RESET, true, PULL_NONE, 2);
	gpio_input(PIN_IRQ_OTHER, PULL_UP);
	bus_swapped = false;
	bus_init();
	wait_ms(200);                   /* syna,reset-delay-ms = 200 in the mainline node */
	if (probe_address(RMI_ADDRESS)) {
		printf("touch_ft: 0x%02x answered once gpio%u was released: a Synaptics RMI4\n",
		    RMI_ADDRESS, (unsigned)PIN_OTHER_RESET);
		wait_ms(50);
		rmi_run();              /* does not return */
	}
	if (!try_both_roles("as found")) {
		bool answered;

		power_cycle();
		answered = try_both_roles("after a power cycle");
		if (!answered) {
			/*
			 * The same phone also ships with a panel whose touch sits on this same pair of wires
			 * at 0x20 and is let out of reset on gpio99: that is what the board file the stock
			 * device tree leaves unreferenced, and the mainline tree for this exact phone, both
			 * say. A controller held in reset looks exactly like a controller with no power, and
			 * one pulse of a pin nothing else is using rules the whole variant out.
			 */
			printf("touchdbg: no answer: the reset of the other panel's touch (gpio%u)\n",
			    (unsigned)PIN_OTHER_RESET);
			gpio_output(PIN_OTHER_RESET, false, PULL_NONE, 2);
			gpio_input(PIN_IRQ_OTHER, PULL_UP);
			wait_ms(30);
			gpio_output(PIN_OTHER_RESET, true, PULL_NONE, 2);
			wait_ms(250);           /* syna,reset-delay-ms = 200 in the mainline node */
			answered = try_both_roles("gpio99 pulsed");
		}
		if (!answered) {
			printf("touchdbg: nothing answers at 0x%02x in either arrangement; left alone\n", FTS_ADDRESS);
			if (verbose && touch_panic) {
				diagnose_and_panic();
			}
			atmel_probe();
			thread_terminate(current_thread());
			return;
		}
	}
	printf("touchdbg: answered at 0x%02x: id %02x firmware %02x mode %02x, %u finger(s)\n",
	    FTS_ADDRESS, chip_id, chip_firmware, chip_mode, chip_status & 0x0f);
	if (verbose) {
		uint8_t registers[16];

		SAY("touchdbg: answered at 0x%02x: chip id %#x firmware %#x mode %#x, %u finger(s) in the report\n",
		    FTS_ADDRESS, chip_id, chip_firmware, chip_mode, chip_status & 0x0f);
		if (i2c_read_registers(FTS_ADDRESS, 0x00, registers, sizeof(registers))) {
			SAY("touchdbg: 0x00..0x0f: %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x\n",
			    registers[0], registers[1], registers[2], registers[3], registers[4], registers[5], registers[6], registers[7],
			    registers[8], registers[9], registers[10], registers[11], registers[12], registers[13], registers[14], registers[15]);
		}
		SAY("touchdbg: ready; %ux%u, the line looked at every %u us\n", panel_width, panel_height, poll_us);
	}
	enter_working_mode();
	for (;;) {
		unsigned idle = 0;

		if (!gpio_get(PIN_INT) || touching()) {
			idle = 0;
			poll_once();
		} else if (++idle >= idle_looks) {
			idle = 0;
			poll_once();
		}
		if (++tick_count % (1000000 / poll_us) == 0) {
			SAY("touchdbg: %u reports, %u failed, %u samples, %u posted; last %u,%u; status %#x; line %s\n",
			    reports, failures, samples, posts, last_x, last_y, chip_status,
			    gpio_get(PIN_INT) ? "high" : "low");
		}
		/*
		 * Every eight seconds, without asking: the log is a ring, and a line at two seconds is
		 * the first thing a long boot's own log throws away. This one is still there at forty.
		 */
		if (tick_count % (8000000 / poll_us) == 0) {
			printf("touchdbg: alive %u s: %u reports, %u failed, %u samples, %u posted, int %s\n",
			    tick_count * poll_us / 1000000, reports, failures, samples, posts,
			    gpio_get(PIN_INT) ? "high" : "low");
		}
		delay_for_interval(poll_us, NSEC_PER_USEC);
	}
}

void
hakios_touch_polaris_init(void)
{
	uint32_t enabled = 0, value = 0;
	thread_t thread;

	if (!PE_parse_boot_argn("touch_i2c", &enabled, sizeof(enabled)) || !enabled) {
		printf("touchdbg: init asked, touch_i2c is %u: the chip is left alone\n", enabled);
		return;
	}
	printf("touch_ft: init asked, touch_i2c=%u\n", enabled);
	if (PE_parse_boot_argn("touch_swap", &value, sizeof(value))) {
		swap = value;
	}
	if (PE_parse_boot_argn("touch_flip", &value, sizeof(value))) {
		flip = value;
	}
	if (PE_parse_boot_argn("touch_width", &value, sizeof(value)) && value > 0) {
		panel_width = value;
	}
	if (PE_parse_boot_argn("touch_height", &value, sizeof(value)) && value > 0) {
		panel_height = value;
	}
	if (PE_parse_boot_argn("touch_verbose", &value, sizeof(value))) {
		verbose = value != 0;
	}
	/*
	 * The bus diagnosis ends in a panic, and a panic takes the machine down before the loader can
	 * print the log this driver has been writing: it is kept for a run that asks for it.
	 */
	if (PE_parse_boot_argn("touch_panic", &value, sizeof(value))) {
		touch_panic = value != 0;
	}
	if (PE_parse_boot_argn("touch_pins", &value, sizeof(value))) {
		touch_pins = value != 0;
	}
	if (kernel_thread_start(touch_thread, NULL, &thread) == KERN_SUCCESS) {
		thread_deallocate(thread);
	} else {
		printf("touchdbg: the touch thread would not start\n");
	}
}
