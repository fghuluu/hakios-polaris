/*
 * XNU loader: a UEFI application that plays the role of iBoot for an
 * open-source arm64 XNU kernel on non-Apple hardware.
 *
 *   - finds the "XNUP" payload in RAM (placed there by the boot shim on the
 *     phone, by `-device loader` under QEMU) and the Mach-O kernel inside it
 *   - picks a block of free RAM to be XNU's [physBase, physBase + memSize)
 *   - copies the Mach-O segments there, builds an Apple-format device tree
 *     and a boot_args structure behind the kernel
 *   - exits boot services, turns the MMU off and jumps to the kernel entry
 */
#include "efi.h"
#include "identity.h"         /* who Darwin shall think we are: from the iPhone's own device tree (mkidentity.py) */

/* ------------------------------------------------------------------------ */
/* Fixed conventions shared with the boot shim, the packer and the kernel   */

#define PAYLOAD_SHIM_BASE   0xF0000000ULL         /* where the boot shim puts a payload it carried in the image */
#define PAYLOAD_MAX_SIZE    0x04000000ULL         /* RAM reserved for the payload in the UEFI memory map */
/*
 * Where the payload actually is. The boot shim, QEMU's loader device and the USB download all put it at
 * PAYLOAD_SHIM_BASE, and that is where this starts. A payload read from a volume is different: some firmware
 * (sdm845's Mu, seen on the MIX 2S) will hand out 0xF0000000 through AllocatePages and then fault on the first
 * read of it, so there the loader asks the firmware for any pages it likes and takes what it is given.
 */
static uint64_t payload_base = PAYLOAD_SHIM_BASE;
/* how much RAM the payload may occupy; both of these are what the fixed convention above says until a payload is
 * read from a volume, which takes whatever the firmware hands out (see load_payload_from_volume) */
static uint64_t payload_span = PAYLOAD_MAX_SIZE;
#define PANIC_LOG_BASE      (payload_base + payload_span - 0x100000ULL)
#define PAYLOAD_MAGIC       0x50554E58u /* "XNUP" */

struct payload_header { uint32_t magic; uint32_t size; };
struct payload_entry { char name[16]; uint32_t size; uint32_t reserved; };

#define KERNEL_VIRT_BASE    0xFFFFFFF004000000ULL /* boot_args.virtBase */
#define KERNEL_LINK_OFFSET  0x03000000ULL         /* kernel text sits 48 MB above the base */
#define BASE_ALIGN          0x02000000ULL         /* 32 MB: L2 block size with 16K pages */
#define MAX_MEM_SIZE        0x180000000ULL        /* 6 GB; the kernel's bootstrap page tables cover 8 */
/*
 * A root image too big for the payload area is placed here, at a fixed
 * offset inside the kernel's memory window, once; it then survives any
 * number of kernel runs (nothing writes to it: the root is read-only).
 */
#define RESIDENT_RD_OFFSET  0x08000000ULL
#define RESIDENT_RD_RESERVE 0x30000000ULL         /* RAM that must remain for the kernel itself */
#define PAGE_SIZE_MAX       0x4000ULL

#define LOG_PARTITION       u"logdump"
#define CHECKPOINT_SELFTEST 999
#define PANIC_LOG_SIZE      0x80000u
#define NVRAM_BANK_SIZE     0x2000u

/* ------------------------------------------------------------------------ */
/* XNU structures (pexpert/pexpert/arm64/boot.h, mach-o/loader.h)           */

struct boot_video {
	uint64_t v_baseAddr, v_display, v_rowBytes, v_width, v_height, v_depth;
};

#define BOOT_LINE_LENGTH 608

struct boot_args {
	uint16_t revision;
	uint16_t version;
	uint64_t virtBase;
	uint64_t physBase;
	uint64_t memSize;
	uint64_t topOfKernelData;
	struct boot_video video;
	uint32_t machineType;
	uint64_t deviceTreeP;
	uint32_t deviceTreeLength;
	char commandLine[BOOT_LINE_LENGTH];
	uint64_t bootFlags;
	uint64_t memSizeActual;
};

#define MH_MAGIC_64      0xFEEDFACFu
#define LC_SEGMENT_64    0x19
#define LC_UNIXTHREAD    0x5

struct mach_header_64 { uint32_t magic, cputype, cpusubtype, filetype, ncmds, sizeofcmds, flags, reserved; };
struct load_command { uint32_t cmd, cmdsize; };
struct segment_command_64 {
	uint32_t cmd, cmdsize; char segname[16];
	uint64_t vmaddr, vmsize, fileoff, filesize;
	uint32_t maxprot, initprot, nsects, flags;
};

/* ------------------------------------------------------------------------ */
/* Globals and small helpers                                                */

static efi_system_table *ST;
static efi_boot_services *BS;
static efi_handle IMAGE;

static char log_buf[32768];
static uint32_t log_len;

void *
memset(void *dst, int c, size_t n)
{
	uint8_t *d = dst;
	while (n--) {
		*d++ = (uint8_t)c;
	}
	return dst;
}

int
memcmp(const void *a, const void *b, size_t n)
{
	const uint8_t *x = a, *y = b;

	for (; n > 0; n--, x++, y++) {
		if (*x != *y) {
			return *x < *y ? -1 : 1;
		}
	}
	return 0;
}

void *
memcpy(void *dst, const void *src, size_t n)
{
	uint8_t *d = dst;
	const uint8_t *s = src;

	/*
	 * Word at a time when possible: USB transfer buffers are uncached, where
	 * a byte loop costs one bus access per byte (6 MB/s instead of 30+).
	 */
	if ((((uintptr_t)d | (uintptr_t)s) & 7) == 0) {
		uint64_t *dw = (uint64_t *)d;
		const uint64_t *sw = (const uint64_t *)s;

		for (; n >= 32; n -= 32, dw += 4, sw += 4) {
			uint64_t a = sw[0], b = sw[1], c = sw[2], e = sw[3];
			dw[0] = a;
			dw[1] = b;
			dw[2] = c;
			dw[3] = e;
		}
		for (; n >= 8; n -= 8) {
			*dw++ = *sw++;
		}
		d = (uint8_t *)dw;
		s = (const uint8_t *)sw;
	}
	while (n--) {
		*d++ = *s++;
	}
	return dst;
}

static size_t
str_len(const char *s)
{
	size_t n = 0;
	while (s[n]) {
		n++;
	}
	return n;
}

static int
str_eq(const char *a, const char *b)
{
	while (*a && *a == *b) {
		a++, b++;
	}
	return *a == *b;
}

/*
 * Set once the loader takes commands over USB: its log travels that way, and
 * the screen is left to the kernel (and to "oem screenshot").
 */
static int screen_quiet;
/*
 * And while the kernel runs, whatever started the loader: under HakiOS's U-Boot (the menu of an installed HakiOS) there
 * is no USB command loop, the text console is U-Boot's, drawn into the framebuffer the kernel shows Darwin in, and every
 * line core 0 printed during a run (the storage's, the battery's, the watchdog's) ran over the system's screen.
 * What it was before the run, to go back to.
 */
static int screen_quiet_before_run;
/*
 * One boot with the page cut to its last few lines: the report is the only thing that covers the
 * glass, and the frame the kernel left in it is the one thing a report cannot show. hk_short=1.
 */
static int short_report;

static void
put_char(char c)
{
	char16 w[3] = { 0, 0, 0 };

	if (log_len < sizeof(log_buf) - 1) {
		log_buf[log_len++] = c;
	}
	if (ST->con_out != NULL && !screen_quiet) {
		if (c == '\n') {
			w[0] = '\r', w[1] = '\n';
		} else {
			w[0] = (char16)c;
		}
		ST->con_out->output_string(ST->con_out, w);
	}
}

/* printf subset: %s %c %x %d %u (64-bit values), l/z lengths accepted and ignored, %% */
static void
print(const char *fmt, ...)
{
	__builtin_va_list ap;
	__builtin_va_start(ap, fmt);
	for (; *fmt; fmt++) {
		char conv;

		if (*fmt != '%') {
			put_char(*fmt);
			continue;
		}
		fmt++;
		while (*fmt == 'l' || *fmt == 'z') {
			fmt++;
		}
		conv = *fmt;
		if (conv == 0) {
			break;
		}
		if (conv == 's') {
			const char *s = __builtin_va_arg(ap, const char *);
			if (s == NULL) {
				s = "(null)";
			}
			while (*s) {
				put_char(*s++);
			}
		} else if (conv == 'c') {
			put_char((char)__builtin_va_arg(ap, int));
		} else if (conv == 'x' || conv == 'd' || conv == 'u') {
			uint64_t v = __builtin_va_arg(ap, uint64_t);
			unsigned base = (conv == 'x') ? 16 : 10;
			char tmp[24];
			int i = 0;
			do {
				tmp[i++] = "0123456789abcdef"[v % base];
				v /= base;
			} while (v);
			while (i) {
				put_char(tmp[--i]);
			}
		} else if (conv == '%') {
			put_char('%');
		} else {
			put_char(conv);
		}
	}
	__builtin_va_end(ap);
}

/* ---- the pin controller, asked directly ---------------------------------------------------- */

/*
 * The kernel's own attempt at these pins reads zero from every config word while the level word
 * still answers, so the words are asked here instead, in the firmware, one question at a time:
 * each answer is on the glass before the next question is put, and a photograph of where the
 * printing stops says which read the machine did not come back from.
 */
static uint32_t pin_probe_cfg[5];
static uint32_t pin_probe_io[5];
static uint32_t pin_probe_intr[5];
static uint32_t pin_probe_cfg3, pin_probe_cfg200, pin_probe_io_push;
static int pin_probe_step;

#define TLMM_PHYS       0x03400000UL
#define TLMM_AT(addr)   (*(volatile uint32_t *)(uintptr_t)(addr))
#define TLMM_WORD(n, off) TLMM_AT(TLMM_PHYS + 0x1000UL * (n) + (off))

static void
probe_pins(void)
{
	static const unsigned pins[5] = { 23, 31, 32, 33, 34 };
	unsigned i;

	pin_probe_step = 1;
	print("pin probe: start, the pin controller at 3400000\n");
	for (i = 0; i < 5; i++) {
		pin_probe_cfg[i] = TLMM_WORD(pins[i], 0);
	}
	print("pin probe: cfg  23 %x 31 %x 32 %x 33 %x 34 %x\n",
	    pin_probe_cfg[0], pin_probe_cfg[1], pin_probe_cfg[2], pin_probe_cfg[3], pin_probe_cfg[4]);

	pin_probe_step = 2;
	for (i = 0; i < 5; i++) {
		pin_probe_io[i] = TLMM_WORD(pins[i], 4);
	}
	print("pin probe: io   23 %x 31 %x 32 %x 33 %x 34 %x\n",
	    pin_probe_io[0], pin_probe_io[1], pin_probe_io[2], pin_probe_io[3], pin_probe_io[4]);

	pin_probe_step = 3;
	for (i = 0; i < 5; i++) {
		pin_probe_intr[i] = TLMM_WORD(pins[i], 8);
	}
	print("pin probe: intr 23 %x 31 %x 32 %x 33 %x 34 %x\n",
	    pin_probe_intr[0], pin_probe_intr[1], pin_probe_intr[2], pin_probe_intr[3], pin_probe_intr[4]);

	pin_probe_step = 4;
	TLMM_WORD(33, 0) = 0x3;
	pin_probe_cfg3 = TLMM_WORD(33, 0);
	print("pin probe: wrote 3 to pin 33, reads %x\n", pin_probe_cfg3);

	pin_probe_step = 5;
	TLMM_WORD(33, 0) = 0x200;
	pin_probe_cfg200 = TLMM_WORD(33, 0);
	pin_probe_io_push = TLMM_WORD(33, 4);
	print("pin probe: wrote 200 to pin 33, reads %x, io %x\n", pin_probe_cfg200, pin_probe_io_push);

	pin_probe_step = 6;
	TLMM_WORD(33, 0) = pin_probe_cfg[3];
	print("pin probe: pin 33 back to %x\n", TLMM_WORD(33, 0));

	pin_probe_step = 7;
	print("pin probe: 0f100000 reads %x, its next word %x\n",
	    TLMM_AT(0x0f100000UL), TLMM_AT(0x0f100004UL));
	pin_probe_step = 8;
	print("pin probe: done\n");
}

static void
print_pin_probe(void)
{
	print("\n== THE PIN CONTROLLER, ASKED FROM THE FIRMWARE ==\n");
	if (pin_probe_step == 0) {
		print(" never asked\n== END ==\n");
		return;
	}
	print(" cfg  23 %x 31 %x 32 %x 33 %x 34 %x\n",
	    pin_probe_cfg[0], pin_probe_cfg[1], pin_probe_cfg[2], pin_probe_cfg[3], pin_probe_cfg[4]);
	print(" io   23 %x 31 %x 32 %x 33 %x 34 %x\n",
	    pin_probe_io[0], pin_probe_io[1], pin_probe_io[2], pin_probe_io[3], pin_probe_io[4]);
	print(" intr 23 %x 31 %x 32 %x 33 %x 34 %x\n",
	    pin_probe_intr[0], pin_probe_intr[1], pin_probe_intr[2], pin_probe_intr[3], pin_probe_intr[4]);
	print(" wrote 3 -> %x; wrote 200 -> %x, io %x; last step %d\n",
	    pin_probe_cfg3, pin_probe_cfg200, pin_probe_io_push, pin_probe_step);
	print("== END ==\n");
}

#define READ_SYSREG(name) ({ uint64_t _v; __asm__ volatile ("mrs %0, " #name : "=r" (_v)); _v; })

/*
 * Write back and drop cached copies of a range. Required for memory the
 * kernel will touch with the MMU (and so the data cache) off: its early code
 * builds page tables that way, and a stale cached copy of those pages would
 * be what the table walker sees once caches are turned on again.
 */
static void
flush_dcache(uint64_t start, uint64_t end)
{
	uint64_t line = 4ULL << ((READ_SYSREG(CTR_EL0) >> 16) & 0xF);
	for (uint64_t p = start & ~(line - 1); p < end; p += line) {
		__asm__ volatile ("dc civac, %0" : : "r" (p));
	}
	__asm__ volatile ("dsb sy");
}

static void
clean_dcache(uint64_t start, uint64_t end)
{
	uint64_t line = 4ULL << ((READ_SYSREG(CTR_EL0) >> 16) & 0xF);
	for (uint64_t p = start & ~(line - 1); p < end; p += line) {
		__asm__ volatile ("dc cvac, %0" : : "r" (p));
	}
	__asm__ volatile ("dsb sy");
}

/*
 * Drop cached copies of a range WITHOUT writing them back. This is the one for a buffer a device wrote by DMA:
 * the firmware may have left the lines for it in the cache (zeroed at AllocatePages, say), and those copies are
 * stale -- cleaning them would put the stale data back over what the device wrote. On a phone whose firmware does
 * the block reads by DMA this is the difference between the kernel's header and a page of zeros.
 */
static void
invalidate_dcache(uint64_t start, uint64_t end)
{
	uint64_t line = 4ULL << ((READ_SYSREG(CTR_EL0) >> 16) & 0xF);
	for (uint64_t p = start & ~(line - 1); p < end; p += line) {
		__asm__ volatile ("dc ivac, %0" : : "r" (p));
	}
	__asm__ volatile ("dsb sy");
}

/*
 * What physical address does this firmware's MMU give a virtual one? PAR_EL1 bit 0 set means "no translation".
 * This matters because the hand-off is a jump made with the MMU OFF: from that point the program counter is a
 * physical address, so any code that keeps running (the loader's own) has to sit at the same address it is
 * linked at. If the firmware loaded the image somewhere else and mapped it, the first instruction fetch after
 * 'msr sctlr_el1' goes to the wrong place and the phone is simply gone -- no exception, no screen, nothing.
 */
static uint64_t
translate_va(uint64_t va)
{
	uint64_t par;

	__asm__ volatile ("at s1e1r, %1\n isb\n mrs %0, par_el1" : "=r" (par) : "r" (va) : "memory");
	return par;
}

/*
 * Does a write actually reach RAM? The hand-off turns the MMU and the caches off, and the kernel then reads its
 * own image, its boot_args and the return slot with the caches out of the picture. If write-back does not work
 * on this firmware, every one of those reads returns whatever was there before (zeros), and the kernel dies
 * without a word -- which is exactly what this phone does. One page: write, clean, invalidate, read back. The
 * read has to come from RAM, so the answer cannot be a cached one.
 */
static int
cache_writeback_selftest(void)
{
	static volatile uint64_t buf[64] __attribute__((aligned(4096)));
	uint64_t bad = 0;

	for (uint64_t i = 0; i < 64; i++) {
		buf[i] = 0x5A5A000000000000ULL + i * 0x0101010101010101ULL;
	}
	flush_dcache((uint64_t)(uintptr_t)buf, (uint64_t)(uintptr_t)buf + sizeof(buf));
	invalidate_dcache((uint64_t)(uintptr_t)buf, (uint64_t)(uintptr_t)buf + sizeof(buf));
	for (uint64_t i = 0; i < 64; i++) {
		if (buf[i] != 0x5A5A000000000000ULL + i * 0x0101010101010101ULL) {
			bad++;
		}
	}
	print("cache: line %d bytes (ctr %x), write, clean, invalidate, read back: %s (%d of 64 words wrong)\n",
	    (uint64_t)(4ULL << ((READ_SYSREG(CTR_EL0) >> 16) & 0xF)), READ_SYSREG(CTR_EL0), bad ? "FAILS" : "OK", bad);
	return bad == 0;
}

/* ------------------------------------------------------------------------ */
/* Log persistence: raw write to a GPT partition (phone only)               */

static efi_block_io *
find_log_partition(void)
{
	static const efi_guid part_guid = EFI_PARTITION_INFO_GUID;
	static const efi_guid blk_guid = EFI_BLOCK_IO_GUID;
	static const char16 want[] = LOG_PARTITION;
	efi_handle *handles;
	uint64_t count;

	if (EFI_ERROR(BS->locate_handle_buffer(ByProtocol, &part_guid, NULL, &count, &handles))) {
		return NULL;
	}
	for (uint64_t i = 0; i < count; i++) {
		efi_partition_info *info;
		efi_block_io *bio;
		int match = 1;

		if (EFI_ERROR(BS->handle_protocol(handles[i], &part_guid, (void **)&info)) || info->type != 2) {
			continue;
		}
		for (unsigned k = 0; k < sizeof(want) / sizeof(want[0]); k++) {
			if (info->name[k] != want[k]) {
				match = 0;
				break;
			}
		}
		if (match && !EFI_ERROR(BS->handle_protocol(handles[i], &blk_guid, (void **)&bio))) {
			/* (the handle array is pool memory the caller owns; this runs on every log write) */
			BS->free_pool(handles);
			return bio;
		}
	}
	BS->free_pool(handles);
	return NULL;
}

/*
 * The "staged" buffer holds the loader log followed by the kernel log of the
 * last run. It is what gets written to the log partition and what the host
 * fetches over USB (fastboot get_staged).
 */
/* aligned for any firmware's block I/O: U-Boot's wants a buffer aligned to the block size (media->io_align) */
static char out_buf[2 * 1024 * 1024] __attribute__((aligned(0x2000)));
/* the storage's reads for the kernel land here (block_poll), and nothing else may be put in it */
#define BLOCK_BUFFER_SIZE  (4u << 20)
static uint8_t block_buffer[BLOCK_BUFFER_SIZE] __attribute__((aligned(0x2000)));
/*
 * Where the log is read back to compare it (write_logs). Not block_buffer: that is the kernel's
 * mailbox buffer, and a read-back landing in it while the kernel runs on the other core would
 * overwrite data the kernel is still copying out of it.
 */
static uint8_t log_verify[sizeof(out_buf) + 8192] __attribute__((aligned(0x2000)));
static const char *staged_data = out_buf;   /* what "upload" sends: normally the log in out_buf */
static uint64_t staged_len;
/* ... or, instead of a buffer, a range of flash read as it is sent ("oem stagedump") */
static efi_block_io *staged_bio;
static uint64_t staged_lba;

static void
compose_logs(const char *klog, uint64_t klog_len)
{
	static const char sep[] = "\n== KERNEL LOG ==\n", end[] = "\n== END OF LOG ==\n";
	uint64_t n = log_len;

	staged_data = out_buf;
	staged_bio = NULL;              /* the log is what "upload" sends again */
	memset(out_buf, 0, sizeof(out_buf));
	memcpy(out_buf, log_buf, log_len);
	if (klog != NULL) {
		if (klog_len > sizeof(out_buf) - n - 8192) {
			klog_len = sizeof(out_buf) - n - 8192;
		}
		memcpy(out_buf + n, sep, sizeof(sep) - 1);
		n += sizeof(sep) - 1;
		memcpy(out_buf + n, klog, klog_len);
		n += klog_len;
		memcpy(out_buf + n, end, sizeof(end) - 1);
		n += sizeof(end) - 1;
	}
	staged_len = n;
}

static int hc_list_is_uefis(void);
static int hc_log_skips;                /* logs not written this run (said twice at most) */
static void hc_print_state(const char *when);
static void hc_take_back(const char *when);
static void echo_kernel_log_tail(const char *klog, uint64_t klog_len);
static void print_gpu_trace(const char *klog, uint64_t klog_len);

/* how much of the kernel's log the screen gets after a return: the end of it, where the reason is */
#define KLOG_TAIL           6000u
#define KLOG_LAST           1600u       /* and these, printed last of all: the bottom of the screen */

static void
write_logs(const char *klog, uint64_t klog_len)
{
	efi_block_io *bio = find_log_partition();

	compose_logs(klog, klog_len);
	if (bio == NULL) {
		/* No log partition (QEMU): echo the returned kernel log on the console instead. */
		if (klog != NULL) {
			print("\n== KERNEL LOG ==\n");
			for (uint64_t i = 0; i < klog_len; i++) {
				put_char(klog[i]);
			}
			print("\n== END OF LOG ==\n");
		}
		return;
	}
	uint64_t bs = bio->media->block_size;
	uint64_t len = (staged_len + 1 + bs - 1) / bs * bs;
	efi_status ws, rs = 0;
	int same = 0;

	/* only through UEFI's own transfer list (see hc_take_back) */
	if (!hc_list_is_uefis()) {
		if (hc_log_skips++ < 2) {
			hc_print_state("log not written");
			print("log: NOT WRITTEN to logdump: UEFI's transfer list is not the one in the controller\n");
		}
		compose_logs(klog, klog_len);
		echo_kernel_log_tail(klog, klog_len);
		return;
	}
	ws = bio->write_blocks(bio, bio->media->media_id, 0, len, out_buf);

	if (!EFI_ERROR(ws)) {
		bio->flush_blocks(bio);
		/*
		 * And read back: that the log is in the partition is what a run of the kernel's own UFS
		 * driver must leave possible (the controller is shared with this one). The line goes into
		 * the copy the host fetches over USB, not into the partition, which already has the rest.
		 */
		if (len <= sizeof(log_verify)) {
			rs = bio->read_blocks(bio, bio->media->media_id, 0, len, log_verify);
			flush_dcache((uint64_t)(uintptr_t)log_verify, (uint64_t)(uintptr_t)log_verify + len);
			same = !EFI_ERROR(rs) && memcmp(log_verify, out_buf, len) == 0;
		}
	}
	print("log: %d bytes written to logdump (%x), read back %s (%x)\n", len, ws,
	    EFI_ERROR(ws) ? "not tried" : same ? "the same" : "DIFFERENT", rs);
	compose_logs(klog, klog_len);
	/*
	 * The partition keeps the whole log, but nothing on a phone can read it back without a working Android
	 * on the other side: the screen is the only console there is. So the end of what the kernel said goes
	 * to the screen as well -- the last few kilobytes, where the reason for a stop usually is, and the
	 * loader's own lines above stay where they are.
	 */
	echo_kernel_log_tail(klog, klog_len);
}

/*
 * The last KLOG_TAIL bytes of the kernel's log, from the start of a line, on the console. The whole log
 * is already in the log partition and in the staged copy the host can fetch; this is for the screen.
 */
/* does the line [s, s+len) contain a word that matters for diagnosis? */
static int
line_has_keyword(const char *s, uint64_t len)
{
	static const char *keys[] = {
		"panic", "HK4", "BSD root", "root dev", "initproc",
		"mount", "Hello", "md0", "RAMDisk", "skipping",
		"ustacks:", "SpringBoard",
	};
	unsigned nk = sizeof(keys) / sizeof(keys[0]);

	for (unsigned k = 0; k < nk; k++) {
		uint64_t kl = str_len(keys[k]);
		if (kl == 0 || kl > len) {
			continue;
		}
		for (uint64_t i = 0; i + kl <= len; i++) {
			if (memcmp(s + i, keys[k], kl) == 0) {
				return 1;
			}
		}
	}
	return 0;
}

/* is this one of the processor probe's lines, "t <tid> <tid> ..." (loader_return.c, hk_tick_ms)? */
static int
line_is_tick_probe(const char *s, uint64_t len)
{
	if (len < 2 || s[0] != 't') {
		return 0;
	}
	for (uint64_t i = 1; i < len; i++) {
		unsigned char ch = (unsigned char)s[i];

		if (ch == '\r' || ch == ' ' || ch == '-' || (ch >= '0' && ch <= '9')) {
			continue;
		}
		return 0;
	}
	return 1;
}

/*
 * The end of the kernel's switch ring, after everything else: which thread took the processor. The
 * kernel records one entry per context switch (osfmk/arm64/pcb.c, called from machine_switch_context),
 * so the last entry is the thread that never gave the processor back -- the answer a stopped machine
 * cannot put in its own log.
 */
static void usb_ep_end_active(int dep);
static void print_last_switches(void);
static void print_procs(void);
static void print_who_was_running(void);
static void print_parked(void);
static void print_said(void);
static void collect_said(const char *klog, uint64_t klog_len);
static void collect_nums(const char *klog, uint64_t klog_len);
static void print_nums(void);
static void print_display(void);
static void print_kernel_log(void);
static void print_trace(void);
static void print_proclog(void);
static void print_last_words(void);
static void print_first_words(void);
static void print_launchd_said(void);
static void print_mount(void);
static void print_services(void);
static void print_filesystem(void);
static void print_syscalls(void);
static void print_procfail(void);
static void print_nudge(void);
static void print_gen(void);
static void print_starts(void);
static void print_clock(void);
static void print_disk(void);
static void print_syscnt(void);
static void put_span(const char *s, uint64_t from, uint64_t to);
static void print_thread_call(void);
static void print_where_the_time_went(void);
static int line_has(const char *s, uint64_t len, const char *needle);

/*
 * A thread's number means nothing on its own. The kernel leaves a table in its live block
 * (bsd/kern/kern_proc.c, osfmk/arm64/loader_return.c: hk_threads): every thread by id, with the name
 * of its process, filled once a second while the kernel still runs. This -- the only code that runs
 * while that kernel is standing still -- looks each number up in it.
 */
struct kernel_live;
struct kernel_thread_row;

static const struct kernel_thread_row *find_thread_row(const struct kernel_live *live, uint64_t slide, uint32_t tid);

/*
 * The kernel's own log, put in one straight span by print_kernel_log(): the newest part of it, in
 * the order it was written. It is kept once so that the stack block near its end can be printed
 * again at the bottom of the page, where a photograph of the glass will have it.
 */
static char kview[320 * 1024];
static uint32_t kview_len;
static uint64_t kview_from;
static int kview_has;

/*
 * Where the threads stand, last of all.
 *
 * The kernel takes the user stacks of the processes the boot arguments named, once, at a chosen
 * second, and leaves them in a block in its own image -- not in a log. Written to the log they were
 * tried three times and arrived garbled every time: the console ring is shared with every line
 * launchd prints, and the loader's copy of it is a head followed by a ring, so a block that
 * straddles the two is spliced mid-number. Read as a block there is nothing to splice.
 *
 * The page ends here, so the bottom of the glass -- the only part a photograph reliably has -- is
 * where the threads were standing when the kernel stopped.
 */
static void
print_stacks(void);

/* defined further down, beside print_stacks: the arguments this boot was given */
static void
print_arguments(void);

/* print_swaps: off the page now -- it counted log lines, and the driver's own counters are below */
static void
print_swaps(const char *log, uint64_t len) __attribute__((unused));

/* defined further down, beside print_last_words: what the kernel said about the persona calls */
static void
print_hk_notes(void);

/* defined further down, beside the panel: what its memory held when the kernel gave it back */
static void
sample_glass(void);

static void
print_glass(void);

static void
print_short_numbers(void);

static void
print_log_tail(const char *klog, uint64_t klog_len, unsigned want);

static void
print_key_procs(void);

static void
print_proclog_tail(unsigned want);
static void
print_spawn_counts(unsigned top);
static void
print_fail_short(void);

/* The time at the front of a log line ("t 1234.567890 ..."), as one number, or 0 if it has none. */
static uint64_t
line_time(const char *p, uint64_t len)
{
	uint64_t i, v = 0, us = 0;

	if (len < 8 || p[0] != 't' || p[1] != ' ') {
		return 0;
	}
	for (i = 2; i < len && p[i] >= '0' && p[i] <= '9'; i++) {
		v = v * 10 + (uint64_t) (p[i] - '0');
	}
	if (i >= len || p[i] != '.') {
		return 0;
	}
	for (i++, us = 0; i < len && p[i] >= '0' && p[i] <= '9' && us < 100000; i++) {
		us = us * 10 + (uint64_t) (p[i] - '0');
	}
	return v * 1000000 + us;
}

/*
 * Where the newest line begins.
 *
 * The log is a ring of fixed size, and it is full long before the kernel hands control back: the
 * byte at the end of the buffer is one written during the first lap, which is why every report so
 * far has ended with lines from the twenty-fifth second of a twenty-minute run. The newest line is
 * the one carrying the highest time, wherever the ring has left it.
 */
static uint64_t
newest_line(const char *klog, uint64_t klog_len)
{
	uint64_t best = 0, best_t = 0, ls = 0;

	for (uint64_t i = 0; i <= klog_len; i++) {
		if (i < klog_len && klog[i] != '\n') {
			continue;
		}
		uint64_t t = line_time(klog + ls, i - ls);

		if (t != 0 && t >= best_t) {
			best_t = t;
			best = ls;
		}
		ls = i + 1;
	}
	return best;
}

/*
 * The last few things a process wrote to fd 1 or 2, oldest first, taken from wherever they are in
 * the ring rather than from its end. Each line is cut to its last 150 characters: the prefix is
 * noise and the message is the part that says what stopped.
 */
static void
print_last_said(const char *klog, uint64_t klog_len, unsigned want)
{
	uint64_t off[8], ls = 0;
	unsigned have = 0, next = 0;

	if (want > 8) {
		want = 8;
	}
	for (uint64_t i = 0; i <= klog_len; i++) {
		if (i < klog_len && klog[i] != '\n') {
			continue;
		}
		if (i - ls > 8 && line_has(klog + ls, i - ls, "hk-say ")) {
			off[next] = ls;
			next = (next + 1) % want;
			if (have < want) {
				have++;
			}
		}
		ls = i + 1;
	}
	for (unsigned k = 0; k < have; k++) {
		uint64_t from = off[(next + want - have + k) % want], to;

		for (to = from; to < klog_len && klog[to] != '\n'; to++) {
		}
		if (to - from > 130) {
			from = to - 130;
		}
		for (uint64_t j = from; j < to; j++) {
			unsigned char ch = (unsigned char) klog[j];

			if (ch == '\t' || (ch >= 0x20 && ch < 0x7f)) {
				put_char(ch);
			}
		}
		put_char('\n');
	}
}

/*
 * The end of the console log, as it stands when the window closes.
 *
 * Until this boot the log was a buffer that filled in the first half-minute and never moved again,
 * whatever the length of the window, so its end was thirty seconds old and told nobody anything.
 * bsd/dev/arm/km.c now lets a kilobyte a second through and the buffer is nine hundred kilobytes, so
 * the whole window fits and the last lines are the last things the machine said. What a process
 * writes to fd 1 or 2 lands here even when its stderr goes nowhere, because the kernel copies it in
 * on the way past -- and that is the only place a process still speaks in this build.
 */
static void
print_log_tail(const char *klog, uint64_t klog_len, unsigned want)
{
	uint64_t off[10], ls = 0;
	unsigned have = 0, next = 0, total = 0, named = 0;

	if (want == 0) {
		want = 1;
	}
	if (want > 10) {
		want = 10;
	}
	print("\n== THE LAST %u LINES OF THE LOG ==\n", want);
	if (klog == NULL || klog_len < 16) {
		print(" the log is empty\n== END ==\n");
		return;
	}
	for (uint64_t i = 0; i <= klog_len; i++) {
		if (i < klog_len && klog[i] != '\n') {
			continue;
		}
		if (i > ls) {
			total++;
			if (line_has(klog + ls, i - ls, "SpringBoard")) {
				named++;
			}
			off[next] = ls;
			next = (next + 1) % want;
			if (have < want) {
				have++;
			}
		}
		ls = i + 1;
	}
	print(" %u lines in all; %u of them name SpringBoard\n", total, named);
	for (unsigned k = 0; k < have; k++) {
		uint64_t from = off[(next + want - have + k) % want], to;

		for (to = from; to < klog_len && klog[to] != '\n'; to++) {
		}
		if (to - from > 94) {
			from = to - 94;
		}
		for (uint64_t j = from; j < to; j++) {
			unsigned char ch = (unsigned char) klog[j];

			if (ch == '\t' || (ch >= 0x20 && ch < 0x7f)) {
				put_char(ch);
			}
		}
		put_char('\n');
	}
}

/*
 * What the process that should have taken the glass actually said. The end of the log is
 * the addresses of a stackshot that failed; a process that stopped talking minutes ago
 * is nowhere near it. These lines come out of the whole ring instead: the last things that
 * name SpringBoard, and the last things any other process wrote to fd 1 or 2.
 */
static void
print_log_lines(const char *klog, uint64_t klog_len, const uint64_t *off,
    unsigned ring, unsigned have, unsigned next, unsigned head_only)
{
	for (unsigned k = 0; k < have; k++) {
		uint64_t from = off[(next + ring - have + k) % ring], to;
		uint64_t skip_to = 0;

		for (to = from; to < klog_len && klog[to] != '\n'; to++) {
		}
		if (head_only) {
			if (to - from > 94) {
				to = from + 94;
			}
		} else if (to - from > 94) {
			skip_to = to - 53;
		}
		for (uint64_t j = from; j < to; j++) {
			unsigned char ch = (unsigned char) klog[j];

			if (skip_to && j == from + 40) {
				put_char('~');
				j = skip_to - 1;
				continue;
			}
			if (ch == '\t' || (ch >= 0x20 && ch < 0x7f)) {
				put_char(ch);
			}
		}
		put_char('\n');
	}
}

static void
print_said_digest(const char *klog, uint64_t klog_len, unsigned want)
{
	uint64_t sb_off[10], ot_off[4], bad_off[6], ls = 0;
	uint64_t med_off[6], bb_off[4], per_off[4], hk_off[6];
	unsigned sb_have = 0, sb_next = 0, ot_have = 0, ot_next = 0;
	unsigned bad_have = 0, bad_next = 0;
	unsigned med_have = 0, med_next = 0, bb_have = 0, bb_next = 0;
	unsigned per_have = 0, per_next = 0, hk_have = 0, hk_next = 0;
	unsigned ndyld = 0, nper = 0, nerr = 0, nnocs = 0, nabort = 0, nproxy = 0;
	unsigned nsvc = 0;
	unsigned total = 0, nsb = 0, nbb = 0, nmed = 0, nsay = 0;

	if (want == 0) {
		want = 1;
	}
	if (want > 10) {
		want = 10;
	}
	print("\n== WHAT SPRINGBOARD SAID ==\n");
	if (klog == NULL || klog_len < 16) {
		print(" the log is empty\n");
		return;
	}
	for (uint64_t i = 0; i <= klog_len; i++) {
		uint64_t len;
		int sb, say, bad;

		if (i < klog_len && klog[i] != '\n') {
			continue;
		}
		len = i - ls;
		if (len > 0) {
			total++;
			/* ustacks_say() writes "ustacks: SpringBoard(8) ..." twice a sample; those are
		 * the sampler talking about SpringBoard, not SpringBoard talking. */
		sb = line_has(klog + ls, len, "SpringBoard") &&
		    !line_has(klog + ls, len, "ustacks:");
			say = line_has(klog + ls, len, "hk-say ");
			bad = line_has(klog + ls, len, "dyld")
			    || line_has(klog + ls, len, "Library not loaded")
			    || line_has(klog + ls, len, "Symbol not found")
			    || line_has(klog + ls, len, "crash")
			    || line_has(klog + ls, len, "abort")
			    || line_has(klog + ls, len, "Exception")
			    || line_has(klog + ls, len, "exited")
			    || line_has(klog + ls, len, "killed")
			    || line_has(klog + ls, len, "failed to")
			    || line_has(klog + ls, len, "denied")
			    || line_has(klog + ls, len, "not found")
			    || line_has(klog + ls, len, "refused")
			    || line_has(klog + ls, len, "timed out");
			if (line_has(klog + ls, len, "escape CPU monitor")
			    || line_has(klog + ls, len, "stackshot")
			    || line_has(klog + ls, len, "failed to halt")
			    || line_has(klog + ls, len, "halt not supported")
			    || line_has(klog + ls, len, "Debugger synchronization")
			    || line_has(klog + ls, len, "debugger synchronization")
			    || line_has(klog + ls, len, "service has crashed")
			    || line_has(klog + ls, len, "service state:")
			    || line_has(klog + ls, len, "service exited due to")) {
				bad = 0;
			}
			if (line_has(klog + ls, len, "service has crashed")
			    || line_has(klog + ls, len, "service state: exit")
			    || line_has(klog + ls, len, "service exited due to")) {
				nsvc++;
			}
			if (bad) {
				bad_off[bad_next] = ls;
				bad_next = (bad_next + 1) % 6;
				if (bad_have < 6) {
					bad_have++;
				}
			}
			if (line_has(klog + ls, len, "mediaserverd")) {
				med_off[med_next] = ls;
				med_next = (med_next + 1) % 3;
				if (med_have < 3) {
					med_have++;
				}
			}
			if (line_has(klog + ls, len, "persona") || line_has(klog + ls, len, "PERSONA")) {
				per_off[per_next] = ls;
				per_next = (per_next + 1) % 3;
				if (per_have < 3) {
					per_have++;
				}
			}
			if (line_has(klog + ls, len, "backboardd")) {
				bb_off[bb_next] = ls;
				bb_next = (bb_next + 1) % 3;
				if (bb_have < 3) {
					bb_have++;
				}
			}
			if (line_has(klog + ls, len, "dyld")) {
				ndyld++;
			}
			if (line_has(klog + ls, len, "persona") || line_has(klog + ls, len, "PERSONA")) {
				nper++;
			}
			if (line_has(klog + ls, len, "error") || line_has(klog + ls, len, "Error")) {
				nerr++;
			}
			if (line_has(klog + ls, len, "not code signed")) {
				nnocs++;
			}
			if (line_has(klog + ls, len, "userabort:")) {
				nabort++;
			}
			if (line_has(klog + ls, len, "hk: persona ")) {
				nproxy++;
				hk_off[hk_next] = ls;
				hk_next = (hk_next + 1) % 5;
				if (hk_have < 5) {
					hk_have++;
				}
			}
			if (sb) {
				nsb++;
			}
			if (line_has(klog + ls, len, "backboardd")) {
				nbb++;
			}
			if (line_has(klog + ls, len, "mediaserverd")) {
				nmed++;
			}
			if (say) {
				nsay++;
			}
			if (sb) {
				sb_off[sb_next] = ls;
				sb_next = (sb_next + 1) % want;
				if (sb_have < want) {
					sb_have++;
				}
			} else if (say) {
				ot_off[ot_next] = ls;
				ot_next = (ot_next + 1) % 2;
				if (ot_have < 2) {
					ot_have++;
				}
			}
		}
		ls = i + 1;
	}
	print(" %u lines; %u SpringBoard, %u backboardd, %u mediaserverd, %u by processes\n",
	    total, nsb, nbb, nmed, nsay);
	print(" %u dyld %u persona %u err %u noCS %u abort %u proxy %u svcdeath lines\n",
	    ndyld, nper, nerr, nnocs, nabort, nproxy, nsvc);
	/* The three SpringBoard quotations are the same three lines every boot (ps(29) fd1,
	 * launchd "Job state = running" at t~29s, Boot args). Those three lines go to the
	 * failure counters instead; the digest above still counts every SpringBoard line. */
	(void)sb_have; (void)sb_next;
	/* The persona and mediaserverd trails were both ruled out; their ten lines now belong
	 * to the kernel's own spawn/exec/exit ring, which names the service xpcproxy keeps
	 * being made for. The counters are still kept above for the digest's first two lines. */
	(void)med_have; (void)med_next; (void)hk_have; (void)hk_next;
	(void)per_have; (void)per_next; (void)ot_have; (void)ot_next;
	/* The console's last six "bad" lines were all t>110s side-branch aborts; that section
	 * is gone from the short page. The kernel's own failure counters now carry the errno. */
	(void)bad_have; (void)bad_next;
}

/*
 * Why the same jobs keep being started again.
 *
 * The failure counters turned out to hold no fault at all: every ENOENT is a path dyld tries
 * on its way to a library, ProfilesDisclosures.plist is absent from the factory rootfs too
 * (FeatureFlags only writes it when a configuration profile is installed), and gettid()
 * answers ESRCH by design when a thread has no override identity -- that is what the 9123
 * "e3" calls were. No EPERM, no ENOPOLICY, no AMFI refusal exists anywhere in top five.
 * So the ENOENT storm is an *effect* of services restarting, not their cause.
 *
 * What has never been printed is what launchd actually said when it decided to start a job
 * over, nor the first errors of the boot -- every earlier page showed the LAST bad lines,
 * all of them t>110s side branches. SpringBoard went quiet at t~29s, so the first errors
 * are the ones that matter. Three short trails, read straight out of the whole ring.
 */
static void
print_why_jobs_came_back(const char *klog, uint64_t klog_len)
{
	uint64_t early[3], svc[3], med[3], ls = 0;
	unsigned ne = 0, ns = 0, nm = 0, med_next = 0;

	print("\n== WHY THE JOBS KEPT COMING BACK ==\n");
	if (klog == NULL || klog_len < 16) {
		print(" the log is empty\n");
		return;
	}
	for (uint64_t i = 0; i <= klog_len; i++) {
		uint64_t len;
		int is_svc, is_med, is_err;

		if (i < klog_len && klog[i] != '\n') {
			continue;
		}
		len = i - ls;
		if (len > 0) {
			is_svc = line_has(klog + ls, len, "service has crashed")
			    || line_has(klog + ls, len, "service exited due to")
			    || line_has(klog + ls, len, "service state: exit");
			is_med = line_has(klog + ls, len, "mediaserverd");
			is_err = line_has(klog + ls, len, "error")
			    || line_has(klog + ls, len, "Error")
			    || line_has(klog + ls, len, "abort")
			    || line_has(klog + ls, len, "Exception");
			/* the FIRST deaths, not the last: SpringBoard went quiet at t~29s */
			if (is_svc && ns < 3) {
				svc[ns++] = ls;
			}
			if (is_med && (is_err || is_svc)) {
				med[med_next] = ls;
				med_next = (med_next + 1) % 3;
				if (nm < 3) {
					nm++;
				}
			}
			/* first, not last: SpringBoard stopped talking at t~29s */
			if (is_err && ne < 3) {
				early[ne++] = ls;
			}
		}
		ls = i + 1;
	}
	print(" -- the first errors of this boot --\n");
	print_log_lines(klog, klog_len, early, 3, ne, ne, 0);
	print(" -- what launchd said when a job died --\n");
	print_log_lines(klog, klog_len, svc, 3, ns, ns, 0);
	print(" -- what mediaserverd said on its way out --\n");
	print_log_lines(klog, klog_len, med, 3, nm, med_next, 0);
}

static void
echo_kernel_log_tail(const char *klog, uint64_t klog_len)
{
	uint64_t from;

	if (klog == NULL || klog_len == 0) {
		return;
	}
	if (short_report) {
		/*
		 * The page a photograph gets, and nothing else: who is parked, when each process of the boot
		 * last had a processor, where the threads of the two that draw are standing, what keeps being
		 * started, and the two numbers counted in hardware. Every one of these is read out of the
		 * kernel's memory; none of them comes through the log, which went quiet at the hundred and
		 * thirteenth second and would have been quoted by now as if it were the last word.
		 */
		print_parked();
		print_key_procs();
		print_stacks();
		print_spawn_counts(2);
		print_proclog_tail(4);
		print_why_jobs_came_back(klog, klog_len);
		print_short_numbers();
		print_said_digest(klog, klog_len, 3);
		print_gpu_trace(klog, klog_len);
		print("\n== END ==\n");
		return;
	}
	/* (the panel still holds the kernel's last frame: nothing has been written over it yet) */
	sample_glass();
	collect_said(klog, klog_len);
	collect_nums(klog, klog_len);
	from = klog_len > KLOG_TAIL ? klog_len - KLOG_TAIL : 0;

	if (from != 0) {
		while (from < klog_len && klog[from - 1] != '\n') {
			from++;
		}
	}
	print("\n== THE KERNEL'S LOG, LAST %d BYTES ==\n", klog_len - from);
	for (uint64_t i = from; i < klog_len; i++) {
		unsigned char ch = (unsigned char)klog[i];
		if (ch == '\n' || ch == '\r' || ch == '\t' || (ch >= 0x20 && ch < 0x7f)) {
			put_char(ch);
		}
	}
	print("\n== END OF THE KERNEL'S LOG ==\n");

	/* KEY LINES: the diagnostic lines, re-printed clearly. The tail above can be buried under the
	 * panic backtrace / stackshot bytes the kernel printed straight to the screen, so pull out just
	 * the lines that say why it stopped. */
	print("\n== KEY LINES ==\n");
	for (uint64_t ls = 0, i = 0; i <= klog_len; i++) {
		if (i < klog_len && klog[i] != '\n') {
			continue;
		}
		uint64_t len = i - ls;
		if (len > 0 && len < 512 && line_has_keyword(klog + ls, len)) {
			print(">>> ");
			for (uint64_t j = ls; j < i; j++) {
				unsigned char ch = (unsigned char)klog[j];
				if (ch == '\t' || (ch >= 0x20 && ch < 0x7f)) {
					put_char(ch);
				}
			}
			put_char('\n');
		}
		ls = i + 1;
	}
	print("== END OF KEY LINES ==\n");

	/*
	 * And the last lines once more, last of all: what the machine was doing when it stopped ends up at
	 * the bottom of the screen, where a photograph of the phone can have it. The tail above is hidden
	 * under the key lines by the time they are printed.
	 */
	{
		uint64_t last = klog_len > KLOG_LAST ? klog_len - KLOG_LAST : 0;

		if (last != 0) {
			while (last < klog_len && klog[last - 1] != '\n') {
				last++;
			}
		}
		print("\n== THE LAST %d BYTES ==\n", klog_len - last);
		for (uint64_t i = last; i < klog_len; i++) {
			unsigned char ch = (unsigned char)klog[i];

			if (ch == '\n' || ch == '\r' || ch == '\t' || (ch >= 0x20 && ch < 0x7f)) {
				put_char(ch);
			}
		}
		print("\n== END OF EVERYTHING ==\n");
	}

	/*
	 * And the processor probe's own lines, after everything else: the kernel's hk_tick_ms writes one
	 * short line, "t <tid> <tid> ...", every interval, saying which thread each processor was running.
	 * The last of those lines names the thread that did not give the processor back. They are filtered
	 * out here because in the tail above they are lost among the long service lines launchd prints
	 * dozens of times a second -- and they are the whole reason that run was made.
	 */
	{
		uint64_t offs[12], lens[12], count = 0;

		for (uint64_t i = 0; i < klog_len;) {
			uint64_t e = i;

			while (e < klog_len && klog[e] != '\n') {
				e++;
			}
			if (line_is_tick_probe(klog + i, e - i)) {
				offs[count % 12] = i;
				lens[count % 12] = e - i;
				count++;
			}
			i = e + 1;
		}
		uint64_t show = count < 12 ? count : 12;

		print("\n== CPU PROBE, LAST %d LINES ==\n", show);
		for (uint64_t k = count - show; k < count; k++) {
			uint64_t i = offs[k % 12], len = lens[k % 12];

			for (uint64_t j = 0; j < len; j++) {
				unsigned char ch = (unsigned char)klog[i + j];

				if (ch == '\t' || (ch >= 0x20 && ch < 0x7f)) {
					put_char(ch);
				}
			}
			put_char('\n');
		}
		print("== END OF CPU PROBE ==\n");
	}

	/* And what the kernel's own scheduler says it did last: the thread that did not come back. */
	print_last_switches();

	/* Then who was alive: the process that should be there and is not says where the boot stopped. */
	print_procs();


	/* And what the kernel itself wrote down: every stack it took, and why it stopped. */
	print_services();
	print_kernel_log();
	print_nudge();
	print_gen();
	print_starts();
	print_clock();
	(void)print_filesystem;         /* it answered: both mounts take a write, and the tree is there */
	(void)print_thread_call;        /* and the call out is not where the boot stopped */

	/* And how it spent its last moments: four counts it kept itself. */
	print_where_the_time_went();

	/* And who it was spending them on: same question as the top of the page, but this is the
	 * part of the glass a photograph keeps. */
	print_who_was_running();

	/* (the count of what each process asked the kernel for is printed at the bottom of the page,
	 * where a photograph reaches it: a thread that never yields shows up there as one call with an
	 * enormous count, and the number names the loop) */

	/* And which names one of them was after, in the order it asked for them. */
	print_trace();

	/* And whether the boot has by now made the two things SpringBoard waits for. */
	print_disk();
	print_mount();

	/* And their own words, which is what this part of the glass used to be for. */

	/*
	 * The bottom of the glass holds three things now, because three is what a boot that never
	 * finishes has to say for itself: what it kept being started for, every call that came back with
	 * an error and how often, and the only question a count cannot answer -- which path, asked by
	 * whom. All three were being printed forty lines too high for any photograph to reach them,
	 * which is why four boots were read without them.
	 */
	print_proclog();

	/*
	 * And where each thread of the watched processes was standing when the kernel stopped: one line
	 * each, the call by name. This section was written three rounds ago and then dropped from the
	 * page -- the addresses it used to carry were unreadable off a photograph, and without symbols
	 * they were unreadable anyway. The name of the call is neither.
	 */
	/*
	 * The last page holds three answers and nothing else, because the glass keeps only the last of
	 * what is printed and these are the three a boot that never finishes has to give:
	 *
	 *   WHERE THE THREADS STAND -- one line per watched thread, and the call it is standing in.
	 *   WHAT THEY ASKED THE KERNEL FOR -- the same question as a count. A thread that never yields
	 *       is looping on one call, and that call's count is enormous; a thread that yielded and
	 *       never came back has a count of one, and the name says which call it never left.
	 *   WHO IS PARKED -- whose threads are in an interruptible wait and whose are not.
	 */
	print_parked();
	print_said();
	print_nums();
}

static void
flush_log(void)
{
	write_logs(NULL, 0);
}

/* ------------------------------------------------------------------------ */
/* Apple device tree writer                                                 */
/*                                                                          */
/* node := u32 nProperties, u32 nChildren, props[], children[]              */
/* prop := char name[32], u32 length, value padded to 4 bytes               */

struct dt_writer {
	uint8_t *base, *cur;
	uint8_t *end;         /* the first byte after the room reserved for the tree */
	int overflow;         /* something did not fit: nothing more is written, run_kernel refuses the tree */
	uint32_t scratch[2];  /* the counts of a node that was not written (after an overflow) */
	uint32_t *counts[16]; /* [depth] -> {nProperties, nChildren} of the open node */
	int depth;
};

static void
dt_prop(struct dt_writer *w, const char *name, const void *data, uint32_t len)
{
	uint64_t padded = ((uint64_t)len + 3) & ~3ULL;

	/*
	 * Not past the room reserved for the tree (boot_args follows it), and not a name longer than the
	 * 32-byte field: either would overwrite what is next to it with no message.
	 */
	if (w->overflow || str_len(name) > 32 ||(uint64_t)(w->end - w->cur) < 36 + padded) {
		w->overflow = 1;
		return;
	}
	memset(w->cur, 0, 32);
	memcpy(w->cur, name, str_len(name));
	*(uint32_t *)(w->cur + 32) = len;
	memset(w->cur + 36, 0, (size_t)padded);
	memcpy(w->cur + 36, data, len);
	w->cur += 36 + padded;
	w->counts[w->depth - 1][0]++;
}

static void
dt_prop_str(struct dt_writer *w, const char *name, const char *value)
{
	dt_prop(w, name, value, (uint32_t)str_len(value) + 1);
}

static void
dt_prop_u32(struct dt_writer *w, const char *name, uint32_t value)
{
	dt_prop(w, name, &value, sizeof(value));
}

static void
dt_prop_u64(struct dt_writer *w, const char *name, uint64_t value)
{
	dt_prop(w, name, &value, sizeof(value));
}

/* Seconds since 1970 by the firmware's real-time clock, or 0 when it has none or it is not set. */
static uint64_t
firmware_epoch(void)
{
	static const uint16_t before_month[12] = { 0, 31, 59, 90, 120, 151, 181, 212, 243, 273, 304, 334 };
	struct efi_time t;
	uint64_t days;

	if (ST->rt == NULL || ST->rt->get_time == NULL || EFI_ERROR(ST->rt->get_time(&t, NULL)) ||
	    t.year < 2024 || t.year > 2099 || t.month < 1 || t.month > 12) {
		return 0;
	}
	days = (uint64_t)(t.year - 1970) * 365 + (t.year - 1969) / 4 + before_month[t.month - 1] + (t.day - 1);
	if (t.month > 2 && t.year % 4 == 0) {
		days++;
	}
	uint64_t secs = days * 86400 + (uint64_t)t.hour * 3600 + (uint64_t)t.minute * 60 + t.second;
	if (t.timezone != 0x7FF) {
		secs += (int64_t)t.timezone * 60;       /* local time = UTC - timezone */
	}
	return secs;
}

/* A string in a field of fixed size, the rest zeros. */
static void
dt_prop_padded(struct dt_writer *w, const char *name, const char *value, uint32_t size)
{
	uint8_t field[64];

	memset(field, 0, sizeof(field));
	memcpy(field, value, str_len(value));
	dt_prop(w, name, field, size);
}

/*
 * Properties copied from the iPhone's device tree (identity.h), but one: the iPhone X's display is a
 * wide-gamut one ("artwork-display-gamut" P3), and with it Darwin takes the screen for one that shows
 * extended colour (MobileGestalt's HasExtendedColorDisplay): WebKit then draws a page's tiles into
 * surfaces of ten bits a colour ('w30r', 'b3a8'), which neither the kernel's surfaces nor the window
 * server's renderer here do (eight bits, BGRA), and every page comes out black. Here the screen is
 * what the framebuffer is: sRGB.
 */
static int gamut_p3;    /* boot-arg gamut=p3 (a test): the iPhone's own "P3" left in place */

static void
dt_identity(struct dt_writer *w, const struct identity_prop *props, uint32_t count, const unsigned char *data)
{
	for (uint32_t i = 0; i < count; i++) {
		if (str_eq(props[i].name, "artwork-display-gamut") && !gamut_p3) {
			dt_prop(w, props[i].name, "sRGB", 5);
			continue;
		}
		dt_prop(w, props[i].name, data + props[i].offset, props[i].length);
	}
}

/* One property of those copied from the iPhone's device tree, by name. */
static void
dt_identity_one(struct dt_writer *w, const struct identity_prop *props, uint32_t count, const unsigned char *data, const char *name)
{
	for (uint32_t i = 0; i < count; i++) {
		if (str_eq(props[i].name, name)) {
			dt_prop(w, props[i].name, data + props[i].offset, props[i].length);
		}
	}
}

static void
dt_begin(struct dt_writer *w, const char *name)
{
	if (w->depth > 0) {
		w->counts[w->depth - 1][1]++;
	}
	if (w->overflow || (uint64_t)(w->end - w->cur) < 8) {
		/* no room: the node is not written, the depth is kept so that dt_end still pairs with it */
		w->overflow = 1;
		w->counts[w->depth++] = w->scratch;
		return;
	}
	w->counts[w->depth++] = (uint32_t *)w->cur;
	memset(w->cur, 0, 8);
	w->cur += 8;
	dt_prop_str(w, "name", name);
}

static void
dt_end(struct dt_writer *w)
{
	w->depth--;
}

/* ------------------------------------------------------------------------ */
/* Platform description                                                     */

struct platform {
	const char *name;
	uint64_t io_base, io_size;       /* one window covering the SoC peripherals */
	uint64_t gic_dist, gic_redist;   /* GICv3 */
	uint64_t uart;                   /* PL011, 0 if none */
	int psci_hvc;                    /* the firmware's power interface is called with HVC, not SMC */
	int log_other_cpu;               /* keep notes in the log partition while a kernel starts on another core */
	int cores;                       /* at most this many processor cores, numbered from 0 ... */
	int core_shift;                  /* ... in this bit of MPIDR: the phone numbers them in the second affinity field */
	uint32_t timeout_scale;          /* a kernel on several cores gets this much longer to wait for a lock, 0: as it is */
	uint32_t small_cores;            /* a bit for each of the slower cores, by number: "small-core" in the device tree */
};

static const struct platform platform_qemu_virt = {
	.name = "qemu-virt", .io_base = 0x08000000, .io_size = 0x08000000,
	.gic_dist = 0x08000000, .gic_redist = 0x080A0000, .uart = 0x09000000, .psci_hvc = 1,
	.cores = 8, .core_shift = 0,
	/*
	 * QEMU's emulated cores stop each other all the time (every flush of a page from all the
	 * TLBs is a rendezvous of all its CPU threads), and the kernel's patience with a spin lock
	 * is that of real hardware: an eighth of a second by a 24 MHz clock, a twentieth here.
	 */
	.timeout_scale = 20,
};

static const struct platform platform_redwood = {
	/* io_base must be non-zero: XNU treats a zero SoC base as "no SoC" and skips clock setup. */
	.name = "redwood", .io_base = 0x00400000, .io_size = 0x3FC00000,
	.gic_dist = 0x17A00000, .gic_redist = 0x17A60000, .uart = 0, .log_other_cpu = 1,
	.cores = 8, .core_shift = 8,
	/*
	 * Cores 0-3 are Cortex-A55s (1.8 GHz at most), 4-7 Cortex-A78s (2.4 GHz): a big one is about
	 * 2.5 times as fast. The kernel uses the small ones only when the big ones are all busy
	 * (XNU's machine_routines.c, ml_choose_slow_core_partners()).
	 */
	.small_cores = 0x0f,
};

/* ------------------------------------------------------------------------ */

static void
reboot(void)
{
	hc_take_back("before the reset");
	flush_log();
	ST->rt->reset_system(0 /* EfiResetCold */, 0, 0, NULL);
	for (;;) {
	}
}

/*
 * Return-from-kernel support.
 *
 * Boot services are never exited: UEFI stays resident outside XNU's memory
 * window. loader_save_ctx() records the UEFI execution environment and
 * returns 0. When the kernel is done it jumps to loader_return_stub (mapped
 * 1:1 or with the MMU off) with x0 = PA of its log, x1 = length, x2 = reason
 * (0 = orderly, 1 = early exception, then x3..x7 = ESR, ELR, FAR, LR, SP).
 * The stub switches the MMU off, reinstates the saved environment and makes
 * loader_save_ctx() return a second time, with 1.
 *
 * The EL1 physical timer (CNTP_*) is deliberately left alone: the Qualcomm
 * hypervisor traps it. The CTX_CNTP_* slots are unused.
 */
enum {
	CTX_TTBR0, CTX_TCR, CTX_MAIR, CTX_SCTLR, CTX_VBAR, CTX_CPACR, CTX_SP, CTX_SPSEL, CTX_DAIF,
	CTX_CNTV_CTL, CTX_CNTV_CVAL, CTX_CNTP_CTL, CTX_CNTP_CVAL, CTX_CNTKCTL,
	CTX_X18, CTX_X19, /* ... x30 */
	CTX_LOG_PA = CTX_X19 + 12, CTX_LOG_LEN, CTX_REASON, CTX_ESR, CTX_ELR, CTX_FAR, CTX_LR, CTX_KSP,
	CTX_TPIDR_EL1, CTX_TPIDR_EL0, CTX_TPIDRRO_EL0, CTX_SP_EL0, CTX_CONTEXTIDR, CTX_MDSCR, CTX_FPCR, CTX_FPSR,
	CTX_ICC_PMR, CTX_ICC_IGRPEN1, CTX_ICC_BPR1, CTX_COUNT
};
uint64_t loader_ctx[CTX_COUNT];
int loader_save_ctx(void);
void loader_return_stub(void);

__asm__ (
        ".text\n"
        ".balign 64\n"
        ".globl loader_save_ctx\n"
        "loader_save_ctx:\n"
        "  adrp x10, loader_ctx\n"
        "  add  x10, x10, :lo12:loader_ctx\n"
        "  mrs x9, ttbr0_el1\n   str x9, [x10, #0]\n"
        "  mrs x9, tcr_el1\n     str x9, [x10, #8]\n"
        "  mrs x9, mair_el1\n    str x9, [x10, #16]\n"
        "  mrs x9, sctlr_el1\n   str x9, [x10, #24]\n"
        "  mrs x9, vbar_el1\n    str x9, [x10, #32]\n"
        "  mrs x9, cpacr_el1\n   str x9, [x10, #40]\n"
        "  mov x9, sp\n          str x9, [x10, #48]\n"
        "  mrs x9, spsel\n       str x9, [x10, #56]\n"
        "  mrs x9, daif\n        str x9, [x10, #64]\n"
        "  mrs x9, cntv_ctl_el0\n  str x9, [x10, #72]\n"
        "  mrs x9, cntv_cval_el0\n str x9, [x10, #80]\n"
        "  mrs x9, cntkctl_el1\n   str x9, [x10, #104]\n"
        /* Qualcomm's UEFI has its own thread scheduler and keeps its current-thread
         * pointer in TPIDR_EL1; the kernel overwrites it, so it must come back intact. */
        "  mrs x9, tpidr_el1\n     str x9, [x10, #280]\n"
        "  mrs x9, tpidr_el0\n     str x9, [x10, #288]\n"
        "  mrs x9, tpidrro_el0\n   str x9, [x10, #296]\n"
        "  mrs x9, contextidr_el1\n str x9, [x10, #312]\n"
        "  mrs x9, mdscr_el1\n     str x9, [x10, #320]\n"
        "  mrs x9, s3_3_c4_c4_0\n          str x9, [x10, #328]\n"
        "  mrs x9, s3_3_c4_c4_1\n          str x9, [x10, #336]\n"
        /* GICv3 CPU interface: the kernel reprograms it for its own interrupts */
        "  mrs x9, icc_pmr_el1\n     str x9, [x10, #344]\n"
        "  mrs x9, icc_igrpen1_el1\n str x9, [x10, #352]\n"
        "  mrs x9, icc_bpr1_el1\n    str x9, [x10, #360]\n"
        "  mrs x9, spsel\n"
        "  cbz x9, 1f\n"                  /* SP_EL0 is only accessible while running on SP_EL1 */
        "  mrs x9, sp_el0\n        str x9, [x10, #304]\n"
        "1:\n"
        "  str x18, [x10, #112]\n"
        "  stp x19, x20, [x10, #120]\n"
        "  stp x21, x22, [x10, #136]\n"
        "  stp x23, x24, [x10, #152]\n"
        "  stp x25, x26, [x10, #168]\n"
        "  stp x27, x28, [x10, #184]\n"
        "  stp x29, x30, [x10, #200]\n"
        "  mov x0, #0\n"
        "  ret\n"
        ".balign 64\n"
        ".globl loader_return_stub\n"
        "loader_return_stub:\n"
        "  msr daifset, #0xf\n"
        /* PSTATE bits the kernel may have left set. PAN in particular is fatal:
         * UEFI maps its memory as EL0-accessible, so with PAN every data access
         * (including the exception handler's own stack push) faults. */
        "  .inst 0xd500409f\n"          /* msr PAN, #0 */
        "  .inst 0xd500407f\n"          /* msr UAO, #0 */
        "  mrs x9, sctlr_el1\n"
        "  bic x9, x9, #0x1\n"
        "  bic x9, x9, #0x4\n"
        "  bic x9, x9, #0x1000\n"
        "  msr sctlr_el1, x9\n"
        "  isb\n"
        "  adrp x10, loader_ctx\n"
        "  add  x10, x10, :lo12:loader_ctx\n"
        "  ldr x9, [x10, #0]\n   msr ttbr0_el1, x9\n"
        "  ldr x9, [x10, #8]\n   msr tcr_el1, x9\n"
        "  ldr x9, [x10, #16]\n  msr mair_el1, x9\n"
        "  ldr x9, [x10, #32]\n  msr vbar_el1, x9\n"
        "  ldr x9, [x10, #40]\n  msr cpacr_el1, x9\n"
        "  isb\n"
        "  tlbi vmalle1\n"
        "  dsb sy\n"
        "  ic iallu\n"
        "  isb\n"
        "  ldr x9, [x10, #24]\n  msr sctlr_el1, x9\n"
        "  isb\n"
        "  ldr x9, [x10, #56]\n"
        "  cbz x9, 1f\n"
        "  msr spsel, #1\n"
        "  ldr x9, [x10, #304]\n msr sp_el0, x9\n"
        "  b 2f\n"
        "1:\n"
        "  msr spsel, #0\n"
        "2:\n"
        "  ldr x9, [x10, #48]\n  mov sp, x9\n"
        "  ldr x9, [x10, #280]\n msr tpidr_el1, x9\n"
        "  ldr x9, [x10, #288]\n msr tpidr_el0, x9\n"
        "  ldr x9, [x10, #296]\n msr tpidrro_el0, x9\n"
        "  ldr x9, [x10, #312]\n msr contextidr_el1, x9\n"
        "  ldr x9, [x10, #320]\n msr mdscr_el1, x9\n"
        "  ldr x9, [x10, #344]\n msr icc_pmr_el1, x9\n"
        "  ldr x9, [x10, #360]\n msr icc_bpr1_el1, x9\n"
        "  ldr x9, [x10, #352]\n msr icc_igrpen1_el1, x9\n"
        "  ldr x9, [x10, #328]\n msr s3_3_c4_c4_0, x9\n"
        "  ldr x9, [x10, #336]\n msr s3_3_c4_c4_1, x9\n"
        "  ldr x9, [x10, #104]\n msr cntkctl_el1, x9\n"
        "  ldr x9, [x10, #80]\n  msr cntv_cval_el0, x9\n"
        "  ldr x9, [x10, #72]\n  msr cntv_ctl_el0, x9\n"
        "  ldr x18, [x10, #112]\n"
        "  ldp x19, x20, [x10, #120]\n"
        "  ldp x21, x22, [x10, #136]\n"
        "  ldp x23, x24, [x10, #152]\n"
        "  ldp x25, x26, [x10, #168]\n"
        "  ldp x27, x28, [x10, #184]\n"
        "  ldp x29, x30, [x10, #200]\n"
        "  stp x0, x1, [x10, #216]\n"   /* kernel log PA and length, stored with caches on */
        "  stp x2, x3, [x10, #232]\n"   /* reason, ESR */
        "  stp x4, x5, [x10, #248]\n"   /* ELR, FAR */
        "  stp x6, x7, [x10, #264]\n"   /* LR, SP */
        "  ldr x9, [x10, #64]\n  msr daif, x9\n"
        "  mov x0, #1\n"
        "  ret\n"
        );

/*
 * Bring-up probe (loader_sweep only). Set, the hand-off enters the kernel with the firmware's MMU and caches
 * left on instead of turning them off first. It answers one question on a phone whose screen is the only log:
 * do the kernel's first instructions run at all? If they do with the MMU on and not with it off, the hand-off
 * is what fails, not the kernel; if they do not either way, the kernel image (or where it was put) is.
 */
int jump_keep_mmu;

/*
 * Bring-up trace (loader_sweep only). Set, the screen keeps taking lines through the hand-off and each
 * step before the jump says so, because the hand-off is where the phone goes silent and the last line on
 * the panel is the only evidence of how far it got.
 */
int handoff_trace;

/* both are the loader's own state, defined further down; the hand-off needs them here */
static uint64_t win_base;
static uint64_t handoff_hole;
/* where the hand-off's answers go: a physical address the core that asks the pins can use, and the
 * same words as this program addresses them. Defined with the report itself, further down. */
static uint64_t handoff_report_pa, handoff_report_va;
static int handoff_trampoline_place(uint64_t at, uint64_t entry, uint64_t arg);
static void capture_handoff_report(void);
static void print_handoff_pin_probe(void);
static void watch_handoff_report(void);

__attribute__((noreturn)) static void
jump_to_kernel(uint64_t entry, uint64_t boot_args_pa)
{
	uint64_t keep = jump_keep_mmu != 0;

	__asm__ volatile (
                "msr daifset, #0xf\n"
                /* Last thing before the MMU goes off: write this stack back to RAM
                 * (dirty cache lines do not survive, and we come back to this frame). */
                "mov x2, sp\n"
                "sub x2, x2, #0x400\n"
                "bic x2, x2, #63\n"
                "add x3, x2, #0x4000\n"
                "1: dc cvac, x2\n"
                "add x2, x2, #64\n"
                "cmp x2, x3\n"
                "b.lo 1b\n"
                "dsb sy\n"
                ::: "x2", "x3", "memory");

	/*
	 * The switch itself is made by the trampoline, from a physical address: this program's own code is
	 * mapped at a different address than the one it is linked at (PAR_EL1: 0xa1002040 is at 0x81002040),
	 * so the instruction after 'msr sctlr_el1' would be fetched from a place that holds something else,
	 * and the vectors are a virtual address too -- the phone would stop without a word.
	 */
	if (!keep && handoff_hole != 0 && handoff_trampoline_place(handoff_hole, entry, boot_args_pa)) {
		__asm__ volatile ("mov x0, %1\n br %0\n" : : "r" (handoff_hole), "r" (boot_args_pa) : "x0");
	}

	/* No trampoline room, or the caller asked for the firmware's MMU to be left on (probe A). */
	__asm__ volatile (
                "mov x4, %2\n"
                "cbnz x4, 2f\n"
                "mrs x2, sctlr_el1\n"
                "bic x2, x2, #0x1\n"    /* M: MMU off */
                "bic x2, x2, #0x4\n"    /* C: data cache off */
                "bic x2, x2, #0x1000\n" /* I: instruction cache off */
                "msr sctlr_el1, x2\n"
                "isb\n"
                "ic iallu\n"
                "dsb sy\n"
                "isb\n"
                "2:\n"
                "mov x0, %1\n"
                "br %0\n"
                : : "r" (entry), "r" (boot_args_pa), "r" (keep) : "x0", "x2", "x4");
	__builtin_unreachable();
}

/* ------------------------------------------------------------------------ */
/* The kernel on another core.                                               */
/*                                                                          */
/* The firmware runs on core 0, one of the four small ones (Cortex-A55); the */
/* kernel uses a single core, and it had better be a big one (the A78s are   */
/* about 2.5 times as fast). With "bootcpu=N" among the kernel's arguments   */
/* the loader does not jump into the kernel itself: it has the firmware      */
/* (PSCI) start core N at other_cpu_entry, which enters the kernel exactly   */
/* as core 0 would have, and waits. UEFI stays resident and lives on core 0, */
/* so the kernel's way back is different too: other_cpu_return_stub, on core */
/* N, leaves what the kernel returned where core 0 looks for it, wakes core  */
/* 0 and switches its own core off.                                         */

#define PSCI_CPU_OFF       0x84000002u
#define PSCI_CPU_ON        0xC4000003u
#define PSCI_AFFINITY_INFO 0xC4000004u      /* (MPIDR, 0): 0 = that core is on, 1 = off, 2 = being started */
#define PSCI_NOT_SUPPORTED (-1)

/* how many blocks the MMU-off probe asks; the same number is coded into both probes */
#define PIN_PROBE_COUNT 8
#define PROBE_STR_(x)   #x
#define PROBE_STR(x)    PROBE_STR_(x)

/* each alone in a cache line: one core reads them with its caches off */
static struct {
	uint64_t entry, boot_args;
	uint64_t report;        /* the pin probe's answers, as a physical address (0: not asked) */
} other_cpu_start __attribute__((aligned(64)));
volatile uint64_t other_cpu_stage __attribute__((aligned(64)));  /* 1: that core has reached other_cpu_entry */
volatile uint64_t other_cpu_done __attribute__((aligned(64)));   /* 1: the kernel is back (other_cpu_return_stub) */
uint64_t psci_by_hvc __attribute__((aligned(64)));
void other_cpu_entry(void);
void other_cpu_return_stub(void);

__asm__ (
        ".text\n"
        ".balign 64\n"
        ".globl other_cpu_entry\n"
        "other_cpu_entry:\n"                    /* x0 = &other_cpu_start; MMU and caches are off */
        "  msr daifset, #0xf\n"
        /* until the kernel has vectors of its own, an exception must not go nowhere */
        "  adrp x9, other_cpu_vectors\n"
        "  add  x9, x9, :lo12:other_cpu_vectors\n"
        "  msr vbar_el1, x9\n"
        /* what the firmware had set up on the core the kernel used to start on, the kernel may take
         * for granted: floating point allowed (CPACR), the fixed bits of SCTLR */
        "  adrp x10, loader_ctx\n"
        "  add  x10, x10, :lo12:loader_ctx\n"
        "  ldr x9, [x10, #40]\n"
        "  msr cpacr_el1, x9\n"
        "  ldr x9, [x10, #24]\n"
        "  bic x9, x9, #0x1\n"
        "  bic x9, x9, #0x4\n"
        "  bic x9, x9, #0x1000\n"
        "  msr sctlr_el1, x9\n"
        "  isb\n"
        "  adrp x9, other_cpu_stage\n"
        "  add  x9, x9, :lo12:other_cpu_stage\n"
        "  mov x10, #1\n"
        "  str x10, [x9]\n"
        /*
         * The pin controller, asked from here: this core has the MMU and the caches off, so these
         * are physical addresses and no page table stands between the read and the block. It is
         * the same question the trampoline asks when the kernel is entered on this core, put where
         * the kernel actually starts -- the firmware is asked to start core 7 at this stub, and on
         * that route the trampoline is never used at all.
         */
        "  ldr  x11, [x0, #16]\n"           /* where the answers go, physical; 0: do not ask */
        "  cbz  x11, 3f\n"
        "  mov  w12, #0xa5a5\n"
        "  movk w12, #0x5a5a, lsl #16\n"
        "  str  w12, [x11]\n"               /* a report that never landed is not a row of zeros */
        "  movz w13, #0x342, lsl #16\n"     /* pin 32's block: 0x03420000, the reset line */
        "  ldr  w14, [x13]\n"
        "  str  w14, [x11, #4]\n"           /* what it holds before anything is written */
        "  mov  w15, #0x3c3\n"
        "  str  w15, [x13]\n"               /* function 0, pull-up, 16 mA, output */
        "  ldr  w15, [x13]\n"
        "  str  w15, [x11, #8]\n"           /* what a read says just after the write */
        "  str  w14, [x13]\n"               /* put back exactly what was there */
        "  ldr  w15, [x13]\n"
        "  str  w15, [x11, #12]\n"          /* and what a read says after that */
        "  adr  x13, 4f\n"                  /* the addresses, by physical address; controls first */
        "  add  x14, x11, #16\n"
        "  mov  w15, #" PROBE_STR(PIN_PROBE_COUNT) "\n"
        "5:\n"
        "  ldr  x16, [x13], #8\n"
        "  ldr  w17, [x16]\n"
        "  str  w17, [x14], #4\n"
        "  subs w15, w15, #1\n"
        "  b.ne 5b\n"
        "3:\n"
        "  dsb  sy\n"
        "  ldp x9, x10, [x0]\n"
        "  mov x0, x10\n"
        "  br x9\n"
        "other_cpu_fault:\n"                    /* as an early exception in the kernel: reason 1 */
        "  mrs x3, esr_el1\n"
        "  mrs x4, elr_el1\n"
        "  mrs x5, far_el1\n"
        "  mov x6, x30\n"
        "  mov x7, sp\n"
        "  mov x0, #0\n"
        "  mov x1, #0\n"
        "  mov x2, #1\n"
        "  b other_cpu_return_stub\n"
        ".balign 0x800\n"
        "other_cpu_vectors:\n"
        "  b other_cpu_fault\n  .balign 0x80\n  b other_cpu_fault\n  .balign 0x80\n"
        "  b other_cpu_fault\n  .balign 0x80\n  b other_cpu_fault\n  .balign 0x80\n"
        "  b other_cpu_fault\n  .balign 0x80\n  b other_cpu_fault\n  .balign 0x80\n"
        "  b other_cpu_fault\n  .balign 0x80\n  b other_cpu_fault\n  .balign 0x80\n"
        "  b other_cpu_fault\n  .balign 0x80\n  b other_cpu_fault\n  .balign 0x80\n"
        "  b other_cpu_fault\n  .balign 0x80\n  b other_cpu_fault\n  .balign 0x80\n"
        "  b other_cpu_fault\n  .balign 0x80\n  b other_cpu_fault\n  .balign 0x80\n"
        "  b other_cpu_fault\n  .balign 0x80\n  b other_cpu_fault\n  .balign 0x80\n"
        ".balign 64\n"
        ".globl other_cpu_return_stub\n"
        "other_cpu_return_stub:\n"              /* x0..x7 as for loader_return_stub */
        "  msr daifset, #0xf\n"
        "  .inst 0xd500409f\n"                  /* msr PAN, #0 */
        "  .inst 0xd500407f\n"                  /* msr UAO, #0 */
        "  mrs x9, sctlr_el1\n"
        "  bic x9, x9, #0x1\n"
        "  bic x9, x9, #0x4\n"
        "  bic x9, x9, #0x1000\n"
        "  msr sctlr_el1, x9\n"
        "  isb\n"
        "  adrp x10, loader_ctx\n"
        "  add  x10, x10, :lo12:loader_ctx\n"
        "  stp x0, x1, [x10, #216]\n"           /* kernel log PA and length */
        "  stp x2, x3, [x10, #232]\n"           /* reason, ESR */
        "  stp x4, x5, [x10, #248]\n"           /* ELR, FAR */
        "  stp x6, x7, [x10, #264]\n"           /* LR, SP */
        "  adrp x10, other_cpu_done\n"
        "  add  x10, x10, :lo12:other_cpu_done\n"
        "  mov x9, #1\n"
        "  str x9, [x10]\n"
        "  dsb sy\n"
        "  sev\n"
        "  adrp x10, psci_by_hvc\n"
        "  add  x10, x10, :lo12:psci_by_hvc\n"
        "  ldr x9, [x10]\n"
        "  mov x0, #0x0002\n"                   /* PSCI CPU_OFF: does not return */
        "  movk x0, #0x8400, lsl #16\n"
        "  cbnz x9, 2f\n"
        "  smc #0\n"
        "1: wfi\n"
        "  b 1b\n"
        "2: hvc #0\n"
        "  b 1b\n"
        /*
         * The blocks asked, in the order the report is read back in. The first three are the
         * controls: they answered the kernel already (the interrupt controller took a write, the
         * clock controller and the serial engine read back non-zero), so a zero there means the
         * question never reached the bus. Only then the pin controller, one word per pin -- and in
         * this order because a block whose clock or power is off does not answer at all, it stops
         * the core, and whatever was asked before it is already in the report.
         *
         * The USB core (0x0a600000) and the always-on controller (0x179c0000) used to be in this
         * list. Neither had ever been touched by the kernel, and one of them is the likeliest place
         * a read stops the machine -- which looks exactly like a probe that never ran.
         */
        ".balign 8\n"
        "4:\n"
        "  .quad 0x17a00fe8, 0x00100000, 0x000a98068, 0x03420000\n"
        "  .quad 0x03420004, 0x03421000, 0x03400000, 0x03417000\n"
        );

static uint64_t smc_call(uint64_t id, uint64_t a1, uint64_t a2, uint64_t *r1, uint64_t *r2);
static uint64_t smc_x3;
static const struct platform *PLAT;
static void clean_dcache(uint64_t start, uint64_t end);
static void flush_dcache(uint64_t start, uint64_t end);

/* What the kernel shows a watching loader (struct loader_live in XNU's loader_return.c). */
struct kernel_live {
	uint64_t magic;                 /* "XNULIVE!" */
	uint64_t heartbeat;             /* goes up every 10 seconds while the kernel is alive */
	uint64_t log, log_len, log_ring_at, log_wrapped;        /* the kernel's virtual addresses: add the slide */
	uint64_t log_head, log_ring;    /* the log: this much from the start of the boot, then a ring this big */
	uint64_t recording;             /* (a virtual address too) { physical address, bytes } of a screen recording */
	uint64_t stop;                  /* ours to write: the host wants the run to end ("oem stop") */
	uint64_t magic2;                /* "XNULIVE2": the kernel is new enough to have what follows */
	uint64_t sound;                 /* (a virtual address too) the same for a recording of the sound */
	uint64_t switches;              /* (a virtual address too) the last context switches: struct kernel_switch */
	uint64_t switch_ring;           /* how many entries that ring has */
	uint64_t switch_seq;            /* (a virtual address too) how many switches have been recorded */
	uint64_t layout;                /* (a virtual address too) ten numbers: where the process and thread lists are */
	uint64_t threads;               /* (a virtual address too) the kernel's table of thread ids and process names */
	uint64_t tc_func;               /* (a virtual address too) the thread call running when it stopped */
	uint64_t tc_last;               /* (a virtual address too) the one that last came back */
	uint64_t tc_tid;                /* (a virtual address too) the thread that ran it */
	uint64_t tick_count;            /* (a virtual address too) how many times the probe has run */
	uint64_t tc_stage;              /* (a virtual address too) (thread id << 8) | how far its worker got */
	/* the same: where the processor's time went, counted where each path runs */
	uint64_t irq_total;             /* every interrupt taken */
	uint64_t timer_irq;             /* the clock's own */
	uint64_t idle_enter;            /* machine_idle() entered */
	uint64_t idle_wake;             /* ... and returned */
	uint64_t idle_loop;             /* passes round the idle loop */
	uint64_t unhandled_count;       /* interrupts no driver owned */
	uint64_t unhandled_last;        /* the last of those: the interrupt id */
	/* osfmk/arm64/pcb.c: who the clock found on the processor, one sample per timer interrupt */
	uint64_t samples;               /* (a virtual address too) the histogram: struct kernel_sample */
	uint64_t sample_total;          /* (a virtual address too) interrupts sampled */
	uint64_t sample_n;              /* (a virtual address too) threads in that histogram */
	uint64_t sample_overflow;       /* (a virtual address too) samples the table had no room for */
	/* iokit/Kernel/MiniIOMobileFramebuffer.cpp: who last handed a frame over, and how many */
	uint64_t fb_pid;                /* (a virtual address too) the process that swapped last */
	uint64_t fb_swaps;              /* (a virtual address too) its swaps since it became the client */
	uint64_t fb_frames;             /* (a virtual address too) frames handed over since the boot */
	uint64_t fb_comm;               /* (a virtual address too) its name, 16 bytes */
	uint64_t fb_hist;               /* (a virtual address too) the same count, every eight seconds */
	uint64_t fb_hist_n;             /* (a virtual address too) how many of those were written */
	uint64_t ustacks_armed;         /* (a virtual address too) how many names the sampler was given */
	uint64_t ustacks_at;            /* (a virtual address too) the second it was told to fire at */
	/* bsd/dev/hakios.apfs_check.c: what the filesystem the system was left with says */
	uint64_t fs_probe_state;        /* (a virtual address too) 1 while it asks, 2 when it has an answer */
	uint64_t fs_root_errno;         /* (a virtual address too) looking up "/" */
	uint64_t fs_var_errno;          /* ... "/private/var" */
	uint64_t fs_mobile_errno;       /* ... "/private/var/mobile" */
	uint64_t fs_cont_errno;         /* ... "/private/var/mobile/Containers" */
	uint64_t fs_create_errno;       /* ... making a file there: the only answer a flag cannot give */
	uint64_t fs_root_flags;         /* (a virtual address too) its mount flags: bit 0 read-only */
	uint64_t fs_var_flags;          /* ... the same, for the mount /private/var lands on */
	uint64_t fs_var_blocks;         /* (a virtual address too) blocks and free blocks of it */
	uint64_t fs_var_bfree;
	uint64_t fs_var_files;          /* (a virtual address too) files, and free file numbers */
	uint64_t fs_var_ffree;
	uint64_t fs_root_type;          /* (a virtual address too) its filesystem's name, 16 bytes */
	uint64_t fs_var_type;
	/* bsd/dev/arm/systemcalls.c: every failed system call of the run, counted */
	uint64_t sysfail;               /* (a virtual address too) 48 bytes a slot: call, error, count, name */
	uint64_t sysfail_n;             /* (a virtual address too) slots in use */
	/*
	 * The same failures, with the process and the place: 120 bytes a slot, { comm[16], dir[56], leaf[32],
	 * syscode, err, count }. A count says a boot fails at open(); this says which file, and who
	 * wanted it -- and one missing file is a fault where ten thousand failures are a symptom.
	 */
	uint64_t procfail;              /* (a virtual address too) the slots */
	uint64_t procfail_n;            /* (a virtual address too) how many are in use */
	/* osfmk/arm64/loader_return.c: the one restart this boot was told to cause */
	uint64_t nudge;                 /* (a virtual address too) per slot { at, fired, kills, pid, stage, fired at } */
	/* osfmk/arm64/loader_return.c: the name each slot is for, sixteen bytes each, and how many slots */
	uint64_t nudge_names;           /* (a virtual address too) */
	uint64_t nudge_n;
	/* osfmk/arm64/loader_return.c: how many times each of four processes started, { starts, pid, there } */
	uint64_t gen;                   /* (a virtual address too) four by three numbers */
	/* osfmk/arm64/loader_return.c: uptime at the last tick, and when control came back to us */
	uint64_t tick_last;             /* (a virtual address too) seconds */
	uint64_t return_at;             /* (a virtual address too) seconds + 1; 0: that timer never ran */
	/* osfmk/arm64/loader_return.c: which processes appeared, by pid and name, and how many in all */
	uint64_t start;                 /* (a virtual address too) { pid, comm[16], - } per slot, 20 bytes */
	uint64_t start_total;
	uint64_t pid_max;
	/* bsd/dev/hakios.apfs_check.c: what the first boot has made on disk, one path a slot */
	uint64_t fspaths;               /* (a virtual address too) { path[96], size, err, kind }, 112 bytes */
	uint64_t fspath_n;
	/* osfmk/arm64/user_exception_trace.c: the stacks of the named processes, taken once */
	uint64_t ustack_blk;            /* (a virtual address too) { magic, count, slide, procs, at, rows } */
	/* bsd/dev/arm/systemcalls.c: every call the run made, by process and number, Unix and Mach */
	uint64_t syscnt;                /* (a virtual address too) { pid, code, count, -, comm[20], name[24] }, 60 bytes */
	uint64_t syscnt_n;
	/* bsd/dev/arm/systemcalls.c: what one process asked the file system for, one path a slot */
	uint64_t trace;                 /* (a virtual address too) { comm[12], name[16], path[56], code, err, count } */
	uint64_t trace_n;
	/* bsd/dev/arm/systemcalls.c: who was born and who left, in the order it happened */
	uint64_t proclog;               /* (a virtual address too) { comm[16], path[48], arg0[32], arg1[40], pid, parent, kind, status } */
	uint64_t proclog_seq;
	uint64_t proclog_n;
	/* iokit/Kernel/MiniIOMobileFramebuffer.cpp: what the last frame the compositor gave it held */
	uint64_t surf_lit;
	uint64_t surf_seen;
	uint64_t surf_best;
	uint64_t surf_bx;
	uint64_t surf_by;
	uint64_t surf_w;
	uint64_t surf_h;
};

/*
 * bsd/kern/kern_proc.c fills it (osfmk/arm64/loader_return.c holds it), once a second, for as long as
 * the kernel runs: every thread by its id -- the number the switch ring carries -- with the name of
 * the process it belongs to. The loader cannot walk the lists itself: a process lives in the kernel's
 * heap, at 0xffffffe0... and up, which is not mapped with the image's slide, so the conversion that
 * reaches the log and the ring reaches nothing there. The table is in the image, and does not need it.
 */
#define HK_THREAD_ROWS  768

struct kernel_thread_row {
	uint32_t tid;                   /* thread->thread_id */
	uint32_t pid;                   /* its process's id; 0 for the kernel's own threads */
	uint32_t options;               /* thread->options; bit 0x80: an idle thread */
	uint32_t reserved;
	char comm[16];                  /* its process's name */
	uint64_t continuation;          /* where a waiting thread resumes (a kernel address: not printable as a name) */
	uint32_t last_run_s;            /* thread->last_run_time, whole seconds since boot */
	uint32_t pad;
};

struct kernel_thread_table {
	uint32_t count;                 /* rows the last walk that finished wrote */
	uint32_t cap;
	uint32_t procs;                 /* processes that walk saw */
	uint32_t walking;               /* 1 while a walk is in progress: a stopped kernel leaves it 1 */
	uint32_t next;                  /* rows that walk had written */
	struct kernel_thread_row rows[HK_THREAD_ROWS];
};

/*
 * One entry of the kernel's switch ring (struct hk_switch, osfmk/arm64/pcb.c): the thread that took
 * the processor, by its id -- the number a userland line carries as "[pid:tid]". The kernel's switch
 * path may touch nothing but the two threads, so an entry holds nothing but the two ids. The last
 * entry is the thread that never gave the processor back -- the one a stopped kernel cannot name
 * any more.
 */
struct kernel_switch {
	uint32_t seq;                   /* the entry's own number */
	uint32_t from, to;              /* the thread ids switched from and to */
	uint32_t pid;                   /* the process of the thread switched to; 0 for a kernel thread */
	uint32_t options;               /* its options: 0x80 names the idle thread */
	uint32_t reserved;
	char comm[16];                  /* its process's name, copied at the switch: nothing is walked here */
	uint64_t continuation;          /* where it resumes, for a kernel thread */
};

/* osfmk/arm64/pcb.c: one thread the clock found on the core, and how often; one per thread */
#define HK_SAMPLES      512

/* osfmk/arm64/loader_return.c: the frame count kept every 32 ticks (eight seconds at the default) */
#define HK_FB_HIST      64

struct kernel_sample {
	uint32_t tid;
	uint32_t pid;
	uint32_t count;
	char comm[12];
};

/*
 * Battery state shared with XNU.  Qualcomm's charger firmware remains a UEFI
 * boot-service client on core 0 while XNU runs on another core.  The loader is
 * therefore the one safe place to call it; XNU only reads this cache.
 */
#define LOADER_BATTERY_MAGIC            0x2154544142574452ULL /* "RDWBATT!" */
#define LOADER_BATTERY_VERSION          1
#define LOADER_BATTERY_VALID            (1u << 0)
#define LOADER_BATTERY_PRESENT          (1u << 1)
#define LOADER_BATTERY_CHARGER_PRESENT  (1u << 2)
#define LOADER_BATTERY_VOLTAGE_VALID    (1u << 3)
#define LOADER_BATTERY_CHARGING         (1u << 4)
#define LOADER_BATTERY_SOC_ESTIMATED    (1u << 5)

struct loader_battery {
	uint64_t magic;
	uint32_t version, size;
	volatile uint32_t sequence;
	uint32_t flags;
	int32_t soc_percent;
	int32_t voltage_mv;
	int32_t current_ma;
	int32_t temperature_c;
	uint32_t charger_action;
	uint32_t polls;
	uint32_t failures;
	uint32_t reserved;
};

/*
 * Layout returned by QcomChargerDxeLA's GetChargingAction, word offsets confirmed by dumping the
 * raw buffer on this phone: [2] state of charge, [3] charge current (signed mA), [4] battery
 * voltage (mV), [5] temperature (C). `rest` is oversized on purpose so a firmware that writes
 * more than the fields we name cannot smash the stack.
 */
struct qcom_battery_status {
	uint32_t status0, status1;
	int32_t state_of_charge;
	int32_t charge_current_ma;
	int32_t battery_voltage_mv;
	int32_t battery_temperature_c;
	uint32_t rest[26];
};

static struct loader_battery charger_shared __attribute__((aligned(0x2000))) = {
	.magic = LOADER_BATTERY_MAGIC,
	.version = LOADER_BATTERY_VERSION,
	.size = sizeof(struct loader_battery),
	.soc_percent = -1,
	.voltage_mv = -1,
	.current_ma = 0,
	.temperature_c = -273,
	.charger_action = 0xffffffffu,
};
static efi_charger_ex *CHARGER_EX;
static efi_qcom_charger *QCOM_CHARGER;
static int charger_enabled;

/* The screen recording the last kernel left in memory, if it made one ("oem recording" stages it). */
static const char *recording_data;
static uint64_t recording_len;
/* ... and the recording of the sound ("oem sound"). */
static const char *sound_data;
static uint64_t sound_len;
#define KERNEL_LIVE_MAGIC2      0x324556494c554e58ULL
#define KERNEL_LIVE_MAGIC       0x214556494c554e58ULL
#define OTHER_CPU_NOT_STARTED   1000    /* run_on_other_cpu(): the firmware said yes but the core never arrived */
#define OTHER_CPU_HUNG          1001    /* ... the kernel stopped giving signs of life */
#define START_SECONDS           5
#define SILENCE_SECONDS         50
#define NOTE_SECONDS            24      /* how long the kernel's progress is written down as it happens */

static void wdt_pet(void);
static int wdt_armed;

/*
 * While a kernel runs on another core and this one watches it: where it shows its signs of life,
 * for the commands that the host sends meanwhile (usb_poll_command).
 */
static const struct kernel_live *running_live;
/*
 * The same pointer, kept after run_on_other_cpu() clears running_live: the log tail and the switch
 * ring are printed later, from write_logs(), when the kernel has already come back and the ring in
 * its memory is the whole point of the run.
 */
static const struct kernel_live *last_live;
static uint64_t running_slide;
static int kernel_was_hung;             /* the kernel stopped on the other core: its ring is worth reading */
/*
 * Set for the whole of run_on_other_cpu(), whether the kernel has a live block or not.
 * running_live is NULL for a kernel without one, so it cannot say that a kernel is running.
 */
static int run_active;
static void usb_poll_command(void);

static uint64_t
seconds_since(uint64_t then)
{
	return (READ_SYSREG(CNTVCT_EL0) - then) / READ_SYSREG(CNTFRQ_EL0);
}

/* Reverse a stretch of memory in place. */
static void
reverse(char *p, uint64_t n)
{
	for (uint64_t i = 0; i < n / 2; i++) {
		char c = p[i];

		p[i] = p[n - 1 - i];
		p[n - 1 - i] = c;
	}
}

/*
 * The log of a kernel that did not come back to hand it over: put its two parts in order
 * (the ring's oldest character first) and say where it is and how long.
 */
static void
log_of_hung_kernel(const struct kernel_live *live, uint64_t slide)
{
	char *log = (char *)(live->log + slide);
	uint32_t len, ring_at;

	loader_ctx[CTX_LOG_PA] = loader_ctx[CTX_LOG_LEN] = 0;
	len = *(volatile uint32_t *)(live->log_len + slide);
	ring_at = *(volatile uint32_t *)(live->log_ring_at + slide);
	if (*(volatile uint8_t *)(live->log_wrapped + slide) && ring_at < live->log_ring) {
		/* rotate the ring left by ring_at: three reversals */
		reverse(log + live->log_head, ring_at);
		reverse(log + live->log_head + ring_at, live->log_ring - ring_at);
		reverse(log + live->log_head, live->log_ring);
		len = (uint32_t)(live->log_head + live->log_ring);
	}
	if (len <= live->log_head + live->log_ring) {
		loader_ctx[CTX_LOG_PA] = (uint64_t)(uintptr_t)log;
		loader_ctx[CTX_LOG_LEN] = len;
	}
}

/*
 * The log of a kernel that is alive and is merely being asked how it is doing ("oem log" during
 * a run): a copy in the right order after the loader's own log, with nothing moved under the
 * kernel's feet.
 */
static void
compose_live_log(const struct kernel_live *live, uint64_t slide)
{
	static const char sep[] = "\n== KERNEL LOG (the kernel is still running) ==\n";
	const char *log = (const char *)(live->log + slide);
	uint32_t len = *(volatile uint32_t *)(live->log_len + slide);
	uint32_t ring_at = *(volatile uint32_t *)(live->log_ring_at + slide);
	int wrapped = *(volatile uint8_t *)(live->log_wrapped + slide);
	uint64_t n, room = sizeof(out_buf) - 8192;

	compose_logs(NULL, 0);
	n = staged_len;
#define PUT(from, size) do { \
	uint64_t take = (size); \
	if (n + take > room) { \
	        take = room - n; \
	} \
	memcpy(out_buf + n, (from), take); \
	n += take; \
} while (0)
	PUT(sep, sizeof(sep) - 1);
	if (!wrapped || ring_at >= live->log_ring) {
		PUT(log, len <= live->log_head + live->log_ring ? len : live->log_head + live->log_ring);
	} else {
		PUT(log, live->log_head);
		PUT(log + live->log_head + ring_at, live->log_ring - ring_at);
		PUT(log + live->log_head, ring_at);
	}
#undef PUT
	staged_len = n;
}

static void print(const char *fmt, ...);
static void flush_log(void);
static void put_char(char c);

/* A voltage-only fallback is deliberately conservative; the real QG SOC wins whenever available. */
static int
soc_from_voltage(uint32_t mv)
{
	if (mv <= 3300) return 0;
	if (mv < 3700) return (int)((mv - 3300) * 10 / 400);
	if (mv < 3900) return 10 + (int)((mv - 3700) * 40 / 200);
	if (mv < 4200) return 50 + (int)((mv - 3900) * 40 / 300);
	if (mv < 4400) return 90 + (int)((mv - 4200) * 10 / 200);
	return 100;
}

/* Read-only status query.  No TakeAction call and no charger-limit writes are made here. */
static void
charger_poll(void)
{
	struct qcom_battery_status status;
	uint32_t action = 0xffffffffu, flags = 0, voltage = 0;
	uint8_t present = 0, plugged = 0;
	efi_status s;
	int have_soc = 0, have_voltage = 0;

	if (!charger_enabled) {
		return;
	}
	memset(&status, 0, sizeof(status));

	charger_shared.sequence++;
	__asm__ volatile ("dmb ish" ::: "memory");
	if (CHARGER_EX != NULL) {
		s = CHARGER_EX->get_battery_presence(&present);
		if (!EFI_ERROR(s) && present) flags |= LOADER_BATTERY_PRESENT;
		s = CHARGER_EX->get_charger_presence(&plugged);
		if (!EFI_ERROR(s) && plugged) flags |= LOADER_BATTERY_CHARGER_PRESENT;
		s = CHARGER_EX->get_battery_voltage(&voltage);
		if (!EFI_ERROR(s) && voltage >= 2500 && voltage <= 5000) {
			have_voltage = 1;
			flags |= LOADER_BATTERY_VOLTAGE_VALID;
			charger_shared.voltage_mv = (int32_t)voltage;
		}
	}
	if (QCOM_CHARGER != NULL) {
		s = QCOM_CHARGER->get_charging_action(&action, &status, 0);
		if (!EFI_ERROR(s)) {
			charger_shared.charger_action = action;
			if (status.battery_voltage_mv >= 2500 && status.battery_voltage_mv <= 5000) {
				charger_shared.voltage_mv = status.battery_voltage_mv;
				have_voltage = 1;
				flags |= LOADER_BATTERY_VOLTAGE_VALID;
			}
			/*
			 * GetChargingAction returns the firmware's state of charge in word [2] of its
			 * output (confirmed by dumping the raw buffer on this device). We use it as-is
			 * EXCEPT when the fuel gauge is clearly not ready yet: right after initialize()
			 * it can report a near-empty SOC while the cell voltage says otherwise, which is
			 * where the old "shows 1% on a half-full battery" came from. A Li-ion cell above
			 * ~3.6 V is never under 5%, so in that case we distrust the gauge and fall back to
			 * the voltage estimate below until it settles.
			 */
			if (status.state_of_charge >= 0 && status.state_of_charge <= 100) {
				int vmv = have_voltage ? charger_shared.voltage_mv : 0;
				if (status.state_of_charge < 5 && vmv > 3600) {
					/* fuel gauge not settled; leave it to the voltage fallback */
				} else {
					charger_shared.soc_percent = status.state_of_charge;
					have_soc = 1;
					flags |= LOADER_BATTERY_VALID;
				}
			}
			charger_shared.current_ma = status.charge_current_ma;
			charger_shared.temperature_c = status.battery_temperature_c;
		}
	}
	if (!have_soc && have_voltage) {
		charger_shared.soc_percent = soc_from_voltage((uint32_t)charger_shared.voltage_mv);
		flags |= LOADER_BATTERY_VALID | LOADER_BATTERY_SOC_ESTIMATED;
	}
	if (plugged && charger_shared.soc_percent < 100) {
		flags |= LOADER_BATTERY_CHARGING;
	}
	charger_shared.flags = flags;
	charger_shared.polls++;
	if (!(flags & LOADER_BATTERY_VALID)) charger_shared.failures++;
	__asm__ volatile ("dmb ish" ::: "memory");
	charger_shared.sequence++;
	clean_dcache((uint64_t)(uintptr_t)&charger_shared,
	    (uint64_t)(uintptr_t)&charger_shared + sizeof(charger_shared));
}

/* ------------------------------------------------------------------------ */
/* UFS survey (ufs=1): what the phone's storage holds, read only            */

/*
 * The phone's storage as Qualcomm's own UFS driver in this UEFI sees it (UFSDxe): every raw
 * logical unit, every GPT partition with its name, place and size, and for the partitions there
 * are reference images of -- firmware-update/ in the ROM's fw.zip -- an FNV-1a hash of exactly
 * as many bytes as the image has, which tools/ufs-survey.py computes from the images on the host.
 * Where the two agree, reading through this driver gives the bytes that are on the flash, and that
 * is the ground a block device for the kernel is to stand on.
 *
 * Only read_blocks is ever called here: nothing is written, flushed or reset. It runs before the
 * kernel is started, with UEFI's boot services whole and interrupts on.
 */
static const struct {
	const char *name;
	uint64_t bytes;
} ufs_references[] = {
	{ "bluetooth", 503808 }, { "abl", 208896 }, { "aop", 208896 }, { "xbl", 3706880 },
	{ "tz", 3710976 }, { "hyp", 3653632 }, { "dsp", 67108864 }, { "modem", 214265856 },
};

static uint8_t ufs_buffer[1024 * 1024] __attribute__((aligned(4096)));

static uint64_t
ufs_fnv(uint64_t h, const uint8_t *p, uint64_t n)
{
	for (uint64_t i = 0; i < n; i++) {
		h = (h ^ p[i]) * 0x100000001b3ULL;
	}
	return h;
}

/* the partition's name in ASCII (GPT names are UTF-16; these are all plain letters) */
static void
ufs_name(const efi_partition_info *info, char *out, unsigned size)
{
	unsigned i = 0;

	for (; i + 1 < size && i < 36 && info->name[i] != 0; i++) {
		out[i] = info->name[i] < 0x80 ? (char)info->name[i] : '?';
	}
	out[i] = 0;
}

/* "bluetooth_a" and "bluetooth_b" are both "bluetooth": the image is the same for either slot */
static int
ufs_reference_of(const char *name)
{
	for (unsigned r = 0; r < sizeof(ufs_references) / sizeof(ufs_references[0]); r++) {
		const char *a = ufs_references[r].name, *b = name;

		while (*a && *a == *b) {
			a++;
			b++;
		}
		if (*a == 0 && (*b == 0 || ((b[0] == '_') && (b[1] == 'a' || b[1] == 'b') && b[2] == 0))) {
			return (int)r;
		}
	}
	return -1;
}

static void
ufs_hash_partition(efi_block_io *bio, const char *name, uint64_t bytes)
{
	uint64_t bs = bio->media->block_size, h = 0xcbf29ce484222325ULL, done = 0, started = READ_SYSREG(CNTVCT_EL0);
	uint64_t chunk = sizeof(ufs_buffer) / bs * bs, lba = 0;

	if (bs == 0 || bs > sizeof(ufs_buffer) || (bio->media->last_block + 1) * bs < bytes) {
		print("ufs: %s: %d bytes asked for, the partition is smaller\n", name, bytes);
		return;
	}
	while (done < bytes) {
		uint64_t want = bytes - done < chunk ? (bytes - done + bs - 1) / bs * bs : chunk;
		efi_status s = bio->read_blocks(bio, bio->media->media_id, lba, want, ufs_buffer);

		if (EFI_ERROR(s)) {
			print("ufs: %s: reading at block %d: error %x\n", name, lba, (uint64_t)s);
			return;
		}
		if (done == 0) {
			print("ufs: %s: begins", name);
			for (int k = 0; k < 16; k++) {
				print(" %x", (uint64_t)ufs_buffer[k]);
			}
			print("\n");
		}
		h = ufs_fnv(h, ufs_buffer, bytes - done < want ? bytes - done : want);
		done += bytes - done < want ? bytes - done : want;
		lba += want / bs;
		if (wdt_armed) {
			wdt_pet();
		}
	}
	print("ufs: %s: fnv %x over %d bytes, %d ms\n", name, h, bytes,
	    (READ_SYSREG(CNTVCT_EL0) - started) * 1000 / READ_SYSREG(CNTFRQ_EL0));
}

/* CRC-32 as GPT uses it (IEEE 802.3, reflected, 0xedb88320) */
static uint32_t
ufs_crc32(const uint8_t *p, uint64_t n)
{
	uint32_t c = 0xffffffffu;

	for (uint64_t i = 0; i < n; i++) {
		c ^= p[i];
		for (int k = 0; k < 8; k++) {
			c = (c >> 1) ^ (0xedb88320u & (0u - (c & 1)));
		}
	}
	return ~c;
}

/*
 * A unit's GPT checks itself: its header carries a CRC-32 of the header and one of the table of
 * partitions. Whatever firmware is on the phone, the bytes read are the bytes on the flash only if
 * both come out right -- the one check here that does not depend on having the same images.
 */
static void
ufs_check_gpt(efi_block_io *bio, uint64_t unit)
{
	uint64_t bs = bio->media->block_size, entries_lba, count, size, bytes, read;
	uint32_t header_size, header_crc, entries_crc, got_header, got_entries;
	uint8_t header[512];

	if (bs < 512 || bs > sizeof(ufs_buffer) ||
	    EFI_ERROR(bio->read_blocks(bio, bio->media->media_id, 1, bs, ufs_buffer))) {
		print("ufs: unit %d: the GPT header could not be read\n", unit);
		return;
	}
	if (ufs_buffer[0] != 'E' || ufs_buffer[1] != 'F' || ufs_buffer[2] != 'I' || ufs_buffer[3] != ' ' ||
	    ufs_buffer[4] != 'P' || ufs_buffer[5] != 'A' || ufs_buffer[6] != 'R' || ufs_buffer[7] != 'T') {
		print("ufs: unit %d: no GPT header in block 1\n", unit);
		return;
	}
	memcpy(header, ufs_buffer, sizeof(header));
	header_size = *(uint32_t *)(header + 12);
	header_crc = *(uint32_t *)(header + 16);
	entries_lba = *(uint64_t *)(header + 72);
	count = *(uint32_t *)(header + 80);
	size = *(uint32_t *)(header + 84);
	entries_crc = *(uint32_t *)(header + 88);
	if (header_size < 92 || header_size > sizeof(header)) {
		print("ufs: unit %d: GPT header size %d\n", unit, (uint64_t)header_size);
		return;
	}
	*(uint32_t *)(header + 16) = 0;
	got_header = ufs_crc32(header, header_size);
	bytes = count * size;
	if (bytes == 0 || bytes > sizeof(ufs_buffer)) {
		print("ufs: unit %d: GPT header crc %s, a table of %d bytes not checked\n", unit,
		    got_header == header_crc ? "right" : "WRONG", bytes);
		return;
	}
	read = (bytes + bs - 1) / bs * bs;
	if (EFI_ERROR(bio->read_blocks(bio, bio->media->media_id, entries_lba, read, ufs_buffer))) {
		print("ufs: unit %d: the GPT table could not be read\n", unit);
		return;
	}
	got_entries = ufs_crc32(ufs_buffer, bytes);
	print("ufs: unit %d: GPT header crc %s (%x), table of %d entries crc %s (%x)\n", unit,
	    got_header == header_crc ? "right" : "WRONG", (uint64_t)got_header, count,
	    got_entries == entries_crc ? "right" : "WRONG", (uint64_t)got_entries);
}

/* one line per 32 bytes: "ufs: PART WHAT +OFFSET: hex" */
static void
ufs_dump_of(const char *part, const char *what, const uint8_t *p, uint64_t n)
{
	for (uint64_t at = 0; at < n; at += 32) {
		char line[72];
		unsigned k = 0;

		for (uint64_t i = at; i < n && i < at + 32; i++) {
			line[k++] = "0123456789abcdef"[p[i] >> 4];
			line[k++] = "0123456789abcdef"[p[i] & 15];
		}
		line[k] = 0;
		print("ufs: %s %s +%x: %s\n", part, what, at, line);
	}
}

static void
ufs_dump(const char *what, const uint8_t *p, uint64_t n)
{
	ufs_dump_of("super", what, p, n);
}

/*
 * The start of userdata: where an f2fs (or ext4) of Android's would have its superblock, at 1024
 * and, for f2fs, its copy at 4096 + 1024. Plain text there says the filesystem itself lies on the
 * flash as it is; anything else says it lies under an encryption of the whole partition
 * (Android's metadata encryption, dm-default-key), and only Android can see into it.
 */
static void
ufs_dump_userdata(efi_block_io *bio)
{
	uint64_t bs = bio->media->block_size, want = 8192;

	if (bs == 0 || want % bs || EFI_ERROR(bio->read_blocks(bio, bio->media->media_id, 0, want, ufs_buffer))) {
		print("ufs: userdata: its start could not be read\n");
		return;
	}
	ufs_dump_of("userdata", "sb", ufs_buffer + 1024, 1024);
	ufs_dump_of("userdata", "sb2", ufs_buffer + 4096 + 1024, 64);
}

/*
 * Android's own system (system, vendor, product, ...) is not in GPT partitions but in logical ones
 * inside "super", which liblp's metadata at its start describes: a geometry at 4096 (and its copy
 * at 8192), then its metadata slots from 12288 on -- each a header and its tables of partitions,
 * extents, groups and block devices. Printed raw for tools/ufs-super.py, which checks their SHA-256 sums and
 * says where in super nothing lies: a place a volume of this port's own could have without
 * anything of Android's being moved.
 */
static void
ufs_dump_super(efi_block_io *bio)
{
	uint64_t bs = bio->media->block_size, want = 256 * 1024;
	const uint8_t *geometry = ufs_buffer + 4096;
	uint32_t max_size, slots;

	if (bs == 0 || want % bs || (bio->media->last_block + 1) * bs < want ||
	    EFI_ERROR(bio->read_blocks(bio, bio->media->media_id, 0, want, ufs_buffer))) {
		print("ufs: super: its start could not be read\n");
		return;
	}
	if (*(const uint32_t *)geometry != 0x616c4467) {
		print("ufs: super: no liblp geometry (magic %x)\n", (uint64_t)*(const uint32_t *)geometry);
		return;
	}
	ufs_dump("geometry", geometry, 52);
	max_size = *(const uint32_t *)(geometry + 40);
	slots = *(const uint32_t *)(geometry + 44);
	/* a slot per A/B slot: the first describes super as slot _a sees it, the second as _b does */
	for (uint32_t slot = 0; slot < slots && slot < 2; slot++) {
		const uint8_t *header = ufs_buffer + 3 * 4096 + (uint64_t)slot * max_size;
		uint32_t header_size, tables_size;
		char what[8] = "header0", tables[8] = "tables0";

		if (3 * 4096 + (uint64_t)(slot + 1) * max_size > want || *(const uint32_t *)header != 0x414c5030) {
			print("ufs: super: slot %d: no metadata header within the first %d KB\n", (uint64_t)slot, want >> 10);
			continue;
		}
		header_size = *(const uint32_t *)(header + 8);
		tables_size = *(const uint32_t *)(header + 44);
		if (header_size < 128 || header_size > 256 || tables_size > max_size - header_size || tables_size > 16384) {
			print("ufs: super: slot %d: header of %d bytes, tables of %d: not dumped\n", (uint64_t)slot,
			    (uint64_t)header_size, (uint64_t)tables_size);
			continue;
		}
		what[6] = tables[6] = (char)('0' + slot);
		ufs_dump(what, header, header_size);
		ufs_dump(tables, header + header_size, tables_size);
	}
}

static void
ufs_survey(int compact)
{
	static const efi_guid part_guid = EFI_PARTITION_INFO_GUID;
	static const efi_guid blk_guid = EFI_BLOCK_IO_GUID;
	efi_handle *handles;
	uint64_t count, units = 0, partitions = 0;

	/* the raw logical units: the block devices that are not partitions of another */
	if (!EFI_ERROR(BS->locate_handle_buffer(ByProtocol, &blk_guid, NULL, &count, &handles))) {
		for (uint64_t i = 0; i < count; i++) {
			efi_block_io *bio;

			if (EFI_ERROR(BS->handle_protocol(handles[i], &blk_guid, (void **)&bio)) || bio->media->logical) {
				continue;
			}
			print("ufs: unit %d: media %d, %d blocks of %d (%d MB), %s, align %d\n", units++,
			    (uint64_t)bio->media->media_id, bio->media->last_block + 1, (uint64_t)bio->media->block_size,
			    (bio->media->last_block + 1) * bio->media->block_size >> 20,
			    bio->media->read_only ? "read only" : "writable", (uint64_t)bio->media->io_align);
			ufs_check_gpt(bio, units - 1);
		}
		/* (the handle array is pool memory this function owns) */
		BS->free_pool(handles);
	}
	if (compact >= 2) {
		print("ufs: %d raw units (header-only: partitions not listed)\n", units);
		return;
	}
	/* the GPT partitions, with the hash of those there are images of */
	if (EFI_ERROR(BS->locate_handle_buffer(ByProtocol, &part_guid, NULL, &count, &handles))) {
		print("ufs: no partition information in this UEFI\n");
		return;
	}
	for (uint64_t i = 0; i < count; i++) {
		efi_partition_info *info;
		efi_block_io *bio;
		char name[40];
		int r;

		if (EFI_ERROR(BS->handle_protocol(handles[i], &part_guid, (void **)&info)) || info->type != 2 ||
		    EFI_ERROR(BS->handle_protocol(handles[i], &blk_guid, (void **)&bio))) {
			continue;
		}
		ufs_name(info, name, sizeof(name));
		partitions++;
		print("ufs: part %s: lba %d..%d, %d KB\n", name, info->start_lba, info->end_lba,
		    (bio->media->last_block + 1) * bio->media->block_size >> 10);
		if (!compact && (r = ufs_reference_of(name)) >= 0) {
			ufs_hash_partition(bio, name, ufs_references[r].bytes);
		}
		if (!compact && name[0] == 's' && name[1] == 'u' && name[2] == 'p' && name[3] == 'e' && name[4] == 'r' &&
		    name[5] == 0) {
			ufs_dump_super(bio);
		}
		if (!compact && name[0] == 'u' && name[1] == 's' && name[2] == 'e' && name[3] == 'r' && name[4] == 'd' &&
		    name[5] == 'a' && name[6] == 't' && name[7] == 'a' && name[8] == 0) {
			ufs_dump_userdata(bio);
		}
	}
	BS->free_pool(handles);
	print("ufs: %d raw units, %d partitions\n", units, partitions);
}

/* ------------------------------------------------------------------------ */
/* UFS block service (ufs=2): the kernel reads the phone's storage through  */
/* this loader, and this loader through Qualcomm's own UFS driver           */

/*
 * The kernel has no driver for the phone's storage, and does not need one: UEFI never exits here,
 * Qualcomm's UFS driver (UFSDxe) has the controller, its PHY, clocks and power up and stays
 * resident, and this loader already serves the kernel from core 0 while the kernel runs on another
 * (the battery). So the kernel asks for blocks through a page both can see, and core 0 reads them
 * with that driver's ReadBlocks into a buffer both can see. The kernel's side is
 * drivers/storage/hakios.ufs.c; it gets the page's address as ufs_shared_pa= on its command line.
 *
 * Reads, and -- with ufs_write=1 on the command line -- writes into one partition and nowhere
 * else: the port's own darwin, proved by its GPT entry (name, both GUIDs, first and last LBA, its
 * logical unit), and in it only past everything the build writes from the computer, so that no
 * answer to the kernel can reach Android's partitions, the Darwin volume or the cryptexes. The
 * refusals are here, in the kernel (drivers/storage/hakios.ufs.c) and in UEFI's own driver, which gives
 * out a partition's BlockIo and bounds it: a request has to pass all three.
 *
 * Each side writes its own cache lines only: the kernel the request, core 0 the answer (and the
 * table, once, before the kernel starts). A line one side cleans out of its cache therefore never
 * carries a stale copy of what the other side wrote into it. Into the data buffer core 0 writes
 * only what it has read back after a write of its own, so after the controller's DMA there is
 * nothing of its own in its cache to write back over the data; the kernel, which fills the buffer
 * for a write, cleans its own lines of it before it asks.
 */
#define BLOCK_MAGIC        0x4b434f4c42574452ULL       /* "RDWBLOCK" */
#define BLOCK_VERSION      3
#define BLOCK_MAX_PARTS    160
#define BLOCK_MAX_UNITS    16
#define BLOCK_PART_UNIT    1u                          /* the entry is a whole logical unit, not a partition */
#define BLOCK_OP_READ      0u
#define BLOCK_OP_WRITE     1u
/*
 * The data volume's writes (HFS Plus on /dev/ufs_darwin_data): written and nothing more -- no flush, no read back --
 * because its journal asks for the flush itself (BLOCK_OP_FLUSH) where the order matters, and a flush and a read
 * back after every 4 KB of metadata made Darwin crawl. Offered with BLOCK_CAN_FAST in write_caps; the same bounds as
 * BLOCK_OP_WRITE. /dev/rufs_darwin's writes stay BLOCK_OP_WRITE, flushed and read back.
 */
#define BLOCK_OP_WRITE_FAST 2u
#define BLOCK_OP_FLUSH     3u                          /* the write partition's cache to the flash; one block in bounds */
#define BLOCK_CAN_FAST     1u

/*
 * The one partition a write may reach, and from which of its blocks. darwin is the port's own
 * 20 GiB at the end of logical unit 0 (README, "The port's partition"); what the build puts there
 * from the computer (tools/darwin-write.py) is the Darwin volume at its start and the two cryptexes
 * behind it, and nothing of this port reads or writes the rest -- so the data of Darwin lives there
 * and a write is refused before that block. The identity: the partition named darwin, of the APFS
 * container type, on logical unit 0, in blocks of 4096 and at least the 20 GiB the port lays out. Not
 * its place, its exact size or its unique GUID: tools/userdata-carve.py makes darwin at the end of
 * whatever userdata the phone has, with a GUID of its own (BLOCK_DARWIN_FIRST/LAST and _UNIQ were
 * the first phone's, and no write was ever served on another); they are printed instead.
 */
#define BLOCK_WRITE_FIRST  2042368ULL                  /* darwin's blocks of 4096: past both cryptexes */
#define BLOCK_DARWIN_MIN   5242875ULL                  /* blocks of 4096: the first phone's darwin, the layout's */
#define BLOCK_DARWIN_TYPE  { 0x7c3457ef, 0x0000, 0x11aa, { 0xaa, 0x11, 0x00, 0x30, 0x65, 0x43, 0xec, 0xac } }

/*
 * The partitions first, then the logical units they are on (BLOCK_PART_UNIT, named unit0, unit1,
 * ... in the order UEFI lists them). Each partition says which of those it is on and where it
 * begins there, so that a reader of the units themselves -- the kernel's own UFS driver -- finds
 * it; a unit says its logical unit number if its device path does.
 */
struct loader_block_part {
	char name[36];
	uint32_t block_size;
	uint64_t blocks;
	uint64_t start_lba;            /* where it begins on its unit, in the unit's blocks (0 for a unit) */
	uint16_t unit;                 /* the unit it is on, its number among the units; 0xffff: not known */
	uint8_t lun;                   /* a unit's logical unit number as its device path says; 0xff: it does not */
	uint8_t flags;                 /* BLOCK_PART_UNIT */
	uint32_t reserved;
};

struct loader_block {
	/* written by the loader, once, before the kernel starts */
	uint64_t magic;
	uint32_t version, size;
	uint32_t parts, buffer_size;
	uint64_t buffer_pa;
	/*
	 * Which partition takes writes this run, as its index among part[] plus one (0: none), and
	 * from which of its blocks. They are here, in what was padding before ask, so that the page
	 * stays the size and the version it was: one phone is shared between working copies, and a
	 * kernel built before writes existed must go on reading through a loader built after them,
	 * and the other way about -- a kernel that does not know these fields leaves ask.op zero,
	 * which is a read, and a loader that does not know them leaves these zero, which is no write.
	 */
	uint32_t write_part_plus_one;
	uint32_t write_caps;                   /* BLOCK_CAN_FAST; zero from a loader before it, which a kernel reads as none */
	uint64_t write_first;
	/* written by the kernel: what it wants, then request is advanced */
	struct {
		volatile uint32_t request;
		uint32_t part;
		uint64_t lba, count;           /* in the partition's own blocks */
		uint32_t op;                   /* BLOCK_OP_READ, BLOCK_OP_WRITE */
		uint32_t reserved;
	} ask __attribute__((aligned(128)));
	/* written by the loader: answered becomes request when the data is in the buffer */
	struct {
		volatile uint32_t answered;
		uint32_t reserved;
		int64_t status;                /* the EFI status of the read, 0 when it went well */
		uint64_t served, failed, bytes, ticks;
	} answer __attribute__((aligned(128)));
	struct loader_block_part part[BLOCK_MAX_PARTS] __attribute__((aligned(128)));
	/*
	 * Written by the loader before the kernel starts, with ufs_native= on the command line: where
	 * the kernel may put a transfer request list of its own into the UFS host controller for the
	 * run (hc_area, below), and UEFI's, which the loader puts back. hc_pa 0: it may not.
	 */
	struct {
		uint64_t hc_pa;                /* the controller's registers */
		uint64_t area_pa;              /* the list (1 KB, at the start) and command descriptors */
		uint32_t area_size, ucd_offset, ucd_size, slots;
		uint32_t uefi_utrlba, uefi_utrlbau;
	} native __attribute__((aligned(128)));
	/* written by the loader during a run: it takes the controller back (a hung kernel); send nothing more */
	struct {
		volatile uint32_t take_back;
	} loader_native __attribute__((aligned(128)));
	/* written by the kernel: its list is in the controller (for the loader's log) */
	struct {
		volatile uint32_t list_in;
		uint32_t switched_in, switched_out;
		volatile uint32_t cnr_at_switch;       /* UTRLCNR when the kernel's list went in */
	} kernel_native __attribute__((aligned(128)));
};

_Static_assert(__builtin_offsetof(struct loader_block, ask) == 128,
    "the page must stay the size it was: the fields before ask have to fit in what was padding");

/* (8 KB is as far as this target aligns; the kernel maps whole 16 KB pages around both) */
static struct loader_block block_shared __attribute__((aligned(0x2000)));
static void block_io2_probe(efi_handle h, efi_block_io *bio);
static int block_probe_requested;       /* ufs_probe=1: block_io2_probe() at block_start() */
static efi_block_io *block_bios[BLOCK_MAX_PARTS];
static int block_enabled;
static int block_write_requested;       /* ufs_write=1 on the command line */
static int block_write_part = -1;       /* the only partition a write may reach; -1: none, writes refused */
static uint64_t block_writes, block_writes_refused, block_write_bytes;

/* the bytes of a device path before its end node */
static uint64_t
device_path_bytes(const efi_device_path *dp)
{
	const uint8_t *p = (const uint8_t *)dp;
	uint64_t n = 0;

	for (int nodes = 0; nodes < 64; nodes++) {
		uint64_t len = p[n + 2] | (uint64_t)p[n + 3] << 8;

		if (p[n] == 0x7f || len < 4) {
			break;
		}
		n += len;
	}
	return n;
}

/*
 * A unit's device path, a node at a time ("ufs: unit N: path TYPE.SUBTYPE[data] ..."), and its
 * logical unit number if a UFS node (messaging, subtype 0x19: target, then LUN) says it.
 */
static uint8_t
device_path_print(uint64_t unit, const efi_device_path *dp)
{
	const uint8_t *p = (const uint8_t *)dp;
	uint64_t n = 0, total = device_path_bytes(dp);
	uint8_t lun = 0xff;

	print("ufs: unit %d: path", unit);
	while (n < total) {
		uint64_t len = p[n + 2] | (uint64_t)p[n + 3] << 8;

		print(" %x.%x[", (uint64_t)p[n], (uint64_t)p[n + 1]);
		for (uint64_t i = 4; i < len && i < 4 + 24; i++) {
			print("%s%x", (uint64_t)p[n + i] < 16 ? "0" : "", (uint64_t)p[n + i]);
		}
		print("%s]", len > 4 + 24 ? "..." : "");
		if (p[n] == 3 && p[n + 1] == 0x19 && len >= 6) {
			lun = p[n + 5];
		}
		n += len;
	}
	print(lun == 0xff ? "\n" : " (LUN %d)\n", (uint64_t)lun);
	return lun;
}

/*
 * The UFS host controller, for the kernel's own driver (ufs_native= on the command line; without it
 * this loader never touches the controller's registers). The kernel may, for the length of a run,
 * stop the controller's transfer request list, point it at a list of its own in hc_area (memory of
 * this loader, so that putting UEFI's back never depends on the kernel's memory), and start it
 * again; UEFI's list is one slot and its command descriptor, with no room for another request.
 * This loader keeps UEFI's list address (UTRLBA/UTRLBAU) from before the first run and checks it,
 * and puts it back if need be, on every way back from a run (hc_take_back) before anything here
 * touches the storage; it reads for the kernel (block_poll) and writes the log (write_logs) only
 * while UEFI's list is the one in the controller.
 */
#define HC_PA              0x1d84000ULL        /* ufshc@1d84000, "ufs_mem", in this phone's Android device tree */
#define HC_CAP             0x00
#define HC_VER             0x08
#define HC_IS              0x20
#define HC_IE              0x24
#define HC_HCS             0x30
#define HC_HCE             0x34
#define HC_UTRLBA          0x50
#define HC_UTRLBAU         0x54
#define HC_UTRLDBR         0x58
#define HC_UTRLCLR         0x5c
#define HC_UTRLRSR         0x60
#define HC_UTRLCNR         0x64
#define HC_UTMRLDBR        0x78
#define HC_SLOTS           32
#define HC_UCD_OFFSET      0x1000
#define HC_UCD_SIZE        0x800
#define HC_AREA_SIZE       (HC_UCD_OFFSET + HC_SLOTS * HC_UCD_SIZE)

static uint8_t hc_area[HC_AREA_SIZE] __attribute__((aligned(0x2000)));
static int hc_requested;                /* ufs_native= on the command line */
static int hc_known;                    /* UEFI's list address is kept here: check it, put it back */
static uint32_t hc_uefi_lo, hc_uefi_hi;
static int hc_refused_reads;

static inline uint32_t
hc_rd(uint32_t off)
{
	return *(volatile uint32_t *)(uintptr_t)(HC_PA + off);
}

static inline void
hc_wr(uint32_t off, uint32_t v)
{
	__asm__ volatile ("dsb sy" ::: "memory");
	*(volatile uint32_t *)(uintptr_t)(HC_PA + off) = v;
	__asm__ volatile ("dsb sy" ::: "memory");
}

static uint64_t
hc_ms_since(uint64_t then)
{
	return (READ_SYSREG(CNTVCT_EL0) - then) * 1000 / READ_SYSREG(CNTFRQ_EL0);
}

/* UEFI's list in, and running: what UEFI's driver needs to read or write */
static int
hc_list_is_uefis(void)
{
	return !hc_known || (hc_rd(HC_UTRLBA) == hc_uefi_lo && hc_rd(HC_UTRLBAU) == hc_uefi_hi &&
	       (hc_rd(HC_UTRLRSR) & 1) != 0);
}

static void
hc_print_state(const char *when)
{
	print("ufs: %s: list %x:%x (UEFI's %x:%x), run %x, doorbell %x, HCS %x, IS %x, IE %x, completion %x, "
	    "task doorbell %x\n", when, (uint64_t)hc_rd(HC_UTRLBAU), (uint64_t)hc_rd(HC_UTRLBA), (uint64_t)hc_uefi_hi,
	    (uint64_t)hc_uefi_lo, (uint64_t)hc_rd(HC_UTRLRSR), (uint64_t)hc_rd(HC_UTRLDBR), (uint64_t)hc_rd(HC_HCS),
	    (uint64_t)hc_rd(HC_IS), (uint64_t)hc_rd(HC_IE), (uint64_t)hc_rd(HC_UTRLCNR), (uint64_t)hc_rd(HC_UTMRLDBR));
}

/*
 * Whatever the kernel left: UEFI's list back in the controller. The kernel is told to send nothing
 * more (it looks before every doorbell, with interrupts off), given 50 ms, then what is in flight
 * is waited for (1 s), cleared if it does not finish (UTRLCLR: every slot of that list is the
 * kernel's), the list stopped, UEFI's address written back, the list started, all read back.
 */
static void
hc_take_back(const char *when)
{
	uint32_t lo, hi, rsr, db;
	uint64_t t;

	if (!hc_known) {
		return;
	}
	lo = hc_rd(HC_UTRLBA);
	hi = hc_rd(HC_UTRLBAU);
	rsr = hc_rd(HC_UTRLRSR);
	db = hc_rd(HC_UTRLDBR);
	if (lo == hc_uefi_lo && hi == hc_uefi_hi && (rsr & 1)) {
		print("ufs: %s: UEFI's transfer list is in the controller (%x), running, doorbell %x\n", when, (uint64_t)lo,
		    (uint64_t)db);
		return;
	}
	print("ufs: %s: the controller has list %x:%x (run %x, doorbell %x), not UEFI's %x:%x: taking it back\n", when,
	    (uint64_t)hi, (uint64_t)lo, (uint64_t)rsr, (uint64_t)db, (uint64_t)hc_uefi_hi, (uint64_t)hc_uefi_lo);
	block_shared.loader_native.take_back = 1;
	clean_dcache((uint64_t)(uintptr_t)&block_shared.loader_native,
	    (uint64_t)(uintptr_t)&block_shared.loader_native + sizeof(block_shared.loader_native));
	for (t = READ_SYSREG(CNTVCT_EL0); hc_ms_since(t) < 50;) {
	}
	for (t = READ_SYSREG(CNTVCT_EL0); (db = hc_rd(HC_UTRLDBR)) != 0 && hc_ms_since(t) < 1000;) {
	}
	if (db != 0) {
		print("ufs: %s: doorbell %x still set after 1 s\n", when, (uint64_t)db);
		if (hc_rd(HC_UTRLBA) != hc_uefi_lo || hc_rd(HC_UTRLBAU) != hc_uefi_hi) {
			print("ufs: %s: clearing the kernel's slots (UTRLCLR)\n", when);
			hc_wr(HC_UTRLCLR, 0);
			for (t = READ_SYSREG(CNTVCT_EL0); (db = hc_rd(HC_UTRLDBR)) != 0 && hc_ms_since(t) < 1000;) {
			}
			print("ufs: %s: doorbell %x after the clear\n", when, (uint64_t)db);
		}
	}
	/* the completion notifications the kernel's requests left (it says what there was when its list went in) */
	flush_dcache((uint64_t)(uintptr_t)&block_shared.kernel_native,
	    (uint64_t)(uintptr_t)&block_shared.kernel_native + sizeof(block_shared.kernel_native));
	if (block_shared.kernel_native.switched_in != 0) {
		uint32_t cnr = hc_rd(HC_UTRLCNR), ours = cnr & ~block_shared.kernel_native.cnr_at_switch;

		if (ours != 0) {
			hc_wr(HC_UTRLCNR, ours);
		}
		print("ufs: %s: completion %x, at the kernel's switch %x: cleared %x, now %x\n", when, (uint64_t)cnr,
		    (uint64_t)block_shared.kernel_native.cnr_at_switch, (uint64_t)ours, (uint64_t)hc_rd(HC_UTRLCNR));
	}
	hc_wr(HC_UTRLRSR, 0);
	for (t = READ_SYSREG(CNTVCT_EL0); (hc_rd(HC_UTRLRSR) & 1) && hc_ms_since(t) < 100;) {
	}
	hc_wr(HC_UTRLBA, hc_uefi_lo);
	hc_wr(HC_UTRLBAU, hc_uefi_hi);
	hc_wr(HC_UTRLRSR, 1);
	for (t = READ_SYSREG(CNTVCT_EL0); hc_ms_since(t) < 50;) {
	}
	hc_print_state(when);
	print("ufs: %s: UEFI's list %s\n", when, hc_list_is_uefis() ? "put back" : "NOT PUT BACK: the storage is not used");
}

/*
 * Before a run (ufs_native=): what the controller looks like, and UEFI's list address kept -- the
 * first time; later it must be the same (or this loader's own area, which is then taken back).
 */
static int
hc_init(void)
{
	uint32_t lo, hi, area = (uint32_t)(uintptr_t)hc_area;

	if (!hc_requested) {
		return 0;
	}
	lo = hc_rd(HC_UTRLBA);
	hi = hc_rd(HC_UTRLBAU);
	print("ufs: controller at %x: CAP %x, VER %x, HCE %x, HCS %x, IS %x, IE %x, list %x:%x, run %x, doorbell %x\n",
	    HC_PA, (uint64_t)hc_rd(HC_CAP), (uint64_t)hc_rd(HC_VER), (uint64_t)hc_rd(HC_HCE), (uint64_t)hc_rd(HC_HCS),
	    (uint64_t)hc_rd(HC_IS), (uint64_t)hc_rd(HC_IE), (uint64_t)hi, (uint64_t)lo, (uint64_t)hc_rd(HC_UTRLRSR),
	    (uint64_t)hc_rd(HC_UTRLDBR));
	if (!hc_known) {
		if (hi == 0 && lo == area) {
			print("ufs: the controller has this loader's own area for its list before any run: left alone\n");
			return 0;
		}
		hc_uefi_lo = lo;
		hc_uefi_hi = hi;
		hc_known = 1;
		print("ufs: UEFI's transfer list is at %x:%x; it is put back after every run\n", (uint64_t)hi, (uint64_t)lo);
	} else if (lo != hc_uefi_lo || hi != hc_uefi_hi) {
		if (hi == 0 && lo == area) {
			hc_take_back("before the run");
		} else {
			print("ufs: UEFI's list moved from %x:%x to %x:%x: that is UEFI's now\n", (uint64_t)hc_uefi_hi,
			    (uint64_t)hc_uefi_lo, (uint64_t)hi, (uint64_t)lo);
			hc_uefi_lo = lo;
			hc_uefi_hi = hi;
		}
	}
	return hc_list_is_uefis();
}

/*
 * The firmware's configuration tables, by GUID (an ACPI or device tree table among them would say
 * where the storage controller is).
 */
static void
block_tables(void)
{
	for (uint64_t i = 0; ST->tables != NULL && i < ST->nr_tables && i < 32; i++) {
		const efi_guid *g = &ST->tables[i].guid;

		print("ufs: firmware table %d: %x-%x-%x-%x%x-%x%x%x%x%x%x at %x\n", i, (uint64_t)g->a, (uint64_t)g->b,
		    (uint64_t)g->c, (uint64_t)g->d[0], (uint64_t)g->d[1], (uint64_t)g->d[2], (uint64_t)g->d[3],
		    (uint64_t)g->d[4], (uint64_t)g->d[5], (uint64_t)g->d[6], (uint64_t)g->d[7],
		    (uint64_t)(uintptr_t)ST->tables[i].table);
	}
}

/*
 * Is this partition the one a write may reach? Everything about it has to be what it was when the
 * port was set up; one field out of place and nothing is written this run. The name UEFI reports
 * is already in bp->name (ufs_name), in ASCII.
 */
static int
block_is_darwin(const efi_partition_info *info, const efi_block_io *bio, const struct loader_block_part *bp)
{
	static const efi_guid type = BLOCK_DARWIN_TYPE;
	const uint8_t *u = (const uint8_t *)&info->unique_guid;
	static const char name[] = "darwin";
	const char *why = NULL;

	for (unsigned i = 0; i < sizeof(name); i++) {
		if (bp->name[i] != name[i]) {
			return 0;               /* another partition: nothing to say about it */
		}
	}
	if (memcmp(&info->type_guid, &type, sizeof(type)) != 0) {
		why = "its type GUID is not the one it had";
	} else if (bp->unit != 0) {
		/* the first unit UEFI lists: this firmware's device paths say no logical unit number
		 * (device_path_print finds no 3.19 node), so bp->lun is 0xff for every unit */
		why = "it is not on the first logical unit";
	} else if (bp->block_size != 4096 || bp->blocks < BLOCK_DARWIN_MIN ||
	    info->end_lba - info->start_lba + 1 != bp->blocks) {
		why = "it is not 20 GiB in blocks of 4096";
	} else if (bio->media->read_only) {
		why = "UEFI gives it out read only";
	}
	if (why != NULL) {
		print("ufs: darwin: no write will be served: %s\n", why);
		return 0;
	}
	print("ufs: darwin (LBA %d..%d of unit 0, unique GUID %x...%x): its blocks from %d on may be written this run\n",
	    info->start_lba, info->end_lba, (uint64_t)u[3] << 24 | (uint64_t)u[2] << 16 | (uint64_t)u[1] << 8 | u[0],
	    (uint64_t)u[12] << 24 | (uint64_t)u[13] << 16 | (uint64_t)u[14] << 8 | u[15], BLOCK_WRITE_FIRST);
	return 1;
}

static void
block_start(void)
{
	static const efi_guid part_guid = EFI_PARTITION_INFO_GUID;
	static const efi_guid blk_guid = EFI_BLOCK_IO_GUID;
	efi_handle *handles;
	uint64_t count;

	static const efi_guid dp_guid = EFI_DEVICE_PATH_GUID;
	static struct {
		efi_block_io *bio;
		const efi_device_path *path;
		uint64_t path_bytes;
		uint8_t lun;
	} units[BLOCK_MAX_UNITS];
	uint64_t nunits = 0;

	memset(&block_shared, 0, sizeof(block_shared));
	block_tables();
	/* the logical units: the block devices that are not partitions of another */
	if (!EFI_ERROR(BS->locate_handle_buffer(ByProtocol, &blk_guid, NULL, &count, &handles))) {
		for (uint64_t i = 0; i < count && nunits < BLOCK_MAX_UNITS; i++) {
			efi_block_io *bio;
			efi_device_path *dp;

			if (EFI_ERROR(BS->handle_protocol(handles[i], &blk_guid, (void **)&bio)) || bio->media->logical ||
			    bio->media->block_size == 0 || bio->media->block_size > BLOCK_BUFFER_SIZE ||
			    EFI_ERROR(BS->handle_protocol(handles[i], &dp_guid, (void **)&dp))) {
				continue;
			}
			units[nunits].bio = bio;
			units[nunits].path = dp;
			units[nunits].path_bytes = device_path_bytes(dp);
			units[nunits].lun = device_path_print(nunits, dp);
			nunits++;
		}
		/* (the handle array is pool memory this function owns; units[] holds the protocols, not the array) */
		BS->free_pool(handles);
	}
	if (EFI_ERROR(BS->locate_handle_buffer(ByProtocol, &part_guid, NULL, &count, &handles))) {
		print("ufs: no partition information: the block service is off\n");
		return;
	}
	for (uint64_t i = 0; i < count && block_shared.parts + nunits < BLOCK_MAX_PARTS; i++) {
		struct loader_block_part *bp = &block_shared.part[block_shared.parts];
		efi_partition_info *info;
		efi_block_io *bio;
		efi_device_path *dp;

		if (EFI_ERROR(BS->handle_protocol(handles[i], &part_guid, (void **)&info)) || info->type != 2 ||
		    EFI_ERROR(BS->handle_protocol(handles[i], &blk_guid, (void **)&bio)) ||
		    bio->media->block_size == 0 || bio->media->block_size > BLOCK_BUFFER_SIZE) {
			continue;
		}
		ufs_name(info, bp->name, sizeof(bp->name));
		bp->block_size = bio->media->block_size;
		bp->blocks = bio->media->last_block + 1;
		bp->start_lba = info->start_lba;
		bp->unit = 0xffff;
		bp->lun = 0xff;
		/* its unit: the one whose device path its own begins with */
		if (!EFI_ERROR(BS->handle_protocol(handles[i], &dp_guid, (void **)&dp))) {
			uint64_t bytes = device_path_bytes(dp);

			for (uint64_t u = 0; u < nunits; u++) {
				if (units[u].path_bytes < bytes &&
				    memcmp(units[u].path, dp, units[u].path_bytes) == 0) {
					bp->unit = (uint16_t)u;
					bp->lun = units[u].lun;
				}
			}
		}
		if (block_write_requested && block_is_darwin(info, bio, bp)) {
			block_write_part = (int)block_shared.parts;
		}
		block_bios[block_shared.parts++] = bio;
		if (block_probe_requested && bp->name[0] == 'd' && bp->name[1] == 'a' && bp->name[2] == 'r' &&
		    bp->name[3] == 'w' && bp->name[4] == 'i' && bp->name[5] == 'n' && bp->name[6] == 0) {
			block_io2_probe(handles[i], bio);
		}
	}
	BS->free_pool(handles);
	for (uint64_t u = 0; u < nunits; u++) {
		struct loader_block_part *bp = &block_shared.part[block_shared.parts];
		char *n = bp->name;

		n[0] = 'u', n[1] = 'n', n[2] = 'i', n[3] = 't';
		n[4] = (char)('0' + u / 10 % 10), n[5] = (char)('0' + u % 10), n[6] = 0;
		if (u < 10) {
			n[4] = n[5], n[5] = 0;
		}
		bp->block_size = units[u].bio->media->block_size;
		bp->blocks = units[u].bio->media->last_block + 1;
		bp->unit = (uint16_t)u;
		bp->lun = units[u].lun;
		bp->flags = BLOCK_PART_UNIT;
		block_bios[block_shared.parts++] = units[u].bio;
	}
	/* the kernel's own transfer list: this loader's area, if the controller is as UEFI keeps it */
	if (hc_known && hc_list_is_uefis() && hc_rd(HC_UTRLDBR) == 0 && (hc_rd(HC_HCE) & 1)) {
		memset(hc_area, 0, sizeof(hc_area));
		flush_dcache((uint64_t)(uintptr_t)hc_area, (uint64_t)(uintptr_t)hc_area + sizeof(hc_area));
		block_shared.native.hc_pa = HC_PA;
		block_shared.native.area_pa = (uint64_t)(uintptr_t)hc_area;
		block_shared.native.area_size = sizeof(hc_area);
		block_shared.native.ucd_offset = HC_UCD_OFFSET;
		block_shared.native.ucd_size = HC_UCD_SIZE;
		block_shared.native.slots = HC_SLOTS;
		block_shared.native.uefi_utrlba = hc_uefi_lo;
		block_shared.native.uefi_utrlbau = hc_uefi_hi;
		print("ufs: the kernel may put its own transfer list in, at %x (this loader's), for the run\n",
		    (uint64_t)(uintptr_t)hc_area);
	} else if (hc_requested) {
		print("ufs: the kernel's own transfer list is not offered: the controller is not as UEFI keeps it\n");
	}
	hc_refused_reads = 0;
	hc_log_skips = 0;
	/* per run, like the two above: this loader stays resident across runs, and a tally carried
	 * over from the run before is read as this one's */
	block_writes = block_writes_refused = block_write_bytes = 0;
	if (block_write_part >= 0) {
		block_shared.write_part_plus_one = (uint32_t)block_write_part + 1;
		block_shared.write_first = BLOCK_WRITE_FIRST;
		block_shared.write_caps = BLOCK_CAN_FAST;
	}
	block_shared.magic = BLOCK_MAGIC;
	block_shared.version = BLOCK_VERSION;
	block_shared.size = sizeof(block_shared);
	block_shared.buffer_size = BLOCK_BUFFER_SIZE;
	block_shared.buffer_pa = (uint64_t)(uintptr_t)block_buffer;
	clean_dcache((uint64_t)(uintptr_t)&block_shared, (uint64_t)(uintptr_t)&block_shared + sizeof(block_shared));
	block_enabled = 1;
	print("ufs: block service: %d partitions and %d units, page %x, buffer %x of %d KB\n",
	    (uint64_t)block_shared.parts - nunits, nunits, (uint64_t)(uintptr_t)&block_shared, block_shared.buffer_pa,
	    (uint64_t)(BLOCK_BUFFER_SIZE >> 10));
}

/*
 * Whether the storage could have more than one request in flight (ufs_probe=1): Block I/O 2
 * on the partitions, and whether its reads come back before they are done.  Eight 4 KB
 * reads at places 64 MB apart in "darwin", one after another through Block I/O and then all
 * eight at once through Block I/O 2, each into its own part of the buffer.  Before the kernel
 * runs (the UEFI timer still ticks), and only to say what there is.
 *
 * What it says on this phone: Block I/O 2 is there and the calls come back at once (eight in
 * 160 us, none done), but the eight are done only after 61.5 ms, against 1.0 ms one at a time
 * through Block I/O -- Qualcomm's driver finishes them from the UEFI timer, which besides does
 * not tick on core 0 while the kernel runs.  So one request at a time, synchronously.
 */
static void
block_io2_probe(efi_handle h, efi_block_io *bio)
{
	static const efi_guid blk2_guid = EFI_BLOCK_IO2_GUID;
	efi_status (EFIAPI *create_event)(uint32_t, uint64_t, void *, void *, void **) =
	    (efi_status (EFIAPI *)(uint32_t, uint64_t, void *, void *, void **))BS->create_event;
	efi_status (EFIAPI *check_event)(void *) = (efi_status (EFIAPI *)(void *))BS->check_event;
	static efi_block_io2_token tokens[8];
	efi_block_io2 *bio2 = NULL;
	uint64_t bs = bio->media->block_size, t0, t_sync, t_issue = 0, t_all, freq = READ_SYSREG(CNTFRQ_EL0);
	uint64_t returned_done = 0, pending, polls = 0;
	efi_status s;

	if (EFI_ERROR(BS->handle_protocol(h, &blk2_guid, (void **)&bio2)) || bio2 == NULL) {
		print("ufs: darwin: no Block I/O 2: one request at a time it is\n");
		return;
	}
	t0 = READ_SYSREG(CNTVCT_EL0);
	for (int i = 0; i < 8; i++) {
		s = bio->read_blocks(bio, bio->media->media_id, (uint64_t)i * (64ULL << 20) / bs + 7, bs,
		    block_buffer + i * 65536);
		if (EFI_ERROR(s)) {
			print("ufs: probe: Block I/O read failed %x\n", s);
			return;
		}
	}
	t_sync = READ_SYSREG(CNTVCT_EL0) - t0;
	for (int i = 0; i < 8; i++) {
		tokens[i].transaction_status = 0;
		if (EFI_ERROR(create_event(0, 8 /* TPL_CALLBACK */, NULL, NULL, &tokens[i].event))) {
			print("ufs: probe: no event\n");
			return;
		}
	}
	t0 = READ_SYSREG(CNTVCT_EL0);
	for (int i = 0; i < 8; i++) {
		/* other places than the synchronous reads, so that nothing the storage kept is read again */
		s = bio2->read_blocks_ex(bio2, bio2->media->media_id, (uint64_t)i * (64ULL << 20) / bs + 1031,
		    &tokens[i], bs, block_buffer + 1048576 + i * 65536);
		if (EFI_ERROR(s)) {
			print("ufs: probe: ReadBlocksEx %d failed %x\n", (uint64_t)i, s);
			return;
		}
		if (check_event(tokens[i].event) == 0) {
			returned_done++;        /* already signalled when the call came back */
		}
	}
	t_issue = READ_SYSREG(CNTVCT_EL0) - t0;
	pending = 8 - returned_done;
	while (pending > 0 && polls < 50000000) {
		pending = 0;
		for (int i = 0; i < 8; i++) {
			if (tokens[i].event != NULL && check_event(tokens[i].event) != 0) {
				pending++;
			} else if (tokens[i].event != NULL) {
				BS->close_event(tokens[i].event);
				tokens[i].event = NULL;
			}
		}
		polls++;
	}
	t_all = READ_SYSREG(CNTVCT_EL0) - t0;
	print("ufs: darwin: Block I/O 2 there. 8 random 4 KB reads: one at a time %d us; at once: the calls came back "
	    "after %d us (%d of them done by then), all done after %d us, %d still pending\n",
	    t_sync * 1000000 / freq, t_issue * 1000000 / freq, returned_done, t_all * 1000000 / freq, pending);
}

/* one request, if there is one: called from core 0's watch loop while the kernel runs */
static void
block_poll(void)
{
	uint64_t ask = (uint64_t)(uintptr_t)&block_shared.ask;
	uint32_t request, part, op;
	uint64_t lba, count, bytes, started;
	efi_status s = 0x8000000000000002ULL;     /* EFI_INVALID_PARAMETER: a request out of bounds */

	/* the kernel writes the request into memory past this core's cache: look at memory */
	flush_dcache(ask, ask + sizeof(block_shared.ask));
	request = block_shared.ask.request;
	if (request == block_shared.answer.answered) {
		return;
	}
	part = block_shared.ask.part;
	lba = block_shared.ask.lba;
	count = block_shared.ask.count;
	op = block_shared.ask.op;
	started = READ_SYSREG(CNTVCT_EL0);
	bytes = 0;
	if (part < block_shared.parts && count != 0 && count <= BLOCK_BUFFER_SIZE / block_shared.part[part].block_size &&
	    lba < block_shared.part[part].blocks && count <= block_shared.part[part].blocks - lba) {
		efi_block_io *bio = block_bios[part];

		bytes = count * block_shared.part[part].block_size;
		if (!hc_list_is_uefis()) {
			/* the kernel's own list is in: UEFI's driver must not ring now (the kernel should not ask) */
			if (hc_refused_reads++ < 4) {
				print("ufs: a read asked for while the kernel's own transfer list is in the controller: refused\n");
			}
			s = 0x800000000000000FULL;      /* EFI_ACCESS_DENIED */
			bytes = 0;
		} else if (op == BLOCK_OP_WRITE || op == BLOCK_OP_WRITE_FAST || op == BLOCK_OP_FLUSH) {
			if (block_write_part < 0 || part != (uint32_t)block_write_part || lba < BLOCK_WRITE_FIRST) {
				/* not darwin, or not past what the build writes from the computer: never */
				if (block_writes_refused++ < 8) {
					print("ufs: a write of %d blocks from %d of %s: REFUSED\n", count, lba,
					    block_shared.part[part].name);
				}
				s = 0x800000000000000FULL;      /* EFI_ACCESS_DENIED */
				bytes = 0;
			} else if (op == BLOCK_OP_FLUSH) {
				s = bio->flush_blocks(bio);
				bytes = 0;
			} else if (op == BLOCK_OP_WRITE_FAST) {
				flush_dcache((uint64_t)(uintptr_t)block_buffer,
				    (uint64_t)(uintptr_t)block_buffer + bytes);
				s = bio->write_blocks(bio, bio->media->media_id, lba, bytes, block_buffer);
				if (!EFI_ERROR(s)) {
					block_writes++;
					block_write_bytes += bytes;
				}
			} else {
				/*
				 * The kernel filled the buffer and cleaned its lines of it; drop whatever this
				 * core holds, write, and read back -- the answer says the blocks hold what the
				 * kernel gave, or the write is no good. The read back overwrites the buffer,
				 * which the kernel does not need: it has the data.
				 */
				uint32_t want;

				flush_dcache((uint64_t)(uintptr_t)block_buffer,
				    (uint64_t)(uintptr_t)block_buffer + bytes);
				want = ufs_crc32(block_buffer, bytes);
				s = bio->write_blocks(bio, bio->media->media_id, lba, bytes, block_buffer);
				if (!EFI_ERROR(s)) {
					bio->flush_blocks(bio);
					s = bio->read_blocks(bio, bio->media->media_id, lba, bytes, block_buffer);
					flush_dcache((uint64_t)(uintptr_t)block_buffer,
					    (uint64_t)(uintptr_t)block_buffer + bytes);
					if (!EFI_ERROR(s) && ufs_crc32(block_buffer, bytes) != want) {
						print("ufs: %d blocks from %d of darwin read back DIFFERENT\n",
						    count, lba);
						s = 0x800000000000000AULL;      /* EFI_VOLUME_CORRUPTED */
					}
				}
				if (!EFI_ERROR(s)) {
					block_writes++;
					block_write_bytes += bytes;
				}
			}
		} else if (op == BLOCK_OP_READ) {
			s = bio->read_blocks(bio, bio->media->media_id, lba, bytes, block_buffer);
			/* what the controller wrote is in memory; drop whatever this core held of the buffer */
			flush_dcache((uint64_t)(uintptr_t)block_buffer, (uint64_t)(uintptr_t)block_buffer + bytes);
		} else {
			bytes = 0;              /* an operation this loader does not know: nothing is touched */
		}
	}
	block_shared.answer.status = (int64_t)s;
	block_shared.answer.ticks += READ_SYSREG(CNTVCT_EL0) - started;
	if (EFI_ERROR(s)) {
		block_shared.answer.failed++;
	} else {
		block_shared.answer.served++;
		block_shared.answer.bytes += bytes;
	}
	__asm__ volatile ("dmb sy");
	block_shared.answer.answered = request;
	clean_dcache((uint64_t)(uintptr_t)&block_shared.answer,
	    (uint64_t)(uintptr_t)&block_shared.answer + sizeof(block_shared.answer));
}

static void
charger_start(void)
{
	static const efi_guid charger_ex_guid = QCOM_CHARGER_EX_GUID;
	static const efi_guid qcom_charger_guid = QCOM_CHARGER_GUID;
	efi_status ex_status, qcom_status, init_status = 0;

	if (charger_enabled || PLAT != &platform_redwood) {
		return;
	}
	ex_status = BS->locate_protocol(&charger_ex_guid, NULL, (void **)&CHARGER_EX);
	qcom_status = BS->locate_protocol(&qcom_charger_guid, NULL, (void **)&QCOM_CHARGER);
	if (!EFI_ERROR(qcom_status) && QCOM_CHARGER != NULL) {
		/* Re-open the driver's status path after QcomChargerApp handed off to the OS. */
		init_status = QCOM_CHARGER->initialize(1);
	}
	charger_enabled = (!EFI_ERROR(ex_status) && CHARGER_EX != NULL) ||
	    (!EFI_ERROR(qcom_status) && QCOM_CHARGER != NULL);
	print("battery: ChargerEx=%x QcomCharger=%x init=%x shared=%x\n", ex_status, qcom_status, init_status,
	    (uint64_t)(uintptr_t)&charger_shared);
	charger_poll();
	print("battery: flags=%x SOC=%d%% V=%d mV I=%d mA T=%d C action=%d\n", (uint64_t)charger_shared.flags,
	    (uint64_t)(int64_t)charger_shared.soc_percent, (uint64_t)(int64_t)charger_shared.voltage_mv,
	    (uint64_t)(int64_t)charger_shared.current_ma, (uint64_t)(int64_t)charger_shared.temperature_c,
	    (uint64_t)charger_shared.charger_action);
}

/* For the record: how much the kernel on the other core has logged so far, and the end of it. */
static void
note_kernel_progress(const struct kernel_live *live, uint64_t slide, uint64_t seconds)
{
	const char *log;
	uint32_t len, from;

	if (live == NULL) {
		print("%d s\n", seconds);
		return;
	}
	log = (const char *)(live->log + slide);
	/* its first words are written with the caches off: look at memory */
	flush_dcache(live->log_len + slide, live->log_len + slide + 4);
	len = *(volatile uint32_t *)(live->log_len + slide);
	if (len > live->log_head + live->log_ring) {
		len = 0;
	}
	from = len > 240 ? len - 240 : 0;
	flush_dcache((uint64_t)(uintptr_t)log + from, (uint64_t)(uintptr_t)log + len);
	print("%d s: the kernel has logged %d bytes, heartbeat %d; the last of it:\n", seconds, (uint64_t)len, live->heartbeat);
	for (uint32_t i = from; i < len; i++) {
		put_char(log[i] >= 0x20 && log[i] < 0x7f ? log[i] : log[i] == '\n' ? '\n' : '.');
	}
	print("\n");
}

/*
 * A thread id, looked up in the table the kernel filled while it was alive. Nothing is walked here:
 * a process or a thread is in the kernel's heap, which "pa = va + slide" does not reach (see struct
 * kernel_thread_table). The table itself is in the kernel's image, which it does.
 */
#define HK_RAM_LOW      0x80000000ull
#define HK_RAM_HIGH     0x200000000ull     /* the phone's whole window: 2 GiB .. 8 GiB */

static int
hk_readable(uint64_t address)
{
	return (address & 7) == 0 && address >= HK_RAM_LOW && address < HK_RAM_HIGH;
}

static const struct kernel_thread_table *
names_table_of(const struct kernel_live *live, uint64_t slide)
{
	const struct kernel_thread_table *table;

	if (live->threads == 0 || slide == 0 || !hk_readable(live->threads + slide)) {
		return NULL;
	}
	table = (const struct kernel_thread_table *)(uintptr_t)(live->threads + slide);
	/*
	 * The line is flushed before anything is read out of it: the kernel wrote it through its own
	 * cache, and the loader's copy of that line may still be the one it wrote while loading the
	 * image -- a zero count that no later read would notice.
	 */
	flush_dcache((uint64_t)(uintptr_t)table, (uint64_t)(uintptr_t)table + sizeof(*table));
	if (table->cap != HK_THREAD_ROWS || table->count > HK_THREAD_ROWS) {
		return NULL;
	}
	return table;
}

static const struct kernel_thread_row *
find_thread_row(const struct kernel_live *live, uint64_t slide, uint32_t tid)
{
	const struct kernel_thread_table *table = names_table_of(live, slide);

	if (table == NULL) {
		return NULL;
	}
	for (uint32_t i = 0; i < table->count; i++) {
		if (table->rows[i].tid == tid) {
			return &table->rows[i];
		}
	}
	return NULL;
}

/*
 * A kernel that stops inside a thread call cannot say so in its own log: the call out never returns to
 * the loop that would write the next line. osfmk/kern/thread_call.c leaves the function it is in, the
 * thread running it and the call that last came back in three words that outlive it (loader_live.tc_*),
 * and the function's address resolves against the kernel's symbols.
 */
static int
hk_word_readable(uint64_t address)
{
	return address >= HK_RAM_LOW && address < HK_RAM_HIGH;
}

/*
 * One word out of the kernel, by its virtual address: the live block holds addresses, this side reads
 * physical memory, so the slide is added before the bounds are asked. Asking them of the address
 * before the conversion is asking about 0xfffffff0..., which is outside the window by construction --
 * and the answer "no" then reads as "the kernel published nothing", which is a different thing.
 */
static int
hk_kernel_word(const struct kernel_live *live, uint64_t slot, uint64_t *out)
{
	uint64_t pa;

	if (slot == 0) {
		return 0;
	}
	pa = slot + running_slide;
	if (!hk_word_readable(pa)) {
		return 0;
	}
	flush_dcache(pa, pa + 8);
	*out = *(volatile uint64_t *)(uintptr_t)pa;
	return 1;
}

/*
 * The same for a half word. hk_tc_tid is a uint32 in the middle of the kernel's data: taking eight
 * bytes from it carries whatever global follows into the number, and prints a thread id of four
 * thousand million.
 */
static int
hk_kernel_dword(const struct kernel_live *live, uint64_t slot, uint32_t *out)
{
	uint64_t pa;

	if (slot == 0) {
		return 0;
	}
	pa = slot + running_slide;
	if (!hk_word_readable(pa)) {
		return 0;
	}
	flush_dcache(pa, pa + 4);
	*out = *(volatile uint32_t *)(uintptr_t)pa;
	return 1;
}

/*
 * A run of bytes out of the kernel, by virtual address: the slide, the bounds, the cache, then the
 * copy. The reads the loader does of a stopped kernel are of memory it wrote with its cache on, so
 * a read without the invalidation returns what this side happened to have in its own cache from
 * before -- a number that looks plausible and is hours old. Every instrument goes through here.
 */
static int
hk_kernel_bytes(const struct kernel_live *live, uint64_t slot, void *dst, uint32_t len)
{
	uint64_t pa;

	if (slot == 0 || len == 0) {
		return 0;
	}
	pa = slot + running_slide;
	if (!hk_word_readable(pa) || !hk_word_readable(pa + len - 1)) {
		return 0;
	}
	flush_dcache(pa, pa + len);
	__builtin_memcpy(dst, (const void *)(uintptr_t)pa, len);
	return 1;
}

/* The line of the worker's loop each stage number stands for (osfmk/kern/thread_call.c). */
static const char *
hk_tc_stage_name(uint32_t stage)
{
	static const char *const names[] = {
		"not set",
		"woke up",
		"took the group's lock, interrupts off",
		"sched call registered",
		"a call is dequeued",
		"the lock is given up, calling out",
		"the call out came back",
		"reserved",
		"taking the group's lock again, interrupts off",
		"the lock is back",
		"the call is finished with",
		"nothing pending, going to wait",
		"on the wait queue",
		"about to block",
		"a block was asked for",
		"scheduling AST off, the wait asserted",
		"the scheduler has picked a thread",
		"thread_invoke entered",
		"the full context switch is next",
		"the scheduler picked the thread already running",
		"no kernel stack for it, choosing again",
		"the block returned",
		"stack handoff is next",
	};

	return stage < sizeof(names) / sizeof(names[0]) ? names[stage] : "past the end";
}

static void
print_thread_call(void)
{
	const struct kernel_live *live = running_live != NULL ? running_live : last_live;
	uint64_t func = 0, last = 0;
	uint32_t tid = 0, ticks = 0, stage = 0;

	print("\n== THE THREAD CALL IT STOPPED IN ==\n");
	if (live == NULL) {
		print(" no live block was left behind\n");
		print("== END OF THREAD CALL ==\n");
		return;
	}
	/*
	 * Printed whether or not there is anything to print: a section that is silently missing says
	 * "this kernel is too old to have the fields", and so does one that names the reason -- but only
	 * one of the two can be read off a photograph.
	 */
	(void)hk_kernel_dword(live, live->tc_tid, &tid);
	if (live->tc_func == 0 || live->tc_tid == 0) {
		print(" not published: this kernel's live block ends before tc_func\n");
	} else if (!hk_kernel_word(live, live->tc_func, &func) || !hk_kernel_word(live, live->tc_last, &last)) {
		print(" published, but the words are outside the window\n");
	} else if (func != 0) {
		print(" running %x, thread %d\n", func, (int)tid);
	} else {
		print(" between calls: the last to return was %x, thread %d\n", last, (int)tid);
	}
	/*
	 * Where in the worker's loop it stopped. The call out that came back and the absence of one
	 * running leave the loop itself as the place to look, and the loop has a dozen lines: this says
	 * which one, and the one it names is the line it did not come back from.
	 */
	if (hk_kernel_dword(live, live->tc_stage, &stage)) {
		uint32_t n = stage & 0xffu;

		print(" stopped at stage %d: %s\n", (int)n, hk_tc_stage_name(n));
		print(" this thread %d, the one the scheduler picked %d\n",
		    (int)((stage >> 20) & 0xfffu), (int)((stage >> 8) & 0xfffu));
	}
	/*
	 * How many times the periodic probe has run. init runs it once, from the startup function
	 * itself, before any process exists; anything above one is a tick that the thread call really
	 * delivered, and the number the table of names was read against.
	 */
	if (hk_kernel_dword(live, live->tick_count, &ticks)) {
		print(" the probe has run %d times\n", (int)ticks);
	}
	print("== END OF THREAD CALL ==\n");
}

/*
 * How the processor spent its last moments, in numbers the kernel counted while it still could.
 * When a machine goes quiet, these separate the three ways it can happen: it slept and nothing woke
 * it; it never slept but stopped on the way; or it keeps waking for something that is not the clock.
 * The counts run where the paths run (gic_v3_irq.c, rtclock.c, machine_routines.c, sched_prim.c).
 */
static void
print_where_the_time_went(void)
{
	const struct kernel_live *live = running_live != NULL ? running_live : last_live;
	uint64_t irq = 0, timer = 0, enter = 0, wake = 0, loop = 0, unowned = 0, last = 0;

	print("\n== WHERE THE PROCESSOR'S TIME WENT ==\n");
	if (live == NULL) {
		print(" no live block was left behind\n");
		print("== END OF TIME ==\n");
		return;
	}
	if (live->irq_total == 0) {
		print(" not published: this kernel counts no interrupts\n");
		print("== END OF TIME ==\n");
		return;
	}
	(void)hk_kernel_word(live, live->irq_total, &irq);
	(void)hk_kernel_word(live, live->timer_irq, &timer);
	(void)hk_kernel_word(live, live->idle_enter, &enter);
	(void)hk_kernel_word(live, live->idle_wake, &wake);
	(void)hk_kernel_word(live, live->idle_loop, &loop);
	(void)hk_kernel_word(live, live->unhandled_count, &unowned);
	(void)hk_kernel_word(live, live->unhandled_last, &last);

	print(" interrupts %d, of them the clock %d\n", (int)(uint32_t)irq, (int)(uint32_t)timer);
	print(" idle: entered %d, woke %d, rounds %d\n",
	    (int)(uint32_t)enter, (int)(uint32_t)wake, (int)(uint32_t)loop);
	if (unowned != 0) {
		print(" interrupts nobody owned %d, the last was %d\n", (int)(uint32_t)unowned, (int)last);
	}
	if (enter == 0) {
		print(" it never slept: it stopped on the way there\n");
	} else if (wake == 0) {
		print(" it slept and nothing woke it\n");
	} else if ((uint32_t)loop > 1000 && timer == 0) {
		print(" it kept waking for something that is not the clock\n");
	} else if ((uint32_t)loop > 1000) {
		print(" it was still going round the idle loop\n");
	} else {
		print(" it was asleep, and had woken before\n");
	}
	print("== END OF TIME ==\n");
}

/*
 * Who is alive. The name table (osfmk/arm64/loader_return.c: hk_threads) holds one row per thread,
 * written once a tick from the kernel's own process list; grouping the rows by pid says which
 * processes exist and how many threads each one has. A kernel that boots but never shows a screen
 * is asked this first: the process that should be there and is not says where the boot stopped.
 * Compact on purpose -- the console scrolls, and the log above it is worth more than the layout.
 */
static void
print_procs(void)
{
	const struct kernel_live *live = running_live != NULL ? running_live : last_live;
	const struct kernel_thread_table *table;
	uint32_t rows, i, kernel_threads = 0, column = 0;

	if (live == NULL) {
		return;
	}
	table = names_table_of(live, running_slide);
	if (table == NULL) {
		return;
	}
	rows = table->count;
	if (rows > HK_THREAD_ROWS) {
		rows = HK_THREAD_ROWS;
	}
	print("\n== THE PROCESSES (%d in the last walk, %d threads) ==\n ", table->procs, rows);
	for (i = 0; i < rows; i++) {
		uint32_t pid = table->rows[i].pid, n = 0, k;
		char text[160];
		uint32_t len = 0;

		if (pid == 0) {
			kernel_threads++;
			continue;
		}
		/* the first row of this pid prints the process; later rows of it only count */
		for (k = 0; k < i; k++) {
			if (table->rows[k].pid == pid) {
				break;
			}
		}
		if (k != i) {
			continue;
		}
		for (k = i; k < rows; k++) {
			if (table->rows[k].pid == pid) {
				n++;
			}
		}
		/* pid:name(n) */
		text[len++] = ' ';
		{
			char digits[12];
			uint32_t d = 0, v = pid;

			do {
				digits[d++] = (char)('0' + v % 10);
				v /= 10;
			} while (v != 0);
			while (d > 0) {
				text[len++] = digits[--d];
			}
		}
		text[len++] = ':';
		for (k = 0; k < sizeof(table->rows[i].comm) - 1 && table->rows[i].comm[k] != 0 && len < sizeof(text) - 12; k++) {
			text[len++] = table->rows[i].comm[k];
		}
		text[len++] = '(';
		if (n >= 10) {
			text[len++] = (char)('0' + n / 10);
		}
		text[len++] = (char)('0' + n % 10);
		text[len++] = ')';
		/*
		 * Then each thread with the state the kernel had it in. Marks, not initials: U and W are a
		 * pixel apart in a console font, and the difference between "parked on something that can
		 * wake it" and "parked where nothing can" is the whole question. + runnable, - waiting,
		 * ! uninterruptible, ~ suspended, ? none of those.
		 */
		if (n <= 12) {
			uint32_t t = 0;

			for (k = i; k < rows && t < n; k++) {
				char digits[12];
				uint32_t d = 0, v, st;

				if (table->rows[k].pid != pid) {
					continue;
				}
				t++;
				if (len + 8 >= sizeof(text)) {
					break;
				}
				text[len++] = ' ';
				v = table->rows[k].tid;
				do {
					digits[d++] = (char)('0' + v % 10);
					v /= 10;
				} while (v != 0 && d < sizeof(digits));
				while (d > 0) {
					text[len++] = digits[--d];
				}
				st = table->rows[k].reserved;
				if ((st & 0x04) != 0) {
					text[len++] = '+';
				} else if ((st & 0x08) != 0) {
					text[len++] = '!';
				} else if ((st & 0x01) != 0) {
					text[len++] = '-';
				} else if ((st & 0x02) != 0) {
					text[len++] = '~';
				} else {
					text[len++] = '?';
				}
			}
		}

		if (column != 0 && column + len > 92) {
			put_char('\n');
			put_char(' ');
			column = 1;
		}
		for (k = 0; k < len; k++) {
			put_char(text[k]);
		}
		column += len;
	}
	print("\n kernel threads: %d\n", kernel_threads);
	print(" thread marks: + runnable, - waiting, ! uninterruptible, ~ suspended\n");
	print("== END OF PROCESSES ==\n");
}

/*
 * Which processes are alive, and how many of their threads the kernel has taken and not given back.
 *
 * The table above answers the same question, but it prints every process it saw, and the bottom of
 * the glass holds fifty lines: what survives the scroll is the end of a list of a hundred and
 * seventy, which is the one part of it that says nothing.  This keeps the processes a boot is made
 * of -- the ones with threads to spare -- and prints beside each the one number the full table
 * leaves out: how many of its threads are parked where nothing can wake them.  A boot that stops
 * with a process in that state has stopped in a driver; one that stops with every thread merely
 * waiting has stopped on a message that no service is going to send.
 */
/*
 * The processes' own words, kept for the bottom of the page.
 *
 * The kernel copies the first bytes of every write to fd 1 or 2 into its log, prefixed "hk-say"
 * (bsd/kern/sys_generic.c). Those lines land in the middle of the tail above -- thirty lines higher
 * than a photograph reaches -- so they are lifted out here, while the log is being read, and printed
 * last of all.
 */
#define SAID_KEEP   20              /* lines kept: the last of them, and each one now carries */
#define SAID_TEXT   150             /* a service name instead of a cut-off prefix */

static char said_line[SAID_KEEP][SAID_TEXT + 1];
static uint32_t said_have, said_next, said_all;

static void
collect_said(const char *klog, uint64_t klog_len)
{
	uint64_t ls = 0, i;

	said_have = said_next = said_all = 0;
	for (i = 0; i <= klog_len; i++) {
		uint64_t len, at, take;

		if (i < klog_len && klog[i] != '\n') {
			continue;
		}
		len = i - ls;
		for (at = 0; at + 6 <= len; at++) {
			if (klog[ls + at] == 'h' && klog[ls + at + 1] == 'k' && klog[ls + at + 2] == '-' &&
			    klog[ls + at + 3] == 's' && klog[ls + at + 4] == 'a' && klog[ls + at + 5] == 'y') {
				take = len - at;
				if (take > SAID_TEXT) {
					take = SAID_TEXT;
				}
				memcpy(said_line[said_next], klog + ls + at, take);
				said_line[said_next][take] = 0;
				said_next = (said_next + 1) % SAID_KEEP;
				if (said_have < SAID_KEEP) {
					said_have++;
				}
				said_all++;
				break;
			}
		}
		ls = i + 1;
	}
}

/*
 * The four numbers, lifted out of the log the same way, for one reason: the kernel prints them before
 * it hands control back, the loader's report follows them, and the glass keeps only the last fifty
 * lines of that report. Every boot so far photographed the report and never the numbers -- the count
 * of lines the console was spared, and what one thread of plain arithmetic cost.
 */
#define NUM_KEEP 4
#define NUM_TEXT 150

static char num_line[NUM_KEEP][NUM_TEXT + 1];
static uint32_t num_have, num_next;

static void
collect_nums(const char *klog, uint64_t klog_len)
{
	static const char *const want[] = { "hknum:", "one thread took" };
	uint64_t ls = 0, i;

	num_have = num_next = 0;
	for (i = 0; i <= klog_len; i++) {
		uint64_t len, at, take;
		uint32_t w;

		if (i < klog_len && klog[i] != '\n') {
			continue;
		}
		len = i - ls;
		for (w = 0; w < sizeof(want) / sizeof(want[0]); w++) {
			uint64_t n = 0;

			while (want[w][n] != 0) {
				n++;
			}
			if (!line_has(klog + ls, len, want[w])) {
				continue;
			}
			/* the sentence itself, not the "hk-say name(pid) fd2:" written in front of it */
			for (at = 0; at + n <= len; at++) {
				if (line_has(klog + ls + at, len - at, want[w])) {
					break;
				}
			}
			take = len - at;
			if (take > NUM_TEXT) {
				take = NUM_TEXT;
			}
			memcpy(num_line[num_next], klog + ls + at, take);
			num_line[num_next][take] = 0;
			num_next = (num_next + 1) % NUM_KEEP;
			if (num_have < NUM_KEEP) {
				num_have++;
			}
			break;
		}
		ls = i + 1;
	}
}

static void
print_nums(void)
{
	uint32_t i, at;

	print("\n== THE NUMBERS, AT THE FOOT OF THE PAGE ==\n");
	if (num_have == 0) {
		print(" (neither kind of line reached the log)\n");
		return;
	}
	for (i = 0; i < num_have; i++) {
		at = num_have < NUM_KEEP ? i : (num_next + i) % NUM_KEEP;
		print(" %s\n", num_line[at]);
	}
}

static void
print_said(void)
{
	uint32_t i, at;

	print("\n== WHAT THE PROCESSES PUT ON fd 1 AND 2: %u sentences, the last %u ==\n", said_all, said_have);
	if (said_have == 0) {
		print(" (nothing was copied: no process writes there, or the hook never fired)\n");
		return;
	}
	for (i = 0; i < said_have; i++) {
		at = said_have < SAID_KEEP ? i : (said_next + i) % SAID_KEEP;
		print(" %s\n", said_line[at]);
	}
}

static void
print_parked(void)
{
	const struct kernel_live *live = running_live != NULL ? running_live : last_live;
	const struct kernel_thread_table *table;
	uint32_t rows, i, j, threads = 0, stuck = 0, user_stuck = 0, waiting = 0, runnable = 0;
	uint32_t shown = 0, listed = 0;

	if (live == NULL) {
		return;
	}
	table = names_table_of(live, running_slide);
	if (table == NULL) {
		return;
	}
	rows = table->count;
	if (rows > HK_THREAD_ROWS) {
		rows = HK_THREAD_ROWS;
	}
	for (i = 0; i < rows; i++) {
		uint32_t st = table->rows[i].reserved;

		threads++;
		if ((st & 0x08) != 0) {
			stuck++;
			if (table->rows[i].pid != 0) {
				user_stuck++;
			}
		} else if ((st & 0x04) != 0) {
			runnable++;
		} else if ((st & 0x01) != 0) {
			waiting++;
		}
	}
	print("\n== WHO IS PARKED: %u processes, %u threads; %u stuck, %u waiting, %u runnable ==\n",
	    table->procs, threads, stuck, waiting, runnable);

	/*
	 * The ones a signal cannot wake: TH_UNINT. Each of these is a thread standing inside the kernel
	 * with no way out but the return that is not coming, so each one names the driver that took it
	 * and did not give it back. The address is thread->continuation -- where it will resume if it
	 * ever does -- and it resolves against the kernel's own symbol table.
	 */
	if (user_stuck != 0) {
		print(" stuck, thread by thread:\n");
		for (i = 0; i < rows && listed < 3; i++) {
			uint32_t pid = table->rows[i].pid;
			char name[17];

			/*
			 * pid 0 is the kernel's own threads: pageout, the thread-call daemon, the scheduler's
			 * maintenance thread. They assert_wait with THREAD_UNINT by design, so every one of them
			 * reads as stuck and none of them is. The question is about the processes a boot is made
			 * of, so the kernel's are left out of this list.
			 */
			if (pid == 0 || (table->rows[i].reserved & 0x08) == 0) {
				continue;
			}
			memcpy(name, table->rows[i].comm, sizeof(name) - 1);
			name[sizeof(name) - 1] = 0;
			print("  %s(%u) tid %u at %llx\n", name, pid, table->rows[i].tid,
			    table->rows[i].continuation);
			listed++;
		}
	}

	/* And the processes a boot is made of, with how many of their threads are parked. */
	for (i = 0; i < rows && 0; i++) {
		uint32_t pid = table->rows[i].pid, n = 0, s = 0;
		uint64_t at = 0;
		char name[17];

		if (pid == 0) {
			continue;
		}
		/* the first row of this pid prints the process; later rows of it only count */
		for (j = 0; j < i; j++) {
			if (table->rows[j].pid == pid) {
				break;
			}
		}
		if (j != i) {
			continue;
		}
		for (j = i; j < rows; j++) {
			if (table->rows[j].pid != pid) {
				continue;
			}
			n++;
			if ((table->rows[j].reserved & 0x08) != 0) {
				s++;
				at = table->rows[j].continuation;
			}
		}
		if (s == 0 && n < 6) {
			continue;
		}
		memcpy(name, table->rows[i].comm, sizeof(name) - 1);
		name[sizeof(name) - 1] = 0;
		print(" %s(%u) %u threads", name, pid, n);
		if (s != 0) {
			print(", %u stuck at %llx", s, at);
		}
		print("\n");
		shown++;
	}
}


/*
 * Whether the services the boot passes through are there at all. The process table above answers
 * this too, but only by being read line by line; the chain from a kernel that boots to a picture
 * goes launchd -> lsd -> containermanagerd -> installd, and a name that is not in the table at
 * all is a different fault from one whose threads are all waiting.
 */
static uint32_t
text_uint(char *dst, uint32_t v)
{
	char tmp[12];
	uint32_t n = 0, i;

	do {
		tmp[n++] = (char)('0' + v % 10);
		v /= 10;
	} while (v != 0);
	for (i = 0; i < n; i++) {
		dst[i] = tmp[n - 1 - i];
	}
	return n;
}

static int
name_is(const char *comm, uint64_t n, const char *want)
{
	uint64_t cl = 0, i;

	/* p_comm is capped at 16 characters, so a row can hold a shortened name and no terminator */
	while (cl < n && comm[cl] != 0) {
		cl++;
	}
	{
		uint64_t wl = str_len(want), m = cl < wl ? cl : wl;

		/*
		 * Either name may be the longer one. p_comm is cut at 16, and a binary started from a
		 * path can carry a suffix the short name does not have ("launchd" is on this machine
		 * "launchd-darw..."), which is exactly the case that made launchd look absent.
		 */
		if (m < 3) {
			return 0;
		}
		for (i = 0; i < m; i++) {
			if (comm[i] != want[i]) {
				return 0;
			}
		}
	}
	return 1;
}

static void
print_services(void)
{
	static const char *const names[] = {
		"launchd", "lsd", "containermanagerd", "installd", "runningboardd",
		"backboardd", "SpringBoard", "configd", "xpcproxy",
	};
	const struct kernel_live *live = running_live != NULL ? running_live : last_live;
	const struct kernel_thread_table *table;
	uint32_t rows, i, k, column = 1;

	if (live == NULL) {
		return;
	}
	table = names_table_of(live, running_slide);
	if (table == NULL) {
		return;
	}
	rows = table->count;
	if (rows > HK_THREAD_ROWS) {
		rows = HK_THREAD_ROWS;
	}
	print("\n== THE SERVICES ON THE WAY TO A PICTURE ==\n");
	for (k = 0; k < sizeof(names) / sizeof(names[0]); k++) {
		char text[72];
		uint32_t len = 0, pid = 0, threads = 0, j, first = rows;
		const char *nm = names[k];

		for (i = 0; i < rows; i++) {
			if (!name_is(table->rows[i].comm, sizeof(table->rows[i].comm), nm)) {
				continue;
			}
			if (pid == 0) {
				pid = table->rows[i].pid;
				first = i;
			}
			threads++;
		}
		text[len++] = ' ';
		for (j = 0; nm[j] != 0 && len < sizeof(text) - 24; j++) {
			text[len++] = nm[j];
		}
		if (pid == 0) {
			const char *miss = " MISSING";
			for (j = 0; miss[j] != 0; j++) {
				text[len++] = miss[j];
			}
		} else {
			text[len++] = ' ';
			len += text_uint(text + len, pid);
			text[len++] = '(';
			len += text_uint(text + len, threads);
			text[len++] = ')';
			/* and the name the kernel actually holds, so a short name above can be matched to it */
			text[len++] = ' ';
			text[len++] = '"';
			for (j = 0; j < sizeof(table->rows[first].comm) - 1 && table->rows[first].comm[j] != 0; j++) {
				text[len++] = table->rows[first].comm[j];
			}
			text[len++] = '"';
		}
		text[len++] = '\n';
		for (j = 0; j < len; j++) {
			put_char(text[j]);
		}
		column += len;
	}
	print("\n %u rows for %u processes, the walk %s\n", table->count, table->procs,
	    table->walking != 0 ? "never finished" : "finished");
	print("\n== END OF SERVICES ==\n");
}


/*
 * What failed, and how often, over the whole run. The console keeps the last ten lines, which is
 * what was failing in the last hundredth of a second; a boot that has been failing since it started
 * needs the count. Every failed system call passes through bsd/dev/arm/systemcalls.c, and that
 * keeps the count there.
 */
struct kernel_sysfail {
	uint32_t syscode;
	uint32_t err;
	uint32_t count;
	uint32_t reserved;
	char name[24];
	uint32_t reserved2[2];
};

static const char *fs_errname(uint32_t e);

static void
print_syscalls(void)
{
	const struct kernel_live *live = running_live != NULL ? running_live : last_live;
	uint32_t n = 0, i;

	print("\n== WHAT FAILED, AND HOW OFTEN (the whole run) ==\n");
	if (live == NULL || live->sysfail == 0 || live->sysfail_n == 0) {
		print(" nothing was counted\n== END OF FAILURES ==\n");
		return;
	}
	(void)hk_kernel_dword(live, live->sysfail_n, &n);
	if (n == 0) {
		print(" nothing failed\n== END OF FAILURES ==\n");
		return;
	}
	static struct kernel_sysfail rec[24];
	uint32_t got = 0, shown;

	if (n > 24) {
		n = 24;
	}
	for (i = 0; i < n; i++) {
		if (!hk_kernel_bytes(live, live->sysfail + 48ull * i, &rec[got], sizeof(rec[0]))) {
			continue;
		}
		rec[got].name[sizeof(rec[0].name) - 1] = 0;
		got++;
	}
	/*
	 * Most often first. The slots fill in the order things were first seen, which puts the one
	 * failure the whole boot is made of wherever it happens to have landed.
	 */
	for (i = 1; i < got; i++) {
		struct kernel_sysfail tmp = rec[i];
		uint32_t k = i;

		while (k > 0 && rec[k - 1].count < tmp.count) {
			rec[k] = rec[k - 1];
			k--;
		}
		rec[k] = tmp;
	}
	shown = got < 6 ? got : 6;
	for (i = 0; i < shown; i++) {
		print(" %s x %u e%u", rec[i].name, rec[i].count, rec[i].err);
		if (rec[i].err > 0xffffu) {
			print(" (0x%x)", rec[i].err);
		} else if (fs_errname(rec[i].err)[0] != 0) {
			print(" %s", fs_errname(rec[i].err));
		}
		print("\n");
	}
	print("== END OF FAILURES ==\n");
}

/*
 * The same failures once more, with the two things a count cannot carry: which process was looking,
 * and at what. A boot that never finishes is not failing at everything -- it is failing at one thing
 * ten thousand times, and that one thing has a name in the filesystem.
 *
 * The record is kept by bsd/dev/arm/systemcalls.c, one slot per (process, call, error, path). The
 * path is kept as its beginning and its last name: the beginning says which part of the system, and
 * the last name is the file.
 */
struct kernel_procfail {
	char comm[16];
	char dir[56];                   /* the directory, three levels down: one line per place */
	char leaf[32];                  /* an example of the name it was after there */
	uint32_t syscode;
	uint32_t err;
	uint32_t count;
	uint32_t reserved;
};

/* does s hold w? the loader has no strstr, and this is the whole of what it needed one for */
static int
pf_has(const char *s, const char *w)
{
	uint32_t n = 0, k;

	while (w[n] != 0) {
		n++;
	}
	for (; *s != 0; s++) {
		for (k = 0; k < n && s[k] == w[k]; k++) {
		}
		if (k == n) {
			return 1;
		}
	}
	return 0;
}

static void
print_procfail(void)
{
	const struct kernel_live *live = running_live != NULL ? running_live : last_live;
	uint32_t n = 0, i;

	print("\n== WHO KEEPS FAILING, AND AT WHICH PATH ==\n");
	if (live == NULL || live->procfail == 0 || live->procfail_n == 0) {
		print(" nothing was counted\n== END OF PATHS ==\n");
		return;
	}
	(void)hk_kernel_dword(live, live->procfail_n, &n);
	if (n == 0) {
		print(" nothing failed at a path\n== END OF PATHS ==\n");
		return;
	}
	{
		struct kernel_procfail rec[24];
		uint32_t got = 0, shown;

		if (n > 24) {
			n = 24;
		}
		for (i = 0; i < n; i++) {
			if (!hk_kernel_bytes(live, live->procfail + 120ull * i, &rec[got], sizeof(rec[0]))) {
				continue;
			}
			rec[got].comm[sizeof(rec[0].comm) - 1] = 0;
			rec[got].dir[sizeof(rec[0].dir) - 1] = 0;
			rec[got].leaf[sizeof(rec[0].leaf) - 1] = 0;
			/*
			 * dyld looks for every library in six places and finds it in one: five ENOENTs per image
			 * is the design, and it would be the whole list. A library that is really missing says so
			 * in the console instead -- "Symbol not found" -- which is the section above this one.
			 */
			if (pf_has(rec[got].leaf, ".dylib") || pf_has(rec[got].dir, "dyld")) {
				continue;
			}
			got++;
		}
		/*
		 * The ones that happened most, first. The kernel keeps them in the order they were first
		 * seen, which is the order of the first sixteen distinct places the boot touched -- and
		 * those are almost all one-offs. What matters is where the ten thousand went.
		 */
		for (i = 1; i < got; i++) {
			struct kernel_procfail tmp = rec[i];
			uint32_t k = i;

			while (k > 0 && rec[k - 1].count < tmp.count) {
				rec[k] = rec[k - 1];
				k--;
			}
			rec[k] = tmp;
		}
		shown = got < 3 ? got : 3;
		for (i = 0; i < shown; i++) {
			const char *p = rec[i].dir;
			uint32_t len = 0;

			/* the tail of the path is the part that names the thing, and the screen is 44 columns */
			while (p[len] != 0) {
				len++;
			}
			if (len > 26) {
				print(" ..");
				p += len - 26;
			}
			print(" %u %s e%u %s/", rec[i].count, rec[i].comm, rec[i].err, p);
			print("%s\n", rec[i].leaf[0] != 0 ? rec[i].leaf : "(no path)");
		}
	}
	print("== END OF PATHS ==\n");
}

/*
 * The short page's version of the two failure tables. A boot whose xpcproxy spawns all
 * come back with pid -1 needs the errno, not another quotation from the console: the kernel
 * counts every refused call by (call, error) and again by (process, call, error, path).
 * Two lines of each fit in the seven lines the old "what went wrong" section used.
 */
static void
print_fail_short(void)
{
	const struct kernel_live *live = running_live != NULL ? running_live : last_live;
	static struct kernel_sysfail sf[24];
	static struct kernel_procfail pf[24];
	uint32_t n = 0, i, j, got = 0;

	print("\n== WHAT KEPT FAILING ==\n");
	if (live == NULL) {
		return;
	}
	if (live->sysfail != 0 && live->sysfail_n != 0) {
		(void)hk_kernel_dword(live, live->sysfail_n, &n);
		if (n > 24) {
			n = 24;
		}
		got = 0;
		for (i = 0; i < n; i++) {
			if (!hk_kernel_bytes(live, live->sysfail + 48ull * i, &sf[got], sizeof(sf[0]))) {
				continue;
			}
			sf[got].name[sizeof(sf[0].name) - 1] = 0;
			got++;
		}
		for (i = 1; i < got; i++) {
			struct kernel_sysfail tmp = sf[i];

			j = i;
			while (j > 0 && sf[j - 1].count < tmp.count) {
				sf[j] = sf[j - 1];
				j--;
			}
			sf[j] = tmp;
		}
		/* Five, not two: the first two slots are always open/stat64 ENOENT from dyld's
		 * search, and a refused __mac_syscall or csops would otherwise never be seen. */
		for (i = 0; i < got && i < 5; i++) {
			print(" %s x%u e%u", sf[i].name, sf[i].count, sf[i].err);
			if (fs_errname(sf[i].err)[0] != 0) {
				print(" %s", fs_errname(sf[i].err));
			}
			print("\n");
		}
	}
	if (live->procfail != 0 && live->procfail_n != 0) {
		(void)hk_kernel_dword(live, live->procfail_n, &n);
		if (n > 24) {
			n = 24;
		}
		got = 0;
		for (i = 0; i < n; i++) {
			if (!hk_kernel_bytes(live, live->procfail + 120ull * i, &pf[got], sizeof(pf[0]))) {
				continue;
			}
			pf[got].comm[sizeof(pf[0].comm) - 1] = 0;
			pf[got].dir[sizeof(pf[0].dir) - 1] = 0;
			pf[got].leaf[sizeof(pf[0].leaf) - 1] = 0;
			if (pf_has(pf[got].leaf, ".dylib") || pf_has(pf[got].dir, "dyld")) {
				continue;      /* five ENOENTs per image is how dyld searches */
			}
			got++;
		}
		for (i = 1; i < got; i++) {
			struct kernel_procfail tmp = pf[i];

			j = i;
			while (j > 0 && pf[j - 1].count < tmp.count) {
				pf[j] = pf[j - 1];
				j--;
			}
			pf[j] = tmp;
		}
		for (i = 0; i < got && i < 2; i++) {
			const char *d = pf[i].dir;
			uint32_t dl = 0;

			while (d[dl] != 0) {
				dl++;
			}
			if (dl > 20) {
				d += dl - 20;      /* the end of the directory is the part that names it */
			}
			print(" %s e%u x%u %s | %s\n", pf[i].comm, pf[i].err, pf[i].count,
			    d, pf[i].leaf[0] != 0 ? pf[i].leaf : "(no path)");
		}
	}
}

/*
 * The one restart this boot was told to cause. A daemon wedged against something it will never get
 * cannot be talked out of it from here; the only move the kernel has is to end it and let launchd
 * start it again into a system that has moved on since. Whether that happened, and to whom, is one
 * line -- and whether the picture came back is the next screen.
 */
static void
print_nudge(void)
{
	const struct kernel_live *live = running_live != NULL ? running_live : last_live;
	uint32_t n = 0, i;

	if (live == NULL || live->nudge == 0) {
		return;
	}
	if (live->nudge_n != 0) {
		(void)hk_kernel_dword(live, live->nudge_n, &n);
	}
	if (n == 0) {
		print("\n== THE NUDGE == none was asked for\n");
		return;
	}
	if (n > 4) {
		n = 4;
	}
	/*
	 * One line per entry, because there is more than one entry: lsd is ended early to give the
	 * database seeding a second start, and SpringBoard is ended later so that a client which came up
	 * before the database existed has a chance to read one that does. Which of those two was enough
	 * is the whole question, and it is answered by which line says "killed".
	 */
	for (i = 0; i < n; i++) {
		uint32_t v[6];
		char name[24];
		uint32_t k;

		for (k = 0; k < 6; k++) {
			v[k] = 0;
			(void)hk_kernel_dword(live, live->nudge + 24ull * i + 4ull * k, &v[k]);
		}
		for (k = 0; k < sizeof(name); k++) {
			name[k] = 0;
		}
		if (live->nudge_names != 0) {
			(void)hk_kernel_bytes(live, live->nudge_names + 24ull * i, name, sizeof(name));
		}
		name[sizeof(name) - 1] = 0;
		print("\n== THE NUDGE == %s at %u s", name, v[0]);
		if (v[1] == 0) {
			print(": the second never came");
			continue;
		}
		print(": fired at %u s, stage %u", v[5], v[4]);
		if (v[2] != 0) {
			print(", killed pid %u", v[3]);
		} else {
			print(", killed nothing");
		}
	}
	print("\n");
	/*
	 * The stages say which line of the kill did it if a run stops there: 1 inside and walking the
	 * list, 2 the number found and the list let go of, 3 a live process behind it, 4 the signal in,
	 * 5 everything released. 101 no name, 102 no such process, 103 the number had gone, 104 it had
	 * been given to another process.
	 */
}

/*
 * Who has appeared. A start loop -- launchd starting a service that dies at once, over and over --
 * costs a fork, an exec and a whole dyld run each time and leaves the process count unchanged, so
 * nothing else on this screen would show it: not the count of processes, not the four names above,
 * not the map of who is where. It shows here, by name, in the order the pids were handed out.
 */
struct kernel_start {
	uint32_t pid;
	char comm[16];
};

static void
print_starts(void)
{
	const struct kernel_live *live = running_live != NULL ? running_live : last_live;
	uint32_t total = 0, high = 0, n, i;

	if (live == NULL || live->start == 0) {
		return;
	}
	(void)hk_kernel_dword(live, live->start_total, &total);
	(void)hk_kernel_dword(live, live->pid_max, &high);
	if (total == 0) {
		print("\n== WHO STARTED == no process took a new number while the walk ran\n");
		return;
	}
	n = total < 8 ? total : 8;
	print("\n== WHO STARTED == %u appeared, the highest pid %u; the last %u, newest first:", total, high, n);
	for (i = 0; i < n; i++) {
		struct kernel_start rec;
		uint32_t slot = (total - 1 - i) % 8;

		if (!hk_kernel_bytes(live, live->start + 20ull * slot, &rec, sizeof(rec))) {
			break;
		}
		rec.comm[sizeof(rec.comm) - 1] = 0;
		print(" %u %s", rec.pid, rec.comm);
	}
	print("\n");
}

/*
 * How far the run really got. Every other number here is relative to the tick, and a tick that
 * stopped being re-armed freezes all of them where it stopped -- after which the frames are divided
 * by the age the frozen tick claims, and a run that ended at three minutes reads as a healthy frame
 * rate. These two are absolute: when the tick last ran, and when the kernel handed control back.
 */
static void
print_clock(void)
{
	const struct kernel_live *live = running_live != NULL ? running_live : last_live;
	uint32_t last = 0, back = 0, ticks = 0;

	if (live == NULL || live->tick_last == 0) {
		return;
	}
	(void)hk_kernel_dword(live, live->tick_last, &last);
	(void)hk_kernel_dword(live, live->return_at, &back);
	if (live->tick_count != 0) {
		(void)hk_kernel_dword(live, live->tick_count, &ticks);
	}
	print("\n== THE CLOCK == tick %u ran last at %u s, ", ticks, last);
	if (back == 0) {
		print("control came back some other way\n");
	} else {
		print("control came back at %u s\n", back - 1);
	}
}

/*
 * The numbers a photograph has to carry, read out of the kernel's own memory rather than out of
 * its log.
 *
 * The log is a fixed buffer and it is full long before the window closes -- a megabyte and a half
 * of it goes in the first half-minute -- so what stands at its end is the first half-minute, not
 * the last. These are read straight from the kernel's globals, and they answer the two questions
 * the log was there to answer: whether the machine is still ticking, and whether anything is still
 * drawing. Frames over fifty-odd a second is the age of the last frame drawn, so a count far below
 * the uptime says the picture stopped being produced at that second.
 */
static void
print_short_numbers(void)
{
	const struct kernel_live *live = running_live != NULL ? running_live : last_live;
	uint32_t frames = 0, swaps = 0;

	print_clock();
	if (live == NULL || live->fb_pid == 0) {
		return;
	}
	(void) hk_kernel_dword(live, live->fb_frames, &frames);
	(void) hk_kernel_dword(live, live->fb_swaps, &swaps);
	print("== THE GLASS == %u frames reached the panel, %u swaps\n", frames, swaps);
	if (live->surf_lit != 0) {
		uint32_t lit = 0, seen = 0, best = 0, bx = 0, by = 0;

		(void) hk_kernel_dword(live, live->surf_lit, &lit);
		(void) hk_kernel_dword(live, live->surf_seen, &seen);
		(void) hk_kernel_dword(live, live->surf_best, &best);
		(void) hk_kernel_dword(live, live->surf_bx, &bx);
		(void) hk_kernel_dword(live, live->surf_by, &by);
		/*
		 * What the compositor handed over last. The apple alone lights about three thousand of the
		 * thirty-two thousand samples; a lock screen or a home screen lights twenty times that, and a
		 * frame that is nothing but black lights none. So this one line says whether SpringBoard ever
		 * gave the glass a picture of its own.
		 */
		print("   the last frame it handed over: %u of %u samples lit, brightest %u at %u,%u\n",
		    lit, seen, best, bx, by);
	}
	/*
	 * Who is holding the glass. backboardd owns the display and composites for whoever asks;
	 * SpringBoard is the one that has to ask. The name here is the process that made the last
	 * swap, and the size is the surface it painted -- so a boot that reached the lock screen and
	 * a boot where nobody ever asked for a display look different on this line alone.
	 */
	if (live->fb_comm != 0) {
		char nm[17];
		uint32_t pid = 0, w = 0, h = 0;

		for (unsigned i = 0; i < sizeof(nm); i++) {
			nm[i] = 0;
		}
		(void) hk_kernel_bytes(live, live->fb_comm, nm, sizeof(nm) - 1);
		nm[sizeof(nm) - 1] = 0;
		(void) hk_kernel_dword(live, live->fb_pid, &pid);
		if (live->surf_w != 0) {
			(void) hk_kernel_dword(live, live->surf_w, &w);
			(void) hk_kernel_dword(live, live->surf_h, &h);
		}
		print("   it was handed over by %s(%u), painted %ux%u\n", nm, pid, w, h);
	}

}

/*
 * What the disk says, as opposed to what the stacks say.

 *
 * A thread stopped inside a fetch is one fault if the fetch will never return, and another if it
 * already returned and the caller never looked. Both look the same on a stack. The disk does not
 * lie about it: the file lsd exists to write is either there, with a size, or it is not. Every
 * line below is one path the first boot writes, in the order it writes them.
 */
struct kernel_fspath {
	char path[96];
	uint64_t size;                  /* only for a file */
	uint32_t err;                   /* 0: it is there */
	uint32_t kind;                  /* 0 neither, 1 directory, 2 anything else */
};

static void
print_disk(void)
{
	const struct kernel_live *live = running_live != NULL ? running_live : last_live;
	uint32_t n = 0, i;

	if (live == NULL || live->fspaths == 0) {
		return;
	}
	(void)hk_kernel_dword(live, live->fspath_n, &n);
	if (n == 0) {
		return;
	}
	if (n > 16) {
		n = 16;
	}
	print("\n== WHAT THE DISK SAYS ==");
	for (i = 0; i < n; i++) {
		struct kernel_fspath rec;

		if (!hk_kernel_bytes(live, live->fspaths + 112ull * i, &rec, sizeof(rec))) {
			break;
		}
		rec.path[sizeof(rec.path) - 1] = 0;
		if (rec.err != 0) {
			print("\n e%u  %s", rec.err, rec.path);
		} else if (rec.kind == 1) {
			print("\n dir  %s", rec.path);
		} else {
			print("\n %u KB  %s", (uint32_t)(rec.size >> 10), rec.path);
		}
	}
	print("\n");
}

/*
 * Whether the volume will take a write.
 *
 * Every path in the census above can be absent for two reasons that look the same from here:
 * the daemon that was to create it never ran, or it ran and the volume refused. The mount flags
 * separate them, and the create attempt is the one answer a flag cannot give -- a volume can be
 * mounted read-write and still refuse, for space or for ownership.
 */
static void
print_mount(void)
{
	const struct kernel_live *live = running_live != NULL ? running_live : last_live;
	uint64_t root_flags = 0, var_flags = 0, bfree = 0, blocks = 0;
	uint32_t root_errno = 0, var_errno = 0, create = 0;
	char root_type[16], var_type[16];

	if (live == NULL || live->fs_var_flags == 0) {
		return;
	}
	if (!hk_kernel_bytes(live, live->fs_var_flags, &var_flags, sizeof(var_flags))) {
		return;
	}
	(void)hk_kernel_bytes(live, live->fs_root_flags, &root_flags, sizeof(root_flags));
	(void)hk_kernel_bytes(live, live->fs_var_bfree, &bfree, sizeof(bfree));
	(void)hk_kernel_bytes(live, live->fs_var_blocks, &blocks, sizeof(blocks));
	(void)hk_kernel_bytes(live, live->fs_root_errno, &root_errno, 4);
	(void)hk_kernel_bytes(live, live->fs_var_errno, &var_errno, 4);
	(void)hk_kernel_bytes(live, live->fs_create_errno, &create, 4);
	root_type[0] = 0;
	var_type[0] = 0;
	if (live->fs_root_type != 0) {
		(void)hk_kernel_bytes(live, live->fs_root_type, root_type, sizeof(root_type) - 1);
	}
	if (live->fs_var_type != 0) {
		(void)hk_kernel_bytes(live, live->fs_var_type, var_type, sizeof(var_type) - 1);
	}
	root_type[sizeof(root_type) - 1] = 0;
	var_type[sizeof(var_type) - 1] = 0;

	print("\n== WILL IT TAKE A WRITE ==\n");
	print(" /            %s  flags 0x%x%s  lookup %d\n", root_type, (unsigned)root_flags,
		(root_flags & 1u) != 0 ? "  READ ONLY" : "", (int)root_errno);
	print(" /private/var %s  flags 0x%x%s  lookup %d\n", var_type, (unsigned)var_flags,
		(var_flags & 1u) != 0 ? "  READ ONLY" : "", (int)var_errno);
	print(" free %u of %u blocks\n", (unsigned)bfree, (unsigned)blocks);
	if (create == 0) {
		print(" making /private/var/mobile/.hk-probe: ok\n");
	} else {
		print(" making /private/var/mobile/.hk-probe: refused, e%d\n", (int)create);
	}
	}

#define KUS_MAGIC   0x4b545355u
#define KUS_HDR     24                  /* magic, count, slide, procs, at us */
#define KUS_STRIDE  176                 /* { proc[20], name[20], tid, state, pc, lr, fp, n, -, frames[12] } */
#define KUS_SHOW    6                   /* rows printed: one a thread, or one a process in census mode */

static uint32_t
kus32(const uint8_t *p)
{
	uint32_t v;

	memcpy(&v, p, sizeof(v));
	return v;
}

static uint64_t
kus64(const uint8_t *p)
{
	uint64_t v;

	memcpy(&v, p, sizeof(v));
	return v;
}

/*
 * The number a thread is standing in, turned into the call's name.
 *
 * The loader holds no syscall table and never will: the kernel already has one and copies the name
 * into the histogram's slots. A process name and a number are enough to ask it there. Without this,
 * the bottom of the page says "sys 515" and leaves the reader to know that 515 is ulock_wait.
 */
static void
sys_name_for(const struct kernel_live *live, const char *comm, int32_t code, char *out, uint32_t outlen)
{
	struct { uint32_t pid; int32_t code; uint32_t count, r; char comm[20]; char name[24]; } row;
	uint32_t n = 0, i, k;

	out[0] = 0;
	if (live == NULL || live->syscnt == 0 || live->syscnt_n == 0) {
		return;
	}
	(void)hk_kernel_dword(live, live->syscnt_n, &n);
	if (n > 96) {
		n = 96;
	}
	for (i = 0; i < n; i++) {
		if (!hk_kernel_bytes(live, live->syscnt + 60ull * i, &row, sizeof(row))) {
			continue;
		}
		if (row.code != code) {
			continue;
		}
		for (k = 0; k < 19 && comm[k] != 0 && row.comm[k] == comm[k]; k++) {
		}
		if (comm[k] != 0 || row.comm[k] != 0) {
			continue;
		}
		for (k = 0; k + 1 < outlen && k < sizeof(row.name) && row.name[k] != 0; k++) {
			out[k] = row.name[k];
		}
		out[k] = 0;
		return;
	}
	/*
	 * A thread that entered its call before the kernel began counting has no row in that
	 * histogram. The numbers a parked UI process is most likely to be standing in are
	 * from bsd/kern/syscalls.master; name them here so the page says "workq_kernreturn"
	 * instead of "call 368" and "psynch_mutexwait" instead of "call 301".
	 */
	{
		static const struct { int32_t code; const char *name; } fallback[] = {
			{ 301, "psynch_mutexwait" },
			{ 302, "psynch_mutexdrop" },
			{ 312, "psynch_cvwait" },
			{ 327, "kevent_qos" },
			{ 334, "semwait_signal" },
			{ 368, "workq_kernreturn" },
			{ 515, "ulock_wait" },
			{ 544, "ulock_wait2" },
		};
		uint32_t fn = (uint32_t)(sizeof(fallback) / sizeof(fallback[0]));

		for (i = 0; i < fn; i++) {
			if (fallback[i].code == code) {
				for (k = 0; k + 1 < outlen && fallback[i].name[k] != 0; k++) {
					out[k] = fallback[i].name[k];
				}
				out[k] = 0;
				return;
			}
		}
	}
}

/*
 * The arguments this boot was given, printed on the last lines of the page.
 *
 * The sampler that reports where the threads stand is armed by a boot argument.  One boot went by
 * with that argument silently missing: the page said "no snapshot was taken" and there was no way
 * to tell from the photograph whether the sampler had declined or had never been asked.  So the
 * line the kernel was handed is printed last, where it cannot be missed again.
 */
/* the command line this boot was given */
static const char *page_cmdline;

static void
print_arguments(void)
{
	const char *c = page_cmdline;

	print("\n== WHAT IT WAS TOLD ==\n ");
	if (c == NULL || c[0] == 0) {
		print("(no command line)");
	} else {
		for (; *c != 0; c++) {
			put_char(*c);
		}
	}
	print("\n== END ==\n");
}

static void
print_stacks(void)
{
	const struct kernel_live *live = running_live != NULL ? running_live : last_live;
	uint8_t hdr[KUS_HDR];
	uint8_t recs[16][KUS_STRIDE];
	uint32_t magic, count, slide, procs, i, k;
	uint32_t nread = 0, nstack = 0, seen[16], seen_n = 0;

	print("\n== WHERE THE THREADS STAND ==\n");
	if (live == NULL || live->ustack_blk == 0) {
		print("(this kernel keeps no stack block)\n");
		print("== END ==\n");
		return;
	}
	if (!hk_kernel_bytes(live, live->ustack_blk, hdr, sizeof(hdr))) {
		print("(the block cannot be reached)\n");
		print("== END ==\n");
		return;
	}
	magic = kus32(hdr);
	count = kus32(hdr + 4);
	slide = kus32(hdr + 8);
	procs = kus32(hdr + 12);
	if (magic != KUS_MAGIC) {
		print("(no snapshot was taken: the marker is not there)\n");
		print("== END ==\n");
		return;
	}
	if (count > 16) {
		count = 16;
	}
	(void) procs;
	/*
	 * With ustacks_census=1 every row is a process and none has a stack: that branch returns
	 * before pc, lr and the frames are read. With it off, these rows are threads, and the frames
	 * are the user-space return addresses copyin() walked. Read them all once, then say how many
	 * were readable and how many different first frames there are: a photograph can carry three
	 * short numbers, and those say whether the waiting threads all entered from the same place.
	 */
	for (i = 0; i < count; i++) {
		if (!hk_kernel_bytes(live, live->ustack_blk + KUS_HDR + (uint64_t)KUS_STRIDE * i,
		    recs[i], sizeof(recs[i]))) {
			break;
		}
		nread++;
	}
	for (i = 0; i < nread; i++) {
		uint8_t *rec = recs[i];
		uint32_t nf = kus32(rec + 72);
		uint32_t f0 = (uint32_t)kus64(rec + 80);

		if (nf == 0 || kus64(rec + 48) == 0) {
			continue;      /* a census row, or a stack copyin() could not read */
		}
		nstack++;
		for (k = 0; k < seen_n; k++) {
			if (seen[k] == f0) {
				break;
			}
		}
		if (k == seen_n && seen_n < 16) {
			seen[seen_n++] = f0;
		}
	}
	print(" %u sampled; %u with a stack; %u distinct first frames; slide %x\n",
	    nread, nstack, seen_n, slide);
	for (i = 0; i < nread && i < KUS_SHOW; i++) {
		uint8_t *rec = recs[i];
		char proc[21], call[24], tname[21];
		uint32_t tid, state, nf, pc, f0;
		int32_t code;

		memcpy(proc, rec, sizeof(proc) - 1);
		proc[sizeof(proc) - 1] = 0;
		tid = kus32(rec + 40);
		state = kus32(rec + 44);
		code = (int32_t)kus32(rec + 76);
		nf = kus32(rec + 72);
		pc = (uint32_t)kus64(rec + 48);
		f0 = (uint32_t)kus64(rec + 80);
		memcpy(tname, rec + 20, sizeof(tname) - 1);
		tname[sizeof(tname) - 1] = 0;
		if (nf == 0 && kus64(rec + 48) == 0) {
			print(" %s(%u)  %s\n", proc, tid, tname);
			continue;
		}
		sys_name_for(live, proc, code, call, sizeof(call));
		if (call[0] != 0) {
			print(" %s t%u %s %s stk%u pc%x f0%x%s\n", proc, tid, tname, call,
			    nf, pc, f0, (state & 0x04) ? " (running)" : "");
		} else if (code == 0) {
			/* Zero is what a Mach trap leaves behind: mach_msg has no Unix number. */
			print(" %s t%u %s mach_msg stk%u pc%x f0%x%s\n", proc, tid, tname,
			    nf, pc, f0, (state & 0x04) ? " (running)" : "");
		} else {
			print(" %s t%u %s call %u stk%u pc%x f0%x%s\n", proc, tid, tname,
			    (unsigned)code, nf, pc, f0, (state & 0x04) ? " (running)" : "");
		}
	}
}

/*
 * What each process asked the kernel for, at the bottom of the page.
 *
 * Two questions, one table. A thread that never yields is either looping on a call (the count is
 * enormous and the number names the loop) or waiting in one it entered and never left. Either way
 * the answer is a small number and a name this file was given, so it survives being photographed --
 * which the addresses above do not: a ten-digit hex value read off a phone screen is a coin toss,
 * and three rounds of this notebook have the wrong symbol to prove it.
 */
#define KSY_SLOTS       96

struct kernel_syscnt {
	uint32_t pid;
	int32_t code;                   /* >= 0: a Unix call; < 0: a Mach trap, as -(number + 1) */
	uint32_t count;
	uint32_t reserved;
	char comm[20];
	char name[24];                  /* the call's own name */
};

static void
print_syscnt(void)
{
	const struct kernel_live *live = running_live != NULL ? running_live : last_live;
	static struct kernel_syscnt rows[KSY_SLOTS];
	uint32_t i, j, k;

	print("\n== WHAT THEY ASKED THE KERNEL FOR ==\n");
	if (live == NULL || live->syscnt == 0) {
		print("(this kernel keeps no such count)\n");
		print("== END ==\n");
		return;
	}
	if (!hk_kernel_bytes(live, live->syscnt, rows, sizeof(rows))) {
		print("(the count cannot be reached)\n");
		print("== END ==\n");
		return;
	}
	for (i = 0; i < 12; i++) {
		uint32_t best = KSY_SLOTS, bestc = 0, len = 0;

		for (j = 0; j < KSY_SLOTS; j++) {
			if (rows[j].count > bestc) {
				bestc = rows[j].count;
				best = j;
			}
		}
		if (best == KSY_SLOTS) {
			break;
		}
		while (len + 1 < sizeof(rows[best].comm) && rows[best].comm[len] != 0) {
			len++;
		}
		print(" %u:", rows[best].pid);
		for (j = 0; j < len; j++) {
			put_char(rows[best].comm[j]);
		}
		for (j = len; j < 16; j++) {
			put_char(' ');
		}
		k = 0;
		while (k + 1 < sizeof(rows[best].name) && rows[best].name[k] != 0) {
			k++;
		}
		for (j = 0; j < k; j++) {
			put_char(rows[best].name[j]);
		}
		for (; j < 18; j++) {
			put_char(' ');
		}
		print("  %u\n", rows[best].count);
		rows[best].count = 0;           /* so the next pass picks the next largest */
	}
	print("== END ==\n");
}

/*
 * What one process asked the file system for.
 *
 * The histogram counts calls and cannot say which file, and a boot that stops has almost always
 * stopped on a name. This reads the trail the kernel kept -- every distinct (call, error, path)
 * that process made, in the order it first made them -- so the file work reads as a sequence:
 * what was looked for, what answered, and where the looking stopped.
 */
struct kernel_trace {
	char comm[12];
	char name[16];
	char path[56];
	int32_t code;
	int32_t err;
	uint32_t count;
};

static void
print_trace(void)
{
	const struct kernel_live *live = running_live != NULL ? running_live : last_live;
	static struct kernel_trace rows[40];
	uint32_t n = 0, i, shown;

	print("\n== WHAT ONE PROCESS ASKED THE FILE SYSTEM FOR ==\n");
	if (live == NULL || live->trace == 0) {
		print("(this kernel kept no trail)\n");
		print("== END ==\n");
		return;
	}
	(void)hk_kernel_dword(live, live->trace_n, &n);
	if (n > 40) {
		n = 40;
	}
	if (n == 0 || !hk_kernel_bytes(live, live->trace, rows, (uint64_t)n * sizeof(rows[0]))) {
		print("(nothing was recorded, or the trail cannot be reached)\n");
		print("== END ==\n");
		return;
	}
	shown = n < 12 ? n : 12;
	for (i = 0; i < shown; i++) {
		uint32_t j, len = 0;

		while (len + 1 < sizeof(rows[i].comm) && rows[i].comm[len] != 0) {
			len++;
		}
		for (j = 0; j < 9; j++) {
			put_char(j < len ? rows[i].comm[j] : ' ');
		}
		for (j = 0; j < 15 && rows[i].name[j] != 0; j++) {
			put_char(rows[i].name[j]);
		}
		for (; j < 15; j++) {
			put_char(' ');
		}
		if (rows[i].err == 0) {
			print("ok  x%u ", rows[i].count);
		} else {
			print("e%-3d x%u ", (int)rows[i].err, rows[i].count);
		}
		for (j = 0; j < 40 && rows[i].path[j] != 0; j++) {
			put_char(rows[i].path[j]);
		}
		put_char('\n');
	}
	if (n > shown) {
		print(" (%u more kinds of call)\n", n - shown);
	}
	print("== END ==\n");
}

/* bsd/dev/arm/systemcalls.c: one birth, one exec, one death. */
struct kernel_proclog {
	char comm[16];
	char path[48];
	char arg0[32];
	char arg1[40];
	int32_t pid;
	int32_t parent;
	int32_t kind;
	int32_t status;
	uint32_t at;
};

#define HK_PROCLOG_ROWS  96

/* two strings out of the ring, compared and copied without libc */
static int
plog_same(const char *a, const char *b)
{
	uint32_t k = 0;

	while (a[k] != 0 && b[k] != 0 && a[k] == b[k]) {
		k++;
	}
	return a[k] == b[k];
}

static void
plog_copy(char *d, const char *s, uint32_t cap)
{
	uint32_t k = 0;

	while (s[k] != 0 && k + 1 < cap) {
		d[k] = s[k];
		k++;
	}
	d[k] = 0;
}

/*
 * The processes a boot is made of, and when each of them last had a processor.
 *
 * A count of threads says a process is there; it does not say it is doing anything. These are the
 * ones that have to run for a picture to reach the glass, and the number beside each is
 * thread->last_run_time for the newest thread of that process: the last second any of it was given
 * a processor. A process whose number stands at the end of the window was working when the window
 * closed; one whose number stopped early has been asleep since, and waiting longer will not wake
 * it. The state bits cannot tell those two apart -- a thread that waits for a message and a thread
 * that never gets the processor both read as parked -- which is why this column exists.
 */
static void
print_key_procs(void)
{
	/* p_comm is sixteen bytes and one of these is longer than that: the name here is the one the
	 * kernel actually holds, cut where the kernel cuts it. */
	static const char *const want[] = {
		"SpringBoard", "backboardd", "runningboardd", "lsd", "launchd.darwin",
		"containermanage"
	};
	const struct kernel_live *live = running_live != NULL ? running_live : last_live;
	const struct kernel_thread_table *table;
	uint32_t rows, i, w;

	if (live == NULL) {
		return;
	}
	table = names_table_of(live, running_slide);
	if (table == NULL) {
		return;
	}
	rows = table->count;
	if (rows > HK_THREAD_ROWS) {
		rows = HK_THREAD_ROWS;
	}
	print("\n== WHEN EACH ONE LAST HAD A PROCESSOR ==\n");
	{
		uint32_t got_pid[8], got_n[8], got_last[8];

	for (w = 0; w < (uint32_t) (sizeof(want) / sizeof(want[0])); w++) {
		uint32_t pid = 0, n = 0, last = 0;

		for (i = 0; i < rows; i++) {
			const struct kernel_thread_row *r = &table->rows[i];
			size_t k;

			if (pid == 0) {
				if (r->pid == 0) {
					continue;
				}
				for (k = 0; k + 1 < sizeof(r->comm) && want[w][k] != 0; k++) {
					if (r->comm[k] != want[w][k]) {
						break;
					}
				}
				if (want[w][k] != 0 || r->comm[k] != 0) {
					continue;
				}
				pid = r->pid;
			}
			if (r->pid != pid) {
				continue;
			}
			n++;
			if (r->last_run_s > last) {
				last = r->last_run_s;
			}
		}
		got_pid[w] = pid;
		got_n[w] = n;
		got_last[w] = last;
	}
	for (w = 0; w < (uint32_t) (sizeof(want) / sizeof(want[0])); w++) {
		if (got_pid[w] == 0) {
			print("  %s absent", want[w]);
		} else {
			print("  %s(%u) %ut %us", want[w], got_pid[w], got_n[w], got_last[w]);
		}
		print((w % 2) == 1 ? "\n" : "  |  ");
	}
	if (((uint32_t) (sizeof(want) / sizeof(want[0]))) % 2) {
		print("\n");
	}
	}
}

/*
 * The last few entries of the process record, oldest first.
 *
 * This is the one view of the boot that does not come through the log: the kernel keeps it in its
 * own ring, written by posix_spawn, exec and exit as they happen, with the second they happened at.
 * A boot that is still starting services at the twelve-hundredth second says so here even when the
 * console went quiet at the twenty-fifth.
 */
static void
print_proclog_tail(unsigned want)
{
	const struct kernel_live *live = running_live != NULL ? running_live : last_live;
	static struct kernel_proclog rows[HK_PROCLOG_ROWS];
	uint32_t n = 0, seq = 0;

	print("\n== THE LAST %u THINGS STARTED OR ENDED ==\n", want);
	if (live == NULL || live->proclog == 0) {
		return;
	}
	(void) hk_kernel_dword(live, live->proclog_n, &n);
	(void) hk_kernel_dword(live, live->proclog_seq, &seq);
	if (n > HK_PROCLOG_ROWS) {
		n = HK_PROCLOG_ROWS;
	}
	if (n == 0 || !hk_kernel_bytes(live, live->proclog, rows, n * (uint32_t) sizeof(rows[0]))) {
		return;
	}
	if (want > n) {
		want = n;
	}
	for (uint32_t k = want; k > 0; k--) {
		const struct kernel_proclog *r = &rows[(seq + HK_PROCLOG_ROWS - k) % HK_PROCLOG_ROWS];
		const char *name = r->arg1[0] != 0 ? r->arg1 :
		    (r->arg0[0] != 0 ? r->arg0 : (r->path[0] != 0 ? r->path : r->comm));
		const char *what = r->kind == 1 ? "spawn" : (r->kind == 2 ? "exec " : "exit ");

		print("%us %s %s(%d) by %s", r->at, what, name, r->pid, r->comm);
		if (r->kind == 3) {
			print(" status %d", r->status);
		} else if (r->status != 0) {
			/* A spawn or exec that was refused keeps its errno in status. A pid of
			 * 4294967295 alone cannot say whether the call failed or just could not
			 * be read back: this does. */
			print(" err %d", r->status);
		}
		print("\n");
	}
}

/*
 * Who was born, and who left.
 *
 * The boot is stuck and something keeps being started: the last entries of the process list are one
 * name over and over, and nothing on the glass says which service that name is being made for. It
 * is in the arguments of the call that made it, which is what this section reads back.
 */
static void
print_proclog(void)
{
	const struct kernel_live *live = running_live != NULL ? running_live : last_live;
	static struct kernel_proclog rows[HK_PROCLOG_ROWS];
	uint32_t n = 0, seq = 0, i;

	print("\n== WHAT KEEPS BEING STARTED ==\n");
	if (live == NULL || live->proclog == 0) {
		print("(this kernel kept no record of it)\n");
		print("== END ==\n");
		return;
	}
	(void)hk_kernel_dword(live, live->proclog_n, &n);
	(void)hk_kernel_dword(live, live->proclog_seq, &seq);
	if (n > HK_PROCLOG_ROWS) {
		n = HK_PROCLOG_ROWS;
	}
	if (n == 0 || !hk_kernel_bytes(live, live->proclog, rows, n * (uint32_t)sizeof(rows[0]))) {
		print("(nothing was recorded, or the record cannot be reached)\n");
		print("== END ==\n");
		return;
	}
	/*
	 * The ring is tallied by who made the call and what it asked for. One name that keeps coming
	 * back shows up as a count larger than anything else on the page, whatever order the slots are
	 * in; the column beside it says whether the asking is being refused.
	 */
	{
		static struct plog_tally {
			char caller[16];
			char name[40];
			uint32_t count;
			uint32_t fail;
		} tall[12];
		const struct kernel_proclog *first = NULL, *last = NULL;
		uint32_t tn = 0, ti, tj, ex = 0, xd = 0;

		for (i = 0; i < n; i++) {
			const struct kernel_proclog *r = &rows[i];
			const char *key;
			uint32_t k, found = 0;

			if (r->kind == 2) {
				ex++;
				continue;
			}
			if (r->kind == 3) {
				xd++;
				continue;
			}
			if (first == NULL) {
				first = r;
			}
			last = r;
			key = r->arg1[0] != 0 ? r->arg1 : r->path;
			for (k = 0; k < tn; k++) {
				if (plog_same(tall[k].caller, r->comm) && plog_same(tall[k].name, key)) {
					found = 1;
					break;
				}
			}
			if (!found) {
				if (tn >= 12) {
					continue;
				}
				plog_copy(tall[tn].caller, r->comm, sizeof(tall[0].caller));
				plog_copy(tall[tn].name, key, sizeof(tall[0].name));
				tall[tn].count = 0;
				tall[tn].fail = 0;
				k = tn;
				tn++;
			}
			tall[k].count++;
			if (r->status != 0) {
				tall[k].fail++;
			}
		}
		for (ti = 0; ti < tn; ti++) {
			for (tj = ti + 1; tj < tn; tj++) {
				if (tall[tj].count > tall[ti].count) {
					struct plog_tally t = tall[ti];

					tall[ti] = tall[tj];
					tall[tj] = t;
				}
			}
		}
		print(" asked refused  who -> what it asked for\n");
		for (ti = 0; ti < tn && ti < 4; ti++) {
			print("  %u x   %u x   %s -> %s\n", tall[ti].count, tall[ti].fail,
				tall[ti].caller[0] != 0 ? tall[ti].caller : "(no name)",
				tall[ti].name[0] != 0 ? tall[ti].name : "(no argument)");
		}
		if (first != NULL) {
			print("\n first %s t%us -> %s\n", first->comm, (unsigned)first->at,
				first->path[0] != 0 ? first->path : "(unreadable)");
			print(" last  %s t%us -> %s\n", last->comm, (unsigned)last->at,
				last->path[0] != 0 ? last->path : "(unreadable)");
			print(" args  [%s] [%s]\n", last->arg0, last->arg1);
		}
		print("\n %u kept of %u since boot: %u exec, %u exit\n", n, (unsigned)seq, ex, xd);
	}
	print("== END ==\n");
}

/*
 * The same tally the long report makes, cut to three lines of names.
 *
 * A boot that will not finish is very often a boot that keeps starting the same service: it comes
 * up, it fails, launchd starts it again, and the only trace is the same name arriving in the
 * process record every few seconds. Three lines is enough to see that, and it costs a tenth of
 * what the long report's version does.
 */
static void
print_spawn_counts(unsigned top)
{
	const struct kernel_live *live = running_live != NULL ? running_live : last_live;
	static struct kernel_proclog rows[HK_PROCLOG_ROWS];
	static struct spawn_name {
		char name[28];
		uint32_t starts;
		uint32_t last;
	} t[12];
	uint32_t n = 0, i, used = 0, k;

	print("\n== WHAT KEEPS BEING STARTED ==\n");
	if (live == NULL || live->proclog == 0) {
		return;
	}
	(void) hk_kernel_dword(live, live->proclog_n, &n);
	if (n > HK_PROCLOG_ROWS) {
		n = HK_PROCLOG_ROWS;
	}
	if (n == 0 || !hk_kernel_bytes(live, live->proclog, rows, n * (uint32_t) sizeof(rows[0]))) {
		return;
	}
	for (i = 0; i < n; i++) {
		const struct kernel_proclog *r = &rows[i];
		const char *name;
		uint32_t slot;

		if (r->kind != 1) {
			continue;
		}
		name = r->arg1[0] != 0 ? r->arg1 : (r->path[0] != 0 ? r->path : r->comm);
		for (slot = 0; slot < used; slot++) {
			if (plog_same(t[slot].name, name)) {
				break;
			}
		}
		if (slot == used) {
			if (used == (uint32_t) (sizeof(t) / sizeof(t[0]))) {
				continue;
			}
			plog_copy(t[used].name, name, sizeof(t[0].name));
			t[used].starts = 0;
			t[used].last = 0;
			used++;
		}
		t[slot].starts++;
		if (r->at > t[slot].last) {
			t[slot].last = r->at;
		}
	}
	for (k = 0; k < top && k < used; k++) {
		uint32_t best = 0, j;

		for (j = 1; j < used; j++) {
			if (t[j].starts > t[best].starts) {
				best = j;
			}
		}
		if (t[best].starts == 0) {
			break;
		}
		print("  %ux %s, last at %u s\n", t[best].starts, t[best].name, t[best].last);
		t[best].starts = 0;
	}
	if (used == 0) {
		print("  (nothing was started)\n");
	}
}
/* does this line come from the instrument rather than from the system it is measuring? */
static int
line_is_ours(const char *s, uint64_t len)
{
	static const char *const ours[] = { "ustacks:", "systrace:", "probe:", "==", "hk_", "LOADER" };
	uint32_t i;

	for (i = 0; i < sizeof(ours) / sizeof(ours[0]); i++) {
		uint64_t n = 0, j;

		while (ours[i][n] != 0) {
			n++;
		}
		if (len < n) {
			continue;
		}
		for (j = 0; j < n && s[j] == ours[i][j]; j++) {
		}
		if (j == n) {
			return 1;
		}
	}
	return 0;
}

/* does this line contain that, anywhere in it */
static int
line_has(const char *s, uint64_t len, const char *needle)
{
	uint64_t n = 0, j;

	while (needle[n] != 0) {
		n++;
	}
	if (len < n) {
		return 0;
	}
	for (j = 0; j + n <= len; j++) {
		uint64_t k = 0;

		while (k < n && s[j + k] == needle[k]) {
			k++;
		}
		if (k == n) {
			return 1;
		}
	}
	return 0;
}

/*
 * What it said first.
 *
 * Everything above reads the state the boot has reached; this reads the state it started from. The
 * console ring survives the whole run, and only its tail has ever been printed -- so if a daemon
 * refused something at the fourth second, that line is still in there and has never been in a
 * photograph. A refusal at the start names the fault; the same fault six minutes later only
 * describes its shadow.
 */
static void
print_first_words(void)
{
	uint64_t i, next, count = 0;
	const char *log = kview;

	print("\n== WHAT IT SAID FIRST ==\n");
	if (log == NULL || kview_len == 0) {
		print("(the console log was not read)\n");
		print("== END ==\n");
		return;
	}
	for (i = 0; i < kview_len && count < 12; i = next) {
		for (next = i; next < kview_len && log[next] != '\n'; next++) {
		}
		if (next - i > 1 && !line_is_ours(log + i, next - i) &&
		    !line_has(log + i, next - i, "RtlInitializeFramebuffer")) {
			uint64_t j;

			for (j = 0; j < next - i && j < 96; j++) {
				unsigned char ch = (unsigned char)log[i + j];

				if (ch == '\t' || (ch >= 0x20 && ch < 0x7f)) {
					put_char(ch);
				}
			}
			put_char('\n');
			count++;
		}
		next++;
	}
	if (count == 0) {
		print("(no line of it survived)\n");
	}
	print("== END ==\n");
}

/*
 * What launchd said when something went wrong, in its own words, from anywhere in the run.
 *
 * The section it replaces printed the first twelve lines of the console, and every one of them
 * ended in the middle of a sentence: the sender tag -- a process name, a boot-relative date, a
 * serial number -- is longer than the message, so a photograph of the glass reads the prefix
 * instead of the answer. "Unable to find persona with" is half a sentence; the half that matters
 * is what comes after it.
 *
 * This walks the whole log rather than its head, keeps only the lines launchd wrote about a
 * failure, and starts each one after its sender tag. What is left on the page is the sentence.
 */
/*
 * Whether the glass was ever written to again.
 *
 * The apple on the panel is painted by the loader before the kernel starts. Whether it is still
 * that apple when the screen is photographed, or one iOS painted over it, is the difference
 * between a system that stalled at its boot logo and a system that is running behind a display
 * that never took the picture back. Nothing userland writes says which; IOMobileFramebuffer does,
 * one line per swap it presents, and one line for the geometry it came up with.
 */
static void
print_swaps(const char *log, uint64_t len)
{
	uint64_t i, next, swaps = 0, late = 0, geom = 0, last = 0, lastlen = 0, first = 0, firstlen = 0;

	print("\n== THE GLASS: DID IT TAKE A PICTURE ==\n");
	if (log == NULL || len == 0) {
		print(" (the kernel log was not read)\n== END ==\n");
		return;
	}
	for (i = 0; i < len; i = next) {
		for (next = i; next < len && log[next] != '\n'; next++) {
		}
		if (line_has(log + i, next - i, "MiniIOMobileFramebuffer: swap")) {
			if (swaps == 0) {
				first = i;
				firstlen = next - i;
			}
			swaps++;
			last = i;
			lastlen = next - i;
		} else if (line_has(log + i, next - i, "MiniIOMobileFramebuffer: display")) {
			geom = i;
		} else if (line_has(log + i, next - i, "GPU is not done with surface")) {
			late++;
		}
		next++;
	}
	print(" %u presented, %u late, geometry %s\n", (uint64_t) swaps, (uint64_t) late, geom != 0 ? "said" : "NO");
	if (geom != 0) {
		uint64_t end = geom;

		while (end < len && log[end] != '\n' && end - geom < 104) {
			end++;
		}
		print(" ");
		for (i = geom; i < end; i++) {
			unsigned char ch = (unsigned char) log[i];

			if (ch >= 0x20 && ch < 0x7f) {
				put_char(ch);
			}
		}
		print("\n");
	}
	if (swaps != 0) {
		/* the first and the last: the id and the surfaces say how far the boot got */
		uint64_t end = first + (firstlen < 104 ? firstlen : 104);

		print(" first: ");
		for (i = first; i < end; i++) {
			unsigned char ch = (unsigned char) log[i];

			if (ch >= 0x20 && ch < 0x7f) {
				put_char(ch);
			}
		}
		print("\n");
		end = last + (lastlen < 104 ? lastlen : 104);
		print(" last:  ");
		for (i = last; i < end; i++) {
			unsigned char ch = (unsigned char) log[i];

			if (ch >= 0x20 && ch < 0x7f) {
				put_char(ch);
			}
		}
		print("\n");
	}
	print("== END ==\n");
}

static void
print_launchd_said(void)
{
	uint64_t i, next, count = 0;
	const char *log = kview;

	print("\n== WHAT LAUNCHD SAID WHEN IT FAILED ==\n");
	if (log == NULL || kview_len == 0) {
		print("(the console log was not read)\n");
		print("== END ==\n");
		return;
	}
	for (i = 0; i < kview_len && count < 14; i = next) {
		uint64_t start = i, from, j;

		for (next = i; next < kview_len && log[next] != '\n'; next++) {
		}
		if (next > start + 1 && line_has(log + start, next - start, "launchd[1]") &&
		    (line_has(log + start, next - start, "rror") ||
		     line_has(log + start, next - start, "ailed") ||
		     line_has(log + start, next - start, "nable") ||
		     line_has(log + start, next - start, "efus") ||
		     line_has(log + start, next - start, "enied") ||
		     line_has(log + start, next - start, "annot"))) {
			from = start;
			for (j = start; j < next; j++) {
				if (log[j] == '>') {
					from = j + 1;
				}
			}
			if (next - from < 16) {
				from = start;
			}
			for (j = 0; j < next - from && j < 116; j++) {
				unsigned char ch = (unsigned char)log[from + j];

				if (ch == '\t' || (ch >= 0x20 && ch < 0x7f)) {
					put_char(ch);
				}
			}
			put_char('\n');
			count++;
		}
		next++;
	}
	if (count == 0) {
		print("(launchd never wrote about a failure)\n");
	}
	print("== END ==\n");
}

/*
 * The last thing the system said in its own words.
 *
 * Everything user space writes to /dev/console is copied into the log the kernel keeps for the
 * loader (bsd/dev/arm/km.c, kmoutput), so a daemon that gives up says so there and nowhere else.
 * This is the tail of that, with this instrument's own lines taken out -- it is the last section on
 * the page because it is the one a photograph has to catch.
 */
#define LAST_WORDS_SHOWN    26

/*
 * The last things the system said, with the chatter taken out.
 *
 * Three kinds of line arrive faster than anything worth reading: the frame statistics, one every
 * five seconds; the CPU-limit refusals, several a second; and the jetsam updates, which after the
 * boot settled ran to six thousand lines and are the only thing the end of the log holds. All three
 * used to fill the little ring this reads from, so the last lines on the page were always
 * statistics. They are counted and named on one line instead.
 *
 * A line identical to the one kept before it is dropped as well: the same five bytes were written a
 * dozen times in a row, and a dozen copies of them is not a dozen facts.
 */
/*
 * A heartbeat and nothing else: the letter t, a space, and a number.
 *
 * The port prints one of these on every beat to show a loader that the kernel is still alive, and
 * one line about memory every sixth beat. That is two lines every ten seconds for six minutes --
 * sixty-odd lines in a ring whose tail is the only part a photograph reaches, and every one of them
 * pushed a sentence about the stall off the bottom of the glass. Counted, not printed.
 */
static int
line_is_tick(const char *s, uint64_t len)
{
	uint64_t k;

	if (len < 3 || s[0] != 't' || s[1] != ' ') {
		return 0;
	}
	for (k = 2; k < len; k++) {
		if (s[k] < '0' || s[k] > '9') {
			return 0;
		}
	}
	return 1;
}

static void
print_last_words(void)
{
	static uint64_t offs[96], lens[96];
	char last[96];
	uint64_t lastlen = 0, i, next, total = 0, count = 0, show, glass = 0, cpu = 0, jetsam = 0, same = 0;
	const char *log = kview;

	print("\n== THE LAST THINGS IT SAID ==\n");
	if (log == NULL || kview_len == 0) {
		print("(the console log was not read)\n");
		print("== END ==\n");
		return;
	}
	last[0] = 0;
	for (i = 0; i < kview_len; i = next) {
		for (next = i; next < kview_len && log[next] != '\n'; next++) {
		}
		if (next - i > 1 && !line_is_ours(log + i, next - i)) {
			total++;
			if (line_has(log + i, next - i, "MiniIOMobileFramebuffer:")) {
				glass++;
			} else if (line_has(log + i, next - i, "escape CPU monitor")) {
				cpu++;
			} else if (line_has(log + i, next - i, "memorystatus") ||
			    line_has(log + i, next - i, "memory: free ")) {
				jetsam++;
			} else if (line_is_tick(log + i, next - i)) {
				jetsam++;
			} else {
				uint64_t n = next - i > 96 ? 96 : next - i;

				if (n == lastlen && memcmp(last, log + i, (size_t) n) == 0) {
					same++;
				} else {
					offs[count % 96] = i;
					lens[count % 96] = next - i;
					count++;
					memcpy(last, log + i, (size_t) n);
					lastlen = n;
				}
			}
		}
		next++;
	}
	show = count < LAST_WORDS_SHOWN ? count : LAST_WORDS_SHOWN;
	for (uint64_t k = count - show; k < count; k++) {
		uint64_t at = offs[k % 96], len = lens[k % 96];

		for (uint64_t j = 0; j < len && j < 96; j++) {
			unsigned char ch = (unsigned char)log[at + j];

			if (ch == '\t' || (ch >= 0x20 && ch < 0x7f)) {
				put_char(ch);
			}
		}
		put_char('\n');
	}
	print(" of %u lines: %u glass, %u CPU-limit, %u memory-noise, %u repeats left out\n",
	    (uint64_t)total, (uint64_t)glass, (uint64_t)cpu, (uint64_t)jetsam, (uint64_t)same);
	print("== END ==\n");
}

/*
 * What the kernel said about the persona calls, in its own words.
 *
 * The failure table above answers "which process keeps asking, and what did it get" but not "what
 * was it asking for". For the persona call that is the whole question: one operation asks whether
 * a persona exists, another asks for one to be made, and a system that is merely looking and a
 * system that was refused permission print identically there. bsd/kern/sys_persona.c now says
 * which, once per distinct (operation, answer), and this is where it is read.
 */
static void
print_hk_notes(void)
{
	const char *log = kview;
	uint64_t i, next, shown = 0, total = 0;

	print("\n== THE PERSONA QUESTION, AS THE KERNEL ANSWERED IT ==\n");
	if (log == NULL || kview_len == 0) {
		print(" (the console log was not read)\n");
		return;
	}
	for (i = 0; i < kview_len; i = next) {
		for (next = i; next < kview_len && log[next] != '\n'; next++) {
		}
		if (next - i > 6 && line_has(log + i, next - i, "hk: persona")) {
			total++;
			if (shown < 12) {
				for (uint64_t j = i; j < next && j - i < 96; j++) {
					unsigned char ch = (unsigned char)log[j];

					if (ch >= 0x20 && ch < 0x7f) {
						put_char(ch);
					}
				}
				put_char('\n');
				shown++;
			}
		}
		next++;
	}
	if (total == 0) {
		print(" (not one persona call was ever made)\n");
	}
}

static void
print_gen(void)
{
	const struct kernel_live *live = running_live != NULL ? running_live : last_live;
	static const char *const names[6] = {
		"lsd", "SpringBoard", "backboardd", "installd", "containermanagerd", "runningboardd"
	};
	uint32_t v[24];
	uint32_t i;

	if (live == NULL || live->gen == 0) {
		return;
	}
	for (i = 0; i < 24; i++) {
		v[i] = 0;
		(void)hk_kernel_dword(live, live->gen + 4ull * i, &v[i]);
	}
	print("\n== WHO CAME BACK ==\n");
	for (i = 0; i < 6; i++) {
		if (v[i * 4] == 0) {
			print(" %s never ran\n", names[i]);
		} else {
			print(" %s %u start(s) pid %u uid %u%s\n", names[i], v[i * 4], v[i * 4 + 1],
			    v[i * 4 + 3], v[i * 4 + 2] != 0 ? "" : " gone");
		}
	}
}

/*
 * What the filesystem says. A boot that is only slow and a boot that cannot finish look the same
 * from every other number on this screen: the difference is whether the tree the system needs is
 * there and whether it can be written. lsd's first-boot seeding creates the LaunchServices
 * database, and every client of it -- SpringBoard first -- waits for that one file; if the write
 * cannot land it never appears, and the wait has no end that any lock would show.
 *
 * The numbers come from a thread of the loader's own (bsd/dev/hakios.apfs_check.c), asking through
 * VFS with the same calls the wedged daemons were making.
 */
static const char *
fs_errname(uint32_t e)
{
	switch (e) {
	case 0:  return "ok";
	case 1:  return "not permitted";
	case 2:  return "no such file";
	case 12: return "out of memory";
	case 13: return "permission denied";
	case 17: return "already there";
	case 20: return "not a directory";
	case 22: return "bad argument";
	case 28: return "no space";
	case 30: return "read-only filesystem";
	case 45: return "not supported";
	case 63: return "name too long";
	case 78: return "no function";
	default: return "";
	}
}

static void
fs_put_path_error(const char *what, uint32_t e)
{
	print(" %s errno %u", what, e);
	if (fs_errname(e)[0] != 0) {
		print(" (%s)", fs_errname(e));
	}
	print("\n");
}

static void
print_filesystem(void)
{
	const struct kernel_live *live = running_live != NULL ? running_live : last_live;
	uint32_t state = 0, e;
	uint64_t flags = 0, blocks = 0, bfree = 0, files = 0, ffree = 0;
	char type[17];

	print("\n== WHAT THE FILESYSTEM SAYS ==\n");
	if (live == NULL || live->fs_probe_state == 0) {
		print(" the probe was never asked\n== END OF FILESYSTEM ==\n");
		return;
	}
	(void)hk_kernel_dword(live, live->fs_probe_state, &state);
	if (state != 2) {
		print(" the probe went in and did not come back: a lookup is waiting on something\n");
		print("== END OF FILESYSTEM ==\n");
		return;
	}
	type[0] = 0;
	if (hk_kernel_bytes(live, live->fs_root_type, type, 16)) {
		type[16] = 0;
	} else {
		type[0] = 0;
	}
	(void)hk_kernel_word(live, live->fs_root_flags, &flags);
	print(" / is %s, flags 0x%x, ", type[0] != 0 ? type : "?", flags);
	print("%s\n", (flags & 1) != 0 ? "READ-ONLY" : "writable");
	(void)hk_kernel_dword(live, live->fs_var_errno, &e);
	if (e != 0) {
		fs_put_path_error("/private/var", e);
	} else {
		type[0] = 0;
		if (hk_kernel_bytes(live, live->fs_var_type, type, 16)) {
			type[16] = 0;
		} else {
			type[0] = 0;
		}
		(void)hk_kernel_word(live, live->fs_var_flags, &flags);
		(void)hk_kernel_word(live, live->fs_var_blocks, &blocks);
		(void)hk_kernel_word(live, live->fs_var_bfree, &bfree);
		(void)hk_kernel_word(live, live->fs_var_files, &files);
		(void)hk_kernel_word(live, live->fs_var_ffree, &ffree);
		print(" /private/var is %s, flags 0x%x, %s\n", type[0] != 0 ? type : "?", flags,
		    (flags & 1) != 0 ? "READ-ONLY" : "writable");
		print(" %u of %u blocks free, %u of %u file numbers free\n", bfree, blocks, ffree, files);
	}
	(void)hk_kernel_dword(live, live->fs_mobile_errno, &e);
	fs_put_path_error("/private/var/mobile", e);
	(void)hk_kernel_dword(live, live->fs_cont_errno, &e);
	fs_put_path_error("/private/var/mobile/Containers", e);
	(void)hk_kernel_dword(live, live->fs_create_errno, &e);
	fs_put_path_error("making a file in /private/var/mobile:", e);
	if (e == 0) {
		print(" the tree is there and it takes a write: what waits for a database can have one\n");
	} else if (e == 30) {
		print(" nothing that writes can finish here: the seed cannot land, and the wait is endless\n");
	} else if (e == 2 || e == 20) {
		print(" the directory itself is not there: the seed has nowhere to go\n");
	}
	print("== END OF FILESYSTEM ==\n");
}

/*
 * Who the clock found on the processor. One sample per timer interrupt, so this is a picture of what
 * the core was doing and not of what was runnable: on a machine that never idles, the first line is
 * the thread that never yields, and every other process -- the one that would draw the screen, say
 * -- is waiting behind it. Nothing is inferred here; the counts are the kernel's own.
 */
static void
print_who_was_running(void)
{
	const struct kernel_live *live = running_live != NULL ? running_live : last_live;
	static struct kernel_sample sorted[HK_SAMPLES];     /* five hundred rows is no stack frame */
	uint32_t n = 0, total = 0, overflow = 0, i, j;

	if (live == NULL || live->samples == 0 || live->sample_n == 0) {
		print("\n== WHO WAS ON THE PROCESSOR ==\n (nothing was sampled)\n== END OF SAMPLES ==\n");
		return;
	}
	if (!hk_kernel_dword(live, live->sample_n, &n) ||
	    !hk_kernel_dword(live, live->sample_total, &total) ||
	    !hk_kernel_dword(live, live->sample_overflow, &overflow)) {
		print("\n== WHO WAS ON THE PROCESSOR ==\n (the counts are not readable)\n== END OF SAMPLES ==\n");
		return;
	}
	if (n > HK_SAMPLES) {
		n = HK_SAMPLES;
	}
	for (i = 0; i < n; i++) {
		if (!hk_kernel_bytes(live, live->samples + (uint64_t)i * sizeof(sorted[0]),
		    &sorted[i], sizeof(sorted[0]))) {
			n = i;
			break;
		}
	}
	/* most samples first: the answer is the first line */
	for (i = 1; i < n; i++) {
		struct kernel_sample key = sorted[i];

		j = i;
		while (j > 0 && sorted[j - 1].count < key.count) {
			sorted[j] = sorted[j - 1];
			j--;
		}
		sorted[j] = key;
	}
	print("\n== WHO WAS ON THE PROCESSOR (%u samples, %u threads) ==\n", total, n);
	for (i = 0; i < n; i++) {
		uint32_t k, percent = total != 0 ? (uint32_t)((uint64_t)sorted[i].count * 100 / total) : 0;

		/* the head of the list only: what the screen has room for, and the answer is at the top */
		if (i == 8) {
			print(" ... and %u more threads, %u samples\n", n - i, total);
			break;
		}
		if (sorted[i].pid != 0) {
			print(" %u:", sorted[i].pid);
		} else {
			print(" thread %u ", sorted[i].tid);
		}
		for (k = 0; k < sizeof(sorted[i].comm) && sorted[i].comm[k] != 0; k++) {
			put_char(sorted[i].comm[k]);
		}
		print(" %u (%u%%)\n", sorted[i].count, percent);
	}
	if (overflow != 0) {
		print(" (%u samples of threads the table had no room for)\n", overflow);
	}
	print("== END OF SAMPLES ==\n");
}

/*
 * What the glass was showing. The loader watches the kernel from outside and cannot see the screen;
 * the framebuffer driver is the only thing that knows which process handed the last frame over and
 * how many have gone since the boot. "backboardd, sixty a second" and "nothing since the boot" are
 * the two ends of one question -- whether anything is producing the picture at all -- and a screen
 * that shows the boot logo is consistent with both.
 */
static void
print_display(void)
{
	const struct kernel_live *live = running_live != NULL ? running_live : last_live;
	uint32_t pid = 0, swaps = 0, frames = 0, tick = 0, i, hist_n;
	char comm[17];

	print("\n== THE DISPLAY ==\n");
	if (live == NULL || live->fb_pid == 0) {
		print(" the framebuffer driver published nothing\n== END OF DISPLAY ==\n");
		return;
	}
	(void)hk_kernel_dword(live, live->fb_pid, &pid);
	(void)hk_kernel_dword(live, live->fb_swaps, &swaps);
	(void)hk_kernel_dword(live, live->fb_frames, &frames);
	(void)hk_kernel_dword(live, live->tick_count, &tick);
	comm[0] = 0;
	if (hk_kernel_bytes(live, live->fb_comm, comm, 16)) {
		comm[16] = 0;
	} else {
		comm[0] = 0;
	}
	print(" the last frame came from %u (", pid);
	for (i = 0; i < sizeof(comm) && comm[i] != 0; i++) {
		put_char(comm[i]);
	}
	print(")\n %u swaps by it, %u frames since the boot", swaps, frames);
	if (tick != 0 && frames != 0) {
		print(" (%u a second)", (uint32_t)((uint64_t)frames * 1000 / ((uint64_t)tick * 250)));
	}
	print("\n");
	if (frames == 0) {
		print(" nothing has ever been drawn: the glass still shows what the loader put there\n");
	} else if (pid == 0) {
		print(" a kernel thread drew it: no user process has taken the screen yet\n");
	}
	/*
	 * When it drew. One number at the end of the run reads the same whether the glass was painted
	 * once at the boot logo and never again, or painted the whole way; the count every eight
	 * seconds does not.
	 */
	hist_n = 0;
	if (live->fb_hist != 0 && live->fb_hist_n != 0) {
		(void)hk_kernel_dword(live, live->fb_hist_n, &hist_n);
	}
	if (hist_n > HK_FB_HIST) {
		hist_n = HK_FB_HIST;
	}
	if (hist_n != 0) {
		uint32_t first = 0xffffffffu, last = 0, lastchange = 0xffffffffu;
		print(" the count every eight seconds:");
		for (i = hist_n > 20 ? hist_n - 20 : 0; i < hist_n; i++) {
			uint32_t v = 0xffffffffu;

			(void)hk_kernel_dword(live, live->fb_hist + 4ull * i, &v);
			print(" %u", v);
			if (i == 0) {
				first = v;
			} else if (v != last) {
				lastchange = i;
			}
			last = v;
		}
		print("\n");
		if (hist_n > 1 && last == first) {
			print(" it has not moved since the first of those: the last frame is the boot logo\n");
		} else if (hist_n > 1 && lastchange != hist_n - 1) {
			print(" it stopped moving after step %u of %u, and nothing since\n",
			    lastchange, hist_n - 1);
		} else if (hist_n > 1) {
			print(" it is still moving: frames are still being handed over\n");
		}
	}
	print("== END OF DISPLAY ==\n");
}

/*
 * The kernel's own log, read at last. It holds what the user processes printed -- launchd's service
 * lines, the exceptions the kernel caught -- and the stacks ustacks takes of a named process. A
 * panic hands this buffer over by another road; a plain return, which is every run here, handed over
 * nothing, so a whole boot's worth of userland text sat in memory unread.
 */
static void
put_span(const char *s, uint64_t from, uint64_t to)
{
	for (uint64_t i = from; i < to; i++) {
		unsigned char ch = (unsigned char)s[i];

		if (ch == '\t' || (ch >= 0x20 && ch < 0x7f)) {
			put_char(ch);
		}
	}
}

static int
text_holds(const char *s, uint64_t n, const char *needle)
{
	uint64_t kl = str_len(needle);

	if (kl == 0 || kl > n) {
		return 0;
	}
	for (uint64_t i = 0; i + kl <= n; i++) {
		if (memcmp(s + i, needle, kl) == 0) {
			return 1;
		}
	}
	return 0;
}

static void
print_ustacks_block(const char *klog, uint64_t len, uint64_t from)
{
	uint64_t i = from;
	int lines = 0;

	while (i < len && lines < 200) {
		uint64_t e = i;

		while (e < len && klog[e] != '\n') {
			e++;
		}
		/*
		 * One firing takes every process at once, so its text is a marker and then as many
		 * blocks as there were processes. The next marker opens the next firing: that, and not
		 * a process header, is where this one ends. Stopping at a header would print a single
		 * process and quietly call it the whole picture.
		 */
		if (e - i < 9 || !text_holds(klog + i, e - i, "ustacks:")) {
			break;
		}
		if (lines != 0 && text_holds(klog + i, e - i, "ustacks: fired,")) {
			break;
		}
		put_span(klog, i, e);
		put_char('\n');
		lines++;
		i = e + 1;
	}
	if (lines == 0) {
		print(" (nothing was written there)\n");
	}
}

/* does the line [s, s+len) hold this word, whatever its case? */
static int
line_holds_ci(const char *s, uint64_t len, const char *key)
{
	uint64_t kl = str_len(key), i;

	if (kl == 0 || kl > len) {
		return 0;
	}
	for (i = 0; i + kl <= len; i++) {
		uint64_t j;

		for (j = 0; j < kl; j++) {
			char a = s[i + j], b = key[j];

			if (a >= 'A' && a <= 'Z') {
				a = (char)(a + 32);
			}
			if (b >= 'A' && b <= 'Z') {
				b = (char)(b + 32);
			}
			if (a != b) {
				break;
			}
		}
		if (j == kl) {
			return 1;
		}
	}
	return 0;
}

/*
 * What the machine itself said. /dev/console is fed into the same log the kernel writes to
 * (bsd/dev/arm/km.c, kmoutput), so whatever a service printed on its way to failing is in there,
 * buried under the driver chatter. These are the lines that name a reason: the last few, because
 * the newest text is the state the boot stopped in.
 */
static void
print_console_lines(const char *buf, uint32_t len)
{
	enum { KEEP = 14, HEAD = 66, TAIL = 44 };
	static uint64_t off[KEEP], full[KEEP];
	uint32_t n = 0, lines = 0, i, k, show, first;

	for (i = 0; i < len;) {
		uint64_t e = i, m;

		while (e < len && buf[e] != '\n') {
			e++;
		}
		m = e - i;
		lines++;
		/* the CPU-monitor denial repeats every second and would bury every other line */
		if (m > 6 && !line_holds_ci(buf + i, m, "escape CPU monitor") &&
		    !line_holds_ci(buf + i, m, "work_interval_ctl")) {
			off[n % KEEP] = i;
			full[n % KEEP] = m;
			n++;
		}
		i = (uint32_t)(e + 1);
	}
	print(" of %u lines on the console, the last %u (the CPU-monitor repeat left out):\n",
	    lines, n < KEEP ? n : KEEP);
	if (n == 0) {
		print(" (there were none)\n");
		return;
	}
	show = n < KEEP ? n : KEEP;
	first = n - show;
	for (k = 0; k < show; k++) {
		uint64_t slot = (first + k) % KEEP;
		uint64_t e = full[slot];

		put_char(' ');
		put_char('|');
		/*
		 * What these lines are read for is at both ends: which call it was at the front, and what
		 * it returned at the back. The middle is a path, and a path is what the row after it says.
		 */
		if (e <= HEAD + TAIL + 6) {
			put_span(buf, off[slot], off[slot] + e);
		} else {
			put_span(buf, off[slot], off[slot] + HEAD);
			print(" ... ");
			put_span(buf, off[slot] + e - TAIL, off[slot] + e);
		}
		put_char('\n');
	}
}

static void
print_kernel_log(void)
{
	const struct kernel_live *live = running_live != NULL ? running_live : last_live;
	uint64_t base, heads[8], first_header = 0, last_header = 0, i, next;
	uint32_t len = 0, wrapped = 0, ring_at = 0, head, ring, total, keep, skip, p, n = 0;
	uint32_t snapshots = 0, shown, k;
	const char *klog;

	print("\n== THE KERNEL'S OWN LOG ==\n");
	if (live == NULL || live->log == 0 || live->log_len == 0) {
		print(" the kernel published no log\n== END OF THE KERNEL'S OWN LOG ==\n");
		return;
	}
	if (!hk_kernel_dword(live, live->log_len, &len) || len == 0) {
		print(" it is empty: nothing was written before the kernel returned\n");
		print("== END OF THE KERNEL'S OWN LOG ==\n");
		return;
	}
	/*
	 * The log is a straight head and then a ring written in circles. The kernel leaves the length at
	 * exactly head + ring once the ring has gone round, so the length says which state it is in and
	 * the flag itself need not be read (a bool is a byte, and a word read of it could pick up its
	 * neighbour).
	 */
	if (live->log_ring_at != 0) {
		(void)hk_kernel_dword(live, live->log_ring_at, &ring_at);
	}
	head = (uint32_t)live->log_head;
	ring = (uint32_t)live->log_ring;
	if (head == 0 || ring == 0) {
		head = 256u * 1024u;
		ring = 1024u * 1024u;
	}
	if (ring_at >= ring) {
		ring_at = 0;
	}
	wrapped = len >= head + ring;
	total = wrapped != 0 ? head + ring : (len < head + ring ? len : head + ring);
	if (total == 0) {
		print(" the log is empty\n== END OF THE KERNEL'S OWN LOG ==\n");
		return;
	}

	base = live->log + running_slide;
	if (!hk_word_readable(base) || !hk_word_readable(base + total - 1)) {
		print(" it sits at %x, which cannot be read\n", (uint32_t)base);
		print("== END OF THE KERNEL'S OWN LOG ==\n");
		return;
	}
	flush_dcache(base, base + total);
	klog = (const char *)(uintptr_t)base;

	/*
	 * The newest text is not contiguous once the ring has gone round: put the tail of it into one
	 * straight span, in the order it was written. The tail is what matters -- the last snapshot.
	 */
	keep = total > sizeof(kview) ? (uint32_t)sizeof(kview) : total;
	skip = total - keep;
	for (p = skip; p < total; p++) {
		uint32_t q;

		if (wrapped == 0 || p < head) {
			q = p;
		} else {
			q = head + (ring_at + (p - head)) % ring;
		}
		if (q >= head + ring) {
			q = head;
		}
		kview[n++] = klog[q];
	}
	klog = kview;
	len = n;
	kview_len = n;

	/* every stack snapshot announces itself with its thread count and the cache slide */
	for (i = 0; i < len; i = next) {
		for (next = i; next < len && klog[next] != '\n'; next++) {
		}
		if (text_holds(klog + i, next - i, "ustacks: fired,")) {
			if (snapshots == 0) {
				first_header = i;
			}
			heads[snapshots % 8] = i;
			snapshots++;
			last_header = i;
		}
		next++;
	}
	kview_from = last_header;
	kview_has = snapshots != 0;
	print(" %u bytes written, %u stack snapshots taken\n", total, snapshots);
	/*
	 * Whether the sampler was ever set up, before asking where its stacks went. A sampler that was
	 * never armed leaves no line of its own behind, and neither does one that armed and found
	 * nothing -- but only the first means the boot arguments never arrived.
	 */
	{
		uint32_t armed = 0, when = 0;

		if (live->ustacks_armed != 0 && live->ustacks_at != 0) {
			(void)hk_kernel_dword(live, live->ustacks_armed, &armed);
			(void)hk_kernel_dword(live, live->ustacks_at, &when);
		}
		if (armed == 0) {
			print(" the sampler was never armed: the boot arguments did not reach it\n");
		} else {
			print(" the sampler was armed for %d name(s), to fire at %d s\n", armed, when);
		}
	}

	if (snapshots == 0) {
		/* nothing of the sort: at least say what the last lines were */
		uint64_t from = len > 900 ? len - 900 : 0;

		while (from != 0 && from < len && klog[from - 1] != '\n') {
			from++;
		}
		print(" no stacks were taken; the last of it reads:\n");
		put_span(klog, from, len);
		print("\n== END OF THE KERNEL'S OWN LOG ==\n");
		return;
	}

	/* when they were taken: the uptime is the only part that differs between the headers */
	shown = snapshots < 8 ? snapshots : 8;
	for (k = 0; k < shown; k++) {
		uint64_t off = heads[(snapshots - shown + k) % 8], e = off, at = off, stop, j;

		while (e < len && klog[e] != '\n') {
			e++;
		}
		/* the marker names no time of its own; the first process header after it does */
		for (j = off; j + 7 <= len; j++) {
			if (memcmp(klog + j, "uptime ", 7) == 0) {
				at = j + 7;
				break;
			}
			if (j > off + 900) {
				break;
			}
		}
		for (stop = at; stop < e && klog[stop] != ','; stop++) {
		}
		print(" snapshot %u: ", snapshots - shown + k + 1);
		put_span(klog, at, stop);
		print(" seconds in\n");
	}

	/*
	 * The stacks themselves. The first one and the last one, because a process that was already
	 * waiting at the first and is still waiting at the last did not move in between, and a process
	 * that was working at the first and waiting at the last stopped somewhere in the middle.
	 */
	if (first_header != last_header) {
		print(" the first of them, earlier:\n");
		print_ustacks_block(klog, len, first_header);
	}
	print(" the last, in full:\n");
	print_ustacks_block(klog, len, last_header);
	print_console_lines(klog, len);
	print("== END OF THE KERNEL'S OWN LOG ==\n");
}

/*
 * The lines the touch driver wrote, found by name and printed alone.
 *
 * print_kernel_log() keeps the newest part of the log, because that is what says where a boot
 * stopped. The touch driver speaks in the first second of a run, and by the time the kernel
 * returns there are thousands of launchd lines behind it -- the one line that says whether the
 * chip answered is the one a tail would have dropped. So it is looked for instead: a straight
 * read of the head, where those lines sit long before the ring turns, and only the matching
 * lines are put on the glass.
 */
static void
print_touch_lines(void)
{
	const struct kernel_live *live = running_live != NULL ? running_live : last_live;
	uint64_t base, i, next;
	uint32_t len = 0, total;
	const char *klog;
	int found = 0;

	print("\n== WHAT THE TOUCH DRIVER SAID ==\n");
	if (live == NULL || live->log == 0) {
		print(" the kernel published no log\n== END ==\n");
		return;
	}
	if (!hk_kernel_dword(live, live->log_len, &len) || len == 0) {
		print(" the log is empty: nothing was written before the kernel returned\n== END ==\n");
		return;
	}
	total = len < 512u * 1024u ? len : 512u * 1024u;
	base = live->log + running_slide;
	if (!hk_word_readable(base) || !hk_word_readable(base + total - 1)) {
		print(" the log at %x cannot be read\n== END ==\n", (uint32_t)base);
		return;
	}
	flush_dcache(base, base + total);
	klog = (const char *)(uintptr_t)base;
	for (i = 0; i < total; i = next) {
		uint64_t at;

		for (next = i; next < total && klog[next] != '\n'; next++) {
		}
		if (text_holds(klog + i, next - i, "touch_ft") ||
		    text_holds(klog + i, next - i, "touch:") ||
		    text_holds(klog + i, next - i, "panic(")) {
			for (at = i; at < next && at - i < 110; at++) {
				unsigned char ch = (unsigned char)klog[at];

				if (ch == '\t' || (ch >= 0x20 && ch < 0x7f)) {
					put_char(ch);
				}
			}
			put_char('\n');
			if (++found >= 30) {
				break;
			}
		}
		next++;
	}
	if (found == 0) {
		print(" none: the driver never got as far as saying anything\n");
	}
	print("== END ==\n");
}

/*
 * The A630's own last words (esp-touch153, narrowed in esp-touch154).
 *
 * The driver's trace goes into the kernel log, and this short page would otherwise never show it: it
 * quotes the *first* errors of the boot, and the A630 speaks at the end of it.
 *
 * The kernel also writes a heartbeat line every 250 ms -- "t <tid> <tid> ... - - -", one field per
 * processor -- and once the driver stops saying anything those lines are all that is left: esp-touch153
 * printed the last kilobyte and a half of the log and got sixty of them, with the driver's own last
 * word above them and nothing else. So this version picks the lines that matter rather than the bytes
 * at the end: the last MIN(32) lines that name mi8gpu, oldest first, up to 2400 characters of them.
 * Nothing is printed when the driver never spoke, so a run that never reaches the GPU keeps the page
 * it had.
 */
#define GPU_TRACE_LINES         40
#define GPU_TRACE_CHARS         3200

static void
print_gpu_trace(const char *klog, uint64_t klog_len)
{
	uint64_t at[GPU_TRACE_LINES], len[GPU_TRACE_LINES];
	uint64_t total = 0, i, e, from, bytes = 0;

	if (klog == NULL || klog_len < 64) {
		return;
	}
	for (i = 0; i < klog_len; i = e + 1) {
		for (e = i; e < klog_len && klog[e] != '\n'; e++) {
		}
		if (line_has(klog + i, e - i, "mi8gpu")) {
			at[total % GPU_TRACE_LINES] = i;
			len[total % GPU_TRACE_LINES] = e - i;
			total++;
		}
	}
	if (total == 0) {
		return;
	}
	from = total > GPU_TRACE_LINES ? total - GPU_TRACE_LINES : 0;
	/* the newest lines decide how far back the page can afford to go */
	for (i = total; i > from; i--) {
		bytes += len[(i - 1) % GPU_TRACE_LINES] + 1;
		if (bytes > GPU_TRACE_CHARS) {
			from = i;
			break;
		}
	}
	print("\n== THE A630'S LAST WORDS ==\n");
	for (i = from; i < total; i++) {
		uint64_t s = at[i % GPU_TRACE_LINES], n = len[i % GPU_TRACE_LINES], j;

		for (j = 0; j < n; j++) {
			unsigned char ch = (unsigned char)klog[s + j];

			if (ch == '\t' || (ch >= 0x20 && ch < 0x7f)) {
				put_char(ch);
			}
		}
		put_char('\n');
	}
}

static void
print_last_switches(void)
{
	const struct kernel_live *live = running_live != NULL ? running_live : last_live;
	const struct kernel_switch *ring;
	uint64_t count, show;
	uint32_t seq;

	/*
	 * Whether the kernel hung or came back on its own (loader_return_after), the ring is what it did
	 * last, so both endings print it: a kernel that stops its log while its timer still ticks is the
	 * case this ring exists for, and it is not the one the loader calls hung.
	 */
	if (live == NULL || live->switches == 0 || live->switch_ring == 0 || live->switch_seq == 0) {
		return;
	}
	ring = (const struct kernel_switch *)(live->switches + running_slide);
	flush_dcache((uint64_t)(uintptr_t)ring, (uint64_t)(uintptr_t)ring + live->switch_ring * sizeof(*ring));
	flush_dcache(live->switch_seq + running_slide, live->switch_seq + running_slide + 4);
	seq = *(volatile uint32_t *)(live->switch_seq + running_slide);
	if (seq == 0) {
		/* the hook never ran: the kernel stopped before its first switch, or before it was armed */
		print("\n== NO CONTEXT SWITCH WAS RECORDED ==\n");
		return;
	}
	count = seq < live->switch_ring ? seq : live->switch_ring;
	show = count < 16 ? count : 16;
	{
		const struct kernel_thread_table *names = names_table_of(live, running_slide);

		if (names != NULL) {
			print("\n== LAST %d CONTEXT SWITCHES (of %d, %s; %d threads named of %d procs%s) ==\n",
			    show, seq, kernel_was_hung ? "hung" : "returned", names->count, names->procs,
			    names->walking != 0 ? ", a walk was cut short" : "");
		} else {
			print("\n== LAST %d CONTEXT SWITCHES (of %d, %s; no table of names) ==\n", show, seq,
			    kernel_was_hung ? "hung" : "returned");
		}
	}
	/*
	 * In the order they happened, not in slot order: the ring wraps, so its slots 48..63 hold the
	 * oldest entries of the last 64, not the newest. Counting from the sequence number the kernel
	 * keeps outside the ring puts the last switch on the last line, which is where it is wanted.
	 *
	 * A row of the table names a thread by the process it belongs to. The kernel's own threads have
	 * no process (pid 0) and so no name; they are told apart by where they wait (the continuation,
	 * a kernel address: written here as it is, to be looked up in the kernel's symbols) and by
	 * thread->options, whose 0x80 says an idle thread -- the two things that say which kernel
	 * thread one of them is.
	 */
	for (uint32_t n = seq - (uint32_t)show; n != seq; n++) {
		const struct kernel_switch *e = &ring[n % live->switch_ring];
		char comm[sizeof(e->comm) + 1];
		const struct kernel_thread_row *row;

		for (unsigned k = 0; k < sizeof(e->comm); k++) {
			comm[k] = e->comm[k];
			if (comm[k] == 0) {
				break;
			}
		}
		comm[sizeof(e->comm)] = 0;
		print(" %d > %d  ", e->from, e->to);
		/*
		 * The entry was named at the switch itself (osfmk/arm64/pcb.c: hk_name_thread), so it says
		 * whose the last thread was even if the table of names was never written or its walk was
		 * cut short. Only when it carries nothing is the table asked.
		 */
		if (comm[0] != 0) {
			print("%s (%d)", comm, e->pid);
		} else if (e->continuation != 0 || e->options != 0) {
			print("kernel thread, o%x, resumes at %x", e->options, e->continuation);
		} else if ((row = find_thread_row(live, running_slide, e->to)) != NULL) {
			if (row->pid != 0) {
				print("%s (%d)", row->comm, row->pid);
			} else {
				print("kernel thread, o%x, resumes at %x", row->options, row->continuation);
			}
		} else {
			print("? (%d)", e->to);
		}
		if (n + 1 == seq) {
			print("   <- took a processor and stayed");
		}
		put_char('\n');
	}
	print("== END OF SWITCHES ==\n");
}

/* A call of the firmware's power interface, the way this platform makes them. */
static int64_t
psci_call(uint64_t function, uint64_t a1, uint64_t a2, uint64_t a3)
{
	int64_t status;

	if (PLAT->psci_hvc) {
		register uint64_t x0 __asm__("x0") = function;
		register uint64_t x1 __asm__("x1") = a1;
		register uint64_t x2 __asm__("x2") = a2;
		register uint64_t x3 __asm__("x3") = a3;

		__asm__ volatile ("hvc #0" : "+r" (x0), "+r" (x1), "+r" (x2), "+r" (x3)
                        : : "x4", "x5", "x6", "x7", "x8", "x9", "x10", "x11", "x12", "x13", "x14", "x15", "x16", "x17");
		status = (int64_t)x0;
	} else {
		smc_x3 = a3;
		status = (int64_t)smc_call(function, a1, a2, NULL, NULL);
		smc_x3 = 0;
	}
	return status;
}

/*
 * Run the kernel on the core with that MPIDR and wait until it is back. Returns 0 when it has
 * been and gone (the caller goes on as after loader_return_stub), a negative number if the
 * firmware refused to start the core, OTHER_CPU_NOT_STARTED, or OTHER_CPU_HUNG: then the kernel
 * is still sitting on that core, but what it logged is there to be read (loader_ctx, as after a
 * return). `live` is where the kernel shows its signs of life, if it has such a place;
 * `budget` is how many seconds it has said it will run.
 */
static int64_t
run_on_other_cpu(uint64_t mpidr, uint64_t entry, uint64_t boot_args_pa, const struct kernel_live *live, uint64_t slide,
    uint64_t budget)
{
	uint64_t daif = 0, group1 = 0, started, last_pet, last_battery, last_beat_at, last_beat = 0, noted = 0;
	int64_t status;
	int arrived = 0, watching_only = 0;

	running_live = live;
	last_live = live;
	run_active = 1;
	running_slide = slide;
	other_cpu_start.entry = entry;
	other_cpu_start.boot_args = boot_args_pa;
	other_cpu_start.report = handoff_report_pa;   /* the pin probe, asked by that core with the MMU off */
	other_cpu_stage = 0;
	other_cpu_done = 0;
	psci_by_hvc = PLAT->psci_hvc;
	/* that core starts with its caches off: all it reads must be in memory, not in this core's cache */
	clean_dcache((uint64_t)(uintptr_t)&other_cpu_start, (uint64_t)(uintptr_t)&other_cpu_start + sizeof(other_cpu_start));
	clean_dcache((uint64_t)(uintptr_t)&other_cpu_stage, (uint64_t)(uintptr_t)&other_cpu_stage + 8);
	clean_dcache((uint64_t)(uintptr_t)&other_cpu_done, (uint64_t)(uintptr_t)&other_cpu_done + 8);
	clean_dcache((uint64_t)(uintptr_t)&psci_by_hvc, (uint64_t)(uintptr_t)&psci_by_hvc + 8);
	clean_dcache((uint64_t)(uintptr_t)&other_cpu_entry, (uint64_t)(uintptr_t)&other_cpu_entry + 0x1000);
	clean_dcache((uint64_t)(uintptr_t)loader_ctx, (uint64_t)(uintptr_t)loader_ctx + sizeof(loader_ctx));

	/* the last argument arrives in that core's x0 */
	{
		int quiet = screen_quiet;

		screen_quiet = 0;
		print("core %x: asking the firmware to start it\n", mpidr);
		screen_quiet = quiet;
	}
	status = psci_call(PSCI_CPU_ON, mpidr, (uint64_t)(uintptr_t)&other_cpu_entry, (uint64_t)(uintptr_t)&other_cpu_start);

	started = last_pet = last_battery = last_beat_at = READ_SYSREG(CNTVCT_EL0);
	/*
	 * Nothing is printed once that core may already have written its answers into the last row of
	 * the glass: this console draws into the same glass, and a line here would scroll the row away
	 * before it was read. A refusal is the one answer worth the row -- because then no answer is
	 * coming -- and the long report at the end still says the core was started and never arrived.
	 */
	if (status != 0) {
		int quiet = screen_quiet;

		screen_quiet = 0;
		print("core %x: the firmware refused to start it (%d)\n", mpidr, (uint64_t)status);
		screen_quiet = quiet;
	}
	if (PLAT->log_other_cpu) {
		flush_log();
	}
	while (status == 0) {
		/*
		 * The first seconds are the ones in which a new arrangement goes wrong, and a machine
		 * that resets takes this loader's memory with it: where there is storage for the log,
		 * what the kernel is seen to do goes there as it happens. That needs UEFI's services,
		 * so until NOTE_SECONDS are over this core keeps its interrupts.
		 */
		if (!watching_only && seconds_since(started) >= noted + 2) {
			noted = seconds_since(started);
			if (PLAT->log_other_cpu) {
				if (!arrived) {
					print("%d s: the core has not arrived\n", noted);
				} else {
					note_kernel_progress(live, slide, noted);
				}
				flush_log();
			} else if (arrived && live != NULL) {
				/*
				 * A line every two seconds on the screen: how far the kernel has got. Without it a
				 * run that dies before its first word looks exactly like one that never started.
				 */
				flush_dcache(live->log_len + slide, live->log_len + slide + 4);
				print("%d s: the kernel has logged %d bytes, heartbeat %d\n", noted,
				    (uint64_t)*(volatile uint32_t *)(live->log_len + slide), live->heartbeat);
			}
		}
		/*
		 * After that this core only watches: no interrupts (the kernel reprograms the interrupt
		 * controller's shared half; UEFI's handlers had better not run on top of that for long).
		 */
		if (!watching_only && seconds_since(started) >= NOTE_SECONDS) {
			watching_only = 1;
			daif = READ_SYSREG(DAIF);
			__asm__ volatile ("msr daifset, #0xf");
			group1 = READ_SYSREG(S3_0_C12_C12_7);          /* ICC_IGRPEN1_EL1 */
			__asm__ volatile ("msr S3_0_C12_C12_7, %0\nisb" : : "r" ((uint64_t)0));
		}
		/* both are written by a core with its caches off: look at memory, not at our copy */
		flush_dcache((uint64_t)(uintptr_t)&other_cpu_done, (uint64_t)(uintptr_t)&other_cpu_done + 8);
		if (other_cpu_done) {
			/* what the kernel returned, written the same way */
			flush_dcache((uint64_t)(uintptr_t)&loader_ctx[CTX_LOG_PA], (uint64_t)(uintptr_t)&loader_ctx[CTX_KSP + 1]);
			break;
		}
		if (!arrived) {
			flush_dcache((uint64_t)(uintptr_t)&other_cpu_stage, (uint64_t)(uintptr_t)&other_cpu_stage + 8);
			arrived = other_cpu_stage != 0;
			if (!arrived && seconds_since(started) >= START_SECONDS) {
				status = OTHER_CPU_NOT_STARTED;
			}
		}
		/* the pin probe's answers, the instant that core leaves them in the glass */
		watch_handoff_report();
		/*
		 * The watchdog is this core's to feed for as long as the kernel is expected to run:
		 * the kernel does it too, but whether that counts from another core is not known.
		 * After that a kernel that neither returns nor hangs visibly meets the watchdog.
		 */
		if (wdt_armed && seconds_since(last_pet) >= 5 && seconds_since(started) < budget + 60) {
			wdt_pet();
			last_pet = READ_SYSREG(CNTVCT_EL0);
		}
		/* Qualcomm's UEFI charger stack owns the PMIC/GLINK side; keep XNU's cache live. */
		if (charger_enabled && seconds_since(last_battery) >= 5 && hc_list_is_uefis()) {
			/* (not while the kernel's own transfer list is in: Qualcomm's DXEs are not to touch the storage) */
			charger_poll();
			last_battery = READ_SYSREG(CNTVCT_EL0);
		}
		if (arrived && live != NULL) {
			if (live->heartbeat != last_beat) {
				last_beat = live->heartbeat;
				last_beat_at = READ_SYSREG(CNTVCT_EL0);
			} else if (seconds_since(last_beat_at) >= SILENCE_SECONDS) {
				log_of_hung_kernel(live, slide);
				status = OTHER_CPU_HUNG;
			}
		}
		if (block_enabled) {
			block_poll();
		}
		usb_poll_command();
		if (block_enabled) {
			/*
			 * The pause is spent looking at the kernel's mailbox: with one look a pass, a
			 * request waited 60-75 us on average before this core noticed it, more than a
			 * 4 KB ReadBlocks takes (27 us). Same length of pause as below.
			 */
			for (int k = 0; k < 64; k++) {
				block_poll();
				for (volatile int i = 0; i < 300; i++) {
				}
			}
		} else {
			for (volatile int i = 0; i < 20000; i++) {
			}
		}
	}
	running_live = NULL;
	run_active = 0;

	if (watching_only) {
		__asm__ volatile ("msr S3_0_C12_C12_7, %0\nisb" : : "r" (group1));
		__asm__ volatile ("msr daif, %0" : : "r" (daif));
	}
	return status;
}

/* ------------------------------------------------------------------------ */
/* Hypervisor watchdog (Qualcomm "Haven" virtual watchdog, SMC interface as  */
/* used by Linux drivers/virt/haven/hh_virt_wdt.c). Armed for the whole stay */
/* in the loader and the kernel: any hang ends in a reset without a human.   */

#define VIRT_WDT_CONTROL   0x86000005u
#define VIRT_WDT_STATUS    0x86000006u
#define VIRT_WDT_PET       0x86000007u
#define VIRT_WDT_SET_TIME  0x86000008u
#define WDT_BITE_MS        30000u

static const struct platform *PLAT;
static int wdt_armed;

static uint64_t smc_x3;             /* the fourth argument register, for the one call that has one */

static uint64_t
smc_call(uint64_t id, uint64_t a1, uint64_t a2, uint64_t *r1, uint64_t *r2)
{
	register uint64_t x0 __asm__("x0") = id;
	register uint64_t x1 __asm__("x1") = a1;
	register uint64_t x2 __asm__("x2") = a2;
	register uint64_t x3 __asm__("x3") = smc_x3;

	__asm__ volatile ("smc #0" : "+r" (x0), "+r" (x1), "+r" (x2), "+r" (x3)
                : : "x4", "x5", "x6", "x7", "x8", "x9", "x10", "x11", "x12", "x13", "x14", "x15", "x16", "x17");
	if (r1 != NULL) {
		*r1 = x1;
	}
	if (r2 != NULL) {
		*r2 = x2;
	}
	return x0;
}

static void
wdt_pet(void)
{
	if (wdt_armed) {
		smc_call(VIRT_WDT_PET, 0, 0, NULL, NULL);
	}
}

/* Change the time to the bite, and start counting again. The hypervisor takes 16 bits of milliseconds. */
static void
wdt_set_ms(uint64_t ms)
{
	if (ms > 65000) {
		ms = 65000;
	}
	if (wdt_armed) {
		smc_call(VIRT_WDT_SET_TIME, ms, ms, NULL, NULL);
		smc_call(VIRT_WDT_PET, 0, 0, NULL, NULL);
	}
}

static void
wdt_arm(void)
{
	uint64_t ctl = 0, since = 0;

	if (PLAT != &platform_redwood) {
		return; /* SMC is not routed anywhere useful on QEMU virt */
	}
	uint64_t st = smc_call(VIRT_WDT_STATUS, 0, 0, &ctl, &since);
	uint64_t r_time = smc_call(VIRT_WDT_SET_TIME, WDT_BITE_MS, WDT_BITE_MS, NULL, NULL);
	uint64_t r_ctl = smc_call(VIRT_WDT_CONTROL, 3, 0, NULL, NULL);
	uint64_t r_pet = smc_call(VIRT_WDT_PET, 0, 0, NULL, NULL);
	print("watchdog: status ret=%x ctl=%x since_pet=%x; set_time=%x enable=%x pet=%x\n", st, ctl, since, r_time,
	    r_ctl, r_pet);
	wdt_armed = (r_pet == 0);
}

/* ------------------------------------------------------------------------ */
/* UEFI exception hook: put the fault into the log instead of on the screen  */

extern char __ImageBase;

static void EFIAPI
exception_handler(int64_t type, uint64_t *ctx)
{
	static volatile int already;

	if (already) {
		for (;;) {
			__asm__ volatile ("wfi");
		}
	}
	already = 1;
	screen_quiet = 0;               /* the fault has to be readable even when the run went quiet */
	print("\nUEFI EXCEPTION type=%d elr=%x esr=%x far=%x lr=%x sp=%x spsr=%x\n", (uint64_t)type, ctx[EXC_CTX_ELR],
	    ctx[EXC_CTX_ESR], ctx[EXC_CTX_FAR], ctx[EXC_CTX_LR], ctx[EXC_CTX_SP], ctx[EXC_CTX_SPSR]);
	print("loader image base %x (elr offset %x)\n", (uint64_t)(uintptr_t)&__ImageBase,
	    ctx[EXC_CTX_ELR] - (uint64_t)(uintptr_t)&__ImageBase);
	/* stay here: a reset would take the screen with it, and the screen is the only log there is on the phone */
	for (;;) {
		__asm__ volatile ("wfi");
	}
}

static void
install_exception_hook(void)
{
	static const efi_guid cpu_guid = EFI_CPU_ARCH_GUID;
	efi_cpu_arch *cpu;

	if (EFI_ERROR(BS->locate_protocol(&cpu_guid, NULL, (void **)&cpu))) {
		return;
	}
	for (int64_t type = 0; type <= 3; type += 3) { /* synchronous, SError */
		cpu->register_interrupt_handler(cpu, type, NULL);
		efi_status s = cpu->register_interrupt_handler(cpu, type, exception_handler);
		if (EFI_ERROR(s)) {
			print("exception hook %d: status %x\n", (uint64_t)type, s);
		}
	}
}

/* ------------------------------------------------------------------------ */
/* Payload                                                                  */

struct payload_info {
	const uint8_t *kernel;
	uint32_t kernel_size;           /* the kernel entry's size: what its Mach-O header may point into */
	const uint8_t *ramdisk;
	uint32_t ramdisk_size;
	const char *cmdline;
	uint64_t checkpoint;
	uint64_t forced_base;
	uint64_t resident_rd;           /* size of a root image the host put at the resident address */
	const uint8_t *resident;        /* ... or one the payload carries, which the loader puts there itself */
	uint32_t resident_size;
	const char *kernel_version;     /* kernel.ver: the version of the kernel in this payload (tools/kernel-version.py) */
	int usb_mode;
	int usbprobe;                   /* bring the USB controller up by hand and report what it says */
};

static uint64_t
parse_number(const char *c, unsigned base)
{
	uint64_t v = 0;
	for (; *c; c++) {
		uint64_t d = (*c >= '0' && *c <= '9') ? (uint64_t)(*c - '0') : (*c >= 'a' && *c <= 'f') ? (uint64_t)(*c - 'a' + 10) : 16;
		if (d >= base) {
			break;
		}
		v = v * base + d;
	}
	return v;
}

/* How many bytes after the header the walk over a payload's entries may cover: the header's size, but never more than fits */
static uint64_t
payload_walk_size(uint32_t header_size)
{
	uint64_t most = payload_span - 0x100000ULL - sizeof(struct payload_header);

	return header_size < most ? header_size : most;
}

static int
parse_payload(struct payload_info *pi, int verbose)
{
	struct payload_header *ph = (struct payload_header *)(uintptr_t)payload_base;

	memset(pi, 0, sizeof(*pi));
	pi->cmdline = "";
	if (ph->magic != PAYLOAD_MAGIC) {
		print("no payload at %x (magic %x)\n", payload_base, (uint64_t)ph->magic);
		return 0;
	}
	/*
	 * The size in the header is not trusted past what the payload region can hold (the file's size is not
	 * known here), so a wild value cannot send the walk through memory that is not the payload.
	 */
	const uint8_t *p = (const uint8_t *)(ph + 1), *pend = p + payload_walk_size(ph->size);
	while (p + sizeof(struct payload_entry) <= pend) {
		const struct payload_entry *e = (const struct payload_entry *)p;
		const char *text = (const char *)(p + sizeof(*e));
		if (e->name[0] == 0) {
			break;
		}
		if (verbose) {
			print("payload entry '%s' size %x\n", e->name, (uint64_t)e->size);
		}
		/*
		 * An entry that claims more bytes than are left is a torn or made-up payload: the ramdisk copy would read
		 * past it, and the 32-bit rounding below would wrap. Not booted, as with a payload of the wrong magic.
		 */
		if ((uint64_t)e->size > (uint64_t)(pend - (p + sizeof(*e)))) {
			print("payload entry is larger than the payload (size %x): not used\n", (uint64_t)e->size);
			return 0;
		}
		if (str_eq(e->name, "ramdisk")) {
			pi->ramdisk = p + sizeof(*e);             /* becomes /dev/md0, the root device */
			pi->ramdisk_size = e->size;
		} else if (str_eq(e->name, "kernel")) {
			pi->kernel = p + sizeof(*e);
			pi->kernel_size = e->size;
		} else if (str_eq(e->name, "cmdline")) {
			pi->cmdline = text;
			page_cmdline = text;
		} else if (str_eq(e->name, "physbase")) {
			pi->forced_base = parse_number(text, 16); /* testing aid; must be free RAM */
		} else if (str_eq(e->name, "resident")) {
			pi->resident = p + sizeof(*e);            /* the image xl ramdisk would send: a boot with no host */
			pi->resident_size = e->size;
		} else if (str_eq(e->name, "rdres")) {
			pi->resident_rd = parse_number(text, 16); /* e.g. loaded there by QEMU; see RESIDENT_RD_OFFSET */
		} else if (str_eq(e->name, "kernel.ver")) {
			pi->kernel_version = text;                /* printed under the banner; the kernel gets it as hakios_kver */
		} else if (str_eq(e->name, "checkpoint")) {
			pi->checkpoint = parse_number(text, 10);  /* where the kernel should stop and come back */
		} else if (str_eq(e->name, "usb")) {
			pi->usb_mode = 1;                         /* stay in the loader and take commands over USB */
		} else if (str_eq(e->name, "usbprobe")) {
			pi->usbprobe = 1;                         /* esp-touch100: the controller without the firmware */
		}
		p += sizeof(*e) + ((e->size + 15) & ~15u);
	}
	return 1;
}

/* ------------------------------------------------------------------------ */
/* NVRAM image                                                              */
/*                                                                          */
/* iBoot hands the kernel a copy of the NVRAM contents in CHRP format       */
/* (iokit/Kernel/IONVRAMCHRPHandler.cpp). There is no NVRAM here, so build  */
/* an image with a valid header and one empty "common" partition.           */

static void
nvram_chrp_header(uint8_t *h, uint8_t sig, uint32_t bytes, const char *name)
{
	uint16_t blocks = (uint16_t)(bytes / 16), sum;

	memset(h, 0, 16);
	h[0] = sig;
	h[2] = (uint8_t)blocks;
	h[3] = (uint8_t)(blocks >> 8);
	memcpy(h + 4, name, str_len(name));
	/* checksum over signature, length and name, folded to 8 bits */
	sum = h[0];
	for (int i = 2; i < 16; i++) {
		sum += h[i];
	}
	while (sum > 0xff) {
		sum = (sum & 0xff) + (sum >> 8);
	}
	h[1] = (uint8_t)sum;
}

static void
build_nvram_image(uint8_t *image)
{
	uint32_t lo = 1, hi = 0, generation = 1;

	memset(image, 0, NVRAM_BANK_SIZE);
	nvram_chrp_header(image, 0x5a, 0x20, "nvram");                           /* Apple header: 32 bytes */
	nvram_chrp_header(image + 0x20, 0x70, NVRAM_BANK_SIZE - 0x20, "common"); /* the rest: common partition */
	memcpy(image + 20, &generation, 4);
	/* Adler-32 over everything after the checksum field itself */
	for (uint32_t i = 20; i < NVRAM_BANK_SIZE; i++) {
		lo = (lo + image[i]) % 65521;
		hi = (hi + lo) % 65521;
	}
	uint32_t adler = (hi << 16) | lo;
	memcpy(image + 16, &adler, 4);
}

/* ------------------------------------------------------------------------ */
/* Running the kernel                                                       */

static efi_gop *GOP;
/* The display handed to the kernel: the firmware's, or one we set up ourselves (QEMU). base 0 = none. */
static struct {
	uint64_t base;
	uint32_t width, height, stride;
} SCREEN;

/*
 * What the panel's memory held when the kernel gave the glass back.
 *
 * The picture on the panel is painted here, before the kernel starts, and this program cannot see
 * the screen afterwards. The first thing the page does is write characters over whatever is there,
 * so the pixels are read once, now: sixty-four of them, spread over the whole panel, counted as dark
 * or lit and summed. A boot that drew nothing leaves the picture below exactly as it was painted; a
 * boot that drew left something else.
 */
static uint32_t glass_dark, glass_lit, glass_sum, glass_first[6];
static uint32_t glass_wide_lit, glass_wide_read;      /* the whole panel, every other pixel */
static uint32_t glass_x0, glass_y0, glass_x1, glass_y1; /* where the lit pixels reach */
static uint32_t glass_band[5];                        /* lit pixels in five horizontal strips */

/*
 * The panel, read twice over: sixty-four pixels anywhere, and then every second pixel of every
 * second row.
 *
 * Sixty-four samples were the first attempt and they could not be read: a number that says "eleven
 * of them were lit" means nothing without a number to compare it to, and there was none -- the page
 * is written over the panel, so by the time a photograph is taken the frame being measured is gone.
 * What survives into a photograph is shape: how far the lit pixels reach, and how they are spread
 * from the top of the panel to the bottom. The apple painted below is a compact shape in the middle
 * of a black panel. Anything the system drew over it -- a wallpaper, a status bar, a dock -- reaches
 * the edges and the top and bottom strips. That distinction needs no baseline.
 */
static void
sample_glass(void)
{
	if (SCREEN.base == 0 || SCREEN.width == 0 || SCREEN.height == 0 || SCREEN.stride == 0) {
		return;
	}
	glass_x0 = SCREEN.width;
	glass_y0 = SCREEN.height;
	for (uint32_t i = 0; i < 64; i++) {
		uint32_t x = (uint32_t) (((uint64_t) (i % 8) * 2654435761u) % SCREEN.width);
		uint32_t y = (uint32_t) (((uint64_t) (i / 8) * 2246822519u) % SCREEN.height);
		uint32_t v = *(volatile uint32_t *) (uintptr_t)
		    (SCREEN.base + (uint64_t) y * SCREEN.stride + (uint64_t) x * 4);

		glass_sum = glass_sum * 31u + v;
		if ((v & 0x00ffffffu) == 0) {
			glass_dark++;
		} else {
			glass_lit++;
		}
		if (i < 6) {
			glass_first[i] = v;
		}
	}
	for (uint32_t y = 0; y < SCREEN.height; y += 2) {
		volatile uint32_t *row = (volatile uint32_t *) (uintptr_t)
		    (SCREEN.base + (uint64_t) y * SCREEN.stride);

		for (uint32_t x = 0; x < SCREEN.width; x += 2) {
			if ((row[x] & 0x00ffffffu) == 0) {
				continue;
			}
			glass_wide_lit++;
			glass_band[(uint64_t) y * 5 / SCREEN.height]++;
			if (x < glass_x0) {
				glass_x0 = x;
			}
			if (x > glass_x1) {
				glass_x1 = x;
			}
			if (y < glass_y0) {
				glass_y0 = y;
			}
			if (y > glass_y1) {
				glass_y1 = y;
			}
		}
		glass_wide_read += (SCREEN.width + 1) / 2;
	}
}

static void
print_glass(void)
{
	if (SCREEN.base == 0) {
		return;
	}
	print("\n== THE GLASS, AS IT WAS LEFT ==\n");
	print(" of 64 pixels: %u dark, %u lit, sum %x\n", glass_dark, glass_lit, glass_sum);
	print(" first six: %x %x %x %x %x %x\n", glass_first[0], glass_first[1], glass_first[2],
	    glass_first[3], glass_first[4], glass_first[5]);
	print(" whole panel: %u lit of %u read\n", glass_wide_lit, glass_wide_read);
	if (glass_wide_lit != 0) {
		print(" they reach x %u..%u of %u, y %u..%u of %u\n", glass_x0, glass_x1, SCREEN.width - 1,
		    glass_y0, glass_y1, SCREEN.height - 1);
	}
	print(" top to bottom: %u / %u / %u / %u / %u\n", glass_band[0], glass_band[1], glass_band[2],
	    glass_band[3], glass_band[4]);
	print(" panel %ux%u stride %u base %x\n", SCREEN.width, SCREEN.height, SCREEN.stride,
	    (uint32_t) SCREEN.base);
}
static uint64_t win_base, win_size; /* XNU's physical memory window, claimed once */
static uint64_t resident_rd_size;   /* root image kept at win_base + RESIDENT_RD_OFFSET, 0 if none */

/*
 * The big Darwin system image (system.apfs, ~2.5 GB) does not fit the 63 MiB payload. It is written
 * raw into the darwin GPT partition, and this reads it from there into the resident area, as
 * `xl ramdisk` would have put it. resident_ufs=<hex bytes> in the payload's cmdline asks for it.
 */

/* the darwin GPT partition, by name (the way find_log_partition finds logdump) */
static efi_block_io *
find_darwin_partition(void)
{
	static const efi_guid part_guid = EFI_PARTITION_INFO_GUID;
	static const efi_guid blk_guid = EFI_BLOCK_IO_GUID;
	static const char16 want[] = u"darwin";
	efi_handle *handles;
	uint64_t count;

	if (EFI_ERROR(BS->locate_handle_buffer(ByProtocol, &part_guid, NULL, &count, &handles))) {
		return NULL;
	}
	for (uint64_t i = 0; i < count; i++) {
		efi_partition_info *info;
		efi_block_io *bio;
		int match = 1;

		if (EFI_ERROR(BS->handle_protocol(handles[i], &part_guid, (void **)&info)) || info->type != 2) {
			continue;
		}
		for (unsigned k = 0; k < sizeof(want) / sizeof(want[0]); k++) {
			if (info->name[k] != want[k]) {
				match = 0;
				break;
			}
		}
		if (match && !EFI_ERROR(BS->handle_protocol(handles[i], &blk_guid, (void **)&bio))) {
			/* (the handle array is pool memory the caller owns; this runs once per boot) */
			BS->free_pool(handles);
			return bio;
		}
	}
	BS->free_pool(handles);
	return NULL;
}

/* read `bytes` from the start of darwin into the resident area, block by block */
static int
resident_from_darwin(uint64_t bytes)
{
	efi_block_io *bio = find_darwin_partition();
	uint64_t bs, done = 0, lba = 0;
	uint8_t *dest;

	if (bio == NULL) {
		print("resident_ufs: no darwin partition\n");
		return 0;
	}
	bs = bio->media->block_size;
	if (bs == 0 || bs > sizeof(ufs_buffer) ||
	    (bio->media->last_block + 1) * bs < bytes) {
		print("resident_ufs: darwin is smaller than %x bytes\n", (uint64_t)bytes);
		return 0;
	}
	/* the resident area must be free: the same rule as a payload resident image */
	if (win_size <= RESIDENT_RD_OFFSET + RESIDENT_RD_RESERVE ||
	    bytes > win_size - RESIDENT_RD_OFFSET - RESIDENT_RD_RESERVE) {
		print("resident_ufs: %x bytes does not fit in the memory window\n", (uint64_t)bytes);
		return 0;
	}
	dest = (uint8_t *)(win_base + RESIDENT_RD_OFFSET);
	while (done < bytes) {
		uint64_t want = bytes - done < sizeof(ufs_buffer) ? bytes - done : sizeof(ufs_buffer);

		want = want / bs * bs;                  /* whole blocks only */
		if (want == 0) {
			want = bs;
		}
		if (EFI_ERROR(bio->read_blocks(bio, bio->media->media_id, lba, want, ufs_buffer))) {
			print("resident_ufs: read error at block %d\n", (uint64_t)lba);
			return 0;
		}
		memcpy(dest + done, ufs_buffer, want);
		done += want;
		lba += want / bs;
		if (wdt_armed) {
			wdt_pet();
		}
	}
	print("resident_ufs: %x bytes from darwin at %x (resident)\n", (uint64_t)bytes,
	    (uint64_t)(uintptr_t)dest);
	return 1;
}

/*
 * Where the hand-off trampoline and its probe stub are copied.
 *
 * Not win_base: on this board phys_base == win_base, so that is the first byte of the kernel image --
 * a trampoline written there eats the kernel's header, and the stub 4 KB further on eats its text.
 * Not the top of the window either: that may fall in a different 1 GB block, which the firmware can
 * map with different attributes. It goes just past 'top', the end of everything this loader wrote
 * (kernel, ramdisk, device tree, boot_args): same pages as the kernel, nothing there, and nothing
 * writes there again before the trampoline runs.
 */
static uint64_t handoff_hole;

/* Paint a band of the panel while the MMU is still on: a landmark that says "the loader got this far". */
static void
paint_band(uint64_t row0, uint64_t rows, uint32_t colour)
{
	uint64_t stride = SCREEN.stride;
	uint64_t width = SCREEN.width;

	if (SCREEN.base == 0 || stride == 0 || width == 0) {
		return;
	}
	if (row0 + rows > SCREEN.height) {
		rows = SCREEN.height > row0 ? SCREEN.height - row0 : 0;
	}
	for (uint64_t r = 0; r < rows; r++) {
		uint32_t *p = (uint32_t *)(uintptr_t)(SCREEN.base + (row0 + r) * stride);
		for (uint64_t x = 0; x < width; x++) {
			p[x] = colour;
		}
	}
	clean_dcache(SCREEN.base + row0 * stride, SCREEN.base + (row0 + rows) * stride);
}
static char last_result[64] = "idle";

static void
set_result(const char *what, uint64_t a, uint64_t b)
{
	uint32_t saved = log_len;
	uint32_t start = log_len;
	print("%s %d %x", what, a, b);
	uint32_t n = log_len - start;
	if (n > sizeof(last_result) - 1) {
		n = sizeof(last_result) - 1;
	}
	memcpy(last_result, log_buf + start, n);
	last_result[n] = 0;
	log_len = saved;
}

/* Every range of the firmware's memory map of 1 MB or more, and the total of each type. */
static void
print_memory_map(void)
{
	static uint8_t map_buf[65536];
	uint64_t map_size = sizeof(map_buf), map_key, desc_size, totals[16];
	uint32_t desc_ver;

	if (EFI_ERROR(BS->get_memory_map(&map_size, map_buf, &map_key, &desc_size, &desc_ver))) {
		print("GetMemoryMap failed\n");
		return;
	}
	memset(totals, 0, sizeof(totals));
	print("memory map (type 7 = free, 1/2 = loader, 3/4 = boot services, 5/6 = runtime, 0 = reserved):\n");
	for (uint64_t off = 0; off < map_size; off += desc_size) {
		efi_memory_descriptor *d = (efi_memory_descriptor *)(map_buf + off);

		if (d->type < 16) {
			totals[d->type] += d->pages << 12;
		}
		if (d->pages >= 256) {
			print("  %x - %x  type %d  %d MB\n", d->phys_start, d->phys_start + (d->pages << 12), (uint64_t)d->type,
			    d->pages >> 8);
		}
	}
	for (int t = 0; t < 16; t++) {
		if (totals[t] != 0) {
			print("  total of type %d: %d MB\n", (uint64_t)t, totals[t] >> 20);
		}
	}
}

static int
choose_window(const struct payload_info *pi)
{
	static uint8_t map_buf[65536];
	uint64_t map_size = sizeof(map_buf), map_key, desc_size;
	uint32_t desc_ver;
	uint64_t best_base = 0, best_size = 0;
	uint64_t pay_lo = payload_base, pay_hi = payload_base + payload_span;

	if (win_size != 0) {
		return 1;
	}
	if (EFI_ERROR(BS->get_memory_map(&map_size, map_buf, &map_key, &desc_size, &desc_ver))) {
		print("GetMemoryMap failed\n");
		return 0;
	}
	for (uint64_t off = 0; off < map_size; off += desc_size) {
		efi_memory_descriptor *d = (efi_memory_descriptor *)(map_buf + off);
		if (d->type != EfiConventionalMemory) {
			continue;
		}
		uint64_t lo = d->phys_start, hi = d->phys_start + (d->pages << 12);
		/* the payload sits in RAM that UEFI may consider free: stay clear of it */
		if (lo < pay_hi && hi > pay_lo) {
			if (pay_lo - lo > hi - pay_hi && pay_lo > lo) {
				hi = pay_lo;
			} else {
				lo = pay_hi;
			}
		}
		lo = (lo + BASE_ALIGN - 1) & ~(BASE_ALIGN - 1);
		hi &= ~(BASE_ALIGN - 1);
		if (hi > lo && hi - lo > best_size) {
			best_base = lo;
			best_size = hi - lo;
		}
	}
	print("largest free block %x size %x\n", best_base, best_size);
	if (pi->forced_base != 0) {
		best_base = pi->forced_base;
		best_size = MAX_MEM_SIZE;
	}
	if (best_size > MAX_MEM_SIZE) {
		best_size = MAX_MEM_SIZE;
	}
	/* UEFI stays alive while the kernel runs, so the kernel must own all of its window. */
	uint64_t claim = best_base;
	efi_status s = BS->allocate_pages(AllocateAddress, EfiLoaderData, best_size >> 12, &claim);
	print("phys window %x size %x, claim status %x\n", best_base, best_size, s);
	if (EFI_ERROR(s)) {
		return 0;
	}
	win_base = best_base;
	win_size = best_size;
	return 1;
}

/*
 * The hand-off trampoline.
 *
 * The MMU cannot be turned off from this program's own code. Mu loads the loader at a physical address
 * and maps it somewhere else: PAR_EL1 says the code at 0xa1002040 is at 0x81002040 in RAM. The moment
 * 'msr sctlr_el1' clears M, the very next instruction is fetched at the value of the program counter,
 * which is now read as a physical address -- a different place, holding something else. There is no
 * exception to see: the vectors are at a virtual address too. The phone just stops.
 *
 * So the switch is made from code that has no such difference: this trampoline is copied to a physical
 * address inside the kernel's window, where PAR_EL1 shows virtual == physical, and entered with the MMU
 * still on. Everything after 'msr sctlr_el1' -- the 'ic iallu', the branch to the kernel -- is fetched
 * from the address it was copied to. Only then is the kernel's entry (a physical address, as iBoot
 * would give it) safe to branch to.
 *
 * Its two literals are filled in after the copy, so it has no absolute addresses of its own.
 */
#define TRAMP_LITERALS  44              /* quads after the code: the hand-off, the bands, the table, the report */
extern const uint8_t handoff_trampoline[], handoff_trampoline_end[];

__asm__ (
        ".text\n"
        ".balign 64\n"
        ".globl handoff_trampoline\n"
        "handoff_trampoline:\n"
        "  msr  daifset, #0xf\n"
        "  adr  x12, 9f\n"
        "  ldp  x9, x10, [x12]\n"           /* where to go: a physical address, and boot_args for x0 */
        "  ldp  x13, x14, [x12, #16]\n"     /* band painted on entry: frame buffer, colour */
        "  ldr  x15, [x12, #32]\n"          /* how many pixels of it */
        "  ldp  x16, x17, [x12, #40]\n"     /* band painted after the switch: frame buffer, colour */
        "  ldr  x18, [x12, #56]\n"
        "  cbz  x15, 1f\n"                  /* no screen: do not write to address zero */
        "0:\n"
        "  str  w14, [x13], #4\n"            /* the band buffer, never x9: that is where we are going */
        "  subs x15, x15, #1\n"
        "  b.ne 0b\n"
        "1:\n"
        "  mrs  x11, sctlr_el1\n"
        "  bic  x11, x11, #0x1\n"           /* M: the MMU off */
        "  bic  x11, x11, #0x4\n"           /* C: the data cache off */
        "  bic  x11, x11, #0x1000\n"        /* I: the instruction cache off */
        "  msr  sctlr_el1, x11\n"
        "  isb\n"
        /*
         * The pin controller, asked here and not in the kernel: the MMU is off, so these are the
         * physical addresses themselves and no page table stands between the read and the block.
         * If the same addresses answer here and read zero in the kernel, the difference is the
         * translation the kernel put in front of them; if they read zero here too, it is the part.
         * The answers are written into this page, which the loader can read again afterwards.
         */
        /*
         * The report goes into this program's own memory, by physical address, and not into the page
         * the code was copied to. That page sits at the first 64 KB boundary after the kernel image,
         * which is the first memory a running kernel gives away and zeroes -- a report left there is
         * read back as a row of zeros that looks exactly like a part that answers nothing.
         */
        "  ldr  x20, [x12, #192]\n"         /* where the report goes, as a physical address */
        "  mov  w23, #0xa5a5\n"
        "  movk w23, #0x5a5a, lsl #16\n"
        "  str  w23, [x20]\n"               /* the magic: a report that never landed is not a row of zeros */
        "  ldr  x21, [x12, #64]\n"          /* pin 32: the touch controller's reset line */
        "  ldr  w22, [x21]\n"
        "  str  w22, [x20, #4]\n"           /* what it holds before anything is written */
        "  mov  w23, #0x3c3\n"
        "  str  w23, [x21]\n"               /* function 0, pull-up, 16 mA, output */
        "  ldr  w23, [x21]\n"
        "  str  w23, [x20, #8]\n"           /* what a read says just after the write */
        "  str  w22, [x21]\n"               /* put back exactly what was there */
        "  ldr  w23, [x21]\n"
        "  str  w23, [x20, #12]\n"          /* and what a read says after that */
        /*
         * The same blocks the entry stub asks, in the same order: the three that answered the
         * kernel first (so a zero among them says the question never reached the bus), then the
         * pin controller one word per pin. Nothing here has not answered before.
         */
        "  add  x21, x12, #64\n"            /* the table: literal 8 onwards */
        "  add  x22, x20, #16\n"            /* the report, after the magic and the three pin-32 words */
        "  mov  w23, #" PROBE_STR(PIN_PROBE_COUNT) "\n"
        "4:\n"
        "  ldr  x24, [x21], #8\n"
        "  ldr  w25, [x24]\n"
        "  str  w25, [x22], #4\n"
        "  subs w23, w23, #1\n"
        "  b.ne 4b\n"
        "  cbz  x18, 3f\n"                  /* the second band: fetched after the switch, so it also */
        "2:\n"                              /* says instructions still come from where they should */
        "  str  w17, [x16], #4\n"
        "  subs x18, x18, #1\n"
        "  b.ne 2b\n"
        "3:\n"
        "  ic   iallu\n"
        "  dsb  sy\n"
        "  isb\n"
        "  mov  x0, x10\n"
        "  br   x9\n"
        "9:\n"
        "  .quad 0, 0, 0, 0, 0, 0, 0, 0\n"   /* 0..7: entry, args, the two bands */
        "  .quad 0, 0, 0, 0, 0, 0, 0, 0\n"   /* 8..15: the first eight addresses */
        "  .quad 0, 0, 0, 0, 0, 0, 0, 0\n"   /* 16..23: the other eight */
        "  .quad 0, 0, 0, 0, 0, 0, 0, 0\n"   /* 24..31: what the probe found */
        "  .quad 0, 0, 0, 0, 0, 0, 0, 0\n"   /* 32..39 */
        "  .quad 0, 0, 0, 0\n"               /* 40..43 */
        ".globl handoff_trampoline_end\n"
        "handoff_trampoline_end:\n"
);

static uint64_t handoff_band_row1, handoff_band_row2;
static uint32_t handoff_band_colour1, handoff_band_colour2;   /* 0: no band (the ordinary boot) */

/*
 * What the hand-off found, in this program's own memory and not in the page it was copied to: that
 * page is the first free 64 KB after the kernel image, and a kernel that runs for even a moment has
 * given it away and zeroed it. Twenty words, one cache line each way.
 */
static volatile uint32_t pin_report[24] __attribute__((aligned(128)));

/*
 * Where the hand-off's answers go, and how they get out.
 *
 * The hand-off stores by physical address with the caches off, so the place has to be one this
 * program can name twice: as a physical address for the stores, and as its own address for the
 * read. The last row of the glass is the only place nothing else writes in between -- the text
 * console stops well above it and the kernel has no display driver -- but a console that scrolled
 * this far would paint over it, so the answer is copied out the instant the kernel is back, before
 * a single line is printed. This program's own memory is the fallback, for a firmware that will
 * not translate the glass.
 */
static uint32_t handoff_report[20];
static int handoff_report_captured;
static int handoff_report_words;        /* how many words behind the magic had arrived last time */
static uint64_t handoff_report_seen_at; /* when that number last changed */
static int handoff_report_have;         /* a snapshot has been taken */

/*
 * Take the answers out of the glass.
 *
 * The stores were made with the caches off, so whatever this program holds for that line is older
 * than the answer: dropping it first is the difference between a report of live numbers and a row
 * of the 0xffffffff that was written there as filler.
 */
static void
take_handoff_report(void)
{
	const volatile uint32_t *r;

	if (handoff_report_va == 0) {
		return;
	}
	invalidate_dcache(handoff_report_va, handoff_report_va + 96);
	r = (const volatile uint32_t *)(uintptr_t)handoff_report_va;
	for (int i = 0; i < 20; i++) {
		handoff_report[i] = r[i];
	}
	__asm__ volatile ("dsb sy" ::: "memory");
	handoff_report_have = 1;
}

static void
capture_handoff_report(void)
{
	if (handoff_report_va == 0) {
		return;
	}
	take_handoff_report();
	handoff_report_captured = 1;
}

/*
 * Look at the glass while the core that asks the pins is still running.
 *
 * The answer is worth having even when the question goes on to hang: the magic is written before
 * the first read, so "a5a55a5a and everything behind it still ffffffff" says the very first read
 * of the pin controller is where the core stopped -- and a number there says the opposite.
 *
 * Nothing is printed the moment the magic appears, and that is deliberate: this console writes
 * into the same glass, and a line printed while the row still holds the answers scrolls the row
 * away before the rest of the table has been read out of it. So the words are watched until they
 * stop changing -- a running probe writes all of them in microseconds, a stopped one writes no
 * more -- and only then is the report printed, once.
 */
static void
watch_handoff_report(void)
{
	unsigned words = 0;
	uint64_t now;
	int quiet;

	if (handoff_report_va == 0 || handoff_report_captured) {
		return;
	}
	invalidate_dcache(handoff_report_va, handoff_report_va + 96);
	if (*(const volatile uint32_t *)(uintptr_t)handoff_report_va != 0x5A5AA5A5u) {
		return;
	}
	for (unsigned i = 1; i < 12; i++) {
		if (*(const volatile uint32_t *)(uintptr_t)(handoff_report_va + i * 4) != 0xFFFFFFFFu) {
			words = i;
		}
	}
	now = READ_SYSREG(CNTVCT_EL0);
	if (words != (unsigned)handoff_report_words) {
		handoff_report_words = (int)words;
		handoff_report_seen_at = now;
	}
	/* still arriving: the next word is microseconds away, the whole table a few hundred */
	if (words < 11 && handoff_report_seen_at != 0 && seconds_since(handoff_report_seen_at) < 1) {
		return;
	}
	take_handoff_report();
	quiet = screen_quiet;
	screen_quiet = 0;
	print_handoff_pin_probe();
	screen_quiet = quiet;
	flush_log();
	handoff_report_captured = 1;
}

/*
 * The addresses both probes ask, in this order: the two blocks that answer without question (the
 * interrupt distributor the kernel already wrote to, the memory it already read), then one word
 * from every block the touch driver would need -- the pin controller at two pins and their level
 * words, the clock controller, the flash controller, the serial engine the touch controller sits
 * on, the power manager's bus, the USB core, the always-on controller.
 */
static const uint64_t pin_probe_addresses[PIN_PROBE_COUNT] = {
	0x17a00fe8UL,			/* the interrupt distributor's identification register: the kernel's control */
	0x00100000UL,			/* the clock controller: read back non-zero in the kernel */
	0x000a98068UL,			/* the serial engine qup14 sits in: likewise */
	TLMM_PHYS + 0x1000 * 32,	/* pin 32: the touch controller's reset line */
	TLMM_PHYS + 0x1000 * 32 + 4,	/* its level word */
	TLMM_PHYS + 0x1000 * 33,	/* pin 33: SDA */
	TLMM_PHYS,			/* pin 0 */
	TLMM_PHYS + 0x1000 * 23,	/* pin 23: the panel's I/O supply, high since boot */
};

/*
 * Choose where the hand-off's answers go, and say so on the screen.
 *
 * Two things have to be true of that place: the core that asks the pins must be able to name it as
 * a physical address (it runs with the MMU off), and nothing may write over it before the answers
 * are copied out. The last row of the glass is the only place that is true of both -- this
 * program's text stops well above it, the kernel has no display driver, and the copy is taken
 * before a single character is printed. This program's own page is the fallback for a firmware
 * that will not translate the glass; it survives the run, since the kernel comes back into it, but
 * only if the firmware can name its physical address at all.
 *
 * Called once, before the kernel is entered, by whichever route is taken.
 */
static void
handoff_report_prepare(void)
{
	if (handoff_report_pa != 0) {
		return;                                 /* already chosen; nothing here may choose twice */
	}
	if (SCREEN.base != 0 && SCREEN.height > 1 && SCREEN.width >= 32) {
		uint64_t row_va = SCREEN.base + (uint64_t)(SCREEN.height - 1) * SCREEN.stride;
		uint64_t rpar = translate_va(row_va);
		/* Not mapped: this firmware's usual answer is that an address means itself. */
		uint64_t row_pa = (rpar & 1) ? row_va : ((rpar & 0x0000fffffffff000ULL) | (row_va & 0xfff));

		for (int i = 0; i < 20; i++) {
			((volatile uint32_t *)(uintptr_t)row_va)[i] = 0xFFFFFFFF;
		}
		__asm__ volatile ("dsb sy" ::: "memory");
		/* Cleaned, not left dirty: a line still waiting to be written back would be written back
		 * over the answers while the kernel runs. */
		clean_dcache(row_va, row_va + 80);
		if (((volatile uint32_t *)(uintptr_t)row_va)[0] == 0xFFFFFFFF) {
			handoff_report_pa = row_pa;
			handoff_report_va = row_va;
			print("report: the glass's last row, va %x pa %x (par %x)\n", row_va, row_pa, rpar);
			return;
		}
		print("report: the glass's last row does not take a write (par %x)\n", rpar);
	}
	{
		uint64_t par2 = translate_va((uint64_t)(uintptr_t)pin_report);

		if ((par2 & 1) == 0) {
			handoff_report_pa = (par2 & 0x0000fffffffff000ULL) | ((uint64_t)(uintptr_t)pin_report & 0xfff);
			handoff_report_va = (uint64_t)(uintptr_t)pin_report;
			for (int i = 0; i < 20; i++) {
				pin_report[i] = 0xFFFFFFFF;
			}
			__asm__ volatile ("dsb sy" ::: "memory");
			clean_dcache((uint64_t)(uintptr_t)pin_report, (uint64_t)(uintptr_t)pin_report + 80);
			print("report: this program's page, va %x pa %x\n",
			    (uint64_t)(uintptr_t)pin_report, handoff_report_pa);
			return;
		}
		print("report: neither the glass nor this page is translated (par %x)\n", par2);
	}
}

static int
handoff_trampoline_place(uint64_t at, uint64_t entry, uint64_t arg)
{
	size_t n = (size_t)(handoff_trampoline_end - handoff_trampoline);
	uint8_t buf[1024] __attribute__((aligned(64)));
	uint64_t *lit;

	if (n > sizeof(buf) || at == 0) {
		print("trampoline: %d bytes do not fit the %d prepared, at %x\n", (uint64_t)n, (uint64_t)sizeof(buf), at);
		return 0;
	}
	memcpy(buf, handoff_trampoline, n);
	lit = (uint64_t *)(void *)(buf + n - TRAMP_LITERALS * sizeof(uint64_t));
	lit[0] = entry;
	lit[1] = arg;
	/* The two bands are the only evidence that survives a hang: the first says the trampoline was
	 * reached at all, the second that the instruction after 'msr sctlr_el1' was fetched from the
	 * address it was copied to. */
	lit[2] = SCREEN.base + handoff_band_row1 * SCREEN.stride;
	lit[3] = handoff_band_colour1;
	lit[4] = (SCREEN.base != 0 && SCREEN.width != 0 && handoff_band_colour1 != 0) ? (uint64_t)SCREEN.width * 40 : 0;
	lit[5] = SCREEN.base + handoff_band_row2 * SCREEN.stride;
	lit[6] = handoff_band_colour2;
	lit[7] = (SCREEN.base != 0 && SCREEN.width != 0 && handoff_band_colour2 != 0) ? (uint64_t)SCREEN.width * 40 : 0;
	/*
	 * The sixteen addresses, by physical address: the same table the standalone probe uses.
	 */
	for (int i = 0; i < PIN_PROBE_COUNT; i++) {
		lit[8 + i] = pin_probe_addresses[i];
	}
	for (int i = 24; i < TRAMP_LITERALS; i++) {
		lit[i] = 0;
	}
	/*
	 * Where the answers go. Prepared once, before the hand-off, so that whichever route the
	 * kernel is entered by -- the trampoline on this core, or the entry stub on another one --
	 * writes to the same place. With nowhere nameable, the trampoline's own page still says
	 * whether the probe ran, though the kernel may write over it.
	 */
	handoff_report_prepare();
	if (handoff_report_pa == 0) {
		handoff_report_pa = at + n - TRAMP_LITERALS * sizeof(uint64_t) + 0xc0;
		handoff_report_va = handoff_report_pa;
	}
	lit[24] = handoff_report_pa;
	memcpy((void *)(uintptr_t)at, buf, n);
	clean_dcache(at, at + n);
	__asm__ volatile ("dsb sy\n ic iallu\n dsb sy\n isb" ::: "memory");
	return 1;
}

/*
 * What the trampoline found, read back from the page it ran in. Its reads were made with the caches
 * off, so this page's cache has to be told to forget what it holds before it is read here: otherwise
 * the answer would be the zeros the page was copied in with.
 */
static void
print_handoff_pin_probe(void)
{
	const uint32_t *r;

	if (handoff_report_have == 0) {
		return;
	}
	r = handoff_report;
	print("\n== THE PIN CONTROLLER, ASKED WITH THE MMU OFF ==\n");
	print("report %x (a5a55a5a: it landed); pin32 was %x, 3c3 read %x, back %x\n",
	    (uint64_t)r[0], (uint64_t)r[1], (uint64_t)r[2], (uint64_t)r[3]);
	print("controls: gic %x  gcc %x  qup %x\n", (uint64_t)r[4], (uint64_t)r[5], (uint64_t)r[6]);
	print("tlmm: pin32 %x level %x;  pin33 %x;  pin0 %x;  pin23 %x\n",
	    (uint64_t)r[7], (uint64_t)r[8], (uint64_t)r[9], (uint64_t)r[10], (uint64_t)r[11]);
}

/*
 * A probe for the hand-off itself: instead of the kernel, the loader copies this stub to a physical
 * address and enters it the way the trampoline enters the kernel (MMU and caches off). The stub writes
 * a word to memory and paints a band of the panel; then it puts SCTLR_EL1 back the way the firmware had
 * it -- the MMU and the caches on, and nothing else touched -- and branches back into the loader at a
 * virtual address, which is valid again.
 *
 * It answers two questions at once: is code at that physical address executed at all (the band), and
 * does control come back to this program afterwards (the line the loader prints).
 */
extern const uint8_t probe_stub[], probe_stub_end[];

__asm__ (
        ".text\n"
        ".balign 64\n"
        ".globl probe_stub\n"
        "probe_stub:\n"
        "  adr  x12, 9f\n"
        "  ldp  x9, x10, [x12, #16]\n"      /* frame buffer, and the colour: painted first, so the */
        "  ldr  x11, [x12, #32]\n"          /* band is there even if the way back is not */
        "  cbz  x11, 1f\n"
        "0:\n"
        "  str  w10, [x9], #4\n"
        "  subs x11, x11, #1\n"
        "  b.ne 0b\n"
        "1:\n"
        /*
         * The pins, asked here: the MMU is off, so these are physical addresses and nothing stands
         * between the read and the block. The answers go into this program's own memory, at the
         * physical address in literal 8 -- and then control comes back to the loader, which prints
         * them in the same second. No kernel runs in between, so nothing can recycle the page.
         */
        "  ldr  x20, [x12, #64]\n"          /* where the report goes, as a physical address */
        "  mov  w23, #0xa5a5\n"
        "  movk w23, #0x5a5a, lsl #16\n"
        "  str  w23, [x20]\n"               /* the magic: a report that never landed is not zeros */
        "  ldr  x21, [x12, #72]\n"          /* pin 32: the touch controller's reset line */
        "  ldr  w22, [x21]\n"
        "  str  w22, [x20, #4]\n"           /* what it holds before anything is written */
        "  mov  w23, #0x3c3\n"
        "  str  w23, [x21]\n"               /* function 0, pull-up, 16 mA, output */
        "  ldr  w23, [x21]\n"
        "  str  w23, [x20, #8]\n"           /* what a read says just after the write */
        "  str  w22, [x21]\n"               /* put back exactly what was there */
        "  ldr  w23, [x21]\n"
        "  str  w23, [x20, #12]\n"          /* and what a read says after that */
        "  add  x21, x12, #72\n"            /* literals 9..24: the sixteen addresses */
        "  add  x22, x20, #16\n"
        "  mov  w23, #16\n"
        "2:\n"
        "  ldr  x24, [x21], #8\n"
        "  ldr  w25, [x24]\n"
        "  str  w25, [x22], #4\n"
        "  subs w23, w23, #1\n"
        "  b.ne 2b\n"
        "  ldr  x13, [x12, #40]\n"          /* SCTLR_EL1 as the firmware had it: MMU and caches on */
        "  ldr  x14, [x12, #48]\n"          /* where to go in the loader: a virtual address again */
        "  msr  sctlr_el1, x13\n"
        "  isb\n"
        "  br   x14\n"
        "9:\n"
        "  .quad 0, 0, 0, 0, 0, 0, 0, 0\n"   /* 0..7: the answer, the band, SCTLR, the way back */
        "  .quad 0, 0, 0, 0, 0, 0, 0, 0\n"   /* 8..15: the report's address, then addresses */
        "  .quad 0, 0, 0, 0, 0, 0, 0, 0\n"   /* 16..23 */
        "  .quad 0\n"                        /* 24 */
        ".globl probe_stub_end\n"
        "probe_stub_end:\n"
);

#define PROBE_STUB_LITERALS  25         /* quads after the code */
static int probe_stub_at;               /* 0: none, 1: the kernel's entry, 2: the window's start */
static uint64_t probe_row = 40, probe_colour = 0x0000C000;

static void handoff_probe_back(void) __attribute__((noreturn));

static int
probe_stub_place(uint64_t at, uint64_t row0, uint64_t colour)
{
	size_t n = (size_t)(probe_stub_end - probe_stub);
	uint8_t buf[512] __attribute__((aligned(64)));
	uint64_t *lit;
	uint64_t par, report_pa;

	if (n > sizeof(buf) || at == 0) {
		return 0;
	}
	memcpy(buf, probe_stub, n);
	lit = (uint64_t *)(void *)(buf + n - PROBE_STUB_LITERALS * sizeof(uint64_t));
	lit[0] = 0;
	lit[1] = 0;
	lit[2] = SCREEN.base + row0 * SCREEN.stride;
	lit[3] = colour;                        /* in the XRGB8888 the panel takes */
	lit[4] = (SCREEN.base != 0 && SCREEN.width != 0) ? (uint64_t)SCREEN.width * 40 : 0;
	lit[5] = READ_SYSREG(SCTLR_EL1);
	lit[6] = (uint64_t)(uintptr_t)&handoff_probe_back;
	lit[7] = 0;
	/* The report's address as the stub must see it: the stores are made with the MMU off, so it has
	 * to be a physical address. Without one there is no probe worth running. */
	par = translate_va((uint64_t)(uintptr_t)pin_report);
	report_pa = (par & 1) ? 0 : (par & 0x0000fffffffff000ULL);
	if (report_pa == 0) {
		print("probe: this program's report page is not translated (par %x)\n", par);
		return 0;
	}
	lit[8] = report_pa;
	for (int i = 0; i < 16; i++) {
		lit[9 + i] = pin_probe_addresses[i];
	}
	for (int i = 0; i < 24; i++) {
		pin_report[i] = 0xFFFFFFFF;         /* nothing has written here yet */
	}
	clean_dcache((uint64_t)(uintptr_t)pin_report, (uint64_t)(uintptr_t)pin_report + 128);
	memcpy((void *)(uintptr_t)at, buf, n);
	clean_dcache(at, at + n);
	__asm__ volatile ("dsb sy\n ic iallu\n dsb sy\n isb" ::: "memory");
	/* Read it back the way the hand-off will: with the caches off, from the address it was written to.
	 * A stub that is not all there would look exactly like a CPU that will not run it. */
	invalidate_dcache(at, at + n);
	if (memcmp((const void *)(uintptr_t)at, buf, n) != 0) {
		print("probe: wrote %d bytes to %x, read back something else\n", (uint64_t)n, at);
		return 0;
	}
	return 1;
}

/*
 * Load and run the kernel from the payload. Returns when the kernel comes
 * back (panic, checkpoint, early exception); the combined log is staged and
 * written to the log partition. Returns 0 if the kernel could not be started.
 */
static int starts_with(const char *s, const char *prefix);

static int
run_kernel(int have_checkpoint, uint64_t checkpoint)
{
	static uint8_t map_buf[65536];
	uint64_t map_size, map_key, desc_size;
	uint32_t desc_ver;
	struct payload_info pi;

	if (!parse_payload(&pi, 1) || pi.kernel == NULL) {
		print("no kernel in payload\n");
		return 0;
	}
	if (!have_checkpoint) {
		checkpoint = pi.checkpoint;
	}
	const uint8_t *kernel = pi.kernel;
	const struct mach_header_64 *mh = (const struct mach_header_64 *)kernel;
	/* DIAG (remove before shipping): what the payload region really holds on this phone. A payload that was read
	 * into an address the firmware does not map (or maps as device memory) shows up here as zeros or as garbage
	 * instead of 0xfeedfacf -- and if the address cannot be read at all, this line is the last thing printed. */
	print("diag: payload %x kernel %x size %x words %x %x %x %x\n", payload_base,
	    (uint64_t)(uintptr_t)pi.kernel, pi.kernel_size,
	    (uint64_t)((const uint32_t *)(const void *)pi.kernel)[0], (uint64_t)((const uint32_t *)(const void *)pi.kernel)[1],
	    (uint64_t)((const uint32_t *)(const void *)pi.kernel)[2], (uint64_t)((const uint32_t *)(const void *)pi.kernel)[3]);
	if (pi.kernel_size < sizeof(*mh) || mh->magic != MH_MAGIC_64) {
		print("kernel is not a 64-bit Mach-O\n");
		return 0;
	}
	/* the load commands must lie inside the kernel entry, or the walk below reads whatever follows it */
	if (mh->sizeofcmds > pi.kernel_size - sizeof(*mh)) {
		print("kernel: the load commands are longer than the kernel\n");
		return 0;
	}

	/* --- kernel extent -------------------------------------------------- */
	uint64_t vm_lo = ~0ULL, vm_hi = 0, entry_va = 0;
	const struct load_command *lc = (const struct load_command *)(mh + 1);
	for (uint32_t i = 0; i < mh->ncmds; i++, lc = (const void *)((const uint8_t *)lc + lc->cmdsize)) {
		/*
		 * Every command must fit in the commands the header counts, and be at least its own header long: a
		 * cmdsize of 0 would keep the walk on one command for up to 2^32 rounds, a huge one would leave the kernel.
		 */
		uint64_t at = (uint64_t)((const uint8_t *)lc - (const uint8_t *)(mh + 1));

		if (at > mh->sizeofcmds || sizeof(*lc) > mh->sizeofcmds - at || lc->cmdsize < sizeof(*lc) ||
		    lc->cmdsize > mh->sizeofcmds - at) {
			print("kernel: load command %d does not fit in the load commands\n", (uint64_t)i);
			return 0;
		}
		if (lc->cmd == LC_SEGMENT_64) {
			const struct segment_command_64 *sg = (const void *)lc;
			if (lc->cmdsize < sizeof(*sg)) {
				print("kernel: segment command %d is too short\n", (uint64_t)i);
				return 0;
			}
			if (sg->vmsize == 0) {
				continue;
			}
			/*
			 * What is loaded must be inside the kernel (file) and inside its own extent: a vmaddr + vmsize that
			 * wraps, a filesize above vmsize, or a file range past the entry would write over, or read from, memory
			 * that is not the kernel's.
			 */
			if (sg->vmaddr + sg->vmsize < sg->vmaddr || sg->filesize > sg->vmsize || sg->fileoff > pi.kernel_size ||
			    sg->filesize > pi.kernel_size - sg->fileoff) {
				print("kernel: segment %d is outside the kernel or wraps\n", (uint64_t)i);
				return 0;
			}
			if (sg->vmaddr < vm_lo) {
				vm_lo = sg->vmaddr;
			}
			if (sg->vmaddr + sg->vmsize > vm_hi) {
				vm_hi = sg->vmaddr + sg->vmsize;
			}
		} else if (lc->cmd == LC_UNIXTHREAD && lc->cmdsize >= 16 + 33 * 8) {
			/* cmd, cmdsize, flavor, count, x0..x28, fp, lr, sp, pc (a command too short to hold pc gives no entry) */
			entry_va = ((const uint64_t *)((const uint8_t *)lc + 16))[32];
		}
	}
	print("kernel va %x..%x entry %x\n", vm_lo, vm_hi, entry_va);
	/* (a kernel that reaches more than the largest window past the virtual base is no kernel of this loader's) */
	if (vm_lo < KERNEL_VIRT_BASE + KERNEL_LINK_OFFSET || entry_va == 0 || vm_hi < vm_lo ||
	    vm_hi - KERNEL_VIRT_BASE > MAX_MEM_SIZE) {
		print("unexpected kernel layout\n");
		return 0;
	}
	if (!choose_window(&pi)) {
		return 0;
	}

	uint64_t phys_base = win_base;
	uint64_t slide = phys_base - KERNEL_VIRT_BASE; /* pa = va + slide */
	uint64_t kern_lo = vm_lo + slide, kern_hi = (vm_hi + slide + PAGE_SIZE_MAX - 1) & ~(PAGE_SIZE_MAX - 1);
	/* The ramdisk must sit inside the kernel's static mapping, i.e. below topOfKernelData. */
	uint64_t rd_pa = kern_hi;
	uint64_t rd_size = (pi.ramdisk_size + PAGE_SIZE_MAX - 1) & ~(PAGE_SIZE_MAX - 1);
	int rd_resident = 0;
	/* A resident image next to a payload ramdisk: two disks (which is which is decided where the device tree is written). */
	uint64_t rd1_pa = 0, rd1_size = 0;

	if (pi.resident_rd != 0) {
		/*
		 * The size is the payload's word: one that does not even fit above the resident address would wrap
		 * the page rounding or the device tree address below, and the room check after them would pass.
		 * (Whatever fits is still held to the room check as before.)
		 */
		if (win_size <= RESIDENT_RD_OFFSET || pi.resident_rd > win_size - RESIDENT_RD_OFFSET) {
			print("rdres %x does not fit in the memory window\n", pi.resident_rd);
			return 0;
		}
		resident_rd_size = pi.resident_rd;
	}
	/*
	 * The payload's own resident image (a boot from the phone's boot partition, where no host sends one): put where
	 * "oem ramdisk" puts it, once per run, and taken as if it had been sent.
	 */
	if (pi.resident != NULL) {
		if (win_size <= RESIDENT_RD_OFFSET + RESIDENT_RD_RESERVE ||
		    pi.resident_size > win_size - RESIDENT_RD_OFFSET - RESIDENT_RD_RESERVE) {
			print("resident %x does not fit in the memory window\n", (uint64_t)pi.resident_size);
			return 0;
		}
		memcpy((void *)(phys_base + RESIDENT_RD_OFFSET), pi.resident, pi.resident_size);
		resident_rd_size = pi.resident_size;
		print("resident image from the payload: %x bytes\n", (uint64_t)pi.resident_size);
	}
	/*
	 * resident_ufs=<hex bytes>: the big system image read from the darwin partition (no host, no payload
	 * resident entry). Only when nothing else put a resident image there.
	 */
	if (resident_rd_size == 0) {
		for (const char *c = pi.cmdline; *c; c++) {
			if (starts_with(c, "resident_ufs=") && (c == pi.cmdline || c[-1] == ' ')) {
				uint64_t bytes = parse_number(c + 13, 16);

				if (bytes != 0 && resident_from_darwin(bytes)) {
					resident_rd_size = bytes;
				}
				break;
			}
		}
	}
	if (resident_rd_size != 0) {
		uint64_t res_pa = phys_base + RESIDENT_RD_OFFSET;
		uint64_t res_size = (resident_rd_size + PAGE_SIZE_MAX - 1) & ~(PAGE_SIZE_MAX - 1);

		if (kern_hi + rd_size > res_pa) {
			print("kernel and ramdisk overlap the resident image\n");
			return 0;
		}
		if (rd_size == 0) {
			rd_pa = res_pa;
			rd_size = res_size;
			rd_resident = 1;
		} else {
			rd1_pa = res_pa;
			rd1_size = res_size;
		}
	}
	/* everything up to topOfKernelData is the kernel's static region: it must cover both images */
	uint64_t dt_pa = rd1_size != 0 ? rd1_pa + rd1_size : rd_pa + rd_size;
	uint64_t dt_max = 0x10000;
	uint64_t ba_pa = dt_pa + dt_max;
	uint64_t top = ba_pa + PAGE_SIZE_MAX;

	/* the trampoline's page: the first free one after everything this loader wrote (see handoff_hole) */
	handoff_hole = (top + 0xFFFF) & ~(uint64_t)0xFFFF;

	if (win_size < top - phys_base + 0x4000000ULL) {
		print("not enough contiguous RAM\n");
		return 0;
	}

	/* --- load segments -------------------------------------------------- */
	lc = (const struct load_command *)(mh + 1);
	for (uint32_t i = 0; i < mh->ncmds; i++, lc = (const void *)((const uint8_t *)lc + lc->cmdsize)) {
		const struct segment_command_64 *sg = (const void *)lc;
		if (lc->cmd != LC_SEGMENT_64 || sg->vmsize == 0) {
			continue;
		}
		memset((void *)(sg->vmaddr + slide), 0, sg->vmsize);
		memcpy((void *)(sg->vmaddr + slide), kernel + sg->fileoff, sg->filesize);
	}
	print("kernel loaded at pa %x..%x\n", kern_lo, kern_hi);
	if (rd_resident) {
		print("resident ramdisk at pa %x size %x\n", rd_pa, rd_size);
	} else if (rd_size != 0) {
		memset((void *)rd_pa, 0, rd_size);
		memcpy((void *)rd_pa, pi.ramdisk, pi.ramdisk_size);
		print("ramdisk at pa %x size %x\n", rd_pa, rd_size);
	}
	if (rd1_size != 0) {
		print("resident image at pa %x size %x: it is the root (md0), the payload ramdisk is md1\n", rd1_pa, rd1_size);
	}

	/* "bootcpu=N" among the kernel's arguments: run it on core N (see run_on_other_cpu) */
	uint64_t this_mpidr = READ_SYSREG(MPIDR_EL1) & 0xFFFFFF, kernel_mpidr = this_mpidr;
	/* "cpus=N" or "cpumask=M" there too: the kernel may have more cores than the one it starts on */
	int more_cores = 0, battery_requested = 0, ufs_requested = 0;
	/* "torch=N" (not 0) there too: the phone's flashlight is the kernel's (drivers/camera/hakios.torch.c) */
	int torch_requested = 0;
	/* "cam=5" there too: the phone's wide camera is Darwin's (drivers/camera/hakios.camera.c) */
	int camera_requested = 0;
	/* (the loader stays for run after run: what the last run's arguments said must not hold for this one) */
	gamut_p3 = 0;
	/* a run that does not ask for writes does not get them, whatever an earlier run of this
	 * loader asked for (the loader stays resident across runs) */
	block_write_requested = 0;
	block_write_part = -1;
	/*
	 * the same for the other storage requests (they are only ever OR-ed in below): without this a run
	 * that did not ask for ufs=2 is still offered a stale page and given its ufs_shared_pa
	 */
	hc_requested = 0;
	block_probe_requested = 0;
	block_enabled = 0;
	for (const char *c = pi.cmdline; *c; c++) {
		if (starts_with(c, "bootcpu=") && (c == pi.cmdline || c[-1] == ' ') && c[8] >= '0' && c[8] <= '7') {
			kernel_mpidr = (uint64_t)(c[8] - '0') << PLAT->core_shift;
		}
		more_cores |= (starts_with(c, "cpus=") || starts_with(c, "cpumask=")) && (c == pi.cmdline || c[-1] == ' ');
		battery_requested |= starts_with(c, "battery=1") && (c == pi.cmdline || c[-1] == ' ') &&
		    (c[9] == 0 || c[9] == ' ');
		torch_requested |= starts_with(c, "torch=") && (c == pi.cmdline || c[-1] == ' ') && c[6] >= '1' && c[6] <= '9';
		camera_requested |= starts_with(c, "cam=5") && (c == pi.cmdline || c[-1] == ' ') && (c[5] == 0 || c[5] == ' ');
		gamut_p3 |= starts_with(c, "gamut=p3") && (c == pi.cmdline || c[-1] == ' ');
		short_report |= starts_with(c, "hk_short=1") && (c == pi.cmdline || c[-1] == ' ');
		if (starts_with(c, "ufs=") && (c == pi.cmdline || c[-1] == ' ') && c[4] >= '1' && c[4] <= '4' &&
		    (c[5] == 0 || c[5] == ' ')) {
			ufs_requested = c[4] - '0';
		}
		block_probe_requested |= starts_with(c, "ufs_probe=1") && (c == pi.cmdline || c[-1] == ' ');
		block_write_requested |= starts_with(c, "ufs_write=1") && (c == pi.cmdline || c[-1] == ' ') &&
		    (c[11] == 0 || c[11] == ' ');
		hc_requested |= starts_with(c, "ufs_native=") && (c == pi.cmdline || c[-1] == ' ') && c[11] >= '1' &&
		    c[11] <= '9';
	}
	if (battery_requested) {
		charger_start();
	}
	if (ufs_requested >= 2) {
		hc_init();              /* (ufs_native=: UEFI's transfer list kept, before anything reads) */
	}
	if (ufs_requested >= 1) {
		ufs_survey(ufs_requested == 3 ? 1 : (ufs_requested == 4 ? 2 : 0));
	}
	if (ufs_requested >= 3) {
		print("\n== UFS SURVEY DONE: frozen for inspection ==\n");
		print("the kernel was NOT started; hold POWER to reboot\n");
		for (;;) {
		}
	}
	if (ufs_requested >= 2) {
		block_start();
	}
	if (checkpoint == CHECKPOINT_SELFTEST) {
		kernel_mpidr = this_mpidr;
	}

	/* where the kernel will show its signs of life, and how long it has said it will run */
	const struct kernel_live *kernel_live = NULL;
	uint64_t kernel_budget = 0;
	for (uint64_t *q = (uint64_t *)kern_lo; q < (uint64_t *)kern_hi; q++) {
		if (*q == KERNEL_LIVE_MAGIC) {
			kernel_live = (const struct kernel_live *)q;
			break;
		}
	}
	for (const char *c = pi.cmdline; *c; c++) {
		if (starts_with(c, "loader_return_after=")) {
			for (c += 20; *c >= '0' && *c <= '9'; c++) {
				kernel_budget = kernel_budget * 10 + (uint64_t)(*c - '0');
			}
			break;
		}
	}

	/* Give the kernel the address of our return stub and the checkpoint to stop at. */
	for (uint64_t *q = (uint64_t *)kern_lo; q < (uint64_t *)kern_hi; q++) {
		if (*q == 0x545352444C554E58ULL /* "XNULDRST" */) {
			q[1] = kernel_mpidr != this_mpidr ? (uint64_t)(uintptr_t)&other_cpu_return_stub :
			    (uint64_t)(uintptr_t)&loader_return_stub;
			q[2] = checkpoint;
			q[3] = slide;
			print("return slot patched at %x, checkpoint %d\n", (uint64_t)(uintptr_t)q, checkpoint);
			break;
		}
	}

	/* --- boot_args ------------------------------------------------------ */
	struct boot_args *ba = (struct boot_args *)ba_pa;
	memset(ba, 0, sizeof(*ba));
	ba->revision = 2;
	ba->version = 2;
	ba->virtBase = KERNEL_VIRT_BASE;
	ba->physBase = phys_base;
	ba->memSize = win_size;
	ba->memSizeActual = win_size;
	ba->topOfKernelData = top;
	/* any display the firmware has set up: the phone's panel, or QEMU's ramfb */
	if (SCREEN.base != 0) {
		/*
		 * v_display is how iBoot says "graphics mode": the kernel then keeps
		 * its text off the screen. A verbose boot (-v) wants the text.
		 */
		int verbose = 0;
		int phys = 1;

		/*
		 * The kernel reads this field two ways, and says so in its own code (video_console.c:2837):
		 * 1, our address is physical
		 * "If VM is up, we are given a virtual address, unless b0 is set to indicate physical."
		 *
		 * We have always handed it a physical address with b0 clear, which asks the kernel to treat that
		 * number as a virtual address and write to it without mapping anything. Whether that lands on the
		 * panel depends on something we have never checked. With b0 set the kernel maps the page itself
		 * (ml_io_map_unmappable, write-combining) and hands the console a proper kernel address.
		 *
		 * fb_phys=0 in the payload's cmdline puts the old behaviour back without a rebuild.
		 */
		for (const char *c = pi.cmdline; *c; c++) {
			verbose |= starts_with(c, "-v") && (c[2] == ' ' || c[2] == 0) && (c == pi.cmdline || c[-1] == ' ');
			phys &= !(starts_with(c, "fb_phys=0") && (c == pi.cmdline || c[-1] == ' '));
		}
		ba->video.v_baseAddr = phys ? (SCREEN.base | 1u) : SCREEN.base;
		ba->video.v_display = verbose ? 0 : 1;
		ba->video.v_rowBytes = SCREEN.stride;
		ba->video.v_width = SCREEN.width;
		ba->video.v_height = SCREEN.height;
		ba->video.v_depth = 32;
	}
	/*
	 * No "-v" by default: on the phone the verbose console is a text
	 * framebuffer that scrolls 10 MB per line and slows boot to a crawl.
	 * The log comes back through the loader instead. Add -v via the
	 * payload's cmdline entry to watch the boot on screen.
	 */
	/*
	 * serial=3 sends the console to the UART. Where there is none it would
	 * only silence the screen; and a "serial=" in the payload's own
	 * arguments must win, which means ours must not come first.
	 */
	int own_serial = 0;
	for (const char *c = pi.cmdline; *c; c++) {
		own_serial |= starts_with(c, "serial=");
	}
	const char *base_cmdline = (PLAT->uart != 0 && !own_serial) ? "debug=0x8 serial=3 " : "debug=0x8 ";
	uint32_t n = 0;
	for (const char *c = base_cmdline; *c && n < BOOT_LINE_LENGTH - 1; c++) {
		ba->commandLine[n++] = *c;
	}
	/* one processor unless the payload asks for more (of two "cpus=" the kernel takes the first) */
	if (!more_cores) {
		for (const char *c = "cpus=1 "; *c && n < BOOT_LINE_LENGTH - 1; c++) {
			ba->commandLine[n++] = *c;
		}
	}
	/* the root is the first RAM disk unless the payload says otherwise */
	int own_root = 0;
	for (const char *c = pi.cmdline; *c; c++) {
		own_root |= starts_with(c, "rd=") && (c == pi.cmdline || c[-1] == ' ');
	}
	if (rd_size != 0 && !own_root) {
		for (const char *c = "rd=md0 "; *c && n < BOOT_LINE_LENGTH - 1; c++) {
			ba->commandLine[n++] = *c;
		}
	}
	if (wdt_armed) {
		for (const char *c = "hv_wdt_pet=1 "; *c && n < BOOT_LINE_LENGTH - 1; c++) {
			ba->commandLine[n++] = *c;
		}
	}
	if (block_enabled) {
		static const char prefix[] = "ufs_shared_pa=0x";
		static const char hex[] = "0123456789abcdef";
		uint64_t address = (uint64_t)(uintptr_t)&block_shared;

		for (const char *c = prefix; *c && n < BOOT_LINE_LENGTH - 1; c++) {
			ba->commandLine[n++] = *c;
		}
		for (int shift = 60; shift >= 0 && n < BOOT_LINE_LENGTH - 1; shift -= 4) {
			ba->commandLine[n++] = hex[(address >> shift) & 0xf];
		}
		if (n < BOOT_LINE_LENGTH - 1) ba->commandLine[n++] = ' ';
	}
	if (battery_requested) {
		static const char prefix[] = "battery_shared_pa=0x";
		static const char hex[] = "0123456789abcdef";
		uint64_t address = (uint64_t)(uintptr_t)&charger_shared;

		for (const char *c = prefix; *c && n < BOOT_LINE_LENGTH - 1; c++) {
			ba->commandLine[n++] = *c;
		}
		for (int shift = 60; shift >= 0 && n < BOOT_LINE_LENGTH - 1; shift -= 4) {
			ba->commandLine[n++] = hex[(address >> shift) & 0xf];
		}
		if (n < BOOT_LINE_LENGTH - 1) ba->commandLine[n++] = ' ';
	}
	/* the version of this kernel, for sysctl kern.hakios.version and the kernel's log (no spaces in it) */
	if (pi.kernel_version != NULL && pi.kernel_version[0] != 0) {
		static const char prefix[] = "hakios_kver=";
		uint32_t before = n, need = (uint32_t)(sizeof(prefix) - 1 + str_len(pi.kernel_version) + 1);

		if (n + need < BOOT_LINE_LENGTH - 1) {
			for (const char *c = prefix; *c; c++) {
				ba->commandLine[n++] = *c;
			}
			for (const char *c = pi.kernel_version; *c && *c != ' '; c++) {
				ba->commandLine[n++] = *c;
			}
			ba->commandLine[n++] = ' ';
		} else {
			print("WARNING: hakios_kver= does not fit in the kernel command line (%d of %d used)\n", (uint64_t)before,
			    (uint64_t)(BOOT_LINE_LENGTH - 1));
		}
	}
	/*
	 * The payload's own command line, last. The kernel's boot_args holds BOOT_LINE_LENGTH characters and the
	 * copy used to stop at the end without a word: a long line lost its tail (the last argument arrived
	 * shortened and the kernel took it as that). Now it is said, with how much was lost.
	 */
	const char *rest = pi.cmdline;
	for (; *rest && n < BOOT_LINE_LENGTH - 1; rest++) {
		ba->commandLine[n++] = *rest;
	}
	if (*rest != 0) {
		print("WARNING: the kernel command line is TRUNCATED: %d characters of the payload's cmdline did not fit in the "
		    "%d the kernel has; the last argument is cut\n", (uint64_t)str_len(rest), (uint64_t)(BOOT_LINE_LENGTH - 1));
	}
	print("cmdline: %d of %d characters\n", (uint64_t)n, (uint64_t)(BOOT_LINE_LENGTH - 1));

	/* --- device tree ---------------------------------------------------- */
	const struct platform *plat = PLAT;
	struct dt_writer w = { .base = (uint8_t *)dt_pa, .cur = (uint8_t *)dt_pa, .end = (uint8_t *)(dt_pa + dt_max), .depth = 0 };
	uint64_t cntfrq = READ_SYSREG(CNTFRQ_EL0);
	uint64_t ranges[3] = { 0, plat->io_base, plat->io_size };
	uint64_t reg2[2];
	uint8_t seed[64];

	for (unsigned i = 0; i < sizeof(seed); i++) {
		seed[i] = (uint8_t)(READ_SYSREG(CNTVCT_EL0) >> (i & 7)) ^ (uint8_t)(i * 37);
	}

	dt_begin(&w, "device-tree");
	/*
	 * The identity is the iPhone's (model, compatible, target-type ...): Darwin user space looks
	 * its device up by these, and its files -- the dyld shared cache to begin with -- are
	 * those of that phone. XNU itself does not care; the hardware is described further down.
	 */
	dt_identity(&w, identity_root, sizeof(identity_root) / sizeof(identity_root[0]), identity_root_data);
	dt_prop_str(&w, "platform-name", "t8015");
	/* what iBoot takes from the factory configuration of a real phone; fixed size fields */
	dt_prop_padded(&w, "serial-number", "RDW00POCOX5P", 32);
	dt_prop_padded(&w, "mlb-serial-number", "RDW00POCOX5PMLB00", 32);
	dt_prop_padded(&w, "model-number", "MQAC2", 32);
	dt_prop_padded(&w, "region-info", "LL/A", 32);
	dt_prop_padded(&w, "regulatory-model-number", "A1865", 32);
	dt_prop_u32(&w, "#address-cells", 2);
	dt_prop_u32(&w, "#size-cells", 2);

	dt_begin(&w, "chosen");
	dt_prop(&w, "random-seed", seed, sizeof(seed));
	dt_prop_u64(&w, "dram-base", phys_base);
	dt_prop_u64(&w, "dram-size", win_size);
	dt_prop_u32(&w, "debug-enabled", 1);
	/* what MobileGestalt answers "main screen scale" from: 3 device pixels per point */
	dt_prop_u32(&w, "display-scale", 3);
	dt_prop_u32(&w, "display-rotation", 0);
	/* how the kernel is to ask the firmware for more cores (PSCI) */
	dt_prop_str(&w, "psci-method", plat->psci_hvc ? "hvc" : "smc");
	/* the time now, by the firmware's clock (the kernel has no real-time clock driver) */
	uint64_t epoch = firmware_epoch();
	if (epoch != 0) {
		dt_prop_u64(&w, "boot-epoch", epoch);
	}
	/*
	 * More of what iBoot reports about the phone. MobileGestalt builds the device identifier
	 * (UDID) from the serial number, the chip ID and the two addresses; when one is missing it
	 * asks its helper for the factory data, is refused and waits forever (and lsd with it).
	 */
	static const uint8_t wifi_address[6] = { 0x02, 0x52, 0x44, 0x57, 0x00, 0x01 };
	static const uint8_t bluetooth_address[6] = { 0x02, 0x52, 0x44, 0x57, 0x00, 0x02 };
	static const uint8_t manifest_hash[48] = { 0x72, 0x65, 0x64, 0x77, 0x6f, 0x6f, 0x64 };
	static const uint8_t no_behavior[16];
	dt_prop_u64(&w, "unique-chip-id", 0x000052445730001ULL);
	dt_prop_u32(&w, "chip-id", 0x8015);
	dt_prop_u32(&w, "board-id", 0x06);
	dt_prop(&w, "mac-address-wifi0", wifi_address, sizeof(wifi_address));
	dt_prop(&w, "mac-address-bluetooth0", bluetooth_address, sizeof(bluetooth_address));
	dt_prop(&w, "boot-manifest-hash", manifest_hash, sizeof(manifest_hash));
	dt_prop(&w, "software-behavior", no_behavior, sizeof(no_behavior));
	dt_prop_str(&w, "firmware-version", "iBoot-8422.100.650");
	dt_prop_u32(&w, "certificate-production-status", 1);
	dt_prop_u32(&w, "certificate-security-mode", 1);
	dt_prop_u32(&w, "effective-production-status-ap", 1);
	dt_prop_u32(&w, "effective-security-mode-ap", 1);
	dt_prop_u32(&w, "secure-boot", 1);
	dt_prop_u32(&w, "production-cert", 1);
	dt_prop_u32(&w, "development-cert", 0);
	dt_prop_u32(&w, "embedded-panic-log-size", PANIC_LOG_SIZE);
	/* An empty but well-formed NVRAM image: IOKit refuses to start without it. */
	static uint8_t nvram_image[NVRAM_BANK_SIZE];
	build_nvram_image(nvram_image);
	dt_prop_u32(&w, "nvram-bank-size", NVRAM_BANK_SIZE);
	dt_prop_u32(&w, "nvram-bank-count", 1);
	dt_prop_u32(&w, "nvram-current-bank", 0);
	dt_prop(&w, "nvram-proxy-data", nvram_image, sizeof(nvram_image));
	dt_begin(&w, "memory-map");
	/*
	 * "RAMDisk" becomes /dev/md0, the root (the kernel and launchd treat
	 * only md0 as a RAM disk boot); "RAMDisk1" becomes /dev/md1. With both
	 * images present the big resident one is the root and the payload's
	 * small one is the second disk.
	 */
	if (rd_size != 0 || rd1_size != 0) {
		uint64_t first[2] = { rd1_size != 0 ? rd1_pa : rd_pa, rd1_size != 0 ? rd1_size : rd_size };
		dt_prop(&w, "RAMDisk", first, sizeof(first));
	}
	if (rd_size != 0 && rd1_size != 0) {
		uint64_t second[2] = { rd_pa, rd_size };
		dt_prop(&w, "RAMDisk1", second, sizeof(second));
	}
	dt_end(&w);
	if (more_cores && plat->timeout_scale != 0) {
		/* multiplies every "machine timeout" of the kernel (machine_timeout_init_with_suffix()) */
		dt_begin(&w, "machine-timeouts");
		dt_prop_u32(&w, "global-scale", plat->timeout_scale);
		dt_end(&w);
	}
	dt_end(&w);

	/*
	 * What iBoot's device tree tells the kernel to do unless told otherwise. The compressor: an
	 * embedded kernel left to itself keeps it for the freezer alone, and with nothing being
	 * compressed the memory is gone twice as fast (2 = VM_PAGER_COMPRESSOR_NO_SWAP, as on a phone).
	 */
	dt_begin(&w, "defaults");
	dt_prop_u32(&w, "kern.vm_compressor", 2);
	dt_end(&w);

	/* the product: screen class, artwork scale, name ... as on the real phone */
	dt_begin(&w, "product");
	dt_identity(&w, identity_product, sizeof(identity_product) / sizeof(identity_product[0]), identity_product_data);
	/*
	 * and its haptics: "closed-loop" (MobileGestalt's DeviceSupportsClosedLoopHaptics) makes Darwin play
	 * its vibrations and feedbacks as waveforms on the "Actuator" audio device (the audio plug-in
	 * hands them to the kernel's motor driver); without it Darwin looks for an IOKit vibration motor
	 * that the iPhone X does not have, and nothing vibrates.
	 */
	dt_begin(&w, "haptics");
	dt_identity(&w, identity_haptics, sizeof(identity_haptics) / sizeof(identity_haptics[0]), identity_haptics_data);
	dt_end(&w);
	/*
	 * and of its camera what is here: with torch=N the flash (MobileGestalt's camera-flash; without
	 * it Control Center has no flashlight); with cam=5 the node itself, for a camera there is (with it
	 * MobileGestalt's video-camera). The rest of the iPhone's camera is not here, nor said to be.
	 */
	if (torch_requested || camera_requested) {
		dt_begin(&w, "camera");
		if (torch_requested) {
			dt_identity_one(&w, identity_camera, sizeof(identity_camera) / sizeof(identity_camera[0]), identity_camera_data, "flash");
		}
		dt_end(&w);
	}
	dt_end(&w);

	/* IOKit publishes its NVRAM object on this node; without it IOKit asserts. */
	dt_begin(&w, "options");
	dt_end(&w);

	/* Panic log region: RAM outside XNU's window (tail of the payload reservation). */
	uint64_t pram_reg[2] = { PANIC_LOG_BASE, PANIC_LOG_SIZE };
	memset((void *)PANIC_LOG_BASE, 0, PANIC_LOG_SIZE);
	dt_begin(&w, "pram");
	dt_prop(&w, "reg", pram_reg, sizeof(pram_reg));
	dt_end(&w);

	/*
	 * The processors. The first is the one the kernel starts on. With "cpus=N" in its
	 * arguments the kernel takes that one and the next N-1 of this list and starts them
	 * itself (PSCI CPU_ON); "cpumask=M" picks by position, bit 0 being the first. So the
	 * order matters: after the boot core come those whose numbers are nearest to its own
	 * (on the phone, where the kernel boots on the biggest core, 7: the other big ones
	 * 6, 5, 4, then the small ones 3, 2, 1). Only cores that are off are listed: the one
	 * this loader stays on while it watches is not the kernel's, nor any the firmware runs.
	 */
	uint64_t cpu_mpidr[8] = { kernel_mpidr };
	int cpu_count = 1, boot_core = (int)(kernel_mpidr >> plat->core_shift);

	if (more_cores) {
		for (int distance = 1; distance < plat->cores; distance++) {
			for (int side = 0; side < 2; side++) {
				int core = side == 0 ? boot_core + distance : boot_core - distance;
				uint64_t mpidr = (uint64_t)core << plat->core_shift;
				int64_t state;

				if (core < 0 || core >= plat->cores || mpidr == this_mpidr) {
					continue;
				}
				state = psci_call(PSCI_AFFINITY_INFO, mpidr, 0, 0);
				if (state == 1 || state == PSCI_NOT_SUPPORTED) {
					cpu_mpidr[cpu_count++] = mpidr;
				} else if (state >= 0) {
					print("core %x is not off (the firmware says %d): not the kernel's to take\n", mpidr, (uint64_t)state);
				}
			}
		}
		print("cores for the kernel, in the order it takes them:");
		for (int i = 0; i < cpu_count; i++) {
			print(" %x", cpu_mpidr[i]);
		}
		print("\n");
	}

	dt_begin(&w, "cpus");
	for (int i = 0; i < cpu_count; i++) {
		char name[5] = { 'c', 'p', 'u', (char)('0' + i), 0 };

		dt_begin(&w, name);
		dt_prop_str(&w, "device_type", "cpu");
		dt_prop_str(&w, "state", i == 0 ? "running" : "waiting");
		dt_prop_u32(&w, "reg", (uint32_t)cpu_mpidr[i]);
		dt_prop_u32(&w, "cpu-id", (uint32_t)i);
		dt_prop_u64(&w, "timebase-frequency", cntfrq);
		dt_prop_u64(&w, "fixed-frequency", cntfrq);
		dt_prop_u64(&w, "clock-frequency", 1800000000ULL);
		dt_prop_u64(&w, "bus-frequency", 100000000ULL);
		dt_prop_u64(&w, "memory-frequency", 100000000ULL);
		dt_prop_u64(&w, "peripheral-frequency", 24000000ULL);
		if (plat->small_cores & (1u << ((cpu_mpidr[i] >> plat->core_shift) & 31))) {
			dt_prop_u32(&w, "small-core", 1);
		}
		dt_end(&w);
	}
	dt_end(&w);

	dt_begin(&w, "arm-io");
	dt_prop_str(&w, "device_type", plat->name);
	dt_prop(&w, "ranges", ranges, sizeof(ranges));
	dt_prop_u32(&w, "#address-cells", 2);
	dt_prop_u32(&w, "#size-cells", 2);
	/*
	 * With cam=5, where MobileGestalt looks for the cameras (IODeviceTree:/arm-io/isp, its still-camera and
	 * rear-facing-camera, by which SpringBoard shows Camera.app): the iPhone's ISP node, of its
	 * properties only the camera at the back. Neither a compatible nor a device_type: no driver matches it.
	 */
	if (camera_requested) {
		dt_begin(&w, "isp");
		dt_prop_u32(&w, "camera-rear", 1);
		dt_end(&w);
	}
	dt_begin(&w, "gic");
	dt_prop_str(&w, "device_type", "interrupt-controller");
	dt_prop_str(&w, "compatible", "arm,gic-v3");
	uint64_t gic_reg[4] = { plat->gic_dist - plat->io_base, 0x10000, plat->gic_redist - plat->io_base, 0x100000 };
	dt_prop(&w, "reg", gic_reg, sizeof(gic_reg));
	dt_end(&w);
	if (plat->uart != 0) {
		dt_begin(&w, "uart0");
		dt_prop_str(&w, "device_type", "uart");
		dt_prop_str(&w, "compatible", "arm,pl011");
		reg2[0] = plat->uart - plat->io_base;
		reg2[1] = 0x1000;
		dt_prop(&w, "reg", reg2, sizeof(reg2));
		dt_prop_u32(&w, "boot-console", 1);
		dt_end(&w);
	}
	dt_end(&w);

	dt_end(&w);

	/* a tree that did not fit in the room before boot_args was cut short by dt_prop: not handed to the kernel */
	if (w.overflow) {
		print("device tree does not fit in %x bytes: not started\n", dt_max);
		return 0;
	}
	uint32_t dt_len = (uint32_t)(w.cur - w.base);
	ba->deviceTreeP = dt_pa - slide;
	ba->deviceTreeLength = dt_len;
	print("device tree %x len %x, boot_args %x, top %x\n", dt_pa, (uint64_t)dt_len, ba_pa, top);
	print("cmdline: %s\n", ba->commandLine);
	if (kernel_mpidr != this_mpidr) {
		print("the kernel will run on core %x (this is core %x)\n", kernel_mpidr, this_mpidr);
	}
	uint64_t jump_target = entry_va + slide;

	if (probe_stub_at != 0) {
		uint64_t at = probe_stub_at == 1 ? jump_target : handoff_hole + 0x1000;
		probe_stub_at = 0;
		if (probe_stub_place(at, probe_row, probe_colour)) {
			jump_target = at;
			print("probe: a stub at %x, entered the way the kernel is\n", at);
		}
	}
	/*
	 * A read of an address the firmware's tables do not describe is a translation fault, and a
	 * fault in the middle of the boot is a machine that has to be flashed again to ask a second
	 * question. The translation is asked first, and the pin controller is left alone when the
	 * answer is "not mapped".
	 */
	if ((translate_va(0x03400000UL) & 1) == 0) {
		probe_pins();
	} else {
		print("pin probe: 3400000 is not in the firmware's tables; not asked\n");
	}
	/*
	 * The place the hand-off's answers will be written to is chosen here, while the screen still
	 * takes this program's lines: the core that asks the pins writes it with the MMU off, and the
	 * report it leaves is read back after the kernel returns.
	 */
	handoff_report_prepare();
	print("jumping to %x, trampoline page %x (par %x)\n", jump_target, handoff_hole,
	    translate_va(handoff_hole));
	/* PAR_EL1 as this firmware's MMU sees it: bit 0 set means "not mapped". The hand-off runs with the MMU
	 * off, so a target that is not mapped 1:1 is a jump into nothing. */
	print("translations: stub %x par %x, kern %x par %x\n", (uint64_t)(uintptr_t)&probe_stub,
	    translate_va((uint64_t)(uintptr_t)&probe_stub), jump_target, translate_va(jump_target));
	print("trampoline %x par %x, the loader's own code %x par %x\n", handoff_hole, translate_va(handoff_hole),
	    (uint64_t)(uintptr_t)&handoff_trampoline, translate_va((uint64_t)(uintptr_t)&handoff_trampoline));
	print("hand-off: el %d sctlr %x tcr %x ttbr0 %x vbar %x\n", (READ_SYSREG(CurrentEL) >> 2) & 3,
	    READ_SYSREG(SCTLR_EL1), READ_SYSREG(TCR_EL1), READ_SYSREG(TTBR0_EL1), READ_SYSREG(VBAR_EL1));
	flush_log();
	screen_quiet_before_run = screen_quiet;
	screen_quiet = handoff_trace ? 0 : 1;   /* the screen is the kernel's now; the log still takes every line */
	/* From here on the kernel feeds the watchdog (boot-arg hv_wdt_pet, see loader_return.c in XNU). */
	wdt_set_ms(60000);

	/* --- hand off (UEFI is left resident, see loader_save_ctx) ------------ */
	int saved = loader_save_ctx();

	if (handoff_trace) {
		print("hand: save_ctx %d\n", (uint64_t)saved);
	}
	if (saved == 0) {
		/*
		 * Before the MMU goes off, everything this program wrote has to be in RAM: with the data cache
		 * on, a dirty line that is dropped on the floor never reaches memory and the kernel reads stale
		 * bytes. So the stack and the payload window are written back -- and nothing else.
		 *
		 * The UEFI memory map is deliberately NOT swept any more. It used to be, on the theory that all
		 * firmware memory had to be clean, but most of that map is firmware code plus reserved and
		 * memory-mapped holes (modem, DSP, trustzone carve-outs): a 'dc cvac' on one of those addresses
		 * traps into the hypervisor and does not come back. That sweep is what kept every earlier boot
		 * silent, always immediately after its first 'hand: cleaning' line.
		 */
		int caches_on = (READ_SYSREG(SCTLR_EL1) & 0x4) != 0;
		uint64_t sp_now = (uint64_t)(uintptr_t)__builtin_frame_address(0);

		map_size = sizeof(map_buf);
		efi_status map_status = BS->get_memory_map(&map_size, map_buf, &map_key, &desc_size, &desc_ver);
		if (handoff_trace) {
			print("hand: memory map %d, %d descriptors, data cache %s: sweeping only what was written\n",
			    map_status, desc_size != 0 ? map_size / desc_size : 0, caches_on ? "on" : "off");
		}
		if (caches_on) {
			if (handoff_trace) {
				print("hand: stack %x..%x\n", sp_now - 0x2000, sp_now + 0x2000);
			}
			clean_dcache(sp_now - 0x2000, sp_now + 0x2000);
			if (handoff_trace) {
				print("hand: payload %x..%x\n", phys_base, top);
			}
			flush_dcache(phys_base, top);
		}
		if (handoff_trace) {
			print("hand: flushed, going to the trampoline at %x\n", handoff_hole);
		}
		if (checkpoint == CHECKPOINT_SELFTEST) {
			/* Do not enter the kernel at all: exercise only the return path. */
			jump_to_kernel((uint64_t)(uintptr_t)&loader_return_stub, 0);
		}
		if (kernel_mpidr != this_mpidr) {
			int64_t status = run_on_other_cpu(kernel_mpidr, entry_va + slide, ba_pa, kernel_live, slide, kernel_budget);

			screen_quiet = screen_quiet_before_run;
			wdt_set_ms(WDT_BITE_MS);
			if (status != 0) {
				/* a kernel that hung may have left its own transfer list in the controller */
				hc_take_back(status == OTHER_CPU_HUNG ? "the kernel hung" : "the kernel did not start");
			}
			if (status == OTHER_CPU_HUNG) {
				/* the kernel still has that core; what it logged can be had all the same */
				kernel_was_hung = 1;
				print("THE KERNEL HUNG on core %x: no sign of life for %d seconds; its log follows\n", kernel_mpidr,
				    (uint64_t)SILENCE_SECONDS);
				set_result("hung", loader_ctx[CTX_LOG_LEN], 0);
				write_logs((const char *)loader_ctx[CTX_LOG_PA], loader_ctx[CTX_LOG_LEN]);
				return 1;
			} else if (status != 0) {
				/* the kernel was told it would be on that core (return path, device tree): no second try */
				if (status == OTHER_CPU_NOT_STARTED) {
					print("core %x was started but never arrived\n", kernel_mpidr);
				} else {
					print("core %x did not start: PSCI error %d\n", kernel_mpidr, (uint64_t)-status);
				}
				set_result("no-such-core", (uint64_t)(status < 0 ? -status : status), 0);
				write_logs(NULL, 0);
				return 1;
			}
		} else {
			jump_to_kernel(jump_target, ba_pa);
		}
	}

	/* --- the kernel came back ------------------------------------------- */
	/*
	 * First, before anything draws a character: the answers the hand-off left on the glass are
	 * about to be painted over by this program's own report.
	 */
	capture_handoff_report();
	screen_quiet = screen_quiet_before_run;
	wdt_set_ms(WDT_BITE_MS);
	hc_take_back("the kernel came back");   /* before anything here touches the storage */
	if (hc_known) {
		flush_dcache((uint64_t)(uintptr_t)&block_shared.kernel_native,
		    (uint64_t)(uintptr_t)&block_shared.kernel_native + sizeof(block_shared.kernel_native));
		print("ufs: the kernel put its own list in %d times and took it out %d times\n",
		    (uint64_t)block_shared.kernel_native.switched_in, (uint64_t)block_shared.kernel_native.switched_out);
	}
	if (block_write_requested) {
		print("ufs: %d writes into darwin, %d bytes, read back the same; %d refused\n", block_writes,
		    block_write_bytes, block_writes_refused);
	}
	/* ... and its other cores should all be off again: the next kernel cannot start one that is not */
	for (int i = 1; i < cpu_count; i++) {
		int64_t state = psci_call(PSCI_AFFINITY_INFO, cpu_mpidr[i], 0, 0);

		if (state != 1 && state != PSCI_NOT_SUPPORTED) {
			print("THE KERNEL LEFT CORE %x RUNNING (the firmware says %d): restart before running another\n", cpu_mpidr[i],
			    (uint64_t)state);
		}
	}
	recording_data = NULL;
	recording_len = 0;
	if (kernel_live != NULL && kernel_live->recording != 0 && checkpoint != CHECKPOINT_SELFTEST) {
		const uint64_t *recording = (const uint64_t *)(kernel_live->recording + slide);

		if (recording[0] != 0 && recording[1] > 24 && recording[1] <= (1ULL << 30)) {
			recording_data = (const char *)recording[0];
			recording_len = recording[1];
			print("the kernel left a screen recording: %d bytes at %x\n", recording_len, recording[0]);
		}
	}
	sound_data = NULL;
	sound_len = 0;
	if (kernel_live != NULL && kernel_live->magic2 == KERNEL_LIVE_MAGIC2 && kernel_live->sound != 0 &&
	    checkpoint != CHECKPOINT_SELFTEST) {
		const uint64_t *sound = (const uint64_t *)(kernel_live->sound + slide);

		if (sound[0] != 0 && sound[1] > 24 && sound[1] <= (1ULL << 30)) {
			sound_data = (const char *)sound[0];
			sound_len = sound[1];
			print("the kernel left a sound recording: %d bytes at %x\n", sound_len, sound[0]);
		}
	}
	const char *klog = (const char *)loader_ctx[CTX_LOG_PA];
	uint64_t klog_len = loader_ctx[CTX_LOG_LEN];
	uint64_t reason = loader_ctx[CTX_REASON];
	/*
	 * A kernel that came back by itself (loader_return_after) never fills what the crash path hands
	 * over, so its log would be dropped on the floor -- and that is the log that holds the console's
	 * text, launchd's and SpringBoard's own lines included. It is in the live block all the same, and
	 * the kernel is stopped, so the ring can be put back in order where it lies.
	 */
	if (klog_len == 0 && kernel_live != NULL && kernel_live->magic == KERNEL_LIVE_MAGIC) {
		log_of_hung_kernel(kernel_live, slide);
		klog = (const char *)loader_ctx[CTX_LOG_PA];
		klog_len = loader_ctx[CTX_LOG_LEN];
	}
	if (checkpoint == CHECKPOINT_SELFTEST) {
		print("return-path self test passed\n");
		set_result("selftest-ok", 0, 0);
		klog = NULL;
		klog_len = 0;
	} else {
		print("kernel returned: log at %x, %d bytes\n", (uint64_t)(uintptr_t)klog, klog_len);
		if (reason == 2) {
			print("STOPPED AT CHECKPOINT %d\n", loader_ctx[CTX_ESR]);
			set_result("checkpoint", loader_ctx[CTX_ESR], 0);
		} else if (reason == 1) {
			print("EARLY KERNEL EXCEPTION: esr=%x elr=%x far=%x lr=%x sp=%x\n", loader_ctx[CTX_ESR], loader_ctx[CTX_ELR],
			    loader_ctx[CTX_FAR], loader_ctx[CTX_LR], loader_ctx[CTX_KSP]);
			print("  (pa-va slide %x: subtract it from physical addresses to symbolicate)\n", slide);
			set_result("early-exception", 0, loader_ctx[CTX_ELR]);
			klog_len = klog_len > (1u << 20) ? 0 : klog_len;
		} else {
			set_result("returned", klog_len, 0);
		}
	}
	write_logs(klog, klog_len);
	return 1;
}

/*
 * Where probe D's stub comes back to. It has just put SCTLR_EL1 back the way the firmware had it -- the
 * MMU and the caches on -- and branched here at a virtual address, so from this point the program is
 * itself again and every address means what it did before. What it found is in this program's own
 * memory, read here a few milliseconds after it was written: no kernel has run in between, so there is
 * nothing that could have recycled the page.
 */
__attribute__((noreturn)) static void
handoff_probe_back(void)
{
	const volatile uint32_t *r;

	invalidate_dcache((uint64_t)(uintptr_t)pin_report, (uint64_t)(uintptr_t)pin_report + 128);
	r = (const volatile uint32_t *)pin_report;
	paint_band(SCREEN.height > 80 ? SCREEN.height - 40 : 0, 40, 0x000000FF);
	print("band: blue, the loader is back in its own address space\n");
	print("\n== THE PIN CONTROLLER, ASKED WITH THE MMU OFF ==\n");
	print("report %x (a5a55a5a: it landed); pin32 was %x, 3c3 read %x, back %x\n",
	    (uint64_t)r[0], (uint64_t)r[1], (uint64_t)r[2], (uint64_t)r[3]);
	print("tlmm pin32 %x level %x;  pin23 %x level %x\n", (uint64_t)r[4], (uint64_t)r[5], (uint64_t)r[6], (uint64_t)r[7]);
	print("pin0 %x  pin1 %x;  gic %x/%x\n", (uint64_t)r[8], (uint64_t)r[9], (uint64_t)r[10], (uint64_t)r[11]);
	print("gcc %x  ufs %x/%x  qup %x/%x\n", (uint64_t)r[12], (uint64_t)r[13], (uint64_t)r[14], (uint64_t)r[15], (uint64_t)r[16]);
	print("spmi %x  usb %x  rsc %x\n", (uint64_t)r[17], (uint64_t)r[18], (uint64_t)r[19]);
	print("\n== END: the probe answered before the kernel started; hold POWER to reboot ==\n");
	for (;;) {
	}
}


/* ------------------------------------------------------------------------ */
/* USB command channel: a small fastboot-protocol server.                    */
/*                                                                          */
/* Host side (stock `fastboot` tool):                                        */
/*   fastboot stage payload.bin    download a new "XNUP" payload            */
/*   fastboot oem run [N]          run its kernel (optionally stop at N)    */
/*   fastboot getvar result        blocks until the kernel is back          */
/*   fastboot get_staged log.txt   fetch loader + kernel log                */
/*   fastboot oem hang             stop petting the watchdog (test)         */
/*   fastboot reboot               cold reset                               */

#define USB_EP_OUT   0x01
#define USB_EP_IN    0x81
#define USB_CHUNK    4096                    /* what the host writes and reads in one transfer */
#define USB_CHUNK_SZ 4096
#define USB_MPS      64                      /* the bulk packet size: small enough for any fifo */
#define USB_EP0_MPS  64

/*
 * The buffers the controller writes into and out of. Their physical addresses
 * are what the core is given, so they have to be pages the MMU can name.
 */

static uint8_t usb_dev_rx_buf[USB_CHUNK_SZ] __attribute__((aligned(4)));
static uint8_t usb_dev_tx_buf[USB_CHUNK_SZ] __attribute__((aligned(4)));

static usb_device_protocol *USB;
static int download_to_ramdisk;     /* set by "oem ramdisk" for the one download that follows */
static uint8_t *usb_rx_buf, *usb_tx_buf;
static int usb_connected;

static const uint8_t usb_dev_desc[18] = { 18, 1, 0x10, 0x02, 0, 0, 0, 64, 0xd1, 0x18, 0x0d, 0xd0, 0x00, 0x01, 1, 2, 3, 1 };
static const uint8_t usb_ss_dev_desc[18] = { 18, 1, 0x00, 0x03, 0, 0, 0, 9, 0xd1, 0x18, 0x0d, 0xd0, 0x00, 0x01, 1, 2, 3, 1 };
static const uint8_t usb_cfg_desc[32] = {
	9, 2, 32, 0, 1, 1, 0, 0x80, 0x50,
	9, 4, 0, 0, 2, 0xff, 0x42, 0x03, 4,   /* fastboot interface */
	/* 64 byte packets: the fifo the bootloader sized will take them whatever it was sized for */
	7, 5, USB_EP_IN, 2, 0x00, 0x40, 0,
	7, 5, USB_EP_OUT, 2, 0x00, 0x40, 0,
};
static const uint8_t usb_ss_cfg_desc[44] = {
	9, 2, 44, 0, 1, 1, 0, 0x80, 0x10,
	9, 4, 0, 0, 2, 0xff, 0x42, 0x03, 4,
	7, 5, USB_EP_IN, 2, 0x00, 0x04, 0,   6, 0x30, 4, 0, 0, 0,
	7, 5, USB_EP_OUT, 2, 0x00, 0x04, 0,  6, 0x30, 4, 0, 0, 0,
};
static const uint8_t usb_qualifier[10] = { 10, 6, 0x00, 0x02, 0xff, 0xff, 0xff, 64, 1, 0 };
static const uint8_t usb_bos[42] = {
	5, 0x0f, 42, 0, 3,
	7, 0x10, 0x02, 0x06, 0, 0, 0,
	10, 0x10, 0x03, 0x00, 0x0e, 0x00, 0x01, 0x07, 0x65, 0x00,
	20, 0x10, 0x0a, 0x00, 0x01, 0, 0, 0, 0x00, 0x11, 0, 0, 0x30, 0x40, 0x0a, 0x00, 0xb0, 0x40, 0x0a, 0x00,
};
static const uint8_t usb_str0[4] = { 4, 3, 0x09, 0x04 };
static const uint8_t usb_str_mfr[8] = { 8, 3, 'X', 0, 'N', 0, 'U', 0 };
static const uint8_t usb_str_prod[20] = { 20, 3, 'x', 0, 'n', 0, 'u', 0, 'l', 0, 'o', 0, 'a', 0, 'd', 0, 'e', 0, 'r', 0 };
static const uint8_t usb_str_serial[20] = { 20, 3, '5', 0, '5', 0, '9', 0, '0', 0, 'A', 0, 'C', 0, '3', 0, '0', 0, 0, 0 };
static const uint8_t usb_str_iface[18] = { 18, 3, 'f', 0, 'a', 0, 's', 0, 't', 0, 'b', 0, 'o', 0, 'o', 0, 't', 0 };

static void EFIAPI
usb_dummy_notify(void *event, void *ctx)
{
}

static int usb_dev_start(void);      /* the controller, driven by hand: see below */

static int
usb_start(void)
{
	/*
	 * There is no firmware USB stack here to ask for: the controller is
	 * driven by hand further down. What this has to do is point the
	 * fastboot server at our own buffers.
	 */
	usb_rx_buf = usb_dev_rx_buf;
	usb_tx_buf = usb_dev_tx_buf;
	if (!usb_dev_start()) {
		print("usb: not configured\n");
		return 0;
	}
	usb_connected = 1;
	print("usb: started\n");
	return 1;
}

/* ------------------------------------------------------------------------ */
/* The USB controller, brought up without the firmware                      */
/*
 * Mu's UEFI carries no USB device stack: the protocol usb_start() asks for is
 * the one Qualcomm's ABL publishes, and that driver is not in this firmware.
 * So the fastboot server above has nothing to stand on, and every look at a
 * run still costs a photograph of the panel.
 *
 * The controller is a DWC3 with a QUSB2 high-speed PHY, and the vendor
 * kernel's sources have every number needed to bring it up from bare
 * registers -- the same way the pin probe already talks to the pin
 * controller and the clock controller. What follows is the first half:
 * power, PHY and core. If the core reports a live bus, the rest is endpoint
 * code; if it does not, the report says which of the three failed.
 *
 * Order matters. A block without its clock stops the core when it is read,
 * and a stop here looks exactly like a probe that never ran, so nothing is
 * read from the USB block until its clocks are on.
 */
#define GCC_USB30_BCR       0x0f000u
#define GCC_USB30_GDSC      0x0f004u
#define GCC_USB30_MASTER    0x0f00cu
#define GCC_USB30_SLEEP     0x0f010u
#define GCC_USB30_UTMI      0x0f014u
#define GCC_USB3_AUX        0x0f04cu
#define GCC_USB3_COM_AUX    0x0f050u
#define GCC_USB3_PIPE       0x0f054u
#define GCC_USB3_CLKREF     0x8c008u
#define GCC_USB3_CFG_NOC    0x502cu      /* gcc_cfg_noc_usb3_prim_axi_clk */
#define GCC_USB3_AGGRE_NOC  0x8201cu     /* gcc_aggre_usb3_prim_axi_clk */
#define GCC_AHB2PHY         0x6a004u
#define GCC_QUSB2_BCR       0x12000u

/* usb30_prim_gdsc: bit 0 collapses the domain, bit 31 reports it is up */
#define GDSC_SW_COLLAPSE    (1u << 0)
#define GDSC_PWR_ON         (1u << 31)

/* QUSB2 registers, in the order the vendor's device tree lists them */
#define QUSB2_PLL_STATUS    0x1a0u      /* PLL_COMMON_STATUS_ONE */
#define QUSB2_PWR_CTRL1     0x210u      /* bit 0 holds the block powered down */
#define QUSB2_PORT_TUNE1    0x240u
#define QUSB2_PWR_DOWN      (1u << 0)
#define QUSB2_PLL_READY     (1u << 0)

#define USB3_PA             0x0a600000ull
#define QUSB2_PA            0x088e2000ull

/* The USB3 core's DMA master hangs off apps_smmu as stream 0x740. ABL
 * programmed that stream to bypass when it ran fastboot; UEFI taking over
 * may have put the SMMU back into translating mode. If it is translating,
 * the core's fetch of our TRB (a real physical address) faults, and that
 * bus fault is routed to EL3 -- no EL1 vector can catch it, so the phone
 * simply resets. sCR0.CLIENTPD=1 makes every client bypass translation. */
#define APPS_SMMU_PA        0x15000000ull
#define ARM_SMMU_SCR0       0x000u
#define ARM_SMMU_SCR0_CLIENTPD (1u << 0)
/* SMMUv2 / MMU-500 (apps_smmu on SDM845). Two hard bugs in the old code:
 *  1) it used 0x740 (the StreamID) as an S2CR *index*: 0xc00 + 8*0x740 =
 *     0x4600 is past the 128 implemented groups, so reads returned ffffffff.
 *     A StreamID is matched by an SMRn and maps to some S2CRn (n < 128).
 *  2) TYPE=0b10 is FAULT in arm-smmu, not BYPASS: enum arm_smmu_s2cr_type
 *     is {TRANS=0, BYPASS=1, FAULT=2}. Writing 2 told the SMMU to fault
 *     every USB DMA -- exactly the st prewr hang.
 * Layout (高通 SMMUv2 GR0, 4-byte stride, 128 groups): SMRn @0x800+n*4,
 * S2CRn @0xc00+n*4. scr0 bit0=CLIENTPD (global bypass), bit10=USFCFG. */
#define ARM_SMMU_SMR        0x0800u
#define ARM_SMMU_S2CR       0x0c00u
#define ARM_SMMU_SMR_STRIDE 4u
#define ARM_SMMU_S2CR_STRIDE 4u
#define ARM_SMMU_SMR_VALID  0x80000000u
#define ARM_SMMU_SMR_ID     0x7fffu
#define USB_SMMU_STREAM     0x740u
#define ARM_SMMU_S2CR_TYPE_BYPASS 0x1u
#define ARM_SMMU_SCR0_USFCFG (1u << 10)

#define DWC_GCTL            0x0c110u
#define DWC_GSNPSID         0x0c120u
#define DWC_GINTSTS         0x0c140u
#define DWC_GINTMSK         0x0c14cu
#define DWC_GUSB2PHYCFG     0x0c200u
#define DWC_GUSB3PIPECTL    0x0c2c0u
#define DWC_GEVNTADRLO      0x0c400u
#define DWC_GEVNTADRHI      0x0c404u
#define DWC_GEVNTSIZ        0x0c408u
#define DWC_GEVNTCOUNT      0x0c40cu
#define DWC_GEVNTCOUNT      0x0c40cu
#define DWC_DCFG            0x0c700u
#define DWC_DCTL            0x0c704u
#define DWC_DEVTEN          0x0c708u
#define DWC_DSTS            0x0c70cu
#define DWC_GCTL_PRTCAP_DEVICE  (2u << 12)   /* 1 host, 2 device, 3 otg */
#define DWC_GUSB3PIPECTL_SUSPHY (1u << 17)   /* park the superspeed pipe */

/*
 * Why a fault guard.
 *
 * The last run died on a data abort at 0x0340f000 -- a gpio register. The
 * firmware's page tables do not map the pin controller, so one probe write
 * takes the whole loader down and the boot never happens. A probe is the
 * wrong place for that: the addresses are guesses, and a guess that is
 * wrong has to come back as a number, not as a dead screen.
 *
 * So: a vector of our own, one entry at the synchronous slot for the
 * current exception level, which steps over the faulting instruction and
 * records where it happened. Interrupts stay masked for the duration so
 * nothing else can land in the table.
 */
volatile uint64_t usb_flt_esr, usb_flt_far, usb_flt_elr;
volatile uint64_t usb_flt_first_far, usb_flt_first_esr;
volatile uint64_t usb_serr_esr, usb_serr_count;
volatile uint32_t usb_flt_hit, usb_flt_count;

__asm__(
".text\n"
".balign 4\n"
".global usb_flt_entry\n"
"usb_flt_entry:\n"
"  stp x9, x10, [sp, #-16]!\n"
"  mrs x9, esr_el1\n"
"  adrp x10, usb_flt_esr\n"
"  str x9, [x10, :lo12:usb_flt_esr]\n"
"  mrs x9, far_el1\n"
"  adrp x10, usb_flt_far\n"
"  str x9, [x10, :lo12:usb_flt_far]\n"
"  mrs x9, elr_el1\n"
"  adrp x10, usb_flt_elr\n"
"  str x9, [x10, :lo12:usb_flt_elr]\n"
"  add x9, x9, #4\n"
"  msr elr_el1, x9\n"
"  mov w9, #1\n"
"  adrp x10, usb_flt_hit\n"
"  str w9, [x10, :lo12:usb_flt_hit]\n"
"  adrp x10, usb_flt_count\n"
"  ldr w9, [x10, :lo12:usb_flt_count]\n"
"  add w9, w9, #1\n"
"  str w9, [x10, :lo12:usb_flt_count]\n"
"  ldp x9, x10, [sp], #16\n"
"  eret\n"
/* SError: asynchronous, so ELR already points at the next instruction --
 * do not add 4. Just record the syndrome and get back, so a bus fault from
 * the core's DMA does not get escalated to the firmware SError handler that
 * resets the phone. */
".global usb_serr_entry\n"
"usb_serr_entry:\n"
"  stp x9, x10, [sp, #-16]!\n"
"  mrs x9, esr_el1\n"
"  adrp x10, usb_serr_esr\n"
"  str x9, [x10, :lo12:usb_serr_esr]\n"
"  adrp x10, usb_serr_count\n"
"  ldr x9, [x10, :lo12:usb_serr_count]\n"
"  add x9, x9, #1\n"
"  str x9, [x10, :lo12:usb_serr_count]\n"
"  ldp x9, x10, [sp], #16\n"
"  eret\n"
);

extern void usb_flt_entry(void);
extern void usb_serr_entry(void);

static uint8_t usb_vec[0x800] __attribute__((aligned(0x800)));

static void
usb_guard_install(uint64_t *saved)
{
	uint64_t base = (uint64_t)(uintptr_t)usb_vec;
	uint64_t old;
	int64_t back;
	uint32_t insn, i;

	__asm__ __volatile__("mrs %0, vbar_el1" : "=r"(old));
	*saved = old;

	/*
	 * Every entry but the synchronous ones forwards to the firmware's own
	 * table, so an interrupt taken during the probe still lands where it
	 * belongs. A plain copy of the old table would not do: its entries are
	 * branches relative to their own address, and at the new address they
	 * would land somewhere else entirely.
	 */
	for (i = 0; i < 16; i++) {
		uint32_t *e = (uint32_t *)(void *)(usb_vec + i * 0x80);

		e[0] = 0x58000050u;             /* ldr x16, #8 */
		e[1] = 0xd61f0200u;             /* br x16 */
		*(uint64_t *)(void *)(usb_vec + i * 0x80 + 8) = old + i * 0x80;
	}

	/* the two synchronous slots -- sp0 and spx -- come to us instead */
	back = (int64_t)(uintptr_t)usb_flt_entry - (int64_t)(base + 0x200);
	insn = 0x14000000u | ((uint32_t)(back >> 2) & 0x03ffffffu);
	*(uint32_t *)(void *)(usb_vec + 0x000) = insn;
	*(uint32_t *)(void *)(usb_vec + 0x200) = insn;

	/* The SError slots. AArch64 has two: +0x180 is Current EL with SP0,
	 * +0x380 is Current EL with SPx. The loader runs with its own stack,
	 * i.e. SPx, so a bus fault from the core's DMA lands in +0x380 -- the
	 * first attempt only patched +0x180 and the firmware handler there
	 * kept resetting the phone. Catch BOTH ourselves. IRQ (+0x080/+0x280)
	 * and FIQ (+0x100/+0x300) still forward to the firmware so the UEFI
	 * timer keeps working. */
	back = (int64_t)(uintptr_t)usb_serr_entry - (int64_t)(base + 0x180);
	insn = 0x14000000u | ((uint32_t)(back >> 2) & 0x03ffffffu);
	*(uint32_t *)(void *)(usb_vec + 0x180) = insn;
	back = (int64_t)(uintptr_t)usb_serr_entry - (int64_t)(base + 0x380);
	insn = 0x14000000u | ((uint32_t)(back >> 2) & 0x03ffffffu);
	*(uint32_t *)(void *)(usb_vec + 0x380) = insn;

	__asm__ __volatile__("dsb sy; isb" ::: "memory");
	__asm__ __volatile__("msr vbar_el1, %0" :: "r"(base));
	__asm__ __volatile__("isb" ::: "memory");
	usb_flt_hit = 0;
	usb_flt_count = 0;
	usb_serr_count = 0;
}

static void
usb_guard_restore(uint64_t saved)
{
	__asm__ __volatile__("msr vbar_el1, %0" :: "r"(saved));
	__asm__ __volatile__("isb" ::: "memory");
}

static uint32_t
usb_rd(uint64_t a)
{
	uint32_t v;

	usb_flt_hit = 0;
	__asm__ __volatile__("" ::: "memory");
	v = *(volatile uint32_t *)(uintptr_t)a;
	__asm__ __volatile__("" ::: "memory");
	if (usb_flt_hit) {
		if (usb_flt_count == 1) {
			usb_flt_first_far = usb_flt_far;
			usb_flt_first_esr = usb_flt_esr;
		}
		return 0;
	}
	return v;
}

static void
usb_wr(uint64_t a, uint32_t v)
{
	usb_flt_hit = 0;
	__asm__ __volatile__("" ::: "memory");
	*(volatile uint32_t *)(uintptr_t)a = v;
	__asm__ __volatile__("" ::: "memory");
}

/* QUSB2: value then offset, in the order the vendor's device tree gives them */
static const uint16_t qusb2_seq[][2] = {
	{ 0x23, 0x210 }, { 0x03, 0x004 }, { 0x7c, 0x18c }, { 0x80, 0x02c },
	{ 0x0a, 0x184 }, { 0x19, 0x0b4 }, { 0x40, 0x194 }, { 0x20, 0x198 },
	{ 0x21, 0x214 }, { 0x08, 0x220 }, { 0x58, 0x224 }, { 0x07, 0x240 },
	{ 0x29, 0x244 }, { 0xca, 0x248 }, { 0x04, 0x24c }, { 0x03, 0x250 },
	{ 0x00, 0x23c }, { 0x22, 0x210 },
};

/* ------------------------------------------------------------------------ */
/* The DWC3 in device mode: endpoints, descriptors, and the fastboot wire      */
/* ------------------------------------------------------------------------ */
/*
 * Mu's UEFI carries no USB stack at all, and the protocol the fastboot server
 * above asks for (QCOM_USB_DEVICE_PROTOCOL) belongs to Qualcomm's ABL, which
 * is not in this firmware. So the server had nothing to stand on and every
 * look at a run still cost a photograph of the panel.
 *
 * This is that stack, written against the vendor kernel's own sources
 * (drivers/usb/dwc3): the same controller, in the same mode, with the same
 * descriptors the phone's fastboot used -- so the host binds the driver it
 * already has, and the stock fastboot tool talks to it.
 *
 * What the earlier probes settled:
 *
 *  - The core and the PHY are fine. The pull-up comes up, the host resets
 *    the port and asks for a descriptor: Windows answered "device descriptor
 *    request failed", which means the reset happened and the setup packet
 *    arrived.
 *  - The event ring was long thought to be fatal: enabling it used to kill
 *    the phone at the first core write. esp120 showed why -- USB DMA had no
 *    SMMU stream 0x740 mapping, so ANY core DMA (the event write included)
 *    faulted. With the mapping fixed, the core completes transfers normally;
 *    esp121 restored the 4 KB ring (GEVNTSIZ=SIZE(4096)|INTMASK) because a
 *    control TRB armed with IOC only completes when the core posts its event.
 *    Completion is still polled from HWO, the ring just carries the events.
 *  - The core is not given virtual addresses. The ring died on one, so
 *    every buffer handed to the controller is given by its physical address,
 *    which the MMU is asked for with the AT instruction.
 *
 * The endpoints are numbered the way the vendor's driver numbers them: the
 * direction is part of the number, so 0 is EP0 out, 1 is EP0 in, 2 is EP1 out
 * and 3 is EP1 in.
 */

/* the glue: the utmi clock source, the ram clocks and the cable itself */
#define QSCRATCH_GEN        0x0f8808u    /* PIPE_UTMI_CLK_SEL bit0, DIS bit8 */
#define QSCRATCH_HS         0x0f8810u    /* UTMI_OTG_VBUS_VALID bit20 */
#define QSCRATCH_CG         0x0f8828u    /* ram clock gate, bits 3 and 4 */

#define DWC_GTXFIFOSIZ(n)   (0x0c300u + (n) * 4u)
#define DWC_GRXFIFOSIZ(n)   (0x0c380u + (n) * 4u)
#define DWC_DEP_BASE(n)     (0x0c800u + (n) * 0x10u)
#define DWC_DEPCMDPAR2      0x00u
#define DWC_DEPCMDPAR1      0x04u
#define DWC_DEPCMDPAR0      0x08u
#define DWC_DEPCMD_REG      0x0cu
#define DWC_DALEPENA        0x0c720u

#define DWC_DEPCMD_SETEPCONFIG     0x01u
#define DWC_DEPCMD_SETTRANSFRES   0x02u
#define DWC_DEPCMD_STARTTRANSFER  0x06u
#define DWC_DEPCMD_ENDTRANSFER    0x08u
#define DWC_DEPCMD_DEPSTARTCFG    0x09u
#define DWC_DEPCMD_CMDACT         (1u << 10)
#define DWC_DEPCMD_CMDIOC         (1u << 8)
#define DWC_DEPCMD_PARAM_SHIFT    16
#define DWC_DEPCMD_PARAM(x)       ((uint32_t)(x) << DWC_DEPCMD_PARAM_SHIFT)
#define DWC_DEPCMD_GET_RSC_IDX(x) (((x) >> DWC_DEPCMD_PARAM_SHIFT) & 0x7fu)
#define DWC_GUSB2PHYCFG_SUSPHY    (1u << 6)
#define DWC_DEPCMD_STATUS(x)      (((x) >> 12) & 0xfu)

/* the endpoint command register's status field */
#define DWC_DEPCMD_ST_OK          0u   /* no transfer on the endpoint */
#define DWC_DEPCMD_ST_ACTIVE      1u   /* a transfer is running */
#define DWC_DEPCMD_ST_PENDING     2u   /* the core is waiting for the next one */
#define DWC_DEPCMD_ST_TIMEOUT     3u
#define DWC_DEPCMD_ST_STALL       4u

#define DWC_DEPCFG_TYPE_CONTROL   0u
#define DWC_DEPCFG_TYPE_BULK      2u
#define DWC_DEPCFG_EP_TYPE(n)     (((n) & 3u) << 1)
#define DWC_DEPCFG_MPS(n)         (((n) & 0x7ffu) << 3)
#define DWC_DEPCFG_XFER_COMPLETE_EN    (1u << 8)
#define DWC_DEPCFG_XFER_IN_PROGRESS_EN  (1u << 9)
#define DWC_DEPCFG_XFER_NOT_READY_EN    (1u << 10)
#define DWC_DEPCFG_FIFO_NUMBER(n) (((n) & 0x1fu) << 17)
#define DWC_DEPCFG_EP_NUMBER(n)   (((n) & 0x1fu) << 25)

#define DWC_TRBCTL_NORMAL          (1u << 4)
#define DWC_TRBCTL_CONTROL_SETUP   (2u << 4)
#define DWC_TRBCTL_CONTROL_STATUS2 (3u << 4)
#define DWC_TRBCTL_CONTROL_STATUS3 (4u << 4)
#define DWC_TRBCTL_CONTROL_DATA    (5u << 4)
#define DWC_TRB_CTRL_HWO           (1u << 0)
#define DWC_TRB_CTRL_LST           (1u << 1)
#define DWC_TRB_CTRL_ISP_IMI       (1u << 10)
#define DWC_TRB_CTRL_IOC           (1u << 11)
#define DWC_TRB_SIZE_TRBSTS(x)     (((x) >> 28) & 0xfu)

#define EP0_OUT 0
#define EP0_IN  1
#define EP1_OUT 2
#define EP1_IN  3

struct usb_trb {
	uint32_t bpl, bph, size, ctrl;
} __attribute__((aligned(16)));

#define TRB_EP0_SETUP 0
#define TRB_EP0_IN    1
#define TRB_EP0_OUT   2
#define TRB_EP1_OUT   3
#define TRB_EP1_IN    4
#define TRB_EP0_STAT  5

/*
 * One cache line each, so that keeping one transfer descriptor out of the
 * cache never touches another one: the core reads them with DMA while we
 * are still writing the next.
 */
#define TRB_STRIDE 4
static struct usb_trb usb_trb_pool[6 * TRB_STRIDE] __attribute__((aligned(64)));
#define TRB_AT(slot) (&usb_trb_pool[(slot) * TRB_STRIDE])

/*
 * Where the core is allowed to put its events. It must be told the physical
 * address of a buffer of its own: with the ring left pointing wherever the
 * reset left it, the first event the core produces is a write to whatever
 * address that happens to be, which is how the last run of this stack took
 * the phone down.
 */
static uint32_t usb_ev_buf[1024] __attribute__((aligned(64)));  /* 4 KB, 256 events */
static uint32_t usb_ev_last_count;         /* raw GEVNTCOUNT before we ack it */
/* esp132: where the next unread event sits. The ring is 4 KB and the core
 * appends at its own pointer; acking GEVNTCOUNT only means "these bytes are
 * consumed", so software has to walk the buffer itself. */
static uint32_t usb_ev_tail;

/* esp127: a STARTTRANSFER consumes a transfer resource. It is returned when
 * the transfer completes, or when software issues EndTransfer WITH the
 * resource index (DEPCMD PARAM) and CMDIOC, exactly as the vendor driver
 * does. Our old bare ENDTRANSFER never released it, so the next IN
 * transfer was refused with status 1 = NO_RESOURCE. */
static uint8_t usb_trb_dep[6];             /* which endpoint each TRB slot used */
static uint8_t usb_ep_busy[32];
static uint8_t usb_ep_rsc[32];

static uint8_t usb_setup_buf[8] __attribute__((aligned(4)));
static uint8_t usb_ctl_buf[256] __attribute__((aligned(4)));

static int usb_configured;                 /* the host has configured us */
static int usb_out_armed;                  /* the bulk OUT transfer is programmed */
static uint32_t usb_out_len;               /* what came back in it */
static int usb_pending_addr = -1;          /* SET_ADDRESS, applied after the status stage */
static int usb_pending_config;             /* SET_CONFIGURATION, applied after it */
static uint64_t usb_ep0_armed_at;          /* when the setup transfer was armed */
static uint64_t usb_data_timeout;          /* seconds a download may be silent */

/*
 * What physical address does the controller get for this buffer? The core is
 * not under an IOMMU here, so it wants the address as it sits in RAM.
 *
 * The firmware hands us the machine with SCTLR_EL1.M clear: the MMU is OFF and
 * every VA in this program is already its physical address. AT S1E1R does not
 * change that -- it only pretends-translates through a stale TTBR0 and returns
 * a PAR with junk in the top half (0xfffffffc... on this phone). Using that
 * value made the core fetch TRBs from 0xfffffffc0a102xxx and take the machine
 * down at "usb: up". The virtual address is the answer; PAR is diagnostic.
 */
static uint64_t
usb_pa(uint64_t va)
{
	return va;                          /* MMU off: VA == PA, always */
}

/*
 * An endpoint command: the parameters first, then the command itself with
 * its "act" bit, then wait for the core to take it and say what it made of it.
 */
static int
dwc_cmd(int dep, uint32_t cmd, uint32_t p0, uint32_t p1, uint32_t p2)
{
	uint64_t base = USB3_PA + DWC_DEP_BASE(dep);
	uint32_t v, phy, susphy = 0;
	int i;

	/*
	 * Synopsys databook 2.60a 6.3.2.5: an endpoint command must not be
	 * issued while GUSB2PHYCFG.SUSPHY is set -- the vendor driver clears
	 * it around every ep command for exactly this reason. STARTTRANSFER
	 * is the one that makes the core touch the bus, so this is the one
	 * place we cannot leave it set.
	 */
	phy = usb_rd(USB3_PA + DWC_GUSB2PHYCFG);
	if (phy & DWC_GUSB2PHYCFG_SUSPHY) {
		susphy = 1;
		usb_wr(USB3_PA + DWC_GUSB2PHYCFG, phy & ~DWC_GUSB2PHYCFG_SUSPHY);
	}

	usb_wr(base + DWC_DEPCMDPAR0, p0);
	usb_wr(base + DWC_DEPCMDPAR1, p1);
	usb_wr(base + DWC_DEPCMDPAR2, p2);
	if (cmd == DWC_DEPCMD_STARTTRANSFER) {
		print("usb: st par %x %x %x\n", usb_rd(base + DWC_DEPCMDPAR0),
		    usb_rd(base + DWC_DEPCMDPAR1), usb_rd(base + DWC_DEPCMDPAR2));
		/* esp117: st par is the last line on glass, st cmd never appeared.
		 * Split the write/read pair so the next photo says whether the
		 * core hangs on the DEPCMD write itself or on the read-back. */
		print("usb: st prewr\n");
	}
	/* The vendor driver issues STARTTRANSFER as cmd|CMDACT with NO CMDIOC
	 * (dwc3_ep0_start_trans). Adding CMDIOC to a STARTTRANSFER -- and the bit
	 * was even wrong (1<<9 vs the core's 1<<8) -- made the core interpret a
	 * reserved bit. Drop it; CMDIOC belongs only to ENDTRANSFER-style cmds. */
	usb_wr(base + DWC_DEPCMD_REG, cmd | DWC_DEPCMD_CMDACT);
	if (cmd == DWC_DEPCMD_STARTTRANSFER) {
		print("usb: st cmd %x\n", usb_rd(base + DWC_DEPCMD_REG));
	}
	for (i = 0; i < 20000; i++) {
		v = usb_rd(base + DWC_DEPCMD_REG);
		if (cmd == DWC_DEPCMD_STARTTRANSFER && (i % 500) == 0) {
			print("usb: st spin %d v%x\n", i, v);
		}
		if (!(v & DWC_DEPCMD_CMDACT)) {
			if (cmd == DWC_DEPCMD_STARTTRANSFER) {
				print("usb: st done %d v%x\n", i, v);
			}
			if (susphy) {
				usb_wr(USB3_PA + DWC_GUSB2PHYCFG, phy);
			}
			return (int)DWC_DEPCMD_STATUS(v);
		}
		/* A bus fault from the core's DMA shows up here as an SError. If
		 * CMDACT never clears because the core faulted fetching the TRB,
		 * don't spin 20000 times (which can feed the watchdog); bail out
		 * and let the caller print the SError syndrome. */
		if (usb_serr_count) {
			if (susphy) {
				usb_wr(USB3_PA + DWC_GUSB2PHYCFG, phy);
			}
			return -2;
		}
	}
	if (susphy) {
		usb_wr(USB3_PA + DWC_GUSB2PHYCFG, phy);
	}
	return -1;
}

static uint64_t
usb_trb_pa(int slot)
{
	return usb_pa((uint64_t)(uintptr_t)TRB_AT(slot));
}

/*
 * A transfer request block. The core reads it out of memory, so it has to be
 * in RAM before it is started.
 */
static void
usb_trb_prep(int slot, uint64_t buf_pa, uint32_t len, uint32_t ctrl)
{
	struct usb_trb *t = TRB_AT(slot);

	t->bpl = (uint32_t)buf_pa;
	t->bph = (uint32_t)(buf_pa >> 32);
	t->size = len;
	t->ctrl = ctrl | DWC_TRB_CTRL_HWO | DWC_TRB_CTRL_ISP_IMI | DWC_TRB_CTRL_IOC | DWC_TRB_CTRL_LST;
	clean_dcache((uint64_t)(uintptr_t)t, (uint64_t)(uintptr_t)t + sizeof(*t));
}

static void
usb_trb_start(int dep, int slot)
{
	uint64_t pa = usb_trb_pa(slot);
	int st;

	st = dwc_cmd(dep, DWC_DEPCMD_STARTTRANSFER, (uint32_t)(pa >> 32), (uint32_t)pa, 0);
	/* esp122: dwc_cmd now returns DEPCMD status bits12-15. Kernel treats
	 * 0 as success, 1 as DEPEVT_TRANSFER_NO_RESOURCE, 2 as BUS_EXPIRY.
	 * Every photo 116..121 showed DEPCMD readback 1e1006 -> status 1, but
	 * the value was thrown away. Put it on the glass so this run says for
	 * certain whether STARTTRANSFER is being refused. */
	if (slot < 6) {
		usb_trb_dep[slot] = (uint8_t)dep;
	}
	if (st == 0 && dep < 32) {
		uint32_t cmdv = usb_rd(USB3_PA + DWC_DEP_BASE(dep) + DWC_DEPCMD_REG);
		usb_ep_busy[dep] = 1;
		usb_ep_rsc[dep] = (uint8_t)DWC_DEPCMD_GET_RSC_IDX(cmdv);
	}
	if (dep == EP0_OUT || dep == EP0_IN) {
		print("usb: st ret dep%d %d rsc%x gint %x dsts %x depsts %x\n", dep,
		    st, usb_ep_rsc[dep], usb_rd(USB3_PA + DWC_GINTSTS),
		    usb_rd(USB3_PA + DWC_DSTS),
		    usb_rd(USB3_PA + DWC_DEP_BASE(dep) + 0x10));
	}
}

/* The core cleared HWO: the transfer is over and its resource is back. */
static void
usb_ep_release(int slot)
{
	int dep = slot < 6 ? usb_trb_dep[slot] : -1;

	if (dep >= 0 && dep < 32) {
		usb_ep_busy[dep] = 0;
		usb_ep_rsc[dep] = 0;
	}
}

/*
 * Has the core finished with this TRB? It clears HWO when it is done. The
 * core writes it behind our back, so the line has to be taken out of the
 * cache before it is read -- but only now and then, since the invalidation
 * is the expensive part.
 */
static int
usb_trb_done(int slot, uint32_t *len)
{
	struct usb_trb *t = TRB_AT(slot);

	invalidate_dcache((uint64_t)(uintptr_t)t, (uint64_t)(uintptr_t)t + sizeof(*t));
	if (t->ctrl & DWC_TRB_CTRL_HWO) {
		return 0;
	}
	usb_ep_release(slot);
	if (len) {
		*len = t->size & 0xffffffu;
	}
	return 1;
}

static int
usb_trb_wait(int slot, uint32_t *len, uint64_t timeout)
{
	struct usb_trb *t = TRB_AT(slot);
	uint64_t began = READ_SYSREG(CNTVCT_EL0);
	int n = 0;

	for (;;) {
		if ((n++ & 7) == 0) {
			invalidate_dcache((uint64_t)(uintptr_t)t, (uint64_t)(uintptr_t)t + sizeof(*t));
		}
		if (!(t->ctrl & DWC_TRB_CTRL_HWO)) {
			uint32_t evcount;

			usb_ep_release(slot);
			if (len) {
				*len = t->size & 0xffffffu;
			}
			/* Every completed TRB leaves an event in the ring. Acknowledge
			 * it here, the one place all transfers pass through, so a long
			 * fastboot session cannot fill the ring and stall the endpoints. */
			evcount = usb_rd(USB3_PA + DWC_GEVNTCOUNT) & 0xffffu;
			if (evcount) {
				usb_wr(USB3_PA + DWC_GEVNTCOUNT, evcount);
			}
			return 1;
		}
		if (READ_SYSREG(CNTVCT_EL0) - began > timeout) {
			return -1;
		}
	}
}

/* One endpoint: give it a transfer resource, describe it, and switch it on. */
static int
dwc_ep_config(int dep, uint32_t type, uint32_t mps, int fifo)
{
	uint32_t p0 = DWC_DEPCFG_EP_TYPE(type) | DWC_DEPCFG_MPS(mps);
	uint32_t p1 = DWC_DEPCFG_XFER_COMPLETE_EN | DWC_DEPCFG_EP_NUMBER(dep);
	int cs;

	if (type == DWC_DEPCFG_TYPE_CONTROL) {
		p1 |= DWC_DEPCFG_XFER_NOT_READY_EN;
	} else {
		p1 |= DWC_DEPCFG_XFER_IN_PROGRESS_EN;
	}
	if (fifo >= 0) {
		p0 |= DWC_DEPCFG_FIFO_NUMBER(fifo);
	}
	cs = dwc_cmd(dep, DWC_DEPCMD_SETEPCONFIG, p0, p1, 0);
	return cs;
}

/*
 * esp123: the vendor driver's dwc3_gadget_start_config() gives EVERY physical
 * endpoint a transfer resource right after DEPSTARTCFG, then configures each
 * endpoint separately. We used to allocate only for EP0 inside dwc_ep_init()
 * and threw the command status away. esp120..122 proved STARTTRANSFER is
 * refused with DEPEVT_TRANSFER_NO_RESOURCE (st ret 1) every single time -- the
 * endpoint has no resource to run the TRB. Allocate the whole pool up front,
 * exactly like the kernel, and print what the core said.
 */
static void
dwc_res_alloc_all(void)
{
	int i, ok = 0, bad = 0, firstbad = -1, firstst = 0;

	for (i = 0; i < 32; i++) {
		int st = dwc_cmd(i, DWC_DEPCMD_SETTRANSFRES, 1, 0, 0);
		if (st == 0) {
			ok++;
		} else {
			bad++;
			if (firstbad < 0) {
				firstbad = i;
				firstst = st;
			}
		}
	}
	print("usb: res alloc ok%d bad%d first %d/%d\n", ok, bad,
	    firstbad, firstst);
}

static void
dwc_ep_init(int dep, uint32_t type, uint32_t mps, int fifo)
{
	int cs;

	/* Resource already granted by dwc_res_alloc_all(), as in the kernel. */
	cs = dwc_ep_config(dep, type, mps, fifo);
	print("usb: cfg ep%d cs%d\n", dep, cs);
	usb_wr(USB3_PA + DWC_DALEPENA, usb_rd(USB3_PA + DWC_DALEPENA) | (1u << dep));
}

/* The two bulk endpoints, once the host has asked for them. */
static void
usb_bulk_config(void)
{
	dwc_ep_init(EP1_OUT, DWC_DEPCFG_TYPE_BULK, USB_MPS, -1);
	dwc_ep_init(EP1_IN, DWC_DEPCFG_TYPE_BULK, USB_MPS, 1);
}

/*
 * Arm the control endpoint for the next setup packet. The buffer is filled
 * with a marker first: if the transfer ends and the marker is still there,
 * the core dropped it (a reset on the cable), and there was no setup.
 */
static void
usb_ep0_arm(void)
{
	memset(usb_setup_buf, 0xaa, sizeof(usb_setup_buf));
	/* esp125: the core writes the eight SETUP bytes by DMA. The 0xaa marker
	 * above was never pushed out to RAM, so the dirty cache line can hide
	 * (or overwrite) what the core put there; we then see aa aa and call it
	 * "dropped" even when GET_DESCRIPTOR arrived. Clean the buffer exactly
	 * like usb_ctl_buf is cleaned before an IN transfer. */
	clean_dcache((uint64_t)(uintptr_t)usb_setup_buf,
	    (uint64_t)(uintptr_t)usb_setup_buf + sizeof(usb_setup_buf));
	print("usb: arm a\n");
	usb_trb_prep(TRB_EP0_SETUP, usb_pa((uint64_t)(uintptr_t)usb_setup_buf), 8,
	    DWC_TRBCTL_CONTROL_SETUP);
	{
		struct usb_trb *t = TRB_AT(TRB_EP0_SETUP);

		print("usb: arm b trb %x %x %x %x pa%x\n", t->bpl, t->bph,
		    t->size, t->ctrl, (uint32_t)usb_trb_pa(TRB_EP0_SETUP));
	}
	usb_trb_start(EP0_OUT, TRB_EP0_SETUP);
	print("usb: arm c serr %x esr %x flt %x\n", (uint32_t)usb_serr_count,
	    (uint32_t)usb_serr_esr, usb_flt_count);
	usb_ep0_armed_at = READ_SYSREG(CNTVCT_EL0);
}

static const uint8_t *
usb_descriptor(uint32_t type, uint32_t num, uint32_t *len)
{
	switch (type) {
	case 1:
		*len = sizeof(usb_dev_desc);
		return usb_dev_desc;
	case 2:
		*len = sizeof(usb_cfg_desc);
		return usb_cfg_desc;
	case 3:
		switch (num) {
		case 0:
			*len = sizeof(usb_str0);
			return usb_str0;
		case 1:
			*len = sizeof(usb_str_mfr);
			return usb_str_mfr;
		case 2:
			*len = sizeof(usb_str_prod);
			return usb_str_prod;
		case 3:
			*len = sizeof(usb_str_serial);
			return usb_str_serial;
		case 4:
			*len = sizeof(usb_str_iface);
			return usb_str_iface;
		}
		break;
	case 6:
		*len = sizeof(usb_qualifier);
		return usb_qualifier;
	}
	return NULL;
}

/*
 * esp132: take one 4-byte event out of the ring.
 *
 * ev 10 / ev 14 on the glass (GEVNTCOUNT = 16 and 20 bytes) proved the core
 * really does post events, and that nothing in this loader ever looked at
 * them: the main loop only acknowledged the count. The ring is 4 KB and the
 * core keeps its own write pointer, so the bytes have to be walked in order
 * and given back with a write of "how many" to GEVNTCOUNT.
 */
static int
usb_ev_pop(uint32_t *word)
{
	uint32_t n = usb_rd(USB3_PA + DWC_GEVNTCOUNT) & 0xffffu;
	uint64_t line;
	uint32_t w;

	if (!n) {
		return 0;
	}
	line = (uint64_t)(uintptr_t)usb_ev_buf + (usb_ev_tail & ~63u);
	invalidate_dcache(line, line + 64);
	w = usb_ev_buf[usb_ev_tail >> 2];
	usb_ev_tail = (usb_ev_tail + 4) & 0xfffu;
	usb_wr(USB3_PA + DWC_GEVNTCOUNT, 4);
	*word = w;
	return 1;
}

/*
 * A control data or status stage may only be programmed after the core says
 * the phase is ready. The vendor driver does exactly this in
 * dwc3_ep0_xfernotready(): DEPEVT_XFERNOTREADY with status
 * DEPEVT_STATUS_CONTROL_DATA (1) or CONTROL_STATUS (2), and only then
 * dwc3_ep0_start_trans(). Starting the stage anyway is accepted (status 0)
 * but the TRB is never executed and no completion event ever comes -- the
 * "data in timed out" on the glass. Wait for the event, then program it.
 */
static int
usb_ep0_wait_phase(int dep, uint32_t want, uint64_t ticks)
{
	uint64_t until = READ_SYSREG(CNTVCT_EL0) + ticks;
	uint32_t w;

	while (READ_SYSREG(CNTVCT_EL0) < until) {
		while (usb_ev_pop(&w)) {
			uint32_t ep, ev, st;

			if (w & 1u) {           /* device event, not an endpoint */
				continue;
			}
			ep = (w >> 1) & 0x1fu;
			ev = (w >> 6) & 0xfu;
			st = (w >> 12) & 0xfu;
			if (ep == (uint32_t)dep && ev == 3u && st == want) {
				print("usb: nrdy ep%d st%d\n", dep, want);
				return 1;
			}
		}
	}
	print("usb: nrdy timeout ep%d st%d\n", dep, want);
	return 0;
}

/*
 * The status stage of a control transfer.
 *
 * The direction follows the USB rules, which the vendor's own driver spells
 * out in its three_stage_setup flag:
 *
 *   no data stage (wLength == 0)   the device sends a zero length IN packet
 *   data stage IN                   the host answers with a zero length OUT
 *   data stage OUT                  the device answers with a zero length IN
 *
 * The type of the transfer descriptor follows the same flag: a transfer with
 * a data stage is a three stage one and uses CONTROL_STATUS3, a transfer
 * without one uses CONTROL_STATUS2.
 *
 * The core does not take the stage until it has asked for it. It says so in
 * the endpoint command register, which reads "transfer pending" while the
 * core waits for the stage to be programmed; the vendor's driver waits for
 * the same signal (XferNotReady) before it starts the stage.
 */
static void
usb_ep0_status(int stat_ep, uint32_t trb_type)
{
	uint64_t base = USB3_PA + DWC_DEP_BASE(stat_ep);
	uint64_t freq = READ_SYSREG(CNTFRQ_EL0), began = READ_SYSREG(CNTVCT_EL0);
	uint32_t st = DWC_DEPCMD_ST_PENDING;

	for (;;) {
		st = DWC_DEPCMD_STATUS(usb_rd(base + DWC_DEPCMD_REG));
		if (st == DWC_DEPCMD_ST_OK || st == DWC_DEPCMD_ST_PENDING) {
			break;
		}
		if (READ_SYSREG(CNTVCT_EL0) - began > freq / 20) {   /* 50 ms is plenty */
			break;
		}
	}
	print("usb: status ep%d type%x cmd%x\n", stat_ep, trb_type >> 4, st);
	/* esp132: the core announces the status phase with XferNotReady; a TRB
	 * started before that is accepted and then never run. */
	usb_ep0_wait_phase(stat_ep, 2 /* CONTROL_STATUS */, freq / 50);
	usb_trb_prep(TRB_EP0_STAT, usb_pa((uint64_t)(uintptr_t)usb_setup_buf), 0, trb_type);
	usb_trb_start(stat_ep, TRB_EP0_STAT);
	if (usb_trb_wait(TRB_EP0_STAT, NULL, freq / 4) < 0) {
		print("usb: status timed out\n");
		usb_ep_end_active(stat_ep);
	}
}

/*
 * A setup packet. The standard requests a host makes while it enumerates us
 * are all here; anything else is answered with an empty status stage.
 */
static void
usb_ep0_setup(void)
{
	uint8_t *s = usb_setup_buf;
	uint32_t type = s[0], req = s[1];
	uint32_t val = s[2] | (s[3] << 8);
	uint32_t idx = s[4] | (s[5] << 8);
	uint32_t len = s[6] | (s[7] << 8);
	const uint8_t *data = NULL;
	uint32_t dlen = 0;
	int in = (type & 0x80u) != 0;
	int std = (type & 0x60u) == 0;

	print("usb: setup %x %x %x %x %x\n", type, req, val, idx, len);

	if (std && req == 0x06u) {                       /* GET_DESCRIPTOR */
		data = usb_descriptor(val >> 8, val & 0xffu, &dlen);
	} else if (std && req == 0x05u) {                /* SET_ADDRESS */
		usb_pending_addr = (int)val;
	} else if (std && req == 0x09u) {                /* SET_CONFIGURATION */
		if (val != 0) {
			usb_pending_config = 1;
		}
	} else if (std && req == 0x00u) {                /* GET_STATUS */
		usb_ctl_buf[0] = 0;
		usb_ctl_buf[1] = 0;
		data = usb_ctl_buf;
		dlen = 2;
	} else if (std && req == 0x08u) {                /* GET_CONFIGURATION */
		usb_ctl_buf[0] = usb_configured ? 1 : 0;
		data = usb_ctl_buf;
		dlen = 1;
	} else if (std && req == 0x0au) {                /* GET_INTERFACE */
		usb_ctl_buf[0] = 0;
		data = usb_ctl_buf;
		dlen = 1;
	} else if (std && (req == 0x0bu || req == 0x01u || req == 0x03u)) {
		/* SET_INTERFACE, SET_FEATURE, CLEAR_FEATURE: nothing to do */
	} else {
		print("usb: setup %x %x not answered\n", type, req);
	}

	if (len == 0) {
		/* no data stage at all */
		usb_ep0_status(EP0_IN, DWC_TRBCTL_CONTROL_STATUS2);
	} else if (data != NULL && in) {
		if (len < dlen) {
			dlen = len;
		}
		if (data != usb_ctl_buf) {
			memcpy(usb_ctl_buf, data, dlen);
		}
		clean_dcache((uint64_t)(uintptr_t)usb_ctl_buf, (uint64_t)(uintptr_t)usb_ctl_buf + dlen);
		/* esp132: only after the core says the data phase is ready. */
		usb_ep0_wait_phase(EP0_IN, 1 /* CONTROL_DATA */,
		    READ_SYSREG(CNTFRQ_EL0) / 50);
		usb_trb_prep(TRB_EP0_IN, usb_pa((uint64_t)(uintptr_t)usb_ctl_buf), dlen,
		    DWC_TRBCTL_CONTROL_DATA);
		usb_trb_start(EP0_IN, TRB_EP0_IN);
		if (usb_trb_wait(TRB_EP0_IN, NULL, READ_SYSREG(CNTFRQ_EL0)) < 0) {
			print("usb: data in timed out\n");
			usb_ep_end_active(EP0_IN);
		}
		usb_ep0_status(EP0_OUT, DWC_TRBCTL_CONTROL_STATUS3);
	} else if (data != NULL) {
		/* a control OUT with data: take it and say nothing */
		uint32_t want = len > sizeof(usb_ctl_buf) ? (uint32_t)sizeof(usb_ctl_buf) : len;

		usb_ep0_wait_phase(EP0_OUT, 1 /* CONTROL_DATA */,
		    READ_SYSREG(CNTFRQ_EL0) / 50);
		usb_trb_prep(TRB_EP0_OUT, usb_pa((uint64_t)(uintptr_t)usb_ctl_buf), want,
		    DWC_TRBCTL_CONTROL_DATA);
		usb_trb_start(EP0_OUT, TRB_EP0_OUT);
		if (usb_trb_wait(TRB_EP0_OUT, NULL, READ_SYSREG(CNTFRQ_EL0)) < 0) {
			print("usb: data out timed out\n");
			usb_ep_end_active(EP0_OUT);
		}
		usb_ep0_status(EP0_IN, DWC_TRBCTL_CONTROL_STATUS3);
	} else {
		/* the host asked for something we do not have: say nothing */
		usb_ep0_status(EP0_IN, DWC_TRBCTL_CONTROL_STATUS2);
	}

	if (usb_pending_addr >= 0) {
		uint32_t dcfg = usb_rd(USB3_PA + DWC_DCFG);

		usb_wr(USB3_PA + DWC_DCFG, (dcfg & ~0x3f8u) | ((uint32_t)usb_pending_addr << 3));
		print("usb: address %x\n", usb_pending_addr);
		usb_pending_addr = -1;
	}
	if (usb_pending_config) {
		usb_pending_config = 0;
		usb_bulk_config();
		usb_configured = 1;
		print("usb: configured\n");
	}
	usb_ep0_arm();
}

/* Stop an endpoint the way the vendor driver does: EndTransfer with CMDIOC
 * and the resource index from the last STARTTRANSFER. A bare EndTransfer
 * leaves the resource attached to the endpoint, so every later IN transfer
 * is refused with status 1 = NO_RESOURCE. */
static void
usb_ep_end_active(int dep)
{
	uint32_t cmd = DWC_DEPCMD_ENDTRANSFER;

	if (usb_ep_busy[dep]) {
		/* kernel skips only when it has no active transfer at all; on
		 * this core resource index 0 is a valid slot, so always pass it
		 * back with the EndTransfer command. */
		cmd |= DWC_DEPCMD_CMDIOC | DWC_DEPCMD_PARAM(usb_ep_rsc[dep]);
		print("usb: end dep%d rsc%x\n", dep, usb_ep_rsc[dep]);
	}
	dwc_cmd(dep, cmd, 0, 0, 0);
	BS->stall(100);                 /* vendor driver's 100us synchronisation */
	usb_ep_busy[dep] = 0;
	usb_ep_rsc[dep] = 0;
}

/* The port was reset: the address is 0 again and the endpoint is fresh. */
static void
usb_ep0_recover(void)
{
	/* a reset leaves the endpoint busy; the next start would be refused */
	usb_ep_end_active(EP0_OUT);
	usb_ep_end_active(EP0_IN);
	usb_wr(USB3_PA + DWC_DCFG, usb_rd(USB3_PA + DWC_DCFG) & ~0x3f8u);
	/* esp130: do NOT W1C GINTSTS bit1 here. It is a level condition, not
	 * USBRST (which is a device event in the event ring), and writing it
	 * cannot clear it -- esp129 looped "bus reset, re-arm" forever. */
	/* Kernel re-runs start_config (DEPSTARTCFG + resource grants) after a
	 * reset before re-arming EP0. Missing this left EP0 with no resource
	 * after the very first host reset -- st ret 1 forever. */
	dwc_cmd(EP0_OUT, DWC_DEPCMD_DEPSTARTCFG, 0, 0, 0);
	dwc_res_alloc_all();
	dwc_ep_init(EP0_OUT, DWC_DEPCFG_TYPE_CONTROL, USB_EP0_MPS, -1);
	dwc_ep_init(EP0_IN, DWC_DEPCFG_TYPE_CONTROL, USB_EP0_MPS, 0);
	usb_ep0_arm();
}

/* Whatever the host said on the control endpoint, it comes first. */
static void
usb_ep0_service(void)
{
	uint32_t n;

	if (!usb_trb_done(TRB_EP0_SETUP, &n)) {
		/* esp129: once STARTTRANSFER has completed, the core KEEPS the
		 * SETUP TRB armed and waits for the host. A periodic re-arm only
		 * cancels that wait right before the host sends SETUP (that is
		 * what esp128's 20ms retry did, and it wedged DEPCMD at 0x406).
		 * Re-arm only on a real bus reset, plus a slow 2s safety net. */
		static uint64_t usb_last_noans;
		uint64_t freq = READ_SYSREG(CNTFRQ_EL0), now = READ_SYSREG(CNTVCT_EL0);
		uint32_t gint = usb_rd(USB3_PA + DWC_GINTSTS);

		/* esp130: GINTSTS bit1 is NOT USBRST. It stays asserted in
		 * device mode and W1C cannot clear it -- esp129 re-armed on every
		 * pass, so "st done 0 6" was immediately followed by a full
		 * re-init and the core never got to receive SETUP. The kernel learns
		 * about USBRST from a DEVICE event in the event ring, not GINTSTS.
		 * Here a dropped SETUP (HWO clear + aa buffer) is handled below and
		 * a stale TRB is caught by the slow safety net; do NOT touch GINTSTS. */
		if (now - usb_last_noans > freq) {
			struct usb_trb *st = TRB_AT(TRB_EP0_SETUP);
			invalidate_dcache((uint64_t)(uintptr_t)st,
			    (uint64_t)(uintptr_t)st + sizeof(*st));
			invalidate_dcache((uint64_t)(uintptr_t)usb_setup_buf,
			    (uint64_t)(uintptr_t)usb_setup_buf + 8);
			usb_last_noans = now;
			print("usb: ep0 no ans gint %x dsts %x ev %x/%x\n",
			    gint, usb_rd(USB3_PA + DWC_DSTS),
			    usb_ev_last_count,
			    usb_rd(USB3_PA + DWC_GEVNTCOUNT) & 0xffffu);
			print("usb:   trb sz%x ctl%x buf %x %x %x %x\n",
			    st->size, st->ctrl,
			    usb_setup_buf[0], usb_setup_buf[1],
			    usb_setup_buf[2], usb_setup_buf[3]);
		}
		/* esp131: esp125 -- the ONLY build that ever saw a host SETUP
		 * ("setup 80 6 0 0 40") -- re-armed every 250ms. esp128's 20ms
		 * wedged DEPCMD at 0x406; esp129/130's 2s missed the host's SETUP
		 * window entirely (buffer stayed aa aa). Go back to the proven
		 * 250ms cadence now that the bogus GINTSTS-bit1 reset path is gone. */
		if (now - usb_ep0_armed_at > freq / 4) {
			print("usb: ep0 stale, full re-init\n");
			usb_ep0_recover();
		}
		return;
	}
	invalidate_dcache((uint64_t)(uintptr_t)usb_setup_buf, (uint64_t)(uintptr_t)usb_setup_buf + 8);
	if (usb_setup_buf[0] == 0xaa && usb_setup_buf[1] == 0xaa) {
		/* esp125: tell whether the marker really survived in RAM or the
		 * SError/DMA path is still killing every SETUP transfer. */
		print("usb: ep0 dropped raw %x %x %x %x %x %x %x %x serr %llx n%llu\n",
		    usb_setup_buf[0], usb_setup_buf[1], usb_setup_buf[2],
		    usb_setup_buf[3], usb_setup_buf[4], usb_setup_buf[5],
		    usb_setup_buf[6], usb_setup_buf[7],
		    (unsigned long long)usb_serr_esr,
		    (unsigned long long)usb_serr_count);
		usb_ep0_recover();
		return;
	}
	usb_ep0_setup();
}

/*
 * The bulk OUT transfer: one request for a whole chunk. The host writes a
 * command in one short packet, or a download's data in full size pieces; a
 * short packet ends the transfer either way.
 */
static void
usb_arm_out(void)
{
	usb_trb_prep(TRB_EP1_OUT, usb_pa((uint64_t)(uintptr_t)usb_dev_rx_buf), USB_CHUNK_SZ,
	    DWC_TRBCTL_NORMAL);
	usb_trb_start(EP1_OUT, TRB_EP1_OUT);
	usb_out_armed = 1;
}

/*
 * Take what the host sent. Returns the number of bytes, or -1 when the
 * transfer did not come in time.
 */
static int64_t
usb_rx(uint8_t *buf, uint64_t len)
{
	uint64_t freq = READ_SYSREG(CNTFRQ_EL0), began = READ_SYSREG(CNTVCT_EL0);
	uint32_t n;

	for (;;) {
		usb_ep0_service();
		if (!usb_out_armed && usb_configured) {
			usb_arm_out();
		}
		if (usb_out_armed && usb_trb_done(TRB_EP1_OUT, &n)) {
			usb_out_armed = 0;
			if (n > 0 && n <= USB_CHUNK_SZ) {
				invalidate_dcache((uint64_t)(uintptr_t)usb_dev_rx_buf,
				    (uint64_t)(uintptr_t)usb_dev_rx_buf + n);
				if (n > len) {
					n = (uint32_t)len;
				}
				memcpy(buf, usb_dev_rx_buf, n);
				return n;
			}
		}
		if (usb_data_timeout != 0 && READ_SYSREG(CNTVCT_EL0) - began > usb_data_timeout * freq) {
			return -1;
		}
	}
}

/* Send what we have. The host reads it in whole chunks. */
static int64_t
usb_tx(const uint8_t *data, uint64_t len)
{
	uint32_t n = 0;

	if (len > USB_CHUNK_SZ) {
		len = USB_CHUNK_SZ;
	}
	if (data != usb_dev_tx_buf) {
		memcpy(usb_dev_tx_buf, data, len);
	}
	clean_dcache((uint64_t)(uintptr_t)usb_dev_tx_buf, (uint64_t)(uintptr_t)usb_dev_tx_buf + len);
	usb_trb_prep(TRB_EP1_IN, usb_pa((uint64_t)(uintptr_t)usb_dev_tx_buf), (uint32_t)len,
	    DWC_TRBCTL_NORMAL);
	usb_trb_start(EP1_IN, TRB_EP1_IN);
	if (usb_trb_wait(TRB_EP1_IN, &n, 3 * READ_SYSREG(CNTFRQ_EL0)) < 0) {
		return -1;
	}
	return n;
}

/*
 * Power, PHY and core. The order matters: a block without its clock stops
 * the core when it is read, and a stop there looks exactly like a probe
 * that never ran.
 */
static void
usb_hw_up(void)
{
	const uint64_t gcc = 0x00100000ull;
	uint32_t v, qg, qh, qc, i;
	uint32_t fifo_rx, fifo_tx[4], dcfg, gctl, phycfg;
	uint64_t ev_pa;

	/* what the bootloader left: the fifo sizes are the part that must survive */
	fifo_rx = usb_rd(USB3_PA + DWC_GRXFIFOSIZ(0));
	for (i = 0; i < 4; i++) {
		fifo_tx[i] = usb_rd(USB3_PA + DWC_GTXFIFOSIZ(i));
	}
	dcfg = usb_rd(USB3_PA + DWC_DCFG);
	gctl = usb_rd(USB3_PA + DWC_GCTL);
	phycfg = usb_rd(USB3_PA + DWC_GUSB2PHYCFG);
	print("usb: pre fifo %x %x %x %x %x dcfg%x gctl%x phy%x\n", fifo_rx, fifo_tx[0],
	    fifo_tx[1], fifo_tx[2], fifo_tx[3], dcfg, gctl, phycfg);

	/* esp118: the device-stack rewrite (esp109) dropped the power domain
	 * and the ten clock gates that usb_hw_probe() used to bring up. The two
	 * AXI gates matter here: gcc_cfg_noc_usb3_prim_axi carries MMIO and
	 * gcc_aggre_usb3_prim_axi carries the core's DMA to memory. With the
	 * second off, every MMIO read still returns good values (startcfg/cfg/
	 * arm all work) but the instant STARTTRANSFER makes the core fetch a TRB
	 * over AXI, the transaction never completes and the DEPCMD read-back
	 * hangs -- exactly the esp116/117 glass. esp99 proved these are needed. */
	v = usb_rd(gcc + GCC_USB30_GDSC);
	usb_wr(gcc + GCC_USB30_GDSC, v & ~GDSC_SW_COLLAPSE);
	for (i = 0; i < 100 && !(usb_rd(gcc + GCC_USB30_GDSC) & GDSC_PWR_ON); i++) {
		BS->stall(50);
	}
	usb_wr(gcc + GCC_USB30_BCR, 1);
	usb_wr(gcc + GCC_QUSB2_BCR, 1);
	usb_wr(gcc + GCC_AHB2PHY, 1);
	usb_wr(gcc + GCC_USB3_CLKREF, 1);
	usb_wr(gcc + GCC_USB3_CFG_NOC, 1);
	usb_wr(gcc + GCC_USB3_AGGRE_NOC, 1);
	usb_wr(gcc + GCC_USB30_MASTER, 1);
	usb_wr(gcc + GCC_USB30_SLEEP, 1);
	usb_wr(gcc + GCC_USB30_UTMI, 1);
	usb_wr(gcc + GCC_USB3_AUX, 1);
	usb_wr(gcc + GCC_USB3_COM_AUX, 1);
	usb_wr(gcc + GCC_USB3_PIPE, 1);
	BS->stall(2000);
	usb_wr(gcc + GCC_USB30_BCR, 0);
	usb_wr(gcc + GCC_QUSB2_BCR, 0);
	BS->stall(2000);
	print("usb: pwr gdsc%x cfg%x aggr%x\n", usb_rd(gcc + GCC_USB30_GDSC),
	    usb_rd(gcc + GCC_USB3_CFG_NOC), usb_rd(gcc + GCC_USB3_AGGRE_NOC));

	usb_wr(QUSB2_PA + QUSB2_PWR_CTRL1, usb_rd(QUSB2_PA + QUSB2_PWR_CTRL1) | QUSB2_PWR_DOWN);
	for (i = 0; i < sizeof(qusb2_seq) / sizeof(qusb2_seq[0]); i++) {
		usb_wr(QUSB2_PA + qusb2_seq[i][1], qusb2_seq[i][0]);
	}
	usb_wr(QUSB2_PA + 0x198, 0x28);                /* qcom,override-bias-ctrl2 */
	usb_wr(QUSB2_PA + QUSB2_PWR_CTRL1, usb_rd(QUSB2_PA + QUSB2_PWR_CTRL1) & ~QUSB2_PWR_DOWN);
	BS->stall(20000);                       /* the pll needs a few ms to settle */
	usb_wr(QUSB2_PA + 0x280, 4);                   /* mux the pll lock bit onto stat5 */
	v = usb_rd(QUSB2_PA + 0x2a0);
	if (!(v & 1u)) {
		/* no lock: the vendor's own rescue, drive the core pll reset by hand */
		usb_wr(QUSB2_PA + 0xa8, 0x70);         /* rate from reset, reset, reset mux */
		BS->stall(20);
		usb_wr(QUSB2_PA + 0xa8, 0x10);         /* out of reset, rate from reset */
		BS->stall(10000);
		v = usb_rd(QUSB2_PA + 0x2a0);
	}
	print("usb: phy p%x l%x t%x s%x\n", usb_rd(QUSB2_PA + QUSB2_PWR_CTRL1),
	    usb_rd(QUSB2_PA + QUSB2_PLL_STATUS), usb_rd(QUSB2_PA + QUSB2_PORT_TUNE1), v);

	qg = usb_rd(USB3_PA + QSCRATCH_GEN);
	qh = usb_rd(USB3_PA + QSCRATCH_HS);
	qc = usb_rd(USB3_PA + QSCRATCH_CG);
	usb_wr(USB3_PA + QSCRATCH_CG, qc | 0x18u);            /* ram clocks */
	usb_wr(USB3_PA + QSCRATCH_HS, qh | (1u << 20));       /* vbus valid */
	usb_wr(USB3_PA + QSCRATCH_GEN, qg | (1u << 8));       /* utmi clock off */
	BS->stall(10);
	qg = usb_rd(USB3_PA + QSCRATCH_GEN);
	usb_wr(USB3_PA + QSCRATCH_GEN, qg | 1u | (1u << 3));  /* take it from the usb2 phy */
	BS->stall(10);
	qg = usb_rd(USB3_PA + QSCRATCH_GEN);
	usb_wr(USB3_PA + QSCRATCH_GEN, qg & ~(1u << 8));      /* and back on */
	BS->stall(10);
	print("usb: q %x %x %x\n", usb_rd(USB3_PA + QSCRATCH_GEN),
	    usb_rd(USB3_PA + QSCRATCH_HS), usb_rd(USB3_PA + QSCRATCH_CG));

	usb_wr(USB3_PA + DWC_DCTL, 1u << 30);                 /* device soft reset */
	for (i = 0; i < 400 && (usb_rd(USB3_PA + DWC_DCTL) & (1u << 30)); i++) {
		BS->stall(50);
	}

	/* the fifo sizes the bootloader had: the core's own reset does not keep them */
	usb_wr(USB3_PA + DWC_GRXFIFOSIZ(0), fifo_rx);
	for (i = 0; i < 4; i++) {
		usb_wr(USB3_PA + DWC_GTXFIFOSIZ(i), fifo_tx[i]);
	}

	v = gctl & ~(3u << 12);
	v |= DWC_GCTL_PRTCAP_DEVICE | 1u;             /* device mode, no clock gating */
	usb_wr(USB3_PA + DWC_GCTL, v);
	v = phycfg & ~(1u << 31);                      /* the phy out of reset */
	v &= ~(1u << 6);                               /* never suspend it */
	v &= ~(1u << 4);                               /* utmi, not ulpi */
	usb_wr(USB3_PA + DWC_GUSB2PHYCFG, v);
	usb_wr(USB3_PA + DWC_DCFG, dcfg & ~0x3f8u);   /* high speed, address 0 */
	usb_wr(USB3_PA + DWC_GINTMSK, 0);
	/* esp124: the vendor driver dwc3_gadget_start() enables the device
	 * events (USBRST/CONNECTDONE/DISCONNECT/CMDCMPLT/...). With DEVTEN=0 the
	 * core never posts Setup/Reset/Connect events into the ring, so a
	 * polling stack that only watches the TRB HWO bit can miss the host
	 * entirely. GINTMSK stays 0 (no IRQ), so this only feeds the ring. */
	usb_wr(USB3_PA + DWC_DEVTEN, 0x1e17u);
	/*
	 * The event ring. The core writes an event for every transfer it
	 * finishes, and the ring it writes into is the one GEVNTADR points at.
	 * Left alone after the reset, that address is whatever the reset left,
	 * and the first event is a write to it -- which is how the last run of
	 * this stack took the phone down. So the core gets a ring of its own,
	 * named by its physical address, with the interrupts masked.
	 */
	ev_pa = usb_pa((uint64_t)(uintptr_t)usb_ev_buf);
	usb_wr(USB3_PA + DWC_GEVNTADRLO, (uint32_t)ev_pa);
	usb_wr(USB3_PA + DWC_GEVNTADRHI, (uint32_t)(ev_pa >> 32));
	/* esp121: the event ring was disabled in esp117 because every earlier
	 * build died on the core's first event write. That death was the USB DMA
	 * SMMU fault (no stream 0x740 mapping), NOT the ring itself -- esp120
	 * proved it by fixing the SMR/S2CR mapping and getting STARTTRANSFER to
	 * complete. But a control TRB armed with IOC (ctrl c23) is only completed
	 * by the core writing a transfer event; with the ring off the core cannot
	 * post it, HWO stays set, and EP0 loops "no answer" forever (esp120).
	 * The vendor driver runs with a live ring (dwc3_event_buffers_setup:
	 * GEVNTSIZ = SIZE(length)), so give it the real 4 KB ring back. INTMASK
	 * keeps it interrupt-free; completion is still polled from HWO. */
	usb_wr(USB3_PA + DWC_GEVNTSIZ, 0x80000000u | 4096u);
	usb_wr(USB3_PA + DWC_GEVNTCOUNT, 0);
	usb_wr(USB3_PA + DWC_GINTSTS, 0xffffffffu);
	/* Do NOT run the core yet. The vendor driver configures EP0 and arms the
	 * setup TRB first, and only then sets DCTL.RUN to raise the pull-up --
	 * see dwc3_gadget_run_stop(): event setup -> __dwc3_gadget_start()
	 * (DEPSTARTCFG, DEPCFG, ep0_out_start) -> RUN. Raising it here let the
	 * host start talking to an endpoint that was not configured yet. */
	BS->stall(500000);
	print("usb: hw c%x s%x i%x d%x ev%x\n", usb_rd(USB3_PA + DWC_DCTL),
	    usb_rd(USB3_PA + DWC_DSTS), usb_rd(USB3_PA + DWC_GINTSTS),
	    usb_rd(USB3_PA + DWC_DALEPENA), usb_rd(USB3_PA + DWC_GEVNTSIZ));
}

/*
 * Bring the device up and let the host enumerate it. The stock fastboot tool
 * resets the port, asks for the descriptors, sets an address and a
 * configuration -- and then the wire is ours.
 *
 * esp133: parked, on the request that the GPU work come first. The stack below
 * reached SET_ADDRESS (esp131: "setup 00 05 01 00 00", EP0_IN accepted with a
 * transfer resource) but the control-IN data stage never completed; the state
 * and the next three things to try are written down in HANDOFF.md, "USB 自调试"
 * section. With this at 0 the loader keeps the payload's `usb` entry, prints one
 * line saying so, and goes straight to run_kernel() -- i.e. exactly what a boot
 * without the entry did. Set it to 1 to resume the bring-up where it stopped.
 */
#define USB_BRINGUP 0

static int
usb_dev_start(void)
{
#if !USB_BRINGUP
	print("usb: bring-up parked (USB_BRINGUP=0)\n");
	return 0;
#else
	uint64_t vbar;
	uint32_t i;

	usb_guard_install(&vbar);
	print("usb: guard on\n");

	/*
	 * What the core is given for each buffer is its physical address, so
	 * the translation has to be the right one. Say what it came out as:
	 * a virtual address here would be a write into the middle of RAM.
	 */
	print("usb: va %x pa %x par %x\n", (uint64_t)(uintptr_t)usb_dev_rx_buf,
	    usb_pa((uint64_t)(uintptr_t)usb_dev_rx_buf),
	    translate_va((uint64_t)(uintptr_t)usb_dev_rx_buf));
	print("usb: trb pa %x, ev pa %x\n", usb_pa((uint64_t)(uintptr_t)TRB_AT(0)),
	    usb_pa((uint64_t)(uintptr_t)usb_ev_buf));

	/* Make the core's DMA see plain physical addresses. esp118 showed the
	 * power/AXI gates are fine (gdsc 182220000 cfg1 aggr1) yet STARTTRANSFER
	 * still hangs, and the old SMMU write was a no-op: it used 0x740 as an
	 * S2CR index (0x4600, past the 128 real groups -> ffffffff) and wrote
	 * TYPE=2 which is FAULT, not BYPASS. Do it properly now:
	 *   a) print scr0, then set CLIENTPD (global bypass) and clear USFCFG
	 *      (bit10: fault unmatched streams); if the register is secure the
	 *      read-back will show no change and we rely on (b).
	 *   b) scan the 128 SMRn for a valid match on stream 0x740, and program
	 *      that entry's S2CRn to TYPE=BYPASS (1). This is what Linux does
	 *      for qcom,smmu-s1-bypass. Print the index so the photo tells us
	 *      whether ABL left a stream mapping for USB at all. */
	{
		uint32_t sc0 = usb_rd(APPS_SMMU_PA + ARM_SMMU_SCR0);
		int n, hit = -1, free = -1;

		print("usb: smmu sc0 %x\n", sc0);
		/* esp120: NEVER write SCR0. esp119 wrote CLIENTPD/USFCFG here,
		 * read-back never changed (2d0406 -> 2d0406) and the phone then
		 * reset: on this SoC the global SCR0 sits in the secure alias and
		 * a non-secure EL1 store raises SError -> EL3 -> reboot. The
		 * inner kernel only writes sCR0 because it runs with the matching
		 * secure-config option; we do not. Build the per-stream mapping
		 * instead: SMR/S2CR are the non-secure client config the kernel's
		 * arm-smmu driver programs for qcom,smmu-s1-bypass. */

		for (n = 0; n < 128; n++) {
			uint64_t smr = APPS_SMMU_PA + ARM_SMMU_SMR +
			    (uint64_t)ARM_SMMU_SMR_STRIDE * n;
			uint32_t v = usb_rd(smr);
			if ((v & ARM_SMMU_SMR_VALID) &&
			    ((v & ARM_SMMU_SMR_ID) == USB_SMMU_STREAM))
				hit = n;
			if (v == 0 && free < 0)
				free = n;
		}
		print("usb: smmr740 hit %d free %d\n", hit, free);

		if (hit < 0)
			hit = free;               /* no mapping left by ABL: make one */
		if (hit >= 0) {
			uint64_t smr = APPS_SMMU_PA + ARM_SMMU_SMR +
			    (uint64_t)ARM_SMMU_SMR_STRIDE * hit;
			uint64_t s2cr = APPS_SMMU_PA + ARM_SMMU_S2CR +
			    (uint64_t)ARM_SMMU_S2CR_STRIDE * hit;
			uint32_t smrv = usb_rd(smr), s2 = usb_rd(s2cr);

			print("usb: smmu[%d] bef smr%x s2cr%x\n", hit, smrv, s2);
			if (!(smrv & ARM_SMMU_SMR_VALID))
				usb_wr(smr, ARM_SMMU_SMR_VALID | USB_SMMU_STREAM);
			usb_wr(s2cr, (s2 & ~0x3u) | ARM_SMMU_S2CR_TYPE_BYPASS);
			print("usb: smmu[%d] aft smr%x s2cr%x\n", hit,
			    usb_rd(smr), usb_rd(s2cr));
		}
	}

	usb_hw_up();

	/* Configure EP0 and arm its setup TRB BEFORE running the core. This is
	 * the vendor driver's order; the return status of each command is put on
	 * the glass so the next photo says exactly where it stops. */
	i = (uint32_t)dwc_cmd(EP0_OUT, DWC_DEPCMD_DEPSTARTCFG, 0, 0, 0);
	print("usb: startcfg %d\n", i);
	dwc_res_alloc_all();
	dwc_ep_init(EP0_OUT, DWC_DEPCFG_TYPE_CONTROL, USB_EP0_MPS, -1);
	dwc_ep_init(EP0_IN, DWC_DEPCFG_TYPE_CONTROL, USB_EP0_MPS, 0);
	usb_ep0_arm();
	print("usb: ep0 armed\n");
	/* esp132: an IN endpoint can only send what its TX fifo holds. Say what
	 * the bootloader left: depth 0 would accept STARTTRANSFER and then
	 * never move a byte, which is exactly the "data in timed out" glass. */
	print("usb: fifo tx0 %x rx0 %x\n",
	    usb_rd(USB3_PA + DWC_GTXFIFOSIZ(0)),
	    usb_rd(USB3_PA + DWC_GRXFIFOSIZ(0)));

	/* Now, and only now, raise the pull-up. The core starts receiving the
	 * setup packets the host sends into the TRB we just armed. */
	usb_wr(USB3_PA + DWC_DCTL, usb_rd(USB3_PA + DWC_DCTL) | (1u << 31));
	BS->stall(500000);
	print("usb: up c%x s%x i%x d%x ev%x\n", usb_rd(USB3_PA + DWC_DCTL),
	    usb_rd(USB3_PA + DWC_DSTS), usb_rd(USB3_PA + DWC_GINTSTS),
	    usb_rd(USB3_PA + DWC_DALEPENA), usb_rd(USB3_PA + DWC_GEVNTSIZ));

	for (i = 0; i < 400; i++) {
		uint32_t evcount;

		BS->stall(50000);               /* fifty milliseconds a turn */
		/* esp132: walk the ring, decode what the core posted and give the
		 * bytes back. The stages themselves wait for XferNotReady where
		 * they are started; here the events only have to be consumed so
		 * the ring cannot fill and stall TRBs. */
		evcount = usb_rd(USB3_PA + DWC_GEVNTCOUNT) & 0xffffu;
		usb_ev_last_count = evcount;       /* esp124: remember BEFORE ack */
		if (evcount) {
			static int ev_dumped;
			if (!ev_dumped) {
				static const char *dev_ev[] = {
				    "Disconn", "USBRst", "ConnectDone", "ULStChng",
				    "WkUp", "rsvd5", "EOPF", "SOF", "rsvd8",
				    "ErraticErr", "CmdCmplt", "EvntOvf", "VndrTst"
				};
				static const char *ep_ev[] = {
				    "rsvd0", "XferCmplt", "XferInProg", "XferNotRdy",
				    "RxTxFIFO", "rsvd5", "StreamEvt", "EPCmdCmplt"
				};
				int k;
				uint32_t w;

				print("usb: EV n%x\n", evcount);
				/* Each DWC3 event is one 32-bit word. Decode the first
				 * four the way dwc3_process_event_entry() does:
				 * bit0 is_devspec -> device event, else endpoint event,
				 * whose status sits in bits 12-15. */
				for (k = 0; k < 4 && usb_ev_pop(&w); k++) {
					uint32_t ep = (w >> 1) & 0x1fu;
					uint32_t ty = (w >> 6) & 0xfu;
					uint32_t st = (w >> 12) & 0xfu;

					if (w & 1u) {
						uint32_t dty = (w >> 8) & 0xfu;
						print("usb:  E%d DEV %s(%d) info%x\n", k,
						    dty < 13 ? dev_ev[dty] : "?", dty,
						    (w >> 16) & 0x1ffu);
					} else {
						print("usb:  E%d EP%d %s(%d) st%x\n", k,
						    ep, ty < 8 ? ep_ev[ty] : "?", ty, st);
					}
				}
				ev_dumped = 1;
			}
			{
				uint32_t w;

				while (usb_ev_pop(&w)) {
					/* consumed */
				}
			}
		}
		usb_ep0_service();
		if (usb_configured) {
			break;
		}
	}
	print("usb: configured %u, gint %x\n", usb_configured, usb_rd(USB3_PA + DWC_GINTSTS));

	usb_guard_restore(vbar);
	return usb_configured;
#endif
}

static void
fb_reply(const char *code, const char *text)
{
	uint32_t n = 0;

	/* the host reads its answers in whole 64 byte pieces */
	memset(usb_tx_buf, 0, 64);
	for (; *code && n < 63; code++) {
		usb_tx_buf[n++] = (uint8_t)*code;
	}
	for (; *text && n < 63; text++) {
		usb_tx_buf[n++] = (uint8_t)*text;
	}
	usb_tx(usb_tx_buf, 64);
}

static void
fb_reply_data(uint64_t len)
{
	char msg[13] = "DATA00000000";
	for (int i = 0; i < 8; i++) {
		msg[4 + i] = "0123456789abcdef"[(len >> (28 - 4 * i)) & 0xf];
	}
	memset(usb_tx_buf, 0, 64);
	memcpy(usb_tx_buf, msg, 12);
	usb_tx(usb_tx_buf, 64);
}

/*
 * Reading flash out to the host with no Android and no recovery. "oem stagedump" names a range --
 * a GPT partition by name, the raw unit that holds the GPT ("unit0"), or that unit's two table
 * copies ("gpt-head", "gpt-tail", the files tools/userdata-carve.py takes) -- and
 * "fastboot get_staged FILE" fetches it. Only read_blocks is called: nothing is written.
 */

static int
str_is(const char *a, const char *b)
{
	while (*a && *a == *b) {
		a++;
		b++;
	}
	return *a == 0 && *b == 0;
}

/* the next space-separated token, copied (cut to size) into out; returns where it ends */
static const char *
next_token(const char *c, char *out, unsigned size)
{
	unsigned n = 0;

	while (*c == ' ') {
		c++;
	}
	while (*c != 0 && *c != ' ') {
		if (n + 1 < size) {
			out[n++] = *c;
		}
		c++;
	}
	out[n] = 0;
	while (*c == ' ') {
		c++;
	}
	return c;
}

/* a GPT partition by name, the way find_log_partition finds logdump */
static efi_block_io *
find_partition(const char *want)
{
	static const efi_guid part_guid = EFI_PARTITION_INFO_GUID;
	static const efi_guid blk_guid = EFI_BLOCK_IO_GUID;
	efi_handle *handles;
	uint64_t count;

	if (EFI_ERROR(BS->locate_handle_buffer(ByProtocol, &part_guid, NULL, &count, &handles))) {
		return NULL;
	}
	for (uint64_t i = 0; i < count; i++) {
		efi_partition_info *info;
		efi_block_io *bio;
		int match = 1;

		if (EFI_ERROR(BS->handle_protocol(handles[i], &part_guid, (void **)&info)) || info->type != 2) {
			continue;
		}
		for (unsigned k = 0;; k++) {
			if (k >= sizeof(info->name) / sizeof(info->name[0])) {
				match = 0;      /* a name longer than the field's is not this partition */
				break;
			}
			if (want[k] == 0) {
				match = info->name[k] == 0;
				break;
			}
			if (info->name[k] != (char16)(unsigned char)want[k]) {
				match = 0;
				break;
			}
		}
		if (match && !EFI_ERROR(BS->handle_protocol(handles[i], &blk_guid, (void **)&bio))) {
			BS->free_pool(handles);
			return bio;
		}
	}
	BS->free_pool(handles);
	return NULL;
}

/* the raw logical unit with the most blocks: on the phone that is LUN 0, whose GPT has userdata */
static efi_block_io *
find_big_unit(void)
{
	static const efi_guid blk_guid = EFI_BLOCK_IO_GUID;
	efi_handle *handles;
	uint64_t count, best = 0;
	efi_block_io *best_bio = NULL;

	if (EFI_ERROR(BS->locate_handle_buffer(ByProtocol, &blk_guid, NULL, &count, &handles))) {
		return NULL;
	}
	for (uint64_t i = 0; i < count; i++) {
		efi_block_io *bio;

		if (EFI_ERROR(BS->handle_protocol(handles[i], &blk_guid, (void **)&bio)) || bio->media->logical) {
			continue;
		}
		if (bio->media->last_block + 1 > best) {
			best = bio->media->last_block + 1;
			best_bio = bio;
		}
	}
	BS->free_pool(handles);
	return best_bio;
}

static void
stage_from_flash(const char *spec)
{
	char name[40], tok[40];
	const char *rest = next_token(spec, name, sizeof(name));
	efi_block_io *bio;
	uint64_t bs, blocks, block, count;

	if (name[0] == 0) {
		fb_reply("FAIL", "oem stagedump gpt-head|gpt-tail|<partition> <block> <count>");
		return;
	}
	if (str_is(name, "gpt-head") || str_is(name, "gpt-tail") || str_is(name, "unit0")) {
		bio = find_big_unit();
		if (bio == NULL) {
			fb_reply("FAIL", "no raw unit");
			return;
		}
		blocks = bio->media->last_block + 1;
		if (str_is(name, "gpt-head")) {
			block = 0;
			count = blocks < 8 ? blocks : 8;
		} else if (str_is(name, "gpt-tail")) {
			block = blocks > 8 ? blocks - 8 : 0;
			count = blocks < 8 ? blocks : 8;
		} else {
			rest = next_token(rest, tok, sizeof(tok));
			block = parse_number(tok, 10);
			rest = next_token(rest, tok, sizeof(tok));
			count = parse_number(tok, 10);
		}
	} else {
		bio = find_partition(name);
		if (bio == NULL) {
			fb_reply("FAIL", "no such partition");
			return;
		}
		blocks = bio->media->last_block + 1;
		rest = next_token(rest, tok, sizeof(tok));
		block = parse_number(tok, 10);
		rest = next_token(rest, tok, sizeof(tok));
		count = parse_number(tok, 10);
	}
	bs = bio->media->block_size;
	if (bs == 0 || bs > sizeof(ufs_buffer)) {
		fb_reply("FAIL", "block size");
		return;
	}
	if (block >= blocks) {
		fb_reply("FAIL", "block past the end");
		return;
	}
	if (count == 0) {
		count = blocks - block;                 /* "0": the rest of the partition */
	}
	if (count > blocks - block) {
		fb_reply("FAIL", "past the end");
		return;
	}
	if (count > 0x40000000ULL / bs) {
		fb_reply("FAIL", "too large");
		return;
	}
	staged_bio = bio;
	staged_lba = block;
	staged_len = count * bs;
	print("stage: %s block %d, %d blocks of %d (%d bytes)\n", name, block, count, bs, staged_len);
	fb_reply("OKAY", "");
}

static int
starts_with(const char *s, const char *prefix)
{
	while (*prefix) {
		if (*s++ != *prefix++) {
			return 0;
		}
	}
	return 1;
}

/*
 * One command from the host. While a kernel runs on another core (running_live) only what does
 * not disturb it: questions, the screen, the log so far, and "oem stop".
 */
static void
fb_command(char *cmd)
{
	/* a kernel runs on another core, with a live block or without one (running_live alone is NULL without) */
	int busy = run_active;

	{
		if (busy && (starts_with(cmd, "oem ramdisk") || starts_with(cmd, "download:") || starts_with(cmd, "oem run") ||
		    starts_with(cmd, "oem selftest") || starts_with(cmd, "oem hang") || starts_with(cmd, "oem recording") ||
		    starts_with(cmd, "oem sound") || starts_with(cmd, "oem clearscreen") || starts_with(cmd, "oem memmap") ||
		    starts_with(cmd, "oem stagedump") || starts_with(cmd, "oem ufs"))) {
			fb_reply("FAIL", "a kernel is running (oem stop ends it)");
		} else if (starts_with(cmd, "oem stop")) {
			/* the kernel looks at this once a second and comes back as it does when its time is up */
			if (busy && running_live != NULL) {
				((struct kernel_live *)(uintptr_t)running_live)->stop = 1;
			}
			fb_reply("OKAY", "");
		} else if (starts_with(cmd, "getvar:")) {
			const char *var = cmd + 7;
			if (str_eq(var, "product")) {
				fb_reply("OKAY", "xnuloader");
			} else if (str_eq(var, "version")) {
				fb_reply("OKAY", "0.5");
			} else if (str_eq(var, "max-download-size")) {
				fb_reply("OKAY", download_to_ramdisk ? "0xffffffff" : "0x03f00000");
			} else if (str_eq(var, "result")) {
				fb_reply("OKAY", last_result);
			} else if (str_eq(var, "screen") && SCREEN.base != 0) {
				/* width height bytes-per-row */
				uint32_t mark = log_len;
				print("%d %d %d", (uint64_t)SCREEN.width, (uint64_t)SCREEN.height, (uint64_t)SCREEN.stride);
				log_buf[log_len] = 0;
				fb_reply("OKAY", log_buf + mark);
				log_len = mark;
			} else {
				fb_reply("OKAY", "");
			}
		} else if (starts_with(cmd, "oem ramdisk")) {
			/* "oem ramdisk": the next download is a root image for the resident area; "oem ramdisk none" drops it */
			struct payload_info pi;

			if (starts_with(cmd, "oem ramdisk none")) {
				resident_rd_size = 0;
				/* (an "oem ramdisk" before this one must not leave the next download aimed at the resident area) */
				download_to_ramdisk = 0;
				fb_reply("OKAY", "");
				return;
			}
			parse_payload(&pi, 0);
			log_len = 0;
			if (!choose_window(&pi) || win_size <= RESIDENT_RD_OFFSET + RESIDENT_RD_RESERVE) {
				fb_reply("FAIL", "no memory window");
				return;
			}
			download_to_ramdisk = 1;
			fb_reply("OKAY", "");
		} else if (starts_with(cmd, "download:")) {
			uint64_t total = parse_number(cmd + 9, 16), got = 0;
			uint64_t limit = payload_span - 0x100000;
			uint8_t *dest = (uint8_t *)(uintptr_t)payload_base;
			int to_ramdisk = download_to_ramdisk;

			download_to_ramdisk = 0;
			if (to_ramdisk) {
				limit = win_size - RESIDENT_RD_OFFSET - RESIDENT_RD_RESERVE;
				/* the answer to "download:" carries the size in 32 bits: a larger one would be answered as another size */
				if (limit > 0xffffffffULL) {
					limit = 0xffffffffULL;
				}
				dest = (uint8_t *)(win_base + RESIDENT_RD_OFFSET);
				resident_rd_size = 0;
			}
			if (total == 0 || total > limit) {
				fb_reply("FAIL", "bad size");
				return;
			}
			/*
			 * A download over the payload makes the payload no payload until it is whole: the XNUP magic
			 * is taken out when it arrives and put back at the end, so that a transfer that stops half-way
			 * leaves something "oem run" refuses, not a mix of the new and the old.
			 */
			if (!to_ramdisk) {
				*(volatile uint32_t *)dest = 0;
			}
			uint32_t magic_held = 0;
			int magic_taken = 0;
			fb_reply_data(total);
			usb_data_timeout = 20;
			while (got < total) {
				uint64_t want = total - got > USB_CHUNK ? USB_CHUNK : total - got;
				int64_t r = usb_rx(usb_rx_buf, want);
				if (r <= 0) {
					break;
				}
				/* (a controller that reports more than was asked for must not carry the copy past the end) */
				if (r > (int64_t)want) {
					r = (int64_t)want;
				}
				memcpy(dest + got, usb_rx_buf, (size_t)r);
				if (!to_ramdisk && !magic_taken && got + (uint64_t)r >= 4) {
					magic_held = *(volatile uint32_t *)dest;
					*(volatile uint32_t *)dest = 0;
					magic_taken = 1;
				}
				got += (uint64_t)r;
			}
			usb_data_timeout = 0;
			if (got == total) {
				if (magic_taken) {
					*(volatile uint32_t *)dest = magic_held;
				}
				if (to_ramdisk) {
					resident_rd_size = total;
				}
				fb_reply("OKAY", "");
			} else {
				fb_reply("FAIL", "short download");
			}
		} else if (starts_with(cmd, "upload") || starts_with(cmd, "get_staged")) {
			uint64_t sent = 0;
			int from_flash = staged_bio != NULL;

			fb_reply_data(staged_len);
			while (sent < staged_len) {
				uint64_t chunk = staged_len - sent > USB_CHUNK ? USB_CHUNK : staged_len - sent;
				const uint8_t *from;

				if (staged_bio != NULL) {
					/* flash read as it goes: whole blocks per chunk, from where it was staged */
					uint64_t bs = staged_bio->media->block_size;

					chunk = chunk / bs * bs;
					if (chunk == 0 ||
					    EFI_ERROR(staged_bio->read_blocks(staged_bio, staged_bio->media->media_id,
					                                      staged_lba + sent / bs, chunk, ufs_buffer))) {
						break;
					}
					from = ufs_buffer;
					if (wdt_armed) {
						wdt_pet();
					}
				} else {
					from = (const uint8_t *)staged_data + sent;
				}
				if (usb_tx(from, chunk) < 0) {
					break;
				}
				sent += chunk;
			}
			if (from_flash) {
				/* a range of flash goes once: a second fetch without "oem log" gets nothing */
				staged_bio = NULL;
				staged_len = 0;
			}
			fb_reply("OKAY", "");
		} else if (starts_with(cmd, "oem screenshot")) {
			/* stage the raw framebuffer; "getvar screen" gives its geometry */
			if (SCREEN.base == 0) {
				fb_reply("FAIL", "no display");
				return;
			}
			staged_data = (const char *)(uintptr_t)SCREEN.base;
			staged_len = (uint64_t)SCREEN.stride * SCREEN.height;
			fb_reply("OKAY", "");
		} else if (starts_with(cmd, "oem recording")) {
			/* stage what the kernel's display driver recorded (boot-arg rec_secs) */
			if (recording_data == NULL) {
				fb_reply("FAIL", "no recording");
				return;
			}
			staged_data = recording_data;
			staged_len = recording_len;
			fb_reply("OKAY", "");
		} else if (starts_with(cmd, "oem sound")) {
			/* stage what the kernel recorded of the sound (boot-arg rec_sound) */
			if (sound_data == NULL) {
				fb_reply("FAIL", "no sound recording");
				return;
			}
			staged_data = sound_data;
			staged_len = sound_len;
			fb_reply("OKAY", "");
		} else if (starts_with(cmd, "oem clearscreen")) {
			if (SCREEN.base != 0) {
				memset((void *)(uintptr_t)SCREEN.base, 0, (size_t)SCREEN.stride * SCREEN.height);
			}
			fb_reply("OKAY", "");
		} else if (starts_with(cmd, "oem run") || starts_with(cmd, "oem selftest")) {
			int selftest = starts_with(cmd, "oem selftest");
			const char *arg = cmd + 7;
			while (*arg == ' ') {
				arg++;
			}
			int have_cp = selftest || (*arg >= '0' && *arg <= '9');
			uint64_t cp = selftest ? CHECKPOINT_SELFTEST : parse_number(arg, 10);

			set_result("running", cp, 0);
			fb_reply("OKAY", "");
			log_len = 0;
			print("== XNULOADER run (usb) ==\n");
			if (!run_kernel(have_cp, cp)) {
				set_result("not-started", 0, 0);
				compose_logs(NULL, 0);
			}
		} else if (starts_with(cmd, "oem hang")) {
			fb_reply("OKAY", "watchdog test: not petting any more");
			for (;;) {
			}
		} else if (starts_with(cmd, "oem memmap")) {
			/* the firmware's memory map into the log (then "oem log" and fetch it) */
			print_memory_map();
			fb_reply("OKAY", "");
		} else if (starts_with(cmd, "oem stagedump")) {
			/* a range of flash for the next "fastboot get_staged" (see stage_from_flash) */
			stage_from_flash(cmd + 13);
		} else if (starts_with(cmd, "oem ufs")) {
			/* the units and the GPT partitions, into the log (then "oem log" and fetch it) */
			ufs_survey(1);
			fb_reply("OKAY", "");
		} else if (starts_with(cmd, "oem log")) {
			if (busy && running_live != NULL) {
				compose_live_log(running_live, running_slide);
			} else {
				compose_logs(NULL, 0);
			}
			fb_reply("OKAY", "");
		} else if (starts_with(cmd, "reboot") || starts_with(cmd, "oem reboot")) {
			fb_reply("OKAY", "");
			BS->stall(200000);
			ST->rt->reset_system(0 /* EfiResetCold */, 0, 0, NULL);
		} else {
			fb_reply("FAIL", "unknown command");
		}
	}
}

/*
 * A kernel is running on another core and this one watches it: see whether the host has said
 * something meanwhile, without waiting for it to. This is how a run can be asked to end, and
 * the screen and the log be had while it lasts.
 */
static void
usb_poll_command(void)
{
	uint32_t n = 0;
	char cmd[128];

	if (!usb_configured) {
		return;         /* this run was not started over USB */
	}
	if (!usb_out_armed) {
		usb_arm_out();
	}
	if (!usb_trb_done(TRB_EP1_OUT, &n)) {
		return;
	}
	usb_out_armed = 0;
	if (n == 0 || n > USB_CHUNK_SZ) {
		return;
	}
	invalidate_dcache((uint64_t)(uintptr_t)usb_dev_rx_buf,
	    (uint64_t)(uintptr_t)usb_dev_rx_buf + n);
	n = n < sizeof(cmd) - 1 ? n : sizeof(cmd) - 1;
	memcpy(cmd, usb_dev_rx_buf, (size_t)n);
	cmd[n] = 0;
	fb_command(cmd);
}

static void
usb_command_loop(void)
{
	screen_quiet = 1;
	for (;;) {
		char cmd[128];
		int64_t n;

		n = usb_rx(usb_rx_buf, 511);
		if (n <= 0) {
			continue;
		}
		if (n > (int64_t)sizeof(cmd) - 1) {
			n = sizeof(cmd) - 1;
		}
		memcpy(cmd, usb_rx_buf, (size_t)n);
		cmd[n] = 0;
		fb_command(cmd);
	}
}

/* ------------------------------------------------------------------------ */

/*
 * QEMU's "ramfb" display shows whatever guest memory it is told to, in any size; the firmware
 * only offers a few small landscape modes of it. So we point it at memory of our own with the
 * shape of the iPhone's screen, through the fw_cfg file "etc/ramfb" (the firmware's own mode
 * is simply replaced). In QEMU the display is then exactly what Darwin expects; on the real phone
 * the kernel's display driver scales that picture to the panel.
 */
#define PHONE_WIDTH     1125            /* the screen of the iPhone X, whose identity we carry */
#define PHONE_HEIGHT    2436
#define FW_CFG_BASE     0x09020000ULL   /* QEMU virt: data at +0, selector at +8, DMA address at +16 */
#define FW_CFG_FILE_DIR 0x19
#define FW_CFG_DMA_SELECT 0x08
#define FW_CFG_DMA_WRITE  0x10

static uint32_t
be32(uint32_t v)
{
	return __builtin_bswap32(v);
}

static void
fw_cfg_read(void *buf, uint32_t len)
{
	for (uint32_t i = 0; i < len; i++) {
		((uint8_t *)buf)[i] = *(volatile uint8_t *)FW_CFG_BASE;
	}
}

static void
ramfb_phone_screen(void)
{
	static struct {
		uint64_t addr;
		uint32_t fourcc, flags, width, height, stride;
	} __attribute__((packed)) cfg;
	/*
	 * volatile: QEMU writes `control' back (to 0) when it has done the request, behind the compiler's back. Without the
	 * qualifier a build is free to keep the value written a few lines below and never look again, and the loader then
	 * says the request failed, leaves ramfb at the firmware's 800x600 and Darwin draws its 1125x2436 into a corner: a black window
	 * (it did, with a newer build of this very file; the older one happened to reload).
	 */
	static volatile struct {
		uint32_t control, length;
		uint64_t address;
	} dma;
	struct {
		uint32_t size;
		uint16_t select, reserved;
		char name[56];
	} file;
	uint32_t count, select = 0;
	uint64_t fb = 0, bytes = (uint64_t)PHONE_WIDTH * 4 * PHONE_HEIGHT;

	*(volatile uint16_t *)(FW_CFG_BASE + 8) = __builtin_bswap16(FW_CFG_FILE_DIR);
	fw_cfg_read(&count, sizeof(count));
	count = be32(count);
	for (uint32_t i = 0; i < count && i < 256 && select == 0; i++) {
		fw_cfg_read(&file, sizeof(file));
		if (str_eq(file.name, "etc/ramfb")) {
			select = __builtin_bswap16(file.select);
		}
	}
	if (select == 0 || EFI_ERROR(BS->allocate_pages(AllocateAnyPages, EfiLoaderData, (bytes + 0xFFF) >> 12, &fb))) {
		return;
	}
	memset((void *)(uintptr_t)fb, 0, (size_t)bytes);
	cfg.addr = __builtin_bswap64(fb);
	cfg.fourcc = be32(0x34325258);          /* 'XR24': blue, green, red, unused */
	cfg.flags = 0;
	cfg.width = be32(PHONE_WIDTH);
	cfg.height = be32(PHONE_HEIGHT);
	cfg.stride = be32(PHONE_WIDTH * 4);
	dma.control = be32(select << 16 | FW_CFG_DMA_SELECT | FW_CFG_DMA_WRITE);
	dma.length = be32(sizeof(cfg));
	dma.address = __builtin_bswap64((uint64_t)(uintptr_t)&cfg);
	__asm__ volatile ("dsb sy" ::: "memory");       /* (cfg and dma are in memory before the device is told to read them) */
	*(volatile uint64_t *)(FW_CFG_BASE + 16) = __builtin_bswap64((uint64_t)(uintptr_t)&dma);
	/* the device does it at once; allow it some time all the same instead of reading once */
	for (uint32_t spin = 0; dma.control != 0 && spin < 1000000; spin++) {
		__asm__ volatile ("" ::: "memory");
	}
	if (dma.control != 0) {
		print("ramfb: control %x after the request\n", (uint64_t)be32(dma.control));
		return;
	}
	SCREEN.base = fb;
	SCREEN.width = PHONE_WIDTH;
	SCREEN.height = PHONE_HEIGHT;
	SCREEN.stride = PHONE_WIDTH * 4;
}

/*
 * UEFI-native boot: a payload from the volume the loader was started from.
 *
 * On the phone the payload (the kernel, the small root image, the command line) is put in memory at PAYLOAD_BASE
 * before the loader runs: by the boot shim behind Project Silicium's image (fastboot boot), or by QEMU's loader
 * device. This is the other way, the one every UEFI boot loader has: when there is no payload in memory, look for
 * \EFI\hakios\payload.bin on the volume this image was loaded from (the EFI system partition, where
 * \EFI\BOOT\BOOTAA64.EFI is the loader itself), read it into RAM and go on as if it had been there all along.
 * That is what lets the kernel start from a boot menu, a USB stick or an SD card, without fastboot.
 *
 * It prints nothing (the banner has not been drawn yet): volume_payload_bytes and volume_payload_note say what
 * happened, and efi_main says it under the banner. The file has to fit in the payload region (less the last MiB,
 * which holds the panic log), and the region has to be free: where a firmware keeps it reserved, the allocation is
 * refused and the loader goes on without a payload, as it always did.
 * Only the kernel and a root image that fits in the payload come this way; the big Darwin system image does not
 * (docs/uefi-boot.md says what does).
 */
static uint64_t volume_payload_bytes;           /* 0: nothing was read; else the payload's size */
static const char *volume_payload_note;         /* why not, if it was looked for */

/*
 * How much RAM the payload may occupy, and where it starts. Both start at the fixed convention above; a payload
 * read from a volume gets whatever the firmware hands out, because 0xF0000000 is not usable on every phone:
 * sdm845's Mu accepts AllocatePages(AllocateAddress) for it and then faults on the first read.
 */
static int
load_payload_from_volume(void)
{
	static const efi_guid image_guid = EFI_LOADED_IMAGE_GUID, fs_guid = EFI_SIMPLE_FILE_SYSTEM_GUID,
	    info_guid = EFI_FILE_INFO_GUID;
	static const char16 path[] = u"\\EFI\\hakios\\payload.bin";
	efi_loaded_image *image = NULL;
	efi_simple_fs *fs = NULL;
	efi_file *root = NULL, *file = NULL;
	uint8_t info[512] __attribute__((aligned(8)));
	uint64_t info_size = sizeof(info), size, done = 0, pages, span;
	uint64_t address = 0;

	if (EFI_ERROR(BS->handle_protocol(IMAGE, &image_guid, (void **)&image)) || image == NULL || image->device == NULL ||
	    EFI_ERROR(BS->handle_protocol(image->device, &fs_guid, (void **)&fs)) || fs == NULL) {
		volume_payload_note = "the loader was not started from a volume with a file system";
		return 0;
	}
	if (EFI_ERROR(fs->open_volume(fs, &root)) || root == NULL) {
		volume_payload_note = "the volume cannot be opened";
		return 0;
	}
	if (EFI_ERROR(root->open(root, &file, path, EFI_FILE_MODE_READ, 0)) || file == NULL) {
		volume_payload_note = "there is no \\EFI\\hakios\\payload.bin on the volume";
		root->close(root);
		return 0;
	}
	if (EFI_ERROR(file->get_info(file, &info_guid, &info_size, info))) {
		volume_payload_note = "the size of \\EFI\\hakios\\payload.bin cannot be read";
		goto close;
	}
	size = *(uint64_t *)(info + EFI_FILE_INFO_FILE_SIZE_OFFSET);
	if (size < sizeof(struct payload_header) || size > PAYLOAD_MAX_SIZE - 0x100000ULL) {
		volume_payload_note = "\\EFI\\hakios\\payload.bin is empty or does not fit in the payload region (63 MiB)";
		goto close;
	}
	/*
	 * Ask for pages without saying where: the firmware knows which of its RAM it has mapped, and on the phones
	 * where 0xF0000000 is not one of them this is the only way to get a buffer that can be read. The whole
	 * region is taken, not only the pages the file fills: the rest of it is written later (a payload sent over
	 * USB with `download:` goes up to the same limit, and the panic log lives in the last MiB), and memory the
	 * firmware has not given to us must not be written. A firmware with less than that in one piece gets asked
	 * for 32 MiB, then 16: a smaller region still holds the kernel and a root image.
	 */
	for (span = PAYLOAD_MAX_SIZE; span >= 0x01000000ULL; span >>= 1) {
		pages = span / 0x1000;
		address = 0;
		if (!EFI_ERROR(BS->allocate_pages(0 /* AllocateAnyPages */, 2 /* EfiLoaderData */, pages, &address))) {
			break;
		}
	}
	if (address == 0) {
		volume_payload_note = "no free RAM for the payload region (the firmware keeps it reserved)";
		goto close;
	}
	if (size > span - 0x100000ULL) {
		volume_payload_note = "\\EFI\\hakios\\payload.bin does not fit in the RAM the firmware could give";
		BS->free_pages(address, pages);
		goto close;
	}
	payload_base = address;
	payload_span = span;
	while (done < size) {
		uint64_t chunk = size - done < 0x100000ULL ? size - done : 0x100000ULL;       /* 1 MiB at a time */

		if (EFI_ERROR(file->read(file, &chunk, (void *)(uintptr_t)(payload_base + done))) || chunk == 0) {
			volume_payload_note = "\\EFI\\hakios\\payload.bin could not be read to its end";
			/* what was read stays in memory after the pages are given back: without this, the first MiB's XNUP
			 * header would still be there and a half-read payload would be taken for a whole one */
			((volatile struct payload_header *)(uintptr_t)payload_base)->magic = 0;
			BS->free_pages(payload_base, pages);
			payload_base = PAYLOAD_SHIM_BASE;
			payload_span = PAYLOAD_MAX_SIZE;
			goto close;
		}
		done += chunk;
	}
	/*
	 * The firmware may have read those blocks with DMA, so what the CPU has cached for this range can be older
	 * than what is in memory (the zeros AllocatePages left there, for one). Drop it before looking at the header.
	 */
	invalidate_dcache(payload_base, payload_base + size);
	if (((const struct payload_header *)(uintptr_t)payload_base)->magic != PAYLOAD_MAGIC) {
		volume_payload_note = "\\EFI\\hakios\\payload.bin is not a payload (no XNUP at its start)";
		BS->free_pages(payload_base, pages);
		payload_base = PAYLOAD_SHIM_BASE;
		payload_span = PAYLOAD_MAX_SIZE;
		goto close;
	}
	volume_payload_bytes = size;
close:
	file->close(file);
	root->close(root);
	return volume_payload_bytes != 0;
}

/*
 * The version of the kernel in the payload (the entry kernel.ver, made by xnuloader/mkpayload.py from
 * tools/kernel-version.py), or NULL if the payload has none. A look at the payload that changes
 * nothing and prints nothing, so that the banner can use it before the rest of the loader runs.
 */
static const char *
payload_kernel_version(void)
{
	const struct payload_header *ph = (const struct payload_header *)(uintptr_t)payload_base;

	if (ph->magic != PAYLOAD_MAGIC) {
		return NULL;
	}
	/* (the same limits as parse_payload: a header size or an entry size that reaches past the payload ends the walk) */
	const uint8_t *p = (const uint8_t *)(ph + 1), *pend = p + payload_walk_size(ph->size);
	while (p + sizeof(struct payload_entry) <= pend) {
		const struct payload_entry *e = (const struct payload_entry *)p;

		if (e->name[0] == 0) {
			break;
		}
		if ((uint64_t)e->size > (uint64_t)(pend - (p + sizeof(*e)))) {
			break;
		}
		if (str_eq(e->name, "kernel.ver")) {
			return (const char *)(p + sizeof(*e));
		}
		p += sizeof(*e) + ((e->size + 15) & ~15u);
	}
	return NULL;
}

/*
 * The greeting. Printed from efi_main, while the UEFI text console is still ours (on the phone that is
 * Project Silicium's UEFI): the USB command loop that follows sets screen_quiet and leaves the screen
 * alone, so what is on it now stays there. It also goes into the log, which "xl log" fetches.
 * The two lines under the letters are the ones the project's banner has: a greeting from the kernel,
 * and its version, kernel.ver=, as tools/kernel-version.py makes it.
 */
static void
print_banner(void)
{
	const char *version = payload_kernel_version();

	print("\n");
	print("   #   #   ###   #   #  #####   ###    ####\n");
	print("   #   #  #   #  #  #     #    #   #  #\n");
	print("   #####  #####  ###      #    #   #   ###\n");
	print("   #   #  #   #  #  #     #    #   #      #\n");
	print("   #   #  #   #  #   #  #####   ###   ####\n");
	print("\n");
	print("   hello hakios-kernel!\n");
	print("   kernel.ver=%s\n", version ? version : "unknown");
	print("\n");
}

/*
 * A checkpoint sweep, for bring-up on a phone with no serial port.
 *
 * Each checkpoint makes the kernel hand control back to the loader at a fixed place in its first few hundred
 * instructions, so running the kernel once per checkpoint in the order the kernel reaches them answers the only
 * question a silent screen leaves: how far did it get? The last line left on the screen names the checkpoint it
 * did not come back from -- everything before that is known good, everything after it is where the fault is.
 *
 * The order below is the order of the calls in the source (osfmk/arm64/start.s then osfmk/arm/arm_init.c), not
 * the order of the numbers: arm_init's 30s sit between its 11 and its 12.
 *
 * Asked for with loader_sweep=1 among the payload's arguments; the payload's own "checkpoint" entry is not used
 * then. Bring-up only: a sweep runs the kernel 28 times, and a kernel that does not stop at a checkpoint it is
 * supposed to reach ends the sweep there, which is said as such.
 */
static const uint64_t sweep_checkpoints[] = {
	1, 2, 3, 4, 5,                                   /* start.s: after DAIFSet, after OSLAR, MMU off/on */
	10, 11, 30, 31, 32, 33, 34, 35, 12,              /* arm_init: boot_args, the CPU table, page tables */
	40, 41, 42, 43, 44, 13, 14, 15, 16, 17, 18, 19, 20, 21,
};

static int
sweep_requested(const char *cmdline)
{
	static const char flag[] = "loader_sweep=";

	for (const char *c = cmdline; *c != 0; c++) {
		if ((c == cmdline || c[-1] == ' ') && starts_with(c, flag)) {
			return 1;
		}
	}
	return 0;
}

/*
 * The address this program is actually executing at. 'adr' is the first instruction of the function and
 * computes the address of itself from the program counter, so the value is right wherever the image was
 * put -- unlike &runtime_here, which is whatever the linker was told.
 */
__attribute__((naked, noinline)) static void *
runtime_here(void)
{
	__asm__ volatile ("adr x0, .\n ret");
}

static uint32_t
probe_r32(uint64_t address)
{
	return *(volatile uint32_t *)(uintptr_t)address;
}

static uint64_t
probe_r64(uint64_t address)
{
	return *(volatile uint64_t *)(uintptr_t)address;
}

/*
 * Which PPI this machine raises for the EL1 virtual timer -- measured, not assumed.
 *
 * The kernel's default is 27, which is the ARM reference and QEMU's virt machine. A real SoC
 * decides for itself: the Snapdragon 845 puts its four timer PPIs on 17..20 and the virtual one
 * is 19. A kernel told the wrong number enables the wrong bit of the redistributor, so the real
 * interrupt is never unmasked -- and then nothing ticks: no preemption, no deadline ever expires,
 * and the first moment every thread is waiting the machine sleeps for good.
 *
 * The timer is armed for a millisecond and the redistributor's pending register is read before,
 * while it runs, and after it is disarmed. The PPI bit that appears in the middle read is the
 * answer. Nothing is left armed: the kernel programs the timer for itself.
 */
static void
timer_probe(void)
{
	uint64_t mpidr = READ_SYSREG(MPIDR_EL1), freq = READ_SYSREG(CNTFRQ_EL0);
	uint64_t affinity = (mpidr & 0xffffff) | (((mpidr >> 32) & 0xff) << 24);
	uint64_t redistributor = 0, sgi, daif, started;
	uint64_t before, running, after, enabled, control_before, control_after;

	print("tprobe: mpidr %x cntfrq %d\n", mpidr, freq);
	for (unsigned n = 0; n < 16; n++) {
		uint64_t frame = PLAT->gic_redist + (uint64_t)n * 0x20000;
		uint64_t typer = probe_r64(frame + 0x08);

		if ((typer >> 32) == affinity) {
			redistributor = frame;
			break;
		}
		if (typer & 0x10) {             /* its LAST bit: no frame beyond this one */
			break;
		}
	}
	if (redistributor == 0) {
		print("tprobe: no redistributor frame for this core\n");
		return;
	}
	sgi = redistributor + 0x10000;
	print("tprobe: frame %x waker %x isenabler0 %x igroupr0 %x\n", redistributor,
	    probe_r32(redistributor + 0x14), probe_r32(sgi + 0x100), probe_r32(sgi + 0x80));

	daif = READ_SYSREG(DAIF);
	__asm__ volatile ("msr daifset, #3" ::: "memory");
	__asm__ volatile ("msr cntv_ctl_el0, %0; isb" :: "r" ((uint64_t)0) : "memory");
	control_before = READ_SYSREG(CNTV_CTL_EL0);
	before = probe_r32(sgi + 0x200);
	__asm__ volatile ("msr cntv_tval_el0, %0" :: "r" (freq / 1000) : "memory");
	__asm__ volatile ("msr cntv_ctl_el0, %0; isb" :: "r" ((uint64_t)1) : "memory");
	started = READ_SYSREG(CNTVCT_EL0);
	while (READ_SYSREG(CNTVCT_EL0) - started < freq / 200) {       /* 5 ms */
	}
	control_after = READ_SYSREG(CNTV_CTL_EL0);
	running = probe_r32(sgi + 0x200);
	enabled = probe_r32(sgi + 0x100);
	__asm__ volatile ("msr cntv_ctl_el0, %0; isb" :: "r" ((uint64_t)0) : "memory");
	after = probe_r32(sgi + 0x200);
	__asm__ volatile ("msr daif, %0" :: "r" (daif) : "memory");

	print("tprobe: CNTV_CTL %x then %x (bit 2: it fired)\n", control_before, control_after);
	print("tprobe: pending %x, with the timer %x, disarmed %x, enabled %x\n",
	    before, running, after, enabled);
	for (unsigned n = 16; n < 32; n++) {
		if (((running & ~before) >> n) & 1) {
			print("tprobe: INTID %d is the EL1 virtual timer\n", (uint64_t)n);
		}
	}
	if ((running & ~before) == 0) {
		print("tprobe: no PPI went pending (ISTATUS %d)\n", (control_after >> 2) & 1);
	}
	print("tprobe: done\n");
}

efi_status EFIAPI
efi_main(efi_handle image, efi_system_table *st)
{
	static const efi_guid gop_guid = EFI_GOP_GUID;
	struct payload_info pi;

	ST = st;
	BS = st->bs;
	IMAGE = image;

	BS->set_watchdog_timer(0, 0, 0, NULL);
	/*
	 * Two facts that decide how the hand-off has to be made, and that change from boot to boot on this
	 * firmware: whether the MMU is on when control arrives (SCTLR_EL1.M), and whether this program runs
	 * where it was linked. 'adr' is the only address that is always right -- it is computed from the
	 * program counter -- so if it disagrees with the address the linker gave the same instruction, the
	 * image was put somewhere else and every absolute pointer in it points at the wrong memory.
	 */
	{
		uint64_t pc = (uint64_t)(uintptr_t)runtime_here();

		print("entry: sctlr %x, running at %x, linked at %x (%s)\n", READ_SYSREG(SCTLR_EL1), pc,
		    (uint64_t)(uintptr_t)&runtime_here, pc == (uint64_t)(uintptr_t)&runtime_here ? "same" : "MOVED");
	}
	/*
	 * Catch faults before anything else can make one: on the phone the screen is the only log there is, and an
	 * exception Mu takes for us is printed without a word about what the loader was doing. Installed here, the
	 * first thing that goes wrong says so, with elr/esr/far.
	 */
	install_exception_hook();
	/*
	 * Two ways a payload can be there. Either somebody put it in memory before this image ran (the boot shim
	 * behind Project Silicium's `fastboot boot`, QEMU's loader device), or the volume this image was loaded from
	 * has it as a file, the way every UEFI boot loader works.
	 *
	 * The volume is asked first, and that order matters: checking for a payload in memory means reading
	 * PAYLOAD_SHIM_BASE, and that read is a synchronous exception on sdm845's Mu, which hands the address out of
	 * AllocatePages without mapping it. Where the volume has nothing, the check still happens -- it is the only
	 * way to find a shim payload, and a firmware that faults on it would fault on any read of it.
	 */
	int payload_ok = load_payload_from_volume();

	if (!payload_ok) {
		payload_ok = ((const struct payload_header *)(uintptr_t)payload_base)->magic == PAYLOAD_MAGIC;
	}
	print("== XNULOADER v3 ==\n");
	print_banner();
	if (volume_payload_bytes != 0) {
		print("payload: %d bytes from \\EFI\\hakios\\payload.bin on the volume this loader was started from, at %x\n",
		    volume_payload_bytes, payload_base);
	} else if (payload_ok) {
		print("payload: in memory at %x\n", payload_base);
	} else {
		print("payload: none in memory at %x, and %s\n", payload_base,
		    volume_payload_note ? volume_payload_note : "there is no volume to read one from");
	}
	print("CurrentEL=%x MIDR=%x MMFR0=%x CNTFRQ=%d\n", READ_SYSREG(CurrentEL) >> 2, READ_SYSREG(MIDR_EL1),
	    READ_SYSREG(ID_AA64MMFR0_EL1), READ_SYSREG(CNTFRQ_EL0));
	print("image base %x\n", (uint64_t)(uintptr_t)&__ImageBase);

	/*
	 * Which machine this is, decided by the one register every AArch64 implementation has to answer: MIDR_EL1's
	 * implementer field, 0x51 for Qualcomm. It cannot be decided by looking at anything the firmware hands out:
	 * the framebuffer address that used to say "redwood" (0xE1000000) is 0x94000000 under Mu on the MIX 2S, and
	 * asking QEMU's fw_cfg device whether it is there (0x09020000) is a write to unmapped memory on a phone:
	 * a data abort, ESR 0x96000045, FAR 0x90200008. So the CPU says it instead.
	 */
	uint64_t midr = READ_SYSREG(MIDR_EL1);
	int qualcomm = ((midr >> 24) & 0xff) == 0x51;

	PLAT = qualcomm ? &platform_redwood : &platform_qemu_virt;
	print("mark: locate gop\n");
	efi_status gop_status = BS->locate_protocol(&gop_guid, NULL, (void **)&GOP);
	print("mark: gop status %x ptr %x\n", (uint64_t)gop_status, (uint64_t)(uintptr_t)GOP);
	if (EFI_ERROR(gop_status) || GOP == NULL || GOP->mode == NULL || GOP->mode->info == NULL ||
	    GOP->mode->fb_base == 0) {
		GOP = NULL;                     /* no display (QEMU without -device ramfb) */
	} else {
		print("mark: mode %x info %x fb %x %dx%d stride %d\n", (uint64_t)(uintptr_t)GOP->mode,
		    (uint64_t)(uintptr_t)GOP->mode->info, GOP->mode->fb_base, (uint64_t)GOP->mode->info->width,
		    (uint64_t)GOP->mode->info->height, (uint64_t)GOP->mode->info->pixels_per_scanline);
		SCREEN.base = GOP->mode->fb_base;
		SCREEN.width = GOP->mode->info->width;
		SCREEN.height = GOP->mode->info->height;
		SCREEN.stride = GOP->mode->info->pixels_per_scanline * 4;
		if (!qualcomm) {
			/* QEMU's arm64 virt machine hands out a 640x480 framebuffer and takes the real size through
			 * fw_cfg; a phone's firmware already has the panel set up, and fw_cfg is not there at all */
			print("mark: ramfb\n");
			ramfb_phone_screen();
		}
		print("display %d x %d at %x\n", (uint64_t)SCREEN.width, (uint64_t)SCREEN.height, SCREEN.base);
	}
	print("platform %s\n", PLAT->name);

	/*
	 * The watchdog that keeps a kernel on another core from taking the log down with it is Project Silicium's,
	 * called over SMC. Mu does not have it, and an unknown SMC on a phone is not something to find out about in
	 * the middle of a boot.
	 */
	if (qualcomm) {
		print("mark: wdt skipped (the firmware is not Project Silicium's)\n");
	} else {
		print("mark: wdt\n");
		wdt_arm();
	}

	print("mark: parse\n");
	int have_payload = parse_payload(&pi, 0);
	print("mark: parsed %d kernel %x usb %d\n", (uint64_t)have_payload, (uint64_t)(uintptr_t)pi.kernel,
	    (uint64_t)pi.usb_mode);
	/*
	 * On a phone, before the kernel: which PPI the timer is really on. The answer also goes to
	 * the kernel as a boot-arg (the payload's command line carries vtimer_intid=), but it is
	 * printed here too, so a photograph of a machine that stopped says whether the number the
	 * kernel was given was the right one.
	 */
	if (qualcomm) {
		timer_probe();
	}
	if (have_payload && pi.usb_mode && usb_start()) {
		flush_log();
		usb_command_loop();
	}

	/* One-shot mode: run the kernel that came with the image, then reset. */
	if (have_payload) {
		print("mark: run_kernel\n");
		if (!sweep_requested(pi.cmdline)) {
			/*
			 * A glass with nothing of the loader's left on it. The apple painted before this point
			 * is the loader's, and a photograph cannot tell it from the one iOS paints over it -- which
			 * is the one question the last four runs could not answer. So the panel is wiped to a colour
			 * of its own first: after this line every pixel on the glass is either the kernel's or
			 * nobody's, and a deep blue that a camera cannot mistake for black says which.
			 */
			paint_band(0, SCREEN.height, 0x002060C0);
			run_kernel(0, 0);
		} else {
			uint64_t band = SCREEN.height > 240 ? SCREEN.height - 240 : 0;

			/*
			 * One probe before the kernel, and then the kernel itself.
			 *
			 * The phone has said, three runs in a row, "the kernel never came back from its first
			 * instruction", which is what a hand-off that kills the machine looks like. PAR_EL1 said why:
			 * this program is linked at 0xa1000000 and sits at 0x81000000 in RAM, so the instruction after
			 * 'msr sctlr_el1' -- fetched with translation off -- went somewhere else entirely. The MMU is
			 * now switched off by a trampoline copied into the kernel's window, where virtual and physical
			 * are the same address, and entered with the MMU still on.
			 *
			 *   cache    -- does a write reach RAM at all? If not, the kernel reads stale data and dies.
			 *   probe D  -- a stub at the start of the window: is code there executed with the MMU off,
			 *               and does the loader get control back afterwards? The bands at the bottom of
			 *               the panel are the same answer in a form that survives a hang: red is painted
			 *               by the loader with the MMU on, green by the stub with it off, blue by the
			 *               loader once it is back in its own address space.
			 *   the run  -- the kernel, entered the way iBoot would: at its physical entry, MMU off.
			 */
			cache_writeback_selftest();
			print("par: loader code %x par %x, window %x par %x\n",
			    (uint64_t)(uintptr_t)&probe_stub, translate_va((uint64_t)(uintptr_t)&probe_stub),
			    win_base, translate_va(win_base));

			paint_band(band, 40, 0x00FF0000);
			print("band: red, the loader is at the hand-off with the MMU on\n");

			/* The trampoline paints green on entry and magenta after 'msr sctlr_el1'; the stub paints
			 * yellow. Five bands, in the order they are painted: red -> green -> magenta -> yellow ->
			 * blue (the last one at the very bottom, painted when control is back). Whichever band is
			 * missing is the step that killed the phone. */
			handoff_band_row1 = band + 40;
			handoff_band_colour1 = 0x0000C000;
			handoff_band_row2 = band + 80;
			handoff_band_colour2 = 0x00FF00FF;
			probe_row = band + 120;
			probe_colour = 0x00FFFF00;
			probe_stub_at = 2;
			handoff_trace = 1;
			print("probe D: a stub at the start of the kernel's window, through the trampoline\n");
			run_kernel(1, 0);       /* the stub comes back into handoff_probe_back(), which runs the kernel */
			print("probe D: run_kernel returned without the stub: it did not run\n");
		}
	}
	/*
	 * The last line before the screen is held, and the only one that is about this file rather than
	 * about the run: a photograph of the screen then says which build made the picture. Two runs
	 * looked identical for a while because nothing on them did.
	 */
	print("\n== LOADER BUILT %s %s ==\n", __DATE__, __TIME__);
	print_pin_probe();
	print_touch_lines();
	print_handoff_pin_probe();
	print("\n== FROZEN: the kernel returned; hold POWER to reboot ==\n");
	for (;;) {
	}
}
