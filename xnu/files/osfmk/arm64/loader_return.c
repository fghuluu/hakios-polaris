/*
 * Return-to-loader debug channel.
 *
 * On hardware without a serial port there is no way to get the kernel log
 * out. The XNU loader therefore leaves UEFI intact (no ExitBootServices) and
 * publishes the physical address of a return stub in /chosen/loader-return.
 * When the kernel has nothing more to do (panic, halt, timer) it collects its
 * message buffer, the panic buffer and any kprintf output, maps the stub 1:1
 * through TTBR0 and jumps to it with that log. The loader then restores the UEFI environment and writes
 * the log to storage.
 *
 * Only valid while the kernel does not drive hardware that UEFI also uses.
 */
#include <mach/mach_types.h>
#include <machine/atomic.h>
#include <kern/cpu_number.h>
#include <kern/debug.h>
#include <kern/processor.h>
#include <kern/startup.h>
#include <kern/thread_call.h>
#include <kern/thread.h>
#include <mach/machine.h>
#include <kern/clock.h>
#include <arm/cpu_internal.h>
#include <arm/machine_routines.h>
#include <arm64/psci_smp.h>
#include <arm64/proc_reg.h>
#include <pexpert/pexpert.h>
#include <pexpert/arm64/board_config.h>
#include <vm/vm_page.h>
#include <vm/vm_compressor.h>
#include <console/video_console.h>      /* struct vc_info: the address the console draws to */

/*
 * The console log handed back to the loader. A long session writes more than fits, and both
 * ends matter: the start of the boot is kept as it is, and of everything after it the most
 * recent part (a ring); room is left for what is appended on the way out (the kernel message
 * buffer, a panic's text). loader_log_linearize() puts the pieces in order before returning.
 */
#define LOADER_LOG_SIZE (1536 * 1024)
#define LOADER_LOG_HEAD (256 * 1024)
#define LOADER_LOG_RING (1024 * 1024)

#if defined(GENERIC_GIC_V3_IRQ)
extern void gic_v3_irq_quiesce(void);
extern void gic_v3_irq_cpu_shutdown(void);
#endif

void loader_log_putc(char c);
void loader_return(void);
extern void hakios_adreno_quiesce(void);
extern void hakios_adreno_stop(void);
extern void hakios_adreno_minute(void);
extern void hakios_wifi_stop(void);
extern void hakios_wifi_quiesce(void);
extern void hakios_adsp_stop(void);
extern void hakios_adsp_quiesce(void);
extern void hakios_mpss_stop(void);
extern void hakios_mpss_quiesce(void);
extern void hakios_ddr_quiesce(void);
extern void hakios_haptic_quiesce(void);
extern void hakios_torch_quiesce(void);
extern void hakios_camera_quiesce(void);
extern void hakios_mic_quiesce(void);
extern void hakios_ufs_quiesce(void);
extern void hakios_var_save_on_return(void);   /* drivers/storage/hakios.ufs.c: the data volume into the flash */
void loader_checkpoint(uint64_t n);

/* Also referenced from the early exception vector in start.s. */
char     loader_log[LOADER_LOG_SIZE];
uint32_t loader_log_len;
static bool     loader_return_entered;

/* One L1 table and one L2 table are enough to map a single 2 MB block. */
static uint64_t loader_l1[512] __attribute__((aligned(4096)));
static uint64_t loader_l2[512] __attribute__((aligned(4096)));

static uint32_t loader_log_ring_at;      /* where the next character goes in the ring */
static bool     loader_log_wrapped;
static bool     loader_log_linear;       /* the pieces have been put in order: only appending from now on */
static char     loader_log_scratch[LOADER_LOG_RING];

/*
 * Characters come from every processor, and from interrupt handlers on top of whatever was
 * writing one. The lock is of the simplest kind, good from the first line of C code to the
 * last of a panic; whoever cannot have it for a long while (its holder is gone: a panic
 * inside this very function) goes ahead without it.
 */
static uint32_t loader_log_lock;

static void loader_log_put_locked(char c);
static void probe_line_locked(void);

/* Every this many lines written to the log, the probe's own line goes in (see probe_line_locked). */
#define PROBE_EVERY_LINES       8u
static uint32_t probe_lines;
static void loader_beat(void);

void
loader_log_putc(char c)
{
	uint64_t daif;
	bool locked = false;

	if (c == '\r') {
		return;
	}
	daif = __builtin_arm_rsr64("DAIF");
	__builtin_arm_wsr("DAIFSet", DAIFSC_IRQF | DAIFSC_FIQF);
	for (uint32_t tries = 0; !locked && tries < 10000000; tries++) {
		locked = os_atomic_cmpxchg(&loader_log_lock, 0, 1, acquire);
	}
	loader_log_put_locked(c);
	/*
	 * Every line the kernel writes is a sign of life for the loader watching from the other core:
	 * its "has the kernel gone quiet" clock then starts at the last line the kernel really wrote,
	 * rather than at the last ten-second pet of the watchdog thread (which the hang may well have
	 * taken with it). A kernel that stops writing is a kernel to look at, whatever its timers do.
	 */
	if (c == '\n') {
		loader_beat();
	}
	/*
	 * The processor probe's line, written from here rather than from a timer: a kernel that is
	 * about to stop has almost always been writing until just before it did, so the last such
	 * line names the thread that did not give the processor back -- and this works whatever
	 * became of the timer, the boot-args or the console. Only at a line break, so the line
	 * begins a line of the log.
	 */
	if (locked && c == '\n' && ++probe_lines >= PROBE_EVERY_LINES) {
		probe_lines = 0;
		probe_line_locked();
	}
	if (locked) {
		os_atomic_store(&loader_log_lock, 0, release);
	}
	__builtin_arm_wsr64("DAIF", daif);
}

/*
 * A whole line at once, under the lock: lines written from several processors at the same time
 * (tools/latency.py's "tl:" lines, a frame's on one and a touch's on another) are not mixed up.
 */
void loader_log_line(const char *line);

void
loader_log_line(const char *line)
{
	uint64_t daif;
	bool locked = false;

	daif = __builtin_arm_rsr64("DAIF");
	__builtin_arm_wsr("DAIFSet", DAIFSC_IRQF | DAIFSC_FIQF);
	for (uint32_t tries = 0; !locked && tries < 10000000; tries++) {
		locked = os_atomic_cmpxchg(&loader_log_lock, 0, 1, acquire);
	}
	for (; *line != 0; line++) {
		if (*line != '\r') {
			loader_log_put_locked(*line);
		}
	}
	if (locked) {
		os_atomic_store(&loader_log_lock, 0, release);
	}
	__builtin_arm_wsr64("DAIF", daif);
}

static void
loader_log_put_locked(char c)
{
	if (loader_log_linear || loader_log_len < LOADER_LOG_HEAD) {
		if (loader_log_len < LOADER_LOG_SIZE) {
			loader_log[loader_log_len++] = c;
		}
	} else {
		loader_log[LOADER_LOG_HEAD + loader_log_ring_at] = c;
		if (++loader_log_ring_at == LOADER_LOG_RING) {
			loader_log_ring_at = 0;
			loader_log_wrapped = true;
		}
		if (!loader_log_wrapped) {
			loader_log_len = LOADER_LOG_HEAD + loader_log_ring_at;
		}
	}
}

/*
 * "t <tid> <tid> ...": the thread each processor was running, by the id a userland line carries as
 * "[pid:tid]". The kernel has the processors' current threads anyway (processor_t.active_thread),
 * so the line costs a few loads; the log's own writer calls it every few lines, which is exactly
 * when the machine is doing something and about to say what.
 */
static void
probe_build(char *line, size_t size)
{
	size_t at = (size_t)snprintf(line, size, "t");
	unsigned cpu;

	for (cpu = 0; cpu < machine_info.logical_cpu_max && at < size - 24; cpu++) {
		processor_t processor = processor_array[cpu];
		thread_t thread = processor != NULL ? processor->active_thread : THREAD_NULL;
		uint64_t address = (uint64_t)(uintptr_t)thread;

		if (thread == THREAD_NULL || address < 0xffffff0000000000ull) {
			at += (size_t)snprintf(line + at, size - at, " -");
		} else {
			at += (size_t)snprintf(line + at, size - at, " %llu", thread_tid(thread));
		}
	}
	snprintf(line + at, size - at, "\n");
}

/* With the log's own lock held: the characters go in without taking it again. */
static void
probe_line_locked(void)
{
	char line[256];

	probe_build(line, sizeof(line));
	for (const char *c = line; *c != 0; c++) {
		loader_log_put_locked(*c);
	}
}

/* Oldest first: the head, a note about what was dropped, then the ring from its oldest character. */
static void
loader_log_linearize(void)
{
	static const char note[] = "\n\n[... the log between the first 256 KB and the last 1 MB was dropped ...]\n\n";
	uint32_t older = LOADER_LOG_RING - loader_log_ring_at, n = LOADER_LOG_HEAD;

	if (loader_log_linear) {
		return;
	}
	loader_log_linear = true;
	if (!loader_log_wrapped) {
		return;
	}
	__builtin_memcpy(loader_log_scratch, loader_log + LOADER_LOG_HEAD + loader_log_ring_at, older);
	__builtin_memcpy(loader_log_scratch + older, loader_log + LOADER_LOG_HEAD, loader_log_ring_at);
	/* the note takes the place of the oldest characters of the ring */
	__builtin_memcpy(loader_log + n, note, sizeof(note) - 1);
	n += sizeof(note) - 1;
	__builtin_memcpy(loader_log + n, loader_log_scratch + sizeof(note) - 1, LOADER_LOG_RING - (sizeof(note) - 1));
	loader_log_len = LOADER_LOG_HEAD + LOADER_LOG_RING;
}

/* Patched by the loader: { magic, PA of its return stub, checkpoint to stop at, PA - VA }. See start.s. */
extern uint64_t loader_stub_slot[4];

/*
 * For a loader that watches from another processor core while the kernel runs (it starts the
 * kernel on a core of its choice and stays on the first one): a sign of life, and where the log
 * is, so that the log of a kernel that hangs -- or dies before it has said a word through any
 * other channel -- is not lost with it. The loader finds this by its first word in the kernel
 * it has loaded. The addresses are the kernel's virtual ones, filled in by the linker and so
 * valid from the first instruction; the loader knows the distance to the physical ones.
 */
struct loader_live {
	uint64_t magic;                 /* "XNULIVE!" */
	uint64_t heartbeat;             /* goes up every HV_WDT_PET_SECONDS while the kernel is alive */
	const char *log;                /* loader_log */
	const uint32_t *log_len;        /* how much of it is in use */
	const uint32_t *log_ring_at;    /* where the ring part is being written */
	const bool *log_wrapped;        /* the ring has gone round */
	uint64_t log_head, log_ring;    /* sizes of the two parts */
	const uint64_t *recording;      /* loader_recording: { physical address, length } of a screen recording */
	volatile uint64_t stop;         /* the loader's to write: the host has asked for the run to end */
	uint64_t magic2;                /* "XNULIVE2": what follows is there (a loader may meet an older kernel) */
	const uint64_t *sound;          /* loader_sound: the same for a recording of the sound */
	/*
	 * The last context switches (osfmk/arm64/pcb.c: hk_switches): { seq, from, to } per entry, a
	 * ring this many entries round. Its last entry says which thread took a processor and did not
	 * give it back -- the one thing a stopped kernel cannot say itself.
	 */
	const void *switches;
	uint64_t switch_ring;
	const volatile uint32_t *switch_seq;
	/*
	 * bsd/kern/kern_proc.c: ten numbers -- where the process list is and where the fields of proc,
	 * proc_ro, task and thread sit -- for a loader that wants to name a thread of a stopped kernel
	 * without any of them being walked here, under locks, at the moment it stopped.
	 */
	const void *layout;
	/* bsd/kern/kern_proc.c and this file: every thread by id, with its process's name (hk_threads) */
	const void *threads;
	/*
	 * osfmk/kern/thread_call.c: the thread call whose function is running, the one that last came
	 * back, and the thread that ran it -- a kernel that stops inside a call out says so here, and
	 * the function's address resolves against this kernel's symbols.
	 */
	const volatile uint64_t *tc_func;
	const volatile uint64_t *tc_last;
	const volatile uint32_t *tc_tid;
	/* how many times the probe has run (osfmk/arm64/loader_return.c: hk_tick) */
	const volatile uint32_t *tick_count;
	/*
	 * osfmk/kern/thread_call.c: how far the worker got, as (thread id << 8) | stage. A kernel that
	 * stops between two calls has a call out that came back and no call out running, and these are
	 * the only two facts left: the stage says which line of the worker's loop it did not come back
	 * from.
	 */
	const volatile uint32_t *tc_stage;
	/*
	 * Where the processor's time went: every interrupt, the clock's own, and the idle loop
	 * (osfmk/arm64/gic_v3_irq.c, osfmk/arm/rtclock.c, osfmk/arm64/machine_routines.c,
	 * osfmk/kern/sched_prim.c). Each is a plain increment on the path it names -- no lock, no
	 * clock, nothing that can fail. A stopped machine cannot count any more, so the last numbers
	 * it wrote say whether it stopped inside idle, waiting for an interrupt that never came, or
	 * somewhere before that.
	 */
	const volatile uint64_t *irq_total;
	const volatile uint64_t *timer_irq;
	const volatile uint64_t *idle_enter;
	const volatile uint64_t *idle_wake;
	const volatile uint64_t *idle_loop;
	const volatile uint64_t *unhandled_count;       /* gic_v3_irq.c: interrupts nobody owned */
	const volatile uint32_t *unhandled_last;        /* the last of those */
	/*
	 * osfmk/arm64/pcb.c: who the clock found on the processor, one sample per timer interrupt, as
	 * { tid, pid, count, name } per thread. A machine that never idles is asked this first: the
	 * thread with most of the samples is the one that never yields.
	 */
	const void *samples;
	const volatile uint32_t *sample_total;
	const volatile uint32_t *sample_n;
	const volatile uint32_t *sample_overflow;
	/*
	 * iokit/Kernel/MiniIOMobileFramebuffer.cpp: who last handed a frame to the panel, and how many
	 * frames have been handed over. The screen is the one thing the loader cannot observe while the
	 * kernel runs, so the driver keeps the answer where the loader can reach it.
	 */
	const volatile uint32_t *fb_pid;
	const volatile uint32_t *fb_swaps;
	const volatile uint32_t *fb_frames;
	const void *fb_comm;
	/*
	 * The same count kept over time: one entry every 32 ticks, so a loader that sees the number at
	 * the end can still tell a screen that was never drawn from one that stopped being drawn.
	 */
	const volatile uint32_t *fb_hist;
	const volatile uint32_t *fb_hist_n;
	/*
	 * The stack sampler (user_exception_trace.c): how many process names it was armed with and at
	 * what second it is to fire. Zero names means it never armed, which is a different fault from
	 * arming and finding nothing -- and from the log alone the two are indistinguishable, because
	 * the line that would say so is the first thing a full log throws away.
	 */
	const volatile uint32_t *ustacks_armed;
	const volatile uint32_t *ustacks_at;
	/*
	 * bsd/dev/hakios.apfs_check.c, asked from the thread that is about to hand control back:
	 * what the filesystem the system was left with says. A boot that cannot write its own state
	 * down looks exactly like a boot that is merely slow, and only a write can tell the two
	 * apart -- so one is attempted, where nothing else is waiting for the answer.
	 */
	const volatile uint32_t *fs_probe_state;
	const volatile int *fs_root_errno;
	const volatile int *fs_var_errno;
	const volatile int *fs_mobile_errno;
	const volatile int *fs_cont_errno;
	const volatile int *fs_create_errno;
	const volatile uint64_t *fs_root_flags;
	const volatile uint64_t *fs_var_flags;
	const volatile uint64_t *fs_var_blocks;
	const volatile uint64_t *fs_var_bfree;
	const volatile uint64_t *fs_var_files;
	const volatile uint64_t *fs_var_ffree;
	const void *fs_root_type;
	const void *fs_var_type;
	/*
	 * bsd/dev/arm/systemcalls.c: every failed system call of the run, counted by call and by error.
	 * The console keeps ten lines, which is what was failing in the last hundredth of a second; a
	 * boot that never finishes is asked what has been failing since it started.
	 */
	const void *sysfail;            /* { syscode, err, count, -, name[24], - } per slot, 48 bytes */
	const volatile uint32_t *sysfail_n;
	/*
	 * The same failures once more, with the two things a count cannot carry: which process was
	 * looking, and at which path. A boot that never finishes is not failing at everything; it
	 * is failing at one thing, ten thousand times, and the path is its name.
	 */
	const void *procfail;           /* { comm[16], path[88], syscode, err, count, - } per slot */
	const volatile uint32_t *procfail_n;
	/* this file: the plan, { at, fired, kills, pid, stage, fired at } per slot, and the name of each */
	const volatile uint32_t *nudge;
	/* this file: the name each slot of the plan is for, sixteen bytes each, and how many there are */
	const void *nudge_names;
	const volatile uint32_t *nudge_n;
	/* this file: how many times each of four processes started, { starts, pid, there } */
	const volatile uint32_t *gen;
	/* this file: uptime at the last tick, and when control went back to the loader */
	const volatile uint32_t *tick_last;
	const volatile uint32_t *return_at;
	/* this file: which processes have appeared, by pid and name, and how many in all */
	const void *start;              /* { pid, comm[16], - } per slot, 20 bytes */
	const volatile uint32_t *start_total;
	const volatile uint32_t *pid_max;
	/* bsd/dev/hakios.apfs_check.c: what the first boot has made on disk, one path a slot */
	const void *fspaths;            /* { path[96], size, err, kind } per slot, 112 bytes */
	const volatile uint32_t *fspath_n;
	/*
	 * osfmk/arm64/user_exception_trace.c: the user stacks of the processes the boot arguments named,
	 * taken once and left in the image. Printed instead, they never arrived: the console is shared
	 * with every other line the kernel writes. { magic, count, slide, procs, at, rows[] }.
	 */
	const void *ustack_blk;
	/*
	 * bsd/dev/arm/systemcalls.c: every call the run made, counted by process and by number, Unix
	 * and Mach alike. { pid, code, count, -, comm[20] } per slot, 36 bytes.
	 */
	const void *syscnt;
	const volatile uint32_t *syscnt_n;
	/*
	 * bsd/dev/arm/systemcalls.c: what one process asked the file system for, one distinct
	 * (call, error, path) a slot. { comm[12], name[16], path[56], code, err, count } = 96 bytes.
	 */
	const void *trace;
	const volatile uint32_t *trace_n;
	/*
	 * bsd/dev/arm/systemcalls.c: who was born and who left, in the order it happened. A process
	 * that appears and disappears between two photographs says nothing anywhere else -- the console
	 * it might have used was never its own. A ring: what is kept is the end of the run.
	 * { comm[16], path[48], arg0[32], arg1[40], pid, parent, kind, status } = 152 bytes.
	 */
	const void *proclog;
	const volatile uint32_t *proclog_seq;
	const volatile uint32_t *proclog_n;
	/* iokit/Kernel/MiniIOMobileFramebuffer.cpp: what the last frame the compositor gave it held */
	const volatile uint32_t *surf_lit;      /* sampled pixels that were not black */
	const volatile uint32_t *surf_seen;     /* how many pixels were sampled at all */
	const volatile uint32_t *surf_best;     /* the brightest of them, 0 to 255 */
	const volatile uint32_t *surf_bx;       /* the column it stood in */
	const volatile uint32_t *surf_by;       /* and the row */
	/* ... and the shape of the surface the frame was painted from */
	const volatile uint32_t *surf_w;        /* width of that surface */
	const volatile uint32_t *surf_h;        /* ... and its height */
};

volatile uint64_t hk_irq_total;         /* gic_v3_irq.c: every interrupt this processor took */
volatile uint64_t hk_timer_irq;         /* rtclock.c: the clock's */
volatile uint64_t hk_idle_enter;        /* machine_routines.c: machine_idle() entered */
volatile uint64_t hk_idle_wake;         /* ... and returned, which means the processor woke */
volatile uint64_t hk_idle_loop;         /* sched_prim.c: passes round processor_idle's loop */

/*
 * A screen recording (the display driver makes one with boot-arg rec_secs): where it is, for the
 * loader to hand to the host once the kernel is back. { physical address, bytes, kernel address }.
 */
uint64_t loader_recording[3];
/* ... and of the sound (/dev/hakios-audio makes one with boot-arg rec_sound). */
uint64_t loader_sound[3];

/* osfmk/arm64/pcb.c: the ring of last context switches, for the loader to read when this stops. */
extern char hk_switches[];
extern volatile uint32_t hk_switch_seq;
extern int hk_switch_enabled;

/* osfmk/kern/thread_call.c: the call out that is running, and the one that last came back. */
extern uint64_t hk_tc_func;
extern uint64_t hk_tc_last;
extern uint32_t hk_tc_tid;
extern uint32_t hk_tc_stage;    /* (thread id << 8) | how far its worker got */
extern uint64_t gic_unhandled_count;    /* osfmk/arm64/gic_v3_irq.c: interrupts no driver owned */
extern char hk_samples[];               /* osfmk/arm64/pcb.c: the histogram of who was on the core */
extern volatile uint32_t hk_sample_total, hk_sample_n, hk_sample_overflow;
extern uint32_t hk_fb_pid;              /* iokit/Kernel/MiniIOMobileFramebuffer.cpp: who draws */
extern char hk_fb_comm[16];
extern volatile uint32_t hk_fb_surfw, hk_fb_surfh;
extern volatile uint32_t hk_fb_swaps, hk_fb_frames;
/* the same driver: what the last frame it was handed actually held */
extern volatile uint32_t hk_surf_lit, hk_surf_seen, hk_surf_best, hk_surf_bx, hk_surf_by;
/* this file, further down: the same count kept over time (hk_tick) */
extern uint32_t hk_fb_hist[];
/* osfmk/arm64/user_exception_trace.c: whether the stack sampler armed, and when it fires */
extern uint32_t hk_ustacks_armed, hk_ustacks_at;
extern uint32_t hk_fb_hist_n;
extern uint32_t gic_last_unhandled;
/* this file, further down: how many times the probe has run. */
extern uint32_t hk_tick_count;

/* bsd/kern/kern_proc.c: where the process and thread lists are, and where their fields sit. */
extern uint64_t hk_layout[10];
extern void hk_publish_layout(void);

/* bsd/dev/hakios.apfs_check.c: the filesystem the system was left with, asked through VFS. */
extern volatile int hk_fs_root_errno, hk_fs_var_errno, hk_fs_mobile_errno, hk_fs_cont_errno,
    hk_fs_create_errno;
extern volatile uint64_t hk_fs_root_flags, hk_fs_var_flags;
extern volatile uint64_t hk_fs_var_blocks, hk_fs_var_bfree, hk_fs_var_files, hk_fs_var_ffree;
extern char hk_fs_root_type[16], hk_fs_var_type[16];
extern volatile uint32_t hk_fs_probe_state;
extern void hakios_fs_probe(void);

/* bsd/dev/arm/systemcalls.c: failed system calls, counted by call and error. */
struct hk_procfail {
	char comm[16];
	char path[88];
	uint32_t syscode, err, count, reserved;
};

struct hk_sysfail {
	uint32_t syscode;
	uint32_t err;
	uint32_t count;
	uint32_t reserved;
	char name[24];
	uint32_t reserved2[2];
};
extern struct hk_sysfail hk_sysfail[];
extern uint32_t hk_sysfail_n;

/* bsd/dev/arm/systemcalls.c: the same failures, by process and by path. */
extern struct hk_procfail hk_procfail[];
extern uint32_t hk_procfail_n;

/*
 * The names of the threads, for a loader that finds this kernel stopped. It cannot walk the lists
 * itself: a process and a thread live in the kernel's heap, which is mapped at addresses of its own
 * (VM_MIN_KERNEL_ADDRESS, 0xffffffe000000000 and up), not in the image's window (0xfffffff0...), so
 * "physical = virtual + the image's slide" -- the conversion the loader makes for everything in the
 * image, the log and the switch ring included -- does not hold for them. The table is therefore
 * filled here, while the kernel still runs: bsd/kern/kern_proc.c walks allproc (a thread is not in
 * that list; a task's threads are) and this side adds each task's threads. The loader reads what the
 * last fill left.
 */
#define HK_THREAD_ROWS  768

struct hk_thread_row {
	uint32_t tid;                   /* thread->thread_id: the number the switch ring carries */
	uint32_t pid;                   /* its process's id; 0 for the kernel's own threads */
	uint32_t options;               /* thread->options: TH_OPT_IDLE_THREAD says an idle thread */
	uint32_t reserved;
	char comm[16];                  /* its process's name (p_comm) */
	uint64_t continuation;          /* thread->continuation: where a waiting thread resumes */
	/*
	 * thread->last_run_time, in whole seconds since boot: the last instant this thread had a
	 * processor. A process whose newest thread ran at the four hundred and seventieth second is a
	 * process that was working when the window closed; one whose newest thread ran at the two
	 * hundredth is a process that has been asleep for four minutes, whatever its state says.
	 */
	uint32_t last_run_s;
	uint32_t pad;
};

struct hk_thread_table {
	volatile uint32_t count;        /* rows the last walk that finished wrote */
	uint32_t cap;
	volatile uint32_t procs;        /* processes that walk saw */
	volatile uint32_t walking;      /* 1 while a walk is in progress: a stopped kernel leaves it 1 */
	volatile uint32_t next;         /* rows that walk has written so far */
	struct hk_thread_row rows[HK_THREAD_ROWS];
};

struct hk_thread_table hk_threads = { .cap = HK_THREAD_ROWS };

extern void hk_snapshot_threads(void);

/*
 * How many times a process has started, not just whether it is there.
 *
 * A name in the process list at one instant says the process exists; it does not say that it is the
 * one that was there a minute ago. A daemon that dies and is started again by launchd looks, in every
 * other number this kernel keeps, exactly like a daemon that is merely slow -- and a boot that never
 * finishes is the second fault far more often than the first. These four are the ones such a boot
 * either gets past or does not.
 */
#define HK_GEN_SLOTS 6
uint32_t hk_gen[HK_GEN_SLOTS][4];       /* { starts, pid, there at the last walk, uid } */
static const char hk_gen_names[HK_GEN_SLOTS][20] = {
	"lsd", "SpringBoard", "backboardd", "installd", "containermanagerd", "runningboardd"
};

void
hk_gen_seen(const char *comm, uint32_t pid, uint32_t uid)
{
	uint32_t i;

	for (i = 0; i < HK_GEN_SLOTS; i++) {
		const char *w = hk_gen_names[i];
		size_t j = 0;

		while (w[j] != 0 && comm[j] == w[j]) {
			j++;
		}
		if (w[j] != 0) {
			continue;
		}
		if (hk_gen[i][1] != pid) {
			hk_gen[i][0]++;
			hk_gen[i][1] = pid;
		}
		hk_gen[i][2] = 1;
		hk_gen[i][3] = uid;
		return;
	}
}
  /* bsd/kern/kern_proc.c: the walk, under the list's lock */

/*
 * Where the run actually got to, in seconds of uptime.
 *
 * Every other number on the screen is relative: frames, ticks, samples. A tick that stops being
 * re-armed freezes all of them at the moment it stopped, and the loader then divides the frames by
 * the age the frozen tick claims -- which reads as a healthy frame rate on a machine that finished
 * its run ten minutes ago. Two absolute times settle it: when the tick last ran, and when control
 * came back.
 */
uint32_t hk_tick_last_s;
uint32_t hk_return_s;

static void
hk_note_uptime(uint32_t *into)
{
	uint64_t ns = 0;

	absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
	*into = (uint32_t)(ns / 1000000000ull);
}

/*
 * Who has appeared, newest last.
 *
 * A boot that stops is usually not failing at everything: something is being started over and over,
 * and each start costs a fork, an exec and a whole dyld run. Counting the processes that exist says
 * nothing -- a start loop keeps that count steady while it burns the machine. This keeps the highest
 * pid seen and the last few names that took a new one, and the name is the loop's name.
 */
#define HK_START_SLOTS  8
#define HK_START_STRIDE 5               /* { pid, comm[16] }: five words a slot */
uint32_t hk_start[HK_START_SLOTS][HK_START_STRIDE];
uint32_t hk_start_total;
uint32_t hk_pid_max;

void
hk_start_seen(const char *comm, uint32_t pid)
{
	uint32_t slot, i;
	char *into;

	if (pid <= hk_pid_max) {
		return;                 /* older than the newest: here before, or a number given back and reused */
	}
	hk_pid_max = pid;
	slot = hk_start_total % HK_START_SLOTS;
	hk_start[slot][0] = pid;
	into = (char *)&hk_start[slot][1];
	for (i = 0; i < 16; i++) {
		into[i] = 0;
	}
	for (i = 0; i < 15 && comm[i] != 0; i++) {
		into[i] = comm[i];
	}
	hk_start_total++;               /* last: the slot is whole before the count says it is there */
}

void
hk_threads_begin(void)
{
	/*
	 * The count is not cleared: a walk that never finishes -- the kernel stopping in the middle of
	 * one is exactly the case this table exists for -- would otherwise leave nothing at all. Only
	 * the walk's own cursor starts over, and "walking" says it did not get to the end.
	 */
	hk_threads.next = 0;
	/* nobody is anywhere until this walk finds them: a process that died is not "still there" */
	{
		uint32_t i;

		for (i = 0; i < HK_GEN_SLOTS; i++) {
			hk_gen[i][2] = 0;
		}
	}
	hk_threads.walking = 1;
}

void
hk_threads_end(uint32_t procs)
{
	hk_threads.count = hk_threads.next;     /* the rows first, then the two numbers that describe them */
	hk_threads.procs = procs;
	hk_threads.walking = 0;
}

void
hk_note_task_threads(void *taskp, uint32_t pid, const char *comm)
{
	task_t task = (task_t)taskp;
	thread_t th;

	if (task == TASK_NULL) {
		return;
	}
	queue_iterate(&task->threads, th, thread_t, task_threads) {
		uint32_t n = hk_threads.next;
		struct hk_thread_row *row;
		size_t i;

		if (n >= HK_THREAD_ROWS) {
			return;
		}
		row = &hk_threads.rows[n];
		row->tid = (uint32_t)th->thread_id;
		row->pid = pid;
		row->options = th->options;
		/*
		 * thread->state at the instant of the walk: TH_RUN (0x04) means the scheduler considers it
		 * runnable right now, TH_WAIT (0x01) means it is parked on something. A process whose only
		 * thread is TH_RUN and which is nevertheless not drawing is a process that never gets the
		 * processor; one whose thread is TH_WAIT is a process waiting for something to happen.
		 * Those are different faults, and this bit is what tells them apart.
		 */
		row->reserved = (uint32_t)th->state;
		for (i = 0; i + 1 < sizeof(row->comm) && comm[i] != 0; i++) {
			row->comm[i] = comm[i];
		}
		row->comm[i] = 0;
		row->continuation = (uint64_t)(uintptr_t)th->continuation;
		{
			uint64_t ns = 0;

			absolutetime_to_nanoseconds((uint64_t)th->last_run_time, &ns);
			row->last_run_s = (uint32_t)(ns / 1000000000ull);
			row->pad = 0;
		}
		hk_threads.next = n + 1;        /* a row is whole before the cursor says it is there */
	}
}

/* defined further down, next to the tick that uses it */
extern uint32_t hk_nudge[4][6];
extern char hk_nudge_names[4][24];
extern char hk_fspath_tab[];            /* bsd/dev/hakios.apfs_check.c: the disk, path by path */
extern uint32_t hk_fspath_n;
extern uint32_t hk_plan_n;
extern char hk_ustack_blk[];            /* osfmk/arm64/user_exception_trace.c: the sample, row by row */
extern char hk_syscnt[];                /* bsd/dev/arm/systemcalls.c: what was asked for, and how often */
extern uint32_t hk_syscnt_n;
extern char hk_trace[];                 /* bsd/dev/arm/systemcalls.c: one process's file calls, in order */
extern uint32_t hk_trace_n;
extern char hk_proclog[];               /* bsd/dev/arm/systemcalls.c: who was born, and who left */
extern uint32_t hk_proclog_seq, hk_proclog_n;

struct loader_live loader_live = {
	.magic = 0x214556494c554e58ULL, .log = loader_log, .log_len = &loader_log_len, .log_ring_at = &loader_log_ring_at,
	.log_wrapped = &loader_log_wrapped, .log_head = LOADER_LOG_HEAD, .log_ring = LOADER_LOG_RING,
	.recording = loader_recording,
	.magic2 = 0x324556494c554e58ULL, .sound = loader_sound,
	.switches = hk_switches, .switch_ring = 64, .switch_seq = &hk_switch_seq,
	.layout = hk_layout,
	.threads = &hk_threads,
	.tc_func = &hk_tc_func, .tc_last = &hk_tc_last, .tc_tid = &hk_tc_tid, .tc_stage = &hk_tc_stage,
	.tick_count = &hk_tick_count,
	.irq_total = &hk_irq_total, .timer_irq = &hk_timer_irq,
	.idle_enter = &hk_idle_enter, .idle_wake = &hk_idle_wake, .idle_loop = &hk_idle_loop,
	.unhandled_count = &gic_unhandled_count, .unhandled_last = &gic_last_unhandled,
	.samples = hk_samples, .sample_total = &hk_sample_total, .sample_n = &hk_sample_n,
	.sample_overflow = &hk_sample_overflow,
	.fb_pid = &hk_fb_pid, .fb_swaps = &hk_fb_swaps, .fb_frames = &hk_fb_frames,
	.fb_comm = hk_fb_comm,
	.fb_hist = hk_fb_hist, .fb_hist_n = &hk_fb_hist_n,
	.ustacks_armed = &hk_ustacks_armed, .ustacks_at = &hk_ustacks_at,
	.fs_probe_state = &hk_fs_probe_state,
	.fs_root_errno = &hk_fs_root_errno, .fs_var_errno = &hk_fs_var_errno,
	.fs_mobile_errno = &hk_fs_mobile_errno, .fs_cont_errno = &hk_fs_cont_errno,
	.fs_create_errno = &hk_fs_create_errno,
	.fs_root_flags = &hk_fs_root_flags, .fs_var_flags = &hk_fs_var_flags,
	.fs_var_blocks = &hk_fs_var_blocks, .fs_var_bfree = &hk_fs_var_bfree,
	.fs_var_files = &hk_fs_var_files, .fs_var_ffree = &hk_fs_var_ffree,
	.fs_root_type = hk_fs_root_type, .fs_var_type = hk_fs_var_type,
	.sysfail = hk_sysfail, .sysfail_n = &hk_sysfail_n,
	.ustack_blk = hk_ustack_blk,
	.syscnt = hk_syscnt, .syscnt_n = &hk_syscnt_n,
	.procfail = hk_procfail, .procfail_n = &hk_procfail_n,
	.nudge = hk_nudge, .nudge_names = hk_nudge_names, .nudge_n = &hk_plan_n,
	.gen = hk_gen,
	.tick_last = &hk_tick_last_s,
	.return_at = &hk_return_s,
	.start = hk_start, .start_total = &hk_start_total, .pid_max = &hk_pid_max,
	.fspaths = hk_fspath_tab, .fspath_n = &hk_fspath_n,
	.trace = hk_trace, .trace_n = &hk_trace_n,
	.proclog = hk_proclog, .proclog_seq = &hk_proclog_seq, .proclog_n = &hk_proclog_n,
	.surf_lit = &hk_surf_lit, .surf_seen = &hk_surf_seen, .surf_best = &hk_surf_best,
	.surf_bx = &hk_surf_bx, .surf_by = &hk_surf_by,
	.surf_w = &hk_fb_surfw, .surf_h = &hk_fb_surfh,
};


/* One more line in the log: the sign of life the loader watches is the kernel's own output. */
static void
loader_beat(void)
{
	loader_live.heartbeat++;
}

/* Valid from the first instruction of C code: does not depend on gVirtBase/gPhysBase being set up. */
static inline uint64_t
static_kvtophys(const void *va)
{
	return (uint64_t)va + loader_stub_slot[3];
}

/*
 * Jump to the loader's return stub. reason: 0 = orderly end, 2 = checkpoint.
 * Returns only if no loader is listening.
 */
static void
loader_jump(uint64_t reason, uint64_t code)
{
#if ARM_PGSHIFT == 12
	uint64_t stub = loader_stub_slot[1];
	uint64_t tcr, t0sz;
	uint32_t own_core = 0;

	if (stub == 0 || loader_return_entered) {
		return;
	}

	tcr = __builtin_arm_rsr64("TCR_EL1");
	t0sz = tcr & 0x3f;
	/* The TTBR0 walk must start at L1 (1 GB per entry) and reach the stub. */
	if (t0sz < 25 || t0sz > 33 || (stub >> (64 - t0sz)) != 0) {
		return;
	}
	loader_return_entered = true;
#if defined(GENERIC_GIC_V3_IRQ)
	gic_v3_irq_quiesce();
	/*
	 * With a core of its own (bootcpu=) the kernel does not go back into the loader's code on
	 * this processor: the stub leaves the log where the loader's core finds it and has the
	 * firmware switch this one off. It must go as the other cores do (psci_smp_cpu_off()), with
	 * nothing pending: after a panic the "stop" signal and the timer are.
	 */
	if (PE_parse_boot_argn("bootcpu", &own_core, sizeof(own_core))) {
		__builtin_arm_wsr64("CNTV_CTL_EL0", CNTV_CTL_EL0_IMASKED);
		gic_v3_irq_cpu_shutdown();
	}
#endif

	loader_l1[stub >> 30] = static_kvtophys(loader_l2) | ARM_TTE_TYPE_TABLE | ARM_TTE_VALID;
	loader_l2[(stub >> 21) & 0x1ff] = (stub & ~0x1fffffULL) | ARM_TTE_VALID | ARM_TTE_TYPE_BLOCK |
	    ARM_TTE_BLOCK_AF | ARM_TTE_BLOCK_SH(SH_OUTER_MEMORY) | ARM_TTE_BLOCK_AP(AP_RWNA) |
	    ARM_TTE_BLOCK_ATTRINDX(CACHE_ATTRINDX_WRITEBACK);

	/*
	 * The stub turns the MMU off, and on real hardware dirty cache lines do
	 * not survive that: write the log back to RAM first.
	 */
	for (uintptr_t p = (uintptr_t)loader_log & ~63UL; p < (uintptr_t)loader_log + loader_log_len; p += 64) {
		__asm__ volatile ("dc cvac, %0" : : "r" (p));
	}
	/* ... and a screen recording, and the note of where it is */
	for (uintptr_t p = loader_recording[2] & ~63UL; p < loader_recording[2] + loader_recording[1]; p += 64) {
		__asm__ volatile ("dc cvac, %0" : : "r" (p));
	}
	__asm__ volatile ("dc cvac, %0" : : "r" ((uintptr_t)loader_recording));
	__asm__ volatile ("dc cvac, %0" : : "r" ((uintptr_t)loader_recording + 16));
	for (uintptr_t p = loader_sound[2] & ~63UL; p < loader_sound[2] + loader_sound[1]; p += 64) {
		__asm__ volatile ("dc cvac, %0" : : "r" (p));
	}
	__asm__ volatile ("dc cvac, %0" : : "r" ((uintptr_t)loader_sound));
	__asm__ volatile ("dc cvac, %0" : : "r" ((uintptr_t)loader_sound + 16));
	__asm__ volatile ("dsb sy");

	register uint64_t r_ttbr0 __asm__("x0") = static_kvtophys(loader_l1);
	register uint64_t r_log __asm__("x2") = static_kvtophys(loader_log);
	register uint64_t r_len __asm__("x3") = loader_log_len;
	register uint64_t r_tcr __asm__("x4") = tcr;
	register uint64_t r_stub __asm__("x5") = stub;
	register uint64_t r_reason __asm__("x6") = reason;
	register uint64_t r_code __asm__("x7") = code;

	__asm__ volatile (
                "msr DAIFSet, #0xf\n"
                "bic x4, x4, #0x80\n"           /* TCR_EL1.EPD0: allow TTBR0 walks */
                "msr TCR_EL1, x4\n"
                "msr TTBR0_EL1, x0\n"
                "isb\n"
                "tlbi vmalle1\n"
                "dsb sy\n"
                "isb\n"
                "mov x0, x2\n"
                "mov x1, x3\n"
                "mov x2, x6\n"
                "mov x3, x7\n"
                "br x5\n"
                : : "r" (r_ttbr0), "r" (r_log), "r" (r_len), "r" (r_tcr), "r" (r_stub), "r" (r_reason), "r" (r_code));
	__builtin_unreachable();
#else
	(void)reason; (void)code;
#endif /* ARM_PGSHIFT == 12 */
}

extern char *debug_buf_base, *debug_buf_ptr;

/* bsd/sys/msgbuf.h (not includable from osfmk) */
struct msgbuf {
	int   msg_magic;
	int   msg_size;
	int   msg_bufx;         /* write pointer */
	int   msg_bufr;         /* read pointer */
	char *msg_bufc;         /* buffer */
};
extern struct msgbuf *msgbufp;

static void
loader_log_puts(const char *s)
{
	for (; *s; s++) {
		loader_log_putc(*s);
	}
}

/*
 * Everything printf()/IOLog()/os_log wrote ends up in the kernel message
 * buffer (what dmesg shows), whether or not a console displayed it.
 */
static void
loader_log_append_msgbuf(void)
{
	struct msgbuf *mb = msgbufp;

	if (mb == NULL || mb->msg_bufc == NULL || mb->msg_size <= 0 || mb->msg_bufx < 0 || mb->msg_bufx > mb->msg_size) {
		return;
	}
	loader_log_puts("\n--- kernel message buffer ---\n");
	/* oldest data first: [bufx, size) is only meaningful once the buffer has wrapped */
	for (int pass = 0; pass < 2; pass++) {
		int from = pass == 0 ? mb->msg_bufx : 0;
		int to = pass == 0 ? mb->msg_size : mb->msg_bufx;
		for (int i = from; i < to; i++) {
			if (mb->msg_bufc[i] != 0) {
				loader_log_putc(mb->msg_bufc[i]);
			}
		}
	}
}

void
loader_return(void)
{
#if defined(GENERIC_PSCI_SMP)
	/*
	 * With more than one processor: the others switch themselves off first, and the rest of
	 * this is done by the boot processor, the one the loader gave us. This call comes back
	 * on that processor only (on another one it has it call loader_return() in its turn).
	 */
	psci_smp_stop_others();
#endif
	hakios_ufs_quiesce();          /* this kernel's requests to the storage done, UEFI's list as it was, for the log */
	hakios_adreno_quiesce();       /* the GPU block, if it was started, has tables in memory that is about to be reused */
	hakios_wifi_quiesce();         /* the Wi-Fi DSP, if it still runs (a panic), is not left to itself */
	hakios_adsp_quiesce();         /* nor the audio DSP */
	hakios_mpss_quiesce();         /* nor the modem */
	hakios_ddr_quiesce();          /* and the vote for the memory's bandwidth taken away */
	hakios_haptic_quiesce();       /* the vibration motor's chip back into reset, if it was let out */
	hakios_torch_quiesce();        /* the flashlight off, if it was lit */
	hakios_camera_quiesce();       /* the camera powered down, if it was powered up */
	hakios_mic_quiesce();          /* (what the microphones' path did, said again: it happens in the log's middle) */
	/*
	 * A panic's text is first collected in the panic buffer and only later
	 * flushed to the console; if the console itself is what failed, that
	 * never happens. Append the buffer so the loader gets it either way.
	 */
	/*
	 * The two numbers that decide whether anything the system drew could have reached the panel: the address
	 * the loader put in the boot arguments, and the address the kernel's console is writing to (with the
	 * physical page it mapped, if it mapped one, and 0 if it took the number for an address of its own).
	 */
	{
		extern struct vc_info vinfo;
		extern volatile uint32_t hk_fb_drawn, hk_fb_nosurface, hk_fb_otherformat, hk_fb_lastlayers;
		extern volatile uint32_t hk_dl_rows, hk_dl_badrect, hk_dl_nohold, hk_dl_far, hk_dl_empty, hk_dl_offpanel;
		extern volatile uint64_t hk_fb_base, hk_fb_surf, hk_fb_was, hk_fb_now;
		extern volatile uint64_t hk_fb_moved, hk_fb_from, hk_fb_phys;
		extern volatile uint64_t hk_fb_phys_of_base, hk_alt_base, hk_alt_phys;
		extern volatile uint32_t hk_alt_readback, hk_alt_mark, hk_alt_used;
		extern volatile uint32_t hk_fb_rebases, hk_fb_entered, hk_mark_frames;
		extern volatile uint32_t hk_mark_row;
		extern volatile uint64_t hk_mark_read;
		extern volatile uint32_t hk_fb_panelw, hk_fb_panelh, hk_fb_rowbytes, hk_fb_dispw, hk_fb_disph;
		extern volatile uint32_t hk_fb_surfw, hk_fb_surfh, hk_fb_surfstride, hk_fb_surfpf;
		extern volatile uint32_t hk_surf_lit, hk_surf_seen, hk_surf_best, hk_surf_bx, hk_surf_by, hk_surf_at;

		printf("hk: glass pe %llx console %llx physical %llx off %llx, %ux%u stride %u\n",
		    (uint64_t) PE_state.video.v_baseAddr, (uint64_t) vinfo.v_baseaddr,
		    (uint64_t) vinfo.v_physaddr, (uint64_t) PE_state.video.v_offset, vinfo.v_width, vinfo.v_height, vinfo.v_rowbytes);
		printf("hk: frames %u asked, %u drawn, %u with no surface, %u in another format, last frame's layers %x\n",
		    hk_fb_frames, hk_fb_drawn, hk_fb_nosurface, hk_fb_otherformat, hk_fb_lastlayers);
		printf("hk: fb base %llx, panel %ux%u stride %u, display %ux%u\n",
		    hk_fb_base, hk_fb_panelw, hk_fb_panelh, hk_fb_rowbytes, hk_fb_dispw, hk_fb_disph);
		printf("hk: %u swaps reached the driver, %u of them put a frame on the panel\n", hk_fb_entered, hk_fb_frames);
		printf("hk: %u frames painted a green band at row %u, width %u; reading it back gives %x\n",
		    hk_mark_frames, hk_mark_row, hk_fb_rowbytes / 4, (uint32_t) hk_mark_read);
		printf("hk: %u frames left a green mark in the corner of the address it paints into\n", hk_mark_frames);
		printf("hk: fb followed to %llx, %u times; it began at %llx\n", hk_fb_now, hk_fb_rebases, hk_fb_was);
		printf("hk: fb moved to %llx from %llx, physical %llx\n", hk_fb_moved, hk_fb_from, hk_fb_phys);
		printf("hk: surface %llx %ux%u %08x stride %u; %u rows put on the panel\n",
		    hk_fb_surf, hk_fb_surfw, hk_fb_surfh, hk_fb_surfpf, hk_fb_surfstride, hk_dl_rows);
		printf("hk: the surface it painted from held %u of %u sampled pixels that were not black, brightest %x at %u,%u (frame %u)\n",
		    hk_surf_lit, hk_surf_seen, hk_surf_best, hk_surf_bx, hk_surf_by, hk_surf_at);
		extern unsigned long hk_console_kept_off;
		extern unsigned long hk_console_drawn;

		/* one of these is one full-panel scroll; the first number is what the boot was spared */
		printf("hk: %u lines of console text were drawn on the panel; %u were left off it\n",
		    (unsigned int) hk_console_drawn, (unsigned int) hk_console_kept_off);

		printf("hk: stopped before a row: off surface %u, past its memory %u, too far %u, no area %u, off panel %u\n",
		    hk_dl_badrect, hk_dl_nohold, hk_dl_far, hk_dl_empty, hk_dl_offpanel);


		/*
		 * The last line of the log, and the only one that is certain to be on the page: the loader
		 * lifts the newest line out of the ring by its time, and everything printed above this went
		 * into a buffer that had already gone round within the first half-minute of the run.
		 *
		 *   up, tick  when the window closed and when the tick last ran. A tick that stopped being
		 *             re-armed freezes every other count at the moment it stopped, and the two
		 *             numbers apart say so in one glance.
		 *   frames    how many frames have reached the panel. The boot logo was put there once and
		 *             this kept climbing at fifty-odd a second; a number that stopped climbing says
		 *             the compositor stopped, and the second it stopped at is the second to look at.
		 *   cpu       what one processor is worth right now: two million dependent multiply-adds
		 *             that stay in registers, then two hundred thousand stores to one volatile word.
		 *             A 2.8 GHz core does the first in a few milliseconds and the second in about
		 *             one; a core whose data cache is not on pays DRAM for every store, and a core
		 *             left at a few hundred megahertz pays thirty times over for both.
		 */
		{
			uint64_t a = 1, b = 3, n, t0 = 0, t1 = 0, t2 = 0;
			volatile uint64_t v = 1;

			absolutetime_to_nanoseconds(mach_absolute_time(), &t0);
			for (n = 0; n < 2000000; n++) {
				a = a * 3 + b;
				b ^= a >> 7;
			}
			__asm__ volatile ("" : "+r" (a), "+r" (b));
			absolutetime_to_nanoseconds(mach_absolute_time(), &t1);
			for (n = 0; n < 200000; n++) {
				v = v * 3 + 1;
			}
			__asm__ volatile ("" : "+r" (v));
			absolutetime_to_nanoseconds(mach_absolute_time(), &t2);
			extern volatile uint32_t hk_surf_lit, hk_surf_seen, hk_surf_best, hk_surf_bx, hk_surf_by;

			printf("hknum: up %us, tick %us, frames %u, console %u drawn %u held back\n",
			    (unsigned)hk_return_s, (unsigned)hk_tick_last_s, (unsigned)hk_fb_frames,
			    (unsigned)hk_console_drawn, (unsigned)hk_console_kept_off);
			printf("hknum: cpu 2M add %llu us, 200k store %llu us, surface %u lit of %u, brightest %u at %u,%u\n",
			    (t1 - t0) / 1000, (t2 - t1) / 1000,
			    (unsigned)hk_surf_lit, (unsigned)hk_surf_seen, (unsigned)hk_surf_best,
			    (unsigned)hk_surf_bx, (unsigned)hk_surf_by);
		}
	}
	loader_log_linearize();
	/*
	 * Publish the frame-cost samples where the loader actually reads.
	 *
	 * Everything appended after linearize() lands in [HEAD+RING, SIZE), only
	 * 256 KB. print_kernel_log() stops its mapping at total = HEAD+RING, so
	 * that whole span is invisible to it; and loader_log_append_msgbuf()
	 * fills all 256 KB first, after which loader_log_putc() silently drops
	 * every later character. That is why neither "== THE FRAME COST ==" nor
	 * the msgbuf itself ever appeared on the glass.
	 *
	 * print_touch_lines() instead reads the first 512 KB straight from the
	 * base of the log. Reserve 1 KB at the end of the 256 KB head and put the
	 * report there, every line prefixed "touch_ft:" so the loader keeps it.
	 * Clean it out of this core's data cache: the loader reads from another.
	 */
	{
		extern char hk_fb_report[320];
		char *slot = loader_log + LOADER_LOG_HEAD - 1024;
		uint32_t i;
		uintptr_t a;

		for (i = 0; i < 1024; i++) {
			slot[i] = '\n';
		}
		if (hk_fb_report[0] != 0) {
			for (i = 0; i < sizeof(hk_fb_report) - 1 && hk_fb_report[i] != 0; i++) {
				slot[16 + i] = hk_fb_report[i];
			}
		} else {
			static const char none[] = "touch_ft: fb NO SAMPLES (show() never reached 64 frames)\n";

			for (i = 0; none[i] != 0; i++) {
				slot[16 + i] = none[i];
			}
		}
		for (a = (uintptr_t) slot; a < (uintptr_t) slot + 1024; a += 64) {
			__asm__ volatile ("dc cvac, %0" : : "r" (a) : "memory");
		}
		__asm__ volatile ("dsb sy" ::: "memory");
	}
	if (!loader_return_entered) {
		loader_log_append_msgbuf();
	}
	if (!loader_return_entered && debug_buf_base != NULL && debug_buf_ptr > debug_buf_base &&
	    (size_t)(debug_buf_ptr - debug_buf_base) < 256 * 1024) {
		loader_log_puts("\n--- panic buffer ---\n");
		for (const char *c = debug_buf_base; c < debug_buf_ptr; c++) {
			loader_log_putc(*c);
		}
	}
	loader_jump(0, 0);
}

/* Bring-up aid: stop here if the loader asked for checkpoint n. */
void
loader_checkpoint(uint64_t n)
{
	if (loader_stub_slot[2] == n) {
		loader_jump(2, n);
	}
}

/*
 * boot-arg loader_return_after=<seconds>: hand control back to the loader
 * after that long, whatever the kernel is doing. This is how the log gets out
 * when the kernel does not panic but simply waits (e.g. for a root device).
 */
/*
 * For trying the ways out when there is more than one processor: boot-arg return_cpu=<n> has
 * that processor make the timed return, from an interrupt handler -- any but the boot processor
 * has to hand it over (psci_smp_stop_others()) --, and return_panic=1 makes a panic of it.
 */
static void
loader_return_test(void *as_panic)
{
	if (as_panic != (void *)1) {
		panic("return_panic: the panic that was asked for, on cpu %d", cpu_number());
	}
	loader_return();
}

static void
loader_return_timer(__unused thread_call_param_t p0, __unused thread_call_param_t p1)
{
	static const char banner[] = "\n--- loader_return_after expired ---\n";
	uint32_t cpu = 0, as_panic = 0;

	{
		uint32_t secs = 0;

		/*
		 * Seconds + 1: zero is left free to mean "this function never ran at all" -- which is
		 * what the last run printed, from a return that came back through the key handler
		 * instead of through this timer, and read for ten minutes as a clock that said 0.
		 */
		hk_note_uptime(&secs);
		hk_return_s = secs + 1;
	}

	for (const char *c = banner; *c; c++) {
		loader_log_putc(*c);
	}
	PE_parse_boot_argn("return_panic", &as_panic, sizeof(as_panic));
	if (!as_panic) {
		/*
		 * The filesystem, asked from a thread of its own: a lookup that waits on a lock a user
		 * process is holding would take the loader's screen with it, and a screen that never
		 * comes is worse than an unanswered question. Three seconds is many times what a walk of
		 * four paths costs when nothing is wrong.
		 */
		thread_t fs_thread;

		hk_fs_probe_state = 1;
		if (kernel_thread_start((thread_continue_t)hakios_fs_probe, NULL, &fs_thread) == KERN_SUCCESS) {
			thread_deallocate(fs_thread);
			for (uint32_t waited = 0; waited < 3000 && hk_fs_probe_state != 2; waited += 50) {
				delay_for_interval(50, NSEC_PER_MSEC);
			}
		}
		hakios_var_save_on_return();   /* the data volume kept, while the system is still whole */
		hakios_adreno_stop();          /* a GPU kept for the system is given back while there is a thread to wait in */
		hakios_wifi_stop();            /* and the Wi-Fi DSP, if it runs, shut down */
		hakios_adsp_stop();            /* and the audio DSP */
		hakios_mpss_stop();            /* and the modem */
	}
	if (PE_parse_boot_argn("return_cpu", &cpu, sizeof(cpu)) && cpu <= (uint32_t)ml_get_max_cpu_number() &&
	    cpu_xcall((int)cpu, loader_return_test, (void *)(uintptr_t)(as_panic ? 2 : 1)) == KERN_SUCCESS) {
		for (;;) {
			delay_for_interval(1000, NSEC_PER_MSEC);        /* that processor ends it */
		}
	}
	loader_return_test((void *)(uintptr_t)(as_panic ? 2 : 1));
}

__startup_func
static void
loader_return_timer_init(void)
{
	uint32_t seconds = 0;
	uint64_t deadline;

	if (!PE_parse_boot_argn("loader_return_after", &seconds, sizeof(seconds)) || seconds == 0) {
		return;
	}
	thread_call_t call = thread_call_allocate(loader_return_timer, NULL);
	clock_interval_to_deadline(seconds, NSEC_PER_SEC, &deadline);
	thread_call_enter_delayed(call, deadline);
}
STARTUP(EARLY_BOOT, STARTUP_RANK_LAST, loader_return_timer_init);

/*
 * A loader that watches from another core also listens to the host, and passes on a request to
 * end the run ("xl stop") by setting loader_live.stop. Look once a second.
 */
static thread_call_t loader_stop_call;

static void
loader_stop_poll(__unused thread_call_param_t p0, __unused thread_call_param_t p1)
{
	uint64_t deadline;

	if (loader_live.stop) {
		static const char banner[] = "\n--- the host asked for the end of the run: back to the loader ---\n";
		for (const char *c = banner; *c; c++) {
			loader_log_putc(*c);
		}
		hakios_var_save_on_return();
		hakios_adreno_stop();
		hakios_wifi_stop();
		hakios_adsp_stop();
		loader_return();
	}
	clock_interval_to_deadline(1, NSEC_PER_SEC, &deadline);
	thread_call_enter_delayed(loader_stop_call, deadline);
}

__startup_func
static void
loader_stop_poll_init(void)
{
	loader_stop_call = thread_call_allocate(loader_stop_poll, NULL);
	loader_stop_poll(NULL, NULL);
}
STARTUP(EARLY_BOOT, STARTUP_RANK_LAST, loader_stop_poll_init);

/*
 * boot-arg hv_wdt_pet=1: the loader has armed the Qualcomm hypervisor's
 * virtual watchdog (it resets the phone when a kernel hangs, so that test
 * runs need nobody at the device). Its timeout is at most 65 seconds; feed
 * it from a timer so that a healthy kernel can run for as long as it likes.
 */
#define VIRT_WDT_PET            0x86000007u
#define HV_WDT_PET_SECONDS      10

static thread_call_t hv_wdt_call;
static uint32_t hv_wdt_enabled;

#define MEMORY_REPORT_BEATS     6               /* a line about memory every so many heartbeats */

extern unsigned int memorystatus_available_pages, memorystatus_available_pages_critical,
    memorystatus_available_pages_critical_base;
extern uint32_t c_segment_pages_compressed;
extern _Atomic uint64_t ramfs_pages_in_use;
extern void MiniIOSurfaceUsage(uint32_t *count, uint64_t *bytes);

/*
 * Where the memory is, in megabytes: for reading a session's log afterwards. "available" is what
 * the kernel's own count says (free and file-backed): below the first threshold it kills idle
 * daemons, and once none is left and it is below the second, whatever is next in line -- the
 * window server included.
 */
void hakios_memory_line(char *buf, size_t len);

/* The line itself (also kern.hakios_memory, for a job list to keep: bsd/miscfs/apfs/apfs_vfsops.c) */
void
hakios_memory_line(char *buf, size_t len)
{
#define MB(pages)       ((unsigned int)(((uint64_t)(pages) * PAGE_SIZE) >> 20))
	uint32_t surfaces = 0;
	uint64_t surface_bytes = 0;

	MiniIOSurfaceUsage(&surfaces, &surface_bytes);
	snprintf(buf, len, "memory: free %u, files %u, programs %u, wired %u (%u surfaces %u, ramfs %u), compressor %u "
	    "(holding %u) MB; available %u, kills below %u (the idle) and %u (anybody)\n",
	    MB(vm_page_free_count), MB(vm_page_pageable_external_count), MB(vm_page_pageable_internal_count),
	    MB(vm_page_wire_count), surfaces, (unsigned int)(surface_bytes >> 20),
	    MB(os_atomic_load(&ramfs_pages_in_use, relaxed)),
	    MB(VM_PAGE_COMPRESSOR_COUNT), MB(c_segment_pages_compressed),
	    MB(memorystatus_available_pages),
	    MB(memorystatus_available_pages_critical), MB(memorystatus_available_pages_critical_base));
#undef MB
}

static void
memory_report(void)
{
	char line[256];

	hakios_memory_line(line, sizeof(line));
	printf("%s", line);
	hakios_adreno_minute();                /* (and how warm the GPU is, if it is in use) */
}

/* Every HV_WDT_PET_SECONDS: feed the watchdog if there is one, and show any watching loader a sign of life. */
static void
hv_wdt_pet(__unused thread_call_param_t p0, __unused thread_call_param_t p1)
{
	uint64_t deadline;

	if (hv_wdt_enabled) {
		register uint64_t x0 __asm__("x0") = VIRT_WDT_PET;
		register uint64_t x1 __asm__("x1") = 0;
		register uint64_t x2 __asm__("x2") = 0;
		register uint64_t x3 __asm__("x3") = 0;

		__asm__ volatile ("smc #0" : "+r" (x0), "+r" (x1), "+r" (x2), "+r" (x3) : :
		    "x4", "x5", "x6", "x7", "x8", "x9", "x10", "x11", "x12", "x13", "x14", "x15", "x16", "x17");
	}
	if (++loader_live.heartbeat % MEMORY_REPORT_BEATS == 0) {
		memory_report();
	}

	clock_interval_to_deadline(HV_WDT_PET_SECONDS, NSEC_PER_SEC, &deadline);
	thread_call_enter_delayed(hv_wdt_call, deadline);
}

__startup_func
static void
hv_wdt_pet_init(void)
{
	PE_parse_boot_argn("hv_wdt_pet", &hv_wdt_enabled, sizeof(hv_wdt_enabled));
	hv_wdt_call = thread_call_allocate(hv_wdt_pet, NULL);
	hv_wdt_pet(NULL, NULL);
}
STARTUP(EARLY_BOOT, STARTUP_RANK_LAST, hv_wdt_pet_init);

/*
 * boot-arg hk_tick_ms=N: every N milliseconds, a line naming the thread each processor is running,
 * by its thread id -- the number a userland line carries as "[pid:tid]", so the two can be read
 * together.  In the log of a kernel that stopped, the last such line says what had the processor
 * when the machine stopped, which is the thread that did not give it back.
 */
static thread_call_t hk_tick_call;
static uint32_t hk_tick_ms;

/*
 * boot-arg nudges=<second>:<process>,<second>:<process>,...: end these processes at those seconds.
 *
 * A daemon wedged against a queue whose owner is itself waiting for that daemon will never come out;
 * the kernel cannot hand it anything, and nothing in user space is left to ask. The one move left is
 * to end it, so that launchd starts it again into a system that has moved on since -- the directories
 * it was waiting for exist by then, and its second start takes the other path.
 *
 * One shot was not enough to answer the question, because the interesting part is what the second
 * start does. So this is a plan and not a single second: lsd once, to see whether a fresh one seeds
 * the database, and SpringBoard later, to see whether a client that started before the database
 * existed can pick it up once it does. A killed process that comes back is not a fault; a killed
 * process that comes back and wedges in the same place is the fault, named.
 */
#define HK_NUDGE_SLOTS  4
struct hk_plan {
	uint32_t at;                    /* seconds after the tick started */
	char name[24];
};
static struct hk_plan hk_plan_tab[HK_NUDGE_SLOTS];
uint32_t hk_plan_n;
static uint32_t hk_plan_next;           /* the first slot whose second has not come */
static uint32_t hk_tick_start_s;        /* uptime when the tick first ran: every plan time is from here */
uint32_t hk_nudge[HK_NUDGE_SLOTS][6];   /* per slot: { at, fired, kills, pid, stage, fired at } */
char hk_nudge_names[HK_NUDGE_SLOTS][24];
extern int hk_kill_by_name(const char *name, int sig, uint32_t *stage);

/*
 * boot-arg traceproc=<name>[,<name>] trace_at=<second>: one process's file calls, kept as a trail.
 * The count says how many calls and never which file, and a boot that stops has almost always
 * stopped on a name, so the names are kept: every distinct (call, error, path) that process asked
 * for, in the order it first asked, from the second given (counted from the first tick, like the
 * plan). Off unless both are given.
 */
#define HK_TRACE_NAME_SLOTS     4
char hk_trace_names[HK_TRACE_NAME_SLOTS][16];
uint32_t hk_trace_name_n;
uint32_t hk_trace_at;
uint32_t hk_trace_go;

/* how many times the probe has run: a loader reads it out, so it says whether the tick is alive */
uint32_t hk_tick_count;

/*
 * The frame count over time (hk_fb_frames, iokit/Kernel/MiniIOMobileFramebuffer.cpp). One number at
 * the end of the run cannot separate "the glass was never drawn" from "it was drawn once, at the boot
 * logo, and then never again" -- and those are different faults. One entry every 32 ticks: at the
 * default 250 ms that is eight seconds, and sixty-four of them cover the whole window.
 */
#define HK_FB_HIST      64
#define HK_FB_STRIDE    32
uint32_t hk_fb_hist[HK_FB_HIST];
uint32_t hk_fb_hist_n;

static void
hk_tick(__unused thread_call_param_t p0, __unused thread_call_param_t p1)
{
	char line[256];
	uint64_t deadline;

	hk_note_uptime(&hk_tick_last_s);
	if (hk_tick_count == 0) {
		/*
		 * Everything in the plan counts from here, not from the boot: this call out is the first
		 * thing in the kernel that has been observed to run on a schedule, and a deadline measured
		 * from a clock nobody can see is a deadline that arrives at a time nobody can predict. The
		 * nudge asked for at 200 s fired at 219 s for exactly this reason.
		 */
		hk_tick_start_s = hk_tick_last_s;
	}
	if (hk_trace_at != 0 && hk_trace_go == 0) {
		uint32_t now = 0;

		hk_note_uptime(&now);
		if (now - hk_tick_start_s >= hk_trace_at) {
			hk_trace_go = 1;
		}
	}

	/*
	 * Every fourth tick (a second, at the default): the table of thread ids and process names. A
	 * second is close enough to the moment a kernel stops -- a thread that is there was there
	 * before it stopped too -- and leaves the walk out of three ticks of four.
	 */
	if (++hk_tick_count % 4 == 1) {
		hk_snapshot_threads();
	}
	/* the frame count as it stands, once every HK_FB_STRIDE ticks: the tail of that array is the run */
	if (hk_tick_count % HK_FB_STRIDE == 0 && hk_fb_hist_n < HK_FB_HIST) {
		hk_fb_hist[hk_fb_hist_n++] = hk_fb_frames;
	}
	/*
	 * The plan, read here rather than on a timer of its own. A delayed call out entered during startup
	 * has been seen never to fire at all while the tick entered in the same function ran its nine
	 * hundred and fifty-seventh time; a timer that is not certain to fire cannot be the thing that
	 * ends a process, because the run then says "not yet" and nothing else.
	 */
	if (hk_plan_next < hk_plan_n) {
		uint32_t now = 0;
		uint32_t since;

		hk_note_uptime(&now);
		since = now - hk_tick_start_s;
		while (hk_plan_next < hk_plan_n && since >= hk_plan_tab[hk_plan_next].at) {
			uint32_t i = hk_plan_next++;
			int pid;

			hk_nudge[i][1] = 1;             /* fired, before the work: a run that stops here says so */
			hk_nudge[i][5] = since;
			pid = hk_kill_by_name(hk_plan_tab[i].name, 9 /* SIGKILL */, &hk_nudge[i][4]);
			if (pid > 0) {
				hk_nudge[i][2] = 1;
				hk_nudge[i][3] = (uint32_t)pid;
			}
		}
	}
	probe_build(line, sizeof(line));
	/* into the log outright, not through printf: the console may not be the one that keeps it */
	loader_log_line(line);

	clock_interval_to_deadline(hk_tick_ms, NSEC_PER_MSEC, &deadline);
	thread_call_enter_delayed(hk_tick_call, deadline);
}

__startup_func
static void
hk_tick_init(void)
{
	/*
	 * The boot-arg is not required: a bring-up kernel wants the line whether or not its command line
	 * arrived, and the log's own writer writes one every few lines anyway (probe_line_locked).
	 */
	if (!PE_parse_boot_argn("hk_tick_ms", &hk_tick_ms, sizeof(hk_tick_ms)) || hk_tick_ms == 0) {
		hk_tick_ms = 250;
	}
	if (hk_tick_ms < 20) {
		hk_tick_ms = 20;
	}
	/*
	 * The plan, split here: "<second>:<name>" per slot, where the commas are. Nothing is armed --
	 * the tick reads this table every quarter second, because that is the only clock in this kernel
	 * that has been watched to keep time.
	 */
	{
		char plan[160];

		hk_plan_n = 0;
		hk_plan_next = 0;
		if (PE_parse_boot_argn("nudges", plan, sizeof(plan)) && plan[0] != 0) {
			const char *p = plan;

			while (*p != 0 && hk_plan_n < HK_NUDGE_SLOTS) {
				struct hk_plan *slot = &hk_plan_tab[hk_plan_n];
				uint32_t at = 0, n = 0, i;

				while (*p >= '0' && *p <= '9') {
					at = at * 10 + (uint32_t)(*p++ - '0');
				}
				if (*p == ':') {
					p++;
				}
				while (*p != 0 && *p != ',' && n < sizeof(slot->name) - 1) {
					slot->name[n++] = *p++;
				}
				slot->name[n] = 0;
				while (*p != 0 && *p != ',') {
					p++;            /* a name longer than the slot: the rest is not part of it */
				}
				if (*p == ',') {
					p++;
				}
				if (at == 0 || n == 0) {
					continue;       /* a slot that names nothing ends nothing */
				}
				slot->at = at;
				hk_nudge[hk_plan_n][0] = at;
				for (i = 0; i < sizeof(hk_nudge_names[0]); i++) {
					hk_nudge_names[hk_plan_n][i] = i < n ? slot->name[i] : 0;
				}
				hk_plan_n++;
			}
		}
	}
	{
		char names[96];

		hk_trace_name_n = 0;
		if (PE_parse_boot_argn("traceproc", names, sizeof(names)) && names[0] != 0) {
			const char *p = names;

			while (*p != 0 && hk_trace_name_n < HK_TRACE_NAME_SLOTS) {
				char *slot = hk_trace_names[hk_trace_name_n];
				uint32_t n = 0;

				while (*p == ' ') {
					p++;
				}
				while (*p != 0 && *p != ',' && n < sizeof(hk_trace_names[0]) - 1) {
					slot[n++] = *p++;
				}
				slot[n] = 0;
				if (n != 0) {
					hk_trace_name_n++;
				}
				while (*p != 0 && *p != ',') {
					p++;
				}
				if (*p == ',') {
					p++;
				}
			}
		}
		if (!PE_parse_boot_argn("trace_at", &hk_trace_at, sizeof(hk_trace_at))) {
			hk_trace_at = 0;
		}
	}
	hk_tick_call = thread_call_allocate(hk_tick, NULL);
	loader_log_line("\nprobe: armed\n");
	/*
	 * The offsets a loader needs to name a thread: numbers only. This side contributes the task and
	 * thread halves, because they are the only ones where those structs are complete; the process
	 * half comes from bsd/kern/kern_proc.c. Published before the hook is armed, so that no switch
	 * is ever recorded by a hook that would have to walk a half-filled table.
	 */
	hk_publish_layout();
	hk_layout[6] = __builtin_offsetof(struct task, threads);
	hk_layout[7] = __builtin_offsetof(struct thread, task_threads);
	hk_layout[8] = __builtin_offsetof(struct thread, thread_id);
	hk_switch_enabled = 1;
	hk_tick(NULL, NULL);
}
STARTUP(EARLY_BOOT, STARTUP_RANK_LAST, hk_tick_init);
