// SPDX-License-Identifier: BSD-2-Clause-Patent
//
// Implementation of the boot_progress_* interface for the Meizu 22 (M2582 / SM8735).
//
// The interface is upstream's: osfmk/kern/boot_progress.h, added by
// patches/xnu-12377/zzz-boot-progress.patch and enabled by CONFIG_XNU_BOOT_PROGRESS in
// configs/m2582_defconfig. That patch puts 61 call sites into the kernel: arm_init, bsd_init,
// vfs_mountroot, the SystemOS and Data mounts, the whole exec path, sleh_irq and
// handle_user_abort. Until this archive exists those calls compile to `((void)0)`, i.e. the
// framework is present but records nothing.
//
// The framework has two halves, and this module deliberately enables only one of them.
//
//  1. Recording. boot_progress_stage()/process_stage()/irq() write into a static ring;
//     boot_progress_user_abort() and boot_progress_exit() print it. This is what names the stage a
//     boot stopped in when the thing that died is the console itself or the process holding it.
//
//  2. Redirection. When boot_progress_active() returns true, _cnputc() and vcputc_options() divert
//     every console character into boot_progress_putc() and return without touching the real
//     console. That would take away the USB CDC-ACM console this board reads its progress from,
//     so active() is hard-wired to false here. (The framework was written for boards whose only
//     output is the framebuffer; this board has a working serial console, so it must not be
//     swallowed.)
//
// Nothing on the recording path prints, allocates or takes a lock: boot_progress_stage() is called
// from arm_init() onward, before any console or allocator exists. The ring is static BSS and
// boot_progress_init() only resets its length.
#include <stdint.h>
#include <string.h>
#include <libkern/libkern.h>
#include <mach/arm/thread_status.h>
#include <pexpert/pexpert.h>

namespace {

// 61 call sites, longest label around 70 characters, so the whole sequence fits in one page.
constexpr unsigned kRingBytes = 4096;

char     gRing[kRingBytes];
unsigned gRingLen;
unsigned gStages;
bool     gCommandLineShown;

// The last interrupt taken, and whether one was ever taken. A boot that stops with no further
// interrupt is stuck with interrupts off; one that keeps taking them but records no new stage is
// stuck somewhere else. Only the counters are kept, never printed from the interrupt path.
bool     gSeenInterrupt;
uint64_t gInterruptPc;
uint64_t gInterruptCpsr;
uint64_t gInterruptSp;
uint64_t gInterrupts;

// Appends one label plus a newline. Truncates instead of wrapping: the first stages are the ones
// that matter when a boot dies early, and a torn line is worse than a dropped one.
void appendLabel(const char *text)
{
	if (!text) {
		return;
	}
	while (*text != 0 && gRingLen + 2 < kRingBytes) {
		gRing[gRingLen++] = *text++;
	}
	gRing[gRingLen++] = '\n';
	gRing[gRingLen] = 0;
	++gStages;
}

// Same, with one unsigned value in front, for the call sites that carry a pid.
void appendWithPid(const char *prefix, int pid, const char *text)
{
	char line[128];
	unsigned used = 0;
	if (prefix) {
		while (*prefix != 0 && used + 2 < sizeof(line)) {
			line[used++] = *prefix++;
		}
	}
	if (pid >= 0) {
		char digits[12];
		unsigned n = 0;
		unsigned value = static_cast<unsigned>(pid);
		do {
			digits[n++] = static_cast<char>('0' + value % 10);
			value /= 10;
		} while (value != 0 && n < sizeof(digits));
		while (n != 0 && used + 3 < sizeof(line)) {
			line[used++] = digits[--n];
		}
		line[used++] = ':';
	}
	if (text) {
		while (*text != 0 && used + 2 < sizeof(line)) {
			line[used++] = *text++;
		}
	}
	line[used] = 0;
	appendLabel(line);
}

// Printed from the two terminal paths only (a user abort and a process exit), never from the
// recording path. One printf per line: the kernel's printf has a bounded buffer, and a single
// call carrying the whole ring would be cut in the middle.
void dumpRing(const char *why)
{
	printf("boot_progress: %s, %u stage(s), %llu interrupt(s)\n", why, gStages,
	    static_cast<unsigned long long>(gInterrupts));
	if (gSeenInterrupt) {
		printf("boot_progress: last interrupt pc=0x%llx cpsr=0x%llx sp=0x%llx\n",
		    static_cast<unsigned long long>(gInterruptPc),
		    static_cast<unsigned long long>(gInterruptCpsr),
		    static_cast<unsigned long long>(gInterruptSp));
	}
	unsigned at = 0;
	while (at < gRingLen) {
		printf("boot_progress: %s", gRing + at);
		while (at < gRingLen && gRing[at] != '\n') {
			++at;
		}
		if (at < gRingLen) {
			++at;
		}
	}
}

}  // namespace

extern "C" void boot_progress_init(void)
{
	memset(gRing, 0, sizeof(gRing));
	gRingLen = 0;
	gStages = 0;
	gSeenInterrupt = false;
	gInterruptPc = 0;
	gInterruptCpsr = 0;
	gInterruptSp = 0;
	gInterrupts = 0;
}

extern "C" void boot_progress_start(void)
{
	appendLabel("boot_progress start");
}

// False on purpose: see the file header. Returning 1 here would diverts every console character
// away from the USB CDC-ACM device this board is read through.
extern "C" int boot_progress_active(void)
{
	return 0;
}

// The framework's framebuffer binding, unused while active() is false. Kept so the symbol exists:
// a board that turns redirection on later only has to change active().
extern "C" void boot_progress_bind(uintptr_t base, unsigned width, unsigned height, unsigned rowbytes,
    unsigned depth)
{
	(void)base;
	(void)width;
	(void)height;
	(void)rowbytes;
	(void)depth;
}

extern "C" void boot_progress_putc(char c)
{
	if (gRingLen + 2 < kRingBytes) {
		gRing[gRingLen++] = c;
		gRing[gRingLen] = 0;
	}
}

extern "C" void boot_progress_stage(const char *stage)
{
	// The kernel command line is the one fact that cannot be recovered after the fact: whether the
	// boot menu's `data-reset=1` (or any other switch) actually reached the kernel is otherwise
	// inferred from its effects, and a store that stays `kept` looks the same whether the argument
	// never arrived or arrived and was ignored. Print it once, at the first stage where a console
	// certainly exists -- load_init_program() is called from bsd_init() after init_console(), and
	// not under a lock, so printf is safe here.
	if (!gCommandLineShown && stage != 0 && strcmp(stage, "load_init_program enter") == 0) {
		const char *args = PE_boot_args();
		gCommandLineShown = true;
		printf("boot_progress: kernel boot-args=\"%s\"\n", args ? args : "");
	}
	appendLabel(stage);
}

extern "C" void boot_progress_process_stage(int pid, const char *name, const char *stage)
{
	appendWithPid(name, pid, stage);
}

extern "C" void boot_progress_irq(uint64_t pc, uint64_t cpsr, uint64_t sp)
{
	gSeenInterrupt = true;
	gInterruptPc = pc;
	gInterruptCpsr = cpsr;
	gInterruptSp = sp;
	++gInterrupts;
}

extern "C" void boot_progress_poll(void)
{
}

extern "C" void boot_progress_user_breakpoint(void *state, unsigned esr)
{
	const arm_saved_state_t *saved = static_cast<const arm_saved_state_t *>(state);
	printf("boot_progress: user breakpoint esr=0x%x pc=0x%llx lr=0x%llx\n", esr,
	    static_cast<unsigned long long>(get_saved_state_pc(saved)),
	    static_cast<unsigned long long>(get_saved_state_lr(saved)));
	dumpRing("user breakpoint");
}

// PID 1's first unhandled EL0 exception ends the boot. The panic report behind it keeps the kernel
// backtrace only, and the core dump that would carry the user state cannot be written until the
// Data store exists, so the saved state is printed here, before exception_triage() consumes it.
//
// The shared-region bounds are spelled out because they decide which slide applies to the PC: an
// address inside the window is un-slid with the dyld shared-cache slide logged next to the
// mapping, an address outside it belongs to a normally loaded image (launchd itself, or a dylib
// dyld mapped at its own address) and that slide does not apply. Printing the verdict saves a
// wrong subtraction on the next boot.
constexpr uint64_t kSharedRegionBase = 0x180000000ULL;
constexpr uint64_t kSharedRegionLimit = 0x340000000ULL;  /* SHARED_REGION_BASE + SIZE, 7 GiB */

extern "C" void boot_progress_user_abort(void *state, unsigned esr, uint64_t fault_addr)
{
	const arm_saved_state_t *saved = static_cast<const arm_saved_state_t *>(state);
	// get_saved_state_*() return register_t, which is signed; keep the unsigned copies so the
	// window comparisons below are not signed-against-unsigned (the kernel build makes that an
	// error, not a warning).
	const uint64_t pc = get_saved_state_pc(saved);
	const uint64_t lr = get_saved_state_lr(saved);
	printf("initproc: user abort esr=0x%x far=0x%llx pc=0x%llx lr=0x%llx sp=0x%llx cpsr=0x%llx\n",
	    esr,
	    static_cast<unsigned long long>(fault_addr),
	    static_cast<unsigned long long>(pc),
	    static_cast<unsigned long long>(lr),
	    static_cast<unsigned long long>(get_saved_state_sp(saved)),
	    static_cast<unsigned long long>(get_saved_state_cpsr(saved)));
	printf("initproc: pc 0x%llx is %s the shared region, lr 0x%llx is %s the shared region\n",
	    static_cast<unsigned long long>(pc),
	    (pc >= kSharedRegionBase && pc < kSharedRegionLimit) ? "inside" : "outside",
	    static_cast<unsigned long long>(lr),
	    (lr >= kSharedRegionBase && lr < kSharedRegionLimit)
	    ? "inside" : "outside");
	dumpRing("user abort");
}

extern "C" void boot_progress_critical_exit(int pid, char *prefix, unsigned long code)
{
	printf("boot_progress: critical exit pid=%d prefix=%s code=%lu\n", pid, prefix ? prefix : "",
	    code);
	dumpRing("critical exit");
}

extern "C" void boot_progress_exit(int pid, const char *name, int rv, unsigned subcode, uint64_t code)
{
	printf("boot_progress: exit pid=%d name=%s rv=%d subcode=0x%x code=0x%llx\n", pid,
	    name ? name : "", rv, subcode, static_cast<unsigned long long>(code));
	dumpRing("exit");
}
