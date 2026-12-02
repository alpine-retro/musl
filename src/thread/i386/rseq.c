/*
 * Compare-and-swap tier selection and restartable-sequence
 * registration for the i386 port.
 *
 * Two a_cas implementations exist (see atomics.S) and exactly one is
 * active process-wide, selected once by the main thread before any
 * other thread can exist:
 *
 *   native  - lock cmpxchg. Auto-selected on 80486 and newer CPUs,
 *             i.e. all hardware that has the instruction. Correct on
 *             UP and SMP, including process-shared objects.
 *
 *   rseq    - restartable-sequence emulation. Auto-selected on true
 *             80386 hardware (Linux >= 4.18). Correct there because
 *             80386 systems are uniprocessor: preemption and signal
 *             delivery are the only interference sources and the
 *             kernel aborts the critical section for both. NOT correct
 *             on SMP (nothing serializes against other CPUs), so it is
 *             never selected on 486+ CPUs, and forcing it there is
 *             rejected rather than honoured.
 *
 * There is deliberately no general xchg-spinlock fallback. Such locks
 * live in process-private memory and cannot serialize atomics on
 * objects shared between processes, nor are they async-signal-safe.
 * A 80386 whose kernel provides no usable rseq has no correct CAS
 * implementation, so the process fails closed instead of silently
 * corrupting memory.
 *
 * Before the tier is decided, __i386_cas_ptr points at a_cas_startup,
 * a plain CAS valid only in the single-threaded startup window (no
 * user signal handlers exist before constructors). The pointer is
 * switched to the final backend before any second thread can exist.
 *
 * CPU tier detection uses the EFLAGS AC-bit test: on a 386 the AC bit
 * (bit 18) cannot be modified, on a 486+ it can. This needs no cpuid
 * (absent on the 386) and no kernel help.
 *
 * The selection can be overridden with MUSL_I386_CAS=native|rseq,
 * ignored under AT_SECURE. Forcing a tier that is not correct for the
 * running CPU is fatal, so an override can never leave the process
 * running with an unsafe backend. The old "lock" value is rejected for
 * the same reason.
 *
 * Registration model for the rseq tier:
 *  - every thread registers its struct rseq (embedded at fixed offset
 *    in struct pthread) before it can reach any libc atomic operation;
 *  - the main thread is registered from __init_tp when environ is
 *    already visible there (static binaries), otherwise from
 *    __rseq_late_init, called by the dynamic linker's
 *    __libc_start_init before any user code or constructors run;
 *  - created threads are registered first thing in the thread start
 *    trampoline;
 *  - fork children drop and re-establish their registration: Linux
 *    inherits it across a normal fork while the copied struct rseq
 *    contents may be stale;
 *  - thread exit needs no unregistration: the kernel clears its rseq
 *    state automatically when the thread exits.
 *
 * Any registration failure while the rseq tier is active is fatal: an
 * unregistered thread running __a_cas_rseq would have its critical
 * section restarted incorrectly (or not at all), silently corrupting
 * atomics.
 */

#include <stddef.h>
#include <stdint.h>
#include <elf.h>
#include <unistd.h>
#include "pthread_impl.h"
#include "libc.h"
#include "atomic.h"
#include "syscall.h"

#define RSEQ_SIG 0x53053053
#define RSEQ_FLAG_UNREGISTER 1

/* musl registers the original 32-byte struct rseq. */
#define RSEQ_REG_LEN 32

extern hidden int __a_cas_rseq(volatile int *, int, int);
extern hidden int __a_cas_native(volatile int *, int, int);

/*
 * Only valid during the single-threaded startup window, before the
 * process-wide tier has been decided. Once another thread can exist,
 * __i386_cas_ptr always points at a real backend.
 */
static int a_cas_startup(volatile int *p, int t, int s)
{
	int old = *p;
	if (old == t) *p = s;
	return old;
}

hidden int (*volatile __i386_cas_ptr)(volatile int *, int, int) = a_cas_startup;

/* Layout constants shared with atomics.S; build fails if they drift. */
_Static_assert(offsetof(struct pthread, rseq_space) == 32,
	"rseq_space must be at fixed offset 32 in struct pthread for atomics.S");
_Static_assert(sizeof(((struct pthread *)0)->rseq_space) >= 32,
	"rseq_space must hold struct rseq");
_Static_assert(__alignof__(struct pthread) >= 32,
	"struct pthread must be 32-byte aligned for rseq");

#ifndef SYS_rseq
#define SYS_rseq __NR_rseq
#endif

enum cas_tier {
	TIER_UNDECIDED = 0,
	TIER_NATIVE,
	TIER_RSEQ,
	TIER_INVALID,
};

/*
 * The process-wide tier. Written once by the main thread before any
 * other thread can exist, read-only afterwards; hence plain access.
 */
static enum cas_tier cas_tier;

/*
 * 80486 detection: bit 18 (AC) of EFLAGS is modifiable on a 486+ and
 * stuck at zero on a 386. pushfl/popfl and the AC bit semantics are
 * documented behaviour since the 80386; user mode can always toggle
 * AC because alignment checking also requires CR0.AM and ring 3
 * (neither of which a 486+ kernel sets for us by default) -- the bit
 * is simply restorable either way. Returns nonzero for 486+.
 */
static int cpu_is_486plus(void)
{
	uint32_t f0, f1;
	__asm__ __volatile__(
		"pushfl\n\t"
		"popl %0\n\t"
		"movl %0, %1\n\t"
		"xorl $0x40000, %1\n\t"
		"pushl %1\n\t"
		"popfl\n\t"
		"pushfl\n\t"
		"popl %1\n\t"
		"pushl %0\n\t"
		"popfl\n\t"
		"xorl %1, %0\n\t"
		"andl $0x40000, %0"
		: "=&r"(f0), "=&r"(f1));
	return f0 != 0;
}

static int tier_match(const char *v, const char *w)
{
	while (*w) if (*v++ != *w++) return 0;
	return !*v;
}

/*
 * Environment override for testing. Compared by hand because this
 * runs before normal libc facilities can be assumed. Ignored under
 * AT_SECURE because it alters machine-level behaviour.
 */
static enum cas_tier forced_tier(void)
{
	size_t *auxv = libc.auxv;
	static const char name[] = "MUSL_I386_CAS=";
	size_t i;
	if (!auxv) return TIER_UNDECIDED;
	for (i = 0; auxv[i]; i += 2)
		if (auxv[i] == AT_SECURE && auxv[i+1])
			return TIER_UNDECIDED;
	if (!__environ) return TIER_UNDECIDED;
	for (char **e = __environ; *e; e++) {
		char *v = *e;
		for (i = 0; i < sizeof name - 1; i++)
			if (v[i] != name[i]) goto next;
		v += sizeof name - 1;
		if (tier_match(v, "native")) return TIER_NATIVE;
		if (tier_match(v, "rseq")) return TIER_RSEQ;
		/* The xchg-striped lock tier cannot be process-shared and
		 * is not async-signal-safe; it is no longer available. */
		if (tier_match(v, "lock")) return TIER_INVALID;
		return TIER_UNDECIDED;
	next:;
	}
	return TIER_UNDECIDED;
}

static void *rseq_area(pthread_t td)
{
	return (char *)td + offsetof(struct pthread, rseq_space);
}

static int rseq_register_area(void *area)
{
	return __syscall(SYS_rseq, area, RSEQ_REG_LEN, 0, RSEQ_SIG);
}

static void rseq_unregister_area(void *area)
{
	__syscall(SYS_rseq, area, RSEQ_REG_LEN, RSEQ_FLAG_UNREGISTER, RSEQ_SIG);
}

/*
 * Commit the process-wide tier and its backend together, so the enum
 * and the function pointer can never disagree. Must run once, from the
 * main thread, before any other thread can exist. A tier that would be
 * incorrect on the running CPU is rejected instead of installed.
 */
static void select_tier(enum cas_tier t)
{
	int is_486 = cpu_is_486plus();

	if (t == TIER_INVALID ||
	    (t == TIER_NATIVE && !is_486) ||
	    (t == TIER_RSEQ && is_486))
		a_crash();

	cas_tier = t;
	if (t == TIER_NATIVE)
		__i386_cas_ptr = __a_cas_native;
	/* For TIER_RSEQ the final pointer is installed only after the
	 * main thread has successfully registered its rseq area. */
}

/*
 * Decide the process-wide tier once, from the main thread. Must run
 * before any other thread can exist (which is guaranteed: first call
 * is inside __init_tp during early startup).
 */
static void decide_tier(void)
{
	enum cas_tier t = forced_tier();
	if (t != TIER_UNDECIDED) {
		select_tier(t);
		return;
	}
	if (cpu_is_486plus())
		select_tier(TIER_NATIVE);
	else
		select_tier(TIER_RSEQ); /* provisional until registration */
}

/*
 * Register the current thread's rseq area. Returns 0 if the thread is
 * registered (or the rseq tier is not in use), 1 if the kernel lacks
 * usable rseq (ENOSYS/EINVAL/EPERM), -1 for other failures. Any nonzero
 * result is fatal while the rseq tier is active.
 */
static int rseq_register_current(void)
{
	pthread_t self = __pthread_self();
	int r = rseq_register_area(rseq_area(self));
	if (r == -EBUSY) {
		/* Already registered at this address with the same
		 * length and signature: fine. */
		return 0;
	}
	if (!r)
		return 0;
	if (r == -ENOSYS || r == -EINVAL || r == -EPERM)
		return 1;
	return -1;
}

/*
 * Decide the tier if the inputs for the decision (environ and auxv,
 * for the override variable) are available yet. In the dynamic
 * linking case ldso's first __init_tp call happens before either is
 * set up, so the decision is deferred; atomic operations in that
 * window use the startup CAS. Deferral is safe because the process is
 * single-threaded until the decision is made, and sequential
 * non-overlapping operations do not violate atomicity: only concurrent
 * mixed operations on the same word would. The tier is always final
 * before any second thread can exist.
 */
static void maybe_decide_tier(void)
{
	if (cas_tier != TIER_UNDECIDED)
		return;
	if (!libc.auxv || !__environ)
		return;
	decide_tier();
}

/*
 * Perform the main thread's rseq registration once the tier has been
 * decided. old_tp is the previous thread pointer installed by
 * __init_tp (for unregistering a superseded rseq area), or 0.
 */
static void main_thread_register(pthread_t old_tp)
{
	if (cas_tier != TIER_RSEQ)
		return;

	if (old_tp)
		rseq_unregister_area(rseq_area(old_tp));

	/* There is no correct fallback CAS on a 386 whose kernel does
	 * not provide rseq, so fail closed rather than run an
	 * implementation that cannot be atomic. */
	if (rseq_register_current() != 0)
		a_crash();

	__i386_cas_ptr = __a_cas_rseq;
}

/*
 * Called from __init_tp for the main thread (also for ldso's early
 * TLS). The dynamic linker may swap the main thread's TLS once during
 * startup; the kernel still has the old area registered then, and
 * re-registration at the new address would fail, so unregister the
 * previous area first.
 *
 * The swap window between __set_thread_area and re-registration here
 * is theoretically inconsistent (kernel rseq state and active TLS
 * disagree), but it lies entirely inside early ldso/libc startup where
 * no user signal handlers exist, no other threads exist, and no atomic
 * operations execute, so no critical section can ever be in progress.
 */
void __rseq_init_tp(pthread_t old_tp)
{
	maybe_decide_tier();
	main_thread_register(old_tp);
}

/*
 * Late startup entry point for the main thread, called from the
 * dynamic linker's __libc_start_init (constructors, before which no
 * user code exists). This covers dynamic applications whose only
 * __init_tp ran before environ was visible (which is the normal case:
 * musl's ldso does not re-run __init_tls at libc start). Passing
 * old_tp=0 is correct: either registration never happened (the
 * undecided-tier case) or it already succeeded and re-registration of
 * the same area is idempotent.
 */
void __rseq_late_init(void)
{
	maybe_decide_tier();
	main_thread_register(0);
}

/*
 * Called first thing in the start trampoline of every created thread.
 * The tier is always decided during startup, before user code can
 * create a thread; deciding it here instead would leave the main
 * thread unregistered and the startup CAS active. Fail closed if that
 * invariant is ever violated. A registration failure while rseq is in
 * use would silently corrupt atomics, so it is fatal too.
 */
void __rseq_thread_init(void)
{
	if (cas_tier == TIER_UNDECIDED)
		a_crash();
	if (cas_tier != TIER_RSEQ)
		return;
	if (rseq_register_current() != 0)
		a_crash();
}

/*
 * Linux rseq_fork() inherits the parent's registration across a normal
 * fork; it is cleared only for CLONE_VM clones and reset on execve.
 * The child's copy of struct rseq may still describe a critical section
 * armed by the parent, so drop and re-establish the registration before
 * any atomic operation can run in the child.
 */
void __rseq_fork_child(void)
{
	maybe_decide_tier();
	if (cas_tier != TIER_RSEQ)
		return;
	rseq_unregister_area(rseq_area(__pthread_self()));
	if (rseq_register_current() != 0)
		a_crash();
}
