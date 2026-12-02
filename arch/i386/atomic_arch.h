/*
 * Atomic operations for the i386 port.
 *
 * This fork targets retro x86 hardware, including true 80386 systems
 * which lack cmpxchg and xadd (both introduced with the 80486). All
 * compare-and-swap based operations therefore go through an indirect
 * implementation pointer, following the established musl model of the
 * arm and sh ports:
 *
 *  - __a_cas_native: lock cmpxchg on 80486 and newer. Correct on UP
 *    and SMP, including process-shared objects.
 *  - __a_cas_rseq: restartable-sequence emulation. Correct only on
 *    uniprocessor 80386 hardware (preemption and signal delivery are
 *    the only interference sources there, and the kernel aborts the
 *    critical section for both). It is NOT a general CAS primitive on
 *    SMP: another CPU can modify the target concurrently, and no
 *    memory barrier changes that. It is therefore never selected on
 *    80486+ hardware, and forcing it there is fatal.
 *
 * There is no xchg-spinlock fallback: its locks are process-private
 * and cannot serialize cross-process atomics, nor is it
 * async-signal-safe. A 80386 without usable rseq has no correct CAS
 * implementation and fails closed at startup (see rseq.c).
 *
 * Because emulated CAS is a multi-instruction sequence, no memory
 * operation may bypass its discipline or the emulation would not be
 * atomic. Consequently none of the single-instruction RMW primitives
 * (lock cmpxchg/xadd/and/or/inc/dec, xchg) are defined here even on
 * 80486+ where they would execute; everything is derived from a_cas
 * in src/internal/atomic.h. This is a deliberate correctness-over-
 * performance choice for a fork whose purpose is retro support.
 *
 * Bit-scan operations and the compiler barrier need no emulation.
 */

#define a_cas a_cas
extern hidden int (*volatile __i386_cas_ptr)(volatile int *, int, int);
static inline int a_cas(volatile int *p, int t, int s)
{
	return __i386_cas_ptr(p, t, s);
}

#define a_barrier a_barrier
static inline void a_barrier()
{
	__asm__ __volatile__( "" : : : "memory" );
}

/*
 * a_store must not bypass the CAS discipline: in the lock-emulation
 * fallback a plain store could interleave inside an emulated CAS
 * critical section on the same word. Routing it through a_swap (which
 * is a CAS loop) keeps all RMW operations uniform. The seq-cst store
 * fence of the hardware implementation is not needed since every
 * atomic operation is already built on full-barrier CAS.
 */
#define a_store a_store
static inline void a_store(volatile int *p, int x)
{
	int old;
	do old = *p;
	while (a_cas(p, old, x) != old);
}

#define a_spin a_spin
static inline void a_spin()
{
	/* pause is rep nop on pre-SSE2 hardware: a harmless no-op. */
	__asm__ __volatile__( "pause" : : : "memory" );
}

#define a_crash a_crash
static inline void a_crash()
{
	__asm__ __volatile__( "hlt" : : : "memory" );
}

#define a_ctz_64 a_ctz_64
static inline int a_ctz_64(uint64_t x)
{
	int r;
	__asm__( "bsf %1,%0 ; jnz 1f ; bsf %2,%0 ; add $32,%0\n1:"
		: "=&r"(r) : "r"((unsigned)x), "r"((unsigned)(x>>32)) );
	return r;
}

#define a_ctz_32 a_ctz_32
static inline int a_ctz_32(uint32_t x)
{
	int r;
	__asm__( "bsf %1,%0" : "=r"(r) : "r"(x) );
	return r;
}

#define a_clz_32 a_clz_32
static inline int a_clz_32(uint32_t x)
{
	__asm__( "bsr %1,%0 ; xor $31,%0" : "=r"(x) : "r"(x) );
	return x;
}
