# i386 (80386/80486) support in musl

This document describes how this fork restores musl support for true
80386 hardware while keeping 80486+ machines (including all modern
hardware) on the fast native path.

## The problem

musl's i386 port requires `cmpxchg` for `a_cas` and configures builds
with `-march=i486`, so it never ran on a real 80386. The 80386 has no
compare-and-swap and no `xadd`; the only interprocessor/interrupt
atomic RMW it offers is `xchg` with memory (implicitly locked). On a
uniprocessor 386 the only ways a critical section can be interrupted
are preemption and signal delivery — exactly the events the Linux
`rseq` (restartable sequences, since 4.18) facility aborts critical
sections for.

## The three implementation tiers

`a_cas` is dispatched through a process-wide indirect pointer
(`__i386_cas_ptr`), following the established musl model of the arm
and sh ports. Exactly one tier is active per process, selected once
before any thread can exist:

| tier   | implementation        | selected when                     | correctness |
|--------|-----------------------|-----------------------------------|-------------|
| native | `lock cmpxchg`        | CPU is 80486+ (auto)              | UP and SMP  |
| rseq   | rseq critical section | true 80386, kernel has rseq (auto)| UP only     |
| lock   | xchg striped spinlock | 80386 without rseq (fallback)     | threads safe even on SMP, **not async-signal-safe** |

Why the rseq tier is never auto-selected on 486+ CPUs: rseq only
serializes against preemption, migration and signal delivery on the
executing CPU. It provides no protection against simultaneous stores
from another CPU, so it is not a correct CAS primitive on SMP. On a
uniprocessor 386 those other CPUs don't exist, and rseq provides
exactly the needed semantics — including async-signal safety, which
POSIX requires of `sem_post` and which the lock fallback cannot
provide.

CPU detection uses the EFLAGS AC-bit test: bit 18 of EFLAGS is stuck
at zero on the 386 and modifiable on the 486+. No `cpuid` (absent on
the 386) and no kernel help is needed.

For testing, the tier can be forced with
`MUSL_I386_CAS=native|rseq|lock` (ignored under AT_SECURE). Forcing
`rseq` on SMP hardware is only meaningful under single-CPU affinity
(e.g. `taskset -c 0`).

## Uniform discipline

All other RMW atomics (`a_xadd`, `a_inc`, `a_or`, `a_swap`, `a_store`,
...) are deliberately *not* hardware-defined even on 486+: everything
is derived from `a_cas` loops in `src/internal/atomic.h`. Mixed
native/emulated operations on the same word would break atomicity
under the emulated tiers, and since the tier can differ per machine,
uniformity is a correctness requirement, not an optimization choice.
The cost on modern hardware is minor: an extra CAS loop iteration in
contended cases for operations upstream implements as single locked
instructions.

## rseq integration

- `struct rseq` (32 bytes, 32-byte aligned) is embedded in
  `struct pthread` at fixed offset 32 (`rseq_space`); the assembly
  accesses `rseq_cs` as `%gs:40` directly. Static assertions in
  `rseq.c` pin the layout; alignment propagates through musl's
  `MIN_TLS_ALIGN` machinery.
- Registration covers all thread lifecycles: the main thread (either
  in `__init_tp` for static binaries, or in the dynamic linker's
  `__libc_start_init` before constructors for dynamic ones), created
  threads (first thing in the start trampoline), and fork children.
  Thread exit needs no unregistration (kernel handles it).
- The critical section aborts to a restart sequence that re-reads
  arguments and re-arms. The final store is the only commit; a
  `lock orl $0,(%esp)` StoreLoad fence follows on both paths to
  preserve musl's full-barrier `a_cas` semantics.
- The ldso TLS-swap corner: when the main thread's TLS is reinitialized
  (rare dynamic case with TLS in the app), the old rseq area is
  unregistered before registering the new one. The brief inconsistent
  window is confined to early ldso startup where no user signal
  handlers, no other threads, and no atomic operations exist.
- If the kernel lacks rseq (ENOSYS/seccomp/misaligned), the tier
  silently degrades to the lock fallback. If the kernel has rseq but
  registration of a created thread fails, the process crashes rather
  than corrupting memory.

## Building

`configure` now passes `-march=i386` (upstream used `-march=i486`),
so compilers cannot emit `bswap`/`cmpxchg`/`cmov` in generated code.
The entire libc binary was verified to contain exactly one `cmpxchg`
instruction — inside `__a_cas_native`, which is unreachable on 386 —
and no other instruction beyond the 80386 baseline (`pause` appears as
`rep nop`, a documented no-op on pre-SSE2 hardware; `xchg` and
`lock orl` memory fences are 386-legal).

Note for building the kernel side: 386 targets need the kernel's math
emulation (CONFIG_MATH_EMULATION) for floating point; the linux-retro
kernel tree already provides it, so musl needs no soft-float changes.

## Validation performed

Built with GCC 11.2.1 (`-march=i386`), validated on an x86_64 host
running 32-bit binaries:

- Static and dynamic linking, all four tiers: contended pthread mutex
  counters exact across 6 threads, `sem_post` from a signal handler at
  500 Hz while the main thread hammers atomics, semaphore ping-pong,
  malloc/free churn, fork-child threads. All pass.
- rseq tier exercised under `taskset -c 0` (UP semantics): instrumented
  abort counter confirmed kernel aborts fire and restart correctly
  (69 observed aborts in 60.8M critical sections, results exact).
  Kernel rseq semantics for 32-bit compat tasks independently verified
  with a bare-metal test.
- Fallback (lock) tier exercised on SMP both forced and through
  rseq-ENOSYS degradation: correct under full contention.
- Auto-detection on modern hardware selects native; no rseq
  registration occurs (verified by syscall probing).
