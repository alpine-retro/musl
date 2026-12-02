/*
 * i386 atomic compare-and-swap implementations.
 *
 * Three implementations are provided and selected at runtime through
 * __i386_cas_ptr (defined in rseq.c):
 *
 *   __a_cas_native - lock cmpxchg, for 80486 and newer CPUs (including
 *                  all modern hardware). Correct on UP and SMP.
 *
 *   __a_cas_rseq - restartable-sequence emulation, for true 80386
 *                  systems running a kernel with rseq (Linux >= 4.18).
 *                  Correct on the uniprocessor hardware the 80386
 *                  always is: the only interference sources there are
 *                  preemption and signal delivery, and the kernel
 *                  aborts the critical section for both. NOT correct
 *                  on SMP, because nothing prevents a simultaneous
 *                  store from another CPU, which is why this tier is
 *                  never auto-selected on 80486+ hardware.
 *
 *   __a_cas_lock - xchg-striped-spinlock emulation fallback, for 80386
 *                  systems whose kernels lack rseq. Correct for
 *                  multithreaded use even on SMP, but NOT
 *                  async-signal-safe: a signal handler interrupting a
 *                  CAS critical section and itself performing a CAS on
 *                  the same lock stripe deadlocks.
 *
 * All use the standard musl a_cas contract: returns the initial value
 * of *p; if it equaled t, s has been stored to *p.
 *
 * Position-independent addressing is done without any relocations in
 * .text: a call/pop obtains the instruction pointer and all local data
 * is reached by link-time-constant offsets, valid under PIC because
 * everything moves together.
 */

.text

/* ------------------------------------------------------------------ */
/* rseq-based CAS                                                      */
/* ------------------------------------------------------------------ */

/*
 * struct rseq lives inside struct pthread at fixed offset 32
 * (verified by static assertions in rseq.c):
 *   %gs:32  cpu_id_start
 *   %gs:36  cpu_id
 *   %gs:40  rseq_cs (low 32 bits; high 32 bits at %gs:44 stay zero)
 *
 * Only the low 32 bits of the kernel's 64-bit rseq_cs field are ever
 * written, as required for 32-bit architectures.
 */

.global __a_cas_rseq
.hidden __a_cas_rseq
.type __a_cas_rseq,@function
__a_cas_rseq:
	push %ebx
	push %esi
	call 1f
1:	pop %ebx
	addl $(.Lcs_desc - 1b), %ebx	/* ebx = &struct rseq_cs descriptor */
.Lcas_retry:
	mov 12(%esp), %ecx	/* p */
	mov 16(%esp), %edx	/* t */
	mov 20(%esp), %esi	/* s */
	/* arm the critical section: single-copy-atomic store */
	movl %ebx, %gs:40
.Lcs_start:
	mov (%ecx), %eax	/* old = *p */
	cmpl %edx, %eax
	jne .Lcs_fail
	mov %esi, (%ecx)	/* commit: *p = s */
.Lcs_end:
	/*
	 * Success path. The locked operation is a StoreLoad fence so
	 * that the emulated CAS keeps the full barrier semantics musl
	 * expects of a_cas even on SMP systems, where plain TSO stores
	 * would allow later loads to bypass the commit. It sits outside
	 * the critical section; atomicity does not depend on it.
	 */
	lock ; orl $0, (%esp)
	/* disarm and return old in eax */
	movl $0, %gs:40
	pop %esi
	pop %ebx
	ret
.Lcs_fail:
	/* compare failed: eax already holds old */
	lock ; orl $0, (%esp)
	movl $0, %gs:40
	pop %esi
	pop %ebx
	ret

	/*
	 * Abort entry point. The kernel requires the 4 bytes
	 * immediately preceding abort_ip to be the signature
	 * RSEQ_SIG = 0x53053053, here encoded as the immediate of a
	 * ud1 instruction so disassemblers stay in sync. Execution
	 * never falls into this; it is only reached by the kernel
	 * restarting an interrupted critical section.
	 */
	.byte 0x0f, 0xb9, 0x3d	/* ud1 0x53053053, %edi (sig as imm) */
	.long 0x53053053
.Lcas_abort:
	jmp .Lcas_retry

	/*
	 * Critical section descriptor. Placed in a writable section
	 * because it contains relocated addresses in PIC builds.
	 * version = 0, flags = 0 (restart on preempt/signal/migrate).
	 */
	.pushsection __rseq_cs, "aw"
	.balign 32
.Lcs_desc:
	.long 0, 0
	.long .Lcs_start, 0
	.long .Lcs_end - .Lcs_start, 0
	.long .Lcas_abort, 0
	.popsection

/* ------------------------------------------------------------------ */
/* xchg spinlock emulation CAS (fallback for kernels without rseq)     */
/* ------------------------------------------------------------------ */

.global __a_cas_lock
.hidden __a_cas_lock
.type __a_cas_lock,@function
__a_cas_lock:
	push %ebx
	push %esi
	call 1f
1:	pop %ebx
	addl $(.Lcas_locks - 1b), %ebx
	mov 12(%esp), %ecx	/* p */
	/* lock stripe = ((uintptr_t)p >> 2) & 63 */
	mov %ecx, %eax
	shr $2, %eax
	and $63, %eax
	lea (%ebx,%eax,4), %ebx	/* ebx = &locks[stripe] */
.Lacquire:
	mov $1, %eax
	xchg %eax, (%ebx)	/* atomic even on 80386 */
	test %eax, %eax
	jnz .Lspinwait
	/* critical section: plain load / compare / store */
	mov (%ecx), %eax	/* old = *p */
	cmpl 16(%esp), %eax	/* t */
	jne .Lrelease
	mov 20(%esp), %edx	/* s */
	mov %edx, (%ecx)
.Lrelease:
	movl $0, (%ebx)		/* release; x86 TSO makes this safe */
	pop %esi
	pop %ebx
	ret
.Lspinwait:
	pause			/* rep nop on pre-SSE2; hint only */
	mov (%ebx), %eax
	test %eax, %eax
	jnz .Lspinwait
	jmp .Lacquire

	.section .bss
	.balign 32
.Lcas_locks:
	.zero 256		/* 64 striped locks */

/* ------------------------------------------------------------------ */
/* native cmpxchg CAS (80486 and later)                                */
/* ------------------------------------------------------------------ */

/*
 * Used whenever the CPU is known to be a 80486 or newer, including
 * all modern hardware. This is exactly the operation upstream musl
 * uses for i386; it is correct on uniprocessor and SMP systems.
 * Detection of the CPU tier is in rseq.c (EFLAGS AC bit test).
 */
.text

.global __a_cas_native
.hidden __a_cas_native
.type __a_cas_native,@function
__a_cas_native:
	mov 4(%esp), %ecx	/* p */
	mov 8(%esp), %eax	/* t */
	mov 12(%esp), %edx	/* s */
	lock cmpxchg %edx, (%ecx)
	ret
