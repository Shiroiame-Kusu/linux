/*
 *  kernel/sched/alt_core.c
 *
 *  Core alternative kernel scheduler code and related syscalls
 *
 *  Copyright (C) 1991-2002  Linus Torvalds
 *
 *  2009-08-13	Brainfuck deadline scheduling policy by Con Kolivas deletes
 *		a whole lot of those previous things.
 *  2017-09-06	Priority and Deadline based Skip list multiple queue kernel
 *		scheduler by Alfred Chen.
 *  2019-02-20	BMQ(BitMap Queue) kernel scheduler by Alfred Chen.
 */
#define INSTANTIATE_EXPORTED_MIGRATE_DISABLE
#include <linux/sched.h>
#include <linux/sched/clock.h>
#include <linux/sched/cputime.h>
#include <linux/sched/debug.h>
#include <linux/sched/hotplug.h>
#include <linux/sched/init.h>
#include <linux/sched/isolation.h>
#include <linux/sched/loadavg.h>
#include <linux/sched/mm.h>
#include <linux/sched/nohz.h>
#include <linux/sched/rt.h>
#include <linux/sched/wake_q.h>

#include <linux/blkdev.h>
#include <linux/context_tracking.h>
#include <linux/completion.h>
#include <linux/cpuset.h>
#include <linux/debugfs.h>
#include <linux/delayacct.h>
#include <linux/init_task.h>
#include <linux/kcov.h>
#include <linux/kprobes.h>
#include <linux/nmi.h>
#include <linux/posix-timers.h>
#include <linux/refcount_api.h>
#include <linux/rseq.h>
#include <linux/scs.h>
#include <linux/wait_bit.h>

#include <uapi/linux/sched/types.h>

#include <asm/irq_regs.h>
#include <asm/switch_to.h>

#define CREATE_TRACE_POINTS
#include <trace/events/sched.h>
#include <trace/events/ipi.h>
#undef CREATE_TRACE_POINTS

#include "sched.h"
#include "smp.h"

#include "pelt.h"

#include "../../io_uring/io-wq.h"
#include "../smpboot.h"

/* Use CONFIG_PARAVIRT as this will avoid more #ifdef in arch code. */
#ifdef CONFIG_PARAVIRT
struct static_key paravirt_steal_rq_enabled;
#endif

EXPORT_TRACEPOINT_SYMBOL_GPL(ipi_send_cpu);
EXPORT_TRACEPOINT_SYMBOL_GPL(ipi_send_cpumask);

/*
 * Export tracepoints that act as a bare tracehook (ie: have no trace event
 * associated with them) to allow external modules to probe them.
 */
EXPORT_TRACEPOINT_SYMBOL_GPL(pelt_irq_tp);

#define sched_feat(x)	(1)
/*
 * Print a warning if need_resched is set for the given duration (if
 * LATENCY_WARN is enabled).
 *
 * If sysctl_resched_latency_warn_once is set, only one warning will be shown
 * per boot.
 */
__read_mostly int sysctl_resched_latency_warn_ms = 100;
__read_mostly int sysctl_resched_latency_warn_once = 1;

#define ALT_SCHED_VERSION "v7.0-r0-lf"

#define STOP_PRIO		(MAX_RT_PRIO - 1)

/*
 * Time slice
 * (default: 1 << 20 ns ~= 1.05 msec, units: nanoseconds)
 */
unsigned int sysctl_sched_base_slice __read_mostly	= (1 << 20);

#include "alt_core.h"

/* Reschedule if less than this many μs left */
#define RESCHED_NS		(100 << 10)

/**
 * sched_yield_type - Type of sched_yield() will be performed.
 * 0: No yield.
 * 1: Forfeit the slice, so equal-priority tasks run first; normal tasks are
 *    also deboosted. (default)
 */
int sched_yield_type __read_mostly = 1;

/*
 * sysctl_sched_ttwu_queue - what a wakeup does when its task is still being
 * switched out on another CPU, see ttwu_queue_wakelist().
 * 0: wait for the switch to finish, then place the task.
 * 1: hand the wakeup to that CPU if it is switching to its idle task.
 * 2: always hand the wakeup to that CPU. (default)
 */
static int sysctl_sched_ttwu_queue __read_mostly = 2;

/*
 * sysctl_sched_yield_to - what yield_to() does for a task waiting for a CPU,
 * which is how KVM yields to a preempted vCPU, see yield_to_task().
 * 0: nothing, yield_to() fails without yielding.
 * 1: run the task next on the caller's CPU, in the caller's place. (default)
 */
static int sysctl_sched_yield_to __read_mostly = 1;

#ifdef CONFIG_SCHED_SMT
DEFINE_STATIC_KEY_FALSE(sched_smt_present);
EXPORT_SYMBOL_GPL(sched_smt_present);

cpumask_t sched_smt_mask ____cacheline_aligned_in_smp;
#endif

DEFINE_PER_CPU_SHARED_ALIGNED(struct rq, runqueues);

struct sched_run_queue grq ____cacheline_aligned_in_smp;

DEFINE_PER_CPU_SHARED_ALIGNED(struct llist_head, preempt_list) = { NULL };

/* Count runnable transitions, including local waiters, exactly once. */
static DEFINE_PER_CPU(int, alt_nr_running);

#ifndef prepare_arch_switch
# define prepare_arch_switch(next)	do { } while (0)
#endif
#ifndef finish_arch_post_lock_switch
# define finish_arch_post_lock_switch()	do { } while (0)
#endif

/*
 * Sched prio of each CPU's current task. Written by the owning CPU on
 * nearly every context switch and read remotely by every wakeup placement
 * scan; as a plain array 16 CPUs shared one cache line, so each switch
 * invalidated the line for 15 other CPUs' scans. Per-CPU placement in the
 * shared-aligned section gives every writer its own line.
 */
static DEFINE_PER_CPU_SHARED_ALIGNED(int, sched_cpu_prio);
#define cpu_prio(cpu)	per_cpu(sched_cpu_prio, (cpu))

static cpumask_var_t cpu_sched_prio_mask[SCHED_LEVELS] ____cacheline_aligned_in_smp;
DECLARE_BITMAP(cpu_sched_prio_bitmap, SCHED_LEVELS)		____cacheline_aligned_in_smp;

#define SCHED_IDLE_LEVEL	(SCHED_LEVELS - 1 - IDLE_TASK_SCHED_PRIO)
#define sched_idle_mask	cpu_sched_prio_mask[SCHED_IDLE_LEVEL]

/*
 * cpu_sched_prio_bitmap has a bit per populated cpu_sched_prio_mask[] level,
 * and wakeup placement only visits levels whose bit is set. Each CPU's
 * transitions hold its rq lock. SMT idle transitions also hold the core
 * lock and can move siblings between topology levels. Different cores
 * still update the same masks concurrently.
 *
 * Clearing a level bit after a plain emptiness check could hide a CPU
 * joining that level until the next join. Both sides now store, then load
 * the other side's word, with a full barrier in between (store-buffering
 * shape), so at least one of them observes the other:
 *
 *   join:  set mask bit;   mb; set level bit if it reads clear
 *   leave: clear mask bit; if the mask reads empty: clear level bit;
 *          mb; set it again if the mask refilled meanwhile
 *
 * The bit can disagree with the mask during retirement. RT notification
 * has a direct rank fallback for this short window. Reading before
 * setting also keeps a locked RMW off this shared line whenever the bit is
 * already set, which on a busy system is nearly always.
 */
static __always_inline void sched_prio_level_publish(const int idx)
{
	smp_mb__after_atomic();
	if (!test_bit(idx, cpu_sched_prio_bitmap))
		set_bit(idx, cpu_sched_prio_bitmap);
}

static __always_inline void sched_prio_level_retire(const int idx)
{
	if (!cpumask_empty(cpu_sched_prio_mask[idx]))
		return;

	clear_bit(idx, cpu_sched_prio_bitmap);
	smp_mb__after_atomic();
	if (!cpumask_empty(cpu_sched_prio_mask[idx]))
		set_bit(idx, cpu_sched_prio_bitmap);
}

static __always_inline void sched_prio_level_join(const int cpu, const int idx)
{
	cpumask_set_cpu(cpu, cpu_sched_prio_mask[idx]);
	sched_prio_level_publish(idx);
}

static __always_inline void sched_prio_level_leave(const int cpu, const int idx)
{
	cpumask_clear_cpu(cpu, cpu_sched_prio_mask[idx]);
	sched_prio_level_retire(idx);
}

#include "alt_topology.c"

static __always_inline void sched_cpu_level_leave(const int cpu, const int prio)
{
	if (IDLE_TASK_SCHED_PRIO == prio)
		sched_clear_idle_mask(cpu);
	else
		sched_prio_level_leave(cpu, SCHED_LEVELS - 1 - prio);
}

static __always_inline void sched_cpu_level_join(const int cpu, const int prio)
{
	if (IDLE_TASK_SCHED_PRIO == prio)
		sched_set_idle_mask(cpu);
	else
		sched_prio_level_join(cpu, SCHED_LEVELS - 1 - prio);
}

/*
 * cpu_prio() always tracks the CPU's current task, but the CPU is published in
 * cpu_sched_prio_mask[] only while its rq is online: set_rq_offline() takes it
 * out of its level and set_rq_online() puts it back in at whatever cpu_prio()
 * says then. Both run under this rq->lock, as every caller of this does.
 */
static __always_inline bool update_sched_cpu_prio(const int cpu, const int prio)
{
	int last_prio = READ_ONCE(cpu_prio(cpu));

	if (prio == last_prio)
		return false;

	WRITE_ONCE(cpu_prio(cpu), prio);

	if (!cpu_rq(cpu)->online)
		return false;

	sched_cpu_level_leave(cpu, last_prio);
	sched_cpu_level_join(cpu, prio);
	/* A scan may have missed us between the two levels, even on promotion. */
	return true;
}

/* task function */
static inline const struct cpumask *task_user_cpus(struct task_struct *p)
{
	if (!p->user_cpus_ptr)
		return cpu_possible_mask; /* &init_task.cpus_mask */
	return p->user_cpus_ptr;
}

#ifdef CONFIG_CPUMASK_OFFSTACK
/* Keep independent ranks on separate cache lines even with few CPUs. */
static struct cpumask *__init alloc_sched_mask(void)
{
	return kzalloc(ALIGN(cpumask_size(), SMP_CACHE_BYTES), GFP_KERNEL | __GFP_NOFAIL);
}
#endif

static void __init sched_run_queue_init(struct sched_run_queue *q)
{
	int i;

	for (i = 0; i < SCHED_QUEUE_BITS; i++) {
#ifdef CONFIG_CPUMASK_OFFSTACK
		q->bucket[i].misses = alloc_sched_mask();
#endif
		raw_spin_lock_init(&q->bucket[i].lock);
		init_llist_head(&q->arrivals[i].head);
		INIT_LIST_HEAD(&q->bucket[i].fifo);
	}
	bitmap_zero(q->bitmap, SCHED_QUEUE_BITS);
}

/* need a wrapper since we may need to trace from modules */
EXPORT_TRACEPOINT_SYMBOL(sched_set_state_tp);

/* Call via the helper macro trace_set_current_state. */
void __trace_set_current_state(int state_value)
{
	trace_sched_set_state_tp(current, state_value);
}
EXPORT_SYMBOL(__trace_set_current_state);

/*
 * Task ownership and serialization
 *
 * Lock p->pi_lock before observing or modifying a task. A running task
 * is protected by its own rq lock, a local waiter by its destination rq
 * lock, and a global waiter by its bucket lock. The last CPU can change
 * without pi_lock during a pick. Revalidate ownership after locking.
 *
 * Pickers lock their own rq before the bucket. A modifier detaches a
 * global task and drops the bucket before acquiring an rq lock. Placement
 * under another rq lock uses trylock and a deferred kick on contention.
 * Wakeups still switching out can finish on the old CPU's wake list.
 *
 * p->state <- TASK_*:
 *
 *   is changed locklessly using set_current_state(), __set_current_state() or
 *   set_special_state(), see their respective comments, or by
 *   try_to_wake_up(). This latter uses p->pi_lock to serialize against
 *   concurrent self.
 *
 * p->on_rq <- { 0, 1 = TASK_ON_RQ_QUEUED, 2 = TASK_ON_RQ_MIGRATING,
 *	       12 = TASK_ON_RQ_PREEMPT }:
 *
 *   PREEMPT belongs to cpu_rq(p->wake_cpu). A task may be in ingress,
 *   on the pinned FIFO, or held by the picker under that rq lock.
 *   MIGRATING describes a detached task being modified under pi_lock.
 *
 * p->__sched_prio <- { -1, [0, SCHED_QUEUE_BITS) }:
 *
 *   Non-negative values identify the GRQ bucket through producer enqueue,
 *   arrival stack and consumer FIFO. Local FIFO ownership is instead
 *   identified by p->local_prio. Both indices are -1 for a running task.
 *
 * p->on_cpu <- { 0, 1 }:
 *
 *   is set by prepare_task() and cleared by finish_task() such that it will be
 *   set before p is scheduled-in and cleared after p is scheduled-out, both
 *   under rq->lock. Non-zero indicates the task is running on its CPU.
 *
 *   [ The astute reader will observe that it is possible for two tasks on one
 *     CPU to have ->on_cpu = 1 at the same time. ]
 *
 * task_cpu(p) records the last CPU until placement. A GRQ picker
 * publishes the new CPU before dropping the bucket membership token.
 */

/* A lock-free producer may have published the rank but not linked yet. */
static inline bool srq_owns_task(struct task_struct *p, int idx)
{
	/* Acquire the task state published before the rank by srq_enqueue_tail(). */
	return smp_load_acquire(&p->__sched_prio) == idx && task_on_rq_queued(p);
}

/*
 * Observe a task without changing its place in either queue. pi_lock
 * excludes wakeups and modifiers, but not picks. For global waiters the
 * bucket is the owner and task_rq() is only the last CPU they ran on.
 * Keep the actual lock in rf even when returning the last runqueue.
 */
struct rq *__task_rq_lock(struct task_struct *p, struct rq_flags *rf)
{
	lockdep_assert_held(&p->pi_lock);
	rf->queued = false;

	for (;;) {
		int idx = READ_ONCE(p->__sched_prio);
		struct rq *rq;
		int state;

		if (idx >= 0) {
			raw_spinlock_t *lock = &grq.bucket[idx].lock;

			raw_spin_lock(lock);
			if (srq_owns_task(p, idx)) {
				rf->lock = lock;
				return task_rq(p);
			}
			raw_spin_unlock(lock);
			continue;
		}

		rq = task_rq(p);
		raw_spin_lock(&rq->lock);
		/* A zero can also come from block_task() on a different CPU. */
		state = smp_load_acquire(&p->on_rq);
		if (rq == task_rq(p) &&
		    (!state || (state == TASK_ON_RQ_QUEUED && task_current(rq, p)) ||
		     (state == TASK_ON_RQ_PREEMPT && READ_ONCE(p->wake_cpu) == cpu_of(rq)))) {
			rf->lock = &rq->lock;
			return rq;
		}
		raw_spin_unlock(&rq->lock);
	}
}

static inline void __task_rq_unlock(struct task_struct *p, struct rq_flags *rf)
{
	raw_spin_unlock(rf->lock);
}

struct rq *_task_rq_lock(struct task_struct *p, struct rq_flags *rf)
{
	raw_spin_lock_irqsave(&p->pi_lock, rf->flags);
	return __task_rq_lock(p, rf);
}

static inline void rq_lock_irqsave(struct rq *rq, struct rq_flags *rf)
	__acquires(rq->lock)
{
	raw_spin_lock_irqsave(&rq->lock, rf->flags);
}

static inline void rq_unlock_irqrestore(struct rq *rq, struct rq_flags *rf)
	__releases(rq->lock)
{
	raw_spin_unlock_irqrestore(&rq->lock, rf->flags);
}

DEFINE_LOCK_GUARD_1(rq_lock_irqsave, struct rq,
		    rq_lock_irqsave(_T->lock, &_T->rf),
		    rq_unlock_irqrestore(_T->lock, &_T->rf),
		    struct rq_flags rf)

/*
 * RQ-clock updating methods:
 */

static void update_rq_clock_task(struct rq *rq, s64 delta)
{
/*
 * In theory, the compile should just see 0 here, and optimize out the call
 * to sched_rt_avg_update. But I don't trust it...
 */
	s64 __maybe_unused steal = 0, irq_delta = 0;

#ifdef CONFIG_IRQ_TIME_ACCOUNTING
	if (irqtime_enabled()) {
		irq_delta = irq_time_read(cpu_of(rq)) - rq->prev_irq_time;

		/*
		 * Since irq_time is only updated on {soft,}irq_exit, we might run into
		 * this case when a previous update_rq_clock() happened inside a
		 * {soft,}IRQ region.
		 *
		 * When this happens, we stop ->clock_task and only update the
		 * prev_irq_time stamp to account for the part that fit, so that a next
		 * update will consume the rest. This ensures ->clock_task is
		 * monotonic.
		 *
		 * It does however cause some slight miss-attribution of {soft,}IRQ
		 * time, a more accurate solution would be to update the irq_time using
		 * the current rq->clock timestamp, except that would require using
		 * atomic ops.
		 */
		if (irq_delta > delta)
			irq_delta = delta;

		rq->prev_irq_time += irq_delta;
		delta -= irq_delta;
		delayacct_irq(rq->curr, irq_delta);
	}
#endif
#ifdef CONFIG_PARAVIRT_TIME_ACCOUNTING
	if (static_key_false((&paravirt_steal_rq_enabled))) {
		u64 prev_steal;

		steal = prev_steal = paravirt_steal_clock(cpu_of(rq));
		steal -= rq->prev_steal_time_rq;

		if (unlikely(steal > delta))
			steal = delta;

		rq->prev_steal_time_rq = prev_steal;
		delta -= steal;
	}
#endif

	rq->clock_task += delta;

#ifdef CONFIG_HAVE_SCHED_AVG_IRQ
	/* Only the trace hook consumes IRQ PELT under ALT. */
	if (trace_pelt_irq_tp_enabled() && (irq_delta + steal))
		update_irq_load_avg(rq, irq_delta + steal);
#endif
}

static inline void update_rq_clock(struct rq *rq)
{
	s64 delta = sched_clock_cpu(cpu_of(rq)) - rq->clock;

	if (unlikely(delta <= 0))
		return;
	rq->clock += delta;
	sched_update_rq_clock(rq);
	update_rq_clock_task(rq, delta);
}

static inline void update_curr(struct rq *rq, struct task_struct *p)
{
	s64 ns = rq->clock_task - p->last_ran;

	p->sched_time += ns;
	cgroup_account_cputime(p, ns);
	account_group_exec_runtime(p, ns);

	/* Charge actual execution once, including short runs ending in sleep. */
	if (fair_policy(p->policy) && !rt_task(p))
		rq->fair_runtime += ns;
	p->time_slice -= ns;
	p->last_ran = rq->clock_task;
}

#define RQ_LOAD_BLOCK_MASK	(RQ_LOAD_BLOCK_NS - 1)

/*
 * Account [load_stamp, clock) under rq->lock, before changing rq->curr
 * on every idle transition. Give the completed block half the weight.
 * A partial block contributes its busy fraction instead of a binary vote.
 */
static inline void rq_load_update(struct rq *rq, bool active)
{
	u64 now = rq->clock, stamp = rq->load_stamp;
	u64 blocks = (now >> RQ_LOAD_BLOCK_SHIFT) - (stamp >> RQ_LOAD_BLOCK_SHIFT);
	bool busy = rq->curr != rq->idle;

	if (blocks) {
		unsigned int history;
		unsigned int runtime = rq->load_block;

		if (busy)
			runtime += RQ_LOAD_BLOCK_NS - (stamp & RQ_LOAD_BLOCK_MASK);
		/* Scale to [0, 256]. Whole blocks retain the old shift result. */
		history = (rq->load_history +
			   (runtime >> (RQ_LOAD_BLOCK_SHIFT - BITS_PER_BYTE))) >> 1;
		if (busy)
			history |= U8_MAX << BITS_PER_BYTE;
		rq->load_history = history >> min_t(u64, blocks - 1, BITS_PER_BYTE);
		rq->load_block = busy ? now & RQ_LOAD_BLOCK_MASK : 0;
	} else if (busy) {
		rq->load_block += now - stamp;
	}
	rq->load_stamp = now;

	/* A shared policy can sample us while our tick is stopped in idle. */
	WRITE_ONCE(rq->load_util, active ? rq->load_history : 0);
}

unsigned long rq_load_util(struct rq *rq, unsigned long max)
{
	return READ_ONCE(rq->load_util) * max / U8_MAX;
}

unsigned long sched_cpu_util(int cpu)
{
	return rq_load_util(cpu_rq(cpu), arch_scale_cpu_capacity(cpu));
}

#ifdef CONFIG_CPU_FREQ
/**
 * cpufreq_update_util - Take a note about CPU utilization changes.
 * @rq: Runqueue to carry out the update for.
 * @flags: Update reason flags.
 *
 * This function is called by the scheduler on the CPU whose utilization is
 * being updated.
 *
 * It can only be called from RCU-sched read-side critical sections.
 *
 * The way cpufreq is currently arranged requires it to evaluate the CPU
 * performance state (frequency/voltage) on a regular basis to prevent it from
 * being stuck in a completely inadequate performance level for too long.
 * That is not guaranteed to happen if the updates are only triggered from CFS
 * and DL, though, because they may not be coming in if only RT tasks are
 * active all the time (or there are RT tasks only).
 *
 * As a workaround for that issue, this function is called periodically by the
 * RT sched class to trigger extra cpufreq updates to prevent it from stalling,
 * but that really is a band-aid.  Going forward it should be replaced with
 * solutions targeted more specifically at RT tasks.
 */
static inline void cpufreq_update_util(struct rq *rq, unsigned int flags)
{
	struct update_util_data *data;

	rq_load_update(rq, true);
	data = rcu_dereference_sched(*per_cpu_ptr(&cpufreq_update_util_data, cpu_of(rq)));
	if (data)
		data->func(data, rq_clock(rq), flags);
}
#else /* !CONFIG_CPU_FREQ: */
static inline void cpufreq_update_util(struct rq *rq, unsigned int flags)
{
	rq_load_update(rq, true);
}
#endif /* !CONFIG_CPU_FREQ */

#if defined(CONFIG_CPU_FREQ_GOV_SCHEDUTIL) && defined(CONFIG_NO_HZ_FULL)
void sugov_refresh_busy(struct rq *rq)
{
	lockdep_assert_rq_held(rq);
	update_rq_clock(rq);
	cpufreq_update_util(rq, 0);
}
#endif

#ifdef CONFIG_NO_HZ_FULL
/*
 * Tick may be needed by tasks in the runqueue depending on their policy and
 * requirements. If tick is needed, lets send the target an IPI to kick it out
 * of nohz mode if necessary.
 */
static noinline void update_full_tick(struct rq *rq)
{
	int cpu = cpu_of(rq);

	lockdep_assert_rq_held(rq);
#ifdef CONFIG_POSIX_TIMERS
	if (rt_task(rq->curr) && task_rlimit(rq->curr, RLIMIT_RTTIME) != RLIM_INFINITY) {
		tick_nohz_dep_set_cpu(cpu, TICK_DEP_BIT_SCHED);
		return;
	}
#endif

	if (READ_ONCE(cpu_prio(cpu)) != IDLE_TASK_SCHED_PRIO &&
	    is_preempt_list_empty(cpu) && !srq_has_queued(cpu)) {
		tick_nohz_dep_clear_cpu(cpu, TICK_DEP_BIT_SCHED);
		/*
		 * A remote GRQ producer can set the bit without rq->lock
		 * after the empty test. Order the clear before rechecking
		 * its publication. Either the work is visible here or its
		 * later tick_nohz_dep_set_cpu() wins.
		 */
		smp_mb__after_atomic();
		if (is_preempt_list_empty(cpu) && !srq_has_queued(cpu))
			return;
	}
	tick_nohz_dep_set_cpu(cpu, TICK_DEP_BIT_SCHED);
}

static __always_inline void sched_update_tick_dependency(struct rq *rq)
{
	if (tick_nohz_full_cpu(cpu_of(rq)))
		update_full_tick(rq);
}
#else /* !CONFIG_NO_HZ_FULL: */
static inline void sched_update_tick_dependency(struct rq *rq) { }
#endif /* !CONFIG_NO_HZ_FULL */

#if defined(CONFIG_NO_HZ_FULL) && defined(CONFIG_POSIX_TIMERS)
/* prlimit() can change the shared limit while an RT thread runs tickless. */
void sched_rt_watchdog_update(struct task_struct *tsk)
{
	struct task_struct *p;

	if (!tick_nohz_full_enabled())
		return;

	guard(rcu)();
	for_each_thread(tsk, p) {
		struct rq *rq = task_rq(p);

		if (!tick_nohz_full_cpu(cpu_of(rq)))
			continue;

		/* Switch-in and priority changes refresh the dependency too. */
		guard(raw_spinlock_irqsave)(&rq->lock);
		if (rq->curr == p && rt_task(p))
			sched_update_tick_dependency(rq);
	}
}
#endif

bool sched_task_on_rq(struct task_struct *p)
{
	return task_on_rq_queued(p) || task_on_rq_preempt(p);
}

unsigned long get_wchan(struct task_struct *p)
{
	unsigned long ip = 0;
	unsigned int state;

	if (!p || p == current)
		return 0;

	/* Only get wchan if task is blocked and we can keep it that way. */
	raw_spin_lock_irq(&p->pi_lock);
	state = READ_ONCE(p->__state);
	smp_rmb(); /* see try_to_wake_up() */
	if (state != TASK_RUNNING && state != TASK_WAKING && !p->on_rq)
		ip = __get_wchan(p);
	raw_spin_unlock_irq(&p->pi_lock);

	return ip;
}

/*
 * try_cmpxchg based fetch_or() macro so it works for different integer types:
 */
#define fetch_or(ptr, mask)						\
	({								\
		typeof(ptr) _ptr = (ptr);				\
		typeof(mask) _mask = (mask);				\
		typeof(*_ptr) _val = *_ptr;				\
									\
		do {							\
		} while (!try_cmpxchg(_ptr, &_val, _val | _mask));	\
	_val;								\
})

#ifdef TIF_POLLING_NRFLAG
/*
 * Atomically set TIF_NEED_RESCHED and test for TIF_POLLING_NRFLAG,
 * this avoids any races wrt polling state changes and thereby avoids
 * spurious IPIs.
 */
static inline bool set_nr_and_not_polling(struct thread_info *ti, int tif)
{
	return !(fetch_or(&ti->flags, 1 << tif) & _TIF_POLLING_NRFLAG);
}

/*
 * Atomically set TIF_NEED_RESCHED if TIF_POLLING_NRFLAG is set.
 *
 * If this returns true, then the idle task promises to call
 * sched_ttwu_pending() and reschedule soon.
 */
static bool set_nr_if_polling(struct task_struct *p)
{
	struct thread_info *ti = task_thread_info(p);
	typeof(ti->flags) val = READ_ONCE(ti->flags);

	do {
		if (!(val & _TIF_POLLING_NRFLAG))
			return false;
		if (val & _TIF_NEED_RESCHED)
			return true;
	} while (!try_cmpxchg(&ti->flags, &val, val | _TIF_NEED_RESCHED));

	return true;
}

#else /* !TIF_POLLING_NRFLAG: */
static inline bool set_nr_and_not_polling(struct thread_info *ti, int tif)
{
	set_ti_thread_flag(ti, tif);
	return true;
}

static inline bool set_nr_if_polling(struct task_struct *p)
{
	return false;
}
#endif /* !TIF_POLLING_NRFLAG */

static bool __wake_q_add(struct wake_q_head *head, struct task_struct *task)
{
	struct wake_q_node *node = &task->wake_q;

	/*
	 * Atomically grab the task, if ->wake_q is !nil already it means
	 * it's already queued (either by us or someone else) and will get the
	 * wakeup due to that.
	 *
	 * In order to ensure that a pending wakeup will observe our pending
	 * state, even in the failed case, an explicit smp_mb() must be used.
	 */
	smp_mb__before_atomic();
	if (unlikely(cmpxchg_relaxed(&node->next, NULL, WAKE_Q_TAIL)))
		return false;

	/*
	 * The head is context local, there can be no concurrency.
	 */
	*head->lastp = node;
	head->lastp = &node->next;
	return true;
}

/**
 * wake_q_add() - queue a wakeup for 'later' waking.
 * @head: the wake_q_head to add @task to
 * @task: the task to queue for 'later' wakeup
 *
 * Queue a task for later wakeup, most likely by the wake_up_q() call in the
 * same context, _HOWEVER_ this is not guaranteed, the wakeup can come
 * instantly.
 *
 * This function must be used as-if it were wake_up_process(); IOW the task
 * must be ready to be woken at this location.
 */
void wake_q_add(struct wake_q_head *head, struct task_struct *task)
{
	if (__wake_q_add(head, task))
		get_task_struct(task);
}

/**
 * wake_q_add_safe() - safely queue a wakeup for 'later' waking.
 * @head: the wake_q_head to add @task to
 * @task: the task to queue for 'later' wakeup
 *
 * Queue a task for later wakeup, most likely by the wake_up_q() call in the
 * same context, _HOWEVER_ this is not guaranteed, the wakeup can come
 * instantly.
 *
 * This function must be used as-if it were wake_up_process(); IOW the task
 * must be ready to be woken at this location.
 *
 * This function is essentially a task-safe equivalent to wake_q_add(). Callers
 * that already hold reference to @task can call the 'safe' version and trust
 * wake_q to do the right thing depending whether or not the @task is already
 * queued for wakeup.
 */
void wake_q_add_safe(struct wake_q_head *head, struct task_struct *task)
{
	if (!__wake_q_add(head, task))
		put_task_struct(task);
}

void wake_up_q(struct wake_q_head *head)
{
	struct wake_q_node *node = head->first;

	while (node != WAKE_Q_TAIL) {
		struct task_struct *task;

		task = container_of(node, struct task_struct, wake_q);
		node = node->next;
		/* pairs with cmpxchg_relaxed() in __wake_q_add() */
		WRITE_ONCE(task->wake_q.next, NULL);
		/* Task can safely be re-inserted now. */

		/*
		 * wake_up_process() executes a full barrier, which pairs with
		 * the queueing in wake_q_add() so as not to miss wakeups.
		 */
		wake_up_process(task);
		put_task_struct(task);
	}
}

/*
 * resched_curr - mark rq's current task 'to be rescheduled now'.
 *
 * On UP this means the setting of the need_resched flag, on SMP it
 * might also involve a cross-CPU call to trigger the scheduler on
 * the target CPU.
 */
static inline void __resched_curr(struct rq *rq, int tif)
{
	struct task_struct *curr = rq->curr;
	struct thread_info *cti = task_thread_info(curr);
	bool need_ipi;
	int cpu;

	lockdep_assert_held(&rq->lock);

	/*
	 * Always immediately preempt the idle task; no point in delaying doing
	 * actual work.
	 */
	if (is_idle_task(curr) && tif == TIF_NEED_RESCHED_LAZY)
		tif = TIF_NEED_RESCHED;

	if (cti->flags & ((1 << tif) | _TIF_NEED_RESCHED))
		return;

	cpu = cpu_of(rq);

	if (cpu == smp_processor_id()) {
		set_ti_thread_flag(cti, tif);
		if (tif == TIF_NEED_RESCHED)
			set_preempt_need_resched();
		trace_sched_set_need_resched_tp(curr, cpu, tif);
		return;
	}

	need_ipi = set_nr_and_not_polling(cti, tif);
	trace_sched_set_need_resched_tp(curr, cpu, tif);
	if (need_ipi) {
		if (tif == TIF_NEED_RESCHED)
			smp_send_reschedule(cpu);
	} else {
		trace_sched_wake_idle_without_ipi(cpu);
	}
}

void __trace_set_need_resched(struct task_struct *curr, int tif)
{
	trace_sched_set_need_resched_tp(curr, smp_processor_id(), tif);
}
EXPORT_SYMBOL_GPL(__trace_set_need_resched);

static inline void resched_curr(struct rq *rq)
{
	__resched_curr(rq, TIF_NEED_RESCHED);
}

#ifdef CONFIG_PREEMPT_DYNAMIC
static DEFINE_STATIC_KEY_FALSE(sk_dynamic_preempt_lazy);
static __always_inline bool dynamic_preempt_lazy(void)
{
	return static_branch_unlikely(&sk_dynamic_preempt_lazy);
}
#else /* !CONFIG_PREEMPT_DYNAMIC: */
static __always_inline bool dynamic_preempt_lazy(void)
{
	return IS_ENABLED(CONFIG_PREEMPT_LAZY);
}
#endif /* !CONFIG_PREEMPT_DYNAMIC */

static __always_inline int get_lazy_tif_bit(void)
{
	if (dynamic_preempt_lazy())
		return TIF_NEED_RESCHED_LAZY;

	return TIF_NEED_RESCHED;
}

static inline void resched_curr_lazy(struct rq *rq)
{
	__resched_curr(rq, get_lazy_tif_bit());
}

void resched_cpu(int cpu)
{
	struct rq *rq = cpu_rq(cpu);
	unsigned long flags;

	raw_spin_lock_irqsave(&rq->lock, flags);
	if (cpu_online(cpu) || cpu == smp_processor_id())
		resched_curr(cpu_rq(cpu));
	raw_spin_unlock_irqrestore(&rq->lock, flags);
}

#ifdef CONFIG_NO_HZ_COMMON
/*
 * This routine will record that the CPU is going idle with tick stopped.
 * This info will be used in performing idle load balancing in the future.
 */
void nohz_balance_enter_idle(int cpu) {}

/*
 * In the semi idle case, use the nearest busy CPU for migrating timers
 * from an idle CPU.  This is good for power-savings.
 *
 * We don't do similar optimization for completely idle system, as
 * selecting an idle CPU will add more delays to the timers than intended
 * (as that CPU's timer base may not be up to date wrt jiffies etc).
 */
int get_nohz_timer_target(void)
{
	int i, cpu = smp_processor_id(), default_cpu = -1;
	cpumask_var_t *mask, *end_mask;
	const struct cpumask *hk_mask;

	if (housekeeping_cpu(cpu, HK_TYPE_KERNEL_NOISE)) {
		if (!idle_cpu(cpu))
			return cpu;
		default_cpu = cpu;
	}

	hk_mask = housekeeping_cpumask(HK_TYPE_KERNEL_NOISE);
	end_mask = per_cpu(cpu_affinity_end_mask, cpu);

	for (mask = per_cpu(cpu_affinity_masks, cpu); mask < end_mask; mask++)
		for_each_cpu_and(i, *mask, hk_mask)
			if (cpu_online(i) && !idle_cpu(i))
				return i;

	if (default_cpu == -1)
		default_cpu = housekeeping_any_cpu(HK_TYPE_KERNEL_NOISE);
	cpu = default_cpu;

	return cpu;
}

/*
 * When add_timer_on() enqueues a timer into the timer wheel of an
 * idle CPU then this timer might expire before the next timer event
 * which is scheduled to wake up that CPU. In case of a completely
 * idle system the next event might even be infinite time into the
 * future. wake_up_idle_cpu() ensures that the CPU is woken up and
 * leaves the inner idle loop so the newly added timer is taken into
 * account when the CPU goes back to idle and evaluates the timer
 * wheel for the next timer event.
 */
static inline void wake_up_idle_cpu(int cpu)
{
	struct rq *rq = cpu_rq(cpu);

	if (cpu == smp_processor_id())
		return;

	/*
	 * Set TIF_NEED_RESCHED and send an IPI if in the non-polling
	 * part of the idle loop. This forces an exit from the idle loop
	 * and a round trip to schedule(). Now this could be optimized
	 * because a simple new idle loop iteration is enough to
	 * re-evaluate the next tick. Provided some re-ordering of tick
	 * nohz functions that would need to follow TIF_NR_POLLING
	 * clearing:
	 *
	 * - On most architectures, a simple fetch_or on ti::flags with a
	 *   "0" value would be enough to know if an IPI needs to be sent.
	 *
	 * - x86 needs to perform a last need_resched() check between
	 *   monitor and mwait which doesn't take timers into account.
	 *   There a dedicated TIF_TIMER flag would be required to
	 *   fetch_or here and be checked along with TIF_NEED_RESCHED
	 *   before mwait().
	 *
	 * However, remote timer enqueue is not such a frequent event
	 * and testing of the above solutions didn't appear to report
	 * much benefits.
	 */
	if (set_nr_and_not_polling(task_thread_info(rq->idle), TIF_NEED_RESCHED))
		smp_send_reschedule(cpu);
	else
		trace_sched_wake_idle_without_ipi(cpu);
}

static inline bool wake_up_full_nohz_cpu(int cpu)
{
	/*
	 * We just need the target to call irq_exit() and re-evaluate
	 * the next tick. The nohz full kick at least implies that.
	 * If needed we can still optimize that later with an
	 * empty IRQ.
	 */
	if (cpu_is_offline(cpu))
		return true;  /* Don't try to wake offline CPUs. */
	if (tick_nohz_full_cpu(cpu)) {
		if (cpu != smp_processor_id() ||
		    tick_nohz_tick_stopped())
			tick_nohz_full_kick_cpu(cpu);
		return true;
	}

	return false;
}

void wake_up_nohz_cpu(int cpu)
{
	if (!wake_up_full_nohz_cpu(cpu))
		wake_up_idle_cpu(cpu);
}

static void nohz_csd_func(void *info)
{
	struct rq *rq = info;
	int cpu = cpu_of(rq);
	unsigned int flags;

	/*
	 * Release the rq::nohz_csd.
	 */
	flags = atomic_fetch_andnot(NOHZ_KICK_MASK, nohz_flags(cpu));
	WARN_ON(!(flags & NOHZ_KICK_MASK));

	/*
	 * The mainline-derived body raised SCHED_SOFTIRQ here, but no
	 * SCHED_SOFTIRQ handler is registered in the alt scheduler build
	 * (fair.c's open_softirq() is not compiled) -- if this CSD ever
	 * became reachable that raise would invoke a NULL softirq action.
	 * Nothing sends this CSD today (no kick_ilb()); keep only the
	 * flag release that parks it safely.
	 */
}

#endif /* CONFIG_NO_HZ_COMMON */

/* Keep the topology updates out of the common repeat-yield path. */
static noinline void yield_deboost(struct rq *rq, struct task_struct *p)
{
	do_sched_yield_type_1(p, rq);
	if (update_sched_cpu_prio(cpu_of(rq), task_sched_prio(p)))
		smp_mb__after_atomic(); /* Publish the drop before the pick. */
}

static __always_inline void yield_task(struct rq *rq)
{
	struct task_struct *p;

	if (!READ_ONCE(sched_yield_type))
		return;

	p = current;
	if (p == rq->idle)
		return;

	/*
	 * Forfeit the rest of the slice so check_curr() admits equal-priority
	 * tasks on this pick. POSIX asks it of SCHED_FIFO/RR, and mainline's
	 * EEVDF yield pushes the deadline out by a slice to the same end.
	 * Deboosting alone did nothing for a task already at the bottom of
	 * its range, i.e. every CPU hog, because a running task is only
	 * replaced by a strictly better one: two equal spinners sharing a CPU
	 * each called sched_yield() ~4.4M times in 2 s for ~1,500 switches.
	 */
	p->time_slice = 0;
	/* Expired even for a task its slice does not expire, see check_curr(). */
	rq->yielded = true;

	/*
	 * Publish a changed rank before the GRQ scan so a concurrent waker
	 * sees the deboost. A repeat yield has no new rank to publish.
	 */
	if (!rt_task(p) && p->boost_prio != MAX_PRIORITY_ADJ)
		yield_deboost(rq, p);
}

static __always_inline
int __task_state_match(struct task_struct *p, unsigned int state)
{
	if (READ_ONCE(p->__state) & state)
		return 1;

	if (READ_ONCE(p->saved_state) & state)
		return -1;

	return 0;
}

static __always_inline
int task_state_match(struct task_struct *p, unsigned int state)
{
	/*
	 * Serialize against current_save_and_set_rtlock_wait_state(),
	 * current_restore_rtlock_saved_state(), and __refrigerator().
	 */
	guard(raw_spinlock_irq)(&p->pi_lock);

	return __task_state_match(p, state);
}

/*
 * wait_task_inactive - wait for a thread to unschedule.
 *
 * Wait for the thread to block in any of the states set in @match_state.
 * If it changes, i.e. @p might have woken up, then return zero.  When we
 * succeed in waiting for @p to be off its CPU, we return a positive number
 * (its total switch count).  If a second call a short while later returns the
 * same number, the caller can be sure that @p has remained unscheduled the
 * whole time.
 *
 * The caller must ensure that the task *will* unschedule sometime soon,
 * else this function might spin for a *long* time. This function can't
 * be called with interrupts off, or it may introduce deadlock with
 * smp_call_function() if an IPI is sent by the same process we are
 * waiting to become inactive.
 */
unsigned long wait_task_inactive(struct task_struct *p, unsigned int match_state)
{
	int running, queued, match;
	unsigned long ncsw;
	struct rq_flags rf;

	for (;;) {
		/*
		 * If the task is actively running on another CPU
		 * still, just relax and busy-wait without holding
		 * any locks.
		 *
		 * NOTE! Since we don't hold any locks, it's not
		 * even sure that "rq" stays as the right runqueue!
		 * But we don't care, since this will return false
		 * if the runqueue has changed and p is actually now
		 * running somewhere else!
		 */
		while (task_on_cpu(p)) {
			if (!task_state_match(p, match_state))
				return 0;
			cpu_relax();
		}

		/*
		 * Ok, time to look more closely! We need the rq
		 * lock now, to be *sure*. If we're wrong, we'll
		 * just go back and repeat.
		 */
		raw_spin_lock_irqsave(&p->pi_lock, rf.flags);
		__task_rq_lock(p, &rf);
		trace_sched_wait_task(p);
		running = task_on_cpu(p);
		queued = task_on_rq_queued(p) || task_on_rq_preempt(p);
		ncsw = 0;
		if ((match = __task_state_match(p, match_state))) {
			/*
			 * When matching on p->saved_state, consider this task
			 * still queued so it will wait.
			 */
			if (match < 0)
				queued = 1;
			ncsw = p->nvcsw | LONG_MIN; /* sets MSB */
		}
		__task_rq_unlock(p, &rf);
		raw_spin_unlock_irqrestore(&p->pi_lock, rf.flags);

		/*
		 * If it changed from the expected state, bail out now.
		 */
		if (unlikely(!ncsw))
			break;

		/*
		 * Was it really running after all now that we
		 * checked with the proper locks actually held?
		 *
		 * Oops. Go back and try again..
		 */
		if (unlikely(running)) {
			cpu_relax();
			continue;
		}

		/*
		 * It's not enough that it's not actively running,
		 * it must be off the runqueue _entirely_, and not
		 * preempted!
		 *
		 * So if it was still runnable (but just not actively
		 * running right now), it's preempted, and we should
		 * yield - it could be a while.
		 */
		if (unlikely(queued)) {
			ktime_t to = NSEC_PER_SEC / HZ;

			set_current_state(TASK_UNINTERRUPTIBLE);
			schedule_hrtimeout(&to, HRTIMER_MODE_REL_HARD);
			continue;
		}

		/*
		 * Ahh, all good. It wasn't running, and it wasn't
		 * runnable, which means that it will never become
		 * running in the future either. We're all done!
		 */
		break;
	}

	return ncsw;
}

#ifdef CONFIG_SCHED_HRTICK
/*
 * Use HR-timers to deliver accurate preemption points.
 */

static void __used hrtick_clear(struct rq *rq)
{
	if (hrtimer_active(&rq->hrtick_timer))
		hrtimer_cancel(&rq->hrtick_timer);
}

/*
 * High-resolution timer tick.
 * Runs from hardirq context with interrupts disabled.
 */
static enum hrtimer_restart hrtick(struct hrtimer *timer)
{
	struct rq *rq = container_of(timer, struct rq, hrtick_timer);

	WARN_ON_ONCE(cpu_of(rq) != smp_processor_id());

	raw_spin_lock(&rq->lock);
	resched_curr(rq);
	raw_spin_unlock(&rq->lock);

	return HRTIMER_NORESTART;
}

static inline bool hrtick_enabled(struct rq *rq)
{
	return cpu_active(cpu_of(rq)) && hrtimer_highres_enabled();
}

static inline bool hrtick_needs_rearm(struct hrtimer *timer, ktime_t expires)
{
	/*
	 * Queued is false when the timer is not started or currently
	 * running the callback. In both cases, restart. If queued check
	 * whether the expiry time actually changes substantially.
	 */
	return !hrtimer_is_queued(timer) ||
		abs(expires - hrtimer_get_expires(timer)) > 5000;
}

static inline bool hrtick_can_start(struct rq *rq, struct task_struct *p)
{
	return p->time_slice < (s64)TICK_NSEC && task_timesliced(p) &&
	       !test_tsk_need_resched(p) && hrtick_enabled(rq);
}

#define HRTICK_MIN_NS	(10 * NSEC_PER_USEC)

/* Callers hold this CPU's rq lock with IRQs off. */
static inline void hrtick_start(struct rq *rq, s64 delay)
{
	struct hrtimer *timer = &rq->hrtick_timer;
	ktime_t time;

	/* Avoid a storm of timer interrupts on very short slices. */
	time = ktime_add_ns(ktime_get(), max_t(s64, delay, HRTICK_MIN_NS));
	if (hrtick_needs_rearm(timer, time))
		hrtimer_start(timer, time, HRTIMER_MODE_ABS_PINNED_HARD);
}

static inline void hrtick_schedule_enter(struct rq *rq)
{
	rq->hrtick_rearm = hrtimer_test_and_clear_rearm_deferred();
}

static noinline bool hrtick_has_peer(struct rq *rq, struct task_struct *next)
{
	int cpu = cpu_of(rq);
	int prio;

	if (next == rq->idle || !task_timesliced(next) || !hrtick_enabled(rq))
		return false;
	if (!llist_empty(per_cpu_ptr(&preempt_list, cpu)))
		return true;

	/* RR keeps its rank on expiry. Ordinary tasks can rotate ranks. */
	prio = task_sched_prio(next);
	if (rq->local.nr && (!rt_task(next) || rq->local.best <= prio))
		return true;
	return srq_has_below(cpu, prio + 1);
}

/* Only transitions into or out of RR change this mask. */
static cpumask_t hrtick_rr_cpus ____cacheline_aligned_in_smp;

static inline void hrtick_rr_update(int cpu, bool was_rr, bool rr)
{
	if (likely(was_rr == rr))
		return;
	if (rr) {
		cpumask_set_cpu(cpu, &hrtick_rr_cpus);
		/* Publish even a same-rank FIFO -> RR change before testing the GRQ. */
		smp_mb__after_atomic();
	} else {
		cpumask_clear_cpu(cpu, &hrtick_rr_cpus);
	}
}

/* Scan the nominal expiry and outstanding request together. */
struct hrtick_rr_cpu {
	struct irq_work work;
	u64 expires;
};

static void hrtick_rr_workfn(struct irq_work *work);
static DEFINE_PER_CPU_SHARED_ALIGNED(struct hrtick_rr_cpu, hrtick_rr) = {
	.work = IRQ_WORK_INIT_HARD(hrtick_rr_workfn),
};

static inline s64 hrtick_rr_left(struct rq *rq)
{
	struct task_struct *curr = rq->curr;

	return curr->time_slice - (s64)(rq->clock_task - curr->last_ran);
}

/*
 * Use rq clock time to compare expiries across CPUs. IRQ and steal
 * time can move the actual expiry. Recheck the budget under rq->lock.
 */
static inline void hrtick_rr_publish(struct rq *rq)
{
	WRITE_ONCE(per_cpu(hrtick_rr, cpu_of(rq)).expires, rq->clock + hrtick_rr_left(rq));
}

/*
 * Use the remaining CPU time without charging it twice or ending an
 * unspent turn. Only the target CPU may start the pinned timer.
 */
static bool hrtick_rr_peer(struct rq *rq, int prio)
{
	struct task_struct *curr = rq->curr;
	int cpu = cpu_of(rq);
	s64 left;

	lockdep_assert_held(&rq->lock);
	if (curr->policy != SCHED_RR || task_sched_prio(curr) != prio ||
	    hrtimer_is_queued(&rq->hrtick_timer) || test_tsk_need_resched(curr) ||
	    !hrtick_enabled(rq))
		return false;
	update_rq_clock(rq);
	left = hrtick_rr_left(rq);
	if (left >= (s64)TICK_NSEC)
		return false;
	if (left <= 0)
		resched_curr(rq);
	else if (cpu == smp_processor_id())
		hrtick_start(rq, left);
	else
		return irq_work_queue_on(&per_cpu(hrtick_rr, cpu).work, cpu);
	return true;
}

static void hrtick_rr_workfn(struct irq_work *work)
{
	struct rq *rq = this_rq();

	/* The request may outlive either task. Revalidate both on the target. */
	guard(raw_spinlock)(&rq->lock);
	if (rq->curr->policy == SCHED_RR && hrtick_has_peer(rq, rq->curr))
		hrtick_rr_peer(rq, task_sched_prio(rq->curr));
}

/*
 * The caller may hold another rq or a bucket lock. Never wait for
 * the target lock, and let a contended CPU recheck after unlocking.
 */
static bool hrtick_rr_request(int cpu, int prio)
{
	struct irq_work *work = &per_cpu(hrtick_rr, cpu).work;
	struct rq *rq = cpu_rq(cpu);
	bool requested;

	if (!raw_spin_trylock(&rq->lock))
		return irq_work_queue_on(work, cpu);

	/* BUSY can outlive a callback that already dropped this lock. */
	requested = !irq_work_is_pending(work) && hrtick_rr_peer(rq, prio);
	raw_spin_unlock(&rq->lock);
	return requested;
}

/*
 * Cover one new expiry per arrival. CPU order need not match slice
 * order, and several arrivals must not all target an armed CPU. Rank
 * the hints in one pass and retain one alternate in case a concurrent
 * arrival claims our target. Only those two rq locks may be tried.
 */
static noinline int hrtick_rr_target(int prio, const struct cpumask *allowed,
				     const struct cpumask *peers, int skip)
{
	int cpu, best = nr_cpu_ids, second = nr_cpu_ids, covered = nr_cpu_ids;
	u64 first = U64_MAX, next = U64_MAX;

	if (!hrtimer_highres_enabled())
		return nr_cpu_ids;

	for_each_cpu_and(cpu, allowed, peers) {
		struct hrtick_rr_cpu *rr = per_cpu_ptr(&hrtick_rr, cpu);
		u64 expires;

		if (cpu == skip || !cpu_active(cpu) || READ_ONCE(cpu_prio(cpu)) != prio)
			continue;
		if (irq_work_is_busy(&rr->work) || hrtimer_is_queued(&cpu_rq(cpu)->hrtick_timer)) {
			covered = cpu;
			continue;
		}
		expires = READ_ONCE(rr->expires);
		if (expires < first) {
			next = first;
			second = best;
			first = expires;
			best = cpu;
		} else if (expires < next) {
			next = expires;
			second = cpu;
		}
	}
	if (best < nr_cpu_ids) {
		if (hrtick_rr_request(best, prio))
			return best;
		if (second < nr_cpu_ids && hrtick_rr_request(second, prio))
			return second;
	} else if (covered < nr_cpu_ids) {
		/* An old timer may be in the process of being cancelled. */
		hrtick_rr_request(covered, prio);
	}
	return covered;
}

static inline void hrtick_rr_queued(int prio, const struct cpumask *allowed, int skip)
{
	hrtick_rr_target(prio, allowed, &hrtick_rr_cpus, skip);
}

static __always_inline void hrtick_schedule_exit(struct rq *rq)
{
	struct task_struct *next = rq->curr;

	if (unlikely(next->policy == SCHED_RR))
		hrtick_rr_publish(rq);

	/*
	 * Decide after finish_task() has placed the outgoing task. It can
	 * be the only peer of a short-slice RR winner. Keep tick precision
	 * for longer slices and for sleepers with nobody waiting, avoiding
	 * a timer start and cancellation on each blocking handoff.
	 */
	if (next->time_slice < (s64)TICK_NSEC && hrtick_has_peer(rq, next)) {
		hrtick_start(rq, next->time_slice);
	} else if (hrtimer_is_queued(&rq->hrtick_timer)) {
		/*
		 * Discard an expiry left over from a previous pick. With
		 * interrupts disabled the local callback cannot be running.
		 */
		hrtimer_cancel(&rq->hrtick_timer);
	}

	if (rq->hrtick_rearm)
		__hrtimer_rearm_deferred();
}

static void hrtick_rq_init(struct rq *rq)
{
	hrtimer_setup(&rq->hrtick_timer, hrtick, CLOCK_MONOTONIC,
		      HRTIMER_MODE_REL_HARD | HRTIMER_MODE_LAZY_REARM);
}
#else	/* !CONFIG_SCHED_HRTICK: */
static inline void hrtick_clear(struct rq *rq)
{
}

static inline void hrtick_rq_init(struct rq *rq)
{
}

static inline void hrtick_schedule_enter(struct rq *rq)
{
}

static inline void hrtick_schedule_exit(struct rq *rq)
{
}

static inline void hrtick_rr_peer(struct rq *rq, int prio) { }
static inline void hrtick_rr_queued(int prio, const struct cpumask *allowed, int skip) { }
static inline int hrtick_rr_target(int prio, const struct cpumask *allowed,
				   const struct cpumask *peers, int skip)
{
	return nr_cpu_ids;
}
static inline void hrtick_rr_update(int cpu, bool was_rr, bool rr) { }
#endif	/* !CONFIG_SCHED_HRTICK */

/*
 * last_ran has no consumer between a wake or switch-out and dispatch.
 * Use it for the order of equal-rank waiters across queues. BMQ can use
 * the existing clock sample. RT requires a strict order even on machines
 * with clock skew, so sequence only those turns, independently by rank.
 */
static inline void mark_waiter(struct task_struct *p, u64 now, bool head)
{
	if (unlikely(rt_task(p))) {
		int rank = task_sched_prio(p);

		p->pq_order = atomic64_inc_return_relaxed(&grq.arrivals[rank].rt_order);
	} else {
		p->pq_order = now;
	}
	p->pq_rt_head = head;
}

/* Newer heads precede older ones. Tails run oldest first. */
static inline bool queued_before(const struct task_struct *p, const struct task_struct *other)
{
	s64 delta = p->pq_order - other->pq_order;

	if (p->pq_rt_head != other->pq_rt_head)
		return p->pq_rt_head;
	return p->pq_rt_head ? delta > 0 : delta < 0;
}

/*
 * An older RT turn can return from a handoff or another queue. New heads
 * and new tails insert in constant time. Only a returning turn can land
 * inside the list. For a local queue, @anchor is its first task and the
 * caller has already compared it with @p.
 */
static void rt_insert_after(struct task_struct *p, struct list_head *anchor)
{
	struct task_struct *other;
	struct list_head *pos = anchor;

	if (!p->pq_rt_head && (list_empty(anchor) ||
	    !queued_before(p, list_last_entry(anchor, struct task_struct, pq_fifo)))) {
		list_add_tail(&p->pq_fifo, anchor);
		return;
	}
	list_for_each_entry(other, anchor, pq_fifo) {
		if (!queued_before(other, p))
			break;
		pos = &other->pq_fifo;
	}
	list_add(&p->pq_fifo, pos);
}

/*
 * RT sequences are assigned before placement. Publication can therefore
 * happen out of sequence even for two concurrent wakes. Keep one ordered
 * FIFO per RT rank so a newer turn can never hide an older one in a batch.
 * Ordinary and user-idle producers retain their lockless arrival stack.
 */
static void srq_enqueue_rt(struct sched_run_queue *srq, struct task_struct *p)
{
	int idx = task_sched_prio(p);
	struct srq_bucket *bucket = &srq->bucket[idx];

	raw_spin_lock(&bucket->lock);
	WRITE_ONCE(p->__sched_prio, idx);
	p->pq_any_cpu = p->nr_cpus_allowed >= nr_cpu_ids;
	/* An insertion can precede an affinity prefix cached by a picker. */
	bucket->skip = NULL;
	if (unlikely(bucket->has_misses)) {
		if (p->pq_any_cpu)
			srq_clear_misses(srq, idx);
		else if (!cpumask_andnot(bucket->misses, bucket->misses, p->cpus_ptr))
			WRITE_ONCE(bucket->has_misses, false);
	}
	rt_insert_after(p, &bucket->fifo);
	srq_bucket_bit_announce(srq, idx);
	raw_spin_unlock(&bucket->lock);
	srq_count_enqueue();
	/* Pair with publication checks even when the bit was already set. */
	smp_mb();
}

static inline void srq_enqueue(struct sched_run_queue *srq, struct task_struct *p)
{
	if (unlikely(rt_task(p)))
		srq_enqueue_rt(srq, p);
	else
		srq_enqueue_tail(srq, p);
}

static inline bool is_cpu_allowed(struct task_struct *p, int cpu);
static inline struct rq *wakeup_rq_trylock(struct task_struct *p, int *kick_cpu);
static noinline void kick_preempt_cpu(int cpu, bool global);

/*
 * Unlike a direct handoff, a GRQ kick reserves no task. The target may
 * instead run a stronger pinned task. Remember to look for another CPU
 * after that decision. Multiple senders can share one pending scan.
 */
static inline void resched_grq(struct rq *rq)
{
	WRITE_ONCE(rq->grq_kick, true);
	resched_curr(rq);
}

/* IRQs are off. A concurrent switch refreshes the dependency itself. */
static inline bool tick_peer_timesliced(int cpu, int prio)
{
	struct task_struct *curr;

	if (prio >= MIN_SCHED_NORMAL_PRIO)
		return true;

	/* FIFO and PI-boosted non-RR tasks never rotate on expiry. */
	curr = rcu_dereference_sched(cpu_rq(cpu)->curr);
	return curr && READ_ONCE(curr->policy) == SCHED_RR;
}

#ifdef CONFIG_NO_HZ_FULL
static noinline int queued_task_tick_cpu(struct task_struct *p, const struct cpumask *allowed)
{
	int prev = task_cpu(p), prio = READ_ONCE(p->__sched_prio);
	int cpu, service = nr_cpu_ids;

	/*
	 * This is a post-publication hint. A picker may already have taken
	 * @p. An affinity or priority change republishes and notifies anew.
	 * The owner supplies a stable mask or a snapshot taken before enqueue.
	 */
	if (prio < 0)
		return nr_cpu_ids;

	/* Preserve locality only if the previous CPU can admit this peer. */
	if (tick_nohz_full_cpu(prev) && READ_ONCE(cpu_prio(prev)) == prio &&
	    cpu_active(prev) && cpumask_test_cpu(prev, allowed) && tick_peer_timesliced(prev, prio))
		return prev;

	for_each_cpu_and(cpu, allowed, tick_nohz_full_mask) {
		int running = READ_ONCE(cpu_prio(cpu));

		if (!cpu_active(cpu))
			continue;
		if (running == prio && tick_peer_timesliced(cpu, prio))
			return cpu;
		/* A stronger ordinary rank also offers periodic service. */
		if (running >= MIN_SCHED_NORMAL_PRIO && running < prio &&
		    prio < USER_IDLE_SCHED_PRIO)
			service = cpu;
	}
	return service;
}

static inline void update_queued_task_tick_dependency(struct task_struct *p,
						      const struct cpumask *allowed)
{
	int cpu;

	if (!tick_nohz_full_enabled())
		return;
	cpu = queued_task_tick_cpu(p, allowed);
	/*
	 * Only the rq owner may clear a dependency. A stale remote clear
	 * could undo a concurrent pinned enqueue or a change to RT limits.
	 */
	if (cpu < nr_cpu_ids && srq_has_queued(cpu))
		tick_nohz_dep_set_cpu(cpu, TICK_DEP_BIT_SCHED);
}
#else
static inline void update_queued_task_tick_dependency(struct task_struct *p,
						      const struct cpumask *allowed) { }
#endif

/* Snapshot the other RR CPUs at this rank. The target rechecks its runner. */
static bool rr_remaining_peers(struct cpumask *peers, int prio, int lost)
{
	const struct cpumask *level = cpu_sched_prio_mask[SCHED_LEVELS - 1 - prio];
	int cpu;

	if (!cpumask_and(peers, level, cpu_active_mask))
		return false;
	__cpumask_clear_cpu(lost, peers);
#ifdef CONFIG_SCHED_HRTICK
	if (hrtimer_highres_enabled())
		return cpumask_and(peers, peers, &hrtick_rr_cpus);
#endif
	/* Without a high-resolution timer only stopped ticks need a kick. */
	for_each_cpu(cpu, peers)
		if (!tick_nohz_full_cpu(cpu) || !tick_peer_timesliced(cpu, prio))
			__cpumask_clear_cpu(cpu, peers);
	return !cpumask_empty(peers);
}

/*
 * Losing an RR CPU can strand a global waiter even before the timer
 * request reaches that CPU. Restore both the expiry and its tick fallback
 * on a remaining eligible CPU. Two waiters can share a CPU but need
 * distinct expiries. Return true if we retired a CPU from this pass.
 * The bucket lock stabilizes affinity.
 */
static bool rr_retarget_waiter(struct task_struct *p, int prio, int lost,
			       struct cpumask *peers)
{
	const struct cpumask *allowed = p->cpus_ptr;
	int cpu, first;

	if (!cpumask_test_cpu(lost, allowed))
		return false;
	first = cpumask_first_and(allowed, peers);
	if (first >= nr_cpu_ids)
		return false;

	cpu = hrtick_rr_target(prio, allowed, peers, lost);
	/* A full slice or a low-resolution configuration uses the tick. */
	if (cpu >= nr_cpu_ids)
		cpu = first;
	if (tick_nohz_full_cpu(cpu))
		tick_nohz_dep_set_cpu(cpu, TICK_DEP_BIT_SCHED);
	__cpumask_clear_cpu(cpu, peers);
	return true;
}

static noinline void rr_retarget(struct rq *rq, int prio)
{
	struct sched_run_queue *srq = rq_srq(rq);
	struct srq_bucket *bucket = &srq->bucket[prio];
	struct cpumask *peers = this_rq()->scratch_mask;
	const struct cpumask *misses;
	int cpu = cpu_of(rq);
	struct task_struct *p;

	lockdep_assert_rq_held(rq);
	lockdep_assert_irqs_disabled();
	/*
	 * Publish the loss before checking for waiters, pairing with the
	 * post-enqueue target search. cpu_prio() may already have been
	 * reserved for a handoff, even when the old task was still running.
	 */
	smp_mb();
	if (!test_bit(prio, srq->bitmap) || !srq_may_run(srq, prio, cpu) ||
	    !rr_remaining_peers(peers, prio, cpu))
		return;

	guard(raw_spinlock)(&bucket->lock);
	/* All RT waiters are in the ordered FIFO, including late arrivals. */
	misses = bucket->has_misses ? bucket->misses : NULL;
	if (misses && (cpumask_test_cpu(cpu, misses) || cpumask_subset(peers, misses)))
		return;

	list_for_each_entry(p, &bucket->fifo, pq_fifo) {
		if (!rr_retarget_waiter(p, prio, cpu, peers))
			continue;
		if (cpumask_empty(peers) || (misses && cpumask_subset(peers, misses)))
			break;
	}
}

#ifdef CONFIG_NO_HZ_FULL
/*
 * A GRQ arrival can restart just one tick. If that CPU stops offering
 * ordinary service, a peer may still be running tickless. Reconsider
 * only waiters that could have depended on this CPU. Its new rank is
 * already visible to queued_task_tick_cpu().
 */
static noinline void nohz_retarget_waiters(int cpu, int first)
{
	int idx;

	if (cpumask_any_but(tick_nohz_full_mask, cpu) >= nr_cpu_ids)
		return;

	/* Pair the change of rank with the post-publication GRQ scan. */
	smp_mb();
	for (idx = srq_next_candidate(cpu, first, SCHED_QUEUE_BITS);
	     idx < SCHED_QUEUE_BITS;
	     idx = srq_next_candidate(cpu, idx + 1, SCHED_QUEUE_BITS)) {
		struct srq_bucket *bucket = &grq.bucket[idx];
		struct task_struct *p;

		guard(raw_spinlock)(&bucket->lock);
		if (!llist_empty(&grq.arrivals[idx].head))
			srq_bucket_refill(&grq, idx);
		list_for_each_entry(p, &bucket->fifo, pq_fifo)
			if (cpumask_test_cpu(cpu, p->cpus_ptr))
				update_queued_task_tick_dependency(p, p->cpus_ptr);
	}
}
#endif

static inline void leave_rank(struct rq *rq, int prio, bool was_rr, struct task_struct *next)
{
	if (was_rr) {
		if ((IS_ENABLED(CONFIG_SCHED_HRTICK) || tick_nohz_full_enabled()) &&
		    (next->policy != SCHED_RR || task_sched_prio(next) != prio))
			rr_retarget(rq, prio);
		return;
	}
#ifdef CONFIG_NO_HZ_FULL
	if (!tick_nohz_full_cpu(cpu_of(rq)) || prio < MIN_SCHED_NORMAL_PRIO ||
	    prio == IDLE_TASK_SCHED_PRIO)
		return;
	if (rt_task(next))
		nohz_retarget_waiters(cpu_of(rq), MIN_SCHED_NORMAL_PRIO);
	else if (prio == USER_IDLE_SCHED_PRIO && fair_policy(next->policy) && next != rq->idle)
		nohz_retarget_waiters(cpu_of(rq), USER_IDLE_SCHED_PRIO);
#endif
}

static int srq_remote_target(const struct cpumask *allowed, int cpu, int limit);

/*
 * Requeues have no pi_lock. After publication a picker can run the task
 * and an affinity setter can rewrite its mask. IRQs pin our scratch storage
 * and protect the lifetime of the task, not the contents of its mask.
 */
static inline const struct cpumask *requeue_mask(struct task_struct *p)
{
	struct rq *rq = this_rq();

	lockdep_assert_irqs_disabled();
	if (p->nr_cpus_allowed >= nr_cpu_ids)
		return cpu_possible_mask;
	cpumask_copy(rq->scratch_mask, &p->cpus_mask);
	return rq->scratch_mask;
}

/*
 * The grq side of the idle-entry handshake with pick_next_task(): a CPU
 * going idle publishes its idle level and then looks at the grq; whoever
 * enqueues into the grq must look at the levels afterwards, with a full
 * barrier in between on both sides. Then at least one side sees the other
 * -- the idle CPU finds the task, or the enqueuer finds the idle CPU -- and
 * a task cannot sit in the grq next to a CPU that went idle concurrently.
 *
 * notify_queued_task() is that look for wakeups. finish_task() and
 * migrate_preempt_task() search before enqueue. Even a contended target
 * does not replace this post-publication check. For RT requeues include
 * busy CPUs that dropped rank since the initial search, since a lower
 * FIFO task need never reschedule. IRQs off protect @p's lifetime.
 */
static inline void notify_grq(struct task_struct *p,
					const struct cpumask *allowed, int skip,
					struct task_struct *next)
{
	int cpu, prio;

	/* Order publication before checking for newly available CPUs. */
	smp_mb__after_atomic();
	prio = READ_ONCE(p->__sched_prio);
	if (prio < 0)
		return;
	update_queued_task_tick_dependency(p, allowed);
	/*
	 * At an ordinary RR rotation, schedule exit checks the local
	 * slice. If the new runner could already compete on every CPU
	 * allowed to the returnee, no CPU gained a new peer. A narrower
	 * replacement can expose earlier expiries elsewhere.
	 */
	if (unlikely(prio < MIN_SCHED_NORMAL_PRIO) &&
	    (!next || next->policy != SCHED_RR || task_sched_prio(next) != prio ||
	     !cpumask_subset(allowed, next->cpus_ptr)))
		hrtick_rr_queued(prio, allowed, skip);
	/* A fresh wake (no excluded CPU) still needs the busy-rank scan. */
	if (skip < 0 || unlikely(prio < MIN_SCHED_NORMAL_PRIO) || tick_nohz_full_enabled()) {
		cpu = srq_remote_target(allowed, skip, SCHED_LEVELS - 1 - prio);
		if (cpu < nr_cpu_ids)
			kick_preempt_cpu(cpu, true);
		return;
	}
	/* Check the mask directly even while its level bit is being retired. */
	for_each_cpu_and(cpu, allowed, sched_idle_mask) {
		if (cpu != skip && cpu_active(cpu)) {
			kick_preempt_cpu(cpu, true);
			return;
		}
	}
}

/*
 * A global picker can already be running @p, even with pi_lock held.
 * Use the published rank and the affinity protected by pi_lock. Repeating
 * wakeup placement here would race with changes to boost and migration
 * state, and could take a blocking lock on a newly pinned runner.
 */
static inline void notify_queued_task(struct task_struct *p)
{
	lockdep_assert_held(&p->pi_lock);
	notify_grq(p, &p->cpus_mask, -1, NULL);
}

static void block_task(struct rq *rq, struct task_struct *p)
{
	this_cpu_dec(alt_nr_running);
	sched_task_deactivate(p, rq);

#ifdef CONFIG_POSIX_TIMERS
	/* Preemption, migration and sched_yield() must preserve the budget. */
	if (unlikely(p->rt_timeout))
		p->rt_timeout = 0;
#endif

	if (p->sched_contributes_to_load)
		this_cpu_inc(grq_nr_uninterruptible);

	if (p->in_iowait) {
		atomic_inc(&rq->nr_iowait);
		delayacct_blkio_start();
	}

	ASSERT_EXCLUSIVE_WRITER(p->on_rq);
	WARN_ON_ONCE(READ_ONCE(p->__sched_prio) != -1);
	WRITE_ONCE(p->__sched_prio, -1);

	/*
	 * The moment this write goes through, ttwu() can swoop in and migrate
	 * this task, rendering our rq->__lock ineffective.
	 *
	 * __schedule()				try_to_wake_up()
	 *   LOCK rq->__lock			  LOCK p->pi_lock
	 *   pick_next_task()
	 *     pick_next_task_fair()
	 *       pick_next_entity()
	 *         dequeue_entities()
	 *           __block_task()
	 *             RELEASE p->on_rq = 0	  if (p->on_rq && ...)
	 *					    break;
	 *
	 *					  ACQUIRE (after ctrl-dep)
	 *
	 *					  cpu = select_task_rq();
	 *					  set_task_cpu(p, cpu);
	 *					  ttwu_queue()
	 *					    ttwu_do_activate()
	 *					      LOCK rq->__lock
	 *					      activate_task()
	 *					        STORE p->on_rq = 1
	 *   UNLOCK rq->__lock
	 *
	 * Callers must ensure to not reference @p after this -- we no longer
	 * own it.
	 */
	smp_store_release(&p->on_rq, 0);
}

static inline void __set_task_cpu(struct task_struct *p, unsigned int cpu)
{
	/*
	 * After ->cpu is set up to a new value, task_access_lock(p, ...) can be
	 * successfully executed on another CPU. We must ensure that updates of
	 * per-task data have been completed by this moment.
	 */
	smp_wmb();

	WRITE_ONCE(task_thread_info(p)->cpu, cpu);
	rseq_sched_set_ids_changed(p);
}

static inline void set_task_cpu(struct task_struct *p, unsigned int new_cpu)
{
	unsigned int state = READ_ONCE(p->__state);

	/*
	 * We should only call set_task_cpu() on a running task in pick_next_task().
	 */
	WARN_ON_ONCE(state != TASK_RUNNING && !task_on_rq_queued(p) &&
		     !task_on_rq_preempt(p) &&
		     !task_on_rq_migrating(p));

	/*
	 * Clearly, migrating tasks to offline CPUs is a fairly daft thing.
	 */
	WARN_ON_ONCE(!cpu_online(new_cpu));

	/*
	 * We should not see migration disabled task be picked in pick_next_task().
	 */
	WARN_ON_ONCE(is_migration_disabled(p));
	trace_sched_migrate_task(p, new_cpu);

	if (task_cpu(p) != new_cpu)
		perf_event_task_migrate(p);

	__set_task_cpu(p, new_cpu);
}

/*
 * set_task_cpu() for a task a pick takes out of the grq, split around the
 * bucket lock. The cpu store must precede the task leaving its bucket -- a
 * waker that then sees __sched_prio == -1 goes by task_rq(), see
 * ttwu_runnable() -- but the perf and rseq hooks only have to precede the
 * task running, so the picker makes them after the unlock: rseq's flag in
 * particular sits on a line of its own, a cache miss every migrating pick
 * otherwise took while all the bucket's other pickers waited. Of
 * set_task_cpu()'s WARNs none can fire here: a grq task is queued, never
 * migration-disabled, and the CPU picking it is online.
 */
static __always_inline void srq_pick_set_cpu(struct task_struct *p, unsigned int new_cpu)
{
	trace_sched_migrate_task(p, new_cpu);
	smp_wmb();
	WRITE_ONCE(task_thread_info(p)->cpu, new_cpu);
}

static __always_inline void srq_pick_migrated(struct task_struct *p)
{
	perf_event_task_migrate(p);
	rseq_sched_set_ids_changed(p);
}

void migrate_disable(void)
{
	__migrate_disable();
}
EXPORT_SYMBOL_GPL(migrate_disable);

void migrate_enable(void)
{
	__migrate_enable();
}
EXPORT_SYMBOL_GPL(migrate_enable);

static inline bool rq_has_pinned_tasks(struct rq *rq)
{
	return rq->nr_pinned;
}

/*
 * Per-CPU kthreads are allowed to run on !active && online CPUs, see
 * __set_cpus_allowed_ptr() and select_fallback_rq().
 */
static inline bool is_cpu_allowed(struct task_struct *p, int cpu)
{
	/* When not in the task's cpumask, no point in looking further. */
	if (!cpumask_test_cpu(cpu, p->cpus_ptr))
		return false;

	/* migrate_disabled() must be allowed to finish. */
	if (is_migration_disabled(p))
		return cpu_online(cpu);

	/* Non kernel threads are not allowed during either online or offline. */
	if (!(p->flags & PF_KTHREAD))
		return cpu_active(cpu) && task_cpu_possible(cpu, p);

	/* KTHREAD_IS_PER_CPU is always allowed. */
	if (kthread_is_per_cpu(p))
		return cpu_online(cpu);

	/* Regular kernel threads don't get to stay during offline. */
	if (cpu_dying(cpu))
		return false;

	/* But are allowed during online. */
	return cpu_online(cpu);
}

/*
 * is_cpu_allowed() for a grq task, see pq_any_cpu at srq_enqueue_tail(): one
 * allowed on every CPU is allowed on any active one, for user tasks and
 * unbound kthreads alike, without reading its affinity -- another remote
 * cache line, read under the bucket lock.
 */
static __always_inline bool srq_task_allowed(struct task_struct *p, int cpu)
{
	return (p->pq_any_cpu && cpu_active(cpu)) || is_cpu_allowed(p, cpu);
}

/*
 * Each pinned FIFO is a circular list anchored by its first task. A
 * singleton keeps its initialized pq_fifo unchanged. This both halves
 * the array of heads and avoids list operations on two-task switches.
 * local_prio identifies membership even when list_empty() is true.
 */
static __always_inline void local_enqueue(struct rq *rq, struct task_struct *p, int prio)
{
	struct alt_local_queue *q = &rq->local;
	struct task_struct *head = q->head[prio];

	lockdep_assert_held(&rq->lock);
	WARN_ON_ONCE(p->local_prio != -1 || p->__sched_prio != -1);
	p->local_prio = prio;
	if (!head) {
		q->head[prio] = p;
		__set_bit(prio, q->bitmap);
		if (!q->nr || prio < q->best)
			q->best = prio;
	} else if (likely(prio >= MIN_SCHED_NORMAL_PRIO)) {
		list_add_tail(&p->pq_fifo, &head->pq_fifo);
	} else if (queued_before(p, head)) {
		list_add_tail(&p->pq_fifo, &head->pq_fifo);
		q->head[prio] = p;
	} else {
		rt_insert_after(p, &head->pq_fifo);
	}
	WRITE_ONCE(q->nr, q->nr + 1);
}

static void local_dequeue(struct rq *rq, struct task_struct *p)
{
	struct alt_local_queue *q = &rq->local;
	int prio = p->local_prio;

	lockdep_assert_held(&rq->lock);
	if (list_empty(&p->pq_fifo)) {
		q->head[prio] = NULL;
		__clear_bit(prio, q->bitmap);
		if (q->nr > 1 && prio == q->best)
			q->best = sched_next_bit(q->bitmap, SCHED_QUEUE_BITS, prio + 1);
	} else {
		if (q->head[prio] == p)
			q->head[prio] = list_next_entry(p, pq_fifo);
		list_del_init(&p->pq_fifo);
	}
	p->local_prio = -1;
	WRITE_ONCE(q->nr, q->nr - 1);
}

/*
 * A directed yield prefers a resident for this pick only. Physically
 * moving it to the front would reorder the FIFO if stronger work won.
 * Displaced ingress drops the hint before transferring ownership.
 */
static inline struct task_struct *local_first(struct alt_local_queue *q, int rank)
{
	if (unlikely(q->yield_target) && q->yield_target->local_prio == rank)
		return q->yield_target;
	return q->head[rank];
}

static __always_inline void __queue_preempt_locked(struct rq *rq, struct task_struct *p, int prio)
{
	int cpu = cpu_of(rq);

	if ((p->nr_cpus_allowed == 1 || is_migration_disabled(p)) && is_cpu_allowed(p, cpu))
		local_enqueue(rq, p, prio);
	else
		llist_add(&p->pq_node, per_cpu_ptr(&preempt_list, cpu));
}

/* Leave only the hot switch-out call site forced inline. */
static inline void queue_preempt_locked(struct rq *rq, struct task_struct *p, int prio)
{
	__queue_preempt_locked(rq, p, prio);
}

static inline void mm_update_cpus_allowed(struct mm_struct *mm, const cpumask_t *affmask);

static inline void
set_cpus_allowed_common(struct task_struct *p, struct affinity_context *ctx)
{
	cpumask_copy(&p->cpus_mask, ctx->new_mask);
	p->nr_cpus_allowed = cpumask_weight(ctx->new_mask);
	mm_update_cpus_allowed(p->mm, ctx->new_mask);

	/*
	 * An affinity change may invalidate even a low-ranked resident.
	 * Return it to ingress so the next pick re-places it unconditionally.
	 */
	if (task_on_rq_preempt(p) && !is_migration_disabled(p)) {
		struct rq *rq = task_rq(p);

		if (p->local_prio >= 0) {
			local_dequeue(rq, p);
			llist_add(&p->pq_node, per_cpu_ptr(&preempt_list, cpu_of(rq)));
		}
		resched_curr(rq);
	}

	/*
	 * Swap in a new user_cpus_ptr if SCA_USER flag set
	 */
	if (ctx->flags & SCA_USER)
		swap(p->user_cpus_ptr, ctx->user_mask);
}

static void
do_set_cpus_allowed(struct task_struct *p, struct affinity_context *ctx)
{
	lockdep_assert_held(&p->pi_lock);
	set_cpus_allowed_common(p, ctx);
}

/*
 * Used for kthread_bind() and select_fallback_rq(), in both cases the user
 * affinity (if any) should be destroyed too.
 */
void set_cpus_allowed_force(struct task_struct *p, const struct cpumask *new_mask)
{
	struct affinity_context ac = {
		.new_mask  = new_mask,
		.user_mask = NULL,
		.flags     = SCA_USER,	/* clear the user requested mask */
	};
	union cpumask_rcuhead {
		cpumask_t cpumask;
		struct rcu_head rcu;
	};

	struct rq_flags rf;

	lockdep_assert_held(&p->pi_lock);
	if (unlikely(task_on_rq_migrating(p))) {
		/*
		 * Fallback during wakeup_modified_task(): this pi_lock owner
		 * already detached the task. Taking the modify lock again
		 * would wait for our own requeue. Only reacquire the rq lock.
		 */
		struct rq *rq = task_rq(p);

		guard(raw_spinlock)(&rq->lock);
		do_set_cpus_allowed(p, &ac);
	} else {
		__task_modify_lock(p, &rf);
		do_set_cpus_allowed(p, &ac);
		__task_modify_unlock(p, &rf);
	}

	/*
	 * Because this is called with p->pi_lock held, it is not possible
	 * to use kfree() here (when PREEMPT_RT=y), therefore punt to using
	 * kfree_rcu().
	 */
	kfree_rcu((union cpumask_rcuhead *)ac.user_mask, rcu);
}

int dup_user_cpus_ptr(struct task_struct *dst, struct task_struct *src,
		      int node)
{
	cpumask_t *user_mask;
	unsigned long flags;

	/*
	 * Always clear dst->user_cpus_ptr first as their user_cpus_ptr's
	 * may differ by now due to racing.
	 */
	dst->user_cpus_ptr = NULL;

	/*
	 * This check is racy and losing the race is a valid situation.
	 * It is not worth the extra overhead of taking the pi_lock on
	 * every fork/clone.
	 */
	if (data_race(!src->user_cpus_ptr))
		return 0;

	user_mask = alloc_user_cpus_ptr(node);
	if (!user_mask)
		return -ENOMEM;

	/*
	 * Use pi_lock to protect content of user_cpus_ptr
	 *
	 * Though unlikely, user_cpus_ptr can be reset to NULL by a concurrent
	 * do_set_cpus_allowed().
	 */
	raw_spin_lock_irqsave(&src->pi_lock, flags);
	if (src->user_cpus_ptr) {
		swap(dst->user_cpus_ptr, user_mask);
		cpumask_copy(dst->user_cpus_ptr, src->user_cpus_ptr);
	}
	raw_spin_unlock_irqrestore(&src->pi_lock, flags);

	if (unlikely(user_mask))
		kfree(user_mask);

	return 0;
}

static inline struct cpumask *clear_user_cpus_ptr(struct task_struct *p)
{
	struct cpumask *user_mask = NULL;

	swap(p->user_cpus_ptr, user_mask);

	return user_mask;
}

void release_user_cpus_ptr(struct task_struct *p)
{
	kfree(clear_user_cpus_ptr(p));
}

/**
 * task_curr - is this task currently executing on a CPU?
 * @p: the task in question.
 *
 * Return: 1 if the task is currently executing. 0 otherwise.
 */
inline int task_curr(const struct task_struct *p)
{
	return cpu_curr(task_cpu(p)) == p;
}

/***
 * kick_process - kick a running thread to enter/exit the kernel
 * @p: the to-be-kicked thread
 *
 * Cause a process which is running on another CPU to enter
 * kernel-mode, without any delay. (to get signals handled.)
 *
 * NOTE: this function doesn't have to take the runqueue lock,
 * because all it wants to ensure is that the remote task enters
 * the kernel. If the IPI races and the task has been migrated
 * to another CPU then no harm is done and the purpose has been
 * achieved as well.
 */
void kick_process(struct task_struct *p)
{
	guard(preempt)();
	int cpu = task_cpu(p);

	if ((cpu != smp_processor_id()) && task_curr(p))
		smp_send_reschedule(cpu);
}
EXPORT_SYMBOL_GPL(kick_process);

/*
 * Affinity updates hold rq->lock and p->pi_lock. The switch path can
 * temporarily pin cpus_ptr under rq->lock before clearing on_cpu. Wakers
 * wait for that handoff before consulting the pointer with pi_lock held.
 *
 * A few notes on cpu_active vs cpu_online:
 *
 *  - cpu_active must be a subset of cpu_online
 *
 *  - on CPU-up we allow per-CPU kthreads on the online && !active CPU,
 *    see __set_cpus_allowed_ptr(). At this point the newly online
 *    CPU isn't yet part of the sched domains, and balancing will not
 *    see it.
 *
 *  - on cpu-down we clear cpu_active() to mask the sched domains and
 *    avoid the load balancer to place new tasks on the to be removed
 *    CPU. Existing tasks will remain running there and will be taken
 *    off.
 *
 * This means that fallback selection must not select !active CPUs.
 * And can assume that any active CPU must be online. Conversely
 * select_task_rq() below may allow selection of !active CPUs in order
 * to satisfy the above rules.
 */
static int select_fallback_rq(int cpu, struct task_struct *p)
{
	int nid = cpu_to_node(cpu);
	const struct cpumask *nodemask = NULL;
	enum { cpuset, possible, fail } state = cpuset;
	int dest_cpu;

	/*
	 * If the node that the CPU is on has been offlined, cpu_to_node()
	 * will return -1. There is no CPU on the node, and we should
	 * select the CPU on the other node.
	 */
	if (nid != -1) {
		nodemask = cpumask_of_node(nid);

		/* Look for allowed, online CPU in same node. */
		for_each_cpu(dest_cpu, nodemask) {
			if (is_cpu_allowed(p, dest_cpu))
				return dest_cpu;
		}
	}

	for (;;) {
		/* Any allowed, online CPU? */
		for_each_cpu(dest_cpu, p->cpus_ptr) {
			if (!is_cpu_allowed(p, dest_cpu))
				continue;
			goto out;
		}

		/* No more Mr. Nice Guy. */
		switch (state) {
		case cpuset:
			if (cpuset_cpus_allowed_fallback(p)) {
				state = possible;
				break;
			}
			fallthrough;
		case possible:
			set_cpus_allowed_force(p, task_cpu_fallback_mask(p));
			state = fail;
			break;

		case fail:
			BUG();
			break;
		}
	}

out:
	if (state != cpuset) {
		/*
		 * Don't tell them about moving exiting tasks or
		 * kernel threads (both mm NULL), since they never
		 * leave kernel.
		 */
		if (p->mm && printk_ratelimit()) {
			printk_deferred("process %d (%s) no longer affine to cpu%d\n",
					task_pid_nr(p), p->comm, cpu);
		}
	}

	return dest_cpu;
}

/*
 * A multi-CPU affinity can lose its last active CPU while a task sleeps.
 * Repair it before publication, when pi_lock still excludes another waker.
 * Single-CPU wakes already check the chosen CPU under the target rq lock.
 */
static inline void wakeup_check_affinity(struct task_struct *p)
{
	if (unlikely(p->nr_cpus_allowed < nr_cpu_ids &&
		     !cpumask_intersects(p->cpus_ptr, cpu_active_mask)))
		select_fallback_rq(task_cpu(p), p);
}

/*
 * A level is only a hint until we hold the target rq lock. In particular an
 * SMT sibling can publish this CPU in a fully idle group as it leaves idle.
 * Do not promise a task to a busy CPU on that evidence. A promotion searches
 * only the topology levels, so it also needs the idle class to still match.
 */
static inline struct rq *try_wakeup_candidate(struct task_struct *p, int cpu,
					     int level, int sched_prio, int *kick_cpu)
{
	struct rq *rq = cpu_rq(cpu);
	int prio;

	if (!raw_spin_trylock(&rq->lock)) {
		if (*kick_cpu >= nr_cpu_ids && is_cpu_allowed(p, cpu))
			*kick_cpu = cpu;
		return NULL;
	}

	prio = READ_ONCE(cpu_prio(cpu));
	if (likely(rq->online && is_cpu_allowed(p, cpu))) {
		if (level < SCHED_LEVELS - 1 - IDLE_TASK_SCHED_PRIO) {
			if (prio == IDLE_TASK_SCHED_PRIO &&
			    cpumask_test_cpu(cpu, cpu_sched_prio_mask[level]))
				return rq;
		} else if (sched_prio < prio) {
			return rq;
		}
	}
	raw_spin_unlock(&rq->lock);
	return NULL;
}

/*
 * Scan for a CPU that a wakeup of @p may preempt: most-idle priority level
 * first, topologically closest to @p's previous CPU within each level.
 * Returns a locked rq on trylock success. When every candidate's lock is
 * contended, *kick_cpu holds the first (best) candidate so callers can
 * kick it without rescanning the priority bitmap; nr_cpu_ids when there is
 * no candidate at all. @skip_cpu (-1 for none) excludes a CPU the caller
 * knows is not a valid target (typically itself).
 *
 * Intersect the priority level, topology ring and affinity a word at a time.
 * This skips unrelated CPUs even for a very narrow affinity without putting
 * a full cpumask on the stack.
 */
static inline struct rq *
__wakeup_rq_trylock(struct task_struct *p, const int sched_prio,
		    const int skip_cpu, int *kick_cpu)
{
	struct rq *rq;
	const int preempt_idx = SCHED_LEVELS - 1 - sched_prio;
	const unsigned int words = BITS_TO_LONGS(nr_cpu_ids);
	int cpu = task_cpu(p), level;
	cpumask_var_t *end_mask;
	bool try_prev;

	*kick_cpu = nr_cpu_ids;

	/* Non-strict workqueue pools can suggest a closer starting point. */
	if (unlikely((p->flags & PF_WQ_WORKER) && READ_ONCE(p->__state) == TASK_WAKING)) {
		int hint = READ_ONCE(p->wq_wake_cpu);

		if ((unsigned int)hint < nr_cpu_ids && is_cpu_allowed(p, hint))
			cpu = hint;
	}
	try_prev = cpu != skip_cpu && cpumask_test_cpu(cpu, p->cpus_ptr);
	end_mask = per_cpu(cpu_affinity_end_mask, cpu);

	/*
	 * An idle previous CPU that is a P-core keeps the task, even with a
	 * favored U-core idle as well: the U-core runs ~4% faster, the
	 * P-core still holds the task's L1/L2. Preferring the U-core level
	 * made 86% of the idle desktop's 7.2k migrations/s P<->U and U<->U
	 * hops. Tasks that use the speed -- ones that run a whole slice --
	 * are still moved to an idle U-core at slice expiry, see
	 * sched_cpu_promote_level(), and an E-core task is still placed on
	 * the fastest idle core.
	 */
	if (try_prev && SCHED_PCORE_IDLE_LEVEL < preempt_idx &&
	    cpumask_test_cpu(cpu, cpu_sched_prio_mask[SCHED_PCORE_IDLE_LEVEL])) {
		rq = try_wakeup_candidate(p, cpu, SCHED_PCORE_IDLE_LEVEL, sched_prio, kick_cpu);
		if (rq)
			return rq;
		/* A contended previous CPU is already the fallback. */
		if (*kick_cpu == cpu)
			try_prev = false;
	}

	for (level = sched_next_bit(cpu_sched_prio_bitmap, preempt_idx, 0);
	     level < preempt_idx;
	     level = sched_next_bit(cpu_sched_prio_bitmap, preempt_idx, level + 1)) {
		const struct cpumask *prio_mask = cpu_sched_prio_mask[level];
		cpumask_var_t *mask;
		unsigned long candidates = 0;

		if (try_prev && cpumask_test_cpu(cpu, prio_mask)) {
			rq = try_wakeup_candidate(p, cpu, level, sched_prio, kick_cpu);
			if (rq)
				return rq;
			if (*kick_cpu == cpu)
				try_prev = false;
		}

		/* Skip every topology ring for a disjoint single-word level. */
		if (words == 1) {
			candidates = READ_ONCE(cpumask_bits(prio_mask)[0]) &
				     cpumask_bits(p->cpus_ptr)[0] & ~BIT(cpu);
			if (skip_cpu >= 0)
				candidates &= ~BIT(skip_cpu);
			if (!candidates)
				continue;
		}
		for (mask = per_cpu(cpu_affinity_masks, cpu); mask < end_mask; mask++) {
			unsigned int word;

			for (word = 0; word < words; word++) {
				unsigned long bits = candidates;

				if (words != 1)
					bits = READ_ONCE(cpumask_bits(prio_mask)[word]) &
					       cpumask_bits(p->cpus_ptr)[word];
				bits &= cpumask_bits(*mask)[word];

				for (; bits; bits &= bits - 1) {
					int i = word * BITS_PER_LONG + __ffs(bits);

					if (i == skip_cpu || i == cpu)
						continue;
					rq = try_wakeup_candidate(p, i, level,
								  sched_prio, kick_cpu);
					if (rq)
						return rq;
				}
			}
		}
	}

	return NULL;
}

static inline struct rq *wakeup_rq_trylock(struct task_struct *p, int *kick_cpu)
{
	const int sched_prio = task_sched_prio(p);

	if (1 == p->nr_cpus_allowed || is_migration_disabled(p)) {
		const int cpu = is_migration_disabled(p) ? task_cpu(p) : cpumask_any(p->cpus_ptr);
		struct rq *rq = cpu_rq(cpu);

		*kick_cpu = nr_cpu_ids;
		raw_spin_lock(&rq->lock);
		return rq;
	}

	return __wakeup_rq_trylock(p, sched_prio, -1, kick_cpu);
}

/* Called with the destination rq locked and @p detached. */
static void preempt_list_add_locked(struct task_struct *p, struct rq *rq)
{
	int cpu = cpu_of(rq), prio;
	bool outranks;

	WRITE_ONCE(p->wake_cpu, cpu);
	WARN_ON_ONCE(READ_ONCE(p->__sched_prio) != -1);
	if (task_cpu(p) != cpu)
		set_task_cpu(p, cpu);
	/* A rebound stopper is identified by the new CPU's rq. */
	prio = task_sched_prio(p);
	outranks = prio < READ_ONCE(cpu_prio(cpu));
	WRITE_ONCE(p->on_rq, TASK_ON_RQ_PREEMPT);
	ASSERT_EXCLUSIVE_WRITER(p->on_rq);
	queue_preempt_locked(rq, p, prio);

	if (rq->curr == rq->idle || outranks) {
		resched_curr(rq);
	} else {
		/* An equal RR peer may arrive after the local tick stopped. */
		sched_update_tick_dependency(rq);
		if (unlikely(prio < MIN_SCHED_NORMAL_PRIO))
			hrtick_rr_peer(rq, prio);
	}

	/* Reserve the target before another waker chooses it. */
	if (rq->online && outranks)
		update_sched_cpu_prio(cpu, prio);
}

/*
 * finish_task() and migrate_preempt_task() re-place a task that runs nowhere.
 * When their scan locked a target, the task is handed to it directly through
 * its preempt_list instead of being enqueued in the grq with the target merely
 * rescheduled: through the grq any CPU can take it first -- for an active
 * balance, typically the very E-core the stopper just preempted it on, which
 * re-picks it microseconds before the idle P-core it was meant for has left
 * its idle state. The handoff is made only while the target, re-checked under
 * its lock, will run the task promptly: still allowed for it (the scan's
 * unlocked check can go stale), and idle or running something the task
 * outranks. Both read off cpu_prio(), which preempt_list_add_locked() also
 * raises for a task handed over and not yet running -- an idle CPU already
 * promised to one task is not idle for the next.
 */
static __always_inline bool preempt_handoff_ok(struct task_struct *p, struct rq *rq)
{
	const int cpu = cpu_of(rq);

	return is_cpu_allowed(p, cpu) &&
	       task_sched_prio(p) < READ_ONCE(cpu_prio(cpu));
}

/* Longer bursts benefit from running in parallel on separate CPUs. */
#define SYNC_WAKE_NS	(4 * NSEC_PER_USEC)

#ifdef CONFIG_SCHED_HRTICK
static inline bool sync_wake_peer(struct task_struct *p)
{
	return !p->sched_task_hot && p->nr_cpus_allowed > 1 &&
	       !is_migration_disabled(p) && fair_policy(p->policy) &&
	       !rt_task(p) && !(p->flags & (PF_KTHREAD | PF_EXITING));
}

/*
 * WF_SYNC suggests a short exchange, but a pipe writer can keep running.
 * Only pair equal-rank ordinary tasks that can move to the same CPUs.
 * Either side of a FIFO exchange could strand the other. Check effective
 * priority too, since an ordinary task can inherit an RT priority.
 */
static inline struct rq *sync_wakeup_rq_trylock(struct task_struct *p)
{
	struct rq *rq = this_rq();
	int cpu = cpu_of(rq);

	if (!in_task() || !sync_wake_peer(p) || !raw_spin_trylock(&rq->lock))
		return NULL;

	if (rq->online && is_cpu_allowed(p, cpu) && sync_wake_peer(rq->curr) &&
	    is_preempt_list_empty(cpu) && hrtick_enabled(rq) &&
	    !hrtimer_is_queued(&rq->hrtick_timer) &&
	    task_sched_prio(p) == READ_ONCE(cpu_prio(cpu)) &&
	    cpumask_equal(p->cpus_ptr, rq->curr->cpus_ptr)) {
		/*
		 * If the waker keeps running, re-place the waiter at an
		 * early pick. A blocking handoff cancels or reuses the timer.
		 */
		hrtick_start(rq, HRTICK_MIN_NS);
		return rq;
	}

	raw_spin_unlock(&rq->lock);
	return NULL;
}
#else
static inline struct rq *sync_wakeup_rq_trylock(struct task_struct *p)
{
	return NULL;
}
#endif

/*
 * Trace the runnable task before another CPU can pick it. A direct wake
 * already owns its destination lock. A GRQ wake has no final CPU yet.
 */
static __always_inline void activate_task(struct task_struct *p, struct rq *rq, bool fork)
{
	lockdep_assert_held(&p->pi_lock);
	WRITE_ONCE(p->__state, TASK_RUNNING);
	if (rq) {
		preempt_list_add_locked(p, rq);
	} else {
		WRITE_ONCE(p->on_rq, TASK_ON_RQ_QUEUED);
		ASSERT_EXCLUSIVE_WRITER(p->on_rq);
	}

	if (fork)
		trace_sched_wakeup_new(p);
	else
		trace_sched_wakeup(p);

	if (rq) {
		raw_spin_unlock(&rq->lock);
	} else {
		srq_enqueue(&grq, p);
		notify_queued_task(p);
	}
}

void wakeup_modified_task(struct task_struct *p)
{
	struct rq *rq;
	int kick_cpu;

	/*
	 * CPU teardown may have scanned the GRQ while a priority change
	 * held this task off its bucket. Recheck before publishing it.
	 */
	wakeup_check_affinity(p);
	rq = wakeup_rq_trylock(p, &kick_cpu);

	if (rq) {
		preempt_list_add_locked(p, rq);
		raw_spin_unlock(&rq->lock);
		return;
	}

	/* pi_lock excludes other observers until the bucket owns p again. */
	WRITE_ONCE(p->on_rq, TASK_ON_RQ_QUEUED);
	ASSERT_EXCLUSIVE_WRITER(p->on_rq);
	srq_enqueue(&grq, p);
	notify_queued_task(p);
}

void sched_set_stop_task(int cpu, struct task_struct *stop)
{
	static struct lock_class_key stop_pi_lock;
	struct sched_param stop_param = { .sched_priority = STOP_PRIO };
	struct sched_param start_param = { .sched_priority = 0 };
	struct task_struct *old_stop = cpu_rq(cpu)->stop;

	if (stop) {
		/*
		 * Make it appear like a SCHED_FIFO task, its something
		 * userspace knows about and won't get confused about.
		 *
		 * Also, it will make PI more or less work without too
		 * much confusion -- but then, stop work should not
		 * rely on PI working anyway.
		 */
		sched_setscheduler_nocheck(stop, SCHED_FIFO, &stop_param);

		/*
		 * The PI code calls rt_mutex_setprio() with ->pi_lock held to
		 * adjust the effective priority of a task. As a result,
		 * rt_mutex_setprio() can trigger (RT) balancing operations,
		 * which can then trigger wakeups of the stop thread to push
		 * around the current task.
		 *
		 * The stop task itself will never be part of the PI-chain, it
		 * never blocks, therefore that ->pi_lock recursion is safe.
		 * Tell lockdep about this by placing the stop->pi_lock in its
		 * own class.
		 */
		lockdep_set_class(&stop->pi_lock, &stop_pi_lock);
	}

	WRITE_ONCE(cpu_rq(cpu)->stop, stop);

	if (old_stop) {
		/*
		 * Reset it back to a normal scheduling policy so that
		 * it can die in pieces.
		 */
		sched_setscheduler_nocheck(old_stop, SCHED_NORMAL, &start_param);
	}
}

/*
 * dummy_cpu_stop - this will be executed by a high-prio stopper thread and bump
 * current thread off CPU to schedule rq, when switching out, this thread will be
 * waken up on correct idle CPU, see finish_task() for detail.
 */
static int dummy_cpu_stop(void *data)
{
	return 0;
}

/*
 * The first setter owns this on its stack until all waiters drop @refs.
 * Under task->pi_lock, @stop_pending keeps the request installed across
 * queueing, execution and any handoff to another CPU's stopper.
 * can_renew_in_place() only tests migration_pending as a hint under the
 * rq lock. A stopper can clear it after dropping that lock.
 */
struct set_affinity_pending {
	refcount_t		refs;
	bool			stop_pending;
	struct completion	done;
	struct cpu_stop_work	stop_work;
	struct task_struct	*task;
};

static int migration_cpu_stop(void *data)
{
	struct set_affinity_pending *pending = data;
	struct task_struct *p = pending->task;
	struct rq_flags rf;
	struct rq *rq;
	bool repair = false;
	int cpu;

	raw_spin_lock_irqsave(&p->pi_lock, rf.flags);
	rq = __task_rq_lock(p, &rf);
	cpu = task_cpu(p);

	WARN_ON_ONCE(pending != p->migration_pending || !pending->stop_pending);

	if (!cpumask_test_cpu(cpu, &p->cpus_mask)) {
		/* A switched-out pin guarantees a locked ___migrate_enable(). */
		if (p->cpus_ptr != &p->cpus_mask) {
			pending->stop_pending = false;
			__task_rq_unlock(p, &rf);
			raw_spin_unlock_irqrestore(&p->pi_lock, rf.flags);
			return 0;
		}

		/*
		 * A later setter may have excluded the CPU @p moved to.
		 * Chase a running task even if it just disabled migration:
		 * without a switch, migrate_enable() takes no locks.
		 */
		if (rf.lock == &rq->lock && task_current(rq, p)) {
			__task_rq_unlock(p, &rf);
			raw_spin_unlock_irqrestore(&p->pi_lock, rf.flags);
			/* The stopper callback runs with preemption disabled. */
			stop_one_cpu_nowait(cpu, migration_cpu_stop, pending,
					    &pending->stop_work);
			return 0;
		}

		/* Ingress must be drained. A GRQ pick checks the new mask. */
		if (rf.lock == &rq->lock && task_on_rq_preempt(p))
			resched_curr(rq);
		repair = !cpumask_intersects(&p->cpus_mask, cpu_active_mask);
	}

	__task_rq_unlock(p, &rf);
	/* The last destination could have gone offline before the stop. */
	if (unlikely(repair))
		select_fallback_rq(cpu, p);
	WRITE_ONCE(p->migration_pending, NULL);
	pending->stop_pending = false;
	raw_spin_unlock_irqrestore(&p->pi_lock, rf.flags);
	complete_all(&pending->done);
	return 0;
}

/*
 * Only called after a switch inside migrate_disable(). Serialize unpinning
 * with affine_move_task() and the stopper. Preemption stays disabled until
 * any required stop has been queued.
 */
void ___migrate_enable(void)
{
	struct task_struct *p = current;
	struct rq *rq = this_rq();
	int cpu = cpu_of(rq);
	struct set_affinity_pending *pending;
	bool complete = false, stop = false;
	unsigned long flags;

	raw_spin_lock_irqsave(&p->pi_lock, flags);
	raw_spin_lock(&rq->lock);

	WRITE_ONCE(p->cpus_ptr, &p->cpus_mask);
	barrier();
	WRITE_ONCE(p->migration_disabled, 0);

	if (unlikely(cpu_dying(cpu)))
		resched_curr(rq);
	raw_spin_unlock(&rq->lock);

	/*
	 * Teardown cannot find a pinned task on a different CPU. Fallback
	 * needs pi_lock and acquires its own rq lock to change the mask.
	 */
	if (unlikely(!cpu_active(cpu) || !cpumask_test_cpu(cpu, &p->cpus_mask)))
		wakeup_check_affinity(p);

	pending = p->migration_pending;
	if (pending && !pending->stop_pending) {
		if (cpumask_test_cpu(cpu, &p->cpus_mask)) {
			WRITE_ONCE(p->migration_pending, NULL);
			complete = true;
		} else {
			pending->stop_pending = true;
			stop = true;
		}
	}

	raw_spin_unlock_irqrestore(&p->pi_lock, flags);

	if (stop)
		stop_one_cpu_nowait(cpu, migration_cpu_stop, pending,
				    &pending->stop_work);

	if (complete)
		complete_all(&pending->done);
}
EXPORT_SYMBOL_GPL(___migrate_enable);

static int affine_move_task(struct rq *rq, struct task_struct *p,
			    struct rq_flags *rf)
{
	struct set_affinity_pending my_pending, *pending = p->migration_pending;
	bool pinned = p->cpus_ptr != &p->cpus_mask;
	bool stop;

	/*
	 * An unpinned waiter will be placed using the new mask. A local
	 * waiter was already sent back to ingress and its owner rescheduled
	 * by set_cpus_allowed_common().
	 */
	if (cpumask_test_cpu(task_cpu(p), &p->cpus_mask) ||
	    (!pinned && (rf->lock != &rq->lock || !task_current(rq, p)))) {
		bool complete = pending && !pending->stop_pending;

		if (complete)
			WRITE_ONCE(p->migration_pending, NULL);

		__task_modify_unlock(p, rf);
		raw_spin_unlock_irqrestore(&p->pi_lock, rf->flags);

		if (complete)
			complete_all(&pending->done);

		return 0;
	}

	if (!pending) {
		pending = &my_pending;
		refcount_set(&pending->refs, 1);
		init_completion(&pending->done);
		pending->task = p;
		pending->stop_pending = false;
		WRITE_ONCE(p->migration_pending, pending);
	} else {
		refcount_inc(&pending->refs);
	}

	/*
	 * Only defer when the switch path has redirected cpus_ptr under
	 * rq->lock. A running task may enter and leave migrate_disable()
	 * concurrently without observing the pending request at all.
	 */
	stop = !pinned && !pending->stop_pending;
	if (stop) {
		pending->stop_pending = true;
		/* Keep the stopper enabled until the work is queued. */
		preempt_disable();
	}
	__task_modify_unlock(p, rf);
	raw_spin_unlock_irqrestore(&p->pi_lock, rf->flags);

	if (stop) {
		stop_one_cpu_nowait(cpu_of(rq), migration_cpu_stop, pending,
				    &pending->stop_work);
		preempt_enable();
	}

	wait_for_completion(&pending->done);
	if (pending == &my_pending) {
		if (!refcount_dec_and_test(&pending->refs))
			wait_var_event(&pending->refs, !refcount_read(&pending->refs));
		WARN_ON_ONCE(my_pending.stop_pending);
	} else if (refcount_dec_and_test(&pending->refs)) {
		wake_up_var(&pending->refs);
	}
	return 0;
}

/*
 * The caller has already checked task_cpu_possible_mask() for user tasks.
 * A nonempty intersection also rejects an empty request in the same pass.
 */
static bool affinity_has_destination(struct task_struct *p, const struct cpumask *mask)
{
	int cpu;

	if (is_migration_disabled(p))
		return cpumask_intersects(mask, cpu_online_mask);
	if (!(p->flags & PF_KTHREAD))
		return cpumask_intersects(mask, cpu_active_mask);
	if (kthread_is_per_cpu(p))
		return cpumask_intersects(mask, cpu_online_mask);

	/* Regular kthreads may run during bringup but must leave on teardown. */
	for_each_cpu_and(cpu, mask, cpu_online_mask)
		if (!cpu_dying(cpu))
			return true;
	return false;
}

static int __set_cpus_allowed_ptr_locked(struct task_struct *p,
					 struct affinity_context *ctx,
					 struct rq *rq,
					 struct rq_flags *rf)
{
	const struct cpumask *cpu_allowed_mask = task_cpu_possible_mask(p);
	bool kthread = p->flags & PF_KTHREAD;
	int ret = 0;

	if (!kthread && !cpumask_subset(ctx->new_mask, cpu_allowed_mask)) {
		ret = -EINVAL;
		goto out;
	}

	/*
	 * Must re-check here, to close a race against __kthread_bind(),
	 * sched_setaffinity() is not guaranteed to observe the flag.
	 */
	if ((ctx->flags & SCA_CHECK) && (p->flags & PF_NO_SETAFFINITY)) {
		ret = -EINVAL;
		goto out;
	}

	if (unlikely(!affinity_has_destination(p, ctx->new_mask))) {
		ret = -EINVAL;
		goto out;
	}

	/*
	 * A concurrent setter may already have installed this mask and be
	 * waiting for our outermost migrate_enable(). Do not join that wait
	 * from inside the same migration-disabled region.
	 */
	if (WARN_ON_ONCE(p == current && is_migration_disabled(p) &&
			 !cpumask_test_cpu(task_cpu(p), ctx->new_mask))) {
		ret = -EBUSY;
		goto out;
	}

	if (cpumask_equal(&p->cpus_mask, ctx->new_mask)) {
		if (ctx->flags & SCA_USER)
			swap(p->user_cpus_ptr, ctx->user_mask);
		if (!p->migration_pending)
			goto out;
		return affine_move_task(rq, p, rf);
	}

	rq = __task_prepare_modify(p, rq, rf);
	do_set_cpus_allowed(p, ctx);

	return affine_move_task(rq, p, rf);

out:
	__task_modify_unlock(p, rf);
	raw_spin_unlock_irqrestore(&p->pi_lock, rf->flags);

	return ret;
}

/*
 * Change a given task's CPU affinity. Migrate the thread to a
 * is removed from the allowed bitmask.
 *
 * NOTE: the caller must have a valid reference to the task, the
 * task must not exit() & deallocate itself prematurely. The
 * call is not atomic; no spinlocks may be held.
 */
int __set_cpus_allowed_ptr(struct task_struct *p,
			   struct affinity_context *ctx)
{
	struct rq *rq;
	struct rq_flags rf;

	rq = task_rq_lock(p, &rf);
	/* A GRQ observer holds a bucket, not the last CPU's rq lock. */
	if (p->user_cpus_ptr && !(ctx->flags & SCA_USER) &&
	    cpumask_and(this_rq()->scratch_mask, ctx->new_mask, p->user_cpus_ptr))
		ctx->new_mask = this_rq()->scratch_mask;

	return __set_cpus_allowed_ptr_locked(p, ctx, rq, &rf);
}

int set_cpus_allowed_ptr(struct task_struct *p, const struct cpumask *new_mask)
{
	struct affinity_context ac = {
		.new_mask  = new_mask,
		.flags     = 0,
	};

	return __set_cpus_allowed_ptr(p, &ac);
}
EXPORT_SYMBOL_GPL(set_cpus_allowed_ptr);

/*
 * Change a given task's CPU affinity to the intersection of its current
 * affinity mask and @subset_mask, writing the resulting mask to @new_mask.
 * If user_cpus_ptr is defined, use it as the basis for restricting CPU
 * affinity or use cpu_online_mask instead.
 *
 * If the resulting mask is empty, leave the affinity unchanged and return
 * -EINVAL.
 */
static int restrict_cpus_allowed_ptr(struct task_struct *p,
				     struct cpumask *new_mask,
				     const struct cpumask *subset_mask)
{
	struct affinity_context ac = {
		.new_mask  = new_mask,
		.flags     = 0,
	};
	struct rq *rq;
	struct rq_flags rf;
	int err;

	rq = task_rq_lock(p, &rf);

	if (!cpumask_and(new_mask, task_user_cpus(p), subset_mask)) {
		err = -EINVAL;
		goto err_unlock;
	}

	return __set_cpus_allowed_ptr_locked(p, &ac, rq, &rf);

err_unlock:
	__task_modify_unlock(p, &rf);
	raw_spin_unlock_irqrestore(&p->pi_lock, rf.flags);
	return err;
}

/*
 * Restrict the CPU affinity of task @p so that it is a subset of
 * task_cpu_possible_mask() and point @p->user_cpus_ptr to a copy of the
 * old affinity mask. If the resulting mask is empty, we warn and walk
 * up the cpuset hierarchy until we find a suitable mask.
 */
void force_compatible_cpus_allowed_ptr(struct task_struct *p)
{
	cpumask_var_t new_mask;
	const struct cpumask *override_mask = task_cpu_possible_mask(p);

	alloc_cpumask_var(&new_mask, GFP_KERNEL);

	/*
	 * __migrate_task() can fail silently in the face of concurrent
	 * offlining of the chosen destination CPU, so take the hotplug
	 * lock to ensure that the migration succeeds.
	 */
	cpus_read_lock();
	if (!cpumask_available(new_mask))
		goto out_set_mask;

	if (!restrict_cpus_allowed_ptr(p, new_mask, override_mask))
		goto out_free_mask;

	/*
	 * We failed to find a valid subset of the affinity mask for the
	 * task, so override it based on its cpuset hierarchy.
	 */
	cpuset_cpus_allowed(p, new_mask);
	override_mask = new_mask;

out_set_mask:
	if (printk_ratelimit()) {
		printk_deferred("Overriding affinity for process %d (%s) to CPUs %*pbl\n",
				task_pid_nr(p), p->comm,
				cpumask_pr_args(override_mask));
	}

	WARN_ON(set_cpus_allowed_ptr(p, override_mask));
out_free_mask:
	cpus_read_unlock();
	free_cpumask_var(new_mask);
}

/*
 * Restore the affinity of a task @p which was previously restricted by a
 * call to force_compatible_cpus_allowed_ptr().
 *
 * It is the caller's responsibility to serialise this with any calls to
 * force_compatible_cpus_allowed_ptr(@p).
 */
void relax_compatible_cpus_allowed_ptr(struct task_struct *p)
{
	struct affinity_context ac = {
		.new_mask  = task_user_cpus(p),
		.flags     = 0,
	};
	int ret;

	/*
	 * Try to restore the old affinity mask with __sched_setaffinity().
	 * Cpuset masking will be done there too.
	 */
	ret = __sched_setaffinity(p, &ac);
	WARN_ON_ONCE(ret);
}

static void
ttwu_stat(struct task_struct *p, int cpu, int wake_flags)
{
	struct rq *rq;

	if (!schedstat_enabled())
		return;

	rq = this_rq();

	if (cpu == rq->cpu) {
		__schedstat_inc(rq->ttwu_local);
		__schedstat_inc(p->stats.nr_wakeups_local);
	} else {
		/** Alt schedule FW ToDo:
		 * How to do ttwu_wake_remote
		 */
	}

	__schedstat_inc(rq->ttwu_count);
	__schedstat_inc(p->stats.nr_wakeups);
}

/*
 * Mark the task runnable.
 */
static inline void ttwu_do_wakeup(struct task_struct *p)
{
	WRITE_ONCE(p->__state, TASK_RUNNING);
	trace_sched_wakeup(p);
}

/*
 * Start @p's wait for a CPU, which sched_info_arrive() turns into the run delay
 * of /proc/PID/schedstat, delay accounting and /proc/schedstat. Mainline and
 * PRJC stamp it in enqueue_task(); the grq and the preempt_lists have no such
 * hook, so LFBMQ never stamped a wakeup and only counted the waits that follow
 * a preemption, which sched_info_depart() stamps -- a task that blocks and
 * wakes showed no delay at all. There is no rq to take the clock of here (an
 * idle target's rq->clock can be milliseconds old), so this uses the waker's
 * local_clock(): sched_clock_cpu(), like every rq->clock.
 */
static __always_inline void sched_info_wakeup(struct task_struct *p, u64 now)
{
#ifdef CONFIG_SCHED_INFO
	if (!p->sched_info.last_queued)
		p->sched_info.last_queued = now;
#endif
}

static inline void ttwu_do_activate(struct task_struct *p, int wake_flags)
{
	struct rq *rq;
	u64 now = local_clock();
	/* mark_waiter() reuses the sleep timestamp for queue order. */
	bool sync = (wake_flags & WF_SYNC) && now - p->last_ran < SYNC_WAKE_NS;

	sched_task_ttwu(p, now);
	this_cpu_inc(alt_nr_running);
	if (p->sched_contributes_to_load)
		this_cpu_dec(grq_nr_uninterruptible);

	if (p->in_iowait) {
		delayacct_blkio_end(p);
		/* task_cpu(p) is still the blocking CPU until placement below. */
		atomic_dec(&task_rq(p)->nr_iowait);
	}

	if (p->nr_cpus_allowed > 1 && !is_migration_disabled(p))
		wakeup_check_affinity(p);
	mark_waiter(p, now, false);
	sched_info_wakeup(p, p->in_iowait ? local_clock() : now);

	rq = NULL;
	if (unlikely(wake_flags & WF_CURRENT_CPU) && is_cpu_allowed(p, smp_processor_id())) {
		rq = this_rq();
		raw_spin_lock(&rq->lock);
		/* An unbound waiter cannot rely on a FIFO waker ever yielding. */
		if (p->nr_cpus_allowed > 1 && !is_migration_disabled(p) &&
		    !preempt_handoff_ok(p, rq)) {
			raw_spin_unlock(&rq->lock);
			rq = NULL;
		}
	} else if (sync) {
		rq = sync_wakeup_rq_trylock(p);
	}
	if (!rq) {
		int kick_cpu;

		/*
		 * The kick fallback is unusable pre-enqueue (a kicked CPU
		 * would find nothing yet); the post-enqueue scan in
		 * notify_queued_task() handles it.
		 */
		rq = wakeup_rq_trylock(p, &kick_cpu);
	}

	if (rq) {
		if (unlikely(!cpumask_test_cpu(cpu_of(rq), cpu_active_mask))) {
			raw_spin_unlock(&rq->lock);
			rq = cpu_rq(select_fallback_rq(task_cpu(p), p));
			raw_spin_lock(&rq->lock);
		}

		/*
		 * An IO-wait wakeup with a CPU already picked is where the
		 * schedutil iowait boost must be signalled; without it the
		 * governor only ever sees tick-driven updates and IO-bound
		 * tasks ramp a freshly-idle CPU one tick at a time. The grq
		 * path below has no target CPU to boost (and the task is
		 * running by the time one picks it up).
		 */
		if (p->in_iowait) {
			unsigned int flags = SCHED_CPUFREQ_IOWAIT;

			/* An idle target has no load from the new burst yet. */
			if (rq->curr == rq->idle)
				flags |= SCHED_CPUFREQ_IDLE_EXIT;
			update_rq_clock(rq);
			cpufreq_update_util(rq, flags);
		}
	}
	activate_task(p, rq, false);
}

/*
 * Consider @p being inside a wait loop:
 *
 *   for (;;) {
 *      set_current_state(TASK_UNINTERRUPTIBLE);
 *
 *      if (CONDITION)
 *         break;
 *
 *      schedule();
 *   }
 *   __set_current_state(TASK_RUNNING);
 *
 * between set_current_state() and schedule(). In this case @p is still
 * runnable, so all that needs doing is change p->state back to TASK_RUNNING in
 * an atomic manner.
 *
 * By taking task_rq(p)->lock we serialize against schedule(), if @p->on_rq
 * then schedule() must still happen and p->state can be changed to
 * TASK_RUNNING. Otherwise we lost the race, schedule() has happened, and we
 * need to do a full wakeup with enqueue.
 *
 * A task queued in the grq belongs to no rq: any CPU may pick it, taking
 * only the bucket lock, run it and have it block under its own rq->lock.
 * Holding the rq lock of the CPU it last ran on serializes against none of
 * that, so the lock that does -- the bucket's -- is taken instead: while it
 * is held and @p is still in that bucket, @p cannot be dequeued, so it
 * cannot run, so it cannot block before it sees TASK_RUNNING.
 *
 * Returns: %true when the wakeup is done,
 *          %false otherwise.
 */
static int ttwu_runnable(struct task_struct *p, int wake_flags)
{
	struct rq *rq;
	int ret = 0;

	for (;;) {
		int idx, on_rq;

		if (task_on_rq_preempt(p)) {
			int wake_cpu = READ_ONCE(p->wake_cpu);

			rq = cpu_rq(wake_cpu);
			raw_spin_lock(&rq->lock);
			if (likely(task_on_rq_preempt(p) &&
				   wake_cpu == READ_ONCE(p->wake_cpu) &&
				   rq == task_rq(p))) {
				if (task_sched_prio(p) < READ_ONCE(cpu_prio(cpu_of(rq))))
					resched_curr(rq);
				ttwu_do_wakeup(p);
				ret = 1;
				break;
			}
			raw_spin_unlock(&rq->lock);
			continue;
		}

		if (task_on_rq_queued(p) && !READ_ONCE(p->on_cpu) &&
		    (idx = READ_ONCE(p->__sched_prio)) >= 0) {
			raw_spinlock_t *lock = &cpu_srq(0)->bucket[idx].lock;

			raw_spin_lock(lock);
			if (likely(srq_owns_task(p, idx) && !p->on_cpu)) {
				/*
				 * Already queued for the CPUs that may run it,
				 * whose post-enqueue kick was made; nothing to
				 * preempt for it here.
				 */
				ttwu_do_wakeup(p);
				raw_spin_unlock(lock);
				return 1;
			}
			raw_spin_unlock(lock);
			continue;
		}

		rq = task_rq(p);
		raw_spin_lock(&rq->lock);
		if (unlikely(rq != task_rq(p))) {
			/*
			 * Placement raced with acquisition of the old lock.
			 * Retry from the queue indicators.
			 */
			raw_spin_unlock(&rq->lock);
			continue;
		}
		/*
		 * A task can enter the GRQ while we wait for this lock and
		 * be picked elsewhere after the task_rq() check above. Only
		 * rq->curr is protected here for the entire wakeup. Retry
		 * other runnable tasks through their current queue owner.
		 * Sample on_rq once so a change between runnable states
		 * cannot look like a dequeue.
		 */
		on_rq = READ_ONCE(p->on_rq);
		if (on_rq) {
			if (on_rq != TASK_ON_RQ_QUEUED || !task_current(rq, p)) {
				raw_spin_unlock(&rq->lock);
				continue;
			}
			ttwu_do_wakeup(p);
			ret = 1;
		}
		break;
	}
	raw_spin_unlock(&rq->lock);

	return ret;
}

/*
 * Finish the wakeups ttwu_queue_wakelist() handed to this CPU, each the way
 * try_to_wake_up() would have finished it: under p->pi_lock, once p->on_cpu
 * is clear, placing the task wherever the waker would have placed it. Until
 * then the task is TASK_WAKING and on no runqueue. Everything else that looks
 * at or changes a sleeping task -- another wakeup, an affinity or policy
 * change, task_call_func(), the recovery gate in try_to_wake_up() -- does so
 * under pi_lock, so to all of it this is the waker finishing late.
 */
void sched_ttwu_pending(void *arg)
{
	struct llist_node *llist = arg;
	struct task_struct *p, *t;

	llist_for_each_entry_safe(p, t, llist, wake_entry.llist) {
		raw_spin_lock(&p->pi_lock);

		/* Switched out here first: IRQs are off until finish_task(). */
		if (WARN_ON_ONCE(p->on_cpu))
			smp_cond_load_acquire(&p->on_cpu, !VAL);

		ttwu_do_activate(p, 0);

		raw_spin_unlock(&p->pi_lock);
	}
}

/*
 * Prepare the scene for sending an IPI for a remote smp_call
 *
 * Returns true if the caller can proceed with sending the IPI.
 * Returns false otherwise.
 */
bool call_function_single_prep_ipi(int cpu)
{
	if (set_nr_if_polling(cpu_rq(cpu)->idle)) {
		trace_sched_wake_idle_without_ipi(cpu);
		return false;
	}

	return true;
}

/*
 * @p blocked on @cpu and is still being switched out there, so placing it now
 * would mean waiting for that switch to finish first (the
 * smp_cond_load_acquire() in try_to_wake_up()). Under load the switch itself
 * waits for a contended grq bucket lock in pick_next_task(), and in perf bench
 * sched messaging wakers spent 3.3-4.5% of all cycles waiting there. Instead,
 * queue the wakeup on @cpu and let the waker go: @cpu takes the IPI as soon as
 * it has switched @p out -- its IRQs are off until then -- and
 * sched_ttwu_pending() finishes the wakeup.
 *
 * Unlike mainline's wakelist this is not an enqueue on @cpu: @p is placed the
 * way the waker would have placed it, on any CPU, so nothing gets stacked on a
 * busy @cpu. A busy @cpu does pay for the IPI and the placement, out of
 * whatever it switched to; mode 1 only hands over to a @cpu that is switching
 * to its idle task, as mainline does, so that only idle time pays.
 *
 * Left to the waker: wakeups that ask for the waker's own CPU
 * (WF_CURRENT_CPU), and CPUs on their way offline.
 */
static bool ttwu_queue_wakelist(struct task_struct *p, int cpu, int wake_flags)
{
	const int mode = READ_ONCE(sysctl_sched_ttwu_queue);

	if (!mode || (wake_flags & WF_CURRENT_CPU) || !cpu_active(cpu))
		return false;

	if (mode == 1 && READ_ONCE(cpu_prio(cpu)) != IDLE_TASK_SCHED_PRIO)
		return false;

	__smp_call_single_queue(cpu, &p->wake_entry.llist);
	return true;
}

void wake_up_if_idle(int cpu)
{
	struct rq *rq = cpu_rq(cpu);

	guard(rcu)();
	if (is_idle_task(rcu_dereference(rq->curr))) {
		guard(raw_spinlock_irqsave)(&rq->lock);
		if (is_idle_task(rq->curr))
			resched_curr(rq);
	}
}

bool cpus_equal_capacity(int this_cpu, int that_cpu)
{
	if (this_cpu == that_cpu)
		return true;

	return arch_scale_cpu_capacity(this_cpu) == arch_scale_cpu_capacity(that_cpu);
}

/*
 * Invoked from try_to_wake_up() to check whether the task can be woken up.
 *
 * The caller holds p::pi_lock if p != current or has preemption
 * disabled when p == current.
 *
 * The rules of saved_state:
 *
 *   The related locking code always holds p::pi_lock when updating
 *   p::saved_state, which means the code is fully serialized in both cases.
 *
 *  For PREEMPT_RT, the lock wait and lock wakeups happen via TASK_RTLOCK_WAIT.
 *  No other bits set. This allows to distinguish all wakeup scenarios.
 *
 *  For FREEZER, the wakeup happens via TASK_FROZEN. No other bits set. This
 *  allows us to prevent early wakeup of tasks before they can be run on
 *  asymmetric ISA architectures (eg ARMv9).
 */
static __always_inline
bool ttwu_state_match(struct task_struct *p, unsigned int state, int *success)
{
	int match;

	if (IS_ENABLED(CONFIG_DEBUG_PREEMPT)) {
		WARN_ON_ONCE((state & TASK_RTLOCK_WAIT) &&
			     state != TASK_RTLOCK_WAIT);
	}

	*success = !!(match = __task_state_match(p, state));

	/*
	 * Saved state preserves the task state across blocking on
	 * an RT lock or TASK_FREEZABLE tasks.  If the state matches,
	 * set p::saved_state to TASK_RUNNING, but do not wake the task
	 * because it waits for a lock wakeup or __thaw_task(). Also
	 * indicate success because from the regular waker's point of
	 * view this has succeeded.
	 *
	 * After acquiring the lock the task will restore p::__state
	 * from p::saved_state which ensures that the regular
	 * wakeup is not lost. The restore will also set
	 * p::saved_state to TASK_RUNNING so any further tests will
	 * not result in false positives vs. @success
	 */
	if (match < 0)
		p->saved_state = TASK_RUNNING;

	return match > 0;
}

/*
 * Notes on Program-Order guarantees on SMP systems.
 *
 *  MIGRATION
 *
 * The basic program-order guarantee on SMP systems is that when a task [t]
 * migrates, all its activity on its old CPU [c0] happens-before any subsequent
 * execution on its new CPU [c1].
 *
 * For migration (of runnable tasks) this is provided by the following means:
 *
 *  A) UNLOCK of the rq(c0)->lock scheduling out task t
 *  B) migration for t is required to synchronize *both* rq(c0)->lock and
 *     rq(c1)->lock (if not at the same time, then in that order).
 *  C) LOCK of the rq(c1)->lock scheduling in task
 *
 * Transitivity guarantees that B happens after A and C after B.
 * Note: we only require RCpc transitivity.
 * Note: the CPU doing B need not be c0 or c1
 *
 * Example:
 *
 *   CPU0            CPU1            CPU2
 *
 *   LOCK rq(0)->lock
 *   sched-out X
 *   sched-in Y
 *   UNLOCK rq(0)->lock
 *
 *                                   LOCK rq(0)->lock // orders against CPU0
 *                                   dequeue X
 *                                   UNLOCK rq(0)->lock
 *
 *                                   LOCK rq(1)->lock
 *                                   enqueue X
 *                                   UNLOCK rq(1)->lock
 *
 *                   LOCK rq(1)->lock // orders against CPU2
 *                   sched-out Z
 *                   sched-in X
 *                   UNLOCK rq(1)->lock
 *
 *
 *  BLOCKING -- aka. SLEEP + WAKEUP
 *
 * For blocking we (obviously) need to provide the same guarantee as for
 * migration. However the means are completely different as there is no lock
 * chain to provide order. Instead we do:
 *
 *   1) smp_store_release(X->on_cpu, 0)   -- finish_task()
 *   2) smp_cond_load_acquire(!X->on_cpu) -- try_to_wake_up()
 *
 * Example:
 *
 *   CPU0 (schedule)  CPU1 (try_to_wake_up) CPU2 (schedule)
 *
 *   LOCK rq(0)->lock LOCK X->pi_lock
 *   dequeue X
 *   sched-out X
 *   smp_store_release(X->on_cpu, 0);
 *
 *                    smp_cond_load_acquire(&X->on_cpu, !VAL);
 *                    X->state = WAKING
 *                    set_task_cpu(X,2)
 *
 *                    LOCK rq(2)->lock
 *                    enqueue X
 *                    X->state = RUNNING
 *                    UNLOCK rq(2)->lock
 *
 *                                          LOCK rq(2)->lock // orders against CPU1
 *                                          sched-out Z
 *                                          sched-in X
 *                                          UNLOCK rq(2)->lock
 *
 *                    UNLOCK X->pi_lock
 *   UNLOCK rq(0)->lock
 *
 *
 * However; for wakeups there is a second guarantee we must provide, namely we
 * must observe the state that lead to our wakeup. That is, not only must our
 * task observe its own prior state, it must also observe the stores prior to
 * its wakeup.
 *
 * This means that any means of doing remote wakeups must order the CPU doing
 * the wakeup against the CPU the task is going to end up running on. This,
 * however, is already required for the regular Program-Order guarantee above,
 * since the waking CPU is the one issueing the ACQUIRE (smp_cond_load_acquire).
 *
 */

/**
 * try_to_wake_up - wake up a thread
 * @p: the thread to be awakened
 * @state: the mask of task states that can be woken
 * @wake_flags: wake modifier flags (WF_*)
 *
 * Conceptually does:
 *
 *   If (@state & @p->state) @p->state = TASK_RUNNING.
 *
 * If the task was not queued/runnable, also place it back on a runqueue.
 *
 * This function is atomic against schedule() which would dequeue the task.
 *
 * It issues a full memory barrier before accessing @p->state, see the comment
 * with set_current_state().
 *
 * Uses p->pi_lock to serialize against concurrent wake-ups.
 *
 * Relies on p->pi_lock stabilizing:
 *  - p->sched_class
 *  - p->cpus_ptr
 *  - p->sched_task_group
 * in order to do migration, see its use of select_task_rq()/set_task_cpu().
 *
 * Tries really hard to only take one task_rq(p)->lock for performance.
 * Takes rq->lock in:
 *  - ttwu_runnable()    -- old rq, unavoidable, see comment there;
 *  - ttwu_do_activate() -- new rq, for enqueue of the task;
 *  - psi_ttwu_dequeue() -- much sadness :-( accounting will kill us.
 *
 * As a consequence we race really badly with just about everything. See the
 * many memory barriers and their comments for details.
 *
 * Return: %true if @p->state changes (an actual wakeup was done),
 *	   %false otherwise.
 */
int try_to_wake_up(struct task_struct *p, unsigned int state, int wake_flags)
{
	guard(preempt)();
	int success = 0;

	if (p == current) {
		/*
		 * We're waking current, this means 'p->on_rq' and 'task_cpu(p)
		 * == smp_processor_id()'. Together this means we can special
		 * case the whole 'p->on_rq && ttwu_runnable()' case below
		 * without taking any locks.
		 *
		 * In particular:
		 *  - we rely on Program-Order guarantees for all the ordering,
		 *  - we're serialized against set_special_state() by virtue of
		 *    it disabling IRQs (this allows not taking ->pi_lock).
		 */
		if (!ttwu_state_match(p, state, &success))
			goto out;

		trace_sched_waking(p);
		ttwu_do_wakeup(p);
		goto out;
	}

	/*
	 * If we are going to wake up a thread waiting for CONDITION we
	 * need to ensure that CONDITION=1 done by the caller can not be
	 * reordered with p->state check below. This pairs with smp_store_mb()
	 * in set_current_state() that the waiting thread does.
	 */
	scoped_guard (raw_spinlock_irqsave, &p->pi_lock) {
		smp_mb__after_spinlock();
		if (!ttwu_state_match(p, state, &success)) {
			/*
			 * Lost-wakeup strand recovery. A task left in TASK_RUNNING
			 * while off every runqueue (on_rq == 0) and off-CPU is
			 * unreachable: a prior block_task() released p->on_rq to 0
			 * but p->__state was left RUNNING, so the wake mask cannot
			 * match in ttwu_state_match() and this task -- plus any
			 * pending SIGKILL -- would be dropped forever (futex stuck,
			 * unkillable, then zombie).
			 *
			 * Classifying this is sound because every transient
			 * "RUNNING && on_rq == 0" state in this scheduler is produced
			 * under p->pi_lock, which we hold here, so no such transition
			 * can be in flight underneath us:
			 *   - activate_task() holds pi_lock through publication;
			 *   - the MIGRATING (on_rq==2) transitions hold pi_lock;
			 *   - a wakeup handed to another CPU (ttwu_queue_wakelist())
			 *     stays TASK_WAKING until sched_ttwu_pending() activates
			 *     the task there, under pi_lock, as the waker would have.
			 * Anything new that marks a task RUNNING before it is on a
			 * runqueue must hold pi_lock as well, or it could be
			 * misclassified here and the same p->pq_node enqueued twice.
			 *
			 * Require on_rq == 0 exactly (not merely !queued && !preempt)
			 * so MIGRATING or any future on_rq encoding cannot slip
			 * through. Do NOT enqueue here -- fall through to the normal
			 * path below, which performs the required
			 * WRITE_ONCE(TASK_WAKING) + smp_cond_load_acquire(&p->on_cpu)
			 * ordering before touching any rq state (the omission of which
			 * previously corrupted the kernel stack). The on_rq recheck at
			 * the smp_rmb() below still routes a task requeued during the
			 * race through ttwu_runnable() instead of re-enqueueing it.
			 */
			if (READ_ONCE(p->__state) == TASK_RUNNING &&
			    READ_ONCE(p->on_rq) == 0 &&
			    !READ_ONCE(p->on_cpu)) {
				success = 1;
				/* silent backstop: re-enqueue via the normal path */
			} else {
				break;
			}
		}

		trace_sched_waking(p);

		/*
		 * Ensure we load p->on_rq _after_ p->state, otherwise it would
		 * be possible to, falsely, observe p->on_rq == 0 and get stuck
		 * in smp_cond_load_acquire() below.
		 *
		 * sched_ttwu_pending()			try_to_wake_up()
		 *   STORE p->on_rq = 1			  LOAD p->state
		 *   UNLOCK rq->lock
		 *
		 * __schedule() (switch to task 'p')
		 *   LOCK rq->lock			  smp_rmb();
		 *   smp_mb__after_spinlock();
		 *   UNLOCK rq->lock
		 *
		 * [task p]
		 *   STORE p->state = UNINTERRUPTIBLE	  LOAD p->on_rq
		 *
		 * Pairs with the LOCK+smp_mb__after_spinlock() on rq->lock in
		 * __schedule().  See the comment for smp_mb__after_spinlock().
		 *
		 * A similar smp_rmb() lives in __task_needs_rq_lock().
		 */
		smp_rmb();
		if (READ_ONCE(p->on_rq) && ttwu_runnable(p, wake_flags))
			break;

		/*
		 * Ensure we load p->on_cpu _after_ p->on_rq, otherwise it would be
		 * possible to, falsely, observe p->on_cpu == 0.
		 *
		 * One must be running (->on_cpu == 1) in order to remove oneself
		 * from the runqueue.
		 *
		 * __schedule() (switch to task 'p')	try_to_wake_up()
		 *   STORE p->on_cpu = 1		  LOAD p->on_rq
		 *   UNLOCK rq->lock
		 *
		 * __schedule() (put 'p' to sleep)
		 *   LOCK rq->lock			  smp_rmb();
		 *   smp_mb__after_spinlock();
		 *   STORE p->on_rq = 0			  LOAD p->on_cpu
		 *
		 * Pairs with the LOCK+smp_mb__after_spinlock() on rq->lock in
		 * __schedule().  See the comment for smp_mb__after_spinlock().
		 *
		 * Form a control-dep-acquire with p->on_rq == 0 above, to ensure
		 * schedule()'s block_task() has 'happened' and p will no longer
		 * care about it's own p->state. See the comment in __schedule().
		 */
		smp_acquire__after_ctrl_dep();

		/*
		 * We're doing the wakeup (@success == 1), they did a dequeue (p->on_rq
		 * == 0), which means we need to do an enqueue, change p->state to
		 * TASK_WAKING such that we can unlock p->pi_lock before doing the
		 * enqueue, such as ttwu_queue_wakelist().
		 */
		WRITE_ONCE(p->__state, TASK_WAKING);

		/*
		 * If the owning (remote) CPU is still in the middle of schedule() with
		 * this task as prev, considering queueing p on the remote CPUs wake_list
		 * which potentially sends an IPI instead of spinning on p->on_cpu to
		 * let the waker make forward progress. This is safe because IRQs are
		 * disabled and the IPI will deliver after on_cpu is cleared.
		 *
		 * Ensure we load task_cpu(p) after p->on_cpu:
		 *
		 * set_task_cpu(p, cpu);
		 *   STORE p->cpu = @cpu
		 * __schedule() (switch to task 'p')
		 *   LOCK rq->lock
		 *   smp_mb__after_spin_lock()          smp_cond_load_acquire(&p->on_cpu)
		 *   STORE p->on_cpu = 1                LOAD p->cpu
		 *
		 * to ensure we observe the correct CPU on which the task is currently
		 * scheduling.
		 */
		/* Acquire the completed switch even when no polling is needed. */
		if (smp_load_acquire(&p->on_cpu)) {
			if (ttwu_queue_wakelist(p, task_cpu(p), wake_flags))
				break;

			/* Pair with finish_task() if switch-out is still in progress. */
			smp_cond_load_acquire(&p->on_cpu, !VAL);
		}

		ttwu_do_activate(p, wake_flags);
	}
out:
	if (success)
		ttwu_stat(p, task_cpu(p), wake_flags);

	return success;
}

static bool __task_needs_rq_lock(struct task_struct *p)
{
	unsigned int state = READ_ONCE(p->__state);

	/*
	 * Since pi->lock blocks try_to_wake_up(), we don't need rq->lock when
	 * the task is blocked. Make sure to check @state since ttwu() can drop
	 * locks at the end, see ttwu_queue_wakelist().
	 */
	if (state == TASK_RUNNING)
		return true;

	/*
	 * A wakeup handed to another CPU: the task is on no runqueue, and
	 * sched_ttwu_pending() needs pi->lock to put it on one, so pi->lock
	 * holds it there too -- but the CPU it blocked on may still be
	 * switching it out, and no rq->lock would wait for that here.
	 */
	if (state == TASK_WAKING) {
		smp_cond_load_acquire(&p->on_cpu, !VAL);
		return false;
	}

	/*
	 * Ensure we load p->on_rq after p->__state, otherwise it would be
	 * possible to, falsely, observe p->on_rq == 0.
	 *
	 * See try_to_wake_up() for a longer comment.
	 */
	smp_rmb();
	if (p->on_rq)
		return true;

	/*
	 * Ensure the task has finished __schedule() and will not be referenced
	 * anymore. Again, see try_to_wake_up() for a longer comment.
	 */
	smp_rmb();
	smp_cond_load_acquire(&p->on_cpu, !VAL);

	return false;
}

/**
 * task_call_func - Invoke a function on task in fixed state
 * @p: Process for which the function is to be invoked, can be @current.
 * @func: Function to invoke.
 * @arg: Argument to function.
 *
 * Fix the task in it's current state by avoiding wakeups and or rq operations
 * and call @func(@arg) on it.  This function can use task_is_runnable() and
 * task_curr() to work out what the state is, if required.  Given that @func
 * can be invoked with a runqueue lock held, it had better be quite
 * lightweight.
 *
 * Returns:
 *   Whatever @func returns
 */
int task_call_func(struct task_struct *p, task_call_f func, void *arg)
{
	struct rq *rq = NULL;
	struct rq_flags rf;
	int ret;

	raw_spin_lock_irqsave(&p->pi_lock, rf.flags);

	if (__task_needs_rq_lock(p))
		rq = __task_rq_lock(p, &rf);

	/*
	 * At this point the task is pinned; either:
	 *  - blocked and we're holding off wakeups      (pi->lock)
	 *  - woken, and we're holding off enqueue       (pi->lock)
	 *  - queued, and we're holding off schedule     (rq->lock or SRQ lock)
	 *  - running, and we're holding off de-schedule (rq->lock)
	 *
	 * The called function (@func) can use: task_curr(), p->on_rq and
	 * p->__state to differentiate between these states.
	 */
	ret = func(p, arg);

	if (rq)
		__task_rq_unlock(p, &rf);

	raw_spin_unlock_irqrestore(&p->pi_lock, rf.flags);
	return ret;
}

/**
 * cpu_curr_snapshot - Return a snapshot of the currently running task
 * @cpu: The CPU on which to snapshot the task.
 *
 * Returns the task_struct pointer of the task "currently" running on
 * the specified CPU.  If the same task is running on that CPU throughout,
 * the return value will be a pointer to that task's task_struct structure.
 * If the CPU did any context switches even vaguely concurrently with the
 * execution of this function, the return value will be a pointer to the
 * task_struct structure of a randomly chosen task that was running on
 * that CPU somewhere around the time that this function was executing.
 *
 * If the specified CPU was offline, the return value is whatever it
 * is, perhaps a pointer to the task_struct structure of that CPU's idle
 * task, but there is no guarantee.  Callers wishing a useful return
 * value must take some action to ensure that the specified CPU remains
 * online throughout.
 *
 * This function executes full memory barriers before and after fetching
 * the pointer, which permits the caller to confine this function's fetch
 * with respect to the caller's accesses to other shared variables.
 */
struct task_struct *cpu_curr_snapshot(int cpu)
{
	struct task_struct *t;

	smp_mb(); /* Pairing determined by caller's synchronization design. */
	t = rcu_dereference(cpu_curr(cpu));
	smp_mb(); /* Pairing determined by caller's synchronization design. */
	return t;
}

/**
 * wake_up_process - Wake up a specific process
 * @p: The process to be woken up.
 *
 * Attempt to wake up the nominated process and move it to the set of runnable
 * processes.
 *
 * Return: 1 if the process was woken up, 0 if it was already running.
 *
 * This function executes a full memory barrier before accessing the task state.
 */
int wake_up_process(struct task_struct *p)
{
	return try_to_wake_up(p, TASK_NORMAL, 0);
}
EXPORT_SYMBOL(wake_up_process);

int wake_up_state(struct task_struct *p, unsigned int state)
{
	return try_to_wake_up(p, state, 0);
}

/*
 * Perform scheduler related setup for a newly forked process p.
 * p is forked by current.
 *
 * __sched_fork() is basic setup which is also used by sched_init() to
 * initialize the boot CPU's idle task.
 */
static inline void __sched_fork(u64 clone_flags, struct task_struct *p)
{
	p->on_rq			= 0;
	p->on_cpu			= 0;
	p->sched_task_hot		= IS_ENABLED(CONFIG_SCHED_HRTICK);
	p->utime			= 0;
	p->stime			= 0;
	p->sched_time			= 0;
#ifdef CONFIG_POSIX_TIMERS
	p->rt_timeout			= 0;
	p->rt_watchdog_stamp		= 0;
#endif
	p->pq_node.next			= NULL;
	INIT_LIST_HEAD(&p->pq_fifo);
	p->__sched_prio			= -1;
	p->local_prio			= -1;
	p->pq_rt_head			= false;

#ifdef CONFIG_SCHEDSTATS
	/* Even if schedstat is disabled, there should not be garbage */
	memset(&p->stats, 0, sizeof(p->stats));
#endif

#ifdef CONFIG_PREEMPT_NOTIFIERS
	INIT_HLIST_HEAD(&p->preempt_notifiers);
#endif

#ifdef CONFIG_COMPACTION
	p->capture_control = NULL;
#endif
	p->wake_entry.u_flags = CSD_TYPE_TTWU;
	p->migration_pending = NULL;
}

/*
 * fork()/clone()-time setup:
 */
int sched_fork(u64 clone_flags, struct task_struct *p)
{
	__sched_fork(clone_flags, p);
	/*
	 * We mark the process as NEW here. This guarantees that
	 * nobody will actually run it, and a signal or other external
	 * event cannot wake it up and insert it on the runqueue either.
	 */
	p->__state = TASK_NEW;

	/*
	 * Make sure we do not leak PI boosting priority to the child.
	 */
	p->prio = current->normal_prio;

	/*
	 * An RT parent has zero active slack. Keep its saved default for
	 * reset-on-fork and a later return to a non-RT policy.
	 */
	if (task_has_rt_policy(p))
		p->default_timer_slack_ns = current->default_timer_slack_ns;

	/*
	 * Revert to default priority/policy on fork if requested.
	 */
	if (unlikely(p->sched_reset_on_fork)) {
		if (task_has_rt_policy(p)) {
			p->policy = SCHED_NORMAL;
			p->static_prio = NICE_TO_PRIO(0);
			p->rt_priority = 0;
			p->timer_slack_ns = p->default_timer_slack_ns;
		} else if (PRIO_TO_NICE(p->static_prio) < 0)
			p->static_prio = NICE_TO_PRIO(0);

		p->prio = p->normal_prio = p->static_prio;

		/*
		 * We don't need the reset flag anymore after the fork. It has
		 * fulfilled its duty:
		 */
		p->sched_reset_on_fork = 0;
	}

#ifdef CONFIG_SCHED_INFO
	if (unlikely(sched_info_on()))
		memset(&p->sched_info, 0, sizeof(p->sched_info));
#endif
	init_task_preempt_count(p);

	return 0;
}

int sched_cgroup_fork(struct task_struct *p, struct kernel_clone_args *kargs)
{
	struct task_struct *parent;
	unsigned long flags;
	struct rq *rq;

	/*
	 * Because we're not yet on the pid-hash, p->pi_lock isn't strictly
	 * required yet, but lockdep gets upset if rules are violated.
	 */
	raw_spin_lock_irqsave(&p->pi_lock, flags);
	rq = this_rq();
	raw_spin_lock(&rq->lock);

	parent = rq->curr;
	if (unlikely(parent == rq->idle)) {
		p->time_slice = sysctl_sched_base_slice;
	} else {
		/* Charge the parent before sharing its remaining budget. */
		update_rq_clock(rq);
		update_curr(rq, parent);
		p->time_slice = parent->time_slice / 2;
		if (p->time_slice < RESCHED_NS) {
			/* check_curr() renews the parent at the next pick. */
			parent->time_slice = 0;
			p->time_slice = sysctl_sched_base_slice;
			resched_curr(rq);
		} else {
			parent->time_slice -= p->time_slice;
#ifdef CONFIG_SCHED_HRTICK
			if (hrtick_can_start(rq, parent)) {
				struct hrtimer *timer = &rq->hrtick_timer;

				/* A fork must not postpone an earlier WF_SYNC pick. */
				if (!hrtimer_is_queued(timer) ||
				    hrtimer_get_remaining(timer) > parent->time_slice)
					hrtick_start(rq, parent->time_slice);
			} else if (unlikely(parent->policy == SCHED_RR)) {
				hrtick_rr_publish(rq);
			}
#endif
		}
	}
	sched_task_fork(p, rq);
	raw_spin_unlock(&rq->lock);

	/*
	 * We're setting the CPU for the first time, we don't migrate,
	 * so use __set_task_cpu().
	 */
	__set_task_cpu(p, smp_processor_id());
	raw_spin_unlock_irqrestore(&p->pi_lock, flags);

	return 0;
}

void sched_cancel_fork(struct task_struct *p)
{
}

static void sched_mm_cid_fork(struct task_struct *t);

void sched_post_fork(struct task_struct *p)
{
	sched_mm_cid_fork(p);
}

#ifdef CONFIG_SCHEDSTATS

DEFINE_STATIC_KEY_FALSE(sched_schedstats);

static void set_schedstats(bool enabled)
{
	if (enabled)
		static_branch_enable(&sched_schedstats);
	else
		static_branch_disable(&sched_schedstats);
}

void force_schedstat_enabled(void)
{
	if (!schedstat_enabled()) {
		pr_info("kernel profiling enabled schedstats, disable via kernel.sched_schedstats.\n");
		static_branch_enable(&sched_schedstats);
	}
}

static int __init setup_schedstats(char *str)
{
	int ret = 0;
	if (!str)
		goto out;

	if (!strcmp(str, "enable")) {
		set_schedstats(true);
		ret = 1;
	} else if (!strcmp(str, "disable")) {
		set_schedstats(false);
		ret = 1;
	}
out:
	if (!ret)
		pr_warn("Unable to parse schedstats=\n");

	return ret;
}
__setup("schedstats=", setup_schedstats);

#ifdef CONFIG_SYSCTL
static int sysctl_schedstats(const struct ctl_table *table, int write, void *buffer,
		size_t *lenp, loff_t *ppos)
{
	struct ctl_table t;
	int err;
	int state = static_branch_likely(&sched_schedstats);

	if (write && !capable(CAP_SYS_ADMIN))
		return -EPERM;

	t = *table;
	t.data = &state;
	err = proc_dointvec_minmax(&t, write, buffer, lenp, ppos);
	if (err < 0)
		return err;
	if (write)
		set_schedstats(state);
	return err;
}
#endif /* CONFIG_SYSCTL */
#endif /* CONFIG_SCHEDSTATS */

#ifdef CONFIG_SYSCTL
static const struct ctl_table sched_core_sysctls[] = {
#ifdef CONFIG_SCHEDSTATS
	{
		.procname       = "sched_schedstats",
		.data           = NULL,
		.maxlen         = sizeof(unsigned int),
		.mode           = 0644,
		.proc_handler   = sysctl_schedstats,
		.extra1         = SYSCTL_ZERO,
		.extra2         = SYSCTL_ONE,
	},
#endif /* CONFIG_SCHEDSTATS */
	{
		.procname	= "sched_ttwu_queue",
		.data		= &sysctl_sched_ttwu_queue,
		.maxlen		= sizeof(int),
		.mode		= 0644,
		.proc_handler	= proc_dointvec_minmax,
		.extra1		= SYSCTL_ZERO,
		.extra2		= SYSCTL_TWO,
	},
	{
		.procname	= "sched_yield_to",
		.data		= &sysctl_sched_yield_to,
		.maxlen		= sizeof(int),
		.mode		= 0644,
		.proc_handler	= proc_dointvec_minmax,
		.extra1		= SYSCTL_ZERO,
		.extra2		= SYSCTL_ONE,
	},
};
static int __init sched_core_sysctl_init(void)
{
	register_sysctl_init("kernel", sched_core_sysctls);
	return 0;
}
late_initcall(sched_core_sysctl_init);
#endif /* CONFIG_SYSCTL */

/*
 * wake_up_new_task - wake up a newly created task for the first time.
 *
 * This function will do some initial scheduler statistics housekeeping
 * that must be done for every newly created context, then puts the task
 * on the runqueue and wakes it.
 */
void wake_up_new_task(struct task_struct *p)
{
	struct rq *rq;
	unsigned long flags;
	int kick_cpu;
	u64 now;

	raw_spin_lock_irqsave(&p->pi_lock, flags);

	/* rseq_fork() copied the parent's IDs after the initial CPU assignment. */
	rseq_sched_set_ids_changed(p);
	wakeup_check_affinity(p);
	this_cpu_inc(alt_nr_running);
	now = local_clock();
	mark_waiter(p, now, false);
	sched_info_wakeup(p, now);

	rq = wakeup_rq_trylock(p, &kick_cpu);
	activate_task(p, rq, true);

	raw_spin_unlock_irqrestore(&p->pi_lock, flags);
}

#ifdef CONFIG_PREEMPT_NOTIFIERS

static DEFINE_STATIC_KEY_FALSE(preempt_notifier_key);

void preempt_notifier_inc(void)
{
	static_branch_inc(&preempt_notifier_key);
}
EXPORT_SYMBOL_GPL(preempt_notifier_inc);

void preempt_notifier_dec(void)
{
	static_branch_dec(&preempt_notifier_key);
}
EXPORT_SYMBOL_GPL(preempt_notifier_dec);

/**
 * preempt_notifier_register - tell me when current is being preempted & rescheduled
 * @notifier: notifier struct to register
 */
void preempt_notifier_register(struct preempt_notifier *notifier)
{
	if (!static_branch_unlikely(&preempt_notifier_key))
		WARN(1, "registering preempt_notifier while notifiers disabled\n");

	hlist_add_head(&notifier->link, &current->preempt_notifiers);
}
EXPORT_SYMBOL_GPL(preempt_notifier_register);

/**
 * preempt_notifier_unregister - no longer interested in preemption notifications
 * @notifier: notifier struct to unregister
 *
 * This is *not* safe to call from within a preemption notifier.
 */
void preempt_notifier_unregister(struct preempt_notifier *notifier)
{
	hlist_del(&notifier->link);
}
EXPORT_SYMBOL_GPL(preempt_notifier_unregister);

static void __fire_sched_in_preempt_notifiers(struct task_struct *curr)
{
	struct preempt_notifier *notifier;

	hlist_for_each_entry(notifier, &curr->preempt_notifiers, link)
		notifier->ops->sched_in(notifier, raw_smp_processor_id());
}

static __always_inline void fire_sched_in_preempt_notifiers(struct task_struct *curr)
{
	if (static_branch_unlikely(&preempt_notifier_key))
		__fire_sched_in_preempt_notifiers(curr);
}

static void
__fire_sched_out_preempt_notifiers(struct task_struct *curr,
				   struct task_struct *next)
{
	struct preempt_notifier *notifier;

	hlist_for_each_entry(notifier, &curr->preempt_notifiers, link)
		notifier->ops->sched_out(notifier, next);
}

static __always_inline void
fire_sched_out_preempt_notifiers(struct task_struct *curr,
				 struct task_struct *next)
{
	if (static_branch_unlikely(&preempt_notifier_key))
		__fire_sched_out_preempt_notifiers(curr, next);
}

#else /* !CONFIG_PREEMPT_NOTIFIERS: */

static inline void fire_sched_in_preempt_notifiers(struct task_struct *curr)
{
}

static inline void
fire_sched_out_preempt_notifiers(struct task_struct *curr,
				 struct task_struct *next)
{
}

#endif /* !CONFIG_PREEMPT_NOTIFIERS */

static inline void prepare_task(struct task_struct *next)
{
	/*
	 * Claim the task as running, we do this before switching to it
	 * such that any running task will have this set.
	 *
	 * See the smp_load_acquire(&p->on_cpu) case in ttwu() and
	 * its ordering comment.
	 */
	WRITE_ONCE(next->on_cpu, 1);
}

/*
 * Per-CPU kthreads -- kworkers, ksoftirqd, IRQ threads -- are the usual reason
 * a running task gets preempted at all, and they are done within
 * microseconds. Re-placing the preempted task through the grq then moves it
 * off a warm cache, and wakes another CPU out of its idle state to take it, to
 * dodge a wait that is already over by the time that CPU gets there: a lone
 * busy loop on an otherwise idle machine was migrated 81 times in 5 s, and
 * ~75% of all its preemptions ended in a migration.
 *
 * So @prev stays on this CPU's preempt_list instead, as a pinned task would,
 * and resumes when the kthread is done. If the kthread keeps the CPU for a
 * whole slice instead, drain_preempt_list() re-places @prev from there, so the
 * wait is bounded by one slice. The stopper is excluded: when it preempts,
 * it is to move @prev (affinity changes, hotplug). So is the idle task, which
 * only replaces a runnable @prev to promote it (finish_task_promote()).
 */
static __always_inline bool preempted_by_percpu_kthread(struct rq *rq, struct task_struct *prev)
{
	struct task_struct *curr = rq->curr;

	return curr != rq->stop && curr != rq->idle && task_timesliced(curr) &&
	       (curr->flags & PF_KTHREAD) &&
	       1 == curr->nr_cpus_allowed && is_cpu_allowed(prev, cpu_of(rq));
}

/*
 * @prev's slice ran out while a CPU at a better idle level was free, so
 * pick_next_task() switched to the idle task rather than renew it here (see
 * sched_cpu_promote_level()). Hand it to such a CPU. If they have all been
 * taken meanwhile, put it back on this CPU's preempt_list for the idle task's
 * reschedule to take straight off again: no trip through the grq, where any
 * CPU could take it, and no migration to a CPU no better than this one.
 *
 * pick_next_task() published this CPU idle before switching but skipped its
 * look at the grq, so take that look here, now that @prev is placed: a task
 * that queued before the idle level was visible has nobody else to kick it.
 * The same goes for this CPU's local waiters. Pinned and migration-disabled
 * tasks stay on their priority FIFO without a kick. Once @prev has moved
 * to a different CPU, they need another scheduling decision here. Left
 * there, they waited for the tick backstop in sched_tick() or, once the idle
 * CPU stopped its tick, for its next interrupt; ksoftirqd waiting there is
 * what "NOHZ tick-stop error: local softirq work is pending" reported.
 */
static __always_inline void finish_task_promote(struct task_struct *prev, struct rq *rq)
{
	const int cpu = cpu_of(rq);
	const int level = rq->promote_level;
	struct rq *trq;
	int kick_cpu;

	rq->promote_level = -1;

	trq = __wakeup_rq_trylock(prev, SCHED_LEVELS - 1 - level, cpu, &kick_cpu);
	if (trq && !preempt_handoff_ok(prev, trq)) {
		raw_spin_unlock(&trq->lock);
		trq = NULL;
	}

	if (trq) {
		preempt_list_add_locked(prev, trq);
		raw_spin_unlock(&trq->lock);
		if (srq_has_queued(cpu) || !is_preempt_list_empty(cpu))
			resched_curr(rq);
		return;
	}

	WRITE_ONCE(prev->wake_cpu, cpu);
	WRITE_ONCE(prev->__sched_prio, -1);
	WRITE_ONCE(prev->on_rq, TASK_ON_RQ_PREEMPT);
	ASSERT_EXCLUSIVE_WRITER(prev->on_rq);
	llist_add(&prev->pq_node, per_cpu_ptr(&preempt_list, cpu));
	resched_curr(rq);

	/* Not idle after all: claim the level, as preempt_list_add_locked() does. */
	if (task_sched_prio(prev) < READ_ONCE(cpu_prio(cpu)))
		update_sched_cpu_prio(cpu, task_sched_prio(prev));
}

static inline void finish_task(struct task_struct *prev, struct rq *rq)
{
	/*
	 * This must be the very last reference to @prev from this CPU. After
	 * p->on_cpu is cleared, the task can be moved to a different CPU. We
	 * must ensure this doesn't happen until the switch is completely
	 * finished.
	 *
	 * In particular, the load of prev->state in finish_task_switch() must
	 * happen before this.
	 *
	 * Pairs with the smp_cond_load_acquire() in try_to_wake_up().
	 */
	smp_store_release(&prev->on_cpu, 0);

	/*
	 * Enqueue prev if not rq->idle and prev is not blocked: back on this
	 * CPU's preempt_list if it cannot or should not move, else re-placed.
	 */
	if (prev != rq->idle && !rq->block) {
		int cpu = cpu_of(rq);
		int prio = task_sched_prio(prev);
		bool head = rt_task(prev) && !rq->yielded;

		WARN_ON_ONCE(READ_ONCE(prev->__sched_prio) != -1);
		mark_waiter(prev, rq->clock, head);

		if (unlikely(rq->promote_level >= 0)) {
			finish_task_promote(prev, rq);
		} else if (1 == prev->nr_cpus_allowed || is_migration_disabled(prev) ||
			   (!head && preempted_by_percpu_kthread(rq, prev))) {
			WRITE_ONCE(prev->wake_cpu, cpu);
			WRITE_ONCE(prev->__sched_prio, -1);
			WRITE_ONCE(prev->on_rq, TASK_ON_RQ_PREEMPT);
			ASSERT_EXCLUSIVE_WRITER(prev->on_rq);
			__queue_preempt_locked(rq, prev, prio);
		} else {
			struct rq *trq;
			struct sched_run_queue *srq = rq_srq(rq);
			int kick_cpu;

			trq = __wakeup_rq_trylock(prev, prio, cpu, &kick_cpu);
			if (trq && !preempt_handoff_ok(prev, trq)) {
				raw_spin_unlock(&trq->lock);
				trq = NULL;
			}

			if (trq) {
				preempt_list_add_locked(prev, trq);
				raw_spin_unlock(&trq->lock);
			} else {
				const struct cpumask *allowed = requeue_mask(prev);

				srq_enqueue(srq, prev);

				if (kick_cpu < nr_cpu_ids)
					kick_preempt_cpu(kick_cpu, true);
				notify_grq(prev, allowed, cpu, rq->curr);
			}
		}
	}

	rq->yielded = false;
	sched_update_tick_dependency(rq);
}

static void do_balance_callbacks(struct rq *rq, struct balance_callback *head)
{
	void (*func)(struct rq *rq);
	struct balance_callback *next;

	lockdep_assert_held(&rq->lock);

	while (head) {
		func = (void (*)(struct rq *))head->func;
		next = head->next;
		head->next = NULL;
		head = next;

		func(rq);
	}
}

static void balance_push(struct rq *rq);

/*
 * balance_push_callback is a right abuse of the callback interface and plays
 * by significantly different rules.
 *
 * Where the normal balance_callback's purpose is to be ran in the same context
 * that queued it (only later, when it's safe to drop rq->lock again),
 * balance_push_callback is specifically targeted at __schedule().
 *
 * This abuse is tolerated because it places all the unlikely/odd cases behind
 * a single test, namely: rq->balance_callback == NULL.
 */
struct balance_callback balance_push_callback = {
	.next = NULL,
	.func = balance_push,
};

static inline struct balance_callback *
__splice_balance_callbacks(struct rq *rq, bool split)
{
	struct balance_callback *head = rq->balance_callback;

	if (likely(!head))
		return NULL;

	lockdep_assert_rq_held(rq);
	/*
	 * Must not take balance_push_callback off the list when
	 * splice_balance_callbacks() and balance_callbacks() are not
	 * in the same rq->lock section.
	 *
	 * In that case it would be possible for __schedule() to interleave
	 * and observe the list empty.
	 */
	if (split && head == &balance_push_callback)
		head = NULL;
	else
		rq->balance_callback = NULL;

	return head;
}

struct balance_callback *splice_balance_callbacks(struct rq *rq)
{
	return __splice_balance_callbacks(rq, true);
}

static void __balance_callbacks(struct rq *rq)
{
	do_balance_callbacks(rq, __splice_balance_callbacks(rq, false));
}

void balance_callbacks(struct rq *rq, struct balance_callback *head)
{
	unsigned long flags;

	if (unlikely(head)) {
		raw_spin_lock_irqsave(&rq->lock, flags);
		do_balance_callbacks(rq, head);
		raw_spin_unlock_irqrestore(&rq->lock, flags);
	}
}

static inline void
prepare_lock_switch(struct rq *rq, struct task_struct *next)
{
	/*
	 * Since the runqueue lock will be released by the next
	 * task (which is an invalid locking op but in the case
	 * of the scheduler it's an obvious special-case), so we
	 * do an early lockdep release here:
	 */
	spin_release(&rq->lock.dep_map, _THIS_IP_);
#ifdef CONFIG_DEBUG_SPINLOCK
	/* this is a valid case when another task releases the spinlock */
	rq->lock.owner = next;
#endif
}

static inline void finish_lock_switch(struct rq *rq)
{
	__balance_callbacks(rq);
	hrtick_schedule_exit(rq);
	raw_spin_unlock_irq(&rq->lock);
}

/*
 * NOP if the arch has not defined these:
 */

#ifndef prepare_arch_switch
# define prepare_arch_switch(next)	do { } while (0)
#endif

#ifndef finish_arch_post_lock_switch
# define finish_arch_post_lock_switch()	do { } while (0)
#endif

static inline void kmap_local_sched_out(void)
{
#ifdef CONFIG_KMAP_LOCAL
	if (unlikely(current->kmap_ctrl.idx))
		__kmap_local_sched_out();
#endif
}

static inline void kmap_local_sched_in(void)
{
#ifdef CONFIG_KMAP_LOCAL
	if (unlikely(current->kmap_ctrl.idx))
		__kmap_local_sched_in();
#endif
}

/**
 * prepare_task_switch - prepare to switch tasks
 * @rq: the runqueue preparing to switch
 * @next: the task we are going to switch to.
 *
 * This is called with the rq lock held and interrupts off. It must
 * be paired with a subsequent finish_task_switch after the context
 * switch.
 *
 * prepare_task_switch sets up locking and calls architecture specific
 * hooks.
 */
static inline void
prepare_task_switch(struct rq *rq, struct task_struct *prev,
		    struct task_struct *next)
{
	kcov_prepare_switch(prev);
#ifdef CONFIG_SCHED_INFO
	/*
	 * @next's wait was stamped by whichever CPU woke or preempted it, and a
	 * grq pick can run after this CPU read rq->clock for this switch: the
	 * stamp may be later than rq_clock(), and sched_info_arrive()'s unsigned
	 * delta would wrap to ~2^64 (seen on an IRQ thread). Count it as zero.
	 */
	if (unlikely((s64)(next->sched_info.last_queued - rq_clock(rq)) > 0))
		next->sched_info.last_queued = rq_clock(rq);
#endif
	sched_info_switch(rq, prev, next);
	perf_event_task_sched_out(prev, next);
	fire_sched_out_preempt_notifiers(prev, next);
	kmap_local_sched_out();
	prepare_task(next);
	prepare_arch_switch(next);
}

/**
 * finish_task_switch - clean up after a task-switch
 * @rq: runqueue associated with task-switch
 * @prev: the thread we just switched away from.
 *
 * finish_task_switch must be called after the context switch, paired
 * with a prepare_task_switch call before the context switch.
 * finish_task_switch will reconcile locking set up by prepare_task_switch,
 * and do any other architecture-specific cleanup actions.
 *
 * Note that we may have delayed dropping an mm in context_switch(). If
 * so, we finish that here outside of the runqueue lock.  (Doing it
 * with the lock held can cause deadlocks; see schedule() for
 * details.)
 *
 * The context switch have flipped the stack from under us and restored the
 * local variables which were saved when this task called schedule() in the
 * past. 'prev == current' is still correct but we need to recalculate this_rq
 * because prev may have moved to another CPU.
 */
static struct rq *finish_task_switch(struct task_struct *prev)
	__releases(rq->lock)
{
	struct rq *rq = this_rq();
	struct mm_struct *mm = rq->prev_mm;
	unsigned int prev_state;

	/*
	 * The previous task will have left us with a preempt_count of 2
	 * because it left us after:
	 *
	 *	schedule()
	 *	  preempt_disable();			// 1
	 *	  __schedule()
	 *	    raw_spin_lock_irq(&rq->lock)	// 2
	 *
	 * Also, see FORK_PREEMPT_COUNT.
	 */
	if (WARN_ONCE(preempt_count() != 2*PREEMPT_DISABLE_OFFSET,
		      "corrupted preempt_count: %s/%d/0x%x\n",
		      current->comm, current->pid, preempt_count()))
		preempt_count_set(FORK_PREEMPT_COUNT);

	rq->prev_mm = NULL;

	/*
	 * A task struct has one reference for the use as "current".
	 * If a task dies, then it sets TASK_DEAD in tsk->state and calls
	 * schedule one last time. The schedule call will never return, and
	 * the scheduled task must drop that reference.
	 *
	 * We must observe prev->state before clearing prev->on_cpu (in
	 * finish_task), otherwise a concurrent wakeup can get prev
	 * running on another CPU and we could rave with its RUNNING -> DEAD
	 * transition, resulting in a double drop.
	 */
	prev_state = READ_ONCE(prev->__state);
	vtime_task_switch(prev);
	perf_event_task_sched_in(prev, current);
	/* Restore lockdep ownership before finish_task() uses the carried rq lock. */
	spin_acquire(&rq->lock.dep_map, 0, 0, _THIS_IP_);
	finish_task(prev, rq);
	tick_nohz_task_switch();
	finish_lock_switch(rq);
	finish_arch_post_lock_switch();
	kcov_finish_switch(current);
	/*
	 * kmap_local_sched_out() is invoked with rq::lock held and
	 * interrupts disabled. There is no requirement for that, but the
	 * sched out code does not have an interrupt enabled section.
	 * Restoring the maps on sched in does not require interrupts being
	 * disabled either.
	 */
	kmap_local_sched_in();

	/*
	 * Any cached block-layer timestamp (plug->cur_ktime) is stale now,
	 * invalidate it.
	 */
	blk_plug_invalidate_ts();

	fire_sched_in_preempt_notifiers(current);
	/*
	 * When switching through a kernel thread, the loop in
	 * membarrier_{private,global}_expedited() may have observed that
	 * kernel thread and not issued an IPI. It is therefore possible to
	 * schedule between user->kernel->user threads without passing though
	 * switch_mm(). Membarrier requires a barrier after storing to
	 * rq->curr, before returning to userspace, so provide them here:
	 *
	 * - a full memory barrier for {PRIVATE,GLOBAL}_EXPEDITED, implicitly
	 *   provided by mmdrop_lazy_tlb(),
	 * - a sync_core for SYNC_CORE.
	 */
	if (mm) {
		membarrier_mm_sync_core_before_usermode(mm);
		mmdrop_lazy_tlb_sched(mm);
	}
	if (unlikely(prev_state == TASK_DEAD)) {
		cgroup_task_dead(prev);

		/* Task is done with its stack. */
		put_task_stack(prev);

		put_task_struct_rcu_user(prev);
	}

	return rq;
}

/**
 * schedule_tail - first thing a freshly forked thread must call.
 * @prev: the thread we just switched away from.
 */
asmlinkage __visible void schedule_tail(struct task_struct *prev)
	__releases(rq->lock)
{
	/*
	 * New tasks start with FORK_PREEMPT_COUNT, see there and
	 * finish_task_switch() for details.
	 *
	 * finish_task_switch() will drop rq->lock() and lower preempt_count
	 * and the preempt_enable() will end up enabling preemption (on
	 * PREEMPT_COUNT kernels).
	 */

	finish_task_switch(prev);
	/*
	 * This is a special case: the newly created task has just
	 * switched the context for the first time. It is returning from
	 * schedule for the first time in this path.
	 */
	trace_sched_exit_tp(true);
	preempt_enable();

	if (current->set_child_tid)
		put_user(task_pid_vnr(current), current->set_child_tid);

	calculate_sigpending();
}

/*
 * context_switch - switch to the new MM and the new thread's register state.
 */
static __always_inline struct rq *
context_switch(struct rq *rq, struct task_struct *prev,
	       struct task_struct *next)
{
	prepare_task_switch(rq, prev, next);

	/*
	 * For paravirt, this is coupled with an exit in switch_to to
	 * combine the page table reload and the switch backend into
	 * one hypercall.
	 */
	arch_start_context_switch(prev);

	/*
	 * kernel -> kernel   lazy + transfer active
	 *   user -> kernel   lazy + mmgrab_lazy_tlb() active
	 *
	 * kernel ->   user   switch + mmdrop_lazy_tlb() active
	 *   user ->   user   switch
	 */
	if (!next->mm) {				// to kernel
		enter_lazy_tlb(prev->active_mm, next);

		next->active_mm = prev->active_mm;
		if (prev->mm)				// from user
			mmgrab_lazy_tlb(prev->active_mm);
		else
			prev->active_mm = NULL;
	} else {					// to user
		membarrier_switch_mm(rq, prev->active_mm, next->mm);
		/*
		 * sys_membarrier() requires an smp_mb() between setting
		 * rq->curr / membarrier_switch_mm() and returning to userspace.
		 *
		 * The below provides this either through switch_mm(), or in
		 * case 'prev->active_mm == next->mm' through
		 * finish_task_switch()'s mmdrop().
		 */
		switch_mm_irqs_off(prev->active_mm, next->mm, next);
		lru_gen_use_mm(next->mm);

		if (!prev->mm) {			// from kernel
			/* will mmdrop_lazy_tlb() in finish_task_switch(). */
			rq->prev_mm = prev->active_mm;
			prev->active_mm = NULL;
		}
	}

	mm_cid_switch_to(prev, next);

	/*
	 * Tell rseq that the task was scheduled in. Must be after
	 * switch_mm_cid() to get the TIF flag set.
	 */
	rseq_sched_switch_event(next);

	prepare_lock_switch(rq, next);

	/* Here we just switch the register state and the stack. */
	switch_to(prev, next, prev);
	barrier();

	return finish_task_switch(prev);
}

/*
 * nr_running, nr_uninterruptible and nr_context_switches:
 *
 * externally visible scheduler statistics: current number of runnable
 * threads, total number of context switches performed since bootup.
 */
DEFINE_PER_CPU(int, grq_nr_uninterruptible);

#if defined(ALT_SCHED_DEBUG) && defined(CONFIG_DEBUG_FS)
DEFINE_PER_CPU(int, grq_nr_queued);

/*
 * Exact grq length, for the debugfs snapshot.
 * A task is counted on the CPU that enqueued it and discounted on the one
 * that dequeued it, so only the sum means anything; read locklessly it can
 * catch a dequeue before its enqueue, hence the clamp.
 */
static unsigned int grq_nr_queued_sum(void)
{
	int cpu, sum = 0;

	for_each_possible_cpu(cpu)
		sum += per_cpu(grq_nr_queued, cpu);

	return max(sum, 0);
}

#endif

/*
 * Tasks in uninterruptible sleep, for the load average. Counted like
 * grq_nr_queued: up on the CPU a task blocks on, down on the one that wakes
 * it, summed on demand. As one atomic shared by all CPUs this was a
 * cross-CPU RMW on every mutex, rwsem, folio-lock and IO sleep and wakeup,
 * for a reader that samples it every LOAD_FREQ.
 */
unsigned int nr_uninterruptible(void)
{
	int cpu, sum = 0;

	for_each_possible_cpu(cpu)
		sum += per_cpu(grq_nr_uninterruptible, cpu);

	return max(sum, 0);
}

unsigned int nr_running(void)
{
	int cpu, sum = 0;

	/* A task may block elsewhere, so only the sum is meaningful. */
	for_each_possible_cpu(cpu)
		sum += READ_ONCE(per_cpu(alt_nr_running, cpu));

	return max(sum, 0);
}

/*
 * Check if only the current task is running on the CPU.
 *
 * Caution: this function does not check that the caller has disabled
 * preemption, thus the result might have a time-of-check-to-time-of-use
 * race.  The caller is responsible to use it correctly, for example:
 *
 * - from a non-preemptible section (of course)
 *
 * - from a thread that is bound to a single CPU
 *
 * - in a loop with very short iterations (e.g. a polling loop)
 *
 * Here that means nothing is parked on this CPU's preempt_list and nothing
 * waits in the grq, which any CPU may take. This used to also require the
 * CPU to be at the idle level, which only the idle task ever is: KVM's halt
 * polling (kvm_vcpu_can_poll()) gave up after one look.
 */
bool single_task_running(void)
{
	const int cpu = cpu_of(raw_rq());

	return !srq_has_queued(cpu) && is_preempt_list_empty(cpu);
}
EXPORT_SYMBOL(single_task_running);

unsigned long long nr_context_switches_cpu(int cpu)
{
	return cpu_rq(cpu)->nr_switches;
}

unsigned long long nr_context_switches(void)
{
	int i;
	unsigned long long sum = 0;

	for_each_possible_cpu(i)
		sum += cpu_rq(i)->nr_switches;

	return sum;
}

/*
 * Consumers of these two interfaces, like for example the cpuidle menu
 * governor, are using nonsensical data. Preferring shallow idle state selection
 * for a CPU that has IO-wait which might not even end up running the task when
 * it does become runnable.
 */

unsigned int nr_iowait_cpu(int cpu)
{
	return atomic_read(&cpu_rq(cpu)->nr_iowait);
}

/*
 * IO-wait accounting, and how it's mostly bollocks (on SMP).
 *
 * The idea behind IO-wait account is to account the idle time that we could
 * have spend running if it were not for IO. That is, if we were to improve the
 * storage performance, we'd have a proportional reduction in IO-wait time.
 *
 * This all works nicely on UP, where, when a task blocks on IO, we account
 * idle time as IO-wait, because if the storage were faster, it could've been
 * running and we'd not be idle.
 *
 * This has been extended to SMP, by doing the same for each CPU. This however
 * is broken.
 *
 * Imagine for instance the case where two tasks block on one CPU, only the one
 * CPU will have IO-wait accounted, while the other has regular idle. Even
 * though, if the storage were faster, both could've ran at the same time,
 * utilising both CPUs.
 *
 * This means, that when looking globally, the current IO-wait accounting on
 * SMP is a lower bound, by reason of under accounting.
 *
 * Worse, since the numbers are provided per CPU, they are sometimes
 * interpreted per CPU, and that is nonsensical. A blocked task isn't strictly
 * associated with any one particular CPU, it can wake to another CPU than it
 * blocked on. This means the per CPU IO-wait number is meaningless.
 *
 * Task CPU affinities can make all that even more 'interesting'.
 */

unsigned int nr_iowait(void)
{
	unsigned int cpu, sum = 0;

	for_each_possible_cpu(cpu)
		sum += nr_iowait_cpu(cpu);

	return sum;
}

/*
 * sched_exec - execve() is a valuable balancing opportunity, because at
 * this point the task has the smallest effective memory and cache
 * footprint.
 */
void sched_exec(void)
{
}

DEFINE_PER_CPU(struct kernel_stat, kstat);
DEFINE_PER_CPU(struct kernel_cpustat, kernel_cpustat);

EXPORT_PER_CPU_SYMBOL(kstat);
EXPORT_PER_CPU_SYMBOL(kernel_cpustat);

/* Include the running task's pending runtime under its rq lock. */
unsigned long long task_sched_runtime(struct task_struct *p)
{
	struct rq *rq;
	struct rq_flags rf;
	u64 ns;

	if (p == current) {
		/* IRQs off pin current here, so its pi_lock is redundant. */
		guard(irqsave)();
		rq = this_rq();
		guard(raw_spinlock)(&rq->lock);
		if (likely(task_current(rq, p) && task_on_rq_queued(p))) {
			update_rq_clock(rq);
			update_curr(rq, p);
		}
		return tsk_seruntime(p);
	}

#ifdef CONFIG_64BIT
	/*
	 * 64-bit doesn't need locks to atomically read a 64-bit value.
	 * So we have a optimization chance when the task's delta_exec is 0.
	 * Reading ->on_cpu is racy, but this is OK.
	 *
	 * If we race with it leaving CPU, we'll take a lock. So we're correct.
	 * If we race with it entering CPU, unaccounted time is 0. This is
	 * indistinguishable from the read occurring a few cycles earlier.
	 * If we see ->on_cpu without ->on_rq, the task is leaving, and has
	 * been accounted, so we're correct here as well.
	 */
	if (!READ_ONCE(p->on_cpu) || (!task_on_rq_queued(p) && !task_on_rq_preempt(p)))
		return READ_ONCE(tsk_seruntime(p));
#endif

	rq = task_rq_lock(p, &rf);
	/*
	 * A GRQ waiter is locked by its bucket, not by its previous rq.
	 * A task leaving the CPU has already had its last interval charged.
	 */
	if (rf.lock == &rq->lock && task_current(rq, p) && task_on_rq_queued(p)) {
		update_rq_clock(rq);
		update_curr(rq, p);
	}
	ns = tsk_seruntime(p);
	task_rq_unlock(rq, p, &rf);

	return ns;
}

/* Same jiffy-based watchdog as task_tick_rt(), including PI-boosted tasks. */
static inline void alt_rt_watchdog(struct task_struct *p)
{
#ifdef CONFIG_POSIX_TIMERS
	unsigned long soft, hard, now;

	if (!rt_task(p))
		return;

	soft = task_rlimit(p, RLIMIT_RTTIME);
	if (soft == RLIM_INFINITY)
		return;

	now = jiffies;
	if (p->rt_watchdog_stamp != now) {
		p->rt_timeout++;
		p->rt_watchdog_stamp = now;
	}

	hard = task_rlimit_max(p, RLIMIT_RTTIME);
	if (p->rt_timeout > DIV_ROUND_UP(min(soft, hard), USEC_PER_SEC / HZ))
		posix_cputimers_rt_watchdog(&p->posix_cputimers, p->sched_time);
#endif
}

/*
 * A fully deboosted, pinned ordinary task cannot change rank or move on
 * expiry. With no eligible peer there is no service turn to count either.
 * Leave every pending pick, migration and hotplug callback to __schedule().
 */
static inline bool can_renew_in_place(struct rq *rq, struct task_struct *p)
{
	int cpu = cpu_of(rq);

	if (p->nr_cpus_allowed != 1 || p->boost_prio != MAX_PRIORITY_ADJ ||
	    !fair_policy(p->policy) || test_tsk_need_resched(p) ||
	    !is_preempt_list_empty(cpu) || srq_has_queued(cpu))
		return false;
	if (unlikely(!rq->online || !cpu_active(cpu) || rq->balance_callback ||
		     !cpumask_test_cpu(cpu, p->cpus_ptr) || is_migration_disabled(p) ||
		     READ_ONCE(p->migration_pending) || READ_ONCE(p->__state) != TASK_RUNNING))
		return false;
#ifdef CONFIG_SCHED_HRTICK
	/* A short slice can retain its timer after the last peer leaves. */
	if (hrtimer_is_queued(&rq->hrtick_timer))
		return false;
#endif
	return true;
}

/* This manages tasks that have run out of timeslice during a scheduler_tick */
static inline void scheduler_task_tick(struct rq *rq)
{
	struct task_struct *p = rq->curr;

	if (is_idle_task(p))
		return;

	update_curr(rq, p);
	alt_rt_watchdog(p);
	cpufreq_update_util(rq, 0);

	/*
	 * Tasks have less than RESCHED_NS of time slice left they will be
	 * rescheduled -- unless their slice lets nobody in, in which case a
	 * reschedule would only renew it.
	 */
	if (p->time_slice >= RESCHED_NS) {
#ifdef CONFIG_SCHED_HRTICK
		/*
		 * A slice longer than a tick can now expire before the next
		 * tick. A local peer depends on this CPU for its turn. A
		 * shared waiter could arm a timer on every eligible CPU.
		 */
		if (rq->local.nr && rq == this_rq() &&
		    rq->local.best <= task_sched_prio(p) &&
		    !hrtimer_is_queued(&rq->hrtick_timer) && hrtick_can_start(rq, p))
			hrtick_start(rq, p->time_slice);
#endif
		return;
	}
	if (!task_timesliced(p)) {
		p->time_slice = sysctl_sched_base_slice;
		/* A peer can leave a tickless FIFO's queue remotely. */
		if (cpu_of(rq) == smp_processor_id() && tick_nohz_full_cpu(cpu_of(rq)) &&
		    is_preempt_list_empty(cpu_of(rq)) && !srq_has_queued(cpu_of(rq)))
			sched_update_tick_dependency(rq);
		return;
	}
	/* The 1 Hz offloaded tick runs on a housekeeping CPU. */
	if (cpu_of(rq) != smp_processor_id()) {
		if (!is_preempt_list_empty(cpu_of(rq)) || srq_has_queued(cpu_of(rq)))
			resched_curr(rq);
		return;
	}
	if (can_renew_in_place(rq, p)) {
		rq->fair_runtime = 0;
		p->time_slice = sysctl_sched_base_slice;
		sched_task_renew(p, rq);
		sched_update_tick_dependency(rq);
		return;
	}
	resched_curr(rq);
}

static u64 cpu_resched_latency(struct rq *rq)
{
	int latency_warn_ms = READ_ONCE(sysctl_resched_latency_warn_ms);
	u64 resched_latency, now = rq_clock(rq);
	static bool warned_once;

	if (sysctl_resched_latency_warn_once && warned_once)
		return 0;

	if (!need_resched() || !latency_warn_ms)
		return 0;

	if (system_state == SYSTEM_BOOTING)
		return 0;

	if (!rq->last_seen_need_resched_ns) {
		rq->last_seen_need_resched_ns = now;
		rq->ticks_without_resched = 0;
		return 0;
	}

	rq->ticks_without_resched++;
	resched_latency = now - rq->last_seen_need_resched_ns;
	if (resched_latency <= latency_warn_ms * NSEC_PER_MSEC)
		return 0;

	warned_once = true;

	return resched_latency;
}

static int __init setup_resched_latency_warn_ms(char *str)
{
	long val;

	if ((kstrtol(str, 0, &val))) {
		pr_warn("Unable to set resched_latency_warn_ms\n");
		return 1;
	}

	sysctl_resched_latency_warn_ms = val;
	return 1;
}
__setup("resched_latency_warn_ms=", setup_resched_latency_warn_ms);

/*
 * This function gets called by the timer code, with HZ frequency.
 * We call it with interrupts disabled.
 */
void sched_tick(void)
{
	int cpu __maybe_unused = smp_processor_id();
	struct rq *rq = cpu_rq(cpu);
	struct task_struct *curr = rq->curr;
	u64 resched_latency;

	if (housekeeping_cpu(cpu, HK_TYPE_KERNEL_NOISE))
		arch_scale_freq_tick();

	sched_clock_tick();

	raw_spin_lock(&rq->lock);
	update_rq_clock(rq);

	if (dynamic_preempt_lazy() && tif_test_bit(TIF_NEED_RESCHED_LAZY))
		resched_curr(rq);

	scheduler_task_tick(rq);
	if (sched_feat(LATENCY_WARN))
		resched_latency = cpu_resched_latency(rq);

	/*
	 * Backstop: a task on this CPU's preempt_list relies on the CPU
	 * re-entering __schedule(). Whoever queues there kicks this CPU
	 * (resched_curr() under its lock, or kick_preempt_cpu()), and that
	 * kick is what has to be reliable: the NOHZ idle code never consults
	 * idle_rq(), so an idle CPU stops its tick with a non-empty list all
	 * the same, and this check only covers CPUs still ticking. If idle
	 * with a non-empty list and no resched pending, force one. O(1),
	 * local cacheline only.
	 */
	if (rq->curr == rq->idle && !is_preempt_list_empty(cpu) &&
	    !test_tsk_need_resched(rq->idle))
		resched_curr(rq);

	raw_spin_unlock(&rq->lock);

	if (sched_feat(LATENCY_WARN) && resched_latency)
		resched_latency_warn(cpu, resched_latency);

	perf_event_task_tick();

	if (curr->flags & PF_WQ_WORKER)
		wq_worker_tick(curr);
}

#ifdef CONFIG_NO_HZ_FULL

struct tick_work {
	int			cpu;
	atomic_t		state;
	struct delayed_work	work;
};
/* Values for ->state, see diagram below. */
#define TICK_SCHED_REMOTE_OFFLINE	0
#define TICK_SCHED_REMOTE_OFFLINING	1
#define TICK_SCHED_REMOTE_RUNNING	2

/*
 * State diagram for ->state:
 *
 *
 *          TICK_SCHED_REMOTE_OFFLINE
 *                    |   ^
 *                    |   |
 *                    |   | sched_tick_remote()
 *                    |   |
 *                    |   |
 *                    +--TICK_SCHED_REMOTE_OFFLINING
 *                    |   ^
 *                    |   |
 * sched_tick_start() |   | sched_tick_stop()
 *                    |   |
 *                    V   |
 *          TICK_SCHED_REMOTE_RUNNING
 *
 *
 * Other transitions get WARN_ON_ONCE(), except that sched_tick_remote()
 * and sched_tick_start() are happy to leave the state in RUNNING.
 */

static struct tick_work __percpu *tick_work_cpu;

static void sched_tick_remote(struct work_struct *work)
{
	struct delayed_work *dwork = to_delayed_work(work);
	struct tick_work *twork = container_of(dwork, struct tick_work, work);
	int cpu = twork->cpu;
	struct rq *rq = cpu_rq(cpu);
	int os;

	/*
	 * Handle the tick only if it appears the remote CPU is running in full
	 * dynticks mode. The check is racy by nature, but missing a tick or
	 * having one too much is no big deal because the scheduler tick updates
	 * statistics and checks timeslices in a time-independent way, regardless
	 * of when exactly it is running.
	 */
	if (tick_nohz_tick_stopped_cpu(cpu)) {
		guard(raw_spinlock_irqsave)(&rq->lock);
		struct task_struct *curr = rq->curr;

		if (cpu_online(cpu)) {
			update_rq_clock(rq);

			if (!is_idle_task(curr)) {
				/*
				 * Make sure the next tick runs within a
				 * reasonable amount of time.
				 */
				u64 delta = rq_clock_task(rq) - curr->last_ran;
				WARN_ON_ONCE(delta > (u64)NSEC_PER_SEC * 30);
			}
			scheduler_task_tick(rq);

			calc_load_nohz_remote(rq);
		}
	}

	/*
	 * Run the remote tick once per second (1Hz). This arbitrary
	 * frequency is large enough to avoid overload but short enough
	 * to keep scheduler internal stats reasonably up to date.  But
	 * first update state to reflect hotplug activity if required.
	 */
	os = atomic_fetch_add_unless(&twork->state, -1, TICK_SCHED_REMOTE_RUNNING);
	WARN_ON_ONCE(os == TICK_SCHED_REMOTE_OFFLINE);
	if (os == TICK_SCHED_REMOTE_RUNNING)
		queue_delayed_work(system_dfl_wq, dwork, HZ);
}

static void sched_tick_start(int cpu)
{
	int os;
	struct tick_work *twork;

	if (housekeeping_cpu(cpu, HK_TYPE_KERNEL_NOISE))
		return;

	WARN_ON_ONCE(!tick_work_cpu);

	twork = per_cpu_ptr(tick_work_cpu, cpu);
	os = atomic_xchg(&twork->state, TICK_SCHED_REMOTE_RUNNING);
	WARN_ON_ONCE(os == TICK_SCHED_REMOTE_RUNNING);
	if (os == TICK_SCHED_REMOTE_OFFLINE) {
		twork->cpu = cpu;
		INIT_DELAYED_WORK(&twork->work, sched_tick_remote);
		queue_delayed_work(system_dfl_wq, &twork->work, HZ);
	}
}

#ifdef CONFIG_HOTPLUG_CPU
static void sched_tick_stop(int cpu)
{
	struct tick_work *twork;
	int os;

	if (housekeeping_cpu(cpu, HK_TYPE_KERNEL_NOISE))
		return;

	WARN_ON_ONCE(!tick_work_cpu);

	twork = per_cpu_ptr(tick_work_cpu, cpu);
	/* There cannot be competing actions, but don't rely on stop-machine. */
	os = atomic_xchg(&twork->state, TICK_SCHED_REMOTE_OFFLINING);
	WARN_ON_ONCE(os != TICK_SCHED_REMOTE_RUNNING);
	/* Don't cancel, as this would mess up the state machine. */
}
#endif /* CONFIG_HOTPLUG_CPU */

int __init sched_tick_offload_init(void)
{
	tick_work_cpu = alloc_percpu(struct tick_work);
	BUG_ON(!tick_work_cpu);
	return 0;
}

#else /* !CONFIG_NO_HZ_FULL: */
static inline void sched_tick_start(int cpu) { }
static inline void sched_tick_stop(int cpu) { }
#endif /* !CONFIG_NO_HZ_FULL */

#if defined(CONFIG_PREEMPTION) && (defined(CONFIG_DEBUG_PREEMPT) || \
				defined(CONFIG_PREEMPT_TRACER))
/*
 * If the value passed in is equal to the current preempt count
 * then we just disabled preemption. Start timing the latency.
 */
static inline void preempt_latency_start(int val)
{
	if (preempt_count() == val) {
		unsigned long ip = get_lock_parent_ip();
#ifdef CONFIG_DEBUG_PREEMPT
		current->preempt_disable_ip = ip;
#endif
		trace_preempt_off(CALLER_ADDR0, ip);
	}
}

void preempt_count_add(int val)
{
#ifdef CONFIG_DEBUG_PREEMPT
	/*
	 * Underflow?
	 */
	if (DEBUG_LOCKS_WARN_ON((preempt_count() < 0)))
		return;
#endif
	__preempt_count_add(val);
#ifdef CONFIG_DEBUG_PREEMPT
	/*
	 * Spinlock count overflowing soon?
	 */
	DEBUG_LOCKS_WARN_ON((preempt_count() & PREEMPT_MASK) >=
				PREEMPT_MASK - 10);
#endif
	preempt_latency_start(val);
}
EXPORT_SYMBOL(preempt_count_add);
NOKPROBE_SYMBOL(preempt_count_add);

/*
 * If the value passed in equals to the current preempt count
 * then we just enabled preemption. Stop timing the latency.
 */
static inline void preempt_latency_stop(int val)
{
	if (preempt_count() == val)
		trace_preempt_on(CALLER_ADDR0, get_lock_parent_ip());
}

void preempt_count_sub(int val)
{
#ifdef CONFIG_DEBUG_PREEMPT
	/*
	 * Underflow?
	 */
	if (DEBUG_LOCKS_WARN_ON(val > preempt_count()))
		return;
	/*
	 * Is the spinlock portion underflowing?
	 */
	if (DEBUG_LOCKS_WARN_ON((val < PREEMPT_MASK) &&
			!(preempt_count() & PREEMPT_MASK)))
		return;
#endif

	preempt_latency_stop(val);
	__preempt_count_sub(val);
}
EXPORT_SYMBOL(preempt_count_sub);
NOKPROBE_SYMBOL(preempt_count_sub);

#else
static inline void preempt_latency_start(int val) { }
static inline void preempt_latency_stop(int val) { }
#endif

static inline unsigned long get_preempt_disable_ip(struct task_struct *p)
{
#ifdef CONFIG_DEBUG_PREEMPT
	return p->preempt_disable_ip;
#else
	return 0;
#endif
}

/*
 * Print scheduling while atomic bug:
 */
static noinline void __schedule_bug(struct task_struct *prev)
{
	/* Save this before calling printk(), since that will clobber it */
	unsigned long preempt_disable_ip = get_preempt_disable_ip(current);

	if (oops_in_progress)
		return;

	printk(KERN_ERR "BUG: scheduling while atomic: %s/%d/0x%08x\n",
		prev->comm, prev->pid, preempt_count());

	debug_show_held_locks(prev);
	print_modules();
	if (irqs_disabled())
		print_irqtrace_events(prev);
	if (IS_ENABLED(CONFIG_DEBUG_PREEMPT)) {
		pr_err("Preemption disabled at:");
		print_ip_sym(KERN_ERR, preempt_disable_ip);
	}
	check_panic_on_warn("scheduling while atomic");

	dump_stack();
	add_taint(TAINT_WARN, LOCKDEP_STILL_OK);
}

/*
 * Various schedule()-time debugging checks and statistics:
 */
static inline void schedule_debug(struct task_struct *prev, bool preempt)
{
#ifdef CONFIG_SCHED_STACK_END_CHECK
	if (task_stack_end_corrupted(prev))
		panic("corrupted stack end detected inside scheduler\n");

	if (task_scs_end_corrupted(prev))
		panic("corrupted shadow stack detected inside scheduler\n");
#endif

#ifdef CONFIG_DEBUG_ATOMIC_SLEEP
	if (!preempt && READ_ONCE(prev->__state) && prev->non_block_count) {
		printk(KERN_ERR "BUG: scheduling in a non-blocking section: %s/%d/%i\n",
			prev->comm, prev->pid, prev->non_block_count);
		dump_stack();
		add_taint(TAINT_WARN, LOCKDEP_STILL_OK);
	}
#endif

	if (unlikely(in_atomic_preempt_off())) {
		__schedule_bug(prev);
		preempt_count_set(PREEMPT_DISABLED);
	}
	rcu_sleep_check();
	WARN_ON_ONCE(ct_state() == CT_STATE_USER);

	profile_hit(SCHED_PROFILING, __builtin_return_address(0));

	schedstat_inc(this_rq()->sched_count);
}

#if defined(ALT_SCHED_DEBUG) && defined(CONFIG_DEBUG_FS)
/*
 * Scheduler state dump, root-only at /sys/kernel/debug/sched/alt_state.
 *
 * This used to be printk'd from sched_rr_get_interval(2): any user could put
 * ~30 lines into the kernel log per call and take a grq bucket lock with IRQs
 * off while doing it. debugfs keeps it root-only and out of the log.
 */
static void alt_sched_levels_show(struct seq_file *m)
{
	int i;

	/*
	 * Lockless snapshot, so a level can be caught mid-update. A level whose
	 * bitmap bit disagrees with its mask for good, though, is exactly what
	 * wakeup placement cannot see, so flag it.
	 */
	for (i = 0; i < SCHED_LEVELS; i++) {
		const struct cpumask *mask = cpu_sched_prio_mask[i];
		bool bit = test_bit(i, cpu_sched_prio_bitmap);
		bool populated = !cpumask_empty(mask);

		if (!bit && !populated)
			continue;

		seq_printf(m, "level %2d (sched_prio %2d): %*pbl%s\n",
			   i, SCHED_LEVELS - 1 - i, cpumask_pr_args(mask),
			   bit == populated ? "" :
			   bit ? "  [bit set, mask empty]" : "  [MASK POPULATED, BIT CLEAR]");
	}
}

static void alt_sched_srq_show(struct seq_file *m, struct sched_run_queue *srq)
{
	int idx = find_first_bit(srq->bitmap, SCHED_QUEUE_BITS);

	seq_printf(m, "grq: nr_queued %d, bitmap %*pb, first bucket %d\n",
		   grq_nr_queued_sum(), SCHED_QUEUE_BITS, srq->bitmap, idx);

	if (SCHED_QUEUE_BITS != idx) {
		struct task_struct *oldest = NULL;
		char comm[TASK_COMM_LEN];
		unsigned long cpus = 0, flags;
		int sched_prio = 0, cpu = 0;
		pid_t pid = 0;

		/*
		 * The bucket's oldest task is the head of the consumer FIFO once
		 * drained, otherwise the tail of the still-undrained producer
		 * stack. Locking is needed -- an unlocked list_empty() /
		 * list_first_entry() pair could hand back the list head cast to a
		 * task_struct -- and every pick_next_task() may need this lock,
		 * so snapshot under it and format afterwards: once the lock is
		 * dropped @oldest may be picked, run and freed, so nothing below
		 * dereferences it.
		 */
		raw_spin_lock_irqsave(&srq->bucket[idx].lock, flags);

		if (!list_empty(&srq->bucket[idx].fifo)) {
			oldest = list_first_entry(&srq->bucket[idx].fifo,
						  struct task_struct, pq_fifo);
		} else {
			struct llist_node *entry = srq->arrivals[idx].head.first;

			if (entry) {
				while (entry->next)
					entry = entry->next;
				oldest = llist_entry(entry, struct task_struct, pq_node);
			}
		}

		if (oldest) {
			sched_prio = task_sched_prio(oldest);
			cpus = oldest->cpus_ptr->bits[0];
			cpu = task_cpu(oldest);
			pid = task_pid_nr(oldest);
			get_task_comm(comm, oldest);
		}

		raw_spin_unlock_irqrestore(&srq->bucket[idx].lock, flags);

		if (oldest)
			seq_printf(m, "  oldest queued: %s/%d sched_prio %d cpus[0] 0x%016lx last cpu %d\n",
				   comm, pid, sched_prio, cpus, cpu);
	}
}

static int alt_sched_state_show(struct seq_file *m, void *v)
{
	int cpu;

	seq_printf(m, "sched/alt: %s %s\n", ALT_SCHED_NAME, ALT_SCHED_VERSION);

	alt_sched_levels_show(m);
	alt_sched_srq_show(m, &grq);

	for_each_cpu(cpu, cpu_active_mask)
		seq_printf(m, "cpu%-3d prio %2d nr_pinned %u preempt_list %s\n",
			   cpu, READ_ONCE(cpu_prio(cpu)), cpu_rq(cpu)->nr_pinned,
			   is_preempt_list_empty(cpu) ? "empty" : "queued");

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(alt_sched_state);

/* After sched_init_debug(), a plain late_initcall, has created sched/. */
static int __init alt_sched_debugfs_init(void)
{
	struct dentry *dir = debugfs_lookup("sched", NULL);

	if (IS_ERR_OR_NULL(dir))
		return 0;

	debugfs_create_file("alt_state", 0400, dir, NULL, &alt_sched_state_fops);
	dput(dir);

	return 0;
}
late_initcall_sync(alt_sched_debugfs_init);
#endif /* ALT_SCHED_DEBUG */

/*
 * Timeslices below RESCHED_NS are considered as good as expired as there's no
 * point rescheduling when there's so little time left.
 *
 * Return: 1 on timeslice of @p is expired, 0 otherwise.
 */
static __always_inline int check_curr(struct task_struct *p, struct rq *rq)
{
	if (unlikely(rq->idle == p))
		return 0;

	update_curr(rq, p);

	if (p->time_slice < RESCHED_NS) {
		p->time_slice = sysctl_sched_base_slice;
		sched_task_renew(p, rq);

		/* Keep the reason for rotation after the slice has been reset. */
		if (unlikely(p->policy == SCHED_RR))
			rq->yielded = true;

		/*
		 * A SCHED_FIFO task used to be round-robined with its
		 * equal-priority peers here like any other: it is only
		 * expired by sched_yield(), which POSIX makes move it behind
		 * them.
		 */
		return task_timesliced(p) || rq->yielded;
	}

	return 0;
}

static __always_inline bool preempt_task_can_run_on(struct task_struct *p, const int cpu)
{
	if (is_migration_disabled(p))
		return task_cpu(p) == cpu && cpu_online(cpu);

	return is_cpu_allowed(p, cpu);
}

static __always_inline void requeue_preempt_task(struct task_struct *p, const int cpu)
{
	WRITE_ONCE(p->wake_cpu, cpu);
	/*
	 * An invalid hotplug fallback stays in ingress until its affinity
	 * is repaired. It must never enter an eligible FIFO.
	 */
	queue_preempt_locked(cpu_rq(cpu), p, task_sched_prio(p));
}

/*
 * Runs in hardirq context on the kicked CPU, where current cannot change
 * underneath, so marking it needs no rq->lock -- precisely the lock the sender
 * could not take.
 */
static void kick_irq_work_fn(struct irq_work *work)
{
	/* A contended local kick and a GRQ kick can share this IRQ. */
	WRITE_ONCE(this_rq()->grq_kick, true);
	set_tsk_need_resched(current);
	set_preempt_need_resched();
}

static DEFINE_PER_CPU(struct irq_work, kick_irq_work) = IRQ_WORK_INIT_HARD(kick_irq_work_fn);

static noinline void kick_preempt_cpu(int cpu, bool global)
{
	struct rq *rq = cpu_rq(cpu);

	/* A kick always requests a pick, which refreshes tick dependencies. */
	lockdep_assert_irqs_disabled();
	if (likely(raw_spin_trylock(&rq->lock))) {
		if (cpu_online(cpu) || cpu == smp_processor_id()) {
			if (global)
				resched_grq(rq);
			else
				resched_curr(rq);
		}
		raw_spin_unlock(&rq->lock);
	} else if (cpu_online(cpu)) {
		/*
		 * The holder may be @cpu itself in __schedule(), or anybody
		 * placing work there. wake_up_nohz_cpu(), the old fallback,
		 * only marks @cpu's idle task, so a busy @cpu was never
		 * interrupted and the task this kick was for waited for its
		 * next natural reschedule -- a slice, or for as long as a
		 * shielding task ran. Mark whatever runs there when the kick
		 * lands; a kick already in flight to @cpu covers this one.
		 */
		irq_work_queue_on(per_cpu_ptr(&kick_irq_work, cpu), cpu);
	}
}

static __always_inline void move_preempt_task(struct task_struct *p, const int cpu)
{
	if (!is_migration_disabled(p) && task_cpu(p) != cpu)
		set_task_cpu(p, cpu);

	WRITE_ONCE(p->wake_cpu, cpu);
	llist_add(&p->pq_node, per_cpu_ptr(&preempt_list, cpu));
	kick_preempt_cpu(cpu, false);
}

static __always_inline int first_allowed_cpu(struct task_struct *p)
{
	int cpu;

	for_each_cpu(cpu, p->cpus_ptr)
		if (is_cpu_allowed(p, cpu))
			return cpu;

	return nr_cpu_ids;
}

/*
 * Only this CPU drains its ingress. With IRQs disabled the list is
 * stable except for remote prepends. Take pi_lock outside rq->lock
 * so select_fallback_rq() can install a replacement affinity.
 */
static void repair_local_affinity(void)
{
	struct llist_head *head = this_cpu_ptr(&preempt_list);
	int cpu = smp_processor_id();
	struct task_struct *p;

	lockdep_assert_irqs_disabled();
	llist_for_each_entry(p, READ_ONCE(head->first), pq_node) {
		guard(raw_spinlock)(&p->pi_lock);

		if (!is_migration_disabled(p) && !is_cpu_allowed(p, cpu))
			select_fallback_rq(cpu, p);
	}
}

static void repair_affinity_workfn(struct irq_work *work)
{
	if (llist_empty(this_cpu_ptr(&preempt_list)))
		return;

	repair_local_affinity();
	/* The destination might have returned without a mask change. */
	set_tsk_need_resched(current);
	set_preempt_need_resched();
}

static DEFINE_PER_CPU(struct irq_work, repair_affinity_work) =
	IRQ_WORK_INIT_HARD(repair_affinity_workfn);

/* A displaced handoff is movable. Invalid local waiters are handled below. */
static noinline void migrate_preempt_task(struct task_struct *p, const int cpu)
{
	const struct cpumask *allowed;
	struct rq *rq;
	int kick_cpu;

	WARN_ON_ONCE(!task_on_rq_preempt(p));
	WARN_ON_ONCE(READ_ONCE(p->__sched_prio) != -1);

	rq = __wakeup_rq_trylock(p, task_sched_prio(p), cpu, &kick_cpu);
	if (rq && !preempt_handoff_ok(p, rq)) {
		raw_spin_unlock(&rq->lock);
		rq = NULL;
	}

	if (rq) {
		preempt_list_add_locked(p, rq);
		raw_spin_unlock(&rq->lock);
		return;
	}

	allowed = requeue_mask(p);
	/* This is a requeue. Preserve both sleep state and RT head intent. */
	WRITE_ONCE(p->on_rq, TASK_ON_RQ_QUEUED);
	srq_enqueue(&grq, p);
	if (kick_cpu < nr_cpu_ids)
		kick_preempt_cpu(kick_cpu, true);
	notify_grq(p, allowed, cpu, NULL);
}

static noinline void migrate_disallowed_task(struct task_struct *p, int cpu)
{
	int dest;

	if (is_migration_disabled(p)) {
		dest = task_cpu(p);
		if (WARN_ON_ONCE(dest >= nr_cpu_ids || !cpu_online(dest)))
			dest = cpu;
		goto move;
	}
	if (p->nr_cpus_allowed > 1 && cpumask_intersects(p->cpus_ptr, cpu_active_mask)) {
		migrate_preempt_task(p, cpu);
		return;
	}
	dest = first_allowed_cpu(p);
	if (unlikely(dest >= nr_cpu_ids)) {
		/*
		 * The last destination may have gone offline while @p was
		 * on a different CPU's ingress. Its teardown won't see us.
		 * Keep @p visible until the local repair.
		 */
		llist_add(&p->pq_node, this_cpu_ptr(&preempt_list));
		irq_work_queue(this_cpu_ptr(&repair_affinity_work));
		return;
	}
move:
	if (dest == cpu)
		requeue_preempt_task(p, cpu);
	else
		move_preempt_task(p, dest);
}

/* CPU deactivation invalidates the eligibility of every resident. */
static noinline void local_flush(struct rq *rq)
{
	struct alt_local_queue *q = &rq->local;
	struct llist_head *head = per_cpu_ptr(&preempt_list, cpu_of(rq));
	int prio;

	for_each_set_bit(prio, q->bitmap, SCHED_QUEUE_BITS) {
		struct task_struct *p;

		while ((p = q->head[prio])) {
			local_dequeue(rq, p);
			llist_add(&p->pq_node, head);
		}
	}
}

/* A directed handoff wins a tie, followed by a retained RT turn. */
static inline bool prefer_handoff(const struct alt_local_queue *q,
				  const struct task_struct *p,
				  const struct task_struct *other)
{
	return p == q->yield_target ||
	       (other != q->yield_target && queued_before(p, other));
}

/*
 * Ingress is detached once. Pinned waiters become residents, while the
 * best movable handoff stays protected by this rq lock until we either
 * commit to it or re-place it. New arrivals will kick their destination.
 */
static struct task_struct *drain_preempt_list(struct rq *rq)
{
	struct llist_head *head = this_cpu_ptr(&preempt_list);
	struct task_struct *p, *n, *best = NULL;
	int cpu = cpu_of(rq), best_prio = SCHED_QUEUE_BITS;
	struct llist_node *nodes;

	if (llist_empty(head))
		return NULL;

	nodes = llist_del_all(head);
	if (nodes && nodes->next)
		nodes = llist_reverse_order(nodes);
	llist_for_each_entry_safe(p, n, nodes, pq_node) {
		int prio = task_sched_prio(p);

		p->pq_node.next = NULL;
		if (!preempt_task_can_run_on(p, cpu)) {
			if (unlikely(p == rq->local.yield_target))
				rq->local.yield_target = NULL;
			migrate_disallowed_task(p, cpu);
			continue;
		}
		if (p->nr_cpus_allowed == 1 || is_migration_disabled(p)) {
			local_enqueue(rq, p, prio);
			continue;
		}
		if (prio < best_prio ||
		    (prio == best_prio && prefer_handoff(&rq->local, p, best))) {
			best_prio = prio;
			swap(best, p);
			if (!p)
				continue;
		}
		if (unlikely(p == rq->local.yield_target))
			rq->local.yield_target = NULL;
		migrate_preempt_task(p, cpu);
	}
	return best;
}

static void preempt_task_run(struct rq *rq, struct task_struct *p)
{
	WARN_ON_ONCE(!task_on_rq_preempt(p) || p->__sched_prio != -1);
	if (p->local_prio >= 0)
		local_dequeue(rq, p);
	WRITE_ONCE(p->on_rq, TASK_ON_RQ_QUEUED);
	ASSERT_EXCLUSIVE_WRITER(p->on_rq);
	if (task_cpu(p) != cpu_of(rq))
		set_task_cpu(p, cpu_of(rq));
}

/*
 * Build the eligible remote set once, before locking the rank. A level
 * in retirement can have a clear summary bit despite a new member.
 * For a relay, check any such CPUs that cannot rely on a periodic tick.
 */
static bool srq_remote_candidates(struct cpumask *spares, int cpu, int rank, bool relay)
{
	int level = SCHED_IDLE_LEVEL + 1, limit = SCHED_LEVELS - 1 - rank;
	const struct cpumask *check = NULL;
	int i;

	cpumask_copy(spares, sched_idle_mask);
	for_each_set_bit_from(level, cpu_sched_prio_bitmap, limit)
		cpumask_or(spares, spares, cpu_sched_prio_mask[level]);
	if (relay) {
		if (rank < MIN_SCHED_NORMAL_PRIO)
			check = cpu_active_mask;
#ifdef CONFIG_NO_HZ_FULL
		else if (tick_nohz_full_enabled())
			check = tick_nohz_full_mask;
#endif
		if (check) {
			for_each_cpu_andnot(i, check, spares)
				if (cpu_active(i) && READ_ONCE(cpu_prio(i)) > rank)
					__cpumask_set_cpu(i, spares);
		}
	}
	__cpumask_clear_cpu(cpu, spares);
	return !cpumask_empty(spares);
}

static int srq_remote_target(const struct cpumask *allowed, int cpu, int limit)
{
	int level = SCHED_IDLE_LEVEL + 1, i, rank = SCHED_LEVELS - 1 - limit;

	/* The generic idle mask covers all six topology levels. */
	for_each_cpu_and(i, allowed, sched_idle_mask)
		if (i != cpu && cpu_active(i) && READ_ONCE(cpu_prio(i)) == IDLE_TASK_SCHED_PRIO)
			return i;
	if (level < limit)
		for_each_set_bit_from(level, cpu_sched_prio_bitmap, limit)
			for_each_cpu_and(i, allowed, cpu_sched_prio_mask[level])
				if (i != cpu && cpu_active(i) && READ_ONCE(cpu_prio(i)) > rank)
					return i;

	/*
	 * Level retirement may transiently hide a lower FIFO or a CPU
	 * running without a tick. Both need an explicit notification.
	 */
	if (unlikely(rank < MIN_SCHED_NORMAL_PRIO)) {
		for_each_cpu(i, allowed)
			if (i != cpu && READ_ONCE(cpu_prio(i)) > rank && cpu_active(i))
				return i;
#ifdef CONFIG_NO_HZ_FULL
	} else if (tick_nohz_full_enabled()) {
		for_each_cpu_and(i, allowed, tick_nohz_full_mask)
			if (i != cpu && READ_ONCE(cpu_prio(i)) > rank && cpu_active(i))
				return i;
#endif
	}

	return nr_cpu_ids;
}

/*
 * A pick or tick check can miss a bucket between clear and reannouncement.
 * Removers are excluded by the bucket lock and producers only prepend.
 * Recheck the late arrivals themselves, including non-idle targets.
 */
void srq_notify_refill(struct sched_run_queue *srq, int idx)
{
	struct task_struct *p;
	int limit = SCHED_LEVELS - 1 - idx;

	lockdep_assert_held(&srq->bucket[idx].lock);
	/* Publish the restored bit before looking for a target. */
	smp_mb__after_atomic();
	llist_for_each_entry(p, READ_ONCE(srq->arrivals[idx].head.first), pq_node) {
		int cpu = srq_remote_target(&p->cpus_mask, -1, limit);

		if (cpu < nr_cpu_ids)
			kick_preempt_cpu(cpu, true);
		update_queued_task_tick_dependency(p, &p->cpus_mask);
	}
}

/*
 * After publishing idle we owe two independent answers. A remote kick
 * for an earlier task cannot rule out a later arrival runnable locally.
 * Once a target is known only test local eligibility in remaining buckets.
 * A displaced kick only needs the remote answer, including for waiters
 * excluded from this CPU by affinity when several requests coalesced.
 */
static bool wakeup_srq_task(int cpu, bool check_local)
{
	struct sched_run_queue *srq = cpu_srq(cpu);
	struct cpumask *spares = this_rq()->scratch_mask;
	int idx, kick_cpu = nr_cpu_ids;
	bool local = false;
	bool relay = !check_local || READ_ONCE(this_rq()->grq_kick);

	for_each_set_bit(idx, srq->bitmap, SCHED_QUEUE_BITS) {
		struct srq_bucket *bucket = &srq->bucket[idx];
		int limit = SCHED_LEVELS - 1 - idx;
		struct task_struct *p;
		bool remote, skip_local;

		remote = kick_cpu >= nr_cpu_ids &&
			 srq_remote_candidates(spares, cpu, idx, relay);
		/* A weaker rank cannot preempt a CPU the stronger one could not. */
		if (!check_local && !remote)
			break;
		/* An empty FIFO may still need to retire a late bitmap announcement. */
		if (!remote && !srq_may_run(srq, idx, cpu) && !list_empty(&bucket->fifo))
			continue;

		raw_spin_lock(&bucket->lock);
		if (!llist_empty(&srq->arrivals[idx].head))
			srq_bucket_refill(srq, idx);
		if (list_empty(&bucket->fifo)) {
			srq_bucket_bit_update(srq, idx);
			raw_spin_unlock(&bucket->lock);
			continue;
		}

		/* Refill may have invalidated exclusions. Check them under lock. */
		if (remote && bucket->has_misses)
			remote = cpumask_andnot(spares, spares, bucket->misses);
		skip_local = !check_local || local || !srq_may_run(srq, idx, cpu);
		if (!remote && skip_local) {
			raw_spin_unlock(&bucket->lock);
			continue;
		}
		list_for_each_entry(p, &bucket->fifo, pq_fifo) {
			if (!local && !skip_local && srq_task_allowed(p, cpu))
				local = true;
			if (remote && kick_cpu >= nr_cpu_ids &&
			    cpumask_intersects(spares, p->cpus_ptr)) {
				kick_cpu = srq_remote_target(&p->cpus_mask, cpu, limit);
				/* A transient rank mismatch cannot prove an exclusion. */
				if (kick_cpu >= nr_cpu_ids)
					remote = cpumask_andnot(spares, spares, p->cpus_ptr);
			}
			if ((local || skip_local) && (!remote || kick_cpu < nr_cpu_ids))
				break;
		}
		/* Only a complete walk proves every remaining CPU was excluded. */
		if (remote && kick_cpu >= nr_cpu_ids) {
			cpumask_or(bucket->misses, bucket->misses, spares);
			WRITE_ONCE(bucket->has_misses, true);
		}
		raw_spin_unlock(&bucket->lock);
		if ((!check_local && kick_cpu < nr_cpu_ids) ||
		    (local && ((!remote && !relay) || kick_cpu < nr_cpu_ids)))
			break;
	}
	if (kick_cpu < nr_cpu_ids)
		kick_preempt_cpu(kick_cpu, true);
	return local;
}

/*
 * Cache the last affinity rejection before an eligible waiter, even if
 * a local peer wins the tie. CPUs in one bitmap word share the boundary
 * under the bucket lock. A different boundary simply replaces the hint.
 * Appending never changes a prefix. Removing the boundary or inserting
 * at the head invalidates it. Affinity changes detach before modifying.
 */
static struct task_struct *srq_first_allowed(struct sched_run_queue *srq, int idx, int cpu,
					     const struct task_struct *peer)
{
	struct srq_bucket *bucket = &srq->bucket[idx];
	struct list_head *fifo = &bucket->fifo, *pos = fifo;
	struct task_struct *p;
	bool missed = bucket->has_misses && cpumask_test_cpu(cpu, bucket->misses);
	bool refilled = false;

	if (unlikely(missed))
		pos = fifo->prev;
	else if (bucket->skip && bucket->skip_word == BIT_WORD(cpu) &&
		 (bucket->skip_cpus & BIT_MASK(cpu)))
		pos = bucket->skip;

	for (;;) {
		if (pos->next == fifo) {
			if (refilled || llist_empty(&srq->arrivals[idx].head))
				break;
			if (!srq_bucket_refill(srq, idx))
				break;
			/* Refill already tested every new affinity for an old miss. */
			if (missed && cpumask_test_cpu(cpu, bucket->misses))
				return NULL;
			refilled = true;
		}
		p = list_entry(pos->next, struct task_struct, pq_fifo);
		/* A tie loss is never an affinity miss. RT is strictly ordered. */
		if (peer && idx < MIN_SCHED_NORMAL_PRIO && !queued_before(p, peer))
			return NULL;
		if (srq_task_allowed(p, cpu)) {
			if (pos != fifo && cpu_active(cpu) && !cpu_dying(cpu)) {
				if (bucket->skip != pos || bucket->skip_word != BIT_WORD(cpu)) {
					bucket->skip = pos;
					bucket->skip_word = BIT_WORD(cpu);
					bucket->skip_cpus = 0;
				}
				bucket->skip_cpus |= BIT_MASK(cpu);
			}
			if (peer && idx >= MIN_SCHED_NORMAL_PRIO && !queued_before(p, peer))
				return NULL;
			return p;
		}
		pos = pos->next;
	}
	if (pos != fifo && cpu_active(cpu) && !cpu_dying(cpu)) {
		__cpumask_set_cpu(cpu, bucket->misses);
		WRITE_ONCE(bucket->has_misses, true);
	}
	return NULL;
}

/*
 * Only ordinary peers can defer a contended pick to a service turn.
 * SCHED_IDLE never accrues that budget, so repeatedly skipping its
 * rank can starve a global waiter behind local work.
 */
static noinline struct task_struct *
pick_grq_from(struct rq *rq, int idx, int limit, bool rotate,
	      const struct task_struct *peer)
{
	struct sched_run_queue *srq = rq_srq(rq);
	int cpu = cpu_of(rq);

	for (; idx < limit; idx = srq_next_candidate(cpu, idx + 1, limit)) {
		raw_spinlock_t *lock = &srq->bucket[idx].lock;
		struct task_struct *p;
		bool migrated;

		if (!raw_spin_trylock(lock)) {
			if (!rotate && !rq->block &&
			    idx >= MIN_SCHED_NORMAL_PRIO && idx < USER_IDLE_SCHED_PRIO &&
			    idx >= task_sched_prio(rq->curr))
				break;
			raw_spin_lock(lock);
		}
		p = srq_first_allowed(srq, idx, cpu, idx == limit - 1 ? peer : NULL);
		if (!p) {
			srq_bucket_bit_update(srq, idx);
			raw_spin_unlock(lock);
			continue;
		}

		srq_fifo_del(&srq->bucket[idx], p);
		migrated = task_cpu(p) != cpu;
		if (migrated)
			srq_pick_set_cpu(p, cpu);
		WRITE_ONCE(p->__sched_prio, -1);
		srq_bucket_bit_update(srq, idx);
		raw_spin_unlock(lock);
		srq_count_dequeue();
		if (migrated)
			srq_pick_migrated(p);
		return p;
	}
	return NULL;
}

/* Avoid entering the locked picker at all on cached affinity misses. */
static __always_inline struct task_struct *
pick_grq(struct rq *rq, int first, int limit, bool rotate, const struct task_struct *peer)
{
	int idx = srq_next_candidate(cpu_of(rq), first, limit);

	return idx < limit ? pick_grq_from(rq, idx, limit, rotate, peer) : NULL;
}

/* Only used for a nonempty resident FIFO with no competing source. */
static __always_inline struct task_struct *pick_local_best(struct rq *rq, int limit)
{
	struct alt_local_queue *q = &rq->local;
	int prio = q->best;
	struct task_struct *p;

	if (prio >= limit)
		return NULL;

	/* Residents are already on this CPU. Only ingress can need a move. */
	p = local_first(q, prio);
	WARN_ON_ONCE(task_cpu(p) != cpu_of(rq) || p->local_prio != prio);
	local_dequeue(rq, p);
	WRITE_ONCE(p->on_rq, TASK_ON_RQ_QUEUED);
	ASSERT_EXCLUSIVE_WRITER(p->on_rq);
	return p;
}

/* Compare the first eligible waiter from each source at the same rank. */
static struct task_struct *pick_range(struct rq *rq, struct task_struct *incoming,
				      int first, int limit, bool rotate)
{
	struct alt_local_queue *q = &rq->local;
	struct task_struct *local = NULL, *global;
	int prio = limit, bound;

	if (q->nr) {
		prio = q->best < first ? sched_next_bit(q->bitmap, limit, first) :
					 min_t(int, q->best, limit);
		if (prio < limit)
			local = local_first(q, prio);
	}
	if (incoming) {
		int rank = task_sched_prio(incoming);

		if (rank >= first && rank < limit &&
		    (rank < prio || (rank == prio && prefer_handoff(q, incoming, local)))) {
			prio = rank;
			local = incoming;
		}
	}

	/* A directed yield wins ties, never a higher-priority contest. */
	bound = prio + (local && local != q->yield_target);
	if (bound > first) {
		global = pick_grq(rq, first, bound, rotate,
				  bound > prio ? local : NULL);
		if (global)
			return global;
	}
	if (local)
		preempt_task_run(rq, local);
	return local;
}

/*
 * Retain the eight-slice service budget across blocks and preemptions.
 * RT always wins. Only an ordinary selection spends the pending turn.
 */
#define BMQ_SERVICE_INTERVAL	8

static struct task_struct *pick_service(struct rq *rq, struct task_struct *incoming,
					int limit, bool *service)
{
	struct alt_local_queue *q = &rq->local;
	struct task_struct *next;
	int start = q->fair_cursor;

	next = pick_range(rq, incoming, 0, MIN_SCHED_NORMAL_PRIO, true);
	if (next)
		return next;

	next = pick_range(rq, incoming, start, USER_IDLE_SCHED_PRIO, true);
	if (!next && start != MIN_SCHED_NORMAL_PRIO)
		next = pick_range(rq, incoming, MIN_SCHED_NORMAL_PRIO, start, true);
	/* No ordinary waiter also ends the contention interval. */
	rq->fair_runtime = 0;
	if (next) {
		*service = true;
		q->fair_cursor = task_sched_prio(next) + 1;
		if (q->fair_cursor >= USER_IDLE_SCHED_PRIO)
			q->fair_cursor = MIN_SCHED_NORMAL_PRIO;
	} else if (limit > USER_IDLE_SCHED_PRIO) {
		/* Preserve the ordinary picker's user-idle fallback and rotation. */
		next = pick_range(rq, incoming, USER_IDLE_SCHED_PRIO, limit, false);
	}
	return next;
}

static struct task_struct *pick_next_task(int cpu, struct rq *rq, int expired, bool *service)
{
	struct alt_local_queue *q = &rq->local;
	struct task_struct *idle = rq->idle, *next, *incoming;
	bool blocked = rq->block, repicked = false, local_only;
	int rank = task_sched_prio(rq->curr);
	int limit = blocked ? IDLE_TASK_SCHED_PRIO : rank + expired;

repick:
	/* cpu_active clears before set_rq_offline() can acquire this lock. */
	if (unlikely(q->nr && (!cpu_active(cpu) || cpu_dying(cpu))))
		local_flush(rq);
	incoming = drain_preempt_list(rq);
	local_only = !incoming && !srq_has_work(rq_srq(rq));
	if (local_only && !q->nr) {
		rq->fair_runtime = 0;
		next = NULL;
	} else if (rq->fair_runtime >= (u64)BMQ_SERVICE_INTERVAL * sysctl_sched_base_slice &&
		   (blocked || (expired && rank >= MIN_SCHED_NORMAL_PRIO) || rq->curr == idle) &&
		   !q->yield_target) {
		next = pick_service(rq, incoming, limit, service);
	} else if (local_only) {
		next = pick_local_best(rq, limit);
	} else if (!incoming && !q->nr) {
		/* Only the GRQ can supply a task. Avoid a second bitmap test. */
		next = pick_grq(rq, 0, limit, false, NULL);
	} else {
		next = pick_range(rq, incoming, 0, limit, false);
	}
	if (unlikely(q->yield_target))
		q->yield_target = NULL;
	if (incoming && next != incoming)
		migrate_preempt_task(incoming, cpu);
	if (next)
		goto picked;

	next = blocked ? idle : rq->curr;

	/*
	 * Nothing here beats the current task, whose slice just ran out: if a
	 * better CPU for it is idle, let it go there -- switch to the idle
	 * task and finish_task() hands it over. See sched_cpu_promote_level().
	 */
	if (expired && next != idle && rq->online) {
		int level = sched_cpu_promote_level(rq, next);

		if (level >= 0) {
			rq->promote_level = level;
			next = idle;
		}
	}

	if (next == idle) {
		if (rq->online) {
			/*
			 * Publish the idle level before the last look at the grq
			 * -- this CPU's half of the handshake described at
			 * notify_grq(). Looking first and publishing
			 * afterwards, from __schedule(), let a concurrent
			 * enqueuer's post-enqueue scan miss this CPU while this
			 * check missed the task: the task stayed queued next to
			 * an idle CPU until some other CPU happened to schedule.
			 * If a task is re-picked below, __schedule() moves the
			 * level on again.
			 */
			update_sched_cpu_prio(cpu, IDLE_TASK_SCHED_PRIO);
			smp_mb__after_atomic();

			/*
			 * A promotion must not re-pick: anything found now would
			 * run ahead of the task being promoted, which may yet
			 * have to come back. finish_task_promote() takes this
			 * look at the grq instead, once that task is placed.
			 */
			if (rq->promote_level < 0 && srq_has_work(rq_srq(rq)) &&
			    wakeup_srq_task(cpu, true) && !repicked) {
				repicked = true;
				limit = SCHED_QUEUE_BITS;
				goto repick;
			}
		}

		schedstat_inc(rq->sched_goidle);
		/*printk(KERN_INFO "sched: choose_next_task(%d) idle %px\n", cpu, next);*/
		return idle;
	}
picked:
	/*printk(KERN_INFO "sched: choose_next_task(%d) next %px\n", cpu, next);*/
	return next;
}

/*
 * yield_to() for KVM's directed yield: a vCPU spinning on a lock -- a
 * pause-loop exit, the KVM_HC_SCHED_YIELD hypercall, a Hyper-V long spin
 * wait -- yields to a vCPU it may be waiting for, one that was preempted
 * and waits for a CPU, quite possibly holding that lock or next in line for
 * it. The old stub returned 0, so the spinner went back to spinning while
 * that vCPU queued.
 *
 * Mainline makes @p its runqueue's next pick and reschedules @p's CPU. The
 * grq has no per-CPU queue to put @p at the front of, so the caller hands
 * over its own CPU instead: @p moves to this CPU's preempt_list and the
 * caller yields as sched_yield() does. Only the turn changes hands, not
 * priority. The pick after the yield runs @p if @p is no worse than the
 * caller once the yield has deboosted it (the expiry admits equals) and no
 * worse than any eligible alternative. The picker checks this after
 * handoff because a higher GRQ bit can represent unrelated affinity.
 *
 * A grq task can always be moved (none is migration-disabled), and one
 * already on this CPU's preempt_list needs no move. One on another CPU's
 * list is left there: it is pinned, migration-disabled, or about to run
 * there (handed over, or resuming after a per-CPU kthread).
 *
 * Return: 1 if the caller has yielded, to @p unless something better came
 * first; 0 if not; -ESRCH if @p does not wait for a CPU and nothing else
 * does either -- mainline's "both runqueues hold one task", on which KVM
 * soon stops looking for another vCPU to yield to.
 */
int yield_to_task(struct task_struct *p)
{
	struct sched_run_queue *srq = cpu_srq(0);
	struct task_struct *curr = current;
	bool handoff = false;
	unsigned long flags;
	int cpu, idx, prio, ret = 0;
	struct rq *rq;

	/* With sched_yield() disabled there is no yield to hand over. */
	if (!READ_ONCE(sysctl_sched_yield_to) || !READ_ONCE(sched_yield_type) || p == curr)
		return 0;

	/*
	 * pi_lock keeps @p's affinity and priority stable and holds off its
	 * wakeups and the modify paths. A pick can still take it out of the
	 * grq meanwhile, which the bucket lock excludes; nothing but this
	 * CPU's own pick takes a task off this CPU's preempt_list, and this
	 * CPU is busy here with interrupts off.
	 */
	raw_spin_lock_irqsave(&p->pi_lock, flags);
	rq = this_rq();
	cpu = cpu_of(rq);
	prio = task_sched_prio(p);

	idx = READ_ONCE(p->__sched_prio);
	if (task_on_rq_queued(p) && !p->on_cpu && idx >= 0) {
		if (!is_cpu_allowed(p, cpu) || prio > task_sched_prio_yielded(curr))
			goto out;

		raw_spin_lock(&srq->bucket[idx].lock);
		handoff = srq_owns_task(p, idx) && !p->on_cpu &&
			  SRQ_DEQUEUE_TASK(srq, p, {
				WRITE_ONCE(p->on_rq, TASK_ON_RQ_MIGRATING);
			  });
		raw_spin_unlock(&srq->bucket[idx].lock);
		if (!handoff)
			goto out;
	} else if (task_on_rq_preempt(p) && READ_ONCE(p->wake_cpu) == cpu) {
		if (!preempt_task_can_run_on(p, cpu) || prio > task_sched_prio_yielded(curr))
			goto out;
	} else {
		if (!task_on_rq_preempt(p) && !srq_has_queued(cpu) &&
		    is_preempt_list_empty(cpu))
			ret = -ESRCH;
		goto out;
	}

	raw_spin_lock(&rq->lock);
	/* Yield first: the handoff publishes @p's level if it outranks. */
	yield_task(rq);
	if (handoff)
		preempt_list_add_locked(p, rq);
	rq->local.yield_target = p;
	schedstat_inc(rq->yld_count);
	raw_spin_unlock(&rq->lock);
	ret = 1;
out:
	raw_spin_unlock_irqrestore(&p->pi_lock, flags);

	if (ret > 0)
		schedule();

	return ret;
}

/*
 * Constants for the sched_mode argument of __schedule().
 *
 * Positive modes count as preemption for schedule_debug() and RCU.
 * A yield is a voluntary scheduling point, like SM_NONE.
 */
#define SM_YIELD		(-2)
#define SM_IDLE			(-1)
#define SM_NONE			0
#define SM_PREEMPT		1
#define SM_RTLOCK_WAIT		2

/*
 * Helper function for __schedule()
 *
 * If a task does not have signals pending, deactivate it
 * Otherwise marks the task's __state as RUNNING
 */
static bool try_to_block_task(struct rq *rq, struct task_struct *p,
			      unsigned long *task_state_p)
{
	unsigned long task_state = *task_state_p;
	if (signal_pending_state(task_state, p)) {
		WRITE_ONCE(p->__state, TASK_RUNNING);
		*task_state_p = TASK_RUNNING;
		return false;
	}
	/* Keep cache-hot peers on normal placement after substantial work. */
	if (IS_ENABLED(CONFIG_SCHED_HRTICK))
		p->sched_task_hot = rq->clock_task - rq->curr_arrival >= SYNC_WAKE_NS;
	p->sched_contributes_to_load =
		(task_state & TASK_UNINTERRUPTIBLE) &&
		!(task_state & TASK_NOLOAD) &&
		!(task_state & TASK_FROZEN);

	/*
	 * __schedule()			ttwu()
	 *   prev_state = prev->state;    if (p->on_rq && ...)
	 *   if (prev_state)		    goto out;
	 *     p->on_rq = 0;		  smp_acquire__after_ctrl_dep();
	 *				  p->state = TASK_WAKING
	 *
	 * Where __schedule() and ttwu() have matching control dependencies.
	 *
	 * After this, schedule() must not care about p->state any more.
	 */
	block_task(rq, p);
	return true;
}

/*
 * A waker can miss a CPU while its old rank is still advertised or
 * between levels. Publish the rank before checking the GRQ again, paired
 * with notify_queued_task(). No need to check equal ranks here. During
 * an ordinary service turn only RT work can preempt that decision.
 */
static __always_inline void publish_next_rank(struct rq *rq, int cpu,
					      struct task_struct *next, bool service)
{
	int prio = task_sched_prio(next);

	if (update_sched_cpu_prio(cpu, prio) && next != rq->idle) {
		/* Pair the rank publication with the producer's GRQ enqueue. */
		smp_mb__after_atomic();
		if (service)
			prio = min(prio, MIN_SCHED_NORMAL_PRIO);
		if (srq_has_below(cpu, prio))
			resched_curr(rq);
	}

	/*
	 * The rq lock serializes senders and IRQs are off here. The new
	 * rank must be visible before relaying, including on a no-switch
	 * pick. An ordinary idle entry already made this check.
	 */
	if (unlikely(READ_ONCE(rq->grq_kick))) {
		WRITE_ONCE(rq->grq_kick, false);
		if ((next != rq->idle || rq->promote_level >= 0 || !rq->online) &&
		    srq_has_work(rq_srq(rq)))
			wakeup_srq_task(cpu, false);
	}
}

/*
 * schedule() is the main scheduler function.
 *
 * The main means of driving the scheduler and thus entering this function are:
 *
 *   1. Explicit blocking: mutex, semaphore, waitqueue, etc.
 *
 *   2. TIF_NEED_RESCHED flag is checked on interrupt and userspace return
 *      paths. For example, see arch/x86/entry_64.S.
 *
 *      To drive preemption between tasks, the scheduler sets the flag in timer
 *      interrupt handler sched_tick().
 *
 *   3. Wakeups don't really cause entry into schedule(). They add a
 *      task to the run-queue and that's it.
 *
 *      Now, if the new task added to the run-queue preempts the current
 *      task, then the wakeup sets TIF_NEED_RESCHED and schedule() gets
 *      called on the nearest possible occasion:
 *
 *       - If the kernel is preemptible (CONFIG_PREEMPTION=y):
 *
 *         - in syscall or exception context, at the next outmost
 *           preempt_enable(). (this might be as soon as the wake_up()'s
 *           spin_unlock()!)
 *
 *         - in IRQ context, return from interrupt-handler to
 *           preemptible context
 *
 *       - If the kernel is not preemptible (CONFIG_PREEMPTION is not set)
 *         then at the next:
 *
 *          - cond_resched() call
 *          - explicit schedule() call
 *          - return from syscall or exception to user-space
 *          - return from interrupt-handler to user-space
 *
 * WARNING: must be called with preemption disabled!
 */
static void __sched notrace __schedule(int sched_mode)
{
	struct task_struct *prev, *next;
	/*
	 * On PREEMPT_RT kernel, SM_RTLOCK_WAIT is noted
	 * as a preemption by schedule_debug() and RCU.
	 */
	bool preempt = sched_mode > SM_NONE;
	bool is_switch = false, service = false;
	unsigned long *switch_count;
	unsigned long prev_state;
	struct rq *rq;
	int cpu, expired;

	/* Trace preemptions consistently with task switches */
	trace_sched_entry_tp(preempt);

	cpu = smp_processor_id();
	rq = cpu_rq(cpu);
	prev = rq->curr;
	rq->block = false;

	schedule_debug(prev, preempt);

	klp_sched_try_switch(prev);

	local_irq_disable();
	rcu_note_context_switch(preempt);

	/*
	 * Make sure that signal_pending_state()->signal_pending() below
	 * can't be reordered with __set_current_state(TASK_INTERRUPTIBLE)
	 * done by the caller to avoid the race with signal_wake_up():
	 *
	 * __set_current_state(@state)		signal_wake_up()
	 * schedule()				  set_tsk_thread_flag(p, TIF_SIGPENDING)
	 *					  wake_up_state(p, state)
	 *   LOCK rq->lock			    LOCK p->pi_state
	 *   smp_mb__after_spinlock()		    smp_mb__after_spinlock()
	 *     if (signal_pending_state())	    if (p->state & @state)
	 *
	 * Also, the membarrier system call requires a full memory barrier
	 * after coming from user-space, before storing to rq->curr; this
	 * barrier matches a full barrier in the proximity of the membarrier
	 * system call exit.
	 */
	raw_spin_lock(&rq->lock);
	smp_mb__after_spinlock();

	hrtick_schedule_enter(rq);

	update_rq_clock(rq);

	/* The yielding task and the picker share this rq lock acquisition. */
	if (sched_mode == SM_YIELD) {
		schedstat_inc(rq->yld_count);
		yield_task(rq);
	}

	switch_count = &prev->nivcsw;

	/* Task state changes only considers SM_PREEMPT as preemption */
	preempt = sched_mode == SM_PREEMPT;

	/*
	 * We must load prev->state once (task_struct::state is volatile), such
	 * that we form a control dependency vs deactivate_task() below.
	 */
	prev_state = READ_ONCE(prev->__state);
	if (sched_mode == SM_IDLE) {
		if (!srq_has_work(rq_srq(rq)) && is_preempt_list_empty(cpu)) {
			next = prev;
			goto picked;
		}
	} else if (!preempt && prev_state) {
		rq->block = try_to_block_task(rq, prev, &prev_state);
		switch_count = &prev->nvcsw;
	}

	expired = check_curr(rq->curr, rq);
	/*
	 * After check_curr(): its update_curr() rewrites prev->last_ran, which
	 * the policy may reuse as the sleep stamp of a blocked task.
	 */
	if (rq->block)
		sched_task_sleep(prev, rq);
	next = pick_next_task(cpu, rq, expired, &service);
picked:
	clear_tsk_need_resched(prev);
	clear_preempt_need_resched();
	rq->last_seen_need_resched_ns = 0;

	is_switch = prev != next;
	if (likely(is_switch)) {
		/*
		 * Only an actual switch needs a temporary affinity. Publish it
		 * under the lock used by affine_move_task() before letting a
		 * waker or picker place @prev. A tracepoint inside this lock
		 * can then enter and leave migrate_disable() without nesting it.
		 */
		if (unlikely(is_migration_disabled(prev)) &&
		    prev->cpus_ptr == &prev->cpus_mask)
			WRITE_ONCE(prev->cpus_ptr, cpumask_of(cpu));

		if (unlikely(next->pq_rt_head))
			next->pq_rt_head = false;
		next->last_ran = rq->clock_task;
		rq->curr_arrival = rq->clock_task;

		/*printk(KERN_INFO "sched: %px -> %px\n", prev, next);*/
		rq->nr_switches++;
		if (prev == rq->idle || next == rq->idle) {
			rq_load_update(rq, next != rq->idle);
			if (IS_ENABLED(CONFIG_CPU_FREQ_GOV_SCHEDUTIL) &&
			    READ_ONCE(rq->sugov_active)) {
				if (prev == rq->idle)
					sugov_update_busy(rq->clock);
				else
					sugov_update_idle(rq->clock);
			}
		}
		/*
		 * RCU users of rcu_dereference(rq->curr) may not see
		 * changes to task_struct made by pick_next_task().
		 */
		RCU_INIT_POINTER(rq->curr, next);
		/*
		 * The membarrier system call requires each architecture
		 * to have a full memory barrier after updating
		 * rq->curr, before returning to user-space.
		 *
		 * Here are the schemes providing that barrier on the
		 * various architectures:
		 * - mm ? switch_mm() : mmdrop() for x86, s390, sparc, PowerPC,
		 *   RISC-V.  switch_mm() relies on membarrier_arch_switch_mm()
		 *   on PowerPC and on RISC-V.
		 * - finish_lock_switch() for weakly-ordered
		 *   architectures where spin_unlock is a full barrier,
		 * - switch_to() for arm64 (weakly-ordered, spin_unlock
		 *   is a RELEASE barrier),
		 *
		 * The barrier matches a full barrier in the proximity of
		 * the membarrier system call entry.
		 *
		 * On RISC-V, this barrier pairing is also needed for the
		 * SYNC_CORE command when switching between processes, cf.
		 * the inline comments in membarrier_arch_switch_mm().
		 */
		++*switch_count;

		trace_sched_switch(preempt, prev, next, prev_state);

		hrtick_rr_update(cpu, prev->policy == SCHED_RR, next->policy == SCHED_RR);
		publish_next_rank(rq, cpu, next, service);
		if (unlikely(prev->policy == SCHED_RR) || tick_nohz_full_cpu(cpu))
			leave_rank(rq, task_sched_prio(prev), prev->policy == SCHED_RR, next);

		/* Also unlocks the rq: */
		rq = context_switch(rq, prev, next);

		cpu = cpu_of(rq);
	} else {
		/*
		 * Not only after a slice renewal: a waker may have raised the
		 * level for a task it handed over (preempt_list_add_locked())
		 * that was then re-placed instead of picked. The idle task's
		 * level is published by pick_next_task()'s idle-entry
		 * handshake, never here.
		 */
		rq->yielded = false;
		publish_next_rank(rq, cpu, next, service);
		/* A switch updates this in finish_task(), after requeueing prev. */
		sched_update_tick_dependency(rq);
		__balance_callbacks(rq);
		hrtick_schedule_exit(rq);
		raw_spin_unlock_irq(&rq->lock);
	}
	trace_sched_exit_tp(is_switch);
}

void __noreturn do_task_dead(void)
{
	/* Causes final put_task_struct in finish_task_switch(): */
	set_special_state(TASK_DEAD);

	/* Tell freezer to ignore us: */
	current->flags |= PF_NOFREEZE;

	__schedule(SM_NONE);
	BUG();

	/* Avoid "noreturn function does return" - but don't continue if BUG() is a NOP: */
	for (;;)
		cpu_relax();
}

static inline void sched_submit_work(struct task_struct *tsk)
{
	static DEFINE_WAIT_OVERRIDE_MAP(sched_map, LD_WAIT_CONFIG);
	unsigned int task_flags;

	/*
	 * Establish LD_WAIT_CONFIG context to ensure none of the code called
	 * will use a blocking primitive -- which would lead to recursion.
	 */
	lock_map_acquire_try(&sched_map);

	task_flags = tsk->flags;
	/*
	 * If a worker goes to sleep, notify and ask workqueue whether it
	 * wants to wake up a task to maintain concurrency.
	 */
	if (task_flags & PF_WQ_WORKER)
		wq_worker_sleeping(tsk);
	else if (task_flags & PF_IO_WORKER)
		io_wq_worker_sleeping(tsk);

	/*
	 * spinlock and rwlock must not flush block requests.  This will
	 * deadlock if the callback attempts to acquire a lock which is
	 * already acquired.
	 */
	WARN_ON_ONCE(current->__state & TASK_RTLOCK_WAIT);

	/*
	 * If we are going to sleep and we have plugged IO queued,
	 * make sure to submit it to avoid deadlocks.
	 */
	blk_flush_plug(tsk->plug, true);

	lock_map_release(&sched_map);
}

static void sched_update_worker(struct task_struct *tsk)
{
	if (tsk->flags & (PF_WQ_WORKER | PF_IO_WORKER)) {
		if (tsk->flags & PF_WQ_WORKER)
			wq_worker_running(tsk);
		else
			io_wq_worker_running(tsk);
	}
}

static __always_inline void __schedule_loop(int sched_mode)
{
	do {
		preempt_disable();
		__schedule(sched_mode);
		sched_preempt_enable_no_resched();
		/* A reschedule on return must not forfeit a second slice. */
		if (sched_mode == SM_YIELD)
			sched_mode = SM_NONE;
	} while (need_resched());
}

static __always_inline void schedule_common(int mode)
{
	struct task_struct *tsk = current;

#ifdef CONFIG_RT_MUTEXES
	lockdep_assert(!tsk->sched_rt_mutex);
#endif

	if (!task_is_running(tsk))
		sched_submit_work(tsk);
	__schedule_loop(mode);
	sched_update_worker(tsk);
}

asmlinkage __visible void __sched schedule(void)
{
	schedule_common(SM_NONE);
}
EXPORT_SYMBOL(schedule);

void __sched do_sched_yield(void)
{
	schedule_common(SM_YIELD);
}

/*
 * synchronize_rcu_tasks() makes sure that no task is stuck in preempted
 * state (have scheduled out non-voluntarily) by making sure that all
 * tasks have either left the run queue or have gone into user space.
 * As idle tasks do not do either, they must not ever be preempted
 * (schedule out non-voluntarily).
 *
 * schedule_idle() is similar to schedule_preempt_disable() except that it
 * never enables preemption because it does not call sched_submit_work().
 */
void __sched schedule_idle(void)
{
	/*
	 * As this skips calling sched_submit_work(), which the idle task does
	 * regardless because that function is a NOP when the task is in a
	 * TASK_RUNNING state, make sure this isn't used someplace that the
	 * current task can be in any other state. Note, idle is always in the
	 * TASK_RUNNING state.
	 */
	WARN_ON_ONCE(current->__state);
	do {
		__schedule(SM_IDLE);
	} while (need_resched());
}

#if defined(CONFIG_CONTEXT_TRACKING_USER) && !defined(CONFIG_HAVE_CONTEXT_TRACKING_USER_OFFSTACK)
asmlinkage __visible void __sched schedule_user(void)
{
	/*
	 * If we come here after a random call to set_need_resched(),
	 * or we have been woken up remotely but the IPI has not yet arrived,
	 * we haven't yet exited the RCU idle mode. Do it here manually until
	 * we find a better solution.
	 *
	 * NB: There are buggy callers of this function.  Ideally we
	 * should warn if prev_state != CT_STATE_USER, but that will trigger
	 * too frequently to make sense yet.
	 */
	enum ctx_state prev_state = exception_enter();
	schedule();
	exception_exit(prev_state);
}
#endif

/**
 * schedule_preempt_disabled - called with preemption disabled
 *
 * Returns with preemption disabled. Note: preempt_count must be 1
 */
void __sched schedule_preempt_disabled(void)
{
	sched_preempt_enable_no_resched();
	schedule();
	preempt_disable();
}

#ifdef CONFIG_PREEMPT_RT
void __sched notrace schedule_rtlock(void)
{
	__schedule_loop(SM_RTLOCK_WAIT);
}
NOKPROBE_SYMBOL(schedule_rtlock);
#endif

static void __sched notrace preempt_schedule_common(void)
{
	do {
		/*
		 * Because the function tracer can trace preempt_count_sub()
		 * and it also uses preempt_enable/disable_notrace(), if
		 * NEED_RESCHED is set, the preempt_enable_notrace() called
		 * by the function tracer will call this function again and
		 * cause infinite recursion.
		 *
		 * Preemption must be disabled here before the function
		 * tracer can trace. Break up preempt_disable() into two
		 * calls. One to disable preemption without fear of being
		 * traced. The other to still record the preemption latency,
		 * which can also be traced by the function tracer.
		 */
		preempt_disable_notrace();
		preempt_latency_start(1);
		__schedule(SM_PREEMPT);
		preempt_latency_stop(1);
		preempt_enable_no_resched_notrace();

		/*
		 * Check again in case we missed a preemption opportunity
		 * between schedule and now.
		 */
	} while (need_resched());
}

#ifdef CONFIG_PREEMPTION
/*
 * This is the entry point to schedule() from in-kernel preemption
 * off of preempt_enable.
 */
asmlinkage __visible void __sched notrace preempt_schedule(void)
{
	/*
	 * If there is a non-zero preempt_count or interrupts are disabled,
	 * we do not want to preempt the current task. Just return..
	 */
	if (likely(!preemptible()))
		return;

	preempt_schedule_common();
}
NOKPROBE_SYMBOL(preempt_schedule);
EXPORT_SYMBOL(preempt_schedule);

#ifdef CONFIG_PREEMPT_DYNAMIC
# ifdef CONFIG_HAVE_PREEMPT_DYNAMIC_CALL
#  ifndef preempt_schedule_dynamic_enabled
#   define preempt_schedule_dynamic_enabled	preempt_schedule
#   define preempt_schedule_dynamic_disabled	NULL
#  endif
DEFINE_STATIC_CALL(preempt_schedule, preempt_schedule_dynamic_enabled);
EXPORT_STATIC_CALL_TRAMP(preempt_schedule);
# elif defined(CONFIG_HAVE_PREEMPT_DYNAMIC_KEY)
static DEFINE_STATIC_KEY_TRUE(sk_dynamic_preempt_schedule);
void __sched notrace dynamic_preempt_schedule(void)
{
	if (!static_branch_unlikely(&sk_dynamic_preempt_schedule))
		return;
	preempt_schedule();
}
NOKPROBE_SYMBOL(dynamic_preempt_schedule);
EXPORT_SYMBOL(dynamic_preempt_schedule);
# endif
#endif /* CONFIG_PREEMPT_DYNAMIC */

/**
 * preempt_schedule_notrace - preempt_schedule called by tracing
 *
 * The tracing infrastructure uses preempt_enable_notrace to prevent
 * recursion and tracing preempt enabling caused by the tracing
 * infrastructure itself. But as tracing can happen in areas coming
 * from userspace or just about to enter userspace, a preempt enable
 * can occur before user_exit() is called. This will cause the scheduler
 * to be called when the system is still in usermode.
 *
 * To prevent this, the preempt_enable_notrace will use this function
 * instead of preempt_schedule() to exit user context if needed before
 * calling the scheduler.
 */
asmlinkage __visible void __sched notrace preempt_schedule_notrace(void)
{
	enum ctx_state prev_ctx;

	if (likely(!preemptible()))
		return;

	do {
		/*
		 * Because the function tracer can trace preempt_count_sub()
		 * and it also uses preempt_enable/disable_notrace(), if
		 * NEED_RESCHED is set, the preempt_enable_notrace() called
		 * by the function tracer will call this function again and
		 * cause infinite recursion.
		 *
		 * Preemption must be disabled here before the function
		 * tracer can trace. Break up preempt_disable() into two
		 * calls. One to disable preemption without fear of being
		 * traced. The other to still record the preemption latency,
		 * which can also be traced by the function tracer.
		 */
		preempt_disable_notrace();
		preempt_latency_start(1);
		/*
		 * Needs preempt disabled in case user_exit() is traced
		 * and the tracer calls preempt_enable_notrace() causing
		 * an infinite recursion.
		 */
		prev_ctx = exception_enter();
		__schedule(SM_PREEMPT);
		exception_exit(prev_ctx);

		preempt_latency_stop(1);
		preempt_enable_no_resched_notrace();
	} while (need_resched());
}
EXPORT_SYMBOL_GPL(preempt_schedule_notrace);

#ifdef CONFIG_PREEMPT_DYNAMIC
# ifdef CONFIG_HAVE_PREEMPT_DYNAMIC_CALL
#  ifndef preempt_schedule_notrace_dynamic_enabled
#   define preempt_schedule_notrace_dynamic_enabled	preempt_schedule_notrace
#   define preempt_schedule_notrace_dynamic_disabled	NULL
#  endif
DEFINE_STATIC_CALL(preempt_schedule_notrace, preempt_schedule_notrace_dynamic_enabled);
EXPORT_STATIC_CALL_TRAMP(preempt_schedule_notrace);
# elif defined(CONFIG_HAVE_PREEMPT_DYNAMIC_KEY)
static DEFINE_STATIC_KEY_TRUE(sk_dynamic_preempt_schedule_notrace);
void __sched notrace dynamic_preempt_schedule_notrace(void)
{
	if (!static_branch_unlikely(&sk_dynamic_preempt_schedule_notrace))
		return;
	preempt_schedule_notrace();
}
NOKPROBE_SYMBOL(dynamic_preempt_schedule_notrace);
EXPORT_SYMBOL(dynamic_preempt_schedule_notrace);
# endif
#endif /* CONFIG_PREEMPT_DYNAMIC */

#endif /* CONFIG_PREEMPTION */

/*
 * This is the entry point to schedule() from kernel preemption
 * off of IRQ context.
 * Note, that this is called and return with IRQs disabled. This will
 * protect us against recursive calling from IRQ contexts.
 */
asmlinkage __visible void __sched preempt_schedule_irq(void)
{
	enum ctx_state prev_state;

	/* Catch callers which need to be fixed */
	BUG_ON(preempt_count() || !irqs_disabled());

	prev_state = exception_enter();

	do {
		preempt_disable();
		local_irq_enable();
		__schedule(SM_PREEMPT);
		local_irq_disable();
		sched_preempt_enable_no_resched();
	} while (need_resched());

	exception_exit(prev_state);
}

int default_wake_function(wait_queue_entry_t *curr, unsigned mode, int wake_flags,
			  void *key)
{
	WARN_ON_ONCE(wake_flags & ~(WF_SYNC|WF_CURRENT_CPU));
	return try_to_wake_up(curr->private, mode, wake_flags);
}
EXPORT_SYMBOL(default_wake_function);

#ifdef CONFIG_RT_MUTEXES

/*
 * Would be more useful with typeof()/auto_type but they don't mix with
 * bit-fields. Since it's a local thing, use int. Keep the generic sounding
 * name such that if someone were to implement this function we get to compare
 * notes.
 */
#define fetch_and_set(x, v) ({ int _x = (x); (x) = (v); _x; })

void rt_mutex_pre_schedule(void)
{
	lockdep_assert(!fetch_and_set(current->sched_rt_mutex, 1));
	sched_submit_work(current);
}

/*
 * Used within the futex syscall context, skips sched_submit_work() because none
 * its work will be done. Asserts ensure that it is indeed the case.
 */
void rt_mutex_futex_pre_schedule(void)
{
	lockdep_assert(!(current->flags & (PF_WQ_WORKER | PF_IO_WORKER)));
	lockdep_assert(!current->plug);
	lockdep_assert(!fetch_and_set(current->sched_rt_mutex, 1));
}

void rt_mutex_schedule(void)
{
	lockdep_assert(current->sched_rt_mutex);
	__schedule_loop(SM_NONE);
}

void rt_mutex_post_schedule(void)
{
	sched_update_worker(current);
	lockdep_assert(fetch_and_set(current->sched_rt_mutex, 0));
}

void rt_mutex_futex_post_schedule(void)
{
	lockdep_assert(fetch_and_set(current->sched_rt_mutex, 0));
}

/*
 * rt_mutex_setprio - set the current priority of a task
 * @p: task to boost
 * @pi_task: donor task
 *
 * This function changes the 'effective' priority of a task. It does
 * not touch ->normal_prio like __setscheduler().
 *
 * Used by the rt_mutex code to implement priority inheritance
 * logic. Call site only calls if the priority of the task changed.
 */
void rt_mutex_setprio(struct task_struct *p, struct task_struct *pi_task)
{
	int prio, queue_flag = DEQUEUE_SAVE | DEQUEUE_MOVE | DEQUEUE_NOCLOCK;
	struct rq *rq;
	struct rq_flags rf;

	/* XXX used to be waiter->prio, not waiter->task->prio */
	prio = __rt_effective_prio(pi_task, p->normal_prio);

	/*
	 * If nothing changed; bail early.
	 */
	if (prio == p->prio) {
		if (p->pi_top_task != pi_task) {
			/* Changing only the donor must preserve the waiter's turn. */
			__task_rq_lock(p, &rf);
			p->pi_top_task = pi_task;
			__task_rq_unlock(p, &rf);
		}
		return;
	}

	rq = __task_modify_lock(p, &rf);
	/*
	 * Set under pi_lock && rq->lock, such that the value can be used under
	 * either lock.
	 *
	 * Note that there is loads of tricky to make this pointer cache work
	 * right. rt_mutex_slowunlock()+rt_mutex_postunlock() work together to
	 * ensure a task is de-boosted (pi_task is set to NULL) before the
	 * task is allowed to run again (and can exit). This ensures the pointer
	 * points to a blocked task -- which guarantees the task is present.
	 */
	p->pi_top_task = pi_task;

	if (unlikely(p == rq->idle)) {
		WARN_ON(p != rq->curr);
		WARN_ON(p->pi_blocked_on);
		goto out_unlock;
	}

	trace_sched_pi_setprio(p, pi_task);

	scoped_guard (sched_change, p, queue_flag) {
		/* Match an explicit priority drop when a PI boost ends. */
		if (rt_prio(prio) && p->prio < prio)
			scope->flags |= ENQUEUE_HEAD;
		p->prio = prio;
	}

out_unlock:
	/* Caller holds task_struct::pi_lock, IRQs are still disabled */

	__balance_callbacks(rq);
	__task_modify_unlock(p, &rf);
}
#endif /* CONFIG_RT_MUTEXES */

#if !defined(CONFIG_PREEMPTION) || defined(CONFIG_PREEMPT_DYNAMIC)
int __sched __cond_resched(void)
{
	if (should_resched(0) && !irqs_disabled()) {
		preempt_schedule_common();
		return 1;
	}
	/*
	 * In PREEMPT_RCU kernels, ->rcu_read_lock_nesting tells the tick
	 * whether the current CPU is in an RCU read-side critical section,
	 * so the tick can report quiescent states even for CPUs looping
	 * in kernel context.  In contrast, in non-preemptible kernels,
	 * RCU readers leave no in-memory hints, which means that CPU-bound
	 * processes executing in kernel context might never report an
	 * RCU quiescent state.  Therefore, the following code causes
	 * cond_resched() to report a quiescent state, but only when RCU
	 * is in urgent need of one.
	 * A third case, preemptible, but non-PREEMPT_RCU provides for
	 * urgently needed quiescent states via rcu_flavor_sched_clock_irq().
	 */
#ifndef CONFIG_PREEMPT_RCU
	rcu_all_qs();
#endif
	return 0;
}
EXPORT_SYMBOL(__cond_resched);
#endif

#ifdef CONFIG_PREEMPT_DYNAMIC
# ifdef CONFIG_HAVE_PREEMPT_DYNAMIC_CALL
#  define cond_resched_dynamic_enabled	__cond_resched
#  define cond_resched_dynamic_disabled	((void *)&__static_call_return0)
DEFINE_STATIC_CALL_RET0(cond_resched, __cond_resched);
EXPORT_STATIC_CALL_TRAMP(cond_resched);

#  define might_resched_dynamic_enabled		__cond_resched
#  define might_resched_dynamic_disabled	((void *)&__static_call_return0)
DEFINE_STATIC_CALL_RET0(might_resched, __cond_resched);
EXPORT_STATIC_CALL_TRAMP(might_resched);
# elif defined(CONFIG_HAVE_PREEMPT_DYNAMIC_KEY)
static DEFINE_STATIC_KEY_FALSE(sk_dynamic_cond_resched);
int __sched dynamic_cond_resched(void)
{
	if (!static_branch_unlikely(&sk_dynamic_cond_resched))
		return 0;
	return __cond_resched();
}
EXPORT_SYMBOL(dynamic_cond_resched);

static DEFINE_STATIC_KEY_FALSE(sk_dynamic_might_resched);
int __sched dynamic_might_resched(void)
{
	if (!static_branch_unlikely(&sk_dynamic_might_resched))
		return 0;
	return __cond_resched();
}
EXPORT_SYMBOL(dynamic_might_resched);
# endif
#endif /* CONFIG_PREEMPT_DYNAMIC */

/*
 * __cond_resched_lock() - if a reschedule is pending, drop the given lock,
 * call schedule, and on return reacquire the lock.
 *
 * This works OK both with and without CONFIG_PREEMPTION.  We do strange low-level
 * operations here to prevent schedule() from being called twice (once via
 * spin_unlock(), once by hand).
 */
int __cond_resched_lock(spinlock_t *lock)
{
	int resched = should_resched(PREEMPT_LOCK_OFFSET);
	int ret = 0;

	lockdep_assert_held(lock);

	if (spin_needbreak(lock) || resched) {
		spin_unlock(lock);
		if (!_cond_resched())
			cpu_relax();
		ret = 1;
		spin_lock(lock);
	}
	return ret;
}
EXPORT_SYMBOL(__cond_resched_lock);

int __cond_resched_rwlock_read(rwlock_t *lock)
{
	int resched = should_resched(PREEMPT_LOCK_OFFSET);
	int ret = 0;

	lockdep_assert_held_read(lock);

	if (rwlock_needbreak(lock) || resched) {
		read_unlock(lock);
		if (!_cond_resched())
			cpu_relax();
		ret = 1;
		read_lock(lock);
	}
	return ret;
}
EXPORT_SYMBOL(__cond_resched_rwlock_read);

int __cond_resched_rwlock_write(rwlock_t *lock)
{
	int resched = should_resched(PREEMPT_LOCK_OFFSET);
	int ret = 0;

	lockdep_assert_held_write(lock);

	if (rwlock_needbreak(lock) || resched) {
		write_unlock(lock);
		if (!_cond_resched())
			cpu_relax();
		ret = 1;
		write_lock(lock);
	}
	return ret;
}
EXPORT_SYMBOL(__cond_resched_rwlock_write);

#ifdef CONFIG_PREEMPT_DYNAMIC

# ifdef CONFIG_GENERIC_ENTRY
#  include <linux/entry-common.h>
# endif

/*
 * SC:cond_resched
 * SC:might_resched
 * SC:preempt_schedule
 * SC:preempt_schedule_notrace
 * SC:irqentry_exit_cond_resched
 *
 *
 * NONE:
 *   cond_resched               <- __cond_resched
 *   might_resched              <- RET0
 *   preempt_schedule           <- NOP
 *   preempt_schedule_notrace   <- NOP
 *   irqentry_exit_cond_resched <- NOP
 *   dynamic_preempt_lazy       <- false
 *
 * VOLUNTARY:
 *   cond_resched               <- __cond_resched
 *   might_resched              <- __cond_resched
 *   preempt_schedule           <- NOP
 *   preempt_schedule_notrace   <- NOP
 *   irqentry_exit_cond_resched <- NOP
 *   dynamic_preempt_lazy       <- false
 *
 * FULL:
 *   cond_resched               <- RET0
 *   might_resched              <- RET0
 *   preempt_schedule           <- preempt_schedule
 *   preempt_schedule_notrace   <- preempt_schedule_notrace
 *   irqentry_exit_cond_resched <- irqentry_exit_cond_resched
 *   dynamic_preempt_lazy       <- false
 *
 * LAZY:
 *   cond_resched               <- RET0
 *   might_resched              <- RET0
 *   preempt_schedule           <- preempt_schedule
 *   preempt_schedule_notrace   <- preempt_schedule_notrace
 *   irqentry_exit_cond_resched <- irqentry_exit_cond_resched
 *   dynamic_preempt_lazy       <- true
 */

enum {
	preempt_dynamic_undefined = -1,
	preempt_dynamic_none,
	preempt_dynamic_voluntary,
	preempt_dynamic_full,
	preempt_dynamic_lazy,
};

int preempt_dynamic_mode = preempt_dynamic_undefined;

int sched_dynamic_mode(const char *str)
{
# if !(defined(CONFIG_PREEMPT_RT) || defined(CONFIG_ARCH_HAS_PREEMPT_LAZY))
	if (!strcmp(str, "none"))
		return preempt_dynamic_none;

	if (!strcmp(str, "voluntary"))
		return preempt_dynamic_voluntary;
# endif

	if (!strcmp(str, "full"))
		return preempt_dynamic_full;

# ifdef CONFIG_ARCH_HAS_PREEMPT_LAZY
	if (!strcmp(str, "lazy"))
		return preempt_dynamic_lazy;
# endif

	return -EINVAL;
}

# define preempt_dynamic_key_enable(f)  static_key_enable(&sk_dynamic_##f.key)
# define preempt_dynamic_key_disable(f) static_key_disable(&sk_dynamic_##f.key)

# if defined(CONFIG_HAVE_PREEMPT_DYNAMIC_CALL)
#  define preempt_dynamic_enable(f)	static_call_update(f, f##_dynamic_enabled)
#  define preempt_dynamic_disable(f)	static_call_update(f, f##_dynamic_disabled)
# elif defined(CONFIG_HAVE_PREEMPT_DYNAMIC_KEY)
#  define preempt_dynamic_enable(f)	preempt_dynamic_key_enable(f)
#  define preempt_dynamic_disable(f)	preempt_dynamic_key_disable(f)
# else
#  error "Unsupported PREEMPT_DYNAMIC mechanism"
# endif

static DEFINE_MUTEX(sched_dynamic_mutex);

static void __sched_dynamic_update(int mode)
{
	/*
	 * Avoid {NONE,VOLUNTARY} -> FULL transitions from ever ending up in
	 * the ZERO state, which is invalid.
	 */
	preempt_dynamic_enable(cond_resched);
	preempt_dynamic_enable(cond_resched);
	preempt_dynamic_enable(might_resched);
	preempt_dynamic_enable(preempt_schedule);
	preempt_dynamic_enable(preempt_schedule_notrace);
	preempt_dynamic_enable(irqentry_exit_cond_resched);
	preempt_dynamic_key_disable(preempt_lazy);

	switch (mode) {
	case preempt_dynamic_none:
		preempt_dynamic_enable(cond_resched);
		preempt_dynamic_disable(might_resched);
		preempt_dynamic_disable(preempt_schedule);
		preempt_dynamic_disable(preempt_schedule_notrace);
		preempt_dynamic_disable(irqentry_exit_cond_resched);
		preempt_dynamic_key_disable(preempt_lazy);
		if (mode != preempt_dynamic_mode)
			pr_info("Dynamic Preempt: none\n");
		break;

	case preempt_dynamic_voluntary:
		preempt_dynamic_enable(cond_resched);
		preempt_dynamic_enable(might_resched);
		preempt_dynamic_disable(preempt_schedule);
		preempt_dynamic_disable(preempt_schedule_notrace);
		preempt_dynamic_disable(irqentry_exit_cond_resched);
		preempt_dynamic_key_disable(preempt_lazy);
		if (mode != preempt_dynamic_mode)
			pr_info("Dynamic Preempt: voluntary\n");
		break;

	case preempt_dynamic_full:
		preempt_dynamic_enable(cond_resched);
		preempt_dynamic_disable(might_resched);
		preempt_dynamic_enable(preempt_schedule);
		preempt_dynamic_enable(preempt_schedule_notrace);
		preempt_dynamic_enable(irqentry_exit_cond_resched);
		preempt_dynamic_key_disable(preempt_lazy);
		if (mode != preempt_dynamic_mode)
			pr_info("Dynamic Preempt: full\n");
		break;

	case preempt_dynamic_lazy:
		preempt_dynamic_disable(cond_resched);
		preempt_dynamic_disable(might_resched);
		preempt_dynamic_enable(preempt_schedule);
		preempt_dynamic_enable(preempt_schedule_notrace);
		preempt_dynamic_enable(irqentry_exit_cond_resched);
		preempt_dynamic_key_enable(preempt_lazy);
		if (mode != preempt_dynamic_mode)
			pr_info("Dynamic Preempt: lazy\n");
		break;
	}

	preempt_dynamic_mode = mode;
}

void sched_dynamic_update(int mode)
{
	mutex_lock(&sched_dynamic_mutex);
	__sched_dynamic_update(mode);
	mutex_unlock(&sched_dynamic_mutex);
}

static int __init setup_preempt_mode(char *str)
{
	int mode = sched_dynamic_mode(str);
	if (mode < 0) {
		pr_warn("Dynamic Preempt: unsupported mode: %s\n", str);
		return 0;
	}

	sched_dynamic_update(mode);
	return 1;
}
__setup("preempt=", setup_preempt_mode);

static void __init preempt_dynamic_init(void)
{
	if (preempt_dynamic_mode == preempt_dynamic_undefined) {
		if (IS_ENABLED(CONFIG_PREEMPT_NONE)) {
			sched_dynamic_update(preempt_dynamic_none);
		} else if (IS_ENABLED(CONFIG_PREEMPT_VOLUNTARY)) {
			sched_dynamic_update(preempt_dynamic_voluntary);
		} else if (IS_ENABLED(CONFIG_PREEMPT_LAZY)) {
			sched_dynamic_update(preempt_dynamic_lazy);
		} else {
			/* Default static call setting, nothing to do */
			WARN_ON_ONCE(!IS_ENABLED(CONFIG_PREEMPT));
			preempt_dynamic_mode = preempt_dynamic_full;
			pr_info("Dynamic Preempt: full\n");
		}
	}
}

# define PREEMPT_MODEL_ACCESSOR(mode) \
	bool preempt_model_##mode(void)						 \
	{									 \
		WARN_ON_ONCE(preempt_dynamic_mode == preempt_dynamic_undefined); \
		return preempt_dynamic_mode == preempt_dynamic_##mode;		 \
	}									 \
	EXPORT_SYMBOL_GPL(preempt_model_##mode)

PREEMPT_MODEL_ACCESSOR(none);
PREEMPT_MODEL_ACCESSOR(voluntary);
PREEMPT_MODEL_ACCESSOR(full);
PREEMPT_MODEL_ACCESSOR(lazy);

#else /* !CONFIG_PREEMPT_DYNAMIC: */

#define preempt_dynamic_mode -1

static inline void preempt_dynamic_init(void) { }

#endif /* CONFIG_PREEMPT_DYNAMIC */

const char *preempt_modes[] = {
	"none", "voluntary", "full", "lazy", NULL,
};

const char *preempt_model_str(void)
{
	bool brace = IS_ENABLED(CONFIG_PREEMPT_RT) &&
		(IS_ENABLED(CONFIG_PREEMPT_DYNAMIC) ||
		 IS_ENABLED(CONFIG_PREEMPT_LAZY));
	static char buf[128];

	if (IS_ENABLED(CONFIG_PREEMPT_BUILD)) {
		struct seq_buf s;

		seq_buf_init(&s, buf, sizeof(buf));
		seq_buf_puts(&s, "PREEMPT");

		if (IS_ENABLED(CONFIG_PREEMPT_RT))
			seq_buf_printf(&s, "%sRT%s",
				       brace ? "_{" : "_",
				       brace ? "," : "");

		if (IS_ENABLED(CONFIG_PREEMPT_DYNAMIC)) {
			seq_buf_printf(&s, "(%s)%s",
				       preempt_dynamic_mode >= 0 ?
				       preempt_modes[preempt_dynamic_mode] : "undef",
				       brace ? "}" : "");
			return seq_buf_str(&s);
		}

		if (IS_ENABLED(CONFIG_PREEMPT_LAZY)) {
			seq_buf_printf(&s, "LAZY%s",
				       brace ? "}" : "");
			return seq_buf_str(&s);
		}

		return seq_buf_str(&s);
	}

	if (IS_ENABLED(CONFIG_PREEMPT_VOLUNTARY_BUILD))
		return "VOLUNTARY";

	return "NONE";
}

int io_schedule_prepare(void)
{
	int old_iowait = current->in_iowait;

	current->in_iowait = 1;
	blk_flush_plug(current->plug, true);
	return old_iowait;
}

void io_schedule_finish(int token)
{
	current->in_iowait = token;
}

/*
 * This task is about to go to sleep on IO.  Increment rq->nr_iowait so
 * that process accounting knows that this is a task in IO wait state.
 *
 * But don't do that if it is a deliberate, throttling IO wait (this task
 * has set its backing_dev_info: the queue against which it should throttle)
 */

long __sched io_schedule_timeout(long timeout)
{
	int token;
	long ret;

	token = io_schedule_prepare();
	ret = schedule_timeout(timeout);
	io_schedule_finish(token);

	return ret;
}
EXPORT_SYMBOL(io_schedule_timeout);

void __sched io_schedule(void)
{
	int token;

	token = io_schedule_prepare();
	schedule();
	io_schedule_finish(token);
}
EXPORT_SYMBOL(io_schedule);

void sched_show_task(struct task_struct *p)
{
	unsigned long free;
	int ppid;

	if (!try_get_task_stack(p))
		return;

	pr_info("task:%-15.15s state:%c", p->comm, task_state_to_char(p));

	if (task_is_running(p))
		pr_cont("  running task    ");
	free = stack_not_used(p);
	ppid = 0;
	rcu_read_lock();
	if (pid_alive(p))
		ppid = task_pid_nr(rcu_dereference(p->real_parent));
	rcu_read_unlock();
	pr_cont(" stack:%-5lu pid:%-5d tgid:%-5d ppid:%-6d task_flags:0x%04x flags:0x%08lx\n",
		free, task_pid_nr(p), task_tgid_nr(p),
		ppid, p->flags, read_task_thread_flags(p));

	print_worker_info(KERN_INFO, p);
	print_stop_info(KERN_INFO, p);
	show_stack(p, NULL, KERN_INFO);
	put_task_stack(p);
}
EXPORT_SYMBOL_GPL(sched_show_task);

static inline bool
state_filter_match(unsigned long state_filter, struct task_struct *p)
{
	unsigned int state = READ_ONCE(p->__state);

	/* no filter, everything matches */
	if (!state_filter)
		return true;

	/* filter, but doesn't match */
	if (!(state & state_filter))
		return false;

	/*
	 * When looking for TASK_UNINTERRUPTIBLE skip TASK_IDLE (allows
	 * TASK_KILLABLE).
	 */
	if (state_filter == TASK_UNINTERRUPTIBLE && (state & TASK_NOLOAD))
		return false;

	return true;
}


void show_state_filter(unsigned int state_filter)
{
	struct task_struct *g, *p;

	rcu_read_lock();
	for_each_process_thread(g, p) {
		/*
		 * reset the NMI-timeout, listing all files on a slow
		 * console might take a lot of time:
		 * Also, reset softlockup watchdogs on all CPUs, because
		 * another CPU might be blocked waiting for us to process
		 * an IPI.
		 */
		touch_nmi_watchdog();
		touch_all_softlockup_watchdogs();
		if (state_filter_match(state_filter, p))
			sched_show_task(p);
	}

	/* TODO: Alt schedule FW should support this
	if (!state_filter)
		sysrq_sched_debug_show();
	*/
	rcu_read_unlock();
	/*
	 * Only show locks if all tasks are dumped:
	 */
	if (!state_filter)
		debug_show_all_locks();
}

void dump_cpu_task(int cpu)
{
	if (in_hardirq() && cpu == smp_processor_id()) {
		struct pt_regs *regs;

		regs = get_irq_regs();
		if (regs) {
			show_regs(regs);
			return;
		}
	}

	if (trigger_single_cpu_backtrace(cpu))
		return;

	pr_info("Task dump for CPU %d:\n", cpu);
	sched_show_task(cpu_curr(cpu));
}

/**
 * init_idle - set up an idle thread for a given CPU
 * @idle: task in question
 * @cpu: CPU the idle task belongs to
 *
 * NOTE: this function does not set the idle thread's NEED_RESCHED
 * flag, to make booting more robust.
 */
void __init init_idle(struct task_struct *idle, int cpu)
{
	struct affinity_context ac = (struct affinity_context) {
		.new_mask  = cpumask_of(cpu),
		.flags     = 0,
	};
	struct rq *rq = cpu_rq(cpu);
	unsigned long flags;

	raw_spin_lock_irqsave(&idle->pi_lock, flags);
	raw_spin_lock(&rq->lock);

	idle->prio = IDLE_TASK_PRIO;
	idle->boost_prio = 0;
	idle->time_slice = sysctl_sched_base_slice;
	idle->last_ran = rq->clock_task;
	idle->__state = TASK_RUNNING;
	/*
	 * PF_KTHREAD should already be set at this point; regardless, make it
	 * look like a proper per-CPU kthread.
	 */
	idle->flags |= PF_KTHREAD | PF_NO_SETAFFINITY;
	kthread_set_per_cpu(idle, cpu);

	/*
	 * No validation and serialization required at boot time and for
	 * setting up the idle tasks of not yet online CPUs.
	 */
	set_cpus_allowed_common(idle, &ac);

	/* Silence PROVE_RCU */
	rcu_read_lock();
	__set_task_cpu(idle, cpu);
	rcu_read_unlock();

	rq->idle = idle;
	rcu_assign_pointer(rq->curr, idle);
	idle->on_cpu = 1;

	raw_spin_unlock(&rq->lock);
	raw_spin_unlock_irqrestore(&idle->pi_lock, flags);

	/* Set the preempt count _outside_ the spinlocks! */
	init_idle_preempt_count(idle, cpu);

	ftrace_graph_init_idle_task(idle, cpu);
	vtime_init_idle(idle, cpu);
	sprintf(idle->comm, "%s/%d", INIT_TASK_COMM, cpu);
}

int cpuset_cpumask_can_shrink(const struct cpumask __maybe_unused *cur,
			      const struct cpumask __maybe_unused *trial)
{
	return 1;
}

int task_can_attach(struct task_struct *p)
{
	int ret = 0;

	/*
	 * Kthreads which disallow setaffinity shouldn't be moved
	 * to a new cpuset; we don't want to change their CPU
	 * affinity and isolating such threads by their set of
	 * allowed nodes is unnecessary.  Thus, cpusets are not
	 * applicable for such threads.  This prevents checking for
	 * success of set_cpus_allowed_ptr() on all attached tasks
	 * before cpus_mask may be changed.
	 */
	if (p->flags & PF_NO_SETAFFINITY)
		ret = -EINVAL;

	return ret;
}

bool sched_smp_initialized __read_mostly;

#ifdef CONFIG_HOTPLUG_CPU
/*
 * Invoked on the outgoing CPU in context of the CPU hotplug thread
 * after ensuring that there are no user space tasks left on the CPU.
 *
 * If there is a lazy mm in use on the hotplug thread, drop it and
 * switch to init_mm.
 *
 * The reference count on init_mm is dropped in finish_cpu().
 */
static void sched_force_init_mm(void)
{
	struct mm_struct *mm = current->active_mm;

	if (mm != &init_mm) {
		mmgrab_lazy_tlb(&init_mm);
		local_irq_disable();
		current->active_mm = &init_mm;
		switch_mm_irqs_off(mm, &init_mm, current);
		local_irq_enable();
		finish_arch_post_lock_switch();
		mmdrop_lazy_tlb(mm);
	}

	/* finish_cpu(), as ran on the BP, will clean up the active_mm state */
}

static DEFINE_PER_CPU(struct cpu_stop_work, push_work);

/*
 * This is enabled below SCHED_AP_ACTIVE; when !cpu_active(), but only
 * effective when the hotplug motion is down.
 */
static void balance_push(struct rq *rq)
{
	struct task_struct *push_task = rq->curr;

	lockdep_assert_held(&rq->lock);

	/*
	 * Ensure the thing is persistent until balance_push_set(.on = false);
	 */
	rq->balance_callback = &balance_push_callback;

	/*
	 * Only active while going offline and when invoked on the outgoing
	 * CPU.
	 */
	if (!cpu_dying(rq->cpu) || rq != this_rq())
		return;

	/*
	 * Both the cpu-hotplug and stop task are in this case and are
	 * required to complete the hotplug process.
	 */
	if (kthread_is_per_cpu(push_task) ||
	    is_migration_disabled(push_task)) {

		/*
		 * If this is the idle task on the outgoing CPU try to wake
		 * up the hotplug control thread which might wait for the
		 * last task to vanish. The rcuwait_active() check is
		 * accurate here because the waiter is pinned on this CPU
		 * and can't obviously be running in parallel.
		 *
		 * On RT kernels this also has to check whether there are
		 * pinned and scheduled out tasks on the runqueue. They
		 * need to leave the migrate disabled section first.
		 */
		if (rq->curr == rq->idle && !rq_has_pinned_tasks(rq) &&
		    rcuwait_active(&rq->hotplug_wait)) {
			raw_spin_unlock(&rq->lock);
			rcuwait_wake_up(&rq->hotplug_wait);
			raw_spin_lock(&rq->lock);
		}
		return;
	}

	/*
	 * Temporarily drop rq->lock such that we can wake-up the stop task.
	 * Both preemption and IRQs are still disabled.
	 */
	preempt_disable();
	raw_spin_unlock(&rq->lock);
	stop_one_cpu_nowait(rq->cpu, dummy_cpu_stop, push_task, this_cpu_ptr(&push_work));
	preempt_enable();
	/*
	 * At this point need_resched() is true and we'll take the loop in
	 * schedule(). The next pick is obviously going to be the stop task
	 * which kthread_is_per_cpu() and will push this task away.
	 */
	raw_spin_lock(&rq->lock);
}

static void balance_push_set(int cpu, bool on)
{
	struct rq *rq = cpu_rq(cpu);
	struct rq_flags rf;

	rq_lock_irqsave(rq, &rf);
	if (on) {
		WARN_ON_ONCE(rq->balance_callback);
		rq->balance_callback = &balance_push_callback;
	} else if (rq->balance_callback == &balance_push_callback) {
		rq->balance_callback = NULL;
	}
	rq_unlock_irqrestore(rq, &rf);
}

/*
 * A runnable waiter restricted to the outgoing CPU never gets a normal
 * wakeup through select_fallback_rq(). Repair it here before draining.
 */
static bool hotplug_local_empty(struct rq *rq)
{
	if (rq_has_pinned_tasks(rq))
		return false;
	if (is_preempt_list_empty(cpu_of(rq)))
		return true;

	guard(irqsave)();
	repair_local_affinity();
	/* The next pick re-places the repaired tasks and wakes this waiter. */
	return false;
}

/*
 * Invoked from a CPUs hotplug control thread after the CPU has been marked
 * inactive. All tasks which are not per CPU kernel threads are either
 * pushed off this CPU now via balance_push() or placed on a different CPU
 * during wakeup. Wait until the CPU is quiescent.
 */
static void balance_hotplug_wait(void)
{
	struct rq *rq = this_rq();

	rcuwait_wait_event(&rq->hotplug_wait, hotplug_local_empty(rq), TASK_UNINTERRUPTIBLE);
}

#else /* !CONFIG_HOTPLUG_CPU: */

static void balance_push(struct rq *rq)
{
}

static void balance_push_set(int cpu, bool on)
{
}

static inline void balance_hotplug_wait(void)
{
}
#endif /* !CONFIG_HOTPLUG_CPU */

/*
 * A CPU going down used to stay in the priority levels, and the last level it
 * joined was idle -- its final switch before dying is to the idle task. Wakeup
 * placement then took it for the best target there is: every suspend here
 * logged 15-20 "Unexpected reschedule of offline CPU" warnings, as the
 * stop_machine() of each CPU takedown preempted tasks that were then re-placed
 * onto CPUs already dead; paths that park a task on its target's preempt_list
 * rather than the grq would have left it there until resume.
 *
 * So the CPU leaves its level here, in sched_cpu_deactivate(), and
 * update_sched_cpu_prio() keeps it out until sched_cpu_activate() brings it
 * back in at its current level.
 */
static void set_rq_offline(struct rq *rq)
{
	if (rq->online) {
		int cpu = cpu_of(rq);

		local_flush(rq);
		if (!is_preempt_list_empty(cpu))
			resched_curr(rq);
		update_rq_clock(rq);
		rq->online = false;
		sched_cpu_level_leave(cpu_of(rq), READ_ONCE(cpu_prio(cpu_of(rq))));
	}
}

static void set_rq_online(struct rq *rq)
{
	if (!rq->online) {
		rq->online = true;
		sched_cpu_level_join(cpu_of(rq), READ_ONCE(cpu_prio(cpu_of(rq))));
		if (!is_preempt_list_empty(cpu_of(rq)))
			resched_curr(rq);
	}
}

static inline void sched_set_rq_online(struct rq *rq, int cpu)
{
	unsigned long flags;

	raw_spin_lock_irqsave(&rq->lock, flags);
	set_rq_online(rq);
	raw_spin_unlock_irqrestore(&rq->lock, flags);
}

static inline void sched_set_rq_offline(struct rq *rq, int cpu)
{
	unsigned long flags;

	raw_spin_lock_irqsave(&rq->lock, flags);
	set_rq_offline(rq);
	raw_spin_unlock_irqrestore(&rq->lock, flags);
}

/*
 * used to mark begin/end of suspend/resume:
 */
static int num_cpus_frozen;

/*
 * Update cpusets according to cpu_active mask.  If cpusets are
 * disabled, cpuset_update_active_cpus() becomes a simple wrapper
 * around partition_sched_domains().
 *
 * If we come here as part of a suspend/resume, don't touch cpusets because we
 * want to restore it back to its original state upon resume anyway.
 */
static void cpuset_cpu_active(void)
{
	if (cpuhp_tasks_frozen) {
		/*
		 * num_cpus_frozen tracks how many CPUs are involved in suspend
		 * resume sequence. As long as this is not the last online
		 * operation in the resume sequence, just build a single sched
		 * domain, ignoring cpusets.
		 */
		cpuset_reset_sched_domains();
		if (--num_cpus_frozen)
			return;
		/*
		 * This is the last CPU online operation. So fall through and
		 * restore the original sched domains by considering the
		 * cpuset configurations.
		 */
		cpuset_force_rebuild();
	}

	cpuset_update_active_cpus();
}

static void cpuset_cpu_inactive(unsigned int cpu)
{
	if (!cpuhp_tasks_frozen) {
		cpuset_update_active_cpus();
	} else {
		num_cpus_frozen++;
		cpuset_reset_sched_domains();
	}
}

static inline void sched_smt_present_inc(int cpu)
{
#ifdef CONFIG_SCHED_SMT
	if (cpumask_weight(cpu_smt_mask(cpu)) == 2) {
		static_branch_inc_cpuslocked(&sched_smt_present);
		cpumask_or(&sched_smt_mask, &sched_smt_mask, cpu_smt_mask(cpu));
	}
#endif /* CONFIG_SCHED_SMT */
}

static inline void sched_smt_present_dec(int cpu)
{
#ifdef CONFIG_SCHED_SMT
	if (cpumask_weight(cpu_smt_mask(cpu)) == 2) {
		static_branch_dec_cpuslocked(&sched_smt_present);
		cpumask_andnot(&sched_smt_mask, &sched_smt_mask, cpu_smt_mask(cpu));
	}
#endif /* CONFIG_SCHED_SMT */
}

int sched_cpu_activate(unsigned int cpu)
{
	struct rq *rq = cpu_rq(cpu);

	/*
	 * Clear the balance_push callback and prepare to schedule
	 * regular tasks.
	 */
	balance_push_set(cpu, false);

	set_cpu_active(cpu, true);

	if (sched_smp_initialized)
		cpuset_cpu_active();

	/*
	 * Put the rq online, if not already. This happens:
	 *
	 * 1) In the early boot process, because we build the real domains
	 *    after all cpus have been brought up.
	 *
	 * 2) At runtime, if cpuset_cpu_active() fails to rebuild the
	 *    domains.
	 */
	if (sched_smp_initialized) {
		sched_refresh_cpu_topology(cpu);
		sched_refresh_siblings(cpu);
	}
	sched_set_rq_online(rq, cpu);

	/*
	 * When going up, increment the number of cores with SMT present.
	 */
	sched_smt_present_inc(cpu);

	return 0;
}

int sched_cpu_deactivate(unsigned int cpu)
{
	struct rq *rq = cpu_rq(cpu);

	set_cpu_active(cpu, false);

	/*
	 * From this point forward, this CPU will refuse to run any task that
	 * is not: migrate_disable() or KTHREAD_IS_PER_CPU, and will actively
	 * push those tasks away until this gets cleared, see
	 * sched_cpu_dying().
	 */
	balance_push_set(cpu, true);

	/*
	 * We've cleared cpu_active_mask, wait for all preempt-disabled and RCU
	 * users of this state to go away such that all new such users will
	 * observe it.
	 *
	 * Specifically, we rely on ttwu to no longer target this CPU, see
	 * ttwu_queue_cond() and is_cpu_allowed().
	 *
	 * Do sync before park smpboot threads to take care the RCU boost case.
	 */
	synchronize_rcu();

	sched_set_rq_offline(rq, cpu);

	/*
	 * When going down, decrement the number of cores with SMT present.
	 */
	sched_smt_present_dec(cpu);

	if (!sched_smp_initialized)
		return 0;

	sched_refresh_cpu_class(cpu);
	sched_refresh_siblings(cpu);
	cpuset_cpu_inactive(cpu);

	return 0;
}

int sched_cpu_starting(unsigned int cpu)
{
	sched_tick_start(cpu);
	return 0;
}

#ifdef CONFIG_HOTPLUG_CPU

/*
 * The GRQ outlives every rq. If an affinity spans several CPUs which are
 * unplugged in succession, even queued work can lose its last CPU. After
 * local evacuation and the hotplug grace period, inspect the affected
 * buckets, never nesting pi_lock inside a bucket lock. A successful
 * fallback removes the task from this set, so restart after each repair.
 */
static void hotplug_rehome_grq(int cpu)
{
	int idx;

	for_each_set_bit(idx, grq.bitmap, SCHED_QUEUE_BITS) {
		struct srq_bucket *bucket = &grq.bucket[idx];
		struct task_struct *p, *stuck;

		do {
			stuck = NULL;
			raw_spin_lock_irq(&bucket->lock);
			if (!llist_empty(&grq.arrivals[idx].head))
				srq_bucket_refill(&grq, idx);
			list_for_each_entry(p, &bucket->fifo, pq_fifo) {
				if (!p->pq_any_cpu && cpumask_test_cpu(cpu, p->cpus_ptr) &&
				    first_allowed_cpu(p) >= nr_cpu_ids) {
					stuck = get_task_struct(p);
					break;
				}
			}
			raw_spin_unlock_irq(&bucket->lock);
			if (stuck) {
				raw_spin_lock_irq(&stuck->pi_lock);
				if (READ_ONCE(stuck->__sched_prio) >= 0 &&
				    first_allowed_cpu(stuck) >= nr_cpu_ids)
					select_fallback_rq(cpu, stuck);
				raw_spin_unlock_irq(&stuck->pi_lock);
				put_task_struct(stuck);
			}
		} while (stuck);
	}
}

/*
 * Invoked immediately before the stopper thread is invoked to bring the
 * CPU down completely. At this point all per CPU kthreads except the
 * hotplug thread (current) and the stopper thread (inactive) have been
 * either parked or have been unbound from the outgoing CPU. Ensure that
 * any of those which might be on the way out are gone.
 *
 * If after this point a bound task is being woken on this CPU then the
 * responsible hotplug callback has failed to do it's job.
 * sched_cpu_dying() will catch it with the appropriate fireworks.
 */
int sched_cpu_wait_empty(unsigned int cpu)
{
	balance_hotplug_wait();
	hotplug_rehome_grq(cpu);
	sched_force_init_mm();
	return 0;
}

static void dump_rq_tasks(struct rq *rq, const char *loglvl)
{
	struct task_struct *g, *p;
	int cpu = cpu_of(rq);

	lockdep_assert_held(&rq->lock);

	printk("%sCPU%d\n", loglvl, cpu);
	for_each_process_thread(g, p) {
		if (task_cpu(p) != cpu)
			continue;

		if (!task_on_rq_queued(p) && !task_on_rq_preempt(p))
			continue;

		printk("%s\tpid: %d, name: %s\n", loglvl, p->pid, p->comm);
	}
}

int sched_cpu_dying(unsigned int cpu)
{
	struct rq *rq = cpu_rq(cpu);
	unsigned long flags;

	/* Handle pending wakeups and then migrate everything off */
	sched_tick_stop(cpu);

	raw_spin_lock_irqsave(&rq->lock, flags);
	if (rq_has_pinned_tasks(rq)) {
		WARN(true, "Dying CPU not properly vacated!");
		dump_rq_tasks(rq, KERN_WARNING);
	}
	raw_spin_unlock_irqrestore(&rq->lock, flags);

	hrtick_clear(rq);
	return 0;
}
#endif /* CONFIG_HOTPLUG_CPU */

void __init sched_init_smp(void)
{
	/* Move init over to a non-isolated CPU */
	if (set_cpus_allowed_ptr(current, housekeeping_cpumask(HK_TYPE_DOMAIN)) < 0)
		BUG();
	current->flags &= ~PF_NO_SETAFFINITY;

	sched_init_topology();

	sched_smp_initialized = true;
}

static int __init migration_init(void)
{
	sched_cpu_starting(smp_processor_id());
	return 0;
}
early_initcall(migration_init);

int in_sched_functions(unsigned long addr)
{
	return in_lock_functions(addr) ||
		(addr >= (unsigned long)__sched_text_start
		&& addr < (unsigned long)__sched_text_end);
}

void __init sched_init(void)
{
	int i;
	struct rq *rq;

	printk(KERN_INFO "sched/alt: "ALT_SCHED_NAME" CPU Scheduler "ALT_SCHED_VERSION\
			 " by Alfred Chen.\n");

	wait_bit_init();

#ifdef CONFIG_CPUMASK_OFFSTACK
	for (i = 0; i < SCHED_LEVELS; i++)
		cpu_sched_prio_mask[i] = alloc_sched_mask();
#endif
	sched_run_queue_init(&grq);
	for_each_possible_cpu(i) {
		WRITE_ONCE(cpu_prio(i), IDLE_TASK_SCHED_PRIO);

		rq = cpu_rq(i);

#ifdef CONFIG_SCHED_PDS
		rq->prio_idx = rq->prio;
#endif

		raw_spin_lock_init(&rq->lock);
		atomic_set(&rq->nr_iowait, 0);
		rq->online = false;
		rq->cpu = i;

		rq->promote_level = -1;
		rq->local.fair_cursor = MIN_SCHED_NORMAL_PRIO;

#ifdef CONFIG_NO_HZ_COMMON
		INIT_CSD(&rq->nohz_csd, nohz_csd_func, rq);
#endif
		rq->balance_callback = &balance_push_callback;
#ifdef CONFIG_HOTPLUG_CPU
		rcuwait_init(&rq->hotplug_wait);
#endif
		rq->nr_switches = 0;

		hrtick_rq_init(rq);

		zalloc_cpumask_var_node(&rq->scratch_mask, GFP_KERNEL | __GFP_NOFAIL,
					cpu_to_node(i));
	}
	/* Set rq->online for cpu 0 */
	cpu_rq(0)->online = true;
	/*
	 * The boot idle thread does lazy MMU switching as well:
	 */
	mmgrab_lazy_tlb(&init_mm);
	enter_lazy_tlb(&init_mm, current);

	/*
	 * The idle task doesn't need the kthread struct to function, but it
	 * is dressed up as a per-CPU kthread and thus needs to play the part
	 * if we want to avoid special-casing it in code that deals with per-CPU
	 * kthreads.
	 */
	WARN_ON(!set_kthread_struct(current));

	/*
	 * Make us the idle thread. Technically, schedule() should not be
	 * called from this thread, however somewhere below it might be,
	 * but because we are the idle thread, we just pick up running again
	 * when this runqueue becomes "idle".
	 */
	__sched_fork(0, current);
	init_idle(current, smp_processor_id());

	calc_load_update = jiffies + LOAD_FREQ;

	idle_thread_set_boot_cpu();
	balance_push_set(smp_processor_id(), false);

	sched_init_topology_early();

	preempt_dynamic_init();
}

#ifdef CONFIG_DEBUG_ATOMIC_SLEEP

void __might_sleep(const char *file, int line)
{
	unsigned int state = get_current_state();
	/*
	 * Blocking primitives will set (and therefore destroy) current->state,
	 * since we will exit with TASK_RUNNING make sure we enter with it,
	 * otherwise we will destroy state.
	 */
	WARN_ONCE(state != TASK_RUNNING && current->task_state_change,
			"do not call blocking ops when !TASK_RUNNING; "
			"state=%x set at [<%p>] %pS\n", state,
			(void *)current->task_state_change,
			(void *)current->task_state_change);

	__might_resched(file, line, 0);
}
EXPORT_SYMBOL(__might_sleep);

static void print_preempt_disable_ip(int preempt_offset, unsigned long ip)
{
	if (!IS_ENABLED(CONFIG_DEBUG_PREEMPT))
		return;

	if (preempt_count() == preempt_offset)
		return;

	pr_err("Preemption disabled at:");
	print_ip_sym(KERN_ERR, ip);
}

static inline bool resched_offsets_ok(unsigned int offsets)
{
	unsigned int nested = preempt_count();

	nested += rcu_preempt_depth() << MIGHT_RESCHED_RCU_SHIFT;

	return nested == offsets;
}

void __might_resched(const char *file, int line, unsigned int offsets)
{
	/* Ratelimiting timestamp: */
	static unsigned long prev_jiffy;

	unsigned long preempt_disable_ip;

	/* WARN_ON_ONCE() by default, no rate limit required: */
	rcu_sleep_check();

	if ((resched_offsets_ok(offsets) && !irqs_disabled() &&
	     !is_idle_task(current) && !current->non_block_count) ||
	    system_state == SYSTEM_BOOTING || system_state > SYSTEM_RUNNING ||
	    oops_in_progress)
		return;
	if (time_before(jiffies, prev_jiffy + HZ) && prev_jiffy)
		return;
	prev_jiffy = jiffies;

	/* Save this before calling printk(), since that will clobber it: */
	preempt_disable_ip = get_preempt_disable_ip(current);

	pr_err("BUG: sleeping function called from invalid context at %s:%d\n",
	       file, line);
	pr_err("in_atomic(): %d, irqs_disabled(): %d, non_block: %d, pid: %d, name: %s\n",
	       in_atomic(), irqs_disabled(), current->non_block_count,
	       current->pid, current->comm);
	pr_err("preempt_count: %x, expected: %x\n", preempt_count(),
	       offsets & MIGHT_RESCHED_PREEMPT_MASK);

	if (IS_ENABLED(CONFIG_PREEMPT_RCU)) {
		pr_err("RCU nest depth: %d, expected: %u\n",
		       rcu_preempt_depth(), offsets >> MIGHT_RESCHED_RCU_SHIFT);
	}

	if (task_stack_end_corrupted(current))
		pr_emerg("Thread overran stack, or stack corrupted\n");

	debug_show_held_locks(current);
	if (irqs_disabled())
		print_irqtrace_events(current);

	print_preempt_disable_ip(offsets & MIGHT_RESCHED_PREEMPT_MASK,
				 preempt_disable_ip);

	dump_stack();
	add_taint(TAINT_WARN, LOCKDEP_STILL_OK);
}
EXPORT_SYMBOL(__might_resched);

void __cant_sleep(const char *file, int line)
{
	static unsigned long prev_jiffy;

	if (irqs_disabled())
		return;

	if (!IS_ENABLED(CONFIG_PREEMPT_COUNT))
		return;

	if (preempt_count())
		return;

	if (time_before(jiffies, prev_jiffy + HZ) && prev_jiffy)
		return;
	prev_jiffy = jiffies;

	printk(KERN_ERR "BUG: assuming atomic context at %s:%d\n", file, line);
	printk(KERN_ERR "in_atomic(): %d, irqs_disabled(): %d, pid: %d, name: %s\n",
			in_atomic(), irqs_disabled(),
			current->pid, current->comm);

	debug_show_held_locks(current);
	dump_stack();
	add_taint(TAINT_WARN, LOCKDEP_STILL_OK);
}
EXPORT_SYMBOL_GPL(__cant_sleep);

void __cant_migrate(const char *file, int line)
{
	static unsigned long prev_jiffy;

	if (irqs_disabled())
		return;

	if (is_migration_disabled(current))
		return;

	if (!IS_ENABLED(CONFIG_PREEMPT_COUNT))
		return;

	if (preempt_count() > 0)
		return;

	if (time_before(jiffies, prev_jiffy + HZ) && prev_jiffy)
		return;
	prev_jiffy = jiffies;

	pr_err("BUG: assuming non migratable context at %s:%d\n", file, line);
	pr_err("in_atomic(): %d, irqs_disabled(): %d, migration_disabled() %u pid: %d, name: %s\n",
	       in_atomic(), irqs_disabled(), is_migration_disabled(current),
	       current->pid, current->comm);

	debug_show_held_locks(current);
	dump_stack();
	add_taint(TAINT_WARN, LOCKDEP_STILL_OK);
}
EXPORT_SYMBOL_GPL(__cant_migrate);
#endif /* CONFIG_DEBUG_ATOMIC_SLEEP */

#ifdef CONFIG_MAGIC_SYSRQ
void normalize_rt_tasks(void)
{
	struct task_struct *g, *p;
	struct sched_attr attr = {
		.sched_policy = SCHED_NORMAL,
	};

	read_lock(&tasklist_lock);
	for_each_process_thread(g, p) {
		/*
		 * Only normalize user tasks:
		 */
		if (p->flags & PF_KTHREAD)
			continue;

		schedstat_set(p->stats.wait_start,  0);
		schedstat_set(p->stats.sleep_start, 0);
		schedstat_set(p->stats.block_start, 0);

		if (!rt_or_dl_task(p)) {
			/*
			 * Renice negative nice level userspace
			 * tasks back to 0:
			 */
			if (task_nice(p) < 0)
				set_user_nice(p, 0);
			continue;
		}

		__sched_setscheduler(p, &attr, false, false);
	}
	read_unlock(&tasklist_lock);
}
#endif /* CONFIG_MAGIC_SYSRQ */

#ifdef CONFIG_KGDB_KDB
/*
 * These functions are only useful for KDB.
 *
 * They can only be called when the whole system has been
 * stopped - every CPU needs to be quiescent, and no scheduling
 * activity can take place. Using them for anything else would
 * be a serious bug, and as a result, they aren't even visible
 * under any other configuration.
 */

/**
 * curr_task - return the current task for a given CPU.
 * @cpu: the processor in question.
 *
 * ONLY VALID WHEN THE WHOLE SYSTEM IS STOPPED!
 *
 * Return: The current task for @cpu.
 */
struct task_struct *curr_task(int cpu)
{
	return cpu_curr(cpu);
}

#endif /* CONFIG_KGDB_KDB */


#undef CREATE_TRACE_POINTS

#ifdef CONFIG_SCHED_MM_CID
/*
 * Concurrency IDentifier management
 *
 * Serialization rules:
 *
 * mm::mm_cid::mutex:	Serializes fork() and exit() and therefore
 * 			protects mm::mm_cid::users and mode switch
 * 			transitions
 *
 * mm::mm_cid::lock:	Serializes mm_update_max_cids() and
 *			mm_update_cpus_allowed(). Nests in mm_cid::mutex
 *			and runqueue lock.
 *
 * The mm_cidmask bitmap is not protected by any of the mm::mm_cid locks
 * and can only be modified with atomic operations.
 *
 * The mm::mm_cid:pcpu per CPU storage is protected by the CPUs runqueue
 * lock.
 *
 * CID ownership:
 *
 * A CID is either owned by a task (stored in task_struct::mm_cid.cid) or
 * by a CPU (stored in mm::mm_cid.pcpu::cid). CIDs owned by CPUs have the
 * MM_CID_ONCPU bit set.
 *
 * During the transition of ownership mode, the MM_CID_TRANSIT bit is set
 * on the CIDs. When this bit is set the tasks drop the CID back into the
 * pool when scheduling out.
 *
 * Both bits (ONCPU and TRANSIT) are filtered out by task_cid() when the
 * CID is actually handed over to user space in the RSEQ memory.
 *
 * Mode switching:
 *
 * The ownership mode is per process and stored in mm:mm_cid::mode with the
 * following possible states:
 *
 *	0:				Per task ownership
 *	0 | MM_CID_TRANSIT:		Transition from per CPU to per task
 *	MM_CID_ONCPU:			Per CPU ownership
 *	MM_CID_ONCPU | MM_CID_TRANSIT:	Transition from per task to per CPU
 *
 * All transitions of ownership mode happen in two phases:
 *
 *  1) mm:mm_cid::mode has the MM_CID_TRANSIT bit set. This is OR'ed on the
 *     CIDs and denotes that the CID is only temporarily owned by a
 *     task. When the task schedules out it drops the CID back into the
 *     pool if this bit is set.
 *
 *  2) The initiating context walks the per CPU space or the tasks to fixup
 *     or drop the CIDs and after completion it clears MM_CID_TRANSIT in
 *     mm:mm_cid::mode. After that point the CIDs are strictly task or CPU
 *     owned again.
 *
 * This two phase transition is required to prevent CID space exhaustion
 * during the transition as a direct transfer of ownership would fail:
 *
 *   - On task to CPU mode switch if a task is scheduled in on one CPU and
 *     then migrated to another CPU before the fixup freed enough per task
 *     CIDs.
 *
 *   - On CPU to task mode switch if two tasks are scheduled in on the same
 *     CPU before the fixup freed per CPU CIDs.
 *
 *   Both scenarios can result in a live lock because sched_in() is invoked
 *   with runqueue lock held and loops in search of a CID and the fixup
 *   thread can't make progress freeing them up because it is stuck on the
 *   same runqueue lock.
 *
 * While MM_CID_TRANSIT is active during the transition phase the MM_CID
 * bitmap can be contended, but that's a temporary contention bound to the
 * transition period. After that everything goes back into steady state and
 * nothing except fork() and exit() will touch the bitmap. This is an
 * acceptable tradeoff as it completely avoids complex serialization,
 * memory barriers and atomic operations for the common case.
 *
 * Aside of that this mechanism also ensures RT compability:
 *
 *   - The task which runs the fixup is fully preemptible except for the
 *     short runqueue lock held sections.
 *
 *   - The transient impact of the bitmap contention is only problematic
 *     when there is a thundering herd scenario of tasks scheduling in and
 *     out concurrently. There is not much which can be done about that
 *     except for avoiding mode switching by a proper overall system
 *     configuration.
 *
 * Switching to per CPU mode happens when the user count becomes greater
 * than the maximum number of CIDs, which is calculated by:
 *
 *	opt_cids = min(mm_cid::nr_cpus_allowed, mm_cid::users);
 *	max_cids = min(1.25 * opt_cids, num_possible_cpus());
 *
 * The +25% allowance is useful for tight CPU masks in scenarios where only
 * a few threads are created and destroyed to avoid frequent mode
 * switches. Though this allowance shrinks, the closer opt_cids becomes to
 * num_possible_cpus(), which is the (unfortunate) hard ABI limit.
 *
 * At the point of switching to per CPU mode the new user is not yet
 * visible in the system, so the task which initiated the fork() runs the
 * fixup function. mm_cid_fixup_tasks_to_cpu() walks the thread list and
 * either marks each task owned CID with MM_CID_TRANSIT if the task is
 * running on a CPU or drops it into the CID pool if a task is not on a
 * CPU. Tasks which schedule in before the task walk reaches them do the
 * handover in mm_cid_schedin(). When mm_cid_fixup_tasks_to_cpus()
 * completes it is guaranteed that no task related to that MM owns a CID
 * anymore.
 *
 * Switching back to task mode happens when the user count goes below the
 * threshold which was recorded on the per CPU mode switch:
 *
 *	pcpu_thrs = min(opt_cids - (opt_cids / 4), num_possible_cpus() / 2);
 *
 * This threshold is updated when a affinity change increases the number of
 * allowed CPUs for the MM, which might cause a switch back to per task
 * mode.
 *
 * If the switch back was initiated by a exiting task, then that task runs
 * the fixup function. If it was initiated by a affinity change, then it's
 * run either in the deferred update function in context of a workqueue or
 * by a task which forks a new one or by a task which exits. Whatever
 * happens first. mm_cid_fixup_cpus_to_task() walks through the possible
 * CPUs and either transfers the CPU owned CIDs to a related task which
 * runs on the CPU or drops it into the pool. Tasks which schedule in on a
 * CPU which the walk did not cover yet do the handover themself.
 *
 * This transition from CPU to per task ownership happens in two phases:
 *
 *  1) mm:mm_cid.transit contains MM_CID_TRANSIT This is OR'ed on the task
 *     CID and denotes that the CID is only temporarily owned by the
 *     task. When it schedules out the task drops the CID back into the
 *     pool if this bit is set.
 *
 *  2) The initiating context walks the per CPU space and after completion
 *     clears mm:mm_cid.transit. So after that point the CIDs are strictly
 *     task owned again.
 *
 * This two phase transition is required to prevent CID space exhaustion
 * during the transition as a direct transfer of ownership would fail if
 * two tasks are scheduled in on the same CPU before the fixup freed per
 * CPU CIDs.
 *
 * When mm_cid_fixup_cpus_to_tasks() completes it's guaranteed that no CID
 * related to that MM is owned by a CPU anymore.
 */

/*
 * Update the CID range properties when the constraints change. Invoked via
 * fork(), exit() and affinity changes
 */
static void __mm_update_max_cids(struct mm_mm_cid *mc)
{
	unsigned int opt_cids, max_cids;

	/* Calculate the new optimal constraint */
	opt_cids = min(mc->nr_cpus_allowed, mc->users);

	/* Adjust the maximum CIDs to +25% limited by the number of possible CPUs */
	max_cids = min(opt_cids + (opt_cids / 4), num_possible_cpus());
	WRITE_ONCE(mc->max_cids, max_cids);
}

static inline unsigned int mm_cid_calc_pcpu_thrs(struct mm_mm_cid *mc)
{
	unsigned int nr_cpus = mc->nr_cpus_allowed;

	/* Has to be at least 1 because 0 indicates PCPU mode off */
	return max(min(nr_cpus - nr_cpus / 4, num_possible_cpus() / 2), 1);
}

static bool mm_update_max_cids(struct mm_struct *mm)
{
	struct mm_mm_cid *mc = &mm->mm_cid;
	bool percpu = cid_on_cpu(mc->mode);

	lockdep_assert_held(&mm->mm_cid.lock);

	/* Clear deferred mode switch flag. A change is handled by the caller */
	mc->update_deferred = false;
	__mm_update_max_cids(mc);

	/* Check whether owner mode must be changed */
	if (!percpu) {
		/* Enable per CPU mode when the number of users is above max_cids */
		if (mc->users > mc->max_cids)
			mc->pcpu_thrs = mm_cid_calc_pcpu_thrs(mc);
	} else {
		/* Switch back to per task if user count under threshold */
		if (mc->users < mc->pcpu_thrs)
			mc->pcpu_thrs = 0;
	}

	/* Mode change required? */
	if (percpu == !!mc->pcpu_thrs)
		return false;

	/* Flip the mode and set the transition flag to bridge the transfer */
	WRITE_ONCE(mc->mode, mc->mode ^ (MM_CID_TRANSIT | MM_CID_ONCPU));
	/*
	 * Order the store against the subsequent fixups so that
	 * acquire(rq::lock) cannot be reordered by the CPU before the
	 * store.
	 */
	smp_mb();
	return true;
}

static inline void mm_update_cpus_allowed(struct mm_struct *mm, const struct cpumask *affmsk)
{
	struct cpumask *mm_allowed;
	struct mm_mm_cid *mc;
	unsigned int weight;

	if (!mm || !READ_ONCE(mm->mm_cid.users))
		return;
	/*
	 * mm::mm_cid::mm_cpus_allowed is the superset of each threads
	 * allowed CPUs mask which means it can only grow.
	 */
	mc = &mm->mm_cid;
	guard(raw_spinlock)(&mc->lock);
	mm_allowed = mm_cpus_allowed(mm);
	weight = cpumask_weighted_or(mm_allowed, mm_allowed, affmsk);
	if (weight == mc->nr_cpus_allowed)
		return;

	WRITE_ONCE(mc->nr_cpus_allowed, weight);
	__mm_update_max_cids(mc);
	if (!cid_on_cpu(mc->mode))
		return;

	/* Adjust the threshold to the wider set */
	mc->pcpu_thrs = mm_cid_calc_pcpu_thrs(mc);
	/* Switch back to per task mode? */
	if (mc->users >= mc->pcpu_thrs)
		return;

	/* Don't queue twice */
	if (mc->update_deferred)
		return;

	/* Queue the irq work, which schedules the real work */
	mc->update_deferred = true;
	irq_work_queue(&mc->irq_work);
}

static inline void mm_cid_complete_transit(struct mm_struct *mm, unsigned int mode)
{
	/*
	 * Ensure that the store removing the TRANSIT bit cannot be
	 * reordered by the CPU before the fixups have been completed.
	 */
	smp_mb();
	WRITE_ONCE(mm->mm_cid.mode, mode);
}

static inline void mm_cid_transit_to_task(struct task_struct *t, struct mm_cid_pcpu *pcp)
{
	if (cid_on_cpu(t->mm_cid.cid)) {
		unsigned int cid = cpu_cid_to_cid(t->mm_cid.cid);

		t->mm_cid.cid = cid_to_transit_cid(cid);
		pcp->cid = t->mm_cid.cid;
	}
}

static void mm_cid_fixup_cpus_to_tasks(struct mm_struct *mm)
{
	unsigned int cpu;

	/* Walk the CPUs and fixup all stale CIDs */
	for_each_possible_cpu(cpu) {
		struct mm_cid_pcpu *pcp = per_cpu_ptr(mm->mm_cid.pcpu, cpu);
		struct rq *rq = cpu_rq(cpu);

		/* Remote access to mm::mm_cid::pcpu requires rq_lock */
		guard(rq_lock_irq)(rq);
		/* Is the CID still owned by the CPU? */
		if (cid_on_cpu(pcp->cid)) {
			/*
			 * If rq->curr has @mm, transfer it with the
			 * transition bit set. Otherwise drop it.
			 */
			if (rq->curr->mm == mm && rq->curr->mm_cid.active)
				mm_cid_transit_to_task(rq->curr, pcp);
			else
				mm_drop_cid_on_cpu(mm, pcp);

		} else if (rq->curr->mm == mm && rq->curr->mm_cid.active) {
			unsigned int cid = rq->curr->mm_cid.cid;

			/*
			 * Set the transition bit only on a genuine task-owned
			 * CID. A running active task can legitimately have
			 * MM_CID_UNSET here: in per-CPU mode CIDs are assigned
			 * lazily on schedule-in, so the fork()/execve() window
			 * leaves the task active with no owned CID. Setting the
			 * transition bit on MM_CID_UNSET would later feed
			 * clear_bit() an out-of-bounds bit number via
			 * mm_cid_schedout(), so exclude it. A CPU-owned
			 * (MM_CID_ONCPU) CID is handled by the cid_on_cpu()
			 * branch above and never reaches here.
			 */
			if (cid != MM_CID_UNSET && !cid_in_transit(cid)) {
				cid = cid_to_transit_cid(cid);
				rq->curr->mm_cid.cid = cid;
				pcp->cid = cid;
			}
		}
	}
	mm_cid_complete_transit(mm, 0);
}

static inline void mm_cid_transit_to_cpu(struct task_struct *t, struct mm_cid_pcpu *pcp)
{
	if (cid_on_task(t->mm_cid.cid)) {
		t->mm_cid.cid = cid_to_transit_cid(t->mm_cid.cid);
		pcp->cid = t->mm_cid.cid;
	}
}

static void mm_cid_fixup_task_to_cpu(struct task_struct *t, struct mm_struct *mm)
{
	CLASS(task_rq_lock, owner)(t);

	if (cid_on_task(t->mm_cid.cid)) {
		/* Only a running owner needs a per-CPU handover under its rq lock. */
		if (owner.rf.lock == &owner.rq->lock && task_current(owner.rq, t))
			mm_cid_transit_to_cpu(t, per_cpu_ptr(mm->mm_cid.pcpu, cpu_of(owner.rq)));
		else
			mm_unset_cid_on_task(t);
	}
}

static void mm_cid_fixup_tasks_to_cpus(void)
{
	struct mm_struct *mm = current->mm;
	struct task_struct *t;

	lockdep_assert_held(&mm->mm_cid.mutex);

	hlist_for_each_entry(t, &mm->mm_cid.user_list, mm_cid.node) {
		/* Current has already transferred before invoking the fixup. */
		if (t != current)
			mm_cid_fixup_task_to_cpu(t, mm);
	}

	mm_cid_complete_transit(mm, MM_CID_ONCPU);
}

static bool sched_mm_cid_add_user(struct task_struct *t, struct mm_struct *mm)
{
	lockdep_assert_held(&mm->mm_cid.lock);

	t->mm_cid.active = 1;
	hlist_add_head(&t->mm_cid.node, &mm->mm_cid.user_list);
	mm->mm_cid.users++;
	return mm_update_max_cids(mm);
}

static void sched_mm_cid_fork(struct task_struct *t)
{
	struct mm_struct *mm = t->mm;
	bool percpu;

	if (!mm)
		return;

	WARN_ON_ONCE(t->mm_cid.cid != MM_CID_UNSET);

	guard(mutex)(&mm->mm_cid.mutex);
	scoped_guard(raw_spinlock_irq, &mm->mm_cid.lock) {
		struct mm_cid_pcpu *pcp = this_cpu_ptr(mm->mm_cid.pcpu);

		/* First user ? */
		if (!mm->mm_cid.users) {
			sched_mm_cid_add_user(t, mm);
			t->mm_cid.cid = mm_get_cid(mm);
			/* Required for execve() */
			pcp->cid = t->mm_cid.cid;
			return;
		}

		if (!sched_mm_cid_add_user(t, mm)) {
			if (!cid_on_cpu(mm->mm_cid.mode))
				t->mm_cid.cid = mm_get_cid(mm);
			return;
		}

		/* Handle the mode change and transfer current's CID */
		percpu = cid_on_cpu(mm->mm_cid.mode);
		if (!percpu)
			mm_cid_transit_to_task(current, pcp);
		else
			mm_cid_transit_to_cpu(current, pcp);
	}

	if (percpu) {
		mm_cid_fixup_tasks_to_cpus();
	} else {
		mm_cid_fixup_cpus_to_tasks(mm);
		t->mm_cid.cid = mm_get_cid(mm);
	}
}

static bool sched_mm_cid_remove_user(struct task_struct *t)
{
	lockdep_assert_held(&t->mm->mm_cid.lock);

	t->mm_cid.active = 0;
	/* Clear the transition bit */
	t->mm_cid.cid = cid_from_transit_cid(t->mm_cid.cid);
	mm_unset_cid_on_task(t);
	hlist_del_init(&t->mm_cid.node);
	t->mm->mm_cid.users--;
	return mm_update_max_cids(t->mm);
}

static bool __sched_mm_cid_exit(struct task_struct *t)
{
	struct mm_struct *mm = t->mm;

	if (!sched_mm_cid_remove_user(t))
		return false;
	/*
	 * Contrary to fork() this only deals with a switch back to per
	 * task mode either because the above decreased users or an
	 * affinity change increased the number of allowed CPUs and the
	 * deferred fixup did not run yet.
	 */
	if (WARN_ON_ONCE(cid_on_cpu(mm->mm_cid.mode)))
		return false;
	/*
	 * A failed fork(2) cleanup never gets here, so @current must have
	 * the same MM as @t. That's true for exit() and the failed
	 * pthread_create() cleanup case.
	 */
	if (WARN_ON_ONCE(current->mm != mm))
		return false;
	return true;
}

/*
 * When a task exits, the MM CID held by the task is not longer required as
 * the task cannot return to user space.
 */
void sched_mm_cid_exit(struct task_struct *t)
{
	struct mm_struct *mm = t->mm;

	if (!mm || !t->mm_cid.active)
		return;
	/*
	 * Ensure that only one instance is doing MM CID operations within
	 * a MM. The common case is uncontended. The rare fixup case adds
	 * some overhead.
	 */
	scoped_guard(mutex, &mm->mm_cid.mutex) {
		/* mm_cid::mutex is sufficient to protect mm_cid::users */
		if (likely(mm->mm_cid.users > 1)) {
			scoped_guard(raw_spinlock_irq, &mm->mm_cid.lock) {
				if (!__sched_mm_cid_exit(t))
					return;
				/*
				 * Mode change. The task has the CID unset
				 * already and dealt with an eventually set
				 * TRANSIT bit. If the CID is owned by the CPU
				 * then drop it.
				 */
				mm_drop_cid_on_cpu(mm, this_cpu_ptr(mm->mm_cid.pcpu));
			}
			mm_cid_fixup_cpus_to_tasks(mm);
			return;
		}
		/* Last user */
		scoped_guard(raw_spinlock_irq, &mm->mm_cid.lock) {
			/* Required across execve() */
			if (t == current)
				mm_cid_transit_to_task(t, this_cpu_ptr(mm->mm_cid.pcpu));
			/* Ignore mode change. There is nothing to do. */
			sched_mm_cid_remove_user(t);
		}
	}

	/*
	 * As this is the last user (execve(), process exit or failed
	 * fork(2)) there is no concurrency anymore.
	 *
	 * Synchronize eventually pending work to ensure that there are no
	 * dangling references left. @t->mm_cid.users is zero so nothing
	 * can queue this work anymore.
	 */
	irq_work_sync(&mm->mm_cid.irq_work);
	cancel_work_sync(&mm->mm_cid.work);
}

/* Deactivate MM CID allocation across execve() */
void sched_mm_cid_before_execve(struct task_struct *t)
{
	sched_mm_cid_exit(t);
}

/* Reactivate MM CID after execve() */
void sched_mm_cid_after_execve(struct task_struct *t)
{
	if (t->mm)
		sched_mm_cid_fork(t);
}

static void mm_cid_work_fn(struct work_struct *work)
{
	struct mm_struct *mm = container_of(work, struct mm_struct, mm_cid.work);

	guard(mutex)(&mm->mm_cid.mutex);
	/* Did the last user task exit already? */
	if (!mm->mm_cid.users)
		return;

	scoped_guard(raw_spinlock_irq, &mm->mm_cid.lock) {
		/* Have fork() or exit() handled it already? */
		if (!mm->mm_cid.update_deferred)
			return;
		/* This clears mm_cid::update_deferred */
		if (!mm_update_max_cids(mm))
			return;
		/* Affinity changes can only switch back to task mode */
		if (WARN_ON_ONCE(cid_on_cpu(mm->mm_cid.mode)))
			return;
	}
	mm_cid_fixup_cpus_to_tasks(mm);
}

static void mm_cid_irq_work(struct irq_work *work)
{
	struct mm_struct *mm = container_of(work, struct mm_struct, mm_cid.irq_work);

	/*
	 * Needs to be unconditional because mm_cid::lock cannot be held
	 * when scheduling work as mm_update_cpus_allowed() nests inside
	 * rq::lock and schedule_work() might end up in wakeup...
	 */
	schedule_work(&mm->mm_cid.work);
}

void mm_init_cid(struct mm_struct *mm, struct task_struct *p)
{
	mm->mm_cid.max_cids = 0;
	mm->mm_cid.mode = 0;
	mm->mm_cid.nr_cpus_allowed = p->nr_cpus_allowed;
	mm->mm_cid.users = 0;
	mm->mm_cid.pcpu_thrs = 0;
	mm->mm_cid.update_deferred = 0;
	raw_spin_lock_init(&mm->mm_cid.lock);
	mutex_init(&mm->mm_cid.mutex);
	mm->mm_cid.irq_work = IRQ_WORK_INIT_HARD(mm_cid_irq_work);
	INIT_WORK(&mm->mm_cid.work, mm_cid_work_fn);
	INIT_HLIST_HEAD(&mm->mm_cid.user_list);
	cpumask_copy(mm_cpus_allowed(mm), &p->cpus_mask);
	bitmap_zero(mm_cidmask(mm), num_possible_cpus());
}
#else /* CONFIG_SCHED_MM_CID */
static inline void mm_update_cpus_allowed(struct mm_struct *mm, const struct cpumask *affmsk) { }
static inline void sched_mm_cid_fork(struct task_struct *t) { }
#endif /* !CONFIG_SCHED_MM_CID */

static DEFINE_PER_CPU(struct sched_change_ctx, sched_change_ctx);

struct sched_change_ctx *sched_change_begin(struct task_struct *p, unsigned int flags)
{
	struct sched_change_ctx *ctx = this_cpu_ptr(&sched_change_ctx);
	struct rq *rq = task_rq(p);

	/*
	 * Must exclusively use matched flags since this is both dequeue and
	 * enqueue.
	 */
	WARN_ON_ONCE(flags & 0xFFFF0000);

	/* Account the old policy and effective priority before changing either. */
	if (rq->curr == p && p != rq->idle) {
		update_rq_clock(rq);
		update_curr(rq, p);
	}

	*ctx = (struct sched_change_ctx){
		.p = p,
		.rank = task_sched_prio(p),
		.flags = flags,
		/* A GRQ waiter is detached for the duration of this change. */
		.queued = task_on_rq_queued(p) || task_on_rq_preempt(p) ||
			  task_on_rq_migrating(p),
		.running = (p == rq->curr),
		.was_rr = p->policy == SCHED_RR,
	};

	return ctx;
}

void sched_change_end(struct sched_change_ctx *ctx)
{
	struct task_struct *p = ctx->p;
	struct rq *rq = task_rq(p);
	int cpu = cpu_of(rq), prio = task_sched_prio(p);

	/* Keep the requested RT position until the next actual switch-in. */
	if (!ctx->running && ctx->queued && ctx->rank != prio)
		mark_waiter(p, local_clock(), rt_task(p) && (ctx->flags & ENQUEUE_HEAD));

	/* A detached GRQ task will be re-placed by __task_modify_unlock(). */
	if (ctx->running) {
		int limit = prio;
#ifdef CONFIG_SCHED_HRTICK
		bool rr = p->policy == SCHED_RR;

		if (rr)
			hrtick_rr_publish(rq);
		hrtick_rr_update(cpu, ctx->was_rr, rr);
		limit += rr;
#endif

		if (update_sched_cpu_prio(cpu, prio))
			smp_mb__after_atomic(); /* Publish the rank before testing the GRQ. */
		leave_rank(rq, ctx->rank, ctx->was_rr, p);
		if (!is_preempt_list_empty(cpu) || srq_has_below(cpu, limit))
			resched_curr(rq);
		sched_update_tick_dependency(rq);
	} else if (task_on_rq_preempt(p)) {
		if (p->local_prio >= 0 && p->local_prio != prio) {
			local_dequeue(rq, p);
			local_enqueue(rq, p, prio);
		}
		if (prio < task_sched_prio(rq->curr)) {
			if (prio < READ_ONCE(cpu_prio(cpu)))
				update_sched_cpu_prio(cpu, prio);
			resched_curr(rq);
		} else {
			sched_update_tick_dependency(rq);
			hrtick_rr_peer(rq, prio);
		}
	}
}
