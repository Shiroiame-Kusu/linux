// SPDX-License-Identifier: GPL-2.0
/*
 * CPUFreq governor based on scheduler-provided CPU utilization data.
 *
 * Copyright (C) 2016, Intel Corporation
 * Author: Rafael J. Wysocki <rafael.j.wysocki@intel.com>
 */
#include <uapi/linux/sched/types.h>
#include "sched.h"

#define IOWAIT_BOOST_MIN	(SCHED_CAPACITY_SCALE / 8)

struct sugov_tunables {
	struct gov_attr_set	attr_set;
	unsigned int		rate_limit_us;
};

struct sugov_policy {
	struct cpufreq_policy	*policy;

	struct sugov_tunables	*tunables;
	struct list_head	tunables_hook;

	raw_spinlock_t		update_lock;
	u64			last_freq_update_time;
	s64			freq_update_delay_ns;
	unsigned int		next_freq;
	unsigned int		cached_raw_freq;

	/* The next fields are only needed if fast switch cannot be used: */
	struct			irq_work irq_work;
	struct			kthread_work work;
	struct			mutex work_lock;
	struct			kthread_worker worker;
	struct task_struct	*thread;
	bool			work_in_progress;

	bool			limits_changed;
	bool			need_freq_update;
};

struct sugov_cpu {
	struct update_util_data	update_util;
	struct sugov_policy	*sg_policy;
	unsigned int		cpu;

	bool			iowait_boost_pending;
	unsigned int		iowait_boost;
	u64			last_update;
#ifdef CONFIG_SCHED_ALT
	u64			last_sample;
	/* Short bursts without a full load sample, under rq->lock. */
	u64			busy_start;
	u64			duty_start;
	u64			busy_time;
	unsigned long		duty_util;
	/* Completed measurement visible to siblings under update_lock. */
	unsigned long		shared_duty;
	u64			duty_stamp;
#endif

	unsigned long		util;
	unsigned long		bw_min;
	unsigned long		bw_max;
#ifdef CONFIG_SCHED_ALT
	/* Zero until the first direct request, or after a frequency fallback. */
	unsigned long		perf_capacity;
#endif

	/* The field below is for single-CPU policies only: */
#ifdef CONFIG_NO_HZ_COMMON
	unsigned long		saved_idle_calls;
#endif
#if defined(CONFIG_SCHED_ALT) && defined(CONFIG_NO_HZ_FULL)
	bool			busy_retried;
	bool			busy_active;
	bool			busy_restart;
	bool			remote_rejected;
	unsigned int		busy_freq;
	struct hrtimer		busy_timer;
	struct irq_work		busy_work;
#endif
};

static DEFINE_PER_CPU(struct sugov_cpu, sugov_cpu);

#ifdef CONFIG_SCHED_ALT
static bool sugov_hook_active(struct sugov_cpu *sg_cpu, int cpu)
{
	struct update_util_data *data;

	data = rcu_dereference_sched(*per_cpu_ptr(&cpufreq_update_util_data, cpu));
	if (data != &sg_cpu->update_util)
		return false;
	/* The comparison with a known address can break the dependency. */
	smp_acquire__after_ctrl_dep();
	return true;
}

static u64 sugov_duty_window(struct sugov_policy *sg_policy)
{
	return max_t(u64, RQ_LOAD_WINDOW_NS, READ_ONCE(sg_policy->freq_update_delay_ns));
}

#ifdef CONFIG_NO_HZ_FULL
/*
 * A CPU leaving idle may lose its tick before it has a full sample.
 * Respect the policy deadline. A sibling can advance that deadline, so
 * allow a deferred sample to follow it once. With a current-frequency
 * reference, only a strictly increasing applied frequency justifies
 * another full-load sample. Slow drivers signal completion in sugov_work().
 */
static u64 sugov_busy_delay(struct sugov_cpu *sg_cpu, u64 time, bool initial)
{
	struct sugov_policy *sg_policy = sg_cpu->sg_policy;
	struct cpufreq_policy *policy = sg_policy->policy;
	bool full, shared = policy_is_shared(policy);
	unsigned int freq, ceiling = READ_ONCE(policy->max);
	u64 earliest;

	if (shared)
		raw_spin_lock(&sg_policy->update_lock);
	freq = sg_policy->next_freq;
	full = sg_cpu->util >= arch_scale_cpu_capacity(sg_cpu->cpu);
	earliest = sg_policy->last_freq_update_time + READ_ONCE(sg_policy->freq_update_delay_ns);
	if (shared)
		raw_spin_unlock(&sg_policy->update_lock);

	if (!initial && sg_cpu->last_sample != time) {
		if (sg_cpu->busy_retried || earliest <= time)
			return 0;
		sg_cpu->busy_retried = true;
		return earliest - time;
	}

	if (initial) {
		if (full && (arch_scale_freq_invariant() || freq >= ceiling) &&
		    !READ_ONCE(sg_policy->limits_changed) &&
		    (!shared || cpu_rq(sg_cpu->cpu)->load_util == U8_MAX))
			return 0;
		sg_cpu->busy_freq = READ_ONCE(policy->cur);
	} else {
		unsigned int applied = READ_ONCE(policy->cur);

		if (!full || !policy->fast_switch_enabled || arch_scale_freq_invariant() ||
		    arch_scale_freq_ref(policy->cpu) || freq >= ceiling ||
		    applied >= ceiling || applied <= sg_cpu->busy_freq)
			return 0;
		sg_cpu->busy_freq = applied;
	}

	sg_cpu->busy_retried = false;
	return earliest > time ? max_t(u64, earliest - time, RQ_LOAD_WINDOW_NS) :
				 RQ_LOAD_WINDOW_NS;
}

static void sugov_arm_busy(struct sugov_cpu *sg_cpu, u64 delay)
{
	enum hrtimer_mode mode = HRTIMER_MODE_REL_HARD;

	/*
	 * Remote capability does not imply a timely remote tick. Let timer
	 * migration prefer a housekeeping CPU when the policy permits it.
	 */
	if (!sg_cpu->sg_policy->policy->dvfs_possible_from_any_cpu)
		mode |= HRTIMER_MODE_PINNED;
	sg_cpu->busy_active = true;
	hrtimer_start(&sg_cpu->busy_timer, ns_to_ktime(delay), mode);
}

/* An active timer off the queue is in its callback or awaiting local IRQ work. */
static bool sugov_busy_imminent(struct sugov_cpu *sg_cpu)
{
	struct hrtimer *timer = &sg_cpu->busy_timer;

	return sg_cpu->busy_active && (!hrtimer_is_queued(timer) ||
				       __hrtimer_get_remaining(timer, true) <= RQ_LOAD_WINDOW_NS);
}

/*
 * A saturated CPU may have stopped both the tick and its busy timer.
 * Force a fresh sample even if a sibling already consumed limits_changed.
 * Allow a full load window after a wake or a change of frequency reference.
 */
static void sugov_restart_busy(struct cpufreq_policy *policy)
{
	int cpu;

	if (!tick_nohz_full_enabled())
		return;

	for_each_cpu_and(cpu, policy->cpus, tick_nohz_full_mask) {
		struct sugov_cpu *sg_cpu = per_cpu_ptr(&sugov_cpu, cpu);
		struct rq *rq = cpu_rq(cpu);

		/* Serialize with idle entry and the next idle-to-busy sample. */
		guard(raw_spinlock_irqsave)(&rq->lock);
		if (rq->curr == rq->idle || !cpu_active(cpu) || !sugov_hook_active(sg_cpu, cpu))
			continue;

		sg_cpu->busy_retried = false;
		sg_cpu->busy_freq = READ_ONCE(policy->cur);
		/* Repeated changes must not postpone an imminent sample. */
		if (sg_cpu->busy_restart || sugov_busy_imminent(sg_cpu))
			continue;
		if (policy->dvfs_possible_from_any_cpu || cpu == smp_processor_id()) {
			sugov_arm_busy(sg_cpu, RQ_LOAD_WINDOW_NS);
		} else {
			/* Only the owner can start its pinned timer. */
			sg_cpu->busy_restart = true;
			irq_work_queue_on(&sg_cpu->busy_work, cpu);
		}
	}
}

static void sugov_sample_busy(struct sugov_cpu *sg_cpu)
{
	struct rq *rq = cpu_rq(sg_cpu->cpu);
	u64 delay;

	guard(raw_spinlock)(&rq->lock);
	if (rq->curr == rq->idle || !cpu_active(sg_cpu->cpu) ||
	    !sugov_hook_active(sg_cpu, sg_cpu->cpu))
		return;
	if (sg_cpu->busy_restart) {
		sg_cpu->busy_restart = false;
		/* The pinned timer may have caught up before the owner IRQ. */
		if (!sugov_busy_imminent(sg_cpu)) {
			sugov_arm_busy(sg_cpu, RQ_LOAD_WINDOW_NS);
			return;
		}
	}
	/*
	 * Idle entry cannot wait on a callback taking this lock. If the
	 * CPU woke again, a newly queued timer owns the next sample.
	 */
	if (!sg_cpu->busy_active || hrtimer_is_queued(&sg_cpu->busy_timer))
		return;

	sg_cpu->remote_rejected = false;
	sugov_refresh_busy(rq);
	/* The housekeeping CPU's hook may have changed since the attempt. */
	if (sg_cpu->remote_rejected && sg_cpu->cpu != smp_processor_id()) {
		irq_work_queue_on(&sg_cpu->busy_work, sg_cpu->cpu);
		return;
	}
	sg_cpu->busy_active = false;
	delay = sugov_busy_delay(sg_cpu, rq->clock, false);
	if (delay)
		sugov_arm_busy(sg_cpu, delay);
}

static void sugov_busy_work(struct irq_work *work)
{
	sugov_sample_busy(container_of(work, struct sugov_cpu, busy_work));
}

static enum hrtimer_restart sugov_busy_timer(struct hrtimer *timer)
{
	sugov_sample_busy(container_of(timer, struct sugov_cpu, busy_timer));
	return HRTIMER_NORESTART;
}
#endif

/*
 * A train of short bursts can miss every tick and end before each delayed
 * sample. Idle-exit samples alone can only raise the request. After
 * consecutive short bursts, sample complete idle-to-idle cycles here,
 * after the work has run, without adding a periodic timer.
 */
void sugov_update_idle(u64 time)
{
	struct sugov_cpu *sg_cpu = this_cpu_ptr(&sugov_cpu);
	unsigned long capacity;
	u64 elapsed;

	if (!sugov_hook_active(sg_cpu, smp_processor_id()))
		return;
#ifdef CONFIG_NO_HZ_FULL
	/* Never wait for a callback taking rq->lock. Stop drains it fully. */
	if (tick_nohz_full_cpu(sg_cpu->cpu)) {
		sg_cpu->busy_active = false;
		sg_cpu->busy_restart = false;
		hrtimer_try_to_cancel(&sg_cpu->busy_timer);
	}
#endif
	/*
	 * A tick partway through a sub-ms burst can miss the idle portion
	 * of every cycle. Only discard the window after a sample with a
	 * full window of active history, as for the delayed busy sample.
	 */
	if (!sg_cpu->busy_start || sg_cpu->last_sample >= sg_cpu->busy_start + RQ_LOAD_WINDOW_NS) {
		sg_cpu->duty_start = 0;
		sg_cpu->busy_time = 0;
		return;
	}
	if (!sg_cpu->duty_start) {
		sg_cpu->duty_start = time;
		return;
	}

	sg_cpu->busy_time += time - sg_cpu->busy_start;
	elapsed = time - sg_cpu->duty_start;
	if (elapsed < sugov_duty_window(sg_cpu->sg_policy))
		return;

	/*
	 * rq_load_update() already published zero for idle. Pass the duty
	 * to this callback. A shared policy retains its own copy under
	 * update_lock so siblings never read this temporary field.
	 */
	capacity = arch_scale_cpu_capacity(sg_cpu->cpu);
	sg_cpu->duty_util = mul_u64_u64_div_u64_roundup(sg_cpu->busy_time, capacity, elapsed);
	sg_cpu->update_util.func(&sg_cpu->update_util, time, 0);
	sg_cpu->duty_util = 0;
	sg_cpu->duty_start = time;
	sg_cpu->busy_time = 0;
}

/*
 * Called locally under rq->lock on an idle-to-busy transition. A train
 * of bursts can evade every periodic tick. last_update records even
 * remote I/O requests the driver rejected, so throttle the extra calls
 * against actual samples and previous local attempts instead.
 */
void sugov_update_busy(u64 time)
{
	struct sugov_cpu *sg_cpu = this_cpu_ptr(&sugov_cpu);
	bool pending;

	if (!sugov_hook_active(sg_cpu, smp_processor_id()))
		return;
	sg_cpu->busy_start = time;
	/* A rejected I/O request can carry a boost even with no load history. */
	pending = sg_cpu->last_update > sg_cpu->last_sample &&
		  time - sg_cpu->last_update <= TICK_NSEC;
	if ((time - sg_cpu->last_sample >= RQ_LOAD_WINDOW_NS &&
	     (this_rq()->load_util || pending)) ||
	    READ_ONCE(sg_cpu->sg_policy->limits_changed)) {
		sg_cpu->last_sample = time;
		sg_cpu->update_util.func(&sg_cpu->update_util, time, SCHED_CPUFREQ_IDLE_EXIT);
	}
#ifdef CONFIG_NO_HZ_FULL
	if (tick_nohz_full_cpu(sg_cpu->cpu)) {
		u64 delay = sugov_busy_delay(sg_cpu, time, true);

		if (delay)
			sugov_arm_busy(sg_cpu, delay);
	}
#endif
}
#endif

/************************ Governor internals ***********************/

static void sugov_update_rate_limit_us(struct sugov_policy *sg_policy)
{
	/*
	 * Cast rate_limit_us before multiplication to force 64-bit arithmetic.
	 * Otherwise, on 32-bit platforms, both operands are converted to
	 * 32-bit unsigned long and the multiplication may overflow.
	 */
	WRITE_ONCE(sg_policy->freq_update_delay_ns,
		   (s64)sg_policy->tunables->rate_limit_us * NSEC_PER_USEC);
}

static void sugov_update_rate_limit_us_sync(struct sugov_policy *sg_policy)
{
	/*
	 * Serialize with rate_limit_us_store() to prevent this path from using
	 * a stale rate limit tunable value to set the limit for the given
	 * policy.
	 */
	guard(mutex)(&sg_policy->tunables->attr_set.update_lock);

	sugov_update_rate_limit_us(sg_policy);
}

static bool sugov_should_update_freq(struct sugov_cpu *sg_cpu, u64 time)
{
	struct sugov_policy *sg_policy = sg_cpu->sg_policy;
	s64 delta_ns;

	/*
	 * Since cpufreq_update_util() is called with rq->lock held for
	 * the @target_cpu, our per-CPU data is fully serialized.
	 *
	 * However, drivers cannot in general deal with cross-CPU
	 * requests, so while get_next_freq() will work, our
	 * sugov_update_commit() call may not for the fast switching platforms.
	 *
	 * Hence stop here for remote requests if they aren't supported
	 * by the hardware, as calculating the frequency is pointless if
	 * we cannot in fact act on it.
	 *
	 * This is needed on the slow switching platforms too to prevent CPUs
	 * going offline from leaving stale IRQ work items behind.
	 */
	if (!cpufreq_this_cpu_can_update(sg_policy->policy)) {
#if defined(CONFIG_SCHED_ALT) && defined(CONFIG_NO_HZ_FULL)
		sg_cpu->remote_rejected = true;
#endif
		return false;
	}

	if (unlikely(READ_ONCE(sg_policy->limits_changed))) {
		WRITE_ONCE(sg_policy->limits_changed, false);
		sg_policy->need_freq_update = true;

		/*
		 * The above limits_changed update must occur before the reads
		 * of policy limits in cpufreq_driver_resolve_freq() or a policy
		 * limits update might be missed, so use a memory barrier to
		 * ensure it.
		 *
		 * This pairs with the write memory barrier in sugov_limits().
		 */
		smp_mb();

		return true;
	} else if (sg_policy->need_freq_update) {
		/* ignore_dl_rate_limit() wants a new frequency to be found. */
		return true;
	}

	delta_ns = time - sg_policy->last_freq_update_time;

	return delta_ns >= READ_ONCE(sg_policy->freq_update_delay_ns);
}

static bool sugov_update_next_freq(struct sugov_policy *sg_policy, u64 time,
				   unsigned int next_freq)
{
	if (sg_policy->need_freq_update) {
		sg_policy->need_freq_update = false;
		/*
		 * The policy limits have changed, but if the return value of
		 * cpufreq_driver_resolve_freq() after applying the new limits
		 * is still equal to the previously selected frequency, the
		 * driver callback need not be invoked unless the driver
		 * specifically wants that to happen on every update of the
		 * policy limits.
		 */
		if (sg_policy->next_freq == next_freq &&
		    !cpufreq_driver_test_flags(CPUFREQ_NEED_UPDATE_LIMITS))
			return false;
	} else if (sg_policy->next_freq == next_freq) {
		return false;
	}

	sg_policy->next_freq = next_freq;
	sg_policy->last_freq_update_time = time;

	return true;
}

static void sugov_deferred_update(struct sugov_policy *sg_policy)
{
	if (!sg_policy->work_in_progress) {
		sg_policy->work_in_progress = true;
		irq_work_queue(&sg_policy->irq_work);
	}
}

/**
 * get_capacity_ref_freq - get the reference frequency that has been used to
 * correlate frequency and compute capacity for a given cpufreq policy. We use
 * the CPU managing it for the arch_scale_freq_ref() call in the function.
 * @policy: the cpufreq policy of the CPU in question.
 *
 * Return: the reference CPU frequency to compute a capacity.
 */
static __always_inline
unsigned long get_capacity_ref_freq(struct cpufreq_policy *policy)
{
	unsigned int freq = arch_scale_freq_ref(policy->cpu);

	if (freq)
		return freq;

	if (arch_scale_freq_invariant())
		return policy->cpuinfo.max_freq;

	/*
	 * Apply a 25% margin so that we select a higher frequency than
	 * the current one before the CPU is fully busy:
	 */
	return policy->cur + (policy->cur >> 2);
}

static inline bool sugov_wake_sample(struct sugov_cpu *sg_cpu, u64 time, unsigned int flags)
{
#ifdef CONFIG_SCHED_ALT
	/* An early tick still contains pre-wake idle history. */
	return (flags & SCHED_CPUFREQ_IDLE_EXIT) ||
	       (!sg_cpu->duty_util && time - sg_cpu->busy_start < RQ_LOAD_WINDOW_NS);
#else
	return false;
#endif
}

/* Only the CPU whose rq lock we hold can supply a duty measurement. */
static inline unsigned long sugov_duty_util(struct sugov_cpu *sg_cpu)
{
#ifdef CONFIG_SCHED_ALT
	return sg_cpu->duty_util;
#else
	return 0;
#endif
}

/**
 * get_next_freq - Compute a new frequency for a given cpufreq policy.
 * @sg_policy: schedutil policy object to compute the new frequency for.
 * @util: Current CPU utilization.
 * @max: CPU capacity.
 * @wake: Only raise the request unless the policy limits changed.
 *
 * If the utilization is frequency-invariant, choose the new frequency to be
 * proportional to it, that is
 *
 * next_freq = C * max_freq * util / max
 *
 * Otherwise, approximate the would-be frequency-invariant utilization by
 * util_raw * (curr_freq / max_freq) which leads to
 *
 * next_freq = C * curr_freq * util_raw / max
 *
 * Take C = 1.25 for the frequency tipping point at (util / max) = 0.8.
 *
 * The lowest driver-supported frequency which is equal or greater than the raw
 * next_freq (as calculated above) is returned, subject to policy min/max and
 * cpufreq driver limitations.
 */
static unsigned int get_next_freq(struct sugov_policy *sg_policy,
				  unsigned long util, unsigned long max,
				  bool wake)
{
	struct cpufreq_policy *policy = sg_policy->policy;
	unsigned int freq;

	freq = get_capacity_ref_freq(policy);
	freq = map_util_freq(util, freq, max);

	if (freq == sg_policy->cached_raw_freq && !sg_policy->need_freq_update)
		return sg_policy->next_freq;

	/*
	 * The wake sample includes idle decay but little of the new work.
	 * Keep the old request and its cache intact for the first full
	 * sample. If limits changed, resolve the request against them.
	 */
	if (wake) {
		unsigned int prev = sg_policy->next_freq ?: READ_ONCE(policy->cur);

		if (freq <= prev && !sg_policy->need_freq_update)
			return sg_policy->next_freq;
		freq = max(freq, prev);
	}

	sg_policy->cached_raw_freq = freq;
	return cpufreq_driver_resolve_freq(policy, freq);
}

unsigned long sugov_effective_cpu_perf(int cpu, unsigned long actual,
				 unsigned long min,
				 unsigned long max)
{
	/* Add dvfs headroom to actual utilization */
	actual = map_util_perf(actual);
	/* Actually we don't need to target the max performance */
	if (actual < max)
		max = actual;

	/*
	 * Ensure at least minimum performance while providing more compute
	 * capacity when possible.
	 */
	return max(min, max);
}

static void sugov_get_util(struct sugov_cpu *sg_cpu, unsigned long boost)
{
#ifndef CONFIG_SCHED_ALT
	unsigned long min, max, util = scx_cpuperf_target(sg_cpu->cpu);

	if (!scx_switched_all())
		util += cpu_util_cfs_boost(sg_cpu->cpu);
	util = effective_cpu_util(sg_cpu->cpu, util, &min, &max);
#else
	/* ALT has no bandwidth clamps. Allow the full range for adjust_perf(). */
	unsigned long min = 0, max = arch_scale_cpu_capacity(sg_cpu->cpu);
	unsigned long util = rq_load_util(cpu_rq(sg_cpu->cpu), max);
#endif
	util = max(util, boost);
	sg_cpu->bw_min = min;
	sg_cpu->bw_max = max;
	sg_cpu->util = sugov_effective_cpu_perf(sg_cpu->cpu, util, min, max);
}

/**
 * sugov_iowait_reset() - Reset the IO boost status of a CPU.
 * @sg_cpu: the sugov data for the CPU to boost
 * @time: the update time from the caller
 * @set_iowait_boost: true if an IO boost has been requested
 *
 * The IO wait boost of a task is disabled after a tick since the last update
 * of a CPU. If a new IO wait boost is requested after more then a tick, then
 * we enable the boost starting from IOWAIT_BOOST_MIN, which improves energy
 * efficiency by ignoring sporadic wakeups from IO.
 */
static bool sugov_iowait_reset(struct sugov_cpu *sg_cpu, u64 time,
			       bool set_iowait_boost)
{
	s64 delta_ns = time - sg_cpu->last_update;

	/* Reset boost only if a tick has elapsed since last request */
	if (delta_ns <= TICK_NSEC)
		return false;

	sg_cpu->iowait_boost = set_iowait_boost ? IOWAIT_BOOST_MIN : 0;
	sg_cpu->iowait_boost_pending = set_iowait_boost;

	return true;
}

/**
 * sugov_iowait_boost() - Updates the IO boost status of a CPU.
 * @sg_cpu: the sugov data for the CPU to boost
 * @time: the update time from the caller
 * @flags: SCHED_CPUFREQ_IOWAIT if the task is waking up after an IO wait
 *
 * Each time a task wakes up after an IO operation, the CPU utilization can be
 * boosted to a certain utilization which doubles at each "frequent and
 * successive" wakeup from IO, ranging from IOWAIT_BOOST_MIN to the utilization
 * of the maximum OPP.
 *
 * To keep doubling, an IO boost has to be requested at least once per tick,
 * otherwise we restart from the utilization of the minimum OPP.
 */
static void sugov_iowait_boost(struct sugov_cpu *sg_cpu, u64 time,
			       unsigned int flags)
{
	bool set_iowait_boost = flags & SCHED_CPUFREQ_IOWAIT;

	/* Reset boost if the CPU appears to have been idle enough */
	if (sg_cpu->iowait_boost &&
	    sugov_iowait_reset(sg_cpu, time, set_iowait_boost))
		return;

	/* Boost only tasks waking up after IO */
	if (!set_iowait_boost)
		return;

	/* Ensure boost doubles only one time at each request */
	if (sg_cpu->iowait_boost_pending)
		return;
	sg_cpu->iowait_boost_pending = true;

	/* Double the boost at each request */
	if (sg_cpu->iowait_boost) {
		sg_cpu->iowait_boost =
			min_t(unsigned int, sg_cpu->iowait_boost << 1, SCHED_CAPACITY_SCALE);
		return;
	}

	/* First wakeup after IO: start with minimum boost */
	sg_cpu->iowait_boost = IOWAIT_BOOST_MIN;
}

/**
 * sugov_iowait_apply() - Apply the IO boost to a CPU.
 * @sg_cpu: the sugov data for the cpu to boost
 * @time: the update time from the caller
 * @max_cap: the max CPU capacity
 *
 * A CPU running a task which woken up after an IO operation can have its
 * utilization boosted to speed up the completion of those IO operations.
 * The IO boost value is increased each time a task wakes up from IO, in
 * sugov_iowait_boost(), and it's instead decreased by this function,
 * each time an increase has not been requested (!iowait_boost_pending).
 *
 * A CPU which also appears to have been idle for at least one tick has also
 * its IO boost utilization reset.
 *
 * This mechanism is designed to boost high frequently IO waiting tasks, while
 * being more conservative on tasks which does sporadic IO operations.
 */
static unsigned long sugov_iowait_apply(struct sugov_cpu *sg_cpu, u64 time,
			       unsigned long max_cap)
{
	/* No boost currently required */
	if (!sg_cpu->iowait_boost)
		return 0;

	/* Reset boost if the CPU appears to have been idle enough */
	if (sugov_iowait_reset(sg_cpu, time, false))
		return 0;

	if (!sg_cpu->iowait_boost_pending) {
		/*
		 * No boost pending; reduce the boost value.
		 */
		sg_cpu->iowait_boost >>= 1;
		if (sg_cpu->iowait_boost < IOWAIT_BOOST_MIN) {
			sg_cpu->iowait_boost = 0;
			return 0;
		}
	}

	sg_cpu->iowait_boost_pending = false;

	/*
	 * sg_cpu->util is already in capacity scale; convert iowait_boost
	 * into the same scale so we can compare.
	 */
	return (sg_cpu->iowait_boost * max_cap) >> SCHED_CAPACITY_SHIFT;
}

#ifdef CONFIG_NO_HZ_COMMON
static bool sugov_hold_freq(struct sugov_cpu *sg_cpu)
{
	unsigned long idle_calls;
	bool ret;

#ifndef CONFIG_SCHED_ALT
	/*
	 * The heuristics in this function is for the fair class. For SCX, the
	 * performance target comes directly from the BPF scheduler. Let's just
	 * follow it.
	 */
	if (scx_switched_all())
		return false;
#else
	/* The measured interval includes idle even with periodic ticks. */
	if (sg_cpu->duty_util)
		return false;
#endif /* !CONFIG_SCHED_ALT */

	/* if capped by uclamp_max, always update to be in compliance */
	if (uclamp_rq_is_capped(cpu_rq(sg_cpu->cpu)))
		return false;

	/*
	 * Maintain the frequency if the CPU has not been idle recently, as
	 * reduction is likely to be premature.
	 */
	idle_calls = tick_nohz_get_idle_calls_cpu(sg_cpu->cpu);
	ret = idle_calls == sg_cpu->saved_idle_calls;

	sg_cpu->saved_idle_calls = idle_calls;
	return ret;
}
#else /* !CONFIG_NO_HZ_COMMON: */
static inline bool sugov_hold_freq(struct sugov_cpu *sg_cpu) { return false; }
#endif /* !CONFIG_NO_HZ_COMMON */

/*
 * Make sugov_should_update_freq() ignore the rate limit when DL
 * has increased the utilization.
 */
static inline void ignore_dl_rate_limit(struct sugov_cpu *sg_cpu)
{
#ifndef CONFIG_SCHED_ALT
	if (cpu_bw_dl(cpu_rq(sg_cpu->cpu)) > sg_cpu->bw_min)
		sg_cpu->sg_policy->need_freq_update = true;
#endif
}

static inline bool sugov_update_single_common(struct sugov_cpu *sg_cpu,
					      u64 time, unsigned long max_cap,
					      unsigned int flags)
{
	unsigned long boost;

	sugov_iowait_boost(sg_cpu, time, flags);
	sg_cpu->last_update = time;

	ignore_dl_rate_limit(sg_cpu);

	if (!sugov_should_update_freq(sg_cpu, time))
		return false;

#ifdef CONFIG_SCHED_ALT
	sg_cpu->last_sample = time;
#endif
	boost = sugov_iowait_apply(sg_cpu, time, max_cap);
	sugov_get_util(sg_cpu, max(boost, sugov_duty_util(sg_cpu)));

	return true;
}

static void sugov_update_single_freq(struct update_util_data *hook, u64 time,
				     unsigned int flags)
{
	struct sugov_cpu *sg_cpu = container_of(hook, struct sugov_cpu, update_util);
	struct sugov_policy *sg_policy = sg_cpu->sg_policy;
	unsigned int cached_freq = sg_policy->cached_raw_freq;
	bool wake = sugov_wake_sample(sg_cpu, time, flags);
	unsigned long max_cap;
	unsigned int next_f;

	max_cap = arch_scale_cpu_capacity(sg_cpu->cpu);

	if (!sugov_update_single_common(sg_cpu, time, max_cap, flags))
		return;

	next_f = get_next_freq(sg_policy, sg_cpu->util, max_cap, wake);

	if (!wake && sugov_hold_freq(sg_cpu) && next_f < sg_policy->next_freq &&
	    !sg_policy->need_freq_update) {
		next_f = sg_policy->next_freq;

		/* Restore cached freq as next_freq has changed */
		sg_policy->cached_raw_freq = cached_freq;
	}

	if (!sugov_update_next_freq(sg_policy, time, next_f))
		return;

	/*
	 * This code runs under rq->lock for the target CPU, so it won't run
	 * concurrently on two different CPUs for the same target and it is not
	 * necessary to acquire the lock in the fast switch case.
	 */
	if (sg_policy->policy->fast_switch_enabled) {
		cpufreq_driver_fast_switch(sg_policy->policy, next_f);
	} else {
		raw_spin_lock(&sg_policy->update_lock);
		sugov_deferred_update(sg_policy);
		raw_spin_unlock(&sg_policy->update_lock);
	}
}

static void sugov_update_single_perf(struct update_util_data *hook, u64 time,
				     unsigned int flags)
{
	struct sugov_cpu *sg_cpu = container_of(hook, struct sugov_cpu, update_util);
	struct sugov_policy *sg_policy = sg_cpu->sg_policy;
	unsigned long prev_util = sg_cpu->util;
	bool wake = sugov_wake_sample(sg_cpu, time, flags);
#ifdef CONFIG_SCHED_ALT
	unsigned long prev_min = sg_cpu->bw_min, prev_max = sg_cpu->bw_max;
#endif
	unsigned long max_cap;

	/*
	 * Fall back to the "frequency" path if frequency invariance is not
	 * supported, because the direct mapping between the utilization and
	 * the performance levels depends on the frequency invariance.
	 */
	if (!arch_scale_freq_invariant()) {
#ifdef CONFIG_SCHED_ALT
		sg_cpu->perf_capacity = 0;
#endif
		sugov_update_single_freq(hook, time, flags);
		return;
	}

	max_cap = arch_scale_cpu_capacity(sg_cpu->cpu);

	if (!sugov_update_single_common(sg_cpu, time, max_cap, flags))
		return;

#ifdef CONFIG_SCHED_ALT
	if (wake) {
		if (!sg_cpu->perf_capacity) {
			struct cpufreq_policy *policy = sg_policy->policy;
			unsigned int max_freq = READ_ONCE(policy->cpuinfo.max_freq);
			unsigned int cur = min(READ_ONCE(policy->cur), max_freq);

			if (max_freq)
				prev_util = div_u64((u64)cur * max_cap, max_freq);
		}
		sg_cpu->util = max(sg_cpu->util, prev_util);
	}
#endif
	if (!wake && sugov_hold_freq(sg_cpu) && sg_cpu->util < prev_util)
		sg_cpu->util = prev_util;

#ifdef CONFIG_SCHED_ALT
	/*
	 * Reissuing the same request restarts the rate limit. A wake can
	 * keep the initial frequency floor, but a duty sample must match
	 * all four arguments of a previous adjust_perf() call.
	 */
	if (!sg_policy->need_freq_update && sg_cpu->util == prev_util &&
	    (wake || sg_cpu->duty_util)) {
		if (!sg_cpu->perf_capacity && wake)
			return;
		if (sg_cpu->perf_capacity == max_cap && sg_cpu->bw_min == prev_min &&
		    sg_cpu->bw_max == prev_max)
			return;
	}
	sg_cpu->perf_capacity = max_cap;
#endif

	cpufreq_driver_adjust_perf(sg_policy->policy, sg_cpu->bw_min,
				   sg_cpu->util, sg_cpu->bw_max, max_cap);

	sg_policy->need_freq_update = false;
	sg_policy->last_freq_update_time = time;
}

static unsigned int sugov_next_freq_shared(struct sugov_cpu *sg_cpu, u64 time,
					   unsigned int flags)
{
	struct sugov_policy *sg_policy = sg_cpu->sg_policy;
	struct cpufreq_policy *policy = sg_policy->policy;
#ifdef CONFIG_SCHED_ALT
	u64 max_age = 2 * sugov_duty_window(sg_policy);
#endif
	unsigned long util = 0, max_cap;
	unsigned int j;

	max_cap = arch_scale_cpu_capacity(sg_cpu->cpu);

	for_each_cpu(j, policy->cpus) {
		struct sugov_cpu *j_sg_cpu = &per_cpu(sugov_cpu, j);
		unsigned long boost;

		boost = sugov_iowait_apply(j_sg_cpu, time, max_cap);
#ifdef CONFIG_SCHED_ALT
		if (time < j_sg_cpu->duty_stamp + max_age)
			boost = max(boost, j_sg_cpu->shared_duty);
		else if (j_sg_cpu->shared_duty)
			j_sg_cpu->shared_duty = 0;
#endif
		sugov_get_util(j_sg_cpu, boost);

		util = max(j_sg_cpu->util, util);
	}

	return get_next_freq(sg_policy, util, max_cap, sugov_wake_sample(sg_cpu, time, flags));
}

static void
sugov_update_shared(struct update_util_data *hook, u64 time, unsigned int flags)
{
	struct sugov_cpu *sg_cpu = container_of(hook, struct sugov_cpu, update_util);
	struct sugov_policy *sg_policy = sg_cpu->sg_policy;
	unsigned int next_f;

	raw_spin_lock(&sg_policy->update_lock);

#ifdef CONFIG_SCHED_ALT
	/*
	 * Publish before the rate check. Another CPU can be the next one
	 * allowed to update, while this CPU is between bursts. Allow one
	 * window of skew between the siblings' completed measurements.
	 */
	if (sg_cpu->duty_util) {
		sg_cpu->shared_duty = sg_cpu->duty_util;
		sg_cpu->duty_stamp = time;
	}
#endif

	sugov_iowait_boost(sg_cpu, time, flags);
	sg_cpu->last_update = time;

	ignore_dl_rate_limit(sg_cpu);

	if (sugov_should_update_freq(sg_cpu, time)) {
#ifdef CONFIG_SCHED_ALT
		sg_cpu->last_sample = time;
#endif
		next_f = sugov_next_freq_shared(sg_cpu, time, flags);

		if (!sugov_update_next_freq(sg_policy, time, next_f))
			goto unlock;

		if (sg_policy->policy->fast_switch_enabled) {
#if defined(CONFIG_SCHED_ALT) && defined(CONFIG_NO_HZ_FULL)
			/*
			 * A sibling may have lowered the policy since idle exit.
			 * Compare this step with the actual reference used under
			 * update_lock, even if both are below the wake frequency.
			 */
			if (sg_cpu->busy_active)
				sg_cpu->busy_freq = READ_ONCE(sg_policy->policy->cur);
#endif
			cpufreq_driver_fast_switch(sg_policy->policy, next_f);
		} else {
			sugov_deferred_update(sg_policy);
		}
	}
unlock:
	raw_spin_unlock(&sg_policy->update_lock);
}

static void sugov_work(struct kthread_work *work)
{
	struct sugov_policy *sg_policy = container_of(work, struct sugov_policy, work);
	struct cpufreq_policy *policy = sg_policy->policy;
	unsigned int freq, prev __maybe_unused;
	unsigned long flags;

	/*
	 * Hold sg_policy->update_lock shortly to handle the case where:
	 * in case sg_policy->next_freq is read here, and then updated by
	 * sugov_deferred_update() just before work_in_progress is set to false
	 * here, we may miss queueing the new update.
	 *
	 * Note: If a work was queued after the update_lock is released,
	 * sugov_work() will just be called again by kthread_work code; and the
	 * request will be proceed before the sugov thread sleeps.
	 */
	raw_spin_lock_irqsave(&sg_policy->update_lock, flags);
	freq = sg_policy->next_freq;
	sg_policy->work_in_progress = false;
	raw_spin_unlock_irqrestore(&sg_policy->update_lock, flags);

	mutex_lock(&sg_policy->work_lock);
	prev = policy->cur;
	__cpufreq_driver_target(policy, freq, CPUFREQ_RELATION_L);
	mutex_unlock(&sg_policy->work_lock);
#if defined(CONFIG_SCHED_ALT) && defined(CONFIG_NO_HZ_FULL)
	/*
	 * A completed upward step changes the reference for the next sample.
	 * Never poll a slow driver from a timer while it is applying the request.
	 */
	if (tick_nohz_full_enabled() && !arch_scale_freq_invariant() &&
	    !arch_scale_freq_ref(policy->cpu) && READ_ONCE(policy->cur) > prev &&
	    READ_ONCE(policy->cur) < READ_ONCE(policy->max))
		sugov_restart_busy(policy);
#endif
}

static void sugov_irq_work(struct irq_work *irq_work)
{
	struct sugov_policy *sg_policy;

	sg_policy = container_of(irq_work, struct sugov_policy, irq_work);

	kthread_queue_work(&sg_policy->worker, &sg_policy->work);
}

/************************** sysfs interface ************************/

static struct sugov_tunables *global_tunables;
static DEFINE_MUTEX(global_tunables_lock);

static inline struct sugov_tunables *to_sugov_tunables(struct gov_attr_set *attr_set)
{
	return container_of(attr_set, struct sugov_tunables, attr_set);
}

static ssize_t rate_limit_us_show(struct gov_attr_set *attr_set, char *buf)
{
	struct sugov_tunables *tunables = to_sugov_tunables(attr_set);

	return sysfs_emit(buf, "%u\n", tunables->rate_limit_us);
}

static ssize_t
rate_limit_us_store(struct gov_attr_set *attr_set, const char *buf, size_t count)
{
	struct sugov_tunables *tunables = to_sugov_tunables(attr_set);
	struct sugov_policy *sg_policy;
	unsigned int rate_limit_us;

	if (kstrtouint(buf, 10, &rate_limit_us))
		return -EINVAL;

	tunables->rate_limit_us = rate_limit_us;

	list_for_each_entry(sg_policy, &attr_set->policy_list, tunables_hook)
		sugov_update_rate_limit_us(sg_policy);

	return count;
}

static struct governor_attr rate_limit_us = __ATTR_RW(rate_limit_us);

static struct attribute *sugov_attrs[] = {
	&rate_limit_us.attr,
	NULL
};
ATTRIBUTE_GROUPS(sugov);

static void sugov_tunables_free(struct kobject *kobj)
{
	struct gov_attr_set *attr_set = to_gov_attr_set(kobj);

	kfree(to_sugov_tunables(attr_set));
}

static const struct kobj_type sugov_tunables_ktype = {
	.default_groups = sugov_groups,
	.sysfs_ops = &governor_sysfs_ops,
	.release = &sugov_tunables_free,
};

/********************** cpufreq governor interface *********************/

static struct cpufreq_governor schedutil_gov;

static struct sugov_policy *sugov_policy_alloc(struct cpufreq_policy *policy)
{
	struct sugov_policy *sg_policy;

	sg_policy = kzalloc_obj(*sg_policy);
	if (!sg_policy)
		return NULL;

	sg_policy->policy = policy;
	raw_spin_lock_init(&sg_policy->update_lock);
	return sg_policy;
}

static void sugov_policy_free(struct sugov_policy *sg_policy)
{
	kfree(sg_policy);
}

static int sugov_kthread_create(struct sugov_policy *sg_policy)
{
	struct task_struct *thread;
	struct sched_attr attr = {
		.size		= sizeof(struct sched_attr),
#ifdef CONFIG_SCHED_ALT
		/* ALT has no deadline class. Use the priority of sched_set_fifo(). */
		.sched_policy	= SCHED_FIFO,
		.sched_priority	= MAX_RT_PRIO / 2,
#else
		.sched_policy	= SCHED_DEADLINE,
		.sched_flags	= SCHED_FLAG_SUGOV,
		.sched_nice	= 0,
		.sched_priority	= 0,
		/*
		 * Fake (unused) bandwidth; workaround to "fix"
		 * priority inheritance.
		 */
		.sched_runtime	= NSEC_PER_MSEC,
		.sched_deadline = 10 * NSEC_PER_MSEC,
		.sched_period	= 10 * NSEC_PER_MSEC,
#endif
	};
	struct cpufreq_policy *policy = sg_policy->policy;
	int ret;

	/* kthread only required for slow path */
	if (policy->fast_switch_enabled)
		return 0;

	kthread_init_work(&sg_policy->work, sugov_work);
	kthread_init_worker(&sg_policy->worker);
	thread = kthread_create(kthread_worker_fn, &sg_policy->worker,
				"sugov:%d",
				cpumask_first(policy->related_cpus));
	if (IS_ERR(thread)) {
		pr_err("failed to create sugov thread: %pe\n", thread);
		return PTR_ERR(thread);
	}

	ret = sched_setattr_nocheck(thread, &attr);
	if (ret) {
		kthread_stop(thread);
		pr_warn("%s: failed to set scheduling policy %u: %d\n",
			__func__, attr.sched_policy, ret);
		return ret;
	}

	sg_policy->thread = thread;
	if (policy->dvfs_possible_from_any_cpu)
		set_cpus_allowed_ptr(thread, policy->related_cpus);
	else
		kthread_bind_mask(thread, policy->related_cpus);

	init_irq_work(&sg_policy->irq_work, sugov_irq_work);
	mutex_init(&sg_policy->work_lock);

	wake_up_process(thread);

	return 0;
}

static void sugov_kthread_stop(struct sugov_policy *sg_policy)
{
	/* kthread only required for slow path */
	if (sg_policy->policy->fast_switch_enabled)
		return;

	kthread_flush_worker(&sg_policy->worker);
	kthread_stop(sg_policy->thread);
	mutex_destroy(&sg_policy->work_lock);
}

static struct sugov_tunables *sugov_tunables_alloc(struct sugov_policy *sg_policy)
{
	struct sugov_tunables *tunables;

	tunables = kzalloc_obj(*tunables);
	if (tunables) {
		gov_attr_set_init(&tunables->attr_set, &sg_policy->tunables_hook);
		if (!have_governor_per_policy())
			global_tunables = tunables;
	}
	return tunables;
}

static void sugov_clear_global_tunables(void)
{
	if (!have_governor_per_policy())
		global_tunables = NULL;
}

static int sugov_init(struct cpufreq_policy *policy)
{
	struct sugov_policy *sg_policy;
	struct sugov_tunables *tunables;
	int ret = 0;

	/* State should be equivalent to EXIT */
	if (policy->governor_data)
		return -EBUSY;

	cpufreq_enable_fast_switch(policy);

	sg_policy = sugov_policy_alloc(policy);
	if (!sg_policy) {
		ret = -ENOMEM;
		goto disable_fast_switch;
	}

	ret = sugov_kthread_create(sg_policy);
	if (ret)
		goto free_sg_policy;

	mutex_lock(&global_tunables_lock);

	if (global_tunables) {
		if (WARN_ON(have_governor_per_policy())) {
			ret = -EINVAL;
			goto stop_kthread;
		}
		policy->governor_data = sg_policy;
		sg_policy->tunables = global_tunables;

		gov_attr_set_get(&global_tunables->attr_set, &sg_policy->tunables_hook);
		goto out;
	}

	tunables = sugov_tunables_alloc(sg_policy);
	if (!tunables) {
		ret = -ENOMEM;
		goto stop_kthread;
	}

	tunables->rate_limit_us = cpufreq_policy_transition_delay_us(policy);

	policy->governor_data = sg_policy;
	sg_policy->tunables = tunables;

	ret = kobject_init_and_add(&tunables->attr_set.kobj, &sugov_tunables_ktype,
				   get_governor_parent_kobj(policy), "%s",
				   schedutil_gov.name);
	if (ret)
		goto fail;

out:
	/*
	 * Schedutil is the preferred governor for EAS, so rebuild sched domains
	 * on governor changes to make sure the scheduler knows about them.
	 */
	em_rebuild_sched_domains();
	mutex_unlock(&global_tunables_lock);
	return 0;

fail:
	kobject_put(&tunables->attr_set.kobj);
	policy->governor_data = NULL;
	sugov_clear_global_tunables();

stop_kthread:
	sugov_kthread_stop(sg_policy);
	mutex_unlock(&global_tunables_lock);

free_sg_policy:
	sugov_policy_free(sg_policy);

disable_fast_switch:
	cpufreq_disable_fast_switch(policy);

	pr_err("initialization failed (error %d)\n", ret);
	return ret;
}

static void sugov_exit(struct cpufreq_policy *policy)
{
	struct sugov_policy *sg_policy = policy->governor_data;
	struct sugov_tunables *tunables = sg_policy->tunables;
	unsigned int count;

	mutex_lock(&global_tunables_lock);

	count = gov_attr_set_put(&tunables->attr_set, &sg_policy->tunables_hook);
	policy->governor_data = NULL;
	if (!count)
		sugov_clear_global_tunables();

	mutex_unlock(&global_tunables_lock);

	sugov_kthread_stop(sg_policy);
	sugov_policy_free(sg_policy);
	cpufreq_disable_fast_switch(policy);

	em_rebuild_sched_domains();
}

static int sugov_start(struct cpufreq_policy *policy)
{
	struct sugov_policy *sg_policy = policy->governor_data;
	void (*uu)(struct update_util_data *data, u64 time, unsigned int flags);
	unsigned int cpu;

	sugov_update_rate_limit_us_sync(sg_policy);
	sg_policy->last_freq_update_time	= 0;
	sg_policy->next_freq			= 0;
	sg_policy->work_in_progress		= false;
	sg_policy->limits_changed		= false;
	sg_policy->cached_raw_freq		= 0;

	sg_policy->need_freq_update = cpufreq_driver_test_flags(CPUFREQ_NEED_UPDATE_LIMITS);

	if (policy_is_shared(policy))
		uu = sugov_update_shared;
	else if (policy->fast_switch_enabled && cpufreq_driver_has_adjust_perf())
		uu = sugov_update_single_perf;
	else
		uu = sugov_update_single_freq;

	for_each_cpu(cpu, policy->cpus) {
		struct sugov_cpu *sg_cpu = &per_cpu(sugov_cpu, cpu);

		memset(sg_cpu, 0, sizeof(*sg_cpu));
		sg_cpu->cpu = cpu;
		sg_cpu->sg_policy = sg_policy;
#if defined(CONFIG_SCHED_ALT) && defined(CONFIG_NO_HZ_FULL)
		sg_cpu->busy_work = IRQ_WORK_INIT_HARD(sugov_busy_work);
		hrtimer_setup(&sg_cpu->busy_timer, sugov_busy_timer,
			      CLOCK_MONOTONIC, HRTIMER_MODE_REL_HARD);
#endif
	}

	/*
	 * Publish the hooks only after all per-CPU data is initialized, so a
	 * shared policy's sugov_update_shared() never reads an uninitialized
	 * sibling sugov_cpu.
	 */
	for_each_cpu(cpu, policy->cpus) {
		struct sugov_cpu *sg_cpu = &per_cpu(sugov_cpu, cpu);

		cpufreq_add_update_util_hook(cpu, &sg_cpu->update_util, uu);
#ifdef CONFIG_SCHED_ALT
		/* This is a hint. The callback still verifies the live RCU hook. */
		WRITE_ONCE(cpu_rq(cpu)->sugov_active, true);
#endif
	}

	return 0;
}

static void sugov_stop(struct cpufreq_policy *policy)
{
	struct sugov_policy *sg_policy = policy->governor_data;
	unsigned int cpu;

	for_each_cpu(cpu, policy->cpus) {
#ifdef CONFIG_SCHED_ALT
		WRITE_ONCE(cpu_rq(cpu)->sugov_active, false);
#endif
		cpufreq_remove_update_util_hook(cpu);
	}

	synchronize_rcu();

#if defined(CONFIG_SCHED_ALT) && defined(CONFIG_NO_HZ_FULL)
	/* All users of the old hook have finished arming the timer. */
	for_each_cpu(cpu, policy->cpus) {
		hrtimer_cancel(&per_cpu(sugov_cpu, cpu).busy_timer);
		irq_work_sync(&per_cpu(sugov_cpu, cpu).busy_work);
	}
#endif

	if (!policy->fast_switch_enabled) {
		irq_work_sync(&sg_policy->irq_work);
		kthread_cancel_work_sync(&sg_policy->work);
	}
}

static void sugov_limits(struct cpufreq_policy *policy)
{
	struct sugov_policy *sg_policy = policy->governor_data;

	if (!policy->fast_switch_enabled) {
		mutex_lock(&sg_policy->work_lock);
		cpufreq_policy_apply_limits(policy);
		mutex_unlock(&sg_policy->work_lock);
	}

	/*
	 * The limits_changed update below must take place before the updates
	 * of policy limits in cpufreq_set_policy() or a policy limits update
	 * might be missed, so use a memory barrier to ensure it.
	 *
	 * This pairs with the memory barrier in sugov_should_update_freq().
	 */
	smp_wmb();

	WRITE_ONCE(sg_policy->limits_changed, true);
#if defined(CONFIG_SCHED_ALT) && defined(CONFIG_NO_HZ_FULL)
	sugov_restart_busy(policy);
#endif
}

static struct cpufreq_governor schedutil_gov = {
	.name			= "schedutil",
	.owner			= THIS_MODULE,
	.flags			= CPUFREQ_GOV_DYNAMIC_SWITCHING,
	.init			= sugov_init,
	.exit			= sugov_exit,
	.start			= sugov_start,
	.stop			= sugov_stop,
	.limits			= sugov_limits,
};

#ifdef CONFIG_CPU_FREQ_DEFAULT_GOV_SCHEDUTIL
struct cpufreq_governor *cpufreq_default_governor(void)
{
	return &schedutil_gov;
}
#endif

bool sugov_is_governor(struct cpufreq_policy *policy)
{
	return policy->governor == &schedutil_gov;
}

cpufreq_governor_init(schedutil_gov);
