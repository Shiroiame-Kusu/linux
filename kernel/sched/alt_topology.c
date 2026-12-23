#ifdef ALT_SCHED_DEBUG
#define SCHED_DEBUG_INFO(...)	printk(KERN_INFO __VA_ARGS__)
#else
#define SCHED_DEBUG_INFO(...)	do { } while(0)
#endif

static cpumask_t cpu_topo_masks[6] ____cacheline_aligned_in_smp;

#define sched_ucore_mask	(cpu_topo_masks)
#define sched_pcore_mask	(cpu_topo_masks + 1)
#define sched_ecore_mask	(cpu_topo_masks + 2)

/*
 * pcore_cpus kernel parameter
 */
static int __init pcore_cpus_setup(char *str)
{
	if (cpulist_parse(str, sched_pcore_mask))
		pr_warn("sched/alt: pcore_cpus= incorrect CPU range\n");

	return 1;
}
__setup("pcore_cpus=", pcore_cpus_setup);

/*
 * ultra_core_cpus kernel parameter
 */
static int __init ucore_cpus_setup(char *str)
{
	if (cpulist_parse(str, sched_ucore_mask))
		pr_warn("sched/alt: ucore_cpus= incorrect CPU range\n");

	return 1;
}
__setup("ucore_cpus=", ucore_cpus_setup);

/*
 * CPU topology type
 */
enum cpu_topo_type {
	CPU_TOPOLOGY_DEFAULT	= 0,
	CPU_TOPOLOGY_UCORE,
	CPU_TOPOLOGY_PCORE,
	CPU_TOPOLOGY_ECORE,
	CPU_TOPOLOGY_NONE,
#ifdef CONFIG_SCHED_SMT
	CPU_TOPOLOGY_UCORE_SMT,
	CPU_TOPOLOGY_PCORE_SMT,
	CPU_TOPOLOGY_SMT	= CPU_TOPOLOGY_PCORE_SMT,
	CPU_TOPOLOGY_ECORE_SMT,
#endif
};

#define CPU_TOPOLOGY_MASK	(0x03)

/*
 * cpu_sched_prio_mask[] index of the fully idle P-cores (with SMT: both
 * siblings idle), see sched_set_idle_mask(). Level 0 holds the U-cores.
 */
#define SCHED_PCORE_IDLE_LEVEL	(CPU_TOPOLOGY_PCORE - 1)

static DEFINE_PER_CPU_READ_MOSTLY(enum cpu_topo_type, sched_cpu_topo);
static bool sched_auto_topology __ro_after_init;

#ifdef CONFIG_SCHED_SMT
/*
 * A sibling can change our full/partial idle classification without our
 * rq lock. Serialize those changes with the generic idle bit under one
 * lock per core, always inside the caller's rq lock. Never acquire a
 * sibling rq lock here.
 */
static DEFINE_PER_CPU_SHARED_ALIGNED(raw_spinlock_t, smt_idle_lock);
static DEFINE_PER_CPU_READ_MOSTLY(raw_spinlock_t *, smt_idle_lockp);

/*
 * Set up the pointer before publishing this CPU's class. A hotplugged
 * CPU inherits the lock of an active sibling. Even if the first sibling
 * goes offline, its per-CPU storage and the other pointers stay valid.
 */
static void sched_init_smt_lock(int cpu)
{
	int i;

	for_each_cpu_and(i, cpu_smt_mask(cpu), cpu_active_mask) {
		if (i != cpu && per_cpu(smt_idle_lockp, i)) {
			per_cpu(smt_idle_lockp, cpu) = per_cpu(smt_idle_lockp, i);
			return;
		}
	}
	per_cpu(smt_idle_lockp, cpu) = per_cpu_ptr(&smt_idle_lock, cpu);
}

static inline bool sched_siblings_idle(int cpu)
{
	int i;

	for_each_cpu_and(i, cpu_smt_mask(cpu), cpu_active_mask)
		if (i != cpu && !cpumask_test_cpu(i, sched_idle_mask))
			return false;
	return true;
}

/*
 * Only the last sibling entering idle or the first leaving it moves
 * the other idle siblings. Keep each in its own configured core class.
 * Other cores update the same masks, so retain the per-bit atomics and
 * the level publication/retirement barriers.
 */
static void sched_update_smt_idle(int cpu, int level, bool idle)
{
	bool full;
	int i;

	guard(raw_spinlock)(per_cpu(smt_idle_lockp, cpu));
	full = idle ? sched_siblings_idle(cpu) :
		      cpumask_test_cpu(cpu, cpu_sched_prio_mask[level]);
	if (full) {
		for_each_cpu_and(i, cpu_smt_mask(cpu), cpu_active_mask) {
			int base;

			if (i == cpu || !cpumask_test_cpu(i, sched_idle_mask))
				continue;
			base = per_cpu(sched_cpu_topo, i) - CPU_TOPOLOGY_UCORE_SMT;
			if (base < 0)
				continue;
			sched_prio_level_join(i, idle ? base : base + 3);
			sched_prio_level_leave(i, idle ? base + 3 : base);
		}
	} else {
		level += 3;
	}

	if (idle) {
		sched_prio_level_join(cpu, level);
		sched_prio_level_join(cpu, SCHED_IDLE_LEVEL);
	} else {
		sched_prio_level_leave(cpu, level);
		sched_prio_level_leave(cpu, SCHED_IDLE_LEVEL);
	}
}
#endif

static __always_inline void sched_set_idle_mask(const unsigned int cpu)
{
	int topo = READ_ONCE(per_cpu(sched_cpu_topo, cpu));

#ifdef CONFIG_SCHED_SMT
	if (topo >= CPU_TOPOLOGY_UCORE_SMT) {
		sched_update_smt_idle(cpu, topo - CPU_TOPOLOGY_UCORE_SMT, true);
		return;
	}
#endif
	if (topo >= CPU_TOPOLOGY_UCORE && topo <= CPU_TOPOLOGY_ECORE)
		sched_prio_level_join(cpu, topo - 1);
	sched_prio_level_join(cpu, SCHED_IDLE_LEVEL);
}

static __always_inline void sched_clear_idle_mask(const unsigned int cpu)
{
	int topo = READ_ONCE(per_cpu(sched_cpu_topo, cpu));

#ifdef CONFIG_SCHED_SMT
	if (topo >= CPU_TOPOLOGY_UCORE_SMT) {
		sched_update_smt_idle(cpu, topo - CPU_TOPOLOGY_UCORE_SMT, false);
		return;
	}
#endif
	if (topo >= CPU_TOPOLOGY_UCORE && topo <= CPU_TOPOLOGY_ECORE)
		sched_prio_level_leave(cpu, topo - 1);
	sched_prio_level_leave(cpu, SCHED_IDLE_LEVEL);
}

/*
 * Return the exclusive bound on idle levels for a slice-expiry move.
 * Normally require a better core. An equivalent idle core can also
 * free this CPU for ordinary work that cannot run anywhere else.
 *
 * This is what moves a CPU-bound task off a slower core. It used to be done
 * from the other end: every U/P-core entering idle trylocked the rq of each
 * busy E-core in turn and, finding one whose task could move, preempted that
 * task with the stopper. That cost 2.6% of all cycles under a wakeup
 * ping-pong, which enters idle constantly and found nothing to move; and it
 * pulled short-running tasks too, which a P-core that is idle for a few
 * microseconds has no use for. A task that has run a whole slice is the one
 * worth a cold cache, and its own CPU can tell that for free; one that sleeps
 * first is placed on the fastest idle core at its next wakeup anyway.
 *
 * "Has run a whole slice" is not what a slice expiry says, though: time_slice
 * carries over from one run to the next, so a task that runs in short bursts
 * still sees one expire after every slice's worth of CPU time, somewhere in
 * the middle of a burst. @ran is how long @p has run since it was last
 * switched in, and what the promotion goes by:
 *
 *  - Half a slice for a move that pays quickly: to a faster class of core, or
 *    to a core with no busy sibling. On an idle desktop the tasks moved from
 *    an E-core to a P-core had run a median 96 us when their carried-over
 *    slice expired and ran 17 us more after the move; a quarter of all
 *    promotions found their target taken, i.e. switched to the idle task and
 *    straight back for nothing, by tasks that had run for tens of microseconds.
 *
 *  - SCHED_PROMOTE_MINOR_SLICES slices for a P-core to hand its task to a
 *    U-core: the same core with a few percent more clock (5.6 against 5.4 GHz
 *    on an i9-13980HX, and often none under load), which pays for a cold
 *    L1/L2 only over many more milliseconds of running. These were most
 *    promotions: 61 a second on that idle desktop, 13 of them the compositor
 *    in the middle of a frame; under a request/response load each of them
 *    moved a task that ran a median 625 us more.
 */
#define SCHED_PROMOTE_MINOR_SLICES	8

static __always_inline int sched_cpu_promote_level(struct rq *rq, struct task_struct *p)
{
	const int cpu = cpu_of(rq);
	const int topo = READ_ONCE(per_cpu(sched_cpu_topo, cpu));
	const u64 ran = rq->clock_task - rq->curr_arrival;
	int level = (topo & CPU_TOPOLOGY_MASK) - 1;
	unsigned long better;
	bool release;

	if (p->nr_cpus_allowed == 1 || is_migration_disabled(p))
		return -1;

	release = rq->local.nr && rq->local.best >= MIN_SCHED_NORMAL_PRIO &&
		  rq->local.best < USER_IDLE_SCHED_PRIO && fair_policy(p->policy) &&
		  !rt_task(p);
	if (level < 0) {
		/* Untyped cores publish only the generic idle level. */
		return release && cpumask_intersects(sched_idle_mask, p->cpus_ptr) ?
		       SCHED_IDLE_LEVEL + 1 : -1;
	}
	if (!release && ran < (sysctl_sched_base_slice >> 1))
		return -1;

#ifdef CONFIG_SCHED_SMT
	/* As sched_set_idle_mask() would file @cpu: with no sibling idle, half. */
	if (topo > CPU_TOPOLOGY_NONE && !sched_siblings_idle(cpu))
		level += 3;
#endif

	/*
	 * The level just below a P-core's own is the U-cores' in the same
	 * sibling state: until @p has earned that move, only the levels below
	 * it count -- with SMT, the cores that are idle in full. The handoff in
	 * finish_task_promote() scans below the level returned here.
	 */
	if (release)
		level++;
	else if (level % 3 == CPU_TOPOLOGY_PCORE - 1 &&
		 ran < (u64)SCHED_PROMOTE_MINOR_SLICES * sysctl_sched_base_slice)
		level--;

	better = sched_bits_below(cpu_sched_prio_bitmap, level);
	for (; better; better &= better - 1)
		if (cpumask_intersects(cpu_sched_prio_mask[__ffs(better)], p->cpus_ptr))
			return level;

	return -1;
}

/*
 * Keep a unique ID per domain (we use the first CPUs number in the cpumask of
 * the domain), this allows us to quickly tell if two cpus are in the same cache
 * domain, see cpus_share_cache().
 */
static DEFINE_PER_CPU_READ_MOSTLY(int, sd_llc_id);

bool cpus_share_cache(int this_cpu, int that_cpu)
{
	if (this_cpu == that_cpu)
		return true;

	return READ_ONCE(per_cpu(sd_llc_id, this_cpu)) ==
	       READ_ONCE(per_cpu(sd_llc_id, that_cpu));
}


/*
 * CPU topology mask
 */
DEFINE_PER_CPU_ALIGNED(cpumask_var_t [NR_CPU_AFFINITY_LEVELS], cpu_affinity_masks);
DEFINE_PER_CPU_ALIGNED(cpumask_var_t *, cpu_affinity_end_mask);

static inline void sched_init_topology_early(void)
{
	int cpu;

	for_each_possible_cpu(cpu) {
		/* init topo masks */
		cpumask_var_t *tmp = per_cpu(cpu_affinity_masks, cpu);
		int i;

#ifdef CONFIG_SCHED_SMT
		raw_spin_lock_init(per_cpu_ptr(&smt_idle_lock, cpu));
#endif
		for (i = 0; i < NR_CPU_AFFINITY_LEVELS; i++)
			zalloc_cpumask_var_node(&tmp[i], GFP_KERNEL | __GFP_NOFAIL,
						cpu_to_node(cpu));

		cpumask_copy(*tmp, cpu_possible_mask);
		cpumask_clear_cpu(cpu, *tmp);
		per_cpu(cpu_affinity_end_mask, cpu) = ++tmp;
	}
}

/* Explicit boot masks take precedence over hardware classification. */
static enum cpu_topo_type sched_hw_cpu_type(int cpu)
{
#ifdef CONFIG_X86
	if (sched_auto_topology) {
		switch (cpu_data(cpu).topo.cpu_type) {
		case TOPO_CPU_TYPE_PERFORMANCE:
			return CPU_TOPOLOGY_PCORE;
		case TOPO_CPU_TYPE_EFFICIENCY:
		case TOPO_CPU_TYPE_LOW_POWER:
			return CPU_TOPOLOGY_ECORE;
		default:
			break;
		}
	}
#endif
	return CPU_TOPOLOGY_DEFAULT;
}

static enum cpu_topo_type sched_active_cpu_type(int cpu)
{
	enum cpu_topo_type topo = sched_hw_cpu_type(cpu);

	if (topo == CPU_TOPOLOGY_DEFAULT) {
		if (cpumask_test_cpu(cpu, sched_ucore_mask))
			topo = CPU_TOPOLOGY_UCORE;
		else if (cpumask_test_cpu(cpu, sched_pcore_mask))
			topo = CPU_TOPOLOGY_PCORE;
		else if (cpumask_test_cpu(cpu, sched_ecore_mask))
			topo = CPU_TOPOLOGY_ECORE;
	}
#ifdef CONFIG_SCHED_SMT
	/* The arch sibling mask can still contain a departing CPU. */
	if (cpumask_weight_and(cpu_smt_mask(cpu), cpu_active_mask) > 1) {
		if (topo == CPU_TOPOLOGY_DEFAULT)
			topo = CPU_TOPOLOGY_PCORE;
		topo += CPU_TOPOLOGY_NONE;
	}
#endif
	return topo;
}

/*
 * Hotplug changes the idle class of the surviving sibling too. Serialize
 * with its idle transitions without temporarily hiding an idle CPU from
 * the enqueue handshake. Only the six topology levels change here.
 */
static void sched_refresh_cpu_class(int cpu)
{
	enum cpu_topo_type topo = sched_active_cpu_type(cpu);
	struct rq *rq = cpu_rq(cpu);
	int level = -1, i;

	guard(raw_spinlock_irqsave)(&rq->lock);
#ifdef CONFIG_SCHED_SMT
	guard(raw_spinlock)(per_cpu(smt_idle_lockp, cpu));
#endif
	WRITE_ONCE(per_cpu(sched_cpu_topo, cpu), topo);
	if (rq->online && READ_ONCE(cpu_prio(cpu)) == IDLE_TASK_SCHED_PRIO) {
		level = (topo & CPU_TOPOLOGY_MASK) - 1;
#ifdef CONFIG_SCHED_SMT
		if (topo > CPU_TOPOLOGY_NONE && !sched_siblings_idle(cpu))
			level += 3;
#endif
		if (level >= 0)
			sched_prio_level_join(cpu, level);
	}
	for (i = 0; i < 6; i++)
		if (i != level && cpumask_test_cpu(cpu, cpu_sched_prio_mask[i]))
			sched_prio_level_leave(cpu, i);
}

static void sched_refresh_siblings(int cpu)
{
#ifdef CONFIG_SCHED_SMT
	int i;

	for_each_cpu_and(i, cpu_smt_mask(cpu), cpu_active_mask)
		if (i != cpu)
			sched_refresh_cpu_class(i);
#endif
}

/*
 * A CPU first brought up after sched_init_smp() still has its all-possible
 * ring. Refresh its class before publishing its rq and the LLC identifier
 * shared with its siblings. The rings themselves stay immutable at runtime.
 */
static void sched_refresh_cpu_topology(int cpu)
{
	const struct cpumask *llc = cpu_coregroup_mask(cpu);
	int first = cpumask_first(llc);

#ifdef CONFIG_SCHED_SMT
	sched_init_smt_lock(cpu);
#endif
	sched_refresh_cpu_class(cpu);
	WRITE_ONCE(per_cpu(sd_llc_id, cpu), first);
	if (sched_smp_initialized) {
		int i;

		for_each_cpu(i, llc)
			WRITE_ONCE(per_cpu(sd_llc_id, i), first);
	}
}

/* init schedule cpu topology masks: ucore/pcore/ecore and smt mask */
static inline void sched_init_cpu_topology(void)
{
	int cpu;
#ifdef CONFIG_SCHED_SMT
	bool cpu_topo_smt_present = false;
#endif

	sched_auto_topology = cpumask_empty(sched_pcore_mask) && cpumask_empty(sched_ucore_mask);
	if (sched_auto_topology)
		for_each_online_cpu(cpu)
			if (sched_hw_cpu_type(cpu) == CPU_TOPOLOGY_PCORE)
				cpumask_set_cpu(cpu, sched_pcore_mask);

	/* Use normalized hardware capacity where core types are unavailable. */
	if (sched_auto_topology && cpumask_empty(sched_pcore_mask)) {
		for_each_possible_cpu(cpu)
			if (arch_scale_cpu_capacity(cpu) == SCHED_CAPACITY_SCALE)
				cpumask_set_cpu(cpu, sched_pcore_mask);
		if (cpumask_equal(sched_pcore_mask, cpu_possible_mask))
			cpumask_clear(sched_pcore_mask);
	}

#ifdef CONFIG_SCHED_SMT
	if (!cpumask_empty(&sched_smt_mask)) {
		printk(KERN_INFO "sched: (smt) mask : 0x%08lx\n", sched_smt_mask.bits[0]);
		if (cpumask_empty(sched_pcore_mask))
			cpumask_copy(sched_pcore_mask, &sched_smt_mask);
	}
#endif

	if (cpumask_empty(sched_pcore_mask) && cpumask_empty(sched_ucore_mask))
		return;

	cpumask_andnot(sched_pcore_mask, sched_pcore_mask, sched_ucore_mask);

	cpumask_andnot(sched_ecore_mask, cpu_possible_mask, sched_pcore_mask);
	cpumask_andnot(sched_ecore_mask, sched_ecore_mask, sched_ucore_mask);

	printk(KERN_INFO "sched: topo  ucore: 0x%08lx, pcore: 0x%08lx, ecore: 0x%08lx\n",
	       sched_ucore_mask->bits[0],
	       sched_pcore_mask->bits[0],
	       sched_ecore_mask->bits[0]);

#ifdef CONFIG_SCHED_SMT
	if (cpumask_empty(&sched_smt_mask))
		return;

	for (int i = 0; i < 3; i++)
		if (cpumask_and(cpu_topo_masks + i + 3,
				cpu_topo_masks + i, &sched_smt_mask))
			cpu_topo_smt_present = true;

	if (!cpu_topo_smt_present)
		return;

	printk(KERN_INFO "sched: (smt) ucore: 0x%08lx, pcore: 0x%08lx, ecore: 0x%08lx\n",
	       (sched_ucore_mask + 3)->bits[0],
	       (sched_pcore_mask + 3)->bits[0],
	       (sched_ecore_mask + 3)->bits[0]);
#endif
}

#define TOPOLOGY_CPUMASK(name, mask, last)					\
	if (cpumask_and(*topo, *topo, mask)) {					\
		printk(KERN_INFO "sched: cpu#%02d affinity: 0x%08lx - "#name,	\
		       cpu, (*topo)->bits[0]);						\
		topo++;								\
	}									\
	if (!last)								\
		bitmap_complement(cpumask_bits(*topo), cpumask_bits(mask),	\
				  nr_cpumask_bits);

static inline void sched_init_topology(void)
{
	int cpu;

	sched_init_cpu_topology();

	/* CPU topology setup */
	for_each_online_cpu(cpu) {
		cpumask_var_t *topo = per_cpu(cpu_affinity_masks, cpu);
		int cpu_topo __maybe_unused;

		sched_refresh_cpu_topology(cpu);
		cpu_topo = per_cpu(sched_cpu_topo, cpu);

		bitmap_complement(cpumask_bits(*topo), cpumask_bits(cpumask_of(cpu)),
				  nr_cpumask_bits);
#ifdef CONFIG_SCHED_SMT
		TOPOLOGY_CPUMASK(smt, topology_sibling_cpumask(cpu), false);
#endif /* CONFIG_SCHED_SMT */
		TOPOLOGY_CPUMASK(cluster, topology_cluster_cpumask(cpu), false);

		TOPOLOGY_CPUMASK(coregroup, cpu_coregroup_mask(cpu), false);

		TOPOLOGY_CPUMASK(core, topology_core_cpumask(cpu), false);

		/* A CPU absent at boot can become eligible without rebuilding rings. */
		TOPOLOGY_CPUMASK(others, cpu_possible_mask, true);

		per_cpu(cpu_affinity_end_mask, cpu) = topo;

		SCHED_DEBUG_INFO("sched: cpu#%02d topology: %d%5s, llc_id = %d",
				 cpu, cpu_topo & CPU_TOPOLOGY_MASK,
				 (cpu_topo > CPU_TOPOLOGY_MASK) ? "(smt)" : "",
				 per_cpu(sd_llc_id, cpu));
	}
#ifdef CONFIG_SCHED_SMT
	/*
	 * A sibling still in the default class could change its idle bit
	 * without the core lock while we classified the first thread.
	 * Reconcile once every online sibling uses the shared lock.
	 */
	for_each_online_cpu(cpu)
		if (per_cpu(sched_cpu_topo, cpu) >= CPU_TOPOLOGY_UCORE_SMT)
			sched_refresh_cpu_class(cpu);
#endif
}
