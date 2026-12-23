#ifndef _KERNEL_SCHED_ALT_CORE_H
#define _KERNEL_SCHED_ALT_CORE_H

/*
 * Compile time debug macro: boot-time topology prints and the root-only
 * /sys/kernel/debug/sched/alt_state dump. Comment out to drop both.
 */
#define ALT_SCHED_DEBUG

/*
 * Task related inlined functions
 */
static inline bool is_migration_disabled(const struct task_struct *p)
{
	return p->migration_disabled;
}

/* rt_prio(prio) defined in include/linux/sched/rt.h */
#define rt_task(p)		rt_prio((p)->prio)
#define rt_policy(policy)	((policy) == SCHED_FIFO || (policy) == SCHED_RR)
#define task_has_rt_policy(p)	(rt_policy((p)->policy))

#define fair_policy(policy)	((policy) == SCHED_NORMAL || (policy) == SCHED_BATCH)
#define idle_policy(policy)	((policy) == SCHED_IDLE)
#define task_has_idle_policy(p)	(idle_policy((p)->policy))

/*
 * Whether running out of its slice lets equal-priority tasks take over from
 * @p. A SCHED_FIFO task runs until it blocks, yields or is preempted by a
 * higher priority, and so does a task PI-boosted into the RT range unless it
 * is SCHED_RR -- as in mainline, whose task_tick_rt() slices SCHED_RR only.
 */
static inline bool task_timesliced(const struct task_struct *p)
{
	return !rt_task(p) || p->policy == SCHED_RR;
}

/*
 * SCHED_ISO (4) and SCHED_DEADLINE (6) sit outside this set: ALT does not
 * implement either, and accepting SCHED_ISO in particular would create a
 * task that boost_task()/deboost_task() leave alone while its peers deboost,
 * i.e. one that outranks ordinary work for free.
 */
#define valid_policy(policy)	((policy) == SCHED_NORMAL || (policy) == SCHED_BATCH || \
				 (policy) == SCHED_FIFO || (policy) == SCHED_RR || \
				 (policy) == SCHED_IDLE)

#define task_has_dl_policy(p)	(false)
#define dl_prio(prio)		(false)

struct affinity_context {
	const struct cpumask	*new_mask;
	struct cpumask		*user_mask;
	unsigned int		flags;
};

/* CONFIG_SCHED_CLASS_EXT is not supported */
#define scx_switched_all()	false

#define SCA_CHECK		0x01
#define SCA_USER		0x08

extern int __set_cpus_allowed_ptr(struct task_struct *p, struct affinity_context *ctx);

static inline cpumask_t *alloc_user_cpus_ptr(int node)
{
	/*
	 * See set_cpus_allowed_force() above for the rcu_head usage.
	 */
	int size = max_t(int, cpumask_size(), sizeof(struct rcu_head));

	return kmalloc_node(size, GFP_KERNEL, node);
}

#ifdef CONFIG_RT_MUTEXES

static inline int __rt_effective_prio(struct task_struct *pi_task, int prio)
{
	if (pi_task)
		prio = min(prio, pi_task->prio);

	return prio;
}

static inline int rt_effective_prio(struct task_struct *p, int prio)
{
	struct task_struct *pi_task = rt_mutex_get_top_task(p);

	return __rt_effective_prio(pi_task, prio);
}

#else /* !CONFIG_RT_MUTEXES: */

static inline int rt_effective_prio(struct task_struct *p, int prio)
{
	return prio;
}

#endif /* !CONFIG_RT_MUTEXES */

extern int __sched_setscheduler(struct task_struct *p, const struct sched_attr *attr, bool user, bool pi);
extern int __sched_setaffinity(struct task_struct *p, struct affinity_context *ctx);

extern void wakeup_modified_task(struct task_struct *p);

/*
 * run queue related inlined functions
 */
/*
 * Unlink @target from the producer stack @head in place. The caller must hold
 * the bucket's lock: all removers (SRQ_DEQUEUE_TASK(), and the
 * srq_bucket_refill() drain) serialize on it, so interior ->next pointers
 * are stable under the lock. The only lock-free writer is srq_enqueue_tail()'s
 * llist_add(), which just prepends -- it can only race the head cmpxchg,
 * never an interior unlink, and a failed cmpxchg means @target gained a
 * predecessor that the walk below then finds.
 *
 * Unlike the historical llist_del_all() + walk + re-merge scheme, this
 * touches no node but @target's predecessor: no O(n) reversals, no merge
 * loop retrying against concurrent adds while the lock is held.
 *
 * A false return is a legitimate, self-healing race, not a bug.
 * srq_enqueue_tail() publishes p->__sched_prio (and on_rq=QUEUED) before
 * its lock-free llist_add(), so a concurrent __task_modify_lock() dequeuer
 * holding the bucket lock can observe the membership token while pq_node is not
 * yet linked. SRQ_DEQUEUE_TASK() then returns false and every caller
 * (__task_modify_lock / task_access_lock) retries until the enqueue is
 * visible. The reverse store order would instead leave pq_node linked with
 * __sched_prio==-1, routing dequeuers to the rq path -- worse.
 */
static __always_inline
bool sched_llist_unlink(struct llist_head *head, struct llist_node *target)
{
	/* Acquire the arrival link before reading target->next. */
	struct llist_node *first = smp_load_acquire(&head->first);
	struct llist_node *node;

	if (!first)
		return false;

	if (first == target) {
		if (try_cmpxchg(&head->first, &first, target->next)) {
			target->next = NULL;
			return true;
		}
		/* llist_add() prepended new nodes; @target is interior now. */
	}

	for (node = first; node->next; node = node->next) {
		if (node->next == target) {
			node->next = target->next;
			target->next = NULL;
			return true;
		}
	}

	return false;
}

/*
 * A bucket is empty only when both of its representations are: the lock-free
 * producer stack (arrivals[idx]) and the consumer FIFO the pick drains it
 * into (bucket[idx].fifo). Caller must hold bucket[idx].lock.
 */
static __always_inline
bool srq_bucket_empty(struct sched_run_queue *srq, const int idx)
{
	return list_empty(&srq->bucket[idx].fifo) &&
	       llist_empty(&srq->arrivals[idx].head);
}

void srq_notify_refill(struct sched_run_queue *srq, int idx);

static inline void srq_count_enqueue(void)
{
#if defined(ALT_SCHED_DEBUG) && defined(CONFIG_DEBUG_FS)
	this_cpu_inc(grq_nr_queued);
#endif
}

static inline void srq_count_dequeue(void)
{
#if defined(ALT_SCHED_DEBUG) && defined(CONFIG_DEBUG_FS)
	this_cpu_dec(grq_nr_queued);
#endif
}

/* The cursor is a FIFO link, so all unlink paths must retire it. */
static inline void srq_fifo_del(struct srq_bucket *bucket, struct task_struct *p)
{
	if (unlikely(bucket->skip == &p->pq_fifo))
		bucket->skip = NULL;
	list_del_init(&p->pq_fifo);
}

static inline void srq_clear_misses(struct sched_run_queue *srq, int idx)
{
	if (srq->bucket[idx].has_misses) {
		cpumask_clear(srq->bucket[idx].misses);
		WRITE_ONCE(srq->bucket[idx].has_misses, false);
	}
}

/*
 * Retire @idx's bitmap bit once its bucket has drained. Only the arrivals
 * stack can gain an entry behind our back -- srq_enqueue_tail()'s llist_add()
 * stays lock-free -- so it alone needs the clear/re-check dance; the FIFO is
 * stable under the bucket lock.
 *
 * The dance briefly shows a populated bucket as empty. A CPU entering idle
 * that consulted srq_has_queued() in that window left without the late
 * arrival, possibly after the enqueuer's own level scan had passed it over
 * (it was not idle yet), so reannounce to an eligible CPU when the bit is restored.
 * The window is a few instructions wide; this is rare.
 */
static __always_inline
void srq_bucket_bit_update(struct sched_run_queue *srq, const int idx)
{
	if (!srq_bucket_empty(srq, idx) || !test_bit(idx, srq->bitmap))
		return;

	clear_bit(idx, srq->bitmap);
	smp_mb__after_atomic();
	if (!llist_empty(&srq->arrivals[idx].head)) {
		set_bit(idx, srq->bitmap);
		srq_notify_refill(srq, idx);
	}
}

/*
 * After an enqueue, make sure @idx's bit is set. Every enqueuer does this, not
 * only the one whose llist_add() found the stack empty: that one may not have
 * reached its set_bit() yet, and the bitmap is what a CPU entering idle
 * consults (srq_has_queued()). llist_add()'s cmpxchg orders the enqueue before
 * the read, and reading first keeps the common case -- bit already set --
 * free of a locked RMW.
 */
static __always_inline
void srq_bucket_bit_announce(struct sched_run_queue *srq, const int idx)
{
	if (!test_bit(idx, srq->bitmap))
		set_bit(idx, srq->bitmap);
}

static __always_inline struct llist_node *
srq_append_arrival(struct list_head *anchor, struct task_struct *p)
{
	struct llist_node *next = p->pq_node.next;

	/* A detached pq_node has no next, as in __sched_fork(). */
	p->pq_node.next = NULL;
	list_add(&p->pq_fifo, anchor);
	return next;
}

/*
 * Appending cannot make the old FIFO eligible. Keep exclusions for the
 * picker's mask word when every arrival still rules those CPUs out.
 * Filtering every word of every task under the bucket lock would make
 * the drain scale with both the batch size and the machine size.
 * Invalidate the published mask before the xchg seen by srq_may_run().
 */
static noinline struct llist_node *
srq_refill_misses(struct sched_run_queue *srq, int idx, struct list_head *anchor)
{
	struct srq_bucket *bucket = &srq->bucket[idx];
	unsigned int word = BIT_WORD(smp_processor_id());
	unsigned long misses = cpumask_bits(bucket->misses)[word];
	struct llist_node *node;

	srq_clear_misses(srq, idx);
	node = llist_del_all(&srq->arrivals[idx].head);
	while (node && misses) {
		struct task_struct *p = llist_entry(node, struct task_struct, pq_node);

		if (p->pq_any_cpu)
			return node;
		misses &= ~cpumask_bits(p->cpus_ptr)[word];
		node = srq_append_arrival(anchor, p);
	}
	if (misses) {
		WRITE_ONCE(cpumask_bits(bucket->misses)[word], misses);
		WRITE_ONCE(bucket->has_misses, true);
	}
	return node;
}

/*
 * Splice the bucket's lock-free arrivals onto the tail of its consumer FIFO,
 * oldest first. Caller holds the bucket lock; the FIFO may be empty or
 * populated (the latter when it holds only tasks restricted away from the
 * picking CPU).
 *
 * llist_del_all() hands the batch back newest-first, and every entry goes in
 * directly after @anchor -- the FIFO's tail as it stood before the drain --
 * so the batch is reversed as it is spliced. One pass does what a
 * llist_reverse_order() plus an append pass did, touching each task's
 * cachelines once. FIFO order holds across both batches because every entry
 * already on the FIFO was enqueued before anything still on the arrivals
 * stack.
 *
 * This is what makes the pick amortised O(1): a task is reordered exactly
 * once on its way through the bucket, rather than the whole bucket being
 * walked to its tail on every pick.
 *
 * Returns the oldest appended task, so a caller that has already walked the
 * pre-existing entries can resume there, or NULL if nothing had arrived.
 */
static __always_inline
struct task_struct *srq_bucket_refill(struct sched_run_queue *srq, const int idx)
{
	struct list_head *fifo = &srq->bucket[idx].fifo;
	struct list_head *anchor = fifo->prev;
	struct llist_node *node;

	if (unlikely(srq->bucket[idx].has_misses))
		node = srq_refill_misses(srq, idx, anchor);
	else
		node = llist_del_all(&srq->arrivals[idx].head);

	while (node) {
		struct task_struct *p = llist_entry(node, struct task_struct, pq_node);

		node = srq_append_arrival(anchor, p);
	}

	if (anchor->next == fifo)
		return NULL;

	return list_entry(anchor->next, struct task_struct, pq_fifo);
}

/*
 * p->__sched_prio is SRQ/GRQ membership metadata for pq_node reuse.
 * -1 means the task is not linked in SRQ/GRQ; non-negative values identify
 * the SRQ/GRQ bucket that owns pq_node.
 */
#define SRQ_DEQUEUE_TASK(srq, p, __modify_body__)					\
({											\
	int idx = READ_ONCE(p->__sched_prio);						\
	bool __found;									\
											\
	/*										\
	 * Under the bucket lock a linked pq_fifo means the pick has drained	\
	 * @p out of the producer stack, so the unlink is an O(1) list_del().	\
	 * Otherwise @p is still on the arrivals stack and needs the walk,	\
	 * bounded by the arrivals since the last drain -- which under		\
	 * sustained load still approaches the bucket length. That is tolerable	\
	 * only because this path (setaffinity, set_user_nice,			\
	 * wait_task_inactive, cgroup moves) is orders of magnitude colder than	\
	 * the pick; it is not O(1).						\
	 */										\
	if (!list_empty(&p->pq_fifo)) {							\
		srq_fifo_del(&(srq)->bucket[idx], p);						\
		__found = true;								\
	} else {									\
		__found = sched_llist_unlink(&srq->arrivals[idx].head, &p->pq_node);	\
	}										\
											\
	if (__found) {									\
		/*									\
		 * @p's bucket must still be the one its priority maps to --	\
		 * a property of @p, not of the bucket, so check it on every	\
		 * dequeue rather than only when @idx happens to drain (which	\
		 * sampled an arbitrary subset). Priority cannot drift while @p	\
		 * sits on a bucket: every p->prio writer (set_user_nice,	\
		 * __sched_setscheduler, rt_mutex_setprio) runs under		\
		 * task_access_lock/__task_modify_lock, whose queued path comes	\
		 * through this very macro and re-enqueues via			\
		 * wakeup_modified_task(); the BMQ boost helpers only touch a	\
		 * running or a not-yet-queued waking task. Note it is the	\
		 * modify *lock* that does this -- sched_change_begin() only	\
		 * records state under SCHED_ALT and dequeues nothing.		\
		 * task_sched_prio() is two loads and some arithmetic, on lines	\
		 * this macro just touched.					\
		 */									\
		WARN_ONCE(task_sched_prio(p) != idx, "sched: srq en/dequeue bug.\n");	\
		__modify_body__								\
		WRITE_ONCE(p->__sched_prio, -1);					\
		srq_count_dequeue();							\
		srq_bucket_bit_update(srq, idx);					\
	}										\
	__found;									\
})

/*
 * pq_any_cpu caches, for the picks that inspect @p under the bucket lock, that
 * it may run on every CPU. A grq task is never migration-disabled (those are
 * kept on preempt_lists), so its cpus_ptr is its cpus_mask, and any affinity
 * change dequeues and re-enqueues it through here.
 */
static inline void srq_enqueue_tail(struct sched_run_queue *srq, struct task_struct *p)
{
	int rank = task_sched_prio(p);

	p->pq_any_cpu = p->nr_cpus_allowed >= nr_cpu_ids;
	/* Observers can lock the bucket before llist_add(). */
	smp_store_release(&p->__sched_prio, rank);
	llist_add(&p->pq_node, &srq->arrivals[rank].head);
	srq_bucket_bit_announce(srq, rank);
	srq_count_enqueue();
}

/*
 * Context API
 */
struct rq *__task_rq_lock(struct task_struct *p, struct rq_flags *rf);

/*
 * Upgrade an observation to a modification only once validation proves
 * that a queue change is needed. Keep pi_lock across a producer retry.
 */
static inline struct rq *__task_prepare_modify(struct task_struct *p, struct rq *rq,
					      struct rq_flags *rf)
{
	for (;;) {
		if (rf->lock == &rq->lock)
			return rq;

		/* A producer can still be between publishing the rank and linking. */
		if (SRQ_DEQUEUE_TASK((&grq), p, {
			WRITE_ONCE(p->on_rq, TASK_ON_RQ_MIGRATING);
		})) {
			raw_spin_unlock(rf->lock);
			raw_spin_lock(&rq->lock);
			rf->lock = &rq->lock;
			rf->queued = true;
			return rq;
		}
		raw_spin_unlock(rf->lock);
		rq = __task_rq_lock(p, rf);
	}
}

static inline struct rq *__task_modify_lock(struct task_struct *p, struct rq_flags *rf)
{
	return __task_prepare_modify(p, __task_rq_lock(p, rf), rf);
}

static inline void __task_modify_unlock(struct task_struct *p, struct rq_flags *rf)
{
	if (NULL != rf->lock)
		raw_spin_unlock(rf->lock);
	if (rf->queued)
		wakeup_modified_task(p);
}

#define task_rq_lock(...) _task_rq_lock(__VA_ARGS__)
extern struct rq *_task_rq_lock(struct task_struct *p, struct rq_flags *rf);

static inline void task_access_unlock(struct task_struct *p, struct rq_flags *rf)
{
	__task_modify_unlock(p, rf);
	raw_spin_unlock_irqrestore(&p->pi_lock, rf->flags);
}

/* Start as an observer. __task_prepare_modify() may upgrade this guard. */
DEFINE_LOCK_GUARD_1(task_access_lock, struct task_struct,
		    _T->rq = task_rq_lock(_T->lock, &_T->rf),
		    task_access_unlock(_T->lock, &_T->rf),
		    struct rq *rq; struct rq_flags rf)

static inline void
task_rq_unlock(struct rq *rq, struct task_struct *p, struct rq_flags *rf)
{
	raw_spin_unlock(rf->lock);
	raw_spin_unlock_irqrestore(&p->pi_lock, rf->flags);
}

DEFINE_LOCK_GUARD_1(task_rq_lock, struct task_struct,
		    _T->rq = task_rq_lock(_T->lock, &_T->rf),
		    task_rq_unlock(_T->rq, _T->lock, &_T->rf),
		    struct rq *rq; struct rq_flags rf)

extern int sched_yield_type;
void do_sched_yield(void);
extern int yield_to_task(struct task_struct *p);

DECLARE_STATIC_KEY_FALSE(sched_smt_present);

/* balance callback */
extern struct balance_callback *splice_balance_callbacks(struct rq *rq);
extern void balance_callbacks(struct rq *rq, struct balance_callback *head);

#endif /* _KERNEL_SCHED_ALT_CORE_H */
