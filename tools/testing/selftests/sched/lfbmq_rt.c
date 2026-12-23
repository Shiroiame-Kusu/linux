// SPDX-License-Identifier: GPL-2.0
/*
 * LFBMQ RT regression tests. Use a disposable VM with POSIX timers, at
 * least two quiet vCPUs and an external timeout. As root in the guest, run
 *
 *     LFBMQ_RT_DISPOSABLE_VM=1 ./lfbmq_rt
 *
 * Boot with nohz_full=<last CPU> to also exercise stopped-tick wakeups.
 * Include the penultimate CPU to test RR preemption with two stopped ticks.
 * The interrupted-turn and FIFO service tests need kernel.yield_type != 0.
 * The controller stays on the first allowed CPU. Its descendants run on
 * the last CPU, plus the penultimate CPU for the movable tests (3+ CPUs).
 * The overlapping affinity test uses the last three CPUs (4+ CPUs).
 */
#define _GNU_SOURCE
#include <sched.h>
#include <signal.h>
#include <stdatomic.h>
#include <stdint.h>
#include <sys/eventfd.h>
#include <sys/mman.h>
#include <sys/prctl.h>
#include <sys/resource.h>
#include <sys/syscall.h>
#include <sys/wait.h>
#include <time.h>
#include "../kselftest.h"

enum test {
	FIFO_HIGHER,
	FIFO_EQUAL,
	FIFO_PROMOTE,
	FIFO_DEMOTE,
	RR_ROTATE,
	RT_INTERVAL,
	FIFO_RESUME,
	RR_RESUME,
	FIFO_ORDER,
	FIFO_RESUME_MOVABLE,
	RR_RESUME_MOVABLE,
	FIFO_ORDER_MOVABLE,
	FIFO_RESUME_OVER_PINNED,
	RR_RESUME_OVER_PINNED,
	FIFO_LOWER_OVER_PINNED,
	FIFO_RESUME_OVER_MOVABLE,
	RR_RESUME_OVER_MOVABLE,
	FIFO_LOWER_OVER_MOVABLE,
	FIFO_TAKEOVER,
	FIFO_REORDER,
	FIFO_MIXED_TAILS,
	FIFO_NARROW_TAIL,
	FIFO_WIDEN_TAIL,
	FIFO_SYNC_EQUAL,
	FIFO_SYNC_HIGHER,
	FIFO_SYNC_MIXED,
	FIFO_SYNC_MOVABLE,
	FIFO_SYNC_PROMOTE,
	FIFO_BURST,
	RR_PREEMPT_MOVABLE,
	RR_PREEMPT_OVERLAP,
	BATCH_HANDOFF,
	RR_WAKE_MOVABLE,
	TIMER_SLACK,
	RT_LIMIT,
	RT_PRLIMIT,
};

static const char * const names[] = {
	[FIFO_HIGHER]	= "FIFO 51 preempts FIFO 50 on wake",
	[FIFO_EQUAL]	= "FIFO 50 waits behind FIFO 50",
	[FIFO_PROMOTE]	= "raising a queued FIFO task preempts current",
	[FIFO_DEMOTE]	= "lowering current admits a queued FIFO task",
	[RR_ROTATE]	= "equal RR peers both regain the CPU",
	[RT_INTERVAL]	= "FIFO has no interval and RR has a positive interval",
	[FIFO_RESUME]	= "pinned FIFO resumes its interrupted turn",
	[RR_RESUME]	= "pinned RR resumes its unspent turn",
	[FIFO_ORDER]	= "pinned RT order after policy, priority and affinity updates",
	[FIFO_RESUME_MOVABLE] = "movable FIFO resumes its interrupted turn",
	[RR_RESUME_MOVABLE] = "movable RR resumes its unspent turn",
	[FIFO_ORDER_MOVABLE] = "movable RT order after policy, priority and affinity updates",
	[FIFO_RESUME_OVER_PINNED] = "movable FIFO resumes before a pinned peer",
	[RR_RESUME_OVER_PINNED] = "movable RR resumes before a pinned peer",
	[FIFO_LOWER_OVER_PINNED] = "movable FIFO lowered to 50 precedes pinned tail and head",
	[FIFO_RESUME_OVER_MOVABLE] = "pinned FIFO resumes before a movable peer",
	[RR_RESUME_OVER_MOVABLE] = "pinned RR resumes before a movable peer",
	[FIFO_LOWER_OVER_MOVABLE] = "pinned FIFO lowered to 50 precedes movable tail and head",
	[FIFO_TAKEOVER] = "pinned FIFO gets turns after remote takeovers",
	[FIFO_REORDER] = "movable FIFO gets turns across pinned priority changes",
	[FIFO_MIXED_TAILS] = "equal FIFO tails keep arrival order across queues",
	[FIFO_NARROW_TAIL] = "earlier FIFO tail keeps its turn when pinned",
	[FIFO_WIDEN_TAIL] = "earlier FIFO tail keeps its turn when made movable",
	[FIFO_SYNC_EQUAL] = "movable FIFO reader runs alongside an equal FIFO writer",
	[FIFO_SYNC_HIGHER] = "pinned FIFO writer runs alongside a higher FIFO reader",
	[FIFO_SYNC_MIXED] = "pinned ordinary writer runs alongside a FIFO reader",
	[FIFO_SYNC_MOVABLE] = "movable FIFO peers make progress after repeated pipe wakes",
	[FIFO_SYNC_PROMOTE] = "pipe reader runs when its writer switches to FIFO",
	[FIFO_BURST] = "second highest FIFO reader runs first on the freed CPU",
	[RR_PREEMPT_MOVABLE] = "movable FIFO runs after the RR task nearest expiry is preempted",
	[RR_PREEMPT_OVERLAP] = "overlapping FIFO affinities preserve the earlier RR expiry",
	[BATCH_HANDOFF] = "BATCH makes progress when its tick target becomes FIFO",
	[RR_WAKE_MOVABLE] = "RR peer wakes while its previous CPU runs FIFO",
	[TIMER_SLACK]	= "RT timer slack and reset on fork",
	[RT_LIMIT]	= "RLIMIT_RTTIME soft and hard limits",
	[RT_PRLIMIT]	= "prlimit on a running FIFO task",
};

static struct {
	atomic_int step;
	atomic_int soft;
	atomic_int busy;
	atomic_int first;
	atomic_int turns;
	atomic_int stop;
	atomic_int preemptions;
	atomic_int delayed;
} *shared;
static int target, spare = -1, extra = -1;

/* All checks below run in children. Keep TAP output in the controller. */
#define check(cond) do {						\
	if (!(cond)) {							\
		ksft_print_msg("line %d, expected %s\n", __LINE__, #cond);\
		_exit(KSFT_FAIL);					\
	}								\
} while (0)

static int64_t now_ms(void)
{
	struct timespec ts;

	if (clock_gettime(CLOCK_MONOTONIC, &ts))
		_exit(KSFT_FAIL);
	return ts.tv_sec * 1000LL + ts.tv_nsec / 1000000;
}

static int pin(int cpu)
{
	cpu_set_t mask;

	CPU_ZERO(&mask);
	CPU_SET(cpu, &mask);
	return sched_setaffinity(0, sizeof(mask), &mask);
}

static void allow_both(pid_t pid)
{
	cpu_set_t mask;

	CPU_ZERO(&mask);
	CPU_SET(target, &mask);
	CPU_SET(spare, &mask);
	check(!sched_setaffinity(pid, sizeof(mask), &mask));
}

static void policy(pid_t pid, int which, int priority)
{
	struct sched_param param = { .sched_priority = priority };

	check(!syscall(SYS_sched_setscheduler, pid, which, &param));
}

static pid_t spawn(void)
{
	pid_t parent = getpid(), pid = fork();

	if (!pid) {
		check(!prctl(PR_SET_PDEATHSIG, SIGKILL));
		check(getppid() == parent);
	}
	return pid;
}

static int reap(pid_t pid)
{
	int status;

	check(waitpid(pid, &status, 0) == pid);
	return status;
}

#define FIFO_ROUNDS 64

/*
 * Pin before forking. The reader acknowledges setup as an RT task while
 * the writer is still SCHED_OTHER, so it blocks for the request first.
 * On each write the higher priority reader must run before the writer
 * returns to userspace. Waiting for eventual progress would also accept
 * a missed preemption followed by an unrelated reschedule.
 */
static void fifo(enum test test)
{
	int request[2], reply[2], i;
	int priority = test == FIFO_HIGHER ? 51 : test == FIFO_EQUAL ? 50 : 20;
	int rounds = priority == 20 ? 1 : FIFO_ROUNDS;
	char byte = 0;
	pid_t pid;

	check(!pin(target));
	check(!pipe(request) && !pipe(reply));
	pid = spawn();
	check(pid >= 0);
	if (!pid) {
		policy(0, SCHED_FIFO, priority);
		check(write(reply[1], &byte, 1) == 1);
		for (i = 1; i <= rounds; i++) {
			check(read(request[0], &byte, 1) == 1);
			shared->step = i;
			check(write(reply[1], &byte, 1) == 1);
		}
		_exit(KSFT_PASS);
	}
	check(read(reply[0], &byte, 1) == 1);
	policy(0, SCHED_FIFO, 50);
	for (i = 1; i <= rounds; i++) {
		check(write(request[1], &byte, 1) == 1);
		if (priority == 20) {
			check(!shared->step);
			if (test == FIFO_PROMOTE)
				policy(pid, SCHED_FIFO, 80);
			else
				policy(0, SCHED_FIFO, 10);
		}
		check(shared->step == i - (test == FIFO_EQUAL));
		check(read(reply[0], &byte, 1) == 1 && shared->step == i);
	}
	check(reap(pid) == 0);
}

static void wait_value(atomic_int *flag, int value)
{
	int64_t end = now_ms() + 500;

	while (*flag != value)
		check(now_ms() < end);
}

/* Keep both CPUs eligible, but leave only target available to these peers. */
static pid_t occupy_spare(void)
{
	pid_t pid = spawn();
	int64_t end;

	check(pid >= 0);
	if (!pid) {
		check(!pin(spare));
		policy(0, SCHED_FIFO, 90);
		end = now_ms() + 3000;
		shared->busy = 1;
		while (shared->busy)
			check(now_ms() < end);
		_exit(KSFT_PASS);
	}
	wait_value(&shared->busy, 1);
	return pid;
}

static void release_spare(pid_t pid)
{
	shared->busy = 0;
	check(reap(pid) == 0);
}

static void rr(bool movable)
{
	int gate[2], ready[2];
	int64_t start;
	char byte = 0;
	pid_t pid, blocker = 0;

	check(!pin(movable ? spare : target));
	check(!pipe(gate) && !pipe(ready));
	pid = spawn();
	check(pid >= 0);
	if (!pid) {
		policy(0, SCHED_RR, 50);
		check(write(ready[1], &byte, 1) == 1);
		check(read(gate[0], &byte, 1) == 1);
		shared->step = 1;
		/* Neither RR peer may block or yield to pass this test. */
		wait_value(&shared->step, 2);
		_exit(KSFT_PASS);
	}
	check(read(ready[0], &byte, 1) == 1);
	if (movable) {
		/* The sleeper last ran on spare, not the full-dynticks CPU. */
		check(!pin(target));
		allow_both(pid);
		blocker = occupy_spare();
	}
	policy(0, SCHED_RR, 50);
	/* Let a full-dynticks CPU stop its tick before waking the peer. */
	start = now_ms();
	while (now_ms() - start < 50)
		;
	start = now_ms();
	check(write(gate[1], &byte, 1) == 1);
	wait_value(&shared->step, 1);
	if (movable)
		check(now_ms() - start < 100);
	shared->step = 2;
	check(reap(pid) == 0);
	if (movable)
		release_spare(blocker);
}

static int64_t interval_ns(void)
{
	struct timespec ts;

	check(!sched_rr_get_interval(0, &ts));
	return ts.tv_sec * 1000000000LL + ts.tv_nsec;
}

static void rt_interval(void)
{
	check(!pin(target));
	policy(0, SCHED_FIFO, 50);
	check(!interval_ns());
	policy(0, SCHED_RR, 50);
	check(interval_ns() > 0);
}

static int64_t runtime_ns(clockid_t clock)
{
	struct timespec ts;

	check(!clock_gettime(clock, &ts));
	return ts.tv_sec * 1000000000LL + ts.tv_nsec;
}

struct waiter {
	pid_t pid;
	int gate;
};

/*
 * The parent is pinned at normal priority. Each child runs on that CPU
 * at RT priority until it blocks, before the parent can widen its affinity.
 * An RR child can first consume a specified number of quarter slices.
 * Like fork(), return a zero pid in the child, here after wake_waiter().
 */
static struct waiter gated_task_after(int which, int priority, bool movable, int rr_quarters)
{
	int gate[2], ready[2];
	char byte = 0;
	pid_t pid;

	check(!pipe(gate) && !pipe(ready));
	pid = spawn();
	check(pid >= 0);
	if (!pid) {
		policy(0, which, priority);
		if (rr_quarters) {
			int64_t spent = interval_ns() * rr_quarters / 4;
			int64_t start;

			check(!sched_yield());
			start = runtime_ns(CLOCK_THREAD_CPUTIME_ID);
			while (runtime_ns(CLOCK_THREAD_CPUTIME_ID) - start < spent)
				;
		}
		check(write(ready[1], &byte, 1) == 1);
		check(read(gate[0], &byte, 1) == 1);
		return (struct waiter){ 0 };
	}
	close(gate[0]);
	close(ready[1]);
	check(read(ready[0], &byte, 1) == 1);
	close(ready[0]);
	if (movable)
		allow_both(pid);
	return (struct waiter){ pid, gate[1] };
}

static struct waiter gated_task(int which, int priority, bool movable)
{
	return gated_task_after(which, priority, movable, 0);
}

static struct waiter waiter(int which, int priority, int id, bool movable)
{
	struct waiter w = gated_task(which, priority, movable);
	int none = 0;

	if (w.pid)
		return w;
	if (id)
		atomic_compare_exchange_strong(&shared->first, &none, id);
	else
		shared->step = 1;
	_exit(KSFT_PASS);
}

static void wake_waiter(struct waiter w)
{
	char byte = 0;

	check(write(w.gate, &byte, 1) == 1);
}

static void finish_waiter(struct waiter w)
{
	check(!reap(w.pid));
	close(w.gate);
}

/*
 * A pipe write requests WF_SYNC but the writer can keep running. Neither
 * peer blocks or yields until the other acknowledges the wake. Placing
 * both on target strands the equal-priority reader. A higher-priority
 * reader would preempt the writer and strand it instead.
 */
static void fifo_sync(enum test test)
{
	struct waiter reader;

	check(!pin(target));
	reader = gated_task(SCHED_FIFO, test == FIFO_SYNC_EQUAL ? 50 : 51, true);
	if (!reader.pid) {
		shared->step = 1;
		wait_value(&shared->stop, 1);
		_exit(KSFT_PASS);
	}
	if (test != FIFO_SYNC_MIXED)
		policy(0, SCHED_FIFO, 50);
	wake_waiter(reader);
	shared->stop = 1;
	wait_value(&shared->step, 1);
	finish_waiter(reader);
}

/*
 * Give both peers the same two CPUs and warm up the synchronous wake path.
 * After the last write, keep the writer running at FIFO until the reader
 * replies through shared memory. A blocking read would hide a lost handoff.
 */
static void fifo_sync_pair(bool promote)
{
	int request[2], reply[2], i;
	char byte = 0;
	pid_t pid;

	allow_both(0);
	if (!promote)
		policy(0, SCHED_FIFO, 50);
	check(!pipe(request) && !pipe(reply));
	pid = spawn();
	check(pid >= 0);
	if (!pid) {
		for (i = 0; i < FIFO_ROUNDS; i++) {
			check(write(reply[1], &byte, 1) == 1);
			check(read(request[0], &byte, 1) == 1);
		}
		shared->step = 1;
		wait_value(&shared->stop, 1);
		_exit(KSFT_PASS);
	}
	for (i = 0; i < FIFO_ROUNDS; i++) {
		check(read(reply[0], &byte, 1) == 1);
		check(write(request[1], &byte, 1) == 1);
	}
	if (promote)
		policy(0, SCHED_FIFO, 50);
	wait_value(&shared->step, 1);
	shared->stop = 1;
	check(!reap(pid));
}

/*
 * One eventfd write wakes all six readers before target can schedule.
 * Each higher priority displaces the previous candidate. Keep the winner
 * running so a second pick on target cannot rescue a stranded reader.
 */
static void fifo_burst(void)
{
	pid_t readers[6], blocker;
	int fd = eventfd(0, EFD_SEMAPHORE);
	unsigned int i;

	if (fd < 0 && errno == ENOSYS)
		_exit(KSFT_SKIP);
	check(fd >= 0);
	check(!pin(target));
	for (i = 0; i < ARRAY_SIZE(readers); i++) {
		eventfd_t value;
		int none = 0;

		readers[i] = spawn();
		check(readers[i] >= 0);
		if (readers[i]) {
			/* The pinned RT child must block before we can run. */
			wait_value(&shared->step, i + 1);
			allow_both(readers[i]);
			continue;
		}
		policy(0, SCHED_FIFO, 41 + i);
		shared->step = i + 1;
		check(!eventfd_read(fd, &value) && value == 1);
		if (i == ARRAY_SIZE(readers) - 1) {
			shared->busy = 0;
			wait_value(&shared->first, ARRAY_SIZE(readers) - 1);
		} else {
			atomic_compare_exchange_strong(&shared->first, &none, i + 1);
		}
		_exit(KSFT_PASS);
	}
	blocker = occupy_spare();
	check(!eventfd_write(fd, ARRAY_SIZE(readers)));
	for (i = 0; i < ARRAY_SIZE(readers); i++)
		check(!reap(readers[i]));
	check(!reap(blocker));
	close(fd);
}

static struct waiter counting_peer(bool movable)
{
	struct waiter w = gated_task(SCHED_FIFO, 50, movable);

	if (w.pid)
		return w;
	while (!shared->stop) {
		shared->turns++;
		check(!sched_yield());
	}
	_exit(KSFT_PASS);
}

/*
 * A movable FIFO worker wakes its higher-priority parent on target. Let
 * spare take the interrupted head, then block the parent again. The other
 * movable worker and a pinned peer now contend as tails on target. Keep
 * the interrupted worker on spare until its partner has run on target.
 */
static void fifo_takeover(void)
{
	struct waiter holder, pinned, worker[2];
	int notify[2], i, start, turns;
	char byte = 0;

	check(!pin(spare));
	holder = gated_task(SCHED_FIFO, 50, false);
	if (!holder.pid) {
		while (!shared->stop) {
			shared->busy = 1;
			wait_value(&shared->busy, 0);
			check(!sched_yield());
		}
		_exit(KSFT_PASS);
	}

	check(!pin(target));
	wake_waiter(holder);
	wait_value(&shared->busy, 1);
	pinned = counting_peer(false);
	check(!pipe(notify));
	for (i = 0; i < 2; i++) {
		worker[i] = gated_task(SCHED_FIFO, 50, true);
		if (worker[i].pid)
			continue;
		while (!shared->stop) {
			check(sched_getcpu() == target);
			/* Return spare to its holder before creating a new head. */
			shared->step = 0;
			wait_value(&shared->busy, 1);
			check(write(notify[1], &byte, 1) == 1);
			if (shared->stop)
				break;
			check(sched_getcpu() == spare);
			shared->step = 1;
			wait_value(&shared->step, 0);
			check(!sched_yield());
		}
		_exit(KSFT_PASS);
	}

	policy(0, SCHED_FIFO, 80);
	wake_waiter(pinned);
	wake_waiter(worker[0]);
	wake_waiter(worker[1]);
	check(read(notify[0], &byte, 1) == 1);
	start = shared->turns;	/* Exclude a possible startup turn. */
	for (i = 0; i < FIFO_ROUNDS; i++) {
		shared->busy = 0;
		wait_value(&shared->step, 1);
		check(read(notify[0], &byte, 1) == 1);
	}
	turns = shared->turns - start;
	shared->stop = 1;
	shared->busy = 0;
	finish_waiter(holder);
	finish_waiter(pinned);
	finish_waiter(worker[0]);
	finish_waiter(worker[1]);
	ksft_print_msg("%d pinned turns in %d remote takeovers\n", turns, FIFO_ROUNDS);
	check(turns > 0);
}

/* Move a queued FIFO 55 task to the head of 50, then to its tail. */
static void head_to_tail(pid_t pid)
{
	policy(pid, SCHED_FIFO, 50);
	policy(pid, SCHED_FIFO, 45);
	policy(pid, SCHED_FIFO, 50);
}

/*
 * Each pinned worker reorders its queued peer without letting it run.
 * The temporary head must not cost the continuously queued movable peer
 * its turn on every yield.
 */
static void fifo_reorder(void)
{
	struct waiter peer, movable;
	pid_t other = getpid(), blocker = 0;

	check(!pin(target));
	movable = counting_peer(true);
	peer = gated_task(SCHED_FIFO, 50, false);
	if (peer.pid) {
		other = peer.pid;
		blocker = occupy_spare();
		policy(0, SCHED_FIFO, 50);
		wake_waiter(peer);
		wake_waiter(movable);
	}
	while (shared->step < FIFO_ROUNDS) {
		policy(0, SCHED_FIFO, 80);
		policy(other, SCHED_FIFO, 55);
		head_to_tail(other);
		policy(0, SCHED_FIFO, 50);
		shared->step++;
		check(!sched_yield());
	}
	shared->stop = 1;
	if (!peer.pid)
		_exit(KSFT_PASS);
	finish_waiter(peer);
	finish_waiter(movable);
	release_spare(blocker);
	ksft_print_msg("%d movable turns in %d pinned turns\n", shared->turns, FIFO_ROUNDS);
	check(shared->turns > 0);
}

static struct waiter rr_incumbent(bool shorter)
{
	struct waiter w = gated_task_after(SCHED_RR, 50, false, shorter ? 3 : 2);
	int64_t end;

	if (w.pid)
		return w;
	shared->turns++;
	if (shorter) {
		wait_value(&shared->step, 1);
		_exit(KSFT_PASS);
	}

	/*
	 * Start counting only after the other CPU is occupied by FIFO 90.
	 * Count execution time to allow for interruptions. If no peer runs
	 * in 20 whole quanta, record the delay and exit to free this CPU.
	 */
	wait_value(&shared->busy, 1);
	end = runtime_ns(CLOCK_THREAD_CPUTIME_ID) + 20 * interval_ns();
	while (!shared->step && runtime_ns(CLOCK_THREAD_CPUTIME_ID) < end)
		;
	if (!shared->step)
		shared->delayed++;
	_exit(KSFT_PASS);
}

/*
 * The FIFO peer last ran on the CPU with the shorter RR slice, so both
 * the tick dependency and the timer can land there. Preempt that CPU
 * just after the wake. The other RR must still rotate to the peer.
 */
static void rr_preempt_movable(void)
{
	int i, control = sched_getcpu();

	check(control >= 0);
	shared->preemptions = 0;
	shared->delayed = 0;
	for (i = 0; i < 32; i++) {
		struct waiter peer, high, shorter, longer;

		shared->busy = 0;
		shared->step = 0;
		shared->turns = 0;
		/* Alternate the CPU order so either test CPU can lose its timer. */
		check(!pin(i & 1 ? target : spare));
		peer = waiter(SCHED_FIFO, 50, 0, true);
		high = gated_task(SCHED_FIFO, 90, false);
		if (!high.pid) {
			if (!shared->step)
				shared->preemptions++;
			shared->busy = 1;
			wait_value(&shared->step, 1);
			_exit(KSFT_PASS);
		}
		shorter = rr_incumbent(true);
		check(!pin(i & 1 ? spare : target));
		longer = rr_incumbent(false);
		check(!pin(control));
		/* Vary the wake phase relative to the scheduler tick. */
		usleep(1500 + (i * 137) % 1000);
		wake_waiter(longer);
		wake_waiter(shorter);
		wait_value(&shared->turns, 2);
		wake_waiter(peer);
		wake_waiter(high);
		finish_waiter(peer);
		finish_waiter(high);
		finish_waiter(shorter);
		finish_waiter(longer);
	}
	ksft_print_msg("%d RR preemptions, %d waits over 20 quanta\n",
		       shared->preemptions, shared->delayed);
	/* A single disturbance of the guest need not fail the test. */
	check(shared->delayed < 2);
	if (shared->preemptions < 8)
		_exit(KSFT_SKIP);
}

static struct waiter overlap_incumbent(int cpu, int quarters, int64_t slice)
{
	struct waiter w;
	int64_t start;

	check(!pin(cpu));
	w = gated_task_after(SCHED_RR, 50, false, quarters);
	if (w.pid)
		return w;
	start = runtime_ns(CLOCK_THREAD_CPUTIME_ID);
	shared->turns++;
	wait_value(&shared->step, 1);
	/* Allow 1/8 slice of slack beyond the earlier survivor's half slice. */
	if (cpu == extra && shared->first == spare &&
	    runtime_ns(CLOCK_THREAD_CPUTIME_ID) - start > 5 * slice / 8)
		shared->delayed = 1;
	_exit(KSFT_PASS);
}

/*
 * The older FIFO peer can run on all three CPUs. The newer peer can
 * use only target and spare. Once FIFO 90 takes target, spare alone
 * cannot cover both peers. The earlier expiry on extra must still fire.
 */
static void rr_preempt_overlap(void)
{
	int control = sched_getcpu(), trials = 0, missed = 0;
	const int cpus[] = { spare, extra, target };
	int64_t slice = interval_ns();
	struct timespec res, tick;
	unsigned int i, j;
	cpu_set_t mask;

	check(control >= 0);
	check(!clock_getres(CLOCK_MONOTONIC, &res));
	check(!clock_getres(CLOCK_MONOTONIC_COARSE, &tick));
	/* Stay clear of early slice renewal and the periodic tick cutoff. */
	if (res.tv_nsec != 1 || slice / 4 < 200000 || 3 * slice / 4 >= tick.tv_nsec) {
		ksft_print_msg("requires three distinct sub-tick RR budgets and high-res timers\n");
		_exit(KSFT_SKIP);
	}

	CPU_ZERO(&mask);
	for (j = 0; j < ARRAY_SIZE(cpus); j++)
		CPU_SET(cpus[j], &mask);
	for (i = 0; i < 32; i++) {
		struct waiter broad, narrow, high, rr[ARRAY_SIZE(cpus)];
		int64_t start, setup;

		shared->step = 0;
		shared->busy = 0;
		shared->turns = 0;
		shared->delayed = 0;
		check(!pin(target));
		broad = gated_task(SCHED_FIFO, 50, false);
		if (!broad.pid) {
			shared->first = sched_getcpu();
			check(shared->first >= 0);
			shared->step = 1;
			_exit(KSFT_PASS);
		}
		check(!sched_setaffinity(broad.pid, sizeof(mask), &mask));
		narrow = gated_task(SCHED_FIFO, 50, true);
		if (!narrow.pid)
			_exit(KSFT_PASS);
		high = gated_task(SCHED_FIFO, 90, false);
		if (!high.pid) {
			int64_t end = runtime_ns(CLOCK_MONOTONIC) + 4 * slice;

			shared->busy = !shared->step;
			while (!shared->step && runtime_ns(CLOCK_MONOTONIC) < end)
				;
			_exit(KSFT_PASS);
		}
		/* Leave 3/4 on spare, 1/2 on extra and 1/4 on target. */
		for (j = 0; j < ARRAY_SIZE(cpus); j++)
			rr[j] = overlap_incumbent(cpus[j], j + 1, slice);
		check(!pin(control));
		usleep(1500 + (i * 137) % 1000);
		start = runtime_ns(CLOCK_MONOTONIC);
		for (j = 0; j < ARRAY_SIZE(cpus); j++)
			wake_waiter(rr[j]);
		wait_value(&shared->turns, 3);
		wake_waiter(broad);
		wake_waiter(narrow);
		wake_waiter(high);
		setup = runtime_ns(CLOCK_MONOTONIC) - start;
		finish_waiter(broad);
		finish_waiter(narrow);
		finish_waiter(high);
		for (j = 0; j < ARRAY_SIZE(cpus); j++)
			finish_waiter(rr[j]);
		/* Reject wakes spread over half the gap between planned expiries. */
		if (shared->busy && setup < slice / 8) {
			trials++;
			missed += shared->delayed;
		}
	}
	ksft_print_msg("%d missed early RR expiries in %d overlapping preemptions\n",
		       missed, trials);
	if (trials < 12)
		_exit(KSFT_SKIP);
	/* Require repeated overruns before blaming timer selection. */
	check(missed * 4 < trials);
}

static bool resume_trial(int which, bool movable, bool peer_movable)
{
	struct waiter peer, high;
	int64_t start, slice, peer_start = 0;
	clockid_t peer_clock = 0;
	int first;
	bool unspent;

	shared->first = 0;
	shared->step = 0;
	peer = waiter(which, 50, 1, peer_movable);
	high = waiter(SCHED_FIFO, 80, 0, false);
	if (which == SCHED_RR) {
		check(!clock_getcpuclockid(peer.pid, &peer_clock));
		peer_start = runtime_ns(peer_clock);
	}
	if (movable)
		allow_both(0);
	policy(0, which, 50);
	slice = interval_ns();
	start = runtime_ns(CLOCK_THREAD_CPUTIME_ID);
	check(!sched_yield());
	wake_waiter(peer);
	wake_waiter(high);
	first = shared->first;
	check(shared->step == 1);
	/* An expired quantum would legitimately put the peer first. */
	unspent = which == SCHED_FIFO || runtime_ns(CLOCK_THREAD_CPUTIME_ID) - start < slice / 2;
	if (unspent)
		check(!first);
	check(!sched_yield());
	/*
	 * An RR peer can exhaust a short remaining quantum in read(),
	 * before it publishes the user-space acknowledgment. It must
	 * have received CPU time since leaving the blocked state.
	 */
	if (!shared->first)
		check(which == SCHED_RR && runtime_ns(peer_clock) > peer_start);
	finish_waiter(high);
	finish_waiter(peer);
	check(shared->first == 1);
	return unspent;
}

static void resume_turn(int which, bool movable, bool peer_movable)
{
	pid_t blocker = 0;
	int tries;

	check(!pin(target));
	if (movable || peer_movable)
		blocker = occupy_spare();
	for (tries = 0; tries < 3; tries++) {
		if (resume_trial(which, movable, peer_movable))
			break;
		/* Retry a slow RR trial with fresh, initially pinned children. */
		policy(0, SCHED_OTHER, 0);
		check(!pin(target));
	}
	if (blocker)
		release_spare(blocker);
	if (tries == 3)
		_exit(KSFT_SKIP);
}

enum change { SAME_POLICY, SAME_MASK, SAME_RT_PRIO, LOWER, RAISE };

static void fifo_order(bool movable, bool peer_movable)
{
	bool mixed = movable != peer_movable;
	enum change change, last = mixed ? LOWER : RAISE;
	pid_t blocker = 0;

	check(!pin(target));
	if (movable || peer_movable)
		blocker = occupy_spare();
	/* The mixed cases below exercise competing head insertions. */
	for (change = mixed ? LOWER : SAME_POLICY; change <= last; change++) {
		int prio = change == LOWER ? 55 : change == RAISE ? 45 : 50;
		int peer_prio = mixed && movable ? 55 : 50;
		struct waiter a = waiter(SCHED_FIFO, prio, 1, movable);
		struct waiter b = waiter(SCHED_FIFO, peer_prio, 2, peer_movable);
		cpu_set_t mask;

		shared->first = 0;
		policy(0, SCHED_FIFO, 80);
		/* At equal priority A starts first. Otherwise B is already waiting. */
		wake_waiter(prio == 50 ? a : b);
		/* B's old head position must not override A's new one. */
		if (peer_prio == 55)
			head_to_tail(b.pid);
		wake_waiter(prio == 50 ? b : a);
		if (change == SAME_MASK) {
			check(!sched_getaffinity(a.pid, sizeof(mask), &mask));
			check(!sched_setaffinity(a.pid, sizeof(mask), &mask));
		} else if (change == SAME_POLICY) {
			policy(a.pid, SCHED_FIFO, 50);
			policy(a.pid, SCHED_FIFO | SCHED_RESET_ON_FORK, 50);
			check(syscall(SYS_sched_getscheduler, a.pid) ==
			      (SCHED_FIFO | SCHED_RESET_ON_FORK));
		} else if (change == SAME_RT_PRIO) {
			/* Keep A queued for both changes so no RR slice can expire. */
			policy(a.pid, SCHED_RR, 50);
			check(syscall(SYS_sched_getscheduler, a.pid) == SCHED_RR);
			policy(a.pid, SCHED_FIFO, 50);
			check(syscall(SYS_sched_getscheduler, a.pid) == SCHED_FIFO);
		} else {
			policy(a.pid, SCHED_FIFO, 50);
		}
		check(!shared->first);
		policy(0, SCHED_OTHER, 0);
		finish_waiter(a);
		finish_waiter(b);
		check(shared->first == (change == RAISE ? 2 : 1));
	}
	if (mixed) {
		struct waiter a = waiter(SCHED_FIFO, 55, 1, movable);
		struct waiter b = waiter(SCHED_FIFO, 55, 2, peer_movable);

		/*
		 * Both queues get a head insertion. Lower A last so it must
		 * run first, regardless of which queue holds it.
		 */
		shared->first = 0;
		policy(0, SCHED_FIFO, 80);
		wake_waiter(b);
		wake_waiter(a);
		policy(b.pid, SCHED_FIFO, 50);
		policy(a.pid, SCHED_FIFO, 50);
		check(!shared->first);
		policy(0, SCHED_OTHER, 0);
		finish_waiter(a);
		finish_waiter(b);
		check(shared->first == 1);
	}
	if (blocker)
		release_spare(blocker);
}

/*
 * All three waiters compete on target. Alternating sources would run
 * the movable waiter before the second pinned one. A yield must put
 * each behind both peers, including those waiting on the other queue.
 */
static void fifo_mixed_tails(void)
{
	struct waiter w[3];
	pid_t blocker;
	int i;

	check(!pin(target));
	blocker = occupy_spare();
	for (i = 0; i < ARRAY_SIZE(w); i++) {
		w[i] = gated_task(SCHED_FIFO, 50, i == 2);
		if (!w[i].pid) {
			check(atomic_fetch_add(&shared->step, 1) == i);
			check(!sched_yield());
			check(atomic_fetch_add(&shared->step, 1) == i + ARRAY_SIZE(w));
			_exit(KSFT_PASS);
		}
	}
	policy(0, SCHED_FIFO, 80);
	for (i = 0; i < ARRAY_SIZE(w); i++)
		wake_waiter(w[i]);
	policy(0, SCHED_OTHER, 0);
	for (i = 0; i < ARRAY_SIZE(w); i++)
		finish_waiter(w[i]);
	release_spare(blocker);
}

/* Move the older tail into the younger one's queue before either can run. */
static void fifo_move_tail(bool widen)
{
	struct waiter older, younger;
	pid_t blocker;
	cpu_set_t mask;

	check(!pin(target));
	blocker = occupy_spare();
	older = waiter(SCHED_FIFO, 50, 1, !widen);
	younger = waiter(SCHED_FIFO, 50, 2, widen);
	policy(0, SCHED_FIFO, 80);
	wake_waiter(older);
	wake_waiter(younger);
	check(!sched_getaffinity(younger.pid, sizeof(mask), &mask));
	check(!sched_setaffinity(older.pid, sizeof(mask), &mask));
	check(!shared->first);
	policy(0, SCHED_OTHER, 0);
	finish_waiter(older);
	finish_waiter(younger);
	release_spare(blocker);
	check(shared->first == 1);
}

/*
 * Both ordinary owners can offer service to the BATCH waiter. The last
 * CPU in the mask initially receives the tick request. Change its policy
 * before it can serve the waiter. The other owner must rotate unaided.
 */
static void batch_handoff(void)
{
	struct waiter low;
	int64_t start;
	pid_t owner;

	check(!pin(target));
	low = waiter(SCHED_BATCH, 0, 0, true);
	check(!setpriority(PRIO_PROCESS, low.pid, 19));
	owner = spawn();
	check(owner >= 0);
	if (!owner) {
		check(!pin(spare));
		shared->busy = 1;
		wait_value(&shared->step, 1);
		_exit(KSFT_PASS);
	}
	wait_value(&shared->busy, 1);
	/* As in rr(), allow both full-dynticks CPUs to stop their ticks. */
	start = now_ms();
	while (now_ms() - start < 50)
		;
	wake_waiter(low);
	policy(0, SCHED_FIFO, 60);
	wait_value(&shared->step, 1);
	check(!reap(owner));
	finish_waiter(low);
}

static void timer_slack(void)
{
	int original = prctl(PR_GET_TIMERSLACK);
	pid_t pid;

	check(!pin(target) && original > 0);
	check(!prctl(PR_SET_TIMERSLACK, 350000UL));
	check(prctl(PR_GET_TIMERSLACK) == 350000);
	policy(0, SCHED_FIFO, 30);
	check(!prctl(PR_GET_TIMERSLACK));
	policy(0, SCHED_OTHER, 0);
	check(prctl(PR_GET_TIMERSLACK) == original);
	policy(0, SCHED_RR | SCHED_RESET_ON_FORK, 30);
	check(!prctl(PR_GET_TIMERSLACK));
	pid = spawn();
	check(pid >= 0);
	if (!pid) {
		check(syscall(SYS_sched_getscheduler, 0) == SCHED_OTHER);
		check(prctl(PR_GET_TIMERSLACK) == original);
		_exit(KSFT_PASS);
	}
	check(reap(pid) == 0);
}

static void soft_limit(int sig)
{
	shared->soft = sig == SIGXCPU;
}

static void rt_limit(bool remote)
{
	struct rlimit limit = { .rlim_cur = 30000, .rlim_max = 120000 };
	pid_t pid = spawn();
	int64_t end;
	int status;

	check(pid >= 0);
	if (!pid) {
		check(!pin(target));
		check(signal(SIGXCPU, soft_limit) != SIG_ERR);
		if (!remote)
			check(!setrlimit(RLIMIT_RTTIME, &limit));
		policy(0, SCHED_FIFO, 40);
		shared->step = 1;
		end = now_ms() + 3000;
		while (now_ms() < end)
			;
		_exit(KSFT_FAIL);
	}
	if (remote) {
		wait_value(&shared->step, 1);
		usleep(50000);
		check(!prlimit(pid, RLIMIT_RTTIME, &limit, NULL));
	}
	status = reap(pid);
	check(shared->soft && WIFSIGNALED(status) && WTERMSIG(status) == SIGKILL);
}

/* A disabled sched_yield() succeeds without giving a peer its turn. */
static bool needs_yield(enum test test)
{
	switch (test) {
	case FIFO_RESUME:
	case RR_RESUME:
	case FIFO_RESUME_MOVABLE:
	case RR_RESUME_MOVABLE:
	case FIFO_RESUME_OVER_PINNED:
	case RR_RESUME_OVER_PINNED:
	case FIFO_RESUME_OVER_MOVABLE:
	case RR_RESUME_OVER_MOVABLE:
	case FIFO_TAKEOVER:
	case FIFO_REORDER:
	case FIFO_MIXED_TAILS:
	case RR_PREEMPT_MOVABLE:
	case RR_PREEMPT_OVERLAP:
		return true;
	default:
		return false;
	}
}

static void run(enum test test, bool yield_enabled)
{
	int64_t end = now_ms() + 5000;
	int status;
	pid_t pid;

	if (test == RR_PREEMPT_OVERLAP && extra < 0) {
		ksft_test_result_skip("%s requires four CPUs\n", names[test]);
		return;
	}
	if (test >= FIFO_RESUME_MOVABLE && test <= RR_WAKE_MOVABLE && spare < 0) {
		ksft_test_result_skip("%s requires three CPUs\n", names[test]);
		return;
	}
	if (!yield_enabled && needs_yield(test)) {
		ksft_test_result_skip("%s requires nonzero kernel.yield_type\n", names[test]);
		return;
	}
	shared->step = 0;
	shared->soft = 0;
	shared->busy = 0;
	shared->first = 0;
	shared->turns = 0;
	shared->stop = 0;
	pid = spawn();
	if (pid < 0)
		ksft_exit_fail_perror("fork");
	if (!pid) {
		if (test == RR_ROTATE || test == RR_WAKE_MOVABLE)
			rr(test == RR_WAKE_MOVABLE);
		else if (test == RT_INTERVAL)
			rt_interval();
		else if (test == FIFO_RESUME || test == RR_RESUME)
			resume_turn(test == FIFO_RESUME ? SCHED_FIFO : SCHED_RR, false, false);
		else if (test == FIFO_RESUME_MOVABLE || test == RR_RESUME_MOVABLE)
			resume_turn(test == FIFO_RESUME_MOVABLE ? SCHED_FIFO : SCHED_RR,
				    true, true);
		else if (test == FIFO_RESUME_OVER_PINNED || test == RR_RESUME_OVER_PINNED)
			resume_turn(test == FIFO_RESUME_OVER_PINNED ? SCHED_FIFO : SCHED_RR,
				    true, false);
		else if (test == FIFO_RESUME_OVER_MOVABLE || test == RR_RESUME_OVER_MOVABLE)
			resume_turn(test == FIFO_RESUME_OVER_MOVABLE ? SCHED_FIFO : SCHED_RR,
				    false, true);
		else if (test == FIFO_ORDER || test == FIFO_ORDER_MOVABLE)
			fifo_order(test == FIFO_ORDER_MOVABLE, test == FIFO_ORDER_MOVABLE);
		else if (test == FIFO_LOWER_OVER_PINNED || test == FIFO_LOWER_OVER_MOVABLE)
			fifo_order(test == FIFO_LOWER_OVER_PINNED, test == FIFO_LOWER_OVER_MOVABLE);
		else if (test == FIFO_TAKEOVER)
			fifo_takeover();
		else if (test == FIFO_REORDER)
			fifo_reorder();
		else if (test == FIFO_MIXED_TAILS)
			fifo_mixed_tails();
		else if (test == FIFO_NARROW_TAIL || test == FIFO_WIDEN_TAIL)
			fifo_move_tail(test == FIFO_WIDEN_TAIL);
		else if (test == FIFO_SYNC_EQUAL || test == FIFO_SYNC_HIGHER ||
			 test == FIFO_SYNC_MIXED)
			fifo_sync(test);
		else if (test == FIFO_SYNC_MOVABLE || test == FIFO_SYNC_PROMOTE)
			fifo_sync_pair(test == FIFO_SYNC_PROMOTE);
		else if (test == FIFO_BURST)
			fifo_burst();
		else if (test == RR_PREEMPT_MOVABLE)
			rr_preempt_movable();
		else if (test == RR_PREEMPT_OVERLAP)
			rr_preempt_overlap();
		else if (test == BATCH_HANDOFF)
			batch_handoff();
		else if (test == TIMER_SLACK)
			timer_slack();
		else if (test == RT_LIMIT || test == RT_PRLIMIT)
			rt_limit(test == RT_PRLIMIT);
		else
			fifo(test);
		_exit(KSFT_PASS);
	}

	/* A stuck test cannot starve this controller on a separate vCPU. */
	while (now_ms() < end) {
		if (waitpid(pid, &status, WNOHANG) == pid) {
			if (WIFEXITED(status) && WEXITSTATUS(status) == KSFT_SKIP) {
				const char *reason = test == FIFO_BURST ?
					"requires CONFIG_EVENTFD" : "exceeded timing window";

				ksft_test_result_skip("%s %s\n", names[test], reason);
			} else {
				ksft_test_result(status == 0, "%s\n", names[test]);
			}
			return;
		}
		usleep(5000);
	}
	kill(pid, SIGKILL);
	ksft_exit_fail_msg("%s timed out\n", names[test]);
}

static bool virtual_machine(void)
{
#if defined(__x86_64__) || defined(__i386__)
	unsigned int a, b, c, d;

	__cpuid_count(1, 0, a, b, c, d);
	return c & (1U << 31);
#else
	return !access("/sys/hypervisor/type", F_OK) ||
	       !access("/proc/device-tree/hypervisor", F_OK);
#endif
}

int main(void)
{
	const char *opt = getenv("LFBMQ_RT_DISPOSABLE_VM");
	int control = -1;
	int yield_type = 0;
	unsigned int i;
	cpu_set_t mask;
	FILE *f;

	ksft_print_header();
	if (!opt || strcmp(opt, "1") || !virtual_machine())
		ksft_exit_skip("requires a disposable VM and LFBMQ_RT_DISPOSABLE_VM=1\n");
	if (geteuid() || syscall(SYS_sched_getscheduler, 0) != SCHED_OTHER ||
	    access("/proc/sys/kernel/sched_ttwu_queue", F_OK))
		ksft_exit_skip("requires root, SCHED_OTHER and LFBMQ\n");
	if (sched_getaffinity(0, sizeof(mask), &mask))
		ksft_exit_fail_perror("sched_getaffinity");
	for (i = 0; i < CPU_SETSIZE; i++) {
		if (!CPU_ISSET(i, &mask))
			continue;
		if (control < 0)
			control = i;
		else if (target != control) {
			extra = spare;
			spare = target;
		}
		target = i;
	}
	if (control < 0 || control == target)
		ksft_exit_skip("requires at least two available CPUs\n");
	if (pin(control))
		ksft_exit_fail_perror("sched_setaffinity");
	shared = mmap(NULL, sizeof(*shared), PROT_READ | PROT_WRITE,
		      MAP_SHARED | MAP_ANONYMOUS, -1, 0);
	if (shared == MAP_FAILED)
		ksft_exit_fail_perror("mmap");

	f = fopen("/proc/sys/kernel/yield_type", "r");
	if (f) {
		if (fscanf(f, "%d", &yield_type) != 1)
			yield_type = 0;
		fclose(f);
	}
	ksft_set_plan(ARRAY_SIZE(names));
	ksft_print_msg("control CPU %d, RT CPU %d\n", control, target);
	for (i = 0; i < ARRAY_SIZE(names); i++)
		run(i, yield_type != 0);
	ksft_finished();
}
