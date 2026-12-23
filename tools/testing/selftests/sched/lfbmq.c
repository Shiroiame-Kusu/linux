// SPDX-License-Identifier: GPL-2.0
/*
 * Exercise LFBMQ's local and global queues with runnable, bounded workers.
 * Use taskset to choose the control CPU and two otherwise quiet test CPUs.
 * Set LFBMQ_TEST_GRQ=1 to stress concurrent picks and affinity changes.
 */
#define _GNU_SOURCE
#include <poll.h>
#include <limits.h>
#include <sched.h>
#include <signal.h>
#include <stdatomic.h>
#include <stdint.h>
#include <stdlib.h>
#include <sys/mman.h>
#include <sys/resource.h>
#include <sys/syscall.h>
#include <sys/wait.h>
#include <time.h>
#include "../kselftest.h"

#define NS_PER_MS 1000000LL
#define MAX_WORKERS 16
#define YIELDS 4096

enum test { NORMAL, IDLE, MIXED_NICE, RUNNABLE, YIELD_PAIR };

static int cpus[3];

static struct {
	int64_t start;
	int64_t probe_cpu;
	atomic_int ready, warm, done;
	atomic_int turns[2];
	int64_t yield_cpu[2];
	long switches[2];
	atomic_int round, ack[MAX_WORKERS];
} *shared;

static int64_t now(clockid_t clock)
{
	struct timespec ts;

	if (clock_gettime(clock, &ts))
		ksft_exit_fail_perror("clock_gettime");
	return ts.tv_sec * 1000000000LL + ts.tv_nsec;
}

static void sleep_until(int64_t ns)
{
	struct timespec ts = { ns / 1000000000, ns % 1000000000 };
	int ret;

	do {
		ret = clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, NULL);
	} while (ret == EINTR);
	if (ret)
		ksft_exit_fail_msg("clock_nanosleep failed: %s\n", strerror(ret));
}

static int pin(int cpu, bool both)
{
	cpu_set_t set;

	CPU_ZERO(&set);
	CPU_SET(cpu, &set);
	if (both)
		CPU_SET(cpus[2], &set);
	return sched_setaffinity(0, sizeof(set), &set);
}

/* Keep both peers runnable until the slower one finishes measuring. */
static void yield_barrier(atomic_int *arrived)
{
	int64_t end = now(CLOCK_MONOTONIC) + 1000 * NS_PER_MS;

	atomic_fetch_add(arrived, 1);
	while (*arrived < 2) {
		if (sched_yield() || (*arrived < 2 && now(CLOCK_MONOTONIC) >= end))
			_exit(KSFT_FAIL);
	}
}

static long context_switches(void)
{
	struct rusage usage;

	if (getrusage(RUSAGE_SELF, &usage))
		_exit(KSFT_FAIL);
	return usage.ru_nvcsw + usage.ru_nivcsw;
}

static void yield_pair(int index)
{
	int64_t used;
	long before;
	int i;

	yield_barrier(&shared->ready);
	/*
	 * Check actual peer progress separately. An unrelated preemption
	 * also increments the switch counter used by the timed loop. The
	 * peer can be preempted between resuming and publishing its turn.
	 * Require a switch on every yield, then wait for its acknowledgment.
	 * The controller enforces the deadline on both workers.
	 */
	for (i = 1; i <= 128; i++) {
		shared->turns[index] = i;
		do {
			before = context_switches();
			if (sched_yield() || context_switches() == before)
				_exit(KSFT_FAIL);
		} while (shared->turns[1 - index] < i);
	}
	yield_barrier(&shared->warm);
	before = context_switches();
	used = now(CLOCK_PROCESS_CPUTIME_ID);
	for (i = 0; i < YIELDS; i++) {
		if (sched_yield())
			_exit(KSFT_FAIL);
	}
	shared->yield_cpu[index] = now(CLOCK_PROCESS_CPUTIME_ID) - used;
	shared->switches[index] = context_switches() - before;
	yield_barrier(&shared->done);
	_exit(KSFT_PASS);
}

static void worker(enum test test, int index, bool probe, int gate)
{
	struct sched_param param = {};
	bool pair = test == NORMAL || test == IDLE;
	int cpu = pair && !probe ? cpus[1 + index % 2] : cpus[1];
	int64_t start, end, used;
	char byte;

	if (pin(cpu, pair && probe))
		_exit(KSFT_FAIL);
	if (test == IDLE || test == YIELD_PAIR) {
		if (syscall(SYS_sched_setscheduler, 0, SCHED_IDLE, &param))
			_exit(KSFT_FAIL);
	} else if (setpriority(PRIO_PROCESS, 0, test == MIXED_NICE ?
			       (probe ? 2 : 0) : 19)) {
		_exit(KSFT_FAIL);
	}

	/* The controller publishes a common deadline and closes the pipe. */
	if (read(gate, &byte, 1) != 0 || !shared->start)
		_exit(KSFT_FAIL);
	if (test == YIELD_PAIR)
		yield_pair(index);
	start = shared->start;
	end = start + 800 * NS_PER_MS;
	if (now(CLOCK_MONOTONIC) >= start)
		_exit(KSFT_SKIP);
	sleep_until(start + (probe ? 150 : 0) * NS_PER_MS);

	/* Drop the probe's wake boost to compete at its steady-state rank. */
	if (probe && test != IDLE && sched_yield())
		_exit(KSFT_FAIL);
	used = now(CLOCK_PROCESS_CPUTIME_ID);
	while (now(CLOCK_MONOTONIC) < end)
		;
	if (probe)
		shared->probe_cpu = now(CLOCK_PROCESS_CPUTIME_ID) - used;
	_exit(KSFT_PASS);
}

static bool runnable_count(const pid_t *pids)
{
	unsigned int system;
	int i;
	FILE *f;

	for (i = 0; i < MAX_WORKERS; i++) {
		char path[64], buf[256], *end;

		snprintf(path, sizeof(path), "/proc/%d/stat", pids[i]);
		f = fopen(path, "r");
		if (!f)
			return false;
		end = fgets(buf, sizeof(buf), f) ? strrchr(buf, ')') : NULL;
		fclose(f);
		if (!end || strncmp(end, ") R ", 4))
			return false;
	}
	f = fopen("/proc/loadavg", "r");
	if (!f)
		return false;
	i = fscanf(f, "%*s %*s %*s %u/", &system);
	fclose(f);
	if (i != 1)
		return false;
	ksft_print_msg("%d pinned runnable workers, %u system-wide\n",
		       MAX_WORKERS, system);
	return system >= MAX_WORKERS;
}

/* The controller has its own CPU, even if an idle worker cannot make progress. */
static int wait_worker(pid_t pid, int64_t end)
{
	int status;

	while (now(CLOCK_MONOTONIC) < end) {
		pid_t ret = waitpid(pid, &status, WNOHANG);

		if (ret == pid)
			return WIFEXITED(status) ? WEXITSTATUS(status) : KSFT_FAIL;
		if (ret < 0 && errno != EINTR)
			return KSFT_FAIL;
		usleep(1000);
	}
	kill(pid, SIGKILL);
	waitpid(pid, &status, 0);
	return KSFT_FAIL;
}

static void run(enum test test, const char *name)
{
	int count = test == RUNNABLE ? MAX_WORKERS :
		    test == NORMAL || test == IDLE ? 5 : 2;
	int gate[2], i, status, rc = KSFT_PASS;
	pid_t pids[MAX_WORKERS];

	if (pipe(gate))
		ksft_exit_fail_perror("pipe");
	memset(shared, 0, sizeof(*shared));
	for (i = 0; i < count; i++) {
		pids[i] = fork();
		if (pids[i] < 0)
			ksft_exit_fail_perror("fork");
		if (!pids[i]) {
			close(gate[1]);
			worker(test, i, test != RUNNABLE && i == count - 1, gate[0]);
		}
	}
	close(gate[0]);
	shared->start = now(CLOCK_MONOTONIC) + 200 * NS_PER_MS;
	close(gate[1]);
	if (test == RUNNABLE) {
		sleep_until(shared->start + 400 * NS_PER_MS);
		if (!runnable_count(pids))
			rc = KSFT_FAIL;
	}
	for (i = 0; i < count; i++) {
		status = wait_worker(pids[i], shared->start + 5000 * NS_PER_MS);
		if (status != KSFT_PASS && status != KSFT_SKIP)
			rc = KSFT_FAIL;
		else if (rc == KSFT_PASS && status == KSFT_SKIP)
			rc = KSFT_SKIP;
	}
	if (rc == KSFT_SKIP)
		ksft_test_result_skip("%s (worker missed setup window)\n", name);
	else if (test == YIELD_PAIR)
		ksft_test_result(rc == KSFT_PASS && shared->switches[0] >= YIELDS &&
				 shared->switches[1] >= YIELDS,
				 "%s (%d yields each, %ld/%ld switches, %lld CPU ns/yield)\n",
				 name, YIELDS, shared->switches[0], shared->switches[1],
				 (long long)(shared->yield_cpu[0] + shared->yield_cpu[1]) /
				 (2 * YIELDS));
	else if (test == RUNNABLE)
		ksft_test_result(rc == KSFT_PASS, "%s\n", name);
	else
		ksft_test_result(rc == KSFT_PASS && shared->probe_cpu >= NS_PER_MS,
				 "%s (probe CPU time %lld us)\n", name,
				 (long long)shared->probe_cpu / 1000);
}

/*
 * Two nice-0 workers pass a single byte back and forth on one CPU. Their
 * budgets usually expire on a blocking switch. The weaker probe starts
 * the exchange and must run again after the second worker receives the
 * byte. Only its acknowledgment allows the workers to stop. No particular
 * tick phase, number of exchanges or minimum CPU share is required.
 */
static void blocking_service(void)
{
	int64_t end = now(CLOCK_MONOTONIC) + 5000 * NS_PER_MS;
	int channel[2][2], i, n;
	pid_t pids[3];
	bool ok = true;

	memset(shared, 0, sizeof(*shared));
	if (pipe(channel[0]) || pipe(channel[1]))
		ksft_exit_fail_perror("pipe");
	for (n = 0; n < 3; n++) {
		char byte = 0;

		pids[n] = fork();
		if (pids[n] < 0)
			break;
		if (pids[n])
			continue;
		if (pin(cpus[1], false))
			_exit(KSFT_FAIL);
		if (n == 2) {
			struct sched_param param = {};

			if (setpriority(PRIO_PROCESS, 0, 19) ||
			    syscall(SYS_sched_setscheduler, 0, SCHED_BATCH, &param) ||
			    write(channel[0][1], &byte, 1) != 1)
				_exit(KSFT_FAIL);
			while (!shared->ready)
				if (now(CLOCK_MONOTONIC) >= end)
					_exit(KSFT_FAIL);
			shared->done = 1;
			_exit(KSFT_PASS);
		}
		close(channel[n][1]);
		close(channel[!n][0]);
		while (read(channel[n][0], &byte, 1) == 1) {
			if (byte)
				_exit(KSFT_PASS);
			if (now(CLOCK_MONOTONIC) >= end)
				break;
			if (n) {
				shared->ready = 1;
				byte = shared->done;
			}
			if (write(channel[!n][1], &byte, 1) != 1)
				break;
			if (byte)
				_exit(KSFT_PASS);
		}
		_exit(KSFT_FAIL);
	}
	for (i = 0; i < 2; i++) {
		close(channel[i][0]);
		close(channel[i][1]);
	}
	for (i = 0; i < n; i++)
		if (wait_worker(pids[i], end) != KSFT_PASS)
			ok = false;
	ksft_test_result(ok && n == 3 && shared->done,
			 "lower BATCH rank runs during blocking handoffs\n");
}

/*
 * Race short blocking waits against wakeups and changes between a single
 * CPU and a shared mask. Every request needs its own acknowledgment.
 * This stresses ownership changes without any scheduler instrumentation.
 */
static void moving_waiter(void)
{
	const int rounds = 2048;
	int request[2], reply[2], i;
	int64_t end = now(CLOCK_MONOTONIC) + 5000 * NS_PER_MS;
	struct pollfd ack;
	pid_t pid;
	char byte;

	if (pipe(request) || pipe(reply))
		ksft_exit_fail_perror("pipe");
	pid = fork();
	if (pid < 0)
		ksft_exit_fail_perror("fork");
	if (!pid) {
		close(request[1]);
		close(reply[0]);
		for (i = 0; i < rounds; i++) {
			if (read(request[0], &byte, 1) != 1 ||
			    (!(i & 1) && sched_getcpu() != cpus[1 + ((i >> 1) & 1)]) ||
			    write(reply[1], &byte, 1) != 1)
				_exit(KSFT_FAIL);
		}
		_exit(KSFT_PASS);
	}
	close(request[0]);
	close(reply[1]);
	ack = (struct pollfd){ .fd = reply[0], .events = POLLIN };
	for (i = 0; i < rounds && now(CLOCK_MONOTONIC) < end; i++) {
		cpu_set_t mask;
		char seq = i;

		CPU_ZERO(&mask);
		CPU_SET(cpus[1 + ((i >> 1) & 1)], &mask);
		if (i & 1) {
			CPU_SET(cpus[1], &mask);
			CPU_SET(cpus[2], &mask);
		}
		if (sched_setaffinity(pid, sizeof(mask), &mask) ||
		    write(request[1], &seq, 1) != 1 || poll(&ack, 1, 1000) != 1 ||
		    read(reply[0], &byte, 1) != 1 || byte != seq)
			break;
	}
	close(request[1]);
	close(reply[0]);
	ksft_test_result(wait_worker(pid, end) == KSFT_PASS && i == rounds,
			 "blocking wakes across changing CPU masks (%d/%d)\n", i, rounds);
}

#define GRQ_ROUNDS 64

/* Alternate a fully movable rank with a changing set of pinned competitors. */
static void grq_mask(cpu_set_t *mask, int index, int round)
{
	int role = (index + round / 2) % 4;

	CPU_ZERO(mask);
	if ((round & 1) || role >= 2) {
		CPU_SET(cpus[1], mask);
		CPU_SET(cpus[2], mask);
	} else {
		CPU_SET(cpus[1 + role], mask);
	}
}

static void grq_worker(int index, int64_t end)
{
	int seen = 0;

	if (pin(cpus[1], true) || sched_yield())
		_exit(KSFT_FAIL);
	shared->ready++;
	while (seen < GRQ_ROUNDS) {
		int round = shared->round;
		cpu_set_t mask;
		int cpu;

		/* Race both ordinary expiries and explicit yields against removal. */
		if (now(CLOCK_MONOTONIC) >= end || round < 0)
			_exit(KSFT_FAIL);
		if (round == seen) {
			if ((seen & 2) && sched_yield())
				_exit(KSFT_FAIL);
			continue;
		}
		grq_mask(&mask, index, round);
		cpu = sched_getcpu();
		if (round != seen + 1 || cpu < 0 || !CPU_ISSET(cpu, &mask) ||
		    atomic_fetch_add(&shared->ack[index], 1) != seen)
			_exit(KSFT_FAIL);
		seen++;
	}
	_exit(KSFT_PASS);
}

/*
 * Keep all workers runnable while their masks change. Publish the round
 * only once every setter has returned. No mask can change again before
 * every worker acknowledges exactly once on an allowed CPU.
 */
static void grq_handoffs(void)
{
	int64_t end = now(CLOCK_MONOTONIC) + 8000 * NS_PER_MS;
	int i, n, rounds = 0;
	pid_t pids[MAX_WORKERS];
	bool ok = true;

	memset(shared, 0, sizeof(*shared));
	for (n = 0; n < MAX_WORKERS; n++) {
		pids[n] = fork();
		if (pids[n] < 0)
			goto out;
		if (!pids[n])
			grq_worker(n, end);
	}
	while (shared->ready != n) {
		if (now(CLOCK_MONOTONIC) >= end)
			goto out;
		usleep(100);
	}
	while (rounds < GRQ_ROUNDS) {
		for (i = 0; i < n; i++) {
			cpu_set_t mask;

			grq_mask(&mask, i, rounds + 1);
			if (sched_setaffinity(pids[i], sizeof(mask), &mask))
				goto out;
		}
		shared->round = rounds + 1;
		for (i = 0; i < n; i++) {
			while (shared->ack[i] != rounds + 1) {
				if (now(CLOCK_MONOTONIC) >= end)
					goto out;
				usleep(100);
			}
		}
		rounds++;
	}
out:
	shared->round = -1;
	for (i = 0; i < n; i++)
		if (wait_worker(pids[i], end) != KSFT_PASS)
			ok = false;
	ksft_test_result(ok && rounds == GRQ_ROUNDS,
			 "concurrent GRQ picks and affinity changes (%d workers, %d/%d rounds)\n",
			 n, rounds, GRQ_ROUNDS);
}

/* Field 18 (priority) of /proc/self/stat, after the comm field. */
static int stat_priority(void)
{
	char buf[1024];
	char *p;
	FILE *f;
	int i, prio;

	f = fopen("/proc/self/stat", "r");
	if (!f)
		return INT_MIN;
	if (!fgets(buf, sizeof(buf), f)) {
		fclose(f);
		return INT_MIN;
	}
	fclose(f);
	p = strrchr(buf, ')');
	if (!p)
		return INT_MIN;
	p += 2;
	/* token 0 is state (field 3); field 18 is token 15 */
	for (i = 0; i < 15; i++) {
		p = strchr(p, ' ');
		if (!p)
			return INT_MIN;
		p++;
	}
	return sscanf(p, "%d", &prio) == 1 ? prio : INT_MIN;
}

/*
 * For nice 0, BMQ reports DEFAULT_PRIO - MIN_NORMAL_PRIO (160 - 128)
 * plus the task's current boost_prio. Only the parent should be adjusted.
 */
static bool check_fork_priority(bool boosted)
{
	const int nominal = 32;
	int parent;
	pid_t pid;

	/*
	 * yield_type=1 starts a fresh slice at maximum deboost.
	 * Sleep for at least 24 boost steps (4.19 ms each) to cover
	 * the entire adjustment range from that starting point.
	 */
	if (sched_yield())
		ksft_exit_fail_perror("sched_yield");
	if (boosted)
		sleep_until(now(CLOCK_MONOTONIC) + 110 * NS_PER_MS);
	parent = stat_priority();
	if (parent == INT_MIN || (boosted ? parent >= nominal : parent <= nominal)) {
		ksft_print_msg("expected %s parent, got priority %d\n",
			       boosted ? "boosted" : "deboosted", parent);
		return false;
	}

	pid = fork();
	if (pid < 0)
		ksft_exit_fail_perror("fork");
	if (!pid) {
		int child = stat_priority();

		ksft_print_msg("parent priority %d, child priority %d\n", parent, child);
		_exit(child == nominal ? KSFT_PASS : KSFT_FAIL);
	}
	return wait_worker(pid, now(CLOCK_MONOTONIC) + 2000 * NS_PER_MS) == KSFT_PASS;
}

static void fork_priority_reset(void)
{
	bool boosted = check_fork_priority(true);
	bool deboosted = check_fork_priority(false);

	ksft_test_result(boosted && deboosted, "fork starts at nominal priority\n");
}

int main(void)
{
	const char *grq = getenv("LFBMQ_TEST_GRQ");
	bool stress = grq && !strcmp(grq, "1");
	cpu_set_t mask;
	int i, n = 0;
	FILE *f;

	ksft_print_header();
	if (access("/proc/sys/kernel/sched_ttwu_queue", F_OK))
		ksft_exit_skip("LFBMQ scheduler sysctls unavailable\n");
	f = fopen("/proc/sys/kernel/yield_type", "r");
	if (!f || fgetc(f) != '1')
		ksft_exit_skip("requires kernel.yield_type=1\n");
	fclose(f);
	if (syscall(SYS_sched_getscheduler, 0) != SCHED_OTHER ||
	    getpriority(PRIO_PROCESS, 0) != 0)
		ksft_exit_skip("requires a nice-0 SCHED_OTHER controller\n");
	if (sched_getaffinity(0, sizeof(mask), &mask))
		ksft_exit_fail_perror("sched_getaffinity");
	for (i = 0; i < CPU_SETSIZE && n < 3; i++)
		if (CPU_ISSET(i, &mask))
			cpus[n++] = i;
	if (n < 3)
		ksft_exit_skip("requires three available CPUs\n");
	if (pin(cpus[0], false))
		ksft_exit_fail_perror("sched_setaffinity");
	shared = mmap(NULL, sizeof(*shared), PROT_READ | PROT_WRITE,
		      MAP_SHARED | MAP_ANONYMOUS, -1, 0);
	if (shared == MAP_FAILED)
		ksft_exit_fail_perror("mmap");

	ksft_set_plan(8 + stress);
	ksft_print_msg("control CPU %d, test CPUs %d and %d\n",
		       cpus[0], cpus[1], cpus[2]);
	run(NORMAL, "nice +19 worker among pinned peers");
	run(IDLE, "SCHED_IDLE worker among pinned peers");
	run(MIXED_NICE, "nice +2 worker behind nice 0");
	run(RUNNABLE, "runnable count includes pinned waiters");
	run(YIELD_PAIR, "pinned SCHED_IDLE peers switch on yield");
	fork_priority_reset();
	blocking_service();
	moving_waiter();
	if (stress)
		grq_handoffs();
	ksft_finished();
}
