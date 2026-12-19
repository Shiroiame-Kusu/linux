// SPDX-License-Identifier: GPL-2.0
/*
 * Exercise LFBMQ's local and global queues with runnable, bounded workers.
 * Use taskset to choose the control CPU and two otherwise quiet test CPUs.
 */
#define _GNU_SOURCE
#include <sched.h>
#include <stdint.h>
#include <sys/mman.h>
#include <sys/resource.h>
#include <sys/syscall.h>
#include <sys/wait.h>
#include <time.h>
#include "../kselftest.h"

#define NS_PER_MS 1000000LL
#define MAX_WORKERS 16

enum test { NORMAL, IDLE, MIXED_NICE, RUNNABLE };

static int cpus[3];

static struct {
	int64_t start;
	int64_t probe_cpu;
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

static void worker(enum test test, int index, bool probe, int gate)
{
	struct sched_param param = {};
	bool pair = test == NORMAL || test == IDLE;
	int cpu = pair && !probe ? cpus[1 + index % 2] : cpus[1];
	int64_t start, end, used;
	char byte;

	if (pin(cpu, pair && probe))
		_exit(KSFT_FAIL);
	if (test == IDLE) {
		if (syscall(SYS_sched_setscheduler, 0, SCHED_IDLE, &param))
			_exit(KSFT_FAIL);
	} else if (setpriority(PRIO_PROCESS, 0, test == MIXED_NICE ?
			       (probe ? 2 : 0) : 19)) {
		_exit(KSFT_FAIL);
	}

	/* The controller publishes a common deadline and closes the pipe. */
	if (read(gate, &byte, 1) != 0 || !shared->start)
		_exit(KSFT_FAIL);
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

static void run(enum test test, const char *name)
{
	int count = test == RUNNABLE ? MAX_WORKERS : test == MIXED_NICE ? 2 : 5;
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
		if (waitpid(pids[i], &status, 0) < 0 || !WIFEXITED(status) ||
		    WEXITSTATUS(status) == KSFT_FAIL)
			rc = KSFT_FAIL;
		else if (rc == KSFT_PASS && WEXITSTATUS(status) == KSFT_SKIP)
			rc = KSFT_SKIP;
	}
	if (rc == KSFT_SKIP)
		ksft_test_result_skip("%s (worker missed setup window)\n", name);
	else if (test == RUNNABLE)
		ksft_test_result(rc == KSFT_PASS, "%s\n", name);
	else
		ksft_test_result(rc == KSFT_PASS && shared->probe_cpu >= NS_PER_MS,
				 "%s (probe CPU time %lld us)\n", name,
				 (long long)shared->probe_cpu / 1000);
}

int main(void)
{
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

	ksft_set_plan(4);
	ksft_print_msg("control CPU %d, test CPUs %d and %d\n",
		       cpus[0], cpus[1], cpus[2]);
	run(NORMAL, "nice +19 worker among pinned peers");
	run(IDLE, "SCHED_IDLE worker among pinned peers");
	run(MIXED_NICE, "nice +2 worker behind nice 0");
	run(RUNNABLE, "runnable count includes pinned waiters");
	ksft_finished();
}
