// SPDX-License-Identifier: GPL-2.0
/*
 * LFBMQ RT regression tests. Use a disposable VM with POSIX timers, at
 * least two quiet vCPUs and an external timeout. As root in the guest, run
 *
 *     LFBMQ_RT_DISPOSABLE_VM=1 ./lfbmq_rt
 *
 * Boot with nohz_full=<last CPU> to also exercise stopped-tick wakeups.
 * The controller stays on the first allowed CPU. Only its descendants
 * run at RT priority, all on the last allowed CPU.
 */
#define _GNU_SOURCE
#include <sched.h>
#include <signal.h>
#include <stdatomic.h>
#include <stdint.h>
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
	[TIMER_SLACK]	= "RT timer slack and reset on fork",
	[RT_LIMIT]	= "RLIMIT_RTTIME soft and hard limits",
	[RT_PRLIMIT]	= "prlimit on a running FIFO task",
};

static struct {
	atomic_int step;
	atomic_int soft;
} *shared;
static int target;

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
	int rounds = priority == 20 ? 1 : 64;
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

static void wait_step(int step)
{
	int64_t end = now_ms() + 500;

	/* Neither RR peer may block or yield to pass this test. */
	while (shared->step != step)
		check(now_ms() < end);
}

static void rr(void)
{
	int gate[2], ready[2];
	int64_t start;
	char byte = 0;
	pid_t pid;

	check(!pin(target));
	check(!pipe(gate) && !pipe(ready));
	pid = spawn();
	check(pid >= 0);
	if (!pid) {
		policy(0, SCHED_RR, 50);
		check(write(ready[1], &byte, 1) == 1);
		check(read(gate[0], &byte, 1) == 1);
		shared->step = 1;
		wait_step(2);
		_exit(KSFT_PASS);
	}
	check(read(ready[0], &byte, 1) == 1);
	policy(0, SCHED_RR, 50);
	/* Let a full-dynticks CPU stop its tick before waking the peer. */
	start = now_ms();
	while (now_ms() - start < 50)
		;
	check(write(gate[1], &byte, 1) == 1);
	wait_step(1);
	shared->step = 2;
	check(reap(pid) == 0);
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
		wait_step(1);
		usleep(50000);
		check(!prlimit(pid, RLIMIT_RTTIME, &limit, NULL));
	}
	status = reap(pid);
	check(shared->soft && WIFSIGNALED(status) && WTERMSIG(status) == SIGKILL);
}

static void run(enum test test)
{
	int64_t end = now_ms() + 5000;
	int status;
	pid_t pid;

	shared->step = 0;
	shared->soft = 0;
	pid = spawn();
	if (pid < 0)
		ksft_exit_fail_perror("fork");
	if (!pid) {
		if (test == RR_ROTATE)
			rr();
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
			ksft_test_result(status == 0, "%s\n", names[test]);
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
	unsigned int i;
	cpu_set_t mask;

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

	ksft_set_plan(ARRAY_SIZE(names));
	ksft_print_msg("control CPU %d, RT CPU %d\n", control, target);
	for (i = 0; i < ARRAY_SIZE(names); i++)
		run(i);
	ksft_finished();
}
