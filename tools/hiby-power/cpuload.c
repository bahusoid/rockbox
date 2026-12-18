/* CPU load probe for hosted targets: how much CPU does everything else use?
 *
 * It spins for N seconds at SCHED_IDLE, so it only gets the CPU nobody else
 * wants, and compares its loop rate with an uncontended SCHED_FIFO run.
 * The difference is what the rest of the system (Rockbox, kernel, daemons,
 * interrupts) used, measured exactly rather than sampled by the tick.
 *
 * Spinning keeps the CPU out of its idle state: use it to compare builds,
 * never while measuring battery drain.
 *
 * Build:  mipsel-rockbox-linux-gnu-gcc -O2 -o cpuload cpuload.c -lrt
 * Run:    adb push cpuload /usr/data/mnt/sd_0/
 *         adb shell 'cp /usr/data/mnt/sd_0/cpuload /tmp/ &&
 *                    chmod +x /tmp/cpuload && /tmp/cpuload 30'
 */
#define _GNU_SOURCE
#include <sched.h>
#include <stdio.h>
#include <stdlib.h>
#include <time.h>

static volatile unsigned long sink;

static double now(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec + t.tv_nsec / 1e9;
}

/* Spin for secs seconds, return the number of loops done */
static unsigned long spin(double secs)
{
    unsigned long n = 0;
    double end = now() + secs;

    for (;;)
    {
        for (int i = 0; i < 1000; i++)
            sink += i;
        n++;
        if ((n & 63) == 0 && now() >= end)
            break;
    }
    return n;
}

static int set_policy(int policy, int prio)
{
    struct sched_param sp = { .sched_priority = prio };
    return sched_setscheduler(0, policy, &sp);
}

int main(int argc, char **argv)
{
    double secs = argc > 1 ? atof(argv[1]) : 20;
    double best = 0;

    /* Full speed: a few short runs nobody can preempt; keep the fastest */
    for (int k = 0; k < 5; k++)
    {
        if (set_policy(SCHED_FIFO, 99))
        {
            perror("SCHED_FIFO");
            return 1;
        }
        double t0 = now();
        unsigned long n = spin(0.05);
        double rate = n / (now() - t0);
        if (rate > best)
            best = rate;

        set_policy(SCHED_OTHER, 0);
        struct timespec ts = { 0, 100000000 };
        nanosleep(&ts, NULL); /* let everything else catch up */
    }

    /* Leftovers only */
    if (set_policy(SCHED_IDLE, 0))
    {
        perror("SCHED_IDLE");
        return 1;
    }
    double t0 = now();
    unsigned long n = spin(secs);
    double rate = n / (now() - t0);

    printf("others used %.2f%% CPU over %.0fs\n",
           100.0 * (1.0 - rate / best), secs);
    return 0;
}
