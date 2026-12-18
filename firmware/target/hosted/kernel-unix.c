/***************************************************************************
 *             __________               __   ___.
 *   Open      \______   \ ____   ____ |  | _\_ |__   _______  ___
 *   Source     |       _//  _ \_/ ___\|  |/ /| __ \ /  _ \  \/  /
 *   Jukebox    |    |   (  <_> )  \___|    < | \_\ (  <_> > <  <
 *   Firmware   |____|_  /\____/ \___  >__|_ \|___  /\____/__/\_ \
 *                     \/            \/     \/    \/            \/
 *
 * Copyright (c) 2010 Thomas Martitz
 *
 * This program is free software; you can redistribute it and/or
 * modify it under the terms of the GNU General Public License
 * as published by the Free Software Foundation; either version 2
 * of the License, or (at your option) any later version.
 *
 * This software is distributed on an "AS IS" basis, WITHOUT WARRANTY OF ANY
 * KIND, either express or implied.
 *
 ****************************************************************************/


#include <stdlib.h>
#include <time.h>
#include <signal.h>
#include <errno.h>
#include <unistd.h>
#include <pthread.h>
#ifdef HOSTED_THREAD_CHECK
#include <fcntl.h>
#include <stdio.h>
#include <stdint.h>
#include <sys/syscall.h>
#endif

#include "config.h"
#include "system.h"
#include "kernel.h"
#include "button.h"
#include "audio.h"
#include "panic.h"
#include "timer.h"
#include "../../kernel/thread-internal.h"
#ifdef HOSTED_TICK_LCD_OFF_SLACK_NS
#include <sys/prctl.h>
#include "lcd.h"
#endif

/* Forward-declaration */
void interrupt(void);

static pthread_cond_t wfi_cond = PTHREAD_COND_INITIALIZER;
static pthread_mutex_t wfi_mtx = PTHREAD_MUTEX_INITIALIZER;
/*
 * The scheduler only has work after a tick when a timeout fell due or a
 * thread was made ready (by a tick task, or by another OS thread). Most
 * ticks neither happens, and waking the main thread up only to go back to
 * sleep costs two context switches. The reads race with the main thread,
 * but harmlessly: a wakeup missed now is sent on the next tick, just like
 * a signal lost to the unlocked condition variable always was. */
static inline bool scheduler_has_work(void)
{
    struct core_entry *corep = __core_id_entry(0);

    return !TIME_BEFORE(current_tick,
                        *(volatile long *)&corep->next_tmo_check) ||
           *(struct __rtr_queue_node * volatile *)&corep->rtr.head != NULL;
}

/*
 * call tick tasks and wake the scheduler up */
void timer_signal(union sigval arg)
{
    (void)arg;
    call_tick_tasks();
    if (scheduler_has_work())
        interrupt();
}

#ifdef HOSTED_THREAD_CHECK
/* Debug aid. All Rockbox threads run on the process main thread; anything
 * entering the scheduler from another OS thread (tick thread, a library's
 * pthread, a signal handler there...) corrupts it, typically as a silent UI
 * hang. With this enabled the idle wait checks the calling thread, and on a
 * violation writes the code addresses found on the offending stack to
 * HOSTED_THREAD_CHECK_LOG and aborts (crash screen). Resolve the addresses
 * with addr2line against a -g rockbox.elf. Enable by adding
 * -DHOSTED_THREAD_CHECK to the build flags. */
#ifndef HOSTED_THREAD_CHECK_LOG
#ifdef PIVOT_ROOT
#define HOSTED_THREAD_CHECK_LOG PIVOT_ROOT "/rockbox-thread-violation.log"
#else
#define HOSTED_THREAD_CHECK_LOG "/tmp/rockbox-thread-violation.log"
#endif
#endif

static pthread_t rb_main_thread;
static volatile bool rb_main_thread_set = false;

void hosted_check_thread_context(const char *where)
{
    static volatile int reported = 0;
    pthread_attr_t attr;
    void *stack_addr = NULL;
    size_t stack_size = 0;
    char line[160];
    int fd, len;

    if (!rb_main_thread_set || pthread_equal(pthread_self(), rb_main_thread))
        return;

    if (__sync_fetch_and_add(&reported, 1) == 0)
    {
        fd = open(HOSTED_THREAD_CHECK_LOG,
                  O_WRONLY | O_CREAT | O_APPEND, 0666);
        if (fd >= 0)
        {
            uintptr_t sp = (uintptr_t)__builtin_frame_address(0);
            uintptr_t top = sp + 16384;

            if (pthread_getattr_np(pthread_self(), &attr) == 0)
            {
                pthread_attr_getstack(&attr, &stack_addr, &stack_size);
                pthread_attr_destroy(&attr);
                if (stack_addr && (uintptr_t)stack_addr + stack_size < top)
                    top = (uintptr_t)stack_addr + stack_size;
            }

            len = snprintf(line, sizeof(line),
                           "scheduler entered off the main thread: %s tid=%ld sp=%p\n"
                           "code addresses on stack (resolve with addr2line):\n",
                           where, (long)syscall(SYS_gettid), (void *)sp);
            write(fd, line, len);

            extern char __executable_start[], etext[];
            for (uintptr_t *p = (uintptr_t *)sp; (uintptr_t)p + sizeof(*p) <= top; p++)
            {
                if (*p >= (uintptr_t)__executable_start && *p < (uintptr_t)etext)
                {
                    len = snprintf(line, sizeof(line), "0x%08lx\n", (unsigned long)*p);
                    write(fd, line, len);
                }
            }
            fsync(fd);
            close(fd);
        }
    }

    abort();
}
#endif /* HOSTED_THREAD_CHECK */

/*
 * wait on the sem which the signal handler posts to save cpu time (aka sleep)
 *
 * other mechanisms could use them as well */
void wait_for_interrupt(void)
{
#ifdef HOSTED_THREAD_CHECK
    hosted_check_thread_context("wait_for_interrupt");
#endif
    pthread_cond_wait(&wfi_cond, &wfi_mtx);
}

/*
 * Wakeup the kernel, if sleeping (shall not be called from a signal handler) */
void interrupt(void)
{
    pthread_cond_signal(&wfi_cond);
}

/*
 * Run the tick tasks every tick and wake the scheduler up, from a thread of
 * its own.
 *
 * This used to be a SIGEV_THREAD POSIX timer, but glibc starts a brand new
 * thread for every expiry of those: a clone(), an exit() and an 8 MB stack
 * to recycle a hundred times a second, which costs a measurable amount of
 * CPU (and battery) on small hosted targets. One thread sleeping until the
 * next tick does the same job.
 *
 * WARNING for Android: JNI calls are not permitted from tick tasks, as the
 * underlying thread is not attached to the Java VM
 *
 * Can be possibly be attached if it really needs to be. but let's
 * keep this leightweight
 */

static long tick_interval_ns;

static void *tick_thread(void *arg)
{
    struct timespec next, now;
    sigset_t all;
    (void)arg;

    /* Asynchronous signals (the ALSA SIGIO...) belong to the main thread */
    sigfillset(&all);
    pthread_sigmask(SIG_BLOCK, &all, NULL);

#ifdef HOSTED_TICK_LCD_OFF_SLACK_NS
    bool slack = false;
#endif

    clock_gettime(CLOCK_MONOTONIC, &next);
    for (;;)
    {
#ifdef HOSTED_TICK_LCD_OFF_SLACK_NS
        /* With the display off nothing needs a precise tick: let the kernel
         * fire it late, together with a wakeup that happens anyway (the
         * audio driver's timer...), rather than wake the CPU on its own. */
        if (slack == lcd_active())
        {
            slack = !slack;
            prctl(PR_SET_TIMERSLACK,
                  slack ? HOSTED_TICK_LCD_OFF_SLACK_NS : 0, 0, 0, 0);
        }
#endif
        next.tv_nsec += tick_interval_ns;
        while (next.tv_nsec >= 1000000000L)
        {
            next.tv_nsec -= 1000000000L;
            next.tv_sec++;
        }

        while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, NULL)
               == EINTR);

        /* Like a timer's overrun: when late by more than a tick, drop the
         * missed ones instead of running them back to back */
        clock_gettime(CLOCK_MONOTONIC, &now);
        if ((now.tv_sec - next.tv_sec) * 1000000000LL +
            (now.tv_nsec - next.tv_nsec) > tick_interval_ns)
            next = now;

        timer_signal((union sigval){ .sival_ptr = NULL });
    }

    return NULL;
}

void tick_start(unsigned int interval_in_ms)
{
    int ret;
    pthread_t thread;
    pthread_attr_t attr;

    tick_interval_ns = interval_in_ms * 1000L * 1000L;

    pthread_attr_init(&attr);
    /* Tick tasks are small; don't reserve the default 8 MB of stack */
    pthread_attr_setstacksize(&attr, 256 * 1024);
    pthread_attr_setdetachstate(&attr, PTHREAD_CREATE_DETACHED);
    ret = pthread_create(&thread, &attr, tick_thread, NULL);
    pthread_attr_destroy(&attr);
    if (ret != 0)
        errno = ret;

    /* Grab the mutex already now and leave it to this thread. We don't
     * care about race conditions when signaling the condition (because
     * they are not critical), but a mutex is necessary due to the API */
    pthread_mutex_lock(&wfi_mtx);
#ifdef HOSTED_THREAD_CHECK
    rb_main_thread = pthread_self();
    rb_main_thread_set = true;
#endif

    if (ret != 0)
        panicf("%s(): %s\n", __func__, strerror(errno));
}

#define cycles_to_microseconds(cycles) \
    ((int)((10000*cycles)/(TIMER_FREQ / 100)))


static timer_t timer_tid;
static int timer_prio = -1;
void (*global_unreg_callback)(void);
void (*global_timer_callback)(void);

static void timer_cb(union sigval arg)
{
    /* check for spurious callbacks [arg.sival_ptr] */
    if (global_timer_callback && global_timer_callback == arg.sival_ptr)
        global_timer_callback();
}

bool timer_register(int reg_prio, void (*unregister_callback)(void),
                    long cycles, void (*timer_callback)(void))
{
    int ret = 0;
    struct itimerspec ts;
    sigevent_t sigev;
    long in_us = cycles_to_microseconds(cycles);

    if (reg_prio <= timer_prio || in_us <= 0)
        return false;

    if(timer_prio >= 0)
    {
        if (global_unreg_callback) /* timer has callback user needs to unreg */
            global_unreg_callback();
        else /* no callback -- delete timer */
            timer_delete(timer_tid);
    }

    memset(&sigev, 0, sizeof(sigevent_t));
    sigev.sigev_notify = SIGEV_THREAD,
    sigev.sigev_notify_function = timer_cb;
    sigev.sigev_value.sival_ptr = timer_callback; /* store cb to check later */

    div_t q = div(in_us, 1000000);
    ts.it_value.tv_sec = ts.it_interval.tv_sec = q.quot;
    ts.it_value.tv_nsec = ts.it_interval.tv_nsec = q.rem*1000;

    /* add the timer */
    ret |= timer_create(CLOCK_REALTIME, &sigev, &timer_tid);
    ret |= timer_settime(timer_tid, 0, &ts, NULL);

    global_timer_callback = timer_callback;
    global_unreg_callback = unregister_callback;
    timer_prio = reg_prio;

    return ret == 0;
}

bool timer_set_period(long cycles)
{
    struct itimerspec ts;
    long in_us = cycles_to_microseconds(cycles);
    div_t q = div(in_us, 1000000);
    ts.it_value.tv_sec = ts.it_interval.tv_sec = q.quot;
    ts.it_value.tv_nsec = ts.it_interval.tv_nsec = q.rem*1000;

    return timer_settime(timer_tid, 0, &ts, NULL) == 0;
}

void timer_unregister(void)
{
    timer_delete(timer_tid);
    timer_prio = -1;
    global_unreg_callback = NULL;
    global_timer_callback = NULL;
}
