#include <sys/inotify.h>
#include <limits.h>
#include <poll.h>
#include <unistd.h>
#include <string.h>
#include <stdbool.h>
    
#include "button-devinput.h"
#include "tick.h"

#include "button-devinput.h"

static int inotify_fd = -1;
static int watch_wd = -1;
static long last_device_event = 0;

void init_inotify_monitor(void)
{
    /* IN_NONBLOCK prevents read() from hanging */
    inotify_fd = inotify_init1(IN_NONBLOCK | IN_CLOEXEC);
    if (inotify_fd >= 0) {
        /* Monitor for file creation and permission changes (when mdev applies rules) */
        watch_wd = inotify_add_watch(inotify_fd, "/dev/input", IN_CREATE | IN_ATTRIB);
    }
}

void drain_inotify_events(void)
{
    struct pollfd pfds[2];
    int nfds = 0;

    if (inotify_fd >= 0) {
        pfds[nfds].fd = inotify_fd;
        pfds[nfds].events = POLLIN;
        nfds++;
    }

    if (nfds == 0) return;

    while (poll(pfds, nfds, 0) > 0) {
        /* 2. Handle Inotify (Input Devices Ready) */
        int inotify_idx = 0;
        if (inotify_fd >= 0 && (pfds[inotify_idx].revents & POLLIN)) {
            /* Buffer needs to be large enough for the event struct + filename */
            static char buf[4096] __attribute__ ((aligned(__alignof__(struct inotify_event))));
            const struct inotify_event *event;
            ssize_t len;
            char *ptr;

            len = read(inotify_fd, buf, sizeof(buf));
            if (len > 0) {
                for (ptr = buf; ptr < buf + len; ptr += sizeof(struct inotify_event) + event->len) {
                    event = (const struct inotify_event *) ptr;
                    
                    if (event->len) {
                        /* Check if the new file starts with "event" */
                        if (strncmp(event->name, "event", 5) == 0) {
                            /* The device node /dev/input/eventN now exists in the filesystem.
                               It is 100% ready to be opened. 
                               Flag your input handler to rescan /dev/input/ now. */
                            last_device_event = current_tick;
                            for (int i=4; i< 15; ++i)
                            {
                                button_add_input_device(i);
                            }
                        }
                    }
                }
            }
        }
    }
}