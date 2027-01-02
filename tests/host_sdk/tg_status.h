/* Host-test subset of the Tinkerglass SDK tg_status.h: pid= + atomic store. */
#ifndef TG_STATUS_H
#define TG_STATUS_H

#include <fcntl.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

static inline int tg_status_self(char *out, size_t n)
{
    return snprintf(out, n, "pid=%d\n", (int)getpid());
}

static inline int tg_status_store(const char *path, const char *text)
{
    char tmp[512];
    size_t len = strlen(text);
    if (snprintf(tmp, sizeof tmp, "%s.%d.tmp", path, (int)getpid()) >= (int)sizeof tmp) return -1;
    int fd = open(tmp, O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
    if (fd < 0) return -1;
    int ok = write(fd, text, len) == (ssize_t)len;
    if (close(fd) < 0) ok = 0;
    if (!ok || rename(tmp, path) < 0) {
        unlink(tmp);
        return -1;
    }
    return 0;
}

#endif
