/*
 * falcon_gui_lease.c — see falcon_gui_lease.h. Lease protocol from docs/mods.md and
 * tinkerglass-mod-pcdisplay's bridge (pcdisplay_bridge.c).
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include "falcon_gui_lease.h"

#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <unistd.h>

#include "tg_contract.h"

static int g_hide_fd = -1;
static int g_alpha;
static char g_keys[32];
static char g_paths[3][256];

static void refresh_paths(void)
{
    const char *root = getenv("TG_RUN_ROOT");
    if (!root || !*root) root = TG_PATH_RUN;
    snprintf(g_paths[0], sizeof g_paths[0], "%s/%s", root, TG_FILE_GUI_HIDE);
    snprintf(g_paths[1], sizeof g_paths[1], "%s/%s", root, TG_FILE_GUI_HIDDEN);
    snprintf(g_paths[2], sizeof g_paths[2], "%s/%s", root, TG_FILE_UI_BUSY);
}

static const char *lease_path(int which)
{
    if (!g_paths[0][0]) refresh_paths();
    return g_paths[which];
}

static void lease_write(int fd)
{
    char b[64];
    int n = snprintf(b, sizeof b, "%d alpha=%d keys=%s", (int)getpid(), g_alpha, g_keys);
    if (n < 0) return;
    if (n > (int)sizeof b - 2) n = (int)sizeof b - 2;
    memset(b + n, ' ', sizeof b - 1 - (size_t)n);
    b[sizeof b - 1] = '\n';
    (void)!pwrite(fd, b, sizeof b, 0);
}

static int wait_hidden_alpha(int alpha)
{
    char want[24], got[24];
    int n = snprintf(want, sizeof want, "alpha=%d\n", alpha);
    if (n <= 0 || n >= (int)sizeof want) return -1;
    for (int i = 0; i < 50; i++) {              /* core.display polls every 20 ms */
        int fd = open(lease_path(1), O_RDONLY | O_CLOEXEC);
        ssize_t r = fd >= 0 ? read(fd, got, sizeof got) : -1;
        if (fd >= 0) close(fd);
        if (r == n && memcmp(got, want, (size_t)n) == 0) return 0;
        usleep(20000);
    }
    return -1;
}

/* core.display removes a lease file nobody holds. Right after the previous holder let go it
 * may remove the file between our open and our lock; the lock counts only while the path still
 * names the locked file, otherwise open it again (same guard as PC Display). */
static int lock_lease_file(const char *path)
{
    for (int tries = 0; tries < 10; tries++) {
        int fd = open(path, O_RDWR | O_CREAT | O_CLOEXEC, 0666);
        if (fd < 0) return -1;
        if (flock(fd, LOCK_EX) < 0) { close(fd); return -1; }
        struct stat locked, named;
        if (fstat(fd, &locked) == 0 && stat(path, &named) == 0 &&
            locked.st_dev == named.st_dev && locked.st_ino == named.st_ino)
            return fd;
        close(fd);
    }
    return -1;
}

int falcon_gui_lease_begin_ex(int alpha, const char *keys)
{
    if (g_hide_fd >= 0) return 0;
    if (alpha < 0 || alpha > 255) return -1;
    refresh_paths();
    int fd = lock_lease_file(lease_path(0));
    if (fd < 0) return -1;
    g_alpha = alpha;
    g_keys[0] = 0;
    if (keys && *keys) {
        size_t n = strlen(keys);
        if (n >= sizeof g_keys) n = sizeof g_keys - 1;
        memcpy(g_keys, keys, n);
        g_keys[n] = 0;
    }
    if (ftruncate(fd, 0) == 0) lease_write(fd);
    /* Verify the exact alpha=N ack content so a stale gui_hidden file never fools us. */
    if (wait_hidden_alpha(alpha) == 0) {
        g_hide_fd = fd;
        return 0;
    }
    unlink(lease_path(0));
    close(fd);
    g_alpha = 0;
    return -1;
}

int falcon_gui_lease_begin(void)
{
    return falcon_gui_lease_begin_ex(0, "");
}

int falcon_gui_lease_set_alpha(int alpha)
{
    if (g_hide_fd < 0 || alpha < 0 || alpha > 255) return -1;
    g_alpha = alpha;
    lease_write(g_hide_fd);
    return wait_hidden_alpha(alpha);
}

int falcon_gui_lease_alpha(void)
{
    return g_hide_fd >= 0 ? g_alpha : 0;
}

void falcon_gui_lease_end(void)
{
    if (g_hide_fd < 0) return;
    unlink(lease_path(0));
    close(g_hide_fd);
    g_hide_fd = -1;
    g_alpha = 0;
    for (int i = 0; i < 25 && access(lease_path(1), F_OK) == 0; i++) usleep(20000);
}

const char *falcon_gui_lease_path(void)
{
    return g_hide_fd >= 0 ? lease_path(0) : NULL;
}

int falcon_gui_lease_ui_busy(void)
{
    return access(lease_path(2), F_OK) == 0;
}
