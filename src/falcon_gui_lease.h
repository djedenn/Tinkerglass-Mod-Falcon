/*
 * falcon_gui_lease.h — core.display GUI-hide lease, the same non-invasive mechanism used by
 * tinkerglass-mod-pcdisplay: this process holds flock(LOCK_EX) on $TG_RUN_ROOT/display/gui_hide
 * and writes one fixed-length lease line ("<pid> alpha=N keys="); core.display (inside
 * dji_glasses) sets the GUI plane's global alpha and acknowledges via display/gui_hidden.
 * Nothing of DJI's is hooked or modified: when this process exits or crashes, the kernel drops
 * the lock and core.display restores the stock UI by itself.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FALCON_GUI_LEASE_H
#define FALCON_GUI_LEASE_H

#ifdef __cplusplus
extern "C" {
#endif

/* Acquire the lease with alpha=0 (GUI hidden) and wait for core.display's acknowledgement.
 * Returns 0 on success, -1 when core.display did not acknowledge the exact alpha within 1 s. */
int falcon_gui_lease_begin(void);

/* Same with an explicit GUI alpha and claimed key list (Linux key codes, e.g. "158" for Back):
 * alpha=255 shows the stock UI over the app picture so the core.display overlay card stays
 * visible; keys listed here are kept from the UI unless display/ui_busy exists. */
int falcon_gui_lease_begin_ex(int alpha, const char *keys);

/* Change the GUI alpha (0 hides it, 1..255 shows it over the app picture) and wait for
 * core.display to apply it. Returns 0 on success. */
int falcon_gui_lease_set_alpha(int alpha);

/* Current active lease alpha (0..255) when held, else 0. */
int falcon_gui_lease_alpha(void);

/* Drop the lease and wait for core.display to remove its acknowledgement. */
void falcon_gui_lease_end(void);

/* Lease file path (for asynchronous-signal-safe cleanup in a crash handler), or NULL. */
const char *falcon_gui_lease_path(void);

/* 1 while the UI has something that needs its buttons (display/ui_busy exists). */
int falcon_gui_lease_ui_busy(void);

#ifdef __cplusplus
}
#endif
#endif /* FALCON_GUI_LEASE_H */
