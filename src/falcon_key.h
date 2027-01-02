/*
 * falcon_key.h — Back button watcher for menu launches (-b). While core.display hides the GUI
 * (lease alpha=0) the app receives the buttons; when alpha > 0 and display/ui_busy exists,
 * the Tinkerglass UI owns Back so pressing Back closes the menu without killing falcon_rx.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FALCON_KEY_H
#define FALCON_KEY_H

#include <signal.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Start the watcher thread; *exit_flag is set to 1 on Back. Returns 0 on success. */
int falcon_key_start(volatile sig_atomic_t *exit_flag);
void falcon_key_stop(void);

#ifdef TG_HOST
/* Host-test entry point: injects input_event records from gpio_fd (owned and closed by caller). */
int falcon_key_start_for_test(volatile sig_atomic_t *exit_flag, int gpio_fd,
                              uint64_t startup_grace_us);
#endif

#ifdef __cplusplus
}
#endif
#endif /* FALCON_KEY_H */
