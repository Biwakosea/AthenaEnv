#ifndef GS_WATCHDOG_H
#define GS_WATCHDOG_H

/* DIAGNOSTIC ONLY - DO NOT SHIP.
 * Starts the GS watchdog sampler thread. The watchdog only reads
 * registers/fields (no writes, no semaphore access), so it must not
 * perturb the render/sync paths it observes. */
void gs_watchdog_start(void *gs_global);

#endif
