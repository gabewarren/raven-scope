/* The motion level: one number, 0..1, for how much the room's CSI spectrum is
 * changing right now. It is computed here once and used by both the on-board
 * display and, over serial, the RavenScope dashboard, so the two always agree. */
#pragma once
#include <stdint.h>

/* Start the task that updates the level ten times a second and reports it as
 * `RS,MOTION,<0-100>` lines. */
void motion_start(void);

/* Hand over one CSI frame (64 subcarrier amplitudes). Called from the Wi-Fi
 * task, so it only copies. */
void motion_push_frame(const uint8_t *amp);

/* Forget the learned spectrum shape, e.g. when sensing stops or the access
 * point changes. */
void motion_reset(void);

float motion_level(void);
