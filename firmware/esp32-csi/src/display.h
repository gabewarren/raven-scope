/* Status screen for boards with an ILI9341 display, such as the ESP32-2432S028
 * "Cheap Yellow Display". Harmless on a bare ESP32: with no panel attached the
 * drawing simply goes nowhere. */
#pragma once
#include <stdbool.h>
#include <stdint.h>

typedef enum {
    DISP_STARTING,
    DISP_SCANNING,
    DISP_LISTENING,   /* passive: parked on an access point's channel */
    DISP_JOINING,
    DISP_JOINED,
    DISP_NO_NETWORK,
} disp_state_t;

/* Bring up the panel and start the drawing task. The panel is write-only, so
 * this cannot tell whether one is actually attached. */
bool display_start(void);

/* Safe from any task. `ssid` may be NULL or empty. */
void display_set_status(disp_state_t state, const char *ssid, int channel);

/* Hand over one CSI frame (64 subcarrier amplitudes). Called from the Wi-Fi
 * task, so it only copies. */
void display_push_frame(const uint8_t *amp, int8_t rssi);
