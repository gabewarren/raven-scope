#include "motion.h"

#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "emit.h"

#define N_USED 51          /* usable subcarriers: bins 38..63 and 2..26 */
#define PERIOD_MS 100
/* Mean change in spectrum shape is about 0.03 in a still room and 0.2 or more
 * when someone moves. */
#define REST_LEVEL 0.03f
#define FULL_SPAN 0.22f

static uint8_t s_amp[64];
static volatile uint32_t s_frames;
static volatile bool s_reset;
static volatile float s_level;

static void motion_task(void *arg)
{
    float slow[N_USED] = {0};   /* each subcarrier's share of the frame, ~1 s average */
    bool primed = false;
    uint32_t seen = 0;
    int idle_ticks = 0;
    float level = 0;

    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(PERIOD_MS));
        if (s_reset) {
            s_reset = false;
            primed = false;
            level = 0;
        }
        uint32_t frames = s_frames;
        if (frames == seen) {
            /* No new frame: after a second of silence, let the level fall. */
            if (++idle_ticks > 10) {
                level *= 0.7f;
                s_level = level;
            }
            continue;
        }
        seen = frames;
        idle_ticks = 0;

        uint8_t amp[N_USED];
        float mean = 0;
        for (int i = 0; i < N_USED; i++) {
            amp[i] = s_amp[i < 26 ? 38 + i : i - 26 + 2];
            mean += amp[i];
        }
        mean /= N_USED;
        if (mean < 0.5f) {
            continue;
        }
        float change = 0;
        for (int i = 0; i < N_USED; i++) {
            float share = amp[i] / mean;   /* dividing by the mean cancels receiver gain */
            if (!primed) {
                slow[i] = share;
            }
            change += fabsf(share - slow[i]);
            slow[i] += 0.1f * (share - slow[i]);
        }
        primed = true;
        float target = (change / N_USED - REST_LEVEL) / FULL_SPAN;
        target = target < 0 ? 0 : target > 1 ? 1 : target;
        /* Rise fast, fall slower, so brief movement stays visible. */
        level += (target > level ? 0.6f : 0.15f) * (target - level);
        s_level = level;
        char line[24];
        int n = snprintf(line, sizeof(line), "RS,MOTION,%d\n", (int)(level * 100 + 0.5f));
        emit_line(line, (size_t)n);
    }
}

void motion_start(void)
{
    xTaskCreate(motion_task, "motion", 4096, NULL, 3, NULL);
}

void motion_push_frame(const uint8_t *amp)
{
    memcpy(s_amp, amp, sizeof(s_amp));
    s_frames++;
}

void motion_reset(void)
{
    s_reset = true;
    s_level = 0;
}

float motion_level(void)
{
    return s_level;
}
