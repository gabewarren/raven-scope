/* Commands from the host arrive on a UART on some boards and on the chip's own
 * USB port on others. Output goes through stdout either way. */
#pragma once
#include <stdbool.h>
#include <stdint.h>

void console_start(void);

/* One byte from the host, waiting up to `wait_ms` for it. */
bool console_read_byte(uint8_t *out, int wait_ms);
