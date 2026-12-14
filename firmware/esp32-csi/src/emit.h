/* Send one protocol line to every attached host: the serial port always, and
 * the subscribed network host if there is one. */
#pragma once
#include <stddef.h>

void emit_line(const char *line, size_t len);
