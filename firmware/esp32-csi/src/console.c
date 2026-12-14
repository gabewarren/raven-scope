#include "console.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "board.h"

#if BOARD_CONSOLE_USB_JTAG
#include "hal/usb_serial_jtag_ll.h"

/* Read the receive FIFO directly. stdout keeps ESP-IDF's default handling,
 * which drops output instead of blocking when no host is attached, so the
 * board runs the same from a wall charger. */
void console_start(void)
{
}

bool console_read_byte(uint8_t *out, int wait_ms)
{
    for (int waited = 0;; waited += 10) {
        if (usb_serial_jtag_ll_rxfifo_data_available() &&
            usb_serial_jtag_ll_read_rxfifo(out, 1) == 1) {
            return true;
        }
        if (waited >= wait_ms) {
            return false;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

#else
#include "driver/uart.h"

void console_start(void)
{
    uart_driver_install(UART_NUM_0, 512, 0, 0, NULL, 0);
}

bool console_read_byte(uint8_t *out, int wait_ms)
{
    return uart_read_bytes(UART_NUM_0, out, 1, pdMS_TO_TICKS(wait_ms)) == 1;
}
#endif
