#include <stdint.h>
#include <stdio.h>
#include "pico/stdlib.h"

#define LED_HALF_PERIOD_MS 500

int main(void)
{
    stdio_init_all();

    gpio_init(PICO_DEFAULT_LED_PIN);
    gpio_set_dir(PICO_DEFAULT_LED_PIN, GPIO_OUT);

    // Expect this line on UART only. USB output is dropped until a terminal on
    // the PC opens the port, and that cannot happen this soon after a reset.
    printf("FLASTT firmware started\n");

    uint32_t blink_count = 0;

    while (true) {
        gpio_put(PICO_DEFAULT_LED_PIN, true);
        sleep_ms(LED_HALF_PERIOD_MS);
        gpio_put(PICO_DEFAULT_LED_PIN, false);
        sleep_ms(LED_HALF_PERIOD_MS);

        // Numbered, so that a terminal opened late shows how much it missed.
        blink_count++;
        printf("Blink %lu\n", (unsigned long)blink_count);
    }
}
