// PicoA PCB: ADDR GP2 (low -> 0x44), INT GP3 input, I2C0 SDA GP4/SCL GP5.
// TI OPT4048 SBOSA84: 100ms/channel, continuous, auto-range. No general-call
// reset: I2C0 is shared with the future MLX90640. INT gives a 1 us low pulse when all
// four channels are ready (INT_CFG = 3): an interrupt notes it, opt4048_poll() reads.
#include <stdio.h>
#include <string.h>
#include "pico/stdlib.h"
#include "hardware/i2c.h"
#include "hardware/gpio.h"
#include "hardware/irq.h"
#include "opt4048.h"
#define ADDRESS 0x44
#define INT_PIN 3
#define CONFIG 0x3238     // INT active low
#define INT_CONFIG 0x801d // INT an output, a pulse when all four channels are ready; burst reads
#define SILENT_US 3000000 // no reading for this long: said in the log
static bool ready, have_reading;
static opt4048_reading_t latest;
static unsigned failures;
static unsigned unused_signals; // since the last new reading: signals that gave none
static uint32_t sequence;
static absolute_time_t last_frame;
static volatile bool signalled;       // INT pulsed: a reading waits in the sensor...
static volatile uint32_t signalled_us; // ...since then
// The pin's own handler: the WiFi chip's driver has one on the same interrupt.
static void on_int(void) {
    if (!(gpio_get_irq_event_mask(INT_PIN) & GPIO_IRQ_EDGE_FALL)) return;
    gpio_acknowledge_irq(INT_PIN, GPIO_IRQ_EDGE_FALL);
    signalled_us = time_us_32();
    signalled = true;
}
static void listen_to_int(void) {
    static bool listening; // init may run again (the bring-up firmware's "O init")
    if (listening) return;
    listening = true;
    gpio_init(INT_PIN); gpio_set_dir(INT_PIN, GPIO_IN);
    gpio_pull_up(INT_PIN); // open drain
    gpio_add_raw_irq_handler(INT_PIN, on_int);
    gpio_set_irq_enabled(INT_PIN, GPIO_IRQ_EDGE_FALL, true);
    irq_set_enabled(IO_IRQ_BANK0, true);
}
static bool read_bytes(uint8_t reg, uint8_t *data, size_t size) {
    return i2c_write_timeout_us(i2c0, ADDRESS, &reg, 1, true, 10000) == 1 &&
        i2c_read_timeout_us(i2c0, ADDRESS, data, size, false, 10000) == (int)size;
}
static bool read16(uint8_t reg, uint16_t *value) {
    uint8_t b[2];
    if (!read_bytes(reg, b, 2)) return false;
    *value = ((uint16_t)b[0] << 8) | b[1]; return true;
}
static bool write16(uint8_t reg, uint16_t value) {
    uint8_t b[] = {reg, value >> 8, value & 255};
    return i2c_write_timeout_us(i2c0, ADDRESS, b, 3, false, 10000) == 3;
}
bool opt4048_init(void) {
    ready = false; failures = 0;
    // Set ADDR before any I2C activity (sampled on every transaction).
    gpio_init(2); gpio_put(2, 0); gpio_set_dir(2, GPIO_OUT);
    listen_to_int();
    // Ordinary Fast-mode. >400kHz needs OPT4048's HS entry protocol, not just
    // a faster clock; do not use the PCB plan's proposed 1MHz blindly.
    i2c_init(i2c0, 400000);
    gpio_set_function(4, GPIO_FUNC_I2C); gpio_set_function(5, GPIO_FUNC_I2C);
    gpio_pull_up(4); gpio_pull_up(5);
    sleep_ms(10);
    uint16_t id = 0, config = 0, control = 0;
    if (!read16(0x11, &id) || id != 0x0821) {
        printf("OPT4048 not detected: ID=0x%04x (expected 0821). Check power, GP2 ADDR and I2C0 GP4/5.\n", id);
        return false;
    }
    if (!write16(0x0a, 0x3208) || !write16(0x0b, INT_CONFIG) || !write16(0x0a, CONFIG) ||
        !read16(0x0a, &config) || !read16(0x0b, &control) || config != CONFIG || control != INT_CONFIG) {
        printf("OPT4048 configuration failed (config=%04x control=%04x)\n", config, control);
        return false;
    }
    signalled = false; // one from before this init
    unused_signals = 0;
    ready = true;
    last_frame = get_absolute_time();
    printf("OPT4048 ready: I2C0 0x44, 400kHz, auto-range, 100ms/channel (~2.5 complete cycles/s)\n");
    return true;
}
bool opt4048_poll(void) {
    if (!ready) return false;
    if (absolute_time_diff_us(last_frame, get_absolute_time()) > SILENT_US) {
        if (unused_signals) printf("OPT4048: no new reading for 3 s, though it signalled %u times\n", unused_signals);
        else printf("OPT4048: no new reading for 3 s: no signal on INT (GP3)\n");
        last_frame = get_absolute_time();
    }
    if (!signalled) return false;
    signalled = false;
    unused_signals++;
    uint32_t t_us = signalled_us;
    uint8_t raw[16]; uint16_t flags;
    if (!read_bytes(0, raw, sizeof raw) || !read16(0x0c, &flags)) {
        if (++failures >= 3) {
            ready = false;
            printf("OPT4048 repeated I2C failures; check wiring/power and use Reinitialize\n");
        }
        return false;
    }
    failures = 0;
    // Read more than ~100 ms after the signal, the next cycle has begun to replace the
    // channels: their counters differ. Dropped, the next signal comes in 0.4 s.
    uint8_t counter = raw[3] >> 4;
    for (unsigned c = 1; c < 4; ++c) if ((raw[4*c + 3] >> 4) != counter) return false;
    // The same data again (a false edge on INT): the counters are in it, so it isn't new.
    if (have_reading && !memcmp(raw, latest.raw, sizeof raw)) return false;
    unused_signals = 0;
    last_frame = get_absolute_time();
    memcpy(latest.raw, raw, sizeof raw);
    latest.overload = (flags & 8) != 0;
    latest.sequence = sequence++;
    latest.t_us = t_us;
    have_reading = true;
    return true;
}
bool opt4048_latest(opt4048_reading_t *reading) {
    if (have_reading) *reading = latest;
    return have_reading;
}
