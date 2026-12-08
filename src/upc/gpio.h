#ifndef __UPC_GPIO_H
#define __UPC_GPIO_H

#include <stdint.h> // uint8_t
#include "autoconf.h" // CONFIG_UPC_GPIO_BLOCK

// Pin numbering (names are declared in gpio.c):
//   0..63    xena0..xena63      XENA input pins (endstops, sensors)
//   65..96   pwm1..pwm32        dec_pwm blocks (static level or hard PWM)
//   100..105 smot_step0..5      hardware stepper engine: one pulse per step
//   106..111 smot_dir0..5       engine direction bit
//   112..117 smot_en0..5        engine driver-disable bit (1 = disabled)
//   120..127 adc0..adc7         dec_adc mux select (0 nozzle, 1 bed)
//   128..159 dsens0..dsens31    dec_sensor +0x210 status bits (dsens8 = LV
//                               bed-levelling sensor)
//   160..167 adc8..adc15        dec_adc mux select, inputs 8 to 15
//   170..175 smot_dir_e0..5     as smot_dirN, engine N with the extruder's
//   176..181 smot_dir_f0..5     or the cartridge feed's control value
//                               (CONFIG_UPC_GPIO_BLOCK; see gpio.c)
//   256..511 gpio0..gpio255     SoC GPIO block lines (CONFIG_UPC_GPIO_BLOCK,
//                               88PA6270 boards: 3DWOX 1X, 2X); outputs
//                               only where the board already has them so
enum {
    PIN_XENA_BASE = 0, PIN_XENA_COUNT = 64,
    PIN_PWM_BASE = 64, PIN_PWM_FIRST = 65, PIN_PWM_COUNT = 32,
    PIN_STEP_BASE = 100, PIN_DIR_BASE = 106, PIN_EN_BASE = 112,
    PIN_ADC_BASE = 120, PIN_ADC_COUNT = 8,
    PIN_DSENS_BASE = 128, PIN_DSENS_COUNT = 32,
    PIN_ADC_HI_BASE = 160, PIN_ADC_HI_COUNT = 8,
    PIN_DIR_E_BASE = 170, PIN_DIR_F_BASE = 176,
    PIN_GPIOBLK_BASE = 256, PIN_GPIOBLK_COUNT = 256,
};

struct gpio_out {
#if CONFIG_UPC_GPIO_BLOCK
    uint16_t pin;
#else
    uint8_t pin;
#endif
};
struct gpio_out gpio_out_setup(uint32_t pin, uint8_t val);
void gpio_out_reset(struct gpio_out g, uint8_t val);
void gpio_out_toggle_noirq(struct gpio_out g);
void gpio_out_toggle(struct gpio_out g);
// One complete pulse on a step pin (CONFIG_HAVE_STEPPER_HW_PULSE)
void gpio_step_pulse(struct gpio_out g);
// Hardware step generator (CONFIG_HAVE_STEPPER_HW_BURST, src/stepper.c)
int gpio_step_burst_ok(struct gpio_out g, uint32_t interval, uint32_t count);
uint32_t gpio_step_burst_lead(struct gpio_out g, uint32_t interval);
uint32_t gpio_step_burst_gap(struct gpio_out g);
uint32_t gpio_step_burst_start(struct gpio_out g, uint32_t interval
                               , uint32_t max_steps, uint32_t *ref);
uint32_t gpio_step_burst_done(struct gpio_out g, uint32_t c0);
int gpio_step_burst_busy(struct gpio_out g);
void gpio_step_burst_end(struct gpio_out g);
uint32_t gpio_step_burst_stop(struct gpio_out g, uint32_t c0);
void gpio_out_write(struct gpio_out g, uint8_t val);

struct gpio_in {
    uint16_t pin;
};
struct gpio_in gpio_in_setup(uint32_t pin, int8_t pull_up);
void gpio_in_reset(struct gpio_in g, int8_t pull_up);
uint8_t gpio_in_read(struct gpio_in g);

struct gpio_pwm {
    uint8_t block;
    uint16_t period;
};
struct gpio_pwm gpio_pwm_setup(uint32_t pin, uint32_t cycle_time, uint32_t val);
void gpio_pwm_write(struct gpio_pwm g, uint32_t val);

struct gpio_adc {
    uint8_t sel;
};
struct gpio_adc gpio_adc_setup(uint32_t pin);
uint32_t gpio_adc_sample(struct gpio_adc g);
uint16_t gpio_adc_read(struct gpio_adc g);
void gpio_adc_cancel_sample(struct gpio_adc g);

#endif // gpio.h
