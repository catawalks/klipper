// GPIO, hardware PWM and stepper-engine "pins" for the UPC cores
//
// Copyright (C) 2026  This file may be distributed under the terms of the
// GNU GPLv3 license.
//
// The DP200 has no plain GPIOs reachable from the UPC for its motors and
// heaters. Instead:
//  - inputs (endstops etc.) are XENA input pins, read from XIRD/XIRD1;
//  - heater/fan/clutch/solenoid/motor-current outputs are dec_pwm blocks,
//    used either at a static level (digital out, Klipper soft PWM) or as
//    real hardware PWM;
//  - STEP lines come from the "Gogin" stepper engines. A virtual step pin
//    issues a one-pulse hardware move on each idle->active transition, so
//    Klipper's normal step/unstep toggling produces exactly one pulse per
//    step. DIR and driver-enable are bits in the engine registers.

#include "autoconf.h" // CONFIG_UPC_STEP_HALF_TICKS
#include "board/irq.h" // irq_save
#include "command.h" // shutdown
#include "gpio.h" // gpio_out_setup
#include "internal.h" // reg_write
#include "sched.h" // sched_shutdown

DECL_ENUMERATION_RANGE("pin", "xena0", PIN_XENA_BASE, PIN_XENA_COUNT);
DECL_ENUMERATION_RANGE("pin", "pwm1", PIN_PWM_FIRST, PIN_PWM_COUNT);
DECL_ENUMERATION_RANGE("pin", "smot_step0", PIN_STEP_BASE, SMOT_COUNT);
DECL_ENUMERATION_RANGE("pin", "smot_dir0", PIN_DIR_BASE, SMOT_COUNT);
DECL_ENUMERATION_RANGE("pin", "smot_en0", PIN_EN_BASE, SMOT_COUNT);
DECL_ENUMERATION_RANGE("pin", "adc0", PIN_ADC_BASE, PIN_ADC_COUNT);
DECL_ENUMERATION_RANGE("pin", "adc8", PIN_ADC_HI_BASE, PIN_ADC_HI_COUNT);
DECL_ENUMERATION_RANGE("pin", "dsens0", PIN_DSENS_BASE, PIN_DSENS_COUNT);
#if CONFIG_UPC_GPIO_BLOCK
DECL_ENUMERATION_RANGE("pin", "gpio0", PIN_GPIOBLK_BASE, PIN_GPIOBLK_COUNT);
DECL_ENUMERATION_RANGE("pin", "smot_dir_e0", PIN_DIR_E_BASE, SMOT_COUNT);
DECL_ENUMERATION_RANGE("pin", "smot_dir_f0", PIN_DIR_F_BASE, SMOT_COUNT);
#endif

static uint8_t step_level[SMOT_COUNT], step_idle[SMOT_COUNT];
static uint8_t dir_level[SMOT_COUNT], en_level[SMOT_COUNT];
static uint8_t pwm_level[PIN_PWM_COUNT + 1];
static uint32_t pwm_owned, smot_owned;

static int
pin_in(uint32_t pin, uint32_t base, uint32_t count)
{
    return pin >= base && pin < base + count;
}


/****************************************************************
 * dec_pwm blocks
 ****************************************************************/

// Per-block configuration bits (everything except RUN and LEVEL), as left
// by the stock firmware (dumped from the printer with devmem after a stock
// boot). Without the stock app nobody else sets them.
// 88PA6270 boards (3DWOX 1X, 2X): the same dec_pwm hardware with another
// block assignment (read from a stock 1X with devmem, 2026-11-21).
static int
pwm_x1_is_ref(uint8_t block)
{
    switch (block) {
    case 8: case 13: case 18: case 21: case 23: case 24: case 26:
    case 29: case 30: case 31: case 32:
        return 1;           // TMC2224 current reference (period 200)
    }
    return 0;
}

static uint32_t
pwm_config_bits(uint8_t block)
{
    if (CONFIG_UPC_GPIO_BLOCK) {
        if (block == 7)
            return 0x68;    // case lights: static level
        if (block == 19)
            return 0x18;    // beeper
        return pwm_x1_is_ref(block) ? 0x0a : 0x28;
    }
    switch (block) {
    case 6:  return 0x5a;   // clutch: FM microcode writes 0x5a off / 0x5e on
    case 7:  return 0x18;
    case 8:  return 0x2a;   // solenoid: FM microcode writes 0x2a off / 0x2e on
    case 10: return 0x18;   // beeper: stock pwm_4729.c, timebase 1 (bits 4-7)
    case 0x1b: case 0x1c: case 0x1d: case 0x1e: case 0x1f:
        return 0x0a;        // A4982 REF current
    default: return 0x28;   // fans, heaters (stock IO init: 0x20 | 0x08)
    }
}

static void
pwm_claim(uint8_t block)
{
    if (pwm_owned & (1u << (block - 1)))
        return;
    pwm_owned |= 1u << (block - 1);
    uint32_t b = PWM_BLOCK(block);
    // Output low and stopped, with the stock configuration bits
    uint32_t c = pwm_config_bits(block) & ~(PWM_CTRL_LEVEL | PWM_CTRL_RUN);
    reg_write(b + PWM_CTRL, c);
    upc_lock();
    reg_write(PWM_GLOBAL_EN, reg_read(PWM_GLOBAL_EN) | (1u << (block - 1)));
    upc_unlock();
}

static void
pwm_static(uint8_t block, uint8_t val)
{
    uint32_t b = PWM_BLOCK(block), c = reg_read(b + PWM_CTRL);
    c = val ? c | PWM_CTRL_LEVEL : c & ~PWM_CTRL_LEVEL;
    reg_write(b + PWM_CTRL, c);
    reg_write(b + PWM_CTRL, c & ~PWM_CTRL_RUN);
    pwm_level[block] = !!val;
}

DECL_CONSTANT("PWM_MAX", 255);

// Default periods (in PWM clock ticks) used by the stock firmware
static uint16_t
pwm_default_period(uint8_t block)
{
    if (CONFIG_UPC_GPIO_BLOCK) {
        if (block == 5 || block == 25 || block == 28)
            return 1000;            // heaters
        if (block == 19)
            return 250;             // beeper: 4 kHz (timebase 1 is 1 MHz here)
        return pwm_x1_is_ref(block) ? 200 : 100;
    }
    if (block >= 1 && block <= 4)
        return 100;                 // fans
    if (block == 5 || block == 0x18)
        return 1000;                // nozzle / bed heater
    if (block >= 0x1b && block <= 0x1f)
        return 200;                 // A4982 REF current
    if (block == 10)
        return 1250;                // beeper: 4 kHz, the stock pitch (heard
                                    // and measured 11-18: timebase 1 ticks
                                    // at 5 MHz here; stock's 250 assumed
                                    // 1 MHz and only ticks at 20 kHz)
    return 100;
}

struct gpio_pwm
gpio_pwm_setup(uint32_t pin, uint32_t cycle_time, uint32_t val)
{
    if (!pin_in(pin, PIN_PWM_FIRST, PIN_PWM_COUNT))
        shutdown("Not a valid PWM pin");
    // cycle_time is in MCU clock ticks; the dec_pwm clock is unknown, so
    // the stock period for each block is used instead.
    struct gpio_pwm g = { .block = pin - PIN_PWM_BASE };
    g.period = pwm_default_period(g.block);
    pwm_claim(g.block);
    gpio_pwm_write(g, val);
    return g;
}

void
gpio_pwm_write(struct gpio_pwm g, uint32_t val)
{
    uint32_t high = (val * g.period) / 255;
    if (!high) {
        pwm_static(g.block, 0);
        return;
    }
    if (high >= g.period) {
        pwm_static(g.block, 1);
        return;
    }
    uint32_t b = PWM_BLOCK(g.block);
    reg_write(b + PWM_HIGH, high);
    reg_write(b + PWM_LOW, g.period - high);
    reg_write(b + PWM_CTRL, reg_read(b + PWM_CTRL) | PWM_CTRL_RUN);
}


/****************************************************************
 * Stepper engines
 ****************************************************************/

// Control (OUT_MODE) value for an engine and direction. On the 88PA6270
// boards the stock firmware uses another value for the extruder engine
// (3) and for the cartridge feed engine (4), whose direction changes two
// bits (recorded on a stock 1X while it fed and retracted, 2026-11-21).
// With the axis value on engine 3 the extruder's driver counted steps
// but the motor did not turn.
//
// Which engine is which depends on the printer: the 1X and 2X have the
// extruder on engine 3 and the feed on engine 4, the 7X and 5X the other
// way round. The direction pin's name tells: smot_dirN is an axis engine
// (on engines 3 and 4 the 1X's extruder and feed), smot_dir_eN gives
// engine N the extruder value and smot_dir_fN the feed value.
enum { SMOT_KIND_BY_NUMBER, SMOT_KIND_EXTRUDER, SMOT_KIND_FEED };
static uint8_t smot_kind[SMOT_COUNT];

static uint32_t
smot_ctrl_value(uint8_t n, uint8_t dir)
{
    if (CONFIG_UPC_GPIO_BLOCK) {
        uint8_t kind = smot_kind[n];
        if (kind == SMOT_KIND_BY_NUMBER && n == 3)
            kind = SMOT_KIND_EXTRUDER;
        else if (kind == SMOT_KIND_BY_NUMBER && n == 4)
            kind = SMOT_KIND_FEED;
        if (kind == SMOT_KIND_EXTRUDER)
            return dir ? 0x33034 : 0x33024;
        if (kind == SMOT_KIND_FEED)
            return dir ? 0x30334 : 0x30224;
    }
    return SMOT_CTRL_STOCK | (dir ? SMOT_CTRL_DIR : 0);
}

static void
smot_claim(uint8_t n)
{
    if (!CONFIG_UPC_CORE_FM)
        shutdown("Stepper engines belong to the FM core");
    if (smot_owned & (1u << n))
        return;
    smot_owned |= 1u << n;
    uint32_t b = SMOT_BASE(n);
    // Engine setup the stock firmware does at start-up. With the power-on
    // values the engine counts pulses but drives nothing; a UPC reset
    // keeps the registers.
    reg_write(b + SMOT_BLOCK_EN, 1);
    reg_write(b + SMOT_SETUP10, 8);
    reg_write(b + SMOT_SETUP14, 4);
    reg_write(b + SMOT_PATTERN, 0xaaaaaaaau);
    if (CONFIG_UPC_GPIO_BLOCK)
        // 88PA6270 boards: bit 0 must be clear (see smot_set_disable)
        reg_write(b + SMOT_CFG, (reg_read(b + SMOT_CFG) | 0x10) & ~1u);
    else
        reg_write(b + SMOT_CFG, reg_read(b + SMOT_CFG) | 0x10);
    reg_write(b + SMOT_ABORT, SMOT_DONE_BIT);
    reg_write(b + SMOT_CLEAR, SMOT_DONE_BIT);
    reg_write(b + SMOT_ENABLE, 1);
    reg_write(b + SMOT_PERIOD, CONFIG_UPC_STEP_HALF_TICKS);
    // 88PA6270 boards: the control value depends on the engine's kind,
    // which only its direction pin tells. That pin's setup writes it
    // (gpio_out_setup), before any step; no other value goes out first.
    if (!CONFIG_UPC_GPIO_BLOCK)
        reg_write(b + SMOT_CTRL, smot_ctrl_value(n, dir_level[n]));
}

// A pulse requested while the engine still reports busy (+0x64 bit 8)
// waits for the running pulse (a few us): starting over it loses steps.
// Pulses and such waits are counted; upc_step_stats reports the counters.
static uint32_t smot_pulses[SMOT_COUNT], smot_busy_hits[SMOT_COUNT];
static uint32_t smot_dir_waits[SMOT_COUNT];

// Wait (bounded) until the engine's running pulse has finished. Returns
// nonzero if it had to wait.
static inline int
smot_wait_idle(uint32_t b)
{
    if (!(reg_read(b + SMOT_STATUS) & SMOT_DONE_BIT))
        return 0;
    // one pulse is 2 edges of CONFIG_UPC_STEP_HALF_TICKS: bound the wait
    for (uint32_t i = 0; i < 4096; i++)
        if (!(reg_read(b + SMOT_STATUS) & SMOT_DONE_BIT))
            break;
    return 1;
}

static inline void
smot_pulse(uint8_t n)
{
    uint32_t b = SMOT_BASE(n);
    smot_pulses[n]++;
    if (smot_wait_idle(b))
        smot_busy_hits[n]++;
    reg_write(b + SMOT_CLEAR, SMOT_DONE_BIT);
    reg_write(b + SMOT_CMD, (2u << 16) | SMOT_MODE_CONST);
    reg_write(b + SMOT_START, 1);
}

#if CONFIG_UPC_STEP_SINGLE
// A step from the timer event in src/stepper.c
// (CONFIG_HAVE_STEPPER_HW_PULSE): the pin is known to be a step pin and
// every call is one pulse, so the pin decoding and level tracking of
// gpio_out_toggle_noirq() are left out.
void
gpio_step_pulse(struct gpio_out g)
{
    smot_pulse(g.pin - PIN_STEP_BASE);
}
#endif

#if CONFIG_UPC_STEP_BATCH
// Hardware step generator interface for src/stepper.c
// (CONFIG_HAVE_STEPPER_HW_BURST): a constant-rate block of steps runs as
// one multi-step engine move.
//
// The engine clock is half the timer clock, so a step interval of
// 'interval' timer ticks is interval / 4 engine ticks per output edge.
// A step's rising edge comes one edge time (half an interval) after the
// engine starts, and the line stays high that long after the last one.
// When interval isn't a multiple of 4 each step comes (interval & 3)
// ticks early; a move is kept short enough that this stays below
// CONFIG_UPC_STEP_BATCH_ERR ticks. +0x78 counts the engine's output edges
// down (24 bits).
#define BURST_MAX 32767         // CMD holds 2 * steps in 16 bits

// Can 'count' steps at this interval start as an engine move?
int
gpio_step_burst_ok(struct gpio_out g, uint32_t interval, uint32_t count)
{
    return (count >= CONFIG_UPC_STEP_BATCH_MIN
            && (interval >> 2) >= CONFIG_UPC_STEP_HALF_TICKS);
}

// Ticks from the engine's start to its first step, and from its last
// step until it is idle
uint32_t
gpio_step_burst_lead(struct gpio_out g, uint32_t interval)
{
    return interval / 2;
}

// Ticks the engine needs after a normal step (a one-step move)
uint32_t
gpio_step_burst_gap(struct gpio_out g)
{
    return 4 * CONFIG_UPC_STEP_HALF_TICKS;
}

// Start a move of up to max_steps steps; returns the steps it makes and
// sets *ref for gpio_step_burst_done() and gpio_step_burst_stop()
uint32_t
gpio_step_burst_start(struct gpio_out g, uint32_t interval, uint32_t max_steps
                      , uint32_t *ref)
{
    uint32_t steps = max_steps, half = interval >> 2;
    if (interval & 3) {
        // CONFIG_UPC_STEP_BATCH_ERR / (interval & 3) without a divide
        static const uint16_t err_steps[4] = {
            0, CONFIG_UPC_STEP_BATCH_ERR, CONFIG_UPC_STEP_BATCH_ERR / 2,
            CONFIG_UPC_STEP_BATCH_ERR / 3 };
        uint32_t m = err_steps[interval & 3];
        if (steps > m)
            steps = m;
    }
    if (steps > BURST_MAX)
        steps = BURST_MAX;
    uint8_t n = g.pin - PIN_STEP_BASE;
    uint32_t b = SMOT_BASE(n);
    smot_pulses[n] += steps;
    if (smot_wait_idle(b))
        smot_busy_hits[n]++;
    uint32_t c0 = reg_read(b + SMOT_EDGES);
    reg_write(b + SMOT_CLEAR, SMOT_DONE_BIT);
    reg_write(b + SMOT_PERIOD, half);
    reg_write(b + SMOT_CMD, ((2 * steps) << 16) | SMOT_MODE_CONST);
    reg_write(b + SMOT_START, 1);
    *ref = c0;
    return steps;
}

// Steps of the running move made so far (a step counts from its rising
// edge, as a stepped step counts from its event)
uint32_t
gpio_step_burst_done(struct gpio_out g, uint32_t c0)
{
    uint32_t b = SMOT_BASE(g.pin - PIN_STEP_BASE);
    uint32_t edges = (c0 - reg_read(b + SMOT_EDGES)) & 0xffffff;
    return (edges + 1) / 2;
}

int
gpio_step_burst_busy(struct gpio_out g)
{
    uint32_t b = SMOT_BASE(g.pin - PIN_STEP_BASE);
    return reg_read(b + SMOT_STATUS) & SMOT_DONE_BIT;
}

// After the last move: the one-step period back for single steps
void
gpio_step_burst_end(struct gpio_out g)
{
    reg_write(SMOT_BASE(g.pin - PIN_STEP_BASE) + SMOT_PERIOD,
              CONFIG_UPC_STEP_HALF_TICKS);
}

// Stop a running move (homing trigger, shutdown); returns its steps made.
// The counter is read before and after the abort: whether ABORT resets it
// is not known (it is 0 after the config-time ABORT).
uint32_t
gpio_step_burst_stop(struct gpio_out g, uint32_t c0)
{
    uint32_t b = SMOT_BASE(g.pin - PIN_STEP_BASE);
    uint32_t c1 = reg_read(b + SMOT_EDGES);
    reg_write(b + SMOT_ABORT, SMOT_DONE_BIT);
    uint32_t c2 = reg_read(b + SMOT_EDGES);
    uint32_t c = c2 ? c2 : c1;
    reg_write(b + SMOT_CLEAR, SMOT_DONE_BIT);
    gpio_step_burst_end(g);
    return ((((c0 - c) & 0xffffff)) + 1) / 2;
}
#endif

#if CONFIG_UPC_CORE_FM
void
command_upc_step_stats(uint32_t *args)
{
    uint8_t n = args[0];
    if (n >= SMOT_COUNT)
        shutdown("Invalid engine");
    sendf("upc_step_stats_result engine=%c pulses=%u busy_hits=%u"
          " dir_waits=%u"
          , n, smot_pulses[n], smot_busy_hits[n], smot_dir_waits[n]);
}
DECL_COMMAND(command_upc_step_stats, "upc_step_stats engine=%c");
#endif

static void
smot_set_dir(uint8_t n, uint8_t val)
{
    // Klipper changes direction ~2 us after the last step started, while
    // that 4 us engine pulse is still running. CTRL must only be written
    // to an idle engine: doing it mid-pulse loses steps. Klipper's dir
    // setup time before the next step starts after this returns.
    uint32_t b = SMOT_BASE(n);
    if (smot_wait_idle(b))
        smot_dir_waits[n]++;
    dir_level[n] = !!val;
    reg_write(b + SMOT_CTRL, smot_ctrl_value(n, val));
}

static void
smot_set_disable(uint8_t n, uint8_t val)
{
    en_level[n] = !!val;
    // On the 88PA6270 boards (3DWOX 1X) the drivers are enabled by GPIO
    // lines, and this bit does something else: with it set the engine's
    // direction pin stayed high whatever the control register said (seen
    // 2026-11-21 after a firmware restart had set it: every move went the
    // same way). Never set it there.
    if (CONFIG_UPC_GPIO_BLOCK)
        return;
    uint32_t a = SMOT_BASE(n) + SMOT_CFG, c = reg_read(a);
    reg_write(a, val ? c | 1 : c & ~1u);
}


/****************************************************************
 * Digital outputs
 ****************************************************************/

// SoC GPIO block outputs (88PA6270 boards). The set, clear and
// direction registers take a bit mask, so no read-modify-write is
// needed and both cores can use them.
static void
gpioblk_write(uint32_t pin, uint8_t val)
{
    uint32_t n = pin - PIN_GPIOBLK_BASE;
    reg_write(GPIOBLK_BANK(n >> 5) + (val ? GPIOBLK_SET : GPIOBLK_CLEAR)
              , 1u << (n & 31));
}

// Make a line an output. After power-on every line is an input; the
// stock firmware makes its outputs outputs when its motion program
// starts, which may not have run.
static void
gpioblk_output(uint32_t pin)
{
    uint32_t n = pin - PIN_GPIOBLK_BASE;
    reg_write(GPIOBLK_BANK(n >> 5) + GPIOBLK_DIR_OUT, 1u << (n & 31));
}

static uint8_t
gpioblk_level(uint32_t pin)
{
    uint32_t n = pin - PIN_GPIOBLK_BASE;
    return (reg_read(GPIOBLK_BANK(n >> 5) + GPIOBLK_LEVEL) >> (n & 31)) & 1;
}

struct gpio_out
gpio_out_setup(uint32_t pin, uint8_t val)
{
    if (CONFIG_UPC_GPIO_BLOCK && pin_in(pin, PIN_DIR_E_BASE, 2 * SMOT_COUNT)) {
        // A direction pin that names its engine's kind: note the kind
        // and carry on as the engine's plain direction pin
        uint8_t n = (pin - PIN_DIR_E_BASE) % SMOT_COUNT;
        smot_kind[n] = (pin < PIN_DIR_F_BASE
                        ? SMOT_KIND_EXTRUDER : SMOT_KIND_FEED);
        pin = PIN_DIR_BASE + n;
    } else if (pin_in(pin, PIN_DIR_BASE, SMOT_COUNT)) {
        smot_kind[pin - PIN_DIR_BASE] = SMOT_KIND_BY_NUMBER;
    }
    struct gpio_out g = { .pin = pin };
    if (pin >= PIN_GPIOBLK_BASE) {
        if (!CONFIG_UPC_GPIO_BLOCK
            || pin >= PIN_GPIOBLK_BASE + PIN_GPIOBLK_COUNT)
            shutdown("Not an output pin");
        // Level first, so the line does not drive the wrong level
        gpioblk_write(pin, val);
        gpioblk_output(pin);
        return g;
    } else if (pin_in(pin, PIN_PWM_FIRST, PIN_PWM_COUNT)) {
        pwm_claim(pin - PIN_PWM_BASE);
    } else if (pin_in(pin, PIN_STEP_BASE, SMOT_COUNT)) {
        uint8_t n = pin - PIN_STEP_BASE;
        smot_claim(n);
        step_idle[n] = step_level[n] = !!val;
        return g;
    } else if (pin_in(pin, PIN_DIR_BASE, SMOT_COUNT)) {
        smot_claim(pin - PIN_DIR_BASE);
    } else if (pin_in(pin, PIN_EN_BASE, SMOT_COUNT)) {
        smot_claim(pin - PIN_EN_BASE);
    } else {
        shutdown("Not an output pin");
    }
    gpio_out_write(g, val);
    return g;
}

void
gpio_out_reset(struct gpio_out g, uint8_t val)
{
    if (pin_in(g.pin, PIN_STEP_BASE, SMOT_COUNT)) {
        uint8_t n = g.pin - PIN_STEP_BASE;
        step_idle[n] = step_level[n] = !!val;
        return;
    }
    gpio_out_write(g, val);
}

void
gpio_out_write(struct gpio_out g, uint8_t val)
{
    uint32_t pin = g.pin;
    if (CONFIG_UPC_GPIO_BLOCK && pin >= PIN_GPIOBLK_BASE) {
        gpioblk_write(pin, val);
    } else if (pin_in(pin, PIN_PWM_FIRST, PIN_PWM_COUNT)) {
        pwm_static(pin - PIN_PWM_BASE, val);
    } else if (pin_in(pin, PIN_STEP_BASE, SMOT_COUNT)) {
        uint8_t n = pin - PIN_STEP_BASE;
        val = !!val;
        if (val != step_level[n]) {
            step_level[n] = val;
            if (val != step_idle[n])
                smot_pulse(n);
        }
    } else if (pin_in(pin, PIN_DIR_BASE, SMOT_COUNT)) {
        smot_set_dir(pin - PIN_DIR_BASE, val);
    } else if (pin_in(pin, PIN_EN_BASE, SMOT_COUNT)) {
        smot_set_disable(pin - PIN_EN_BASE, val);
    }
}

void
gpio_out_toggle_noirq(struct gpio_out g)
{
    uint32_t pin = g.pin;
    if (CONFIG_UPC_GPIO_BLOCK && pin >= PIN_GPIOBLK_BASE) {
        gpioblk_write(pin, !gpioblk_level(pin));
    } else if (pin_in(pin, PIN_STEP_BASE, SMOT_COUNT)) {
        uint8_t n = pin - PIN_STEP_BASE;
        uint8_t val = step_level[n] ^ 1;
        step_level[n] = val;
#if CONFIG_UPC_STEP_SINGLE
        // one toggle per step: src/stepper.c runs these single-scheduled
        smot_pulse(n);
#else
        if (val != step_idle[n])
            smot_pulse(n);
#endif
    } else if (pin_in(pin, PIN_DIR_BASE, SMOT_COUNT)) {
        uint8_t n = pin - PIN_DIR_BASE;
        smot_set_dir(n, !dir_level[n]);
    } else if (pin_in(pin, PIN_EN_BASE, SMOT_COUNT)) {
        uint8_t n = pin - PIN_EN_BASE;
        smot_set_disable(n, !en_level[n]);
    } else if (pin_in(pin, PIN_PWM_FIRST, PIN_PWM_COUNT)) {
        uint8_t block = pin - PIN_PWM_BASE;
        pwm_static(block, !pwm_level[block]);
    }
}

void
gpio_out_toggle(struct gpio_out g)
{
    irqstatus_t flag = irq_save();
    gpio_out_toggle_noirq(g);
    irq_restore(flag);
}


/****************************************************************
 * Digital inputs
 ****************************************************************/

// dec_sensor block (0xf9301000): +0x210 is a sensor status word. Bit 8 is
// the stock "LV" bed-levelling sensor (FM probing command 0x2a stops when
// it sets). The stock IO firmware configures the block at boot; do the
// same if nobody has (values from the stock init trace).
static void
dsens_init(void)
{
    if (reg_read(DEC_SENSOR_BASE + 0x200) == 0x180)
        return;
    static const uint32_t init[][2] = {
        { 0x070, 0x340 }, { 0x074, 0xa },
        { 0x078, 0xc80001 }, { 0x07c, 0x100c8 },
        { 0x080, 0x340 }, { 0x084, 0xa },
        { 0x088, 0xc80001 }, { 0x08c, 0x100c8 },
        { 0x200, 0x180 },
    };
    for (uint32_t i = 0; i < ARRAY_SIZE(init); i++)
        reg_write(DEC_SENSOR_BASE + init[i][0], init[i][1]);
}

struct gpio_in
gpio_in_setup(uint32_t pin, int8_t pull_up)
{
    if (CONFIG_UPC_GPIO_BLOCK && pin >= PIN_GPIOBLK_BASE
        && pin < PIN_GPIOBLK_BASE + PIN_GPIOBLK_COUNT)
        // Read only: direction and pad setup stay as the board has them
        return (struct gpio_in){ .pin = pin };
    if (pin >= PIN_DSENS_BASE + PIN_DSENS_COUNT)
        shutdown("Not an input pin");
    if (pin_in(pin, PIN_DSENS_BASE, PIN_DSENS_COUNT))
        dsens_init();
    else if (!pin_in(pin, PIN_XENA_BASE, PIN_XENA_COUNT))
        shutdown("Not an input pin");
    // Pull resistors are fixed on the board; pull_up is ignored.
    return (struct gpio_in){ .pin = pin };
}

void
gpio_in_reset(struct gpio_in g, int8_t pull_up)
{
}

uint8_t
gpio_in_read(struct gpio_in g)
{
    uint32_t v;
    if (CONFIG_UPC_GPIO_BLOCK && g.pin >= PIN_GPIOBLK_BASE)
        v = reg_read(GPIOBLK_BANK((g.pin - PIN_GPIOBLK_BASE) >> 5)
                     + GPIOBLK_LEVEL);
    else if (g.pin >= PIN_DSENS_BASE)
        v = reg_read(DEC_SENSOR_BASE + 0x210);
    else
        v = reg_read(g.pin < 32 ? XENA_XIRD : XENA_XIRD1);
    return (v >> (g.pin & 31)) & 1;
}


/****************************************************************
 * Emergency off (fault handler / firmware shutdown)
 ****************************************************************/

void
gpio_all_off(void)
{
    for (uint8_t block = 1; block <= PIN_PWM_COUNT; block++)
        if (pwm_owned & (1u << (block - 1)))
            pwm_static(block, 0);
    for (uint8_t n = 0; n < SMOT_COUNT; n++)
        if (smot_owned & (1u << n)) {
            reg_write(SMOT_BASE(n) + SMOT_ABORT, SMOT_DONE_BIT);
            smot_set_disable(n, 1);
        }
}
