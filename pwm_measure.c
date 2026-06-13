/**
 * RP2040 PWM Duty Cycle Measurement Project
 *
 * This project generates a PWM signal on GPIO 14 and measures the duty cycle
 * of an incoming PWM signal on GPIO 8 using an ISR with a Kalman filter for
 * noise reduction. The output PWM duty cycle is updated to match the input.
 */

#include <stdarg.h>
#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/pwm.h"
#include "hardware/gpio.h"
#include "hardware/irq.h"
#include "hardware/sync.h"

/* Global variable to configure the initial duty cycle for the PWM (output) */
#ifndef DUTY_CYCLE
#define DUTY_CYCLE 2.0f
#endif

/* DEBUG enable flag */
#ifndef DEBUG_ENABLE
#define DEBUG_ENABLE 1
#endif

/* Configuration */
#define PWM_OUTPUT_GPIO   15
#define PWM_INPUT_GPIO    7
#define PWM_BASE_FREQ     25000  /* 25kHz base frequency */

/* UART1 Debug Configuration */
#define DEBUG_UART_ID     uart1
#define DEBUG_UART_TX_PIN 4
#define DEBUG_UART_RX_PIN 5
#define DEBUG_UART_BAUD   115200

#if DEBUG_ENABLE
/* Forward declaration */
void uart1_printf(const char *fmt, ...);

#define DEBUG_LOG(fmt, args...) do { \
    uart1_printf("[%s] ", __func__); \
    uart1_printf(fmt, ##args); \
} while(0)
#else
#define DEBUG_LOG(fmt, args...) do {} while(0)
#endif

#if DEBUG_ENABLE
void uart1_printf(const char *fmt, ...) {
    char buffer[256];
    va_list args;
    va_start(args, fmt);
    int len = vsnprintf(buffer, sizeof(buffer), fmt, args);
    va_end(args);
    if (len > 0) {
        uart_puts(DEBUG_UART_ID, buffer);
    }
}
#endif

/* Kalman filter parameters */
#define KALMAN_Q 0.01f      /* Process noise covariance */
#define KALMAN_R 0.1f       /* Measurement noise covariance */
#define KALMAN_P_INIT 1.0f  /* Initial error covariance */
#define KALMAN_X_INIT 10.0f /* Initial state estimate (duty cycle) */

/* Duty cycle to configure on the output PWM (0.0 to 100.0) */
float duty_cycle_config = DUTY_CYCLE;

/* Variables for input PWM measurement */
static volatile uint32_t rising_edge_time = 0;
static volatile uint32_t falling_edge_time = 0;
static volatile uint32_t previous_falling_edge = 0;
static volatile uint32_t period_sum = 0;
static volatile uint32_t high_sum = 0;
static volatile uint32_t cycle_count = 0;

/* Kalman filter state */
typedef struct {
    float x;      /* State estimate (duty cycle) */
    float p;      /* Error covariance */
    float q;      /* Process noise */
    float r;      /* Measurement noise */
} kalman_filter_t;

static kalman_filter_t kalman = {
    .x = KALMAN_X_INIT,
    .p = KALMAN_P_INIT,
    .q = KALMAN_Q,
    .r = KALMAN_R
};

/* Raw measured duty cycle from hardware */
static volatile float measured_duty_cycle_raw = 0.0f;

/* Filtered duty cycle estimate */
static volatile float duty_cycle_filtered = KALMAN_X_INIT;

/* Flag to indicate new filtered measurement ready */
static volatile bool new_measurement_ready = false;

/* Critical section lock for updating PWM */
static volatile uint32_t saved_srpri;

/**
 * Update Kalman filter with a new measurement
 * @param measurement New duty cycle measurement (0-100)
 * @return Filtered state estimate
 */
static float kalman_update(kalman_filter_t *kf, float measurement) {
    /* Prediction step */
    /* State estimate remains the same (constant model) */
    /* Error covariance increases by process noise */
    kf->p = kf->p + kf->q;

    /* Update step */
    /* Kalman gain */
    float k = kf->p / (kf->p + kf->r);

    /* Update state estimate */
    kf->x = kf->x + k * (measurement - kf->x);

    /* Update error covariance */
    kf->p = (1.0f - k) * kf->p;

    return kf->x;
}

/* ISR handler for GPIO bank interrupt */
void gpio_irq_handler(void) {
    /* Get the interrupt status mask for this core */
    io_bank0_irq_ctrl_hw_t *irq_ctrl_base = &io_bank0_hw->proc0_irq_ctrl;

    /* Check GPIO 8 interrupts using IO_IRQ_BANK0 (which is 13) */
    uint32_t intr = irq_ctrl_base->ints[IO_IRQ_BANK0 / 8];
    uint32_t event_mask = (intr >> (4 * (PWM_INPUT_GPIO % 8))) & 0xfu;

    if (event_mask) {
        /* Read current timer value for edge timestamps */
        uint32_t timer_val = timer_hw->timerawl;

        /* Check for rising edge */
        if (event_mask & GPIO_IRQ_EDGE_RISE) {
            rising_edge_time = timer_val;
        }

        /* Check for falling edge */
        if (event_mask & GPIO_IRQ_EDGE_FALL) {
            falling_edge_time = timer_val;

            /* Calculate period and high time from last complete cycle */
            if (rising_edge_time && previous_falling_edge) {
                uint32_t period = falling_edge_time - previous_falling_edge;
                uint32_t high_time = falling_edge_time - rising_edge_time;

                if (period > 0) {
                    period_sum += period;
                    high_sum += high_time;
                }
            }

            cycle_count++;

            /* Check if we've measured 100 cycles */
            if (cycle_count >= 100) {
                /* Calculate raw duty cycle */
                float raw_duty_cycle = 0.0f;
                if (period_sum > 0) {
                    float raw_duty_cycle = (float)high_sum / (float)period_sum * 100.0f;

                    /* Sanity check: only update filter if measurement is plausible */
                    if (raw_duty_cycle >= 0.0f && raw_duty_cycle <= 100.0f) {
                        measured_duty_cycle_raw = raw_duty_cycle;
                        duty_cycle_filtered = kalman_update(&kalman, raw_duty_cycle);
                    } else {
                        DEBUG_LOG("Invalid measurement ignored: %.2f%%\r\n", raw_duty_cycle);
                    }
                }

                new_measurement_ready = true;
                DEBUG_LOG("Raw: %.2f%%, Filtered: %.2f%%\r\n",
                          raw_duty_cycle, duty_cycle_filtered);

                /* Reset for next batch */
                period_sum = 0;
                high_sum = 0;
                cycle_count = 0;
            }

            previous_falling_edge = falling_edge_time;
        }

        /* Acknowledge the interrupt */
        gpio_acknowledge_irq(PWM_INPUT_GPIO, event_mask);
    }
}

/* Initialize PWM input measurement on GPIO 8 */
void init_pwm_input_measurement(void) {
    /* Configure GPIO 8 as input */
    gpio_init(PWM_INPUT_GPIO);
    gpio_set_dir(PWM_INPUT_GPIO, GPIO_IN);

    /* Set pull-down resistor for stable low state */
    gpio_pull_down(PWM_INPUT_GPIO);

    /* Clear any pending interrupts */
    io_bank0_hw->intr[IO_IRQ_BANK0 / 8] = (0xfu << (4 * (PWM_INPUT_GPIO % 8)));

    /* Enable rising and falling edge interrupts on GPIO 8 */
    gpio_set_irq_enabled_with_callback(PWM_INPUT_GPIO,
                                       GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL,
                                       true,
                                       NULL);  /* No callback, using raw handler instead */

    /* Add raw interrupt handler for this GPIO */
    gpio_add_raw_irq_handler(PWM_INPUT_GPIO, gpio_irq_handler);

    /* Set IRQ priority */
    irq_set_priority(IO_IRQ_BANK0, PICO_LOWEST_IRQ_PRIORITY);

    DEBUG_LOG("PWM input measurement initialized on GPIO %d\r\n", PWM_INPUT_GPIO);
}

/* Initialize PWM output on GPIO 14 */
void init_pwm_output(void) {
    uint slice_num = pwm_gpio_to_slice_num(PWM_OUTPUT_GPIO);
    uint channel = pwm_gpio_to_channel(PWM_OUTPUT_GPIO);

    /* Get default config and modify for 25kHz */
    pwm_config config = pwm_get_default_config();

    /* Set divider to 1.0 (no division) for 125MHz clock */
    pwm_config_set_clkdiv_int(&config, 1);

    /* Set wrap value for 25kHz: 125MHz / 25kHz = 5000, so wrap = 4999 */
    pwm_config_set_wrap(&config, 4999);

    /* Initialize PWM slice with config (not started yet) */
    pwm_init(slice_num, &config, false);

    /* Set initial duty cycle based on global variable */
    uint16_t compare = (uint16_t)(duty_cycle_config / 100.0f * 4999);
    pwm_set_chan_level(slice_num, channel, compare);

    /* Enable the PWM slice */
    pwm_set_enabled(slice_num, true);

    /* Configure GPIO for PWM function */
    gpio_set_function(PWM_OUTPUT_GPIO, GPIO_FUNC_PWM);

    DEBUG_LOG("PWM output initialized on GPIO %d with %.2f%% duty cycle\r\n",
              PWM_OUTPUT_GPIO, duty_cycle_config);
}

/* Update PWM output duty cycle - must be called with interrupts disabled */
static void update_pwm_duty_cycle(float new_duty_cycle) {
    uint slice_num = pwm_gpio_to_slice_num(PWM_OUTPUT_GPIO);
    uint channel = pwm_gpio_to_channel(PWM_OUTPUT_GPIO);

    /* Clamp to valid range [0.0, 100.0] */
    if (new_duty_cycle < 0.0f) new_duty_cycle = 0.0f;
    if (new_duty_cycle > 100.0f) new_duty_cycle = 100.0f;

    /* Calculate output duty cycle and invert polarity */
    float output_duty = 100.0f - new_duty_cycle;

    /* Clamp output to minimum 5% */
    if (output_duty < 5.0f) output_duty = 5.0f;
    if (output_duty > 100.0f) output_duty = 100.0f;

    uint16_t compare = (uint16_t)(output_duty / 100.0f * 4999);
    pwm_set_chan_level(slice_num, channel, compare);
}

int main(void) {
    /* Initialize stdio */
    stdio_init_all();

	stdio_uart_init();

    /* Initialize UART1 for debugging on GPIO 4 (TX) and 5 (RX) */
    uart_init(DEBUG_UART_ID, DEBUG_UART_BAUD);
    gpio_set_function(DEBUG_UART_TX_PIN, GPIO_FUNC_UART);
    gpio_set_function(DEBUG_UART_RX_PIN, GPIO_FUNC_UART);

    /* Confirm connectivity on both channels */
    DEBUG_LOG("\r\n--- System Booted ---\r\n");
    DEBUG_LOG("USB Stdout: Enabled\r\n");
    DEBUG_LOG("UART0 Stdout (GP0/1): Enabled\r\n");

    DEBUG_LOG("\r\n--- UART1 Debugging Active ---\r\n");
    DEBUG_LOG("TX: GPIO %d | RX: GPIO %d | Baud: %d\r\n",
                 DEBUG_UART_TX_PIN, DEBUG_UART_RX_PIN, DEBUG_UART_BAUD);

    DEBUG_LOG("RP2040 PWM Duty Cycle Measurement Started\r\n");
    DEBUG_LOG("Duty cycle configuration: %.2f%%\r\n", duty_cycle_config);
    DEBUG_LOG("Kalman filter Q=%.3f, R=%.3f\r\n", kalman.q, kalman.r);


    DEBUG_LOG("----------------------------------\r\n");
    /* Initialize PWM input measurement first */
    init_pwm_input_measurement();

    /* Initialize PWM output */
    init_pwm_output();

	fflush(stdout);

    while (1) {
        if (new_measurement_ready) {
            /* Disable interrupts while reading filtered value and updating PWM */
            saved_srpri = save_and_disable_interrupts();

#if DEBUG_ENABLE
            DEBUG_LOG("Duty Cycle - Raw: %.2f%%, Filtered: %.2f%%\r\n",
                      measured_duty_cycle_raw, duty_cycle_filtered);
#endif

            /* Update output PWM to match filtered input duty cycle */
            update_pwm_duty_cycle(duty_cycle_filtered);

            restore_interrupts(saved_srpri);

            new_measurement_ready = false;
        }

        /* Small delay to avoid flooding */
        sleep_ms(1000);
    }
}
