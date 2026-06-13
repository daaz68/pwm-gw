/**
 * RP2040 PWM Duty Cycle Measurement Project
 *
 * This project generates a PWM signal on GPIO 15 and measures the duty cycle
 * of an incoming PWM signal on GPIO 7 using an ISR with a Kalman filter for
 * noise reduction. The output PWM duty cycle is updated to match the input.
 */

#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include "pico/stdlib.h"
#include "hardware/pwm.h"
#include "hardware/gpio.h"
#include "hardware/irq.h"
#include "hardware/sync.h"

/* Global variable to configure the initial duty cycle for the PWM (output) */
#ifndef DUTY_CYCLE
#define DUTY_CYCLE 0.0f
#endif

/* Configuration */
#define PWM_OUTPUT_GPIO   15
#define PWM_INPUT_GPIO    7
#define PWM_BASE_FREQ     25000  /* 25kHz base frequency */

/* Signal timeout configuration - no signal detected after this many measurements */
#define SIGNAL_TIMEOUT_COUNT 3

/* Signal timeout in microseconds (1 second) */
#define SIGNAL_TIMEOUT_US 1000000

/* UART1 Debug Configuration */
#define DEBUG_UART_ID     uart1
#define DEBUG_UART_TX_PIN 4
#define DEBUG_UART_RX_PIN 5
#define DEBUG_UART_BAUD   115200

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

#define DEBUG_LOG(fmt, args...) do { \
    uart1_printf("[%s] ", __func__); \
    uart1_printf(fmt, ##args); \
} while(0)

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

/* Variables to track last edge type for proper state management */
static volatile bool last_was_rising = false;

/* Timestamp of last ISR trigger (microseconds) */
static volatile uint32_t last_isr_time_us = 0;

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

/* Flag to track if valid PWM signal is present */
static volatile bool pwm_signal_present = false;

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

/* Callback handler for GPIO interrupts on PWM input pin */
static void pwm_input_irq_callback(uint gpio, uint32_t events) {
    // DEBUG_LOG("GPIO %d event: 0x%08X\r\n", gpio, events);

    if (gpio != PWM_INPUT_GPIO) return;

    /* Read current timer value for edge timestamps */
    uint32_t timer_val = timer_hw->timerawl;

    if (events & GPIO_IRQ_EDGE_RISE) {
        rising_edge_time = timer_val;
        last_was_rising = true;
        static uint32_t last_rising = 0;
        if (last_rising && timer_val > last_rising) {
            uint32_t period = timer_val - last_rising;
            // DEBUG_LOG("Rise: period=%lu, freq=%.1fHz\r\n", period, (float)125000000.0f / (float)period);
        }
        last_rising = timer_val;
    }

    if (events & GPIO_IRQ_EDGE_FALL) {
        falling_edge_time = timer_val;
        last_was_rising = false;

        static uint32_t last_falling = 0;
        if (last_falling && timer_val > last_falling) {
            uint32_t period = timer_val - last_falling;
            float duty = 100.0f - ((float)high_sum / (float)period_sum * 100.0f);
            // DEBUG_LOG("Fall: period=%lu, freq=%.1fHz, duty=%.1f%%\r\n", period, (float)125000000.0f / (float)period, duty);
        }
        last_falling = timer_val;

        /* Track ISR activity timestamp for signal timeout detection */
        last_isr_time_us = timer_val;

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
            bool valid_measurement = false;
            if (period_sum > 0) {
                raw_duty_cycle = (float)high_sum / (float)period_sum * 100.0f;

                /* Sanity check: only update filter if measurement is plausible */
                if (raw_duty_cycle >= 0.0f && raw_duty_cycle <= 100.0f) {
                    measured_duty_cycle_raw = raw_duty_cycle;
                    duty_cycle_filtered = kalman_update(&kalman, raw_duty_cycle);
                    valid_measurement = true;
                    pwm_signal_present = true;
                }
            }

            /* Track signal loss */
            if (!valid_measurement) {
                // Don't increment counter on every bad measurement
                // Just mark as not present if we've been counting for a while
            }

            new_measurement_ready = true;

            /* Reset for next batch */
            period_sum = 0;
            high_sum = 0;
            cycle_count = 0;
        }

        previous_falling_edge = falling_edge_time;
    }
}

/* Initialize PWM input measurement on GPIO 7 */
void init_pwm_input_measurement(void) {
    /* Configure GPIO 7 as input */
    gpio_init(PWM_INPUT_GPIO);
    gpio_set_dir(PWM_INPUT_GPIO, GPIO_IN);

    /* Remove pull-down to allow external signal to drive the pin */
    /* If no external signal, add pulldown for stable low: gpio_pull_down(PWM_INPUT_GPIO); */

    /* Clear any pending interrupts for this GPIO */
    uint32_t gpio_index = PWM_INPUT_GPIO / 8;
    io_bank0_hw->intr[gpio_index] = (0xfu << (4 * (PWM_INPUT_GPIO % 8)));

    /* Configure edge detection - rise on even edges, fall on odd edges per SDK docs */
    /* Enable rising and falling edge interrupts on GPIO 7 */
    gpio_set_irq_callback(pwm_input_irq_callback);
    gpio_set_irq_enabled(PWM_INPUT_GPIO, GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL, true);

    /* Enable IO_IRQ_BANK0 at processor level - this is required for the callback to fire */
    irq_set_enabled(IO_IRQ_BANK0, true);

    DEBUG_LOG("PWM input measurement initialized on GPIO %d\r\n", PWM_INPUT_GPIO);
    DEBUG_LOG("irq_has_handler(IO_IRQ_BANK0): %d\r\n", irq_has_handler(IO_IRQ_BANK0));
    fflush(stdout);
}

/* Initialize PWM output on GPIO 15 */
void init_pwm_output(void) {
    uint slice_num = pwm_gpio_to_slice_num(PWM_OUTPUT_GPIO);
    uint channel = pwm_gpio_to_channel(PWM_OUTPUT_GPIO);

    /* Get default config and modify for 25kHz */
    pwm_config config = pwm_get_default_config();

    /* Set divider to 1.0 (no division) for 125MHz clock */
    pwm_config_set_clkdiv_int(&config, 2);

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

/* Current output duty cycle for status reporting */
static volatile float current_output_duty = 5.0f;

/* Update PWM output duty cycle - must be called with interrupts disabled */
static void update_pwm_duty_cycle(float new_duty_cycle) {
    uint slice_num = pwm_gpio_to_slice_num(PWM_OUTPUT_GPIO);
    uint channel = pwm_gpio_to_channel(PWM_OUTPUT_GPIO);

    /* Clamp to valid range [0.0, 100.0] */
    if (new_duty_cycle < 0.0f) new_duty_cycle = 0.0f;
    if (new_duty_cycle > 100.0f) new_duty_cycle = 100.0f;

    /* Set output duty cycle to match input (no polarity inversion) */
    float output_duty = new_duty_cycle;

    /* Clamp output to valid range [0.0, 100.0] */
    if (output_duty < 0.0f) output_duty = 0.0f;
    if (output_duty > 100.0f) output_duty = 100.0f;

    current_output_duty = output_duty;

    uint16_t compare = (uint16_t)(output_duty / 100.0f * 4999);
    pwm_set_chan_level(slice_num, channel, compare);
}

int main(void) {
    /* Initialize stdio */
    stdio_init_all();

    /* Initialize UART1 for debugging on GPIO 4 (TX) and 5 (RX) */
    uart_init(DEBUG_UART_ID, DEBUG_UART_BAUD);
    gpio_set_function(DEBUG_UART_TX_PIN, GPIO_FUNC_UART);
    gpio_set_function(DEBUG_UART_RX_PIN, GPIO_FUNC_UART);

    /* Confirm connectivity on both channels */
    DEBUG_LOG("\r\n=====================================================================\r\n");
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

    while (1) {
        if (new_measurement_ready) {
            /* Disable interrupts while reading filtered value and updating PWM */
            uint32_t saved_srpri = save_and_disable_interrupts();

            if (!pwm_signal_present) {
                DEBUG_LOG("No PWM signal detected - Output clamped to 5%%\r\n");
            } else {
                DEBUG_LOG("Duty Cycle - Raw: %.2f%%, Filtered: %.2f%%\r\n",
                          measured_duty_cycle_raw, duty_cycle_filtered);
            }

            /* Update output PWM to match filtered input duty cycle,
             * or 0% if no signal has been detected for 1 second */
            float update_duty;
            uint32_t now_us = time_us_32();
            bool signal_timeout = (now_us - last_isr_time_us) > SIGNAL_TIMEOUT_US;

            if (!pwm_signal_present || signal_timeout) {
                update_duty = 0.0f;
                pwm_signal_present = false;  /* Ensure signal present flag is cleared */
            } else {
                update_duty = duty_cycle_filtered;
            }
            update_pwm_duty_cycle(update_duty);

            restore_interrupts(saved_srpri);

            new_measurement_ready = false;
        }

        /* Log status every 10 seconds (100 * 100ms) */
        static uint32_t status_counter = 0;
        status_counter++;
        if (status_counter >= 100) {
            status_counter = 0;
            DEBUG_LOG("--- Status ---\r\n");
            DEBUG_LOG("PWM Signal: %s\r\n", pwm_signal_present ? "present" : "LOST");
            if (pwm_signal_present) {
                DEBUG_LOG("Raw Duty Cycle: %.2f%%\r\n", measured_duty_cycle_raw);
                DEBUG_LOG("Filtered Duty Cycle: %.2f%%\r\n", duty_cycle_filtered);
            }
            DEBUG_LOG("Output Duty Cycle: %.2f%%\r\n", current_output_duty);

            /* Check for signal timeout and report if applicable */
            uint32_t now_us = time_us_32();
            if (!pwm_signal_present && (now_us - last_isr_time_us) > SIGNAL_TIMEOUT_US) {
                DEBUG_LOG("Signal timeout: %.3fs since last ISR\r\n",
                          (float)(now_us - last_isr_time_us) / 1000000.0f);
            }
        }

        /* Small delay to avoid flooding */
        sleep_ms(2000);

    }
}
