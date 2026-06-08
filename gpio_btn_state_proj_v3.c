/**
 * @file    button_led.c
 * @brief   Multi-press button detection with immediate LED pattern switching
 *
 * HARDWARE:
 *   - Button: GPIO 26, active low (pulled high internally, pressed = GND)
 *   - LED:    GPIO 27, active high
 *
 * BEHAVIOR:
 *   - Single press  → slow blink (500ms on, 500ms off) continuously
 *   - Double press  → two fast blinks then long pause, continuously
 *   - Triple press  → three fast blinks then long pause, continuously
 *   - Pattern switches IMMEDIATELY when new press is detected
 *
 * ARCHITECTURE:
 *
 *   ISR ──(vTaskNotifyGiveFromISR)──▶ button_task ──(xTaskNotify: state value)──▶ led_task
 *
 *   No global shared variable. State is passed directly as the notification
 *   value — write and signal are one atomic operation from led_task's view.
 *
 * AUTHOR: SHAIK JAAVID
 * DATE: 7/JUNE/2026
 */

#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"

/* ── Pin Definitions ─────────────────────────────────────────────────────── */
#define BUTTON_GPIO     GPIO_NUM_0
#define LED_GPIO        GPIO_NUM_2

/* ── Timing ──────────────────────────────────────────────────────────────── */
/**
 * DEBOUNCE_MS (200ms):
 *   Mechanical buttons bounce for ~5–50ms. 200ms safely rejects all bounces
 *   while still feeling instant to a human finger.
 *
 * PRESS_WINDOW_MS (500ms):
 *   After each press edge, we restart a 500ms countdown. Only when 500ms
 *   of silence passes do we classify the press count.
 *   Example: presses at 0ms, 200ms, 350ms → decision fires at 850ms.
 *   500ms gives comfortable room for double/triple taps without feeling slow.
 */
#define DEBOUNCE_MS         200
#define PRESS_WINDOW_MS     500

/* ── LED Mode ────────────────────────────────────────────────────────────── */
typedef enum {
    LED_IDLE   = 0,
    LED_SINGLE,
    LED_DOUBLE,
    LED_TRIPLE
} led_mode_t;

/* ── RTOS Handles ────────────────────────────────────────────────────────── */
static TaskHandle_t button_task_handle = NULL;
static TaskHandle_t led_task_handle    = NULL;

/* ── ISR ─────────────────────────────────────────────────────────────────── */

/**
 * WHY debounce in ISR:
 *   Bounces must be rejected before they ever reach the task. If even one
 *   extra bounce gets through, the press counter is wrong.
 *
 * WHY portYIELD_FROM_ISR:
 *   If button_task has higher or equal priority to the current running task,
 *   this forces an immediate context switch so button_task runs right away
 *   rather than waiting for the next scheduler tick.
 *
 * NOTE: last_isr_tick is only ever written inside the ISR (single writer,
 *       no concurrent access possible), so no protection is needed.
 */
static void IRAM_ATTR button_isr(void *args)
{
    static uint32_t last_isr_tick = 0;

    uint32_t now = xTaskGetTickCountFromISR();
    if (now - last_isr_tick < pdMS_TO_TICKS(DEBOUNCE_MS)) return;
    last_isr_tick = now;

    BaseType_t higher_priority_task_woken = pdFALSE;
    vTaskNotifyGiveFromISR(button_task_handle, &higher_priority_task_woken);
    portYIELD_FROM_ISR(higher_priority_task_woken);
}

/* ── Button Task ─────────────────────────────────────────────────────────── */

/**
 * WHY ulTaskNotifyTake(pdFALSE, PRESS_WINDOW_MS):
 *   pdFALSE decrements the counter by 1 instead of clearing it. This means
 *   if two presses arrive faster than this task processes them, the second
 *   press is not lost — it stays in the counter and is caught next call.
 *   pdTRUE would silently discard rapid simultaneous presses.
 *
 * WHY xTaskNotify with eSetValueWithOverwrite:
 *   State and notification are delivered as ONE operation. led_task receives
 *   both "wake up" and "here is the new state" in a single call — no global
 *   variable, no mutex, no race window between writing state and notifying.
 *   eSetValueWithOverwrite means if led_task hasn't processed the previous
 *   notification yet, it gets overwritten with the newest state — which is
 *   exactly what we want (most recent press wins).
 */
void button_task(void *pvParameter)
{
    uint32_t press_count = 0;

    while (1) {
        if (ulTaskNotifyTake(pdFALSE, pdMS_TO_TICKS(PRESS_WINDOW_MS))) {
            press_count++;
            printf("[button_task] press #%lu detected\n", press_count);
        } else {
            // 500ms silence — classify and signal led_task
            led_mode_t mode = LED_IDLE;

            if      (press_count == 1) { mode = LED_SINGLE; printf("[button_task] SINGLE\n"); }
            else if (press_count == 2) { mode = LED_DOUBLE; printf("[button_task] DOUBLE\n"); }
            else if (press_count >= 3) { mode = LED_TRIPLE; printf("[button_task] TRIPLE\n"); }

            if (press_count > 0) {
                // Pass mode directly as notification value — atomic, no global needed
                xTaskNotify(led_task_handle, (uint32_t)mode, eSetValueWithOverwrite);
            }

            press_count = 0;
        }
    }
}

/* ── LED Helpers ─────────────────────────────────────────────────────────── */
static inline void led_on(void)  { gpio_set_level(LED_GPIO, 1); }
static inline void led_off(void) { gpio_set_level(LED_GPIO, 0); }

/**
 * interruptible_delay — sleeps for `ms` milliseconds.
 *
 * Returns: true  → new button press arrived, caller should switch pattern
 *          false → timeout expired normally, continue current pattern
 *
 * WHY xTaskNotifyWait instead of vTaskDelay:
 *   vTaskDelay cannot be woken early. xTaskNotifyWait sleeps identically but
 *   wakes immediately if button_task sends a new notification. This is the
 *   mechanism that gives instant pattern switching mid-blink.
 *
 * WHY pdMS_TO_TICKS(0), ULONG_MAX for clear bits:
 *   We clear ALL bits on exit so stale notifications never accidentally
 *   trigger a false pattern switch on the next call.
 */
static bool interruptible_delay(uint32_t ms, uint32_t *new_mode_out)
{
    return xTaskNotifyWait(0, ULONG_MAX, new_mode_out, pdMS_TO_TICKS(ms)) == pdTRUE;
}

/**
 * blink_once — performs one ON/OFF blink cycle.
 *
 * @param on_ms      LED on duration in milliseconds
 * @param off_ms     LED off duration in milliseconds
 * @param new_mode   Output: populated with new mode if interrupted
 *
 * Returns: true if interrupted by a new press (new_mode is valid)
 *          false if completed normally
 *
 * WHY always led_off() on interrupt:
 *   If interrupted while LED is ON, we must turn it off before returning.
 *   Leaving the LED on would cause it to stay lit permanently if the next
 *   mode is IDLE or if another interrupt fires immediately.
 */
static bool blink_once(uint32_t on_ms, uint32_t off_ms, uint32_t *new_mode)
{
    led_on();
    if (interruptible_delay(on_ms, new_mode)) { led_off(); return true; }

    led_off();
    if (interruptible_delay(off_ms, new_mode)) { return true; }

    return false;
}

/* ── LED Task ────────────────────────────────────────────────────────────── */

/**
 * led_task — executes blink patterns and switches immediately on demand.
 *
 * STATE MACHINE:
 *   current_mode drives which blink pattern runs. It is updated ONLY when
 *   a new notification arrives from button_task. Between notifications,
 *   the same pattern loops indefinitely.
 *
 * WHY local current_mode instead of a global:
 *   led_task is the sole reader of mode state. Keeping it local means no
 *   shared memory at all — nothing to protect. button_task never needs to
 *   read it back.
 *
 * PATTERN INTERRUPTION:
 *   Every delay step inside a pattern calls interruptible_delay(). If a new
 *   press arrives at any point, the delay returns true, new_mode is populated,
 *   current_mode is updated, and the switch exits immediately. The while(1)
 *   then re-enters with the new pattern on the very next iteration.
 */
void led_task(void *pvParameter)
{
    led_mode_t current_mode = LED_IDLE;
    uint32_t   new_mode     = 0;

    while (1) {
        switch (current_mode) {

            /* ── IDLE: LED off, sleep until first press ─────────────────── */
            case LED_IDLE:
                led_off();
                // portMAX_DELAY: zero CPU usage until button_task wakes us
                xTaskNotifyWait(0, ULONG_MAX, &new_mode, portMAX_DELAY);
                current_mode = (led_mode_t)new_mode;
                break;

            /* ── SINGLE: 500ms on, 500ms off ───────────────────────────── */
            case LED_SINGLE:
                if (blink_once(500, 500, &new_mode)) {
                    current_mode = (led_mode_t)new_mode;
                }
                break;

            /* ── DOUBLE: blink blink ... pause ─────────────────────────── */
            case LED_DOUBLE:
                // First blink
                if (blink_once(200, 200, &new_mode)) { current_mode = (led_mode_t)new_mode; break; }
                // Second blink
                if (blink_once(200, 200, &new_mode)) { current_mode = (led_mode_t)new_mode; break; }
                // Long pause between cycles
                if (interruptible_delay(700, &new_mode)) { current_mode = (led_mode_t)new_mode; }
                break;

            /* ── TRIPLE: blink blink blink ... pause ────────────────────── */
            case LED_TRIPLE:
                // First blink
                if (blink_once(200, 200, &new_mode)) { current_mode = (led_mode_t)new_mode; break; }
                // Second blink
                if (blink_once(200, 200, &new_mode)) { current_mode = (led_mode_t)new_mode; break; }
                // Third blink
                if (blink_once(200, 200, &new_mode)) { current_mode = (led_mode_t)new_mode; break; }
                // Long pause between cycles
                if (interruptible_delay(700, &new_mode)) { current_mode = (led_mode_t)new_mode; }
                break;

            default:
                // Should never reach here — defensive fallback
                current_mode = LED_IDLE;
                break;
        }
    }
}

/* ── Entry Point ─────────────────────────────────────────────────────────── */
void app_main(void)
{
    // Button: input, internal pull-up, falling edge interrupt
    gpio_config_t btn_conf = {
        .intr_type    = GPIO_INTR_NEGEDGE,
        .mode         = GPIO_MODE_INPUT,
        .pin_bit_mask = (1ULL << BUTTON_GPIO),
        .pull_down_en = 0,
        .pull_up_en   = 1
    };
    gpio_config(&btn_conf);

    // LED: output, no pull resistors
    gpio_config_t led_conf = {
        .intr_type    = GPIO_INTR_DISABLE,
        .mode         = GPIO_MODE_OUTPUT,
        .pin_bit_mask = (1ULL << LED_GPIO),
        .pull_down_en = 0,
        .pull_up_en   = 0
    };
    gpio_config(&led_conf);

    // Create tasks BEFORE installing ISR — ISR uses button_task_handle
    // which must be valid before any interrupt can fire
    xTaskCreate(button_task, "button_task", 2048, NULL, 10, &button_task_handle);
    xTaskCreate(led_task,    "led_task",    2048, NULL,  9, &led_task_handle);

    // led_task priority is 9 (one below button_task priority 10).
    // This ensures button_task always preempts led_task when a press arrives,
    // so press counting is never delayed by the LED blink loop.

    gpio_install_isr_service(0);
    gpio_isr_handler_add(BUTTON_GPIO, button_isr, NULL);
}