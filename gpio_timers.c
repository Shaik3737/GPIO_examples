/*
 * =====================================================================
 * ESP32 Button Interrupt Example
 * Software Timer Debounce
 * =====================================================================
 *
 * This example demonstrates:
 *
 * 1. GPIO input configuration
 * 2. Internal pull-up resistor usage
 * 3. GPIO interrupt handling
 * 4. ISR (Interrupt Service Routine)
 * 5. Software Timer as a debounce mechanism
 * 6. xTimerResetFromISR() usage
 * 7. One-shot timer pattern
 *
 * =====================================================================
 * Hardware Connection
 * =====================================================================
 *
 * GPIO26 -------- BUTTON -------- GND
 *
 * Internal pull-up resistor is enabled.
 *
 * Therefore:
 *
 * Button NOT pressed:
 *      GPIO = HIGH
 *
 * Button PRESSED:
 *      GPIO = LOW
 *
 * Interrupt Type:
 *      HIGH -> LOW
 *      Falling Edge
 *      GPIO_INTR_NEGEDGE
 *
 * =====================================================================
 * IMPORTANT — Different Concept
 * =====================================================================
 *
 * This example is fundamentally different from:
 *      - Queue example
 *      - Binary Semaphore example
 *      - Event Groups example
 *      - Task Notification example
 *
 * In those examples:
 *
 *      ISR signals a TASK.
 *      Task does the work.
 *
 * In this example:
 *
 *      ISR resets a TIMER.
 *      Timer CALLBACK does the work.
 *      No dedicated button task needed.
 *
 * The timer itself IS the debounce mechanism.
 *
 * =====================================================================
 * How Timer-Based Debounce Works
 * =====================================================================
 *
 * Concept:
 *
 *      Only process button press AFTER signal has been
 *      stable for a defined period (100ms here).
 *
 * Step-by-step:
 *
 * 1. Button pressed — GPIO goes LOW.
 *    ISR fires.
 *    ISR resets (restarts) the 100ms one-shot timer.
 *
 * 2. Button bounces — GPIO goes HIGH then LOW again.
 *    ISR fires again (within milliseconds).
 *    ISR resets timer again.
 *    Timer restarts from 0ms. (previous countdown cancelled)
 *
 * 3. Bouncing continues for ~10ms.
 *    Every bounce resets the timer.
 *    Timer never reaches 100ms during bounce period.
 *
 * 4. Signal finally stabilizes.
 *    No more interrupts.
 *    Timer counts down 100ms uninterrupted.
 *    Timer expires.
 *
 * 5. Timer callback executes.
 *    Callback verifies GPIO is still LOW.
 *    Confirms valid button press.
 *    Processes the press.
 *
 * Visual representation:
 *
 *    ISR  ISR  ISR  ISR  ISR      (bounces reset timer)
 *     |    |    |    |    |
 *     v    v    v    v    v
 *  [==][==][==][==][========100ms========]  → callback fires
 *                          ^ signal stable
 *
 * This is one of the most professional debounce techniques
 * used in production embedded firmware.
 *
 * =====================================================================
 * Why This is Unique
 * =====================================================================
 *
 * Advantage over timestamp debounce (other examples):
 *
 *      Timer-based debounce detects signal STABILITY.
 *      It only fires after bouncing has completely stopped.
 *
 *      Timestamp debounce fires on FIRST interrupt
 *      then ignores all others for X ms.
 *
 *      Timer-based debounce fires AFTER signal settles.
 *      More robust for noisy or slow-settling buttons.
 *
 * Advantage over task-based approach:
 *
 *      No dedicated button task needed.
 *      Timer daemon task handles callback.
 *      Saves stack memory (no extra 2048 byte stack).
 *
 * Limitation:
 *
 *      Timer callback must be SHORT and NON-BLOCKING.
 *      Same rules as ISR apply to timer callbacks.
 *      Heavy processing must be offloaded to a task.
 *
 * =====================================================================
 * ISR Rule — What "Short" Actually Means
 * =====================================================================
 *
 * NOT allowed in ISR or timer callback:
 *
 *      - vTaskDelay()
 *      - printf() (acceptable in callback, never in ISR)
 *      - malloc()
 *      - xSemaphoreTake() with delay
 *      - any blocking function
 *
 * Allowed in ISR:
 *
 *      - simple math and comparisons
 *      - variable read/write
 *      - xTimerResetFromISR()
 *      - xQueueSendFromISR()
 *      - vTaskNotifyGiveFromISR()
 *      - return early
 *
 * Timer callback is slightly more permissive than ISR:
 *
 *      printf() is acceptable in timer callback.
 *      But vTaskDelay() is still NEVER allowed.
 *      Keep callbacks short and fast.
 *
 */

#include <stdio.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/timers.h"

#include "driver/gpio.h"

// =====================================================================
// GPIO Number
// =====================================================================

#define BUTTON_GPIO GPIO_NUM_26

// =====================================================================
// Debounce Timer Period
// =====================================================================

/*
 * Timer fires 100ms after last interrupt.
 *
 * Must be longer than button bounce duration.
 * Typical mechanical button bounces for 5-20ms.
 * 100ms provides a comfortable margin.
 *
 * Increasing this value:
 *      More reliable debounce.
 *      Slower button response.
 *
 * Decreasing this value:
 *      Faster button response.
 *      Risk of bounce being detected as valid press.
 */
#define DEBOUNCE_PERIOD_MS  100

// =====================================================================
// Software Timer Handle
// =====================================================================

/*
 * TimerHandle_t:
 *
 * Reference to the software timer object.
 *
 * ISR uses this to reset the timer on every interrupt.
 * Timer daemon uses this internally to track expiry.
 *
 * Must be created before ISR is registered.
 */
static TimerHandle_t debounce_timer;

// =====================================================================
// Timer Callback Function
// =====================================================================

/*
 * This function executes when debounce_timer expires.
 *
 * Timer expires ONLY when:
 *      No new interrupt has occurred within DEBOUNCE_PERIOD_MS.
 *      Signal is now stable.
 *
 * Executes in context of FreeRTOS Timer Daemon Task.
 *
 * Rules for timer callbacks:
 *      - Must be SHORT
 *      - Must NOT block
 *      - Must NOT call vTaskDelay()
 *      - Must NOT call xSemaphoreTake() with delay
 *      - printf() is acceptable
 *
 * xTimer parameter:
 *      Handle of timer that triggered this callback.
 *      Useful when multiple timers share one callback.
 *      Use pvTimerGetTimerID(xTimer) to identify which timer fired.
 *      Here we have only one timer, so parameter is unused.
 */
void debounce_timer_callback(TimerHandle_t xTimer)
{
    // =================================================================
    // Validate Button State
    // =================================================================

    /*
     * gpio_get_level():
     *
     * Reads current GPIO level.
     *
     * Returns:
     *      0 = LOW  = button IS pressed (pull-up + button to GND)
     *      1 = HIGH = button NOT pressed
     *
     * Why validate here?
     *
     * Timer fires 100ms after last interrupt.
     * By this time button should still be pressed (held)
     * or was a clean momentary press.
     *
     * If GPIO is HIGH here:
     *      Button released very quickly.
     *      Could be noise or accidental touch.
     *      We reject it.
     *
     * If GPIO is LOW here:
     *      Button is confirmed pressed.
     *      Signal was stable for 100ms.
     *      Process as valid press.
     *
     * This extra validation adds another layer of noise rejection
     * on top of the timer-based debounce.
     */
    if (gpio_get_level(BUTTON_GPIO) == 0)
    {
        printf("Button pressed!\n");
    }
}

// =====================================================================
// GPIO Interrupt Service Routine (ISR)
// =====================================================================

/*
 * IRAM_ATTR:
 *
 * Forces function into internal RAM.
 * ISR must always be accessible — even during flash operations.
 * Never omit IRAM_ATTR from ISR functions.
 */
static void IRAM_ATTR gpio_isr_handler(void *arg)
{
    // =================================================================
    // FreeRTOS Context Switch Variable
    // =================================================================

    /*
     * Required by xTimerResetFromISR().
     *
     * Resetting the timer may wake the timer daemon task
     * if it has higher priority than current running task.
     *
     * portYIELD_FROM_ISR() uses this to trigger
     * immediate context switch if needed.
     */
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;

    // =================================================================
    // Reset Debounce Timer from ISR
    // =================================================================

    /*
     * xTimerResetFromISR():
     *
     * Resets (restarts) the timer countdown from ISR context.
     *
     * If timer is NOT running:
     *      Starts the timer.
     *      Countdown begins from DEBOUNCE_PERIOD_MS.
     *
     * If timer IS running:
     *      Restarts the countdown from zero.
     *      Previous countdown is cancelled.
     *      This is what makes debouncing work.
     *      Each bounce resets the countdown.
     *      Timer only expires after bouncing stops.
     *
     * IMPORTANT:
     *
     * Use:
     *      xTimerResetFromISR()
     *
     * NOT:
     *      xTimerReset()  ← not ISR-safe, may block
     *
     * Parameters:
     *
     *      debounce_timer              → timer to reset
     *      &xHigherPriorityTaskWoken   → context switch flag
     *
     * Why no timestamp debounce here?
     *
     *      The timer itself IS the debounce.
     *      Every interrupt resets the 100ms countdown.
     *      Bounces keep resetting — timer never expires during bounce.
     *      Timer only expires when signal is stable.
     *      No timestamp comparison needed.
     */
    xTimerResetFromISR(debounce_timer,
                       &xHigherPriorityTaskWoken);

    // =================================================================
    // Trigger Context Switch if Needed
    // =================================================================

    /*
     * Yield to higher-priority task if timer reset woke one.
     * Ensures immediate response without waiting for next tick.
     */
    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

// =====================================================================
// Main Application
// =====================================================================

void app_main(void)
{
    // =================================================================
    // GPIO Configuration
    // =================================================================

    gpio_config_t io_conf =
    {
        /*
         * 64-bit bitmask selecting GPIO26.
         */
        .pin_bit_mask = (1ULL << BUTTON_GPIO),

        /*
         * Input mode — reading button state.
         */
        .mode = GPIO_MODE_INPUT,

        /*
         * Pull-up enabled.
         * GPIO = HIGH when button not pressed.
         * GPIO = LOW  when button pressed.
         */
        .pull_up_en = GPIO_PULLUP_ENABLE,

        /*
         * Pull-down disabled.
         */
        .pull_down_en = GPIO_PULLDOWN_DISABLE,

        /*
         * Interrupt on falling edge (HIGH to LOW).
         * Fires when button is pressed.
         */
        .intr_type = GPIO_INTR_NEGEDGE
    };

    gpio_config(&io_conf);

    // =================================================================
    // Create Software Timer
    // =================================================================

    /*
     * xTimerCreate():
     *
     * Creates a FreeRTOS software timer.
     *
     * Parameters:
     *
     * "debounce_timer":
     *      Timer name — used for debugging and tracing.
     *
     * pdMS_TO_TICKS(DEBOUNCE_PERIOD_MS):
     *      Timer period = 100ms converted to RTOS ticks.
     *      Always use pdMS_TO_TICKS() — never raw tick numbers.
     *      Raw numbers depend on configTICK_RATE_HZ setting.
     *      pdMS_TO_TICKS() always gives correct value.
     *
     * pdFALSE:
     *      One-shot timer (NOT auto-reloading).
     *
     *      pdTRUE  = repeating: restarts automatically after expiry.
     *      pdFALSE = one-shot:  stops after firing once.
     *
     *      We use one-shot because:
     *          Timer fires once after signal stabilizes.
     *          ISR resets it manually on next press.
     *          We don't want continuous firing.
     *
     * NULL:
     *      Timer ID — used to identify timer in callback.
     *      NULL because we have only one timer here.
     *
     * debounce_timer_callback:
     *      Function called when timer expires.
     *
     * Returns:
     *      TimerHandle_t → handle to created timer.
     *      NULL          → creation failed (out of memory).
     *
     * IMPORTANT:
     *      Create timer BEFORE registering ISR.
     *      ISR calls xTimerResetFromISR() immediately on first press.
     *      Timer handle must be valid before ISR can use it.
     */
    debounce_timer = xTimerCreate("debounce_timer",
                                  pdMS_TO_TICKS(DEBOUNCE_PERIOD_MS),
                                  pdFALSE,
                                  NULL,
                                  debounce_timer_callback);

    // =================================================================
    // Install GPIO ISR Service
    // =================================================================

    /*
     * One-time setup for GPIO interrupt infrastructure.
     * Must be called before gpio_isr_handler_add().
     * Parameter 0 = default flags.
     */
    gpio_install_isr_service(0);

    // =================================================================
    // Attach ISR to GPIO Pin
    // =================================================================

    /*
     * From this point forward:
     *      Button press immediately triggers gpio_isr_handler().
     *      ISR resets debounce_timer.
     *      If no more interrupts within 100ms:
     *          Timer expires → callback fires → "Button pressed!"
     *
     * Timer must exist before this line.
     */
    gpio_isr_handler_add(BUTTON_GPIO,
                         gpio_isr_handler,
                         NULL);

    printf("Waiting for button press...\n");

    /*
     * Note:
     *
     * No vTaskDelete(NULL) needed here.
     *
     * app_main() is allowed to return in ESP-IDF.
     * FreeRTOS scheduler continues running all created tasks.
     * Timer daemon task handles timer callbacks automatically.
     *
     * System continues running indefinitely after app_main returns.
     */
}
