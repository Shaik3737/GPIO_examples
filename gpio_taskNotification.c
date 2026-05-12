/*
 * =====================================================================
 * ESP32 Button Interrupt Example
 * Task Notification + ISR Debounce
 * =====================================================================
 *
 * This example demonstrates:
 *
 * 1. GPIO input configuration
 * 2. Internal pull-up resistor usage
 * 3. GPIO interrupt handling
 * 4. ISR (Interrupt Service Routine)
 * 5. Task Notification for ISR -> Task communication
 * 6. Software debounce INSIDE ISR
 * 7. Using xTaskGetTickCountFromISR()
 * 8. Using vTaskNotifyGiveFromISR()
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
 * What is Task Notification?
 * =====================================================================
 *
 * Task Notification is a direct signaling mechanism
 * built into every FreeRTOS task.
 *
 * Every task has a built-in 32-bit notification value.
 *
 * ISR or another task can:
 *      - increment this value (notify give)
 *      - set specific bits in this value
 *      - write a specific value directly
 *
 * The target task can:
 *      - wait until notification value is non-zero
 *      - read and clear the notification value
 *
 * No separate object needs to be created.
 * Notification is part of the task itself.
 *
 * =====================================================================
 * Why Task Notification is the BEST Choice Here
 * =====================================================================
 *
 * Compared to other IPC mechanisms:
 *
 * Queue:
 *      Requires separate queue object.
 *      Additional RAM for queue storage.
 *      Slower due to queue management overhead.
 *      Best when: data must be passed or buffering needed.
 *
 * Binary Semaphore:
 *      Requires separate semaphore object.
 *      Additional RAM for semaphore.
 *      Slightly more overhead than task notification.
 *      Best when: signaling between multiple tasks.
 *
 * Event Groups:
 *      Requires separate event group object.
 *      Additional RAM for event group.
 *      Best when: multiple events, multiple waiting tasks.
 *
 * Task Notification:
 *      No separate object required.
 *      Uses existing task structure — zero extra RAM.
 *      Fastest execution — least overhead.
 *      Best when: one ISR/task signals one specific task.
 *
 * For simple button -> task signaling:
 *      Task Notification is the BEST choice.
 *      Faster, lighter, simpler than all alternatives.
 *
 * Limitation:
 *      Can only signal ONE specific task.
 *      Cannot wake multiple tasks with one notification.
 *      For multiple tasks: use Event Groups instead.
 *
 * =====================================================================
 * ISR Rule — What "Short" Actually Means
 * =====================================================================
 *
 * Many beginners misunderstand:
 *
 *      "Keep ISR short"
 *
 * "Short" does NOT mean:
 *      one line only.
 *
 * "Short" ACTUALLY means:
 *      - no blocking
 *      - no waiting
 *      - no heavy computation
 *
 * A timestamp comparison is just a few CPU instructions.
 * Completely safe inside ISR.
 *
 * NOT allowed in ISR:
 *
 *      - vTaskDelay()
 *      - printf()
 *      - malloc()
 *      - xSemaphoreTake() with any delay
 *      - any blocking or waiting function
 *
 * Allowed in ISR:
 *
 *      - simple math and comparisons
 *      - variable read/write
 *      - timestamp checks
 *      - vTaskNotifyGiveFromISR()
 *      - xQueueSendFromISR()
 *      - xSemaphoreGiveFromISR()
 *      - return early
 *
 * =====================================================================
 * Debounce — Why Inside ISR?
 * =====================================================================
 *
 * Mechanical buttons bounce electrically.
 *
 * One physical press may generate:
 *
 *      LOW HIGH LOW HIGH LOW
 *
 * within a few milliseconds.
 *
 * Option A — Debounce in Task (original buggy approach):
 *
 *      ISR fires 5 times (bounces)
 *      Task notified 5 times
 *      Task wakes 5 times
 *      Task filters 4, processes 1
 *
 *      Problem:
 *          Unnecessary task wake-ups waste CPU.
 *
 * Option B — Debounce in ISR (this example):
 *
 *      ISR fires 5 times (bounces)
 *      ISR rejects 4 immediately
 *      Task notified only 1 time
 *      Task wakes only 1 time
 *
 *      Result:
 *          Minimal CPU usage.
 *          Task always wakes for valid press only.
 *
 * =====================================================================
 * Bug Fixed in This Version
 * =====================================================================
 *
 * Original code had debounce check inside the task.
 *
 * Problem:
 *
 *      Task notification value is a counter.
 *      Each ISR call increments it.
 *      Bounces increment it multiple times.
 *      Task may wake multiple times per physical press.
 *
 * Fix:
 *
 *      Debounce moved entirely into ISR.
 *      Bounces rejected before notification is sent.
 *      Task notification counter increments only once
 *      per valid physical press.
 *      Task always wakes exactly once per press.
 *
 */

#include <stdio.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "driver/gpio.h"

// =====================================================================
// GPIO Number
// =====================================================================

#define BUTTON_GPIO GPIO_NUM_26

// =====================================================================
// Task Handle
// =====================================================================

/*
 * TaskHandle_t:
 *
 * Reference to the button task.
 *
 * ISR needs this handle to send notification
 * directly to the specific task.
 *
 * Unlike Queue or Semaphore:
 *      No separate object needed.
 *      ISR targets the task directly using its handle.
 *
 * Initialized to NULL.
 * Filled by xTaskCreate() during app_main().
 */
static TaskHandle_t button_task_handle = NULL;

// =====================================================================
// Debounce Variable
// =====================================================================

/*
 * Stores tick count of last accepted button interrupt.
 *
 * volatile:
 *      Tells compiler this variable changes from ISR context.
 *      Prevents compiler optimization that could cache
 *      stale value in a CPU register.
 *      Every read guaranteed to fetch from actual memory.
 */
static volatile uint32_t last_press_time = 0;

// =====================================================================
// GPIO Interrupt Service Routine (ISR)
// =====================================================================

/*
 * IRAM_ATTR:
 *
 * Forces function into internal RAM.
 *
 * ESP32 stores code in external SPI flash by default.
 * Flash may become unavailable during write operations.
 * ISR in flash during this time = crash.
 *
 * IRAM_ATTR stores ISR in internal RAM:
 *      Always accessible regardless of flash state.
 *
 * Rule:
 *      Always use IRAM_ATTR on ISR functions.
 */
static void IRAM_ATTR gpio_isr_handler(void *arg)
{
    // =================================================================
    // Get Current Tick Count (ISR-Safe)
    // =================================================================

    /*
     * xTaskGetTickCountFromISR():
     *
     * ISR-safe version of xTaskGetTickCount().
     *
     * Always use FromISR version inside interrupt context.
     * Non-ISR version may return corrupted value if
     * scheduler is mid-update when ISR fires.
     */
    uint32_t now = xTaskGetTickCountFromISR();

    // =================================================================
    // Software Debounce
    // =================================================================

    /*
     * Reject bouncing interrupts before notifying task.
     *
     * If interrupt arrives within 200ms of last valid press:
     *      Electrical bounce — return immediately.
     *      Task is NOT notified.
     *      Task does NOT wake up.
     *
     * If 200ms or more has passed:
     *      Valid press — continue to notify task.
     */
    if (now - last_press_time < pdMS_TO_TICKS(200))
    {
        return;  /* bounce detected — exit ISR immediately */
    }

    // =================================================================
    // Update Debounce Timestamp
    // =================================================================

    /*
     * Valid press confirmed.
     * Update timestamp to protect against next bounce window.
     */
    last_press_time = now;

    // =================================================================
    // FreeRTOS Context Switch Variable
    // =================================================================

    /*
     * Required by all FreeRTOS FromISR APIs.
     *
     * Set to pdTRUE by FreeRTOS if notification woke a
     * higher-priority task than currently running.
     *
     * Passed to portYIELD_FROM_ISR() to trigger
     * immediate context switch if needed.
     */
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;

    // =================================================================
    // Send Task Notification from ISR
    // =================================================================

    /*
     * vTaskNotifyGiveFromISR():
     *
     * Increments the target task's notification value by 1.
     *
     * If task is blocked waiting for notification:
     *      Task moves to Ready state immediately.
     *
     * IMPORTANT:
     *
     * Use:
     *      vTaskNotifyGiveFromISR()
     *
     * NOT:
     *      vTaskNotifyGive()  ← not ISR-safe, will crash
     *
     * Parameters:
     *
     *      button_task_handle          → which task to notify
     *      &xHigherPriorityTaskWoken   → context switch flag
     *
     * Why direct task handle and not a shared object?
     *
     *      Task notification targets ONE specific task.
     *      No queue, no semaphore object needed.
     *      This is what makes it faster and lighter.
     */
    vTaskNotifyGiveFromISR(button_task_handle,
                           &xHigherPriorityTaskWoken);

    // =================================================================
    // Trigger Context Switch if Needed
    // =================================================================

    /*
     * If notification woke a higher-priority task,
     * yield to it immediately after ISR exits.
     *
     * Without this: response delayed by up to 1 tick.
     * With this: response is immediate.
     */
    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

// =====================================================================
// Button Processing Task
// =====================================================================

/*
 * This task:
 *
 *      Blocks waiting for notification from ISR.
 *      Wakes when ISR calls vTaskNotifyGiveFromISR().
 *      Processes button press.
 *      Returns to blocked state.
 *
 * CPU usage while blocked:
 *      Almost zero.
 *      Scheduler gives CPU to other tasks freely.
 */
void button_task(void *arg)
{
    while (1)
    {
        // =============================================================
        // Wait for Task Notification
        // =============================================================

        /*
         * ulTaskNotifyTake():
         *
         * Blocks task until notification value is non-zero.
         *
         * Parameters:
         *
         * pdTRUE:
         *      Clear notification value to 0 after receiving.
         *      Ensures next ulTaskNotifyTake() blocks again.
         *
         *      If pdFALSE:
         *          Notification value decremented by 1.
         *          Useful for counting events.
         *          Task wakes once per notification.
         *
         * portMAX_DELAY:
         *      Block forever until notification arrives.
         *
         * Returns:
         *      Notification value before it was cleared.
         *      Can be used to count how many notifications
         *      arrived while task was processing.
         *      Here we ignore the return value.
         *
         * This is the simplest and most efficient way to
         * receive a signal from an ISR in FreeRTOS.
         */
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        /*
         * Execution reaches here only after ISR notification.
         * Debounce already handled in ISR.
         * Every wake-up here is a confirmed valid button press.
         */
        printf("Button pressed!\n");
    }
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
         * pin_bit_mask:
         *      1ULL = 64-bit value.
         *      Shifted to GPIO26 position.
         *      Selects GPIO26 for configuration.
         */
        .pin_bit_mask = (1ULL << BUTTON_GPIO),

        /*
         * mode:
         *      Input — we read button state from this pin.
         */
        .mode = GPIO_MODE_INPUT,

        /*
         * pull_up_en:
         *      Internal pull-up keeps GPIO HIGH by default.
         *      Button press connects GPIO to GND → LOW.
         *      Gives clean HIGH/LOW transitions.
         */
        .pull_up_en = GPIO_PULLUP_ENABLE,

        /*
         * pull_down_en:
         *      Disabled — conflicts with pull-up if both enabled.
         */
        .pull_down_en = GPIO_PULLDOWN_DISABLE,

        /*
         * intr_type:
         *      NEGEDGE = Negative Edge = HIGH to LOW.
         *      Fires when button pressed (GPIO goes LOW).
         */
        .intr_type = GPIO_INTR_NEGEDGE
    };

    gpio_config(&io_conf);

    // =================================================================
    // Create Button Task
    // =================================================================

    /*
     * CRITICAL DIFFERENCE from other examples:
     *
     * Last parameter is &button_task_handle (NOT NULL).
     *
     * xTaskCreate() stores task handle here.
     *
     * ISR needs this handle to call vTaskNotifyGiveFromISR().
     *
     * Without handle:
     *      ISR cannot target the task.
     *      Task notification is impossible.
     *
     * In Queue/Semaphore/EventGroup examples:
     *      Last parameter is NULL (handle not needed).
     *      ISR targets shared object, not specific task.
     *
     * In Task Notification:
     *      Last parameter MUST store the handle.
     *      ISR targets the task directly.
     *
     * Task must be created BEFORE ISR is registered.
     * ISR fires immediately after gpio_isr_handler_add().
     * handle must be valid before first interrupt.
     */
    xTaskCreate(button_task,
                "button_task",
                2048,
                NULL,
                10,
                &button_task_handle);   /* <-- handle stored here */

    // =================================================================
    // Install GPIO ISR Service
    // =================================================================

    /*
     * One-time setup for GPIO interrupt infrastructure.
     * Must be called before gpio_isr_handler_add().
     */
    gpio_install_isr_service(0);

    // =================================================================
    // Attach ISR to GPIO Pin
    // =================================================================

    /*
     * From this line forward, button presses trigger ISR.
     * Task handle must already be valid at this point.
     */
    gpio_isr_handler_add(BUTTON_GPIO,
                         gpio_isr_handler,
                         NULL);

    printf("Waiting for button press...\n");
}
