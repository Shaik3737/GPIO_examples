/*
 * =====================================================================
 * ESP32 Button Interrupt Example
 * Event Groups + ISR Debounce
 * =====================================================================
 *
 * This example demonstrates:
 *
 * 1. GPIO input configuration
 * 2. Internal pull-up resistor usage
 * 3. GPIO interrupt handling
 * 4. ISR (Interrupt Service Routine)
 * 5. Event Group usage for ISR -> Task communication
 * 6. Software debounce INSIDE ISR
 * 7. Using xTaskGetTickCountFromISR()
 * 8. Using xEventGroupSetBitsFromISR()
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
 * What is an Event Group?
 * =====================================================================
 *
 * An Event Group is a set of bits (flags) managed by FreeRTOS.
 *
 * Think of it as a register of events:
 *
 *      Bit 0 = Button Pressed
 *      Bit 1 = WiFi Connected
 *      Bit 2 = Sensor Data Ready
 *      Bit 3 = UART Transmit Complete
 *      ...up to 24 bits available
 *
 * Any task or ISR can SET a bit.
 * Any task can WAIT for one or more bits.
 *
 * =====================================================================
 * Why Use Event Groups?
 * =====================================================================
 *
 * Event Groups shine when:
 *
 * 1. Multiple events need to be tracked simultaneously
 *
 *      Example:
 *          System must wait until WiFi AND sensor are both ready.
 *          xEventGroupWaitBits() can wait for BOTH bits at once.
 *
 * 2. Multiple tasks wait for the same event
 *
 *      Example:
 *          Both display_task and logger_task wait for sensor data.
 *          One event bit wakes BOTH tasks simultaneously.
 *          Queue or semaphore can only wake ONE task per signal.
 *
 * 3. Events need to be tracked without data transfer
 *
 *      Event groups carry no data — only signals.
 *      If data transfer is needed, use Queue instead.
 *
 * =====================================================================
 * Event Groups vs Other IPC Mechanisms
 * =====================================================================
 *
 * Queue:
 *      Transfers data between tasks.
 *      One sender, one receiver per item.
 *      Buffers multiple items.
 *      Best when: data must be passed alongside signal.
 *
 * Binary Semaphore:
 *      Simple wake-up signal.
 *      One sender, one receiver.
 *      No data transfer.
 *      Best when: one task signals one other task.
 *
 * Event Groups:
 *      Multiple event flags in one object.
 *      One sender can wake multiple tasks.
 *      Can wait for ANY bit or ALL bits.
 *      No data transfer.
 *      Best when: multiple events, multiple waiters.
 *
 * Task Notification:
 *      Fastest and lightest mechanism.
 *      One sender, one specific task.
 *      Small value can be passed.
 *      Best when: simple one-to-one signaling.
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
 *      - xSemaphoreTake() with delay
 *      - xQueueReceive() with delay
 *      - any blocking or waiting function
 *
 * Allowed in ISR:
 *
 *      - simple math and comparisons
 *      - variable read/write
 *      - timestamp checks
 *      - xEventGroupSetBitsFromISR()
 *      - xSemaphoreGiveFromISR()
 *      - xQueueSendFromISR()
 *      - vTaskNotifyGiveFromISR()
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
 *      Event bit set 5 times
 *      Task wakes 5 times
 *      Task filters 4, processes 1
 *
 *      Problem:
 *          Unnecessary task wake-ups.
 *          CPU wastes cycles processing bounces.
 *
 * Option B — Debounce in ISR (this example):
 *
 *      ISR fires 5 times (bounces)
 *      ISR rejects 4 bounces immediately
 *      Event bit set only 1 time
 *      Task wakes only 1 time
 *
 *      Better:
 *          Event group stays clean.
 *          Task wakes only for valid presses.
 *          Efficient CPU usage.
 *
 * =====================================================================
 * Bug Fixed in This Version
 * =====================================================================
 *
 * Original code had debounce check INSIDE the task.
 *
 * Problem:
 *
 *      Event group does not buffer multiple set operations.
 *      If bit is already set and ISR sets it again,
 *      it remains set — no additional wake-up occurs.
 *
 *      BUT if task clears the bit and bounces arrive
 *      within the debounce window, the task still wakes
 *      unnecessarily for each new bit set.
 *
 * Fix:
 *
 *      Debounce moved entirely into ISR using timestamp.
 *      Bounces are rejected before event bit is ever set.
 *      Task only wakes for confirmed valid presses.
 *
 */

#include <stdio.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"

#include "driver/gpio.h"

// =====================================================================
// GPIO Number
// =====================================================================

#define BUTTON_GPIO GPIO_NUM_26

// =====================================================================
// Event Group Bit Definitions
// =====================================================================

/*
 * BIT0 represents the button press event.
 *
 * BIT0 = (1 << 0) = 0x01
 *
 * Binary representation:
 *
 *      Bit7 Bit6 Bit5 Bit4 Bit3 Bit2 Bit1 Bit0
 *        0    0    0    0    0    0    0    1
 *
 * Using BIT0 macro from FreeRTOS is cleaner than writing (1 << 0).
 *
 * In a larger system you would define more bits:
 *
 *      #define BUTTON_PRESS_BIT    BIT0
 *      #define WIFI_CONNECTED_BIT  BIT1
 *      #define SENSOR_READY_BIT    BIT2
 */
#define BUTTON_PRESS_BIT    BIT0

// =====================================================================
// Event Group Handle
// =====================================================================

/*
 * EventGroupHandle_t:
 *
 * Handle to the created event group object.
 *
 * ISR uses this to set bits.
 * Task uses this to wait for bits.
 *
 * Must be created before ISR or task uses it.
 */
static EventGroupHandle_t button_event_group;

// =====================================================================
// Debounce Variable
// =====================================================================

/*
 * Stores tick count of last accepted button interrupt.
 *
 * Compared against current tick count in ISR.
 *
 * If difference is less than debounce threshold:
 *      Interrupt is a bounce — ignored.
 *
 * If difference is greater than debounce threshold:
 *      Interrupt is valid — event bit is set.
 *
 * volatile:
 *
 *      Tells compiler this variable can change
 *      unexpectedly (e.g. from ISR context).
 *      Prevents compiler from caching it in a register.
 *      Ensures every read goes to actual memory.
 */
static volatile uint32_t last_press_time = 0;

// =====================================================================
// GPIO Interrupt Service Routine (ISR)
// =====================================================================

/*
 * IRAM_ATTR:
 *
 * Forces this function into internal RAM (IRAM).
 *
 * Why?
 *
 * ESP32 stores code in external SPI flash by default.
 *
 * During flash operations (NVS write, OTA update):
 *      Flash becomes temporarily unavailable.
 *      Code stored in flash cannot execute.
 *
 * ISR stored in flash during this time = system crash.
 *
 * IRAM_ATTR stores ISR in internal RAM:
 *      Always accessible.
 *      Never affected by flash operations.
 *
 * Rule:
 *      Always mark ISR functions with IRAM_ATTR.
 */
static void IRAM_ATTR gpio_isr_handler(void *arg)
{
    // =================================================================
    // Get Current Tick Count (ISR-Safe Version)
    // =================================================================

    /*
     * Inside ISR always use:
     *
     *      xTaskGetTickCountFromISR()
     *
     * NOT:
     *
     *      xTaskGetTickCount()
     *
     * Why?
     *
     * xTaskGetTickCount() is not ISR-safe.
     * May read corrupted value if scheduler is mid-update.
     *
     * xTaskGetTickCountFromISR() reads atomically.
     * Always returns correct value from ISR context.
     */
    uint32_t now = xTaskGetTickCountFromISR();

    // =================================================================
    // Software Debounce Check
    // =================================================================

    /*
     * Reject bounces before setting event bit.
     *
     * If interrupt arrives within 200ms of last valid press:
     *      This is electrical bouncing.
     *      Return immediately.
     *      Event bit is NOT set.
     *      Task does NOT wake up.
     *
     * 200ms debounce window:
     *      Chosen to be longer than typical bounce duration.
     *      Most mechanical buttons settle within 5-20ms.
     *      200ms provides a safe margin.
     */
    if (now - last_press_time < pdMS_TO_TICKS(200))
    {
        return;  /* bounce — ignore completely */
    }

    // =================================================================
    // Update Debounce Timestamp
    // =================================================================

    /*
     * Valid interrupt confirmed.
     * Store current time so next bounce is also rejected.
     */
    last_press_time = now;

    // =================================================================
    // FreeRTOS Context Switch Variable
    // =================================================================

    /*
     * Required parameter for all FromISR FreeRTOS APIs.
     *
     * xEventGroupSetBitsFromISR() may wake a task that
     * is waiting for this event bit.
     *
     * If that task has higher priority than current running task:
     *      xHigherPriorityTaskWoken is set to pdTRUE.
     *
     * We then pass it to portYIELD_FROM_ISR() to trigger
     * immediate context switch to that higher-priority task.
     *
     * Always initialize to pdFALSE before use.
     */
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;

    // =================================================================
    // Set Event Bit from ISR
    // =================================================================

    /*
     * IMPORTANT:
     *
     * Inside ISR always use:
     *
     *      xEventGroupSetBitsFromISR()
     *
     * NOT:
     *
     *      xEventGroupSetBits()
     *
     * Why?
     *
     * xEventGroupSetBits() is not ISR-safe.
     * It may internally call non-ISR-safe scheduler functions.
     *
     * xEventGroupSetBitsFromISR() is ISR-safe.
     * It posts a command to the timer daemon task queue
     * instead of directly modifying the event group.
     *
     * This is why timers.h must be included and
     * configUSE_TIMERS must be enabled in FreeRTOSConfig.h
     * for event groups to work from ISR.
     *
     * Parameters:
     *
     *      button_event_group          → event group handle
     *      BUTTON_PRESS_BIT            → which bit to set
     *      &xHigherPriorityTaskWoken   → context switch flag
     */
    xEventGroupSetBitsFromISR(button_event_group,
                              BUTTON_PRESS_BIT,
                              &xHigherPriorityTaskWoken);

    // =================================================================
    // Request Context Switch if Needed
    // =================================================================

    /*
     * If setting the event bit woke a higher-priority task,
     * yield immediately to that task after ISR exits.
     *
     * Without this:
     *      System returns to interrupted task.
     *      Higher-priority task waits until next tick.
     *      Response delayed by up to 1ms.
     *
     * With this:
     *      System immediately switches to higher-priority task.
     *      Button response is instant.
     *
     * Always call at end of ISR when using FromISR APIs.
     */
    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

// =====================================================================
// Button Processing Task
// =====================================================================

/*
 * This task:
 *
 *      Blocks waiting for BUTTON_PRESS_BIT to be set.
 *      Wakes when ISR sets the bit.
 *      Processes the button press.
 *      Clears the bit automatically (pdTRUE parameter).
 *      Returns to blocked state.
 *
 * CPU usage while blocked:
 *      Almost zero.
 *      Scheduler gives CPU to other tasks.
 */
void button_task(void *arg)
{
    while (1)
    {
        // =============================================================
        // Wait for Button Press Event Bit
        // =============================================================

        /*
         * xEventGroupWaitBits():
         *
         * Blocks task until specified bits are set.
         *
         * Parameters:
         *
         * button_event_group:
         *      Handle of event group to monitor.
         *
         * BUTTON_PRESS_BIT:
         *      Which bit(s) to wait for.
         *      Task unblocks when this bit is set.
         *
         * pdTRUE:
         *      Clear bits automatically on exit.
         *      After task wakes, BUTTON_PRESS_BIT is cleared.
         *      Ready for next press.
         *      If pdFALSE: bit remains set, must clear manually.
         *
         * pdFALSE:
         *      Wait for ANY of the specified bits.
         *      If pdTRUE: wait for ALL specified bits.
         *      Here we only have one bit, so pdFALSE is correct.
         *
         * portMAX_DELAY:
         *      Wait forever.
         *      Task stays blocked until bit is set.
         *
         * Returns:
         *      Value of event bits at time of wakeup.
         *      Can be used to check WHICH bit woke the task
         *      when waiting for multiple bits.
         */
        xEventGroupWaitBits(button_event_group,
                            BUTTON_PRESS_BIT,
                            pdTRUE,
                            pdFALSE,
                            portMAX_DELAY);

        /*
         * Execution reaches here only when BUTTON_PRESS_BIT is set.
         * Debounce already handled in ISR.
         * Every wake-up here is a confirmed valid press.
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
         *      64-bit mask selecting GPIO26.
         *      1ULL ensures 64-bit shift for ESP32's GPIO range.
         */
        .pin_bit_mask = (1ULL << BUTTON_GPIO),

        /*
         * mode:
         *      GPIO_MODE_INPUT — we read from this pin.
         */
        .mode = GPIO_MODE_INPUT,

        /*
         * pull_up_en:
         *      Enables internal pull-up resistor.
         *      GPIO = HIGH when button not pressed (stable).
         *      GPIO = LOW  when button pressed (stable).
         */
        .pull_up_en = GPIO_PULLUP_ENABLE,

        /*
         * pull_down_en:
         *      Disabled — we use pull-up, not pull-down.
         */
        .pull_down_en = GPIO_PULLDOWN_DISABLE,

        /*
         * intr_type:
         *      GPIO_INTR_NEGEDGE — trigger on HIGH to LOW.
         *      Button press pulls GPIO LOW through GND.
         */
        .intr_type = GPIO_INTR_NEGEDGE
    };

    gpio_config(&io_conf);

    // =================================================================
    // Create Event Group
    // =================================================================

    /*
     * xEventGroupCreate():
     *
     * Allocates and initializes a new event group.
     *
     * All bits start as 0 (no events pending).
     *
     * Returns:
     *      EventGroupHandle_t → handle to use in all future calls.
     *      NULL               → creation failed (out of memory).
     *
     * IMPORTANT:
     *      Create event group BEFORE creating task and ISR.
     *      Both task and ISR need handle to be valid.
     */
    button_event_group = xEventGroupCreate();

    // =================================================================
    // Create Button Task
    // =================================================================

    /*
     * Task immediately starts and blocks on xEventGroupWaitBits().
     * Event group must exist before task starts.
     *
     * Priority = 10:
     *      High priority ensures button response is immediate.
     *      When ISR sets event bit, this task preempts
     *      any lower-priority tasks instantly.
     */
    xTaskCreate(button_task,
                "button_task",
                2048,
                NULL,
                10,
                NULL);

    // =================================================================
    // Install GPIO ISR Service
    // =================================================================

    /*
     * Must be called once before registering any GPIO ISR.
     * Sets up internal ESP-IDF GPIO interrupt infrastructure.
     * Parameter 0 = default flags.
     */
    gpio_install_isr_service(0);

    // =================================================================
    // Attach ISR to GPIO Pin
    // =================================================================

    /*
     * From this point forward:
     *      Any button press immediately triggers gpio_isr_handler().
     *
     * This is why all resources (event group, task) must be
     * created before this line.
     */
    gpio_isr_handler_add(BUTTON_GPIO,
                         gpio_isr_handler,
                         NULL);

    printf("Waiting for button press...\n");
}
