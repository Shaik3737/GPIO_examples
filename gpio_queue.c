/*
 * =====================================================================
 * ESP32 Button Interrupt Example
 * Queue + ISR Debounce
 * =====================================================================
 *
 * This example demonstrates:
 *
 * 1. GPIO input configuration
 * 2. Internal pull-up resistor usage
 * 3. GPIO interrupt handling
 * 4. ISR (Interrupt Service Routine)
 * 5. Queue usage for ISR -> Task communication
 * 6. Software debounce INSIDE ISR
 * 7. Using xTaskGetTickCountFromISR()
 * 8. Using xQueueSendFromISR()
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
 * Why Use a Queue?
 * =====================================================================
 *
 * ISR should execute very quickly.
 *
 * ISR should NOT perform heavy processing.
 *
 * Therefore:
 *
 * ISR only:
 *      - validates debounce
 *      - sends GPIO number to queue
 *
 * Button task receives from queue and performs actual processing.
 *
 * Queue vs Binary Semaphore:
 *
 * Binary Semaphore:
 *      - Only signals "something happened"
 *      - Carries no data
 *      - Best for simple wake-up signals
 *
 * Queue:
 *      - Signals "something happened"
 *      - AND carries data (e.g. which GPIO triggered)
 *      - Best when task needs to know WHAT happened
 *      - Can buffer multiple events (queue length > 1)
 *
 * Example:
 *
 *      If you have 3 buttons on GPIO 26, 27, 32:
 *
 *      All 3 share the same ISR.
 *      ISR sends GPIO number to queue.
 *      Task reads GPIO number and knows which button was pressed.
 *
 *      Binary semaphore cannot do this — it carries no data.
 *
 * =====================================================================
 * Important ISR Rule
 * =====================================================================
 *
 * Many beginners misunderstand the phrase:
 *
 *      "Keep ISR short"
 *
 * "Short" does NOT mean:
 *      - one line only
 *
 * "Short" ACTUALLY means:
 *      - no blocking
 *      - no waiting
 *      - no heavy computation
 *
 * A simple timestamp comparison is extremely fast.
 *
 * Example:
 *
 *      now - last_button_press_time
 *
 * This is just a few CPU instructions.
 *
 * Completely safe inside ISR.
 *
 * =====================================================================
 * The Rule More Precisely
 * =====================================================================
 *
 * NOT allowed in ISR:
 *
 *      - vTaskDelay()
 *      - printf()
 *      - malloc()
 *      - xSemaphoreTake() with delay
 *      - xQueueReceive() with delay
 *      - any blocking or waiting function
 *      - heavy computation
 *
 * Allowed in ISR:
 *
 *      - simple math
 *      - variable read/write
 *      - comparisons
 *      - timestamp checks
 *      - xSemaphoreGiveFromISR()
 *      - xQueueSendFromISR()
 *      - return early
 *
 * Your instinct to keep ISR short was correct.
 *
 * But avoiding even lightweight logic is unnecessary.
 *
 * Timestamp debounce inside ISR is a very common and
 * professional embedded systems technique.
 *
 * =====================================================================
 * Debounce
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
 * Without debounce:
 *
 * ISR may trigger multiple times per press.
 * Queue receives multiple events per press.
 * Task prints multiple lines per press.
 *
 * We solve this using:
 *
 *      timestamp-based software debounce INSIDE ISR
 *
 * Logic:
 *
 * If interrupts occur too quickly,
 * reject them before they even reach the queue.
 *
 * This is better than debouncing in the task because:
 *
 *      - Bounces never enter the queue
 *      - Queue stays clean
 *      - Task only wakes for valid presses
 *
 * =====================================================================
 * Why Debounce in ISR and Not Task?
 * =====================================================================
 *
 * Option A — Debounce in Task:
 *
 *      ISR fires 5 times (bounces)
 *      Queue receives 5 events
 *      Task wakes 5 times
 *      Task filters 4 as bounces, processes 1
 *
 *      Problem:
 *          Queue fills with bounce events.
 *          Task wakes unnecessarily 4 times.
 *          CPU wastes cycles on bounce processing.
 *
 * Option B — Debounce in ISR (this example):
 *
 *      ISR fires 5 times (bounces)
 *      ISR rejects 4 bounces immediately
 *      Queue receives only 1 valid event
 *      Task wakes only 1 time
 *
 *      Better:
 *          Queue stays clean.
 *          Task wakes only when needed.
 *          CPU usage is minimal.
 *
 */

#include <stdio.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

#include "driver/gpio.h"

// =====================================================================
// GPIO Number
// =====================================================================

#define BUTTON_GPIO GPIO_NUM_26

// =====================================================================
// Queue Handle
// =====================================================================

/*
 * Queue used for communication between:
 *
 *      ISR  --->  FreeRTOS Task
 *
 * ISR sends:
 *      GPIO number (uint32_t)
 *
 * Task receives:
 *      GPIO number (uint32_t)
 *
 * Why send GPIO number?
 *
 *      If multiple buttons share the same ISR,
 *      the task needs to know WHICH button was pressed.
 *
 *      ISR passes GPIO number as argument.
 *      Task reads GPIO number from queue.
 *      Task decides what to do based on GPIO number.
 *
 * Queue Length = 10:
 *
 *      Queue can hold up to 10 unprocessed events.
 *
 *      If task is slow and ISR fires rapidly,
 *      events are buffered instead of lost.
 *
 *      Binary semaphore cannot buffer — it holds only 1 signal.
 *      Queue can buffer many — this is a key advantage.
 */
static QueueHandle_t gpio_evt_queue = NULL;

// =====================================================================
// Debounce Variable
// =====================================================================

/*
 * Stores last accepted button interrupt time.
 *
 * Used to ignore bouncing interrupts inside ISR.
 *
 * Type: uint32_t
 *
 * Holds RTOS tick count at last valid interrupt.
 *
 * Initial value: 0
 *
 * Means: no button press has occurred yet.
 */
static uint32_t last_button_press_time = 0;

// =====================================================================
// GPIO Interrupt Service Routine (ISR)
// =====================================================================

/*
 * IRAM_ATTR:
 *
 * Places ISR inside internal RAM (IRAM).
 *
 * Why?
 *
 * ESP32 stores code in external flash memory by default.
 *
 * During certain flash operations (e.g. OTA update, NVS write),
 * flash memory becomes temporarily unavailable.
 *
 * If ISR is stored in flash during this time:
 *      System crashes.
 *
 * IRAM_ATTR forces ISR into internal RAM:
 *      ISR always available.
 *      System remains stable.
 *
 * Rule:
 *      Always use IRAM_ATTR for ISR functions.
 *
 * arg:
 *
 *      Contains GPIO number passed during registration.
 *
 *      We registered ISR using:
 *
 *          gpio_isr_handler_add(BUTTON_GPIO, gpio_isr_handler,
 *                               (void*)BUTTON_GPIO);
 *
 *      So arg = BUTTON_GPIO number = 26
 */
static void IRAM_ATTR gpio_isr_handler(void *arg)
{
    // =================================================================
    // Get Current RTOS Tick Count (ISR Safe Version)
    // =================================================================

    /*
     * IMPORTANT:
     *
     * Inside ISR, use:
     *
     *      xTaskGetTickCountFromISR()
     *
     * NOT:
     *
     *      xTaskGetTickCount()
     *
     * Why?
     *
     * xTaskGetTickCount() is NOT ISR-safe.
     *
     * It may read tick count while scheduler is updating it,
     * causing corrupted or incorrect values.
     *
     * xTaskGetTickCountFromISR() is ISR-safe.
     *
     * It reads tick count atomically.
     * Always gives correct value inside ISR.
     */
    uint32_t now = xTaskGetTickCountFromISR();

    // =================================================================
    // Software Debounce Check
    // =================================================================

    /*
     * Check if current interrupt occurred too soon
     * after the previous valid interrupt.
     *
     * If difference is less than 200ms:
     *      This is a bounce — ignore it.
     *      Return immediately without sending to queue.
     *
     * If difference is 200ms or more:
     *      This is a valid press — process it.
     *
     * Example:
     *
     *      Last valid press:    1000ms
     *      Current interrupt:   1050ms
     *      Difference:          50ms
     *
     *      50ms < 200ms threshold
     *
     *      Result: Bounce ignored. Return immediately.
     *
     * Example:
     *
     *      Last valid press:    1000ms
     *      Current interrupt:   1300ms
     *      Difference:          300ms
     *
     *      300ms > 200ms threshold
     *
     *      Result: Valid press. Send to queue.
     */
    if (now - last_button_press_time < pdMS_TO_TICKS(200))
    {
        /*
         * Bounce detected.
         * Return immediately.
         * Queue is NOT updated.
         * Task does NOT wake up.
         */
        return;
    }

    // =================================================================
    // Update Last Valid Press Timestamp
    // =================================================================

    /*
     * Interrupt passed debounce check.
     *
     * Update timestamp so next bounce is also rejected.
     */
    last_button_press_time = now;

    // =================================================================
    // Extract GPIO Number from Argument
    // =================================================================

    /*
     * arg was passed as (void*)BUTTON_GPIO during registration.
     *
     * Cast back to uint32_t to get GPIO number.
     *
     * Why send GPIO number to queue?
     *
     *      Multiple buttons can share one ISR.
     *      Task needs to know which button fired.
     *      GPIO number tells the task which button was pressed.
     */
    uint32_t gpio_num = (uint32_t)arg;

    // =================================================================
    // FreeRTOS Context Switch Helper Variable
    // =================================================================

    /*
     * Required by FreeRTOS ISR-safe APIs.
     *
     * After ISR gives data to queue,
     * a higher-priority task may become ready.
     *
     * xHigherPriorityTaskWoken:
     *
     *      pdFALSE = no higher-priority task woke up
     *      pdTRUE  = a higher-priority task woke up
     *
     * FreeRTOS sets this automatically inside
     * xQueueSendFromISR().
     *
     * We pass it to portYIELD_FROM_ISR() afterwards.
     */
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;

    // =================================================================
    // Send GPIO Number to Queue from ISR
    // =================================================================

    /*
     * IMPORTANT:
     *
     * Inside ISR, use:
     *
     *      xQueueSendFromISR()
     *
     * NOT:
     *
     *      xQueueSend()
     *
     * Why?
     *
     * xQueueSend() may block if queue is full.
     * Blocking inside ISR crashes the system.
     *
     * xQueueSendFromISR() never blocks.
     * If queue is full, it discards the event and returns.
     * System remains stable.
     *
     * Parameters:
     *
     *      gpio_evt_queue          → queue handle
     *      &gpio_num               → pointer to data being sent
     *      &xHigherPriorityTaskWoken → FreeRTOS context switch flag
     */
    xQueueSendFromISR(gpio_evt_queue, &gpio_num,
                      &xHigherPriorityTaskWoken);

    // =================================================================
    // Request Context Switch if Needed
    // =================================================================

    /*
     * If sending to queue woke a higher-priority task,
     * yield to that task immediately after ISR exits.
     *
     * This improves system responsiveness.
     *
     * Without this:
     *      System returns to whatever was running before ISR.
     *      Higher-priority task waits until next scheduler tick.
     *      Response is delayed by up to 1 tick (usually 1ms).
     *
     * With this:
     *      System immediately switches to higher-priority task.
     *      Response is immediate.
     *
     * Always call this at the end of ISR when using
     * FromISR FreeRTOS APIs.
     */
    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

// =====================================================================
// Button Processing Task
// =====================================================================

/*
 * This task:
 *
 *      - Blocks waiting for queue events
 *      - Wakes when ISR sends GPIO number to queue
 *      - Prints which button was pressed
 *      - Returns to blocked state
 *
 * CPU usage while blocked:
 *
 *      Almost zero.
 *      Task consumes no CPU while waiting.
 *      Scheduler gives CPU to other tasks.
 */
void button_task(void *arg)
{
    /*
     * Variable to receive GPIO number from queue.
     *
     * ISR sends:   uint32_t gpio_num
     * Task receives into: uint32_t io_num
     *
     * Must be same type as what ISR sends.
     */
    uint32_t io_num;

    while (1)
    {
        // =============================================================
        // Wait for Queue Event
        // =============================================================

        /*
         * xQueueReceive() blocks task until data arrives.
         *
         * Parameters:
         *
         *      gpio_evt_queue  → queue handle to receive from
         *      &io_num         → buffer to store received data
         *      portMAX_DELAY   → wait forever (block indefinitely)
         *
         * When ISR sends GPIO number:
         *      Task unblocks.
         *      io_num contains the GPIO number.
         *      Execution continues below.
         *
         * Returns:
         *      pdTRUE  → data received successfully
         *      pdFALSE → timeout (not possible with portMAX_DELAY)
         */
        if (xQueueReceive(gpio_evt_queue, &io_num, portMAX_DELAY))
        {
            // =========================================================
            // Process Button Press
            // =========================================================

            /*
             * io_num contains the GPIO number that triggered.
             *
             * In a multi-button system:
             *
             *      if (io_num == GPIO_NUM_26) { handle button 1 }
             *      if (io_num == GPIO_NUM_27) { handle button 2 }
             *
             * Here we have one button, so just print.
             *
             * Debounce already handled in ISR.
             * No need to debounce here again.
             * Every event in queue is a valid press.
             */
            printf("Button pressed on GPIO: %lu\n",
                   (unsigned long)io_num);
        }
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

    /*
     * gpio_config_t:
     *
     * Structure that holds all GPIO settings.
     * Passed to gpio_config() to apply settings.
     */
    gpio_config_t io_conf =
    {
        /*
         * pin_bit_mask:
         *
         * Selects which GPIO pins to configure.
         *
         * 1ULL:
         *      Unsigned long long (64-bit value)
         *      Required because ESP32 has up to 39 GPIOs
         *      64-bit mask covers all of them
         *
         * (1ULL << BUTTON_GPIO):
         *      Shifts bit 1 to position BUTTON_GPIO (26)
         *      Sets bit 26 in the 64-bit mask
         *      Tells driver: configure GPIO26
         */
        .pin_bit_mask = (1ULL << BUTTON_GPIO),

        /*
         * mode:
         *
         * GPIO_MODE_INPUT:
         *      Configure pin as input.
         *      We read from this pin.
         *      We do not write to it.
         */
        .mode = GPIO_MODE_INPUT,

        /*
         * pull_up_en:
         *
         * GPIO_PULLUP_ENABLE:
         *      Enable internal pull-up resistor.
         *
         * Why?
         *
         * Button connects GPIO26 to GND.
         *
         * Without pull-up:
         *      GPIO floats when button is NOT pressed.
         *      Reads random values (noise).
         *      ISR triggers randomly.
         *
         * With pull-up:
         *      GPIO = HIGH when button is NOT pressed. (stable)
         *      GPIO = LOW  when button IS pressed.     (stable)
         *      ISR triggers only on real press.
         */
        .pull_up_en = GPIO_PULLUP_ENABLE,

        /*
         * pull_down_en:
         *
         * GPIO_PULLDOWN_DISABLE:
         *      Internal pull-down resistor disabled.
         *
         * We are using pull-up, not pull-down.
         * Both cannot be active at the same time.
         */
        .pull_down_en = GPIO_PULLDOWN_DISABLE,

        /*
         * intr_type:
         *
         * GPIO_INTR_NEGEDGE:
         *      Trigger interrupt on Negative Edge.
         *      Negative Edge = HIGH to LOW transition.
         *
         * Why NEGEDGE?
         *
         * Button NOT pressed: GPIO = HIGH (pull-up holds it HIGH)
         * Button pressed:     GPIO = LOW  (button connects to GND)
         *
         * Transition:
         *      HIGH -> LOW
         *      Negative Edge
         *
         * Therefore: GPIO_INTR_NEGEDGE
         *
         * Other options (not used here):
         *
         *      GPIO_INTR_POSEDGE  = LOW  -> HIGH (button release)
         *      GPIO_INTR_ANYEDGE  = both press and release
         *      GPIO_INTR_LOW_LEVEL = trigger while LOW (continuous)
         */
        .intr_type = GPIO_INTR_NEGEDGE
    };

    /*
     * Apply GPIO configuration.
     *
     * Passes structure to ESP-IDF GPIO driver.
     * Driver configures hardware registers accordingly.
     */
    gpio_config(&io_conf);

    // =================================================================
    // Create Queue
    // =================================================================

    /*
     * xQueueCreate():
     *
     * Creates a FreeRTOS queue.
     *
     * Parameters:
     *
     *      10              → queue length (holds 10 items max)
     *      sizeof(uint32_t) → size of each item in bytes
     *
     * Queue length = 10:
     *
     *      If ISR sends 10 events before task processes any,
     *      all 10 are buffered in queue.
     *
     *      If ISR sends 11th event before task processes any,
     *      11th event is dropped (queue full).
     *
     *      In practice, task processes events fast enough
     *      that queue never fills up.
     *
     * sizeof(uint32_t):
     *
     *      Each queue item is a uint32_t (GPIO number).
     *      FreeRTOS copies exactly this many bytes
     *      when sending and receiving.
     *
     * Returns:
     *      QueueHandle_t → handle to created queue
     *      NULL          → creation failed (not enough memory)
     *
     * IMPORTANT:
     *      Create queue BEFORE creating tasks and ISR.
     *      ISR and task need queue handle to be valid.
     */
    gpio_evt_queue = xQueueCreate(10, sizeof(uint32_t));

    // =================================================================
    // Create Button Task
    // =================================================================

    /*
     * xTaskCreate():
     *
     * Creates a FreeRTOS task.
     *
     * Parameters:
     *
     *      button_task     → task function
     *      "button_task"   → task name (for debugging)
     *      2048            → stack size in bytes
     *      NULL            → task parameters (none needed)
     *      10              → task priority (higher = more urgent)
     *      NULL            → task handle (not needed here)
     *
     * Stack size = 2048:
     *
     *      Memory reserved for this task's local variables,
     *      function call frames, and return addresses.
     *
     *      printf() uses significant stack space.
     *      2048 bytes is sufficient for this simple task.
     *
     *      If stack is too small: stack overflow crash.
     *      If stack is too large: wasted RAM.
     *
     * Priority = 10:
     *
     *      Higher number = higher priority.
     *      Button response is important, so priority is high.
     *      Scheduler runs this task before lower-priority tasks.
     *
     * IMPORTANT:
     *      Create task AFTER creating queue.
     *      Task immediately starts and waits on queue.
     *      Queue must exist before task starts.
     */
    xTaskCreate(button_task, "button_task", 2048, NULL, 10, NULL);

    // =================================================================
    // Install GPIO ISR Service
    // =================================================================

    /*
     * gpio_install_isr_service():
     *
     * Installs the GPIO interrupt service infrastructure.
     *
     * Must be called ONCE before attaching any ISR handlers.
     *
     * Parameter:
     *
     *      0 → default flags (sufficient for most use cases)
     *
     * What it does internally:
     *
     *      Allocates interrupt handler for GPIO peripheral.
     *      Sets up routing so individual GPIO ISRs can be registered.
     *
     * IMPORTANT:
     *      Call AFTER creating queue and task.
     *      Interrupts may fire immediately after next step.
     *      Queue and task must be ready before interrupts start.
     */
    gpio_install_isr_service(0);

    // =================================================================
    // Attach ISR Handler to GPIO
    // =================================================================

    /*
     * gpio_isr_handler_add():
     *
     * Registers ISR function for a specific GPIO pin.
     *
     * Parameters:
     *
     *      BUTTON_GPIO         → GPIO pin to monitor (GPIO26)
     *      gpio_isr_handler    → ISR function to call
     *      (void*)BUTTON_GPIO  → argument passed to ISR
     *
     * (void*)BUTTON_GPIO:
     *
     *      Casts GPIO number to void pointer.
     *      ISR receives this as its arg parameter.
     *      ISR casts back: uint32_t gpio_num = (uint32_t)arg;
     *
     *      This allows single ISR function to handle
     *      multiple GPIO pins — arg tells ISR which pin fired.
     *
     * After this line:
     *
     *      GPIO26 interrupt is LIVE.
     *      Any button press immediately triggers gpio_isr_handler().
     *
     * This is why queue and task must be created first.
     */
    gpio_isr_handler_add(BUTTON_GPIO, gpio_isr_handler,
                         (void *)BUTTON_GPIO);

    printf("Waiting for button press...\n");
}
