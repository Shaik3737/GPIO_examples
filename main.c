#include<stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"

#define BUTTON_PIN GPIO_NUM_0
#define LED_PIN GPIO_NUM_2
#define LONG_PRESS_MS 800
#define DEBOUNCE_MS 50

#define SHORT_PRESS_BIT (1 << 0)
#define LONG_PRESS_BIT  (1 << 1)

TaskHandle_t button_task_handle = NULL;
TaskHandle_t led_task_handle = NULL;

typedef enum{
    OFF = 0,
    SINGLE_BLINK,
    DOUBLE_BLINK,
    TRIPLE_BLINK,
}led_state_t;

volatile TickType_t press_time = 0;
volatile TickType_t last_isr_time = 0;

void IRAM_ATTR button_isr_handler(void* arg)
{
    TickType_t now = xTaskGetTickCountFromISR();
    if (now - last_isr_time < pdMS_TO_TICKS(DEBOUNCE_MS))
    {
        return;
    }
    last_isr_time = now;

    int level = gpio_get_level(BUTTON_PIN); // active-low: 0 = pressed, 1 = released
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;

    if (level == 0)
    {
        // falling edge -> press started, just record the timestamp
        press_time = now;
    }
    else
    {
        // rising edge -> button released, decide what kind of press it was
        TickType_t held = now - press_time;
        uint32_t bit = (held >= pdMS_TO_TICKS(LONG_PRESS_MS)) ? LONG_PRESS_BIT : SHORT_PRESS_BIT;
        xTaskNotifyFromISR(button_task_handle, bit, eSetBits, &xHigherPriorityTaskWoken);
    }
    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

void button_task(void* pvParameter)
{
    led_state_t led_state = OFF;
    uint8_t button_press_count = 0;
    uint32_t notif_value;

    while(1)
    {
        BaseType_t got = xTaskNotifyWait(0, ULONG_MAX, &notif_value, pdMS_TO_TICKS(500));

        if (got == pdTRUE && (notif_value & LONG_PRESS_BIT))
        {
            // long press overrides any in-progress click counting
            button_press_count = 0;
            xTaskNotify(led_task_handle, (uint32_t)OFF, eSetValueWithOverwrite);
            continue;
        }

        if (got == pdTRUE && (notif_value & SHORT_PRESS_BIT))
        {
            button_press_count++;
            continue; // stay in the 500ms window, waiting for more clicks
        }

        // got == pdFALSE -> 500ms passed with no new click, finalize the count
        if (button_press_count == 1) led_state = SINGLE_BLINK;
        else if (button_press_count == 2) led_state = DOUBLE_BLINK;
        else if (button_press_count >= 3) led_state = TRIPLE_BLINK;

        if (button_press_count > 0)
        {
            xTaskNotify(led_task_handle, (uint32_t)led_state, eSetValueWithOverwrite);
        }
        button_press_count = 0;
    }
}

// led_task stays exactly as you had it — no changes needed there
void led_task(void* pvParameter)
{
    uint32_t state;
    led_state_t current_state = OFF;
    while(1)
    {
        switch(current_state)
        {
            case OFF:
                gpio_set_level(LED_PIN, 0);
                if(xTaskNotifyWait(0, UINT32_MAX, &state, pdMS_TO_TICKS(100)) == pdTRUE)
                {
                    current_state = (led_state_t)state;
                }
                break;
            case SINGLE_BLINK:
                {
                    gpio_set_level(LED_PIN, 1);
                    if(xTaskNotifyWait(0, UINT32_MAX, &state, pdMS_TO_TICKS(1000)) == pdTRUE)
                    {
                        current_state = (led_state_t)state;
                        gpio_set_level(LED_PIN, 0);
                        break;
                    }
                    gpio_set_level(LED_PIN, 0);
                    if(xTaskNotifyWait(0, UINT32_MAX, &state, pdMS_TO_TICKS(1000)) == pdTRUE)
                    {
                        current_state = (led_state_t)state;
                    }
                    break;
                }
               
            case DOUBLE_BLINK:
                {
                    gpio_set_level(LED_PIN, 1);
                    if(xTaskNotifyWait(0, UINT32_MAX, &state, pdMS_TO_TICKS(300)) == pdTRUE)
                    {
                        current_state = (led_state_t)state;
                        gpio_set_level(LED_PIN, 0);
                        break;
                    }
                    gpio_set_level(LED_PIN, 0);
                    if(xTaskNotifyWait(0, UINT32_MAX, &state, pdMS_TO_TICKS(300)) == pdTRUE)
                    {
                        current_state = (led_state_t)state;
                    }
                    gpio_set_level(LED_PIN, 1);
                    if(xTaskNotifyWait(0, UINT32_MAX, &state, pdMS_TO_TICKS(300)) == pdTRUE)
                    {
                        current_state = (led_state_t)state;
                        gpio_set_level(LED_PIN, 0);
                        break;
                    }
                    gpio_set_level(LED_PIN, 0);
                    if(xTaskNotifyWait(0, UINT32_MAX, &state, pdMS_TO_TICKS(1000)) == pdTRUE)
                    {
                        current_state = (led_state_t)state;
                    }
                    break;
                }
            case TRIPLE_BLINK:
                {
                   gpio_set_level(LED_PIN, 1);
                    if(xTaskNotifyWait(0, UINT32_MAX, &state, pdMS_TO_TICKS(300)) == pdTRUE)
                    {
                        current_state = (led_state_t)state;
                        gpio_set_level(LED_PIN, 0);
                        break;
                    }
                    gpio_set_level(LED_PIN, 0);
                    if(xTaskNotifyWait(0, UINT32_MAX, &state, pdMS_TO_TICKS(300)) == pdTRUE)
                    {
                        current_state = (led_state_t)state;
                    }
                    gpio_set_level(LED_PIN, 1);
                    if(xTaskNotifyWait(0, UINT32_MAX, &state, pdMS_TO_TICKS(300)) == pdTRUE)
                    {
                        current_state = (led_state_t)state;
                        gpio_set_level(LED_PIN, 0);
                        break;
                    }
                    gpio_set_level(LED_PIN, 0);
                    if(xTaskNotifyWait(0, UINT32_MAX, &state, pdMS_TO_TICKS(300)) == pdTRUE)
                    {
                        current_state = (led_state_t)state;
                    }
                    gpio_set_level(LED_PIN, 1);
                    if(xTaskNotifyWait(0, UINT32_MAX, &state, pdMS_TO_TICKS(300)) == pdTRUE)
                    {
                        current_state = (led_state_t)state;
                        gpio_set_level(LED_PIN, 0);
                        break;
                    }
                    gpio_set_level(LED_PIN, 0);
                    if(xTaskNotifyWait(0, UINT32_MAX, &state, pdMS_TO_TICKS(1000)) == pdTRUE)
                    {
                        current_state = (led_state_t)state;
                    }
                    break;
                }
                
        }
    }
}
void app_main(void)
{
    printf("Hello World!\n");
    gpio_config_t led_conf ={
        .pin_bit_mask = (1ULL << LED_PIN),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    gpio_config(&led_conf);
    gpio_config_t button_conf ={
        .pin_bit_mask = (1ULL << BUTTON_PIN),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_ANYEDGE
    };
    gpio_config(&button_conf);
    xTaskCreate(button_task, "button_task", 2048, NULL, 10, &button_task_handle);
    xTaskCreate(led_task, "led_task", 2048, NULL, 10, &led_task_handle);
    gpio_install_isr_service(0);
    gpio_isr_handler_add(BUTTON_PIN, button_isr_handler, NULL);
    
}