#include "device.h"
#include "mpu6050.h"

#include "driver/gptimer.h"
#include "driver/uart.h"
#include "esp_attr.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include <cstdint>
#include <cstring>

Device dev;

// таймер ISR тільки ставить прапорець
volatile bool tick_flag = false;
gptimer_handle_t timer = nullptr;

// кільцевий буфер UART (байти з драйвера, розбір у циклі)
char rx_buf[128];
volatile int rx_head = 0;
volatile int rx_tail = 0;

char cmd[64];
int cmd_len = 0;

void rx_push(char c)
{
    int next = (rx_head + 1) % 128;
    if (next != rx_tail) {
        rx_buf[rx_head] = c;
        rx_head = next;
    }
}

int rx_pop(char* c)
{
    if (rx_head == rx_tail) {
        return 0;
    }
    *c = rx_buf[rx_tail];
    rx_tail = (rx_tail + 1) % 128;
    return 1;
}

bool IRAM_ATTR on_timer(gptimer_handle_t t, const gptimer_alarm_event_data_t* e, void* arg)
{
    (void)t;
    (void)e;
    (void)arg;
    tick_flag = true;
    return true;
}

void uart_print(const char* s)
{
    uart_write_bytes(UART_NUM_0, s, strlen(s));
}

void set_period_ms(unsigned ms)
{
    gptimer_stop(timer);
    gptimer_set_raw_count(timer, 0);

    gptimer_alarm_config_t alarm = {};
    alarm.reload_count = 0;
    alarm.alarm_count = ms * 1000;  // таймер 1 МГц → мкс
    alarm.flags.auto_reload_on_alarm = true;
    gptimer_set_alarm_action(timer, &alarm);
    gptimer_start(timer);
}

void init_uart()
{
    uart_config_t cfg = {};
    cfg.baud_rate = 115200;
    cfg.data_bits = UART_DATA_8_BITS;
    cfg.parity = UART_PARITY_DISABLE;
    cfg.stop_bits = UART_STOP_BITS_1;
    cfg.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    cfg.source_clk = UART_SCLK_DEFAULT;

    uart_driver_install(UART_NUM_0, 256, 256, 0, nullptr, 0);
    uart_param_config(UART_NUM_0, &cfg);
    uart_set_pin(UART_NUM_0, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
}

void init_timer(unsigned ms)
{
    gptimer_config_t cfg = {};
    cfg.clk_src = GPTIMER_CLK_SRC_DEFAULT;
    cfg.direction = GPTIMER_COUNT_UP;
    cfg.resolution_hz = 1000000;

    gptimer_new_timer(&cfg, &timer);

    gptimer_event_callbacks_t cbs = {};
    cbs.on_alarm = on_timer;
    gptimer_register_event_callbacks(timer, &cbs, nullptr);

    gptimer_alarm_config_t alarm = {};
    alarm.reload_count = 0;
    alarm.alarm_count = ms * 1000;
    alarm.flags.auto_reload_on_alarm = true;
    gptimer_set_alarm_action(timer, &alarm);

    gptimer_enable(timer);
    gptimer_start(timer);
}

extern "C" void app_main(void)
{
    device_init(&dev);
    init_uart();

    if (!mpu6050_init()) {
        uart_print("err imu init\n");
    }

    init_timer(dev.period_ms);
    uart_print("ready period=200\n");

    while (1) {
        uint8_t b;
        while (uart_read_bytes(UART_NUM_0, &b, 1, 0) > 0) {
            rx_push((char)b);
        }

        char c;
        while (rx_pop(&c)) {
            if (c == '\n' || c == '\r') {
                if (cmd_len > 0) {
                    cmd[cmd_len] = 0;
                    char reply[80];
                    if (device_command(&dev, cmd, reply)) {
                        set_period_ms(dev.period_ms);
                    }
                    uart_print(reply);
                    cmd_len = 0;
                }
            } else if (cmd_len < 63) {
                cmd[cmd_len++] = c;
            }
        }

        if (tick_flag) {
            tick_flag = false;

            unsigned t = (unsigned)(esp_timer_get_time() / 1000);
            device_tick(&dev, t);

            float ax = 0, ay = 0, az = 0;
            mpu6050_read(&ax, &ay, &az);

            char line[160];
            device_report(&dev, t, ax, ay, az, line);
            uart_print(line);
        }

        vTaskDelay(1);  // не період виміру, тільки щоб не зайняти CPU
    }
}
