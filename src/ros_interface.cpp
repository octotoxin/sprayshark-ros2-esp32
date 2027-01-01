#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>

#include "esp_log.h"
#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include <micro_ros_platformio.h>
#include <ackermann_msgs/msg/ackermann_drive_stamped.h>
#include <rcl/rcl.h>
#include <rclc/executor.h>
#include <rclc/rclc.h>
#include <rmw_microros/custom_transport.h>
#include <rmw_microros/ping.h>
#include <std_msgs/msg/int32.h>
#include <uxr/client/profile/transport/custom/custom_transport.h>

#include "motors.h"

namespace {

constexpr uart_port_t kAgentUart = UART_NUM_0;
constexpr int kAgentBaudRate = 115200;
constexpr gpio_num_t kAgentTxPin = GPIO_NUM_43;
constexpr gpio_num_t kAgentRxPin = GPIO_NUM_44;
constexpr uint32_t kHeartbeatPeriodMs = 500;
constexpr char kLogTag[] = "ros_interface";

rcl_allocator_t allocator;
rclc_support_t support;
rcl_node_t node;
rcl_subscription_t drive_subscription;
rcl_publisher_t publisher;
rcl_timer_t timer;
rclc_executor_t executor;
ackermann_msgs__msg__AckermannDriveStamped drive_message;
std_msgs__msg__Int32 heartbeat_message;

void check_rcl(rcl_ret_t result)
{
    if (result != RCL_RET_OK) {
        abort();
    }
}

bool transport_open(uxrCustomTransport *)
{
    return true;
}

bool transport_close(uxrCustomTransport *)
{
    return true;
}

void drive_subscription_callback(const void *message)
{
    const auto *drive =
        static_cast<const ackermann_msgs__msg__AckermannDriveStamped *>(message);
    if (!motors_set_drive_command(drive->drive.speed,
                                  drive->drive.acceleration,
                                  drive->drive.jerk)) {
        ESP_LOGE(kLogTag, "Rejected invalid /drive speed, acceleration, or jerk");
        motors_set_drive_command(0.0F, 0.0F, 0.0F);
    }
}

size_t transport_write(uxrCustomTransport *, const uint8_t *buffer,
                       size_t length, uint8_t *error)
{
    if (error != nullptr) {
        *error = 0;
    }
    const int written = uart_write_bytes(kAgentUart, buffer, length);
    if (written < 0) {
        if (error != nullptr) {
            *error = 1;
        }
        return 0;
    }
    return static_cast<size_t>(written);
}

size_t transport_read(uxrCustomTransport *, uint8_t *buffer, size_t length,
                      int timeout_ms, uint8_t *error)
{
    if (error != nullptr) {
        *error = 0;
    }
    const TickType_t timeout = timeout_ms < 0
                                   ? portMAX_DELAY
                                   : pdMS_TO_TICKS(timeout_ms);
    const int received = uart_read_bytes(kAgentUart, buffer, length, timeout);
    if (received < 0) {
        if (error != nullptr) {
            *error = 1;
        }
        return 0;
    }
    return static_cast<size_t>(received);
}

void heartbeat_timer_callback(rcl_timer_t *timer_handle, int64_t)
{
    if (timer_handle != nullptr) {
        check_rcl(rcl_publish(&publisher, &heartbeat_message, nullptr));
        heartbeat_message.data =
            heartbeat_message.data == INT32_MAX ? 0 : heartbeat_message.data + 1;
    }
}

void configure_agent_uart()
{
    uart_config_t config{};
    config.baud_rate = kAgentBaudRate;
    config.data_bits = UART_DATA_8_BITS;
    config.parity = UART_PARITY_DISABLE;
    config.stop_bits = UART_STOP_BITS_1;
    config.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    config.source_clk = UART_SCLK_APB;

    ESP_ERROR_CHECK(uart_driver_install(kAgentUart, 4096, 0, 0, nullptr, 0));
    ESP_ERROR_CHECK(uart_param_config(kAgentUart, &config));
    ESP_ERROR_CHECK(uart_set_pin(kAgentUart, kAgentTxPin, kAgentRxPin,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
}

void configure_micro_ros()
{
    if (rmw_uros_set_custom_transport(
            MICROROS_TRANSPORTS_FRAMING_MODE, nullptr, transport_open,
            transport_close, transport_write, transport_read) != RMW_RET_OK) {
        abort();
    }
    while (rmw_uros_ping_agent(100, 1) != RMW_RET_OK) {
        vTaskDelay(pdMS_TO_TICKS(500));
    }

    allocator = rcl_get_default_allocator();
    check_rcl(rclc_support_init(&support, 0, nullptr, &allocator));
    check_rcl(rclc_node_init_default(&node, "esp32s3_heartbeat", "", &support));
    if (!ackermann_msgs__msg__AckermannDriveStamped__init(&drive_message)) {
        abort();
    }
    check_rcl(rclc_subscription_init_default(
        &drive_subscription, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(ackermann_msgs, msg, AckermannDriveStamped),
        "/drive"));
    check_rcl(rclc_publisher_init_default(
        &publisher, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32),
        "/heartbeat"));
    check_rcl(rclc_timer_init_default(
        &timer, &support, RCL_MS_TO_NS(kHeartbeatPeriodMs),
        heartbeat_timer_callback));
    check_rcl(rclc_executor_init(&executor, &support.context, 2, &allocator));
    check_rcl(rclc_executor_add_subscription(
        &executor, &drive_subscription, &drive_message,
        drive_subscription_callback, ON_NEW_DATA));
    check_rcl(rclc_executor_add_timer(&executor, &timer));
}

}  // namespace

void ros_interface_init()
{
    configure_agent_uart();
    configure_micro_ros();
}

void ros_interface_spin_some()
{
    check_rcl(rclc_executor_spin_some(&executor, RCL_MS_TO_NS(5)));
}
