#include "actuator.h"

#include "driver/gpio.h"
#include "esp_err.h"

namespace {

constexpr gpio_num_t kActuatorRightPwmPin = GPIO_NUM_1;
constexpr gpio_num_t kActuatorLeftPwmPin = GPIO_NUM_2;
constexpr gpio_num_t kActuatorRightEnablePin = GPIO_NUM_4;
constexpr gpio_num_t kActuatorLeftEnablePin = GPIO_NUM_5;
constexpr gpio_num_t kActuatorRightCurrentSensePin = GPIO_NUM_6;
constexpr gpio_num_t kActuatorLeftCurrentSensePin = GPIO_NUM_7;

}  // namespace

void actuator_init()
{
    gpio_config_t output_config{};
    output_config.pin_bit_mask =
        (1ULL << kActuatorRightPwmPin) |
        (1ULL << kActuatorLeftPwmPin) |
        (1ULL << kActuatorRightEnablePin) |
        (1ULL << kActuatorLeftEnablePin);
    output_config.mode = GPIO_MODE_OUTPUT;
    output_config.pull_up_en = GPIO_PULLUP_DISABLE;
    output_config.pull_down_en = GPIO_PULLDOWN_DISABLE;
    output_config.intr_type = GPIO_INTR_DISABLE;
    ESP_ERROR_CHECK(gpio_config(&output_config));

    ESP_ERROR_CHECK(gpio_set_level(kActuatorRightPwmPin, 0));
    ESP_ERROR_CHECK(gpio_set_level(kActuatorLeftPwmPin, 0));
    ESP_ERROR_CHECK(gpio_set_level(kActuatorRightEnablePin, 0));
    ESP_ERROR_CHECK(gpio_set_level(kActuatorLeftEnablePin, 0));
    ESP_ERROR_CHECK(gpio_set_level(kActuatorRightEnablePin, 1));
    ESP_ERROR_CHECK(gpio_set_level(kActuatorLeftEnablePin, 1));
}

void actuator_set_direction(ActuatorDirection direction)
{
    ESP_ERROR_CHECK(gpio_set_level(kActuatorRightPwmPin, 0));
    ESP_ERROR_CHECK(gpio_set_level(kActuatorLeftPwmPin, 0));

    switch (direction) {
    case ActuatorDirection::extend:
        ESP_ERROR_CHECK(gpio_set_level(kActuatorRightPwmPin, 1));
        break;
    case ActuatorDirection::retract:
        ESP_ERROR_CHECK(gpio_set_level(kActuatorLeftPwmPin, 1));
        break;
    case ActuatorDirection::stop:
        break;
    }
}
