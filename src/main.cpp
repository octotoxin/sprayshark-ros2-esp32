#include <Arduino.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "actuator.h"
#include "motors.h"
#include "ros_interface.h"

void setup()
{
    actuator_init();
    motors_init();
    ros_interface_init();
}

void loop()
{
    ros_interface_spin_some();
    vTaskDelay(pdMS_TO_TICKS(10));
}
