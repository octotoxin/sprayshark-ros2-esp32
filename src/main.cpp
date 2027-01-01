#include <Arduino.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "motors.h"
#include "ros_interface.h"

void setup()
{
    motors_init();
    ros_interface_init();
}

void loop()
{
    ros_interface_spin_some();
    motors_update();
    vTaskDelay(pdMS_TO_TICKS(5));
}
