#pragma once

enum class ActuatorDirection {
    stop,
    extend,
    retract,
};

void actuator_init();
void actuator_set_direction(ActuatorDirection direction);
