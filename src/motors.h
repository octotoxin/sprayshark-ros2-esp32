#pragma once

void motors_init();
bool motors_set_drive_command(float speed_mps, float acceleration_mps2,
                               float jerk_mps3);
void motors_update();
