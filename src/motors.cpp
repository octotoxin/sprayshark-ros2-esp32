#include "motors.h"

#include <Basicmicro.h>
#include <HardwareSerial.h>

namespace {

constexpr uint32_t kRoboClawBaudRate = 38400;
constexpr int8_t kRoboClawRxPin = 16;
constexpr int8_t kRoboClawTxPin = 17;
constexpr uint32_t kRoboClawTimeoutUs = 10000;
constexpr uint8_t kRoboClawAddress = 0x80;

HardwareSerial roboclaw_uart(2);
Basicmicro roboclaw(&roboclaw_uart, kRoboClawTimeoutUs);

}  // namespace

void motors_init()
{
    roboclaw_uart.begin(kRoboClawBaudRate, SERIAL_8N1, kRoboClawRxPin,
                        kRoboClawTxPin);
}
