#ifndef __MOTOR_DRIVER
#define __MOTOR_DRIVER

#include <Arduino.h>
#include <board_support.hpp>
#include <cstdint>

static constexpr uint8_t PWM_BITS = 12;
static constexpr uint32_t PWM_DEADBAND =
    2; // 2 PWM steps of enforced deadband to reset cycle-by-cycle current
       // chopping
static constexpr uint32_t PWM_MAX = (1 << PWM_BITS) - 1 - PWM_DEADBAND; // 4095
static constexpr uint16_t PWM_RES = 1 << PWM_BITS;
static constexpr uint16_t PWM_RES_HALF = (1 << (PWM_BITS - 1));
static constexpr uint32_t PWM_FREQ = 1500; // Hz

class MotorDriver {
public:
  enum class direction { FORWARD, STOPPED, BACKWARD };
  MotorDriver(const bsp::pin_pair_t &pins) : _pins(pins) {
    pinMode(_pins.first, OUTPUT);
    pinMode(_pins.second, OUTPUT);

    digitalWrite(_pins.first, LOW);
    digitalWrite(_pins.second, LOW);
  }

  virtual ~MotorDriver() {
    digitalWrite(_pins.first, LOW);
    digitalWrite(_pins.second, LOW);
    pinMode(_pins.first, INPUT);
    pinMode(_pins.second, INPUT);
  }

  void set_speed(int16_t speed);

protected:
  direction _prev_direction = direction::STOPPED;

  const bsp::pin_pair_t _pins;
};
#endif // __MOTOR_DRIVER
