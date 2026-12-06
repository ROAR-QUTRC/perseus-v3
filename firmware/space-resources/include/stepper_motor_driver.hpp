#ifndef __STEPPER_MOTOR_DRIVER
#define __STEPPER_MOTOR_DRIVER

#include <Arduino.h>
#include <board_support.hpp>
#include <motor_driver.hpp>

enum class microstep : uint8_t {
  FULL = 0,
  HALF,
  QUARTER,
  EIGHTH,
  SIXTEENTH,
  THIRTY_SECOND
};

static constexpr int MOTOR_RPM = 5;

// CONFIG FOR 1.8 DEG NEMA 23: 360/1.8 = 200 STEPS / REV
static constexpr int MOTOR_STEPS = 200;
constexpr uint8_t MICROSTEPS = 32; // 32
const microstep microstep_param = microstep::THIRTY_SECOND;
const int init_STEP_FREQUENCY = (MOTOR_RPM * MICROSTEPS * MOTOR_STEPS) / 60;

constexpr uint32_t MIN_RPM = 5;
constexpr uint32_t MAX_RPM = 180;

constexpr uint32_t MIN_STEP_FREQ = (MIN_RPM * MOTOR_STEPS * MICROSTEPS) / 60;
constexpr uint32_t MAX_STEP_FREQ = (MAX_RPM * MOTOR_STEPS * MICROSTEPS) / 60;

/*
  Stepper Motor Driver adapted from MotorDriver
*/
class StepperMotorDriver : MotorDriver {
public:
  // Just call the parent constructor
  StepperMotorDriver(const bsp::pin_pair_t &pins)
      : MotorDriver::MotorDriver(pins) {}

  // Parent constructor is called, so don't need to reset mode and level
  virtual ~StepperMotorDriver() { analogWrite(_pins.first, 0); }

  void set_speed(int16_t speed);
};
#endif // __STEPPER_MOTOR_DRIVER
