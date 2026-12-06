#include <stepper_motor_driver.hpp>

void StepperMotorDriver::set_speed(int16_t speed) {
  direction current_dir = direction::STOPPED;

  if (speed > 0)
    current_dir = direction::FORWARD;
  else if (speed < 0)
    current_dir = direction::BACKWARD;

  if (current_dir == direction::STOPPED) {
    analogWrite(_pins.first, 0);
    _prev_direction = current_dir;

    printf("STEPPER STOPPED\n");
    return;
  }

  // Set direction.
  if (current_dir != _prev_direction) {
    digitalWrite(_pins.second, current_dir == direction::FORWARD ? HIGH : LOW);

    _prev_direction = current_dir;
  }

  // Convert int16 command magnitude to STEP frequency.
  const uint16_t magnitude =
      speed == std::numeric_limits<int16_t>::min() ? 32768 : std::abs(speed);

  const uint32_t step_frequency =
      map(magnitude, 0, 32768, MIN_STEP_FREQ, MAX_STEP_FREQ);

  // 50% duty-cycle square wave = continuous STEP pulses.
  analogWriteResolution(_pins.first, PWM_BITS);
  analogWriteFrequency(_pins.first, step_frequency);
  analogWrite(_pins.first, PWM_RES_HALF);

  printf("STEPPER SPEED: %ld Hz, %d RPM, DIR: %s\n", step_frequency,
         ((60 * step_frequency) / (MOTOR_STEPS * MICROSTEPS)),
         current_dir == direction::FORWARD ? "FORWARD" : "BACKWARD");
}
