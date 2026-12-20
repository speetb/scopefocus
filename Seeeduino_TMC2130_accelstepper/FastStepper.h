// FastStepper: step generator for one stepper motor on the Seeeduino XIAO (SAMD21).
//
// - Steps are made in a timer interrupt (TC3), so serial traffic, SPI or a slow loop() never delays them.
// - Pins are switched directly through the port registers.
// - The step signal has a 50 % duty cycle, as needed for the microstep interpolation of the TMC2130.
// - No floating point math and no square roots or divisions while moving: begin() fills a table with the
//   step times of the acceleration ramp.
//
// How it works: 'level' is the number of steps needed to brake to a standstill from the current speed.
// Accelerating raises it by one per step, braking lowers it by one per step. The motor brakes as soon as the
// distance to go equals 'level', so it always comes to rest exactly on the target.
//
// TC3 can't be used for anything else. The Servo library (TC4) and tone() (TC5) still work.

#pragma once
#include <Arduino.h>

class FastStepper {
  public:
    static const uint32_t MaxRate = 10000; //Highest speed in steps/s

    // Number of steps needed to reach full speed. The ramp table needs one more entry than this.
    static constexpr uint32_t rampSteps(uint32_t speed, uint32_t acceleration){
      return (uint64_t)speed * speed / (2 * acceleration);
    }

    // speed in steps/s, acceleration in steps/s/s, ramp is a table of rampSteps(speed, acceleration) + 1 entries.
    // The enable pin is active low. With invertDir the direction pin is low when the position increases.
    void begin(uint8_t stepPin, uint8_t dirPin, uint8_t enablePin, bool invertDir,
               uint32_t speed, uint32_t acceleration, uint16_t *ramp);

    void moveTo(int32_t target);           //Start a move, or change the target of the current move
    void stop();                           //Brake to a standstill
    void setCurrentPosition(int32_t pos);  //Give the current position a new number. If the motor is moving it brakes
                                           //first, the number is then for the position where it comes to rest
    int32_t currentPosition() const { return _pos; }
    int32_t targetPosition() const { return _target; }
    int32_t restPosition() const;          //Where the motor would come to rest if stop() was called now
    bool isMoving() const { return _moving; }

    void isr();                            //Only for the TC3 interrupt

  private:
    bool plan();
    int32_t brakePosition() const;
    void writeDir();

    volatile uint32_t *_stepSet, *_stepClr, *_dirSet, *_dirClr;
    uint32_t _stepMask, _dirMask;
    uint16_t *_ramp;                       //Half step times in timer ticks: _ramp[n] is the step from level n to n + 1
    uint16_t _rampSteps;
    uint16_t _halfStep;                    //Half of the current step time in timer ticks
    volatile int32_t _pos = 0;
    volatile int32_t _target = 0;
    volatile uint16_t _level = 0;          //Steps needed to brake to a standstill, after the step that is being made
    volatile bool _forward = true;
    volatile bool _moving = false;
    volatile bool _arrived = false;        //The last step is made, only the end of its pulse remains
    bool _stepHigh = false;
};
