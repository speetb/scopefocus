#include "FastStepper.h"

static const uint32_t TimerRate = 48000000 / 16; //Timer ticks per second
static FastStepper *instance = nullptr;

static inline void timerSync(){
  while (TC3->COUNT16.STATUS.bit.SYNCBUSY);
}

static inline void timerPeriod(uint16_t ticks){
  timerSync();
  TC3->COUNT16.CC[0].reg = ticks - 1;
}

static uint32_t squareRoot(uint64_t x){
  uint64_t root = 0;
  uint64_t bit = 1ULL << 62;
  while (bit > x) bit >>= 2;
  while (bit){
    if (x >= root + bit){
      x -= root + bit;
      root = (root >> 1) + bit;
    }
    else {
      root >>= 1;
    }
    bit >>= 2;
  }
  return root;
}

void FastStepper::begin(uint8_t stepPin, uint8_t dirPin, uint8_t enablePin, bool invertDir,
                        uint32_t speed, uint32_t acceleration, uint16_t *ramp){
  // At constant acceleration step k is reached at t = sqrt(2 * k / acceleration), here in half timer ticks.
  // The differences between these times are the step times. Rounding errors don't add up.
  const uint64_t halfRate = TimerRate / 2;
  const uint64_t scale = 2 * halfRate * halfRate / acceleration;
  const uint32_t cruise = halfRate / speed;
  _ramp = ramp;
  _rampSteps = rampSteps(speed, acceleration);
  uint32_t previous = 0;
  for (uint32_t k = 1; k <= _rampSteps; k++){
    uint32_t t = squareRoot(scale * k);
    uint32_t half = t - previous;
    previous = t;
    if (half < cruise) half = cruise;
    if (half > 65535) half = 65535;
    _ramp[k - 1] = half;
  }
  _ramp[_rampSteps] = cruise > 65535 ? 65535 : cruise;

  PortGroup *stepPort = &PORT->Group[g_APinDescription[stepPin].ulPort];
  PortGroup *dirPort = &PORT->Group[g_APinDescription[dirPin].ulPort];
  _stepMask = 1ul << g_APinDescription[stepPin].ulPin;
  _dirMask = 1ul << g_APinDescription[dirPin].ulPin;
  _stepSet = &stepPort->OUTSET.reg;
  _stepClr = &stepPort->OUTCLR.reg;
  _dirSet = invertDir ? &dirPort->OUTCLR.reg : &dirPort->OUTSET.reg;
  _dirClr = invertDir ? &dirPort->OUTSET.reg : &dirPort->OUTCLR.reg;
  pinMode(stepPin, OUTPUT);
  pinMode(dirPin, OUTPUT);
  pinMode(enablePin, OUTPUT);
  *_stepClr = _stepMask;
  writeDir();
  digitalWrite(enablePin, LOW);

  // TC3 counts to CC0 and then gives an interrupt and starts again at 0
  instance = this;
  GCLK->CLKCTRL.reg = GCLK_CLKCTRL_CLKEN | GCLK_CLKCTRL_GEN_GCLK0 | GCLK_CLKCTRL_ID(GCM_TCC2_TC3);
  while (GCLK->STATUS.bit.SYNCBUSY);
  PM->APBCMASK.reg |= PM_APBCMASK_TC3;
  TC3->COUNT16.CTRLA.reg = TC_CTRLA_SWRST;
  while (TC3->COUNT16.CTRLA.bit.SWRST);
  timerSync();
  TC3->COUNT16.CTRLA.reg = TC_CTRLA_MODE_COUNT16 | TC_CTRLA_WAVEGEN_MFRQ | TC_CTRLA_PRESCALER_DIV16;
  TC3->COUNT16.INTENSET.reg = TC_INTENSET_OVF;
  NVIC_SetPriority(TC3_IRQn, 0);
  NVIC_EnableIRQ(TC3_IRQn);
}

// Choose the next step: direction, time and the level after it. Returns false if there is nothing left to do.
bool FastStepper::plan(){
  int32_t toGo = _target - _pos;
  uint16_t level = _level;
  if (level == 0){ //standing still, free to choose a direction
    if (toGo == 0) return false;
    _forward = toGo > 0;
  }
  if (!_forward) toGo = -toGo; //negative if the target is behind us

  if (level > 0 && toGo <= level){ //brake
    level--;
    _halfStep = _ramp[level];
  }
  else {
    _halfStep = _ramp[level];
    if (level < _rampSteps && toGo >= level + 2) level++; //accelerate, if there is room to brake afterwards
  }
  _level = level;
  return true;
}

void FastStepper::writeDir(){
  *(_forward ? _dirSet : _dirClr) = _dirMask;
}

void FastStepper::moveTo(int32_t target){
  noInterrupts();
  _target = target;
  if (!_moving && plan()){
    _moving = true;
    _arrived = false;
    writeDir();
    TC3->COUNT16.COUNT.reg = 0;
    timerPeriod(_halfStep);
    TC3->COUNT16.INTFLAG.reg = TC_INTFLAG_OVF;
    timerSync();
    TC3->COUNT16.CTRLA.reg |= TC_CTRLA_ENABLE;
  }
  interrupts();
}

// Call with interrupts off
int32_t FastStepper::brakePosition() const {
  if (!_moving || _arrived) return _pos;
  int32_t steps = 1 + _level; //the step that is being made can't be taken back
  return _forward ? _pos + steps : _pos - steps;
}

int32_t FastStepper::restPosition() const {
  noInterrupts();
  int32_t pos = brakePosition();
  interrupts();
  return pos;
}

void FastStepper::stop(){
  noInterrupts();
  _target = brakePosition();
  interrupts();
}

void FastStepper::setCurrentPosition(int32_t pos){
  noInterrupts();
  _pos = _pos + pos - brakePosition();
  _target = pos;
  interrupts();
}

// Called twice per step: at the rising edge (which makes the step) and halfway, at the falling edge.
void FastStepper::isr(){
  if (!_stepHigh){
    *_stepSet = _stepMask;
    _stepHigh = true;
    _pos = _pos + (_forward ? 1 : -1);
    _arrived = !plan();
    timerPeriod(_halfStep);
  }
  else {
    *_stepClr = _stepMask;
    _stepHigh = false;
    if (_arrived){
      if (!plan()){ //no new target since the last step
        timerSync();
        TC3->COUNT16.CTRLA.reg &= ~TC_CTRLA_ENABLE;
        _moving = false;
        return;
      }
      _arrived = false;
      timerPeriod(_halfStep);
    }
    writeDir();
  }
}

void TC3_Handler(){
  TC3->COUNT16.INTFLAG.reg = TC_INTFLAG_OVF;
  instance->isr();
}
