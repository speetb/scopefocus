// ScopeFocus: telescope focuser with the Moonlite protocol, for the Seeeduino XIAO and the TMC2130 stepper driver.
// Select the pins of your board version below before uploading! See hardware/README.md.
// https://github.com/speetb/scopefocus

#include <SPI.h>
#include "FastStepper.h"
// #include <Servo.h>

#define MaxSpeed    3000   //Max speed in microsteps/s
#define MaxAcc      6000   //Max accelleration in microsteps/s/s
#define TurnDir     true   //Focuser rotation direction using true or false
#define RunCurrent  1000   //RMS current (in mA) when moving
#define HoldTime    5      //How long (in ms) to hold RunCurrent after a move
#define HoldCurrent 100    //RMS current (in mA) when still
#define Microsteps  16     //Can be one of these: 1, 2, 4, 8, 16, 32, 64, 128, 256.
#define TempAvgs    64     //Average this many temperature readings, can be one of these: 16, 32, 64, 128, 256, 512, 1024
#define TempTime    1000   //Time (in ms) between temperature measurements
#define Backlash    500    //How many microsteps to over-travel for single-direction focusing
#define StartPos    10000  //This defines the position in microsteps the focuser starts up at. Useful since no negative position values are allowed.

//Pin def for my prototype, ScopeFocus v1.0, v1.3 and v2.0 (see hardware/README.md)
#define EnPin       6
#define DirPin      5
#define StepPin     4
#define CsPin       7
#define TempPin     A2
//#define RecieverPin 3
//#define AuxPin      0
//#define DiagPin     7

//Pin def for ScopeFocus v1.1
//#define EnPin       5
//#define DirPin      4
//#define StepPin     3
//#define CsPin       7
//#define TempPin     A0
//#define DiagPin #

//Pin def for ScopeFocus v1.2
//#define EnPin       3
//#define DirPin      2
//#define StepPin     1
//#define CsPin       7
//#define TempPin     A0

FastStepper stepper;
uint16_t stepperRamp[FastStepper::rampSteps(MaxSpeed, MaxAcc) + 1];

static_assert(MaxSpeed > 0 && MaxSpeed <= FastStepper::MaxRate, "MaxSpeed is too high");
static_assert(FastStepper::rampSteps(MaxSpeed, MaxAcc) <= 8000, "MaxAcc is too low for this MaxSpeed, the ramp doesn't fit in memory");
static_assert(TempAvgs >= 16 && TempAvgs <= 1024 && (TempAvgs & (TempAvgs - 1)) == 0, "TempAvgs must be 16, 32, 64, 128, 256, 512 or 1024");

// Registers of the TMC2130, with the names of the datasheet.
// The settings and the current formula are those of the TMC2130Stepper library by teemuatlut (MIT license).
enum DriverRegister : uint8_t {
  GCONF = 0x00, IHOLD_IRUN = 0x10, TPOWERDOWN = 0x11, TPWMTHRS = 0x13, TCOOLTHRS = 0x14, THIGH = 0x15,
  XDIRECT = 0x2D, VDCMIN = 0x33, CHOPCONF = 0x6C, COOLCONF = 0x6D, PWMCONF = 0x70, ENCM_CTRL = 0x72
};
constexpr uint32_t StealthChop = 1ul << 2;       //In GCONF, silent mode
constexpr uint32_t HighSense   = 1ul << 17;      //In CHOPCONF, sensitive range for low currents
constexpr uint32_t ChopConf =
    8ul                                          //TOFF, off time. 0 would switch the motor off
  | 1ul << 15                                    //TBL, blank time of 24 clock cycles
  | (8ul - __builtin_ctz(Microsteps)) << 24      //MRES, 0 = 256 microsteps ... 8 = full steps
  | 1ul << 28;                                   //INTPOL, interpolate the steps to 256 microsteps
constexpr uint32_t PwmConf =
    128ul                                        //PWM_AMPL, amplitude
  | 4ul << 8                                     //PWM_GRAD, how fast the amplitude is adjusted
  | 1ul << 16                                    //PWM_FREQ, 2/683 of the clock frequency
  | 1ul << 18;                                   //PWM_AUTOSCALE, adjust the amplitude automatically

// Current settings, calculated by the compiler
constexpr int currentScale(double mA, double fullScale){
  return 32.0 * 1.41421 * mA / 1000.0 * (0.11 + 0.02) / fullScale - 1; //0.11 is the value of the sense resistors in Ohm
}
constexpr bool RunSense  = currentScale(RunCurrent, 0.325) < 16; //true for the sensitive range
constexpr bool HoldSense = currentScale(HoldCurrent, 0.325) < 16;
constexpr int  RunScale  = currentScale(RunCurrent, RunSense ? 0.180 : 0.325);
constexpr int  HoldScale = currentScale(HoldCurrent, HoldSense ? 0.180 : 0.325);

static_assert(Microsteps >= 1 && Microsteps <= 256 && (Microsteps & (Microsteps - 1)) == 0, "Microsteps must be 1, 2, 4, 8, 16, 32, 64, 128 or 256");
static_assert(RunScale >= 0 && RunScale <= 31 && HoldScale >= 0 && HoldScale <= 31, "RunCurrent or HoldCurrent is too low or too high for the TMC2130");

char      inChar;
char      cmd[8];
char      param[8];
char      line[8];
int32_t   Target = StartPos;    //Requested position, without the over-travel
int16_t   Temperature = 40;     //In half degrees C
uint8_t   Dir = 0;              //1 when over-travelling, the return leg still has to come
bool      isRunning = false;
bool      isHolding = true;     //The motor current is reduced
bool      isMeasuring = false;  //A temperature measurement is in progress
uint8_t   eoc = 0;
uint8_t   idx = 0;
uint32_t  millisLastMove = 0;
uint32_t  millisLastTemp = 0;

void setup() {
  Serial.begin(38400);
//  Serial.begin(9600);
  
  beginDriver();
  stepper.begin(StepPin, DirPin, EnPin, TurnDir, MaxSpeed, MaxAcc, stepperRamp);
  stepper.setCurrentPosition(StartPos);
  beginTemperature();
  memset(line, 0, 8);
  millisLastMove = millis();
}


void loop(){
  updateMove();
  updateTemperature();
  
  if (Serial.available()){
    // read the command until the terminating # character
    while (Serial.available() && !eoc){
      inChar = Serial.read();
      if (inChar == ':'){ //start of a command, forget what came before it
        memset(line, 0, 8);
        idx = 0;
      }
      else if (inChar == '#'){
        eoc = 1;
      }
      else{
        if (idx < 7){ //keep a zero at the end
          line[idx] = inChar;
        }
        if (idx < 8){ //8 means that the command is too long
          idx++;
        }
      }
    }
  }
  
  // process the command we got
  if (eoc) {
    memset(cmd, 0, 8);
    memset(param, 0, 8);
    
    uint8_t len = strlen(line);
    if (idx > 7){
      len = 0; //too long, so it is garbled: ignore it
    }
    if (len >= 2){
      strncpy(cmd, line, 2);
    }
    if (len > 2){
      strncpy(param, line + 2, len - 2);
    }
    
    memset(line, 0, 8);
    eoc = 0;
    idx = 0;

    // the stand-alone program sends :C# :GB# on startup
    // :C# is a temperature conversion, doesn't require any response

    // LED backlight value, always return "00"
    if (!strcasecmp(cmd, "GB")){
      Serial.print("00#");
    }
    
    // stop a move
    if (!strcasecmp(cmd, "FQ")){
      stopMove();
    }
    
    // set new motor position
    if (!strcasecmp(cmd, "SN") && isHex(param)){
      Target = hexstr2long(param);
      if (isRunning){
        startMove(); //change the target of the current move
      }
    }
    
    // initiate a move
    if (!strcasecmp(cmd, "FG")){
      if (!isRunning){
        startMove();
      }
    }

    // home the motor, hard-coded, ignore parameters since we only have one motor
    if (!strcasecmp(cmd, "PH")){
      setPosition(10000);
    }

    // firmware value
    if (!strcasecmp(cmd, "GV")){
      Serial.print("12#");
    }

    // get the current motor position
    if (!strcasecmp(cmd, "GP")){
      int32_t pos = stepper.currentPosition();
      if (pos < 0){
        pos = 0; //only possible for a moment, after setPosition() during a move
      }
      char tempString[9]; //fits any 32-bit value
      sprintf(tempString, "%04X", (unsigned int)pos);
      Serial.print(tempString);
      Serial.print("#");
    }

    // get the new motor position (target)
    if (!strcasecmp(cmd, "GN")){
      char tempString[9]; //fits any 32-bit value
      sprintf(tempString, "%04X", (unsigned int)Target);
      Serial.print(tempString);
      Serial.print("#");
    }

    // get the current temperature, measured in the background by updateTemperature()
    if (!strcasecmp(cmd, "GT")){
      char tempString[6];
      sprintf(tempString, "%04X", (uint16_t)Temperature); //4 digits two's complement, also below 0 C
      Serial.print(tempString);
      Serial.print("#");
    }
    
    // get the temperature coefficient, hard-coded 'nothing'
    if (!strcasecmp(cmd, "GC")){
      Serial.print("02#");
    }
    
    // get the current motor speed, only values of 02, 04, 08, 10, 20
    if (!strcasecmp(cmd, "GD")){
      char tempString[4];
      sprintf(tempString, "%02X", int(04));
      Serial.print(tempString);
      Serial.print("#");
    }
    
    // set speed (SD), only acceptable values are 02, 04, 08, 10, 20: ignored, the speed is fixed to MaxSpeed
    
    // whether half-step is enabled or not, always return "00"
    if (!strcasecmp(cmd, "GH")){
      Serial.print("00#");
    }
    
    // motor is moving - 01 if moving, 00 otherwise
    if (!strcasecmp(cmd, "GI")){
      if (isRunning){
        Serial.print("01#");
      } 
      else {
        Serial.print("00#");
      }
    }
    
    // set current motor position
    if (!strcasecmp(cmd, "SP") && isHex(param)){
      setPosition(hexstr2long(param));
    }
  }
}

// Move to Target. Outward moves go further than needed first, so that the last part is always inward.
void startMove(){
  if (!isRunning && !setupDriver()){
    Target = stepper.currentPosition(); //the motor can't move, so don't count steps either
    return;
  }
  isRunning = true;
  // When changing the target of an inward move, the motor may not be able to brake before the new target
  int32_t from = min(stepper.currentPosition(), stepper.restPosition());
  if (Target > from){
    Dir = 1;
    stepper.moveTo(Target + Backlash);
  }
  else{
    Dir = 0;
    stepper.moveTo(Target);
  }
}

// Brake to a standstill and forget the rest of the move
void stopMove(){
  Dir = 0;
  stepper.stop();
  Target = stepper.targetPosition();
}

// Give the current position a new number. If the motor is moving it brakes and gets this number once it stands still.
void setPosition(int32_t pos){
  Dir = 0;
  stepper.setCurrentPosition(pos);
  Target = pos;
}

// Start the return leg, finish the move and reduce the motor current afterwards
void updateMove(){
  if (isRunning){
    if (!stepper.isMoving()){
      if (Dir == 1){
        Dir = 0;
        stepper.moveTo(Target);
      }
      else{
        isRunning = false;
        millisLastMove = millis();
      }
    }
  }
  else if (!isHolding && (millis() - millisLastMove) > HoldTime){
    setMotorCurrent(false);
  }
}

// Send a message to the TMC2130: 1 byte address and 4 bytes data. Returns the data of its reply.
uint32_t sendDriver(uint8_t address, uint32_t value){
  uint32_t reply = 0;
  SPI.beginTransaction(SPISettings(2000000, MSBFIRST, SPI_MODE3));
  digitalWrite(CsPin, LOW);
  SPI.transfer(address);
  for (int8_t shift = 24; shift >= 0; shift -= 8){
    reply = reply << 8 | SPI.transfer(value >> shift);
  }
  digitalWrite(CsPin, HIGH);
  SPI.endTransaction();
  return reply;
}

void writeDriver(uint8_t address, uint32_t value){
  sendDriver(address | 0x80, value);
}

uint32_t readDriver(uint8_t address){
  sendDriver(address, 0);
  return sendDriver(address, 0); //the answer comes with the next message
}

// Prepare the pins and the TMC2130. The motor stays off, stepper.begin() switches it on.
void beginDriver(){
  pinMode(CsPin, OUTPUT);
  digitalWrite(CsPin, HIGH);
  pinMode(EnPin, OUTPUT);
  digitalWrite(EnPin, HIGH);
  pinMode(StepPin, OUTPUT);
  digitalWrite(StepPin, LOW);
  SPI.begin();
  delay(200); //give the driver time to start up
  setupDriver();
}

// Send all settings to the TMC2130, with the current for moving. This is done before every move, because the driver
// forgets them without motor power. Returns false if it doesn't respond, most likely because it has no power.
bool setupDriver(){
  // Clear what we don't use: the driver keeps its settings if only the Seeeduino restarts
  const uint8_t unused[] = {TPOWERDOWN, TPWMTHRS, TCOOLTHRS, THIGH, XDIRECT, VDCMIN, COOLCONF, ENCM_CTRL};
  for (uint8_t address : unused){
    writeDriver(address, 0);
  }
  writeDriver(GCONF, StealthChop);
  writeDriver(PWMCONF, PwmConf);
  isHolding = true; //makes sure that the current is sent
  setMotorCurrent(true);
  return readDriver(CHOPCONF) == (ChopConf | (RunSense ? HighSense : 0));
}

// Only talks to the driver if something changes
void setMotorCurrent(bool run){
  if (isHolding == !run){
    return;
  }
  bool sense = run ? RunSense : HoldSense;
  uint32_t scale = run ? RunScale : HoldScale;
  writeDriver(CHOPCONF, ChopConf | (sense ? HighSense : 0));
  writeDriver(IHOLD_IRUN, scale << 8 | scale / 2); //the driver uses the second value when there are no steps
  isHolding = !run;
}

// Let the ADC take and average the readings by itself, this takes about 1 ms
void beginTemperature(){
  analogRead(TempPin); //selects the pin and the 3.3 V range
  while (ADC->STATUS.bit.SYNCBUSY);
  ADC->CTRLB.reg = ADC_CTRLB_PRESCALER_DIV32 | ADC_CTRLB_RESSEL_16BIT;
  ADC->SAMPCTRL.reg = 31;
  ADC->AVGCTRL.reg = ADC_AVGCTRL_SAMPLENUM(__builtin_ctz(TempAvgs)) | ADC_AVGCTRL_ADJRES(0);
  while (ADC->STATUS.bit.SYNCBUSY);
  ADC->CTRLA.reg |= ADC_CTRLA_ENABLE;
  while (ADC->STATUS.bit.SYNCBUSY);
  millisLastTemp = millis() - TempTime; //measure right away
}

// Start a measurement or pick up the result, never waits. No new measurements during a move.
void updateTemperature(){
  if (isMeasuring){
    if (ADC->INTFLAG.bit.RESRDY){
      // The result is the average x 16, so 3.3 V = 65520. TMP36: 500 mV at 0 C and 5 mV per half degree.
      // Half degrees = result * 3300 / 65520 / 5 - 100 = result * 11 / 1092 - 100. Add 1092 / 2 to round to the nearest.
      uint32_t result = ADC->RESULT.reg;
      Temperature = (int32_t)((result * 11 + 546) / 1092) - 100;
      isMeasuring = false;
    }
  }
  else if (!isRunning && (millis() - millisLastTemp) >= TempTime){
    millisLastTemp = millis();
    ADC->SWTRIG.reg = ADC_SWTRIG_START;
    isMeasuring = true;
  }
}

// A position must have hexadecimal digits only. Otherwise a garbled command could move the focuser to 0.
bool isHex(const char *text){
  return *text && strspn(text, "0123456789ABCDEFabcdef") == strlen(text);
}

long hexstr2long(char *line){
  long ret = 0;
  ret = strtol(line, NULL, 16);
  return (ret);
}
