#include <Arduino.h>


// MOTOR CONTROLLERS
#define EnA 9
#define EnB 10

#define In1 22
#define In2 23
#define In3 24
#define In4 25

struct Motor{
  int EnginePin;
  int Input1;
  int Input2;
};

Motor Motor1 = {EnA, In1, In2};
Motor Motor2 = {EnB, In3, In4};

#define FORWARD 1
#define BACKWARD -1
#define forwardspeed 100 // only used in manual mode only accepts values -255 to 255
#define pivotSpeed 120



#define EndBlockTimerTreshold 300 // in ms 
unsigned long checkBlockStartMs = 0;

unsigned long pauseBlockStartMs = 0;
#define PauseBlockCarStoppedMs 5000 

const float kp = 30.0f;
const float ki = 0.0f;
const float kd = 12.0f;

float integral = 0.0f;
float prevError = 0.0f;
int baseSpeed = 150;


// IFRARED SENSORS Pins likely to change 
#define IR1_PIN A2
#define IR2S_PIN A3
#define IR3_PIN A4

const int IRSensorNumber = 9;
int IRSensorError[IRSensorNumber] = {-5,-4,-3,-2,0,2,3,4,5}; // the middle should be 0 but might have uses if it was 1

int IRSensorsValues[IRSensorNumber]{0};
int IRSensorsPins[IRSensorNumber] = {IR1_PIN, IR1_PIN, IR3_PIN};

// the number of sensor currently detecting the line
int activeCount = 0;
int lastActiveCount = 0;
float lastValidError = 0;



enum States {
  StartBlock,
  FollowLine,
  PauseBlock,
  CheckBlock,
  EndBlock,
  Manual,
};
States CarState=Manual; 


// MANUAL CONTROL & BLUETOOTH (Arduino Mega 2560 Serial1: RX1=19, TX1=18)
#define BT_SERIAL Serial1
#define BT_BAUD 9600
int manualSpeed = forwardspeed;
unsigned long lastPidMicros = 0;

void _ManualControl();
void StopMotors();
void ProcessManualCommand(char cmd, Stream& port);
void PrintManualHelp(Stream& port);
void ReadIRSensors();
void _FollowLinePID(float dt);
void _CheckBlock();
void _PauseBlock();
void _ProcessCommand();

void setup() {
  Serial.begin(115200);
  BT_SERIAL.begin(BT_BAUD);

  pinMode(EnA, OUTPUT);
  pinMode(EnB, OUTPUT);
  pinMode(In1, OUTPUT);
  pinMode(In2, OUTPUT);
  pinMode(In3, OUTPUT);
  pinMode(In4, OUTPUT);
  StopMotors();

  for (int i = 0; i < IRSensorNumber; i++) {
    pinMode(IRSensorsPins[i], INPUT);
  }
  StopMotors();
  lastPidMicros = micros();

  PrintManualHelp(Serial);
  PrintManualHelp(BT_SERIAL);
}

void loop() {
  ReadIRSensors();

  unsigned long nowMicros = micros();
  float dt = (nowMicros - lastPidMicros) / 1000000.0f;
  if (dt <= 0.0f) {
    dt = 0.001f;
  }
  lastPidMicros = nowMicros;

  switch (CarState)
  {
    case StartBlock:
      break;
    case FollowLine:
      _FollowLinePID(dt);
      break;
    case PauseBlock:
      _PauseBlock();
      break;
    case EndBlock:
      break;
    case CheckBlock:
      _CheckBlock();
      break;
    case Manual:
      _ProcessCommand();
      break;
  }
}

int ClampInt(int val, int lo, int hi) {
  if (val < lo) return lo;
  if (val > hi) return hi;
  return val;
}

void SetMotorRaw(Motor motor, int motorspeed=100){
  motorspeed = ClampInt(motorspeed, -255, 255);
  int direction = (motorspeed >= 0) ? FORWARD : BACKWARD;
  int pwm = abs(motorspeed);

  if (direction == FORWARD) {
      digitalWrite(motor.Input1 ,HIGH);
      digitalWrite(motor.Input2,LOW);
      analogWrite(motor.EnginePin, pwm);
    } else {
      digitalWrite(motor.Input1, LOW);
      digitalWrite(motor.Input2, HIGH);
      analogWrite(motor.EnginePin, pwm);
    }; 
};

void SetMotors(int leftMotorSpeed, int rightMotorSpeed) {
  SetMotorRaw(Motor1,leftMotorSpeed );
  SetMotorRaw(Motor2, rightMotorSpeed);
}

void StopMotors(){
  digitalWrite(Motor1.Input1, LOW);
  digitalWrite(Motor1.Input2, LOW);

  digitalWrite(Motor2.Input1, LOW);
  digitalWrite(Motor2.Input2, LOW);
}

void ReadIRSensors(){
  lastActiveCount=activeCount;
  activeCount= 0;
  for(int i=0; i<IRSensorNumber;i++){
        IRSensorsValues[i] = digitalRead(IRSensorsPins[i]);
    if(IRSensorsValues[i]>0){
      activeCount+=1;
    }
  }

} 


int* PID(float dt){
  
} 

void _FollowLinePID(float dt){
  float error = 0;
  for (int i=0; i<IRSensorNumber; i++){
    error += IRSensorError[i]*IRSensorsValues[i];  
  }
  if (activeCount > 0) {
    error = error / activeCount;
    // divedides the sum by the actively line detecting sensors so the error doesn't jump when more than one error is detecting
    lastValidError = error;
  } else {
    // the car is either lost or at a sharp turn, let it turn to find the line back, it should know in which direction to turn from the last error
    error = lastValidError;
  }

   if (activeCount>6){
    checkBlockStartMs = millis();
    SetMotors(forwardspeed, forwardspeed);
    CarState = CheckBlock;
    return;
  }


  integral += error * dt;
  float derivative = (error - prevError) / dt;
  int rightMotor = 0;
  int leftMotor = 0;

  float correction = (kp * error) + (ki * integral) + (kd * derivative);
  

  rightMotor = baseSpeed + correction;
  leftMotor  = baseSpeed - correction;

  if (activeCount == 0) {
    if (lastValidError > 0) {
      SetMotors(-pivotSpeed, pivotSpeed);
    } else {
      SetMotors(pivotSpeed, -pivotSpeed);
    }
  } else{
    SetMotors(leftMotor, rightMotor);
    prevError = error;
  }
}

void _StartBlock(float dt){

}

int checkStage = 0; // reset to 0 in _FollowLinePID() right before CarState = CheckBlock;
void _CheckBlock(){
  if (checkStage == 0) {
    // Stage 0: On first bar (or solid End Block)
    if (activeCount <= 3) {
      checkStage = 1; // Entered the white gap
    } else if (millis() - checkBlockStartMs > EndBlockTimerTreshold) {
      StopMotors();
      CarState = EndBlock;
      return;
    }
  } else if (checkStage == 1) {
    // Stage 1: Inside the white gap between the two pause bars
    if (activeCount >= 6) {
      checkStage = 2; // Hit the second pause bar
    } else if (millis() - checkBlockStartMs > (EndBlockTimerTreshold * 2UL)) {
      // No second bar found -> wasn't a pause sign, resume line following 
      // THIS MIGHT NEED CHANGING
      CarState = FollowLine;
      return;
    }
  } else if (checkStage == 2) {
    // Stage 2: Wait until sensors clear the second bar so FollowLine won't re-trigger
    if (activeCount <= 4) {
      StopMotors();
      pauseBlockStartMs=millis();
      CarState = PauseBlock;
      return;
    }
  }
}

void _PauseBlock(){
  if(millis() - pauseBlockStartMs >=PauseBlockCarStoppedMs){
    CarState=FollowLine;
  }
}

// BELOW ARE ONLY MANUAL COMMAND FUNCTIONS
void PrintManualHelp(Stream& port){
  port.println(F("=== Manual Control Ready ==="));
  port.println(F("W/F: Forward | S/B: Backward | A/L: Left | D/R: Right"));
  port.println(F("X/Space/0: Stop | +/-: Speed +/-25 | 1-9: Speed preset | H/?: Help"));
}

void ProcessManualCommand(char cmd, Stream& port){
  if (cmd == '\r' || cmd == '\n') {
    return;
  }
  switch (cmd) {
    case 'w':
    case 'W':
    case 'f':
    case 'F':
      SetMotorRaw(Motor1, manualSpeed);
      SetMotorRaw(Motor2, manualSpeed);
      port.print(F("Forward @ "));
      port.println(manualSpeed);
      break;

    case 's':
    case 'S':
    case 'b':
    case 'B':
      SetMotorRaw(Motor1, -manualSpeed);
      SetMotorRaw(Motor2, -manualSpeed);
      port.print(F("Backward @ "));
      port.println(manualSpeed);
      break;

    case 'a':
    case 'A':
    case 'l':
    case 'L':
      SetMotorRaw(Motor1,  manualSpeed);
      SetMotorRaw(Motor2,  -manualSpeed);
      port.print(F("Turn Left @ "));
      port.println(manualSpeed);
      break;

    case 'd':
    case 'D':
    case 'r':
    case 'R':
      SetMotorRaw(Motor1,  -manualSpeed);
      SetMotorRaw(Motor2, manualSpeed);
      port.print(F("Turn Right @ "));
      port.println(manualSpeed);
      break;

    case 'x':
    case 'X':
    case ' ':
    case '0':
      StopMotors();
      port.println(F("Stopped"));
      break;

    case '+':
    case '=':
      manualSpeed = min(255, manualSpeed + 25);
      port.print(F("Speed: "));
      port.println(manualSpeed);
      break;

    case '-':
    case '_':
      manualSpeed = max(0, manualSpeed - 25);
      port.print(F("Speed: "));
      port.println(manualSpeed);
      break;

    case '1' ... '9':
      manualSpeed = map(cmd - '0', 1, 9, 50, 255);
      port.print(F("Speed: "));
      port.println(manualSpeed);
      break;

    case 'h':
    case 'H':
    case '?':
      PrintManualHelp(port);
      break;

    default:
      port.print(F("Unknown cmd: "));
      port.println(cmd);
      break;
  }
}

void _ProcessCommand(){
  while (Serial.available() > 0) {
    char cmd = static_cast<char>(Serial.read());
    ProcessManualCommand(cmd, Serial);
  }
  while (BT_SERIAL.available() > 0) {
    char cmd = static_cast<char>(BT_SERIAL.read());
    ProcessManualCommand(cmd, BT_SERIAL);
  }
}


