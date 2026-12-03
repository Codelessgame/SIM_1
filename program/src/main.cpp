#include <Arduino.h>
#include <algorithm>


#define PinResetButton 0 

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


#define FORWARD 1
#define BACKWARD -1

Motor Motor1 = {EnA, In1, In2};
Motor Motor2 = {EnB, In3, In4};

#define turnspeed 50
#define forwardspeed 100
#define EndBlockTimeTreshold 300 // in ms 

// IFRARED SENSORS 
#define IR1_PIN A2
#define IR1_PIN A3
#define IR3_PIN A4

// infrared sensors ArrayLookup likely to change so I will use it as variables
#define left 1
#define middle 0 
#define right 2

int IRSensorNumber = 9 ;
int IRSensorError[IRSensorNumber] = {-4,-3,-2,-1,0,1,2,3,4};

int IRCurrentSensorsValues[IRSensorNumber] = {0,0,0};
int IRDifferenceSensorValues[IRSensorNumber]{0};
int IRPastSensorValues[IRSensorNumber]{0};
int IRSensorsPins[IRSensorNumber] = {IR1_PIN, IR1_PIN, IR3_PIN};


// used in checking which state is correct
int CheckStart = 0;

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

void _ManualControl();
void MoveBackward();
void StopMotors();
void ProcessManualCommand(char cmd, Stream& port);
void PrintManualHelp(Stream& port);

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

  for (int i = 0; i < NUM_SENSORS; i++) {
    pinMode(IRSensorsPins[i], INPUT);
  }
  StopMotors();
  lastPidMicros = micros();


  PrintManualHelp(Serial);
  PrintManualHelp(BT_SERIAL);



}

void loop() {

  ReadIRSensor();
  _ProcessCommand();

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
    _FollowLinePID();
    break;
  case PauseBlock:
   _PauseBlock();
    break;
  case EndBlock:
    break;
  case Manual:
    _ManualControl();
    break;
  }

  
}

void SetMotorRaw(Motor motor, int motorspeed=100){
  motorspeed = clamp(motorspeed, -255, 255);
  int direction = (motorspeed >= 0) ? FORWARD : BACKWARD;

  if (direction == FORWARD) {
      digitalWrite(motor.Input1 ,HIGH);
      digitalWrite(motor.Input2,LOW);
      analogWrite(motor.EnginePin, motorspeed);
    } else {
      digitalWrite(motor.Input1, LOW);
      digitalWrite(motor.Input2, HIGH);
      analogWrite(motor.EnginePin, motorspeed);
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

  // void MoveBackward(){
  //   SetMotorRaw(Motor1,  manualSpeed);
  //   SetMotorRaw(Motor2, manualSpeed);
  // }


void ReadIRSensor(){
  for(int i=0; i<3;i++){
    IRPastSensorValues[i]=IRCurrentSensorsValues[i]
    IRCurrentSensorsValues[i] = digitalRead(IRSensorsPins[i]);
    IRDifferenceSensorValues[i] = IRPastSensorValues[i]- IRCurrentSensorsValues[i]
  }

} 

const float kp = 30.0f;
const float ki = 0.0f;
const float kd = 12.0f;

float integral = 0.0f;
float prevError = 0.0f;
int baseSpeed = 150;

void _FollowLinePID(float dt){
  float error = 0;
  for (int i=0; i<IRSensorNumber; i++){
    error += IRSensorError[i]*IRCurrentSensorsValues[i];  
  }

  if (error < 0.5){
    check_timer = 0;
    CarState = CheckBlock;
    return;
  }
  
  integral += error * dt;
  float derivative = (error - prevError) / dt;

  float correction = (kp * error) + (ki * integral) + (kd * derivative);
  // turn left
  if (correction > 0){
    int rightMotor = baseSpeed + correction;
    int leftMotor = baseSpeed -correction;
  } // turn left
  else if (correction<0){
    int rightMotor = baseSpeed -correction;
    int leftMotor = baseSpeed +correction;
  }
  else{
    int rightMotor = baseSpeed;
    int leftMotor = baseSpeed;
  }
  
  setMotors(leftMotor, rightMotor);
  prevError = error;
}

void _CheckBlock(){}

void _PauseBlock(){}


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
      MoveBackward();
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


