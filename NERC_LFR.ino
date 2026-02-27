#include <QTRSensors.h>
#include <BTS7960.h>
// reset
int Flag=0;
bool ignoreJunction = false;
int junctionCount=0;
unsigned long Junction_Debounce_MS=500;
int stopped=0;
int reset =0;
int State=0;
int check_Blue = 0;
int check_reset = 0;
int check_1_reset =0;
const int Turn_Pin=11;
const int JUNCTION_PIN = 13;
//Left Motor
const int L_EN=2;
const int LM_PWM_L = 5;   // Direction pin
const int LM_PWM_R = 6;   // Direction pin
//Right Motor
const int R_EN=12;
const int RM_PWM_L = 9;   // Direction pin
const int RM_PWM_R = 10;   // Direction pin
// QTR Array 
const uint8_t qtrPins[8] = {A0,A1,A2,A3,A4,A5,A6,A7};
QTRSensors qtr;
const uint8_t SENSOR_COUNT = 8;
uint16_t sensorValues[SENSOR_COUNT]; // holds calibrated readings
// Target line position (depends on calibration)
int reference = 3500;

// TCS3200 Pins
#define S0  2
#define S1  4
#define S2  7
#define S3  8
#define OUT 3

// ------------------- PD CONSTANTS -------------------
double kp = 0.04;
double kd = 0.01;
double lastError = 0;
// ------------------- SPEED LIMITS -------------------
int BASE_SPEED = 130;   // mid speed (0–255)
int MAX_SPEED  = 140;
int TURN_SPEED =60;
BTS7960 motorController01(L_EN,LM_PWM_L,LM_PWM_R);
BTS7960 motorController02(R_EN,RM_PWM_L,RM_PWM_R); 
void setLeftMotor(int speed) {
  speed = constrain(speed, -255, 255);
  if (speed >= 0) {
    // Forward
    motorController01.Enable();
    motorController01.TurnRight(speed);     // forward PWM
  } else {
    // Reverse
    motorController01.Enable();
    motorController01.TurnLeft(-speed);     // reverse PWM
  }
}
void setRightMotor(int speed) {
  speed = constrain(speed, -255, 255);
  if (speed >= 0) {
    // Forward
    motorController02.Enable();
    motorController02.TurnRight(speed);       // forward PWM
  } else {
    // Reverse
    motorController02.Enable();
    motorController02.TurnLeft(-speed);    // reverse PWM
  }
}
void moveBackward(int speed) {
  speed = constrain(speed, 0, 255);
  setLeftMotor(-speed);
  setRightMotor(-speed);
}
const int LINE_THRESHOLD = 700;    // same as your original detect
const int CENTER_THRESHOLD = 750;  // same as your original center detect
const int WHITE_THRESHOLD = 400;   // threshold for "no line" (adjust after calibration)
unsigned long lastJunctionTime = 0;
bool lastJunctionState = LOW;
void checkJunction() {
  bool currentState;
  unsigned long currentTime=millis();
  if (State == 0) {
    // currentState = digitalRead(JUNCTION_PIN);
    currentState =  (!digitalRead(Turn_Pin));
  }
  // else if (Hassan == 1) {
  //   currentState =  (digitalRead(JUNCTION_PIN) && !digitalRead(Turn_Pin));
  // }
  else if (State == 2) {
  //  currentState =  (!digitalRead(Turn_Pin));
  currentState = digitalRead(JUNCTION_PIN);}
   else if (State == 3) {
   currentState = ( digitalRead(JUNCTION_PIN)&&(!digitalRead(Turn_Pin)));
   }
  //   bool junctionActive = (digitalRead(JUNCTION_PIN) == LOW);
  //   bool turnActive     = (digitalRead(Turn_Pin)     == LOW);
   else if (State == 4) {
   currentState = ( digitalRead(JUNCTION_PIN)||(!digitalRead(Turn_Pin)));
  // currentState = (junctionActive || turnActive) ? LOW : HIGH;
  }
  // else if (Hassan == 3) {
  //  currentState =  !(digitalRead(Huzaifa_PIN));
  // }
  // Detect HIGH → LOW transition (for INPUT_PULLUP)
  if (lastJunctionState == HIGH && currentState == LOW) {
  if (currentTime-lastJunctionTime>Junction_Debounce_MS){
    junctionCount++;
    lastJunctionTime=currentTime;
    }
  }

  lastJunctionState = currentState;
}

// making it a state machine
enum RobotState {
  FOLLOW_LINE,
  TURNING,
  STOPPED,
  CHECK
};
RobotState currentState = FOLLOW_LINE;
void turnl(int turnTime = 300) { // ms, adjust if needed
  unsigned long start = millis();
  while (millis() - start < turnTime) {
    setLeftMotor(BASE_SPEED);
    setRightMotor(-BASE_SPEED);
  }  
}
void turnR(int turnTime = 300) { // ms, adjust if needed
  unsigned long start = millis();
  while (millis() - start < turnTime) {
    setLeftMotor(-BASE_SPEED);
    setRightMotor(BASE_SPEED);
  }
}


void stopRobot(int durationMs) {
  unsigned long start = millis();
  while((millis() - start < durationMs)){
   setLeftMotor(0);
   setRightMotor(0);
  }
}
bool allSensorsWhite(int whiteThresh = WHITE_THRESHOLD) {
  qtr.read(sensorValues);
  for (int i = 7; i < SENSOR_COUNT; ++i) {
    if (sensorValues[i] > whiteThresh) return false;
  }
  return true;
}
bool lineDetectedCenter() {
  return (sensorValues[5] > 800 && sensorValues[4] > 800);
}
// --- Utility: check any sensor on left side or right side sees line ---
bool anyLeftSideLine(int thresh = LINE_THRESHOLD) {
  qtr.read(sensorValues);
  for (int i = 0; i <= 3; ++i) if (sensorValues[i] > thresh) return true;
  return false;
}
bool anyRightSideLine(int thresh = LINE_THRESHOLD) {
  qtr.read(sensorValues);
  for (int i = 4; i <= 7; ++i) if (sensorValues[i] > thresh) return true;
  return false;
}
void turnLeft90() {
  // --- PHASE 1: CLEAR THE INTERSECTION ---
 setLeftMotor(TURN_SPEED);
 setRightMotor(TURN_SPEED);
 delay(90);
  // Move forward to align wheels with the turn axis

  // 120ms is okay, but ensure battery is charged!
  // --- PHASE 2: COARSE TURN (Fast) ---
  // Spin fast until we *leave* the current line (sensors see white)
  // This ensures we don't accidentally detect the line we are leaving
  unsigned long timeout21 = millis();
  while (millis()-timeout21<100){
  setLeftMotor(TURN_SPEED);
  setRightMotor(-TURN_SPEED);
}
  delay(150); // Blind spin to get off the old line clearly
  // --- PHASE 3: FIND THE NEW LINE (Fast) ---
  // Spin until *ANY* sensor sees the new line
  unsigned long timeout = millis();
  while (true) {
    qtr.readLineBlack(sensorValues);
    setLeftMotor(BASE_SPEED);
    setRightMotor(-BASE_SPEED);
    // If any sensor (0-7) sees the line, we are close
    bool anything = false;
    for(int i=0; i<8; i++) {if( sensorValues[0]>700&&sensorValues[1]>700) {anything = true;}};
    if (anything) break;
    if (millis() - timeout > 1500) break; // Safety
  }
  // --- PHASE 4: FINE ALIGNMENT (Slow) ---
  // This is the Secret Sauce: Slow down to lock the center
  while (true) {
   qtr.readLineBlack(sensorValues);
    // Slow speed for precision
    setLeftMotor(90);  // Reduced speed
    setRightMotor(-90);
    // Stop exactly when center is locked
    if (lineDetectedCenter()) {
        // Active Braking: Briefly reverse motors to kill momentum
        setLeftMotor(-50);
        setRightMotor(50);
        delay(30);
        break;
    }
  }
  stopRobot(100); // Short pause to let physics settle
  // Reset PID error so it doesn't "remember" the turn error
}

void turnRight90() {
  // --- PHASE 1: CLEAR THE INTERSECTION ---
  // Move forward to align wheels with the turn axis
  // 120ms is okay, but ensure battery is charged!
  setLeftMotor(TURN_SPEED);
  setRightMotor(TURN_SPEED);
  delay(70);
  // --- PHASE 2: COARSE TURN (Fast) ---
  // Spin fast until we *leave* the current line (sensors see white)
  // This ensures we don't accidentally detect the line we are leaving
  unsigned long timeout22 = millis();
  while (millis()-timeout22<90){
  setLeftMotor(-TURN_SPEED);
  setRightMotor(TURN_SPEED);
}
  delay(150); // Blind spin to get off the old line clearly
  // --- PHASE 3: FIND THE NEW LINE (Fast) ---
  // Spin until *ANY* sensor sees the new line
  unsigned long timeout2 = millis();
  while (true) {
    qtr.readLineBlack(sensorValues);
    setLeftMotor(-TURN_SPEED);
    setRightMotor(TURN_SPEED);
    // If any sensor (0-7) sees the line, we are close
    bool anything = false; 
    {if(sensorValues[6] >700||sensorValues[7] >700)
    { anything = true;}
    }
    if (anything) break;
    if (millis() - timeout2 > 1500) break; // Safety
  }
  // --- PHASE 4: FINE ALIGNMENT (Slow) --
  // This is the Secret Sauce: Slow down to lock the center
  while (true) {
    qtr.readLineBlack(sensorValues);
    // Slow speed for precision
    setLeftMotor(-80);  // Reduced speed
    setRightMotor(80);
    // Stop exactly when center is locked
    if (lineDetectedCenter()) {
        // Active Braking: Briefly reverse motors to kill momentum
        setLeftMotor(50);
        setRightMotor(-50);
        delay(30);
        break;
    }
  }
  stopRobot(100); // Short pause to let physics set  // Reset PID error so it doesn't "remember" the turn error
    }
    unsigned long readBlue() {
  digitalWrite(S2, LOW);
  digitalWrite(S3, HIGH);
  delayMicroseconds(100);
  unsigned long pulse =pulseIn(OUT, LOW, 10000);
  return pulse;
}

bool isBlue() {
  unsigned long sum = 0;

  for (int i = 0; i < 20; i++) {
    sum += readBlue();
    delay(2);
  }

  unsigned long blue = sum / 20;
  Serial.print(blue);
  // ⚠️ MUST calibrate these values
  if (blue > 60) {
    Serial.print("blue");
    return true;
  }
  return false;
}
void followLine() {
  uint16_t position = qtr.readLineBlack(sensorValues);
  int error = position - reference;
  int correction = kp * error + kd * (error - lastError);
  lastError = error;

  int leftSpeed  = BASE_SPEED - correction;
  int rightSpeed = BASE_SPEED + correction;

  leftSpeed  = constrain(leftSpeed,  -MAX_SPEED, MAX_SPEED);
  rightSpeed = constrain(rightSpeed, -MAX_SPEED, MAX_SPEED);

  setLeftMotor(leftSpeed);
  setRightMotor(rightSpeed);
}

void setup()
{ Serial.begin(9600);
  qtr.setTypeAnalog();
  qtr.setSensorPins(qtrPins, SENSOR_COUNT);
// junction
  pinMode(JUNCTION_PIN,INPUT_PULLUP);
  pinMode(Turn_Pin, INPUT);
  // Calibration (recommended to rotate the robot left–right)
  for (int i = 0; i < 150; i++) {
    qtr.calibrate();
  }
  
  //pinMode(S0, OUTPUT);
  pinMode(S1, OUTPUT);
  pinMode(S2, OUTPUT);
  pinMode(S3, OUTPUT);
  pinMode(OUT, INPUT);

  // Set Frequency scaling to 20%
  //digitalWrite(S0, HIGH);
  digitalWrite(S1, LOW);
//LPWM and RPWM basically depends on how you connect the 
// MOTOR FUNCTION


}

void loop(){
  checkJunction();
  switch (currentState) {

    case FOLLOW_LINE:
      followLine();
      // Decide if we need to turn at a junction
      if (junctionCount == 3 && reset==0 &&Flag==0) {
        currentState = TURNING;
      }// Case 1
       else if (junctionCount == 3 && reset==1 &&Flag==0 ) {
        currentState = CHECK;
        check_Blue=1;
      }
       else if (junctionCount==1 && reset==2 && Flag==1){
        currentState=TURNING;
        State=2;
       }
       else if(junctionCount==3 && reset==3 && Flag==1){
        currentState=TURNING;
        State == 3;
       }//Case2
       else if (junctionCount == 1 && reset==2 && Flag==0 ) {
        currentState = TURNING;
        State=2;
      }else if (junctionCount == 2 && reset==3 &&Flag==0 ) {
        currentState = CHECK;
        State == 2;
      }else if (junctionCount == 2 && reset==4 &&Flag==2 ) {
        currentState = TURNING;
      }// Case 3
       else if (junctionCount == 1 && reset==4 &&Flag==0 ) {
        currentState = TURNING;
        State == 2;
      }
      else if (junctionCount == 1 && reset==50 &&Flag==0 ) {
        currentState = CHECK;
      }
      else if (junctionCount == 1 && reset==5 &&Flag==3 ) {
        currentState = TURNING;
      }
      // Case 4
      else if (junctionCount == 1 && reset==5 && Flag==0 ) {
        currentState = TURNING;
        State == 0;
      }
      else if (junctionCount == 1 && reset==6 &&Flag==0 ) {
        currentState = TURNING;
        State == 0;
      }
      else if (junctionCount == 2 && reset==7 &&Flag==0 ) {
        currentState = TURNING;
      }
      else if (junctionCount == 2 && reset==8 &&Flag==0 ) {
        currentState = TURNING;
        State == 2;
      }
       // the unification
       else if(junctionCount==3 && reset==99){
        currentState=STOPPED;
        // change here
       }
       else if(junctionCount==1 && reset==100){
        currentState=TURNING;
       }
       else if(junctionCount==2 && reset==101){
        currentState=TURNING;
       }
       //
       
  
      break;


    case TURNING:
     if (junctionCount == 3 && reset==0) {
        turnLeft90();
        junctionCount=0;
        reset=1;
      }// Case1
      else if (junctionCount == 1 && reset==2 && Flag==1){
        turnLeft90();
        junctionCount=0;
        reset =3;
      }
      else if(junctionCount==3 && reset==3 && Flag==1){
        turnRight90();
        junctionCount=0;
        reset=99;
       }
       //Case 2
      else if (junctionCount == 1 && reset==2 && Flag==0 ) {
        turnLeft90();
        junctionCount=0;
        reset =3;
      }
      else if (junctionCount == 2 && reset==4 &&Flag==2 ) {
        turnRight90();
        junctionCount=0;
        reset=99;
      }//
      //Case 3
      else if (junctionCount == 1 && reset==4 &&Flag==0 ) {
        turnLeft90();
        junctionCount=0;
        reset=50;
      }
      else if (junctionCount == 1 && reset==5 &&Flag==3 ){
        turnRight90();
        junctionCount=0;
        while(junctionCount==0){
          followLine();
          checkJunction();
        }
        junctionCount=0;
        reset=99;
      }
      //Case 4
      else if (junctionCount == 1 && reset==5 &&Flag==0 ) {
        turnLeft90();
        junctionCount=0;
        reset=6;
      }
      else if (junctionCount == 1 && reset==6 &&Flag==0 ) {
        turnLeft90();
        stopRobot(1000);
        turnLeft90();
        State=0;
        junctionCount=0;
        reset=7;
      }
      else if (junctionCount == 2 && reset==7 && Flag==0 ) {
        turnRight90();
        junctionCount=0;
        reset=8;
      }
      else if (junctionCount == 2 && reset==8 &&Flag==0 ) {
        junctionCount=0;
        reset=99;
      }

      //Unify
       else if(junctionCount==1 && reset==100){
        turnRight90();
        junctionCount=0;
        reset=101;
        BASE_SPEED=180;
        MAX_SPEED=180;
       }
      else if (junctionCount == 2 && reset==101){
        turnl(50);//was ninety
         unsigned long muji_3=millis();
        while(millis()-muji_3<1050){
        setLeftMotor(255);
        setRightMotor(255);
        }
        BASE_SPEED=120;
        MAX_SPEED=120;
        State=3;
        junctionCount=0;
        unsigned long muji_45=millis();
      while(!(junctionCount==2||(millis()-muji_45<400))){
        checkJunction();
        moveBackward(130);
      }
      junctionCount=0;
      turnR(520);
      followLine();
      unsigned long chakka=millis();
      while(!(junctionCount==2||(millis()-chakka<4000))){
        followLine();
        checkJunction();
      }
      unsigned long chakka1=millis();
      while((millis()-chakka1<1800)){
      followLine();
      }
      unsigned long muji_4=millis();
      stopRobot(1000);
      unsigned long tamey99=millis();
      while(millis()-tamey99<1600){
        moveBackward(170);
      }
      stopRobot(10000);
        //turnl(460);
        reset=102;
        junctionCount=0;
      }
    
      currentState = FOLLOW_LINE; // back to line following after turn
      break;

    case STOPPED:
     if (stopped==0){
      turnLeft90();
      stopRobot(1500); 
      unsigned long tame78=millis();
      while(millis()-tame78<100){
        moveBackward(80);
      }   // VERY IMPORTANT
      turnRight90();
      stopped=1;
      junctionCount=0;
      reset=100;
     }currentState = FOLLOW_LINE;
     break;
    case CHECK:
    if (check_Blue==1){
      stopRobot(1000);
      if(isBlue()){
        Flag=1;
        turnLeft90();
        stopRobot(1000);
        turnRight90();
        junctionCount=0;
        reset=2;
      }
      else{
        check_Blue=2;
        junctionCount=0;
        reset=2;
      }
    }
    else if(check_Blue==2){
      stopRobot(1000);
      if(isBlue()){
        Flag=2;
        turnLeft90();
        stopRobot(1000);
        turnRight90();
        junctionCount=0;
        reset=4;
      }
      else{
        check_Blue=3;
        junctionCount=0;
        reset=4;
      }}
      else if(check_Blue==3){
        stopRobot(1000);
      if(isBlue()){
        Flag=3;
        turnLeft90();
        stopRobot(1000);
        turnRight90();
        turnRight90();
        junctionCount=0;
        reset=5;
      }
      else{
        check_Blue=4;
        junctionCount=0;
        reset=5;
      }

    }
    currentState = FOLLOW_LINE; 
    break;

  }

   }