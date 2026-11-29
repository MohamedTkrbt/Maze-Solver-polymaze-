 /*
 * ================================================================
 * POLYMAZE 2026 — LINE FOLLOWER / MAZE SOLVER  [FIXED v3]
 * Platform : Raspberry Pi Pico (RP2040)
 * Sensors  : 8x IR (TCRT5000) via CD74HC4067 Multiplexer
 * TCS3472 Color Sensor (I2C)
 * Driver   : TB6612FNG Dual Motor Driver
 * ================================================================
 */


#include <EEPROM.h>
#include <Wire.h>
#include "Adafruit_TCS34725.h"


// ══════════════════════════════════════════════════════════════
//                  [SEC-1]  PIN DEFINITIONS
// ══════════════════════════════════════════════════════════════


#define AIN1  17
#define AIN2  18
#define PWMA  16
#define STBY  19
#define BIN1  20
#define BIN2  21
#define PWMB  22


#define left_motor_forward   AIN1
#define left_motor_backward  AIN2
#define left_motor_speed     PWMA
#define right_motor_forward  BIN1
#define right_motor_backward BIN2
#define right_motor_speed    PWMB


#define S0       10
#define S1       11
#define S2       12
#define S3       13
#define SIG_PIN  A0


#define button1   0
#define button2   1
#define button3   2


#define LED_RED    14
#define LED_GREEN  15
#define BUZZER     28


// ══════════════════════════════════════════════════════════════
//                  [SEC-2]  GLOBAL VARIABLES
// ══════════════════════════════════════════════════════════════


#define sensorNumber  8


int sensorADC[sensorNumber];
int sensorDigital[sensorNumber];


int bitWeight[sensorNumber]   = {   1,   2,   4,   8,  16,  32,  64, 128 };
int WeightValue[sensorNumber] = {  10,  20,  30,  40,  50,  60,  70,  80 };


int sumOnSensor  = 0;
int sensorWeight = 0;
int bitSensor    = 0;


int Max_ADC[sensorNumber];
int Min_ADC[sensorNumber];
int Reference_ADC[sensorNumber];


// ── MAZE SOLVING & PATH OPTIMIZATION ─────────────────────────
char path[150];          // Stores the turn letters ('R', 'L', 'S', 'B')
int pathLength = 0;      // Tracks how many turns are saved
int pathIndex = 0;       // Tracks which step we are playing back in Try 2
bool solveMode = false;  // false = Try 1 (Scan & Optimize), true = Try 2 (Speed Solve)


// ── PID ──────────────────────────────────────────────────────
float center_position = 45;
float line_position;
float lastValidPosition = center_position;
float error;
float derivative;
float previous_error  = 0;
int   base_speed      = 165;
int   kp              = 7;
int   kd              = 102;


// ── Turns ────────────────────────────────────────────────────
String direction = "straight";
#define delay_before_turn  80
#define turnSpeed         190           // ← FIX: was 200, max torque for turns
#define TURN_KICK_MS       80           // ← FIX: burst duration to break static friction
#define TURN_TIMEOUT_MS  2000           // ← FIX: safety — never spin more than 2s


// ── Color Sensor ─────────────────────────────────────────────
Adafruit_TCS34725 tcs = Adafruit_TCS34725(TCS34725_INTEGRATIONTIME_50MS,
                                           TCS34725_GAIN_4X);


#define GREEN_R_MAX  100
#define GREEN_G_MIN  115
#define GREEN_B_MAX  100


#define RED_R_MIN    120
#define RED_G_MAX    100
#define RED_B_MAX    100


enum DetectedColor { COLOR_NONE, COLOR_GREEN, COLOR_RED };
DetectedColor lastColor = COLOR_NONE;


// ── Timers ───────────────────────────────────────────────────
unsigned long lastDebugPrint = 0;
#define DEBUG_INTERVAL_MS  150


unsigned long lastColorCheck = 0;
#define COLOR_CHECK_INTERVAL_MS  200


// ══════════════════════════════════════════════════════════════
//                      [SEC-3]  SETUP
// ══════════════════════════════════════════════════════════════


void setup() {
  Serial.begin(115200);


  Wire.setSDA(4);
  Wire.setSCL(5);
  Wire.begin();


  pinMode(S0, OUTPUT); pinMode(S1, OUTPUT);
  pinMode(S2, OUTPUT); pinMode(S3, OUTPUT);


  pinMode(button1, INPUT_PULLUP);
  pinMode(button2, INPUT_PULLUP);
  pinMode(button3, INPUT_PULLUP);


  pinMode(LED_RED,   OUTPUT); digitalWrite(LED_RED,   LOW);
  pinMode(LED_GREEN, OUTPUT); digitalWrite(LED_GREEN, LOW);
  pinMode(BUZZER,    OUTPUT); digitalWrite(BUZZER,    LOW);


  pinMode(AIN1, OUTPUT); pinMode(AIN2, OUTPUT);
  pinMode(BIN1, OUTPUT); pinMode(BIN2, OUTPUT);
  pinMode(PWMA, OUTPUT); pinMode(PWMB, OUTPUT);
  pinMode(STBY, OUTPUT); digitalWrite(STBY, HIGH);


  EEPROM.begin(sensorNumber * 3);
  LoadCalibration();


  if (!tcs.begin()) {
    Serial.println("[COLOR] TCS34725 NOT FOUND");
    for (int i = 0; i < 3; i++) {
      digitalWrite(LED_RED, HIGH); delay(150);
      digitalWrite(LED_RED, LOW);  delay(150);
    }
  } else {
    Serial.println("[COLOR] TCS34725 OK");
  }


  Serial.println("================================");
  Serial.println("  Polymaze 2026 Ready");
  Serial.println("  BTN1 = Calibrate / Stop");
  Serial.println("  BTN2 = SCAN Maze (Try 1)");
  Serial.println("  BTN3 = SOLVE Maze (Try 2)");
  Serial.println("================================");
}


// ══════════════════════════════════════════════════════════════
//                    [SEC-4]  MAIN LOOP
// ══════════════════════════════════════════════════════════════


void loop() {


  if (millis() - lastDebugPrint >= DEBUG_INTERVAL_MS) {
    lastDebugPrint = millis();
    
  }
   // ── Check Color Sensor without stopping the robot ──
    if (millis() - lastColorCheck >= COLOR_CHECK_INTERVAL_MS) {
        lastColorCheck = millis();
        checkColor();
    }

  if (digitalRead(button1) == LOW) {
    delay(50);
    if (digitalRead(button1) == LOW) {
      Serial.println("\n[BTN1] === CALIBRATION STARTING ===");
      calibrateSensor();
      Serial.println("[BTN1] === DONE ===\n");
    }
  }


  if (digitalRead(button2) == LOW) {
    delay(50);
    if (digitalRead(button2) == LOW) {
      Serial.println("[BTN2] Starting SCAN (Try 1)");
      solveMode = false;
      pathLength = 0; // Reset path for a fresh scan
      PID_Controller(base_speed, kp, kd);
    }
  }


  if (digitalRead(button3) == LOW) {
    delay(50);
    if (digitalRead(button3) == LOW) {
      Serial.println("[BTN3] Starting SOLVE (Try 2)");
      solveMode = true;
      pathIndex = 0; // Reset index to play back from the beginning
      PID_Controller(base_speed, kp, kd);
    }
  }
}


// ══════════════════════════════════════════════════════════════
//                  [SEC-5]  PID CONTROLLER
// ══════════════════════════════════════════════════════════════


void PID_Controller(int base_speed, int p, int d) {
    
  while (1) {

    if (digitalRead(button1) == LOW) {
      delay(50);
      if (digitalRead(button1) == LOW) {
        stop();
        while (digitalRead(button1) == LOW);
        Serial.println("[PID] Stopped by BTN1");
        return;
      }
    }
    
    read_black_line();

    // Detect turn direction from sensor pattern
    switch (bitSensor) {
      case 0b00001111: direction = "right"; break;
      case 0b00011111: direction = "right"; break;
      case 0b00111111: direction = "right"; break;
    
      case 0b11110000: direction = "left";  break;   
      case 0b11111000: direction = "left";  break;
      case 0b11111100: direction = "left";  break;
    }

    if (sumOnSensor > 0) {
      line_position = (float)sensorWeight / sumOnSensor;
      lastValidPosition = line_position;
    } else {
      line_position = lastValidPosition;
    }

    error = center_position - line_position;

    // ══════════════════════════════════════════════════════════════
    //  1. ALL-BLACK: Stop Box / T-Junction / Cross
    // ══════════════════════════════════════════════════════════════
    if (sumOnSensor >= 6) { // Much more forgiving than bitSensor == 255
      unsigned long startTime = millis();
      motor(base_speed, base_speed);
      while (millis() - startTime < 50) { } // Drive forward into the box/cross
      motor(0, 0);
      delay(40);
      read_black_line();

      // ── STOP BOX CHECK ──
      // If we drove forward 50ms and are STILL seeing massive black, it's the Stop Box!
      if (sumOnSensor >= 6) {
          stop();
          endWhistle();
          return;
      }

      // ── PLAYBACK ENGINE (Try 2) ──
      if (solveMode) {
          if (pathIndex >= pathLength) {
              solveMode = false;
          } else {
              char nextMove = path[pathIndex++];
              if (nextMove == 'R')      { turnRight(turnSpeed, turnSpeed); direction = "straight"; continue; }
              else if (nextMove == 'L') { turnLeft(turnSpeed, turnSpeed);  direction = "straight"; continue; }
              else if (nextMove == 'S') { motor(base_speed, base_speed); delay(80); direction = "straight"; continue; }
          }
      }

      // ── TRY 1 LOGIC ──
      if (sensorDigital[3] == 1 || sensorDigital[4] == 1) {
          turnRight(turnSpeed, turnSpeed);
          direction = "straight";
          continue;
      }

      turnRight(turnSpeed, turnSpeed);
      direction = "straight";
      continue;
    }
   
    // ══════════════════════════════════════════════════════════════
    //  2. RSLB RULE 1: RIGHT TURN INTERCEPTOR
    // ══════════════════════════════════════════════════════════════
    if (direction == "right") {
      motor(base_speed, base_speed); delay(delay_before_turn); motor(0, 0);
      
      // RE-CHECK: Did we just align ourselves into the Stop Box or a Cross?
      read_black_line();
      if (sumOnSensor >= 6) {
          direction = "straight"; // Clear flag
          continue; // Let the Top Handler process the Cross/Stop Box!
      }

      if (solveMode && pathIndex < pathLength) {
          char nextMove = path[pathIndex++];
          if (nextMove == 'R')      { turnRight(turnSpeed, turnSpeed); direction = "straight"; continue; }
          else if (nextMove == 'L') { turnLeft(turnSpeed, turnSpeed);  direction = "straight"; continue; }
          else if (nextMove == 'S') { motor(base_speed, base_speed); delay(80); direction = "straight"; continue; } 
      } else {
          turnRight(turnSpeed, turnSpeed);
          direction = "straight";
          continue;
      }
    }

    // ══════════════════════════════════════════════════════════════
    //  3. RSLB RULE 2: LEFT TURN INTERCEPTOR
    // ══════════════════════════════════════════════════════════════
    if (direction == "left") {
      delay(3);
      read_black_line(); 
      if (sumOnSensor >= 6){
        // Discovered early it's a Cross/Stop Box! Do NOT turn blindly.
        direction = "straight";
        continue; // Let the Top Handler do playback properly!
      }
      
      motor(base_speed, base_speed); delay(delay_before_turn); motor(0, 0); 
      read_black_line(); 

      // RE-CHECK: Did we just align into the Stop Box?
      if (sumOnSensor >= 6) {
          direction = "straight";
          continue;
      }

      if (sensorDigital[3] == 1 || sensorDigital[4] == 1) {
        // Straight line exists! Ignore left, save 'S'
        if (!solveMode && pathLength < 149) { 
            path[pathLength] = 'S'; 
            pathLength++; 
            simplifyPath(); 
        }
        
        if (solveMode && pathIndex < pathLength) {
            char nextMove = path[pathIndex++];
            if (nextMove == 'L') { 
                turnLeft(turnSpeed, turnSpeed); 
                direction = "straight"; 
                continue; 
            }
        }
        
        motor(base_speed, base_speed);
        delay(80); // Ensure clearance
        direction = "straight"; 
        continue; 

      } else {
        if (solveMode && pathIndex < pathLength) {
            char nextMove = path[pathIndex++];
            if (nextMove == 'R')      { turnRight(turnSpeed, turnSpeed); direction = "straight"; continue; }
            else if (nextMove == 'L') { turnLeft(turnSpeed, turnSpeed);  direction = "straight"; continue; }
        } else {
            turnLeft(turnSpeed, turnSpeed);
        }
        direction = "straight"; 
        continue;
      }
    }

    // ══════════════════════════════════════════════════════════════
    //  4. RSLB RULE 3: DEAD END
    // ══════════════════════════════════════════════════════════════
    if (bitSensor == 0) {
      motor(base_speed, base_speed); delay(30); motor(0, 0); 
      read_black_line();
      
      if (bitSensor == 0) { 
        if (solveMode && pathIndex < pathLength) {
            char nextMove = path[pathIndex++];
            if (nextMove == 'R')      { turnRight(turnSpeed, turnSpeed); }
            else if (nextMove == 'L') { turnLeft(turnSpeed, turnSpeed);  }
        } else {
            uTurn(); 
        }
      }
      direction = "straight";
      continue;
    }

    // SAFETY RESET
    if (sensorDigital[0] == 0 && sensorDigital[1] == 0 && sensorDigital[6] == 0 && sensorDigital[7] == 0) {
        direction = "straight"; 
    }

    // ── PID correction ───────────────────────────────────
    derivative               = error - previous_error;
    int correction           = (int)(error * p + derivative * d);
    int left_motor_correction  = base_speed - correction;
    int right_motor_correction = base_speed + correction;
    previous_error           = error;

   motor(left_motor_correction, right_motor_correction);
  }
}
// ══════════════════════════════════════════════════════════════
//                  [SEC-6]  SENSOR READING
// ══════════════════════════════════════════════════════════════


void read_black_line() {
  sumOnSensor  = 0;
  sensorWeight = 0;
  bitSensor    = 0;


  for (int i = 0; i < sensorNumber; i++) {
    selectChannel(i);
    delayMicroseconds(20);
    sensorADC[i] = analogRead(SIG_PIN);


    sensorDigital[i] = (sensorADC[i] > Reference_ADC[i]) ? 1 : 0;


    sumOnSensor  += sensorDigital[i];
    sensorWeight += sensorDigital[i] * WeightValue[i];
    bitSensor    += sensorDigital[i] * bitWeight[(sensorNumber - 1) - i];
  }
}


void selectChannel(int channel) {
  digitalWrite(S0, bitRead(channel, 0));
  digitalWrite(S1, bitRead(channel, 1));
  digitalWrite(S2, bitRead(channel, 2));
  digitalWrite(S3, bitRead(channel, 3));
}


// ══════════════════════════════════════════════════════════════
//            [SEC-7]  SENSOR CALIBRATION & EEPROM
// ══════════════════════════════════════════════════════════════


void calibrateSensor() {
  for (int i = 0; i < 3; i++) {
    digitalWrite(LED_GREEN, HIGH); delay(200);
    digitalWrite(LED_GREEN, LOW);  delay(200);
  }


  for (int i = 0; i < sensorNumber; i++) {
    Max_ADC[i] = 0;
    Min_ADC[i] = 1023;
  }


  // ← FIX: was base_speed * 0.8 = 168, not enough torque for point turn
  int calSpeed = 200;


  int sweepDirs[][2] = {
    { 1, -1 },
    {-1,  1 },
    { 1, -1 },
    {-1,  1 }
  };


  for (int step = 0; step < 4; step++) {
    Serial.print("[CAL] Sweep "); Serial.println(step + 1);


    // ← FIX: full-power kick to break static friction before sweep
    motor(255 * sweepDirs[step][0], 255 * sweepDirs[step][1]);
    delay(50);


    motor(calSpeed * sweepDirs[step][0],
          calSpeed * sweepDirs[step][1]);


    for (int sweep = 0; sweep < 600; sweep++) {
      for (int i = 0; i < sensorNumber; i++) {
        selectChannel(i);
        delayMicroseconds(20);
        sensorADC[i] = analogRead(SIG_PIN);
        if (sensorADC[i] > Max_ADC[i]) Max_ADC[i] = sensorADC[i];
        if (sensorADC[i] < Min_ADC[i]) Min_ADC[i] = sensorADC[i];
      }
      delay(2);
    }


    motor(0, 0);
    delay(300);
  }


  Serial.print("[CAL] Reference: ");
  for (int i = 0; i < sensorNumber; i++) {
    Reference_ADC[i] = (Max_ADC[i] + Min_ADC[i]) / 2;
    EEPROM.write(i,                      Reference_ADC[i] / 4);  delay(5);
    EEPROM.write(i + sensorNumber,       Max_ADC[i] / 4);        delay(5);
    EEPROM.write(i + (sensorNumber * 2), Min_ADC[i] / 4);        delay(5);
    Serial.print(Reference_ADC[i]); Serial.print(" ");
  }
  Serial.println();
  EEPROM.commit();


  for (int i = 0; i < 5; i++) {
    digitalWrite(LED_GREEN, HIGH); delay(80);
    digitalWrite(LED_GREEN, LOW);  delay(80);
  }
}


void LoadCalibration() {
  Serial.print("[CAL] Loaded → Ref: ");
  for (int i = 0; i < sensorNumber; i++) {
    Reference_ADC[i] = EEPROM.read(i)                      * 4;
    Max_ADC[i]       = EEPROM.read(i + sensorNumber)       * 4;
    Min_ADC[i]       = EEPROM.read(i + (sensorNumber * 2)) * 4;
    Serial.print(Reference_ADC[i]); Serial.print(" ");
  }
  Serial.println();
}


// ══════════════════════════════════════════════════════════════
//                  [SEC-8]  MOTOR CONTROL
// ══════════════════════════════════════════════════════════════


void motor(int LPWM, int RPWM) {
  if (LPWM >= 0) { digitalWrite(left_motor_forward,  HIGH); digitalWrite(left_motor_backward, LOW); }
  else           { digitalWrite(left_motor_forward,  LOW);  digitalWrite(left_motor_backward, HIGH); }


  if (RPWM >= 0) { digitalWrite(right_motor_forward,  HIGH); digitalWrite(right_motor_backward, LOW); }
  else           { digitalWrite(right_motor_forward,  LOW);  digitalWrite(right_motor_backward, HIGH); }


  analogWrite(left_motor_speed,  abs(constrain(LPWM, -255, 255)));
  analogWrite(right_motor_speed, abs(constrain(RPWM, -255, 255)));
}


void stop()      { motor(0, 0); }
void hard_stop() { while (1) motor(0, 0); }


// ══════════════════════════════════════════════════════════════
//                  [SEC-9]  TURN FUNCTIONS & MAZE BRAIN
// ══════════════════════════════════════════════════════════════


void simplifyPath() {
  // Only optimize if we have at least 3 moves and the middle one is a Dead End ('B')
  if (pathLength < 3 || path[pathLength - 2] != 'B') return;

  char totalTurn = path[pathLength - 3];  
  char deadEnd   = path[pathLength - 2];  
  char nextTurn  = path[pathLength - 1];  

  char replacement = ' ';

  // Strict RSLB substitution logic matrix
  if      (totalTurn == 'R' && nextTurn == 'R') replacement = 'S';
  else if (totalTurn == 'R' && nextTurn == 'S') replacement = 'L';
  else if (totalTurn == 'L' && nextTurn == 'R') replacement = 'B';
  else if (totalTurn == 'S' && nextTurn == 'R') replacement = 'L';
  else if (totalTurn == 'S' && nextTurn == 'S') replacement = 'B';
  else if (totalTurn == 'R' && nextTurn == 'L') replacement = 'B';
  else if (totalTurn == 'L' && nextTurn == 'L') replacement = 'S';
  else if (totalTurn == 'L' && nextTurn == 'S') replacement = 'R';
  else if (totalTurn == 'S' && nextTurn == 'L') replacement = 'R';
  
  if (replacement != ' ') {
    path[pathLength - 3] = replacement; 
    pathLength -= 2;                    
  }
}


void turnRight(int L, int R) {
  // Record the move during SCAN mode!
  if (!solveMode && pathLength < 149) { path[pathLength] = 'R'; pathLength++; simplifyPath(); }


  motor(L, -R);
  delay(TURN_KICK_MS); // Start the turn


  unsigned long timeout = millis();


  // ── PHASE 1: Spin until we LEAVE the current line ──────────
  while (1) {
    read_black_line();
    if (sensorDigital[3] == 0 && sensorDigital[4] == 0) break;
    if (millis() - timeout > TURN_TIMEOUT_MS) break;
  }


  // ── PHASE 2: Spin until we FIND the new right-hand line ────
  while (1) {
    read_black_line();
    if (sensorDigital[3] == 1 || sensorDigital[4] == 1) break;
    if (millis() - timeout > TURN_TIMEOUT_MS) break;  
  }


  motor(-L, R);
  delay(25);
  motor(0, 0);


  direction = "straight";
}


void turnLeft(int L, int R) {
  // Record the move during SCAN mode!
  if (!solveMode && pathLength < 149) { path[pathLength] = 'L'; pathLength++; simplifyPath(); }


  motor(-L, R);
  delay(TURN_KICK_MS-30);


  unsigned long timeout = millis();


  // ── PHASE 1: Spin until we LEAVE the current line ──────────
  while (1) {
    read_black_line();
    if (sensorDigital[3] == 0 && sensorDigital[4] == 0) break;
    if (millis() - timeout > TURN_TIMEOUT_MS) break;
  }


  // ── PHASE 2: Spin until we FIND the new left-hand line ─────
  while (1) {
    read_black_line();
    if (sensorDigital[3] == 1 || sensorDigital[4] == 1) break;
    if (millis() - timeout > TURN_TIMEOUT_MS) break;  
  }


  motor(L, -R);
  delay(25);
  motor(0, 0);


  direction = "straight";
}


void uTurn() {
  // Record the Dead End during SCAN mode!
  if (!solveMode && pathLength < 149) { path[pathLength] = 'B'; pathLength++; simplifyPath(); }


  int uTurnSpeedL =120 ;  
  int uTurnTurnSpeedR = 230;
  int U_TURN_KICK_MS = 200;


  motor(uTurnSpeedL, -uTurnTurnSpeedR);
  delay(U_TURN_KICK_MS);


  unsigned long timeout = millis();
  while (1) {
    read_black_line();
    if (sensorDigital[3] == 1 || sensorDigital[4] == 1) break;
    if (millis() - timeout > TURN_TIMEOUT_MS) break;  
  }


  motor(-uTurnSpeedL, uTurnTurnSpeedR);
  delay(50);
  motor(0, 0);


  direction = "straight";
}


// ══════════════════════════════════════════════════════════════
//              [SEC-10]  COLOR SENSOR (TCS3472)
// ══════════════════════════════════════════════════════════════


void checkColor() {
  uint16_t r, g, b, c;
  tcs.getRawData(&r, &g, &b, &c);


  uint8_t R = (c > 0) ? (uint8_t)((r * 255UL) / c) : 0;
  uint8_t G = (c > 0) ? (uint8_t)((g * 255UL) / c) : 0;
  uint8_t B = (c > 0) ? (uint8_t)((b * 255UL) / c) : 0;


  bool isGreen = (R < GREEN_R_MAX && G > GREEN_G_MIN && B < GREEN_B_MAX);
  bool isRed   = (R > RED_R_MIN   && G < RED_G_MAX   && B < RED_B_MAX);


  if (isGreen) {
    lastColor = COLOR_GREEN;
    digitalWrite(LED_GREEN, HIGH);
    digitalWrite(LED_RED,   LOW);
  } else if (isRed) {
    lastColor = COLOR_RED;
    digitalWrite(LED_RED,   HIGH);
    digitalWrite(LED_GREEN, LOW);
  } else {
    lastColor = COLOR_NONE;
    digitalWrite(LED_GREEN, LOW);
    digitalWrite(LED_RED,   LOW);
  }
}


// ══════════════════════════════════════════════════════════════
//              [SEC-11]  BUZZER — END WHISTLE
// ══════════════════════════════════════════════════════════════


#define WHISTLE_FREQ  2000


void endWhistle() {
  for (int i = 0; i < 3; i++) {
    tone(BUZZER, WHISTLE_FREQ, 200);
    delay(380);
  }
  delay(200);
  tone(BUZZER, WHISTLE_FREQ, 1500);
  delay(1600);
  noTone(BUZZER);
}


// ══════════════════════════════════════════════════════════════
//                [SEC-12]  DEBUG / UTILITY
// ══════════════════════════════════════════════════════════════


void printDebugLine() {
  read_black_line();


  Serial.print("IR[ ");
  for (int i = 0; i < sensorNumber; i++) {
    Serial.print(sensorDigital[i]);
    Serial.print(" ");
  }
  Serial.print("]  ");


  Serial.print("COL=");
  if (lastColor == COLOR_GREEN)      Serial.print("GRN ");
  else if (lastColor == COLOR_RED)   Serial.print("RED ");
  else                                Serial.print("--- ");


  Serial.print("DIR=");
  Serial.print(direction);


  Serial.print("  BTN1="); Serial.print(digitalRead(button1) == LOW ? "P" : "o");
  Serial.print(" BTN2=");  Serial.print(digitalRead(button2) == LOW ? "P" : "o");
  Serial.print(" BTN3=");  Serial.print(digitalRead(button3) == LOW ? "P" : "o");
  Serial.println();
}


void printColor() {
  while (1) {
    uint16_t r, g, b, c;
    tcs.getRawData(&r, &g, &b, &c);
    uint8_t R = (c > 0) ? (uint8_t)((r * 255UL) / c) : 0;
    uint8_t G = (c > 0) ? (uint8_t)((g * 255UL) / c) : 0;
    uint8_t B = (c > 0) ? (uint8_t)((b * 255UL) / c) : 0;
    Serial.print("R="); Serial.print(R);
    Serial.print("  G="); Serial.print(G);
    Serial.print("  B="); Serial.print(B);
    Serial.print("  Clear="); Serial.println(c);
    delay(200);
  }
}


void sensor_value_test() {
  while (1) {
    read_black_line();
    for (int i = 0; i < sensorNumber; i++) {
      Serial.print(sensorADC[i]); Serial.print("  ");
    }
    Serial.println();
  }
}




