#include <Arduino.h>
#include <Wire.h>
#include <MS5837.h>
#include <Adafruit_NeoPixel.h>
#include <SoftwareSerial.h>
#include "PID.h"
/* ================= AS32 ================= */
#define AS32_RX 2
#define AS32_TX 3
SoftwareSerial as32(AS32_RX, AS32_TX);

/* ================= Motor ================= */
#define IN1_PIN 4
#define IN2_PIN 8
#define PWM_PIN 5

/* ================= RGB LED ================= */
#define LED_PIN 6
#define LED_COUNT 12
Adafruit_NeoPixel led(LED_COUNT, LED_PIN, NEO_GRB + NEO_KHZ800);

/* ================= Sensors ================= */
#define LDR_PIN A0

/* ================= Ultrasonic Sensor ================= */
#define TRIG_PIN 9
#define ECHO_PIN 7
#define SAFETY_DISTANCE_CM 4
#define MAX_DISTANCE_CM 10

/* ================= Mission ================= */
#define TARGET_DEPTH 1.5
#define DATA_INTERVAL 5000
#define MAX_DATA_POINTS 10
#define MAX_DEPTH_ERROR 0.3
#define MISSION_TIMEOUT 360000

/* ================= PID ================= */
float Kp = 30, Ki = 0, Kd = 0;
float integral = 0, prevErr = 0;
unsigned long lastPID = 0;

IncrementPID pid_v(0.15,0.02,0.0,-150,150);
IncrementPID pid_d(0.8,0.02,0.1,-1,1);
/* ================= Pressure Sensor ================= */
MS5837 sensor;

/* ================= Data ================= */
struct DataPoint {
  unsigned long t;
  float p;
  float d;
};
DataPoint dataBuf[MAX_DATA_POINTS];
int dataIdx = 0;

/* ================= Last good readings ================= */
float last_good_depth    = 0.0;
float last_good_pressure = 1013.0;   

/* ================= LED ================= */
void setLED(uint8_t r, uint8_t g, uint8_t b) {
  for (int i = 0; i < LED_COUNT; i++)
    led.setPixelColor(i, led.Color(r, g, b));
  led.show();
}

void blinkGreenTwice() {
  for (int i = 0; i < 2; i++) {
    setLED(0, 255, 0); delay(200);
    setLED(0, 0, 0);   delay(200);
  }
}

/* ================= Motor ================= */
void motorStop() {
  digitalWrite(IN1_PIN, LOW);
  digitalWrite(IN2_PIN, LOW);
  analogWrite(PWM_PIN, 0);
}
void motorDown(int pwm) {
  digitalWrite(IN1_PIN, HIGH);
  digitalWrite(IN2_PIN, LOW);
  analogWrite(PWM_PIN, pwm);
}
void motorUp(int pwm) {
  digitalWrite(IN1_PIN, LOW);
  digitalWrite(IN2_PIN, HIGH);
  analogWrite(PWM_PIN, pwm);
}

void motorCtrl(float pwm) 
  {
    int pwm_i = abs((int)pwm);
    if(pwm>0.01) 
    {
      digitalWrite(IN1_PIN, LOW);
      digitalWrite(IN2_PIN, HIGH);
      analogWrite(PWM_PIN, pwm_i);
    }
    else if(pwm<0.01) 
    {
      digitalWrite(IN1_PIN, HIGH);
      digitalWrite(IN2_PIN, LOW);
      analogWrite(PWM_PIN, pwm_i);
    }
    else
    {
       digitalWrite(IN1_PIN, LOW);
      digitalWrite(IN2_PIN, LOW);
      analogWrite(PWM_PIN, 0);
    }
  }
/* ================= I2C Soft Reset ================= */
void i2cSoftReset() {
  pinMode(A5, OUTPUT);
  digitalWrite(A5, HIGH);
  delayMicroseconds(10);
  for (int i = 0; i < 10; i++) {
    digitalWrite(A5, LOW);  delayMicroseconds(10);
    digitalWrite(A5, HIGH); delayMicroseconds(10);
  }
  pinMode(A5, INPUT);
  Wire.end();
  delay(10);
  Wire.begin();
  Wire.setClock(100000);
  delay(50);  
  if (!sensor.init()) {
    Serial.println("Sensor re-init failed after reset!");
  } else {
    sensor.setModel(MS5837::MS5837_30BA);
    sensor.setFluidDensity(997);
    delay(100);
    sensor.read();
    Serial.println("I2C soft reset done");
  }
}

/* ================= Safe Depth Reading ================= */

bool getReadingSafe(float &out_depth, float &out_pressure) {
  sensor.read();
  float pressure = sensor.pressure();
  float depth_raw = sensor.depth();

  bool valid = !(pressure < 600 || pressure > 4000 || isnan(pressure)
                 || depth_raw > 50.0 || depth_raw < -10.0);

  if (!valid) {
    Serial.print("SENSOR ANOMALY! P="); Serial.print(pressure);
    Serial.print(" mbar  D="); Serial.print(depth_raw);
    Serial.println(" → retrying...");
    delay(30);
    sensor.read();
    pressure  = sensor.pressure();
    depth_raw = sensor.depth();
    valid = !(pressure < 600 || pressure > 4000 || isnan(pressure)
              || depth_raw > 50.0 || depth_raw < -10.0);
  }

  if (!valid) {
    Serial.println("Retry failed → I2C soft reset, using last good values");
    i2cSoftReset();
    out_depth    = last_good_depth;
    out_pressure = last_good_pressure;
    return false;
  }

  if (depth_raw < 0) depth_raw = 0;
  last_good_depth    = depth_raw;
  last_good_pressure = pressure;
  out_depth          = depth_raw;
  out_pressure       = pressure;
  return true;
}

/* ================= Ultrasonic ================= */
float getUltrasonicDistance() {
  digitalWrite(TRIG_PIN, LOW);  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH); delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  long duration = pulseIn(ECHO_PIN, HIGH, 30000);
  float distance = (duration * 0.0343) / 2.0;
  if (distance <= 0 || distance > 400) return 999.0;
  return distance;
}

bool ultraFarStop() {
  float d = getUltrasonicDistance();
  if (d > MAX_DISTANCE_CM) {
    Serial.println("ULTRASONIC FAR DETECTED -> EMERGENCY STOP");
    motorStop();
    return true;
  }
  return false;
}

/* ================= PID ================= */
// float pid(float target, float now) {
//   unsigned long t = millis();
//   float dt =(float)(t - lastPID) / 1000.0;
//   if (dt <= 0) dt = 0.01;
//   lastPID = t;
//   float err = target - now;
//   integral += err * dt;
//   float derivative = (err - prevErr) / dt;
//   prevErr = err;
//   return Kp * err + Ki * integral + Kd * derivative;
// }

/* ================= Time ================= */
String formatTime(unsigned long ms) {
  unsigned long totalSeconds = ms / 1000;
  int hours   = (totalSeconds / 3600) % 24;
  int minutes = (totalSeconds % 3600) / 60;
  int seconds = totalSeconds % 60;
  char buf[20];
  sprintf(buf, "%d:%02d:%02d UTC", hours, minutes, seconds);
  return String(buf);
}

/* ================= Packet ================= */
String formatPacket(DataPoint dp) {
  char buf[100];
  String timeStr = formatTime(dp.t);
  char pStr[10], dStr[10];
  dtostrf(dp.p / 10.0, 4, 1, pStr);
  dtostrf(dp.d, 4, 2, dStr);
  sprintf(buf, "EX03 %s %s kpa %s meter", timeStr.c_str(), pStr, dStr);
  return String(buf);
}

/* ================= Setup ================= */
void setup() {
  Serial.begin(115200);
  as32.begin(9600);

  pinMode(IN1_PIN, OUTPUT);
  pinMode(IN2_PIN, OUTPUT);
  pinMode(PWM_PIN, OUTPUT);
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  led.begin();
  led.setBrightness(40);
  setLED(255, 255, 255);

  Wire.begin();
  Wire.setClock(100000);

 
  int initTries = 0;
  while (!sensor.init() && initTries < 5) {
    Serial.println("Sensor init failed, retrying...");
    delay(500);
    initTries++;
  }
  sensor.setModel(MS5837::MS5837_30BA);
  sensor.setFluidDensity(997);

  
  Serial.println("Warming up sensor...");
  for (int i = 0; i < 5; i++) {
    delay(100);
    sensor.read();
  }
  Serial.print("Surface pressure: ");
  Serial.print(sensor.pressure());
  Serial.println(" mbar");
  Serial.print("Surface depth (should be ~0): ");
  Serial.print(sensor.depth(), 3);
  Serial.println(" m");

  // seed last_good values with the surface reading
  last_good_pressure = sensor.pressure();
  last_good_depth    = 0.0;

  Serial.println("Reset");
  setLED(255, 255, 255);

  while (analogRead(LDR_PIN) < 500) {
    
    motorDown(100);
  }
  motorStop();
  Serial.println("BUOYANCY ENGINE READY");
}

/* ================= Loop ================= */
    float initDepth=0, initPressure;
void loop() {
  if (!as32.available()) return;

  String cmd = as32.readStringUntil('\n');
  cmd.trim();
  Serial.print("CMD = ");
  Serial.println(cmd);

  if (cmd == "START") {

    /* ===== Stage 1 ===== */
    Serial.println("Stage 1 - Initial Reading");
    setLED(128, 0, 128);
    delay(100);

   
   // float initDepth, initPressure;
    bool initOK = getReadingSafe(initDepth, initPressure);

    DataPoint dp0;
    dp0.t = millis();
    dp0.p = initPressure;
    dp0.d = initDepth;

    if (!initOK || dp0.p < 600 || dp0.p > 4000 || isnan(dp0.p)
        || dp0.d < 0 || dp0.d > 50) {
      as32.println("EX03 INITIAL_READ_ERROR");
    } else {
      as32.println(formatPacket(dp0));
      Serial.println("Initial packet sent successfully");
    }

    /* ===== Stage 2 ===== */
    Serial.println("Stage 2 - PID Control");
    setLED(0, 255, 0);

    dataIdx = 0;
    integral = prevErr = 0;
    lastPID = millis();

    unsigned long lastData    = 0;
    unsigned long missionStart = millis();
    const unsigned long LDR_IGNORE_PERIOD = 30000;
    unsigned long ldrIgnoreUntil = missionStart + LDR_IGNORE_PERIOD;

    while (dataIdx < MAX_DATA_POINTS) {
       
      
     

      bool ldrIsDark = (analogRead(LDR_PIN) > 500);
      if (ldrIsDark && millis() >= ldrIgnoreUntil) break;

      float usDistance = getUltrasonicDistance();
      if (usDistance < SAFETY_DISTANCE_CM) break;

      if (millis() - missionStart > MISSION_TIMEOUT) break;

      
      float d, p;
      getReadingSafe(d, p);
      d=d-initDepth;
      double err_d = TARGET_DEPTH - (double)d;
      //float out = pid(TARGET_DEPTH, d);
      
      double motor_th =pid_d.pid(err_d);
      double motor_pwm=0.0;
      if(motor_th>0.01) motor_pwm=15+motor_th*20;
      if(motor_th<-0.01) motor_pwm=-15+motor_th*20;

      if (abs(d - TARGET_DEPTH) <= MAX_DEPTH_ERROR)
        setLED(0, 0, 255);
      else
        setLED(255, 165, 0);
        
      // int pwm = abs(out) * 1;
      // if (pwm > 0 && pwm < 15) pwm = 0;
      // if (pwm > 200) pwm = 200;

      Serial.print("Depth: ");  Serial.print(d, 3);
      Serial.print(" | P: ");   Serial.print(p, 1);
      Serial.print(" mbar | PID: "); Serial.print(motor_pwm, 3);
      Serial.print(" | PWM: "); Serial.println(abs(motor_pwm));

      // if (abs(out) < 0.5)  motorStop();
      // else if (out > 0)    motorUp(pwm);
      // else                 motorDown(pwm);
      motorCtrl(motor_pwm);

      
      if (millis() - lastData >= DATA_INTERVAL) {
        if (abs(d - TARGET_DEPTH) <= MAX_DEPTH_ERROR) {
          dataBuf[dataIdx++] = { millis(), p, d };
          blinkGreenTwice();
        }
        lastData = millis();
      }

      delay(200);
    }

    /* ===== Final Stage ===== */
    setLED(255, 0, 0);
    while (analogRead(LDR_PIN) < 500) {
      
      motorDown(100);
    }
    motorStop();
    Serial.println("MISSION COMPLETE");
  }

  else if (cmd == "SEND_DATA") {
    for (int i = 0; i < dataIdx; i++) {
      as32.println(formatPacket(dataBuf[i]));
      delay(150);
    }
    as32.println("COMPLETE");
  }
}