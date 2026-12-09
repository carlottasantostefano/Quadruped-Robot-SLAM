#ifndef ARDUINO_AVR_MEGA2560
#error Wrong board. Please choose "Arduino Mega or Mega 2560"
#endif

#include <Wire.h>
#include <Servo.h>
#include <FNQR.h>
#include <Adafruit_VL53L0X.h>

// ======================================================
// FREENOVE QUADRUPED + SERVO + VL53L0X + WIFI
//
// MOVIMENTI:
//   via protocollo binario Freenove
//
// SCANSIONE:
//   via comando custom requestScanPacket = 40
//   risposta: PKT,d1,d2,...,d21,1
// ======================================================

// -------------------- Objects --------------------
FNQR robot;
Servo scanServo;
Adafruit_VL53L0X lox = Adafruit_VL53L0X();

// -------------------- Pins --------------------
#define SERVO_PIN 28

// -------------------- Debug Serial --------------------
const long SERIAL_BAUD = 115200;

// ======================================================
// SCAN CONFIG - 21 raggi
// ======================================================
const int NUM_SCAN_ANGLES = 21;

const int SERVO_ANGLES[NUM_SCAN_ANGLES] = {
  0, 9, 18, 27, 36, 45, 54, 63, 72, 81, 90,
  99, 108, 117, 126, 135, 144, 153, 162, 171, 180
};

const int LOGICAL_ANGLES[NUM_SCAN_ANGLES] = {
  -90, -81, -72, -63, -54, -45, -36, -27, -18, -9, 0,
   9,  18,  27,  36,  45,  54,  63,  72,  81,  90
};

// ======================================================
// TIMING
// ======================================================
const unsigned long SERVO_SETTLE_MS = 250;
const unsigned long BETWEEN_RAYS_MS = 40;

// ======================================================
// DISTANCE FILTER
// ======================================================
const int INVALID_DISTANCE_MM   = 9999;
const int MAX_VALID_DISTANCE_MM = 2000;

// ======================================================
// VL53L0X -> read distance in mm
// ======================================================
int readDistanceMM()
{
  VL53L0X_RangingMeasurementData_t measure;
  lox.rangingTest(&measure, false);

  int d = (int)measure.RangeMilliMeter;

  if (d <= 0 || d > MAX_VALID_DISTANCE_MM) {
    return INVALID_DISTANCE_MM;
  }

  return d;
}

// ======================================================
// Median filter of 3 readings
// ======================================================
int median3(int a, int b, int c)
{
  if ((a <= b && b <= c) || (c <= b && b <= a)) return b;
  if ((b <= a && a <= c) || (c <= a && a <= b)) return a;
  return c;
}

int readFilteredDistanceMM()
{
  int a = readDistanceMM();
  delay(8);
  int b = readDistanceMM();
  delay(8);
  int c = readDistanceMM();

  return median3(a, b, c);
}

// ======================================================
// Costruisce il pacchetto scansione:
// PKT,d1,d2,...,d21,1
//
// Questa funzione viene chiamata dalla libreria patchata
// in FNQRComm.cpp quando arriva il comando custom 40.
// ======================================================
String buildScanPacketWiFi()
{
  int distances[NUM_SCAN_ANGLES];

  for (int i = 0; i < NUM_SCAN_ANGLES; i++) {
    scanServo.write(SERVO_ANGLES[i]);
    delay(SERVO_SETTLE_MS);

    distances[i] = readFilteredDistanceMM();

    delay(BETWEEN_RAYS_MS);
  }

  scanServo.write(90);

  String msg = "PKT";
  for (int i = 0; i < NUM_SCAN_ANGLES; i++) {
    msg += ",";
    msg += String(distances[i]);
  }
  msg += ",1\r\n";

  return msg;
}

// ======================================================
// Setup
// ======================================================
void setup()
{
  Serial.begin(SERIAL_BAUD);
  Serial.println("SETUP PARTITO");

  Wire.begin();

  // WiFi Freenove
  robot.SetWiFi("RobotSLAM", "CHANGE_ME_123");
  robot.SetWiFiChannel(2);
  robot.Start(true);

  Serial.println("ROBOT START OK");

  scanServo.attach(SERVO_PIN);
  scanServo.write(90);
  delay(300);

  if (!lox.begin()) {
    Serial.println("VL53L0X ERR");
    while (1) {
      delay(100);
    }
  }

  Serial.println("VL53L0X OK");
  Serial.println("READY");
}

// ======================================================
// Main loop
// ======================================================
void loop()
{
  robot.Update();
}