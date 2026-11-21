#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <Servo.h>

// Course wiring and ax,az,gy protocol. Upload only if the lab TA approves.
Adafruit_MPU6050 mpu;
Servo esc;
const int idle = 1000;
const int maxPulse = 1150;
const unsigned long commandTimeoutMs = 200;
unsigned long lastCommandMs = 0;
int command = 0;
byte digits = 0;
bool malformed = false;

void setup() {
  Serial.begin(115200);
  Wire.begin();
  esc.writeMicroseconds(idle);
  esc.attach(9);
  if (!mpu.begin(0x68) && !mpu.begin(0x69)) {
    Serial.println("MPU6050_FAIL");
    while (true) {}
  }
  mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
  mpu.setGyroRange(MPU6050_RANGE_500_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
  delay(5000);
  Serial.println("READY_WATCHDOG");
  lastCommandMs = millis();
}

void loop() {
  for (byte processed = 0; processed < 32 && Serial.available() > 0; ++processed) {
    char c = Serial.read();
    if (c == '\n') {
      if (!malformed && digits == 4 && command >= idle && command <= maxPulse) {
        esc.writeMicroseconds(command);
        lastCommandMs = millis();
      } else {
        esc.writeMicroseconds(idle);
      }
      command = 0;
      digits = 0;
      malformed = false;
    } else if (c >= '0' && c <= '9' && digits < 4) {
      command = command * 10 + c - '0';
      ++digits;
    } else if (c != '\r') {
      malformed = true;
    }
  }
  if (millis() - lastCommandMs >= commandTimeoutMs) {
    esc.writeMicroseconds(idle);
  }
  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);
  Serial.print(a.acceleration.x, 4);
  Serial.print(',');
  Serial.print(a.acceleration.z, 4);
  Serial.print(',');
  Serial.println(g.gyro.y, 4);
  delay(5);
}
