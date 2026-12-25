/*
 * Single-Unit Flight Controller — Standard (Non-CAM) ESP32-S3-DevKitC-1 N16R8
 * --------------------------------------------------------------------------
 * Hardware (matches esp32_s3_drone CAD/URDF):
 *   - MCU       : ESP32-S3-DevKitC-1 N16R8 (16MB Flash, 8MB OPI PSRAM)
 *   - Motors    : 4x 720 (7x20mm) coreless brushed motors
 *                 FL & RR = CW, FR & RL = CCW
 *   - Drivers   : 4x bare BD135 NPN TO-126 low-side switches
 *                 (each with 150-220 ohm base resistor, 10k pull-down,
 *                  and 1N5819 Schottky flyback diode across motor!)
 *   - IMU       : MPU6050 (GY-521) on I2C (SDA=GPIO 8, SCL=GPIO 9)
 *   - Battery   : 1S LiPo (3.7V nom / 4.2V full) + 470uF low-ESR cap on motor rail
 *
 * CRITICAL SAFETY & PIN NOTES:
 *   - Avoid GPIO 35, 36, 37 (reserved internally for OPI PSRAM on N16R8!).
 *   - BD135 absolute max Ic = 1.5 A. 720 motors can spike 1.5-2.5 A on stall.
 *     Bench-test props OFF first, keep MAX_DUTY conservative (<= 65%) until
 *     actual motor current & BD135 temperature are measured.
 *   - Arduino IDE: Board = ESP32S3 Dev Module | PSRAM = OPI PSRAM | Flash = 16MB
 *
 * Serial Commands (115200 baud, newline):
 *   a        -> ARM (props clear!)
 *   d        -> DISARM (all motors 0%)
 *   t <0-65> -> Set base throttle % (e.g. "t 25")
 *   m <0-3> <0-50> -> Bench-test ONE motor (0=FL,1=FR,2=RL,3=RR)
 *   s        -> Print IMU angles & motor duties
 */

#include <Wire.h>

// Safe GPIOs on ESP32-S3 N16R8 (avoids USB 19/20, strapping 0/3/45/46, PSRAM 35-37)
const int PIN_MOTOR_FL = 4;   // CW
const int PIN_MOTOR_FR = 5;   // CCW
const int PIN_MOTOR_RL = 6;   // CCW
const int PIN_MOTOR_RR = 7;   // CW
const int PIN_SDA = 8;
const int PIN_SCL = 9;

const int MOTOR_PINS[4] = {PIN_MOTOR_FL, PIN_MOTOR_FR, PIN_MOTOR_RL, PIN_MOTOR_RR};
const char* MOTOR_NAMES[4] = {"FL(CW)", "FR(CCW)", "RL(CCW)", "RR(CW)"};

// 20 kHz LEDC PWM (above audible whine), 8-bit resolution (0..255)
const int PWM_FREQ_HZ = 20000;
const int PWM_RES_BITS = 8;
const int MAX_DUTY_PCT = 65;   // Conservative cap for bare BD135 thermal/current margin

// MPU6050 I2C
const uint8_t MPU_ADDR = 0x68;
float roll_deg = 0.0f, pitch_deg = 0.0f;
float gx_bias = 0.0f, gy_bias = 0.0f, gz_bias = 0.0f;

// Simple PD attitude stabilizer gains (tune with tethered rig before free flight!)
float kp_rp = 1.6f;
float kd_rp = 0.14f;
float kp_yaw = 0.8f;

bool armed = false;
float base_throttle_pct = 0.0f;
int motor_duty_pct[4] = {0, 0, 0, 0};
bool bench_mode = false;
unsigned long last_us = 0;
unsigned long last_log_ms = 0;

void write_motor_pct(int idx, float pct) {
  pct = constrain(pct, 0.0f, (float)MAX_DUTY_PCT);
  motor_duty_pct[idx] = (int)roundf(pct);
  uint32_t duty = (uint32_t)lroundf((pct / 100.0f) * 255.0f);
  ledcWrite(MOTOR_PINS[idx], duty);
}

void all_motors_off() {
  for (int i = 0; i < 4; i++) write_motor_pct(i, 0.0f);
}

bool mpu_write(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

bool mpu_read_raw(int16_t& ax, int16_t& ay, int16_t& az, int16_t& gx, int16_t& gy, int16_t& gz) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)MPU_ADDR, 14) != 14) return false;
  ax = (Wire.read() << 8) | Wire.read();
  ay = (Wire.read() << 8) | Wire.read();
  az = (Wire.read() << 8) | Wire.read();
  Wire.read(); Wire.read(); // skip temp
  gx = (Wire.read() << 8) | Wire.read();
  gy = (Wire.read() << 8) | Wire.read();
  gz = (Wire.read() << 8) | Wire.read();
  return true;
}

void calibrate_gyro() {
  long sx = 0, sy = 0, sz = 0;
  int16_t ax, ay, az, gx, gy, gz;
  int n = 0;
  for (int i = 0; i < 200; i++) {
    if (mpu_read_raw(ax, ay, az, gx, gy, gz)) {
      sx += gx; sy += gy; sz += gz; n++;
    }
    delay(4);
  }
  if (n > 0) {
    gx_bias = (sx / (float)n) / 131.0f;
    gy_bias = (sy / (float)n) / 131.0f;
    gz_bias = (sz / (float)n) / 131.0f;
  }
}

void handle_serial() {
  if (!Serial.available()) return;
  String line = Serial.readStringUntil('\n');
  line.trim();
  if (line.length() == 0) return;

  if (line == "a") {
    armed = true;
    bench_mode = false;
    Serial.println("[ARMED] Motors enabled (stay clear of props).");
  } else if (line == "d") {
    armed = false;
    bench_mode = false;
    base_throttle_pct = 0.0f;
    all_motors_off();
    Serial.println("[DISARMED] All motors 0%.");
  } else if (line.startsWith("t ")) {
    base_throttle_pct = constrain(line.substring(2).toFloat(), 0.0f, (float)MAX_DUTY_PCT);
    bench_mode = false;
    Serial.printf("Base throttle -> %.1f%%\n", base_throttle_pct);
  } else if (line.startsWith("m ")) {
    int sp = line.indexOf(' ', 2);
    if (sp > 2) {
      int idx = line.substring(2, sp).toInt();
      float pct = constrain(line.substring(sp + 1).toFloat(), 0.0f, 50.0f);
      if (idx >= 0 && idx < 4 && armed) {
        bench_mode = true;
        all_motors_off();
        write_motor_pct(idx, pct);
        Serial.printf("Bench %s -> %.1f%%\n", MOTOR_NAMES[idx], pct);
      }
    }
  } else if (line == "s") {
    Serial.printf("armed=%d thr=%.1f%% roll=%.2f pitch=%.2f | FL=%d FR=%d RL=%d RR=%d\n",
                  armed, base_throttle_pct, roll_deg, pitch_deg,
                  motor_duty_pct[0], motor_duty_pct[1], motor_duty_pct[2], motor_duty_pct[3]);
  }
}

void setup() {
  Serial.begin(115200);
  delay(300);

  // Attach 20 kHz LEDC PWM (ESP32 Arduino Core 3.x API)
  for (int i = 0; i < 4; i++) {
    ledcAttach(MOTOR_PINS[i], PWM_FREQ_HZ, PWM_RES_BITS);
    write_motor_pct(i, 0.0f);
  }

  Wire.begin(PIN_SDA, PIN_SCL, 400000);
  if (mpu_write(0x6B, 0x00) && mpu_write(0x1B, 0x00) && mpu_write(0x1C, 0x00)) {
    calibrate_gyro();
    Serial.println("MPU6050 ready & gyro calibrated.");
  } else {
    Serial.println("WARNING: MPU6050 not responding on 0x68 (check SDA=8, SCL=9).");
  }

  last_us = micros();
  Serial.println("STD Single-Unit ready. Commands: a (arm), d (disarm), t <0-65>, m <0-3> <pct>, s (status)");
}

void loop() {
  handle_serial();

  unsigned long now_us = micros();
  float dt = (now_us - last_us) * 1e-6f;
  if (dt < 0.004f) return; // ~250 Hz control loop
  last_us = now_us;

  int16_t ax_r, ay_r, az_r, gx_r, gy_r, gz_r;
  float gx = 0.0f, gy = 0.0f, gz = 0.0f;
  if (mpu_read_raw(ax_r, ay_r, az_r, gx_r, gy_r, gz_r)) {
    float ax = ax_r / 16384.0f, ay = ay_r / 16384.0f, az = az_r / 16384.0f;
    gx = gx_r / 131.0f - gx_bias;
    gy = gy_r / 131.0f - gy_bias;
    gz = gz_r / 131.0f - gz_bias;
    float acc_roll  = atan2f(ay, az) * 57.2958f;
    float acc_pitch = atan2f(-ax, sqrtf(ay * ay + az * az)) * 57.2958f;
    roll_deg  = 0.98f * (roll_deg + gx * dt) + 0.02f * acc_roll;
    pitch_deg = 0.98f * (pitch_deg + gy * dt) + 0.02f * acc_pitch;
  }

  if (!armed) {
    all_motors_off();
    return;
  }
  if (bench_mode) return;

  if (base_throttle_pct < 2.0f) {
    all_motors_off();
    return;
  }

  // Quad-X mixer (FL=CW, FR=CCW, RL=CCW, RR=CW)
  float roll_corr  = kp_rp * (-roll_deg)  - kd_rp * gx;
  float pitch_corr = kp_rp * (-pitch_deg) - kd_rp * gy;
  float yaw_corr   = kp_yaw * (-gz);

  float fl = base_throttle_pct + pitch_corr + roll_corr - yaw_corr; // CW
  float fr = base_throttle_pct + pitch_corr - roll_corr + yaw_corr; // CCW
  float rl = base_throttle_pct - pitch_corr + roll_corr + yaw_corr; // CCW
  float rr = base_throttle_pct - pitch_corr - roll_corr - yaw_corr; // CW

  write_motor_pct(0, fl);
  write_motor_pct(1, fr);
  write_motor_pct(2, rl);
  write_motor_pct(3, rr);

  if (millis() - last_log_ms > 500) {
    last_log_ms = millis();
    Serial.printf("R=%.1f P=%.1f | FL=%d FR=%d RL=%d RR=%d\n",
                  roll_deg, pitch_deg, motor_duty_pct[0], motor_duty_pct[1],
                  motor_duty_pct[2], motor_duty_pct[3]);
  }
}
