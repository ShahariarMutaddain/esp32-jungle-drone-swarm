/*
 * Single-Unit Flight + Starter Vision Controller — ESP32-S3 N16R8 CAM (OV2640)
 * ----------------------------------------------------------------------------
 * Hardware (matches esp32_s3_cam_drone CAD/URDF):
 *   - MCU       : ESP32-S3 N16R8 CAM board w/ OV2640 (PROVISIONAL 51x28 mm layout —
 *                 VERIFY exact silkscreen pinout against your board listing before wiring!)
 *   - Motors    : 4x 720 (7x20mm) coreless brushed motors (FL/RR=CW, FR/RL=CCW)
 *   - Drivers   : 4x bare BD135 NPN TO-126 + 150-220 ohm base resistor + 10k pull-down
 *                 + 1N5819 Schottky flyback diode across each motor
 *   - IMU       : MPU6050 on separate I2C pins (SDA=38, SCL=39) to avoid OV2640 SCCB conflict
 *   - Battery   : 1S LiPo (3.7V nom) + 470uF low-ESR cap on motor rail
 *
 * IMPORTANT:
 *   - OV2640 uses GPIOs 4-18 on common Freenove/ESP32-S3-CAM pinouts, so motor PWMs
 *     are remapped to GPIO 1, 2, 41, 42 (verify free on your exact board!).
 *   - Avoid GPIO 35, 36, 37 (reserved for Octal PSRAM on N16R8!).
 *   - Vision below is a lightweight starter HSV/RGB565 color-signature blob detector
 *     matching the Gazebo simulation classes (parrot/tiger/zebra/deer/elephant).
 *     Real-world wildlife recognition requires a trained INT8 model (e.g. Edge Impulse /
 *     TFLite Micro) deployed on the ESP32-S3 + a verified board pinout.
 *
 * Serial Commands (115200 baud, newline):
 *   a / d        -> ARM / DISARM
 *   t <0-65>     -> Base throttle % (capped <= 65% for bare BD135 margin)
 *   m <0-3> <%>  -> Bench-test single motor (0=FL,1=FR,2=RL,3=RR)
 *   v            -> Toggle JSON vision output on/off
 *   s            -> Print IMU & motor status
 */

#include <Wire.h>
#include "esp_camera.h"

// PROVISIONAL OV2640 pinout (Freenove ESP32-S3-WROOM-1 CAM style — verify against your board!)
#define PWDN_GPIO_NUM  -1
#define RESET_GPIO_NUM -1
#define XCLK_GPIO_NUM  15
#define SIOD_GPIO_NUM   4
#define SIOC_GPIO_NUM   5
#define Y9_GPIO_NUM    16
#define Y8_GPIO_NUM    17
#define Y7_GPIO_NUM    18
#define Y6_GPIO_NUM    12
#define Y5_GPIO_NUM    10
#define Y4_GPIO_NUM     8
#define Y3_GPIO_NUM     9
#define Y2_GPIO_NUM    11
#define VSYNC_GPIO_NUM  6
#define HREF_GPIO_NUM   7
#define PCLK_GPIO_NUM  13

// Remapped motor PWMs & MPU6050 I2C (outside OV2640 D0-D7/SCCB & PSRAM 35-37)
const int PIN_MOTOR_FL = 1;    // CW
const int PIN_MOTOR_FR = 2;    // CCW
const int PIN_MOTOR_RL = 41;   // CCW
const int PIN_MOTOR_RR = 42;   // CW
const int PIN_MPU_SDA  = 38;
const int PIN_MPU_SCL  = 39;

const int MOTOR_PINS[4] = {PIN_MOTOR_FL, PIN_MOTOR_FR, PIN_MOTOR_RL, PIN_MOTOR_RR};
const char* MOTOR_NAMES[4] = {"FL(CW)", "FR(CCW)", "RL(CCW)", "RR(CW)"};

const int PWM_FREQ_HZ = 20000;
const int PWM_RES_BITS = 8;
const int MAX_DUTY_PCT = 65;

const uint8_t MPU_ADDR = 0x68;
bool cam_ready = false;
bool mpu_ready = false;
bool armed = false;
bool bench_mode = false;
bool vision_enabled = true;
float base_throttle_pct = 0.0f;
float roll_deg = 0.0f, pitch_deg = 0.0f;
float gx_bias = 0.0f, gy_bias = 0.0f, gz_bias = 0.0f;
int motor_duty_pct[4] = {0, 0, 0, 0};
unsigned long last_us = 0;
unsigned long last_cam_ms = 0;

struct DetResult {
  const char* label;
  float conf;
  int cx, cy, px;
};

void write_motor_pct(int idx, float pct) {
  pct = constrain(pct, 0.0f, (float)MAX_DUTY_PCT);
  motor_duty_pct[idx] = (int)roundf(pct);
  ledcWrite(MOTOR_PINS[idx], (uint32_t)lroundf((pct / 100.0f) * 255.0f));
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
  Wire.read(); Wire.read();
  gx = (Wire.read() << 8) | Wire.read();
  gy = (Wire.read() << 8) | Wire.read();
  gz = (Wire.read() << 8) | Wire.read();
  return true;
}

DetResult run_color_blob_detector(const camera_fb_t* fb) {
  const uint16_t* px = (const uint16_t*)fb->buf;
  int w = fb->width, h = fb->height;
  int c_red = 0, c_org = 0, c_tan = 0, c_wht = 0, c_gry = 0;
  long sx_r = 0, sy_r = 0, sx_o = 0, sy_o = 0;

  for (int y = h / 5; y < h; y += 4) {
    for (int x = 0; x < w; x += 4) {
      uint16_t c = px[y * w + x];
      int r = ((c >> 11) & 0x1F) * 255 / 31;
      int g = ((c >> 5)  & 0x3F) * 255 / 63;
      int b = ( c        & 0x1F) * 255 / 31;
      if (r > 190 && g < 65 && b < 65) { c_red++; sx_r += x; sy_r += y; }
      else if (r > 195 && g > 85 && g < 165 && b < 60) { c_org++; sx_o += x; sy_o += y; }
      else if (r > 165 && g > 115 && b > 55 && b < 115) { c_tan++; }
      else if (r > 210 && g > 210 && b > 210) { c_wht++; }
      else if (abs(r - g) < 18 && abs(g - b) < 18 && r > 95 && r < 165) { c_gry++; }
    }
  }
  DetResult best = {"none", 0.0f, w / 2, h / 2, 0};
  if (c_red > 18) best = {"parrot",   0.85f, (int)(sx_r / c_red), (int)(sy_r / c_red), c_red};
  if (c_org > 28 && c_org > best.px) best = {"tiger", 0.82f, (int)(sx_o / c_org), (int)(sy_o / c_org), c_org};
  if (c_wht > 40 && c_wht > best.px) best = {"zebra", 0.72f, w / 2, h / 2, c_wht};
  if (c_tan > 40 && c_tan > best.px) best = {"deer",  0.68f, w / 2, h / 2, c_tan};
  if (c_gry > 55 && c_gry > best.px) best = {"elephant", 0.65f, w / 2, h / 2, c_gry};
  return best;
}

void init_camera() {
  camera_config_t cfg = {};
  cfg.ledc_channel = LEDC_CHANNEL_7; // Keep low channels free for motor PWMs
  cfg.ledc_timer   = LEDC_TIMER_3;
  cfg.pin_d0 = Y2_GPIO_NUM; cfg.pin_d1 = Y3_GPIO_NUM; cfg.pin_d2 = Y4_GPIO_NUM; cfg.pin_d3 = Y5_GPIO_NUM;
  cfg.pin_d4 = Y6_GPIO_NUM; cfg.pin_d5 = Y7_GPIO_NUM; cfg.pin_d6 = Y8_GPIO_NUM; cfg.pin_d7 = Y9_GPIO_NUM;
  cfg.pin_xclk = XCLK_GPIO_NUM; cfg.pin_pclk = PCLK_GPIO_NUM;
  cfg.pin_vsync = VSYNC_GPIO_NUM; cfg.pin_href = HREF_GPIO_NUM;
  cfg.pin_sccb_sda = SIOD_GPIO_NUM; cfg.pin_sccb_scl = SIOC_GPIO_NUM;
  cfg.pin_pwdn = PWDN_GPIO_NUM; cfg.pin_reset = RESET_GPIO_NUM;
  cfg.xclk_freq_hz = 20000000;
  cfg.pixel_format = PIXFORMAT_RGB565;
  cfg.frame_size   = FRAMESIZE_QVGA;
  cfg.fb_location  = CAMERA_FB_IN_PSRAM;
  cfg.fb_count     = 2;
  cfg.grab_mode    = CAMERA_GRAB_LATEST;
  cam_ready = (esp_camera_init(&cfg) == ESP_OK);
  Serial.println(cam_ready ? "OV2640 camera ready (QVGA RGB565 in PSRAM)." : "WARNING: OV2640 init failed (verify pinout).");
}

void handle_serial() {
  if (!Serial.available()) return;
  String line = Serial.readStringUntil('\n');
  line.trim();
  if (line == "a") { armed = true; bench_mode = false; Serial.println("[ARMED]"); }
  else if (line == "d") { armed = false; bench_mode = false; base_throttle_pct = 0; all_motors_off(); Serial.println("[DISARMED]"); }
  else if (line == "v") { vision_enabled = !vision_enabled; Serial.printf("vision=%d\n", vision_enabled); }
  else if (line.startsWith("t ")) { base_throttle_pct = constrain(line.substring(2).toFloat(), 0.0f, (float)MAX_DUTY_PCT); bench_mode = false; }
  else if (line.startsWith("m ")) {
    int sp = line.indexOf(' ', 2);
    if (sp > 2 && armed) {
      int idx = line.substring(2, sp).toInt();
      float pct = constrain(line.substring(sp + 1).toFloat(), 0.0f, 50.0f);
      if (idx >= 0 && idx < 4) { bench_mode = true; all_motors_off(); write_motor_pct(idx, pct); }
    }
  } else if (line == "s") {
    Serial.printf("armed=%d cam=%d mpu=%d thr=%.1f%% R=%.1f P=%.1f | FL=%d FR=%d RL=%d RR=%d\n",
                  armed, cam_ready, mpu_ready, base_throttle_pct, roll_deg, pitch_deg,
                  motor_duty_pct[0], motor_duty_pct[1], motor_duty_pct[2], motor_duty_pct[3]);
  }
}

void setup() {
  Serial.begin(115200);
  delay(300);
  for (int i = 0; i < 4; i++) {
    ledcAttach(MOTOR_PINS[i], PWM_FREQ_HZ, PWM_RES_BITS);
    write_motor_pct(i, 0.0f);
  }
  Wire.begin(PIN_MPU_SDA, PIN_MPU_SCL, 400000);
  mpu_ready = mpu_write(0x6B, 0x00) && mpu_write(0x1B, 0x00) && mpu_write(0x1C, 0x00);
  if (mpu_ready) {
    long sx = 0, sy = 0, sz = 0; int16_t ax, ay, az, gx, gy, gz; int n = 0;
    for (int i = 0; i < 150; i++) { if (mpu_read_raw(ax, ay, az, gx, gy, gz)) { sx += gx; sy += gy; sz += gz; n++; } delay(4); }
    if (n > 0) { gx_bias = (sx / (float)n) / 131.0f; gy_bias = (sy / (float)n) / 131.0f; gz_bias = (sz / (float)n) / 131.0f; }
  }
  init_camera();
  last_us = micros();
  Serial.println("CAM Single-Unit ready. Commands: a, d, t <0-65>, m <0-3> <pct>, v (vision), s");
}

void loop() {
  handle_serial();

  // Flight control loop (~200 Hz)
  unsigned long now_us = micros();
  float dt = (now_us - last_us) * 1e-6f;
  if (dt >= 0.005f) {
    last_us = now_us;
    float gx = 0.0f, gy = 0.0f, gz = 0.0f;
    int16_t ax_r, ay_r, az_r, gx_r, gy_r, gz_r;
    if (mpu_ready && mpu_read_raw(ax_r, ay_r, az_r, gx_r, gy_r, gz_r)) {
      float ax = ax_r / 16384.0f, ay = ay_r / 16384.0f, az = az_r / 16384.0f;
      gx = gx_r / 131.0f - gx_bias; gy = gy_r / 131.0f - gy_bias; gz = gz_r / 131.0f - gz_bias;
      roll_deg  = 0.98f * (roll_deg + gx * dt)  + 0.02f * atan2f(ay, az) * 57.2958f;
      pitch_deg = 0.98f * (pitch_deg + gy * dt) + 0.02f * atan2f(-ax, sqrtf(ay*ay + az*az)) * 57.2958f;
    }
    if (!armed) { all_motors_off(); }
    else if (!bench_mode && base_throttle_pct >= 2.0f) {
      float rc = 1.6f * (-roll_deg) - 0.14f * gx;
      float pc = 1.6f * (-pitch_deg) - 0.14f * gy;
      float yc = 0.8f * (-gz);
      write_motor_pct(0, base_throttle_pct + pc + rc - yc); // FL CW
      write_motor_pct(1, base_throttle_pct + pc - rc + yc); // FR CCW
      write_motor_pct(2, base_throttle_pct - pc + rc + yc); // RL CCW
      write_motor_pct(3, base_throttle_pct - pc - rc - yc); // RR CW
    } else if (!bench_mode) { all_motors_off(); }
  }

  // Starter vision loop (~4 Hz so flight loop stays responsive)
  if (cam_ready && vision_enabled && (millis() - last_cam_ms) >= 250) {
    last_cam_ms = millis();
    camera_fb_t* fb = esp_camera_fb_get();
    if (fb) {
      DetResult det = run_color_blob_detector(fb);
      esp_camera_fb_return(fb);
      if (det.px > 0) {
        Serial.printf("{\"species\":\"%s\",\"conf\":%.2f,\"cx\":%d,\"cy\":%d,\"px\":%d}\n",
                      det.label, det.conf, det.cx, det.cy, det.px);
      }
    }
  }
}
