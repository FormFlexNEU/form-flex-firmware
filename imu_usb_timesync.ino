/*
 * ESP32-C3 + one ICM-42670-P, synced to the laptop over the USB cable only.
 *
 * Upload the same sketch to all three boards, changing BODY_PART each time.
 *
 * The board does two things:
 *   1. Samples the IMU at 100 Hz and prints each sample with its own
 *      microsecond timestamp:          D,<name>,<board_us>,ax,ay,az,gx,gy,gz
 *   2. Answers clock pings from the laptop. Laptop sends "S<seq>\n", board
 *      replies right away with the time it received it:   S,<name>,<seq>,<board_us>
 *
 * The laptop script uses the pings to work out how each board's clock maps
 * to the laptop's clock, then lines the three boards up on one timeline.
 *
 * Arduino IDE settings for ESP32-C3 boards where the USB-C goes straight to
 * the chip (SuperMini, XIAO, most cheap C3 boards):
 *   Tools > USB CDC On Boot > Enabled     (otherwise nothing shows up over USB)
 *
 * Mount the IMU with +X along the body segment, pointing DOWN when the arm
 * hangs (toward the hand / toward the feet).
 */

#include "ICM42670P.h"
#include "esp_timer.h"

// -------- change this for each board --------
#define BODY_PART "waist"      // "fore", "bicep", or "waist"
// --------------------------------------------

#define SDA_PIN       7
#define SCL_PIN       8
#define SAMPLE_HZ     100
#define IMU_ODR_HZ    400     // IMU runs faster than we read, so each reading is fresh
#define ACCEL_FSR_G   16
#define GYRO_FSR_DPS  2000

ICM42670 IMU(Wire, 0);

const float ACCEL_LSB_PER_G  = 32768.0f / ACCEL_FSR_G;
const float GYRO_LSB_PER_DPS = 32768.0f / GYRO_FSR_DPS;

char rxBuf[24];
uint8_t rxLen = 0;

// Check for clock pings and answer immediately
void handlePings() {
  while (Serial.available()) {
    int64_t now = esp_timer_get_time();     // 64-bit microseconds, never wraps
    char c = Serial.read();
    if (c == '\n') {
      rxBuf[rxLen] = '\0';
      if (rxBuf[0] == 'S') {
        Serial.print("S," BODY_PART ",");
        Serial.print(rxBuf + 1);            // the sequence number
        Serial.print(',');
        Serial.println((unsigned long long)now);
      }
      rxLen = 0;
    } else if (c != '\r' && rxLen < sizeof(rxBuf) - 1) {
      rxBuf[rxLen++] = c;
    }
  }
}

void setup() {
  Serial.begin(115200);
  delay(2000);

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);                    // faster reads = quicker ping replies

  int ret = IMU.begin();
  if (ret != 0) {
    while (1) {
      Serial.print("# ERROR: " BODY_PART " IMU init failed, code ");
      Serial.println(ret);
      delay(2000);
    }
  }
  IMU.startAccel(IMU_ODR_HZ, ACCEL_FSR_G);
  IMU.startGyro(IMU_ODR_HZ, GYRO_FSR_DPS);
  delay(100);
}

void loop() {
  handlePings();

  static int64_t nextUs = esp_timer_get_time();
  const int64_t periodUs = 1000000LL / SAMPLE_HZ;
  int64_t now = esp_timer_get_time();
  if (now < nextUs) return;
  nextUs += periodUs;

  inv_imu_sensor_event_t e;
  int64_t sampleUs = esp_timer_get_time();  // timestamp right at the read
  IMU.getDataFromRegisters(e);

  Serial.print("D," BODY_PART ",");
  Serial.print((unsigned long long)sampleUs);
  for (int k = 0; k < 3; k++) { Serial.print(','); Serial.print(e.accel[k] / ACCEL_LSB_PER_G, 3); }
  for (int k = 0; k < 3; k++) { Serial.print(','); Serial.print(e.gyro[k]  / GYRO_LSB_PER_DPS, 2); }
  Serial.println();
}
