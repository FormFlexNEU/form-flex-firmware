/*
 * ESP32-C3 + one ICM-42670-P, synced to the laptop over the USB cable OR
 * over Bluetooth Low Energy (BLE). Both are on at the same time: the laptop
 * script decides which one to use, so no reflashing is needed to switch.
 *
 * Upload the same sketch to all three boards, changing BODY_PART each time.
 *
 * The board does two things:
 *   1. Samples the IMU at 100 Hz and sends each sample with its own
 *      microsecond timestamp:          D,<name>,<board_us>,ax,ay,az,gx,gy,gz
 *   2. Answers clock pings from the laptop. Laptop sends "S<seq>\n", board
 *      replies right away with the time it received it:   S,<name>,<seq>,<board_us>
 *
 * The laptop script uses the pings to work out how each board's clock maps
 * to the laptop's clock, then lines the three boards up on one timeline.
 *
 * Over USB the lines go out the serial port exactly as before.
 * Over BLE the board advertises as "FormFlex-<name>" with one service:
 *   DATA characteristic (notify)  the D lines (and "#" messages), as a text stream
 *   SYNC characteristic (notify)  the S ping replies, as a text stream
 *   PING characteristic (write)   the laptop writes "S<seq>\n" here
 * Ping replies get their own characteristic so they never wait in line
 * behind IMU data (a delayed reply makes the clock sync worse).
 * A BLE packet can be smaller than one line, so lines may arrive split
 * across packets; the laptop glues them back together at each '\n'.
 *
 * Arduino IDE settings for ESP32-C3 boards where the USB-C goes straight to
 * the chip (SuperMini, XIAO, most cheap C3 boards):
 *   Tools > USB CDC On Boot > Enabled     (otherwise nothing shows up over USB)
 * Library Manager: ICM42670P and NimBLE-Arduino (2.x).
 *
 * Mount the IMU with +X along the body segment, pointing DOWN when the arm
 * hangs (toward the hand / toward the feet).
 */

#include "ICM42670P.h"
#include "esp_timer.h"
#include <NimBLEDevice.h>

// -------- change this for each board --------
#define BODY_PART "waist"      // "fore", "bicep", or "waist"
// --------------------------------------------

#define SDA_PIN       7
#define SCL_PIN       8
#define SAMPLE_HZ     100
#define IMU_ODR_HZ    400     // IMU runs faster than we read, so each reading is fresh
#define ACCEL_FSR_G   16
#define GYRO_FSR_DPS  2000

// BLE identifiers. Must match imu_logger_timesync.py.
#define BLE_NAME      "FormFlex-" BODY_PART
#define SERVICE_UUID  "7a5b1001-4f6f-4d6f-9e7a-464f4c455800"
#define DATA_UUID     "7a5b1002-4f6f-4d6f-9e7a-464f4c455800"
#define SYNC_UUID     "7a5b1003-4f6f-4d6f-9e7a-464f4c455800"
#define PING_UUID     "7a5b1004-4f6f-4d6f-9e7a-464f4c455800"

ICM42670 IMU(Wire, 0);

const float ACCEL_LSB_PER_G  = 32768.0f / ACCEL_FSR_G;
const float GYRO_LSB_PER_DPS = 32768.0f / GYRO_FSR_DPS;

char rxBuf[24];
uint8_t rxLen = 0;

// ---------------------------------------------------------------------------
// BLE output
//
// Each characteristic gets an outgoing buffer of whole lines. bleSend() is
// called every pass through loop() and sends as much as the link will take,
// in pieces of (MTU - 3) bytes. If the BLE stack is out of buffers, the rest
// waits for the next pass. If the laptop falls far behind, new lines are
// dropped whole rather than sent half-written.
//
// The BLE callbacks below run in the BLE task, not in loop(). They only set
// the flags marked volatile; the buffers themselves are only touched by loop().
// ---------------------------------------------------------------------------
struct BleStream {
  NimBLECharacteristic *chr = nullptr;
  volatile bool subscribed = false;   // laptop turned on notifications for this characteristic
  volatile uint32_t resetGen = 0;     // bumped by callbacks when the buffer must be emptied
  uint32_t seenGen = 0;               // last resetGen that loop() acted on
  char buf[2048];
  size_t len = 0;
  uint32_t firstMs = 0;               // when the oldest line still in buf was queued
};

BleStream bleData, bleSync;
NimBLEServer *bleServer = nullptr;
volatile uint16_t bleConn = BLE_HS_CONN_HANDLE_NONE;   // the connected laptop, if any
volatile uint16_t bleItvl = 0, bleLatency = 0;          // current connection interval (1.25 ms units) and latency
volatile bool bleParamsChanged = false;                 // set by callbacks; loop() reports it

// We ask for a 15-30 ms connection interval. When a laptop has several boards
// connected, macOS tends to slow the earlier ones down (to ~100 ms), which
// makes ping replies slow and the clock sync much worse. So if the interval
// is above 30 ms, ask again, at most once every 5 s.
#define BLE_ITVL_MIN  12      // 15 ms (units of 1.25 ms)
#define BLE_ITVL_MAX  24      // 30 ms

struct PingIn { char seq[16]; int64_t us; };
QueueHandle_t pingQueue;              // pings received over BLE, waiting for a reply

// ---------------------------------------------------------------------------
// USB output
//
// If the cable is plugged into a computer but nothing has the port open, the
// USB buffer fills up and Serial.write() would stall for up to 2 s per line,
// which would wreck the BLE stream. So only write a line if it fits right
// now; otherwise skip it for USB (the whole line, never half of one).
// ---------------------------------------------------------------------------
void usbWrite(const char *s, size_t n) {
  if (Serial.availableForWrite() >= (int)n) Serial.write((const uint8_t *)s, n);
}

void bleQueue(BleStream &s, const char *line, size_t n) {
  if (!s.subscribed || s.len + n > sizeof(s.buf)) return;
  if (s.len == 0) s.firstMs = millis();
  memcpy(s.buf + s.len, line, n);
  s.len += n;
}

void bleSend(BleStream &s) {
  if (s.resetGen != s.seenGen) {      // new connection or (un)subscribe: start clean
    s.seenGen = s.resetGen;
    s.len = 0;
  }
  uint16_t conn = bleConn;
  while (s.len > 0 && s.subscribed && conn != BLE_HS_CONN_HANDLE_NONE) {
    size_t mtu = bleServer->getPeerMTU(conn);
    size_t chunk = s.len;
    if (mtu > 3 && chunk > mtu - 3) chunk = mtu - 3;
    if (mtu <= 3 || !s.chr->notify((const uint8_t *)s.buf, chunk, conn)) break;   // try again next pass
    memmove(s.buf, s.buf + chunk, s.len - chunk);
    s.len -= chunk;
  }
}

// IMU data goes out in batches: a notification is sent once a full packet's
// worth is waiting, or once the oldest line has waited BLE_BATCH_MS. One sample
// per notification is ~100 packets/s per board. With three boards connected,
// macOS gives the earlier connections too few packets per connection event, so
// they fall behind and their data arrives 100+ ms late, getting later and later,
// which wrecks the clock sync. Batched it's ~25 packets/s per board.
#define BLE_BATCH_MS  20

void bleSendData() {
  uint16_t conn = bleConn;
  if (bleData.len == 0 || conn == BLE_HS_CONN_HANDLE_NONE) return;
  size_t full = bleServer->getPeerMTU(conn) - 3;
  if (bleData.len >= full || millis() - bleData.firstMs >= BLE_BATCH_MS) bleSend(bleData);
}

// Send one line out over USB and (if a laptop is listening) over BLE
void sendData(const char *line, size_t n) {
  usbWrite(line, n);
  bleQueue(bleData, line, n);
}

class ServerCallbacks : public NimBLEServerCallbacks {
  void onConnect(NimBLEServer *server, NimBLEConnInfo &info) override {
    bleConn = info.getConnHandle();
    bleItvl = info.getConnInterval();
    bleLatency = info.getConnLatency();
    bleParamsChanged = true;
    bleData.resetGen = bleData.resetGen + 1;
    bleSync.resetGen = bleSync.resetGen + 1;
    // Ask for a short connection interval (15-30 ms): data arrives sooner and
    // pings get answered faster. These values are within Apple's rules.
    server->updateConnParams(info.getConnHandle(), BLE_ITVL_MIN, BLE_ITVL_MAX, 0, 400);
  }
  void onConnParamsUpdate(NimBLEConnInfo &info) override {
    bleItvl = info.getConnInterval();
    bleLatency = info.getConnLatency();
    bleParamsChanged = true;
  }
  void onDisconnect(NimBLEServer *, NimBLEConnInfo &, int) override {
    bleConn = BLE_HS_CONN_HANDLE_NONE;
    bleData.subscribed = false;
    bleSync.subscribed = false;
    bleData.resetGen = bleData.resetGen + 1;
    bleSync.resetGen = bleSync.resetGen + 1;
    NimBLEDevice::startAdvertising();   // let the laptop find us again
  }
};

class StreamCallbacks : public NimBLECharacteristicCallbacks {
  BleStream &s;
 public:
  StreamCallbacks(BleStream &stream) : s(stream) {}
  void onSubscribe(NimBLECharacteristic *, NimBLEConnInfo &, uint16_t subValue) override {
    s.subscribed = subValue & 1;      // bit 0 = notifications on
    s.resetGen = s.resetGen + 1;
  }
};

class PingCallbacks : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic *chr, NimBLEConnInfo &) override {
    int64_t now = esp_timer_get_time();     // stamp first, before any other work
    NimBLEAttValue v = chr->getValue();
    // Expect "S<seq>\n". Pull out the sequence number and hand it to loop().
    const char *p = (const char *)v.data();
    size_t n = v.length();
    if (n < 2 || p[0] != 'S') return;
    PingIn ping;
    size_t k = 0;
    for (size_t i = 1; i < n && p[i] != '\n' && p[i] != '\r' && k < sizeof(ping.seq) - 1; i++) {
      ping.seq[k++] = p[i];
    }
    ping.seq[k] = '\0';
    ping.us = now;
    xQueueSend(pingQueue, &ping, 0);        // queue full: drop it, the laptop sends more
  }
};

void setupBle() {
  pingQueue = xQueueCreate(8, sizeof(PingIn));

  NimBLEDevice::init(BLE_NAME);
  bleServer = NimBLEDevice::createServer();
  bleServer->setCallbacks(new ServerCallbacks());

  NimBLEService *service = bleServer->createService(SERVICE_UUID);
  bleData.chr = service->createCharacteristic(DATA_UUID, NIMBLE_PROPERTY::NOTIFY);
  bleSync.chr = service->createCharacteristic(SYNC_UUID, NIMBLE_PROPERTY::NOTIFY);
  NimBLECharacteristic *ping = service->createCharacteristic(
      PING_UUID, NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR);
  bleData.chr->setCallbacks(new StreamCallbacks(bleData));
  bleSync.chr->setCallbacks(new StreamCallbacks(bleSync));
  ping->setCallbacks(new PingCallbacks());
  service->start();

  // The service UUID and the name don't both fit in one advertising packet,
  // so the name goes in the scan response.
  NimBLEAdvertising *adv = NimBLEDevice::getAdvertising();
  adv->addServiceUUID(SERVICE_UUID);
  adv->enableScanResponse(true);
  adv->setName(BLE_NAME);
  adv->start();
}

// Reply to pings that came in over BLE
void handleBlePings() {
  PingIn ping;
  while (xQueueReceive(pingQueue, &ping, 0) == pdTRUE) {
    char line[64];
    int n = snprintf(line, sizeof(line), "S," BODY_PART ",%s,%llu\n",
                     ping.seq, (unsigned long long)ping.us);
    bleQueue(bleSync, line, n);
  }
  bleSend(bleSync);
}

// Check for clock pings over USB and answer immediately
void handlePings() {
  while (Serial.available()) {
    int64_t now = esp_timer_get_time();     // 64-bit microseconds, never wraps
    char c = Serial.read();
    if (c == '\n') {
      rxBuf[rxLen] = '\0';
      if (rxBuf[0] == 'S') {
        char line[64];
        int n = snprintf(line, sizeof(line), "S," BODY_PART ",%s,%llu\n",
                         rxBuf + 1, (unsigned long long)now);
        usbWrite(line, n);
      }
      rxLen = 0;
    } else if (c != '\r' && rxLen < sizeof(rxBuf) - 1) {
      rxBuf[rxLen++] = c;
    }
  }
}

void setup() {
  Serial.setTxBufferSize(1024);             // room for a few lines if the laptop is briefly slow
  Serial.begin(115200);
  delay(2000);

  setupBle();                               // before the IMU, so an IMU error also shows up over BLE

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);                    // faster reads = quicker ping replies

  int ret = IMU.begin();
  if (ret != 0) {
    char line[64];
    int n = snprintf(line, sizeof(line), "# ERROR: " BODY_PART " IMU init failed, code %d\n", ret);
    while (1) {
      sendData(line, n);
      for (int i = 0; i < 200; i++) {       // 2 s, keeping the BLE stream moving
        bleSend(bleData);
        delay(10);
      }
    }
  }
  IMU.startAccel(IMU_ODR_HZ, ACCEL_FSR_G);
  IMU.startGyro(IMU_ODR_HZ, GYRO_FSR_DPS);
  delay(100);
}

// Report BLE connection interval changes (the logger prints "#" lines), and
// ask for a faster one again if the laptop slowed us down
void checkBleParams() {
  static uint32_t lastAskMs = 0;
  uint16_t conn = bleConn;
  if (conn == BLE_HS_CONN_HANDLE_NONE) return;
  if (bleParamsChanged) {
    bleParamsChanged = false;
    char line[64];
    int n = snprintf(line, sizeof(line), "# " BODY_PART " BLE interval %.2f ms, latency %u\n",
                     bleItvl * 1.25f, (unsigned)bleLatency);
    sendData(line, n);
  }
  if ((bleItvl > BLE_ITVL_MAX || bleLatency > 0) && millis() - lastAskMs > 5000) {
    lastAskMs = millis();
    bleServer->updateConnParams(conn, BLE_ITVL_MIN, BLE_ITVL_MAX, 0, 400);
  }
}

void loop() {
  checkBleParams();
  handlePings();
  handleBlePings();
  bleSendData();

  static int64_t nextUs = esp_timer_get_time();
  const int64_t periodUs = 1000000LL / SAMPLE_HZ;
  int64_t now = esp_timer_get_time();
  if (now < nextUs) return;
  nextUs += periodUs;

  inv_imu_sensor_event_t e;
  int64_t sampleUs = esp_timer_get_time();  // timestamp right at the read
  IMU.getDataFromRegisters(e);

  char line[128];
  int n = snprintf(line, sizeof(line), "D," BODY_PART ",%llu,%.3f,%.3f,%.3f,%.2f,%.2f,%.2f\n",
                   (unsigned long long)sampleUs,
                   e.accel[0] / ACCEL_LSB_PER_G, e.accel[1] / ACCEL_LSB_PER_G, e.accel[2] / ACCEL_LSB_PER_G,
                   e.gyro[0] / GYRO_LSB_PER_DPS, e.gyro[1] / GYRO_LSB_PER_DPS, e.gyro[2] / GYRO_LSB_PER_DPS);
  sendData(line, n);
  bleSendData();
}
