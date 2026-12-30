#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include "secrets.h"
#include "radar_parser.h"

// ---------------------------------------------------------------------------
// Network
//
// Joins the camera board's own network (AP_SSID, see secrets.h) and nothing else.
// If the camera isn't up yet, or restarts, we keep retrying by ourselves.
//
// Radar data goes to UDP port 5005. Until the PC is known we broadcast on the
// local subnet. app.py sends a "HELLO" to port 5006 every couple of seconds;
// once we hear it we switch to unicast to that PC. Unicast is much kinder to
// the Wi-Fi than broadcast: the access point re-sends broadcasts at the lowest
// basic rate to every client, which steals airtime from the camera stream.
// ---------------------------------------------------------------------------
const int UDP_DATA_PORT  = 5005;
const int UDP_HELLO_PORT = 5006;
const uint32_t PEER_TIMEOUT_MS = 10000;   // fall back to broadcast if PC goes quiet

// Set to true to print every decoded frame on the serial monitor (slows things down).
const bool DEBUG_SERIAL = false;

uint32_t lastWifiTryMs = 0;
bool wasConnected = false;

WiFiUDP udpOut;
WiFiUDP udpHello;
IPAddress peerIP;
uint32_t lastHelloMs = 0;
bool havePeer = false;

HardwareSerial Radar1(1);
HardwareSerial Radar2(2);

const int R1_RX = 18;
const int R1_TX = 17;
const int R2_RX = 16;
const int R2_TX = 15;

RadarParser parser1(Radar1, "R1");
RadarParser parser2(Radar2, "R2");

void sendFrame(RadarParser &p) {
  // One datagram per radar frame:
  //   R1                         <- header line, always present (even with 0 targets)
  //   R1,<idx>,<x>,<y>,<speed>,<res>
  // x, y in mm; speed in cm/s; res = LD2450 "distance resolution" (mm).
  char payload[160];
  int n = snprintf(payload, sizeof(payload), "%s\n", p.id);

  for (int i = 0; i < 3; i++) {
    const uint8_t *t = p.buf + 4 + i * 8;
    uint16_t raw_x   = t[0] | (t[1] << 8);
    uint16_t raw_y   = t[2] | (t[3] << 8);
    uint16_t raw_spd = t[4] | (t[5] << 8);
    uint16_t res     = t[6] | (t[7] << 8);

    // Empty target slots are all zeros.
    if (raw_x == 0 && raw_y == 0 && raw_spd == 0 && res == 0) continue;

    n += snprintf(payload + n, sizeof(payload) - n, "%s,%d,%d,%d,%d,%u\n",
                  p.id, i + 1, ld2450Signed(raw_x), ld2450Signed(raw_y),
                  ld2450Signed(raw_spd), res);
  }

  IPAddress dest = havePeer ? peerIP : WiFi.broadcastIP();
  udpOut.beginPacket(dest, UDP_DATA_PORT);
  udpOut.write((const uint8_t *)payload, n);
  udpOut.endPacket();

  if (DEBUG_SERIAL) Serial.print(payload);
}

void processRadar(RadarParser &p) {
  static const uint8_t HEADER[4] = {0xAA, 0xFF, 0x03, 0x00};

  while (p.port.available()) {
    uint8_t b = p.port.read();

    if (p.len < 4) {
      // Still matching the header; restart if a byte doesn't fit.
      if (b == HEADER[p.len]) {
        p.buf[p.len++] = b;
      } else {
        p.len = (b == HEADER[0]) ? 1 : 0;
        if (p.len) p.buf[0] = b;
      }
      continue;
    }

    p.buf[p.len++] = b;
    if (p.len == FRAME_LEN) {
      if (p.buf[28] == 0x55 && p.buf[29] == 0xCC) {
        sendFrame(p);
      }
      p.len = 0;
    }
  }
}

void checkHello() {
  int size = udpHello.parsePacket();
  if (size > 0) {
    char msg[16] = {0};
    udpHello.read(msg, sizeof(msg) - 1);
    if (strncmp(msg, "HELLO", 5) == 0) {
      IPAddress from = udpHello.remoteIP();
      if (!havePeer || from != peerIP) {
        Serial.printf("[UDP] PC found at %s, switching to unicast\n", from.toString().c_str());
      }
      peerIP = from;
      havePeer = true;
      lastHelloMs = millis();
    }
  }
  if (havePeer && millis() - lastHelloMs > PEER_TIMEOUT_MS) {
    Serial.println("[UDP] PC went quiet, back to broadcast");
    havePeer = false;
  }
}

// Called once each time we get (re)connected.
void onConnected() {
  // The camera board is a few cm away: low transmit power = smaller current spikes
  // and less interference with the video.
  WiFi.setTxPower(WIFI_POWER_8_5dBm);
  havePeer = false;   // the PC may have a new address; wait for a fresh HELLO
  Serial.printf("[Wi-Fi] Connected to %s  IP: %s  RSSI: %d dBm\n", WiFi.SSID().c_str(),
                WiFi.localIP().toString().c_str(), WiFi.RSSI());
  Serial.printf("[UDP] Broadcasting to %s:%d until app.py says hello on :%d\n",
                WiFi.broadcastIP().toString().c_str(), UDP_DATA_PORT, UDP_HELLO_PORT);
}

void maintainWifi() {
  bool connected = WiFi.status() == WL_CONNECTED;
  if (connected && !wasConnected) onConnected();
  if (!connected && wasConnected) Serial.println("[Wi-Fi] Lost connection, retrying...");
  wasConnected = connected;
  // Start a new attempt every 5 s. WiFi.begin() doesn't block, so the radars keep being read.
  if (!connected && millis() - lastWifiTryMs > 5000) {
    lastWifiTryMs = millis();
    WiFi.disconnect();
    WiFi.begin(AP_SSID, AP_PASSWORD);
  }
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("ESP32-S3 radar node starting");

  Radar1.setRxBufferSize(1024);
  Radar1.begin(256000, SERIAL_8N1, R1_RX, R1_TX);
  Radar2.setRxBufferSize(1024);
  Radar2.begin(256000, SERIAL_8N1, R2_RX, R2_TX);
  Serial.println("[RADAR] Serial1 & Serial2 started (256000 baud)");

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.begin(AP_SSID, AP_PASSWORD);
  lastWifiTryMs = millis();
  Serial.printf("[Wi-Fi] Waiting for the camera's network %s ...\n", AP_SSID);

  // The camera may still be starting its network, so keep trying until it's there.
  while (WiFi.status() != WL_CONNECTED) {
    delay(250);
    if (millis() - lastWifiTryMs > 5000) {
      Serial.println("[Wi-Fi] Not found yet, retrying...");
      lastWifiTryMs = millis();
      WiFi.disconnect();
      WiFi.begin(AP_SSID, AP_PASSWORD);
    }
  }
  wasConnected = true;
  onConnected();

  udpHello.begin(UDP_HELLO_PORT);
}

void loop() {
  processRadar(parser1);
  processRadar(parser2);
  checkHello();
  maintainWifi();
  delay(1);
}
