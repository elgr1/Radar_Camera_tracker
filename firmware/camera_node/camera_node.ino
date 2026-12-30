/**********************************************************************
  Filename    : Camera Web Server
  Description : The camera images captured by the ESP32S3 are displayed on the web page.
  Auther      : www.freenove.com
  Modification: 2026/05/16
**********************************************************************/
#include "esp_camera.h"
#include <WiFi.h>
#include <WiFiUdp.h>
#include "board_config.h"
#include "secrets.h"
// ===================
// Select camera model
// ===================
//#define CAMERA_MODEL_WROVER_KIT // Has PSRAM
//#define CAMERA_MODEL_ESP_EYE // Has PSRAM
#define CAMERA_MODEL_ESP32S3_EYE // Has PSRAM
//#define CAMERA_MODEL_M5STACK_PSRAM // Has PSRAM
//#define CAMERA_MODEL_M5STACK_V2_PSRAM // M5Camera version B Has PSRAM
//#define CAMERA_MODEL_M5STACK_WIDE // Has PSRAM
//#define CAMERA_MODEL_M5STACK_ESP32CAM // No PSRAM
//#define CAMERA_MODEL_M5STACK_UNITCAM // No PSRAM
//#define CAMERA_MODEL_AI_THINKER // Has PSRAM
//#define CAMERA_MODEL_TTGO_T_JOURNAL // No PSRAM
// ** Espressif Internal Boards **
//#define CAMERA_MODEL_ESP32_CAM_BOARD
//#define CAMERA_MODEL_ESP32S2_CAM_BOARD
//#define CAMERA_MODEL_ESP32S3_CAM_LCD

#include "camera_pins.h"

// ===========================
// Network
// ===========================
// The camera creates its own Wi-Fi network (AP_SSID in secrets.h), always at 192.168.4.1.
// Lowest latency: the video goes one hop straight to the computer. The radar board connects here too.

// app.py sends "HELLO" here; the camera answers "CAM" so app.py can find it on any network.
const int UDP_HELLO_PORT = 5006;
WiFiUDP helloUdp;

camera_config_t config;

void startCameraServer();
void camera_init();
void startOwnNetwork();

void setup() {
  Serial.begin(115200);
  Serial.setDebugOutput(true);
  Serial.println();

  camera_init();

  startOwnNetwork();

  startCameraServer();
  helloUdp.begin(UDP_HELLO_PORT);

  Serial.print("Camera Ready! Use 'http://");
  Serial.print(WiFi.softAPIP());
  Serial.println("' to connect");
}

// Picks the quietest of channels 1, 6 and 11 (the only non-overlapping ones) and starts the network.
void startOwnNetwork() {
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  int n = WiFi.scanNetworks();
  const int candidates[3] = {1, 6, 11};
  float load[3] = {0, 0, 0};
  for (int i = 0; i < n; i++) {
    int ch = WiFi.channel(i);
    float mw = powf(10.0f, WiFi.RSSI(i) / 10.0f);   // signal strength in mW: strong neighbours count the most
    for (int c = 0; c < 3; c++) {
      int d = abs(ch - candidates[c]);
      if (d < 5) load[c] += mw * (1.0f - d / 5.0f);  // 2.4 GHz channels overlap ±4 channels
    }
  }
  WiFi.scanDelete();
  int best = 0;
  for (int c = 1; c < 3; c++) if (load[c] < load[best]) best = c;
  int channel = candidates[best];
  Serial.printf("[Wi-Fi] %d networks found. Load on channel 1/6/11: %.2g / %.2g / %.2g -> using channel %d\n",
                n, load[0], load[1], load[2], channel);

  WiFi.mode(WIFI_AP);
  // max 4 klienter: datorn + radarkortet (+ reserv)
  if (!WiFi.softAP(AP_SSID, AP_PASSWORD, channel, 0, 4)) {
    Serial.println("[Wi-Fi] Could not start own network!");
  }
  Serial.printf("[Wi-Fi] Own network \"%s\" on channel %d, IP %s\n", AP_SSID, channel,
                WiFi.softAPIP().toString().c_str());
}

void loop() {
  // The video is handled by the web server in its own task. Here we only answer app.py's HELLO.
  if (helloUdp.parsePacket() > 0) {
    char msg[16] = {0};
    helloUdp.read(msg, sizeof(msg) - 1);
    if (strncmp(msg, "HELLO", 5) == 0) {
      helloUdp.beginPacket(helloUdp.remoteIP(), helloUdp.remotePort());
      helloUdp.print("CAM");
      helloUdp.endPacket();
    }
  }
  delay(20);
}

void camera_init() {
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;
  config.pin_d0 = Y2_GPIO_NUM;
  config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM;
  config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM;
  config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM;
  config.pin_d7 = Y9_GPIO_NUM;
  config.pin_xclk = XCLK_GPIO_NUM;
  config.pin_pclk = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM;
  config.pin_href = HREF_GPIO_NUM;
  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000; // or 20000000 if the image is dark
  config.frame_size = FRAMESIZE_VGA;        // SVGA (800x600) or VGA (640x480) works best
  config.pixel_format = PIXFORMAT_JPEG;      // Must be JPEG
  config.grab_mode = CAMERA_GRAB_LATEST;     // Always grabs the newest frame (less lag)
  config.fb_location = CAMERA_FB_IN_PSRAM;   // Uses the extra memory
  // Lower number = better image but larger JPEG. Wi-Fi bandwidth is usually the bottleneck,
  // so 15 gives noticeably more FPS than 12. Can be changed live: http://<ip>/control?var=quality&val=15
  config.jpeg_quality = 15;
  config.fb_count = 2;                       // Two frame buffers: this gets rid of the OVF errors.


  // camera init
  esp_err_t err = esp_camera_init(&config);
  if (err == ESP_ERR_NOT_SUPPORTED) {
    config.pixel_format = PIXFORMAT_RGB565;
    err = esp_camera_init(&config);
  }
  if (err != ESP_OK) {
    Serial.printf("Camera init failed with error 0x%x\n", err);
    return;
  }

  sensor_t * s = esp_camera_sensor_get();
  if (!s) {
    Serial.println("Camera sensor not found");
    return;
  }
  Serial.printf("Camera sensor PID: 0x%x (OV2640=0x26, OV3660=0x3660)\n", s->id.PID);
  // drop down frame size for higher initial frame rate
  uint16_t pid = s->id.PID;
  if(pid == OV2640_PID){
    s->set_hmirror(s, 1);
    s->set_vflip(s, 1);     
  }
  else if(pid == OV3660_PID){
    s->set_hmirror(s, 1);
    s->set_vflip(s, 0);     
  }
  else if(pid == GC2145_PID){
    s->set_hmirror(s, 0);
    delay(500);
    s->set_vflip(s, 0);      
  }
  else if(pid == GC0308_PID){
    s->set_hmirror(s, 0);
    delay(500);
    s->set_vflip(s, 0);     
  }
  else{
    s->set_hmirror(s, 1);
    s->set_vflip(s, 0);       
  }
  s->set_brightness(s, 1);  // Slightly increase brightness
  s->set_saturation(s, 0);  // Reduce saturation
  s->set_ae_level(s, -3);   // Set exposure compensation level
  // Turn off "night mode" exposure: in dim light the sensor otherwise lengthens
  // the exposure time and halves the frame rate.
  s->set_aec2(s, 0);
}
