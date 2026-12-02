/*
 * ESP32-CAM video stream for the CS 362 lamp (AI Thinker ESP32-CAM, works with OV2640 or OV5640).
 * It only streams video: the laptop (vision_bridge/tracker_bridge.py) finds the person and tells Node A.
 * Stream address after boot:  http://<ip shown in Serial Monitor>:81/stream
 *
 * Arduino IDE: install the "esp32" boards package, Board = "AI Thinker ESP32-CAM", PSRAM = Enabled.
 * Upload with the USB-MB baseboard. If it says "Failed to connect": hold IO0, tap RST, release IO0, upload again.
 * Serial Monitor 115200. Fill in your WiFi (2.4 GHz only; a phone hotspot is the safest choice).
 *
 * PROVENANCE
 * - Idea only: "camera streams, laptop detects, serial drives hardware" follows mmm1712/ESP32-CAM-AI-Object-Tracking
 *   (https://github.com/mmm1712/ESP32-CAM-AI-Object-Tracking). No code from that repo is used.
 * - Adapted standard pattern: the MJPEG stream handler (boundary strings, chunked send), the esp_http_server usage and
 *   the AI Thinker pin map follow the standard Espressif esp32-camera / arduino-esp32 "CameraWebServer" example pattern.
 *   It was reproduced from general knowledge, not copied from a specific file, so the exact source version is unverified.
 *   Cite that example (File > Examples > ESP32 > Camera > CameraWebServer in the Arduino IDE).
 * - Ours: frame cap, lazy camera start, optional idle sleep, clock and WiFi-power settings, mirror/flip flags.
 */
#include "esp_camera.h"
#include <WiFi.h>
#include "esp_http_server.h"

const char* WIFI_SSID = "YOUR_WIFI_NAME";
const char* WIFI_PASS = "YOUR_WIFI_PASSWORD";

// ---- heat and speed settings (the OV5640 runs hot, so these are deliberately gentle) ----
#define XCLK_HZ      15000000        // camera clock: lower = cooler (try 10000000 if still hot, 20000000 is the usual default)
#define FRAME_SIZE   FRAMESIZE_QQVGA // 160x120 diagnostic stream; previously  320x240 is plenty for finding a person; FRAMESIZE_CIF (400x296) is the next step up
#define JPEG_QUALITY 12              // 10 = best quality, 63 = smallest; 12 is a good balance
#define MAX_FPS      12              // frame cap: fewer frames = less heat and less WiFi traffic
#define LOW_WIFI_POWER 1             // 1 = lower WiFi transmit power (less heat; fine for a hotspot a few meters away)
#define SLEEP_WHEN_IDLE 0            // 1 = power the camera down when the laptop disconnects (cooler, but experimental: if the board reboots when you close the stream, set it back to 0)
#define MIRROR_H     1               // 1 = flip left-right. Both at 1 = rotate the picture 180 degrees (camera mounted upside down)
#define FLIP_V       1               // 1 = flip top-bottom. Set both back to 0 for the normal orientation

// AI Thinker ESP32-CAM pins
#define PWDN_GPIO_NUM  32
#define RESET_GPIO_NUM -1
#define XCLK_GPIO_NUM   0
#define SIOD_GPIO_NUM  26
#define SIOC_GPIO_NUM  27
#define Y9_GPIO_NUM    35
#define Y8_GPIO_NUM    34
#define Y7_GPIO_NUM    39
#define Y6_GPIO_NUM    36
#define Y5_GPIO_NUM    21
#define Y4_GPIO_NUM    19
#define Y3_GPIO_NUM    18
#define Y2_GPIO_NUM     5
#define VSYNC_GPIO_NUM 25
#define HREF_GPIO_NUM  23
#define PCLK_GPIO_NUM  22
#define FLASH_LED_PIN   4

#define PART_BOUNDARY "123456789000000000000987654321"
static const char* STREAM_CONTENT_TYPE = "multipart/x-mixed-replace;boundary=" PART_BOUNDARY;
static const char* STREAM_BOUNDARY = "\r\n--" PART_BOUNDARY "\r\n";
static const char* STREAM_PART = "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n";

static bool camOn = false;

static bool startCamera(bool announce) {
  camera_config_t config = {};
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;
  config.pin_d0 = Y2_GPIO_NUM; config.pin_d1 = Y3_GPIO_NUM; config.pin_d2 = Y4_GPIO_NUM; config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM; config.pin_d5 = Y7_GPIO_NUM; config.pin_d6 = Y8_GPIO_NUM; config.pin_d7 = Y9_GPIO_NUM;
  config.pin_xclk = XCLK_GPIO_NUM; config.pin_pclk = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM; config.pin_href = HREF_GPIO_NUM;
  config.pin_sccb_sda = SIOD_GPIO_NUM;            // older esp32 packages call these pin_sscb_sda / pin_sscb_scl
  config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn = PWDN_GPIO_NUM; config.pin_reset = RESET_GPIO_NUM;
  config.xclk_freq_hz = XCLK_HZ;
  config.pixel_format = PIXFORMAT_JPEG;
  config.frame_size = FRAME_SIZE;
  config.jpeg_quality = JPEG_QUALITY;
  config.grab_mode = CAMERA_GRAB_WHEN_EMPTY;          // always the newest frame, so tracking does not lag
  if (psramFound()) { config.fb_count = 1; config.fb_location = CAMERA_FB_IN_PSRAM; }
  else              { config.fb_count = 1; config.fb_location = CAMERA_FB_IN_DRAM; }

  Serial.printf("Camera memory: free heap=%u, free PSRAM=%u, buffer=%s, 160x120 JPEG\n", (unsigned)ESP.getFreeHeap(), (unsigned)ESP.getFreePsram(), psramFound() ? "PSRAM" : "DRAM");
  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("Camera init failed: 0x%x. Check the ribbon and press RST.\n", err);
    return false;
  }
  sensor_t* s = esp_camera_sensor_get();
  Serial.printf("Camera sensor id: 0x%04X (0x5640 = OV5640, 0x2642 = OV2640)\n", s->id.PID);
  s->set_hmirror(s, MIRROR_H);
  s->set_vflip(s, FLIP_V);
  camOn = true;
  return true;
}

static void stopCamera() {
  if (!camOn) return;
  esp_camera_deinit();                            // stops the camera clock
  pinMode(PWDN_GPIO_NUM, OUTPUT);
  digitalWrite(PWDN_GPIO_NUM, HIGH);              // power-down pin on: sensor sleeps
  camOn = false;
}

static esp_err_t stream_handler(httpd_req_t* req) {
  if (!camOn && !startCamera(false)) return ESP_FAIL;   // wake the camera when the laptop connects
  esp_err_t res = httpd_resp_set_type(req, STREAM_CONTENT_TYPE);
  if (res != ESP_OK) return res;
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  const uint32_t frameMs = 1000 / MAX_FPS;
  char part[64];
  while (true) {
    uint32_t t0 = millis();
    camera_fb_t* fb = esp_camera_fb_get();
    if (!fb) { delay(50); continue; }
    res = httpd_resp_send_chunk(req, STREAM_BOUNDARY, strlen(STREAM_BOUNDARY));
    if (res == ESP_OK) {
      size_t hlen = snprintf(part, sizeof(part), STREAM_PART, (unsigned)fb->len);
      res = httpd_resp_send_chunk(req, part, hlen);
    }
    if (res == ESP_OK) res = httpd_resp_send_chunk(req, (const char*)fb->buf, fb->len);
    esp_camera_fb_return(fb);
    if (res != ESP_OK) break;                     // the laptop disconnected
    uint32_t used = millis() - t0;
    if (used < frameMs) delay(frameMs - used);    // frame cap
  }
#if SLEEP_WHEN_IDLE
  stopCamera();                                   // the laptop left: put the camera back to sleep
#endif
  return res;
}

static void startStreamServer() {
  httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
  cfg.server_port = 81;
  httpd_uri_t streamUri = { .uri = "/stream", .method = HTTP_GET, .handler = stream_handler, .user_ctx = NULL };
  httpd_handle_t server = NULL;
  if (httpd_start(&server, &cfg) == ESP_OK) httpd_register_uri_handler(server, &streamUri);
}

void setup() {
  Serial.begin(115200);
  pinMode(FLASH_LED_PIN, OUTPUT);
  digitalWrite(FLASH_LED_PIN, LOW);               // flash LED off (it adds heat)

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
#if LOW_WIFI_POWER
  WiFi.setTxPower(WIFI_POWER_11dBm);
#endif
  WiFi.setSleep(false);
  Serial.print("Connecting to WiFi");
  while (WiFi.status() != WL_CONNECTED) { delay(400); Serial.print("."); }
  Serial.println();
  startStreamServer();
  Serial.print("Stream ready:  http://"); Serial.print(WiFi.localIP()); Serial.println(":81/stream");
  Serial.println("The camera starts when the stream is opened.");
}

void loop() {
  if (WiFi.status() != WL_CONNECTED) {            // reconnect if the hotspot drops
    WiFi.disconnect(); WiFi.begin(WIFI_SSID, WIFI_PASS);
    delay(5000);
  }
  delay(1000);
}

