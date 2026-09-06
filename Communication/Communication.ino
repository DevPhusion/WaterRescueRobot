/*
  ============================================================
  BO DAM 2 CHIEU - THIET BI: ROBOT (RECEIVER) - SMOOTHED AUDIO
  ============================================================
  Changes vs original:
    - Added a small jitter buffer between UDP receive and I2S
      playback so network timing jitter doesn't cause audio
      underruns/clicks.
    - Serial debug prints gated behind DEBUG_AUDIO (off by
      default) since Serial.printf() blocks the loop for
      several ms at 115200 baud, which was stalling audio.
    - Slightly larger DMA buffer count for extra slack.
*/

#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include "driver/i2s.h"
#include <cstring>
#include <math.h>

// ================== DEBUG ==================
#define DEBUG_AUDIO 0   // set to 1 to re-enable verbose Serial logging

// ================== CAU HINH WIFI ==================

//const char* WIFI_SSID     = "Redmi Note 13 Pro 5G";
//const char* WIFI_PASSWORD = "Hailam09";

const char* WIFI_SSID     = "A06 của Phú";
const char* WIFI_PASSWORD = "Chiphuhang123";



const uint16_t UDP_PORT = 3333;
IPAddress broadcastIP(255, 255, 255, 255);

WiFiUDP udp;

// ================== CAU HINH CHAN - ROBOT (KHONG DOI) ==================
#define I2S_PORT       I2S_NUM_0

#define MIC_SCK_PIN    32
#define MIC_WS_PIN     25
#define MIC_SD_PIN     36

#define SPK_BCLK_PIN   32
#define SPK_LRC_PIN    25
#define SPK_DIN_PIN    2

#define PTT_PIN        39   // active HIGH

// ================== CAU HINH AM THANH ==================
#define AUDIO_SHIFT 16 

#define SAMPLE_RATE         16000
#define DMA_BUF_LEN         256
#define DMA_BUF_COUNT       6      // was 4 - a bit more slack
#define SAMPLES_PER_CHUNK   128

int16_t sampleBuffer[SAMPLES_PER_CHUNK];

enum I2SMode { MODE_NONE, MODE_MIC_RX, MODE_SPEAKER_TX };
I2SMode currentI2SMode = MODE_NONE;

// ================== JITTER BUFFER (PLAYBACK SMOOTHING) ==================
#define JITTER_SLOTS      8   // ~64ms max buffered at 8ms/slot
#define PREBUFFER_SLOTS   3   // ~24ms buffered before playback starts

int16_t  jitterBuf[JITTER_SLOTS][SAMPLES_PER_CHUNK];
uint16_t jitterLen[JITTER_SLOTS];
int jHead = 0, jTail = 0, jCount = 0;
bool playbackStarted = false;

// ================== FORWARD DECLARATIONS ==================
// (needed in a .cpp file - the Arduino IDE normally auto-generates
// these for .ino files, but a plain .cpp build needs them explicit)
void jitterReset();
void jitterPush(const int16_t* data, int len);
bool jitterPop(int16_t** dataOut, uint16_t* lenOut);
void switchToMicMode();
void switchToSpeakerMode();
void setup();
void loop();

int16_t softLimit(int32_t s) {
  const int32_t THRESHOLD = 26000; // start soft-limiting before the hard ceiling
  const float KNEE = 4000.0f;
  if (s > THRESHOLD) {
    s = THRESHOLD + (int32_t)(KNEE * tanhf((s - THRESHOLD) / KNEE));
  } else if (s < -THRESHOLD) {
    s = -THRESHOLD + (int32_t)(KNEE * tanhf((s + THRESHOLD) / KNEE));
  }
  if (s > 32767) s = 32767;
  if (s < -32768) s = -32768;
  return (int16_t)s;
}

// ================== JITTER BUFFER IMPL ==================
void jitterReset() {
  jHead = jTail = jCount = 0;
  playbackStarted = false;
}

void jitterPush(const int16_t* data, int len) {
  if (jCount >= JITTER_SLOTS) {
    // Buffer full: drop the oldest slot to keep latency bounded
    jTail = (jTail + 1) % JITTER_SLOTS;
    jCount--;
  }
  memcpy(jitterBuf[jHead], data, len * sizeof(int16_t));
  jitterLen[jHead] = (uint16_t)len;
  jHead = (jHead + 1) % JITTER_SLOTS;
  jCount++;
}

bool jitterPop(int16_t** dataOut, uint16_t* lenOut) {
  if (jCount == 0) return false;
  *dataOut = jitterBuf[jTail];
  *lenOut  = jitterLen[jTail];
  jTail = (jTail + 1) % JITTER_SLOTS;
  jCount--;
  return true;
}

// ================== I2S MODE SWITCHING ==================
void switchToMicMode() {
  if (currentI2SMode == MODE_MIC_RX) return;
  if (currentI2SMode != MODE_NONE) {
    i2s_driver_uninstall(I2S_PORT);
  }
  i2s_config_t i2s_config = {
    .mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX),
    .sample_rate = SAMPLE_RATE,
    .bits_per_sample = I2S_BITS_PER_SAMPLE_32BIT,
    .channel_format = I2S_CHANNEL_FMT_ONLY_LEFT,
    .communication_format = I2S_COMM_FORMAT_STAND_I2S,
    .intr_alloc_flags = ESP_INTR_FLAG_LEVEL1,
    .dma_buf_count = DMA_BUF_COUNT,
    .dma_buf_len = DMA_BUF_LEN,
    .use_apll = false,
    .tx_desc_auto_clear = false,
    .fixed_mclk = 0
  };
  i2s_pin_config_t pin_config = {
    .mck_io_num = I2S_PIN_NO_CHANGE,
    .bck_io_num = MIC_SCK_PIN,
    .ws_io_num = MIC_WS_PIN,
    .data_out_num = I2S_PIN_NO_CHANGE,
    .data_in_num = MIC_SD_PIN
  };
  i2s_driver_install(I2S_PORT, &i2s_config, 0, NULL);
  i2s_set_pin(I2S_PORT, &pin_config);
  currentI2SMode = MODE_MIC_RX;
  Serial.println("[I2S] Chuyen sang che do MIC (RX)");
}

void switchToSpeakerMode() {
  if (currentI2SMode == MODE_SPEAKER_TX) return;
  if (currentI2SMode != MODE_NONE) {
    i2s_driver_uninstall(I2S_PORT);
  }
  i2s_config_t i2s_config = {
    .mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_TX),
    .sample_rate = SAMPLE_RATE,
    .bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT,
    .channel_format = I2S_CHANNEL_FMT_ONLY_LEFT,
    .communication_format = I2S_COMM_FORMAT_STAND_I2S,
    .intr_alloc_flags = ESP_INTR_FLAG_LEVEL1,
    .dma_buf_count = DMA_BUF_COUNT,
    .dma_buf_len = DMA_BUF_LEN,
    .use_apll = false,
    .tx_desc_auto_clear = true,
    .fixed_mclk = 0
  };
  i2s_pin_config_t pin_config = {
    .mck_io_num = I2S_PIN_NO_CHANGE,
    .bck_io_num = SPK_BCLK_PIN,
    .ws_io_num = SPK_LRC_PIN,
    .data_out_num = SPK_DIN_PIN,
    .data_in_num = I2S_PIN_NO_CHANGE
  };
  i2s_driver_install(I2S_PORT, &i2s_config, 0, NULL);
  i2s_set_pin(I2S_PORT, &pin_config);
  currentI2SMode = MODE_SPEAKER_TX;
  Serial.println("[I2S] Chuyen sang che do LOA (TX)");
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  pinMode(PTT_PIN, INPUT);

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.print("[ROBOT] Dang ket noi WiFi");
  while (WiFi.status() != WL_CONNECTED) {
    delay(300);
    Serial.print(".");
  }
  Serial.println();
  WiFi.setSleep(WIFI_PS_NONE);

  Serial.print("[ROBOT] Da ket noi! IP: ");
  Serial.println(WiFi.localIP());

  udp.begin(UDP_PORT);
  Serial.printf("[ROBOT] Dang lang nghe UDP broadcast tren cong %d\n", UDP_PORT);

  switchToSpeakerMode();

  Serial.println("=== [ROBOT] SETUP HOAN TAT ===");
}

void loop() {
  // ---------------- TRANSMIT (PTT held) ----------------
  if (digitalRead(PTT_PIN) == HIGH) {
    Serial.println("[ROBOT] Bat dau phat (Started transmitting)");
    switchToMicMode();

    unsigned long start_time = millis();
    int packetCounter = 0;
    while (millis() - start_time < 1000 || digitalRead(PTT_PIN) == HIGH) {
      size_t bytesRead = 0;
      int32_t rawBuffer[SAMPLES_PER_CHUNK];
      i2s_read(I2S_PORT, rawBuffer, sizeof(rawBuffer), &bytesRead, portMAX_DELAY);
      int samplesRead = bytesRead / sizeof(int32_t);

      for (int i = 0; i < samplesRead; i++) {
        int32_t s = rawBuffer[i] >> AUDIO_SHIFT;
        sampleBuffer[i] = softLimit(s);
      }

      udp.beginPacket(broadcastIP, UDP_PORT);
      udp.write((uint8_t*)sampleBuffer, samplesRead * sizeof(int16_t));
      udp.endPacket();

      packetCounter++;
#if DEBUG_AUDIO
      if (packetCounter % 20 == 0) {
        Serial.printf("[MIC] Goi %d | samplesRead=%d\n", packetCounter, samplesRead);
      }
#endif
    }
    Serial.println("[ROBOT] Ket thuc phat (Finished transmitting)");
  }

  // ---------------- RECEIVE (PTT released) ----------------
  Serial.println("[ROBOT] Bat dau nhan (Started Receiving)");
  switchToSpeakerMode();
  jitterReset();

  unsigned long start_time = millis();
#if DEBUG_AUDIO
  int recvCounter = 0;
#endif
  while (millis() - start_time < 1000 || digitalRead(PTT_PIN) == LOW) {

    // Drain ALL currently queued UDP packets into the jitter buffer.
    // This decouples "when packets arrive" from "when we play them".
    int packetSize;
    while ((packetSize = udp.parsePacket()) > 0) {
      IPAddress senderIP = udp.remoteIP();
      int16_t tempBuf[SAMPLES_PER_CHUNK];
      int len = udp.read((uint8_t*)tempBuf, sizeof(tempBuf));
      if (senderIP != WiFi.localIP() && len > 0) {
        jitterPush(tempBuf, len / sizeof(int16_t));
      }
    }

    // Only start playback once we have a small pre-buffer built up
    if (!playbackStarted && jCount >= PREBUFFER_SLOTS) {
      playbackStarted = true;
    }

    if (playbackStarted) {
      int16_t* data;
      uint16_t sampleCount;
      if (jitterPop(&data, &sampleCount)) {
        size_t bytesWritten = 0;
        i2s_write(I2S_PORT, data, sampleCount * sizeof(int16_t), &bytesWritten, portMAX_DELAY);
#if DEBUG_AUDIO
        recvCounter++;
        if (recvCounter % 20 == 0) {
          Serial.printf("[SPK] Da phat %d goi | buffer=%d\n", recvCounter, jCount);
        }
#endif
      } else {
        // Ran out of buffered audio - wait for it to refill rather
        // than writing directly and risking another underrun click
        playbackStarted = false;
        delay(1);
      }
    } else {
      delay(1);
    }
  }
  Serial.println("[ROBOT] Ket thuc nhan (Finished Receiving)");
}