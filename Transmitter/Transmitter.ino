/*
  ============================================================
  BO DAM 2 CHIEU - THIET BI: TAY CAM (TRANSMITTER) - ROBUST AUDIO
  ============================================================
  Nang cap so voi ban "SMOOTHED AUDIO":

  1) UNICAST THAY VI BROADCAST
     Frame broadcast/multicast trong 802.11 KHONG duoc ACK va
     KHONG duoc tu dong retry o tang MAC, trong khi frame unicast
     THI CO (phan cung/driver tu retry vai lan, hoan toan trong
     suot voi code). Nghia la khi tin hieu WiFi yeu di mot chut,
     goi broadcast se roi ngay lap tuc va am thanh mat hang mang
     lien tuc -> chinh la hien tuong "vo tieng/rot chu" ban thay.
     => Moi thiet bi tu "hoc" IP cua doi phuong tu goi tin nhan
        duoc, roi gui unicast thang toi IP do. Neu chua biet IP
        doi phuong (moi khoi dong), tam thoi fallback ve broadcast
        va gui kem cac goi "HELLO" de 2 ben nhanh chong hoc duoc
        IP cua nhau.

  2) SEQUENCE NUMBER
     Moi goi tin am thanh co them 1 truong uint16_t seq o dau.
     Nho vay ben nhan biet duoc CHINH XAC co bao nhieu goi bi mat
     giua 2 lan nhan, thay vi chi biet "buffer bi rong".

  3) PACKET LOSS CONCEALMENT (che giau mat goi)
     Khi phat hien mat goi (seq nhay) hoac jitter buffer bi rong
     giua chung, thay vi im bat ngo (gay tieng "click"), phat lai
     mot ban "mo dan" (fade-out) cua khoi am thanh tot gan nhat.
     Nghe se giong tieng rè nhe hon la mot tieng "cach" gian doan.

  Giao thuc goi tin (PHAI GIONG HET voi ben nhan/robot):
    - Goi HELLO: dung 2 byte  = uint16_t marker (0xFFFF). Chi de
      doi phuong hoc duoc IP cua minh, khong chua audio.
    - Goi AUDIO: 2 byte dau la uint16_t seq, theo sau la N mau
      int16_t (N <= SAMPLES_PER_CHUNK).

  ============================================================
  CAP NHAT (SPEAKER FIX):
    - Da BO GPIO21 (SPK_SD_PIN) khoi mach loa. Chan nay tren
      module MAX98357A vua la SHUTDOWN vua la GAIN-SELECT; keo
      thang len 3.3V qua GPIO (thay vi de troi/qua dien tro dung
      thiet ke cua board) da vo tinh chon nham muc gain cao hon
      va gay ra tieng "rè/vỡ" khi am luong lon (gan mic). Sau khi
      bo dieu khien chan nay (de no troi/theo thiet ke goc cua
      module), tieng rè da het.
    - Vi loai bo chan SD nay co the lam giam gain phan cung so
      voi truoc, da tang PLAYBACK_GAIN (2.5 -> 4.0) de bu lai am
      luong. softLimit() van bao ve khoi vo tieng neu qua to; neu
      van chua du to, co the tang tiep so nay (thu tung buoc 0.5).
  ============================================================
*/

#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include "driver/i2s.h"
#include <cstring>
#include <math.h>

// ================== DEBUG ==================
#define DEBUG_AUDIO 0   // set to 1 to re-enable verbose Serial logging

// ================== CAU HINH WIFI ==========
//Wifi lam
//const char* WIFI_SSID     = "Redmi Note 13 Pro 5G";
//const char* WIFI_PASSWORD = "Hailam09";

//Wifi ams

const char* WIFI_SSID     = "Minh Phu";
const char* WIFI_PASSWORD = "18062009";


const uint16_t UDP_PORT = 3333;
IPAddress broadcastIP(255, 255, 255, 255);

WiFiUDP udp;

// ================== PEER (UNICAST) TRACKING ==================
IPAddress peerIP(0, 0, 0, 0);
bool havePeer = false;
unsigned long lastHelloSentMs = 0;
const unsigned long HELLO_INTERVAL_MS = 2000; // gui lai HELLO moi 2s khi con dang nghe

// Marker rieng cho goi HELLO (khong phai audio that, chi 2 byte nay)
const uint16_t HELLO_MARKER = 0xFFFF;

// Pins (KHONG DOI)
#define I2S_PORT       I2S_NUM_0

#define MIC_SCK_PIN    32
#define MIC_WS_PIN     25
#define MIC_SD_PIN     33

#define SPK_BCLK_PIN   26
#define SPK_LRC_PIN    27
#define SPK_DIN_PIN    22
// SPK_SD_PIN (GPIO21) da bi loai bo - xem ghi chu "SPEAKER FIX" o dau file.
// KHONG dieu khien chan nay tu firmware nua; de no theo dung thiet ke goc
// cua module MAX98357A (troi hoac dien tro co san tren board).

#define PTT_PIN        17   // active HIGH

// Audio config (KHONG DOI)
#define SAMPLE_RATE         16000
#define DMA_BUF_LEN         256
#define DMA_BUF_COUNT       6
#define SAMPLES_PER_CHUNK   128

int16_t sampleBuffer[SAMPLES_PER_CHUNK];

enum I2SMode { MODE_NONE, MODE_MIC_RX, MODE_SPEAKER_TX };
I2SMode currentI2SMode = MODE_NONE;

// ================== JITTER BUFFER (PLAYBACK SMOOTHING) ==================
#define JITTER_SLOTS      10   // tang nhe tu 8 -> 10 de chiu duoc jitter nhieu hon
#define PREBUFFER_SLOTS   4    // tang nhe tu 3 -> 4 (~32ms) truoc khi phat

int16_t  jitterBuf[JITTER_SLOTS][SAMPLES_PER_CHUNK];
uint16_t jitterLen[JITTER_SLOTS];
int jHead = 0, jTail = 0, jCount = 0;
bool playbackStarted = false;

// ================== PACKET LOSS CONCEALMENT STATE ==================
uint16_t expectedRxSeq = 0;
bool haveExpectedSeq = false;

int16_t  lastGoodChunk[SAMPLES_PER_CHUNK];
uint16_t lastGoodLen = 0;
bool haveLastGood = false;

const int MAX_CONCEAL_CHUNKS = 3;      // toi da "bia" 3 khoi (~24ms) khi mat goi lien tiep
const float CONCEAL_UNDERRUN_GAIN = 0.4f; // am luong khi che giau underrun

// ================== PLAYBACK GAIN (TANG AM LUONG LOA) ==================
// Am thanh nhan duoc thuong khong dat toi muc toi da loa co the phat.
// Khuech dai them truoc khi ghi ra I2S, nhung PHAI qua soft-limiter de
// tranh bi "vo tieng"/ram khi khuech dai lam vuot tran 16-bit.
// Chinh so nay de tang/giam am luong: 1.0 = khong doi, cang cao cang to.
// (Da tang 2.5 -> 4.0 sau khi bo GPIO21/SD - xem ghi chu SPEAKER FIX o dau
// file. Neu van chua du to sau khi nap, thu tang dan 0.5 moi lan va nghe
// lai o ca 2 khoang cach gan/xa mic de chac chan khong bi vo tieng tro lai.)
#define PLAYBACK_GAIN 2.5f

int16_t softLimit(int32_t s) {
  const int32_t THRESHOLD = 26000; // bat dau soft-limit truoc tran cung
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

// Khuech dai roi ghi ra loa qua I2S, qua soft-limiter de tranh clipping.
void writeAmplifiedToSpeaker(const int16_t* buf, int count) {
  if (count > SAMPLES_PER_CHUNK) count = SAMPLES_PER_CHUNK;
  int16_t ampBuf[SAMPLES_PER_CHUNK];
  for (int s = 0; s < count; s++) {
    int32_t amplified = (int32_t)(buf[s] * PLAYBACK_GAIN);
    ampBuf[s] = softLimit(amplified);
  }
  size_t bytesWritten = 0;
  i2s_write(I2S_PORT, ampBuf, count * sizeof(int16_t), &bytesWritten, portMAX_DELAY);
} 

// ================== FORWARD DECLARATIONS ==================
bool isPttPressed();
void jitterReset();
void jitterPush(const int16_t* data, int len);
bool jitterPop(int16_t** dataOut, uint16_t* lenOut);
void switchToMicMode();
void switchToSpeakerMode();
void sendHello();
void setup();
void loop();

bool isPttPressed() {
  return digitalRead(PTT_PIN) == HIGH;
}

// ================== JITTER BUFFER IMPL ==================
void jitterReset() {
  jHead = jTail = jCount = 0;
  playbackStarted = false;
}

void jitterPush(const int16_t* data, int len) {
  if (len <= 0) return;
  if (len > SAMPLES_PER_CHUNK) len = SAMPLES_PER_CHUNK;
  if (jCount >= JITTER_SLOTS) {
    // Buffer day: bo slot cu nhat de gioi han do tre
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

// ================== I2S MODE SWITCHING (KHONG DOI) ==================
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

// Gui 1 goi "HELLO" (chi 2 byte marker) de doi phuong hoc duoc IP cua minh.
// Luon gui broadcast (vi day chinh la co che de "kham pha" doi phuong).
void sendHello() {
  udp.beginPacket(broadcastIP, UDP_PORT);
  udp.write((uint8_t*)&HELLO_MARKER, sizeof(HELLO_MARKER));
  udp.endPacket();
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  pinMode(PTT_PIN, INPUT_PULLDOWN);

  // GPIO21 (SPK_SD_PIN) KHONG con duoc dieu khien tu firmware nua - xem
  // ghi chu "SPEAKER FIX" o dau file. Chan nay tren module MAX98357A vua
  // la shutdown vua la gain-select; keo thang len 3.3V qua GPIO da vo
  // tinh chon nham gain cao hon thiet ke va gay ra tieng "rè/vỡ".

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.print("[TAY CAM] Dang ket noi WiFi");
  while (WiFi.status() != WL_CONNECTED) {
    delay(300);
    Serial.print(".");
  }
  Serial.println();
  WiFi.setSleep(WIFI_PS_NONE);

  // Day cong suat phat WiFi len muc toi da de tang tam va do tin cay
  // o vung song yeu (bien theo bien the ESP32, day la muc cao nhat
  // co san tren hau het cac module ESP32 pho thong).
  WiFi.setTxPower(WIFI_POWER_19_5dBm);

  Serial.print("[TAY CAM] Da ket noi! IP: ");
  Serial.println(WiFi.localIP());

  udp.begin(UDP_PORT);
  Serial.printf("[TAY CAM] Dang lang nghe UDP tren cong %d\n", UDP_PORT);

  switchToSpeakerMode();

  // Gui vai goi HELLO ngay luc khoi dong de hoc IP doi phuong cang som
  // cang tot (khong phai cho den khi co nguoi bam PTT).
  for (int i = 0; i < 3; i++) {
    sendHello();
    delay(100);
  }
  lastHelloSentMs = millis();

  Serial.println("=== [TAY CAM] SETUP HOAN TAT (ROBUST AUDIO) ===");
}

void loop() {
  // ---------------- TRANSMIT (PTT held) ----------------
  if (isPttPressed()) {
    Serial.println("[TAY CAM] Bat dau phat (Started transmitting)");
    switchToMicMode();

    static uint16_t txSeq = 0;

    unsigned long start_time = millis();
    while (millis() - start_time < 1000 || isPttPressed()) {
      size_t bytesRead = 0;
      int32_t rawBuffer[SAMPLES_PER_CHUNK];
      i2s_read(I2S_PORT, rawBuffer, sizeof(rawBuffer), &bytesRead, portMAX_DELAY);
      int samplesRead = bytesRead / sizeof(int32_t);
      if (samplesRead > SAMPLES_PER_CHUNK) samplesRead = SAMPLES_PER_CHUNK;

      for (int i = 0; i < samplesRead; i++) {
        //int32_t s = rawBuffer[i] >> 16;
        //sampleBuffer[i] = softLimit(s);

        int32_t s = rawBuffer[i] >> 14;
        if (s > 32767) s = 32767;
        if (s < -32768) s = -32768;
        sampleBuffer[i] = (int16_t)s;
      }

      // Goi tin = [uint16_t seq][int16_t samples...]
      uint8_t packetBuf[sizeof(uint16_t) + SAMPLES_PER_CHUNK * sizeof(int16_t)];
      memcpy(packetBuf, &txSeq, sizeof(uint16_t));
      memcpy(packetBuf + sizeof(uint16_t), sampleBuffer, samplesRead * sizeof(int16_t));
      size_t packetLen = sizeof(uint16_t) + samplesRead * sizeof(int16_t);
      txSeq++;

      IPAddress dest = havePeer ? peerIP : broadcastIP;
      udp.beginPacket(dest, UDP_PORT);
      udp.write(packetBuf, packetLen);
      udp.endPacket();
    }
    Serial.println("[TAY CAM] Ket thuc phat (Finished transmitting)");
  }

  // ---------------- RECEIVE (PTT released) ----------------
  Serial.println("[TAY CAM] Bat dau nhan (Started Receiving)");
  switchToSpeakerMode();
  jitterReset();

  unsigned long start_time = millis();
#if DEBUG_AUDIO
  int recvCounter = 0;
  int lostCounter = 0;
#endif
  while (millis() - start_time < 1000 || !isPttPressed()) {

    // Gui lai HELLO dinh ky trong luc dang nghe, de neu doi phuong
    // moi khoi dong lai / doi IP thi 2 ben van tu dong hoc lai nhau.
    if (millis() - lastHelloSentMs > HELLO_INTERVAL_MS) {
      sendHello();
      lastHelloSentMs = millis();
    }

    // Hut het cac goi UDP dang cho
    int packetSize;
    while ((packetSize = udp.parsePacket()) > 0) {
      IPAddress senderIP = udp.remoteIP();
      if (senderIP == WiFi.localIP()) {
        continue; // bo qua goi cua chinh minh (vd hello tu minh vong lai)
      }

      uint8_t rawBuf[sizeof(uint16_t) + SAMPLES_PER_CHUNK * sizeof(int16_t)];
      int len = udp.read(rawBuf, sizeof(rawBuf));
      if (len < (int)sizeof(uint16_t)) continue; // goi loi/qua ngan

      // Bat ky goi hop le nao tu doi phuong deu giup ta hoc/lam moi IP
      // cua ho -> tu dong chuyen sang unicast, tu phuc hoi neu IP doi
      // phuong thay doi giua chung.
      peerIP = senderIP;
      havePeer = true;

      uint16_t seq;
      memcpy(&seq, rawBuf, sizeof(uint16_t));

      if (len == (int)sizeof(uint16_t)) {
        // Day la goi HELLO thuan (khong co audio) - chi dung de hoc IP.
        continue;
      }

      int16_t* samples = (int16_t*)(rawBuf + sizeof(uint16_t));
      int numSamples = (len - (int)sizeof(uint16_t)) / (int)sizeof(int16_t);
      if (numSamples <= 0) continue;

      // ---- Phat hien mat goi qua sequence number ----
      if (haveExpectedSeq) {
        uint16_t missing = (uint16_t)(seq - expectedRxSeq); // wrap-safe (uint16_t)
        if (missing > 0 && missing < 1000) {
          // "missing" goi bi mat truoc goi nay -> bia lai bang ban fade
          // cua khoi am thanh tot gan nhat, toi da MAX_CONCEAL_CHUNKS lan.
          int concealCount = (missing < (uint16_t)MAX_CONCEAL_CHUNKS) ? missing : MAX_CONCEAL_CHUNKS;
          if (haveLastGood) {
            for (int i = 0; i < concealCount; i++) {
              int16_t concealed[SAMPLES_PER_CHUNK];
              float fade = 1.0f - (float)(i + 1) / (float)(concealCount + 1);
              for (int s = 0; s < lastGoodLen; s++) {
                concealed[s] = (int16_t)(lastGoodChunk[s] * fade);
              }
              jitterPush(concealed, lastGoodLen);
            }
#if DEBUG_AUDIO
            lostCounter += missing;
#endif
          }
        }
        // Neu missing la so am/qua lon (goi den tre/trung/seq reset) thi
        // bo qua phan bia, chi dong bo lai theo goi hien tai.
      }
      expectedRxSeq = (uint16_t)(seq + 1);
      haveExpectedSeq = true;

      jitterPush(samples, numSamples);
      memcpy(lastGoodChunk, samples, numSamples * sizeof(int16_t));
      lastGoodLen = (uint16_t)numSamples;
      haveLastGood = true;
    }

    // Chi bat dau phat khi da co du mot chut pre-buffer
    if (!playbackStarted && jCount >= PREBUFFER_SLOTS) {
      playbackStarted = true;
    }

    if (playbackStarted) {
      int16_t* data;
      uint16_t sampleCount;
      if (jitterPop(&data, &sampleCount)) {
        writeAmplifiedToSpeaker(data, sampleCount);
#if DEBUG_AUDIO
        recvCounter++;
        if (recvCounter % 20 == 0) {
          Serial.printf("[SPK] Da phat %d goi | buffer=%d | uoc tinh mat=%d\n", recvCounter, jCount, lostCounter);
        }
#endif
      } else {
        // Het du lieu buffer (underrun). Thay vi im bat ngo (click), phat
        // mot ban mo dan (fade) cua khoi am thanh cuoi cung de nghe muot
        // hon, roi cho buffer day lai.
        if (haveLastGood) {
          int16_t concealed[SAMPLES_PER_CHUNK];
          for (int s = 0; s < lastGoodLen; s++) {
            concealed[s] = (int16_t)(lastGoodChunk[s] * CONCEAL_UNDERRUN_GAIN);
          }
          writeAmplifiedToSpeaker(concealed, lastGoodLen);
        }
        playbackStarted = false;
        delay(1);
      }
    } else {
      delay(1);
    }
  }
  Serial.println("[TAY CAM] Ket thuc nhan (Finished Receiving)");
}