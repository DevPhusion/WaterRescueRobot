/*
  ============================================================
  ROBOT MAIN - GOP 2 CHUC NANG TREN 1 MACH ESP32:
    1) BO DAM 2 CHIEU (WiFi UDP + I2S mic/loa) - RECEIVER
       (ban SMOOTHED AUDIO moi: co jitter buffer + soft limiter)
    2) DIEU KHIEN DI CHUYEN (tay PS2 + PCA9685 + TA6586)
  ============================================================
  KIEN TRUC (KHONG DOI SO VOI BAN GOC):
    - CORE 1 (loop() mac dinh cua Arduino): dieu khien dong co,
      chay 50Hz, KHONG bi chan boi audio.
    - CORE 0 (task rieng do code nay tao ra bang FreeRTOS):
      toan bo logic bo dam 2 chieu (WiFi/UDP/I2S), boc trong
      vong for(;;) vo han.

  BAN CAP NHAT NAY: chi thay THAN AUDIO (Phan 1) bang phien ban
  "SMOOTHED AUDIO" moi nhat ban gui (jitter buffer + soft-limiter
  + debug gate DEBUG_AUDIO + DMA_BUF_COUNT lon hon). TOAN BO phan
  dieu khien di chuyen (PS2 + PCA9685 + TA6586, enum DriveMode,
  ramp toc do, brake...) GIU NGUYEN 100% - khong sua bat ky dong
  nao trong logic lai xe.

  PIN VA CONFIG GIU NGUYEN:
    - Audio (ROBOT/RECEIVER): GPIO 32, 25, 36, 2, 39 (PTT, INPUT thuong)
    - PS2:   GPIO 12, 13, 14, 15
    - I2C (PCA9685): GPIO 21 (SDA), 22 (SCL) - mac dinh ESP32
  Khong co xung dot chan giua 2 he thong.

  LUU Y VE ENUM (van con nguyen tu ban truoc):
  Enum I2SMode va enum DriveMode deu la unscoped enum, chia se
  chung namespace bao quanh. Cac thanh vien cua DriveMode da duoc
  doi ten thanh DRIVE_NONE/DRIVE_FORWARD/DRIVE_LEFT/DRIVE_RIGHT de
  khong trung voi MODE_NONE cua I2SMode.

  LUU Y VE PROTOTYPE (van con nguyen tu ban truoc):
  Arduino IDE tu dong chen prototype cho MOI ham len dau file,
  TRUOC ca khi enum DriveMode duoc dinh nghia. Da giu nguyen
  prototype thu cong cho readDriveMode() va modeName() ngay sau
  enum DriveMode, dung vi tri nhu ban goc.
  ============================================================
*/

#include <WiFi.h>
#include <WiFiUdp.h>
#include "driver/i2s.h"
#include <cstring>
#include <math.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <PS2X_lib.h>

// ============================================================
// ============  PHAN 1: BO DAM 2 CHIEU (AUDIO)  =============
// ============  (SMOOTHED AUDIO - jitter buffer)  ============
// ============================================================

// ================== DEBUG ==================
#define DEBUG_AUDIO 0   // set to 1 de bat lai Serial log chi tiet

// ================== CAU HINH WIFI ==================
// SSID/PASSWORD cu (da doi):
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
// Broadcast frames get no MAC-layer ACK/retry in 802.11, so at weak
// signal they simply vanish -> audio cracks. Unicast frames DO get
// hardware retry. Each side learns the other's IP from any packet it
// receives and switches to unicast automatically.
IPAddress peerIP(0, 0, 0, 0);
bool havePeer = false;
unsigned long lastHelloSentMs = 0;
const unsigned long HELLO_INTERVAL_MS = 2000; // gui lai HELLO moi 2s khi dang nghe
const uint16_t HELLO_MARKER = 0xFFFF;         // goi 2 byte nay = HELLO, khong phai audio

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
#define DMA_BUF_COUNT       6      // truoc la 4 - them chut du dia
#define SAMPLES_PER_CHUNK   128

int16_t sampleBuffer[SAMPLES_PER_CHUNK];

enum I2SMode { MODE_NONE, MODE_MIC_RX, MODE_SPEAKER_TX };
I2SMode currentI2SMode = MODE_NONE;

// ================== JITTER BUFFER (PLAYBACK SMOOTHING) ==================
#define JITTER_SLOTS      10   // tang tu 8 -> 10 de chiu duoc jitter nhieu hon
#define PREBUFFER_SLOTS   4    // tang tu 3 -> 4 (~32ms) truoc khi phat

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

const int MAX_CONCEAL_CHUNKS = 3;         // toi da "bia" 3 khoi (~24ms) khi mat goi lien tiep
const float CONCEAL_UNDERRUN_GAIN = 0.4f; // am luong khi che giau underrun

// ================== PLAYBACK GAIN (TANG AM LUONG LOA) ==================
// Am thanh nhan duoc thuong khong dat toi muc toi da loa co the phat,
// vi mic ben kia khong luon thu du to. Khuech dai them truoc khi ghi
// ra I2S, nhung PHAI qua soft-limiter (ham softLimit() da co) de tranh
// bi "vo tieng"/ram khi khuech dai lam vuot tran 16-bit.
// Chinh so nay de tang/giam am luong: 1.0 = khong doi, cang cao cang to.
#define PLAYBACK_GAIN 2.5f

int16_t softLimit(int32_t s); // forward decl - dinh nghia ben duoi, dung o day truoc

// Khuech dai roi ghi ra loa qua I2S, dung chung soft-limiter voi duong TX
// de tranh clipping/ram khi tang gain.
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

// Gui 1 goi "HELLO" (chi 2 byte marker) de doi phuong hoc duoc IP cua
// minh. Luon gui broadcast (day chinh la co che de "kham pha" doi phuong).
void sendHello() {
  udp.beginPacket(broadcastIP, UDP_PORT);
  udp.write((uint8_t*)&HELLO_MARKER, sizeof(HELLO_MARKER));
  udp.endPacket();
}

// Mot lan lap cua logic bo dam - noi dung y het ben trong loop() cua
// ban "SMOOTHED AUDIO" moi nhat, chi doi ten thanh ham rieng de goi
// lien tuc trong vong for(;;) cua task audio tren core 0.
void audioLoopOnce() {
  // ---------------- TRANSMIT (giu PTT) ----------------
  if (digitalRead(PTT_PIN) == HIGH) {
    Serial.println("[ROBOT] Bat dau phat (Started transmitting)");
    switchToMicMode();

    static uint16_t txSeq = 0;

    unsigned long start_time = millis();
    int packetCounter = 0;
    while (millis() - start_time < 1000 || digitalRead(PTT_PIN) == HIGH) {
      size_t bytesRead = 0;
      int32_t rawBuffer[SAMPLES_PER_CHUNK];
      i2s_read(I2S_PORT, rawBuffer, sizeof(rawBuffer), &bytesRead, portMAX_DELAY);
      int samplesRead = bytesRead / sizeof(int32_t);
      if (samplesRead > SAMPLES_PER_CHUNK) samplesRead = SAMPLES_PER_CHUNK;

      for (int i = 0; i < samplesRead; i++) {
        int32_t s = rawBuffer[i] >> 16;
        sampleBuffer[i] = softLimit(s);
       // int32_t s = rawBuffer[i] >> 14;
       // if (s > 32767) s = 32767;
       // if (s < -32768) s = -32768;
       // sampleBuffer[i] = (int16_t)s;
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

      packetCounter++;
#if DEBUG_AUDIO
      if (packetCounter % 20 == 0) {
        Serial.printf("[MIC] Goi %d | samplesRead=%d\n", packetCounter, samplesRead);
      }
#endif
    }
    Serial.println("[ROBOT] Ket thuc phat (Finished transmitting)");
  }

  // ---------------- RECEIVE (tha PTT) ----------------
  Serial.println("[ROBOT] Bat dau nhan (Started Receiving)");
  switchToSpeakerMode();
  jitterReset();

  unsigned long start_time = millis();
#if DEBUG_AUDIO
  int recvCounter = 0;
  int lostCounter = 0;
#endif
  while (millis() - start_time < 1000 || digitalRead(PTT_PIN) == LOW) {

    // Gui lai HELLO dinh ky trong luc dang nghe, de tu dong hoc/lam
    // moi IP doi phuong (vd sau khi ho khoi dong lai).
    if (millis() - lastHelloSentMs > HELLO_INTERVAL_MS) {
      sendHello();
      lastHelloSentMs = millis();
    }

    // Hut het cac goi UDP dang cho vao jitter buffer. Viec nay tach
    // rieng "khi nao goi tin den" khoi "khi nao phat goi tin".
    int packetSize;
    while ((packetSize = udp.parsePacket()) > 0) {
      IPAddress senderIP = udp.remoteIP();
      if (senderIP == WiFi.localIP()) continue; // bo qua goi cua chinh minh

      uint8_t rawBuf[sizeof(uint16_t) + SAMPLES_PER_CHUNK * sizeof(int16_t)];
      int len = udp.read(rawBuf, sizeof(rawBuf));
      if (len < (int)sizeof(uint16_t)) continue; // goi loi/qua ngan

      // Bat ky goi hop le nao tu doi phuong cung giup ta hoc/lam moi IP
      // cua ho -> tu dong chuyen sang unicast, tu phuc hoi neu IP thay doi.
      peerIP = senderIP;
      havePeer = true;

      uint16_t seq;
      memcpy(&seq, rawBuf, sizeof(uint16_t));

      if (len == (int)sizeof(uint16_t)) {
        continue; // day la goi HELLO thuan, khong co audio
      }

      int16_t* samples = (int16_t*)(rawBuf + sizeof(uint16_t));
      int numSamples = (len - (int)sizeof(uint16_t)) / (int)sizeof(int16_t);
      if (numSamples <= 0) continue;

      // ---- Phat hien mat goi qua sequence number ----
      if (haveExpectedSeq) {
        uint16_t missing = (uint16_t)(seq - expectedRxSeq); // wrap-safe
        if (missing > 0 && missing < 1000 && haveLastGood) {
          int concealCount = (missing < (uint16_t)MAX_CONCEAL_CHUNKS) ? missing : MAX_CONCEAL_CHUNKS;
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
        // missing am/qua lon (goi tre/trung/seq reset) -> bo qua bia,
        // chi dong bo lai theo goi hien tai.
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
        // mot ban mo dan (fade) cua khoi am thanh cuoi cung cho muot hon,
        // roi cho buffer day lai.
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
  Serial.println("[ROBOT] Ket thuc nhan (Finished Receiving)");
}

// Task FreeRTOS chay rieng tren CORE 0 - chi lam viec voi audio,
// khong bao gio dung yen (for(;;) vo han).
void audioTask(void *pvParameters) {
  for (;;) {
    audioLoopOnce();
    // Nhuong CPU 1 tick cho scheduler, tranh trigger watchdog trong
    // cac truong hop bat thuong (vd mat WiFi lien tuc parsePacket=0).
    vTaskDelay(1);
  }
}

// ============================================================
// ==========  PHAN 2: DIEU KHIEN DI CHUYEN (PS2)  ============
// ============  (GIU NGUYEN 100% - KHONG SUA)  ===============
// ============================================================
/*
  Board: VIA Banh Mi (ESP32-WROVER) + VIA Motorshield (PCA9685 + TA6586 H-bridges)

  Hanh vi:
    - Forward (D-pad Up hoac left stick Up): ca 2 dong co (MT3+MT4) tang toc cung luc.
    - Left    (D-pad Left hoac left stick Left): MT4 tang toc, MT3 bi phanh chu dong.
    - Right   (D-pad Right hoac left stick Right): MT3 tang toc, MT4 bi phanh chu dong.
    - Down (D-pad Down / stick Down), hoac tha het cac nut: dong co dang chay se
      giam toc ve 0 voi cung toc do luc tang toc.

  MT3 -> PCA9685 channel 10 (BI), channel 11 (FI)
  MT4 -> PCA9685 channel 12 (BI), channel 13 (FI)

  TA6586 truth table:
    FI=H, BI=L -> quay "forward" (dung de lai xe)
    FI=L, BI=H -> quay "backward" (khong dung trong module nay)
    FI=H, BI=H -> phanh chu dong (short-brake)
    FI=L, BI=L -> tha troi (coast)

  Thu vien can cai truoc khi nap:
    - Adafruit PWM Servo Driver Library
    - PS2X_lib, ban fork tuong thich ESP32:
      https://github.com/makerviet/Arduino-PS2X-ESP32-Makerbot

  QUAN TRONG: rut bo thu PS2 truoc khi nap firmware moi, giong huong dan
  cua board VIA.
*/

// ---------------- Chan tay cam PS2 ----------------
#define PS2_DAT 12  // MISO
#define PS2_CMD 13  // MOSI
#define PS2_SEL 15  // SS / Attention
#define PS2_CLK 14  // SCK

PS2X ps2x;

// ---------------- PCA9685 / motor shield ----------------
Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver();  // dia chi I2C mac dinh 0x40

const uint8_t MT1_BI_CH = 14;
const uint8_t MT1_FI_CH = 15;
const uint8_t MT2_BI_CH = 8;
const uint8_t MT2_FI_CH = 9;

// Neu 1 dong co quay "sai" chieu vat ly sau khi test, doi flag nay thanh true.
bool invertMotorMT1 = false;
bool invertMotorMT2 = false;

// ---------------- Cau hinh toc do ramp ----------------
const uint16_t START_PWM = 700;
const uint16_t MAX_PWM   = 1000;
const uint16_t BRAKE_PWM = 2400;
const unsigned long RAMP_TIME_MS = 3000;
const float RAMP_RATE = (float)(MAX_PWM - START_PWM) / (float)RAMP_TIME_MS;

// ---------------- Timing vong dieu khien ----------------
const unsigned long CONTROL_INTERVAL_MS = 20;  // ~50Hz
unsigned long lastControlTime = 0;

// ---------------- Deadzone can stick ----------------
const int STICK_CENTER = 128;
const int STICK_DEADZONE = 64;

// ---------------- Toc do dang lenh cho tung dong co ----------------
float speedMT1 = 0;
float speedMT2 = 0;

// Da doi ten cac thanh vien de tranh trung "MODE_NONE" voi enum I2SMode
// o tren (I2SMode va DriveMode deu la unscoped enum, chia se chung
// namespace bao quanh -> trung ten se gay loi bien dich).
enum DriveMode { DRIVE_NONE, DRIVE_FORWARD, DRIVE_LEFT, DRIVE_RIGHT };

// QUAN TRONG: Arduino IDE tu dong chen "function prototype" cho MOI ham
// len DAU file (ngay sau cac dong #include), TRUOC ca khi enum DriveMode
// o tren duoc nhin thay. Vi 2 ham ben duoi tra ve/nhan kieu DriveMode,
// prototype tu sinh cua Arduino se bi dat truoc enum -> loi "DriveMode
// does not name a type". Khai bao thu cong prototype ngay tai day (sau
// khi enum da duoc dinh nghia) de Arduino KHONG tu sinh ban loi nua.
DriveMode readDriveMode();
const char* modeName(DriveMode m);

DriveMode readDriveMode() {
  bool up    = ps2x.Button(PSB_PAD_UP)    || (ps2x.Analog(PSS_LY) < (STICK_CENTER - STICK_DEADZONE));
  bool down  = ps2x.Button(PSB_PAD_DOWN)  || (ps2x.Analog(PSS_LY) > (STICK_CENTER + STICK_DEADZONE));
  bool left  = ps2x.Button(PSB_PAD_LEFT)  || (ps2x.Analog(PSS_LX) < (STICK_CENTER - STICK_DEADZONE));
  bool right = ps2x.Button(PSB_PAD_RIGHT) || (ps2x.Analog(PSS_LX) > (STICK_CENTER + STICK_DEADZONE));

  if (down) return DRIVE_NONE;
  if (up) return DRIVE_FORWARD;
  if (left && right) return DRIVE_NONE;
  if (left) return DRIVE_LEFT;
  if (right) return DRIVE_RIGHT;
  return DRIVE_NONE;
}

void updateMotor(bool isDriving, bool isBraking, float &speed, uint8_t biCh, uint8_t fiCh,
                  bool invert, unsigned long dt) {
  uint8_t BI = invert ? fiCh : biCh;
  uint8_t FI = invert ? biCh : fiCh;

  if (isBraking) {
    speed = 0;
    pwm.setPin(BI, BRAKE_PWM);
    pwm.setPin(FI, BRAKE_PWM);
    return;
  }

  if (isDriving) {
    if (speed <= 0) {
      speed = START_PWM;
    } else {
      speed += RAMP_RATE * dt;
      if (speed > MAX_PWM) speed = MAX_PWM;
    }
  } else {
    if (speed > 0) {
      speed -= RAMP_RATE * dt;
      if (speed < 0) speed = 0;
    }
  }

  pwm.setPin(BI, 0);
  pwm.setPin(FI, (uint16_t)speed);
}

void coastMotor(uint8_t biCh, uint8_t fiCh) {
  pwm.setPin(biCh, 0);
  pwm.setPin(fiCh, 0);
}

const char* modeName(DriveMode m) {
  switch (m) {
    case DRIVE_FORWARD: return "FORWARD";
    case DRIVE_LEFT:     return "LEFT";
    case DRIVE_RIGHT:    return "RIGHT";
    default:             return "NONE/DECEL";
  }
}

// ============================================================
// ====================  SETUP / LOOP  =======================
// ============================================================

void setup() {
  Serial.begin(115200);
  delay(1000);

  // ---------- Khoi tao audio (WiFi, UDP, I2S loa) ----------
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

  // Day cong suat phat WiFi len muc toi da de tang tam va do tin cay
  // o vung song yeu.
  WiFi.setTxPower(WIFI_POWER_19_5dBm);

  Serial.print("[ROBOT] Da ket noi! IP: ");
  Serial.println(WiFi.localIP());

  udp.begin(UDP_PORT);
  Serial.printf("[ROBOT] Dang lang nghe UDP tren cong %d\n", UDP_PORT);

  switchToSpeakerMode();
  jitterReset();

  // Gui vai goi HELLO ngay luc khoi dong de hoc IP doi phuong cang som
  // cang tot (khong phai cho den khi co nguoi bam PTT ben kia).
  for (int i = 0; i < 3; i++) {
    sendHello();
    delay(100);
  }
  lastHelloSentMs = millis();

  // ---------- Khoi tao PCA9685 (dong co) ----------
  Wire.begin();  // SDA=21, SCL=22 mac dinh ESP32
  pwm.begin();
  pwm.setOscillatorFrequency(27000000);
  pwm.setPWMFreq(50);
  Wire.setClock(400000);

  coastMotor(MT1_BI_CH, MT1_FI_CH);
  coastMotor(MT2_BI_CH, MT2_FI_CH);

  // ---------- Khoi tao tay cam PS2 ----------
  int error = -1;
  for (int i = 0; i < 10; i++) {
    delay(1000);
    error = ps2x.config_gamepad(PS2_CLK, PS2_CMD, PS2_SEL, PS2_DAT, false, false);
    Serial.print(".");
    if (!error) break;
  }
  Serial.println();
  if (error) {
    Serial.println("PS2 controller NOT connected - check wiring/power. Motors will stay idle.");
  } else {
    Serial.println("PS2 controller connected.");
  }

  // ---------- Tao task audio rieng tren CORE 0 ----------
  // loop() mac dinh cua Arduino chay tren CORE 1 se lo dieu khien dong co.
  xTaskCreatePinnedToCore(
    audioTask,      // ham task
    "AudioTask",    // ten task (debug)
    8192,           // stack size (byte)
    NULL,           // tham so truyen vao
    1,              // priority
    NULL,           // handle (khong can giu)
    0               // pin vao CORE 0
  );

  Serial.println("=== [ROBOT] SETUP HOAN TAT: AUDIO (core 0) + MOTOR (core 1) ===");
}

// loop() chay tren CORE 1 - CHI lo dieu khien dong co, khong bao gio bi
// audio lam nghen vi audio chay o task rieng tren core 0.
// (KHONG DOI GI O DAY SO VOI BAN GOC)
void loop() {
  unsigned long now = millis();
  if (now - lastControlTime < CONTROL_INTERVAL_MS) {
    return;
  }
  unsigned long dt = now - lastControlTime;
  lastControlTime = now;

  ps2x.read_gamepad(false, false);

  DriveMode mode = readDriveMode();

  bool mt1Driving = (mode == DRIVE_FORWARD || mode == DRIVE_RIGHT);
  bool mt1Braking = (mode == DRIVE_LEFT);
  bool mt2Driving = (mode == DRIVE_FORWARD || mode == DRIVE_LEFT);
  bool mt2Braking = (mode == DRIVE_RIGHT);

  updateMotor(mt1Driving, mt1Braking, speedMT1, MT1_BI_CH, MT1_FI_CH, invertMotorMT1, dt);
  updateMotor(mt2Driving, mt2Braking, speedMT2, MT2_BI_CH, MT2_FI_CH, invertMotorMT2, dt);

  Serial.print("Mode: ");
  Serial.print(modeName(mode));
  Serial.print("  MT1 PWM: ");
  Serial.print((int)speedMT1);
  Serial.print(mt1Braking ? " (BRAKE)" : "");
  Serial.print("  MT2 PWM: ");
  Serial.print((int)speedMT2);
  Serial.println(mt2Braking ? " (BRAKE)" : "");
}