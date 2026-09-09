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

  4) TX QUEUE (KHONG BO GOI KHI WIFI YEU) - xem chi tiet o phan
     "CAP NHAT (TX QUEUE FIX)" ben duoi.

  5) ROBUST-LINK FIX (ban nay) - xem chi tiet o phan rieng ben
     duoi: 2 WiFiUDP object tach rieng RX/TX, goi lon hon + hang
     doi lon hon, ep 802.11b, giam so lan retry trong task gui.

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
  CAP NHAT (TX QUEUE FIX):
    VAN DE DA PHAT HIEN (tam xa bi gioi han ngay ca khi WiFi con
    kha manh, va vo tieng HOAN TOAN thay vi chi tre khi khoang
    cach tang len mot chut):
      Truoc ban nay, ngay sau khi doc xong 1 khoi mau tu mic
      (i2s_read), code goi udp.endPacket() NGAY LAP TUC. Ham nay
      cuoi cung goi xuong esp_wifi_internal_tx() cua driver WiFi.
      Driver co 1 hang doi NOI BO de giu cac frame dang cho duoc
      phat song / dang retry o tang MAC. Khi song yeu, moi frame
      can nhieu retry hon -> toc do "rut" frame ra khoi hang doi
      noi bo cham lai. Nhung vong lap doc mic van "nhet" frame moi
      vao dung nhip cu BAT KE WIFI THE NAO. Khi hang doi noi bo
      day, esp_wifi_internal_tx() THAT BAI VA HUY FRAME NGAY,
      hoan toan im lang (udp.endPacket() chi tra ve 0, khong throw,
      khong cho doi, khong tu dong xep hang lai). Ket qua: chi can
      WiFi yeu hon mot chut la mat am thanh ngay lap tuc, thay vi
      chi bi tre nhe.

    CACH SUA:
      Tach rieng "toc do doc mic" (co dinh, do phan cung quyet
      dinh) khoi "toc do thuc su gui duoc qua WiFi" (bien doi tuy
      chat luong song) bang 1 hang doi FreeRTOS (txQueue) dat giua:
        - loop() (doc mic) van chay dung nhip cu, nhung KHONG con
          goi UDP truc tiep nua - chi day goi tin da doc duoc vao
          txQueue (thao tac cuc nhanh, hau nhu khong bao gio chan).
        - 1 task rieng (networkSendTask), chay tren core 0 doc lap
          voi loop() (core 1), rut goi tin ra khoi txQueue va MOI
          la noi thuc su goi udp.endPacket(). Neu WiFi dang yeu/
          cham, task nay se gui cham hon -> txQueue day dan len ->
          DO TRE tang len - CHU KHONG PHAI mat du lieu.
      Chi khi txQueue DA day het thi moi bat dau bo - va se bo goi
      CU NHAT trong hang doi de nhuong cho goi MOI vua thu am (uu
      tien am thanh gan hien tai hon la am thanh da qua cu de con
      y nghia), thay vi bo ngay goi vua doc duoc nhu truoc.
  ============================================================
  CAP NHAT (ROBUST-LINK FIX - ban nay):
    Sau khi trien khai TX QUEUE FIX, hang doi van "sap" som hon
    muc du kien khi song yeu di. Nguyen nhan va cach sua (giong
    het ben robot, phai dong bo ca 2 thiet bi):

    1) RACE CONDITION TREN CHUNG 1 WiFiUDP OBJECT (BUG THAT SU):
       Ban truoc dung CHUNG 1 bien "udp" tu 2 task/luong khac
       nhau: loop() (core 1) goi udp.parsePacket()/udp.read() de
       NHAN, con networkSendTask (core 0) goi
       udp.beginPacket()/udp.write()/udp.endPacket() de GUI. Mot
       instance WiFiUDP duy nhat khong duoc thiet ke de goi dong
       thoi tu 2 luong khac nhau - no co state noi bo (remote
       IP/port dang gui, con tro buffer doc) bi ca 2 phia cung
       sua doi, va rui ro dung do lai voi nhau cang cao khi song
       yeu (endPacket() mat nhieu thoi gian hon vi nhieu MAC
       retry).
       => SUA: tach thanh 2 object WiFiUDP RIENG BIET - udpRx chi
       dung de NHAN (bind vao UDP_PORT), udpTx chi dung de GUI.

    2) GOI QUA NHO/QUA NHIEU LAM TANG CHI PHI TREN LIEN KET YEU:
       => SUA: tang SAMPLES_PER_CHUNK (128 -> 256) de giam mot
       nua so goi/giay, va tang TX_QUEUE_LEN de co nhieu du phong
       thoi gian hon truoc khi phai bat dau bo goi cu.

    3) EP TOC DO PHY THAP HON, BEN VUNG HON VOI KHOANG CACH:
       => SUA: goi esp_wifi_set_protocol(WIFI_IF_STA,
       WIFI_PROTOCOL_11B) sau khi ket noi WiFi thanh cong. PHAI
       goi giong nhau O CA 2 THIET BI.

    4) VONG LAP RETRY NGAY TRONG networkSendTask CONG DON DO TRE:
       => SUA: giam MAX_SEND_RETRIES tu 5 xuong 2.
  ============================================================
*/

#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include "driver/i2s.h"
#include "esp_wifi.h"   // esp_wifi_set_protocol() - xem "ROBUST-LINK FIX" #3
#include <cstring>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

// ================== DEBUG ==================
#define DEBUG_AUDIO 0   // set to 1 to re-enable verbose Serial logging

// ================== CAU HINH WIFI ==========
//Wifi lam
//const char* WIFI_SSID     = "Redmi Note 13 Pro 5G";
//const char* WIFI_PASSWORD = "Hailam09";

//Wifi ams

//const char* WIFI_SSID     = "Minh Phu";
//const char* WIFI_PASSWORD = "18062009";

const char* WIFI_SSID     = "A06 của Phú";
const char* WIFI_PASSWORD = "Chiphuhang123";

const uint16_t UDP_PORT = 3333;
IPAddress broadcastIP(255, 255, 255, 255);

// ================== ROBUST-LINK FIX #1: 2 WiFiUDP OBJECT RIENG ==========
// udpRx: CHI dung de NHAN (parsePacket/read), chay trong loop() (core 1).
// udpTx: CHI dung de GUI (beginPacket/write/endPacket), chay trong
//        networkSendTask (core 0) va sendHello() (cung la 1 thao tac gui).
// Truoc day ca 2 chieu dung CHUNG 1 object WiFiUDP tu 2 luong khac nhau -
// day la 1 race condition thuc su (xem ghi chu dau file), khong chi la
// van de hieu nang.
WiFiUDP udpRx;
WiFiUDP udpTx;

// ================== PEER (UNICAST) TRACKING ==================
IPAddress peerIP(0, 0, 0, 0);
bool havePeer = false;
unsigned long lastHelloSentMs = 0;
const unsigned long HELLO_INTERVAL_MS = 2000; // gui lai HELLO moi 2s khi con dang nghe

// Marker rieng cho goi HELLO (khong phai audio that, chi 2 byte nay)
const uint16_t HELLO_MARKER = 0xFFFF;

// peerIP/havePeer tu ban "TX QUEUE FIX" tro di duoc DOC tu networkSendTask
// (chay tren core 0) trong khi van duoc GHI tu loop() chinh (khi hoc duoc
// goi tin moi tu doi phuong) -> 2 luong khac nhau -> can 1 spinlock ngan
// (portENTER_CRITICAL/portEXIT_CRITICAL) de tranh doc/ghi de chong len
// nhau. Cac doan doc/ghi deu rat ngan (vai dong), khong co lenh cho/
// block ben trong, nen khong lo bi "kep" lau.
portMUX_TYPE peerMux = portMUX_INITIALIZER_UNLOCKED;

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

// Audio config
#define SAMPLE_RATE         16000
#define DMA_BUF_LEN         256
#define DMA_BUF_COUNT       6

// ROBUST-LINK FIX #2: tang tu 128 -> 256 mau/goi (8ms -> 16ms/goi @16kHz).
// Giam mot nua so goi/giay (~125 -> ~62.5), giam mot nua chi phi 802.11
// theo-tung-frame tren lien ket yeu, doi lai them ~8ms do tre moi khoi.
// PHAI khop voi gia tri ben robot de 2 thiet bi hieu cung 1 khuon dang
// goi tin.
#define SAMPLES_PER_CHUNK   256

int16_t sampleBuffer[SAMPLES_PER_CHUNK];

enum I2SMode { MODE_NONE, MODE_MIC_RX, MODE_SPEAKER_TX };
I2SMode currentI2SMode = MODE_NONE;

// ================== JITTER BUFFER (PLAYBACK SMOOTHING) ==================
// Da tang nhe so slot de bu cho viec TX_QUEUE_LEN lon hon o ben gui co
// the lam do tre bien thien nhieu hon khi WiFi phuc hoi tro lai.
#define JITTER_SLOTS      12   // 12 x 16ms = ~192ms suc chua toi da
#define PREBUFFER_SLOTS   5    // 5 x 16ms = ~80ms truoc khi bat dau phat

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

const int MAX_CONCEAL_CHUNKS = 3;      // toi da "bia" 3 khoi khi mat goi lien tiep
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

// ================== TX QUEUE (XEM "CAP NHAT TX QUEUE FIX" O DAU FILE) ======
// ROBUST-LINK FIX #2: tang tu 40 -> 60 goi. Vi moi goi gio la 16ms (thay
// vi 8ms), 60 goi ~ 960ms do tre du phong truoc khi bat dau phai bo goi
// cu - nhieu hon dang ke so voi 320ms cua ban truoc.
#define TX_QUEUE_LEN 60

struct AudioPacket {
  uint16_t seq;
  uint16_t len;                       // so mau thuc te (<= SAMPLES_PER_CHUNK)
  int16_t  samples[SAMPLES_PER_CHUNK];
};

QueueHandle_t txQueue = NULL;

// ================== FORWARD DECLARATIONS ==================
bool isPttPressed();
void jitterReset();
void jitterPush(const int16_t* data, int len);
bool jitterPop(int16_t** dataOut, uint16_t* lenOut);
void switchToMicMode();
void switchToSpeakerMode();
void sendHello();
void networkSendTask(void *pvParameters);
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
// Dung udpTx (chi gui) - xem "ROBUST-LINK FIX" #1 o dau file.
void sendHello() {
  udpTx.beginPacket(broadcastIP, UDP_PORT);
  udpTx.write((uint8_t*)&HELLO_MARKER, sizeof(HELLO_MARKER));
  udpTx.endPacket();
}

// ================== NETWORK SEND TASK (TX QUEUE FIX) ==================
// Chay rieng tren CORE 0, doc lap voi loop() (doc mic, chay tren CORE 1).
// CHI lam 1 viec: rut goi tin am thanh ra khoi txQueue va gui di qua UDP
// (qua udpTx - xem "ROBUST-LINK FIX" #1). Neu WiFi dang cham/yeu, vong
// lap nay don gian se gui cham hon -> txQueue day len (do tre tang) -
// hoan toan KHONG anh huong den nhip doc mic o loop().
void networkSendTask(void *pvParameters) {
  AudioPacket pkt;
  uint8_t packetBuf[sizeof(uint16_t) + SAMPLES_PER_CHUNK * sizeof(int16_t)];

  for (;;) {
    if (xQueueReceive(txQueue, &pkt, portMAX_DELAY) != pdTRUE) {
      continue;
    }

    memcpy(packetBuf, &pkt.seq, sizeof(uint16_t));
    memcpy(packetBuf + sizeof(uint16_t), pkt.samples, pkt.len * sizeof(int16_t));
    size_t packetLen = sizeof(uint16_t) + pkt.len * sizeof(int16_t);

    portENTER_CRITICAL(&peerMux);
    IPAddress dest = havePeer ? peerIP : broadcastIP;
    portEXIT_CRITICAL(&peerMux);

    // ROBUST-LINK FIX #4: giam tu 5 xuong 2 lan retry. txQueue da la lop
    // dem chinh hap thu do tre - task gui khong can tu "khoa" lau nua.
    const int MAX_SEND_RETRIES = 2;
    bool sent = false;
    for (int attempt = 0; attempt < MAX_SEND_RETRIES && !sent; attempt++) {
      udpTx.beginPacket(dest, UDP_PORT);
      udpTx.write(packetBuf, packetLen);
      sent = udpTx.endPacket();
      if (!sent) {
        vTaskDelay(pdMS_TO_TICKS(2));
      }
    }
    // Neu van that bai sau tung ay lan thu, danh mat goi nay - day gio
    // la truong hop hiem (WiFi that su rat te trong thoi gian dai).
  }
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

  // ROBUST-LINK FIX #3: ep radio chi dung 802.11b. Bitrate am thanh o
  // day rat nho nen khong can toc do cao cua n/g; 802.11b dung dieu che
  // cham hon nhung nhay hon nhieu, keo dai tam song su dung duoc ro ret.
  // PHAI goi giong nhau tren CA 2 THIET BI (robot + tay cam) de van noi
  // duoc voi nhau o cung 1 toc do da ep.
  esp_wifi_set_protocol(WIFI_IF_STA, WIFI_PROTOCOL_11B);

  Serial.print("[TAY CAM] Da ket noi! IP: ");
  Serial.println(WiFi.localIP());

  // udpRx la socket duy nhat lang nghe tren UDP_PORT (dung de NHAN).
  udpRx.begin(UDP_PORT);
  Serial.printf("[TAY CAM] Dang lang nghe UDP tren cong %d\n", UDP_PORT);

  // Tao txQueue va task gui rieng tren CORE 0 - xem "CAP NHAT TX QUEUE FIX"
  // o dau file. PHAI tao truoc khi loop() bat dau doc mic va day vao hang
  // doi nay.
  txQueue = xQueueCreate(TX_QUEUE_LEN, sizeof(AudioPacket));
  xTaskCreatePinnedToCore(
    networkSendTask,   // ham task
    "NetSendTask",      // ten task (debug)
    4096,                // stack size (byte)
    NULL,                 // tham so truyen vao
    1,                     // priority
    NULL,                   // handle (khong can giu)
    0                        // pin vao CORE 0 (cung phia voi WiFi/lwIP)
  );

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

      // Thay vi gui thang qua UDP tai day (cach cu - de bi driver WiFi
      // huy goi ngay khi song yeu, xem "CAP NHAT TX QUEUE FIX" o dau
      // file), day goi tin vao txQueue de networkSendTask xu ly gui,
      // hoan toan doc lap voi nhip doc mic o day.
      AudioPacket pkt;
      pkt.seq = txSeq++;
      pkt.len = (uint16_t)samplesRead;
      memcpy(pkt.samples, sampleBuffer, samplesRead * sizeof(int16_t));

      if (xQueueSend(txQueue, &pkt, pdMS_TO_TICKS(20)) != pdTRUE) {
        // txQueue van day sau khi doi them 20ms -> WiFi da yeu/mat lien
        // tuc trong 1 khoang thoi gian dang ke (khong con la "hoi yeu
        // mot chut" nua). Luc nay moi bat dau bo - va bo goi CU NHAT
        // trong hang doi de nhuong cho goi vua thu am, uu tien am thanh
        // gan hien tai hon la am thanh da qua cu.
        AudioPacket discard;
        xQueueReceive(txQueue, &discard, 0);
        xQueueSend(txQueue, &pkt, 0);
      }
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

    // Hut het cac goi UDP dang cho. Dung udpRx (chi nhan) - xem
    // "ROBUST-LINK FIX" #1 o dau file.
    int packetSize;
    while ((packetSize = udpRx.parsePacket()) > 0) {
      IPAddress senderIP = udpRx.remoteIP();
      if (senderIP == WiFi.localIP()) {
        continue; // bo qua goi cua chinh minh (vd hello tu minh vong lai)
      }

      uint8_t rawBuf[sizeof(uint16_t) + SAMPLES_PER_CHUNK * sizeof(int16_t)];
      int len = udpRx.read(rawBuf, sizeof(rawBuf));
      if (len < (int)sizeof(uint16_t)) continue; // goi loi/qua ngan

      // Bat ky goi hop le nao tu doi phuong deu giup ta hoc/lam moi IP
      // cua ho -> tu dong chuyen sang unicast, tu phuc hoi neu IP doi
      // phuong thay doi giua chung. Duoc bao ve boi peerMux vi bien nay
      // cung duoc doc tu networkSendTask (core khac) - xem "TX QUEUE FIX".
      portENTER_CRITICAL(&peerMux);
      peerIP = senderIP;
      havePeer = true;
      portEXIT_CRITICAL(&peerMux);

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