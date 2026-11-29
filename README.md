# Water Rescue Robot – Two-Way Voice Link + Remote Drive

Firmware for a remote-controlled rescue robot built from two ESP32 boards:

| Device | Role |
|---|---|
| **Robot** | Drives the motors (PS2 controller) and acts as one end of a push-to-talk (PTT) voice link |
| **Handheld** | The operator's walkie-talkie: mic, speaker and PTT button |

The two devices talk to each other over WiFi UDP. Voice is half-duplex: hold PTT to talk, release to listen.

---

## Hardware

**Robot**
- ESP32-WROVER (VIA Banh Mi board) + VIA Motorshield (PCA9685 PWM driver + TA6586 H-bridges)
- I2S microphone (32-bit output), I2S speaker amplifier (e.g. MAX98357A)
- PS2 wireless controller receiver
- PTT button (active HIGH)

**Handheld**
- ESP32, I2S microphone, I2S speaker amplifier, PTT button (active HIGH)

### Pin map

| Function | Robot | Handheld |
|---|---|---|
| Mic SCK / WS / SD | 32 / 25 / 36 | 32 / 25 / 33 |
| Speaker BCLK / LRC / DIN | 32 / 25 / 2 | 26 / 27 / 22 |
| PTT | 39 | 17 (internal pull-down) |
| PS2 DAT / CMD / SEL / CLK | 12 / 13 / 15 / 14 | – |
| PCA9685 I2C (SDA / SCL) | 21 / 22 | – |

On the robot, the mic and speaker share the same clock pins, so the I2S driver is reinstalled each time it switches between TX and RX. GPIO 39 has no internal pull-down, so use an external one for the robot's PTT.

---

## How It Works

### Task layout (Robot)

| Core | Task | Job |
|---|---|---|
| Core 1 | `loop()` | Motor control at 50 Hz – never blocked by audio |
| Core 0 | `audioTask` | Mic capture, UDP receive, speaker playback |
| Core 0 | `networkSendTask` | Pulls packets from `txQueue` and sends them over UDP |

### Drive controls (PS2)

| Input (D-pad or left stick) | Behavior |
|---|---|
| Up | Both motors ramp up |
| Left | MT2 drives, MT1 actively brakes |
| Right | MT1 drives, MT2 actively brakes |
| Down / release | Motors ramp down to zero |

Motors ramp from `START_PWM` (700) to `MAX_PWM` (1000) over 3 seconds. If a motor spins the wrong way, flip `invertMotorMT1` / `invertMotorMT2`.

### Audio link

- 16 kHz, 16-bit mono, 256 samples (16 ms) per packet, UDP port **3333**
- **Packet format:** `[uint16 seq][int16 samples…]`. A 2-byte `0xFFFF` packet is a **HELLO** used for peer discovery.
- **Unicast after discovery:** each side learns the other's IP from incoming packets and switches from broadcast to unicast, which gets WiFi MAC-layer retries. Broadcast frames do not.
- **TX queue:** the mic reader pushes packets into a 60-slot queue and a separate task sends them. On a weak link, latency grows instead of audio dropping. The oldest packet is discarded only when the queue is full.
- **Jitter buffer (RX):** 12 slots, with ~80 ms pre-buffered before playback starts.
- **Packet-loss concealment:** missing packets (detected via `seq`) and underruns are covered by a faded repeat of the last good chunk.
- **Soft limiter + playback gain:** `PLAYBACK_GAIN` amplifies received audio and `softLimit()` prevents harsh clipping.
- **Range and reliability:** TX power is set to 19.5 dBm, WiFi sleep is off, and the radio is forced to **802.11b**. Separate `udpRx` / `udpTx` objects avoid a race between tasks.

---

## Setup

1. Install the Arduino ESP32 core and these libraries:
   - Adafruit PWM Servo Driver
   - [PS2X_lib (ESP32 fork)](https://github.com/makerviet/Arduino-PS2X-ESP32-Makerbot) (robot only)
2. Edit `WIFI_SSID` and `WIFI_PASSWORD` in **both** sketches. Both devices must join the same network. Avoid committing real credentials.
3. **Unplug the PS2 receiver before flashing** the robot.
4. Flash the Handheld sketch to the handheld and the Robot sketch to the robot.
5. Power both on. They exchange HELLO packets on boot, and after that hold PTT to talk.

### Settings that must match on both devices

`UDP_PORT`, `SAMPLES_PER_CHUNK`, `SAMPLE_RATE`, the packet format, and `esp_wifi_set_protocol(..., WIFI_PROTOCOL_11B)`.

---

## Tuning

| Constant | Effect |
|---|---|
| `PLAYBACK_GAIN` | Speaker loudness (raise in 0.5 steps; check for distortion) |
| `AUDIO_SHIFT` / mic bit-shift | Mic sensitivity |
| `PREBUFFER_SLOTS` / `JITTER_SLOTS` | Receive latency vs. resistance to dropouts |
| `TX_QUEUE_LEN` | How much send delay is tolerated before packets are dropped |
| `START_PWM`, `MAX_PWM`, `RAMP_TIME_MS` | Motor acceleration |
| `DEBUG_AUDIO` | Set to `1` for verbose serial logs (can cause audio stutter) |

---

## Known Notes

- The PS2 section's header comment mentions MT3/MT4 (channels 10–13), but the code drives **MT1 (ch 14/15)** and **MT2 (ch 8/9)**. Follow the code.
- The 802.11b setting trades throughput for range, which is fine for voice but means a router that has 802.11b disabled will not work.
