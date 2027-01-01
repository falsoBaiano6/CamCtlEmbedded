/*
 * Arduino UNO R4 WiFi — USB-Serial to LANC + Pan/Tilt Interface v1.0
 *
 * Pan/Tilt outputs: default HIGH-Z (INPUT), driven LOW when actuated.
 * LANC: bidirectional split into CMD_OUT (output) and SIG_IN (input).
 * Only one LANC port active at a time.
 * - LANC command output is interrupt-driven using a hardware timer (AGT0).
 * - LANC SIG_IN pins are monitored via pin-change / external interrupts.
 * Serial handshake uses '<' '>' framing; host announces with '!'.
 */
 
/* In the standard 8-byte LANC packet frame, an external controller (acting as a 
slave/remote relative to the camera's master timing) injects command data 
exclusively into Byte 0 and Byte 1.
Packet Structure and Injection Slots
Byte 0: First command slot (e.g., zoom/focus or record start/stop commands).
Byte 1: Second command slot (extended command or secondary parameters).
Bytes 2 & 3: Reserved for tuners or extra control/command extensions 
(usually left as 00 by standard controllers).
Bytes 4 through 7: Camera-to-controller VCR status bytes, counter data, and 
device status (driven strictly by the camera master).
How Injection Works
The camera (master) generates the clock and pulls the line low to signal the 
start bit for each of the 8 bytes in a frame.
The external device (slave/remote) listens for the start bit of Byte 0, waits 
for the precise bit timing, and pulls the open-collector line low to inject 
its command bits into Byte 0 and immediately after during Byte 1.
For the remaining bytes (Bytes 2–7), the external controller stops driving the 
line and only listens to the status information transmitted by the camera. */

#include "FspTimer.h"   // RA4M1 FSP timer wrapper bundled with UNO R4 core
#include "r_gpt.h"      // Renesas GPT header
#include <WiFiS3.h>
#include <WiFiUdp.h>
#include "Arduino.h"
#include "bsp_api.h"

// ─── Host Communication Protocol constants ──────────────────────────────────────────────────────

#define HostListeningCode '!'
#define STX               '<'
#define ETX               '>'

#define rxAckSTX   "FE"
#define rxAckCh    "AA"
#define rxAckETX   "EF"
#define rxAckCID   '@'
#define rxAckCMD   '$'
#define rxAckCmplt '%'

#define cam1Id    '1'
#define cam2Id    '2'
#define cam3Id    '3'

// ─── Command codes ─────────────
#define CMD_PAN_LEFT         'L'
#define CMD_PAN_RIGHT        'R'
#define CMD_TILT_UP          'U'
#define CMD_TILT_DOWN        'D'
#define CMD_PAN_STOP         'S'   // release all pan/tilt for active camera
#define CMD_ZOOM             'Z'
#define CMD_ZOOM_STOP        'Y'

// ─── Pin assignments ─────────────────────────────────────────────────────────
// (Pins for TILT_UP and TILT_DOWN are swapped from what's on the schematic)

// CAM1 (full support)
#define CAM1_LANC_CMD_OUT   5
#define CAM1_LANC_SIG_IN   18
#define CAM1_PAN_LEFT      10
#define CAM1_PAN_RIGHT     11
#define CAM1_TILT_DOWN     13
#define CAM1_TILT_UP       12

// CAM2 (no zoom support) CAM3 on Schematic
#define CAM2_PAN_LEFT       2 
#define CAM2_PAN_RIGHT      3
#define CAM2_TILT_DOWN     19
#define CAM2_TILT_UP        4


// CAM3 (full support) CAM2 on Schematic
#define CAM3_LANC_CMD_OUT   6
#define CAM3_LANC_SIG_IN   16
#define CAM3_PAN_LEFT      17
#define CAM3_PAN_RIGHT      7
#define CAM3_TILT_DOWN     15 
#define CAM3_TILT_UP        8
#define NUM_CAMERAS         3
#define NULL_PIN           255

// Global pin codes
#define ROLE_PIN           14 

// LANC constants


// LANC Wire color pin assignment:
// Tip -- White
// Ring -- Red
// Sleeve -- Black
// Note: Tip and Ring colors are juxtaposed on some teast leads

// LANC commands:
// Zoom In (Tele):
// Slowest: 28 00
// Medium: 28 04
// Fastest: 28 0E
// Zoom Out (Wide):
// Slowest: 28 10in
// Medium: 28 14
// Fastest: 28 1E

// LANC timing constants at 9600 baud (in microseconds)
const uint32_t BIT_TIME_US = 104; // LANC bit time (~104 µs)
const uint32_t HALF_BIT_TIME_US = 52;
const uint32_t FRAME_SYNC_MIN_US = 5000;  // gap before byte 0 (~1 ms)

// ─────────────────────────────────────────────────────────────
// Per-Channel Lanc State
// ─────────────────────────────────────────────────────────────
struct LancChannel {
    uint8_t rxPin;
    uint8_t txPin;

    volatile uint32_t last_falling_edge;
    volatile bool     active;        // selected camera
    volatile bool     cmdPending;

    uint8_t txBuf[2];                // bytes 0–1 to inject
    uint8_t rxBuf[8];                // bytes 0–7 readback

    volatile uint8_t  state;

    // Status read scaffolding (bytes 2–7)
    volatile uint8_t statusByteIdx;  // 2..7
    volatile uint8_t statusBitIdx;   // 0..9 (start+8+stop)
};

LancChannel lanc[3];

// ─── Pin lookup tables (index: 0=CAM1, 1=CAM2, 2=CAM3) ───────────────────────
const uint8_t lancCmdPin[NUM_CAMERAS]  = { CAM1_LANC_CMD_OUT, NULL_PIN, CAM3_LANC_CMD_OUT };
const uint8_t lancSigPin[NUM_CAMERAS]  = { CAM1_LANC_SIG_IN,  NULL_PIN, CAM3_LANC_SIG_IN };
const uint8_t panLeftPin[NUM_CAMERAS]  = { CAM1_PAN_LEFT,  CAM2_PAN_LEFT,  CAM3_PAN_LEFT  };
const uint8_t panRightPin[NUM_CAMERAS] = { CAM1_PAN_RIGHT, CAM2_PAN_RIGHT, CAM3_PAN_RIGHT };
const uint8_t tiltUpPin[NUM_CAMERAS]   = { CAM1_TILT_UP,   CAM2_TILT_UP,   CAM3_TILT_UP   };
const uint8_t tiltDownPin[NUM_CAMERAS] = { CAM1_TILT_DOWN, CAM2_TILT_DOWN, CAM3_TILT_DOWN };

const uint8_t allPanTiltPins[] = {
  CAM1_PAN_LEFT, CAM1_PAN_RIGHT, CAM1_TILT_UP, CAM1_TILT_DOWN,
  CAM2_PAN_LEFT, CAM2_PAN_RIGHT, CAM2_TILT_UP, CAM2_TILT_DOWN,
  CAM3_PAN_LEFT, CAM3_PAN_RIGHT, CAM3_TILT_UP, CAM3_TILT_DOWN
};

// Symbolic physical LANC ports supported by the daughtercard hardware
constexpr int8_t LANC_PORT_NONE = -1;
constexpr int8_t LANC_PORT_A    = 0;   // Physical LANC port 0
constexpr int8_t LANC_PORT_B    = 2;   // Physical LANC port 2


const uint8_t rolePin = ROLE_PIN;
bool isHost = true;
WiFiServer server(5000);
WiFiClient satClient;

const uint8_t validCamValues[NUM_CAMERAS] = { cam1Id, cam2Id, cam3Id };
#define NUM_COMMANDS 7
const uint8_t validCmdValues[NUM_COMMANDS] = { CMD_PAN_LEFT, CMD_PAN_RIGHT, CMD_TILT_UP, CMD_TILT_DOWN, CMD_PAN_STOP, CMD_ZOOM, CMD_ZOOM_STOP }; 
volatile uint32_t lancStartCycles = 0;
volatile uint32_t frameStartMs = 0;
volatile uint32_t frameLockoutUntilUs = 0;

char incomingChar = '\0';

const char* AP_SSID = "LANC_BRIDGE";
const char* AP_PASS = "12345678";
const IPAddress HOST_IP(192, 168, 4, 1);
const uint16_t TCP_PORT = 5000;

unsigned long lastServerPollMs  = 0;
unsigned long lastWifiAttemptMs = 0;
unsigned long lastTcpAttemptMs  = 0;

// Track when active zoom started on Satellite for a hard safety watchdog
uint32_t satZoomStartMs = 0;
const uint32_t SAT_ZOOM_WATCHDOG_MS = 2500; // Safety auto-stop if Stop packet ever lost



// ─────────────────────────────────────────────────────────────
// State Machine States
// ─────────────────────────────────────────────────────────────

// ─── Lanc State (interrupt-driven, one camera active) ──────────────────
enum LancState {
    SEARCHING_SYNC,
    BYTE0_START,
    BYTE0_DATA,
    BYTE0_STOP,
    BYTE1_START,
    BYTE1_DATA,
    BYTE1_STOP
};	
// ─── Host message frame state (tight handshake -- 1-2 characters, 1 Ack) ──────────────────

enum FrameState {
    IDLE,
    CID,
    CMD,
    DATA
};

// ─── Zoom State ──────────────────

enum ZoomState {
    ZOOM_IDLE,
    ZOOM_ACTIVE,
		ZOOM_STOP
};

// ─── Zoom Local/Satellite/None configuration ──────────────────
enum ZoomNode : uint8_t {
    ZOOM_NONE      = 0, // Camera has no zoom hardware
    ZOOM_LOCAL     = 1, // Zoom wired directly to Host daughtercard
    ZOOM_SATELLITE = 2  // Zoom forwarded over Wi-Fi to Satellite daughtercard
};

struct CameraZoomConfig {
  ZoomNode node;       // Which controller drives this camera's zoom
  int8_t   lancPort;   // Which physical LANC port on that controller (0 or 2)
};

// ═════════════════════════════════════════════════════════════════════════════
// SINGLE CONFIGURATION CONSTRUCT (Edit only this table to change camera layout)
// Index 0 = Cam 1 | Index 1 = Cam 2 | Index 2 = Cam 3
// ═════════════════════════════════════════════════════════════════════════════
const CameraZoomConfig zoomConfig[NUM_CAMERAS] = {
  { ZOOM_SATELLITE, LANC_PORT_A },    // Cam 1 -> Satellite node, physical port 0
  { ZOOM_NONE,      LANC_PORT_NONE }, // Cam 2 -> Pan/Tilt only
  { ZOOM_LOCAL,     LANC_PORT_B }     // Cam 3 -> Host node, physical port 2
};

volatile ZoomState zoomState = ZOOM_IDLE;
	
// ─── LANC timing ──────────────────────────────────────────────────────────────
// LANC runs at 9600 baud → 1 bit = 104.167 µs.
// Timer fires every half-bit (52 µs) so we can sample at mid-bit as well.
// Each LANC frame = start bit + 8 data bits + stop bit = 10 half-bit pairs = 20 ticks.
// Two bytes per frame → 40 ticks total.

// ─── Application state ────────────────────────────────────────────────────────
volatile int8_t  activeCam      = -1;   // 0-based; -1 = none selected
volatile bool lancPacketComplete = false;
FrameState currentState = IDLE;
static bool validCamId = false;
static bool validCmd = false;

// ─── Bit-Bang control ───────────────────────────────────────────────────────────
volatile LancState lancState        = SEARCHING_SYNC;
volatile uint8_t currentByte   = 0;      // 0..7 
volatile bool lancBitBangActive = false;
volatile uint32_t lancStartTime = 0;     // start bit time for current byte
// Optional: status buffer for bytes 2–7
//uint8_t lancStatus[8];

// Pending command loaded by main loop

uint8_t b1 = 0;
uint8_t b2 = 0;

volatile bool    lancCmdReceived = false;   

// ─── Serial receive buffer ────────────────────────────────────────────────────
#define RX_DATA_BUF_SIZE 8
static char  rxDataBuf[RX_DATA_BUF_SIZE];
static uint8_t rxDataLen = 0;

// ─────────────────────────────────────────────────────────────
// Public API: set continuous zoom state
// ─────────────────────────────────────────────────────────────
void zoomStart()	{ zoomState = ZOOM_ACTIVE; }
void zoomStop() 	{ zoomState = ZOOM_STOP; }
void zoomIdle()		{ zoomState = ZOOM_IDLE; }

// ─────────────────────────────────────────────────────────────
// Select active channel (called by host command logic)
// ─────────────────────────────────────────────────────────────
void selectLancChannel(int idx) {
    activeCam = idx;   // 0..2 or -1 for inactive

    for (int i = 0; i < NUM_CAMERAS; i++) {
        lanc[i].active = (i == idx);
        lanc[i].state  = SEARCHING_SYNC;
        lanc[i].statusByteIdx = 2;
        lanc[i].statusBitIdx  = 0;
				if (lancCmdPin[i] != NULL_PIN) {
          digitalWrite(lanc[i].txPin, LOW);  // idle
				}
    }
}

// ─────────────────────────────────────────────────────────────
// Queue LANC command (bytes 0–1)
// ─────────────────────────────────────────────────────────────
void queueLancCommand() {
    if (activeCam < 0) return;

    lanc[activeCam].txBuf[0] = b1;
    lanc[activeCam].txBuf[1] = b2;
    lanc[activeCam].cmdPending = true;
    lancPacketComplete = false;
}

// Release all pan/tilt pins to LOW state
void releaseAllPanTilt() {
  for (uint8_t i = 0; i < sizeof(allPanTiltPins); i++) {
		pinMode(allPanTiltPins[i], OUTPUT);
    digitalWrite(allPanTiltPins[i], LOW);
  }
}

// Release only the pan/tilt pins for one camera
void releasePanTilt(uint8_t camIdx) {
  digitalWrite(panLeftPin[camIdx],  LOW);
  digitalWrite(panRightPin[camIdx], LOW);
  digitalWrite(tiltUpPin[camIdx],   LOW);
  digitalWrite(tiltDownPin[camIdx], LOW);
}

// Drive one pan/tilt pin LOW (all others for that camera released first)
void actuatePanTilt(uint8_t pin) {
  digitalWrite(pin, HIGH);
}

// Functions to check membership
bool isValidCamId(uint8_t target) {
  for (uint8_t i = 0; i < NUM_CAMERAS; i++) {
    if (validCamValues[i] == target) {
      return true; // Found a match
    }
  }
  return false; // Checked everything, no match
}

bool isValidCmd(uint8_t target) {
  for (uint8_t i = 0; i < NUM_COMMANDS; i++) {
    if (validCmdValues[i] == target) {
      return true; // Found a match
    }
  }
  return false; // Checked everything, no match
}

void processLancCmd(const char* buf, uint8_t len) {
	
  // Expect 2 more hex bytes in buf[2..3] and buf[4..5] (spaces optional)
  // Strip spaces to collect hex chars
  char hexStr[5] = { 0 };
  uint8_t hi = 2;
  uint8_t hIdx = 0;
  while (hi < len && hIdx < 4) {
  	if (buf[hi] != ' ') hexStr[hIdx++] = buf[hi];
  	hi++;
  }
  if (hIdx < 4) { 
  	Serial.println("ERR:LANC_DATA");
  }
  
  char temp1[3] = { hexStr[0], hexStr[1], '\0' };
  b1 = (uint8_t)strtol(temp1, NULL, 16);
  char temp2[3] = {hexStr[2], hexStr[3], '\0'};
  b2 = (uint8_t)strtol(temp2, NULL, 16);
}



// ─── ISRs ─────────────────────────────────────────────────────────────────

// ─────────────────────────────────────────────────────────────
// LANC edge ISR: frame sync + byte start sync
// Called on every falling edge of the LANC bus
// ─────────────────────────────────────────────────────────────
void lancTriggerISR() {
	uint32_t nowCycles = DWT->CYCCNT; // Capture exact start-bit hardware cycle immediately
	uint32_t now = micros();
	static uint32_t lastEdge = 0;
	uint32_t gap = now - lastEdge;
	
  // Reject <50 µs noise/ringing glitches on the 10m cable without resetting lastEdge
  if (gap < 50) return;
	lastEdge = now;

	if (activeCam < 0) return;
	
  if(zoomState == ZOOM_ACTIVE || zoomState == ZOOM_STOP) {
	switch (lancState) {

		case SEARCHING_SYNC:
			// FRAME SYNC: long gap → start of byte 0
			if (gap >= FRAME_SYNC_MIN_US) {
					currentByte     = 0;
					lancStartTime   = now;
          lancStartCycles = nowCycles;
					frameStartMs    = millis();
					lancState       = BYTE0_START;
					
			}
			break;
			
		// BYTE SYNC: start of byte 1 (short gap after byte 0 stop/padding)
		case BYTE0_STOP:
			// No gap check needed; we already know we're inside a frame
				currentByte       = 1;
				lancStartTime     = now;
				lancStartCycles   = nowCycles;
        lancState         = BYTE1_START;
			break;

		default:
				break;
				
				// We do not sync bytes 2–7 here; status reading is optional and separate		
		}
	}	
}

// Attach ISRs
void lancTriggerISR0() { lancTriggerISR(); }
void lancTriggerISR2() { lancTriggerISR(); }

// ─── Helpers ─────────────────────────────────────────────────────────────────

// ─────────────────────────────────────────────────────────────
// inject one byte (8 data bits, bits 1..8)
// ─────────────────────────────────────────────────────────────
void injectByte(uint8_t byteIndex) {
    if (activeCam < 0) return;
    LancChannel &C = lanc[activeCam];
    uint8_t b = C.txBuf[byteIndex];

    // Compensate for any ISR-to-injectByte entry latency (e.g., 4-8 us)
    uint32_t elapsedUs = micros() - lancStartTime;
    uint32_t firstWaitUs = (elapsedUs < BIT_TIME_US) ? (BIT_TIME_US - elapsedUs) : 1;

    noInterrupts();

    // Wait out the remainder of the start bit (Bit 0)
    R_BSP_SoftwareDelay(firstWaitUs, BSP_DELAY_UNITS_MICROSECONDS);

    for (uint8_t bitIdx = 1; bitIdx <= 8; bitIdx++) {
        uint8_t dataBit = (b >> (bitIdx - 1)) & 1;

        // HIGH = bus LOW, LOW = bus HIGH
        if (dataBit == 0) {
            digitalWrite(C.txPin, LOW);   // bus HIGH
        } else {
            digitalWrite(C.txPin, HIGH);  // bus LOW
        }

        // Hold each data bit (Bits 1..8) for exactly 104 us
        // Subtract ~2 us to account for digitalWrite() overhead on RA4M1
        R_BSP_SoftwareDelay(BIT_TIME_US - 2, BSP_DELAY_UNITS_MICROSECONDS);
    }

    // Release bus for stop bit
    digitalWrite(C.txPin, LOW);

    interrupts();
}

// ─────────────────────────────────────────────────────────────
// Optional: read status bytes 2–7 (called once per frame)
// This does NOT affect injection timing.
// You can call it after lancPacketComplete == true.
// ─────────────────────────────────────────────────────────────
// void readStatusBytes() {
    // if (activeCam < 0) return;
    // LancChannel &C = lanc[activeCam];

    // // This is a simple placeholder; you can refine timing with a separate
    // // bit-level reader if you want exact status decoding later.
    // // For now, we just sample bytes 2–7 at a coarse level or skip entirely.
    // // (Real status reading would mirror injectByte() but with digitalRead.)
// }

// ─────────────────────────────────────────────────────────────
//  Bit-bang LANC injection engine (bytes 0–1, data bits only)
// ─────────────────────────────────────────────────────────────
// ─────────────────────────────────────────────────────────────
// Bit-bang engine: inject bytes 0–1 per frame
// Call this frequently from loop()
// ─────────────────────────────────────────────────────────────
void processLancBitBang() {
    if (activeCam < 0) return;
    LancChannel &C = lanc[activeCam];

    switch (lancState) {

    case BYTE0_START:
    case BYTE0_DATA: {
        // Abort if loop() arrived too late after the start bit falling edge
        if ((uint32_t)(micros() - lancStartTime) > 60) {
            lancBitBangActive = false;
            lancState = SEARCHING_SYNC;
            break;
        }
        lancBitBangActive = true;
        injectByte(0);
        lancBitBangActive = false;
        lancState = BYTE0_STOP;
        break;
    }

    case BYTE0_STOP:
        // Wait for ISR to detect start of byte 1
        break;

    case BYTE1_START:
    case BYTE1_DATA: {
        if ((uint32_t)(micros() - lancStartTime) > 60) {
            lancBitBangActive = false;
            lancState = SEARCHING_SYNC;
            break;
        }
        lancBitBangActive = true;
        injectByte(1);
        lancBitBangActive = false;

        // Byte 1 complete: finish packet immediately without waiting another loop() pass
        C.cmdPending        = false;
        lancPacketComplete  = true;
        currentByte         = 0;

        // Lock out SEARCHING_SYNC for 7 ms while Bytes 2-7 finish transmitting
        frameLockoutUntilUs = micros() + 7000UL;
        lancState           = SEARCHING_SYNC;

        if (zoomState == ZOOM_STOP) {
            zoomIdle();
        }
        break;
    }

    case SEARCHING_SYNC:
    default:
        break;
    }
}

// ═══════════════════════════════════════════════════════════════════════════════
// TOP_LEVEL HOST COMM SERVICE ROUTINE
// Call from loop(); fields incoming characters 
// appropriately for Host or Satellite modes
// Calls Frame parsing routine to crank the command state machine
// ═══════════════════════════════════════════════════════════════════════════════
void serviceComm() {
  if (isHost) {
    maintainHostServer();

    while (Serial.available() > 0) {
      incomingChar = (char)Serial.read();
      parseCmdInput();
    }
    return;
  }

  // ── Satellite Role ──
  // Only run Wi-Fi/TCP link maintenance when zoom is IDLE (avoids SPI stalls mid-frame)
  if (zoomState == ZOOM_IDLE) {
    maintainSatelliteLink();
    if (!satClient || !satClient.connected()) {
      return;
    }
  } else {
    // Safety watchdog: force zoomIdle() if active zoom runs past max expected duration
    if (millis() - satZoomStartMs >= SAT_ZOOM_WATCHDOG_MS) {
      zoomIdle();
      return;
    }
  }
	
  // Read any incoming burst bytes (<1Z ...> or <1Y ...>) immediately
  while (satClient.available() > 0) {
    char c = (char)satClient.read();

    if (c == STX) {
      rxDataLen = 0;
      memset(rxDataBuf, 0, sizeof(rxDataBuf));
    } else if (c == ETX) {
      // Complete frame received from Host: execute directly without per-char ACKs
      processCommand(rxDataBuf, rxDataLen);
      rxDataLen = 0;
    } else {
      if (rxDataLen < RX_DATA_BUF_SIZE - 1) {
        rxDataBuf[rxDataLen++] = c;
        rxDataBuf[rxDataLen]   = '\0';
      }
    }
  }
}

void ackStartMarker() {
  if(isHost) {
    Serial.println(rxAckSTX);
  } else {
    satClient.println(rxAckSTX);  
  }
}

void ackCameraId() {
  if(isHost) {
    Serial.println(rxAckCID);
  } else {
    satClient.println(rxAckCID);  
  }
}

void ackCmd() {
  if(isHost) {
    Serial.println(rxAckCMD);
  } else {
    satClient.println(rxAckCMD);  
  }
}

void ackEndMarker() {
  if(isHost) {
    Serial.println(rxAckETX);
  } else {
    satClient.println(rxAckETX);  
  }
}

void ackDataChar() {
  if(isHost) {
    Serial.println(rxAckCh);
  } else {
    satClient.println(rxAckCh);  
  }
}

void sendAckCmplt() {
  if (isHost) {
    Serial.println(rxAckCmplt);
  } else if (satClient && satClient.connected()) {
    satClient.println(rxAckCmplt);
  }
}

bool sendAndAwaitAck(uint8_t byteToSend, unsigned long timeoutMs = 80) {
    satClient.write(byteToSend);

    unsigned long start = millis();
    while (satClient.available() == 0) {
        if (!satClient.connected() || (millis() - start >= timeoutMs)) {
            return false;
        }
    }
    satClient.read(); // Consume Satellite's ACK byte
    return true;
}

// ═══════════════════════════════════════════════════════════════════════════════
// HOST -> SATELLITE FRAME FORWARDER
// Sends complete <...> frame in one burst and relays Satellite's rxAckCmplt line
// ═══════════════════════════════════════════════════════════════════════════════
bool forwardFrameToSatellite(const char* buf, uint8_t len) {
  if (!satClient || !satClient.connected()) {
    Serial.println("ERR:SAT_OFFLINE");
    return false;
  }

  // 1. Drain any stale bytes before sending the command burst
  while (satClient.available() > 0) {
    satClient.read();
  }

  // 2. Transmit <buf> in a single burst (no per-character ACKs on Satellite)
  satClient.write((uint8_t)STX);
  satClient.write((const uint8_t*)buf, len);
  satClient.write((uint8_t)ETX);

  // 3. Wait up to 150 ms for Satellite's processCommand() -> sendAckCmplt() ('%\r\n')
  unsigned long startWait = millis();
  char replyBuf[16];
  uint8_t replyLen = 0;

  while (millis() - startWait < 150) {
    while (satClient.available() > 0) {
      char c = (char)satClient.read();
      if (replyLen < sizeof(replyBuf) - 1) {
        replyBuf[replyLen++] = c;
        replyBuf[replyLen]   = '\0';
      }
      if (c == '\n') {
        // Relay exact rxAckCmplt line back to PC over USB Serial
        Serial.print(replyBuf);
        return true;
      }
    }
    if (!satClient.connected()) {
      Serial.println("ERR:SAT_DROP");
      return false;
    }
  }

  Serial.println("ERR:SAT_TIMEOUT");
  return false;
}

void maintainHostServer() {
  // Fast path: Satellite is already connected
  if (satClient && satClient.connected()) {
    return;
  }

  // Throttle server.available() SPI polling to every 100 ms when waiting for Satellite
  unsigned long now = millis();
  if (now - lastServerPollMs >= 100) {
    lastServerPollMs = now;
    // server.accept() catches newly connected clients immediately,
    // even before they transmit their first byte!
    WiFiClient incoming = server.accept();
    if (incoming) {
      if (satClient) {
        satClient.stop(); // Release any stale socket slot on ESP32-S3
      }
      satClient = incoming;
    }
  }
}

void maintainSatelliteLink() {
  // Fast path: Wi-Fi associated and TCP socket open
  if (WiFi.status() == WL_CONNECTED && satClient.connected()) {
    return;
  }

  // Fail-safe: halt any active zoom immediately if Wi-Fi or TCP drops
  if (zoomState != ZOOM_IDLE) {
    zoomIdle();
  }

  unsigned long now = millis();

  // Stage A: Re-associate with Host Access Point if Wi-Fi dropped
  if (WiFi.status() != WL_CONNECTED) {
    if (satClient) {
      satClient.stop();
    }
    if (now - lastWifiAttemptMs >= 3000) {
      lastWifiAttemptMs = now;
      WiFi.begin(AP_SSID, AP_PASS);
    }
    return;
  }

  // Stage B: Wi-Fi is up, open TCP socket to Host
  if (!satClient.connected()) {
    if (now - lastTcpAttemptMs >= 1000) {
      lastTcpAttemptMs = now;
      satClient.setConnectionTimeout(500);
      if (satClient.connect(HOST_IP, TCP_PORT)) {
        satClient.write('H'); // Triggers Host's server.available() on reconnect
      }
    }
  }
}

// ═══════════════════════════════════════════════════════════════════════════════
// COMMAND FRAME PARSING ROUTINE
// Call from loop(); accumulates chars, acts on complete '<...>' frames.
//
// Supported frame formats:
//   <CamId D>            select camera + pan/tilt command:  e.g. <1U> <2L> <3S>
//   <CamId Z B1 B2>      raw LANC, two hex bytes:   e.g. <1Z 28 00>
//   (spaces in LANC frame are optional / ignored)
// ═══════════════════════════════════════════════════════════════════════════════
void parseCmdInput() {
  switch (currentState){
    case FrameState::IDLE:
      if (incomingChar == STX) {
        rxDataLen   = 0;
        memset(rxDataBuf, 0, sizeof(rxDataBuf));
        // ack start marker
        ackStartMarker();
        // advance state
        currentState = FrameState::CID;
      }
      // anything before STX is silently ignored
      break;

    case FrameState::CID:
      validCamId = isValidCamId(incomingChar);
      if (validCamId) {
        rxDataBuf[rxDataLen++] = incomingChar;
        // ack camera ID
        ackCameraId();
        // advance state
        currentState = FrameState::CMD;
      }
      else {
        currentState = FrameState::IDLE;
      } 
      break;

    case FrameState::CMD:
      validCmd = isValidCmd(incomingChar);
      if (validCmd) {
        rxDataBuf[rxDataLen++] = incomingChar;
        // ack CMD
        ackCmd();
        // advance state machine
        currentState = FrameState::DATA;
      }
      else {
        currentState = FrameState::IDLE;
      }
      break;

    case FrameState::DATA:
      if (incomingChar == ETX) {
        // ack end marker
        ackEndMarker();
        // process Command
        processCommand(rxDataBuf,rxDataLen);
        rxDataLen = 0;
        currentState = FrameState::IDLE;
      }
      else { 
        // capture outgoing LANC data   
        // Buffer overflow guard
        if (rxDataLen < RX_DATA_BUF_SIZE - 1) {
          rxDataBuf[rxDataLen++] = incomingChar;
          rxDataBuf[rxDataLen]   = '\0';
          // ack each character received
          ackDataChar();
        }
      }      
      break;
    }
}


// ─── Command processor ─────────────────────────────────────────────────────────
// Called once a complete command frame (contents between < >) has been collected.
void processCommand(const char* buf, uint8_t len) {
  if (len < 2) return;   // minimum: CamId + command

  // --- Byte 0: camera ID ---
  char camChar = buf[0];
  volatile int8_t camIdx = -1;
  
  if      (camChar == cam1Id) camIdx = 0;
  else if (camChar == cam2Id) camIdx = 1;
  else if (camChar == cam3Id) camIdx = 2;

  if (camIdx < 0 || camIdx >= NUM_CAMERAS) {
    if (isHost) Serial.println("ERR:CAMID");
    return;
  }

  // Switch active camera if changed; release pan/tilt of previous
	selectLancChannel(camIdx);

  // --- Byte 1: command character ---
  char cmd = buf[1];

  switch (cmd) {

    case CMD_PAN_LEFT:
			if (!isHost) break;
			if(zoomState == ZOOM_IDLE) // don't actuate pan/tilt if zoom is active
			{
				actuatePanTilt(panLeftPin[camIdx]);
			}
  		// Acknowledge received command
			sendAckCmplt();
      break;

    case CMD_PAN_RIGHT:
			if (!isHost) break;
			if(zoomState == ZOOM_IDLE) // don't actuate pan/tilt if zoom is active
			{
				actuatePanTilt(panRightPin[camIdx]);
			}
  		// Acknowledge received command
			sendAckCmplt();
      break;

    case CMD_TILT_UP:
			if (!isHost) break;
			if(zoomState == ZOOM_IDLE) // don't actuate pan/tilt if zoom is active
			{
				actuatePanTilt(tiltUpPin[camIdx]);
			}
  		// Acknowledge received command
			sendAckCmplt();
      break;

    case CMD_TILT_DOWN:
			if (!isHost) break;
			if(zoomState == ZOOM_IDLE) // don't actuate pan/tilt if zoom is active
			{
				actuatePanTilt(tiltDownPin[camIdx]);
			}
  		// Acknowledge received command
			sendAckCmplt();
      break;
		case CMD_PAN_STOP:
			if (!isHost) break;
			if(zoomState == ZOOM_IDLE) // don't actuate pan/tilt if zoom is active
			{
				releasePanTilt((uint8_t)camIdx);
			}
		  // For safety, terminate Zoom in case it's still active
			zoomIdle();
  		// Acknowledge received command
			sendAckCmplt();
      break;

    case CMD_ZOOM:
		case CMD_ZOOM_STOP: {
		
      // Expect 2 more hex bytes in buf[2..3] and buf[4..5] (spaces optional)
      // Strip spaces to collect hex chars
			// Only applies to CAM1 or CAM3
			
      const CameraZoomConfig& cfg = zoomConfig[camIdx];
			
      if (isHost) {
        if (cfg.node == ZOOM_SATELLITE) {
					forwardFrameToSatellite(buf, len);
					// Forward complete frame (<CamId Z ...> or Zoom Stop) to Satellite;
          // forwardFrameToSatellite() will relay the Satellite's rxAckCmplt to Serial.
          break;
				}
        if (cfg.node == ZOOM_NONE || cfg.lancPort == LANC_PORT_NONE) {
				  // This should never get called if the host app is constructed properly
  			  sendAckCmplt();	// NOOP acknowledgment so PC handshake completes	
				  break;
			  }
			} else { 
				// Satellite Role: safety check that this camera is assigned to Satellite
        if (cfg.node != ZOOM_SATELLITE || cfg.lancPort == LANC_PORT_NONE) {
          sendAckCmplt();
          break;
        }
	    }
      
      // Select symbolic physical LANC port (0 or 2) from the single config table
      selectLancChannel(cfg.lancPort);
      

			lancCmdReceived = true;
      processLancCmd(buf, len);
			
      if (cmd == CMD_ZOOM) {
				satZoomStartMs = millis();
        zoomStart();
      } else {
        zoomStop();
      }			// Acknowledge received command
			sendAckCmplt();
      break;
		}

    default:
      if (isHost) Serial.println("ERR:CMD");
      break;
      
  }
}

bool isSafeCommWindow() {
    if (zoomState == ZOOM_IDLE) {
        return true; // Zoom inactive: full speed Wi-Fi & Serial allowed
    }
    if (lancState != SEARCHING_SYNC) {
        return false; // Actively inside Byte 0 or Byte 1
    }
    uint32_t elapsedFrameMs = millis() - frameStartMs;
    // Bytes 0..7 finish by ~10.5 ms; next frame sync arrives around ~16.6 ms.
    // Open a clean 4 ms window from 11 ms to 15 ms for Wi-Fi / Serial housekeeping.
    return (elapsedFrameMs >= 10 && elapsedFrameMs <= 15);
}


// ═══════════════════════════════════════════════════════════════════════════════
// setup()
// ═══════════════════════════════════════════════════════════════════════════════
void setup() {
  initHardware();   // defined in init routine above
}

// ═══════════════════════════════════════════════════════════════════════════════
// loop()
// ═══════════════════════════════════════════════════════════════════════════════
void loop() {

	// Maintain continuous zoom
	if ((zoomState == ZOOM_ACTIVE || zoomState == ZOOM_STOP) && !lancBitBangActive && lancCmdReceived) {
    // If we are not currently injecting and no new host command arrived,
    // send another zoom command for the next frame.
		queueLancCommand();	
	}

	// Run bit-bang engine if active
	processLancBitBang();

	// Service incoming USB-serial characters from host computer 
  // (or Wifi characters forwarded to satellite from host controller controller)
  if (isSafeCommWindow()) {
    serviceComm();
  }

}

// ═══════════════════════════════════════════════════════════════════════════════
// INIT ROUTINE
// ═══════════════════════════════════════════════════════════════════════════════
void initHardware() {

  // set role (host or satellite)
  pinMode(rolePin, INPUT_PULLUP);
  isHost = (digitalRead(rolePin) == HIGH);   
  // --- Serial (USB virtual COM) ---
  Serial.begin(115200);

  if (isHost) {
    // Wait for PC USB port ONLY on Host
    uint32_t t = millis();
    while (!Serial && (millis() - t < 3000));

    WiFi.config(HOST_IP);
    if (WiFi.beginAP(AP_SSID, AP_PASS) != WL_AP_LISTENING) {
      Serial.println("ERR:AP_START");
    }
    server.begin();
  } else {
    // Satellite connects immediately without waiting for USB Serial
    WiFi.begin(AP_SSID, AP_PASS);
    while (WiFi.status() != WL_CONNECTED) {
      delay(250);
    }
		if (satClient.connect(HOST_IP, TCP_PORT)) {
    satClient.write('H'); // Triggers Host's server.available() immediately
    }
	}
  
  // initialize PAN/TILT signals (Host only, or safe default LOW on both)
	releaseAllPanTilt();

	lanc[0] = {CAM1_LANC_SIG_IN, CAM1_LANC_CMD_OUT, micros(), false, false, {0}, {0}, 0, 0, SEARCHING_SYNC};
	lanc[2] = {CAM3_LANC_SIG_IN, CAM3_LANC_CMD_OUT, micros(), false, false, {0}, {0}, 0, 0, SEARCHING_SYNC};
		
	// Initialize ONLY valid LANC ports (skip index 1 which has no LANC hardware)
	for (int i = 0; i < NUM_CAMERAS; i++) {
		if (lancCmdPin[i] != NULL_PIN && lancSigPin[i] != NULL_PIN) {
			pinMode(lanc[i].rxPin, INPUT);
			pinMode(lanc[i].txPin, OUTPUT);
			digitalWrite(lanc[i].txPin, LOW);
		}
	}
  
	attachInterrupt(digitalPinToInterrupt(lanc[0].rxPin), lancTriggerISR0, FALLING);
	attachInterrupt(digitalPinToInterrupt(lanc[2].rxPin), lancTriggerISR2, FALLING);
	
  // --- Application state ---
  activeCam     = -1;
  rxDataLen     = 0;
  lancPacketComplete = false;
	
  // --- Host handshake ---
  // Wait for HostListeningCode '!'
  if(isHost) {
    while (true) {
      // Keep accepting Satellite connection while waiting for PC '!' handshake!
      maintainHostServer();
      if (Serial.available()) {
        char c = (char)Serial.read();
        if (c == HostListeningCode) {
          Serial.println("Arduino LANC to USB-serial interface v1.0");
          break;
        }
      }
    }
  }
}
