// Teensy 4.0 + Adafruit CAN Pal (TJA1051)
// Hitec Multi-Turn over CAN with tight-sync dual-servo "preset + go"
// Commands:
//   setf 5 <float>   -> store preset absolute fractional turns for servo 5 (no move)
//   setf 6 <float>   -> store preset absolute fractional turns for servo 6 (no move)
//   go               -> tight-sync move BOTH servos to their stored presets
//   status           -> show stored presets
//   help
//
// Library: FlexCAN_T4 by tonton81

#include <FlexCAN_T4.h>
FlexCAN_T4<CAN1, RX_SIZE_256, TX_SIZE_256> Can1;

// ===== USER SETTINGS =====
const uint32_t CAN_BITRATE = 1000000;
const bool     USE_EXT_ID  = false;

// Two servo CAN arbitration IDs
const uint32_t SERVO_CAN_IDS[2] = { 0x005, 0x006 };

// Use broadcast payload ID so any REG_ID mismatch won't block commands
const uint8_t  PAYLOAD_ID = 0;  // 0 = broadcast

// Hitec register addresses (2-byte little-endian)
const uint8_t REG_RUN_MODE       = 0x44;  // 0=Multi-Turn, 1=Servo (requires save + reset)
const uint8_t REG_TURN_NEW       = 0x24;  // signed turns; 1 = 360° (absolute target)
const uint8_t REG_POSITION_NEW   = 0x1E;  // 0..16383; angle within turn
const uint8_t REG_CONFIG_SAVE    = 0x70;  // write 0xFFFF to save parameters
const uint8_t REG_POWER_CONFIG   = 0x46;  // bit0 = software reset when set to 1

// ---- packet helpers (Hitec "Normal" packet carried inside a CAN frame) ----
// Normal WRITE: 0x96 | ID | Addr | Len(0x02) | Low | High | Checksum(LSB of sum)
static inline void build_normal_write(uint8_t id, uint8_t addr, uint16_t value, uint8_t out[7]) {
  out[0] = 0x96;
  out[1] = id;
  out[2] = addr;
  out[3] = 0x02;
  out[4] = value & 0xFF;         // little-endian
  out[5] = (value >> 8) & 0xFF;
  out[6] = (uint8_t)((id + addr + 0x02 + out[4] + out[5]) & 0xFF);
}

bool send_write_to_canid(uint32_t can_id, uint8_t addr, int16_t value) {
  CAN_message_t msg;
  msg.id = can_id;
  msg.len = 7;
  msg.flags.extended = USE_EXT_ID ? 1 : 0;
  build_normal_write(PAYLOAD_ID, addr, (uint16_t)value, msg.buf);
  return Can1.write(msg);
}

// Stored presets (absolute targets)
long presetTurns[2]  = {0, 0};
long presetAngle[2]  = {0, 0}; // 0..16382

// Convert fractional turns to (turns, angleCounts)
// Uses floor() so negatives behave nicely:
//   x = -1.25 -> turns = -2, angle = 0.75*16383 (~270°)
void fracToTargets(double x, long &turnsOut, long &angleOut) {
  long base = (long)floor(x);
  double frac = x - (double)base;            // [0, 1)
  long counts = (long)lround(frac * 16383.0);
  if (counts >= 16383) counts = 16382;       // keep in 0..16382
  turnsOut = base;
  angleOut = counts;
}

// Tight sync: TURN_NEW to both servos first, then POSITION_NEW to both servos
void moveBothToPresets(bool &okTurnAll, bool &okPosAll) {
  okTurnAll = true;
  okPosAll  = true;

  // 1) TURN_NEW to both
  for (uint8_t i = 0; i < 2; i++) {
    bool ok = send_write_to_canid(SERVO_CAN_IDS[i], REG_TURN_NEW, (int16_t)presetTurns[i]);
    okTurnAll = okTurnAll && ok;
  }

  // 2) POSITION_NEW to both
  for (uint8_t i = 0; i < 2; i++) {
    bool ok = send_write_to_canid(SERVO_CAN_IDS[i], REG_POSITION_NEW, (int16_t)presetAngle[i]);
    okPosAll = okPosAll && ok;
  }
}

String inputLine;

void printHelp() {
  Serial.println();
  Serial.println(F("Commands:"));
  Serial.println(F("  setf 5 <float>   -> store preset for servo 5 (no move)"));
  Serial.println(F("  setf 6 <float>   -> store preset for servo 6 (no move)"));
  Serial.println(F("  go               -> move BOTH servos to presets (tight-sync)"));
  Serial.println(F("  status           -> show presets"));
  Serial.println(F("  help"));
  Serial.println();
}

// One-time setup: Multi-Turn → SAVE → software reset (both servos)
void doSetupSequence() {
  Serial.println(F("[Setup] Setting RUN_MODE=Multi-Turn (both) ..."));
  bool ok1 = true;
  ok1 &= send_write_to_canid(SERVO_CAN_IDS[0], REG_RUN_MODE, 0);
  ok1 &= send_write_to_canid(SERVO_CAN_IDS[1], REG_RUN_MODE, 0);

  Serial.println(F("[Setup] Saving configuration (both) ..."));
  bool ok2 = true;
  ok2 &= send_write_to_canid(SERVO_CAN_IDS[0], REG_CONFIG_SAVE, 0xFFFF);
  ok2 &= send_write_to_canid(SERVO_CAN_IDS[1], REG_CONFIG_SAVE, 0xFFFF);

  Serial.printf("[Setup] RUN_MODE: %s, SAVE: %s\n", ok1 ? "OK" : "FAIL", ok2 ? "OK" : "FAIL");

  Serial.println(F("[Setup] Software reset (both) ..."));
  bool ok3 = true;
  ok3 &= send_write_to_canid(SERVO_CAN_IDS[0], REG_POWER_CONFIG, 0x0001);
  ok3 &= send_write_to_canid(SERVO_CAN_IDS[1], REG_POWER_CONFIG, 0x0001);
  delay(50);

  bool ok4 = true;
  ok4 &= send_write_to_canid(SERVO_CAN_IDS[0], REG_POWER_CONFIG, 0x0000);
  ok4 &= send_write_to_canid(SERVO_CAN_IDS[1], REG_POWER_CONFIG, 0x0000);

  Serial.printf("[Setup] RESET set: %s, cleared: %s\n", ok3 ? "OK" : "FAIL", ok4 ? "OK" : "FAIL");

  delay(800);
  Serial.println(F("[Setup] Done."));
  printHelp();
}

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 2000) {}

  Can1.begin();
  Can1.setBaudRate(CAN_BITRATE);

  Serial.println(F("Teensy4 ↔ Hitec CAN — dual servo tight-sync presets + go"));
  Serial.printf("CAN2.0A, %lu bps, CAN IDs: 0x%03lX & 0x%03lX\n", CAN_BITRATE, SERVO_CAN_IDS[0], SERVO_CAN_IDS[1]);

  doSetupSequence();
}

static inline bool isWhitespace(char c) { return c==' ' || c=='\t'; }

void loop() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\r') continue;

    if (c == '\n') {
      inputLine.trim();
      if (inputLine.length() == 0) { inputLine = ""; break; }

      if (inputLine.equalsIgnoreCase("help")) {
        printHelp();

      } else if (inputLine.equalsIgnoreCase("status")) {
        Serial.printf("Preset servo5: turns=%ld, angle=%ld (~%.1f°)\n",
                      presetTurns[0], presetAngle[0], (presetAngle[0] * 360.0) / 16383.0);
        Serial.printf("Preset servo6: turns=%ld, angle=%ld (~%.1f°)\n",
                      presetTurns[1], presetAngle[1], (presetAngle[1] * 360.0) / 16383.0);

      } else if (inputLine.equalsIgnoreCase("go")) {
        bool okT, okP;
        moveBothToPresets(okT, okP);
        Serial.printf("go -> TURN sync: %s, POS sync: %s\n", okT ? "OK" : "FAIL", okP ? "OK" : "FAIL");

      } else if (inputLine.startsWith("setf")) {
        // Expected: "setf 5 <float>" or "setf 6 <float>"
        const char *s = inputLine.c_str() + 4; // after "setf"
        while (*s && isWhitespace(*s)) s++;

        int servoNum = (int)strtol(s, (char**)&s, 10);
        while (*s && isWhitespace(*s)) s++;

        double x = strtod(s, nullptr);

        int idx = (servoNum == 5) ? 0 : (servoNum == 6) ? 1 : -1;
        if (idx < 0) {
          Serial.println(F("Usage: setf 5 <float>  OR  setf 6 <float>"));
        } else {
          long t, a;
          fracToTargets(x, t, a);
          presetTurns[idx] = t;
          presetAngle[idx] = a;
          Serial.printf("Stored preset for servo%d = %.6f (turns=%ld, angle=%ld)\n",
                        servoNum, x, t, a);
        }

      } else {
        Serial.println(F("Unrecognized. Try: setf 5 10.5 | setf 6 -1.25 | go | status | help"));
      }

      inputLine = "";
    } else {
      inputLine += c;
    }
  }
}
