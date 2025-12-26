#include <Arduino.h>
#include "ODriveCAN.h"

#include <FlexCAN_T4.h>
#include "ODriveFlexCAN.hpp"
struct ODriveStatus; // teensy compile hack

// -------------------- CAN --------------------
#define CAN_BAUDRATE 250000

// Node IDs you may have connected
#define ODRV0_NODE_ID 0
#define ODRV1_NODE_ID 1
#define ODRV2_NODE_ID 2

// -------------------- Button --------------------
// pin 35 -> button -> GND, use internal pullup
// Released: HIGH, Pressed: LOW
#define STOP_BUTTON_PIN 35

// Inverted behavior:
// Pressed (LOW)  -> RUN sine
// Released (HIGH)-> STOP/HOLD
#define PRESSED_RUNS 1

// If we don't hear heartbeat within this window, treat node as absent
static constexpr uint32_t HEARTBEAT_TIMEOUT_MS = 500;

// -------------------- CAN interface --------------------
FlexCAN_T4<CAN1, RX_SIZE_256, TX_SIZE_16> can_intf;

// ==================== User data type (MUST be before use) ====================
struct ODriveUserData {
  Heartbeat_msg_t last_heartbeat;
  bool received_heartbeat = false;
  uint32_t last_hb_ms = 0;

  Get_Encoder_Estimates_msg_t last_feedback;
  bool received_feedback = false;
  bool ever_got_feedback = false;
};
// ============================================================================

// Per-node user data
ODriveUserData u0, u1, u2;

// -------------------- Forward declarations --------------------
void onCanMessage(const CanMsg& msg);
void onHeartbeat(Heartbeat_msg_t& msg, void* user_data);
void onFeedback(Get_Encoder_Estimates_msg_t& msg, void* user_data);

// -------------------- CAN setup --------------------
bool setupCan() {
  can_intf.begin();
  can_intf.setBaudRate(CAN_BAUDRATE);
  can_intf.setMaxMB(16);
  can_intf.enableFIFO();
  can_intf.enableFIFOInterrupt();
  can_intf.onReceive(onCanMessage);
  return true;
}

// -------------------- ODrive instances --------------------
ODriveCAN odrv0(wrap_can_intf(can_intf), ODRV0_NODE_ID);
ODriveCAN odrv1(wrap_can_intf(can_intf), ODRV1_NODE_ID);
ODriveCAN odrv2(wrap_can_intf(can_intf), ODRV2_NODE_ID);
ODriveCAN* odrives[] = { &odrv0, &odrv1, &odrv2 };

// -------------------- Callbacks --------------------
void onHeartbeat(Heartbeat_msg_t& msg, void* user_data) {
  auto* u = static_cast<ODriveUserData*>(user_data);
  u->last_heartbeat = msg;
  u->received_heartbeat = true;
  u->last_hb_ms = millis();
}

void onFeedback(Get_Encoder_Estimates_msg_t& msg, void* user_data) {
  auto* u = static_cast<ODriveUserData*>(user_data);
  u->last_feedback = msg;
  u->received_feedback = true;
  u->ever_got_feedback = true;
}

void onCanMessage(const CanMsg& msg) {
  for (auto* odrive : odrives) {
    onReceive(msg, *odrive);
  }
}

// -------------------- Helpers --------------------
static bool isButtonPressedDebounced() {
  const int samples = 7;
  int low_count = 0;
  for (int i = 0; i < samples; i++) {
    if (digitalRead(STOP_BUTTON_PIN) == LOW) low_count++;
    delayMicroseconds(400);
  }
  return (low_count >= samples - 1);
}

static bool isPresent(const ODriveUserData& u) {
  if (!u.received_heartbeat) return false;
  return (uint32_t)(millis() - u.last_hb_ms) <= HEARTBEAT_TIMEOUT_MS;
}

// Stop behavior: hold last known position (stays in closed-loop)
static void holdPosition(ODriveCAN& odrv, ODriveUserData& u) {
  if (!u.ever_got_feedback) return; // can't hold if we never saw feedback
  odrv.setPosition(u.last_feedback.Pos_Estimate, 0.0f);
}

// If present but not in closed loop, keep trying to enter closed loop
static void tryEnableClosedLoop(ODriveCAN& odrv, ODriveUserData& u) {
  if (!isPresent(u)) return;
  if (u.last_heartbeat.Axis_State == ODriveAxisState::AXIS_STATE_CLOSED_LOOP_CONTROL) return;

  odrv.clearErrors();
  odrv.setState(ODriveAxisState::AXIS_STATE_CLOSED_LOOP_CONTROL);
}

// -------------------- Setup / Loop --------------------
void setup() {
  Serial.begin(115200);
  for (int i = 0; i < 30 && !Serial; ++i) delay(100);
  delay(200);

  pinMode(STOP_BUTTON_PIN, INPUT_PULLUP);

  Serial.println("=== Teensy 4.1: Auto-detect ODrive nodes 0/1/2, sine, button pin 35 ===");

  // Register callbacks
  odrv0.onStatus(onHeartbeat, &u0);
  odrv1.onStatus(onHeartbeat, &u1);
  odrv2.onStatus(onHeartbeat, &u2);

  odrv0.onFeedback(onFeedback, &u0);
  odrv1.onFeedback(onFeedback, &u1);
  odrv2.onFeedback(onFeedback, &u2);

  if (!setupCan()) {
    Serial.println("CAN init failed");
    while (true) {}
  }

  Serial.println("Listening for heartbeats for 1.5s (plug in any subset of nodes)...");
  uint32_t start = millis();
  while (millis() - start < 1500) {
    pumpEvents(can_intf);
    delay(10);
  }

  Serial.print("Detected nodes: n0="); Serial.print(isPresent(u0));
  Serial.print(" n1="); Serial.print(isPresent(u1));
  Serial.print(" n2="); Serial.println(isPresent(u2));

  Serial.println("Setup complete.");
}

void loop() {
  pumpEvents(can_intf);

  // Presence
  bool n0 = isPresent(u0);
  bool n1 = isPresent(u1);
  bool n2 = isPresent(u2);

  // Keep enabling closed-loop for present nodes
  if (n0) tryEnableClosedLoop(odrv0, u0);
  if (n1) tryEnableClosedLoop(odrv1, u1);
  if (n2) tryEnableClosedLoop(odrv2, u2);

  // Button logic (inverted behavior)
  bool pressed = isButtonPressedDebounced();
  bool should_run = PRESSED_RUNS ? pressed : !pressed;

  // Sine wave command
  const float SINE_PERIOD = 2.0f; // seconds
  float t = 0.001f * (float)millis();
  float phase = t * (TWO_PI / SINE_PERIOD);

  float pos = sinf(phase);
  float vel = cosf(phase) * (TWO_PI / SINE_PERIOD);

  if (should_run) {
    // Node 0 moves one direction
    if (n0) odrv0.setPosition(+pos, +vel);

    // Node 1 and Node 2 move the other direction (same as each other)
    if (n1) odrv1.setPosition(-pos, -vel);
    if (n2) odrv2.setPosition(-pos, -vel);
  } else {
    // STOP/HOLD for whichever nodes are present
    if (n0) holdPosition(odrv0, u0);
    if (n1) holdPosition(odrv1, u1);
    if (n2) holdPosition(odrv2, u2);
  }

  // Light debug print (optional)
  static uint32_t last_print = 0;
  if (millis() - last_print > 250) {
    last_print = millis();
    Serial.print("run="); Serial.print(should_run);
    Serial.print(" | n0="); Serial.print(n0);
    Serial.print(" n1="); Serial.print(n1);
    Serial.print(" n2="); Serial.print(n2);
    Serial.println();
  }
}
