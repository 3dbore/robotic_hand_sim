/*
 * ELIOS 6-axis slave, two-way coordinate mode — ESP32 + PCA9685 + TMC2208 base
 * -----------------------------------------------------------------------------
 * Same as 6-axis-esp32-twoway.ino, except the base (J1) is a NEMA17 on a TMC2208
 * step/dir driver instead of a servo. The serial protocol is unchanged, so the
 * toolkit needs no changes: the base value is still "servo degrees", and here
 * 1 servo degree = 1 degree of base rotation.
 *
 * A stepper has no absolute position. The board counts steps from where the base
 * was at power-up, which it takes to be BASE_POWERUP_ANGLE (90 = the old servo's
 * centre). Power the board with the base at that position. Releasing the base
 * (empty field) disables the driver but keeps the count, so the next command moves
 * from the counted position at the speed limit instead of jumping like a servo.
 * Turning the base by hand while released, or a stall, loses the count until the
 * next power-up.
 *
 * Driven by arm-hil-toolkit.py over serial. Handles both control methods, so the
 * toolkit's switch works without reflashing:
 *   Stream   the toolkit streams six servo angles, exactly as in 6-axis-esp32.ino.
 *   Two-way  the toolkit sends one coordinate; this board solves the joints, runs the
 *            move, and reports when it has finished.
 *
 * Two-way commands (toolkit -> board), each followed by ",CC" (CRC-8 as below).
 * SEQ is 1..65535. Sending the same SEQ again never repeats the action, it only
 * repeats the answer, so a lost line can safely be sent again.
 *   "V,SEQ"                       start a session: stops any move, answers with the firmware id
 *   "C,SEQ,J,HOME,GAIN,SLO,SHI,QLO,QHI"
 *                                 mapping of sim joint J (0..4): servo = HOME + GAIN * angle,
 *                                 servo range SLO..SHI, joint limits QLO..QHI
 *   "H,SEQ,GRIP"                  go to the initial pose. Servos that are off start there.
 *   "M,SEQ,L,X,Y,Z,A,B,S,GRIP"    go to wrist position X Y Z (mm), pitch A, roll B (deg).
 *                                 L=1 straight line, L=0 straight in joint space.
 *                                 S = average speed in mm/s. GRIP = gripper servo degrees.
 *   "X,SEQ"                       stop now and hold
 *
 * Two-way answers (board -> toolkit), each followed by ",CC":
 *   "OK seq=N [fw=ID]"            V or C applied
 *   "ACK seq=N t=1.23"            H or M accepted, about 1.23 s left
 *   "DONE seq=N q=0.00,..."       H, M or X finished; q = the five joint angles commanded
 *   "ERR seq=N reason=R"          refused: REACH (target out of reach), PATH (the straight
 *                                 line leaves the reach), HOME (no H yet), CFG (no C yet),
 *                                 BUSY (another move is running), VALUE (bad number)
 * DONE means the commanded motion has ended and SETTLE_MS has passed. Nothing here
 * measures the shaft; see "What the checks can and cannot see".
 *
 * Stream commands (toolkit -> board):
 *   "F0,F1,F2,F3,F4,F5,CC\n"       any of these also ends two-way motion until the next H
 *    F0 Gripper | F1 Wrist Yaw | F2 Wrist Pitch | F3 Arm B | F4 Arm A (mirrored pair) | F5 Base
 *    Fn  degrees -36..216 with at most one decimal; empty field = release servo.
 *        F5 (Base) takes -120..300: 180 either way of its power-up 90, plus 30 for the ELIOS
 *        camera centring after a slip (the count runs ahead of the real angle). The cable can't
 *        take more, so the base never turns continuously.
 *        0..180 is the standard 500-2500 us. The rest exists so an axis offset can
 *        carry a joint's range past it, for servos that physically travel further.
 *    CC  CRC-8 (poly 0x07, init 0) of everything before the last comma, two hex digits
 *   A frame is applied whole or not at all. To type frames by hand in a serial
 *   monitor, set REQUIRE_CRC to false and leave ",CC" off.
 *
 * Reports (board -> toolkit):
 *   "BOOT reason=BROWNOUT"   once at startup, why the chip reset
 *   "STAT rx=120 bad=0 i2c=0 fix=0 reinit=0 spike=0 out=10.0,90.0,90.0,180.0,90.0,-"   every second
 *     rx      frames applied
 *     bad     frames dropped (checksum, shape, value, cut off, too long)
 *     i2c     failed I2C transactions
 *     fix     PCA output registers found wrong and rewritten
 *     reinit  times the PCA was found reset/asleep (or the base PWM lost) and restored
 *     spike   out-of-range jumps held back and never confirmed (valid checksum, wrong value)
 *     out     per-axis output degrees read back from the hardware; "-" = no pulses
 *             (base: the step count generated so far; "-" = driver disabled)
 *
 * What the checks can and cannot see: an MG996R gives the ESP32 no position
 * signal, and an open-loop stepper only knows the steps it was sent. This firmware
 * verifies everything up to the motor connector (frames, I2C, PCA registers,
 * resets). It cannot see the shaft, so a joint that was pushed, stalled (missed
 * steps), or lost motor power reads as healthy. Catching those needs a sensor on
 * the joint, such as an AS5600 magnetic encoder.
 *
 * Wiring
 *   Base (azimuth)  -> TMC2208 (standalone / legacy step-dir mode, no UART)
 *     ESP32 BASE_STEP_PIN   -> STEP
 *     ESP32 BASE_DIR_PIN    -> DIR
 *     ESP32 BASE_EN_PIN     -> EN   (active LOW; add 10k pull-up to 3V3 so the
 *                                   motor stays off while the ESP32 boots)
 *     MS1 / MS2             -> tied to VIO or GND on the driver to match
 *                              BASE_MICROSTEPS (both to VIO = 16, left open = 8)
 *     ESP32 3V3             -> VIO,  ESP32 GND -> GND (logic)
 *     12-24 V supply        -> VM / GND, with a 100 uF capacitor across it at the driver
 *     NEMA17 coils          -> A1/A2 (one coil), B1/B2 (other coil)
 *     Set the motor current with the driver's Vref pot BEFORE connecting the motor.
 *     Never plug or unplug the motor while VM is powered: it destroys the driver.
 *   Everything else -> PCA9685 over I2C (SDA 21, SCL 22)
 *
 *   PCA9685 numbering below uses YOUR labels 1..16 (board channel = label - 1):
 *     1  Arm A (primary)
 *     2  Arm A (mirror, faces motor 1 -> written as 180 - angle)
 *     3  Arm B
 *     8  Wrist Pitch
 *     11 Wrist Yaw
 *     16 Gripper
 *
 * Libraries (Arduino Library Manager):
 *   - "FastAccelStepper" by Jochen Kiemes. It makes the step pulses in hardware, so
 *     I2C traffic and serial parsing in loop() cannot make the base stutter.
 *   The PCA9685 is driven directly over Wire, so the registers can be read back.
 */

#include <Wire.h>
#include <FastAccelStepper.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <esp_system.h>
#include "kinematics.h"

// ================= CONFIGURATION =================
const long SERIAL_BAUD = 9600;          // must match SERIAL_BAUD in hardware_mapping.py

// --- Base stepper: NEMA17 on a TMC2208 ---
// Avoid the strapping pins (0, 2, 5, 12, 15) and input-only pins (34-39).
const int BASE_STEP_PIN = 25;
const int BASE_DIR_PIN = 26;
const int BASE_EN_PIN = 33;             // active LOW

// MS1/MS2 are wired on the driver, not by the ESP32; this must match that wiring.
// TMC2208 standalone: MS2,MS1 = GND,GND 8 | GND,VIO 2 | VIO,GND 4 | VIO,VIO 16.
const int BASE_MICROSTEPS = 8;          // MS1/MS2 left unconnected = both low = 8
const float BASE_MOTOR_STEPS_PER_REV = 200.0f;   // 1.8 deg NEMA17; 400 for a 0.9 deg one
const float BASE_GEAR_RATIO = 92.0f / 60.0f;  // motor turns per base turn: 60T on the motor -> 92T on the base
const bool BASE_INVERT_DIR = false;     // flip if the base turns the opposite way to the sim
const float BASE_POWERUP_ANGLE = 90.0f; // where the base must be at power-up, in servo degrees

// The firmware's own speed limit and smoothing shape the base motion, the same as
// for the servos. The driver only follows it, so its own limits sit above that:
// top speed BASE_FOLLOW_SPEED_FACTOR x MAX_SPEED_DEG_PER_SEC, so it can catch up,
// and an acceleration the motor and the base's inertia can manage without
// missing steps. Lower BASE_ACCEL if the base skips; raise it if it lags.
const float BASE_FOLLOW_SPEED_FACTOR = 1.5f;
const float BASE_ACCEL_DEG_PER_SEC2 = 200.0f;  // was 600: the NEMA17 slipped turning the base to the bins (ELIOS #159)

static_assert(BASE_MICROSTEPS == 2 || BASE_MICROSTEPS == 4 || BASE_MICROSTEPS == 8 || BASE_MICROSTEPS == 16,
              "TMC2208 standalone mode supports 2, 4, 8 or 16 microsteps");

// --- PCA9685 ---
const uint8_t PCA_ADDR = 0x40;
const int I2C_SDA = 21;
const int I2C_SCL = 22;
const uint32_t I2C_HZ = 100000;         // slower is more tolerant of servo noise on the bus
const uint16_t I2C_TIMEOUT_MS = 20;
const uint32_t PCA_OSC_HZ = 27000000;   // trim if pulses measure off (typ. 25–27 MHz)
const uint32_t PWM_HZ = 50;

// Logical axes, in serial field order (DO NOT reorder — the master depends on it)
enum Axis { GRIPPER = 0, WRIST_YAW, WRIST_PITCH, ARM_B, ARM_A, BASE, AXIS_COUNT };

// PCA9685 label (1..16) per axis; 0 = not on the PCA (the base stepper)
const uint8_t PCA_LABEL[AXIS_COUNT] = {
  16,   // GRIPPER
  11,   // WRIST_YAW
  8,    // WRIST_PITCH
  3,    // ARM_B
  1,    // ARM_A (primary)
  0     // BASE  -> TMC2208
};
const uint8_t ARM_A_MIRROR_LABEL = 2;   // opposing motor of Arm A

// Small offset to remove fighting between the two Arm A motors if their
// horns aren't perfectly aligned. Tune with power on until neither buzzes.
const float ARM_A_MIRROR_TRIM_DEG = 0.0f;

// MG996R pulse range: these pulses are 0 and 180 degrees
const int SERVO_MIN_US = 500;
const int SERVO_MAX_US = 2500;

// Furthest command accepted, which works out to 100 and 2900 us. Keep in step with
// PULSE_LIMIT_MIN/MAX_DEG in hardware_mapping.py.
const int ANGLE_LIMIT_MIN = -36;
const int ANGLE_LIMIT_MAX = 216;

// The stepper base: 180 either way of BASE_POWERUP_ANGLE (cable), plus 30 that only the ELIOS
// MaixCAM2's tag centring uses: when the NEMA17 slips the step count runs ahead of the real angle,
// and centring stops on the bin's tag, so the real angle stays inside 180 (ELIOS #159).
const int BASE_ANGLE_MIN = -120;
const int BASE_ANGLE_MAX = 300;

// Two-way moves: top servo speed of the planned path, which already starts and stops
// smoothly. Keep in step with MAX_SERVO_SPEED in hil_toolkit/waypoint.py.
const float MAX_SPEED_DEG_PER_SEC = 60.0f;

// Stream motion, per axis in serial field order. Each axis ramps its speed up and
// down at its acceleration limit, so a move starts and stops gently instead of
// slamming the arm's momentum into the gear backlash (which is what makes it ring).
// The heavy arm joints get the lowest limits. Lower a joint's numbers if it still
// oscillates at the end of a move; raise them if it lags too far behind the sim.
//                                                    Grip   Yaw  Pitch  ArmB  ArmA  Base
const float AXIS_MAX_SPEED_DEG_PER_SEC[AXIS_COUNT]  = {  90,   45,   45,   30,   30,   40 };
const float AXIS_MAX_ACCEL_DEG_PER_SEC2[AXIS_COUNT] = { 300,  120,  120,   60,   60,   60 };  // Base was 90 (ELIOS #159)

// Anti-backlash approach: every move ends travelling in the axis's APPROACH_DIR
// (+1 = increasing servo angle, -1 = decreasing, 0 = off), so the gear slack is always
// taken up on the same side and the joint stops at the same point every time. A move
// the other way runs APPROACH_OVERSHOOT_DEG past its target and comes back.
// For a joint that carries weight, pick the direction that LIFTS it: gravity then
// holds the slack closed. Check each one on the real arm, with the motors powered:
// jog the servo angle up and see whether the joint rises. Don't infer it from the sign
// in hardware_mapping.py: calibration/axis_directions.json can override that sign.
// The gripper is off: overshooting it would squeeze or bump its end stop.
// Base: off, the stepper drives it directly with its own ramp.
//                                   Grip  Yaw  Pitch  ArmB  ArmA  Base
const int APPROACH_DIR[AXIS_COUNT] = {  0,   +1,   +1,   +1,   -1,    0 };
const float APPROACH_OVERSHOOT_DEG = 3.0f;   // a bit more than the play you can feel by hand
// The approach runs once, after the target has stopped changing for this long. A slow
// stream move arrives as 0.5 deg steps; dipping past every one of them made the joint
// saw back and forth by APPROACH_OVERSHOOT_DEG for the whole move.
const unsigned long APPROACH_SETTLE_MS = 250;

// Hold deadband: an axis at rest ignores a new stream target closer than this, so the
// servo isn't nudged back and forth inside its backlash while it should be holding.
// Just over one 0.5 deg command step. A lone smaller change is jitter and is never
// carried out; the same value in two frames in a row is meant (the toolkit sends an
// offset jog twice, and its heartbeat repeats a pose that has settled). 0 turns this off.
const float HOLD_DEADBAND_DEG = 0.6f;

// Spike gate. A frame that passes its checksum can still carry a wrong value (a
// "180" that arrived as "18"). A target further than SPIKE_GATE_DEG from the last
// accepted one is held back until SPIKE_CONFIRM_FRAMES frames in a row agree on it
// (within SPIKE_MATCH_DEG). A real move costs one extra frame (50 ms at 20 Hz); a
// one-frame glitch never reaches the servo. Set SPIKE_CONFIRM_FRAMES to 1 to disable.
// The gate must stay larger than the biggest honest step between two frames.
const float SPIKE_GATE_DEG = 20.0f;
const float SPIKE_MATCH_DEG = 3.0f;
const int SPIKE_CONFIRM_FRAMES = 2;

// Low-pass on the motion after the speed and acceleration limits. Rounds off the
// stair-steps of a 20 Hz stream and the corners of each speed ramp. 0 turns it off.
const float SMOOTHING_TAU_MS = 150.0f;
const float SMOOTHING_SNAP_DEG = 0.05f;   // closer than this, land exactly on target

// true  = empty field releases the servo (no PWM pulse)
// false = empty field keeps the servo holding its last position
const bool EMPTY_MEANS_NO_SIGNAL = true;

const bool REQUIRE_CRC = true;

// A line that stops arriving this long before its newline is thrown away, never run.
const unsigned long LINE_TIMEOUT_MS = 100;
const int MAX_LINE_LENGTH = 96;

// Two-way mode. Keep FIRMWARE_ID in step with TWOWAY_FIRMWARE_ID in waypoint.py.
const char FIRMWARE_ID[] = "twoway-1";
const unsigned long SETTLE_MS = 150;    // pause after a move, before DONE, so the arm can come to rest

const unsigned long MOTION_PERIOD_MS = 20;    // servos only take a new pulse every 20 ms anyway
const unsigned long MAX_MOTION_DT_MS = 100;   // a stalled loop must not turn into a jump
const unsigned long VERIFY_PERIOD_MS = 20;    // one PCA channel per pass
const unsigned long HEALTH_PERIOD_MS = 500;
const unsigned long STAT_PERIOD_MS = 1000;
// Servos draw a big inrush when they first get pulses. Starting them one at a time
// keeps that from sagging the supply and resetting the board.
const unsigned long ATTACH_STAGGER_MS = 250;
const int I2C_ERRORS_BEFORE_RECOVERY = 10;
const unsigned long I2C_RECOVERY_PERIOD_MS = 1000;
// =================================================

// PCA9685 registers
const uint8_t REG_MODE1 = 0x00;
const uint8_t REG_LED0_ON_L = 0x06;
const uint8_t REG_PRESCALE = 0xFE;
const uint8_t MODE1_RESTART = 0x80;
const uint8_t MODE1_AI = 0x20;      // auto-increment, required by the block reads/writes below
const uint8_t MODE1_SLEEP = 0x10;
const int PCA_CHANNELS = 16;
const uint16_t TICKS_FULL_OFF = 4096;   // the OFF register's full-off bit: line held LOW

const uint8_t PCA_PRESCALE = (uint8_t)((float)PCA_OSC_HZ / (PWM_HZ * 4096.0f) + 0.5f) - 1;
const float US_PER_TICK = 1000000.0f * (PCA_PRESCALE + 1) / PCA_OSC_HZ;

const float BASE_STEPS_PER_DEG = BASE_MOTOR_STEPS_PER_REV * BASE_MICROSTEPS * BASE_GEAR_RATIO / 360.0f;

FastAccelStepperEngine stepperEngine;
FastAccelStepper *baseStepper = NULL;   // NULL if the step pin could not be claimed
bool baseDisablePending = false;        // released: switch the driver off once it has stopped

// Started one at a time from a queue, in this order: heaviest load first.
const uint8_t ATTACH_ORDER[AXIS_COUNT] = { BASE, ARM_A, ARM_B, WRIST_PITCH, WRIST_YAW, GRIPPER };

bool attached[AXIS_COUNT] = {false};
bool pendingAttach[AXIS_COUNT] = {false};
float currentAngle[AXIS_COUNT];
float targetAngle[AXIS_COUNT];
float smoothAngle[AXIS_COUNT];          // speed/acceleration profile toward targetAngle, before the low-pass
float velocity[AXIS_COUNT] = {0};       // deg/s of smoothAngle, for the acceleration limit
bool approaching[AXIS_COUNT] = {false}; // heading for the anti-backlash point past the target
bool needsApproach[AXIS_COUNT] = {false};  // last travelled against APPROACH_DIR; approach once settled
unsigned long targetChangedMs[AXIS_COUNT] = {0};

bool haveAccepted[AXIS_COUNT] = {false};   // false until the first frame after start/release
float candidateAngle[AXIS_COUNT];          // out-of-gate value waiting for confirmation
float holdCandidate[AXIS_COUNT] = {NAN, NAN, NAN, NAN, NAN, NAN};   // last in-deadband value, see HOLD_DEADBAND_DEG
int candidateCount[AXIS_COUNT] = {0};

uint16_t expectedTicks[PCA_CHANNELS];   // what each channel should hold
uint16_t readbackTicks[PCA_CHANNELS];   // what it last held when read

// Two links, each with its own line buffer (bytes from two ports must never mix in one line):
//   Serial  = UART0, GPIO1 TX0 / GPIO3 RX0, also the USB port (the PC toolkit)
//   Serial2 = UART2, GPIO17 TX2 / GPIO16 RX2 (the ELIOS MaixCAM2, its UART4: A21 TX -> RX2, TX2 -> A22)
// Only one of them should drive the arm at a time.
const int LINK2_RX_PIN = 16;
const int LINK2_TX_PIN = 17;
struct LineIn {
  char buf[MAX_LINE_LENGTH + 1];
  int len = 0;
  bool overflow = false;
  unsigned long lastChar = 0;
};
LineIn usbIn, link2In;

// Every report (BOOT, STAT, two-way replies) goes out on both links.
class BothLinks : public Print {
 public:
  size_t write(uint8_t c) override {
    Serial.write(c);
    return Serial2.write(c);
  }
  size_t write(const uint8_t *b, size_t n) override {
    Serial.write(b, n);
    return Serial2.write(b, n);
  }
} Out;

unsigned long lastMotionMs = 0;
unsigned long lastVerifyMs = 0;
unsigned long lastHealthMs = 0;
unsigned long lastStatMs = 0;
unsigned long lastAttachMs = 0;
unsigned long lastRecoveryMs = 0;
int verifyChannel = 0;

unsigned long countRx = 0;
unsigned long countBad = 0;
unsigned long countI2c = 0;
unsigned long countFix = 0;
unsigned long countReinit = 0;
unsigned long countSpike = 0;
int consecutiveI2cErrors = 0;

// Two-way mode: sim joints J1..J5 and the axis each one drives.
const int JOINT_AXIS[kin::JOINT_COUNT] = { BASE, ARM_A, ARM_B, WRIST_PITCH, WRIST_YAW };

enum MotionState { MOTION_IDLE, MOTION_HOMING, MOTION_MOVING, MOTION_SETTLING };
MotionState motionState = MOTION_IDLE;

bool jointConfigured[kin::JOINT_COUNT] = {false};
float jointHome[kin::JOINT_COUNT];
float jointGain[kin::JOINT_COUNT];
float jointServoLo[kin::JOINT_COUNT];
float jointServoHi[kin::JOINT_COUNT];
double jointLo[kin::JOINT_COUNT];
double jointHi[kin::JOINT_COUNT];
double jointRatio[kin::JOINT_COUNT];

bool homed = false;                     // jointQ describes where the servos are
double jointQ[kin::JOINT_COUNT] = {0};
kin::Plan movePlan;
double moveElapsed = 0.0;
int8_t planDir[AXIS_COUNT] = {0};       // last direction each joint moved in the plan
unsigned long lastPlanMs = 0;
unsigned long settleStartMs = 0;

long activeSeq = -1;                    // the H or M being carried out
long lastSeq = -1;                      // the last command answered for good, and that answer
char lastReply[MAX_LINE_LENGTH];

// ---------- PCA9685 ----------

static inline uint8_t pcaChannel(uint8_t label) { return label - 1; }

static bool noteI2c(bool ok) {
  if (ok) {
    consecutiveI2cErrors = 0;
  } else {
    countI2c++;
    consecutiveI2cErrors++;
  }
  return ok;
}

static bool pcaWriteReg(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(PCA_ADDR);
  Wire.write(reg);
  Wire.write(value);
  return noteI2c(Wire.endTransmission() == 0);
}

static bool pcaRead(uint8_t reg, uint8_t *data, uint8_t count) {
  Wire.beginTransmission(PCA_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return noteI2c(false);
  if (Wire.requestFrom(PCA_ADDR, count) != count) return noteI2c(false);
  for (uint8_t i = 0; i < count; i++) data[i] = Wire.read();
  return noteI2c(true);
}

// Neighbouring channels, four registers each, go out in one transaction; the PCA
// applies them all together at the STOP.
static bool pcaWriteChannels(uint8_t first, uint8_t count) {
  Wire.beginTransmission(PCA_ADDR);
  Wire.write((uint8_t)(REG_LED0_ON_L + 4 * first));
  for (uint8_t ch = first; ch < first + count; ch++) {
    uint16_t ticks = expectedTicks[ch];
    Wire.write((uint8_t)0);
    Wire.write((uint8_t)0);
    Wire.write((uint8_t)(ticks & 0xFF));
    Wire.write((uint8_t)(ticks >> 8));
  }
  return noteI2c(Wire.endTransmission() == 0);
}

static bool pcaWriteChannel(uint8_t channel) {
  return pcaWriteChannels(channel, 1);
}

static void pcaSetChannel(uint8_t channel, uint16_t ticks) {
  expectedTicks[channel] = ticks;
  pcaWriteChannel(channel);   // a failed write is put right by the next verify pass
}

// Arm A's two motors share one shaft. When their channels are neighbours both go out
// in one transaction, so the pair always changes together and a failed write can't
// leave one motor pulling against the other.
static void setArmA(uint16_t primaryTicks, uint16_t mirrorTicks) {
  uint8_t primary = pcaChannel(PCA_LABEL[ARM_A]);
  uint8_t mirror = pcaChannel(ARM_A_MIRROR_LABEL);
  expectedTicks[primary] = primaryTicks;
  expectedTicks[mirror] = mirrorTicks;
  if (mirror == primary + 1) {
    pcaWriteChannels(primary, 2);
  } else if (primary == mirror + 1) {
    pcaWriteChannels(mirror, 2);
  } else {
    pcaWriteChannel(primary);
    pcaWriteChannel(mirror);
  }
}

static void pcaConfigure() {
  pcaWriteReg(REG_MODE1, MODE1_SLEEP);      // the prescaler can only be set asleep
  pcaWriteReg(REG_PRESCALE, PCA_PRESCALE);
  pcaWriteReg(REG_MODE1, MODE1_AI);
  delay(1);                                 // oscillator start-up (500 us max)
  pcaWriteReg(REG_MODE1, MODE1_AI | MODE1_RESTART);
}

static void pcaWriteAllChannels() {
  for (int ch = 0; ch < PCA_CHANNELS; ch++) pcaWriteChannel(ch);
}

// Checks one channel per call, so the whole chip is covered about three times a second.
static void verifyNextChannel() {
  uint8_t channel = verifyChannel;
  verifyChannel = (verifyChannel + 1) % PCA_CHANNELS;

  uint8_t raw[4];
  if (!pcaRead(REG_LED0_ON_L + 4 * channel, raw, 4)) return;   // says nothing about the register
  uint16_t on = raw[0] | (raw[1] << 8);
  uint16_t off = raw[2] | (raw[3] << 8);
  readbackTicks[channel] = off;
  if (on != 0 || off != expectedTicks[channel]) {
    countFix++;
    pcaWriteChannel(channel);
  }
}

// ---------- low-level output ----------

static inline float angleToUs(float angle) {
  if (angle < ANGLE_LIMIT_MIN) angle = ANGLE_LIMIT_MIN;   // the mirror trim can land past the limit
  if (angle > ANGLE_LIMIT_MAX) angle = ANGLE_LIMIT_MAX;
  return SERVO_MIN_US + (SERVO_MAX_US - SERVO_MIN_US) * (angle / 180.0f);
}

static inline float usToAngle(float us) {
  return (us - SERVO_MIN_US) * 180.0f / (SERVO_MAX_US - SERVO_MIN_US);
}

static inline uint16_t angleToTicks(float angle) {
  return (uint16_t)lroundf(angleToUs(angle) / US_PER_TICK);
}

// Base: step count 0 is BASE_POWERUP_ANGLE.
static inline int32_t baseAngleToSteps(float angle) {
  if (angle < BASE_ANGLE_MIN) angle = BASE_ANGLE_MIN;
  if (angle > BASE_ANGLE_MAX) angle = BASE_ANGLE_MAX;
  return (int32_t)lroundf((angle - BASE_POWERUP_ANGLE) * BASE_STEPS_PER_DEG);
}

static inline float baseStepsToAngle(int32_t steps) {
  return BASE_POWERUP_ANGLE + steps / BASE_STEPS_PER_DEG;
}

// Where the step count says the base is now.
static float baseCountedAngle() {
  return baseStepper ? baseStepsToAngle(baseStepper->getCurrentPosition()) : BASE_POWERUP_ANGLE;
}

// Writes a (fractional) angle to the physical motor(s) behind one axis.
// PCA9685 has ~4.9 us resolution, so half-degree steps are real at the output.
// The base gets a new step target; the driver ramps to it in hardware.
static void writeAxis(int axis, float angle) {
  if (axis == BASE) {
    if (baseStepper) baseStepper->moveTo(baseAngleToSteps(angle));
    return;
  }
  if (axis == ARM_A) {
    float mirrored = 180.0f - angle + ARM_A_MIRROR_TRIM_DEG;
    setArmA(angleToTicks(angle), angleToTicks(mirrored));
    return;
  }
  pcaSetChannel(pcaChannel(PCA_LABEL[axis]), angleToTicks(angle));
}

// ---------- attach / release ----------

static void attachBase() {
  baseDisablePending = false;
  if (baseStepper) baseStepper->enableOutputs();
}

// Forgets any speed the axis had: it starts from standstill.
static void resetMotion(int axis) {
  velocity[axis] = 0.0f;
  approaching[axis] = false;
  needsApproach[axis] = false;
}

// Standing still at its target, with nothing left to do.
static bool atRest(int axis) {
  return currentAngle[axis] == targetAngle[axis] && smoothAngle[axis] == targetAngle[axis] &&
         velocity[axis] == 0.0f && !approaching[axis] && !needsApproach[axis];
}

// Where the anti-backlash approach turns around: APPROACH_OVERSHOOT_DEG short of the
// target, seen from the approach direction. Kept inside the standard 0..180 range
// unless the target itself is outside it.
static float approachPoint(int axis) {
  float point = targetAngle[axis] - APPROACH_DIR[axis] * APPROACH_OVERSHOOT_DEG;
  float lo = fminf(targetAngle[axis], 0.0f);
  float hi = fmaxf(targetAngle[axis], 180.0f);
  return fminf(fmaxf(point, lo), hi);
}

static void moveServo(int axis, float angle) {
  if (!attached[axis] && !pendingAttach[axis]) {
    // Like the Uno firmware: the first command after release is where a servo starts
    // (we don't know where the unpowered servo was left). Later frames that arrive
    // before its turn in the queue only move the target, so they stay speed-limited.
    // The base stepper does know where it is, so it starts from its step count and
    // travels to the command at the speed limit.
    pendingAttach[axis] = true;
    resetMotion(axis);
    float start = (axis == BASE) ? baseCountedAngle() : angle;
    currentAngle[axis] = start;
    smoothAngle[axis] = start;
  }
  if (angle != targetAngle[axis]) targetChangedMs[axis] = millis();
  targetAngle[axis] = angle;
}

// Spike gate in front of moveServo; see SPIKE_GATE_DEG.
static void acceptTarget(int axis, float angle) {
  if (!haveAccepted[axis] || fabsf(angle - targetAngle[axis]) <= SPIKE_GATE_DEG) {
    if (candidateCount[axis] > 0) countSpike++;   // the held value was a one-off
    candidateCount[axis] = 0;
    haveAccepted[axis] = true;
    // Hold deadband: see HOLD_DEADBAND_DEG.
    if (attached[axis] && atRest(axis) && fabsf(angle - targetAngle[axis]) < HOLD_DEADBAND_DEG &&
        angle != holdCandidate[axis]) {
      holdCandidate[axis] = angle;
      return;
    }
    moveServo(axis, angle);
    return;
  }
  // Agreement: the held value again, or a value carrying on the same way from it. A
  // fast honest move (a slider drag) never repeats a value, but it keeps its direction;
  // a corrupted digit is a one-off that the next frame doesn't follow.
  float fromCandidate = angle - candidateAngle[axis];
  if (candidateCount[axis] > 0 &&
      (fabsf(fromCandidate) <= SPIKE_MATCH_DEG ||
       (fromCandidate * (candidateAngle[axis] - targetAngle[axis]) > 0.0f &&
        fabsf(fromCandidate) <= SPIKE_GATE_DEG))) {
    candidateAngle[axis] = angle;
    candidateCount[axis]++;
  } else {
    if (candidateCount[axis] > 0) countSpike++;   // the previous candidate never repeated
    candidateAngle[axis] = angle;
    candidateCount[axis] = 1;
  }
  if (candidateCount[axis] >= SPIKE_CONFIRM_FRAMES) {
    candidateCount[axis] = 0;
    moveServo(axis, angle);
  }
}

static void serviceAttachQueue(unsigned long now) {
  if (now - lastAttachMs < ATTACH_STAGGER_MS) return;
  for (int i = 0; i < AXIS_COUNT; i++) {
    int axis = ATTACH_ORDER[i];
    if (!pendingAttach[axis]) continue;
    pendingAttach[axis] = false;
    if (axis == BASE) {
      // It may still have been slowing down from a release when it was queued.
      currentAngle[BASE] = baseCountedAngle();
      smoothAngle[BASE] = currentAngle[BASE];
      resetMotion(BASE);
      attachBase();
    }
    attached[axis] = true;
    writeAxis(axis, currentAngle[axis]);
    lastAttachMs = now;
    return;
  }
}

static void releaseServo(int axis) {
  pendingAttach[axis] = false;
  if (!attached[axis]) return;

  float rest = 90.0f;
  if (axis == BASE) {
    // Ramp down rather than cut the driver mid-move, which would lose the count.
    // serviceBaseDisable() switches it off once it has stopped.
    if (baseStepper) baseStepper->stopMove();
    baseDisablePending = true;
    rest = baseCountedAngle();
  } else {
    if (axis == ARM_A) setArmA(TICKS_FULL_OFF, TICKS_FULL_OFF);
    else pcaSetChannel(pcaChannel(PCA_LABEL[axis]), TICKS_FULL_OFF);
  }

  attached[axis] = false;
  resetMotion(axis);
  currentAngle[axis] = rest;
  targetAngle[axis] = rest;
  smoothAngle[axis] = rest;
}

static void serviceBaseDisable() {
  if (!baseDisablePending || (baseStepper && baseStepper->isRunning())) return;
  baseDisablePending = false;
  if (baseStepper) baseStepper->disableOutputs();
}

// Forgets the spike gate's history: the next frame is where the servo starts.
static void forgetAxis(int axis) {
  haveAccepted[axis] = false;
  candidateCount[axis] = 0;
}

// ---------- motion ----------

// Each tick every axis runs a trapezoidal speed profile toward its target: speed changes
// by at most its acceleration limit, never exceeds its speed limit, and is always low
// enough to stop on the target. The low-pass then rounds off the profile's corners.
// A low-pass is a weighted average of past positions, so it can't overshoot or add
// acceleration: the limits still hold at the servo.
static void updateServoPositions(unsigned long now) {
  unsigned long dtMs = now - lastMotionMs;
  if (dtMs < MOTION_PERIOD_MS) return;
  lastMotionMs = now;
  if (dtMs > MAX_MOTION_DT_MS) dtMs = MAX_MOTION_DT_MS;
  float dt = dtMs / 1000.0f;
  float blend = (SMOOTHING_TAU_MS > 0.0f) ? 1.0f - expf(-(float)dtMs / SMOOTHING_TAU_MS) : 1.0f;

  for (int i = 0; i < AXIS_COUNT; i++) {
    if (!attached[i] || atRest(i)) continue;

    // Anti-backlash: an axis that got to its target travelling against APPROACH_DIR
    // waits until the target has settled, then goes past it and comes back once.
    int dir = APPROACH_DIR[i];
    if (dir != 0 && !approaching[i]) {
      if (velocity[i] * dir < 0.0f) needsApproach[i] = true;
      else if (velocity[i] * dir > 0.0f) needsApproach[i] = false;
      if (needsApproach[i] && velocity[i] == 0.0f && smoothAngle[i] == targetAngle[i] &&
          now - targetChangedMs[i] >= APPROACH_SETTLE_MS) {
        needsApproach[i] = false;
        approaching[i] = true;
      }
    }
    float goal = targetAngle[i];
    if (approaching[i]) {
      float point = approachPoint(i);
      // At or beyond the turning point and no longer moving the wrong way: the rest
      // of the move is in the approach direction.
      if ((point - smoothAngle[i]) * dir >= 0.0f && velocity[i] * dir >= 0.0f) approaching[i] = false;
      else goal = point;
    }

    // Profile, in smoothAngle.
    float accel = AXIS_MAX_ACCEL_DEG_PER_SEC2[i];
    float maxDv = accel * dt;
    float err = goal - smoothAngle[i];
    // Fastest speed that still stops exactly on the goal when it is cut by maxDv every
    // tick (the discrete form of sqrt(2 * accel * distance)).
    float stopTicks = 0.5f * (sqrtf(1.0f + 8.0f * fabsf(err) / (maxDv * dt)) - 1.0f);
    float want = fminf(stopTicks * maxDv, AXIS_MAX_SPEED_DEG_PER_SEC[i]);
    if (err < 0.0f) want = -want;
    // Stopping this tick is only allowed from a speed one tick's change can take away.
    bool canStop = fabsf(velocity[i]) <= maxDv;
    velocity[i] += fmaxf(-maxDv, fminf(maxDv, want - velocity[i]));
    float step = velocity[i] * dt;
    if (canStop && ((step * err > 0.0f && fabsf(step) >= fabsf(err)) || fabsf(err) < SMOOTHING_SNAP_DEG)) {
      smoothAngle[i] = goal;   // arrived
      velocity[i] = 0.0f;
    } else {
      smoothAngle[i] += step;
    }

    // Low-pass, in currentAngle.
    float before = currentAngle[i];
    currentAngle[i] += (smoothAngle[i] - currentAngle[i]) * blend;
    if (velocity[i] == 0.0f && fabsf(smoothAngle[i] - currentAngle[i]) < SMOOTHING_SNAP_DEG)
      currentAngle[i] = smoothAngle[i];

    if (currentAngle[i] != before) writeAxis(i, currentAngle[i]);
  }
}

// ---------- health ----------

// A PCA that lost power comes back asleep with default registers and every output off.
static void checkHealth() {
  uint8_t mode1, prescale;
  if (pcaRead(REG_MODE1, &mode1, 1) && pcaRead(REG_PRESCALE, &prescale, 1)) {
    if ((mode1 & MODE1_SLEEP) || !(mode1 & MODE1_AI) || prescale != PCA_PRESCALE) {
      countReinit++;
      pcaConfigure();
      pcaWriteAllChannels();
    }
  }

  // The base has no register to read back; re-assert the enable line instead.
  if (attached[BASE] && baseStepper) baseStepper->enableOutputs();
}

// A slave can hold SDA low mid-byte after a glitch; clocking it out frees the bus.
static void recoverI2cBus() {
  Wire.end();
  pinMode(I2C_SDA, INPUT_PULLUP);
  pinMode(I2C_SCL, OUTPUT_OPEN_DRAIN);
  for (int i = 0; i < 9; i++) {
    digitalWrite(I2C_SCL, LOW);
    delayMicroseconds(5);
    digitalWrite(I2C_SCL, HIGH);
    delayMicroseconds(5);
  }
  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(I2C_HZ);
  Wire.setTimeOut(I2C_TIMEOUT_MS);
  consecutiveI2cErrors = 0;
}

static const char *resetReasonName() {
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON:   return "POWERON";
    case ESP_RST_EXT:       return "EXT";
    case ESP_RST_SW:        return "SW";
    case ESP_RST_PANIC:     return "PANIC";
    case ESP_RST_INT_WDT:   return "INT_WDT";
    case ESP_RST_TASK_WDT:  return "TASK_WDT";
    case ESP_RST_WDT:       return "WDT";
    case ESP_RST_DEEPSLEEP: return "DEEPSLEEP";
    case ESP_RST_BROWNOUT:  return "BROWNOUT";
    case ESP_RST_SDIO:      return "SDIO";
    default:                return "UNKNOWN";
  }
}

static void printStat() {
  char buf[160];
  int n = snprintf(buf, sizeof(buf), "STAT rx=%lu bad=%lu i2c=%lu fix=%lu reinit=%lu spike=%lu out=",
                   countRx, countBad, countI2c, countFix, countReinit, countSpike);
  for (int i = 0; i < AXIS_COUNT; i++) {
    const char *sep = (i + 1 < AXIS_COUNT) ? "," : "";
    if (i == BASE) {
      if (!attached[BASE] || !baseStepper) n += snprintf(buf + n, sizeof(buf) - n, "-%s", sep);
      else n += snprintf(buf + n, sizeof(buf) - n, "%.1f%s", baseCountedAngle(), sep);
      continue;
    }
    // Full-off in the readback: no pulses seen yet, or the channel really is silent.
    uint16_t ticks = readbackTicks[pcaChannel(PCA_LABEL[i])];
    if (!attached[i] || ticks >= TICKS_FULL_OFF) {
      n += snprintf(buf + n, sizeof(buf) - n, "-%s", sep);
      continue;
    }
    n += snprintf(buf + n, sizeof(buf) - n, "%.1f%s", usToAngle(ticks * US_PER_TICK), sep);
  }
  Out.println(buf);
}

// ---------- checksums ----------

static uint8_t crc8(const char *data, int len) {
  uint8_t crc = 0;
  for (int i = 0; i < len; i++) {
    crc ^= (uint8_t)data[i];
    for (int b = 0; b < 8; b++) crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x07) : (uint8_t)(crc << 1);
  }
  return crc;
}

static int hexDigit(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  return -1;
}

// ---------- two-way motion ----------

static void sendFramed(const char *text) {
  char buf[MAX_LINE_LENGTH + 8];
  snprintf(buf, sizeof(buf), "%s,%02X", text, crc8(text, strlen(text)));
  Out.println(buf);
}

// A final answer: kept, so a repeat of the same SEQ gets it again.
static void finishCommand(long seq, const char *text) {
  lastSeq = seq;
  strncpy(lastReply, text, sizeof(lastReply) - 1);
  lastReply[sizeof(lastReply) - 1] = '\0';
  sendFramed(text);
}

static void sendError(long seq, const char *reason) {
  char text[MAX_LINE_LENGTH];
  snprintf(text, sizeof(text), "ERR seq=%ld reason=%s", seq, reason);
  finishCommand(seq, text);
}

static void sendDone(long seq) {
  char text[MAX_LINE_LENGTH];
  snprintf(text, sizeof(text), "DONE seq=%ld q=%.2f,%.2f,%.2f,%.2f,%.2f", seq,
           jointQ[0], jointQ[1], jointQ[2], jointQ[3], jointQ[4]);
  finishCommand(seq, text);
}

static float jointToServo(int joint, double angle) {
  float servo = jointHome[joint] + jointGain[joint] * (float)angle;
  if (servo < jointServoLo[joint]) return jointServoLo[joint];
  if (servo > jointServoHi[joint]) return jointServoHi[joint];
  return servo;
}

// Plan output goes straight to the servo: the plan is already smooth and within the
// speed limit, so the spike gate, low-pass and speed limits are skipped.
static void writeJoints() {
  for (int j = 0; j < kin::JOINT_COUNT; j++) {
    int axis = JOINT_AXIS[j];
    float angle = jointToServo(j, jointQ[j]);
    if (angle > currentAngle[axis]) planDir[axis] = 1;
    else if (angle < currentAngle[axis]) planDir[axis] = -1;
    resetMotion(axis);
    currentAngle[axis] = angle;
    smoothAngle[axis] = angle;
    targetAngle[axis] = angle;
    writeAxis(axis, angle);
  }
}

// The plan has ended. A joint that got there travelling against its APPROACH_DIR
// goes past the target and back, the same as in stream mode.
static void startPlanApproach() {
  for (int j = 0; j < kin::JOINT_COUNT; j++) {
    int axis = JOINT_AXIS[j];
    if (APPROACH_DIR[axis] != 0 && planDir[axis] == -APPROACH_DIR[axis]) approaching[axis] = true;
  }
}

// Seconds until the speed-limited axes (the gripper in a move, all of them in a homing) arrive.
static float slewRemaining() {
  float seconds = 0.0f;
  int waiting = 0;
  for (int i = 0; i < AXIS_COUNT; i++) {
    if (pendingAttach[i]) waiting++;
    float distance = fabsf(targetAngle[i] - currentAngle[i]);
    if (distance == 0.0f) continue;
    // Cruise time, plus the time lost ramping up and down.
    float speed = AXIS_MAX_SPEED_DEG_PER_SEC[i];
    float s = distance / speed + speed / AXIS_MAX_ACCEL_DEG_PER_SEC2[i];
    if (s > seconds) seconds = s;
  }
  return seconds + waiting * (ATTACH_STAGGER_MS / 1000.0f);
}

// The base also has to finish the steps it was given: the driver trails the
// commanded angle by its acceleration ramp.
static bool axesArrived() {
  for (int i = 0; i < AXIS_COUNT; i++) {
    if (pendingAttach[i] || !attached[i] || !atRest(i)) return false;
  }
  return !(baseStepper && baseStepper->isRunning());
}

static void sendAck() {
  float left = slewRemaining();
  if (motionState == MOTION_MOVING) {
    float planLeft = (float)(movePlan.duration - moveElapsed);
    if (planLeft > left) left = planLeft;
  }
  left += SETTLE_MS / 1000.0f;
  char text[MAX_LINE_LENGTH];
  snprintf(text, sizeof(text), "ACK seq=%ld t=%.2f", activeSeq, left);
  sendFramed(text);
}

// Ends any two-way motion. Every axis holds the place it has reached.
static void stopMotion() {
  if (motionState == MOTION_IDLE) return;
  if (motionState == MOTION_HOMING) homed = false;   // the servos never got to jointQ
  motionState = MOTION_IDLE;
  activeSeq = -1;
  for (int i = 0; i < AXIS_COUNT; i++) {
    targetAngle[i] = currentAngle[i];
    smoothAngle[i] = currentAngle[i];
    resetMotion(i);
  }
}

static void serviceMotion(unsigned long now) {
  if (motionState == MOTION_IDLE) return;

  if (motionState == MOTION_HOMING) {
    if (axesArrived()) {
      homed = true;
      motionState = MOTION_SETTLING;
      settleStartMs = now;
    }
  } else if (motionState == MOTION_MOVING) {
    unsigned long dt = now - lastPlanMs;
    if (dt < MOTION_PERIOD_MS) return;
    lastPlanMs = now;
    if (dt > MAX_MOTION_DT_MS) dt = MAX_MOTION_DT_MS;   // a stalled loop must not turn into a jump
    // Once the plan has run out, the joints are left to the anti-backlash approach.
    if (moveElapsed == 0.0 || moveElapsed < movePlan.duration) {
      moveElapsed += dt / 1000.0;
      kin::planAngles(movePlan, moveElapsed, jointLo, jointHi, jointQ);
      writeJoints();
      if (moveElapsed >= movePlan.duration) startPlanApproach();
    }
    if (moveElapsed >= movePlan.duration && axesArrived()) {
      motionState = MOTION_SETTLING;
      settleStartMs = now;
    }
  } else if (now - settleStartMs >= SETTLE_MS) {
    long seq = activeSeq;
    motionState = MOTION_IDLE;
    activeSeq = -1;
    sendDone(seq);
  }
}

// ---------- two-way commands ----------

static bool parseNumber(const char *s, double &result) {
  if (*s == '\0') return false;
  char *end;
  result = strtod(s, &end);
  return *end == '\0' && isfinite(result);
}

static bool validServoAngle(double angle) {
  return angle >= ANGLE_LIMIT_MIN && angle <= ANGLE_LIMIT_MAX;
}

// Joint 0 is the stepper base, which has its own wider range.
static bool validJointAngle(double j, double angle) {
  if (j == 0.0) return angle >= BASE_ANGLE_MIN && angle <= BASE_ANGLE_MAX;
  return validServoAngle(angle);
}

static void commandConfig(long seq, char **f) {
  double j, home, gain, servoLo, servoHi, lo, hi;
  if (!parseNumber(f[2], j) || !parseNumber(f[3], home) || !parseNumber(f[4], gain) ||
      !parseNumber(f[5], servoLo) || !parseNumber(f[6], servoHi) ||
      !parseNumber(f[7], lo) || !parseNumber(f[8], hi) ||
      j < 0 || j >= kin::JOINT_COUNT || j != floor(j) || gain == 0.0 || servoLo > servoHi || lo > hi ||
      !validJointAngle(j, servoLo) || !validJointAngle(j, servoHi)) {
    sendError(seq, "VALUE");
    return;
  }
  if (motionState != MOTION_IDLE) {
    sendError(seq, "BUSY");
    return;
  }
  int joint = (int)j;
  jointHome[joint] = (float)home;
  jointGain[joint] = (float)gain;
  jointServoLo[joint] = (float)servoLo;
  jointServoHi[joint] = (float)servoHi;
  jointLo[joint] = lo;
  jointHi[joint] = hi;
  jointRatio[joint] = fabs(gain);
  jointConfigured[joint] = true;
  homed = false;

  char text[MAX_LINE_LENGTH];
  snprintf(text, sizeof(text), "OK seq=%ld", seq);
  finishCommand(seq, text);
}

static void commandHome(long seq, char **f) {
  double grip;
  if (!parseNumber(f[2], grip) || !validServoAngle(grip)) {
    sendError(seq, "VALUE");
    return;
  }
  for (int j = 0; j < kin::JOINT_COUNT; j++) {
    if (!jointConfigured[j]) {
      sendError(seq, "CFG");
      return;
    }
  }
  if (motionState != MOTION_IDLE) {
    sendError(seq, "BUSY");
    return;
  }
  for (int j = 0; j < kin::JOINT_COUNT; j++) {
    jointQ[j] = 0.0;
    moveServo(JOINT_AXIS[j], jointToServo(j, 0.0));
    haveAccepted[JOINT_AXIS[j]] = true;
    candidateCount[JOINT_AXIS[j]] = 0;
  }
  moveServo(GRIPPER, (float)grip);
  haveAccepted[GRIPPER] = true;
  candidateCount[GRIPPER] = 0;

  homed = false;
  activeSeq = seq;
  motionState = MOTION_HOMING;
  sendAck();
}

static void commandMove(long seq, char **f) {
  double linear, speed, grip;
  kin::Pose target;
  if (!parseNumber(f[2], linear) || !parseNumber(f[3], target.x) || !parseNumber(f[4], target.y) ||
      !parseNumber(f[5], target.z) || !parseNumber(f[6], target.a) || !parseNumber(f[7], target.b) ||
      !parseNumber(f[8], speed) || !parseNumber(f[9], grip) ||
      speed < 0.0 || !validServoAngle(grip)) {
    sendError(seq, "VALUE");
    return;
  }
  if (motionState != MOTION_IDLE) {
    sendError(seq, "BUSY");
    return;
  }
  if (!homed) {
    sendError(seq, "HOME");
    return;
  }
  kin::PlanResult result = kin::planMove(jointQ, target, linear != 0.0, speed, jointLo, jointHi,
                                         jointRatio, MAX_SPEED_DEG_PER_SEC, movePlan);
  if (result != kin::PLAN_OK) {
    sendError(seq, result == kin::PLAN_REACH ? "REACH" : "PATH");
    return;
  }
  moveServo(GRIPPER, (float)grip);
  for (int j = 0; j < kin::JOINT_COUNT; j++) planDir[JOINT_AXIS[j]] = 0;
  moveElapsed = 0.0;
  lastPlanMs = millis();
  activeSeq = seq;
  motionState = MOTION_MOVING;
  sendAck();
}

// `line` is a whole two-way command with its checksum, and may be edited.
static bool processCommand(char *line, int len) {
  if (len < 3 || line[len - 3] != ',') return false;
  int hi = hexDigit(line[len - 2]);
  int lo = hexDigit(line[len - 1]);
  if (hi < 0 || lo < 0) return false;
  int payloadLen = len - 3;
  if (crc8(line, payloadLen) != (uint8_t)((hi << 4) | lo)) return false;
  line[payloadLen] = '\0';

  const int MAX_FIELDS = 10;
  char *fields[MAX_FIELDS];
  int count = 0;
  char *p = line;
  while (true) {
    if (count == MAX_FIELDS) return false;
    fields[count++] = p;
    char *comma = strchr(p, ',');
    if (comma == NULL) break;
    *comma = '\0';
    p = comma + 1;
  }

  char command = fields[0][0];
  int expected;
  switch (command) {
    case 'V': case 'X': expected = 2; break;
    case 'H':           expected = 3; break;
    case 'C':           expected = 9; break;
    case 'M':           expected = 10; break;
    default:            return false;
  }
  double seqValue;
  if (fields[0][1] != '\0' || count != expected || !parseNumber(fields[1], seqValue) ||
      seqValue < 1 || seqValue > 65535 || seqValue != floor(seqValue)) {
    return false;
  }
  long seq = (long)seqValue;

  if (command == 'V') {             // a new session: nothing before it can be repeated
    stopMotion();
    char text[MAX_LINE_LENGTH];
    snprintf(text, sizeof(text), "OK seq=%ld fw=%s", seq, FIRMWARE_ID);
    finishCommand(seq, text);
    return true;
  }
  if (seq == activeSeq) {           // repeat of the running command
    sendAck();
    return true;
  }
  if (seq == lastSeq) {             // repeat of a finished one
    sendFramed(lastReply);
    return true;
  }

  switch (command) {
    case 'C': commandConfig(seq, fields); break;
    case 'H': commandHome(seq, fields); break;
    case 'M': commandMove(seq, fields); break;
    case 'X':
      stopMotion();
      sendDone(seq);
      break;
  }
  return true;
}

// ---------- stream frames ----------

// Accepts "d", "dd", "ddd", each with an optional leading "-" and an optional ".d";
// range lo..hi.
static bool parseAngle(const char *s, int len, float &result, int lo, int hi) {
  bool negative = len > 0 && s[0] == '-';
  int first = negative ? 1 : 0;
  int i = first;
  int whole = 0;
  while (i < len && s[i] >= '0' && s[i] <= '9') {
    if (i - first == 3) return false;
    whole = whole * 10 + (s[i] - '0');
    i++;
  }
  if (i == first) return false;

  int tenths = 0;
  if (i < len) {
    if (s[i] != '.' || i + 2 != len || s[i + 1] < '0' || s[i + 1] > '9') return false;
    tenths = s[i + 1] - '0';
  }
  int value = whole * 10 + tenths;
  if (negative) value = -value;
  if (value < lo * 10 || value > hi * 10) return false;
  result = value / 10.0f;
  return true;
}

// Checks the whole frame before touching any axis.
static bool processLine(char *line, int len) {
  if (line[0] >= 'A' && line[0] <= 'Z') return processCommand(line, len);

  int payloadLen = len;
  int commas = 0;
  for (int i = 0; i < len; i++) commas += (line[i] == ',');

  if (commas == AXIS_COUNT) {
    if (len < 3 || line[len - 3] != ',') return false;
    int hi = hexDigit(line[len - 2]);
    int lo = hexDigit(line[len - 1]);
    if (hi < 0 || lo < 0) return false;
    payloadLen = len - 3;
    if (crc8(line, payloadLen) != (uint8_t)((hi << 4) | lo)) return false;
  } else if (REQUIRE_CRC || commas != AXIS_COUNT - 1) {
    return false;
  }

  float values[AXIS_COUNT];
  bool present[AXIS_COUNT];
  int start = 0;
  for (int axis = 0; axis < AXIS_COUNT; axis++) {
    int end = start;
    while (end < payloadLen && line[end] != ',') end++;
    present[axis] = end > start;
    int lo = (axis == BASE) ? BASE_ANGLE_MIN : ANGLE_LIMIT_MIN;
    int hi = (axis == BASE) ? BASE_ANGLE_MAX : ANGLE_LIMIT_MAX;
    if (present[axis] && !parseAngle(line + start, end - start, values[axis], lo, hi)) return false;
    start = end + 1;
  }

  // The toolkit has gone back to streaming, or released the servos.
  stopMotion();
  homed = false;

  for (int axis = 0; axis < AXIS_COUNT; axis++) {
    if (present[axis]) {
      acceptTarget(axis, values[axis]);
    } else if (EMPTY_MEANS_NO_SIGNAL) {
      releaseServo(axis);
      forgetAxis(axis);
    }
  }
  return true;
}

static void readLink(Stream &port, LineIn &in, unsigned long now) {
  while (port.available()) {
    char c = port.read();
    in.lastChar = now;
    if (c == '\n' || c == '\r') {
      if (in.overflow) {
        countBad++;
      } else if (in.len > 0) {
        if (processLine(in.buf, in.len)) countRx++;
        else countBad++;
      }
      in.len = 0;
      in.overflow = false;
    } else if (in.len < MAX_LINE_LENGTH) {
      in.buf[in.len++] = c;
    } else {
      in.overflow = true;
    }
  }

  // Half a line is not a command: "90,9" could be the start of "90,90,...".
  if ((in.len > 0 || in.overflow) && now - in.lastChar >= LINE_TIMEOUT_MS) {
    countBad++;
    in.len = 0;
    in.overflow = false;
  }
}

static void readSerial(unsigned long now) {
  readLink(Serial, usbIn, now);
  readLink(Serial2, link2In, now);
}

// ---------- setup / loop ----------

void setup() {
  Serial.setTxBufferSize(256);   // reports must queue, not stall the control loop
  Serial.begin(SERIAL_BAUD);
  Serial2.setTxBufferSize(256);
  Serial2.begin(SERIAL_BAUD, SERIAL_8N1, LINK2_RX_PIN, LINK2_TX_PIN);
  Out.print("BOOT reason=");
  Out.println(resetReasonName());

  // Base driver off before anything else.
  pinMode(BASE_EN_PIN, OUTPUT);
  digitalWrite(BASE_EN_PIN, HIGH);

  stepperEngine.init();
  baseStepper = stepperEngine.stepperConnectToPin(BASE_STEP_PIN);
  if (baseStepper) {
    baseStepper->setDirectionPin(BASE_DIR_PIN, !BASE_INVERT_DIR);
    baseStepper->setEnablePin(BASE_EN_PIN, true);   // LOW enables
    baseStepper->setAutoEnable(false);
    baseStepper->disableOutputs();
    baseStepper->setSpeedInHz((uint32_t)lroundf(BASE_FOLLOW_SPEED_FACTOR * MAX_SPEED_DEG_PER_SEC * BASE_STEPS_PER_DEG));
    baseStepper->setAcceleration((int32_t)lroundf(BASE_ACCEL_DEG_PER_SEC2 * BASE_STEPS_PER_DEG));
    baseStepper->setCurrentPosition(0);           // = BASE_POWERUP_ANGLE
  } else {
    Out.println("ERROR base stepper: could not claim BASE_STEP_PIN, base will not move");
  }

  for (int ch = 0; ch < PCA_CHANNELS; ch++) {
    expectedTicks[ch] = TICKS_FULL_OFF;   // all outputs silent
    readbackTicks[ch] = TICKS_FULL_OFF;
  }
  for (int i = 0; i < AXIS_COUNT; i++) {
    currentAngle[i] = 90.0f;
    targetAngle[i] = 90.0f;
    smoothAngle[i] = 90.0f;
  }
  currentAngle[BASE] = BASE_POWERUP_ANGLE;
  targetAngle[BASE] = BASE_POWERUP_ANGLE;
  smoothAngle[BASE] = BASE_POWERUP_ANGLE;

  // PCA9685. If it isn't answering yet, checkHealth() configures it once it does.
  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(I2C_HZ);
  Wire.setTimeOut(I2C_TIMEOUT_MS);
  pcaConfigure();
  delay(10);
  pcaWriteAllChannels();

  Out.println("Ready (ESP32+PCA9685+TMC2208, stream + two-way). Stream format: Gripper,WristYaw,WristPitch,ArmB,ArmA,Base,CRC8");
  Out.println("Arm A -> PCA 1, mirrored on PCA 2 | Base -> TMC2208 stepper");
  Out.print("Base: ");
  Out.print(BASE_STEPS_PER_DEG, 3);
  Out.print(" steps/deg, step count 0 = ");
  Out.print(BASE_POWERUP_ANGLE, 1);
  Out.println(" deg");
  Out.print("Speed Control: stream per axis with acceleration limit; two-way ");
  Out.print(MAX_SPEED_DEG_PER_SEC);
  Out.println(" deg/sec");
}

void loop() {
  unsigned long now = millis();

  readSerial(now);
  serviceAttachQueue(now);
  serviceBaseDisable();
  serviceMotion(now);
  updateServoPositions(now);

  if (now - lastVerifyMs >= VERIFY_PERIOD_MS) {
    lastVerifyMs = now;
    verifyNextChannel();
  }
  if (now - lastHealthMs >= HEALTH_PERIOD_MS) {
    lastHealthMs = now;
    checkHealth();
  }
  if (consecutiveI2cErrors >= I2C_ERRORS_BEFORE_RECOVERY &&
      now - lastRecoveryMs >= I2C_RECOVERY_PERIOD_MS) {
    lastRecoveryMs = now;
    recoverI2cBus();
  }
  if (now - lastStatMs >= STAT_PERIOD_MS) {
    lastStatMs = now;
    printStat();
  }
}
