/*
 * File: Navigation.c
 *
 * Finds the tape perimeter from anywhere, then follows it, CLOCKWISE (driving forward) until a
 * front bumper hit, then COUNTERCLOCKWISE (driving backward) until a back bumper hit, and so on.
 * TopHSM hands every event here. The serial log prints S,<ms>,CT,<state> on every state change.
 *
 * TRAVEL FRAME. All of the line-following code is written for a robot driving forward. Driving
 * backward, it sees a "travel frame" robot whose front is the real back, with left and right
 * swapped (TravelMask). Wheel commands are flipped back in ApplyTurn and the turn helpers.
 * The corner sensor is CR going clockwise and the real BR (travel FL) going counterclockwise.
 *
 *   Wait          3 s after reset to set the robot down (skipped after a brownout)
 *   Search        straight ahead (backward when reversed), kick 80 then SEARCH_SPEED, no
 *                 steering. FC and BC both on a line: follow it. Corner sensor on: Find_slow.
 *   Find_slow     slow to BASE_SPEED for CORNER_SLOW_MS
 *   Find_swing    swing about the right wheel until FC and BC are both on the tape (they must
 *                 have been "not both on" first), then Align. Nothing after FIND_SWING_MAX_MS
 *                 (about 180 degrees): Search again.
 *   Kick -> Drive straight-line correction. The corner sensor coming on starts a corner turn.
 *                 All sensors off the tape: Search.
 *   Pre_swing     corner seen: BASE_SPEED, still steering, for CORNER_SLOW_MS
 *   Swing         90 degree swing about the right wheel: first SWING_REV_MS with the right wheel
 *                 turning against the travel direction, then braked. Ends when the lead center
 *                 sensor is back on the tape (not before half the swing time) or after the swing
 *                 time (SWING_MS, REV_SWING_MS), then SWING_EXTRA_MS (REV_SWING_EXTRA_MS) more.
 *   Align         (reversed: a short ALIGN_BOOST first) pivot in place until FC and BC line up,
 *                 then a lighter kick and Drive.
 *   Bump_stop     brake BUMP_STOP_MS after a bumper hit, then follow (or search) the other way.
 *                 A bump mid-swing waits until the swing ends.
 *
 * STRAIGHT LINE. The tape is 2" wide and the side sensors are 2" from the center, so
 * with the robot centered only FC and BC see tape:
 *
 *   row error   +2  center off, LEFT sensor on   (row is well right of the line)
 *               +1  center on,  LEFT sensor on   (row is a little right)
 *                0  center only                  (row centered)
 *               -1  center on,  RIGHT sensor on  (row is a little left)
 *               -2  center off, RIGHT sensor on  (row is well left)
 *               no sensor in the row: keep the last value
 *
 *   turn left by  KP * (front + back) / 2  +  KH * (front - back), ramped.
 *   Outer wheel +turn, inner wheel -turn/2. The lead center leaving the tape holds at least
 *   FC_OFF_MIN toward the field (with a backspin) until FC and BC are both back on.
 *   After a corner: the back row is ignored until BC sees tape (BLIND_MAX_MS at most), and for
 *   AFTER_TURN_MS that hold only starts if the front row has seen the line on the field side.
 *
 * CORNER GEOMETRY.
 *   Sensor positions (CAD, inches from the axle, x right, y forward):
 *     FC (0, 4.4)  FL (-2, 2.4)  FR (2, 2.4)  BL (-2, -2.4)  BR (2, -2.4)  BC (0, -4.4)
 *     CR (3.7, 3.8)  front-right corner sensor, W-3 (Robot.h)
 *   The wheels are HALF_TRACK_IN to each side of the axle center.
 *
 *   When CR first sees the new line (its near edge), the axle is CR_AHEAD_IN + 1 = 4.8"
 *   short of the new line's centerline. A 90 degree swing about the right wheel moves
 *   the axle center HALF_TRACK_IN forward and HALF_TRACK_IN to the right, ending
 *   heading along the new line. So the swing starts after 4.8 - HALF_TRACK_IN more of
 *   travel (about 0.3"), and the axle lands on the new line.
 */

#include "ES_Configure.h"
#include "ES_Framework.h"
#include "BOARD.h"
#include "LED.h"
#include "Robot.h"
#include "TapeService.h"
#include "TestHarness.h"
#include "Navigation.h"
#include <stdio.h>

/* ---- Straight-line tuning (both directions) ---- */
#define ST_SPEED    75          // straight-driving speed (not in a corner turn)
#define ST_KP       8           // points per unit of sideways offset
#define ST_KH       6           // points per unit of angle
#define ST_MAX      16          // biggest correction toward the field, in points
#define ST_MAX_LEFT 11          // biggest correction away from the field (forward: left): 16 overshot, 12 too weak
#define FC_OFF_MIN  8           // lead center off the tape: at least this much correction toward the field, no ramp
#define ST_RAMP     1          // the correction moves toward its target by this many points...
#define RAMP_MS     20          // ...every this many ms (16 points takes about 320 ms)
#define ST_FADE     4           // ...and fades back toward 0 this many per RAMP_MS
#define INNER_MIN   45          // the inner wheel never drops below this (below ~45 it stalls)
#define LEFT_CORR_TRIM_X10  (LEFT_TRIM * 10 + 25)  // left trim while steering left: +2.5% (107.5)
#define LEFT_RCORR_TRIM_X10 (LEFT_TRIM * 10 + 15)  // left trim while steering right: +1.5% (106.5)
#define RIGHT_CORR_TRIM_X10 (RIGHT_TRIM_X10)   // right trim while steering left: +0.5% (101.0)
#define RIGHT_RCORR_TRIM_X10 (RIGHT_TRIM_X10 - 5)  // right trim while steering right: -0.5% (100.0)
#define CORR_BACKSPIN     4    // steering right: right wheel spins BACKWARD at this power... (v7: 4; v6 5, v5 2, v3 8, was 10)
#define CORR_BACKSPIN_MS  250  // ...for this long at the start of each right correction
#define KICK_SPEED  80          // startup kick
#define CORNER_KICK_SPEED 75    // kick after a corner: a bit lighter than KICK_SPEED
#define KICK_MS     150

/* ---- Corner swing tuning [TUNE] ---- */
#define CR_AHEAD_IN     3.8     // CR in front of the axle (CAD; measure in Onshape)
// Axle center to the middle of a wheel (half the wheel spacing). MEASURE IT: center of
// the left tire to center of the right tire, divided by 2.
#define HALF_TRACK_IN   4.5
// Straight travel after CR sees tape, before the swing starts (4.8" - HALF_TRACK_IN).
// Robot ends the turn RIGHT of the new line (swung too late): lower it.
// LEFT of the new line / turns before reaching it: raise it.
#define SWING_DELAY_IN  (CR_AHEAD_IN + TAPE_W_IN / 2 - HALF_TRACK_IN)
// Corner seen (and CR hit while searching): slow to BASE_SPEED this long, then swing (about 36 ms)
#define CORNER_SLOW_MS  ((uint32_t) (SWING_DELAY_IN * MS_PER_INCH_BASE))
#define SWING_SPEED     60      // left wheel power during the swing (the right wheel is braked)
// How long the swing takes for 90 degrees. The left wheel travels a quarter circle of
// radius 2 x HALF_TRACK_IN (about 14"); at SWING_SPEED that's about 1.45 s by the speed
// estimate. Turns too little: raise it. Too much: lower it.
#define SWING_MS        1450
// After the swing would end (FC back on tape, or SWING_MS), keep swinging this much
// longer (right wheel still locked) so the robot lines up fully with the new line.
#define SWING_EXTRA_MS  400
#define REV_SWING_SPEED 70      // v11: CCW corner swing power (was SWING_SPEED 60; stalled loaded with balls)
// Reversed, the corner sensor is BR, 2.4" ahead of the axle in the travel direction instead of
// CR's 3.8": it sees the new line 1.4" later, already past the point where the swing should
// start. So no slow-down before a reverse swing. [TUNE]
#define REV_CORNER_SLOW_MS  0
// Reverse corner swing. The lead center (real BC) lands back on the new line at about 90 degrees
// (BR sees the corner late), where forward FC lands at about 75: so no extra swing after it.
// Over-turns: keep it 0. Short of the line afterwards: raise it in steps of 100. [TUNE]
#define REV_SWING_EXTRA_MS  0
// The same angle as SWING_MS at the faster reverse swing power (about 1240 ms)
#define REV_SWING_MS        ((uint32_t) SWING_MS * SWING_SPEED / REV_SWING_SPEED)
#define SWING_REV_MS    300     // right wheel runs BACKWARD this long at the start of the swing
#define BLIND_MAX_MS    1500    // back row ignored at most this long after a corner (until BC sees tape)
// After a corner, FC leaving the tape only forces a turn toward the field if the front row has
// actually seen the line on that side. Before, with the side unknown, it always turned toward
// the field, which drove the robot off the line when it came out of the turn on that side. [TUNE]
#define AFTER_TURN_MS   1000
// Following, every sensor off the tape this long (on top of each sensor's own off debounce)
// before the robot gives up on the line and searches. [TUNE]
#define LINE_LOST_MS    150

/* ---- Search for the perimeter (start anywhere) [TUNE] ---- */
#define SEARCH_SPEED        ST_SPEED    // straight while searching (75); starts with KICK_SPEED for KICK_MS
// After FC and BC are both on the tape, keep turning this much longer. 0 = stop turning right away.
// Robot leaves the turn pointing toward the OUTSIDE of the field (nose left of the line): raise
// it (try 150, the corner uses 400 after FC). Pointing into the field: keep it at 0.
#define FIND_EXTRA_MS       0
// No FC+BC by this time (about 180 degrees by the SWING_MS estimate): give up, drive straight
// again, and wait for CR to leave the tape and hit tape again.
#define FIND_SWING_MAX_MS   (2 * SWING_MS)
// Brownout restart: straight (no kick) this long so the tape readings settle, then FC and BC on
// the tape -> Drive; otherwise -> Search.
#define BROWNOUT_CHECK_MS   100
#define LED_SEARCH          0x02    // LED bank 3, LED2: driving straight, looking for CR
#define LED_FIND            0x04    // LED3: CR hit, turning until FC and BC line up
#define LED_FOLLOW          0x08    // LED4: following the perimeter

/* ---- Reverse after the bumper [TUNE] ---- */
// Version Z: reverse straights at the same speed as forward (CW) straights, ST_SPEED 75 (was 50).
#define REV_SPEED           ST_SPEED
// Version AH: the same kicks as forward: after a corner CORNER_KICK_SPEED (75); starting to
// reverse after the bump is like the start, KICK_SPEED (80).
#define REV_KICK_SPEED      CORNER_KICK_SPEED
#define BUMP_STOP_MS        250     // brake this long after the bump before reversing
// v4: reversing, it oversteered toward the outside of the field. Each correction back toward
// the field (travel-left: left wheel driving backward faster) now starts with the RIGHT wheel
// turning the other way (forward) at REV_BACKSPIN for REV_BACKSPIN_MS, and keeps doing it the
// whole time BC is off the tape on the outside. The same trick as the forward CORR_BACKSPIN.
// Still swings too far outside: raise REV_BACKSPIN (15) or REV_BACKSPIN_MS (350).
// Now snaps past the line toward the field: lower them (5 / 150).
#define REV_BACKSPIN     4          // right wheel power, forward, not lifted to MIN_DUTY (v7: 4; v6 5, v5 2, was 10)
#define REV_BACKSPIN_MS  250
// Motor trims while reversing, tenths of a percent (1000 = 100 %). They start at the forward
// trims. Reversing straight it keeps curving the same way even when centered:
//   backs off toward the field side (body right): left wheel is faster -> raise REV_RIGHT_TRIM_X10
//   backs off toward the outside (body left): right wheel is faster    -> raise REV_LEFT_TRIM_X10
// in steps of 20 (2 %).
// Version X: the left motor is +3 % everywhere now (LEFT_TRIM 108 in Robot.h), so reverse
// just uses LEFT_TRIM too.
#define REV_LEFT_TRIM_X10   (LEFT_TRIM * 10)
#define REV_RIGHT_TRIM_X10  (RIGHT_TRIM_X10)

#define KICK_TIMER   TOP_TIMER
#define RAMP_TIMER   FOLLOW_TIMER        // free in this test
#define CORNER_TIMER FIND_PERIM_TIMER    // free in this test

typedef enum {
    CT_WAIT,        // 3 s start delay
    CT_SEARCH,      // straight, no steering, only CR counts
    CT_FIND_SLOW,   // CR hit: 50 straight for CORNER_SLOW_MS
    CT_FIND_SWING,  // CW about the right wheel until FC and BC are both on the tape
    CT_FIND_EXTRA,  // FIND_EXTRA_MS more of the same turn (when FIND_EXTRA_MS > 0)
    CT_BROWNOUT_CHECK,  // brownout restart: straight BROWNOUT_CHECK_MS, then Drive or Search
    CT_KICK,
    CT_DRIVE,       // straight-line correction, watching the corner sensor
    CT_PRE_SWING,   // corner seen: slow down, still steering
    CT_SWING,       // swing about the right wheel: 90 degrees
    CT_SWING_EXTRA, // the same, SWING_EXTRA_MS longer
    CT_BUMP_STOP,   // braking after a bump
    CT_ALIGN,       // v6: after a turn: pivot in place until FC and BC are lined up, then kick
    CT_ALIGN_BOOST  // v9: CCW only: small boost forward before lining up
} CornerState;

// v9, CCW only: after the CCW corner turn, a small boost (real FORWARD) before lining up
// FC and BC. Wrong way: make ALIGN_BOOST_SPEED negative (then it backs up instead).
#define ALIGN_BOOST_SPEED  50   // power (40 is the stall limit)
#define ALIGN_BOOST_MS     200

// v6: after every turn (CW swing, CCW pivot, find swing) the robot pivots in place at
// ALIGN_SPEED until FC and BC are both on the line and parallel, then kicks off. It only
// pivots when the two rows say it is angled; ALIGN_MAX_MS is the safety limit.
#define ALIGN_SPEED   45        // pivot power (45 = PIVOT_SPEED; lower stalls)
#define REV_ALIGN_SPEED 55        // v11: CCW only, align pivot power after the corner (was 45; stalled)
#define ALIGN_MAX_MS  1200      // give up and kick anyway after this long

static CornerState state = CT_WAIT;
static int8_t lastFrontErr = 0;
static int8_t lastBackErr = 0;
static int16_t targetTurn = 0;      // what the sensors ask for (+ = turn left)
static int16_t turn = 0;            // what the motors get now; ramps toward targetTurn
static int16_t baseSpeed = ST_SPEED; // speed the correction steers around (KICK_SPEED during a kick)
static uint8_t recovering = FALSE;  // lead center left the tape: steering toward the field until FC and BC are back on
// Backspin at the start of each correction toward the field, kept per direction ([reversed])
static uint8_t backspinArmed[2] = { TRUE, TRUE };
static uint32_t backspinStart[2] = { 0, 0 };

static uint8_t backBlind = FALSE;   // just turned: ignore the back row until BC sees tape
static uint8_t afterTurn = FALSE;   // within AFTER_TURN_MS of a corner (from blindStart)
static uint32_t blindStart = 0;
static uint32_t swingStart = 0;
static uint8_t fcSeenOff = FALSE;   // during the swing: the lead center has been off tape at least once

static uint8_t reversed = FALSE;     // FALSE: forward, clockwise, CR corners. TRUE: backward, CCW, BR corners
static uint8_t bumpPending = FALSE;  // bumped mid-swing: switch direction when the swing ends
static uint8_t findArmed = FALSE;   // Find_swing: FC and BC have been "not both on" at least once
static uint8_t searchBump = FALSE;  // v10: the bump came while searching: after Bump_stop, search the other way
// Direction to take after Bump_stop. Front bumper -> TRUE (CCW, backward),
// back bumper -> FALSE (CW, forward). It can switch back and forth any number of times.
static uint8_t bumpToReversed = TRUE;
static uint8_t crArmed = TRUE;      // the corner sensor (CR fwd / BR rev) has been off: its next "on" counts
static int8_t alignDir = 0;         // v6: which way CT_ALIGN is pivoting

// LED bank 3 shows the phase, except after a brownout (all four stay lit then)
static void ShowPhase(uint8_t leds)
{
    if (!Robot_WasBrownout) {
        LED_SetBank(LED_BANK3, leds);
    }
}

static const char *stateName = "-";     // name of the current state, for the log snapshot

static void SetState(CornerState s, const char *name)
{
    state = s;
    stateName = name;
    Harness_LogState("CT", name);
}

// Log name for the current direction
static const char *Dir(const char *forward, const char *reverse)
{
    return reversed ? reverse : forward;
}

/* ================================ travel frame ================================ */

// The robot as the line-following code sees it. Reversing, the back row leads and
// left/right swap:
//   travel FL = real BR   travel FC = real BC   travel FR = real BL
//   travel BL = real FR   travel BC = real FC   travel BR = real FL   (CR trails: dropped)
// Forward: the mask unchanged.
static uint8_t TravelMask(uint8_t m)
{
    uint8_t t = 0;

    if (!reversed) {
        return m;
    }
    if (ON(m, BR_BIT)) t |= (1 << FL_BIT);
    if (ON(m, BC_BIT)) t |= (1 << FC_BIT);
    if (ON(m, BL_BIT)) t |= (1 << FR_BIT);
    if (ON(m, FR_BIT)) t |= (1 << BL_BIT);
    if (ON(m, FC_BIT)) t |= (1 << BC_BIT);
    if (ON(m, FL_BIT)) t |= (1 << BR_BIT);
    return t;
}

static void SetTrims(uint16_t left, uint16_t right)
{
    Robot_LeftTrimX10 = left;
    Robot_RightTrimX10 = right;
}

static void NormalTrims(void)
{
    SetTrims(LEFT_TRIM * 10, RIGHT_TRIM_X10);
}

// The corner sensor in the travel mask. Forward: CR. Reversed: real BR (travel FL).
static uint8_t CornerOn(uint8_t m)
{
    return reversed ? ON(m, FL_BIT) : ON(m, CR_BIT);
}

// The corner sensor just came on (it was off since the last trigger)
static uint8_t CornerTrigger(uint8_t m)
{
    if (!CornerOn(m)) {
        crArmed = TRUE;
        return FALSE;
    }
    if (crArmed) {
        crArmed = FALSE;
        return TRUE;
    }
    return FALSE;
}

/* ============================ straight-line logic ============================ */

// Where one row is relative to the line (table at the top)
static int8_t RowError(uint8_t left, uint8_t center, uint8_t right, int8_t last)
{
    if (left && !right) {
        return center ? 1 : 2;
    }
    if (right && !left) {
        return center ? -1 : -2;
    }
    if (center) {
        return 0;               // center only, or a crossing line under the row
    }
    return last;
}

// FC and BC both on the tape = sitting in line with a tape line
static uint8_t OnLine(uint8_t m)
{
    return ON(m, FC_BIT) && ON(m, BC_BIT);
}

// v3: only FC and BC see tape, the 4 side sensors are off: centered on the line and
// parallel to it (travel frame).
static uint8_t StraightOnLine(uint8_t m)
{
    return OnLine(m) && !ON(m, FL_BIT) && !ON(m, FR_BIT) && !ON(m, BL_BIT) && !ON(m, BR_BIT);
}

static void ResetSteering(int16_t speed)
{
    lastFrontErr = 0;
    lastBackErr = 0;
    recovering = FALSE;
    targetTurn = 0;
    turn = 0;
    baseSpeed = speed;
}

// New sensor reading (travel mask): work out the target correction (the ramp applies it)
static void UpdateTarget(uint8_t m)
{
    int8_t f = RowError(ON(m, FL_BIT), ON(m, FC_BIT), ON(m, FR_BIT), lastFrontErr);
    int8_t b = RowError(ON(m, BL_BIT), ON(m, BC_BIT), ON(m, BR_BIT), lastBackErr);
    int8_t toField = reversed ? 1 : -1;     // forward the field is to the right, reversed travel-left
    int16_t t;

    if (afterTurn && (ES_Timer_GetTime() - blindStart) >= AFTER_TURN_MS) {
        afterTurn = FALSE;
    }
    lastFrontErr = f;
    lastBackErr = b;                        // kept even when blind: the shot line-up uses it
    if (backBlind) {
        b = 0;                              // the back row may still see the old line: don't steer on it
    }
    if (StraightOnLine(m)) {
        // v6: only FC and BC see tape: fully lined up. Straight NOW (no fade past the line).
        targetTurn = 0;
        turn = 0;
        recovering = FALSE;
        return;
    }
    t = (ST_KP * (f + b)) / 2 + ST_KH * (f - b);
    // Corrections away from the field are capped lower (they overshot), toward the field higher.
    // Forward the field is to the right (-), reversed it is travel-left (+).
    if (t > (reversed ? ST_MAX : ST_MAX_LEFT)) {
        t = reversed ? ST_MAX : ST_MAX_LEFT;
    } else if (t < -(reversed ? ST_MAX_LEFT : ST_MAX)) {
        t = -(reversed ? ST_MAX_LEFT : ST_MAX);
    }
    // Lead center left the tape: steer toward the field. f == 0 here means the side is unknown
    // (no side sensor has seen the line since the kick): right after a corner, don't guess.
    if (!ON(m, FC_BIT) && ((f * toField > 0) || (f == 0 && !afterTurn))) {
        recovering = TRUE;
    }
    if (recovering && OnLine(m)) {
        recovering = FALSE;             // FC and BC are back on the tape: done
        turn = 0;                       // v6: stop the recovery turn now (no fade past the line)
    }
    if (recovering) {
        if (t * toField < FC_OFF_MIN) {
            t = toField * FC_OFF_MIN;   // hold a correction toward the field (with the backspin)
        }
        if (turn * toField < t * toField) {
            turn = t;                   // skip the ramp: right now
        }
    }
    targetTurn = t;
}

// The outer wheel speeds up by the full correction and the inner wheel slows by half of it,
// never below INNER_MIN. A correction toward the field (forward: right, reversed: travel-left)
// starts with the right wheel spinning against the travel direction, and keeps it up while
// recovering. Reversing, every command is flipped back to the real wheels.
static void ApplyTurn(void)
{
    int16_t mag = (turn >= 0) ? turn : -turn;
    int16_t outer = baseSpeed + mag;
    int16_t inner = baseSpeed - mag / 2;
    int8_t s = reversed ? -1 : 1;
    uint8_t toField = reversed ? (turn > 0) : (turn < 0);
    uint32_t spinMs = reversed ? REV_BACKSPIN_MS : CORR_BACKSPIN_MS;
    int8_t spin = reversed ? REV_BACKSPIN : CORR_BACKSPIN;

    if (inner < INNER_MIN) {
        inner = INNER_MIN;
    }
    if (reversed) {
        SetTrims(REV_LEFT_TRIM_X10, REV_RIGHT_TRIM_X10);
    } else if (turn > 0) {
        SetTrims(LEFT_CORR_TRIM_X10, RIGHT_CORR_TRIM_X10);     // left +2.5%, right +0.5% steering left
    } else if (turn < 0) {
        SetTrims(LEFT_RCORR_TRIM_X10, RIGHT_RCORR_TRIM_X10);   // left +1.5%, right -0.5% steering right
    }
    if (!toField) {
        backspinArmed[reversed] = TRUE;     // not steering toward the field: arm the next backspin
        Robot_SetMotors((int8_t) (s * inner), (int8_t) (s * outer));
    } else {
        if (backspinArmed[reversed]) {
            backspinArmed[reversed] = FALSE;    // a correction toward the field just started
            backspinStart[reversed] = ES_Timer_GetTime();
        }
        if (recovering || ((ES_Timer_GetTime() - backspinStart[reversed]) < spinMs)) {
            Robot_SetMotorsRightRaw((int8_t) (s * outer), (int8_t) (-s * spin));
        } else {
            Robot_SetMotors((int8_t) (s * outer), (int8_t) (s * inner));
        }
    }
    NormalTrims();
}

// Every RAMP_MS: move the correction one step toward the target. Building up is
// gentle (ST_RAMP); easing off toward straight is quicker (ST_FADE).
static void RampStep(void)
{
    int16_t step;

    if (turn < targetTurn) {
        step = (turn < 0) ? ST_FADE : ST_RAMP;
        turn += step;
        if (turn > targetTurn) {
            turn = targetTurn;
        }
    } else if (turn > targetTurn) {
        step = (turn > 0) ? ST_FADE : ST_RAMP;
        turn -= step;
        if (turn < targetTurn) {
            turn = targetTurn;
        }
    }
    ApplyTurn();
}

static void Kick(int16_t speed)
{
    ResetSteering(speed);
    crArmed = CornerOn(TravelMask(Tape_GetMask())) ? FALSE : TRUE;  // already on -> wait for off
    UpdateTarget(TravelMask(Tape_GetMask()));   // keep correcting FC/BC during the kick too
    ApplyTurn();
    RobotTimer_Start(KICK_TIMER, KICK_MS);
    RobotTimer_Start(RAMP_TIMER, RAMP_MS);
    SetState(CT_KICK, "Kick");
}

static void BackBlindCheck(uint8_t m)
{
    if (backBlind && (ON(m, BC_BIT) || (ES_Timer_GetTime() - blindStart) >= BLIND_MAX_MS)) {
        backBlind = FALSE;
        Harness_LogState("CT", "Back_row_on");
    }
}

/* ================================ corner swing ================================ */

// First SWING_REV_MS of a swing: the outer wheel drives along the travel direction and the
// right wheel turns against it
static void SwingStartMotors(int16_t speed)
{
    if (reversed) {
        SetTrims(REV_LEFT_TRIM_X10, REV_RIGHT_TRIM_X10);
        Robot_SetMotors((int8_t) -speed, (int8_t) speed);
        NormalTrims();
    } else {
        Robot_SetMotors((int8_t) speed, (int8_t) -speed);
    }
}

// The rest of a swing: right wheel braked, left wheel along the travel direction
static void SwingLockedMotors(int16_t speed)
{
    if (reversed) {
        Robot_SwingRightBackLeft(speed);
    } else {
        Robot_SwingRight(speed);
    }
}

static int16_t CornerSwingSpeed(void)
{
    return reversed ? REV_SWING_SPEED : SWING_SPEED;
}

static uint32_t CornerSlowMs(void)
{
    return reversed ? REV_CORNER_SLOW_MS : CORNER_SLOW_MS;
}

static uint32_t SwingMs(void)
{
    return reversed ? REV_SWING_MS : SWING_MS;
}

static uint32_t SwingExtraMs(void)
{
    return reversed ? REV_SWING_EXTRA_MS : SWING_EXTRA_MS;
}

static void BeginSwing(void)
{
    swingStart = ES_Timer_GetTime();
    fcSeenOff = !ON(TravelMask(Tape_GetMask()), FC_BIT);
    SwingStartMotors(CornerSwingSpeed());
    RobotTimer_Start(KICK_TIMER, SWING_REV_MS);  // then right wheel locked (SwingLockedMotors)
    RobotTimer_Start(CORNER_TIMER, SwingMs());
    SetState(CT_SWING, Dir("Swing_right", "Rev_swing"));
}

// The corner sensor fired while following: slow down CORNER_SLOW_MS (still steering), then swing
static void BeginCornerTurn(void)
{
    if (reversed) {
        Harness_LogState("CT", "Rev_BR_on");
    }
    if (CornerSlowMs() == 0) {
        BeginSwing();
        return;
    }
    baseSpeed = BASE_SPEED;             // corner approach at 50, not ST_SPEED
    ApplyTurn();
    RobotTimer_Start(CORNER_TIMER, CornerSlowMs());
    SetState(CT_PRE_SWING, Dir("Corner_CR_on", "Rev_corner_slow"));
}

static void EndSwing(const char *why);

// The swing reached its end (lead center back on, or the swing time): keep it going the extra time
static void SwingExtra(const char *why)
{
    Harness_LogState("CT", why);
    if (SwingExtraMs() == 0) {
        EndSwing(Dir("Swing_done", "Rev_swing_done"));
        return;
    }
    RobotTimer_Start(CORNER_TIMER, SwingExtraMs());
    SetState(CT_SWING_EXTRA, Dir("Swing_extra", "Rev_swing_extra"));
}

static void BeginBumpStop(void);
static void BeginAlign(void);

// End of a corner swing or of the find swing
static void EndSwing(const char *why)
{
    Robot_Stop();
    Harness_LogState("CT", why);
    if (bumpPending) {
        bumpPending = FALSE;
        BeginBumpStop();        // bumped mid-swing: switch direction now that we're on the new line
        return;
    }
    BeginAlign();               // v6: line FC and BC up before kicking off
}

// v6: angle of the robot to the line from the two rows (travel frame): + = pivot left
// (CCW), - = pivot right (CW), 0 = parallel or can't tell. A pivot turns the same way
// forward or reversed, so the travel frame needs no mirroring here.
static int8_t AlignDir(uint8_t m)
{
    int8_t f = RowError(ON(m, FL_BIT), ON(m, FC_BIT), ON(m, FR_BIT), 0);
    int8_t b = RowError(ON(m, BL_BIT), ON(m, BC_BIT), ON(m, BR_BIT), 0);
    int8_t a = f - b;

    return (a > 0) ? 1 : ((a < 0) ? -1 : 0);
}

// v6: lined up enough to drive: FC and BC both on and the rows agree (parallel)
static uint8_t Aligned(uint8_t m)
{
    return StraightOnLine(m) || (OnLine(m) && AlignDir(m) == 0);
}

// v6: done aligning (or nothing to fix): the lighter kick after a corner
static void EndAlign(const char *why)
{
    Robot_Stop();
    RobotTimer_Stop(CORNER_TIMER);
    Harness_LogState("CT", why);
    backBlind = TRUE;           // the back row may see the old line for a moment
    afterTurn = TRUE;
    blindStart = ES_Timer_GetTime();
    Kick(reversed ? REV_KICK_SPEED : CORNER_KICK_SPEED);
}

// v9: the pivot part of the alignment (after the CCW boost, or right away going CW)
static void StartAlignPivot(void)
{
    uint8_t m = TravelMask(Tape_GetMask());

    alignDir = AlignDir(m);
    if (Aligned(m) || alignDir == 0) {
        EndAlign(Aligned(m) ? "Align_ok" : "Align_unknown");   // lined up, or can't tell which way
        return;
    }
    if (alignDir > 0) {
        Robot_PivotLeft(reversed ? REV_ALIGN_SPEED : ALIGN_SPEED);
    } else {
        Robot_PivotRight(reversed ? REV_ALIGN_SPEED : ALIGN_SPEED);
    }
    RobotTimer_Start(CORNER_TIMER, ALIGN_MAX_MS);
    SetState(CT_ALIGN, (alignDir > 0) ? "Align_pivot_left" : "Align_pivot_right");
}

// v9: after a turn. CCW only: a small boost (ALIGN_BOOST_SPEED for ALIGN_BOOST_MS) first,
// then line FC and BC up. CW: line up right away.
static void BeginAlign(void)
{
    if (!reversed) {
        StartAlignPivot();
        return;
    }
    Robot_SetMotors(ALIGN_BOOST_SPEED, ALIGN_BOOST_SPEED);
    RobotTimer_Start(CORNER_TIMER, ALIGN_BOOST_MS);
    SetState(CT_ALIGN_BOOST, "Align_boost");
}

/* ===================== search for the perimeter (start anywhere) ===================== */

static void BeginFindSlow(void);

// v2: FC and BC lined up on a line while searching: follow it. Drive turns the corner when
// the corner sensor sees tape, then keeps following.
static void FollowFoundLine(void)
{
    RobotTimer_Stop(CORNER_TIMER);
    ShowPhase(LED_FOLLOW);
    Harness_LogState("CT", "Search_FC_BC_on_follow");
    Kick(KICK_SPEED);                   // kick 80 -> Drive 75 with steering
}

// Straight ahead, no steering, until the corner sensor sees tape. fromStop: kick first.
// armed: a corner sensor that is already on the tape counts right away (start); otherwise it
// must leave the tape first.
static void BeginSearch(uint8_t fromStop, const char *name, uint8_t armed)
{
    uint8_t crOn = CornerOn(TravelMask(Tape_GetMask()));    // CR forward, BR reversed

    ResetSteering(fromStop ? KICK_SPEED : SEARCH_SPEED);
    ApplyTurn();                        // turn 0: both wheels at baseSpeed, normal trims
    if (fromStop) {
        RobotTimer_Start(KICK_TIMER, KICK_MS);
    } else {
        RobotTimer_Stop(KICK_TIMER);
    }
    RobotTimer_Stop(CORNER_TIMER);
    crArmed = (armed || !crOn) ? TRUE : FALSE;
    ShowPhase(LED_SEARCH);
    SetState(CT_SEARCH, name);
    if (armed && crOn) {
        BeginFindSlow();                // CR is already on tape: that is the hit
    } else if (OnLine(TravelMask(Tape_GetMask()))) {
        FollowFoundLine();              // FC and BC already on a line: follow it until CR
    }
}

static void BeginFindSwing(void);

// CR hit: slow to 50, straight, CORNER_SLOW_MS (like Pre_swing, without steering)
static void BeginFindSlow(void)
{
    RobotTimer_Stop(KICK_TIMER);
    ShowPhase(LED_FIND);
    if (CornerSlowMs() == 0) {
        Harness_LogState("CT", "Search_CR_on");
        BeginFindSwing();
        return;
    }
    ResetSteering(BASE_SPEED);
    ApplyTurn();
    RobotTimer_Start(CORNER_TIMER, CornerSlowMs());
    SetState(CT_FIND_SLOW, "Search_CR_on");
}

// Swing about the right wheel (the corner swing motors and speed) until FC and BC are both on
// the tape
static void BeginFindSwing(void)
{
    findArmed = OnLine(Tape_GetMask()) ? FALSE : TRUE;
    SwingStartMotors(CornerSwingSpeed());
    RobotTimer_Start(KICK_TIMER, SWING_REV_MS);    // then right wheel locked (SwingLockedMotors)
    RobotTimer_Start(CORNER_TIMER, FIND_SWING_MAX_MS);
    SetState(CT_FIND_SWING, "Find_swing_right");
}

// FC and BC are both on the tape: lined up. Hand over to the follow.
static void FindAligned(void)
{
    RobotTimer_Stop(CORNER_TIMER);
    ShowPhase(LED_FOLLOW);
    Harness_LogState("CT", "Find_FC_BC_on");
    if (FIND_EXTRA_MS == 0) {
        RobotTimer_Stop(KICK_TIMER);
        EndSwing("Find_done");          // brake, align, kick 75, Drive
        return;
    }
    RobotTimer_Start(CORNER_TIMER, FIND_EXTRA_MS);
    SetState(CT_FIND_EXTRA, "Find_extra");
}

/* ================================== bumpers ================================== */

static void BeginBumpStop(void)
{
    Robot_Stop();
    RobotTimer_Stop(CORNER_TIMER);
    RobotTimer_Start(KICK_TIMER, BUMP_STOP_MS);
    SetState(CT_BUMP_STOP, "Bumped");
}

// Front bumper while going CW (forward): brake, then CCW (backward). Back bumper while going
// CCW: brake, then CW. A bumper on the trailing side is ignored.
static void HandleBump(uint8_t back)
{
    if ((reversed != back) || state == CT_BUMP_STOP) {
        Harness_LogState("CT", back ? "Back_bump_ignored" : "Bump_ignored");
        return;
    }
    switch (state) {
    case CT_KICK:
    case CT_DRIVE:
    case CT_PRE_SWING:
    case CT_ALIGN:
    case CT_ALIGN_BOOST:
        BeginBumpStop();
        break;
    case CT_SWING:
    case CT_SWING_EXTRA:
        bumpPending = TRUE;             // finish the swing first; EndSwing switches
        Harness_LogState("CT", back ? "Back_bump_pending" : "Bump_pending");
        break;
    case CT_SEARCH:
    case CT_FIND_SLOW:
    case CT_FIND_SWING:
    case CT_FIND_EXTRA:
    case CT_BROWNOUT_CHECK:
        searchBump = TRUE;              // v10: not on the perimeter yet: search the other way
        RobotTimer_Stop(KICK_TIMER);
        BeginBumpStop();
        break;
    default:
        return;                         // Wait: not driving yet, ignore
    }
    bumpToReversed = !back;
}

/* ================================= top level ================================= */

ES_Event RunNavigation(ES_Event ThisEvent)
{
    uint8_t m;
    uint8_t raw;

    if ((ThisEvent.EventType == ES_INIT) && Robot_WasBrownout) {
        // The supply dipped and reset the board mid-run: drive again right away,
        // no wait, no kick (its current spike may be what dipped it).
        // All four LEDs of bank 3 light up and stay lit: "the board reset from a brownout".
        // No tape reading exists yet, so drive straight BROWNOUT_CHECK_MS first,
        // then FC and BC on -> Drive, otherwise -> Search.
        LED_SetBank(LED_BANK3, 0x0F);
        ResetSteering(SEARCH_SPEED);
        ApplyTurn();
        RobotTimer_Start(KICK_TIMER, BROWNOUT_CHECK_MS);
        SetState(CT_BROWNOUT_CHECK, "Brownout_check");
        ThisEvent.EventType = ES_NO_EVENT;
        return ThisEvent;
    }
    if (ThisEvent.EventType == ES_INIT) {
        Robot_Stop();
        SetState(CT_WAIT, "Wait");
        RobotTimer_Start(KICK_TIMER, START_DELAY_MS);
        ThisEvent.EventType = ES_NO_EVENT;
        return ThisEvent;
    }

    // The ramp ticks the whole time; it only drives the motors while following the line
    if (RobotTimer_Expired(ThisEvent, RAMP_TIMER)) {
        if (state == CT_DRIVE || state == CT_KICK || state == CT_PRE_SWING) {
            RampStep();
        }
        RobotTimer_Start(RAMP_TIMER, RAMP_MS);
        ThisEvent.EventType = ES_NO_EVENT;
        return ThisEvent;
    }

    if (ThisEvent.EventType == FRONT_BUMPED || ThisEvent.EventType == BACK_BUMPED) {
        HandleBump(ThisEvent.EventType == BACK_BUMPED);
        ThisEvent.EventType = ES_NO_EVENT;
        return ThisEvent;
    }

    // Every tape mask goes through TravelMask (unchanged when driving forward)
    m = 0;
    raw = 0xFF;
    if (ThisEvent.EventType == TAPE_CHANGED) {
        raw = (uint8_t) ThisEvent.EventParam;  // 0 = all white (no sensor, CR included, on tape)
        m = TravelMask(raw);
    }

    switch (state) {
    case CT_WAIT:
        if (RobotTimer_Expired(ThisEvent, KICK_TIMER)) {
            BeginSearch(TRUE, "Search_from_start", TRUE);   // straight until CR, sensors on or off
        }
        break;

    /* ---------------- search for the perimeter ---------------- */

    case CT_SEARCH:
        if (RobotTimer_Expired(ThisEvent, KICK_TIMER)) {
            baseSpeed = SEARCH_SPEED;           // start kick over: cruise straight
            ApplyTurn();
        } else if (ThisEvent.EventType == TAPE_CHANGED) {
            if (CornerTrigger(m)) {
                BeginFindSlow();                // corner sensor hit: a line
            } else if (OnLine(m)) {
                FollowFoundLine();              // v2: FC and BC in line: follow it until CR
            }
            // the side sensors are ignored here
        }
        break;

    case CT_FIND_SLOW:
        if (RobotTimer_Expired(ThisEvent, CORNER_TIMER)) {
            BeginFindSwing();
        }
        break;

    case CT_FIND_SWING:
        if (RobotTimer_Expired(ThisEvent, KICK_TIMER)) {
            SwingLockedMotors(CornerSwingSpeed());  // first part done: right wheel locked
        } else if (ThisEvent.EventType == TAPE_CHANGED) {
            if (!OnLine(m)) {
                findArmed = TRUE;               // not both on: the next "both on" is the new line
            } else if (findArmed) {
                FindAligned();                  // FC and BC both on the tape: lined up
            }
        } else if (RobotTimer_Expired(ThisEvent, CORNER_TIMER)) {
            Robot_Stop();                       // ~180 deg and never lined up: search again
            BeginSearch(TRUE, "Find_no_FC_BC_search", FALSE);
        }
        break;

    case CT_FIND_EXTRA:
        if (RobotTimer_Expired(ThisEvent, KICK_TIMER)) {
            SwingLockedMotors(CornerSwingSpeed());
        } else if (RobotTimer_Expired(ThisEvent, CORNER_TIMER)) {
            RobotTimer_Stop(KICK_TIMER);
            EndSwing("Find_done");              // brake, align, kick 75, Drive
        }
        break;

    case CT_BROWNOUT_CHECK:
        if (RobotTimer_Expired(ThisEvent, KICK_TIMER)) {
            m = TravelMask(Tape_GetMask());     // reversed is FALSE after a reset: forward
            if (OnLine(m)) {
                ShowPhase(LED_FOLLOW);
                SetState(CT_DRIVE, "Drive_after_brownout");
                UpdateTarget(m);
                ApplyTurn();
                RobotTimer_Start(RAMP_TIMER, RAMP_MS);
            } else {
                BeginSearch(FALSE, "Search_after_brownout", TRUE);
            }
        }
        break;

    /* ---------------- following, both directions (m = travel mask) ---------------- */

    case CT_KICK:
        if (ThisEvent.EventType == TAPE_CHANGED) {
            BackBlindCheck(m);
            if (CornerTrigger(m)) {
                BeginCornerTurn();
                break;
            }
            UpdateTarget(m);                    // correcting during the kick
        } else if (RobotTimer_Expired(ThisEvent, KICK_TIMER)) {
            baseSpeed = reversed ? REV_SPEED : ST_SPEED;
            SetState(CT_DRIVE, backBlind ? "Drive_back_blind" : "Drive");
            UpdateTarget(TravelMask(Tape_GetMask()));
            RampStep();
            RobotTimer_Start(RAMP_TIMER, RAMP_MS);
        }
        break;

    case CT_DRIVE:
        if (ThisEvent.EventType == TAPE_CHANGED) {
            BackBlindCheck(m);
            if (raw == 0) {
                // all white: keep the steering as it is for LINE_LOST_MS (a dropout of every
                // sensor at once is often a loose shared wire), then give up on the line
                if (!RobotTimer_Running(CORNER_TIMER)) {
                    RobotTimer_Start(CORNER_TIMER, LINE_LOST_MS);
                    Harness_LogState("CT", "All_white_wait");
                }
                break;
            }
            if (RobotTimer_Running(CORNER_TIMER)) {
                RobotTimer_Stop(CORNER_TIMER);  // a sensor is back: still on the line
                Harness_LogState("CT", "Line_back");
            }
            if (CornerTrigger(m)) {
                BeginCornerTurn();
            } else {
                UpdateTarget(m);
            }
        } else if (RobotTimer_Expired(ThisEvent, CORNER_TIMER)) {
            // all white for LINE_LOST_MS: straight (backward if reversed) until the corner sensor hits
            BeginSearch(FALSE, Dir("All_white_straight", "All_white_straight_back"), TRUE);
        }
        break;

    case CT_PRE_SWING:
        if (ThisEvent.EventType == TAPE_CHANGED) {
            UpdateTarget(m);                    // correcting until the swing
        } else if (RobotTimer_Expired(ThisEvent, CORNER_TIMER)) {
            BeginSwing();
        }
        break;

    case CT_SWING:
        if (RobotTimer_Expired(ThisEvent, KICK_TIMER)) {
            SwingLockedMotors(CornerSwingSpeed());  // first part done: right wheel locked
        } else if (ThisEvent.EventType == TAPE_CHANGED) {
            if (!ON(m, FC_BIT)) {
                fcSeenOff = TRUE;
            } else if (fcSeenOff && (ES_Timer_GetTime() - swingStart) >= SwingMs() / 2) {
                RobotTimer_Stop(CORNER_TIMER);
                SwingExtra(Dir("Swing_FC_on", "Rev_swing_BC_on"));  // lead center back on: on the new line
            }
        } else if (RobotTimer_Expired(ThisEvent, CORNER_TIMER)) {
            SwingExtra(Dir("Swing_time", "Rev_swing_time"));        // swing time: about 90 degrees
        }
        break;

    case CT_SWING_EXTRA:
        if (RobotTimer_Expired(ThisEvent, KICK_TIMER)) {
            SwingLockedMotors(CornerSwingSpeed());
        } else if (RobotTimer_Expired(ThisEvent, CORNER_TIMER)) {
            EndSwing(Dir("Swing_done", "Rev_swing_done"));          // lined up: kick and follow
        }
        break;

    case CT_BUMP_STOP:
        if (RobotTimer_Expired(ThisEvent, KICK_TIMER)) {
            bumpPending = FALSE;
            backBlind = FALSE;
            afterTurn = FALSE;
            reversed = bumpToReversed;
            bumpToReversed = TRUE;              // after a back bump, the next bump stop goes CCW
            Harness_LogState("CT", Dir("Forward_CW", "Reverse_CCW"));
            if (!reversed) {
                fcSeenOff = FALSE;
            }
            if (searchBump) {
                // v10: bumped while searching: keep searching, the other way
                searchBump = FALSE;
                BeginSearch(TRUE, Dir("Bump_search_CW", "Bump_search_CCW"), TRUE);
                break;
            }
            Kick(KICK_SPEED);                   // version AH: like the start, 80
        }
        break;

    case CT_ALIGN:
        // v6: pivoting in place after a turn until FC and BC are lined up
        if (ThisEvent.EventType == TAPE_CHANGED) {
            if (Aligned(m)) {
                EndAlign("Align_done");
            } else if (AlignDir(m) == -alignDir) {
                EndAlign("Align_passed");           // went past straight: stop here
            }
        } else if (RobotTimer_Expired(ThisEvent, CORNER_TIMER)) {
            EndAlign("Align_timeout");
        }
        break;

    case CT_ALIGN_BOOST:
        // v9: CCW only: boost done, now line FC and BC up
        if (RobotTimer_Expired(ThisEvent, CORNER_TIMER)) {
            Robot_Stop();
            StartAlignPivot();
        }
        break;

    default:
        break;
    }

    ThisEvent.EventType = ES_NO_EVENT;
    return ThisEvent;
}

/* ============================ shooter pause (2026-11-19) ============================
 * The tower tape sensor (Z-11) can stop the robot in the middle of anything (TopHSM.c,
 * Shooter.c). Navigation_Pause freezes this state machine: its three timers keep the time
 * they had left and the motor command is saved. Navigation_Resume puts it all back, so a
 * kick, corner swing, alignment or reverse turn carries on exactly where it was stopped,
 * CW or CCW. */

static uint32_t pauseStart = 0;

// Following a straight, either direction: not starting, searching, cornering, lining up, or
// waiting out an all-white moment
uint8_t Navigation_OnStraight(void)
{
    return (state == CT_DRIVE) && !RobotTimer_Running(CORNER_TIMER);
}

void Navigation_Pause(void)
{
    pauseStart = ES_Timer_GetTime();
    Robot_SaveMotors();
    RobotTimer_Pause(KICK_TIMER);
    RobotTimer_Pause(CORNER_TIMER);
    RobotTimer_Pause(RAMP_TIMER);
    Harness_LogState("CT", "Paused_for_shooter");
}

void Navigation_Resume(void)
{
    uint32_t paused = ES_Timer_GetTime() - pauseStart;
    uint32_t sinceCorner = pauseStart - blindStart;
    uint8_t wasAfterCorner = (backBlind && sinceCorner < BLIND_MAX_MS)
            || (afterTurn && sinceCorner < AFTER_TURN_MS);

    // The robot sat still and may have been moved for the shot: the corner it just turned no
    // longer matters, so the after-corner steering rules end here
    backBlind = FALSE;
    afterTurn = FALSE;
    // every "time since ..." this machine measures skips the pause
    blindStart += paused;
    swingStart += paused;
    backspinStart[0] += paused;
    backspinStart[1] += paused;
    Robot_RestoreMotors();
    RobotTimer_Resume(KICK_TIMER);
    RobotTimer_Resume(CORNER_TIMER);
    RobotTimer_Resume(RAMP_TIMER);
    Harness_LogState("CT", "Resumed_after_shooter");
    if (wasAfterCorner && (state == CT_KICK || state == CT_DRIVE || state == CT_PRE_SWING)) {
        // The saved steering was worked out under the after-corner rules: redo it from the
        // sensors now, with the normal rules
        UpdateTarget(TravelMask(Tape_GetMask()));
        ApplyTurn();
    }
}

/* ============================ v2: line up before the shot ============================
 * Tower triggered (follow already paused): pivot in place until FC and BC are both on the
 * line and parallel, then TopHSM fires the shot. Same check and pivot as the after-turn
 * alignment (AlignDir, ALIGN_SPEED), with its own direction so a paused CT_ALIGN isn't
 * disturbed. Works the same going CW or CCW (travel frame). */

static int8_t shotAlignDir = 0;

static void ShotPivot(void)
{
    if (shotAlignDir > 0) {
        Robot_PivotLeft(ALIGN_SPEED);       // tank turn: left wheel back, right forward
    } else {
        Robot_PivotRight(ALIGN_SPEED);      // tank turn: left wheel forward, right back
    }
    Harness_LogState("CT", (shotAlignDir > 0) ? "Shot_tank_left" : "Shot_tank_right");
}

// TRUE: already lined up (FC and BC on, all 4 side sensors off): shoot now. FALSE: tank turning.
// v3: always tank turns until lined up. Which way: the rows now, else the rows' last known
// errors from the follow, else left first (TopHSM sweeps back and forth).
uint8_t Navigation_ShotAlignStart(void)
{
    uint8_t m = TravelMask(Tape_GetMask());
    int8_t f, b;

    if (StraightOnLine(m)) {
        Harness_LogState("CT", "Shot_align_ok");
        return TRUE;
    }
    shotAlignDir = AlignDir(m);
    if (shotAlignDir == 0) {
        f = RowError(ON(m, FL_BIT), ON(m, FC_BIT), ON(m, FR_BIT), lastFrontErr);
        b = RowError(ON(m, BL_BIT), ON(m, BC_BIT), ON(m, BR_BIT), lastBackErr);
        shotAlignDir = (f - b > 0) ? 1 : ((f - b < 0) ? -1 : 1);
    }
    ShotPivot();
    return FALSE;
}

// New tape mask while tank turning. 1: lined up, stopped: shoot now. 2: went past straight,
// turning back the other way. 0: keep turning.
uint8_t Navigation_ShotAlignStep(uint8_t mask)
{
    uint8_t m = TravelMask(mask);

    if (StraightOnLine(m)) {
        Robot_Stop();
        Harness_LogState("CT", "Shot_align_done");
        return 1;
    }
    if (AlignDir(m) == -shotAlignDir) {
        shotAlignDir = -shotAlignDir;       // past straight: small turn back
        ShotPivot();
        return 2;
    }
    return 0;
}

// Sweep time ran out without lining up: tank turn the other way
void Navigation_ShotAlignFlip(void)
{
    shotAlignDir = -shotAlignDir;
    ShotPivot();
}

// v7: TRUE once the robot is going counterclockwise (reversed, after the bump)
uint8_t Navigation_Reversed(void)
{
    return reversed;
}

void Navigation_GetSnapshot(NavSnapshot *s)
{
    s->state = stateName;
    s->reversed = reversed;
    s->turn = turn;
    s->target = targetTurn;
    s->frontErr = lastFrontErr;
    s->backErr = lastBackErr;
    s->recovering = recovering;
    s->backBlind = backBlind;
    s->afterTurn = afterTurn;
}
