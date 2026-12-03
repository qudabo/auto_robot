/*
 * File: TopHSM.c
 *
 * Top-level service for the shooter build. Normally it hands every event (ES_INIT,
 * TAPE_CHANGED, timer timeouts, bumpers) to the perimeter follow in Navigation.c.
 *
 * TOWER (Z-11, EventCheckers.c): every TOWER_TAPE_SEEN is one shot. It is queued and fires as
 * soon as the robot is following a straight (Navigation_OnStraight) and nothing else is running,
 * so it never interrupts a corner, a search or another shot. The follow is paused
 * (Navigation_Pause: timers and motor command frozen); going CW the robot drives forward
 * PRE_SHOT_MS first, going CCW it shoots where it stopped. After the shot it stays stopped
 * POST_SHOT_WAIT_MS, then the follow resumes where it stopped and gets anything it missed: the
 * current tape mask (if it changed) and a bumper press (if there was one).
 *
 * BEACON (W6): once per run, after BEACON_HITS_NEEDED hits within BEACON_WINDOW_MS. Also waits
 * for a straight. Timed tank turn TURN180_MS to face into the field, SHOTS_PER_BEACON shots,
 * turn back, then small tank turns (sweeping wider each pass) until FC and BC line up on the
 * tape, then the follow resumes. Bumpers are ignored during the whole beacon run: the robot is
 * turning next to the dead robot, and a bump there is not an obstacle on the path.
 *
 * TEST MODE (SHOOT_TEST_TIMED in Robot.h): servo only (v5). The drive motors never run, the
 * flywheels stay off and the perimeter follow doesn't run at all. Braked from reset;
 * SHOOT_TEST_DELAY_MS (3 s) later the feed servo starts its cycle (Shooter.c ServoCycle_*):
 * slowly up, hold, slowly down, rest, forever. Z-11 is ignored.
 */

#include "ES_Configure.h"
#include "ES_Framework.h"
#include "BOARD.h"
#include "LED.h"
#include "TopHSM.h"
#include "Navigation.h"
#include "Shooter.h"
#include "TapeService.h"
#include "TestHarness.h"
#include "Robot.h"

static uint8_t MyPriority;
static uint8_t lastMaskToFollow = 0;    // last tape mask the follow was given
static uint8_t bumpHeld = FALSE;        // bumper pressed during a tower shot: hand it over after
static ES_EventTyp_t bumpHeldType = FRONT_BUMPED;  // which bumper (FRONT_ or BACK_BUMPED)

// Beacon line-up after the turn back: tank turns until FC and BC line up. First pass
// SHOT_SWEEP_MS one way, then each pass goes back through the start heading and SHOT_SWEEP_MS
// further than the last one (300, 900, 1500, ... ms), so it keeps widening until it finds the
// line. Gives up after SHOT_ALIGN_MAX_MS and follows anyway. [TUNE]
#define SHOT_ALIGN_MAX_MS  10000
#define SHOT_SWEEP_MS      300
#define SHOT_SWEEP_TIMER   SHOOT_TEST_TIMER  // timer 7 (the test mode uses it too)
static uint8_t shotAligning = FALSE;    // beacon line-up running
static uint8_t sweepPass = 0;           // line-up: passes so far

// After a tower shot (servo down, flywheels off) stay stopped this long, then follow again
#define POST_SHOT_WAIT_MS  2000
static uint8_t postShotWait = FALSE;
// Tower going CW: drive straight at PRE_SHOT_SPEED for PRE_SHOT_MS, then brake and shoot
#define PRE_SHOT_SPEED     50       // power, both wheels (40 is the stall limit)
#define PRE_SHOT_MS        150
static uint8_t preShotDrive = FALSE;
static uint8_t towerPending = 0;        // tower triggers waiting for their shot
// A flickering banner sensor gives several triggers at one tower: ignore a trigger during a
// tower shot (the robot sits on that banner), and within TOWER_REPEAT_MS of the last accepted
// one or of the follow resuming after a tower shot. Towers are much further apart. [TUNE]
#define TOWER_REPEAT_MS    1000
static uint32_t lastTowerTime = 0;
static uint8_t towerSeenOnce = FALSE;

// Beacon: timed tank turn TURN180_SPEED for TURN180_MS to face the inside of the field, then
// the other way round to turn back. Tape is ignored during the turns.
#define TURN180_SPEED       60              // power, each motor (opposite directions)
#define TURN180_MS          2050            // was 2200 (-0.15 s); 2500 before that. turn time (beacon_3x v5: 2.325 s; v26: 2.5 s; v22 was 2.15 s, v21 2 s). Too far / not far enough: change this
#define TURN180_FIRST_LEFT  1               // 1: first turn left (right wheel fwd, left back), back right. 0: opposite
static uint8_t beaconRun = FALSE;           // TRUE from the start of the beacon run until the follow resumes
static uint8_t turnPhase = 0;              // 0 none, 1 turning to face in, 2 turning back
#define SHOTS_PER_BEACON    3
static uint8_t shotsDone = 0;              // shooter cycles fired in this beacon run
// The beacon run only starts once the beacon has gone on BEACON_HITS_NEEDED times within
// BEACON_WINDOW_MS (each hit = one BEACON_SEEN: W6 must drop below BEACON_OFF_BELOW and come
// back). Only ONCE: after that the beacon is ignored for good.
#define BEACON_HITS_NEEDED  2       // beacon700x2: two hits start the run (was 1)
#define BEACON_WINDOW_MS    750     // beacon700x2: both hits within 0.75 s (was 2000)
static uint32_t beaconHitTime[BEACON_HITS_NEEDED];  // times of the last hits (oldest first)
static uint8_t beaconHits = 0;             // hits stored (up to BEACON_HITS_NEEDED)
static uint8_t beaconPending = FALSE;      // enough hits seen, run starts as soon as it can
static uint8_t beaconUsed = FALSE;         // beacon run started: beacon ignored from now on

// One beacon hit: keep the last BEACON_HITS_NEEDED times; TRUE when they are all within
// BEACON_WINDOW_MS
static uint8_t BeaconHit(void)
{
    uint32_t now = ES_Timer_GetTime();
    uint8_t i;

    if (beaconHits < BEACON_HITS_NEEDED) {
        beaconHitTime[beaconHits++] = now;
    } else {
        for (i = 1; i < BEACON_HITS_NEEDED; i++) {
            beaconHitTime[i - 1] = beaconHitTime[i];
        }
        beaconHitTime[BEACON_HITS_NEEDED - 1] = now;
    }
    return (beaconHits == BEACON_HITS_NEEDED) && ((now - beaconHitTime[0]) <= BEACON_WINDOW_MS);
}

/**
 * @Function InitTopHSM(uint8_t Priority)
 * @brief Called by the framework at start-up; posts ES_INIT to itself. */
uint8_t InitTopHSM(uint8_t Priority)
{
    MyPriority = Priority;
    return ES_PostToService(MyPriority, INIT_EVENT);
}

/**
 * @Function PostTopHSM(ES_Event ThisEvent)
 * @brief TapeService posts TAPE_CHANGED here; the event checkers post the bumpers,
 *        TOWER_TAPE_SEEN and BEACON_SEEN; timers 2-4, 6 and 7 post their timeouts here. */
uint8_t PostTopHSM(ES_Event ThisEvent)
{
    return ES_PostToService(MyPriority, ThisEvent);
}

#ifdef SHOOT_TEST_TIMED

/**
 * @Function RunTopHSM(ES_Event ThisEvent)
 * @brief TEST MODE: drive motors braked the whole time, shooter fires once after 3 s. */
ES_Event RunTopHSM(ES_Event ThisEvent)
{
    ES_Event ret;

    ret.EventType = ES_NO_EVENT;
    ret.EventParam = 0;

    if (ThisEvent.EventType == ES_INIT) {
        Robot_Stop();                   // drive motors: brake, and they stay that way
        if (Robot_WasBrownout) {
            LED_SetBank(LED_BANK3, 0x0F);   // all four lit: the board reset from a brownout
        }
        RobotTimer_Start(SHOOT_TEST_TIMER, SHOOT_TEST_DELAY_MS);
        Harness_LogState("SH", "Test_wait_3s_drive_off");
    } else if (RobotTimer_Expired(ThisEvent, SHOOT_TEST_TIMER)) {
        ServoCycle_Start();             // v5: servo slow up, hold, slow down, forever
    } else {
        ServoCycle_Run(ThisEvent);      // only the shooter timer moves it
    }
    // tape changes, bumper: ignored in the test
    return ret;
}

#else

// A shot or the beacon run is in progress (the follow is paused)
static uint8_t Busy(void)
{
    return preShotDrive || (turnPhase != 0) || postShotWait || shotAligning || Shooter_Busy();
}

// Bumper while the follow is paused: a tower shot hands it to the follow afterwards; the beacon
// run ignores it (it is turning next to the dead robot)
static void BumpWhilePaused(ES_Event ThisEvent)
{
    if (beaconRun) {
        Harness_LogState("SH", "Bump_ignored_beacon_run");
        return;
    }
    bumpHeld = TRUE;
    bumpHeldType = ThisEvent.EventType;
}

static void StartPending(void);

// The shot is over: the follow carries on, then gets what happened while it was paused
static void ResumeFollow(void)
{
    ES_Event e;
    uint8_t m = Tape_GetMask();

    Navigation_Resume();
    if (m != lastMaskToFollow) {
        lastMaskToFollow = m;
        e.EventType = TAPE_CHANGED;
        e.EventParam = m;
        RunNavigation(e);
    }
    if (bumpHeld) {
        bumpHeld = FALSE;
        e.EventType = bumpHeldType;     // the last bumper pressed (front or back)
        e.EventParam = 0;
        RunNavigation(e);
    }
    StartPending();                     // a tower trigger that came in meanwhile fires now
}

static void EndBeaconRun(void)
{
    shotAligning = FALSE;
    beaconRun = FALSE;
    ResumeFollow();
}

// phase 1 = first turn (face in), phase 2 = turn back the other way
static void StartTurn180(uint8_t phase)
{
    uint8_t left = (phase == 1) ? TURN180_FIRST_LEFT : !TURN180_FIRST_LEFT;

    turnPhase = phase;
    if (left) {
        Robot_SetMotors(-TURN180_SPEED, TURN180_SPEED);     // left back, right forward
    } else {
        Robot_SetMotors(TURN180_SPEED, -TURN180_SPEED);     // left forward, right back
    }
    RobotTimer_Start(SHOOT_TIMER, TURN180_MS);
    Harness_LogState("SH", (phase == 1) ? "Turn180_face_in" : "Turn180_back");
}

static void EndTurn180(void)
{
    uint8_t phase = turnPhase;

    RobotTimer_Stop(SHOOT_TIMER);
    Robot_Stop();
    turnPhase = 0;
    Harness_LogState("SH", "Turn180_done");
    if (phase == 1) {
        shotsDone = 0;
        Shooter_Start();                // facing in: shoot
        return;
    }
    // back on the track: line FC and BC up on the tape first, then follow again
    if (Navigation_ShotAlignStart()) {
        EndBeaconRun();                 // already lined up
        return;
    }
    shotAligning = TRUE;
    sweepPass = 1;
    RobotTimer_Start(SHOOT_TIMER, SHOT_ALIGN_MAX_MS);
    RobotTimer_Start(SHOT_SWEEP_TIMER, SHOT_SWEEP_MS);
    Harness_LogState("SH", "Beacon_back_align_FC_BC");
}

// Enough beacon hits: brake, turn, shoot, turn back
static void StartBeaconRun(void)
{
    beaconPending = FALSE;
    beaconUsed = TRUE;                  // the one and only beacon run
    beaconRun = TRUE;
    Navigation_Pause();                 // freeze the follow (timers, motor command)
    Robot_Stop();
    StartTurn180(1);
}

// One tower trigger: CW drive forward PRE_SHOT_MS first, CCW shoot where it stopped
static void StartTowerShot(void)
{
    towerPending--;
    beaconRun = FALSE;
    Navigation_Pause();                 // freeze the follow (timers, motor command)
    if (Navigation_Reversed()) {
        Harness_LogState("SH", "Tower_CCW_shoot_now");
        Shooter_Start();
        return;
    }
    Robot_SetMotors(PRE_SHOT_SPEED, PRE_SHOT_SPEED);
    preShotDrive = TRUE;
    RobotTimer_Start(SHOOT_TIMER, PRE_SHOT_MS);
    Harness_LogState("SH", "Pre_shot_forward");
}

// Start a queued tower shot (first) or beacon run, once the robot follows a straight and
// nothing else is running
static void StartPending(void)
{
    if (Busy() || !Navigation_OnStraight()) {
        return;
    }
    if (towerPending > 0) {
        StartTowerShot();
    } else if (beaconPending) {
        StartBeaconRun();
    }
}

/**
 * @Function RunTopHSM(ES_Event ThisEvent)
 * @brief Shooter and beacon run while they are busy, otherwise the perimeter follow (Navigation.c). */
ES_Event RunTopHSM(ES_Event ThisEvent)
{
    ES_Event ret;

    ret.EventType = ES_NO_EVENT;
    ret.EventParam = 0;

    if (ThisEvent.EventType == TOWER_TAPE_SEEN) {
        if ((Busy() && !beaconRun)      // a tower shot is running: the robot sits on that banner
                || (towerSeenOnce && (ES_Timer_GetTime() - lastTowerTime) < TOWER_REPEAT_MS)) {
            Harness_LogState("SH", "Tower_ignored_repeat");
            return ret;
        }
        towerSeenOnce = TRUE;
        lastTowerTime = ES_Timer_GetTime();
        if (towerPending < 255) {
            towerPending++;
        }
        Harness_LogState("SH", "Tower_seen");
        StartPending();                 // now if on a straight and free, else when it gets there
        return ret;
    }

    if (ThisEvent.EventType == BEACON_SEEN) {
        // just count it (at any time). Enough hits -> beacon run pending.
        if (!beaconUsed && !beaconPending && BeaconHit()) {
            beaconPending = TRUE;
            Harness_LogState("SH", "Beacon_hits_seen");
        }
        StartPending();
        return ret;
    }

    if (preShotDrive) {
        // tower, CW: driving forward PRE_SHOT_MS before the shot; the follow stays paused
        if ((ThisEvent.EventType == FRONT_BUMPED) || (ThisEvent.EventType == BACK_BUMPED)) {
            BumpWhilePaused(ThisEvent);
        } else if (RobotTimer_Expired(ThisEvent, SHOOT_TIMER)) {
            preShotDrive = FALSE;
            Shooter_Start();            // shoot right here, no turn
        }
        return ret;
    }

    if (turnPhase != 0) {
        // beacon: timed tank turn (TURN180_MS); the follow stays paused, tape ignored
        if ((ThisEvent.EventType == FRONT_BUMPED) || (ThisEvent.EventType == BACK_BUMPED)) {
            BumpWhilePaused(ThisEvent);
        } else if (RobotTimer_Expired(ThisEvent, SHOOT_TIMER)) {
            EndTurn180();
        }
        return ret;
    }

    if (postShotWait) {
        // tower shot done, robot stopped: wait POST_SHOT_WAIT_MS, then back to path following
        if ((ThisEvent.EventType == FRONT_BUMPED) || (ThisEvent.EventType == BACK_BUMPED)) {
            BumpWhilePaused(ThisEvent);
        } else if (RobotTimer_Expired(ThisEvent, SHOOT_TIMER)) {
            postShotWait = FALSE;
            Harness_LogState("SH", "Post_shot_wait_done");
            lastTowerTime = ES_Timer_GetTime();     // still on the banner: no repeat for TOWER_REPEAT_MS
            ResumeFollow();
        }
        return ret;
    }

    if (shotAligning) {
        // beacon line-up: tank turns until FC and BC line up; the follow stays paused
        if ((ThisEvent.EventType == FRONT_BUMPED) || (ThisEvent.EventType == BACK_BUMPED)) {
            BumpWhilePaused(ThisEvent);
        } else if (ThisEvent.EventType == TAPE_CHANGED) {
            uint8_t r = Navigation_ShotAlignStep((uint8_t) ThisEvent.EventParam);

            if (r == 1) {
                RobotTimer_Stop(SHOOT_TIMER);
                RobotTimer_Stop(SHOT_SWEEP_TIMER);
                EndBeaconRun();         // lined up: follow again
            } else if (r == 2) {
                RobotTimer_Start(SHOT_SWEEP_TIMER, 2 * SHOT_SWEEP_MS);  // turned back: new sweep
            }
        } else if (RobotTimer_Expired(ThisEvent, SHOT_SWEEP_TIMER)) {
            // not lined up this way: back through the start heading and further the other way
            sweepPass++;
            Navigation_ShotAlignFlip();
            RobotTimer_Start(SHOT_SWEEP_TIMER, (2 * sweepPass - 1) * SHOT_SWEEP_MS);
        } else if (RobotTimer_Expired(ThisEvent, SHOOT_TIMER)) {
            RobotTimer_Stop(SHOT_SWEEP_TIMER);
            Robot_Stop();
            Harness_LogState("SH", "Shot_align_timeout");
            EndBeaconRun();
        }
        return ret;
    }

    if (Shooter_Busy()) {
        if ((ThisEvent.EventType == FRONT_BUMPED) || (ThisEvent.EventType == BACK_BUMPED)) {
            BumpWhilePaused(ThisEvent);     // the bumper only posts once per press: keep it
        } else if (RunShooter(ThisEvent).EventType == SHOOT_DONE) {
            if (beaconRun) {
                shotsDone++;
                if (shotsDone < SHOTS_PER_BEACON) {
                    Shooter_Start();    // next shot (servo down, flywheels spin up again)
                    Harness_LogState("SH", "Beacon_shoot_again");
                    return ret;
                }
                StartTurn180(2);        // beacon: turn back the opposite way, then follow
            } else {
                Robot_Stop();           // tower: stay stopped after the shot
                postShotWait = TRUE;
                RobotTimer_Start(SHOOT_TIMER, POST_SHOT_WAIT_MS);
                Harness_LogState("SH", "Post_shot_wait_2s");
            }
        }
        return ret;                     // tape changes and the follow's timers wait
    }

    if (ThisEvent.EventType == TAPE_CHANGED) {
        lastMaskToFollow = (uint8_t) ThisEvent.EventParam;
    }
    ret = RunNavigation(ThisEvent);
    // A tower trigger or beacon run that had to wait (corner, search, start wait) goes now,
    // after the follow has had this event (so it never misses a timer or tape change)
    StartPending();
    return ret;
}

#endif /* SHOOT_TEST_TIMED */

const char *TopHSM_Phase(void)
{
    if (preShotDrive) {
        return "pre_shot";
    }
    if (turnPhase == 1) {
        return "turn_in";
    }
    if (turnPhase == 2) {
        return "turn_back";
    }
    if (shotAligning) {
        return "line_up";
    }
    if (Shooter_Busy()) {
        return beaconRun ? "shoot_beacon" : "shoot_tower";
    }
    if (postShotWait) {
        return "after_shot";
    }
    return "follow";
}

uint8_t TopHSM_TowersQueued(void)
{
    return towerPending;
}
