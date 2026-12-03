/*
 * File: Navigation.h
 *
 * Finds the tape perimeter from anywhere and follows it: clockwise (forward) until the front
 * bumper hits, counterclockwise (backward) until the back bumper hits, and so on. Swing turns
 * at every corner. See the top of Navigation.c.
 *
 * TopHSM.c hands it every event, and pauses it while the shooter runs.
 */

#ifndef NAVIGATION_H
#define NAVIGATION_H

#include "ES_Configure.h"
#include "ES_Framework.h"

ES_Event RunNavigation(ES_Event ThisEvent);

// Shooter build: freeze / unfreeze the whole follow (timers keep their time left, motors saved)
uint8_t Navigation_OnStraight(void);   // TRUE while following a straight: a shot can start
void Navigation_Pause(void);
void Navigation_Resume(void);

// v2: line FC and BC up before the shot (follow paused). TRUE = lined up / stopped: shoot now.
uint8_t Navigation_ShotAlignStart(void);         // starts the pivot (FALSE) or says done (TRUE)
uint8_t Navigation_ShotAlignStep(uint8_t mask);  // each new mask: 1 done, 2 turned back, 0 keep going
void Navigation_ShotAlignFlip(void);             // v3: sweep ran out: tank turn the other way
uint8_t Navigation_Reversed(void);               // v7: TRUE = going CCW (driving backward)

// For the serial log's snapshot line (TestHarness.c)
typedef struct {
    const char *state;      // the follow's current state (its last state-change name)
    uint8_t reversed;       // TRUE = going CCW (driving backward)
    int16_t turn;           // steering applied now (+ = travel-left)
    int16_t target;         // steering the sensors ask for
    int8_t frontErr;        // last front-row error (travel frame, -2..2)
    int8_t backErr;         // last back-row error
    uint8_t recovering;     // lead center off the tape: holding a turn toward the field
    uint8_t backBlind;      // just turned: back row ignored
    uint8_t afterTurn;      // within AFTER_TURN_MS of a corner
} NavSnapshot;
void Navigation_GetSnapshot(NavSnapshot *s);

#endif /* NAVIGATION_H */
