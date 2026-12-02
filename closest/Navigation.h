/*
 * File: Navigation.h
 *
 * Line following with corners. Set the robot on a straight part of the line
 * (FC and BC on the tape), reset, and it follows the line with the same
 * straight-line correction as StraightTest, notices a 90 degree corner in
 * either direction, turns onto the next line and keeps going.
 *
 * TopHSM.c hands it every event.
 */

#ifndef NAVIGATION_H
#define NAVIGATION_H

#include "ES_Configure.h"
#include "ES_Framework.h"

ES_Event RunNavigation(ES_Event ThisEvent);

// Shooter build: freeze / unfreeze the whole follow (timers keep their time left, motors saved)
uint8_t Navigation_CanPause(void);     // FALSE during the 3 s start wait
void Navigation_Pause(void);
void Navigation_Resume(void);

// v2: line FC and BC up before the shot (follow paused). TRUE = lined up / stopped: shoot now.
uint8_t Navigation_ShotAlignStart(void);         // starts the pivot (FALSE) or says done (TRUE)
uint8_t Navigation_ShotAlignStep(uint8_t mask);  // each new mask: 1 done, 2 turned back, 0 keep going
void Navigation_ShotAlignFlip(void);             // v3: sweep ran out: tank turn the other way
uint8_t Navigation_Reversed(void);               // v7: TRUE = going CCW (driving backward)

#endif /* NAVIGATION_H */
