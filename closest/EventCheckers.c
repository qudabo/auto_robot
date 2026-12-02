/*
 * File:   EventCheckers.c
 *
 * Event checker for the perimeter test build (from TemplateEventChecker.c).
 */

/*******************************************************************************
 * MODULE #INCLUDE                                                             *
 ******************************************************************************/

#include "ES_Configure.h"
#include "ES_Framework.h"
#include "EventCheckers.h"
#include "ES_Events.h"
#include <xc.h>             // PORTE/PORTF bits for the bumper pins
#include "AD.h"
#include "Robot.h"
#include "TopHSM.h"

/*******************************************************************************
 * MODULE #DEFINES                                                             *
 ******************************************************************************/

#define BATTERY_LOW_HOLD_MS 1000

/*******************************************************************************
 * PRIVATE MODULE VARIABLES                                                    *
 ******************************************************************************/

static uint8_t batteryLowPosted = FALSE;
static uint8_t batteryWasLow = FALSE;
static uint32_t batteryLowSince = 0;

static uint8_t bumpRaw = FALSE;        // last raw reading (TRUE = pressed)
static uint8_t bumpStable = FALSE;     // accepted (debounced) state
static uint32_t bumpRawSince = 0;      // when the raw reading last changed

static uint8_t backRaw = FALSE;        // back bumper (Z-05 / Z-07), same debounce
static uint8_t backStable = FALSE;
static uint32_t backRawSince = 0;

static uint8_t towerRaw = FALSE;       // tower tape sensor (Z-11), same debounce as the bumper
static uint8_t towerStable = FALSE;
static uint32_t towerRawSince = 0;

/*******************************************************************************
 * PUBLIC FUNCTIONS                                                            *
 ******************************************************************************/

/**
 * @Function CheckBattery(void)
 * @return TRUE or FALSE
 * @brief Posts BATTERY_LOW (param = mV) once, after the battery has read below
 *        BATTERY_LOW_MV for 1 s. Readings below BATTERY_ABSENT_MV mean the board
 *        is running from USB with no battery, which is not "low". */
uint8_t CheckBattery(void)
{
    ES_Event thisEvent;
    uint16_t mv;
    uint8_t low;

#ifdef NEVER_CUT_POWER
    return FALSE;   // never react to the battery voltage
#endif
    if (batteryLowPosted) {
        return FALSE;
    }
    mv = Robot_BatteryMv();
    low = (mv > BATTERY_ABSENT_MV) && (mv < BATTERY_LOW_MV);
    if (low && !batteryWasLow) {
        batteryLowSince = ES_Timer_GetTime();
    }
    batteryWasLow = low;
    if (low && ((ES_Timer_GetTime() - batteryLowSince) >= BATTERY_LOW_HOLD_MS)) {
        batteryLowPosted = TRUE;
        thisEvent.EventType = BATTERY_LOW;
        thisEvent.EventParam = mv;
        PostTopHSM(thisEvent);
        return TRUE;
    }
    return FALSE;
}

/**
 * @Function CheckBumper(void)
 * @return TRUE or FALSE
 * @brief Posts FRONT_BUMPED once per press, after either front switch (Z-03 or Z-04)
 *        has read "pressed" for BUMP_STABLE_MS. Nothing is posted on release. Using
 *        elapsed time keeps the debounce right however often the framework calls this. */
uint8_t CheckBumper(void)
{
    ES_Event thisEvent;
    uint8_t raw = (BUMPER1_BIT == BUMPER_PRESSED) || (BUMPER2_BIT == BUMPER_PRESSED);
    uint32_t now = ES_Timer_GetTime();

    if (raw != bumpRaw) {
        bumpRaw = raw;
        bumpRawSince = now;
    }
    if ((raw != bumpStable) && ((now - bumpRawSince) >= BUMP_STABLE_MS)) {
        bumpStable = raw;
        if (raw) {
            thisEvent.EventType = FRONT_BUMPED;
            thisEvent.EventParam = 0;
            PostTopHSM(thisEvent);
            return TRUE;
        }
    }
    return FALSE;
}

/**
 * @Function CheckBackBumper(void)
 * @return TRUE or FALSE
 * @brief Posts BACK_BUMPED once per press, after either back switch (Z-05 or Z-07)
 *        has read "pressed" for BUMP_STABLE_MS. Nothing is posted on release. */
uint8_t CheckBackBumper(void)
{
    ES_Event thisEvent;
    uint8_t raw = (BACK_BUMPER1_BIT == BUMPER_PRESSED) || (BACK_BUMPER2_BIT == BUMPER_PRESSED);
    uint32_t now = ES_Timer_GetTime();

    if (raw != backRaw) {
        backRaw = raw;
        backRawSince = now;
    }
    if ((raw != backStable) && ((now - backRawSince) >= BUMP_STABLE_MS)) {
        backStable = raw;
        if (raw) {
            thisEvent.EventType = BACK_BUMPED;
            thisEvent.EventParam = 0;
            PostTopHSM(thisEvent);
            return TRUE;
        }
    }
    return FALSE;
}

/**
 * @Function CheckTowerTape(void)
 * @return TRUE or FALSE
 * @brief Posts TOWER_TAPE_SEEN once each time the tower tape sensor (Z-11) goes onto the tape,
 *        after it has read TOWER_TAPE_LEVEL for TOWER_STABLE_MS. Nothing is posted when it
 *        leaves the tape, so it must go off and back on to fire again. */
uint8_t CheckTowerTape(void)
{
    ES_Event thisEvent;
    uint8_t raw = (TOWER_TAPE_BIT == TOWER_TAPE_LEVEL);
    uint32_t now = ES_Timer_GetTime();

#ifdef SHOOT_TEST_TIMED
    return FALSE;   // test mode (Robot.h): Z-11 ignored, TopHSM fires the shooter on a timer
#endif
    if (raw != towerRaw) {
        towerRaw = raw;
        towerRawSince = now;
    }
    if ((raw != towerStable) && ((now - towerRawSince) >= TOWER_STABLE_MS)) {
        towerStable = raw;
        if (raw) {
            thisEvent.EventType = TOWER_TAPE_SEEN;
            thisEvent.EventParam = 0;
            PostTopHSM(thisEvent);
            return TRUE;
        }
    }
    return FALSE;
}

/**
 * @Function CheckBeacon(void)
 * @return TRUE or FALSE
 * @brief Posts BEACON_SEEN once each time the beacon detector (W6, analog) goes on: reading
 *        above BEACON_ON_ABOVE for BEACON_STABLE_MS. It has to drop below BEACON_OFF_BELOW
 *        (off) before it can fire again. */
uint8_t CheckBeacon(void)
{
    static uint8_t beaconRaw = FALSE;
    static uint8_t beaconStable = FALSE;
    static uint32_t beaconRawSince = 0;
    ES_Event thisEvent;
    unsigned int v = AD_ReadADPin(BEACON_AD);
    uint32_t now = ES_Timer_GetTime();
    uint8_t raw;

#ifdef SHOOT_TEST_TIMED
    return FALSE;
#endif
    if (v > 1023) {
        return FALSE;               // no reading yet
    }
    if (!BEACON_ON_IS_HIGH) {
        v = 1023 - v;               // detector pulls low on the beacon: flip it
    }
    if (v > BEACON_ON_ABOVE) {
        raw = TRUE;
    } else if (v < BEACON_OFF_BELOW) {
        raw = FALSE;
    } else {
        raw = beaconRaw;            // between the thresholds: no change
    }
    if (raw != beaconRaw) {
        beaconRaw = raw;
        beaconRawSince = now;
    }
    if ((raw != beaconStable) && ((now - beaconRawSince) >= BEACON_STABLE_MS)) {
        beaconStable = raw;
        if (raw) {
            thisEvent.EventType = BEACON_SEEN;
            thisEvent.EventParam = v;
            PostTopHSM(thisEvent);
            return TRUE;
        }
    }
    return FALSE;
}
