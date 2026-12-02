/*
 * File: Robot.c
 *
 * Hardware layer for the corner test build. See Robot.h for the overview.
 */

/*******************************************************************************
 * MODULE #INCLUDE                                                             *
 ******************************************************************************/

#include "ES_Configure.h"
#include "ES_Framework.h"
#include <xc.h>
#include "BOARD.h"
#include "AD.h"
#include "pwm.h"
#include "IO_Ports.h"
#include "LED.h"
#include "Robot.h"
#include "TestHarness.h"

/*******************************************************************************
 * MODULE #DEFINES                                                             *
 ******************************************************************************/

#define LEFT  0
#define RIGHT 1

#define NUM_ES_TIMERS 16

/*******************************************************************************
 * PRIVATE FUNCTION PROTOTYPES                                                 *
 ******************************************************************************/

static void SetMotor(uint8_t motor, int16_t cmd);
static void BrakeMotor(uint8_t motor);
static int16_t ApplyMinDuty(int16_t cmd);

/*******************************************************************************
 * PRIVATE MODULE VARIABLES                                                    *
 ******************************************************************************/

uint8_t Robot_WasBrownout = FALSE;      // set in main.c (Robot.h)

// RobotTimer bookkeeping
static uint32_t timerStart[NUM_ES_TIMERS];
static uint32_t timerLength[NUM_ES_TIMERS];

/*******************************************************************************
 * PUBLIC FUNCTIONS: setup                                                     *
 ******************************************************************************/

void Robot_Init(void)
{
    // BOARD_Init() has already started the AD system (battery monitor)
    AD_AddPins(TAPE_ALL_PINS);

    PWM_Init();
    PWM_AddPins(LEFT_EN_PWM | RIGHT_EN_PWM);

    IO_PortsSetPortOutputs(PORTY, PORTY_OUTPUT_PINS);   // IN1-4
#ifdef CR_ON_Y11
    CR_Y11_TRIS = 1;                                    // corner sensor DO on Y-11 (input)
#endif

    // LED library: TapeService adds banks 1 and 2, the brownout indicator uses bank 3
    LED_Init();
    LED_AddBanks(LED_BANK3);
    LED_SetBank(LED_BANK3, 0);

    Robot_Coast();
}

/*******************************************************************************
 * PUBLIC FUNCTIONS: motion (design 6)                                         *
 ******************************************************************************/

void Robot_SetMotors(int8_t left, int8_t right)
{
    int16_t l = ApplyMinDuty(left);
    int16_t r = ApplyMinDuty(right);

    SetMotor(LEFT, l * LEFT_DIR);       // LEFT_DIR/RIGHT_DIR fix the wiring (Robot.h)
    SetMotor(RIGHT, r * RIGHT_DIR);     // trim is applied inside, on the PWM duty
    Harness_LogMotors((int8_t) l, (int8_t) r, FALSE);
}

void Robot_Stop(void)
{
    BrakeMotor(LEFT);
    BrakeMotor(RIGHT);
    Harness_LogMotors(0, 0, TRUE);
}

void Robot_Coast(void)
{
    PWM_SetDutyCycle(LEFT_EN_PWM, 0);
    PWM_SetDutyCycle(RIGHT_EN_PWM, 0);
    Harness_LogMotors(0, 0, FALSE);
}

void Robot_Forward(int8_t speed)
{
    Robot_SetMotors(speed, speed);
}

// Swing turn to the right: the right wheel is braked (locked), the left wheel drives
// forward, so the robot turns right about the right wheel.
void Robot_SwingRight(int8_t speed)
{
    int16_t l = ApplyMinDuty(speed);

    SetMotor(LEFT, l * LEFT_DIR);
    BrakeMotor(RIGHT);
    Harness_LogMotors((int8_t) l, 0, FALSE);
}

/*******************************************************************************
 * PUBLIC FUNCTIONS: raw inputs                                                *
 ******************************************************************************/

uint16_t Robot_BatteryMv(void)
{
    // 10:1 divider on AN1, 3.3 V full scale (design 3.6)
    uint32_t reading = AD_ReadADPin(BAT_VOLTAGE);
    if (reading > 1023) {
        return 0;                       // no reading yet
    }
    return (uint16_t) ((reading * 33000) / 1023);
}

/*******************************************************************************
 * PUBLIC FUNCTIONS: timers                                                    *
 ******************************************************************************/

void RobotTimer_Start(uint8_t timer, uint32_t ms)
{
    if (ms == 0) {
        ms = 1;                         // the framework refuses a 0 ms timer
    }
    timerStart[timer] = ES_Timer_GetTime();
    timerLength[timer] = ms;
    ES_Timer_InitTimer(timer, ms);
}

void RobotTimer_Stop(uint8_t timer)
{
    ES_Timer_StopTimer(timer);
    timerLength[timer] = 0;
}

uint8_t RobotTimer_Expired(ES_Event ThisEvent, uint8_t timer)
{
    if ((ThisEvent.EventType != ES_TIMEOUT) || (ThisEvent.EventParam != timer)) {
        return FALSE;
    }
    if (timerLength[timer] == 0) {
        return FALSE;                   // stopped since: stale
    }
    // A timeout left over from the previous user of this timer arrives too early
    if ((ES_Timer_GetTime() - timerStart[timer]) + 1 < timerLength[timer]) {
        return FALSE;
    }
    timerLength[timer] = 0;
    return TRUE;
}

/*******************************************************************************
 * PRIVATE FUNCTIONS                                                           *
 ******************************************************************************/

// One motor: PWM on EN, direction on IN1/IN2 (never equal while driving)
static void SetMotor(uint8_t motor, int16_t cmd)
{
    // Trim (Robot.h) on the 0..1000 duty, so 1% steps are exact at any speed
    uint32_t duty = (uint32_t) (cmd >= 0 ? cmd : -cmd) * (MAX_PWM / 100)
            * (uint32_t) (motor == LEFT ? LEFT_TRIM : RIGHT_TRIM) / 100;

    if (duty > MAX_PWM) {
        duty = MAX_PWM;
    }
    if (motor == LEFT) {
        LEFT_IN1_LAT = (cmd >= 0) ? 1 : 0;
        LEFT_IN2_LAT = (cmd >= 0) ? 0 : 1;
        PWM_SetDutyCycle(LEFT_EN_PWM, duty);
    } else {
        RIGHT_IN3_LAT = (cmd >= 0) ? 1 : 0;
        RIGHT_IN4_LAT = (cmd >= 0) ? 0 : 1;
        PWM_SetDutyCycle(RIGHT_EN_PWM, duty);
    }
}

// Dynamic brake: EN high, IN1 = IN2 (L298N truth table)
static void BrakeMotor(uint8_t motor)
{
    if (motor == LEFT) {
        LEFT_IN1_LAT = 0;
        LEFT_IN2_LAT = 0;
        PWM_SetDutyCycle(LEFT_EN_PWM, MAX_PWM);
    } else {
        RIGHT_IN3_LAT = 0;
        RIGHT_IN4_LAT = 0;
        PWM_SetDutyCycle(RIGHT_EN_PWM, MAX_PWM);
    }
}

// Clamp to -100..100 and lift any non-zero command to at least MIN_DUTY
static int16_t ApplyMinDuty(int16_t cmd)
{
    if (cmd > 100) {
        cmd = 100;
    } else if (cmd < -100) {
        cmd = -100;
    }
    if ((cmd > 0) && (cmd < MIN_DUTY)) {
        cmd = MIN_DUTY;
    } else if ((cmd < 0) && (cmd > -MIN_DUTY)) {
        cmd = -MIN_DUTY;
    }
    return cmd;
}
