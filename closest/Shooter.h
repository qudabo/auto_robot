/*
 * File: Shooter.h
 *
 * Shooter FSM (2026-11-19). TopHSM starts it for each tower trigger (Z-11) and for each beacon
 * shot, with the perimeter follow paused (Navigation_Pause), and resumes the follow after
 * SHOOT_DONE.
 *
 *   Idle      flywheels off, servo down
 *   Spinup    drive motors braked, flywheels ON (Darlington, Z-06), servo still down,
 *             CYCLE_SPINUP_MS so the wheels are up to speed before the ball gets there
 *   Up        servo slowly up SERVO_FEED_DEG (Z-08): the ball rolls into the flywheels
 *   Hold      servo up, flywheels on, SERVO_HOLD_UP_MS
 *   Down      flywheels OFF, servo slowly down -> SHOOT_DONE
 *
 * Pins and numbers to tune are at the top of Shooter.c.
 */

#ifndef SHOOTER_H
#define SHOOTER_H

#include "ES_Configure.h"
#include "ES_Framework.h"

// Pins: Darlington output low (flywheels off), servo on Z-08 to the down position,
// tower tape sensor input. Call from Robot_Init (after BOARD_Init).
void Shooter_Init(void);

// TRUE from Shooter_Start until RunShooter returns SHOOT_DONE
uint8_t Shooter_Busy(void);

// Brake the drive motors, flywheels on, start the spin-up timer
void Shooter_Start(void);

// Every event while Shooter_Busy(). Returns SHOOT_DONE when the shot is over
// (servo commanded down), ES_NO_EVENT otherwise.
ES_Event RunShooter(ES_Event ThisEvent);

// v5 test (SHOOT_TEST_TIMED): servo slowly up, hold 3 s, slowly down, rest, forever
void ServoCycle_Start(void);
void ServoCycle_Run(ES_Event ThisEvent);

#endif /* SHOOTER_H */
