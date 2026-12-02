/*
 * File: EventCheckers.h
 *
 * Event checker for the corner test build. CheckBattery is a placeholder that
 * never posts: the battery voltage never stops the robot.
 */

#ifndef EVENTCHECKERS_H
#define	EVENTCHECKERS_H

/*******************************************************************************
 * PUBLIC #INCLUDES                                                            *
 ******************************************************************************/

#include "ES_Configure.h"   // defines ES_Event, INIT_EVENT, ENTRY_EVENT, and EXIT_EVENT
#include "BOARD.h"

/*******************************************************************************
 * PUBLIC FUNCTION PROTOTYPES                                                  *
 ******************************************************************************/

uint8_t CheckBattery(void);

#endif	/* EVENTCHECKERS_H */
