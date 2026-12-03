/*
 * File: TopHSM.h
 *
 * Top-level service for the shooter build: the perimeter follow (Navigation.c), tower shots,
 * the beacon run (see TopHSM.c).
 */

#ifndef TOPHSM_H
#define TOPHSM_H


/*******************************************************************************
 * PUBLIC #INCLUDES                                                            *
 ******************************************************************************/

#include "ES_Configure.h"   // defines ES_EventTyp_t
#include "ES_Framework.h"   // defines ES_Event, INIT_EVENT, ENTRY_EVENT, and EXIT_EVENT

/*******************************************************************************
 * PUBLIC FUNCTION PROTOTYPES                                                  *
 ******************************************************************************/

uint8_t InitTopHSM(uint8_t Priority);
uint8_t PostTopHSM(ES_Event ThisEvent);
ES_Event RunTopHSM(ES_Event ThisEvent);

// For the serial log's snapshot line: what the shooter side is doing ("follow" = nothing,
// the follow drives) and how many tower shots are waiting
const char *TopHSM_Phase(void);
uint8_t TopHSM_TowersQueued(void);

#endif /* TOPHSM_H */
