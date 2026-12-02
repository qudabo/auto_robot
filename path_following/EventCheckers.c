/*
 * File:   EventCheckers.c
 *
 * Event checker for the corner test build (from TemplateEventChecker.c).
 */

#include "ES_Configure.h"
#include "ES_Framework.h"
#include "EventCheckers.h"

// The framework needs at least one checker; the battery never stops the corner test.
uint8_t CheckBattery(void)
{
    return FALSE;
}
