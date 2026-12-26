/* nav_fsm.h - table-driven navigation state machine. Pure C. */
#ifndef NAV_FSM_H
#define NAV_FSM_H

#include "nav_core.h"

nav_state_t nav_next(nav_state_t state, nav_event_t event);

#endif
