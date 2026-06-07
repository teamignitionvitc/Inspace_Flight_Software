#ifndef STATE_MACHINE_H
#define STATE_MACHINE_H

#include <stdint.h>

typedef enum {
    STATE_BOOT = 0,
    STATE_INIT,
    STATE_PAD_IDLE,
    STATE_ARMED,
    STATE_POWERED_ASCENT,
    STATE_COAST,
    STATE_APOGEE_DETECTED,
    STATE_DROGUE_DEPLOYED,
    STATE_MAIN_DEPLOYED,
    STATE_LANDED,
    STATE_SAFE_MODE
} flight_state_t;

void state_machine_init(void);
void state_machine_update(void);
flight_state_t state_machine_get_current(void);

#endif // STATE_MACHINE_H