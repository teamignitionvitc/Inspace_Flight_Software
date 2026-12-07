#ifndef STATE_MACHINE_H
#define STATE_MACHINE_H

#include <stdbool.h>
#include "middleware/sensor_manager.h"

typedef enum {
    STATE_BOOT = 0,
    STATE_PAD_IDLE,
    STATE_POWERED_ASCENT,
    STATE_COAST,
    STATE_APOGEE_DETECTED,
    STATE_PAYLOAD_SEPARATION,
    STATE_DESCENT,
    STATE_LANDED,
    STATE_SAFE
} flight_state_t;

void state_machine_init(void);
void state_machine_update(const sensor_data_t *sensor_data);
flight_state_t state_machine_get_state(void);
const char* state_machine_get_state_name(flight_state_t state);

bool state_machine_arm(void);
bool state_machine_disarm(void);
bool state_machine_is_armed(void);
bool state_machine_is_in_flight(void);
bool state_machine_set_safe_mode(void);
bool state_machine_set_pad_mode(void);
void state_machine_force_wipe_and_reset(void);
void state_machine_restore(flight_state_t state, bool armed, bool apogee, bool deployed);
bool state_machine_is_parachute_deployed(void);


#endif // STATE_MACHINE_H