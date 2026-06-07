#ifndef RECOVERY_H
#define RECOVERY_H

#include <stdbool.h>

void recovery_init(void);

// Initiates deployment sequence for drogue and main parachutes
void recovery_fire_drogue(void);
void recovery_fire_main(void);

// Checks continuity of the pyrotechnic e-matches
bool recovery_check_drogue_continuity(void);
bool recovery_check_main_continuity(void);

#endif // RECOVERY_H