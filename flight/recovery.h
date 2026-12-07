#ifndef RECOVERY_H
#define RECOVERY_H

#include <stdint.h>
#include <stdbool.h>

void recovery_init(void);
void recovery_deploy_parachute(void);
void recovery_disarm(void);
void recovery_update(uint32_t now_ms);
bool recovery_is_deployed(void);

#endif // RECOVERY_H