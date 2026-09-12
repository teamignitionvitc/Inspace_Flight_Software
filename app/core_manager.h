#ifndef CORE_MANAGER_H
#define CORE_MANAGER_H

#include <stdbool.h>
#include <stdint.h>

void core_manager_init(void);
uint32_t core_manager_last_heartbeat_ms(void);
bool core_manager_is_healthy(uint32_t now_ms, uint32_t timeout_ms);

#endif // CORE_MANAGER_H
