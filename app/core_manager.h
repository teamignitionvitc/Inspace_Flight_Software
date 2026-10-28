#ifndef CORE_MANAGER_H
#define CORE_MANAGER_H

#include <stdbool.h>
#include <stdint.h>

void core_manager_init(void);
uint32_t core_manager_last_heartbeat_ms(void);
bool core_manager_is_healthy(uint32_t now_ms, uint32_t timeout_ms);

#include "middleware/ipc.h"
bool parse_command_str(const char *str, command_t *cmd);
uint32_t core_manager_get_lora_rx_bytes(void);
uint32_t core_manager_get_lora_cmd_count(void);
char core_manager_get_last_rx_char(void);

#endif // CORE_MANAGER_H

