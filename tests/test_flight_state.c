#include <stdio.h>
#include <assert.h>
#include <string.h>
#include "flight/state_machine.h"
#include "config/mission_config.h"

// Mock variables for dependencies
static uint32_t mock_time_ms = 0;
static float mock_kalman_alt = 0.0f;
static float mock_kalman_vel = 0.0f;
static bool parachute_deployed = false;
static bool recovery_disarmed = false;

// Mock implementations
uint32_t hal_timer_get_ms(void) { return mock_time_ms; }
float kalman_get_altitude(void) { return mock_kalman_alt; }
float kalman_get_velocity(void) { return mock_kalman_vel; }

void apogee_detect_init(void) {}
void recovery_init(void) {
    parachute_deployed = false;
    recovery_disarmed = false;
}
void recovery_deploy_parachute(void) { parachute_deployed = true; }
void recovery_disarm(void) { recovery_disarmed = true; }

int main(void) {
    printf("=== RUNNING FSM TRANSITIONS TEST ===\n");
    
    state_machine_init();
    assert(state_machine_get_state() == STATE_SAFE);
    printf("State: SAFE (Boot Default) - OK\n");
    
    // Attempting to arm in SAFE mode must be blocked
    state_machine_arm();
    assert(state_machine_is_armed() == false);
    printf("Safe mode arm lockout - OK\n");

    // Switch to Pad Mode
    state_machine_set_pad_mode();
    assert(state_machine_get_state() == STATE_PAD_IDLE);
    printf("State: PAD_IDLE - OK\n");
    
    sensor_data_t mock_data;
    memset(&mock_data, 0, sizeof(mock_data));
    mock_data.bno055_ok = true;
    
    // Try to trigger launch while disarmed (should not transition)
    mock_data.bno055.accel_z = 3.0f * 9.80665f; // 3g
    state_machine_update(&mock_data);
    assert(state_machine_get_state() == STATE_PAD_IDLE);
    printf("Arm safety check - OK (no launch when disarmed)\n");
    
    // Arm system
    state_machine_arm();
    assert(state_machine_is_armed() == true);
    
    // Trigger launch (3 consecutive high acceleration readings)
    state_machine_update(&mock_data); // sample 1
    assert(state_machine_get_state() == STATE_PAD_IDLE);
    state_machine_update(&mock_data); // sample 2
    assert(state_machine_get_state() == STATE_PAD_IDLE);
    state_machine_update(&mock_data); // sample 3 -> launch!
    assert(state_machine_get_state() == STATE_POWERED_ASCENT);
    printf("State: POWERED_ASCENT - OK\n");
    
    // Motor burnout (5 consecutive low acceleration readings)
    mock_data.bno055.accel_z = 0.2f * 9.80665f; // 0.2g
    state_machine_update(&mock_data); // 1
    state_machine_update(&mock_data); // 2
    state_machine_update(&mock_data); // 3
    state_machine_update(&mock_data); // 4
    state_machine_update(&mock_data); // 5 -> burnout!
    assert(state_machine_get_state() == STATE_COAST);
    printf("State: COAST - OK\n");
    
    // Apogee detection (5 consecutive negative velocity samples, alt > 30m)
    mock_kalman_alt = 150.0f;
    mock_kalman_vel = -0.6f;
    mock_time_ms = 10000;
    
    state_machine_update(&mock_data); // 1
    state_machine_update(&mock_data); // 2
    state_machine_update(&mock_data); // 3
    state_machine_update(&mock_data); // 4
    state_machine_update(&mock_data); // 5 -> apogee!
    assert(state_machine_get_state() == STATE_APOGEE_DETECTED);
    printf("State: APOGEE_DETECTED - OK\n");
    
    // Parachute deployment delay (500ms)
    mock_time_ms += 200;
    state_machine_update(&mock_data);
    assert(state_machine_get_state() == STATE_APOGEE_DETECTED);
    
    mock_time_ms += 400; // Total 600ms elapsed
    state_machine_update(&mock_data);
    assert(state_machine_get_state() == STATE_PAYLOAD_SEPARATION);
    printf("State: PAYLOAD_SEPARATION - OK\n");
    
    // Recovery trigger validation
    state_machine_update(&mock_data);
    assert(parachute_deployed == true);
    assert(state_machine_get_state() == STATE_DESCENT);
    printf("State: DESCENT - OK\n");
    
    // Landing detection (stable low altitude and zero velocity)
    mock_kalman_alt = 5.0f;
    mock_kalman_vel = 0.05f;
    
    // Needs 50 consecutive landing confirmation samples
    for (int i = 0; i < 49; i++) {
        state_machine_update(&mock_data);
        assert(state_machine_get_state() == STATE_DESCENT);
    }
    state_machine_update(&mock_data); // 50th sample -> landed!
    assert(state_machine_get_state() == STATE_LANDED);
    printf("State: LANDED - OK\n");
    
    // Safe transition (standby, parachute remains deployed)
    state_machine_update(&mock_data);
    assert(state_machine_get_state() == STATE_SAFE);
    assert(parachute_deployed == true);
    printf("State: SAFE (Post-landing standby, parachute deployed) - OK\n");
    
    printf("=== FSM TRANSITIONS TEST SUCCESSFUL ===\n");
    return 0;
}
