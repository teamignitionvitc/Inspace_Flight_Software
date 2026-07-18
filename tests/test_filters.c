#include <stdio.h>
#include <assert.h>
#include <math.h>
#include "estimation/kalman_filter.h"

int main(void) {
    printf("=== RUNNING KALMAN FILTER CONVERGENCE TEST ===\n");
    
    // Initialize Kalman at 0.0m
    kalman_init(0.0f);
    assert(fabs(kalman_get_altitude() - 0.0f) < 0.001f);
    assert(fabs(kalman_get_velocity() - 0.0f) < 0.001f);
    
    float dt = 0.01f; // 100 Hz
    
    // Simulate vertical acceleration of 2.0g (19.6 m/s^2) for 1 second (100 steps)
    float accel_input = 2.0f * 9.80665f;
    float sim_alt = 0.0f;
    float sim_vel = 0.0f;
    
    for (int step = 1; step <= 100; step++) {
        // Physics update
        sim_vel += (accel_input - 9.80665f) * dt; // subtract gravity
        sim_alt += sim_vel * dt;
        
        // Predict step (pass net vertical acceleration, excluding gravity)
        kalman_predict(accel_input - 9.80665f, dt);
        
        // Update step (pass simulated barometric altitude with 0.1m noise)
        float noise = ((step % 2 == 0) ? 0.1f : -0.1f);
        kalman_update(sim_alt + noise);
        
        if (step % 20 == 0) {
            printf("Step %d | True Alt: %.2f, Est Alt: %.2f | True Vel: %.2f, Est Vel: %.2f\n", 
                   step, sim_alt, kalman_get_altitude(), sim_vel, kalman_get_velocity());
        }
    }
    
    // Assert convergence within reasonable limits
    assert(fabs(kalman_get_altitude() - sim_alt) < 2.0f);
    assert(fabs(kalman_get_velocity() - sim_vel) < 2.0f);
    
    printf("Kalman filter converged successfully!\n");
    printf("=== KALMAN FILTER TEST SUCCESSFUL ===\n");
    return 0;
}
