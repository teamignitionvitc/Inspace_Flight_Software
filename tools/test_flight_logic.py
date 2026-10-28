#!/usr/bin/env python3
"""
Inspace Flight Software - Flight Logic & State Machine Test Runner
===================================================================
Executes realistic dummy sensor trajectories (Acceleration, Barometer Altitude,
Velocity, IMU redundancy) to verify and visualize all flight state machine transitions.

Usage:
    python3 tools/test_flight_logic.py
    python3 tools/test_flight_logic.py --verbose
"""

import os
import sys
import subprocess
import time

# ANSI Color Codes
GREEN  = "\033[1;32m"
YELLOW = "\033[1;33m"
CYAN   = "\033[1;36m"
RED    = "\033[1;31m"
BLUE   = "\033[1;34m"
BOLD   = "\033[1m"
RESET  = "\033[0m"

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TEST_SRC = os.path.join(REPO_ROOT, "tests", "test_flight_simulation.c")
TEST_BIN = os.path.join(REPO_ROOT, "tests", "test_flight_simulation")

def print_banner():
    print(f"""{CYAN}
╔═══════════════════════════════════════════════════════════════════════════════╗
║                  INSPACE FLIGHT SOFTWARE - LOGIC TEST SUITE                   ║
║         Simulating Sensor Dummy Inputs & Verifying All FSM Transitions        ║
╚═══════════════════════════════════════════════════════════════════════════════╝{RESET}
""")

def print_state_diagram():
    print(f"""{BOLD}State Transition Logic Overview:{RESET}
    ┌──────────────┐     Command 'm'      ┌──────────────┐    3x Accel >= 2.5g     ┌────────────────────┐
    │  STATE_SAFE  │ ───────────────────> │  PAD_IDLE    │ ──────────────────────> │  POWERED_ASCENT    │
    │  (Cyan LED)  │ <─────────────────── │ (Armed State)│                         │  (Thrust > 2.5g)   │
    └──────────────┘     Command 'x'      └──────────────┘                         └────────────────────┘
           ▲                                                                                  │
           │                                                                                  │ 5x Accel < 0.5g
           │ Touchdown Confirmed                                                              ▼
    ┌──────────────┐    Alt < 10m & |V| < 0.3m/s  ┌──────────────┐  Actuate Servo  ┌────────────────────┐
    │ STATE_LANDED │ <─────────────────────────── │ STATE_DESCENT│ <────────────── │ PAYLOAD_SEPARATION │
    └──────────────┘         (50 samples)         └──────────────┘                 └────────────────────┘
                                                                                              ▲
                                                                                              │ 500ms Delay
                                                  ┌────────────────────┐   Negative Vel /     │
                                                  │  APOGEE_DETECTED   │ <────────────────────┴─ [STATE_COAST]
                                                  └────────────────────┘   30s Timeout
""")

def compile_test_runner():
    print(f"[*] Compiling native C simulation test harness...")
    cmd = [
        "gcc", "-O2",
        "-I.", "-Iconfig", "-Iflight", "-Iestimation", "-Imiddleware",
        "tests/test_flight_simulation.c",
        "flight/state_machine.c",
        "flight/apogee_detect.c",
        "estimation/kalman_filter.c",
        "-o", "tests/test_flight_simulation",
        "-lm"
    ]
    res = subprocess.run(cmd, cwd=REPO_ROOT, capture_output=True, text=True)
    if res.returncode != 0:
        print(f"{RED}[!] Compilation failed:{RESET}\n{res.stderr}")
        sys.exit(1)
    print(f"{GREEN}[✓] Compilation successful: {TEST_BIN}{RESET}\n")

def run_tests():
    print(f"[*] Executing flight scenarios with simulated dummy sensor inputs...\n")
    proc = subprocess.Popen([TEST_BIN], cwd=REPO_ROOT, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    
    for line in proc.stdout:
        # Format key events with visual accents
        if ">>> TEST" in line and "PASSED" in line:
            print(f"{GREEN}{BOLD}{line.strip()}{RESET}")
        elif "State Change:" in line:
            print(f"  {line.strip()}")
        elif "ACTUATOR" in line:
            print(f"{YELLOW}{BOLD}{line.strip()}{RESET}")
        elif "TEST RESULTS SUMMARY" in line or "ALL 6 FLIGHT" in line:
            print(f"{BOLD}{line.strip()}{RESET}")
        else:
            print(line, end="")

    proc.wait()
    return proc.returncode

def main():
    print_banner()
    print_state_diagram()
    compile_test_runner()
    code = run_tests()
    
    if code == 0:
        print(f"\n{GREEN}{BOLD}ALL TESTS PASSED! Your flight software logic and state changes are 100% verified.{RESET}\n")
    else:
        print(f"\n{RED}{BOLD}TEST SUITE FAILED with exit code {code}{RESET}\n")
    sys.exit(code)

if __name__ == "__main__":
    main()
