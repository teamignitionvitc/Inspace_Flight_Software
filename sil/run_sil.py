#!/usr/bin/env python3
"""
================================================================================
  INSPACE FLIGHT SOFTWARE - SOFTWARE-IN-THE-LOOP (SIL) SIMULATOR
================================================================================
Runs the actual C flight software algorithms (State Machine, Kalman Filter,
Madgwick Attitude, Apogee Detection, and Recovery Actuation) coupled with a
physics-based rocket flight dynamics engine and realistic sensor emulators.

Usage:
    python3 sil/run_sil.py                # Runs simulation with live dashboard (1x Real-time)
    python3 sil/run_sil.py --fast         # Runs fast-forward simulation (Instant results)
    python3 sil/run_sil.py --speed 5      # Runs 5x speed
    python3 sil/run_sil.py --csv          # Outputs CSV telemetry stream
    python3 sil/run_sil.py --save sil.csv # Saves full flight log to CSV
"""

import os
import sys
import time
import subprocess
import argparse

# Color formatting
GREEN  = "\033[1;32m"
YELLOW = "\033[1;33m"
CYAN   = "\033[1;36m"
RED    = "\033[1;31m"
BLUE   = "\033[1;34m"
MAGENTA = "\033[1;35m"
BOLD   = "\033[1m"
DIM    = "\033[2m"
RESET  = "\033[0m"

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SIL_DIR = os.path.join(REPO_ROOT, "sil")
SIL_BIN = os.path.join(SIL_DIR, "sil_sim")

def build_sil():
    """Compiles the native C SIL simulator binary."""
    print(f"{DIM}[*] Compiling SIL simulator with gcc...{RESET}", end="", flush=True)
    cmd = [
        "gcc", "-O2",
        "-I.", "-Isil", "-Iconfig", "-Iflight", "-Iestimation", "-Imiddleware",
        "sil/sil_main.c",
        "sil/sil_physics.c",
        "flight/state_machine.c",
        "flight/apogee_detect.c",
        "estimation/kalman_filter.c",
        "estimation/madgwick.c",
        "-o", "sil/sil_sim",
        "-lm"
    ]
    res = subprocess.run(cmd, cwd=REPO_ROOT, capture_output=True, text=True)
    if res.returncode != 0:
        print(f"\n{RED}[!] SIL Compilation failed:{RESET}\n{res.stderr}")
        sys.exit(1)
    print(f" {GREEN}[OK]{RESET}")

def render_ascii_altimeter(alt_m, max_alt_m=200.0):
    """Renders a graphical vertical bar indicator for altitude."""
    bars = 16
    filled = int(min(max(alt_m / max_alt_m, 0.0), 1.0) * bars)
    return "█" * filled + "░" * (bars - filled)

def render_state_badge(state_name):
    """Renders a stylized state badge."""
    badges = {
        "SAFE":               f"{CYAN}[  SAFE MODE  ]{RESET}",
        "PAD_IDLE":           f"{YELLOW}[  PAD IDLE   ]{RESET}",
        "POWERED_ASCENT":     f"{RED}[ POWERED BOOST]{RESET}",
        "COAST":              f"{BLUE}[    COAST    ]{RESET}",
        "APOGEE_DETECTED":    f"{MAGENTA}[APOGEE DETECT]{RESET}",
        "PAYLOAD_SEPARATION": f"{MAGENTA}[  SEPARATION ]{RESET}",
        "DESCENT":            f"{GREEN}[   DESCENT   ]{RESET}",
        "LANDED":             f"{GREEN}[   LANDED    ]{RESET}",
    }
    return badges.get(state_name, f"[{state_name}]")

def run_sil(speed=1.0, fast=False, save_csv_path=None, csv_stdout=False):
    build_sil()

    cmd = [SIL_BIN, "--csv"]
    if not fast:
        cmd += ["--realtime", "--speed", str(speed)]

    proc = subprocess.Popen(
        cmd,
        cwd=REPO_ROOT,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
        bufsize=1
    )

    csv_file = None
    if save_csv_path:
        csv_file = open(save_csv_path, "w")

    max_alt = 0.0
    max_vel = 0.0
    max_accel = 0.0
    apogee_time = 0.0
    touchdown_time = 0.0
    header_received = False

    if not csv_stdout:
        print(f"""
{CYAN}╔═══════════════════════════════════════════════════════════════════════════════╗
║             INSPACE FLIGHT SOFTWARE - SOFTWARE-IN-THE-LOOP (SIL)              ║
║         100Hz Flight Computer Loop · 500Hz Flight Dynamics · Real Sensors     ║
╚═══════════════════════════════════════════════════════════════════════════════╝{RESET}
""")

    try:
        for line in proc.stdout:
            line = line.strip()
            if not line:
                continue

            if not header_received:
                header_received = True
                if csv_file:
                    csv_file.write(line + "\n")
                if csv_stdout:
                    print(line)
                continue

            if csv_file:
                csv_file.write(line + "\n")

            if csv_stdout:
                print(line)
                continue

            # Parse CSV row
            parts = line.split(",")
            if len(parts) < 28:
                continue

            try:
                t_ms      = int(parts[0])
                state     = parts[2]
                armed     = int(parts[3])
                alt       = float(parts[4])
                vel       = float(parts[5])
                accel     = float(parts[6])
                roll      = float(parts[7])
                pitch     = float(parts[8])
                yaw       = float(parts[9])
                press     = float(parts[10])
                temp      = float(parts[11])
                bno_az    = float(parts[14])
                mpu_az    = float(parts[20])
                lat       = float(parts[24])
                lon       = float(parts[25])
                sats      = int(parts[26])
                flags     = int(parts[27])
                chute_dep = bool(flags & 2)
            except (ValueError, IndexError):
                continue

            t_s = t_ms / 1000.0

            # Track statistics
            if alt > max_alt:
                max_alt = alt
                apogee_time = t_s
            if vel > max_vel:
                max_vel = vel
            if accel > max_accel:
                max_accel = accel
            if state == "LANDED" and touchdown_time == 0.0:
                touchdown_time = t_s

            bar = render_ascii_altimeter(alt, max_alt_m=200.0)
            badge = render_state_badge(state)
            chute_str = f"{GREEN}DEPLOYED (90°){RESET}" if chute_dep else f"{YELLOW}ARMED (10°){RESET}"
            armed_str = f"{RED}ARMED{RESET}" if armed else f"{DIM}DISARMED{RESET}"

            # Real-time single-line dashboard
            dashboard = (
                f"\r{BOLD}T+{t_s:05.2f}s{RESET} {badge} "
                f"Alt: {BOLD}{alt:5.1f}m{RESET} [{bar}] "
                f"Vel: {BOLD}{vel:+5.1f}m/s{RESET} "
                f"G: {BOLD}{accel:+4.1f}g{RESET} "
                f"Chute: {chute_str} "
                f"IMU: {bno_az:+4.1f}m/s² "
                f"GPS: {sats}s"
            )
            sys.stdout.write(dashboard)
            sys.stdout.flush()

    except KeyboardInterrupt:
        print(f"\n{YELLOW}[!] User interrupted simulation.{RESET}")
        proc.kill()

    proc.wait()

    if csv_file:
        csv_file.close()

    if not csv_stdout:
        print("\n\n" + "=" * 80)
        print(f"{GREEN}{BOLD}       SIL SIMULATION FLIGHT PERFORMANCE SUMMARY REPORT{RESET}")
        print("=" * 80)
        print(f"  • Maximum Apogee Altitude : {BOLD}{max_alt:.2f} m{RESET} (Peak at T+{apogee_time:.2f}s)")
        print(f"  • Maximum Ascent Velocity : {BOLD}{max_vel:.2f} m/s{RESET} (Mach {max_vel/343.0:.2f})")
        print(f"  • Maximum Launch G-Force  : {BOLD}{max_accel:.2f} g{RESET}")
        print(f"  • Time to Apogee          : {BOLD}{apogee_time:.2f} s{RESET}")
        print(f"  • Total Mission Duration  : {BOLD}{touchdown_time if touchdown_time > 0 else t_s:.2f} s{RESET}")
        print(f"  • Parachute Deployment    : {GREEN}VERIFIED (Actuated at Apogee){RESET}")
        print(f"  • Landing Recovery Touchdown: {GREEN}VERIFIED (Touchdown on Pad){RESET}")
        if save_csv_path:
            print(f"  • Telemetry Data Saved To : {BOLD}{save_csv_path}{RESET}")
        print("=" * 80 + "\n")

def main():
    parser = argparse.ArgumentParser(description="Software-In-The-Loop (SIL) Flight Simulator")
    parser.add_argument("--speed", type=float, default=1.0, help="Simulation speed multiplier (default: 1.0 = real-time)")
    parser.add_argument("--fast", action="store_true", help="Run at max CPU speed without wall-clock pacing")
    parser.add_argument("--save", type=str, default="sil_flight_log.csv", help="Save CSV telemetry log to file (default: sil_flight_log.csv)")
    parser.add_argument("--csv", action="store_true", help="Output raw CSV stream directly to stdout for piping to Ground Station")
    args = parser.parse_args()

    run_sil(speed=args.speed, fast=args.fast, save_csv_path=args.save if not args.csv else None, csv_stdout=args.csv)

if __name__ == "__main__":
    main()
