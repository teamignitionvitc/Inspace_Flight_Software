"""
=============================================================================
POWER STACK PICO - FAIL-SAFE FLIGHT DATA CSV LOGGER (MicroPython)
=============================================================================
Purpose:
  Logs complete flight telemetry into an onboard CSV file on the RP2040's
  internal flash memory (e.g. flight_data.csv).

Safety & Reliability Protections:
  1. ZERO RECOVERY INTERFERENCE:
     - Disk writes are strictly suspended whenever the recovery MOSFET is
       actively energized (is_recovery_firing is True).
     - Logging runs on Core 1 in background so Core 0's real-time UART
       and recovery interrupt loops are never delayed.
  2. OUT-OF-MEMORY (OOM) PREVENTION:
     - Ring buffer is strictly capped at 8 entries (drops oldest if congested).
     - Periodic gc.collect() defragments the MicroPython heap after flushes.
  3. DISK OVERFLOW (ENOSPC) PREVENTION:
     - Continuously checks free flash bytes via os.statvfs('/').
     - Enforces a minimum safety reserve (e.g. 150 KB free) below which
       logging cleanly stops rather than corrupting flash or crashing.
     - Hard cap on maximum CSV file size (e.g. 500 KB).
  4. TELECOMMAND WIPE INTEGRATION:
     - Wiped cleanly on ground 'w' / 'wipe' telecommand.
=============================================================================
"""

import time
import gc

# MicroPython compatibility shims for desktop execution / simulation
if not hasattr(time, 'ticks_ms'):
    time.ticks_ms = lambda: int(time.time() * 1000)
if not hasattr(time, 'ticks_diff'):
    time.ticks_diff = lambda a, b: a - b

try:
    import uos as os
except ImportError:
    import os


class FlightLogger:
    def __init__(self, filename="flight_data.csv", max_file_bytes=500 * 1024,
                 min_free_disk_bytes=150 * 1024, flush_interval_ms=1000):
        self.filename = filename
        self.max_file_bytes = max_file_bytes
        self.min_free_disk_bytes = min_free_disk_bytes
        self.flush_interval_ms = flush_interval_ms

        self.current_file_bytes = 0
        self.is_logging_active = True
        self.storage_full = False
        self.last_flush_ms = time.ticks_ms()
        self.buffer = []
        self.total_records_written = 0

        self._init_file()

    def _get_free_disk_bytes(self):
        """Query free bytes on filesystem using statvfs with safe fallback."""
        try:
            st = os.statvfs('/')
            # st[0] = f_bsize, st[3] = f_bfree
            return int(st[0] * st[3])
        except Exception:
            return 1024 * 1024  # Fallback to 1MB if unsupported in simulator

    def _init_file(self):
        """Check filesystem capacity and write CSV header if starting a new file."""
        free_bytes = self._get_free_disk_bytes()
        if free_bytes < self.min_free_disk_bytes:
            print("[FlightLogger] WARNING: Low flash space (%d KB free, min reserve %d KB). Logging paused." % (
                free_bytes // 1024, self.min_free_disk_bytes // 1024
            ))
            self.storage_full = True
            self.is_logging_active = False
            return

        try:
            st = os.stat(self.filename)
            self.current_file_bytes = st[6]
        except Exception:
            self.current_file_bytes = 0

        if self.current_file_bytes == 0:
            header = ("timestamp_ms,state,state_name,armed,altitude_m,velocity_ms,"
                      "accel_z_g,roll_deg,pitch_deg,yaw_deg,press_hpa,temp_c,"
                      "vbat_v,ibat_a,backup_alt_m,recovery_active\n")
            try:
                with open(self.filename, "w") as f:
                    f.write(header)
                self.current_file_bytes = len(header)
                print("[FlightLogger] Initialized '%s' (Header written, %d KB free on flash)." % (
                    self.filename, free_bytes // 1024
                ))
            except Exception as e:
                print("[FlightLogger] ERROR creating log file: %s" % e)
                self.is_logging_active = False
        else:
            print("[FlightLogger] Appending to existing '%s' (%d KB, %d KB free on flash)." % (
                self.filename, self.current_file_bytes // 1024, free_bytes // 1024
            ))

    def log_record(self, ts, state, state_name, armed, alt, vel, accel,
                   roll, pitch, yaw, press, temp, vbat, ibat, backup_alt,
                   recovery_active):
        """Queue a single row of flight data into RAM buffer."""
        if not self.is_logging_active or self.storage_full:
            return

        # Format compact CSV row
        row = "%d,%d,%s,%d,%.2f,%.2f,%.2f,%.1f,%.1f,%.1f,%.1f,%.1f,%.2f,%.2f,%.2f,%d\n" % (
            ts, state, state_name, (1 if armed else 0), alt, vel, accel,
            roll, pitch, yaw, press, temp, vbat, ibat, backup_alt,
            (1 if recovery_active else 0)
        )

        # Bounded buffer to guarantee NO Out-Of-Memory (OOM)
        if len(self.buffer) >= 8:
            self.buffer.pop(0)
        self.buffer.append(row)

    def flush(self, is_recovery_firing=False, force=False):
        """
        Periodically batch-writes queued records to flash.
        SAFETY RULE: If is_recovery_firing is True, ALL flash writes are bypassed
        to guarantee 100% CPU and zero bus latency for pyrotechnics/recovery actuators!
        """
        if is_recovery_firing:
            return

        if not self.is_logging_active or not self.buffer:
            return

        now = time.ticks_ms()
        if not force and time.ticks_diff(now, self.last_flush_ms) < self.flush_interval_ms and len(self.buffer) < 5:
            return

        chunk = "".join(self.buffer)
        chunk_len = len(chunk)

        # Check maximum file size threshold
        if self.current_file_bytes + chunk_len > self.max_file_bytes:
            print("[FlightLogger] File size limit reached (%d KB)! Safely stopping logging to protect disk." % (
                self.max_file_bytes // 1024
            ))
            self.storage_full = True
            self.is_logging_active = False
            self.buffer = []
            return

        # Check free disk space reserve
        free_bytes = self._get_free_disk_bytes()
        if free_bytes < self.min_free_disk_bytes:
            print("[FlightLogger] Flash safety reserve reached (<%d KB free)! Pausing logging." % (
                self.min_free_disk_bytes // 1024
            ))
            self.storage_full = True
            self.is_logging_active = False
            self.buffer = []
            return

        # Write to flash safely
        try:
            with open(self.filename, "a") as f:
                f.write(chunk)
            self.current_file_bytes += chunk_len
            self.total_records_written += len(self.buffer)
            self.buffer = []
            self.last_flush_ms = now
        except Exception as e:
            print("[FlightLogger] Write error: %s. Pausing logging." % e)
            self.storage_full = True
            self.buffer = []

        # Reclaim RAM immediately
        gc.collect()

    def wipe(self):
        """Erase the CSV file and start fresh on 'w' telecommand."""
        self.buffer = []
        try:
            os.remove(self.filename)
            print("[FlightLogger] Erased '%s' from flash." % self.filename)
        except Exception:
            pass
        self.current_file_bytes = 0
        self.storage_full = False
        self.is_logging_active = True
        self.total_records_written = 0
        self._init_file()
        gc.collect()

    def get_status_str(self):
        return "%s (%d KB, %d rows, Free: %d KB, Active: %s)" % (
            self.filename,
            self.current_file_bytes // 1024,
            self.total_records_written,
            self._get_free_disk_bytes() // 1024,
            "YES" if (self.is_logging_active and not self.storage_full) else "PAUSED"
        )
