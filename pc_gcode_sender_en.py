import sys
import time
import threading
import serial
import serial.tools.list_ports

# ==============================================================================
# PC-SIDE G-CODE STREAMER (For Raspberry Pi Pico CNC Controller)
# Requirement: pip install pyserial
# ==============================================================================

# If None, the script automatically detects the Raspberry Pi Pico serial port.
# Can also be set manually, e.g., "COM5" (Windows) or "/dev/ttyACM0" (Linux)
SERIAL_PORT = None
BAUD_RATE = 115200

# Maximum number of lines allowed "in-flight" in the Pico's ring buffer without acknowledgment.
# Since RING_BUFFER_SIZE = 64 on the Pico side, 32-48 is a safe window size.
MAX_IN_FLIGHT_LINES = 32

def find_pico_port():
    """Automatically detects the connected Raspberry Pi Pico serial port."""
    ports = serial.tools.list_ports.comports()
    for port in ports:
        # Raspberry Pi Pico USB VID: 0x2E8A
        if port.vid == 0x2E8A or "Pico" in (port.description or "") or "ACM" in port.device:
            return port.device
    if ports:
        print("Available serial ports:")
        for port in ports:
            print(f"  - {port.device}: {port.description}")
    return None

class GCodeStreamer:
    def __init__(self, port, baudrate=115200):
        self.serial_conn = serial.Serial(port, baudrate, timeout=0.1)
        self.in_flight_count = 0
        self.lock = threading.Lock()
        self.is_running = True
        self.alarm_triggered = False
        self.last_status = ""

        # Background thread for reading Pico responses ('ok', 'ALARM', '<Run|...>')
        self.rx_thread = threading.Thread(target=self._reader_loop, daemon=True)
        self.rx_thread.start()

    def _reader_loop(self):
        while self.is_running:
            try:
                if self.serial_conn.in_waiting > 0:
                    raw_line = self.serial_conn.readline().decode("utf-8", errors="ignore").strip()
                    if not raw_line:
                        continue
                    if raw_line == "ok":
                        with self.lock:
                            if self.in_flight_count > 0:
                                self.in_flight_count -= 1
                    elif raw_line.startswith("ALARM") or raw_line.startswith("error"):
                        print(f"\n[PICO ERROR] {raw_line}")
                        self.alarm_triggered = True
                    elif raw_line.startswith("<") and raw_line.endswith(">"):
                        self.last_status = raw_line
                    else:
                        print(f"\n[PICO] {raw_line}")
                else:
                    time.sleep(0.002)
            except Exception as exc:
                if self.is_running:
                    print(f"\n[SERIAL READ ERROR] {exc}")
                break

    def send_realtime_cmd(self, cmd_char):
        """Sends a real-time command ('?', '!', '~') bypassing the line buffer."""
        self.serial_conn.write((cmd_char + "\n").encode("utf-8"))
        self.serial_conn.flush()

    def stream_file(self, filepath):
        with open(filepath, "r", encoding="utf-8") as file:
            raw_lines = file.readlines()

        # Pre-filter empty lines and pure comments for accurate progress percentage calculation
        clean_lines = []
        for raw_line in raw_lines:
            stripped = raw_line.split(";")[0].strip()
            if stripped and not stripped.startswith("("):
                clean_lines.append(stripped)

        total_lines = len(clean_lines)
        print(f"File loaded: {filepath} ({total_lines} executable G-code lines)")
        print("Starting stream... (Ctrl+C = emergency stop and exit)\n")

        start_time = time.time()
        last_status_poll = 0.0

        try:
            for index, line in enumerate(clean_lines, start=1):
                # Wait if the Pico ring buffer window is full
                while True:
                    if self.alarm_triggered:
                        print("\nStreaming aborted due to emergency stop!")
                        return

                    with self.lock:
                        can_send = self.in_flight_count < MAX_IN_FLIGHT_LINES

                    if can_send:
                        break

                    # While waiting for buffer space, poll position ('?') every 0.5 seconds
                    now = time.time()
                    if now - last_status_poll > 0.5:
                        self.send_realtime_cmd("?")
                        last_status_poll = now
                        progress_pct = (index / total_lines) * 100.0
                        sys.stdout.write(f"\rProgress: {index}/{total_lines} ({progress_pct:.1f}%) | {self.last_status}    ")
                        sys.stdout.flush()

                    time.sleep(0.005)

                # Send G-code line to the Pico
                with self.lock:
                    self.in_flight_count += 1
                self.serial_conn.write((line + "\n").encode("utf-8"))

                # Periodic status update during active transmission
                now = time.time()
                if now - last_status_poll > 0.5:
                    self.send_realtime_cmd("?")
                    last_status_poll = now
                    progress_pct = (index / total_lines) * 100.0
                    sys.stdout.write(f"\rProgress: {index}/{total_lines} ({progress_pct:.1f}%) | {self.last_status}    ")
                    sys.stdout.flush()

            # Wait for all sent lines to be acknowledged ('ok') and motion to finish
            print("\nAll lines sent, waiting for motion to complete...")
            while True:
                if self.alarm_triggered:
                    break
                with self.lock:
                    remaining_acks = self.in_flight_count
                self.send_realtime_cmd("?")
                time.sleep(0.3)
                sys.stdout.write(f"\rPending ACKs: {remaining_acks} | {self.last_status}    ")
                sys.stdout.flush()
                if remaining_acks == 0 and "Buf:0/" in self.last_status:
                    break

            elapsed_time = time.time() - start_time
            print(f"\n\nDone! Total execution time: {elapsed_time:.2f} seconds.")

        except KeyboardInterrupt:
            print("\n\nUser interrupt (Ctrl+C)! Sending emergency stop ('!')...")
            self.send_realtime_cmd("!")
            time.sleep(0.2)

    def close(self):
        self.is_running = False
        time.sleep(0.05)
        if self.serial_conn.is_open:
            self.serial_conn.close()

# ==============================================================================
# COMMAND-LINE ENTRY POINT: python pc_gcode_sender_en.py job.gcode [COM5]
# ==============================================================================
if __name__ == "__main__":
    if len(sys.argv) < 2:
        print("Usage:   python pc_gcode_sender_en.py <filename.gcode> [PORT]")
        print("Example: python pc_gcode_sender_en.py test.gcode COM5")
        sys.exit(1)

    gcode_filepath = sys.argv[1]
    target_port = sys.argv[2] if len(sys.argv) >= 3 else (SERIAL_PORT or find_pico_port())

    if not target_port:
        print("ERROR: Raspberry Pi Pico serial port not found! Specify it manually (e.g., COM5).")
        sys.exit(1)

    print(f"Connecting to Pico on {target_port} ({BAUD_RATE} baud)...")
    streamer = GCodeStreamer(target_port, BAUD_RATE)
    time.sleep(0.5)  # Brief delay to allow the serial connection to stabilize
    try:
        streamer.stream_file(gcode_filepath)
    finally:
        streamer.close()
