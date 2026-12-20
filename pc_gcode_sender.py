import sys
import time
import threading
import serial
import serial.tools.list_ports

# ==============================================================================
# PC-OLDALI G-KÓD STREAMER (Raspberry Pi Pico CNC vezérlőhöz)
# Követelmény: pip install pyserial
# ==============================================================================

# Ha None, a szkript automatikusan megkeresi a Raspberry Pi Pico soros portját.
# Kézzel is megadható, pl.: "COM5" (Windows) vagy "/dev/ttyACM0" (Linux)
SERIAL_PORT = None
BAUD_RATE = 115200

# Hány sor lehet egyszerre "úton" a Pico ring bufferében nyugtázás nélkül.
# A Pico oldalán RING_BUFFER_SIZE = 64 van, ezért 32-48 biztonságos érték.
MAX_IN_FLIGHT_LINES = 32

def find_pico_port():
    """Automatikusan megkeresi a csatlakoztatott Raspberry Pi Pico soros portját."""
    ports = serial.tools.list_ports.comports()
    for p in ports:
        # Raspberry Pi Pico USB VID: 0x2E8A
        if p.vid == 0x2E8A or "Pico" in (p.description or "") or "ACM" in p.device:
            return p.device
    if ports:
        print("Elérhető soros portok:")
        for p in ports:
            print(f"  - {p.device}: {p.description}")
    return None

class GCodeStreamer:
    def __init__(self, port, baudrate=115200):
        self.ser = serial.Serial(port, baudrate, timeout=0.1)
        self.in_flight = 0
        self.lock = threading.Lock()
        self.running = True
        self.alarm_triggered = False
        self.last_status = ""

        # Háttérszál a Pico válaszainak ('ok', 'ALARM', '<Run|...>') olvasására
        self.rx_thread = threading.Thread(target=self._reader_loop, daemon=True)
        self.rx_thread.start()

    def _reader_loop(self):
        while self.running:
            try:
                if self.ser.in_waiting > 0:
                    raw = self.ser.readline().decode("utf-8", errors="ignore").strip()
                    if not raw:
                        continue
                    if raw == "ok":
                        with self.lock:
                            if self.in_flight > 0:
                                self.in_flight -= 1
                    elif raw.startswith("ALARM") or raw.startswith("error"):
                        print(f"\n[PICO HIBA] {raw}")
                        self.alarm_triggered = True
                    elif raw.startswith("<") and raw.endswith(">"):
                        self.last_status = raw
                    else:
                        print(f"\n[PICO] {raw}")
                else:
                    time.sleep(0.002)
            except Exception as e:
                if self.running:
                    print(f"\n[SOROS OLVASÁSI HIBA] {e}")
                break

    def send_realtime_cmd(self, cmd_char):
        """Valós idejű parancs küldése ('?', '!', '~') a puffer megkerülésével."""
        self.ser.write((cmd_char + "\n").encode("utf-8"))
        self.ser.flush()

    def stream_file(self, filepath):
        with open(filepath, "r", encoding="utf-8") as f:
            lines = f.readlines()

        # Üres sorok és tiszta kommentek előszűrése a pontos százalékszámításhoz
        clean_lines = []
        for l in lines:
            stripped = l.split(";")[0].strip()
            if stripped and not stripped.startswith("("):
                clean_lines.append(stripped)

        total = len(clean_lines)
        print(f"Fájl betöltve: {filepath} ({total} végrehajtandó G-kód sor)")
        print("Streamelés indítása... (Ctrl+C = vészleállítás és kilépés)\n")

        start_time = time.time()
        last_status_poll = 0.0

        try:
            for idx, line in enumerate(clean_lines, start=1):
                # Várakozás, ha megtelt a Pico ring buffer ablaka
                while True:
                    if self.alarm_triggered:
                        print("\nStreamelés megszakítva vészleállítás miatt!")
                        return

                    with self.lock:
                        can_send = self.in_flight < MAX_IN_FLIGHT_LINES

                    if can_send:
                        break

                    # Miközben várunk a pufferre, 0.5 mp-enként lekérdezzük a pozíciót ('?')
                    now = time.time()
                    if now - last_status_poll > 0.5:
                        self.send_realtime_cmd("?")
                        last_status_poll = now
                        pct = (idx / total) * 100.0
                        sys.stdout.write(f"\rHaladás: {idx}/{total} ({pct:.1f}%) | {self.last_status}    ")
                        sys.stdout.flush()

                    time.sleep(0.005)

                # Sor elküldése a Pico-nak
                with self.lock:
                    self.in_flight += 1
                self.ser.write((line + "\n").encode("utf-8"))

                # Időszakos státuszfrissítés küldés közben is
                now = time.time()
                if now - last_status_poll > 0.5:
                    self.send_realtime_cmd("?")
                    last_status_poll = now
                    pct = (idx / total) * 100.0
                    sys.stdout.write(f"\rHaladás: {idx}/{total} ({pct:.1f}%) | {self.last_status}    ")
                    sys.stdout.flush()

            # Megvárjuk, amíg az összes beküldött sorra megérkezik az 'ok', és lefut a mozgás
            print("\nMinden sor elküldve, várakozás a mozgás befejezésére...")
            while True:
                if self.alarm_triggered:
                    break
                with self.lock:
                    rem = self.in_flight
                self.send_realtime_cmd("?")
                time.sleep(0.3)
                sys.stdout.write(f"\rHátralévő nyugták: {rem} | {self.last_status}    ")
                sys.stdout.flush()
                if rem == 0 and "Buf:0/" in self.last_status:
                    break

            elapsed = time.time() - start_time
            print(f"\n\nKész! Teljes futási idő: {elapsed:.2f} másodperc.")

        except KeyboardInterrupt:
            print("\n\nFelhasználói megszakítás (Ctrl+C)! Vészleállítás ('!') küldése...")
            self.send_realtime_cmd("!")
            time.sleep(0.2)

    def close(self):
        self.running = False
        time.sleep(0.05)
        if self.ser.is_open:
            self.ser.close()

# ==============================================================================
# INDÍTÁS PARANCSSORBÓL: python pc_gcode_sender.py munkadarab.gcode [COM5]
# ==============================================================================
if __name__ == "__main__":
    if len(sys.argv) < 2:
        print("Használat: python pc_gcode_sender.py <fajlnev.gcode> [PORT]")
        print("Példa:     python pc_gcode_sender.py teszt.gcode COM5")
        sys.exit(1)

    gcode_file = sys.argv[1]
    port = sys.argv[2] if len(sys.argv) >= 3 else (SERIAL_PORT or find_pico_port())

    if not port:
        print("HIBA: Nem található Raspberry Pi Pico soros port! Add meg kézzel (pl. COM5).")
        sys.exit(1)

    print(f"Csatlakozás a Pico-hoz: {port} ({BAUD_RATE} baud)...")
    streamer = GCodeStreamer(port, BAUD_RATE)
    time.sleep(0.5)  # Rövid várakozás a port stabilizálódására
    try:
        streamer.stream_file(gcode_file)
    finally:
        streamer.close()
