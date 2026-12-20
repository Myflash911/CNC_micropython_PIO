import sys
import time
import threading
import tkinter as tk
from tkinter import ttk, filedialog, messagebox
import serial
import serial.tools.list_ports

# ==============================================================================
# PC-SIDE GRAPHICAL CNC CONTROL PANEL (Tkinter + PySerial)
# For Raspberry Pi Pico 3-Axis CNC Controller
#
# Open Source (MIT License) - Created for Educational & Demonstration Purposes
# Requirement: pip install pyserial
# ==============================================================================

BAUD_RATE = 115200
MAX_IN_FLIGHT_LINES = 32  # Safe window for the Pico's 64-line ring buffer

class CNCControlGUI:
    def __init__(self, root):
        self.root = root
        self.root.title("RP2040 Pico 3-Axis CNC Controller (Demo)")
        self.root.geometry("760x600")
        self.root.resizable(False, False)

        # Serial & Streaming State
        self.serial_conn = None
        self.is_connected = False
        self.is_streaming = False
        self.stop_streaming_flag = False
        self.alarm_triggered = False
        self.in_flight_count = 0
        self.lock = threading.Lock()

        # GUI Variables
        self.port_var = tk.StringVar()
        self.status_var = tk.StringVar(value="DISCONNECTED")
        self.pos_x_var = tk.StringVar(value="0.000")
        self.pos_y_var = tk.StringVar(value="0.000")
        self.pos_z_var = tk.StringVar(value="0.000")
        self.buf_var = tk.StringVar(value="0 / 64")

        self.jog_step_var = tk.DoubleVar(value=10.0)
        self.jog_feed_var = tk.IntVar(value=3000)
        self.pwm_power_var = tk.IntVar(value=500)
        self.mdi_cmd_var = tk.StringVar()
        self.file_path_var = tk.StringVar(value="No file selected...")
        self.progress_var = tk.DoubleVar(value=0.0)
        self.progress_text_var = tk.StringVar(value="Idle")

        self.loaded_gcode_lines = []

        self._build_ui()
        self._refresh_ports()
        self._start_status_poller()

    def _build_ui(self):
        pad = {"padx": 8, "pady": 5}

        # 0. Demo Notice Banner
        banner = tk.Label(
            self.root,
            text="OPEN SOURCE (MIT) | DEMO & EDUCATIONAL USE ONLY - SUPERVISE MACHINE AT ALL TIMES",
            bg="#333333", fg="#ffcc00", font=("Arial", 8, "bold"), pady=3
        )
        banner.pack(fill="x")

        # 1. Connection Bar
        conn_frame = ttk.LabelFrame(self.root, text="Connection")
        conn_frame.pack(fill="x", **pad)

        ttk.Label(conn_frame, text="Port:").pack(side="left", padx=5, pady=5)
        self.port_combo = ttk.Combobox(conn_frame, textvariable=self.port_var, width=25, state="readonly")
        self.port_combo.pack(side="left", padx=5, pady=5)

        ttk.Button(conn_frame, text="Refresh", command=self._refresh_ports).pack(side="left", padx=3)
        self.connect_btn = ttk.Button(conn_frame, text="Connect", command=self._toggle_connection)
        self.connect_btn.pack(side="left", padx=5)

        ttk.Label(conn_frame, text="State:").pack(side="left", padx=(20, 5))
        self.status_lbl = ttk.Label(conn_frame, textvariable=self.status_var, font=("Arial", 10, "bold"), foreground="gray")
        self.status_lbl.pack(side="left", padx=5)

        ttk.Label(conn_frame, text="Buffer:").pack(side="right", padx=(5, 10))
        ttk.Label(conn_frame, textvariable=self.buf_var, font=("Consolas", 10)).pack(side="right")

        # 2. Middle Container (DRO + Jogging + Safety/Spindle)
        mid_frame = ttk.Frame(self.root)
        mid_frame.pack(fill="x", **pad)

        # 2A. Digital Readout (DRO)
        dro_frame = ttk.LabelFrame(mid_frame, text="Machine Position (DRO)")
        dro_frame.pack(side="left", fill="both", expand=True, padx=(0, 5))

        for axis, var in [("X", self.pos_x_var), ("Y", self.pos_y_var), ("Z", self.pos_z_var)]:
            row = ttk.Frame(dro_frame)
            row.pack(fill="x", padx=10, pady=6)
            ttk.Label(row, text=f"{axis}:", font=("Arial", 14, "bold"), width=3).pack(side="left")
            ttk.Label(row, textvariable=var, font=("Consolas", 16, "bold"), foreground="#0055aa").pack(side="left")
            ttk.Label(row, text="mm", font=("Arial", 10)).pack(side="right")

        # 2B. Manual Jog Controls
        jog_frame = ttk.LabelFrame(mid_frame, text="Manual Jogging")
        jog_frame.pack(side="left", fill="both", expand=True, padx=5)

        grid = ttk.Frame(jog_frame)
        grid.pack(pady=5)

        # XY Pad
        ttk.Button(grid, text="Y+", width=6, command=lambda: self._jog("Y", 1)).grid(row=0, column=1, padx=2, pady=2)
        ttk.Button(grid, text="X-", width=6, command=lambda: self._jog("X", -1)).grid(row=1, column=0, padx=2, pady=2)
        ttk.Button(grid, text="HOME", width=6, command=lambda: self._send_line("G28")).grid(row=1, column=1, padx=2, pady=2)
        ttk.Button(grid, text="X+", width=6, command=lambda: self._jog("X", 1)).grid(row=1, column=2, padx=2, pady=2)
        ttk.Button(grid, text="Y-", width=6, command=lambda: self._jog("Y", -1)).grid(row=2, column=1, padx=2, pady=2)

        # Z Buttons
        ttk.Button(grid, text="Z+", width=6, command=lambda: self._jog("Z", 1)).grid(row=0, column=3, padx=(15, 2), pady=2)
        ttk.Button(grid, text="Z-", width=6, command=lambda: self._jog("Z", -1)).grid(row=2, column=3, padx=(15, 2), pady=2)

        # Step Size & Feedrate
        step_row = ttk.Frame(jog_frame)
        step_row.pack(fill="x", padx=8, pady=4)
        ttk.Label(step_row, text="Step (mm):").pack(side="left")
        for val in [0.1, 1.0, 10.0, 50.0]:
            ttk.Radiobutton(step_row, text=str(val), variable=self.jog_step_var, value=val).pack(side="left", padx=2)

        feed_row = ttk.Frame(jog_frame)
        feed_row.pack(fill="x", padx=8, pady=2)
        ttk.Label(feed_row, text="Jog Feed (mm/min):").pack(side="left")
        ttk.Entry(feed_row, textvariable=self.jog_feed_var, width=8).pack(side="right")

        # 2C. Safety & PWM Control
        ctrl_frame = ttk.LabelFrame(mid_frame, text="Safety & Laser/Spindle")
        ctrl_frame.pack(side="left", fill="both", expand=True, padx=(5, 0))

        estop_btn = tk.Button(
            ctrl_frame, text="EMERGENCY STOP (!)", bg="#d90000", fg="white",
            font=("Arial", 10, "bold"), command=self._trigger_estop
        )
        estop_btn.pack(fill="x", padx=8, pady=(6, 4))

        unlock_btn = ttk.Button(ctrl_frame, text="Unlock E-Stop ($X)", command=lambda: self._send_line("$X"))
        unlock_btn.pack(fill="x", padx=8, pady=2)

        ttk.Separator(ctrl_frame, orient="horizontal").pack(fill="x", padx=8, pady=6)

        pwm_row = ttk.Frame(ctrl_frame)
        pwm_row.pack(fill="x", padx=8)
        ttk.Label(pwm_row, text="PWM (S0-1000):").pack(side="left")
        ttk.Entry(pwm_row, textvariable=self.pwm_power_var, width=6).pack(side="right")

        pwm_btns = ttk.Frame(ctrl_frame)
        pwm_btns.pack(fill="x", padx=8, pady=4)
        ttk.Button(pwm_btns, text="PWM ON (M3)", command=self._pwm_on).pack(side="left", expand=True, fill="x", padx=(0, 2))
        ttk.Button(pwm_btns, text="OFF (M5)", command=lambda: self._send_line("M5")).pack(side="left", expand=True, fill="x", padx=(2, 0))

        # 3. G-Code File Streaming Section
        file_frame = ttk.LabelFrame(self.root, text="G-Code File Streaming")
        file_frame.pack(fill="x", **pad)

        f_top = ttk.Frame(file_frame)
        f_top.pack(fill="x", padx=8, pady=4)
        ttk.Button(f_top, text="Browse .gcode...", command=self._browse_file).pack(side="left")
        ttk.Label(f_top, textvariable=self.file_path_var).pack(side="left", padx=8)

        f_bot = ttk.Frame(file_frame)
        f_bot.pack(fill="x", padx=8, pady=4)
        self.start_btn = ttk.Button(f_bot, text="Start Job", command=self._start_job)
        self.start_btn.pack(side="left", padx=(0, 5))
        self.pause_btn = ttk.Button(f_bot, text="Resume (~)", command=lambda: self._send_realtime("~"))
        self.pause_btn.pack(side="left", padx=5)

        self.progress_bar = ttk.Progressbar(f_bot, variable=self.progress_var, maximum=100)
        self.progress_bar.pack(side="left", fill="x", expand=True, padx=10)
        ttk.Label(f_bot, textvariable=self.progress_text_var, width=18).pack(side="right")

        # 4. MDI (Manual Data Input) & Serial Console
        console_frame = ttk.LabelFrame(self.root, text="Manual G-Code Command (MDI) & Console Log")
        console_frame.pack(fill="both", expand=True, **pad)

        mdi_row = ttk.Frame(console_frame)
        mdi_row.pack(fill="x", padx=8, pady=4)
        self.mdi_entry = ttk.Entry(mdi_row, textvariable=self.mdi_cmd_var)
        self.mdi_entry.pack(side="left", fill="x", expand=True, padx=(0, 5))
        self.mdi_entry.bind("<Return>", lambda e: self._send_mdi())
        ttk.Button(mdi_row, text="Send", command=self._send_mdi).pack(side="right")

        self.log_text = tk.Text(console_frame, height=8, state="disabled", font=("Consolas", 9), bg="#1e1e1e", fg="#d4d4d4")
        self.log_text.pack(fill="both", expand=True, padx=8, pady=(0, 6))

    # ==========================================================================
    # SERIAL CONNECTION & BACKGROUND READER
    # ==========================================================================
    def _refresh_ports(self):
        ports = serial.tools.list_ports.comports()
        port_list = [p.device for p in ports]
        self.port_combo["values"] = port_list
        # Auto-select Pico if found
        for p in ports:
            if p.vid == 0x2E8A or "Pico" in (p.description or "") or "ACM" in p.device:
                self.port_var.set(p.device)
                return
        if port_list:
            self.port_var.set(port_list[0])

    def _toggle_connection(self):
        if not self.is_connected:
            port = self.port_var.get()
            if not port:
                messagebox.showwarning("Port Error", "Please select a serial port first.")
                return
            try:
                self.serial_conn = serial.Serial(port, BAUD_RATE, timeout=0.1)
                self.is_connected = True
                self.alarm_triggered = False
                self.in_flight_count = 0
                self.connect_btn.config(text="Disconnect")
                self.status_var.set("CONNECTED")
                self.status_lbl.config(foreground="green")
                self._log(f"Connected to {port} at {BAUD_RATE} baud.")
                threading.Thread(target=self._serial_reader_loop, daemon=True).start()
            except Exception as exc:
                messagebox.showerror("Connection Failed", str(exc))
        else:
            self._disconnect()

    def _disconnect(self):
        self.stop_streaming_flag = True
        self.is_connected = False
        time.sleep(0.05)
        if self.serial_conn and self.serial_conn.is_open:
            self.serial_conn.close()
        self.connect_btn.config(text="Connect")
        self.status_var.set("DISCONNECTED")
        self.status_lbl.config(foreground="gray")
        self._log("Disconnected.")

    def _serial_reader_loop(self):
        while self.is_connected:
            try:
                if self.serial_conn and self.serial_conn.in_waiting > 0:
                    line = self.serial_conn.readline().decode("utf-8", errors="ignore").strip()
                    if not line:
                        continue
                    if line == "ok":
                        with self.lock:
                            if self.in_flight_count > 0:
                                self.in_flight_count -= 1
                    elif line.startswith("<") and line.endswith(">"):
                        self._parse_status_report(line)
                    elif line.startswith("ALARM") or line.startswith("error"):
                        self.alarm_triggered = True
                        self.root.after(0, self._log, f"[PICO ALERT] {line}")
                    else:
                        self.root.after(0, self._log, f"[PICO] {line}")
                else:
                    time.sleep(0.005)
            except Exception as exc:
                if self.is_connected:
                    self.root.after(0, self._log, f"[SERIAL ERROR] {exc}")
                    self.root.after(0, self._disconnect)
                break

    def _parse_status_report(self, report):
        # Expected format: <Run|MPos:10.000,20.000,0.000|Buf:0/64>
        try:
            inner = report[1:-1]
            parts = inner.split("|")
            state = parts[0]
            mpos = parts[1].replace("MPos:", "").split(",")
            buf = parts[2].replace("Buf:", "")

            def update_ui():
                self.status_var.set(state.upper())
                color = "red" if state == "Alarm" else ("orange" if state == "Hold" else "green")
                self.status_lbl.config(foreground=color)
                self.pos_x_var.set(mpos[0])
                self.pos_y_var.set(mpos[1])
                self.pos_z_var.set(mpos[2])
                self.buf_var.set(buf)

            self.root.after(0, update_ui)
        except Exception:
            pass

    def _start_status_poller(self):
        if self.is_connected:
            self._send_realtime("?")
        self.root.after(300, self._start_status_poller)

    # ==========================================================================
    # COMMAND SENDING & CONTROLS
    # ==========================================================================
    def _send_realtime(self, char):
        if self.is_connected and self.serial_conn:
            try:
                self.serial_conn.write((char + "\n").encode("utf-8"))
                self.serial_conn.flush()
            except Exception:
                pass

    def _send_line(self, line):
        if not self.is_connected:
            self._log("Not connected to Pico!")
            return
        with self.lock:
            self.in_flight_count += 1
        self.serial_conn.write((line.strip() + "\n").encode("utf-8"))
        self._log(f"> {line.strip()}")

    def _jog(self, axis, direction):
        if self.is_streaming:
            return
        step = self.jog_step_var.get() * direction
        feed = self.jog_feed_var.get()
        # Switch to relative (G91), move, then restore absolute (G90)
        self._send_line("G91")
        self._send_line(f"G1 {axis}{step:.3f} F{feed}")
        self._send_line("G90")

    def _trigger_estop(self):
        self.stop_streaming_flag = True
        self.alarm_triggered = True
        self._send_realtime("!")
        self._log("!!! EMERGENCY STOP SENT (!) !!!")

    def _pwm_on(self):
        power = self.pwm_power_var.get()
        self._send_line(f"M3 S{power}")

    def _send_mdi(self):
        cmd = self.mdi_cmd_var.get().strip()
        if cmd:
            self._send_line(cmd)
            self.mdi_cmd_var.set("")

    def _log(self, msg):
        self.log_text.config(state="normal")
        self.log_text.insert("end", msg + "\n")
        self.log_text.see("end")
        self.log_text.config(state="disabled")

    # ==========================================================================
    # G-CODE FILE STREAMING
    # ==========================================================================
    def _browse_file(self):
        filepath = filedialog.askopenfilename(
            title="Select G-Code File",
            filetypes=[("G-Code Files", "*.gcode *.nc *.ngc *.txt"), ("All Files", "*.*")]
        )
        if not filepath:
            return
        self.file_path_var.set(filepath)
        with open(filepath, "r", encoding="utf-8") as f:
            raw_lines = f.readlines()

        self.loaded_gcode_lines = []
        for raw in raw_lines:
            cleaned = raw.split(";")[0].strip()
            if cleaned and not cleaned.startswith("("):
                self.loaded_gcode_lines.append(cleaned)

        self.progress_var.set(0)
        self.progress_text_var.set(f"Ready ({len(self.loaded_gcode_lines)} lines)")
        self._log(f"Loaded {len(self.loaded_gcode_lines)} G-code lines from file.")

    def _start_job(self):
        if not self.is_connected:
            messagebox.showwarning("Not Connected", "Connect to the Pico first.")
            return
        if not self.loaded_gcode_lines:
            messagebox.showwarning("No File", "Please load a .gcode file first.")
            return
        if self.is_streaming:
            return

        self.is_streaming = True
        self.stop_streaming_flag = False
        self.alarm_triggered = False
        self.start_btn.config(state="disabled")
        threading.Thread(target=self._stream_worker, daemon=True).start()

    def _stream_worker(self):
        total = len(self.loaded_gcode_lines)
        start_time = time.time()
        self.root.after(0, self._log, "--- Job Started ---")

        for idx, line in enumerate(self.loaded_gcode_lines, start=1):
            while True:
                if self.stop_streaming_flag or self.alarm_triggered or not self.is_connected:
                    self.root.after(0, self._finish_job, "Job Aborted")
                    return
                with self.lock:
                    can_send = self.in_flight_count < MAX_IN_FLIGHT_LINES
                if can_send:
                    break
                time.sleep(0.005)

            with self.lock:
                self.in_flight_count += 1
            self.serial_conn.write((line + "\n").encode("utf-8"))

            if idx % 5 == 0 or idx == total:
                pct = (idx / total) * 100.0
                self.root.after(0, self._update_progress, pct, f"{idx}/{total} ({pct:.1f}%)")

        # Wait for remaining acknowledgments and motion completion
        while not self.stop_streaming_flag and not self.alarm_triggered and self.is_connected:
            with self.lock:
                rem = self.in_flight_count
            if rem == 0 and self.buf_var.get().startswith("0/"):
                break
            time.sleep(0.1)

        elapsed = time.time() - start_time
        self.root.after(0, self._log, f"--- Job Completed in {elapsed:.2f}s ---")
        self.root.after(0, self._finish_job, "Completed")

    def _update_progress(self, pct, text):
        self.progress_var.set(pct)
        self.progress_text_var.set(text)

    def _finish_job(self, status_text):
        self.is_streaming = False
        self.start_btn.config(state="normal")
        self.progress_text_var.set(status_text)

if __name__ == "__main__":
    root = tk.Tk()
    app = CNCControlGUI(root)
    root.mainloop()
