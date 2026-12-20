import sys
import uselect
import math
import array
import rp2
from machine import Pin, PWM
import time

# ==============================================================================
# 1. FELHASZNÁLÓI ÉS GÉP BEÁLLÍTÁSOK
# ==============================================================================
MOTION_PROFILE = "scurve"     # Választható: "scurve" vagy "trapez"

# --- Mechanikai áttételek (lépés / mm) ---
STEPS_PER_MM_X = 80.0         # GT2 szíj (2mm) + 20 fogú pulley + 1/16 mikrolépés
STEPS_PER_MM_Y = 80.0         # GT2 szíj (2mm) + 20 fogú pulley + 1/16 mikrolépés
STEPS_PER_MM_Z = 400.0        # pl. T8 trapézmenetes orsó (8mm emelkedés) + 1/16 mikrolépés

ACCELERATION = 800.0          # Gyorsulás (mm/s^2)
RAPID_FEEDRATE_XY = 12000.0   # G0 gyorsjárati sebesség X/Y (mm/perc)
RAPID_FEEDRATE_Z = 1500.0     # G0 gyorsjárati sebesség Z (mm/perc)
START_SPEED = 5.0             # Indulási sebesség (mm/s)
SLICE_TIME_S = 0.005          # Időszelet hossza előre számoláshoz (5 ms)

# --- PWM (Lézer / Orsó) beállítások ---
PWM_FREQ_HZ = 5000            # PWM frekvencia (Hz) - lézerhez 1-20 kHz, orsóhoz 1-5 kHz
PWM_MAX_S = 1000.0            # Maximum S érték (pl. S1000 = 100% kitöltés)

# --- Homing (nullpontfelvétel) beállítások ---
HOMING_DIR_X = -1             # -1: negatív irányba van a végállás, +1: pozitív irányba
HOMING_DIR_Y = -1
HOMING_DIR_Z = 1              # Z általában felfelé (+1) vesz nullpontot
HOMING_FAST_FEED = 2000.0     # Gyors közelítés X/Y (mm/perc)
HOMING_FAST_FEED_Z = 600.0    # Gyors közelítés Z (mm/perc)
HOMING_SLOW_FEED = 300.0      # Lassú, pontos tapintás (mm/perc)
HOMING_BACKOFF_MM = 3.0       # Visszalépés távolsága a kapcsolóról (mm)

# --- Lábkiosztás (GPIO) ---
PIN_X_STEP = 2
PIN_X_DIR  = 3
PIN_Y_STEP = 4
PIN_Y_DIR  = 5
PIN_Z_STEP = 6
PIN_Z_DIR  = 7
PIN_ENABLE = 8                # Driver ENABLE (0 = engedélyezve, 1 = letiltva)
PIN_PWM    = 9                # Lézer / Orsó PWM kimenet

PIN_LIMIT_X = 10              # X végálláskapcsoló (GND-re zár)
PIN_LIMIT_Y = 11              # Y végálláskapcsoló (GND-re zár)
PIN_LIMIT_Z = 12              # Z végálláskapcsoló (GND-re zár)
PIN_ESTOP   = 14              # Vészleállító gomb (GND-re zár)
PIN_PAUSE   = 15              # Szünet / Folytatás gomb (GND-re zár)

# --- USB Ring Buffer beállítások ---
RING_BUFFER_SIZE = 64         # Max tárolt G-kód sorok száma a gyűrűpufferben

# --- RP2040 Hardver konstansok ---
PIO_FREQ = 125_000_000
MAX_STEP_FREQ = 500_000.0
FIXED_OVERHEAD = 130
DREQ_PIO0_TX0 = 0
DREQ_PIO0_TX1 = 1
DREQ_PIO0_TX2 = 2

# ==============================================================================
# 2. PIO ASSEMBLY PROGRAM (125 MHz, 1 µs HIGH impulzus - 3 tengelyre közös)
# ==============================================================================
@rp2.asm_pio(set_init=rp2.PIO.OUT_LOW)
def stepper_stream_pio():
    wait(1, irq, 4)           # Megáll és várja a közös szinkron rajtjelet!
    
    wrap_target()
    pull(block)               # Lépések száma (steps - 1)
    mov(x, osr)
    pull(block)               # Késleltetés (ciklusban)
    mov(isr, osr)
    
    label("step_loop")
    set(pins, 1) [4]          # 1.00 µs HIGH impulzus (125 ciklus)
    set(y, 23)
    label("high_pulse")
    jmp(y_dec, "high_pulse") [4]
    
    set(pins, 0)              # LOW szint
    mov(y, isr)
    label("low_delay")
    jmp(y_dec, "low_delay")
    
    jmp(x_dec, "step_loop")
    wrap()

# ==============================================================================
# 3. HARDVER INICIALIZÁLÁS ÉS ÁLLAPOTVÁLTOZÓK
# ==============================================================================
sm_x = rp2.StateMachine(0, stepper_stream_pio, freq=PIO_FREQ, set_base=Pin(PIN_X_STEP))
sm_y = rp2.StateMachine(1, stepper_stream_pio, freq=PIO_FREQ, set_base=Pin(PIN_Y_STEP))
sm_z = rp2.StateMachine(2, stepper_stream_pio, freq=PIO_FREQ, set_base=Pin(PIN_Z_STEP))

dir_x = Pin(PIN_X_DIR, Pin.OUT)
dir_y = Pin(PIN_Y_DIR, Pin.OUT)
dir_z = Pin(PIN_Z_DIR, Pin.OUT)
en_pin = Pin(PIN_ENABLE, Pin.OUT, value=0)

pwm_out = PWM(Pin(PIN_PWM))
pwm_out.freq(PWM_FREQ_HZ)
pwm_out.duty_u16(0)

limit_x = Pin(PIN_LIMIT_X, Pin.IN, Pin.PULL_UP)
limit_y = Pin(PIN_LIMIT_Y, Pin.IN, Pin.PULL_UP)
limit_z = Pin(PIN_LIMIT_Z, Pin.IN, Pin.PULL_UP)
estop_pin = Pin(PIN_ESTOP, Pin.IN, Pin.PULL_UP)
pause_pin = Pin(PIN_PAUSE, Pin.IN, Pin.PULL_UP)

sm_x.active(1)
sm_y.active(1)
sm_z.active(1)

# --- Rendszer és mozgás állapotjelzők ---
estop_triggered = False
is_paused = False
last_pause_ms = 0
absolute_mode = True          # True = G90 (abszolút), False = G91 (relatív)

spindle_on = False
spindle_power_s = 0.0         # Aktuális S érték (0 .. PWM_MAX_S)

active_dma_x = None
active_dma_y = None
active_dma_z = None
active_arr_x = None
active_arr_y = None
active_arr_z = None

curr_x = 0.0
curr_y = 0.0
curr_z = 0.0
last_f = 3000.0

move_start_x = 0.0
move_start_y = 0.0
move_start_z = 0.0
move_dir_x = 1
move_dir_y = 1
move_dir_z = 1
move_total_steps_x = 0
move_total_steps_y = 0
move_total_steps_z = 0

# ==============================================================================
# 4. USB SOROS RING BUFFER (GYŰRŰPUFFER) ÉS KOMMUNIKÁCIÓ
# ==============================================================================
class GCodeRingBuffer:
    """Fix méretű körkörös puffer a PC-ről USB-n érkező G-kód sorok tárolására."""
    def __init__(self, capacity):
        self.capacity = capacity
        self.buffer = [None] * capacity
        self.head = 0  # Írási mutató
        self.tail = 0  # Olvasási mutató
        self.count = 0

    def is_full(self):
        return self.count == self.capacity

    def is_empty(self):
        return self.count == 0

    def push(self, item):
        if self.is_full():
            return False
        self.buffer[self.head] = item
        self.head = (self.head + 1) % self.capacity
        self.count += 1
        return True

    def pop(self):
        if self.is_empty():
            return None
        item = self.buffer[self.tail]
        self.buffer[self.tail] = None
        self.tail = (self.tail + 1) % self.capacity
        self.count -= 1
        return item

    def clear(self):
        self.head = 0
        self.tail = 0
        self.count = 0
        for i in range(self.capacity):
            self.buffer[i] = None

gcode_ring = GCodeRingBuffer(RING_BUFFER_SIZE)
serial_poll = uselect.poll()
serial_poll.register(sys.stdin, uselect.POLLIN)
serial_rx_line = ""

def poll_usb_serial():
    """
    Nem-blokkoló USB soros beolvasás. Ha van szabad hely a ring bufferben,
    beolvassa a beérkező sorokat és 'ok' nyugtát küld vissza a PC-nek.
    """
    global serial_rx_line
    while not gcode_ring.is_full():
        events = serial_poll.poll(0)
        if not events:
            break
        ch = sys.stdin.read(1)
        if not ch:
            break
        if ch in ('\n', '\r'):
            line = serial_rx_line.strip()
            serial_rx_line = ""
            if line:
                # Valós idejű státuszlekérdezés (GRBL kompatibilis '?')
                if line == '?':
                    state = "Alarm" if estop_triggered else ("Hold" if is_paused else "Run")
                    sys.stdout.write(f"<{state}|MPos:{curr_x:.3f},{curr_y:.3f},{curr_z:.3f}|Buf:{gcode_ring.count}/{RING_BUFFER_SIZE}>\n")
                # Valós idejű vészleállítás ('!') vagy reset ('~')
                elif line == '!':
                    emergency_stop_handler(None)
                elif line == '~' and is_paused:
                    pause_toggle_handler(None)
                else:
                    if gcode_ring.push(line):
                        sys.stdout.write("ok\n")
        else:
            serial_rx_line += ch

# ==============================================================================
# 5. PWM (LÉZER / ORSÓ) VEZÉRLÉS
# ==============================================================================
def update_pwm():
    """Frissíti a hardveres PWM kitöltési tényezőt az állapot és az S érték alapján."""
    if estop_triggered or is_paused or not spindle_on or spindle_power_s <= 0:
        pwm_out.duty_u16(0)
    else:
        clamped_s = min(PWM_MAX_S, max(0.0, spindle_power_s))
        duty = int((clamped_s / PWM_MAX_S) * 65535)
        pwm_out.duty_u16(duty)

# ==============================================================================
# 6. POZÍCIÓ MENTÉS ÉS MEGSZAKÍTÁSOK (E-STOP & PAUSE)
# ==============================================================================
def calc_remaining_steps(sm, dma, arr):
    if arr is None:
        return 0

    rem_steps = 0
    total_words = len(arr)

    dma_rem_words = dma.count if dma else 0
    fifo_rem_words = sm.tx_fifo()
    unstarted_words = dma_rem_words + fifo_rem_words

    start_idx = max(0, total_words - unstarted_words)
    if start_idx % 2 != 0:
        start_idx += 1

    for i in range(start_idx, total_words, 2):
        rem_steps += arr[i] + 1

    if unstarted_words < total_words:
        while sm.rx_fifo() > 0:
            sm.get()
        sm.exec("mov(isr, x)")
        sm.exec("push(noblock)")
        if sm.rx_fifo() > 0:
            x_val = sm.get()
            if x_val < 0x80000000:
                rem_steps += x_val + 1

    return rem_steps

def emergency_stop_handler(pin):
    """Hardveres VÉSZLEÁLLÍTÁS: leállítja a motorokat és a PWM-et, elmenti a pozíciót."""
    global estop_triggered, is_paused, spindle_on, curr_x, curr_y, curr_z

    # 1. Azonnali fizikai leállítás (PWM + Motorok + PIO + DMA)
    pwm_out.duty_u16(0)
    spindle_on = False
    en_pin.value(1)
    sm_x.active(0)
    sm_y.active(0)
    sm_z.active(0)

    if active_dma_x and active_dma_x.active():
        active_dma_x.abort()
    if active_dma_y and active_dma_y.active():
        active_dma_y.abort()
    if active_dma_z and active_dma_z.active():
        active_dma_z.abort()

    # 2. Pozíció kiszámítása és mentése MÉG A RESTART ELŐTT
    if not estop_triggered and (move_total_steps_x > 0 or move_total_steps_y > 0 or move_total_steps_z > 0):
        rem_x = calc_remaining_steps(sm_x, active_dma_x, active_arr_x)
        rem_y = calc_remaining_steps(sm_y, active_dma_y, active_arr_y)
        rem_z = calc_remaining_steps(sm_z, active_dma_z, active_arr_z)

        done_x = max(0, move_total_steps_x - rem_x)
        done_y = max(0, move_total_steps_y - rem_y)
        done_z = max(0, move_total_steps_z - rem_z)

        curr_x = move_start_x + (move_dir_x * (done_x / STEPS_PER_MM_X))
        curr_y = move_start_y + (move_dir_y * (done_y / STEPS_PER_MM_Y))
        curr_z = move_start_z + (move_dir_z * (done_z / STEPS_PER_MM_Z))

    # 3. PIO regiszterek és puffer törlése
    sm_x.restart()
    sm_y.restart()
    sm_z.restart()
    gcode_ring.clear()
    is_paused = False
    estop_triggered = True

def pause_toggle_handler(pin):
    """PAUSE / RESUME: megállítja a léptetést és lekapcsolja a PWM-et, majd folytatja."""
    global is_paused, last_pause_ms
    now = time.ticks_ms()
    if time.ticks_diff(now, last_pause_ms) < 250:
        return
    last_pause_ms = now

    if estop_triggered:
        return

    is_paused = not is_paused
    if is_paused:
        sm_x.active(0)
        sm_y.active(0)
        sm_z.active(0)
        pwm_out.duty_u16(0)   # Szünet alatt a lézer/orsó biztonságosan leáll
    else:
        update_pwm()          # Folytatáskor visszaáll a PWM teljesítmény
        sm_x.active(1)
        sm_y.active(1)
        sm_z.active(1)

estop_pin.irq(trigger=Pin.IRQ_FALLING, handler=emergency_stop_handler)
pause_pin.irq(trigger=Pin.IRQ_FALLING, handler=pause_toggle_handler)

def reset_estop():
    """Vészleállás feloldása (utána ajánlott a G28 homing futtatása)."""
    global estop_triggered, is_paused
    if estop_pin.value() == 0:
        sys.stdout.write("error:E-Stop gomb meg mindig benyomva!\n")
        return False
    estop_triggered = False
    is_paused = False
    en_pin.value(0)
    sm_x.restart()
    sm_y.restart()
    sm_z.restart()
    sm_x.active(1)
    sm_y.active(1)
    sm_z.active(1)
    sys.stdout.write(f"ok:E-Stop feloldva. Mentett pozicio: X={curr_x:.3f}, Y={curr_y:.3f}, Z={curr_z:.3f}\n")
    return True

# ==============================================================================
# 7. 3-TENGELYES PÁLYATERVEZŐ ÉS DMA STREAMELŐ
# ==============================================================================
def profile_easing(u, profile_type):
    if profile_type == "trapez":
        return u
    elif profile_type == "scurve":
        return 0.5 * (1.0 - math.cos(math.pi * u))
    raise ValueError("Ismeretlen profil! Hasznald a 'trapez' vagy 'scurve' erteket.")

def plan_motion_3d(steps_x, steps_y, steps_z, distance_mm, target_speed_mm_s, profile_type):
    """Előre kiszámolja a Trapéz vagy S-görbe 32 bites DMA puffereket mind a 3 tengelyre."""
    # Sebességkorlátozás: egyik tengely sem lépheti túl az 500 kHz-es STEP frekvenciát
    max_freq_x = (steps_x / distance_mm) * target_speed_mm_s if distance_mm > 0 else 0
    max_freq_y = (steps_y / distance_mm) * target_speed_mm_s if distance_mm > 0 else 0
    max_freq_z = (steps_z / distance_mm) * target_speed_mm_s if distance_mm > 0 else 0
    peak_freq = max(max_freq_x, max_freq_y, max_freq_z)

    v_cruise = target_speed_mm_s
    if peak_freq > MAX_STEP_FREQ:
        v_cruise *= (MAX_STEP_FREQ / peak_freq)

    v_start = min(START_SPEED, v_cruise)

    accel_factor = 1.0 if profile_type == "trapez" else 1.5
    accel_dist = accel_factor * (v_cruise**2 - v_start**2) / (2.0 * ACCELERATION)

    if 2.0 * accel_dist > distance_mm:
        accel_dist = distance_mm / 2.0
        v_cruise = math.sqrt(v_start**2 + (2.0 * ACCELERATION * accel_dist) / accel_factor)

    cruise_dist = max(0.0, distance_mm - 2.0 * accel_dist)

    v_avg_ramp = (v_start + v_cruise) / 2.0
    t_accel = accel_dist / v_avg_ramp if accel_dist > 0 else 0.0
    t_cruise = cruise_dist / v_cruise if v_cruise > 0 else 0.0
    total_time = 2.0 * t_accel + t_cruise

    active_steps_list = [s for s in (steps_x, steps_y, steps_z) if s > 0]
    min_active_steps = min(active_steps_list)
    num_slices = max(1, min(min_active_steps, round(total_time / SLICE_TIME_S)))

    buf_x, buf_y, buf_z = [], [], []
    done_x, done_y, done_z = 0, 0, 0
    last_frac = 0.0

    for i in range(1, num_slices + 1):
        t_curr = (i / num_slices) * total_time
        
        if i == num_slices:
            frac_pos = 1.0
            v_curr = v_start
        else:
            if t_curr <= t_accel and t_accel > 0:
                u = t_curr / t_accel
                v_curr = v_start + (v_cruise - v_start) * profile_easing(u, profile_type)
                frac_pos = (u * (v_start + v_curr) / 2.0 * t_accel) / distance_mm
            elif t_curr <= (t_accel + t_cruise):
                v_curr = v_cruise
                frac_pos = (accel_dist + (t_curr - t_accel) * v_cruise) / distance_mm
            else:
                t_dec = t_curr - (t_accel + t_cruise)
                u = min(1.0, t_dec / t_accel) if t_accel > 0 else 1.0
                v_curr = v_cruise - (v_cruise - v_start) * profile_easing(u, profile_type)
                dist_rem = ((1.0 - u) * (v_start + v_curr) / 2.0 * t_accel)
                frac_pos = (distance_mm - dist_rem) / distance_mm

        target_sx = round(steps_x * frac_pos)
        target_sy = round(steps_y * frac_pos)
        target_sz = round(steps_z * frac_pos)

        seg_sx = target_sx - done_x
        seg_sy = target_sy - done_y
        seg_sz = target_sz - done_z

        # Ha bármelyik aktív tengelyre 0 lépés esne, összevonjuk a következő szelettel
        if ((steps_x > 0 and seg_sx == 0) or
            (steps_y > 0 and seg_sy == 0) or
            (steps_z > 0 and seg_sz == 0)):
            if i < num_slices:
                continue

        seg_dist_mm = distance_mm * max(1e-9, (frac_pos - last_frac))
        seg_time_s = seg_dist_mm / max(v_start, v_curr)
        seg_cycles = round(seg_time_s * PIO_FREQ)
        last_frac = frac_pos

        if steps_x > 0 and seg_sx > 0:
            period_x = round(seg_cycles / seg_sx)
            buf_x.append(seg_sx - 1)
            buf_x.append(max(0, period_x - FIXED_OVERHEAD))
            done_x = target_sx

        if steps_y > 0 and seg_sy > 0:
            period_y = round(seg_cycles / seg_sy)
            buf_y.append(seg_sy - 1)
            buf_y.append(max(0, period_y - FIXED_OVERHEAD))
            done_y = target_sy

        if steps_z > 0 and seg_sz > 0:
            period_z = round(seg_cycles / seg_sz)
            buf_z.append(seg_sz - 1)
            buf_z.append(max(0, period_z - FIXED_OVERHEAD))
            done_z = target_sz

    arr_x = array.array('I', buf_x) if buf_x else None
    arr_y = array.array('I', buf_y) if buf_y else None
    arr_z = array.array('I', buf_z) if buf_z else None
    return arr_x, arr_y, arr_z

def run_dma_stream_3d(arr_x, arr_y, arr_z):
    global active_dma_x, active_dma_y, active_dma_z
    if estop_triggered:
        return False

    if arr_x:
        active_dma_x = rp2.DMA()
        ctrl_x = active_dma_x.pack_ctrl(size=2, inc_read=True, inc_write=False, treq_sel=DREQ_PIO0_TX0)
        active_dma_x.config(read=arr_x, write=sm_x, count=len(arr_x), ctrl=ctrl_x, trigger=True)

    if arr_y:
        active_dma_y = rp2.DMA()
        ctrl_y = active_dma_y.pack_ctrl(size=2, inc_read=True, inc_write=False, treq_sel=DREQ_PIO0_TX1)
        active_dma_y.config(read=arr_y, write=sm_y, count=len(arr_y), ctrl=ctrl_y, trigger=True)

    if arr_z:
        active_dma_z = rp2.DMA()
        ctrl_z = active_dma_z.pack_ctrl(size=2, inc_read=True, inc_write=False, treq_sel=DREQ_PIO0_TX2)
        active_dma_z.config(read=arr_z, write=sm_z, count=len(arr_z), ctrl=ctrl_z, trigger=True)

    # KÖZÖS RAJTJEL: X, Y és Z tengely 8 ns-os pontossággal egyszerre indul!
    rp2.PIO(0).irq(trigger=1 << 4)

    while not estop_triggered:
        # Várakozás közben is folyamatosan töltjük az USB ring buffert a háttérben!
        poll_usb_serial()

        if is_paused:
            time.sleep_ms(10)
            continue

        dma_busy = ((active_dma_x and active_dma_x.active()) or
                    (active_dma_y and active_dma_y.active()) or
                    (active_dma_z and active_dma_z.active()))
        fifo_busy = ((arr_x and sm_x.tx_fifo() > 0) or
                     (arr_y and sm_y.tx_fifo() > 0) or
                     (arr_z and sm_z.tx_fifo() > 0))

        if not dma_busy and not fifo_busy:
            break
        time.sleep_ms(1)

    if not estop_triggered:
        time.sleep_ms(int(SLICE_TIME_S * 1000) + 2)
        success = True
    else:
        sys.stdout.write(f"ALARM:E-Stop! Pozicio: X={curr_x:.3f}, Y={curr_y:.3f}, Z={curr_z:.3f}\n")
        success = False

    if active_dma_x:
        active_dma_x.close()
        active_dma_x = None
    if active_dma_y:
        active_dma_y.close()
        active_dma_y = None
    if active_dma_z:
        active_dma_z.close()
        active_dma_z = None
    return success

# ==============================================================================
# 8. HOMING (NULLPONTFELVÉTEL) ÉS G-KÓD ÉRTELMEZŐ (G0, G1, G28, G90, G91, M3, M5)
# ==============================================================================
def home_axis(sm, dir_pin, limit_pin, homing_dir, steps_per_mm, fast_feed):
    if estop_triggered:
        return False

    dir_pin.value(1 if homing_dir > 0 else 0)
    fast_freq = (fast_feed / 60.0) * steps_per_mm
    fast_delay = max(0, round(PIO_FREQ / fast_freq) - FIXED_OVERHEAD)

    while limit_pin.value() == 1 and not estop_triggered:
        poll_usb_serial()
        sm.put(0)
        sm.put(fast_delay)
        rp2.PIO(0).irq(trigger=1 << 4)
        while sm.tx_fifo() > 0 and not estop_triggered:
            pass

    if estop_triggered:
        return False
    time.sleep_ms(100)

    dir_pin.value(0 if homing_dir > 0 else 1)
    backoff_steps = round(HOMING_BACKOFF_MM * steps_per_mm)
    sm.put(backoff_steps - 1)
    sm.put(fast_delay)
    rp2.PIO(0).irq(trigger=1 << 4)
    time.sleep_ms(int((HOMING_BACKOFF_MM / (fast_feed / 60.0)) * 1000) + 50)

    dir_pin.value(1 if homing_dir > 0 else 0)
    slow_freq = (HOMING_SLOW_FEED / 60.0) * steps_per_mm
    slow_delay = max(0, round(PIO_FREQ / slow_freq) - FIXED_OVERHEAD)

    while limit_pin.value() == 1 and not estop_triggered:
        poll_usb_serial()
        sm.put(0)
        sm.put(slow_delay)
        rp2.PIO(0).irq(trigger=1 << 4)
        while sm.tx_fifo() > 0 and not estop_triggered:
            pass

    return not estop_triggered

def home_all():
    """Mind a 3 tengely nullpontfelvétele (először Z emelése a biztonságért, majd X és Y)."""
    global curr_x, curr_y, curr_z, absolute_mode
    if not home_axis(sm_z, dir_z, limit_z, HOMING_DIR_Z, STEPS_PER_MM_Z, HOMING_FAST_FEED_Z):
        return False
    if not home_axis(sm_x, dir_x, limit_x, HOMING_DIR_X, STEPS_PER_MM_X, HOMING_FAST_FEED):
        return False
    if not home_axis(sm_y, dir_y, limit_y, HOMING_DIR_Y, STEPS_PER_MM_Y, HOMING_FAST_FEED):
        return False

    curr_x, curr_y, curr_z = 0.0, 0.0, 0.0
    absolute_mode = True
    return True

def execute_gcode(line):
    global curr_x, curr_y, curr_z, last_f, absolute_mode
    global spindle_on, spindle_power_s
    global active_arr_x, active_arr_y, active_arr_z
    global move_start_x, move_start_y, move_start_z
    global move_dir_x, move_dir_y, move_dir_z
    global move_total_steps_x, move_total_steps_y, move_total_steps_z

    if estop_triggered:
        return False

    # Kommentek (; vagy zárójel) eltávolítása
    line = line.split(';')[0]
    if '(' in line:
        line = line.split('(')[0]
    line = line.strip().upper()
    if not line:
        return True

    parts = line.split()
    move_cmd = None

    # 1. Parancsok és modális váltók beolvasása
    for p in parts:
        if p == 'G90':
            absolute_mode = True
        elif p == 'G91':
            absolute_mode = False
        elif p == 'G28':
            return home_all()
        elif p in ('M3', 'M03', 'M4', 'M04'):
            spindle_on = True
        elif p in ('M5', 'M05'):
            spindle_on = False
            spindle_power_s = 0.0
        elif p.startswith('S'):
            spindle_power_s = float(p[1:])
        elif p.startswith('F'):
            last_f = float(p[1:])
        elif p in ('G0', 'G00', 'G1', 'G01'):
            move_cmd = p
        elif p == '$X':  # GRBL-szerű E-Stop feloldó parancs USB-ről
            return reset_estop()

    # PWM azonnali frissítése (ha M3/M5/S érkezett)
    update_pwm()

    if move_cmd is None:
        return True

    # 2. Célkoordináták kiszámítása
    target_x, target_y, target_z = curr_x, curr_y, curr_z
    for p in parts:
        if p.startswith('X'):
            val = float(p[1:])
            target_x = val if absolute_mode else (curr_x + val)
        elif p.startswith('Y'):
            val = float(p[1:])
            target_y = val if absolute_mode else (curr_y + val)
        elif p.startswith('Z'):
            val = float(p[1:])
            target_z = val if absolute_mode else (curr_z + val)

    dx = target_x - curr_x
    dy = target_y - curr_y
    dz = target_z - curr_z

    distance_mm = math.sqrt(dx*dx + dy*dy + dz*dz)
    if distance_mm == 0:
        return True

    # Sebesség kiválasztása (ha csak Z mozog G0-ban, a Z gyorsjárati sebességet használja)
    if move_cmd in ('G0', 'G00'):
        feedrate = RAPID_FEEDRATE_Z if (dx == 0 and dy == 0) else RAPID_FEEDRATE_XY
    else:
        feedrate = last_f

    target_speed_mm_s = feedrate / 60.0

    steps_x = round(abs(dx) * STEPS_PER_MM_X)
    steps_y = round(abs(dy) * STEPS_PER_MM_Y)
    steps_z = round(abs(dz) * STEPS_PER_MM_Z)

    if steps_x == 0 and steps_y == 0 and steps_z == 0:
        return True

    # 3. 3D pálya előre számolása
    arr_x, arr_y, arr_z = plan_motion_3d(
        steps_x, steps_y, steps_z, distance_mm, target_speed_mm_s, MOTION_PROFILE
    )

    # Mozgás adatainak mentése az E-Stop pozíciószámításhoz
    active_arr_x, active_arr_y, active_arr_z = arr_x, arr_y, arr_z
    move_start_x, move_start_y, move_start_z = curr_x, curr_y, curr_z
    move_dir_x = 1 if dx >= 0 else -1
    move_dir_y = 1 if dy >= 0 else -1
    move_dir_z = 1 if dz >= 0 else -1
    move_total_steps_x, move_total_steps_y, move_total_steps_z = steps_x, steps_y, steps_z

    dir_x.value(1 if dx >= 0 else 0)
    dir_y.value(1 if dy >= 0 else 0)
    dir_z.value(1 if dz >= 0 else 0)

    # 4. Végrehajtás DMA-val és PIO-val
    if run_dma_stream_3d(arr_x, arr_y, arr_z):
        curr_x, curr_y, curr_z = target_x, target_y, target_z
        move_total_steps_x = move_total_steps_y = move_total_steps_z = 0
        return True
    return False

# ==============================================================================
# 9. FŐ VEZÉRLŐCIKLUS (USB RING BUFFER FELDOLGOZÁSA)
# ==============================================================================
def main_loop():
    sys.stdout.write(f"RP2040 3-Axis CNC Ready | Profile: {MOTION_PROFILE} | Buffer: {RING_BUFFER_SIZE}\n")
    while True:
        # 1. Beérkező USB karakterek gyűjtése a ring bufferbe
        poll_usb_serial()

        # 2. Következő G-kód sor kivétele és végrehajtása a ring bufferből
        if not estop_triggered and not is_paused and not gcode_ring.is_empty():
            next_line = gcode_ring.pop()
            if next_line:
                execute_gcode(next_line)
        else:
            time.sleep_ms(1)

if __name__ == "__main__":
    main_loop()
