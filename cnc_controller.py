import math
import array
import rp2
from machine import Pin
import time

# ==============================================================================
# 1. FELHASZNÁLÓI ÉS GÉP BEÁLLÍTÁSOK
# ==============================================================================
MOTION_PROFILE = "scurve"     # Választható: "scurve" vagy "trapez"

STEPS_PER_MM = 80.0           # GT2 szíj (2mm) + 20 fogú pulley + 1/16 mikrolépés
ACCELERATION = 800.0          # Gyorsulás (mm/s^2)
RAPID_FEEDRATE = 12000.0      # G0 gyorsjárati sebesség (mm/perc)
START_SPEED = 5.0             # Indulási sebesség (mm/s)
SLICE_TIME_S = 0.005          # Időszelet hossza előre számoláshoz (5 ms)

# --- Homing (nullpontfelvétel) beállítások ---
HOMING_DIR_X = -1             # -1: negatív irányba van a végállás, +1: pozitív irányba
HOMING_DIR_Y = -1
HOMING_FAST_FEED = 2000.0     # Gyors közelítés (mm/perc)
HOMING_SLOW_FEED = 300.0      # Lassú, pontos tapintás (mm/perc)
HOMING_BACKOFF_MM = 3.0       # Visszalépés távolsága a kapcsolóról (mm)

# --- Lábkiosztás (GPIO) ---
PIN_X_STEP = 2
PIN_X_DIR  = 3
PIN_Y_STEP = 4
PIN_Y_DIR  = 5
PIN_ENABLE = 6                # Driver ENABLE (0 = engedélyezve, 1 = letiltva)

PIN_LIMIT_X = 10              # X végálláskapcsoló (GND-re zár)
PIN_LIMIT_Y = 11              # Y végálláskapcsoló (GND-re zár)
PIN_ESTOP   = 14              # Vészleállító gomb (GND-re zár)
PIN_PAUSE   = 15              # Szünet / Folytatás gomb (GND-re zár)

# --- RP2040 Hardver konstansok ---
PIO_FREQ = 125_000_000
MAX_STEP_FREQ = 500_000.0
FIXED_OVERHEAD = 130
DREQ_PIO0_TX0 = 0
DREQ_PIO0_TX1 = 1

# ==============================================================================
# 2. PIO ASSEMBLY PROGRAM (125 MHz, 1 µs HIGH impulzus)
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

dir_x = Pin(PIN_X_DIR, Pin.OUT)
dir_y = Pin(PIN_Y_DIR, Pin.OUT)
en_pin = Pin(PIN_ENABLE, Pin.OUT, value=0) # Motorok engedélyezése

limit_x = Pin(PIN_LIMIT_X, Pin.IN, Pin.PULL_UP)
limit_y = Pin(PIN_LIMIT_Y, Pin.IN, Pin.PULL_UP)
estop_pin = Pin(PIN_ESTOP, Pin.IN, Pin.PULL_UP)
pause_pin = Pin(PIN_PAUSE, Pin.IN, Pin.PULL_UP)

sm_x.active(1)
sm_y.active(1)

# --- Rendszer és mozgás állapotjelzők ---
estop_triggered = False
is_paused = False
last_pause_ms = 0
absolute_mode = True          # True = G90 (abszolút), False = G91 (relatív)

active_dma_x = None
active_dma_y = None
active_arr_x = None
active_arr_y = None

curr_x = 0.0
curr_y = 0.0
last_f = 3000.0

move_start_x = 0.0
move_start_y = 0.0
move_dir_x = 1
move_dir_y = 1
move_total_steps_x = 0
move_total_steps_y = 0

# ==============================================================================
# 4. POZÍCIÓ MENTÉS ÉS MEGSZAKÍTÁSOK (E-STOP & PAUSE)
# ==============================================================================
def calc_remaining_steps(sm, dma, arr):
    """Kiszámolja a még el NEM végzett lépések számát a DMA, a FIFO és a PIO X regiszteréből."""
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
    """Hardveres VÉSZLEÁLLÍTÁS: leállít, elmenti a megállási pozíciót, majd törli a PIO-t."""
    global estop_triggered, is_paused, curr_x, curr_y

    # 1. Azonnali fizikai leállítás
    en_pin.value(1)
    sm_x.active(0)
    sm_y.active(0)
    if active_dma_x and active_dma_x.active():
        active_dma_x.abort()
    if active_dma_y and active_dma_y.active():
        active_dma_y.abort()

    # 2. Pozíció kiszámítása és mentése MÉG A RESTART ELŐTT
    if not estop_triggered and (move_total_steps_x > 0 or move_total_steps_y > 0):
        rem_x = calc_remaining_steps(sm_x, active_dma_x, active_arr_x)
        rem_y = calc_remaining_steps(sm_y, active_dma_y, active_arr_y)

        done_steps_x = max(0, move_total_steps_x - rem_x)
        done_steps_y = max(0, move_total_steps_y - rem_y)

        curr_x = move_start_x + (move_dir_x * (done_steps_x / STEPS_PER_MM))
        curr_y = move_start_y + (move_dir_y * (done_steps_y / STEPS_PER_MM))

    # 3. PIO regiszterek és FIFO-k törlése
    sm_x.restart()
    sm_y.restart()
    is_paused = False
    estop_triggered = True

def pause_toggle_handler(pin):
    """PAUSE / RESUME: megállítja a léptetést (tartóáram marad!), majd folytatja."""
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
    else:
        sm_x.active(1)
        sm_y.active(1)

estop_pin.irq(trigger=Pin.IRQ_FALLING, handler=emergency_stop_handler)
pause_pin.irq(trigger=Pin.IRQ_FALLING, handler=pause_toggle_handler)

def reset_estop():
    """Vészleállás feloldása (utána ajánlott a home_all() futtatása)."""
    global estop_triggered, is_paused
    if estop_pin.value() == 0:
        print("HIBA: A vészleállító gomb még mindig benyomva van!")
        return False
    estop_triggered = False
    is_paused = False
    en_pin.value(0)
    sm_x.restart()
    sm_y.restart()
    sm_x.active(1)
    sm_y.active(1)
    print(f"Vészleállás feloldva. Utolsó mentett pozíció: X={curr_x:.3f}, Y={curr_y:.3f}")
    return True

# ==============================================================================
# 5. PÁLYATERVEZŐ ÉS DMA STREAMELŐ
# ==============================================================================
def profile_easing(u, profile_type):
    if profile_type == "trapez":
        return u
    elif profile_type == "scurve":
        return 0.5 * (1.0 - math.cos(math.pi * u))
    raise ValueError("Ismeretlen profil! Használd a 'trapez' vagy 'scurve' értéket.")

def plan_motion(steps_x, steps_y, target_speed_mm_s, profile_type):
    total_steps_max = max(steps_x, steps_y)
    distance_mm = total_steps_max / STEPS_PER_MM
    
    max_allowed_speed = MAX_STEP_FREQ / STEPS_PER_MM
    v_cruise = min(target_speed_mm_s, max_allowed_speed)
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

    min_active_steps = min(s for s in (steps_x, steps_y) if s > 0)
    num_slices = max(1, min(min_active_steps, round(total_time / SLICE_TIME_S)))

    buf_x, buf_y = [], []
    done_x, done_y = 0, 0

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
        seg_sx = target_sx - done_x
        seg_sy = target_sy - done_y

        if (steps_x > 0 and seg_sx == 0) or (steps_y > 0 and seg_sy == 0):
            if i < num_slices:
                continue

        seg_dist_mm = max(seg_sx, seg_sy) / STEPS_PER_MM
        seg_time_s = seg_dist_mm / max(v_start, v_curr)
        seg_cycles = round(seg_time_s * PIO_FREQ)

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

    arr_x = array.array('I', buf_x) if buf_x else None
    arr_y = array.array('I', buf_y) if buf_y else None
    return arr_x, arr_y

def run_dma_stream(arr_x, arr_y):
    global active_dma_x, active_dma_y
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

    # Közös szinkron rajtjel (mindkét SM ebben a ciklusban lép tovább a wait(1, irq, 4)-ről)
    rp2.PIO(0).irq(trigger=1 << 4)

    was_paused = False
    while not estop_triggered:
        if is_paused:
            if not was_paused:
                print("SZÜNET (Pause) - Nyomd meg újra a gombot a folytatáshoz...")
                was_paused = True
            time.sleep_ms(20)
            continue
        elif was_paused:
            print("FOLYTATÁS (Resume)...")
            was_paused = False

        dma_busy = (active_dma_x and active_dma_x.active()) or (active_dma_y and active_dma_y.active())
        fifo_busy = (arr_x and sm_x.tx_fifo() > 0) or (arr_y and sm_y.tx_fifo() > 0)
        if not dma_busy and not fifo_busy:
            break
        time.sleep_ms(1)

    if not estop_triggered:
        time.sleep_ms(int(SLICE_TIME_S * 1000) + 2)
        success = True
    else:
        print(f"VÉSZLEÁLLÍTÁS! Mentett megállási pozíció: X={curr_x:.3f} mm, Y={curr_y:.3f} mm")
        success = False

    if active_dma_x:
        active_dma_x.close()
        active_dma_x = None
    if active_dma_y:
        active_dma_y.close()
        active_dma_y = None
    return success

# ==============================================================================
# 6. HOMING (NULLPONTFELVÉTEL) ÉS G-KÓD ÉRTELMEZŐ (G0, G1, G28, G90, G91)
# ==============================================================================
def home_axis(sm, dir_pin, limit_pin, homing_dir):
    if estop_triggered:
        return False

    # 1. Gyors közelítés a végálláskapcsolóig
    dir_pin.value(1 if homing_dir > 0 else 0)
    fast_freq = (HOMING_FAST_FEED / 60.0) * STEPS_PER_MM
    fast_delay = max(0, round(PIO_FREQ / fast_freq) - FIXED_OVERHEAD)

    while limit_pin.value() == 1 and not estop_triggered:
        sm.put(0)
        sm.put(fast_delay)
        rp2.PIO(0).irq(trigger=1 << 4)
        while sm.tx_fifo() > 0 and not estop_triggered:
            pass

    if estop_triggered:
        return False
    time.sleep_ms(100)

    # 2. Visszalépés a kapcsolóról
    dir_pin.value(0 if homing_dir > 0 else 1)
    backoff_steps = round(HOMING_BACKOFF_MM * STEPS_PER_MM)
    sm.put(backoff_steps - 1)
    sm.put(fast_delay)
    rp2.PIO(0).irq(trigger=1 << 4)
    time.sleep_ms(int((HOMING_BACKOFF_MM / (HOMING_FAST_FEED / 60.0)) * 1000) + 50)

    # 3. Lassú, pontos tapintás
    dir_pin.value(1 if homing_dir > 0 else 0)
    slow_freq = (HOMING_SLOW_FEED / 60.0) * STEPS_PER_MM
    slow_delay = max(0, round(PIO_FREQ / slow_freq) - FIXED_OVERHEAD)

    while limit_pin.value() == 1 and not estop_triggered:
        sm.put(0)
        sm.put(slow_delay)
        rp2.PIO(0).irq(trigger=1 << 4)
        while sm.tx_fifo() > 0 and not estop_triggered:
            pass

    return not estop_triggered

def home_all():
    global curr_x, curr_y, absolute_mode
    print("Homing indítása...")
    if not home_axis(sm_x, dir_x, limit_x, HOMING_DIR_X):
        return False
    if not home_axis(sm_y, dir_y, limit_y, HOMING_DIR_Y):
        return False

    curr_x = 0.0
    curr_y = 0.0
    absolute_mode = True
    print("Homing kész! Pozíció nullázva: (0.0, 0.0), mód: G90 (abszolút)")
    return True

def execute_gcode(line):
    global curr_x, curr_y, last_f, absolute_mode
    global active_arr_x, active_arr_y, move_start_x, move_start_y
    global move_dir_x, move_dir_y, move_total_steps_x, move_total_steps_y

    if estop_triggered:
        print("Vészleállítás aktív! Parancs elutasítva:", line)
        return False

    line = line.split(';')[0].strip().upper()
    if not line:
        return True

    parts = line.split()
    move_cmd = None

    for p in parts:
        if p == 'G90':
            absolute_mode = True
        elif p == 'G91':
            absolute_mode = False
        elif p == 'G28':
            return home_all()
        elif p in ('G0', 'G00', 'G1', 'G01'):
            move_cmd = p

    if move_cmd is None:
        return True

    target_x, target_y = curr_x, curr_y
    for p in parts:
        if p.startswith('X'):
            val = float(p[1:])
            target_x = val if absolute_mode else (curr_x + val)
        elif p.startswith('Y'):
            val = float(p[1:])
            target_y = val if absolute_mode else (curr_y + val)
        elif p.startswith('F'):
            last_f = float(p[1:])

    dx = target_x - curr_x
    dy = target_y - curr_y
    if dx == 0 and dy == 0:
        return True

    feedrate = RAPID_FEEDRATE if move_cmd in ('G0', 'G00') else last_f
    target_speed_mm_s = feedrate / 60.0

    steps_x = round(abs(dx) * STEPS_PER_MM)
    steps_y = round(abs(dy) * STEPS_PER_MM)

    if steps_x == 0 and steps_y == 0:
        return True

    arr_x, arr_y = plan_motion(steps_x, steps_y, target_speed_mm_s, MOTION_PROFILE)

    # Mozgás adatainak rögzítése az E-Stop pozíciómentéshez
    active_arr_x, active_arr_y = arr_x, arr_y
    move_start_x, move_start_y = curr_x, curr_y
    move_dir_x = 1 if dx >= 0 else -1
    move_dir_y = 1 if dy >= 0 else -1
    move_total_steps_x, move_total_steps_y = steps_x, steps_y

    dir_x.value(1 if dx >= 0 else 0)
    dir_y.value(1 if dy >= 0 else 0)

    if run_dma_stream(arr_x, arr_y):
        curr_x, curr_y = target_x, target_y
        move_total_steps_x, move_total_steps_y = 0, 0
        return True
    return False

# ==============================================================================
# 7. PÉLDA G-KÓD PROGRAM FUTTATÁSA
# ==============================================================================
gcode_program = [
    "G28",                    # 1. Nullpontfelvétel (végálláskapcsolók)
    "G90",                    # 2. Abszolút mód bekapcsolása
    "G0 X50 Y50",             # 3. Gyorsjárat az (50, 50) pontra
    "G1 X120 Y80 F4000",      # 4. Vágás (120, 80)-ra 4000 mm/perc sebességgel
    "G91",                    # 5. Átváltás relatív módba
    "G1 X20 Y0 F2500",        # 6. +20 mm X irányban -> (140, 80)
    "G1 X0 Y30",              # 7. +30 mm Y irányban -> (140, 110)
    "G90",                    # 8. Vissza abszolút módba
    "G0 X0 Y0"                # 9. Visszatérés a (0, 0) nullpontra
]

print(f"CNC Vezérlő elindítva | Profil: {MOTION_PROFILE}")
for line in gcode_program:
    print("Végrehajtás:", line)
    if not execute_gcode(line):
        break
print("Program vége.")
