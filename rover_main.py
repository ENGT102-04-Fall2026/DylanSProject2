import time, math, struct, neopixel
from machine import Pin, PWM, I2C
from nonblocking_commands import get_command

RUDDER_US = {"LEFT": 600, "CENTER": 1300, "RIGHT": 2000}
OBSTACLE_MM, OBSTACLE_CLEAR_MM = 200, 250
TILT_DEG, TILT_CLEAR_DEG = 30, 25
ROT_RATE_DPS, ROT_EVENT_DEG = 40, 60
OBSTACLE_BEEPS = ((2500, 100), (0, 100)) * 3
TILT_BEEPS = ((600, 400), (0, 200)) * 2

i2c = I2C(0, sda=Pin(8), scl=Pin(9), freq=400000)
servo = PWM(Pin(4), freq=50)
buzzer = PWM(Pin(15), freq=1000)
buzzer.duty_u16(0)
led = neopixel.NeoPixel(Pin(46), 1)

s = {"mm": None, "lux": None, "tilt": None, "tilted": False, "obstacle": False,
     "rot": "none", "rudder": "CENTER", "lights": False}
tof = imu_addr = None
light_ok = False
last_mm, last_mm_t = None, 0
beeps, beep_end = [], 0
rot_total, rot_motion_t, rot_event_t, gz_bias = 0.0, 0, 0, 0.0


def set_rudder(direction):
    servo.duty_u16(int(RUDDER_US[direction] / 20000 * 65535))
    s["rudder"] = direction


def set_lights(on):
    led[0] = (60, 60, 60) if on else (0, 0, 0)
    led.write()
    s["lights"] = on


def setup_sensors():
    global tof, imu_addr, light_ok
    found = i2c.scan()
    print("I2C:", [hex(a) for a in found])
    try:
        try:
            from vl53l1x import VL53L1X
            tof = ("plain", VL53L1X(i2c))
        except ImportError:
            import qwiic_i2c, qwiic_vl53l1x
            t = qwiic_vl53l1x.QwiicVL53L1X(i2c_driver=qwiic_i2c.get_i2c_driver(sda=8, scl=9, freq=400000))
            t.sensor_init()
            t.start_ranging()
            tof = ("qwiic", t)
        print("Distance OK")
    except Exception as e:
        print("Distance FAILED:", e)
    try:
        i2c.writeto_mem(0x10, 0x00, b"\x00\x00")
        light_ok = True
        print("Light OK")
    except Exception as e:
        print("Light FAILED:", e)
    for addr in (0x6B, 0x6A):
        if addr in found and i2c.readfrom_mem(addr, 0x0F, 1)[0] == 0x6B:
            for reg, val in ((0x12, 0x44), (0x10, 0x40), (0x11, 0x44)):
                i2c.writeto_mem(addr, reg, bytes((val,)))
            imu_addr = addr
            print("IMU OK")
    if imu_addr is None:
        print("IMU FAILED")
    time.sleep_ms(150)


def read_distance():
    global last_mm, last_mm_t
    if tof is None:
        return None
    kind, t = tof
    now = time.ticks_ms()
    try:
        if kind == "plain":
            mm = t.read()
        elif t.check_for_data_ready():
            mm = t.get_distance()
            t.clear_interrupt()
        else:
            return last_mm if time.ticks_diff(now, last_mm_t) < 500 else None
    except Exception:
        return None
    last_mm = mm if mm and 0 < mm <= 4000 else None
    last_mm_t = now
    return last_mm


def read_lux():
    if not light_ok:
        return None
    try:
        d = i2c.readfrom_mem(0x10, 0x04, 2)
        return (d[0] | d[1] << 8) * 0.0576
    except Exception:
        return None


def read_imu():
    if imu_addr is None:
        return None
    try:
        gx, gy, gz, ax, ay, az = struct.unpack("<hhhhhh", i2c.readfrom_mem(imu_addr, 0x22, 12))
        return ax * 0.000061, ay * 0.000061, az * 0.000061, gz * 0.0175
    except Exception:
        return None


def calibrate_gyro():
    print("Calibrating gyro, keep still...")
    vals = []
    for _ in range(100):
        r = read_imu()
        if r:
            vals.append(r[3])
        time.sleep_ms(10)
    return sum(vals) / len(vals) if vals else 0.0


def beep(pattern):
    beeps.extend(pattern)


def update_buzzer(now):
    global beep_end
    if time.ticks_diff(now, beep_end) >= 0:
        if beeps:
            f, ms = beeps.pop(0)
            if f:
                buzzer.freq(f)
            buzzer.duty_u16(32768 if f else 0)
            beep_end = time.ticks_add(now, ms)
        else:
            buzzer.duty_u16(0)


def check_obstacle():
    mm = s["mm"]
    if mm is None:
        return
    if not s["obstacle"] and mm < OBSTACLE_MM:
        s["obstacle"] = True
        beep(OBSTACLE_BEEPS)
        print("!! OBSTACLE WARNING: %d mm (limit %d mm)" % (int(mm), OBSTACLE_MM))
    elif s["obstacle"] and mm > OBSTACLE_CLEAR_MM:
        s["obstacle"] = False
        print("-- obstacle cleared: %d mm" % int(mm))


def check_tilt(ax, ay, az):
    m = math.sqrt(ax * ax + ay * ay + az * az)
    s["tilt"] = math.degrees(math.acos(max(-1, min(1, az / m)))) if 0.5 < m < 2 else None
    if s["tilt"] is None:
        return
    if not s["tilted"] and s["tilt"] > TILT_DEG:
        s["tilted"] = True
        beep(TILT_BEEPS)
        print("!! TILT WARNING: TILTED %d deg (limit %d deg)" % (int(s["tilt"]), TILT_DEG))
    elif s["tilted"] and s["tilt"] < TILT_CLEAR_DEG:
        s["tilted"] = False
        print("-- back to LEVEL: %d deg" % int(s["tilt"]))


def check_rotation(gz, dt, now):
    global rot_total, rot_motion_t, rot_event_t
    rate = gz - gz_bias
    if abs(rate) > ROT_RATE_DPS:
        rot_total += rate * dt
        rot_motion_t = now
    elif time.ticks_diff(now, rot_motion_t) > 400:
        rot_total = 0.0
    if abs(rot_total) >= ROT_EVENT_DEG and time.ticks_diff(now, rot_event_t) > 1000:
        s["rot"] = "LEFT (CCW)" if rot_total > 0 else "RIGHT (CW)"
        print(">> ROTATION EVENT: turned", s["rot"])
        rot_total, rot_event_t = 0.0, now


def print_status():
    level = "NO DATA" if s["tilt"] is None else "%s %d deg" % ("TILTED" if s["tilted"] else "LEVEL", int(s["tilt"]))
    alerts = [n for n, on in (("OBSTACLE", s["obstacle"]), ("TILT", s["tilted"])) if on]
    print("DIST %s | LIGHT %s | %s | LAST ROT %s | LIGHTS %s | RUDDER %s | ALERTS %s" % (
        "--" if s["mm"] is None else "%d mm" % int(s["mm"]),
        "--" if s["lux"] is None else "%.1f lux" % s["lux"],
        level, s["rot"], "ON" if s["lights"] else "OFF", s["rudder"],
        ", ".join(alerts) or "none"))


def handle_command(cmd):
    if cmd in RUDDER_US:
        set_rudder(cmd)
        print(">> OK: rudder", cmd)
    elif cmd in ("ON", "OFF"):
        set_lights(cmd == "ON")
        print(">> OK: headlights", cmd)
    elif cmd == "STATUS":
        print_status()
    else:
        print(">> ERROR: invalid command '%s' (use LEFT, CENTER, RIGHT, ON, OFF, STATUS)" % cmd)


setup_sensors()
set_rudder("CENTER")
set_lights(False)
gz_bias = calibrate_gyro()
print("Ready. Commands: LEFT, CENTER, RIGHT, ON, OFF, STATUS")

last_imu = last_dist = last_light = last_print = time.ticks_ms()
try:
    while True:
        now = time.ticks_ms()
        if time.ticks_diff(now, last_imu) >= 20:
            r = read_imu()
            if r:
                check_tilt(r[0], r[1], r[2])
                check_rotation(r[3], time.ticks_diff(now, last_imu) / 1000, now)
            else:
                s["tilt"] = None
            last_imu = now
        if time.ticks_diff(now, last_dist) >= 100:
            s["mm"] = read_distance()
            check_obstacle()
            last_dist = now
        if time.ticks_diff(now, last_light) >= 250:
            s["lux"] = read_lux()
            last_light = now
        cmd = get_command()
        if cmd:
            handle_command(cmd)
        update_buzzer(now)
        if time.ticks_diff(now, last_print) >= 1000:
            print_status()
            last_print = now
        time.sleep_ms(5)
except KeyboardInterrupt:
    print("Stopped")
finally:
    buzzer.duty_u16(0)
    set_lights(False)
    set_rudder("CENTER")
    time.sleep_ms(300)
    servo.deinit()
