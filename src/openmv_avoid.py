# OpenMV Cam H7 Plus Single-Obstacle Avoidance Script (for frozen KPZ-STM32)
# Save onto OpenMV flash as F:/main.py (or run directly from OpenMV IDE).
#
# 4-wire connection (KPZ32 top-left yellow header <-> OpenMV):
#   OpenMV P4  (UART3 TX) -> STM32 PB11 (RX) : sends @V / @S packets
#   OpenMV P5  (UART3 RX) <- STM32 PB10 (TX) : reads $E telemetry
#   OpenMV GND            -> GND
#   OpenMV VIN            -> 5V
#
# Motion Flow:
#   WAIT_KEY1   : Sample wood-floor LAB baseline & wait for Key1 (PA8) arming ($E armed=1)
#   CRUISE      : Drive forward (+vx) while scanning lower-ROI for obstacle box
#   ALIGN       : Brake & center camera onto the detected box
#   ORBIT       : Mecanum orbit around the box (strafe vy + visual closed-loop wz & vx)
#   CLEAR_TURN  : Turn away (head left by default) until front corridor is clear
#   PASS_THROUGH: Drive forward for ~2.5s past the box, then stop cleanly (DONE)

import time
import sensor
import image
from pyb import UART, LED

# ===========================================================================
# TUNABLE PARAMETERS
# ===========================================================================

REQUIRE_KEY1          = True      # Wait for STM32 Key1 (PA8) or PC `exec run`

# Image & ROI (QVGA 320x240 RGB565)
IMG_W                 = 320
IMG_H                 = 240
IMG_CX                = IMG_W // 2

# Near/mid floor ROI (covers red obstacle on floor)
DETECT_ROI            = (10, 80, 300, 155)

# Red obstacle LAB threshold (L_lo, L_hi, A_lo, A_hi, B_lo, B_hi)
# Wood floor / white wall / dark baseboard all have A < 20, so A >= 25 cleanly isolates red.
RED_OBS_THRESH        = (20, 92, 25, 127, -5, 80)

# Obstacle blob filtering
MIN_OBS_PIXELS        = 450
MIN_OBS_W             = 24
MIN_OBS_H             = 24
MIN_OBS_BOT_Y         = 120       # Must reach near/mid floor

# Trigger & Alignment
TRIGGER_BOT_Y         = 165       # Red bag bottom y to start avoidance
TRIGGER_W             = 75        # Alternative width trigger if bot_y >= 145
TRIGGER_FRAMES        = 3
ALIGN_TOL_X           = 20        # px tolerance around IMG_CX
ALIGN_TIMEOUT_MS      = 1200

# Speeds (chosen above static-friction stall band ~440..480)
VX_CRUISE             = 560
VX_PASS               = 560
ORBIT_VY              = 580       # Sideways strafe speed during orbit
ORBIT_KP_WZ           = 2.6       # Visual yaw lock gain: keeps camera aimed at box
ORBIT_WZ_MAX          = 620
ORBIT_WZ_MIN_EFF      = 490       # Minimum effective yaw when |err_x| > deadband
ORBIT_DEADBAND_X      = 10
ORBIT_TARGET_BOT_Y    = 175       # Desired box bottom y during orbit (radius hold)
ORBIT_RADIAL_TOL_Y    = 16
ORBIT_VX_CORRECT      = 480
ORBIT_MIN_MS          = 1300      # Orbit duration (~45-60 deg around box)
ORBIT_MAX_MS          = 1850
ORBIT_LOST_MS         = 400       # Exit orbit early if box lost for this long

# Clear turn & pass-through
AUTO_SIDE             = True      # True: pick left/right by box offset; False: always left
TURN_CLEAR_WZ         = 550       # Turn rate away from box
CLEAR_MIN_MS          = 450
CLEAR_MAX_MS          = 2200
CLEAR_CONFIRM_FRAMES  = 5
CLEAR_CORRIDOR_X0     = 65
CLEAR_CORRIDOR_X1     = 255
CLEAR_CORRIDOR_BOT_Y  = 150

PASS_DURATION_MS      = 7500      # 7~10s forward pass after clearing the obstacle
PASS_EMERG_BOT_Y      = 205       # Emergency stop if another object appears right in front

# ===========================================================================
# HARDWARE & STM32 PROTOCOL BRIDGE
# ===========================================================================

led_r = LED(1)
led_g = LED(2)
led_b = LED(3)


def set_led(r, g, b):
    led_r.on() if r else led_r.off()
    led_g.on() if g else led_g.off()
    led_b.on() if b else led_b.off()


try:
    uart = UART(3, 115200, timeout_char=10, read_buf_len=512)
except TypeError:
    uart = UART(3, 115200, timeout_char=10)

sensor.reset()
sensor.set_pixformat(sensor.RGB565)
sensor.set_framesize(sensor.QVGA)
sensor.skip_frames(time=1500)


def _send_packet(body):
    csum = 0
    for ch in body:
        csum ^= ord(ch)
    uart.write("@%s*%02X\n" % (body, csum))


def send_vel(vx, vy=0, wz=0, ms=0):
    _send_packet("V,%d,%d,%d,%d" % (int(vx), int(vy), int(wz), int(ms)))


def send_sys(sub, val=0):
    _send_packet("S,%d,%d" % (int(sub), int(val)))


class Stm32Link:
    def __init__(self):
        self.rx_buf = b""
        self.armed = False
        self.arm_state = 0
        self.arm_busy = False
        self.holding = False
        self.robot_state = 0
        self.arm_seq = 0
        self.last_rx_ms = 0
        self.has_rx = False

    def poll(self, now_ms):
        n = uart.any()
        if n > 0:
            chunk = uart.read(n)
            if chunk:
                self.rx_buf += bytes(chunk)
                if len(self.rx_buf) > 512:
                    self.rx_buf = self.rx_buf[-256:]

        while True:
            idx = self.rx_buf.find(b"\n")
            if idx < 0:
                break
            raw = self.rx_buf[:idx].strip()
            self.rx_buf = self.rx_buf[idx + 1:]
            self._parse_line(raw, now_ms)

    def _parse_line(self, raw, now_ms):
        pos = -1
        cur = 0
        while True:
            hit = raw.find(b"$E,", cur)
            if hit < 0:
                break
            pos = hit
            cur = hit + 3
        if pos < 0:
            return
        pkt = raw[pos:]
        if len(pkt) < 10 or pkt[-3] != 42:
            return
        star = len(pkt) - 3
        try:
            body = pkt[1:star].decode()
            got_csum = int(pkt[star + 1:].decode(), 16)
        except Exception:
            return
        calc = 0
        for ch in body:
            calc ^= ord(ch)
        if calc != got_csum:
            return
        parts = body.split(",")
        if len(parts) != 7:
            return
        try:
            self.armed = int(parts[1]) != 0
            self.arm_state = int(parts[2])
            self.arm_busy = int(parts[3]) != 0
            self.holding = int(parts[4]) != 0
            self.robot_state = int(parts[5])
            self.arm_seq = int(parts[6])
            self.last_rx_ms = now_ms
            self.has_rx = True
        except Exception:
            return

    def link_ok(self, now_ms):
        return self.has_rx and time.ticks_diff(now_ms, self.last_rx_ms) <= 800


# ===========================================================================
# VISION: HIGH-SATURATION RED OBSTACLE DETECTOR
# ===========================================================================

def detect_obstacle(img):
    """
    Find red obstacle blobs in DETECT_ROI using LAB threshold.
    Returns (best_obs_dict_or_None, all_valid_list).
    """
    blobs = img.find_blobs(
        [RED_OBS_THRESH],
        roi=DETECT_ROI,
        x_stride=2,
        y_stride=2,
        pixels_threshold=MIN_OBS_PIXELS,
        area_threshold=MIN_OBS_PIXELS,
        merge=True,
        margin=14,
    )

    valid = []
    best = None
    best_score = -1
    for b in blobs:
        bw = b.w()
        bh = b.h()
        bx = b.x()
        by = b.y()
        bot_y = by + bh
        if bw < MIN_OBS_W or bh < MIN_OBS_H:
            continue
        if bot_y < MIN_OBS_BOT_Y:
            continue

        # Prefer large, close, near-center obstacles
        cx = b.cx()
        cy = b.cy()
        center_bonus = max(0, 160 - abs(cx - IMG_CX))
        score = b.pixels() + (bot_y - 100) * 18 + center_bonus * 4
        item = {
            "x": bx,
            "y": by,
            "w": bw,
            "h": bh,
            "cx": cx,
            "cy": cy,
            "bot_y": bot_y,
            "pixels": b.pixels(),
        }
        valid.append(item)
        if score > best_score:
            best_score = score
            best = item

    return best, valid


def corridor_has_obstacle(valid_list):
    """Check if any detected obstacle lies inside the front safety corridor."""
    for o in valid_list:
        ox0 = o["x"]
        ox1 = o["x"] + o["w"]
        if ox1 >= CLEAR_CORRIDOR_X0 and ox0 <= CLEAR_CORRIDOR_X1:
            if o["bot_y"] >= CLEAR_CORRIDOR_BOT_Y:
                return True
    return False


def compute_yaw_lock(err_x):
    """
    Visual servo yaw to center obstacle at IMG_CX.
    err_x > 0 (box on right) -> turn right (wz < 0).
    """
    if abs(err_x) <= ORBIT_DEADBAND_X:
        return 0
    mag = int(abs(err_x) * ORBIT_KP_WZ)
    if mag < ORBIT_WZ_MIN_EFF:
        mag = ORBIT_WZ_MIN_EFF
    if mag > ORBIT_WZ_MAX:
        mag = ORBIT_WZ_MAX
    return -mag if err_x > 0 else mag


# ===========================================================================
# MAIN CONTROL LOOP
# ===========================================================================

def main():
    link = Stm32Link()
    clock = time.clock()

    state = "WAIT_KEY1" if REQUIRE_KEY1 else "CRUISE"
    state_ms = time.ticks_ms()
    last_sys_ms = 0
    last_obs_ms = 0
    trigger_cnt = 0
    align_cnt = 0
    clear_cnt = 0
    orbit_dir = 1  # +1 = orbit left (+vy, turn right), -1 = orbit right (-vy, turn left)
    stop_reason = ""

    while True:
        clock.tick()
        now_ms = time.ticks_ms()
        link.poll(now_ms)

        if time.ticks_diff(now_ms, last_sys_ms) >= 300:
            send_sys(1, 0)
            last_sys_ms = now_ms

        img = sensor.snapshot()

        obs, valid_list = detect_obstacle(img)

        # Global safety: if Key1 disarms the robot mid-run, brake and reset to WAIT_KEY1
        if REQUIRE_KEY1 and state not in ("WAIT_KEY1", "DONE") and not link.armed:
            send_sys(0, 0)
            state = "WAIT_KEY1"
            state_ms = now_ms
            trigger_cnt = 0
            align_cnt = 0
            clear_cnt = 0

        vx_cmd = 0
        vy_cmd = 0
        wz_cmd = 0
        elapsed = time.ticks_diff(now_ms, state_ms)

        if state == "WAIT_KEY1":
            set_led(0, 0, 1 if ((now_ms // 250) % 2 == 0) else 0)
            if not REQUIRE_KEY1 or link.armed:
                state = "CRUISE"
                state_ms = now_ms
                trigger_cnt = 0

        elif state == "CRUISE":
            set_led(0, 1, 0)
            vx_cmd = VX_CRUISE
            if obs is not None and (
                obs["bot_y"] >= TRIGGER_BOT_Y
                or (obs["w"] >= TRIGGER_W and obs["bot_y"] >= 145)
            ):
                trigger_cnt += 1
            else:
                trigger_cnt = 0

            if trigger_cnt >= TRIGGER_FRAMES:
                if AUTO_SIDE and obs is not None and obs["cx"] < (IMG_CX - 30):
                    orbit_dir = -1  # Box is already on our left -> orbit right
                else:
                    orbit_dir = 1   # Default -> orbit left
                state = "ALIGN"
                state_ms = now_ms
                align_cnt = 0

        elif state == "ALIGN":
            set_led(0, 1, 1)
            if obs is not None:
                err_x = obs["cx"] - IMG_CX
                if abs(err_x) <= ALIGN_TOL_X:
                    align_cnt += 1
                    wz_cmd = 0
                else:
                    align_cnt = 0
                    wz_cmd = compute_yaw_lock(err_x)
            else:
                align_cnt = 0

            if align_cnt >= 2 or elapsed >= ALIGN_TIMEOUT_MS:
                state = "ORBIT"
                state_ms = now_ms
                last_obs_ms = now_ms

        elif state == "ORBIT":
            set_led(1, 1, 0)
            vy_cmd = orbit_dir * ORBIT_VY
            if obs is not None:
                last_obs_ms = now_ms
                err_x = obs["cx"] - IMG_CX
                wz_cmd = compute_yaw_lock(err_x)

                # Hold radial distance using box bottom y
                if obs["bot_y"] > ORBIT_TARGET_BOT_Y + ORBIT_RADIAL_TOL_Y:
                    vx_cmd = -ORBIT_VX_CORRECT
                elif obs["bot_y"] < ORBIT_TARGET_BOT_Y - ORBIT_RADIAL_TOL_Y:
                    vx_cmd = ORBIT_VX_CORRECT
                else:
                    vx_cmd = 0
            else:
                # Keep gentle arc if momentarily lost
                wz_cmd = -orbit_dir * ORBIT_WZ_MIN_EFF

            lost_ms = time.ticks_diff(now_ms, last_obs_ms)
            if elapsed >= ORBIT_MAX_MS or (elapsed >= ORBIT_MIN_MS) or (
                elapsed >= 600 and lost_ms >= ORBIT_LOST_MS
            ):
                state = "CLEAR_TURN"
                state_ms = now_ms
                clear_cnt = 0

        elif state == "CLEAR_TURN":
            set_led(1, 0, 1)
            # Head turns away from box (left if orbited left, right if orbited right)
            wz_cmd = orbit_dir * TURN_CLEAR_WZ
            if not corridor_has_obstacle(valid_list):
                clear_cnt += 1
            else:
                clear_cnt = 0

            if (elapsed >= CLEAR_MIN_MS and clear_cnt >= CLEAR_CONFIRM_FRAMES) or (
                elapsed >= CLEAR_MAX_MS
            ):
                state = "PASS_THROUGH"
                state_ms = now_ms
                stop_reason = "AVOID_DONE"

        elif state == "PASS_THROUGH":
            set_led(0, 1, 0)
            vx_cmd = VX_PASS
            # Safety check against unexpected close obstacle
            if obs is not None and obs["bot_y"] >= PASS_EMERG_BOT_Y and (
                CLEAR_CORRIDOR_X0 <= obs["cx"] <= CLEAR_CORRIDOR_X1
            ):
                send_sys(0, 0)
                stop_reason = "EMERG_OBS"
                state = "DONE"
                state_ms = now_ms
            elif elapsed >= PASS_DURATION_MS:
                send_sys(0, 0)
                stop_reason = "PASSED_OK"
                state = "DONE"
                state_ms = now_ms

        elif state == "DONE":
            set_led(0, 1 if ((now_ms // 500) % 2 == 0) else 0, 0)
            # Allow re-run if user disarms and re-arms with Key1
            if REQUIRE_KEY1 and not link.armed:
                state = "WAIT_KEY1"
                state_ms = now_ms

        # Send velocity command during active motion states
        if state in ("CRUISE", "ALIGN", "ORBIT", "CLEAR_TURN", "PASS_THROUGH"):
            send_vel(vx_cmd, vy_cmd, wz_cmd, 0)

        # --- Debug HUD Overlay (drawn AFTER all vision checks) ---
        img.draw_rectangle(DETECT_ROI, color=(80, 80, 80))
        if obs is not None:
            img.draw_rectangle(
                (obs["x"], obs["y"], obs["w"], obs["h"]), color=(255, 60, 60), thickness=2
            )
            img.draw_cross(obs["cx"], obs["cy"], color=(255, 255, 0))
        img.draw_line(IMG_CX, DETECT_ROI[1], IMG_CX, IMG_H - 1, color=(0, 255, 0))

        hud1 = "%s arm:%d dir:%+d fps:%.0f" % (
            state, 1 if link.armed else 0, orbit_dir, clock.fps()
        )
        hud2 = "v=(%d,%d,%d)" % (vx_cmd, vy_cmd, wz_cmd)
        if obs is not None:
            hud2 += " cx:%d by:%d" % (obs["cx"], obs["bot_y"])
        elif stop_reason:
            hud2 += " " + stop_reason

        img.draw_string(4, 4, hud1, color=(255, 255, 0), scale=1)
        img.draw_string(4, 16, hud2, color=(0, 255, 255), scale=1)


main()
