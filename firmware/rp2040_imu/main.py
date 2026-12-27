# POLEBOT AMR V2 — Waveshare RP2040-Zero Unified Firmware (PIO RS485 + BMI160 IMU):
#   1) Hardware PIO UART (115200 8N1, profile-selectable pins):
#      - PCB_V2_1 (default): TX=GP4 -> XY-017 TXD, RX=GP5 <- XY-017 RXD (custom single-layer PCB v2.1)
#      - LEGACY_PERFBOARD  : TX=GP5 -> XY-017 TXD, RX=GP4 <- XY-017 RXD (old crossed perfboard)
#      Roboteq FBLG2360T Half-Duplex RS485 ASCII Motor Bridge
#      (!G / !EX / !MG / ?C / ?S / ?V 2 / ?A / ?FF)
#      Note: XY-017 uses straight-through silkscreen (TXD=MCU TX input, RXD=MCU RX output).
#      Using RP2040 PIO hardware state machines swaps TX/RX cleanly in silicon when needed!
#   2) I2C0 (GP0=SDA, GP1=SCL @ 100 kHz):
#      Bosch GY-BMI160 6-DoF IMU (non-blocking; if IMU disconnected, RS485 bridge stays 100% active)
#
# Host -> RP2040 USB-CDC Commands (newline-terminated):
#   MOT,<ch1>,<ch2>   -> Half-duplex "!G 1 <ch1>\r" + "!G 2 <ch2>\r" on RS485
#   ESTOP             -> Latch E-Stop + send "!EX\r", "!G 1 0\r", "!G 2 0\r"
#   RELEASE           -> Clear E-Stop + send "!MG\r"
#   POLL              -> Half-duplex telemetry cycle (?C, ?S, ?V 2, ?A, ?FF)
#   RAW,<ascii>       -> Send raw ASCII command + "\r" on RS485
#   PING              -> Reply with bridge status (proto, profile, imu, estop, tx, rx)
#   CAL               -> Recalibrate BMI160 gyro bias (if IMU online)

from machine import I2C, Pin
import neopixel
import rp2
import select
import struct
import sys
import time

# Pin configuration (verified live on Waveshare RP2040-Zero + XY-017 + Roboteq FBLG2360T)
I2C_SDA_PIN = 0
I2C_SCL_PIN = 1
I2C_FREQ = 100000

# Hardware pin profile:
#   "PCB_V2_1"         -> Custom single-layer PCB v2.1 & clean straight-through board: GP4=TX -> XY-017 TXD, GP5=RX <- XY-017 RXD
#   "LEGACY_PERFBOARD" -> Old crossed perfboard prototype: GP5=TX -> XY-017 TXD, GP4=RX <- XY-017 RXD
PIN_PROFILE = "PCB_V2_1"
if PIN_PROFILE == "PCB_V2_1":
    RS485_TX_PIN = 4
    RS485_RX_PIN = 5
else:
    RS485_TX_PIN = 5
    RS485_RX_PIN = 4
RS485_BAUD = 115200

IMU_PERIOD_MS = 10        # 100 Hz IMU stream when online
IMU_RETRY_MS = 3000       # Retry I2C scan every 3s if BMI160 not found
MOT_WATCHDOG_MS = 600     # Auto-zero motor output if no MOT command for 600ms

ACC_SCALE = 9.80665 / 16384.0
GYRO_SCALE = (3.141592653589793 / 180.0) / 131.072


@rp2.asm_pio(
    sideset_init=rp2.PIO.OUT_HIGH,
    out_init=rp2.PIO.OUT_HIGH,
    out_shiftdir=rp2.PIO.SHIFT_RIGHT,
)
def _pio_uart_tx():
    pull()          .side(1) [7]
    set(x, 7)       .side(0) [7]
    label("bitloop")
    out(pins, 1)             [6]
    jmp(x_dec, "bitloop")
    nop()           .side(1) [6]


@rp2.asm_pio(
    in_shiftdir=rp2.PIO.SHIFT_RIGHT,
    fifo_join=rp2.PIO.JOIN_RX,
)
def _pio_uart_rx():
    label("start")
    wait(0, pin, 0)
    set(x, 7)       [10]
    label("bitloop")
    in_(pins, 1)
    jmp(x_dec, "bitloop") [6]
    push(noblock)
    wait(1, pin, 0)
    jmp("start")


class PioRs485Uart:
    def __init__(self, tx_pin_num=RS485_TX_PIN, rx_pin_num=RS485_RX_PIN, baud=RS485_BAUD):
        self.rx_pin = Pin(rx_pin_num, Pin.IN, Pin.PULL_UP)
        self.tx_pin = Pin(tx_pin_num, Pin.OUT, value=1)
        self.sm_tx = rp2.StateMachine(
            0, _pio_uart_tx, freq=8 * baud, sideset_base=self.tx_pin, out_base=self.tx_pin
        )
        self.sm_rx = rp2.StateMachine(
            1, _pio_uart_rx, freq=8 * baud, in_base=self.rx_pin
        )
        self.sm_tx.active(1)
        self.sm_rx.active(1)

    def write(self, data_bytes):
        for b in data_bytes:
            self.sm_tx.put(b)

    def read_available(self):
        if not self.sm_rx.rx_fifo():
            return b""
        buf = bytearray()
        while self.sm_rx.rx_fifo():
            buf.append(self.sm_rx.get() >> 24)
        return bytes(buf)


np = neopixel.NeoPixel(Pin(16), 1)
_last_led = None


def set_led(r, g, b):
    global _last_led
    rgb = (r, g, b)
    if rgb == _last_led:
        return
    try:
        np[0] = rgb
        np.write()
        _last_led = rgb
    except Exception:
        pass


def update_status_led(estop, imu_ok, rx_ok):
    if estop:
        set_led(25, 0, 0)
    elif imu_ok and rx_ok:
        set_led(0, 18, 0)
    elif rx_ok:
        set_led(0, 14, 6)
    else:
        set_led(0, 8, 16)


def recover_i2c_bus():
    scl = Pin(I2C_SCL_PIN, Pin.OUT, value=1)
    for _ in range(9):
        scl.value(0)
        time.sleep_us(10)
        scl.value(1)
        time.sleep_us(10)


def init_bmi160():
    recover_i2c_bus()
    i2c = I2C(0, sda=Pin(I2C_SDA_PIN), scl=Pin(I2C_SCL_PIN), freq=I2C_FREQ)
    devs = i2c.scan()
    addr = None
    for cand in (0x68, 0x69):
        if cand in devs:
            cid = i2c.readfrom_mem(cand, 0x00, 1)[0]
            if cid == 0xD1:
                addr = cand
                break
    if addr is None:
        return None, None

    i2c.writeto(addr, bytes([0x7E, 0x11]))
    time.sleep_ms(60)
    i2c.writeto(addr, bytes([0x7E, 0x15]))
    time.sleep_ms(100)
    i2c.writeto(addr, bytes([0x40, 0x29]))
    time.sleep_ms(2)
    i2c.writeto(addr, bytes([0x41, 0x03]))
    time.sleep_ms(2)
    i2c.writeto(addr, bytes([0x42, 0x29]))
    time.sleep_ms(2)
    i2c.writeto(addr, bytes([0x43, 0x03]))
    time.sleep_ms(30)
    return i2c, addr


def read_imu_raw(i2c, addr):
    raw = i2c.readfrom_mem(addr, 0x0C, 12)
    return struct.unpack('<hhhhhh', raw)


def read_imu_temp_c(i2c, addr):
    try:
        t_raw = struct.unpack('<h', i2c.readfrom_mem(addr, 0x20, 2))[0]
        return 23.0 + (t_raw / 512.0)
    except Exception:
        return 25.0


def calibrate_gyro(i2c, addr, samples=100):
    set_led(0, 0, 30)
    sx = sy = sz = 0.0
    n = 0
    for _ in range(samples):
        try:
            gx, gy, gz, _, _, _ = read_imu_raw(i2c, addr)
            sx += gx
            sy += gy
            sz += gz
            n += 1
        except Exception:
            pass
        time.sleep_ms(10)
    if n == 0:
        return 0.0, 0.0, 0.0
    return sx / n, sy / n, sz / n


def checksum_hex(payload):
    cs = 0
    for ch in payload:
        cs ^= ord(ch)
    return "%02X" % cs


def clamp(val, lo, hi):
    if val < lo:
        return lo
    if val > hi:
        return hi
    return val


def main():
    uart = PioRs485Uart(RS485_TX_PIN, RS485_RX_PIN, RS485_BAUD)

    poll = select.poll()
    poll.register(sys.stdin, select.POLLIN)

    estop = False
    tx_cnt = 0
    rx_cnt = 0
    last_ch1 = 0
    last_ch2 = 0
    last_mot_ms = time.ticks_ms()
    uart_rx_buf = b""
    stdin_buf = ""

    i2c = None
    imu_addr = None
    bgx = bgy = bgz = 0.0
    imu_calibrated = False
    imu_temp = 25.0
    imu_err_streak = 0
    imu_tick = 0
    next_imu_retry_ms = time.ticks_ms()
    next_imu_ms = time.ticks_ms()

    def drain_rs485(wait_ms=0):
        nonlocal uart_rx_buf, rx_cnt
        t_end = time.ticks_add(time.ticks_ms(), wait_ms) if wait_ms > 0 else 0
        while True:
            chunk = uart.read_available()
            if chunk:
                uart_rx_buf += chunk
                if len(uart_rx_buf) > 512:
                    uart_rx_buf = uart_rx_buf[-256:]
                while b"\r" in uart_rx_buf or b"\n" in uart_rx_buf:
                    idx_r = uart_rx_buf.find(b"\r")
                    idx_n = uart_rx_buf.find(b"\n")
                    if idx_r == -1:
                        idx = idx_n
                    elif idx_n == -1:
                        idx = idx_r
                    else:
                        idx = idx_r if idx_r < idx_n else idx_n
                    raw_line = uart_rx_buf[:idx]
                    uart_rx_buf = uart_rx_buf[idx + 1:]
                    try:
                        text = raw_line.decode("ascii", "ignore").strip()
                    except Exception:
                        text = ""
                    if text:
                        rx_cnt += 1
                        if rx_cnt == 1:
                            update_status_led(estop, i2c is not None, True)
                        sys.stdout.write("R485,%s\n" % text)
            if wait_ms <= 0 or time.ticks_diff(time.ticks_ms(), t_end) >= 0:
                break
            time.sleep_us(200)

    def rs485_tx(cmd_str, settle_ms=4):
        nonlocal tx_cnt
        drain_rs485(0)
        uart.write(cmd_str.encode("ascii"))
        tx_cnt += 1
        # Wait & continuously drain RX FIFO during half-duplex reply window
        drain_rs485(settle_ms)

    try:
        i2c, imu_addr = init_bmi160()
        if i2c is not None:
            bgx, bgy, bgz = calibrate_gyro(i2c, imu_addr, samples=100)
            imu_calibrated = True
            imu_temp = read_imu_temp_c(i2c, imu_addr)
            sys.stdout.write(
                "INFO,BMI160_OK,addr=0x%02X,bias=(%.2f,%.2f,%.2f)\n"
                % (imu_addr, bgx, bgy, bgz)
            )
    except Exception:
        i2c, imu_addr = None, None
        next_imu_retry_ms = time.ticks_add(time.ticks_ms(), IMU_RETRY_MS)

    update_status_led(estop, i2c is not None, False)
    sys.stdout.write(
        "INFO,RP2040_BRIDGE_READY,proto=ROBOTEQ_RS485_PIO_115200,profile=%s,tx_pin=GP%d,rx_pin=GP%d,imu=%d\n"
        % (PIN_PROFILE, RS485_TX_PIN, RS485_RX_PIN, 1 if i2c is not None else 0)
    )

    def handle_host_line(line):
        nonlocal estop, last_ch1, last_ch2, last_mot_ms, bgx, bgy, bgz, imu_calibrated
        line = line.strip()
        if not line:
            return
        upper = line.upper()

        if upper.startswith("MOT,"):
            parts = upper.split(",")
            if len(parts) >= 3:
                try:
                    c1 = clamp(int(float(parts[1])), -1000, 1000)
                    c2 = clamp(int(float(parts[2])), -1000, 1000)
                except Exception:
                    return
                if estop:
                    last_ch1 = 0
                    last_ch2 = 0
                    rs485_tx("!G 1 0\r", settle_ms=3)
                    rs485_tx("!G 2 0\r", settle_ms=3)
                    sys.stdout.write("MBLK,ESTOP,%d,%d\n" % (tx_cnt, rx_cnt))
                    return
                last_ch1 = c1
                last_ch2 = c2
                last_mot_ms = time.ticks_ms()
                rs485_tx("!G 1 %d\r" % c1, settle_ms=3)
                rs485_tx("!G 2 %d\r" % c2, settle_ms=3)
                sys.stdout.write("MOK,%d,%d,%d,%d\n" % (c1, c2, tx_cnt, rx_cnt))
            return

        if upper == "ESTOP":
            estop = True
            last_ch1 = 0
            last_ch2 = 0
            rs485_tx("!EX\r", settle_ms=4)
            rs485_tx("!G 1 0\r", settle_ms=3)
            rs485_tx("!G 2 0\r", settle_ms=3)
            update_status_led(estop, i2c is not None, rx_cnt > 0)
            sys.stdout.write("INFO,ESTOP_ON\n")
            return

        if upper == "RELEASE":
            estop = False
            rs485_tx("!MG\r", settle_ms=4)
            update_status_led(estop, i2c is not None, rx_cnt > 0)
            sys.stdout.write("INFO,ESTOP_OFF\n")
            return

        if upper == "POLL":
            # Half-duplex paced Roboteq queries so XY-017 never collides on TX/RX!
            for q in ("?C\r", "?S\r", "?V 2\r", "?A\r", "?FF\r"):
                rs485_tx(q, settle_ms=8)
            return

        if upper.startswith("RAW,"):
            raw_cmd = line[4:].strip()
            if raw_cmd:
                rs485_tx(raw_cmd + "\r", settle_ms=12)
                sys.stdout.write("ROK,%d,%d\n" % (tx_cnt, rx_cnt))
            return

        if upper == "PING":
            sys.stdout.write(
                "PONG,proto=ROBOTEQ_RS485_PIO_115200,profile=%s,imu=%d,estop=%d,tx=%d,rx=%d\n"
                % (PIN_PROFILE, 1 if i2c is not None else 0, 1 if estop else 0, tx_cnt, rx_cnt)
            )
            return

        if upper == "CAL":
            if i2c is not None and imu_addr is not None:
                bgx, bgy, bgz = calibrate_gyro(i2c, imu_addr, samples=100)
                imu_calibrated = True
                update_status_led(estop, True, rx_cnt > 0)
                sys.stdout.write("INFO,CAL_OK,bias=(%.2f,%.2f,%.2f)\n" % (bgx, bgy, bgz))
            else:
                sys.stdout.write("INFO,CAL_SKIP_NO_IMU\n")
            return

    while True:
        now_ms = time.ticks_ms()

        while poll.poll(0):
            ch = sys.stdin.read(1)
            if not ch:
                break
            if ch in ("\n", "\r"):
                if stdin_buf:
                    handle_host_line(stdin_buf)
                    stdin_buf = ""
            else:
                if len(stdin_buf) < 128:
                    stdin_buf += ch

        drain_rs485(0)

        if (last_ch1 != 0 or last_ch2 != 0) and time.ticks_diff(now_ms, last_mot_ms) > MOT_WATCHDOG_MS:
            last_ch1 = 0
            last_ch2 = 0
            rs485_tx("!G 1 0\r", settle_ms=3)
            rs485_tx("!G 2 0\r", settle_ms=3)
            sys.stdout.write("INFO,WATCHDOG_ZERO\n")

        if i2c is not None and imu_addr is not None:
            if time.ticks_diff(now_ms, next_imu_ms) >= 0:
                next_imu_ms = time.ticks_add(now_ms, IMU_PERIOD_MS)
                try:
                    gx, gy, gz, ax, ay, az = read_imu_raw(i2c, imu_addr)
                    imu_err_streak = 0
                    if imu_tick % 200 == 0:
                        imu_temp = read_imu_temp_c(i2c, imu_addr)
                    ax_m = ax * ACC_SCALE
                    ay_m = ay * ACC_SCALE
                    az_m = az * ACC_SCALE
                    gx_r = (gx - bgx) * GYRO_SCALE
                    gy_r = (gy - bgy) * GYRO_SCALE
                    gz_r = (gz - bgz) * GYRO_SCALE
                    payload = "IMU,%d,%.4f,%.4f,%.4f,%.5f,%.5f,%.5f,%.1f" % (
                        now_ms, ax_m, ay_m, az_m, gx_r, gy_r, gz_r, imu_temp
                    )
                    sys.stdout.write("%s*%s\n" % (payload, checksum_hex(payload)))
                    imu_tick += 1
                except Exception:
                    imu_err_streak += 1
                    if imu_err_streak == 2:
                        try:
                            recover_i2c_bus()
                            i2c = I2C(0, sda=Pin(I2C_SDA_PIN), scl=Pin(I2C_SCL_PIN), freq=I2C_FREQ)
                        except Exception:
                            pass
                    elif imu_err_streak >= 10:
                        i2c, imu_addr = None, None
                        imu_err_streak = 0
                        next_imu_retry_ms = time.ticks_add(now_ms, IMU_RETRY_MS)
                        update_status_led(estop, False, rx_cnt > 0)
                        sys.stdout.write("INFO,IMU_OFFLINE_RS485_ACTIVE\n")
        else:
            if time.ticks_diff(now_ms, next_imu_retry_ms) >= 0:
                next_imu_retry_ms = time.ticks_add(now_ms, IMU_RETRY_MS)
                try:
                    probe_i2c, probe_addr = init_bmi160()
                    if probe_i2c is not None:
                        i2c, imu_addr = probe_i2c, probe_addr
                        if not imu_calibrated:
                            bgx, bgy, bgz = calibrate_gyro(i2c, imu_addr, samples=100)
                            imu_calibrated = True
                        imu_temp = read_imu_temp_c(i2c, imu_addr)
                        update_status_led(estop, True, rx_cnt > 0)
                        sys.stdout.write("INFO,BMI160_RECOVERED,addr=0x%02X\n" % imu_addr)
                except Exception:
                    i2c, imu_addr = None, None

        time.sleep_ms(1)


if __name__ == "__main__":
    main()
