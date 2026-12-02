#!/usr/bin/env python3
"""
I2C 4-channel motor driver board demo (address 0x26).

Sends a ramping speed command to 4 motors and shows the commanded values
next to the encoder readings in a live-updating table.

Every line is annotated. Original Chinese comments are translated to English.
"""

import sys      # used to check whether output is a terminal (for live refresh)
import time     # used for delays between I2C writes and between loop cycles
import struct   # used to pack a Python float into 4 raw bytes
import smbus    # Linux I2C library (install: pip install smbus2 / apt python3-smbus)

# --------------------------------------------------------------------------
# User configuration
# --------------------------------------------------------------------------

# Which encoder data to read back each cycle:
#   1 = cumulative (total) encoder count, 32-bit
#   2 = real-time encoder count (counts in the last 10 ms), 16-bit
UPLOAD_DATA = 1

# Which motor is attached:
#   1 = 520 motor          2 = 310 motor
#   3 = speed-disc TT motor  4 = TT DC gear motor (no encoder, PWM only)
#   5 = L-type 520 motor
MOTOR_TYPE = 1

# Create the I2C bus object. 1 = /dev/i2c-1 (the default on Raspberry Pi).
# Change this if your driver board is on a different I2C bus.
bus = smbus.SMBus(1)

# 7-bit I2C address of the motor driver board
MOTOR_MODEL_ADDR = 0x26

# --------------------------------------------------------------------------
# I2C register map
# --------------------------------------------------------------------------
MOTOR_TYPE_REG = 0x01        # write: motor type
MOTOR_DEADZONE_REG = 0x02    # write: PWM dead zone (16-bit)
MOTOR_PLUSELINE_REG = 0x03   # write: encoder lines per revolution (16-bit)
MOTOR_PLUSEPHASE_REG = 0x04  # write: gearbox reduction ratio (16-bit)
WHEEL_DIA_REG = 0x05         # write: wheel diameter in mm (32-bit float)
SPEED_CONTROL_REG = 0x06     # write: closed-loop speed for M1..M4 (4 x int16)
PWM_CONTROL_REG = 0x07       # write: raw PWM for M1..M4 (4 x int16)

READ_TEN_M1_ENCODER_REG = 0x10  # read: M1 count over last 10 ms (int16)
READ_TEN_M2_ENCODER_REG = 0x11  # read: M2 count over last 10 ms
READ_TEN_M3_ENCODER_REG = 0x12  # read: M3 count over last 10 ms
READ_TEN_M4_ENCODER_REG = 0x13  # read: M4 count over last 10 ms

READ_ALLHIGH_M1_REG = 0x20   # read: M1 total count, upper 16 bits
READ_ALLLOW_M1_REG = 0x21    # read: M1 total count, lower 16 bits
READ_ALLHIGH_M2_REG = 0x22   # M2 upper 16 bits
READ_ALLLOW_M2_REG = 0x23    # M2 lower 16 bits
READ_ALLHIGH_M3_REG = 0x24   # M3 upper 16 bits
READ_ALLLOW_M3_REG = 0x25    # M3 lower 16 bits
READ_ALLHIGH_M4_REG = 0x26   # M4 upper 16 bits
READ_ALLLOW_M4_REG = 0x27    # M4 lower 16 bits

# --------------------------------------------------------------------------
# Global variables
# --------------------------------------------------------------------------
encoder_offset = [0] * 4  # latest real-time (10 ms) encoder values, M1..M4
encoder_now = [0] * 4     # latest cumulative encoder values, M1..M4


# --------------------------------------------------------------------------
# Low-level I2C helpers
# --------------------------------------------------------------------------
def i2c_write(addr, reg, data):
    """Write a list of bytes to a register on the device at `addr`."""
    bus.write_i2c_block_data(addr, reg, data)  # SMBus block write: reg, then bytes


def i2c_read(addr, reg, length):
    """Read `length` bytes from register `reg` on the device at `addr`."""
    return bus.read_i2c_block_data(addr, reg, length)  # returns a list of ints 0-255


def float_to_bytes(f):
    """Convert a float to 4 bytes (IEEE-754, little-endian)."""
    return struct.pack('<f', f)  # '<' = little-endian, 'f' = 32-bit float


def split16(value):
    """Split a signed/unsigned int into [high_byte, low_byte] (big-endian)."""
    return [(value >> 8) & 0xFF,  # upper 8 bits (negative ints wrap as two's complement)
            value & 0xFF]         # lower 8 bits


# --------------------------------------------------------------------------
# Configuration setters
# --------------------------------------------------------------------------
def set_motor_type(data):
    """Configure motor type (1-5 per the table above)."""
    i2c_write(MOTOR_MODEL_ADDR, MOTOR_TYPE_REG, [data])  # single byte


def set_motor_deadzone(data):
    """Configure the dead zone (PWM below this value doesn't move the motor)."""
    i2c_write(MOTOR_MODEL_ADDR, MOTOR_DEADZONE_REG, split16(data))  # 16-bit, high byte first


def set_pluse_line(data):
    """Configure encoder lines per revolution (the 'magnetic ring' line count)."""
    i2c_write(MOTOR_MODEL_ADDR, MOTOR_PLUSELINE_REG, split16(data))  # 16-bit


def set_pluse_phase(data):
    """Configure the gearbox reduction ratio."""
    i2c_write(MOTOR_MODEL_ADDR, MOTOR_PLUSEPHASE_REG, split16(data))  # 16-bit


def set_wheel_dis(data):
    """Configure wheel diameter in mm."""
    bytes_data = float_to_bytes(data)  # float -> 4 bytes
    i2c_write(MOTOR_MODEL_ADDR, WHEEL_DIA_REG, list(bytes_data))  # write as list of ints


# --------------------------------------------------------------------------
# Motor control
# --------------------------------------------------------------------------
def control_speed(m1, m2, m3, m4):
    """Closed-loop speed control (requires encoder motors)."""
    speeds = split16(m1) + split16(m2) + split16(m3) + split16(m4)  # 8 bytes: 4 x int16
    i2c_write(MOTOR_MODEL_ADDR, SPEED_CONTROL_REG, speeds)  # send all four at once


def control_pwm(m1, m2, m3, m4):
    """Open-loop PWM control (for motors without an encoder)."""
    pwms = split16(m1) + split16(m2) + split16(m3) + split16(m4)  # 8 bytes: 4 x int16
    i2c_write(MOTOR_MODEL_ADDR, PWM_CONTROL_REG, pwms)  # send all four at once


# --------------------------------------------------------------------------
# Encoder reading (now return lists of ints; formatting is done separately)
# --------------------------------------------------------------------------
def read_10_encoder():
    """Read the real-time encoder values (counts in the last 10 ms) for M1..M4."""
    global encoder_offset  # we update the module-level list
    for i in range(4):  # loop over motors M1..M4
        reg = READ_TEN_M1_ENCODER_REG + i  # registers 0x10..0x13 are consecutive
        buf = i2c_read(MOTOR_MODEL_ADDR, reg, 2)  # 2 bytes: high, low
        encoder_offset[i] = (buf[0] << 8) | buf[1]  # combine into unsigned 16-bit
        if encoder_offset[i] & 0x8000:  # sign bit (bit 15) set -> negative number
            encoder_offset[i] -= 0x10000  # convert to signed via two's complement
    return list(encoder_offset)  # return a copy so callers can't mutate our state


def read_all_encoder():
    """Read the cumulative 32-bit encoder count for M1..M4."""
    global encoder_now  # we update the module-level list
    for i in range(4):  # loop over motors M1..M4
        high_reg = READ_ALLHIGH_M1_REG + (i * 2)  # 0x20, 0x22, 0x24, 0x26
        low_reg = READ_ALLLOW_M1_REG + (i * 2)    # 0x21, 0x23, 0x25, 0x27
        high_buf = i2c_read(MOTOR_MODEL_ADDR, high_reg, 2)  # upper half (2 bytes)
        low_buf = i2c_read(MOTOR_MODEL_ADDR, low_reg, 2)    # lower half (2 bytes)

        high_val = (high_buf[0] << 8) | high_buf[1]  # upper 16 bits as an int
        low_val = (low_buf[0] << 8) | low_buf[1]     # lower 16 bits as an int

        encoder_val = (high_val << 16) | low_val  # join into one unsigned 32-bit value

        # Sign extension: treat the result as a signed 32-bit integer
        if encoder_val >= 0x80000000:  # >= 2^31 means the value is negative
            encoder_val -= 0x100000000  # subtract 2^32 to get the negative value
        encoder_now[i] = encoder_val  # store it
    return list(encoder_now)  # return a copy


# --------------------------------------------------------------------------
# Motor parameter setup. Only needs to run once: the board keeps the
# settings across power cycles.
# --------------------------------------------------------------------------
def set_motor_parameter():
    """Send the parameter set matching MOTOR_TYPE to the driver board."""
    if MOTOR_TYPE == 1:  # 520 motor
        set_motor_type(1)         # motor type
        time.sleep(0.1)           # give the board time to store each setting
        set_pluse_phase(30)       # reduction ratio (from motor datasheet)
        time.sleep(0.1)
        set_pluse_line(11)        # encoder lines per rev (from motor datasheet)
        time.sleep(0.1)
        set_wheel_dis(67.00)      # wheel diameter in mm (measure it)
        time.sleep(0.1)
        set_motor_deadzone(1600)  # dead zone (found by experiment)
        time.sleep(0.1)
    elif MOTOR_TYPE == 2:  # 310 motor
        set_motor_type(2)
        time.sleep(0.1)
        set_pluse_phase(20)       # reduction ratio
        time.sleep(0.1)
        set_pluse_line(13)        # encoder lines
        time.sleep(0.1)
        set_wheel_dis(48.00)      # wheel diameter in mm
        time.sleep(0.1)
        set_motor_deadzone(1200)  # dead zone
        time.sleep(0.1)
    elif MOTOR_TYPE == 3:  # speed-disc TT motor
        set_motor_type(3)
        time.sleep(0.1)
        set_pluse_phase(45)       # reduction ratio
        time.sleep(0.1)
        set_pluse_line(13)        # encoder lines
        time.sleep(0.1)
        set_wheel_dis(68.00)      # wheel diameter in mm
        time.sleep(0.1)
        set_motor_deadzone(1250)  # dead zone
        time.sleep(0.1)
    elif MOTOR_TYPE == 4:  # TT DC gear motor (no encoder: no line count / wheel size)
        set_motor_type(4)
        time.sleep(0.1)
        set_pluse_phase(48)       # reduction ratio
        time.sleep(0.1)
        set_motor_deadzone(1000)  # dead zone
        time.sleep(0.1)
    elif MOTOR_TYPE == 5:  # L-type 520 motor (uses board motor type 1)
        set_motor_type(1)
        time.sleep(0.1)
        set_pluse_phase(40)       # reduction ratio differs from the plain 520
        time.sleep(0.1)
        set_pluse_line(11)        # encoder lines
        time.sleep(0.1)
        set_wheel_dis(67.00)      # wheel diameter in mm
        time.sleep(0.1)
        set_motor_deadzone(1600)  # dead zone
        time.sleep(0.1)


# --------------------------------------------------------------------------
# Output formatting
# --------------------------------------------------------------------------
def format_table(cmds, enc, deltas, cmd_label, enc_label, cycle, t_elapsed):
    """Build a boxed table (list of lines) showing commands and encoder data."""
    w = [7, 13, 17, 13]  # column widths: Motor, Command, Encoder, Change
    def row(cells):  # helper: format one row, right-aligning numbers
        return "│ " + " │ ".join(str(c).rjust(w[k]) for k, c in enumerate(cells)) + " │"
    def rule(l, m, r):  # helper: horizontal rule with given corner/joint chars
        return l + m.join("─" * (x + 2) for x in w) + r
    lines = []  # collected output lines
    title = "Cycle {:>5}   Elapsed {:>7.1f}s   Mode: {}".format(
        cycle, t_elapsed, "cumulative" if UPLOAD_DATA == 1 else "real-time (10 ms)")
    lines.append(title.ljust(sum(w) + 3 * len(w) + 1))  # title line, padded to table width
    lines.append(rule("┌", "┬", "┐"))  # top border
    lines.append(row(["Motor", cmd_label, enc_label, "Change"]))  # header row
    lines.append(rule("├", "┼", "┤"))  # header separator
    for i in range(4):  # one row per motor
        d = "n/a" if deltas is None else "{:+d}".format(deltas[i])  # delta only in cumulative mode
        lines.append(row(["M{}".format(i + 1), "{:+d}".format(cmds[i]),
                          "{:+d}".format(enc[i]), d]))
    lines.append(rule("└", "┴", "┘"))  # bottom border
    return lines


def draw(lines, prev_count):
    """Print lines; on a real terminal, overwrite the previous frame in place."""
    if sys.stdout.isatty() and prev_count:  # only redraw in place on a TTY
        sys.stdout.write("\033[{}A\033[J".format(prev_count))  # cursor up N lines, clear below
    sys.stdout.write("\n".join(lines) + "\n")  # write the frame
    sys.stdout.flush()  # make it appear immediately
    return len(lines)  # remember frame height for next redraw


# --------------------------------------------------------------------------
# Main program
# --------------------------------------------------------------------------
def main():
    t = 0                      # speed ramp variable
    cycle = 0                  # loop counter for display
    prev_total = [0] * 4       # previous cumulative counts, for computing change
    frame_height = 0           # number of lines in the last frame drawn
    start = time.time()        # for the elapsed-time display
    try:
        print("please wait...")  # setup takes ~0.5 s of sleeps
        set_motor_parameter()    # configure the board for the chosen motor

        while True:  # run until Ctrl+C
            t += 10  # ramp up by 10 each cycle
            m = [t, t, t, t]  # same command for M1..M4

            if MOTOR_TYPE == 4:  # no-encoder motor: open-loop PWM
                cmds = [v * 2 for v in m]  # scale so PWM overcomes the dead zone
                control_pwm(*cmds)
                cmd_label = "PWM cmd"
            else:  # encoder motors: closed-loop speed
                cmds = m
                control_speed(*cmds)  # send directly to the driver board
                cmd_label = "Speed cmd"

            if t > 1000 or t < -1000:  # wrap the ramp (note: 1010 is sent once first)
                t = 0

            if UPLOAD_DATA == 1:  # cumulative encoder counts
                enc = read_all_encoder()
                deltas = [enc[i] - prev_total[i] for i in range(4)]  # counts since last cycle
                prev_total = enc  # remember for next time
                enc_label = "Total count"
            else:  # real-time encoder counts
                enc = read_10_encoder()
                deltas = None  # already a rate, no delta needed
                enc_label = "Count / 10 ms"

            cycle += 1  # count this cycle
            frame_height = draw(
                format_table(cmds, enc, deltas, cmd_label, enc_label,
                             cycle, time.time() - start),
                frame_height)  # draw table, keep its height

            time.sleep(0.1)  # 10 Hz update rate

    except KeyboardInterrupt:  # Ctrl+C pressed
        control_pwm(0, 0, 0, 0)  # stop the motors (PWM = 0)
        if MOTOR_TYPE != 4:
            control_speed(0, 0, 0, 0)  # also zero the speed target for closed-loop motors
        print("\nStopped: motors set to 0.")


if __name__ == "__main__":  # run only when executed directly, not when imported
    main()