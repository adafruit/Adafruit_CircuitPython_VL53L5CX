# SPDX-FileCopyrightText: Copyright (c) 2026 Liz Clark for Adafruit Industries
#
# SPDX-License-Identifier: MIT
"""ASCII art visualization for the VL53L5CX 8x8 ToF sensor."""

import time

import board

from adafruit_vl53l5cx import vl53l5cx

# Paul Bourke density ramp, 69 chars
DENSITY_RAMP = " .'`^\",:;Il!i><~+_-?][}{1)(|/tfjrxnuvczXYUJCLQ0OZmwqpdbkhao*#MW&8%B@$"
MIN_DIST = 200  # mm
MAX_DIST = 2000  # mm
WIDTH = 8


def distance_to_char(distance: int) -> str:
    """Convert a distance in mm to a ramp character"""
    if distance <= MIN_DIST:
        return DENSITY_RAMP[-1]
    if distance >= MAX_DIST:
        return DENSITY_RAMP[0]
    index = (MAX_DIST - distance) * (len(DENSITY_RAMP) - 1) // (MAX_DIST - MIN_DIST)
    return DENSITY_RAMP[index]


print("Adafruit VL53L5CX ASCII Art Demo")
print("=================================")
print("Initializing sensor... (this can take up to 10 seconds)")

i2c = board.I2C()
sensor = vl53l5cx.VL53L5CX(i2c)
print("Sensor initialized!")

sensor.resolution = vl53l5cx.RESOLUTION_8X8
sensor.ranging_frequency = 15
sensor.start_ranging()

print("Starting ASCII art display...\n")
time.sleep(0.5)
print("\033[2J\033[?25l", end="")

try:
    while True:
        if sensor.data_ready:
            data = sensor.ranging_data
            lines = ["VL53L5CX 8x8 Distance Grid", "==========================", ""]
            for x in range(WIDTH - 1, -1, -1):
                chars = []
                for y in range(WIDTH * (WIDTH - 1), -1, -WIDTH):
                    index = x + y
                    # 5 = valid, 9 = valid with a large pulse (possibly merged targets)
                    if data.target_status[index] in {5, 9}:
                        chars.append(distance_to_char(data.distance[index]))
                    else:
                        chars.append("?")
                lines.append(" ".join(chars))
            lines.append("")

            # Cursor home, then draw the whole frame at once to animate in place
            print("\033[H", end="")
            print("\n".join(lines))
        time.sleep(0.005)
finally:
    # Show the cursor again after Ctrl-C
    print("\033[?25h", end="")
