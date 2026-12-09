# SPDX-FileCopyrightText: Copyright (c) 2026 Liz Clark for Adafruit Industries
#
# SPDX-License-Identifier: MIT
"""Web Serial demo for the VL53L5CX 8x8 ToF sensor.

https://adafruit.github.io/Adafruit_VL53L5/webserial/

Output format:
  FRAME_START
  RES:64
  RATE:15
  D:123,456,789,...  (comma-separated distance_mm values)
  S:12,34,56,...     (comma-separated status values)
  FRAME_END

Commands:
  RATE:1 through RATE:60 - set ranging frequency in Hz
  RES:16 or RES:64 - set resolution (4x4 or 8x8)
"""

import sys
import time

import board
import busio
import supervisor

from adafruit_vl53l5cx import vl53l5cx

settings = {"resolution": vl53l5cx.RESOLUTION_8X8, "rate": 15}

try:
    supervisor.status_bar.console = False
except AttributeError:
    pass

# Wait for the serial port to be opened
while not supervisor.runtime.serial_connected:
    time.sleep(0.01)

print("VL53L5CX WebSerial Demo")
print("=======================")
print("Initializing sensor... (this can take up to 10 seconds)")

i2c = board.I2C()
sensor = vl53l5cx.VL53L5CX(i2c)
print("Sensor initialized!")

sensor.resolution = settings["resolution"]
sensor.ranging_frequency = settings["rate"]
sensor.start_ranging()
print(f"Resolution: {settings['resolution']}")
print(f"Rate: {settings['rate']} Hz")
print("READY")


def to_int(text: str) -> int:
    """Parse an integer like Arduino's String.toInt(), returning 0 if invalid."""
    try:
        return int(text)
    except ValueError:
        return 0


def handle_command(command: str) -> None:
    """Handle a command string such as RATE:15 or RES:64."""
    command = command.strip().upper()

    if command.startswith("RATE:"):
        rate = to_int(command[5:])
        if 1 <= rate <= 60:
            # Stop ranging before changing settings
            sensor.stop_ranging()
            try:
                # Rates above 15Hz are only supported at 4x4 resolution
                sensor.ranging_frequency = rate
                settings["rate"] = rate
                print(f"OK RATE:{rate}")
            except (ValueError, RuntimeError):
                print("ERROR: Failed to set rate")
            sensor.start_ranging()
        else:
            print("ERROR: Rate must be 1-60")

    elif command.startswith("RES:"):
        resolution = to_int(command[4:])
        if resolution in {vl53l5cx.RESOLUTION_4X4, vl53l5cx.RESOLUTION_8X8}:
            # Stop ranging before changing resolution
            sensor.stop_ranging()
            try:
                sensor.resolution = resolution
                settings["resolution"] = resolution
                print(f"OK RES:{resolution}")
            except (ValueError, RuntimeError):
                print("ERROR: Failed to set resolution")
            sensor.start_ranging()
        else:
            print("ERROR: Resolution must be 16 or 64")

    else:
        print(f"ERROR: Unknown command: {command}")


def output_frame(data: vl53l5cx.RangingData) -> None:
    """Print a complete frame of ranging data."""
    # Reorder zones to match the physical sensor orientation
    width = 4 if settings["resolution"] == vl53l5cx.RESOLUTION_4X4 else 8
    order = [
        x + y for x in range(width - 1, -1, -1) for y in range(width * (width - 1), -1, -width)
    ]
    distances = ",".join(str(data.distance[zone]) for zone in order)
    statuses = ",".join(str(data.target_status[zone]) for zone in order)

    # print the frame
    lines = (
        "FRAME_START",
        f"RES:{settings['resolution']}",
        f"RATE:{settings['rate']}",
        f"D:{distances}",
        f"S:{statuses}",
        "FRAME_END",
    )
    print("\n".join(lines))


command_buffer = ""
while True:
    # Check for incoming serial commands
    while supervisor.runtime.serial_bytes_available:
        char = sys.stdin.read(1)
        if char in {"\n", "\r"}:
            if command_buffer:
                handle_command(command_buffer)
                command_buffer = ""
        else:
            command_buffer += char

    # Check for new ranging data
    try:
        if sensor.data_ready:
            output_frame(sensor.ranging_data)
    except OSError as error:
        print(f"ERROR: I2C read failed: {error}")
    time.sleep(0.005)
