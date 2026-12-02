DylanSProject2
ENGT-102 Project 2

This is my rover controller for the SparkFun Thing Plus ESP32-S3 running MicroPython. It reads a distance sensor, light sensor and IMU, controls a servo rudder, RGB headlights and a buzzer, and takes commands in the Thonny Shell without stopping the sensor monitoring.

FILES
rover_main.py - the main rover program
nonblocking_commands.py - the provided helper (get_command)

WIRING
VL53L1X, VEML7700 and the SEN-19895 IMU are chained on Qwiic (SDA 8, SCL 9). The servo signal is on GPIO 4 and it's powered by the separate 5V power stick. The piezo is on GPIO 15. The headlights are the onboard RGB LED on GPIO 46. All grounds are tied together.

HOW TO RUN
Put both .py files on the ESP32, open rover_main.py in Thonny and hit Run. Keep it still for about a second while the gyro calibrates. A status line prints every second.

COMMANDS (not case sensitive)
LEFT / CENTER / RIGHT - moves the rudder servo (600 / 1300 / 2000 us)
ON / OFF - turns the headlights on or off
STATUS - prints a status line right away
Anything else prints an error and nothing changes.

SENSOR UNITS
Distance in mm (shows -- if there's no valid reading)
Light in lux
Tilt in degrees from level, shown as LEVEL or TILTED
Rotation is reported as an event (turned LEFT or RIGHT), not an exact heading

THRESHOLDS
Obstacle warning when closer than 200 mm, clears past 250 mm. Buzzer does 3 short high beeps.
Tilt warning when tilted more than 30 degrees, clears under 25. Buzzer does 2 long low tones so it sounds different.
Rotation event after about 60 degrees of turning.
Each alarm beeps once when it starts, not over and over.

TEST SUMMARY (27 tests total, all passed, full list in test_results.csv)
Distance: moved hand from 30 cm to 10 cm. Expected about 300 to 100 mm. Actual: matched.
Light: covered the sensor and used a flashlight. Expected lux to drop then jump up. Actual: matched.
Tilt: flat, 45 degrees and 27 degrees. Expected LEVEL, TILTED and no change at 27. Actual: matched.
Rotation: spun left and right, then left it still for 30 seconds. Expected LEFT and RIGHT events and no drift. Actual: matched.
Obstacle alarm: hand under 200 mm. Expected warning and 3 beeps once, clears past 250 mm. Actual: matched.
Tilt alarm: tipped past 30 degrees. Expected warning and 2 different tones, clears when level. Actual: matched.
Rudder and headlights: LEFT, CENTER, RIGHT, ON, OFF. Expected 3 servo positions and the LED changing with OK messages. Actual: matched.
Invalid commands: UP, BANANA and an empty line. Expected an error and nothing changes. Actual: matched.
Repeatability: ran the obstacle, tilt and rudder tests 3 times each. Same result every time.

NON-BLOCKING TEST
No command: status kept printing every second.
Typing a partial command: I typed RIGHT without pressing Enter, and status kept printing and the obstacle alarm still went off.
After pressing Enter: it printed OK rudder RIGHT and the servo moved.
On my first try "rig" got sent as a full line by accident. It was rejected with an error and monitoring kept going.

KNOWN LIMITATIONS
The IMU has to sit flat with the chip facing up or the tilt angle will be off.
Rotation only detects turns, not an exact heading.
It has to be still for the gyro calibration at startup.
The light sensor maxes out around 3775 lux.
Distances over 4000 mm show as --.
LEFT is 600 us, which is below the normal 1000-2000 range. I tested it and the servo didn't strain.
Status lines print while you're typing in the Shell, so it looks a little messy, but commands still work when you hit Enter.