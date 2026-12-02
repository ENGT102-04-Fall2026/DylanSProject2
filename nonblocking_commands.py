# ENGT-102 MicroPython VI: nonblocking command reader for Thonny Shell.
# 
# Save this file on the MicroPython device as: nonblocking_commands.py
# Then in your rover program: from nonblocking_commands import get_command
# 
# Uses the instructor-validated sys.stdin / select.poll(0) approach.
# This exact module is a classroom starter adaptation and should be checked
# with your Thonny + ESP32-S3 configuration before distribution.

import sys
import select

_keyboard = select.poll()
_keyboard.register(sys.stdin, select.POLLIN)
_buffer = ""


def get_command():
    # Return an uppercase command after Enter; otherwise return None.
    # Handles a few pending characters per call without waiting for input.
    
    global _buffer

    # Limit the work per call so monitoring stays responsive even after a paste.
    for _ in range(32):
        if not _keyboard.poll(0):
            break

        ch = sys.stdin.read(1)
        if not ch:
            break

        if ch == "\n" or ch == "\r":
            command = _buffer.strip().upper()
            _buffer = ""
            if command:
                return command
            # Also ignores the second character when Thonny sends CR + LF.
            continue

        if ch == "\b" or ch == "\x7f":
            _buffer = _buffer[:-1]
        elif " " <= ch <= "~" and len(_buffer) < 40:
            _buffer += ch

    return None
