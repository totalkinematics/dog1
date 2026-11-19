"""Defaults for the Pi 4 software (decisions D25).

The Pi receives only firmware/pi, so the few values shared with
cad/parameters.py are repeated here; the pytest suite checks that they match.
"""

STREAM_PORT = 8765
FRAME_WIDTH = 1280            # cad/parameters.py CAM_IMAGE_W
FRAME_HEIGHT = 720            # cad/parameters.py CAM_IMAGE_H
FRAME_RATE = 30
SENSOR_OUTPUT_SIZE = (2304, 1296)   # IMX708 2x2 binned mode: full 120 deg field of view
CAMERA_BUFFERS = 4
SYNTHETIC_JPEG_QUALITY = 80
LINK_BAUD = 460800            # cad/parameters.py LINK_BAUD
COMMAND_TIMEOUT_MS = 300      # cad/parameters.py COMMAND_TIMEOUT_MS (Teensy watchdog)
MAX_MESSAGE_BYTES = 65536     # largest message accepted from a client
