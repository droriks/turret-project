# config.py
#
# Contains all global cross-code constants and variables

# Change the value of UMD_IOT_PASSWORD to the password provided
# during your umd-iot device registration process
# Passwords live in secrets.py, which git ignores.  Copy secrets_example.py to
# secrets.py, fill it in, and put it on the board with this file.
from secrets import *

# WiFi ssid / password pairs -- you can add more networks as 
# separate (ssid,pass) entries in the list
WIFI_NETWORKS = [('The Phone', DROR_HOTSPOT), ('umd-iot', UMD_IOT_PASSWORD), ('danny-hotspot', DANNY_PASSWORD), ('Terra', TERRA_PASSWORD)]

# ===========================
# New Content
# ===========================

# Change to your terpmail user name (for use with HiveMQ MQTT comms)
TERPMAIL_USERNAME = 'dhuisent'

# HiveMQ broker - ENME441 server details (DO NOT EDIT)
MQTT_BROKER = '69702dc0158e4b3ea7e406ed4c78ae13.s1.eu.hivemq.cloud'
MQTT_PORT = 8883

# HiveMQ topic paths
TOPIC_SENSOR = f'enme441/{TERPMAIL_USERNAME}/sensor'
TOPIC_COMMANDS = f'enme441/{TERPMAIL_USERNAME}/commands'
TOPIC_STATUS = f'enme441/{TERPMAIL_USERNAME}/status'


# ===========================
# Turret aiming
# ===========================

# What runs when the battery is plugged in:
#   'lidar'     - scan with the lidar and fire at what it finds
#   'positions' - fire at everything listed in positions.json
#   'none'      - sit still and wait for START or SCAN
# 'none': the rules say targeting starts from the web interface, so use the
# dashboard's Start JSON targeting (START) / Start lidar targeting (SCAN).
BOOT_MODE = 'none'

# Our team's key in positions.json (must match exactly)
TEAM_NAME = 'zip-pommi'

# Turret geometry, cm (same units as positions.json).
# The alt motor swings the arm: 0 deg = level, 90 deg = straight up.  The az
# motor rides on the end of the arm with its shaft along the arm, and the beam
# leaves it at right angles to the shaft.  At (az 0, alt 0) the laser points
# at the ceiling; at (az 0, alt 90) it points level at the ring center.
# These are true arm angles; HOME_TO_VERTICAL converts them to motor angles.
PIVOT_HEIGHT = 2.5      # laser height with the arm level
ARM_LENGTH = 4.0        # alt pivot to laser; 6.5 cm high with the arm up

# Height to hit on opponent turrets.  6.5 = same as our laser with the arm up.
TURRET_TARGET_HEIGHT = 6.5

# Homing: the arm must rest on the floor stop at power-on.  That is motor angle
# 0, and lifting this many degrees from it makes the arm vertical (measured
# with home_test.py).
HOME_TO_VERTICAL = 91 

# Extra arm lift, degrees, added to every aim.  Raise it if shots land high,
# lower it if they land low.  1 deg moves the dot about 5 cm at 300 cm.
# Was 6 when the arm started against the back; homing covers that now.
ALT_TRIM = 0

# Error in how the base was set down: the direction the beam faces with the
# arm up and az 0, in degrees from the ring center, + = counterclockwise.
TURRET_HEADING = -4

# Slip correction during a JSON round (START).  After every SLIP_EVERY
# turrets, this much is added to every later aim, so it keeps building.
# Motor degrees.  az: + = beam turns left (CCW seen from above).
# alt: - = arm lifts (ALT_SIGN is -1), + = arm drops.
SLIP_EVERY = 4
SLIP_AZ = 1.0
SLIP_ALT = -0.7

