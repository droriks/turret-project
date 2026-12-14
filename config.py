# config.py
#
# Contains all global cross-code constants and variables

# Change the value of UMD_IOT_PASSWORD to the password provided
# during your umd-iot device registration process
UMD_IOT_PASSWORD = 'cehYXN3iXbfd'
TERRA_PASSWORD = 'ILoveTerra'
DANNY_PASSWORD = 'zk2015racecar'

# WiFi ssid / password pairs -- you can add more networks as 
# separate (ssid,pass) entries in the list
WIFI_NETWORKS = [('danny-hotspot', DANNY_PASSWORD), ('umd-iot', UMD_IOT_PASSWORD), ('Terra', TERRA_PASSWORD)]

# ===========================
# New Content
# ===========================

# Change to your terpmail user name (for use with HiveMQ MQTT comms)
TERPMAIL_USERNAME = 'dhuisent'

# HiveMQ broker - ENME441 server details (DO NOT EDIT)
MQTT_BROKER = '69702dc0158e4b3ea7e406ed4c78ae13.s1.eu.hivemq.cloud'
MQTT_PORT = 8883
MQTT_USER = 'enme441'
MQTT_PASS = 'enme441iot'

# HiveMQ topic paths
TOPIC_SENSOR = f'enme441/{TERPMAIL_USERNAME}/sensor'
TOPIC_COMMANDS = f'enme441/{TERPMAIL_USERNAME}/commands'
TOPIC_STATUS = f'enme441/{TERPMAIL_USERNAME}/status'