"""ZPNet Raspberry Pi signal assignments in BCM GPIO numbering.

Physical 40-pin header positions are in the comments. Linux configures the
I2C, UART and PPS lines. The wiring ledger lists BCM18 for PPS and also
mentions BCM25 in its timing summary. Leave both free of other assignments
until the deployed PPS overlay and harness are confirmed.
"""

# Adapter numbers live in zpnet.shared.i2c_identity.
SDA1 = 2   # Pin 3, hardware I2C
SCL1 = 3   # Pin 5
SDA2 = 23  # Pin 16, i2c-gpio
SCL2 = 24  # Pin 18

GNSS_TXD = 14        # Pin 8, Pi TX to GF-8802 RX
GNSS_RXD = 15        # Pin 10, Pi RX from GF-8802 TX
GNSS_PPS_RELAY = 18  # Pin 12, from Teensy pin 32

# PHOTONS enclosure, 3.3 V logic only.
OPTICAL_HEATER_EN = 27  # Pin 13, orange, active HIGH to OONO CH1; GND pin 14
OPTICAL_FAN_TACH = 6    # Pin 31, green, RPM input with 3.3 V pull-up
OPTICAL_FAN_PWM = 13    # Pin 33, blue, hardware PWM through transistor interface
# Fan power: yellow to +5 V backplane (ZPNet white); black to GND pin 34.
