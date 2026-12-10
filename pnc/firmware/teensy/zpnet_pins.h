#pragma once
/*
===============================================================================
 ZPNet — Pin, Rail, and Bus Assignment Ledger
===============================================================================

 STATUS: AUTHORITATIVE HUMAN-READABLE SOURCE

 This file is intentionally NON-OPERATIONAL.
 It contains no constants, no logic, and no compile-time meaning.

 It exists to:
   • Prevent wiring ambiguity
   • Capture color and rail semantics
   • Serve as the precursor to formal pin bindings

===============================================================================
*/

/*=============================================================================
 (1) RAIL ASSIGNMENTS — 10-RAIL BACKPLANE
-------------------------------------------------------------------------------

Rail #    Color            Signal Name    Meaning / Notes
---------------------------------------------------------------------------
1         Black            GND             System ground (battery return)
2         White            +5V             Primary +5 V supply
3         Pink / Gray      RESET           Reserved / reset reference
4         Purple           +3V3            Primary +3.3 V logic rail
5         Blue             SDA1            Primary I2C data (SMBUS1)
6         Green            SDA2            Secondary I2C data (SMBUS2)
7         Yellow           SCL1            Primary I2C clock (SMBUS1)
8         Orange           SCL2            Secondary I2C clock (SMBUS2)
9         Brown            AUX1            Reserved auxiliary rail
10        Red              AUX2            Reserved auxiliary rail
=============================================================================*/



/*=============================================================================
 RASPBERRY PI PIN ASSIGNMENTS
-------------------------------------------------------------------------------

Pi Label / Pin    Wire Color    Signal Name        Connected To / Rail           Notes
---------------------------------------------------------------------------------------
5V                White         PI_5V              INA260 0x40 (Bus 2)            Dedicated Pi 5V power domain
GND               Black         GND                Battery branching ground       Shared system ground
SDA               Blue          SDA1               Rail SDA1 (Blue)               Primary I2C data (Bus 1)
SCL               Yellow        SCL1               Rail SCL1 (Yellow)             Primary I2C clock (Bus 1)
TXD               Yellow        PI_TXD             GF-8802 RX (Pin 12)            Pi → GNSS serial
RXD               Blue          PI_RXD             GF-8802 TX (Pin 13)            GNSS → Pi serial
IO18 (GPIO18)     Orange        GNSS_PPS_RELAY     GF-8802 PPS via Teensy         GNSS PPS relay
IO23 (GPIO23)     Green         SDA2               Rail SDA2 (Green)              Secondary I2C data (Bus 2)
IO24 (GPIO24)     Orange        SCL2               Rail SCL2 (Orange)             Secondary I2C clock (Bus 2)

=============================================================================*/



/*=============================================================================
 (2) TEENSY 4.1 PIN ASSIGNMENTS — v20 FINAL QTimer STABILIZED ARCHITECTURE
-------------------------------------------------------------------------------

FINAL DECISION:

  • No re-wiring required.
  • Each clock lane uses its pin-bound QTimer channel for BOTH count and compare.
  • VCLOCK remains on QTimer1 CH0 / pin 10.
  • OCXO1 remains on QTimer2 CH0 / pin 13.
  • OCXO2 remains on QTimer3 CH3 / pin 15.
  • TimePop remains a scheduler on QTimer1 CH2 and is not VCLOCK authority.

FINAL TIMER TOPOLOGY:

  QTimer1 CH0 → VCLOCK → pin 10  (count + compare)
  QTimer2 CH0 → OCXO1  → pin 13  (count + compare)
  QTimer3 CH3 → OCXO2  → pin 15  (count + compare)
  QTimer1 CH2 → TimePop scheduler only

CRITICAL PIN NOTES:

  QTimer1 CH2 is reserved for TimePop compare scheduling.
  DO NOT use QTimer1 CH2 as VCLOCK edge authority.

-------------------------------------------------------------------------------

Teensy Pin    Wire Color    Signal Name        Source / Destination                 Notes
------------------------------------------------------------------------------------------
VIN           White         VIN_5V5            INA260 (5.5 V rail)                  Dedicated 5V+ CPU power
GND           Black         GND                Battery branching ground             Direct return to battery
1             Twisted Pair  GNSS_PPS_IN        GF-8802 PPS                          1 Hz absolute time reference
4             Green         GNSS_LOCK_IN       GF-8802 LOCK                         Lock status signal
10            Twisted Pair  GNSS_10MHZ_IN      GF-8802 VCLOCK                       QTimer1 CH0 count+compare

13            Twisted Pair  OCXO1_10MHZ_IN     OCXO1                                QTimer2 CH0 count+compare
15            Twisted Pair  OCXO2_10MHZ_IN     OCXO2                                QTimer3 CH3 count+compare
18            Blue          SDA1               Rail bus SDA1
19            Yellow        SCL1               Rail bus SCL1
20            White         LASER_PD_PLUS      Laser diode PD+

23            Green         DAC_VREF_OUT       AD5693R VREF (both)
32            Orange        GNSS_PPS_RELAY     GPIO relay to Pi
34            Coax          PHOTODIODE_INT     Koheron PD200T TTL out                Comparator timing / GPIO2[29] IRQ P0
35            Coax/pigtail  LASER_MOD          TC4427 MDM -> Koheron DRV200 MOD     Active-high: LOW idle; HIGH positive modulation
26            Green         MAX31865_MOSI      MAX31865 SDI                         SPI1 data to sensor
27            Yellow        MAX31865_SCK       MAX31865 CLK                         SPI1 clock
38            Orange        MAX31865_CS        MAX31865 CS                          Active-low GPIO chip select
39            Blue          MAX31865_MISO      MAX31865 SDO                         SPI1 data from sensor
40            Coax          PHOTODIODE_ANALOG  Koheron PD200T PD OUT                 A16; ADC2 channel 9 HIGH/LOW acquisition

30            Orange        OPTICAL_HEATER_EN  OONO F-1085 CH1 control (+)           Active HIGH; normally-off 6 x 8 inch heater

-------------------------------------------------------------------------------
Timer hardware binding summary:

  Pin 10  →  QTimer1 CH0  VCLOCK count + compare authority
  Pin 13  →  QTimer2 CH0  OCXO1 count + compare authority
  Pin 15  →  QTimer3 CH3  OCXO2 count + compare authority
  QTimer1 CH2             TimePop scheduler only

Interrupt priority / GPIO routing summary:

  Priority 0   →  PPS GPIO, OCXO1, OCXO2 sovereign CLOCKS capture
  Priority 16  →  QTimer1 VCLOCK + TimePop shared vector
  Priority 32  →  process_interrupt continuation/handoff
  Priority 0   →  PHOTODIODE_INT, pin 34 / GPIO2[29] / IRQ_GPIO2_16_31

  Pin 34 wiring does NOT change.  process_interrupt remaps GPIO_B1_13 internally
  from Teensy's fast GPIO7[29] alias to ordinary GPIO2[29] so the detector gets
  an independently controlled vector sharing Priority 0 with PPS/OCXO capture.
  Guarded launches avoid predicted tick windows; unexpected collisions are traced.

=============================================================================*/



/*=============================================================================
 MAX31865 / PT1000 -- FINAL TEENSY SPI1 ASSIGNMENTS (2026-10-09)
-------------------------------------------------------------------------------

Installed and connected 2026-10-09. Dedicated six-wire 26 AWG Kynar harness.
Probe is beside the fiber beneath the heater pad in the recessed Velcro base.

MAX31865 terminal    Teensy terminal    Wire color    Signal / direction
-------------------------------------------------------------------------------
VIN                  3.3V               Purple        Power; NOT Teensy VIN
GND                  GND                Black         Common power / logic ground
3V3                  --                 --            Regulator output; disconnected
CLK                  27                 Yellow        SPI1 SCK: Teensy -> sensor
SDO                  39                 Blue          SPI1 MISO: sensor -> Teensy
SDI                  26                 Green         SPI1 MOSI: Teensy -> sensor
CS                   38                 Orange        Active LOW, idle HIGH
RDY                  --                 --            Disconnected; no interrupt pin

Numbers refer to Teensy digital pin labels on the screw-terminal breakout.
Colors identify this dedicated harness; SPI wires do not connect to I2C rails.
Pin 38 was released from PD OUT and is now reserved exclusively for RTD CS.
SPI1 is LPSPI3. Explicitly select MOSI=26, MISO=39, SCK=27 BEFORE SPI1.begin().
Do not use default MISO1 pin 1 (GNSS PPS) or SPI SCK pin 13 (OCXO1).
No existing clock or optical signal needs to move.

Hardware is installed; sensor acquisition firmware is a separate change.
The three-wire PT1000 requires the MAX31865 three-wire solder-jumper setup.
=============================================================================*/


/*=============================================================================
 OPTICAL ENCLOSURE HEATER — OONO F-1085 CH1 (reserved assignment)
-------------------------------------------------------------------------------

OONO control terminal    Teensy terminal    Wire color    Signal
-------------------------------------------------------------------------------
CH1 (+)                  30                 Orange        OPTICAL_HEATER_EN
CH1 (-)                  GND                Black         Logic return

6 x 8 inch optical heater uses the CH1 normally-OFF AC receptacle.
Active HIGH (3.3 V); LOW is OFF. Keep the input deasserted during reset/boot
with a hardware pull-down. Independent heater overtemperature protection is
required. CH2 remains unassigned.
This ledger reserves wiring only; actuator firmware is a subsequent change.
=============================================================================*/


/*=============================================================================
 (3) TIMING SIGNAL WIRING SUMMARY
-------------------------------------------------------------------------------

Signal Name          Source          Destination       Frequency    Timer HW
----------------------------------------------------------------------------------------------------------
GNSS_PPS_IN          GF-8802 P17     Teensy pin 1      1 Hz         GPIO IRQ
GNSS_10MHZ_IN        GF-8802 P11     Teensy pin 10     10 MHz       QTimer1 CH0
OCXO1_10MHZ_IN       OCXO1           Teensy pin 13     10 MHz       QTimer2 CH0
OCXO2_10MHZ_IN       OCXO2           Teensy pin 15     10 MHz       QTimer3 CH3
GNSS_PPS_RELAY       Teensy pin 32   Pi GPIO18/25      1 Hz         —

===========================================================================*/


/*=============================================================================
 (9) OCXO1 — AOCJY1-A
-------------------------------------------------------------------------------

  10 MHz output  →  Teensy pin 13 (QTimer2 CH0) via STP
  CTL input      ←  AD5693R 0x4E VOUT
  VREF source    ←  Teensy pin 23
  Power          →  Dedicated 5V domain

QTimer2 CH0, 16-bit free-running external clock count + compare.
Rollover handled in software.

Shield drain at OCXO1 end.

History: GPT1 → QTimer2 → QTimer4 → split-channel experiment → QTimer2 CH0 same-channel custody.

=============================================================================*/


/*=============================================================================
 (10) OCXO2 — AOCJY1-A (second unit)
-------------------------------------------------------------------------------

  10 MHz output  →  Teensy pin 15 (QTimer3 CH3) via STP
  CTL input      ←  AD5693R 0x4C VOUT
  VREF source    ←  Teensy pin 23
  Power          →  Dedicated 5V domain

QTimer3 CH3, 16-bit free-running external clock count + compare.
Rollover handled in software.

Symmetric with OCXO1 by doctrine: same-channel count + compare, even though
the channel number is pin-routing-specific.

=============================================================================*/

/*=============================================================================
 (4) OPTICAL RECEIVER — KOHERON PD200T
-------------------------------------------------------------------------------

Device:
Koheron PD200T
Function: Optical pulse detection and comparator timing

Used outputs:

Output / Signal      Teensy Pin    ZPNet Signal Name       Purpose
---------------------------------------------------------------------------
TTL out              34            PHOTODIODE_INT          Comparator timing edge / GPIO IRQ
PD OUT               40 / A16      PHOTODIODE_ANALOG       ADC2 channel 9; HIGH/LOW pulse diagnostics

Notes:
• TTL out is the authoritative digital photodetector timing signal presented
  to process_interrupt for DWT-at-edge capture.
• The physical TTL coax remains on Teensy pin 34.  process_interrupt remaps that
  pad to GPIO2[29] and services IRQ_GPIO2_16_31 at Priority 0 alongside the
  PPS/OCXO sources. PHOTONS protects predicted +/-5 us tick windows before
  launching; unexpected equal-priority serialization retains delay testimony.
• PD OUT reconnection assignment (2026-10-16): Teensy pin 40 / A16.
  Coax center -> pin 40; shield -> Teensy/system GND. Input range: 0..3.3 V.
  Firmware captures HIGH from the GPIO ISR and LOW via a GPT2 one-shot with
  a 2000 ns target delay plus IRQ latency. ADC2 completion accumulates pairs;
  PHOTONS_FRAGMENT.photons.pd_out publishes one-second mean ADC counts.
  ADC2 and GPT2 are reserved for this diagnostic. Their IRQ priority is 64.
  Scope verification of the ADC aperture remains an experimental step.
• Original PD OUT support on pin 38 was retired 2026-09-18. Pin 38 is now
  exclusively MAX31865 CS; do not reconnect PD OUT there. TTL OUT on pin 34
  remains the timing input. DRV200 laser-monitor telemetry is separate.
• Observed before removal: connecting PD OUT to the Teensy corrupted TTL OUT
  on the scope and coincided with an interrupt storm/system unresponsiveness;
  disconnecting PD OUT restored a clean TTL waveform. The electrical mechanism
  was not established. Observe TTL OUT and PD OUT together with passive
  probes during reconnection, then again when ADC sampling is enabled.
• The calibration observations below are retained as scope-based history;
  they do not establish the behavior of the new pin 40 connection.
• MON is the blue-pot comparator-threshold monitor and is not connected to the
  Teensy in the current architecture.
• Selected PD200T comparator threshold (2026-09-20): MON = 0.407 V.
  This is the manually adjusted blue-pot MON voltage, not DRV200 MOD or IMON.
  OTDR launch cable is installed; DRV200 settings were left unchanged.
  The dangling male-to-male DuPont extension on the laser package monitor-PD
  lead (PD+, distinct from PD200T PD OUT) was removed; that lead remains parked.
• Calibration setup: autonomous photon races disabled through the Pi;
  tc photons waveon interval=1000000 width=200 (200 ns command, 1 ms interval),
  alternating with tc photons waveoff. WAVEOFF removes modulation, not DRV200
  DC bias. TTL OUT and PD OUT were connected exclusively to scope CH1/CH2 via
  1 m RG316 SMA-to-BNC cables, disconnected from Teensy during these tests.
  Siglent SDS1202X-E: DC coupling, 1 MOhm inputs, 1X, Full bandwidth;
  pulse checks used SINGLE captures with persistence off. PD OUT noise readings
  below used CH2 at 100 mV/div. A 50-ohm cable is not a 50-ohm termination.

2026-09-18 threshold observations -- OTDR launch cable installed:

MON voltage    Observed behavior
-------------------------------------------------------------------------------
0.354 V        WAVEOFF: obvious borderline switching state.
0.363 V        WAVEOFF: almost stable LOW, but occasional glitches.
0.379 V        WAVEOFF: apparently solid LOW; WAVEON: no observed artifacts.
0.390 V        WAVEON: no observed artifacts
0.400 V        WAVEON: no observed artifacts; approximately 200 ns HIGH plateau.
0.420 V        WAVEON: no obvious artifacts, but trailing edge advanced and
               plateau narrowed slightly; not selected.
0.500 V        WAVEON: frequent leading-edge spikes and some downward plateau
               "hair" after restoring the OTDR cable; not selected.

• With OTDR installed, WAVEOFF PD OUT measured 340-364 mV (24 mV peak-to-peak).
  These are observed scope extrema, not guaranteed limits or a drift rating.
• Selection evidence: sampled clean pulses at 0.379, 0.390 and 0.400 V, above
  the observed idle-glitch region. The requested extended idle/pulse soak at
  0.390 V was not yet reported. This records the chosen setting, not proof of
  long-term stability, minimum timing jitter, or performance after reconnecting
  the Teensy. Recheck after changes to optical path, wiring, loading or bias.

2026-09-18 comparison -- OTDR launch cable bypassed (not operating setup):

• Idle TTL became barely LOW near MON = 0.480 V. At MON = 0.500 V, roughly ten
  SINGLE pulse captures were clean and WAVEOFF remained LOW during observation.
• WAVEOFF PD OUT measured 440-472 mV (32 mV peak-to-peak); restoring the OTDR
  cable lowered the measured baseline. Do not transfer the short-path threshold
  to the installed launch-cable configuration.
• Removing the dangling laser monitor-PD extension coincided with a marked
  reduction in observed noise. DRV200 power state at that moment is uncertain;
  the exact coupling mechanism and causality were not established.

Historical commissioning (2026-09-16; superseded threshold/configuration):

• MON was approximately 0.950 V. Under those earlier optical/driver conditions,
  TTL OUT responded to PHOTONS command widths down to 20 ns at 100 ms intervals.
  The 2026-09-18 calibration above used 200 ns commands; it does not revalidate
  the earlier 20 ns result at the newly selected threshold.
=============================================================================*/


/*=============================================================================
FFIME / presumed LSDLD131 — EXACT VARIANT UNVERIFIED

Nominal wavelength: 1310 nm (working attribution; exact device identity unverified)
Optical power: unknown; candidate LSDLD131 documentation specifies ~2 mW typ / 4 mW max
Connector: FC/APC
Driver: Koheron DRV200-A-40

IMPORTANT:
Numeric package-pin mapping is intentionally NOT asserted.
The functional wire assignments below are based primarily on empirical testing.

Wire Color    Functional Signal     Current Connection     Evidence / Notes
--------------------------------------------------------------------------------
Blue          CASE                  Parked                 0 Ω to metal can; empirically proved

Black         LD-                   DRV200 LD-             Laser cathode; floating from ZPNet GND

Red           LD+ / likely PD-      DRV200 LD+             Laser anode empirically proved:
                                                           original controller produced laser output;
                                                           DRV200 V(LD+-LD-) ≈ +1.521 V.
                                                           RED↔WHITE also forms separate diode junction,
                                                           consistent with shared monitor-PD terminal.

White         Monitor PD lead       Parked                 Likely PD+.
                                                           RED→WHITE diode test ≈0.492 V;
                                                           reverse direction OL.
                                                           DO NOT connect directly to Teensy pin 20
                                                           pending proper floating-domain interface.

Observed physical clockwise wire order:
BLUE → BLACK → RED → WHITE
(view/orientation recorded separately; do not infer package pin numbers from this alone)

DRV200 doctrine:
- RED -> LD+
- BLACK -> LD-
- BLUE parked
- WHITE parked
- laser diode must remain floating from ZPNet/system ground

/*=============================================================================
 (6) OPTICAL SOURCE DRIVER — KOHERON DRV200-A-40 + TC4427 MDM
-------------------------------------------------------------------------------

Driver:
Koheron DRV200-A-40
Function: Floating laser-current driver with analog MOD input

Interface module:
TC4427 MDM with 220 ohm series output resistor

-------------------------------------------------------------------------------
Control / Signal Connections
-------------------------------------------------------------------------------

Signal       Source / Destination                         Notes
---------------------------------------------------------------------------
LASER_MOD    Teensy pin 35 -> MDM SMA IN                  Active-high logic command
MDM OUT      MDM SMA OUT -> DRV200 MOD SMA                ~5 V unloaded; ~0.9 V into 50 ohm MOD input
LD+          DRV200 LD+ -> laser red                      Floating laser anode drive
LD-          DRV200 LD- -> laser black                    Floating laser return; never ZPNet GND
IMON         DRV200 terminal                              100 mV per mA on A-40; commissioning telemetry

-------------------------------------------------------------------------------
Commissioned DRV200 Settings (2026-09-16)
-------------------------------------------------------------------------------
DC bias        PHOTONS.OFF: IMON ≈0.897 V = 8.97 mA.
Static ON      PHOTONS.ON:  IMON ≈1.066 V = 10.66 mA.
MOD delta      ≈0.169 V IMON = 1.69 mA measured current increase.
MODGAIN        M.  On DRV200-A-40 this is 2 mA/V.
ILIM           L.  On DRV200-A-40 this limits current to 32 mA.
               H would raise the limit to 48 mA; L is intentionally retained.
VCC jumper     5 V.
MOD drive      Measured HIGH ≈0.862 V at the loaded MOD input; LOW ≈0.008-0.010 V.
               At MODGAIN=M, predicted HIGH current addition is ≈1.72 mA,
               closely matching the measured ≈1.69 mA IMON delta.

-------------------------------------------------------------------------------
Notes:
• Pin 35 is no longer an active-low gate. LOW means zero added modulation; HIGH
  applies positive DRV200 modulation through the non-inverting TC4427 MDM.
• DRV200 bias current and the hardware ON/OFF switch are local driver controls;
  Teensy pin 35 does not enable or remove the DC bias current.
• IMON is a DC/low-frequency monitor.  A sparse 20 ns WAVE pulse every 100 ms
  does not materially change a DMM IMON reading; use static PHOTONS.ON/OFF when
  verifying the modulation-current delta.
• The retired EV5491/MP5491 I2C controller and MOSFET daughterboard are removed.
• Teensy pin 30 (former EV5491 EN / LD_ON) is reassigned to OPTICAL_HEATER_EN.
• The DRV200 has no ZPNet I2C connection.
=============================================================================*/

/*=============================================================================
 (7) CONTROLLER MODULE — GF-8802 GNSS DISCIPLINED OSCILLATOR
-------------------------------------------------------------------------------

Device:
GF-8802
Function: GNSS timing reference and disciplined oscillator

Pin order below matches the physical pin layout when viewed from above.
All pins are listed; unused pins are explicitly marked.

-------------------------------------------------------------------------------
Power / Ground Pins
-------------------------------------------------------------------------------

Pin #    Signal Name        Wire Color    Connected To        Rail / Pin     Notes
----------------------------------------------------------------------------------
2        VIN (antenna)     White         Backplane           +5V            Antenna supply
5        GND               Black         Backplane           GND            Primary ground
7        GND               —             —                   —              Unused
8        Backup Power In   —             —                   —              Unused
9        VCC In            Purple        Backplane           +3V3           Logic power

-------------------------------------------------------------------------------
Timing / Control Outputs
-------------------------------------------------------------------------------

Pin #    Signal Name        Wire Color    Connected To        Destination     Notes
----------------------------------------------------------------------------------
18       EPPS Output       —             —                   —              Unused
17       PPS Output        STP           Teensy              Pin 1          Primary PPS
16       GLCK Out          —             —                   —              Unused
15       LOCK Signal       Green         Teensy              4              Lock status
14       Alarm             —             —                   —              Unused
11       VCLOCK Out        STP           Teensy              10             10 MHz square wave

-------------------------------------------------------------------------------
Communication Pins
-------------------------------------------------------------------------------

Pin #    Signal Name        Wire Color    Connected To        Destination     Notes
----------------------------------------------------------------------------------
13       Serial Out (TX)   Blue          Raspberry Pi        RXD             GNSS → Pi
12       Serial In (RX)    Yellow        Raspberry Pi        TXD             Pi → GNSS

-------------------------------------------------------------------------------
Unused / RF Pins
-------------------------------------------------------------------------------

Pin #    Signal Name        Notes
-----------------------------------------
1        Reset             Unused
6        RF Pin            Unused

-------------------------------------------------------------------------------
Notes:
• PPS (Pin 17) is the primary absolute time reference for the system.
• VCLOCK (Pin 11) provides a 10 MHz square-wave reference to the Teensy.
• LOCK signal is wired but Teensy pin assignment is pending.
• Antenna VIN is powered from the +5V rail.
• All unused pins are intentionally left unconnected.
• This table reflects physical wiring as built, not schematic ideals.
=============================================================================*/

/*=============================================================================
INA260 Address Mapping (Adafruit Boards)
-------------------------------------------------------------------------------

A0 = FALSE, A1 = FALSE   -> 0x40
A0 = FALSE, A1 = TRUE    -> 0x41
A0 = TRUE,  A1 = FALSE   -> 0x44
A0 = TRUE,  A1 = TRUE    -> 0x45

Notes:
• Although INA260 supports additional addresses in theory, Adafruit boards
  expose only the configurations listed above.
• Address 0x45 is currently unused on SMBUS1.
• All devices on this bus use SDA1/SCL1 (Blue / Yellow).
• This bus is already energized and operational.
=============================================================================*/
