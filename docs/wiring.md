# dog1 wiring

This guide covers every electrical connection in dog1. The pin map in
`firmware/include/board_pins.h` is the source of truth for the Teensy pins,
and the reasons behind the layout are in `docs/decisions.md` (D2, D22-D25, D29).
Read `docs/safety.md` before connecting the battery.

---

## 1. Power tree

```
Kobalt 24 V 4 Ah pack (KB 424-03, on top of the e-box, D29, D35)
  -> Power Wheels adapter (screwed to the cradle's +X wall)
  -> adapter leads down through the cradle floor hole (x = 50 mm) into the gap over the lid
  -> positive out at the gap's +X end and up the outside of the cradle's +X wall:
  -> 40 A blade fuse (<= 150 mm target; 173.5 mm drawn, D53 open) } tied to the pads on the
  -> XT90-S anti-spark loop key (main switch, D42)                } cradle's +X wall (D47, D53)
  -> back under the cradle, down the e-box lid hole with the negative (12 AWG)
  -> 24 V star bus in the e-box (12 AWG)
       -> 12x XDrive Mini, 16 AWG drop each (motor and logic power)
       -> 16 AWG feed -> LM2596 buck, set to 5.0 V  -> Teensy 4.1 VIN
       -> 16 AWG feed -> 24 V to 5.1 V 5 A buck     -> plain USB-C lead -> Pi 4 USB-C input
```

| Rail | Source | Loads | Notes |
|---|---|---|---|
| 24 V (18-25 V on the pack) | battery through the fuse and loop key | 12 XDrives, both bucks | 12 AWG from the adapter to the star bus; 16 AWG drops, XT60 on each; 16 AWG to each buck input, never the wiring lot's 24 AWG (D52) |
| 5.0 V | LM2596 | Teensy 4.1 (VIN) | Set the output with a meter **before** connecting the Teensy |
| 3.3 V | Teensy's own regulator | BNO086, VL53L1X, SN65HVD230 | Under 250 mA in total |
| 5.1 V | dedicated 5 A buck | Pi 4, Camera Module 3, 30 mm fan | At least 3 A continuous (D2) |

**Teensy VIN and USB.** The Teensy 4.1 joins VIN and VUSB with a trace. With
the LM2596 on VIN, plugging in USB ties the buck to the computer's 5 V. Cut
the VUSB-VIN pads on the underside before the first USB connection (USB alone
then no longer powers the board; power the logic from the buck). Cut them
even if you keep a USB cable with its 5 V wire cut: any ordinary cable
plugged in later for flashing would join the two supplies. Section 7 checks
the cut.

**The 5 V buck's trimmer.** The LM2596 module is adjustable: a trimmer that
creeps under vibration moves VIN, and one whose wiper opens can send the
pack's 24 V to a board rated 5.5 V at VIN. After setting 5.0 V (section 7),
lock it with a dab of the BOM's structural 2-part epoxy (dispensed through its
50 ml 2:1 applicator gun and a 2:1 static mixing nozzle) across the screw's head and
the trimmer's body. Not threadlocker: an anaerobic threadlocker is made for
metal threads, stays liquid on plastic and can run into the trimmer and open
its wiper. Read the output again once the epoxy has set, before the Teensy
goes on (section 7), and after the first session on the stand (section 8).
A fixed-output regulator is the owner's option (D57).

**Grounds.** All grounds are common: battery negative, both buck outputs, the
Teensy, the Pi 4 and the CAN transceiver. The serial link needs it.

**Pi 4 power (2019 board, revision 1.1).** Use a **plain, non-e-marked**
USB-C cable from the 5.1 V buck. An e-marked cable makes a revision 1.1
board read as an audio accessory, and it gets no power. The fallback is 5.1 V
into header pin 2 and ground on pin 14 (pins 4 and 6 carry the fan, section
6). That path bypasses the board's input protection, so put a 3 A blade fuse
at the buck output if you use it: the Pi 4, the camera and the fan draw about
2 A with nothing on the Pi's USB ports, and a blade fuse carries its rating
indefinitely. Section 8 reads the Pi's under-voltage flag either way.

**Budget.** Logic 18.3 W, about 88 W trotting, about 59 min of continuous
trot on the 86 Wh pack (6 cells, 21.6 V nominal x 4 Ah; D2). If the motor's
195 mOhm is per phase, not line to line, the trot's copper loss doubles to
about 105 W and the runtime is nearer 40 min.

**Main switch, fuse and wire (D42).** The main switch is an **XT90-S
anti-spark loop key** on the positive lead: pull the key to cut all power. It
is rated 90 A, and its built-in resistor pre-charges the 12 drivers' input
capacitors so the contacts do not weld on insertion; a generic panel toggle is
rated about 20 A at 12 V d.c. and does neither. Run **12 AWG** from the
adapter through the fuse and the loop key to the star bus. The fuse and the
key stay **outside** the e-box, tied to the cradle's +X wall beside the
adapter, so the key can be pulled from above with the battery in place (D47).
Five tie pads on the outside of that wall hold them (D53): the key's fixed
half stands mating face up on the two pads at y = 0, a 4.8 mm cable tie
through each pad's tunnel and round its body; its two leads run down through
the tie on the third pad; the fuse holder takes the two pads at y = +45 mm.
The unfused positive runs about 174 mm from the adapter to the fuse holder
(about 51.5 mm inside the cradle from the adapter down to the floor hole,
taken from the middle of its slots, then 10.5 mm down into the gap, 23 out,
43.5 up and 45 along the wall, `fuse_lead_mm()`), and the cradle's +Y rail
sits under the fuse pads, so the lead bends round it. That is over the
150 mm this guide keeps the fuse within: where the fuse goes is the owner's
call (D53). Until it is settled, measure the run on the parts you have, and
do not put the pack on with more than 150 mm of unfused lead. Pull the key straight up with one hand; the
ties are there to put the pull on the wall, not on the lead through the lid
hole, but they hold by friction, so section 7 proves them before the pack
goes on.
Thread the lead through the floor and lid holes before fitting the connector
on its e-box end. The 40 A fuse
protects that wire, not the robot: at the 20.6 A current limit a motor
dissipates 62 W (124 W if the 195 mOhm is per phase), so eight pitch joints
held at the limit draw 23-45 A and all twelve 34-68 A. A pile-up or a stall at
the limit can blow the fuse or trip the pack, and the robot drops.

**What the 40 A fuse does not cover (D52).** A blade fuse carries its rating
for 100 h, may take 10 minutes to open at 54 A and opens within 5 s only at
80 A. A partial short of 25 to 40 A on a 16 AWG drop or a buck feed never
opens it. Branch fuses and a bus clamp are not fitted (the owner's call,
D52). Until they are: feed both bucks with 16 AWG from the star bus, never
the wiring lot's 24 AWG; buy a branded ATO or ATOF fuse marked 32 V (Littelfuse
rates it 1000 A interrupting; a full pack is 25.2 V and the drivers trip at
26.5 V, D40); and keep the key as the e-stop: for an ordinary switch-off,
disarm first, so the key does not break the motors' current.

---

## 2. CAN bus

| From | To |
|---|---|
| Teensy pin 30 (CRX3) | SN65HVD230 RX |
| Teensy pin 31 (CTX3) | SN65HVD230 TX |
| Teensy 3.3 V, GND | SN65HVD230 3V3, GND |
| SN65HVD230 CANH, CANL | twisted pair, daisy-chained through all 12 XDrives |

- **Bit rate:** 1 Mbit/s (D22).
- **Terminators:** 120 ohm at each end of the chain, and nowhere else. With
  power off, CANH to CANL measures about **60 ohm**. 120 ohm means one is
  missing; 40 ohm means one too many. The SN65HVD230 board likely carries its
  own 120 ohm: measure it alone first, and if it reads 120 ohm it is the
  Teensy-end terminator. Fit one terminator at the last XDrive, and switch off
  any termination on the other XDrives.
- **Node ids** (spec 4.3, set on each XDrive before installing it):

| Leg | Ab/ad | Joint A | Joint B |
|---|---|---|---|
| FL | 1 | 2 | 3 |
| FR | 4 | 5 | 6 |
| BL | 7 | 8 | 9 |
| BR | 10 | 11 | 12 |

- **Route** the pair along the chassis core and keep it away from the motor
  phase leads. Label each XDrive with its node id. Where the bus crosses an
  ab/ad hinge, use fine-stranded silicone wire with a loose loop, and keep
  any stub off the daisy chain under 0.3 m (1 Mbit/s).
- **No CAN ground wire.** Each XDrive's ground is its 16 AWG power return to
  the star bus, and the transceivers tolerate -2 to +7 V between grounds; at
  20 A a 0.3 m 16 AWG drop lifts a driver's ground by about 80 mV. A
  signal-gauge ground in the CAN cable would carry a driver's whole return
  if its XT60's negative came loose, behind a fuse that does not protect it
  (D52). Section 8 measures the ground offset under load (D57).

---

## 3. Raspberry Pi 4 to Teensy (serial link)

| Pi 4 header | Signal | Teensy |
|---|---|---|
| pin 7 (GPIO4, UART3 TXD) | Pi transmits | pin 0 (RX1) |
| pin 29 (GPIO5, UART3 RXD) | Pi receives | pin 1 (TX1) |
| pin 9 (GND) | ground | GND |

- **Levels.** Both boards use 3.3 V logic: no level shifter.
- **Speed.** 460.8 kbaud, SLIP framed with a CRC (D23).
- **Pi setup.** `firmware/pi/setup_pi.sh` adds `dtoverlay=uart3` and turns off
  the serial console. Bluetooth keeps the primary UART, so a Bluetooth gamepad
  can still pair with the Pi.
- **Fallback.** `dtoverlay=disable-bt` frees GPIO14/15 (pins 8 and 10)
  instead, at the cost of Bluetooth. The firmware runs the Pi–Teensy
  command/telemetry link on `Serial1` (UART) only; the Teensy's micro-USB
  carries the 1 Hz debug text report only (no USB link fallback is implemented).

---

## 4. Camera

Camera Module 3 Wide to the Pi 4's 15-pin CSI port with a 300 mm 15-to-15 pin
flex cable. The cable leaves the e-box through the slot in the fore wall and
runs along the core top to the camera bracket. Contacts face the board on both
ends; check the camera connector's latch before pulling on the cable.

---

## 5. Sensors on the Teensy

**BNO086 IMU (SparkFun VR IMU, SPI0 at 3 MHz):**

| BNO086 | Teensy |
|---|---|
| SDA/MOSI (DI) | pin 11 (MOSI) |
| SDO/MISO | pin 12 (MISO) |
| SCL/SCK | pin 13 (SCK) |
| CS | pin 10 |
| INT | pin 9 |
| RST | pin 8 |
| 3V3, GND | 3.3 V, GND |

Set the board's PS0 and PS1 jumpers for SPI as SparkFun's hookup guide
describes; the board ships set for I2C. Wire all 8 SPI0 signals using the
BOM's 200 mm female-to-female Dupont jumpers onto soldered 2.54 mm pin
headers on the BNO086 and Teensy (or solder 24 AWG silicone leads directly;
do not use a 4-pin Qwiic cable). Mount it flat, x forward, on the standoffs
in the front core half (D8). `docs/calibration.md` checks the axis signs.

**VL53L1X range sensor (SparkFun Qwiic, I2C0 at 400 kHz):**

| VL53L1X | Teensy |
|---|---|
| SDA | pin 18 (SDA0) |
| SCL | pin 19 (SCL0) |
| 3V3, GND | 3.3 V, GND |

It sits on the ToF bracket on the front end wall. Plug the BOM's **150 mm**
Qwiic breadboard jumper (`SparkFun PRT-17912`, 4-pin JST-SH to 4x 2.54 mm male
pins: Black = GND, Red = 3.3 V, Blue = SDA, Yellow = SCL; active replacement
for retired `PRT-14425`) into **4 of the BOM's 200 mm female-to-female Dupont
jumper wires** and sleeve the inline pin-to-socket joint with heat-shrink
tubing to make a **350 mm** Qwiic-to-female-socket harness (a bare 150 mm
cable is too short for the ~205–235 mm routed run, and the female sockets mate
directly with the Teensy 4.1's 2.54 mm male pin headers). Route it straight
through the aligned ToF cable slot in the `tof_mount` flange and front core
end wall (inside the hip block's ToF notch), back through the core cavity, and
up through the e-box floor harness slot to the Teensy.
Route each leg's 24 V drops, CAN twisted pair, and sleeved FSR tail out of
the core through its corner's side-wall leg harness pass-through cutout
(`x = +/-130 mm, z = 31 mm`).

**FSR402 foot sensors (one per foot):**

```
3.3 V --- FSR402 ---+--- Teensy analog pin
                    |
                  10 kohm
                    |
                   GND
```

| Foot | Teensy pin |
|---|---|
| FL | 14 (A0) |
| FR | 15 (A1) |
| BL | 16 (A2) |
| BR | 17 (A3) |

The Teensy's analog inputs take **3.3 V at most**; never feed a divider from
5 V. Each FSR tail leaves its foot cup through the slot, runs in the groove on
the rear distal link's inboard face, and up the leg to the core, with a loose
service loop at every joint so ab/ad and pitch never pull on it. Put the
10 kohm resistors at the Teensy end. Keep the FSR tails in their own bundle,
apart from the 24 V driver drops, and sleeve each tail (heat-shrink or
braided sleeve) where it crosses the ab/ad hinge: a 24 V drop chafed onto a
tail would reach the Teensy's 3.3 V rail or an analog pin, neither of which
takes more than 3.3 V. Series resistors at the Teensy end are the owner's
option (D57).

---

## 6. Fan

The 30 mm 5 V fan in the e-box lid takes 5 V from Pi header pin 4 and ground
from pin 6, and exhausts upward into the 15 mm gap under the battery cradle.

---

## 7. Before first power

1. With the battery out, check for no short between 24 V and ground at the
   star bus. Before that, read what arrived (D52), and stop on any of these:
   the 12 and 16 AWG wire's listing or jacket must give its gauge, and its
   strands must be copper through (scrape one: silver-grey under the tin
   means copper-clad aluminium; send it back). No figure for its current is
   sourced: 12 AWG is taken as about 41 A, and the 40 A fuse lets 54 A run
   for ten minutes. The fuse must carry a maker's name and a rating of 32 V
   or more; an unmarked fuse is replaced by a branded ATO or ATOF one before
   the pack goes on. The Power Wheels adapter's own lead must be 12 AWG or
   heavier, or it is re-led with the BOM's 12 AWG before it carries the
   trunk's current.
2. CANH to CANL: about 60 ohm. Teensy VIN to the VUSB pad beside the cut
   trace: open circuit (the cut is made, section 1).
3. Read the voltage printed on each buck module's input capacitor, and the
   module's rated input: 35 V or more on both (the LM2596 takes 40 V; the
   drivers let the bus reach 26.5 V before they trip, D40, D52). Replace a
   module with 25 V capacitors. Then power the bucks alone from a
   current-limited bench supply at 24 V (1 A limit): LM2596 reads 5.0 V, Pi
   buck reads 5.1 V. Switch the bench supply off, lock the LM2596's trimmer
   (section 1), and the Pi buck's too if the module that came has one, let
   the epoxy set, switch on and read 5.0 V and 5.1 V again. Only then
   connect the Teensy and the Pi.
4. **Main switch ties (D53), before the pack goes on.** Hook the luggage
   scale through the key's loop and pull the key out of the pair held loose
   in your hand: note the force F (expect about 60 N). Tie the pair and the
   fuse holder on as in section 1. Pull the key out by its loop with one
   hand ten times: the fixed half must not move more than 2 mm on the wall,
   and the leads below the third pad must stay slack. Then lash the mated pair
   together with a cable tie lengthwise (over the loop and between the fixed
   half's two leads), pull the loop with the scale at 2 F for 10 s, and cut
   the lash: no tie may slip. If one does, the ties are not enough; D53 lists
   the fix. Then measure the positive along its route from where it leaves
   the adapter to the fuse holder: over 150 mm, stop; the pack does not go on
   until D53 is settled (section 1).
5. **Pack and adapter, before the legs are roped.** With a resistive load
   only (about 1.2, 0.8 and 0.6 ohm rated for 1 kW for 2 s, such as a
   battery load tester), load the pack through the adapter, fuse and loop
   key at about 20, 30 and 40 A for 2 s each. Note where the pack cuts out
   and whether it needs re-seating to recover; write it down. Kobalt
   publishes no overcurrent figure (D42). Without such a load, skip it: the
   motors are never used as the load (stalling them needs the full current
   limit, which commissioning does not set, and the firmware's following
   fault stops a held joint after 0.1 s), so the pack's cut-out stays
   unmeasured. No load tester is on the BOM: the owner's call (D42).
6. First battery power with the robot on its stand and the motors idle
   (`docs/safety.md`).

---

## 8. First powered session on the stand

1. **Ground offset (D57).** Keep hands clear of the legs and never physically
   stall a live joint (the firmware's 0.1 s following-error fault stops a held
   joint anyway, section 7 step 5, and `docs/safety.md` section 1 forbids
   hands near powered legs). Connect a DMM in DC MAX/MIN (peak) mode between
   the Teensy's GND and the negative of the driver farthest along the CAN
   chain and record the peak offset during either (a) unrestrained rapid
   joint-mode sweeps on the stand and a loaded stand on the floor, or (b) one
   unroped driver loaded in `odrivetool` current/torque mode while the Teensy
   polls CAN: peak under 1 V. Then check that `CAN frames dropped` and `CAN rx
   dropped` still read 0 and no `driver_silent` fault came.
2. **Logic supplies.** Read the LM2596 output again (5.0 V; the trimmer is
   locked, section 1) and run `vcgencmd get_throttled` on the Pi after 10
   minutes of camera streaming and joint moves on the stand: `0x0`
   means no under-voltage. Anything else: a shorter or heavier USB-C lead, or
   the Pi buck set nearer 5.2 V.
