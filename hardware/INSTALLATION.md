# Installation sheet (draft, design stage)

**Status:** this describes how the retrofit kit is meant to be fitted. It has not been done on a car, nothing here is tested, and the kit does not exist yet. Parts and values marked [VERIFY] are open. Do not treat it as an instruction to wire a real vehicle.

## What goes where

| Part | Place | Held by |
|---|---|---|
| Roof pod | front of the roof, centred, antennas facing the road | adhesive and magnets (D13) |
| Control unit | inside the cabin near the headlight circuit or fuse box | screws or cable ties through its two tabs |
| Pod cable | from the pod, in through a door seal or along the A-pillar, to the control unit | clips; route and cable length not chosen |

## Before you start
1. Park the car, switch off, take the key out. Disconnect the battery negative [VERIFY: some cars need a reset after this].
2. Find, in the car's own wiring diagram, the **high-beam control line** that the relay will interrupt. It must be a low-current control line, not the lamp supply. Which wire this is differs per car. [VERIFY per vehicle]
3. Find a **switched 12 V** source with its own fuse slot, and a good ground.

## Steps
1. **Pod.** Clean the roof patch and check it is steel: magnets need it, and aluminium or composite roofs need adhesive only [VERIFY holding strength and effect on paint]. Press the pod down. Keep the roof ahead of it clear. Connect nothing yet.
2. **Pod cable.** Route it to the control unit without pinching it in the door seal. Leave a drip loop where it leaves the pod. Strain relief at the pod end is not designed yet.
3. **Control unit.** Fix it dry and out of reach of heat. Open the lid (4 x M3), bring each cable in through its gland (vehicle CAN, 12 V in and headlight circuit on one wall, the pod cable on the side wall; glands are not chosen) and tighten the glands.
4. **Power.** 12 V in goes through a fuse (3 A is a placeholder [P]) to the switched source. Ground to chassis.
5. **Headlight circuit.** Cut the high-beam control line at an accessible point. Wire the driver side to the terminal marked HB_IN and the lamp side to HB_OUT. With no power, the relay joins them, so the car behaves as if the unit were not there.
6. **CAN (optional).** Tap the vehicle bus for ambient light and speed only if the car's documentation allows it [VERIFY]. Without it the pod's light sensor and GNSS are used.
7. **Pod cable at the control unit.** Plug it into the six-pin pod header. Check the pin order against the schematic before powering up.
8. Close the lid. Reconnect the battery.

## Checks before driving
- **Fail-safe first.** With the unit **unpowered** (fuse out), switch the driver's high beam on: it must work exactly as before. If it does not, stop and undo the headlight wiring.
- Power on. The status LED comes on. Pod link and GNSS fix: not specified yet.
- Driver's high beam still works with no oncoming car in range.
- Never test with another vehicle in front of the beam until the fail-safe check has passed.

## Not decided or not checked
- Legal position of a roof-mounted device and of modifying the headlight circuit in India, and the effect on insurance or warranty [VERIFY].
- Radio licence and permitted 5.9 GHz use in India [VERIFY].
- Waterproofing, vibration and heat ratings: none claimed.
- Pod-to-control-unit cable type, length and connector.
- Which cars: the high-beam line, relay contact rating and CAN access differ per car.
- Who may fit it: this should be done by someone competent with vehicle electrics, not by a user following a leaflet.
