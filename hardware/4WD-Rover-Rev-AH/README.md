# 4WD Rover PCB, revision AH

Rev AH removes the long J14 ground trace, its endpoint via, and the adjacent optional ground stitching via. J14 pin 3 connects through the ground pour.

Rev AG shortens the C1–U3 VMOT connection, adds a direct mixed-layer GND return for C1, and removes the long C1 and U4 ground branches. C2–C4 retain their existing local ground paths.

Rev AE removes the redundant bottom-layer ground loop around J1.

Rev AC removed the bottom-layer GND stub near TP3. Rev AD removes its leftover top-layer link and both vias.

Open `4WD-Rover.kicad_pro` in KiCad 10. Keep the project-local symbol and footprint libraries with the project. The routed prototype uses the same 120 × 93 mm outline as prior revisions and uses the LuaNode32 devkit with an ESP32-WROOM-32E-N4 (4 MB flash) soldered to the PCB. The module's antenna overhangs the board edge. [Espressif module datasheet](https://documentation.espressif.com/esp32-wroom-32e_esp32-wroom-32ue_datasheet_en.html)

Rev G uses a two-pin J11 for regulated 5 V. The external buck takes battery power from the switched harness.

Rev J restores the original pulse-induction detector topology in the rover schematic and PCB so the existing tuned firmware can use it.

The schematic shows all 13 probe pads in their corresponding schematic circuits. Pads use short silkscreen names and are excluded from the parts BOM because they are part of the PCB.

| Reference | Board legend | Signal |
|---|---|---|
| TP1 | GND | Ground near the controller and detector |
| TP2 | VMOT | Switched battery rail for the motor drivers |
| TP3 | 5V | Regulated buck output |
| TP4 | 3V3 | ESP32 and sensor supply |
| TP5 | MOTOR EN | GPIO4, active-low motor enable |
| TP6 | PI PULSE | GPIO5, detector pulse output |
| TP7 | PI ADC | GPIO39, detector sense input |
| TP8 | US TRIG | GPIO12, shared sensor trigger |
| TP9 | ECHO1 | J5 echo, GPIO26 |
| TP10 | ECHO2 | J6 echo, GPIO27 |
| TP11 | ECHO3 | J7 echo, GPIO14 |
| TP12 | ECHO4 | J8 echo, GPIO13 |
| TP13 | GND | Ground near the sensor headers |

Rev X depicts J9 and J10 as one battery-and-switch circuit and places J11 beside the controller regulator it feeds. Its netlist matches Rev W.

Rev Y removes the schematic wire that bypassed D1. The diode separates PI_DIV from PI_ADC, as on the routed PCB.

Rev Z uses the local Rev Y schematic layout and places J11, U2, C5–C8, TP3, and TP4 in a separate 3.3 V supply section below the controller. The netlist matches the local Rev Y.

Rev AA aligns J9 and J10 on a shared line parallel to the bottom edge. The row is set back to clear mounting hole H3. J11 and J13 share a line parallel to the right edge. All four wire entries face outward.

Rev AB aligns U3–U6 on 24 mm centers. U3 was moved and its affected traces were rerouted. TP2 moved to follow the VMOT feed.

J14 is the external buzzer module connector. The female 2.54 mm socket matches the working prototype’s two-wire hookup. Connect pin 1 (S) to the module’s signal pin and pin 3 to module ground. Pin 2 remains open, including when the module or its wiring diagram labels the middle pin +5 V. GPIO17 is WROOM pad 28 and continues to use the firmware’s existing 2 kHz PWM. This direct hookup is for the module already tested on the prototype.

## Power and programming

J10 connects the external main switch. Wire it between J10 pin 2 (battery positive) and pin 1 (switched VMOT). Tee the buck converter’s IN+ into the switched wire on the J10 pin 1 side of the switch. Connect the buck IN− to battery negative at the harness. The same switch then turns off the motor supply and the buck together.

Set the buck output to 5.0 V before plugging it into J11. Connect OUT+ to J11 pin 1 (+5 V) and OUT− to pin 2 (GND). That 5 V powers the detector coil circuit and U2, which supplies 3.3 V to the ESP32 and US-100 sensors. [Diodes Incorporated regulator datasheet](https://www.diodes.com/datasheet/download/AP7361C.pdf)

J12 carries signals and ground. Use a **3.3 V logic USB-to-UART adapter** and power the rover PCB through its normal 5 V buck circuit while programming.

| J12 pin | PCB signal | Connect to adapter |
|---|---|---|
| 1 | GND | GND |
| 2 | ESP TX | RX |
| 3 | ESP RX | TX |

To enter the serial bootloader, hold **BOOT**, press and release **RESET**, then release **BOOT**. Upload using the existing PlatformIO `esp32dev` environment. Press RESET with BOOT released to start the firmware. The board has no onboard USB-to-UART bridge or automatic bootloader control.

## Motor headers

J1–J4 use vertical, shrouded four-pin XH-style through-hole headers with an exact 2.54 mm pitch, matching the requested XH2.54-4P designation. The footprint is included in the project-local library. Genuine JST XH is nominally 2.50 mm pitch. Before ordering, check that the selected header mates with your motor plug and that its first-to-fourth pin center span is 7.62 mm. [JST XH datasheet](https://www.jst.com/wp-content/uploads/2025/06/eXH.pdf)

Verify each keyed plug's pin order from pin 1. The PCB expects one winding on pins 1–2 and the other on pins 3–4.

## Rover connectors

| Connector | Function |
|---|---|
| J1–J2 | Right motors M1–M2, STEP GPIO22, DIR GPIO23 |
| J3–J4 | Left motors M3–M4, STEP GPIO18, DIR GPIO19 |
| J5–J8 | US-100, pins 1–4 are 3.3 V, trigger, echo, GND |
| J9 | Battery, pin 1 positive and pin 2 ground |
| J10 | External switch, pin 1 switched VMOT and pin 2 battery positive |
| J11 | Regulated 5 V input, pin 1 +5 V and pin 2 GND |

All drivers share active-low enable on GPIO4, with a pull-up on the PCB to keep them off during reset. Motor connector pins 1–2 go to B2/B1, and pins 3–4 go to A1/A2. Verify winding pairs and wheel direction on the actual NEMA 17 motors. The US-100 headers share GPIO12 trigger. Echo pins for J5–J8 are GPIO26, GPIO27, GPIO14, and GPIO13, respectively. The GPIO12 pull-down holds the ESP32 flash-voltage strap low at reset. Check boot with the actual sensors attached. [Espressif ESP32 schematic checklist](https://docs.espressif.com/projects/esp-hardware-design-guidelines/en/latest/esp32/schematic-checklist.html)

## Integrated pulse-induction detector

The detector circuit is on the rover PCB. J13 is a two-pin, 3.50 mm-pitch screw terminal for the coil.

| Original detector pin | Revision AB connection |
|---|---|
| 1, ground | Rover GND |
| 2, 5 V | J11 pin 1, the buck converter’s regulated 5 V |
| 3, coil beginning | J13 pin 1, START, fed through R6 (33 Ω) |
| 4, coil ending | J13 pin 2, END, the Q1 collector node |
| 5, pulse control | ESP32 GPIO5, WROOM pad 29 |
| 6, analog sense | ESP32 GPIO39, WROOM pad 5, ADC1 channel 3 |

The rover firmware configures ADC1 channel 3. GPIO39 is the corresponding analog input on this ESP32, and GPIO3 remains UART0 RX at J12. The original detector board's six-pin header is now internal wiring except for the two coil leads. [Espressif ADC channel map](https://docs.espressif.com/projects/esp-idf/en/v4.4.2/esp32/api-reference/peripherals/adc.html)

The 33 Ω coil resistor, transistor stage, 10 kΩ / 10 kΩ divider, and 1N5817 match the original topology. D1 pin 2 connects directly to GPIO39, as in the original detector. Q1 uses the P2N2222AG C–B–E footprint and R6 uses the specified 1 W through-hole footprint. GPIO5 and the ADC1 channel are wired to their existing firmware assignments. [onsemi transistor pinout](https://www.onsemi.com/download/data-sheet/pdf/p2n2222a-d.pdf)

## Chassis mounting

Four Ø3.2 mm non-plated holes accept M3 screws. The centers are listed in millimetres from the top-left board corner, with X increasing to the right and Y increasing down in the top view.

| Hole | X | Y |
|---|---:|---:|
| H1 | 3.5 | 3.5 |
| H2 | 116.5 | 3.5 |
| H3 | 20.0 | 89.0 |
| H4 | 116.5 | 89.0 |

H3 is set inward along the bottom edge to clear battery connector J9. Each hole has a nominal Ø6.5 mm copper keepout for the screw head or standoff. Check hardware fit against these coordinates before drilling the chassis.

## Fabrication and bench checks

- Verify mounting coordinates, carrier orientation, harness connector fit, and antenna clearance in the enclosure. Use the mounting pattern above to check the chassis fit.
- Confirm the fabricator supports the WROOM footprint's 0.20 mm plated thermal drills and review exposed-pad paste and assembly with the assembler.
- Check regulator temperature and 3.3 V stability with Wi-Fi active and all sensors connected. Set each DRV8825 current limit from the actual phase-current rating and carrier sense resistance. Check board copper, switch, connector and capacitor ratings against the battery and load.
