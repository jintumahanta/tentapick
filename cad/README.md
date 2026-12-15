# TentaPick CAD (Fusion 360)

| File | What it is |
|---|---|
| [`TentaPick.f3d`](TentaPick.f3d) | Fusion 360 archive: the full assembly with its 21 joints |
| [`TentaPick.step`](TentaPick.step) | STEP AP214 of the same assembly (94 named parts, opens in any CAD tool) |
| [`fusion_report.json`](fusion_report.json) | Check of the Fusion model against my design calculations, part by part |
| [`../docs/design/mass_props.json`](../docs/design/mass_props.json) | Mass, centre of mass and inertia of every link |

## Check of the model

| Components | Bodies | Rigid groups | Joints | Parts within tolerance | Worst volume difference | Worst centre-of-mass difference | Interferences |
|---|---|---|---|---|---|---|---|
| 94 | 272 | 17 | 21 / 21 | 94 / 94 | 0.59 % | 1.07 mm | 0 |

I compared every part's volume and centre of mass in Fusion 360 with the value from my mass and sizing calculations: all 94 parts agree within 0.6 % in volume and 1.1 mm in centre of mass. In my pose check ([`poses.json`](../docs/design/poses.json)) the home, ready, pick, grasp, reach and stow poses have no part collisions.

## Mass

Total **16.40 kg**; the moving arm (everything above the base) **11.03 kg**; the hand (link 6 with the fingers) **0.83 kg**.

| Group | Mass (kg) |
|---|---|
| actuator | 6.74 |
| structure | 3.58 |
| base | 2.35 |
| drive | 1.56 |
| allowance | 0.59 |
| gripper | 0.55 |
| electronics | 0.30 |
| pneumatic | 0.29 |
| safety | 0.22 |
| finger | 0.16 |
| sensor | 0.07 |

| Link | Mass (kg) | Centre of mass, home pose (m) |
|---|---|---|
| base | 5.370 | (-0.000, 0.000, 0.067) |
| link_1 | 4.508 | (-0.017, -0.014, 0.204) |
| link_2 | 3.514 | (-0.000, 0.074, 0.425) |
| link_3 | 1.056 | (0.004, 0.002, 0.544) |
| link_4 | 0.620 | (0.205, 0.001, 0.559) |
| link_5 | 0.501 | (0.348, 0.004, 0.574) |
| link_6 | 0.676 | (0.475, -0.003, 0.558) |

Fingers: base, middle and tip phalanx 13, 10 and 8 g each.

## Parts

### Base (fixed)

| Part | Mass (g) | Volume vs calculation | What it is |
|---|---|---|---|
| base_flange | 983 | 0.14 % | 12 mm mounting flange: 4 x M8 on a 170 mm circle + 2 dowels; bolts to a table or a mobile robot |
| base_drum | 515 | 0.39 % | Base drum 180 x 3 mm; houses the J1 drive and all the electronics |
| base_top | 732 | 0.24 % | 13 mm top plate holding the J1 crossed-roller bearing; RGB status ring |
| j1_bearing_outer | 174 | 0.10 % | J1 crossed-roller bearing 50 x 80 x 13 (outer race): carries the whole arm's tipping moment |
| j1_strainwave | 600 | 0.13 % | J1 strain-wave (harmonic) gear CSF-20-50 class: 50:1, zero backlash, 43 N.m rated / 56 N.m repeated peak |
| j1_motor_adapter | 115 | 0.01 % | Motor adapter plate on four standoffs |
| j1_motor | 1200 | 0.00 % | J1: NEMA 23 1.2 N.m integrated closed-loop stepper (driver + 14-bit encoder on the back, CAN bus), no brake |
| power_board | 150 | 0.01 % | Power board: input protection, fuses, 24 V motion rail, 24->12 V 8 A (servos), 24->12 V 3 A (pump/valve), 24->5 V 3 A (logic) |
| controller_board | 100 | 0.00 % | Controller: Teensy 4.1, CAN transceiver (3 joint motors), servo-bus transceiver (4 servos), MOSFETs (brakes, pump, valve), vacuum sensor, USB 3 hub (one cable to the host) |
| safety_relay | 120 | 0.00 % | Dual-channel E-stop safety relay |
| motion_contactor | 100 | 0.00 % | 24 V power relay switching the motion rail (opened by the safety relay) |
| vacuum_pump | 220 | 0.02 % | 12 V diaphragm vacuum pump, about -80 kPa |
| vacuum_valve | 60 | 0.00 % | 3-way vent valve + vacuum sensor |
| connectors | 50 | 0.00 % | Back panel: XT60 24 V in, M12 E-stop loop, USB-C to the host computer |

### Link 1: turret and shoulder (turns with J1)

| Part | Mass (g) | Volume vs calculation | What it is |
|---|---|---|---|
| j1_output_hub | 472 | 0.02 % | J1 output: strain-wave flexspline + hub through the bearing |
| j1_bearing_inner | 117 | 0.36 % | J1 crossed-roller bearing inner race |
| turret_plate | 530 | 0.02 % | 12 mm turret plate |
| shoulder_yoke | 843 | 0.05 % | Two 10 mm side plates of the shoulder |
| j2_motor | 1500 | 0.00 % | J2: NEMA 23 1.2 N.m integrated closed-loop stepper with 0.5 N.m power-off brake, CAN; sits inside the turret |
| j2_belt_drive | 78 | 0.07 % | HTD-3M 20:40 belt (2:1), 12 mm: motor -> strain-wave input; J2 total 100:1 (the belt only carries motor torque) |
| j2_strainwave | 850 | 0.07 % | J2 joint module: CSF-20-50 strain-wave set + crossed-roller output bearing in a 100 mm housing |
| j2_support_bearing | 38 | 0.12 % | Floating support bearing 6900 (10 x 22 x 6) opposite the J2 module |

### Link 2: upper arm (J2)

| Part | Mass (g) | Volume vs calculation | What it is |
|---|---|---|---|
| j2_output_flange | 101 | 0.17 % | J2 module output flange, bolted to the upper arm |
| j2_stub_axle | 49 | 0.09 % | Stub axle into the support bearing |
| upper_arm_plates | 621 | 0.07 % | Two 6 mm aluminium plates, 280 mm between axes |
| upper_arm_spacers | 91 | 0.08 % | Spacers, kept out of the elbow's swing |
| j3_motor_bracket | 101 | 0.01 % | J3 motor bracket (slotted: belt tension) |
| j3_motor | 1500 | 0.00 % | J3: NEMA 23 1.2 N.m integrated closed-loop stepper with 1.0 N.m power-off brake, low on the upper arm |
| j3_belt_drive | 78 | 0.33 % | HTD-3M 30:30 belt, 12 mm, 290 mm centres: J3 motor -> elbow strain-wave input |
| j3_strainwave | 850 | 0.08 % | J3 joint module: same CSF-20-50 + crossed-roller module as J2 (one design, used three times) |
| j3_support_bearing | 23 | 0.23 % | Floating support bearing 6900 at the elbow |

### Link 3: elbow (J3)

| Part | Mass (g) | Volume vs calculation | What it is |
|---|---|---|---|
| j3_output_flange | 89 | 0.07 % | J3 module output flange |
| j3_stub_axle | 30 | 0.04 % | Elbow stub axle |
| elbow_housing | 705 | 0.15 % | Hollow elbow housing: J3 output on one side, forearm bearings in the nose, J4 servo in the pod |
| j4_bearings | 95 | 0.03 % | Two 6808 bearings (40 x 52 x 7), 65 mm apart: they carry the forearm, not the servo |
| j4_servo | 85 | 0.00 % | J4: Feetech STS3250 + GT2 20:80 belt (4:1) -> 6.0 N.m rated at the joint |
| j4_belt | 2 | 0.25 % | GT2 6 mm belt |

### Link 4: forearm (J4)

| Part | Mass (g) | Volume vs calculation | What it is |
|---|---|---|---|
| forearm_tube | 190 | 0.47 % | 40 x 2.5 mm forearm tube, rolls in the two elbow bearings (J4); cables run inside |
| j4_driven_pulley | 18 | 0.45 % | GT2 80-tooth pulley clamped on the tube |
| wrist_fork | 261 | 0.10 % | Wrist fork: two plates with the J5 bearings and a shelf for the J5 servo |
| j5_bearings | 16 | 0.00 % | Two 6800 bearings (10 x 19 x 5): the wrist hangs on these, not on the servo |
| j5_servo | 85 | 0.01 % | J5: Feetech STS3250 + 20:60 spur gears (m 0.8) -> 4.5 N.m rated at the joint |

### Link 5: wrist (J5)

| Part | Mass (g) | Volume vs calculation | What it is |
|---|---|---|---|
| j5_axles | 23 | 0.01 % | Wrist axles in the J5 bearings |
| j5_gear | 80 | 0.14 % | 60-tooth J5 gear on the wrist axle |
| wrist_housing | 216 | 0.06 % | Wrist housing: J5 hub, two side walls around the J6 servo, nose with the J6 bearings |
| j6_bearings | 22 | 0.19 % | Two 6802 bearings (15 x 24 x 5) carry the tool flange and the gripper |
| j6_servo | 74 | 0.00 % | J6: Feetech STS3250 on the tool axis, through a jaw coupling (torque only) |
| wrist_camera | 65 | 0.15 % | Intel RealSense D405 (42 x 42 x 23 mm, 60 g, 7-50 cm) on the wrist, tilted 12 deg down |

### Link 6: tool flange and hand (J6)

| Part | Mass (g) | Volume vs calculation | What it is |
|---|---|---|---|
| j6_output | 55 | 0.26 % | Servo horn -> jaw coupling -> 15 mm shaft in the two bearings |
| tool_flange | 19 | 0.27 % | ISO 9409-1-31.5-4-M5 tool flange (4 x M5 on a 31.5 mm circle + dowel): any gripper can be fitted |
| gripper_adapter | 46 | 0.06 % | Adapter plate bolted to the tool flange |
| gripper_housing | 77 | 0.25 % | Printed PETG housing, lower half + back wall |
| gripper_cover | 43 | 0.29 % | Removable top cover (hide it to see the tendon drive) |
| servo_mount | 26 | 0.01 % | Servo plate + outboard bearing bracket: the spool shaft is held on both sides |
| gripper_servo | 74 | 0.00 % | Hand drive: Feetech STS3250 (torque-limited position mode = grip-force setting) |
| spool | 4 | 0.20 % | 8 mm spool (9 mm at the cable centre) on the servo spline; shaft carried by an MR84 bearing on the far side, so the servo bearing sees no bending |
| guide_rods | 16 | 0.07 % | Three 3 mm guide rods for the carriage |
| tendon_carriage | 72 | 0.05 % | Tendon carriage on three 11 mm polymer bushings; the cable clamps to its centre boss, so it is pulled on the axis |
| hand_cable | 0 | 0.05 % | 1.2 mm Dyneema cable: spool -> carriage centre, straight along the tool axis (1:1) |
| series_springs | 2 | 0.16 % | Five extension springs (0.7 mm wire, 14 coils, 1.36 N/mm, Dyneema tether inside): each finger stops on its own when it touches |
| tendons_palm | 0 | 0.13 % | Tendons from the springs through the palm and round the base pulleys |
| palm | 162 | 0.06 % | 8 mm palm: five finger clevises with extension stops, base pulleys, tendon holes, cup bushing |
| palm_vacuum_port | 6 | 0.10 % | Vacuum enters through a drilled channel in the palm (side port + 6 mm hose); the hose then runs back through the wrist in a loose spiral (J6 turns +-180 deg) and down the forearm tube to the pump in the base |
| suction_cup | 31 | 0.02 % | Spring-loaded cup cartridge (15 mm travel) + 4-fold 32 mm bellows cup (about 15 mm more): 30 mm of give in total |
| finger1_springs1 | 1 | 0.29 % | Two torsion springs on joint 1 of finger 1: hold the finger open against its stop |
| finger2_springs1 | 1 | 0.30 % | Two torsion springs on joint 1 of finger 2: hold the finger open against its stop |
| finger3_springs1 | 1 | 0.63 % | Two torsion springs on joint 1 of finger 3: hold the finger open against its stop |
| finger4_springs1 | 1 | 0.73 % | Two torsion springs on joint 1 of finger 4: hold the finger open against its stop |
| finger5_springs1 | 1 | 0.23 % | Two torsion springs on joint 1 of finger 5: hold the finger open against its stop |

### Finger phalanges (5 fingers x 3)

Each finger: base, middle and tip phalanx in PA12 with silicone pads, 3 mm pins and POM pulleys; two torsion springs per joint hold it open against its stop (15 joints, 30 springs). 25 phalanx parts in all.

### Allowances (cables, screws, fittings)

| Where | Mass (g) | For |
|---|---|---|
| base | 250 | base wiring, connectors, screws |
| link_1 | 80 | cable loop through J1 |
| link_2 | 100 | drag chain, motor cables |
| link_3 | 50 | cables, screws |
| link_4 | 50 | cables and hose inside the tube |
| link_5 | 20 | camera cable, screws |
| link_6 | 40 | screws, crimps, hose fittings |
