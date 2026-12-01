#!/usr/bin/env python3
"""
kiyocore_sch.py  —  generate Kiyocore.kicad_sch (KiCad 8 eeschema schematic)

Writes a module-level wiring schematic directly as a KiCad 8 .kicad_sch
S-expression: module boxes, pin stubs, orthogonal wires and net labels for
every connection on the robot. No GUI, no external libs — pure stdlib.

    python3 kiyocore_sch.py        ->  Kiyocore.kicad_sch
Open in KiCad 8 eeschema (File > Open). Export a figure with
File > Plot (SVG / PDF).  (KiCad 7: change VERSION to 20211123 and remove
the 'exclude_from_sim' lines.)
"""
import uuid, datetime, pathlib

VERSION = "20231120"           # KiCad 8 schematic format
U = lambda: str(uuid.uuid4())
S = []                         # collected s-expr items

# ---- primitives ----------------------------------------------------------
def rect(x, y, w, h, width=0.254):
    S.append(f'''  (rectangle (start {x} {y}) (end {x+w} {y+h})
    (stroke (width {width}) (type default)) (fill (type none)) (uuid "{U()}"))''')

def text(x, y, s, size=1.2, just="left", bold=False):
    b = " (bold yes)" if bold else ""
    j = "" if just == "center" else f" (justify {just})"   # KiCad: center = omit justify token
    S.append(f'''  (text "{s}" (exclude_from_sim no) (at {x} {y} 0)
    (effects (font (size {size} {size}){b}){j}) (uuid "{U()}"))''')

def wire(pts, width=0):
    # KiCad wires are 2-point segments; split any multi-point route.
    for (x1, y1), (x2, y2) in zip(pts, pts[1:]):
        S.append(f'''  (wire (pts (xy {x1} {y1}) (xy {x2} {y2})) (stroke (width {width}) (type default)) (uuid "{U()}"))''')

def label(x, y, net, size=1.1, rot=0, just="left"):
    S.append(f'''  (label "{net}" (at {x} {y} {rot})
    (effects (font (size {size} {size})) (justify {just} bottom)) (uuid "{U()}"))''')

def junction(x, y):
    S.append(f'  (junction (at {x} {y}) (diameter 0.9) (color 0 0 0 0) (uuid "{U()}"))')

def gnd(x, y):
    # small ground graphic + wire stub
    wire([(x, y), (x, y+2.5)])
    S.append(f'  (polyline (pts (xy {x-2.5} {y+2.5}) (xy {x+2.5} {y+2.5})) (stroke (width 0.3) (type default)) (fill (type none)) (uuid "{U()}"))')
    S.append(f'  (polyline (pts (xy {x-1.6} {y+3.6}) (xy {x+1.6} {y+3.6})) (stroke (width 0.3) (type default)) (fill (type none)) (uuid "{U()}"))')
    S.append(f'  (polyline (pts (xy {x-0.7} {y+4.7}) (xy {x+0.7} {y+4.7})) (stroke (width 0.3) (type default)) (fill (type none)) (uuid "{U()}"))')

def module(x, y, w, h, name, subs):
    rect(x, y, w, h)
    text(x + w/2, y + 3.6, name, size=1.7, just="center", bold=True)
    for i, t in enumerate(subs):
        text(x + 2, y + 7.5 + i*3.2, t, size=1.05, just="left")

def pin(x, y, dx, dy, name):
    """short pin stub from (x,y) outward by (dx,dy) with a pin label."""
    wire([(x, y), (x+dx, y+dy)])

# ---- layout (mm, A3 landscape 420x297) -----------------------------------
# sensors
module(18, 24, 58, 18, "MPU6050",       ["IMU — accel + gyro"])
module(18, 50, 58, 18, "RPLIDAR A1",    ["360 deg 2D LiDAR (mapping)"])
# power
module(18, 92, 58, 16, "USB power bank",["5 V output"])
module(18, 120, 58, 20,"4S 18650 + BMS",["~14.8 V nominal"])
module(18, 164, 58, 16,"Buck converter",["step-down -> 5 V logic"])
# compute / mcu
module(108, 86, 72, 50, "Raspberry Pi 4B",
       ["USB0 -> RPLIDAR", "USB1 -> ESP32 (micro-ROS)",
        "I2C: SDA GPIO2 / SCL GPIO3", "5 V <- power bank"])
module(200, 82, 76, 62, "ESP32-WROOM",
       ["micro-ROS: esp32_motor_node", "sub /cmd_vel  PWM 90-240",
        "FL 12/13/EN4   RL 16/17/EN5", "FR 27/26/EN25  RR 33/32/EN14"])
# drivers
module(300, 50, 64, 36, "L298N #1  LEFT",
       ["ENA/IN1/IN2 -> FL", "ENB/IN3/IN4 -> RL", "Vs 14.8 V  +5 V logic"])
module(300, 172, 64, 36, "L298N #2  RIGHT",
       ["ENA/IN1/IN2 -> FR", "ENB/IN3/IN4 -> RR", "Vs 14.8 V  +5 V logic"])
# motors
for (mx, my, mt, ml) in [(382, 44, "M3", "TT motor FL"),
                          (382, 70, "M4", "TT motor RL"),
                          (382, 168, "M1", "TT motor FR"),
                          (382, 194, "M2", "TT motor RR")]:
    rect(mx, my, 32, 16)
    text(mx + 5, my + 6, mt, size=1.6, just="left", bold=True)
    text(mx + 2, my + 12, ml, size=0.95, just="left")

# ---- connections ---------------------------------------------------------
# RPLIDAR -> Pi USB0
wire([(76, 59), (92, 59), (92, 96), (108, 96)]); label(84, 76, "USB_ttyUSB0", rot=90)
# MPU6050 -> Pi I2C
wire([(76, 33), (100, 33), (100, 104), (108, 104)]); label(102, 70, "I2C_GPIO2_3", rot=90)
# power bank -> Pi 5V
wire([(76, 100), (88, 100), (88, 124), (108, 124)]); label(90, 116, "P5V", rot=90)
# battery -> buck
wire([(47, 140), (47, 164)]); label(48, 154, "VBAT_14V8")
# Pi -> ESP32 USB micro-ROS
wire([(180, 110), (200, 110)]); label(182, 108, "USB_ttyACM0_microROS")
# ESP32 -> L298N#1 (GPIO FL,RL)
wire([(276, 96), (288, 96), (288, 64), (300, 64)]); label(282, 82, "GPIO_FL_RL", rot=90)
# ESP32 -> L298N#2 (GPIO FR,RR)
wire([(276, 128), (288, 128), (288, 186), (300, 186)]); label(282, 150, "GPIO_FR_RR", rot=90)
# L298N#1 -> motors FL, RL
wire([(364, 60), (382, 52)]); label(366, 55, "OUT1_2")
wire([(364, 76), (382, 78)]); label(366, 80, "OUT3_4")
# L298N#2 -> motors FR, RR
wire([(364, 182), (382, 176)]); label(366, 178, "OUT1_2")
wire([(364, 198), (382, 202)]); label(366, 204, "OUT3_4")

# --- power buses along the bottom ---
# VM (14.8 V motor supply): battery -> bus -> both L298N Vs
wire([(76, 130), (84, 130), (84, 250), (320, 250)])
wire([(330, 86), (330, 94)]); label(331, 94, "VM_14V8", rot=90)        # up to L298N#1
wire([(312, 250), (312, 208)]); junction(312, 250)       # up to L298N#2
label(160, 248, "VM_14V8")
# +5 V logic (buck): buck -> bus -> both L298N +5V
wire([(76, 172), (80, 172), (80, 262), (330, 262)])
wire([(344, 86), (344, 94)]); label(345, 94, "LOGIC_5V", rot=90)
wire([(326, 262), (326, 208)]); junction(326, 262)
label(170, 260, "LOGIC_5V")
# ESP32 powered over the Pi USB link (note, not a separate rail)

# GND star-point
gnd(150, 275)
text(156, 279, "Common GND — star-point at battery (-) / BMS", size=1.2, just="left")

# ---- assemble file -------------------------------------------------------
today = datetime.date.today().isoformat()
header = f'''(kicad_sch
  (version {VERSION})
  (generator "eeschema")
  (generator_version "8.0")
  (uuid "{U()}")
  (paper "A3")
  (title_block
    (title "Kiyocore — Wiring Schematic")
    (date "{today}")
    (rev "1.0")
    (company "Zero State Logic")
  )
  (lib_symbols)
'''
footer = '''  (sheet_instances
    (path "/" (page "1"))
  )
)
'''
out = pathlib.Path("Kiyocore.kicad_sch")
out.write_text(header + "\n".join(S) + "\n" + footer, encoding="utf-8")
print(f"wrote {out}  ({len(S)} items)")
