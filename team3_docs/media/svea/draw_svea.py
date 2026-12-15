#!/usr/bin/env python3
"""Vector illustration of a SVEA (Traxxas TRX-4 base, ZED Box, power board + Clicker 4,
Hokuyo LiDAR, ZED camera), drawn from photos and the SVEA_Main_Platform assembly guide.
A stand-in for a real photo in the README.

    python3 draw_svea.py            -> svea_side.svg, svea_front.svg, svea_views.svg,
                                       svea_labeled.svg (+ .png if cairosvg is installed)
"""
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))

# palette: dark hardware, aluminium, one blue accent (the README blue)
TIRE, TIRE2, TREAD = '#1d2025', '#2a2e35', '#15171b'
FRAME, FRAME2 = '#2b2f36', '#3a3f48'
ALU, ALU2, ALU3 = '#c9ced4', '#a7aeb7', '#e6e9ec'
RIM, RIM2 = '#7d8590', '#5c636d'
BLACK, BLACK2 = '#17191d', '#23262c'
BLUE, BLUE_GLOW = '#2a78d6', '#7fb4f0'
PCB, PCB2 = '#2f7d4f', '#3f9a63'
SHADOW = '#000000'
INK, INK2, LINE = '#0b0b0b', '#52514e', '#898781'
FONT = "font-family='Inter, Helvetica, Arial, DejaVu Sans, sans-serif'"


def defs():
    return f"""
<defs>
  <linearGradient id='alu' x1='0' y1='0' x2='0' y2='1'>
    <stop offset='0' stop-color='{ALU3}'/><stop offset='0.55' stop-color='{ALU}'/><stop offset='1' stop-color='{ALU2}'/>
  </linearGradient>
  <linearGradient id='black' x1='0' y1='0' x2='0' y2='1'>
    <stop offset='0' stop-color='#30343b'/><stop offset='1' stop-color='{BLACK}'/>
  </linearGradient>
  <linearGradient id='frame' x1='0' y1='0' x2='0' y2='1'>
    <stop offset='0' stop-color='{FRAME2}'/><stop offset='1' stop-color='{FRAME}'/>
  </linearGradient>
  <linearGradient id='batt' x1='0' y1='0' x2='0' y2='1'>
    <stop offset='0' stop-color='#4a90e2'/><stop offset='1' stop-color='#1f5fae'/>
  </linearGradient>
  <radialGradient id='rim' cx='0.4' cy='0.35' r='0.7'>
    <stop offset='0' stop-color='#a4abb4'/><stop offset='1' stop-color='{RIM2}'/>
  </radialGradient>
  <radialGradient id='lens' cx='0.35' cy='0.35' r='0.7'>
    <stop offset='0' stop-color='#5b6b85'/><stop offset='0.5' stop-color='#1b2333'/><stop offset='1' stop-color='#05070a'/>
  </radialGradient>
  <radialGradient id='shadow' cx='0.5' cy='0.5' r='0.5'>
    <stop offset='0' stop-color='{SHADOW}' stop-opacity='0.28'/><stop offset='1' stop-color='{SHADOW}' stop-opacity='0'/>
  </radialGradient>
  <filter id='glow' x='-50%' y='-50%' width='200%' height='200%'>
    <feGaussianBlur stdDeviation='4'/>
  </filter>
</defs>"""


# ----------------------------------------------------------------------------- side view
def tire_side(cx, cy, r=84):
    s = [f"<circle cx='{cx}' cy='{cy}' r='{r}' fill='{TIRE}'/>"]
    n = 30
    for k in range(n):                                       # knobby tread blocks
        a = 2 * math.pi * k / n
        w = 13 if k % 2 else 9
        ro = r + (3 if k % 2 else 1)
        s.append(f"<rect x='{-w / 2:.1f}' y='{-ro:.1f}' width='{w}' height='12' rx='2.5' fill='{TREAD}' "
                 f"transform='translate({cx},{cy}) rotate({math.degrees(a):.1f})'/>")
    s.append(f"<circle cx='{cx}' cy='{cy}' r='{r - 13}' fill='{TIRE2}'/>")
    for k in range(18):                                      # sidewall lugs
        a = 2 * math.pi * (k + 0.5) / 18
        s.append(f"<rect x='-4' y='{-(r - 14)}' width='8' height='12' rx='3' fill='{TIRE}' "
                 f"transform='translate({cx},{cy}) rotate({math.degrees(a):.1f})'/>")
    s.append(f"<circle cx='{cx}' cy='{cy}' r='{r - 30}' fill='url(#rim)' stroke='{RIM2}' stroke-width='2'/>")
    for k in range(10):                                      # spokes
        a = math.degrees(2 * math.pi * k / 10)
        s.append(f"<rect x='-3.5' y='{-(r - 34)}' width='7' height='{r - 46}' rx='3' fill='{RIM2}' "
                 f"transform='translate({cx},{cy}) rotate({a:.1f})'/>")
    s.append(f"<circle cx='{cx}' cy='{cy}' r='{r - 33}' fill='none' stroke='#8f97a1' stroke-width='3'/>")
    for k in range(12):                                      # beadlock bolts
        a = 2 * math.pi * k / 12
        s.append(f"<circle cx='{cx + (r - 32) * math.cos(a):.1f}' cy='{cy + (r - 32) * math.sin(a):.1f}' r='1.8' fill='#c4c9cf'/>")
    s.append(f"<circle cx='{cx}' cy='{cy}' r='13' fill='{BLACK2}' stroke='#8f97a1' stroke-width='2'/>")
    s.append(f"<circle cx='{cx}' cy='{cy}' r='4' fill='#8f97a1'/>")
    return '\n'.join(s)


def spring(x1, y1, x2, y2, coils=9, width=13, color='#d8dde2'):
    """Coil-over shock from (x1,y1) (bottom) to (x2,y2) (top)."""
    L = math.hypot(x2 - x1, y2 - y1)
    ang = math.degrees(math.atan2(y2 - y1, x2 - x1))
    pts = []
    for k in range(coils * 2 + 1):
        t = 0.12 + 0.76 * k / (coils * 2)
        pts.append(f"{t * L:.1f},{(width / 2) * (1 if k % 2 else -1):.1f}")
    return (f"<g transform='translate({x1},{y1}) rotate({ang:.1f})'>"
            f"<rect x='0' y='-5' width='{L:.1f}' height='10' rx='5' fill='{BLACK2}'/>"
            f"<rect x='{0.5 * L:.1f}' y='-3' width='{0.5 * L:.1f}' height='6' rx='3' fill='#b9c0c8'/>"
            f"<polyline points='{' '.join(pts)}' fill='none' stroke='{color}' stroke-width='3.2' stroke-linejoin='round'/>"
            f"<circle cx='0' cy='0' r='6' fill='{FRAME2}'/><circle cx='{L:.1f}' cy='0' r='6' fill='{FRAME2}'/></g>")


def side_view(ox=0, oy=0):
    W1, W2, GY = 255, 725, 585          # rear / front wheel centre x, ground y
    WY = GY - 84
    s = [f"<g transform='translate({ox},{oy})'>"]
    s.append(f"<ellipse cx='{(W1 + W2) / 2}' cy='{GY + 4}' rx='370' ry='16' fill='url(#shadow)'/>")
    # far-side wheels peeking (depth)
    for wx in (W1 + 14, W2 + 14):
        s.append(f"<circle cx='{wx}' cy='{WY - 6}' r='84' fill='#2a2d33'/>")
    # chassis: frame rail, skid, motor, links
    s.append(f"<path d='M150,452 L840,452 L855,470 L840,478 L170,478 L150,466 Z' fill='url(#frame)'/>")
    s.append(f"<rect x='430' y='440' width='120' height='62' rx='10' fill='{FRAME}'/>")              # transmission / skid
    s.append(f"<rect x='548' y='448' width='70' height='40' rx='16' fill='#4a505a'/>")               # motor can
    for k in range(5):
        s.append(f"<rect x='{556 + k * 11}' y='452' width='4' height='32' rx='2' fill='#5d646f'/>")
    s.append(f"<rect x='{W1}' y='500' width='{W2 - W1}' height='9' rx='4' fill='{BLACK2}'/>")         # drive shaft
    for (a, b) in ((W1 + 10, 445), (W2 - 10, 535)):                                                 # links
        s.append(f"<line x1='{a}' y1='{WY + 10}' x2='{b}' y2='494' stroke='#3f444d' stroke-width='9' stroke-linecap='round'/>")
    # bumpers
    s.append(f"<path d='M120,446 L170,446 L170,470 L118,470 Q104,458 120,446 Z' fill='{BLACK2}'/>")
    s.append(f"<path d='M820,440 L880,440 Q896,452 880,470 L820,470 Z' fill='{BLACK2}'/>")
    # shock towers + coil-overs
    for wx, tx in ((W1, W1 + 98), (W2, W2 - 98)):
        s.append(f"<path d='M{tx - 16},460 L{tx + 16},460 L{tx + 9},394 L{tx - 9},394 Z' fill='{FRAME}'/>")
        s.append(spring(wx + (34 if wx == W1 else -34), WY - 30, tx, 400))
    # upper assembly, 40 px lower than drawn
    s.append("<g transform='translate(0,40)'>")
    # standoffs + plate mounts
    for x in (352, 618):
        s.append(f"<rect x='{x - 3}' y='366' width='6' height='48' fill='#b8bec6'/>")
    s.append(f"<path d='M318,356 L652,356 L664,370 L330,370 Z' fill='{BLACK2}'/>")
    # perforated top plate (slightly from above)
    s.append(f"<path d='M296,342 L700,342 L700,354 L296,354 Z' fill='#9aa1aa'/>")
    s.append(f"<path d='M296,342 L700,342 L716,328 L312,328 Z' fill='#c6ccd3'/>")
    for row in range(2):
        for k in range(26):
            x = 318 + k * 15.2 + row * 7
            y = 333 + row * 5.5
            s.append(f"<ellipse cx='{x:.1f}' cy='{y:.1f}' rx='2.6' ry='1.2' fill='#8b929b'/>")
    # cables
    s.append("<path d='M440,330 C455,300 470,310 488,300' fill='none' stroke='#e2554a' stroke-width='2.5'/>")
    s.append("<path d='M436,330 C452,292 520,286 560,302' fill='none' stroke='#1a1a1a' stroke-width='2.5'/>")
    s.append("<path d='M598,300 C610,280 640,286 650,270' fill='none' stroke='#dcdcdc' stroke-width='2'/>")
    # battery + holder (rear)
    s.append(f"<rect x='318' y='268' width='124' height='62' rx='6' fill='url(#batt)'/>")
    s.append(f"<rect x='318' y='268' width='124' height='62' rx='6' fill='{BLUE_GLOW}' opacity='0.35' filter='url(#glow)'/>")
    s.append(f"<rect x='326' y='276' width='56' height='16' rx='3' fill='#cfe3fb' opacity='0.85'/>")
    for k in range(4):
        s.append(f"<circle cx='{394 + k * 11}' cy='284' r='3.2' fill='#eaf4ff'/>")
    s.append(f"<path d='M312,330 L312,282 L322,282 L322,330 Z M438,330 L438,300 L448,300 L448,330 Z' fill='{ALU2}'/>")
    # ZED Box compute (middle): body + heatsink fins
    s.append(f"<rect x='456' y='256' width='138' height='74' rx='5' fill='url(#black)'/>")
    s.append(f"<rect x='456' y='226' width='138' height='34' rx='4' fill='url(#alu)'/>")
    for k in range(17):
        s.append(f"<rect x='{460 + k * 8}' y='222' width='4.2' height='30' rx='1.5' fill='{ALU3}' stroke='{ALU2}' stroke-width='0.8'/>")
    s.append(f"<rect x='466' y='292' width='26' height='10' rx='2' fill='#3b4048'/>")
    s.append(f"<rect x='498' y='292' width='14' height='10' rx='2' fill='#3b4048'/>")
    s.append(f"<circle cx='578' cy='298' r='4' fill='{BLUE}'/>")
    # antennas (on the compute box)
    for x, lean in ((468, -4), (484, 3)):
        s.append(f"<rect x='{x}' y='130' width='9' height='96' rx='4.5' fill='{BLACK}' transform='rotate({lean},{x + 4},226)'/>")
        s.append(f"<rect x='{x + 1}' y='212' width='7' height='14' rx='2' fill='#3a3f47' transform='rotate({lean},{x + 4},226)'/>")
    # power board + Clicker 4 stack in vented cases (front)
    s.append(f"<rect x='602' y='286' width='96' height='44' rx='4' fill='url(#black)'/>")
    s.append(f"<rect x='606' y='262' width='88' height='26' rx='3' fill='{BLACK2}'/>")
    for k in range(7):
        s.append(f"<path d='M{614 + k * 11},322 l6,-26' stroke='#454b55' stroke-width='3.2' stroke-linecap='round'/>")
    s.append(f"<rect x='604' y='254' width='92' height='8' rx='1.5' fill='{PCB}'/>")
    for k in range(10):
        s.append(f"<rect x='{610 + k * 8}' y='247' width='3' height='7' fill='#d4b04a'/>")
    # Hokuyo LiDAR on its mount (front, on top)
    s.append(f"<rect x='640' y='206' width='12' height='48' fill='{BLACK2}'/>")
    s.append(f"<rect x='626' y='176' width='54' height='34' rx='4' fill='url(#black)'/>")
    s.append(f"<rect x='631' y='150' width='44' height='28' rx='6' fill='#1b1e23'/>")
    s.append(f"<rect x='631' y='158' width='44' height='10' fill='#0b0d10'/>")
    s.append(f"<rect x='634' y='160' width='38' height='3' rx='1.5' fill='#3a4456'/>")
    s.append(f"<rect x='634' y='190' width='30' height='8' rx='1.5' fill='#3a3f47'/>")
    s.append('</g>')
    # ZED stereo camera on the front bumper
    s.append(f"<rect x='846' y='428' width='18' height='14' fill='{BLACK2}'/>")
    s.append(f"<rect x='836' y='398' width='52' height='32' rx='14' fill='#8f97a1'/>")
    s.append(f"<rect x='850' y='398' width='38' height='32' rx='12' fill='{BLACK}'/>")
    s.append(f"<circle cx='880' cy='414' r='8' fill='url(#lens)' stroke='#4a505a' stroke-width='2'/>")
    # wheel encoder disc hint (rear axle) + wheels
    s.append(tire_side(W1, WY))
    s.append(tire_side(W2, WY))
    s.append('</g>')
    return '\n'.join(s)


# ----------------------------------------------------------------------------- front view
def tire_front(cx, cy, w=78, h=172):
    s = [f"<rect x='{cx - w / 2}' y='{cy - h / 2}' width='{w}' height='{h}' rx='26' fill='{TIRE}'/>"]
    rows = 11
    for k in range(rows):                                  # tread blocks across the face
        y = cy - h / 2 + 10 + k * (h - 20) / (rows - 1)
        off = 7 if k % 2 else -7
        s.append(f"<rect x='{cx - w / 2 + 6 + off}' y='{y - 5:.1f}' width='{w / 2 - 10}' height='10' rx='3' fill='{TREAD}'/>")
        s.append(f"<rect x='{cx + 4 + off}' y='{y - 5:.1f}' width='{w / 2 - 10}' height='10' rx='3' fill='{TREAD}'/>")
    s.append(f"<rect x='{cx - w / 2}' y='{cy - h / 2}' width='{w}' height='{h}' rx='26' fill='none' stroke='#33373e' stroke-width='3'/>")
    return '\n'.join(s)


def front_view(ox=0, oy=0):
    CX, GY = 300, 585
    s = [f"<g transform='translate({ox},{oy})'>"]
    s.append(f"<ellipse cx='{CX}' cy='{GY + 4}' rx='250' ry='16' fill='url(#shadow)'/>")
    wy = GY - 86
    # axle + diff
    s.append(f"<rect x='{CX - 160}' y='{wy - 8}' width='320' height='16' rx='8' fill='{FRAME}'/>")
    s.append(f"<ellipse cx='{CX + 14}' cy='{wy}' rx='38' ry='32' fill='{FRAME2}'/>")
    s.append(f"<ellipse cx='{CX + 14}' cy='{wy}' rx='22' ry='18' fill='{FRAME}'/>")
    # shocks
    s.append(spring(CX - 150, wy - 18, CX - 70, 372))
    s.append(spring(CX + 150, wy - 18, CX + 70, 372))
    # chassis + bumper with the camera
    s.append(f"<rect x='{CX - 80}' y='356' width='160' height='100' rx='8' fill='url(#frame)'/>")
    s.append(f"<rect x='{CX - 46}' y='440' width='92' height='44' rx='6' fill='{BLACK2}'/>")
    # ZED stereo camera
    s.append(f"<rect x='{CX - 120}' y='396' width='240' height='48' rx='24' fill='{BLACK}'/>")
    s.append(f"<path d='M{CX - 96},396 L{CX - 96},444 A24,24 0 0 1 {CX - 96},396 Z' fill='#8f97a1'/>")
    s.append(f"<path d='M{CX + 96},396 L{CX + 96},444 A24,24 0 0 0 {CX + 96},396 Z' fill='#8f97a1'/>")
    for dx in (-70, 70):
        s.append(f"<circle cx='{CX + dx}' cy='420' r='14' fill='#2b2f36'/>")
        s.append(f"<circle cx='{CX + dx}' cy='420' r='10' fill='url(#lens)'/>")
        s.append(f"<circle cx='{CX + dx - 3}' cy='417' r='2.2' fill='#c9d6ea' opacity='0.7'/>")
    s.append(f"<text x='{CX}' y='425' {FONT} font-size='13' font-weight='700' fill='#c9ced4' text-anchor='middle'>ZED</text>")
    # top plate
    s.append(f"<rect x='{CX - 170}' y='336' width='340' height='12' rx='2' fill='#9aa1aa'/>")
    s.append(f"<rect x='{CX - 175}' y='328' width='350' height='9' rx='2' fill='#c6ccd3'/>")
    # compute box (left) with heatsink
    s.append(f"<rect x='{CX - 168}' y='262' width='132' height='68' rx='5' fill='url(#black)'/>")
    s.append(f"<rect x='{CX - 168}' y='236' width='132' height='30' rx='4' fill='url(#alu)'/>")
    for k in range(16):
        s.append(f"<rect x='{CX - 165 + k * 8}' y='232' width='4.2' height='28' rx='1.5' fill='{ALU3}' stroke='{ALU2}' stroke-width='0.8'/>")
    # board stack (right)
    s.append(f"<rect x='{CX + 40}' y='272' width='120' height='58' rx='4' fill='url(#black)'/>")
    for k in range(8):
        s.append(f"<path d='M{CX + 52 + k * 13},322 l6,-34' stroke='#454b55' stroke-width='3.2' stroke-linecap='round'/>")
    s.append(f"<rect x='{CX + 42}' y='264' width='116' height='8' rx='1.5' fill='{PCB}'/>")
    # LiDAR (centre)
    s.append(f"<rect x='{CX - 8}' y='268' width='16' height='62' fill='{BLACK2}'/>")
    s.append(f"<rect x='{CX - 36}' y='232' width='72' height='40' rx='4' fill='url(#black)'/>")
    s.append(f"<rect x='{CX - 26}' y='240' width='52' height='14' rx='2' fill='#2d3138'/>")
    s.append(f"<text x='{CX}' y='251' {FONT} font-size='9' font-weight='700' fill='#e6e9ec' text-anchor='middle'>HOKUYO</text>")
    s.append(f"<rect x='{CX - 30}' y='192' width='60' height='42' rx='8' fill='#1b1e23'/>")
    s.append(f"<rect x='{CX - 30}' y='203' width='60' height='14' fill='#0b0d10'/>")
    s.append(f"<rect x='{CX - 26}' y='207' width='52' height='4' rx='2' fill='#3a4456'/>")
    # antennas (right, behind)
    for x, lean in ((CX + 120, -5), (CX + 140, 4)):
        s.append(f"<rect x='{x}' y='136' width='11' height='130' rx='5.5' fill='{BLACK}' transform='rotate({lean},{x + 5},264)'/>")
        s.append(f"<rect x='{x - 1}' y='250' width='13' height='16' rx='2' fill='#3a3f47' transform='rotate({lean},{x + 5},264)'/>")
    # wheels
    s.append(tire_front(CX - 196, wy))
    s.append(tire_front(CX + 196, wy))
    s.append('</g>')
    return '\n'.join(s)


# ----------------------------------------------------------------------------- files
def svg(w, h, body):
    return (f"<svg xmlns='http://www.w3.org/2000/svg' viewBox='0 0 {w} {h}' width='{w}' height='{h}'>"
            f"{defs()}\n{body}\n</svg>\n")


def label(x, y, tx, ty, text, sub='', anchor='start'):
    """Leader line from the part (x,y) to the text at (tx,ty)."""
    mid = f'{tx - (10 if anchor == "start" else -10)},{ty - 5}'
    s = [f"<polyline points='{x},{y} {mid} {tx - (4 if anchor == 'start' else -4)},{ty - 5}' fill='none' stroke='{LINE}' stroke-width='1.4'/>",
         f"<circle cx='{x}' cy='{y}' r='3.5' fill='{BLUE}' stroke='#ffffff' stroke-width='1.5'/>",
         f"<text x='{tx}' y='{ty}' {FONT} font-size='17' font-weight='700' fill='{INK}' text-anchor='{anchor}'>{text}</text>"]
    if sub:
        s.append(f"<text x='{tx}' y='{ty + 20}' {FONT} font-size='14' fill='{INK2}' text-anchor='{anchor}'>{sub}</text>")
    return '\n'.join(s)


def tag(x, y, tx, ty, text, anchor='start'):
    """Big short label (readable when the image is shown small) with a leader line to (x, y)."""
    end = tx + (-8 if anchor == 'end' else 8)
    return (f"<line x1='{end}' y1='{ty - 10}' x2='{x}' y2='{y}' stroke='{LINE}' stroke-width='2'/>"
            f"<circle cx='{x}' cy='{y}' r='6' fill='{BLUE}' stroke='#ffffff' stroke-width='2'/>"
            f"<text x='{tx}' y='{ty}' {FONT} font-size='28' font-weight='700' fill='{INK}' "
            f"text-anchor='{anchor}'>{text}</text>")


def side_tags():
    """Side view with a few big labels, for a narrow column of the README."""
    body = [side_view(0, 0),
            tag(493, 200, 400, 110, 'Wi-Fi / 4G', 'end'),
            tag(655, 228, 730, 110, 'LiDAR'),
            tag(560, 335, 175, 235, 'Jetson', 'end'),
            tag(370, 345, 175, 365, 'Battery', 'end'),
            tag(255, 500, 175, 570, 'Encoders', 'end'),
            tag(690, 310, 935, 330, 'PX4 board'),
            tag(850, 415, 935, 440, 'Camera')]
    return (f"<svg xmlns='http://www.w3.org/2000/svg' viewBox='-20 60 1150 570' width='1150' height='570'>"
            f"{defs()}\n" + '\n'.join(body) + "\n</svg>\n")


def main():
    files = {
        'svea_side.svg': svg(1000, 620, side_view(0, 0)),
        'svea_front.svg': svg(600, 620, front_view(0, 0)),
        'svea_views.svg': svg(1600, 620, side_view(0, 0) + front_view(1000, 0)),
    }
    ox, oy = 380, 110
    lab = [side_view(ox, oy)]
    lab += [
        label(ox + 474, oy + 190, ox + 420, 60, 'Wi-Fi / 4G antennas', 'V2V over FleetMQ', 'end'),
        label(ox + 653, oy + 205, ox + 720, 60, 'Hokuyo 2D LiDAR', 'localization, obstacles', 'start'),
        label(ox + 520, oy + 300, 330, oy + 250, 'ZED Box (Jetson)', 'ROS 2 on board', 'end'),
        label(ox + 330, oy + 345, 330, oy + 350, 'Battery', '', 'end'),
        label(ox + 695, oy + 345, 1330, oy + 330, 'Power board + Clicker 4', 'PX4 actuation, ESC, servos', 'start'),
        label(ox + 890, oy + 414, 1330, oy + 430, 'ZED stereo camera', '', 'start'),
        label(ox + 848, oy + 462, 1330, oy + 530, 'Traxxas TRX-4 1:10 chassis', 'wheel encoders on the rear axle', 'start'),
    ]
    files['svea_labeled.svg'] = svg(1620, 740, '\n'.join(lab))
    files['svea_side_labels.svg'] = side_tags()
    for name, txt in files.items():
        with open(os.path.join(HERE, name), 'w') as f:
            f.write(txt)
        try:
            import cairosvg
            cairosvg.svg2png(bytestring=txt.encode(), write_to=os.path.join(HERE, name[:-4] + '.png'), scale=2)
        except ImportError:
            pass
        print('written', name)


if __name__ == '__main__':
    main()
