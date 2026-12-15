#!/usr/bin/env python3
"""Diagrams for the README (SVG, + PNG if cairosvg is installed):

  v2v_architecture.svg   two cars on two machines, the V2V nodes (orange), the bridge and FleetMQ
  lab_setup.svg          the lab test of 2026-12-09: the ring with 4 simulated + 4 real SVEAs,
                         the host PC with the central MPC and the links over FleetMQ

    python3 draw_diagrams.py
"""
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))
FONT = "font-family='Inter, Helvetica, Arial, DejaVu Sans, sans-serif'"
INK, INK2, MUTED, LINE = '#0b0b0b', '#52514e', '#898781', '#9a998f'
SURF, PANEL, BORDER = '#ffffff', '#f6f6f3', '#d9d8d0'
BLUE, BLUE_BG = '#2a78d6', '#e8f1fc'
ORANGE, ORANGE_BG = '#eb6834', '#fdeee6'
NAVY, GREY_CAR = '#1b3f73', '#9fb8d9'
RED, GREEN = '#d93b2b', '#2e9e4f'


def esc(t):
    return t.replace('&', '&amp;').replace('<', '&lt;').replace('>', '&gt;')


def defs():
    return f"""<defs>
  <marker id='arr' viewBox='0 0 10 10' refX='9' refY='5' markerWidth='7' markerHeight='7' orient='auto-start-reverse'>
    <path d='M0,0 L10,5 L0,10 z' fill='{LINE}'/></marker>
  <marker id='arro' viewBox='0 0 10 10' refX='9' refY='5' markerWidth='7' markerHeight='7' orient='auto-start-reverse'>
    <path d='M0,0 L10,5 L0,10 z' fill='{ORANGE}'/></marker>
  <marker id='arrb' viewBox='0 0 10 10' refX='9' refY='5' markerWidth='7' markerHeight='7' orient='auto-start-reverse'>
    <path d='M0,0 L10,5 L0,10 z' fill='{BLUE}'/></marker>
</defs>"""


def text(x, y, t, size=14, weight=400, color=INK, anchor='start', italic=False):
    st = " font-style='italic'" if italic else ''
    return (f"<text x='{x}' y='{y}' {FONT} font-size='{size}' font-weight='{weight}' fill='{color}' "
            f"text-anchor='{anchor}'{st}>{esc(t)}</text>")


def box(x, y, w, h, fill=PANEL, stroke=BORDER, r=10, sw=1.5, dash=False):
    d = " stroke-dasharray='6 5'" if dash else ''
    return f"<rect x='{x}' y='{y}' width='{w}' height='{h}' rx='{r}' fill='{fill}' stroke='{stroke}' stroke-width='{sw}'{d}/>"


def node(x, y, w, name, sub='', v2v=False, h=52, accent=None):
    """A ROS node: name in monospace, a one-line description below."""
    if v2v:
        fill, stroke, col = ORANGE_BG, ORANGE, ORANGE
    elif accent == 'blue':
        fill, stroke, col = BLUE_BG, BLUE, BLUE
    else:
        fill, stroke, col = SURF, BORDER, INK
    s = [box(x, y, w, h, fill, stroke, 8, 1.6)]
    s.append(f"<text x='{x + 12}' y='{y + 22}' font-family='DejaVu Sans Mono, monospace' font-size='14' "
             f"font-weight='700' fill='{col}'>{esc(name)}</text>")
    if sub:
        s.append(text(x + 12, y + 41, sub, 12.5, color=INK2))
    return '\n'.join(s)


def arrow(pts, color='grey', label='', lx=None, ly=None, anchor='middle', mono=True, width=1.8):
    m, c = {'grey': ('arr', LINE), 'orange': ('arro', ORANGE), 'blue': ('arrb', BLUE)}[color]
    p = ' '.join(f'{x},{y}' for x, y in pts)
    s = [f"<polyline points='{p}' fill='none' stroke='{c}' stroke-width='{width}' marker-end='url(#{m})'/>"]
    if label:
        fam = "font-family='DejaVu Sans Mono, monospace'" if mono else FONT
        col = ORANGE if color == 'orange' else (BLUE if color == 'blue' else INK2)
        s.append(f"<text x='{lx}' y='{ly}' {fam} font-size='11.5' fill='{col}' text-anchor='{anchor}'>{esc(label)}</text>")
    return '\n'.join(s)


def cloud(cx, cy, w, h, title, sub):
    s = [f"<rect x='{cx - w / 2}' y='{cy - h / 2}' width='{w}' height='{h}' rx='{h / 2}' fill='{ORANGE_BG}' "
         f"stroke='{ORANGE}' stroke-width='2'/>",
         text(cx, cy - 4, title, 17, 700, ORANGE, 'middle'),
         text(cx, cy + 17, sub, 12.5, 400, INK2, 'middle')]
    return '\n'.join(s)


def svg(w, h, body):
    return (f"<svg xmlns='http://www.w3.org/2000/svg' viewBox='0 0 {w} {h}' width='{w}' height='{h}'>"
            f"{defs()}<rect width='{w}' height='{h}' fill='{SURF}'/>\n{body}\n</svg>\n")


# ----------------------------------------------------------------------------- V2V
def machine(x0, mirror, pc, car, other):
    """One machine: a car box with its nodes and the machine-level V2V nodes.
    mirror=False: car box on the left, machine nodes on the right (toward the centre)."""
    W = 640
    me = pc.split()[-1].lower()
    s = [box(x0, 70, W, 560, PANEL, BORDER, 14),
         text(x0 + 20, 102, pc, 19, 700)]
    cx = x0 + (330 if mirror else 20)            # car box
    mx = x0 + (20 if mirror else 370)            # machine-level column
    s.append(box(cx, 122, 290, 490, SURF, BLUE, 12, 1.8, dash=True))
    s.append(text(cx + 14, 146, f'car {car}', 15, 700, BLUE))
    s.append(text(cx + 14, 164, 'simulated or real SVEA', 12, 400, INK2, italic=True))
    nw = 252
    nx = cx + (14 if mirror else 24)
    s.append(node(nx, 180, nw, 'sim_svea / SVEA hw', 'odometry, actuation, delay'))
    s.append(node(nx, 262, nw, 'path_follower', 'pure pursuit + IDM or MPC speed', accent='blue'))
    s.append(node(nx, 370, nw, 'v2v_receiver', 'state of the leader from JSON', v2v=True))
    s.append(node(nx, 452, nw, 'v2v_link_monitor', 'stop if leader silent > 0.5 s', v2v=True))
    s.append(node(nx, 534, nw, 'v2v_gate', 'own odometry -> JSON, 10 Hz', v2v=True))
    # sim <-> follower
    s.append(arrow([(nx + 70, 232), (nx + 70, 262)]))
    s.append(arrow([(nx + 190, 262), (nx + 190, 232)]))
    s.append(text(nx + 76, 252, 'odom', 11, color=INK2))
    s.append(text(nx + 196, 252, 'cmd', 11, color=INK2))
    # receiver -> follower (short), link monitor -> follower along the outer edge
    s.append(arrow([(nx + 90, 370), (nx + 90, 314)], 'orange'))
    s.append(text(nx + 96, 348, 'leader x, y, v, a', 11, color=ORANGE))
    ox_ = nx - 12 if not mirror else nx + nw + 12
    side = nx if not mirror else nx + nw
    s.append(arrow([(side, 478), (ox_, 478), (ox_, 300), (side, 300)], 'orange'))
    # machine-level nodes
    mw = 250
    s.append(node(mx, 180, mw, 'foxglove_bridge', 'live view of all the cars'))
    s.append(node(mx, 262, mw, 'ring_mpc_node', 'central MPC (one machine only)', accent='blue'))
    s.append(node(mx, 370, mw, 'ros_fmq_bridge', 'ROS topics <-> FleetMQ (ZMQ)', v2v=True))
    s.append(node(mx, 534, mw, 'v2v_batcher', 'all local states, 1 array / 20 ms', v2v=True))
    g_edge = nx + nw if not mirror else nx
    b_edge = mx if not mirror else mx + mw
    mono = "font-family='DejaVu Sans Mono, monospace' font-size='10.5'"
    # gate -> batcher
    s.append(arrow([(g_edge, 560), (b_edge, 560)], 'orange'))
    s.append(f"<text x='{(g_edge + b_edge) / 2}' y='604' {mono} fill='{ORANGE}' text-anchor='middle'>state_json_local</text>")
    # batcher -> bridge
    s.append(arrow([(mx + 70, 534), (mx + 70, 422)], 'orange'))
    s.append(f"<text x='{mx + 78}' y='482' {mono} fill='{ORANGE}'>/{me}/v2v/state_json</text>")
    # bridge -> receiver (the leader on the other machine)
    s.append(arrow([(b_edge, 396), (g_edge, 396)], 'orange'))
    s.append(f"<text x='{(g_edge + b_edge) / 2}' y='414' {mono} fill='{ORANGE}' text-anchor='middle'>/{other}/…</text>")
    # bridge -> MPC (all states), MPC -> follower
    s.append(arrow([(mx + 190, 370), (mx + 190, 314)], 'blue'))
    s.append(text(mx + 196, 348, 'all states', 11, color=BLUE))
    s.append(arrow([(b_edge, 288), (g_edge, 288)], 'blue'))
    s.append(f"<text x='{(g_edge + b_edge) / 2}' y='280' {mono} fill='{BLUE}' text-anchor='middle'>mpc/cmd</text>")
    # lane from the bridge down to the cloud, on the inner side of the machine
    lane = mx + mw + 10 if not mirror else mx - 10
    inner = mx + mw if not mirror else mx
    return '\n'.join(s), (inner, 396, lane)


def v2v():
    """Two PCs, one ROS 2 graph each; the state of svea_e (PC 1) reaches its follower svea_f (PC 2).
    PC 2 is drawn as the mirror image of PC 1."""
    W, H = 1600, 985
    MONO = "font-family='DejaVu Sans Mono, monospace'"
    EDGE, GREY = '#2b2f36', '#6b7280'
    TOPIC_BG = '#e6effb'
    STACK_BG = '#fbe7dc'
    s = []

    def P(mir):
        X = (lambda x: W - x) if mir else (lambda x: x)
        RX = (lambda x, w: W - x - w) if mir else (lambda x, w: x)
        A = (lambda a: {'start': 'end', 'end': 'start'}.get(a, a)) if mir else (lambda a: a)
        return X, RX, A

    def node(x, y, w, h, name, sub='', stroke=EDGE, sw=1.6, fill=SURF, col=DARK, scol=INK2, mono=False):
        fam = MONO if mono else FONT
        out = [box(x, y, w, h, fill, stroke, 8, sw)]
        ny = y + h / 2 - 3 if sub else y + h / 2 + 6
        out.append(f"<text x='{x + w / 2}' y='{ny}' {fam} font-size='17' font-weight='700' fill='{col}' "
                   f"text-anchor='middle'>{esc(name)}</text>")
        if sub:
            out.append(text(x + w / 2, y + h / 2 + 19, sub, 14, 400, scol, 'middle'))
        return '\n'.join(out)

    def line(pts, color='grey', w=1.6, head=True):
        c = {'grey': GREY, 'orange': ORANGE, 'blue': BLUE}[color]
        m = {'grey': 'arrg', 'orange': 'arro', 'blue': 'arrb'}[color]
        pp = ' '.join(f'{x},{y}' for x, y in pts)
        me = f" marker-end='url(#{m})'" if head else ''
        return f"<polyline points='{pp}' fill='none' stroke='{c}' stroke-width='{w}' stroke-linejoin='round'{me}/>"

    def mono_lab(x, y, t, anchor='start', color=INK2, size=13):
        return (f"<text x='{x}' y='{y}' {MONO} font-size='{size}' fill='{color}' text-anchor='{anchor}'>"
                f"{esc(t)}</text>")

    CX, RXE, CY, RYE = 350, 300, 275, 42          # shared topic ellipse (PC 1 coordinates)

    def ell_y(x, top):
        d = max(0.0, 1 - ((x - CX) / RXE) ** 2) ** 0.5
        return CY - RYE * d if top else CY + RYE * d

    def pc(mir, title, cars, more, hot_slot, hot_kind):
        X, RX, A = P(mir)
        o = []
        o.append(box(RX(20, 660), 50, 660, 910, '#f4f5f7', '#d5d8de', 22, 2))
        o.append(text(X(44), 92, title, 26, 700, DARK, A('start')))
        o.append(text(X(44), 116, 'one ROS 2 graph · local DDS', 14.5, 400, INK2, A('start')))
        # shared topic
        o.append(f"<ellipse cx='{X(CX)}' cy='{CY}' rx='{RXE}' ry='{RYE}' fill='{TOPIC_BG}' stroke='{BLUE}' "
                 f"stroke-width='2.2'/>")
        o.append(f"<text x='{X(CX)}' y='{CY - 4}' {MONO} font-size='19' font-weight='700' fill='{BLUE}' "
                 f"text-anchor='middle'>/team3/v2v/state_json</text>")
        o.append(text(X(CX), CY + 19, 'shared topic of the cars on this PC', 14, 400, INK2, 'middle'))
        # batcher
        hot_out = hot_kind == 'out'
        o.append(node(RX(480, 160), 345, 160, 58, 'v2v_batcher', '1 array / 20 ms',
                      stroke=ORANGE if hot_out else EDGE, sw=3 if hot_out else 1.6))
        oc = 'orange' if hot_out else 'grey'
        ow = 3 if hot_out else 1.6
        o.append(line([(X(560), ell_y(560, False) + 2), (X(560), 343)], oc, ow))
        o.append(line([(X(640), 374), (X(705), 374), (X(705), 224)], oc, ow))
        # into the topic from the bridge
        ic = 'orange' if hot_kind == 'in' else 'grey'
        iw = 3 if hot_kind == 'in' else 1.6
        o.append(line([(X(625), 205), (X(600), ell_y(600, True) - 3)], ic, iw))
        # the cars
        for k, (ns, follows) in enumerate(cars):
            x0, y0 = 40 + k * 320, 440
            o.append(box(RX(x0, 300), y0, 300, 455, 'none', '#b9bcc2', 12, 1.6, dash=True))
            o.append(f"<text x='{X(x0 + 104)}' y='{y0 + 36}' {MONO} font-size='20' font-weight='700' "
                     f"fill='{DARK}' text-anchor='{A('start')}'>{esc(ns)}</text>")
            o.append(text(X(x0 + 104), y0 + 60, follows, 14.5, 400, INK2, A('start')))
            o.append(box(RX(x0 + 45, 215), y0 + 82, 215, 262, STACK_BG, ORANGE, 10, 1.6))
            o.append(f"<text x='{X(x0 + 152)}' y='{y0 + 104}' {MONO} font-size='14' font-weight='700' "
                     f"fill='{ORANGE}' text-anchor='middle'>v2v_stack</text>")
            hot = k == hot_slot
            gate_hot = hot and hot_kind == 'out'
            rec_hot = hot and hot_kind == 'in'
            nx, nw = x0 + 58, 190
            o.append(node(RX(nx, nw), y0 + 116, nw, 58, 'v2v_gate', 'own state → JSON',
                          stroke=ORANGE if gate_hot else EDGE, sw=3 if gate_hot else 1.6))
            o.append(node(RX(nx, nw), y0 + 194, nw, 58, 'v2v_receiver', 'keeps its leader',
                          stroke=ORANGE if rec_hot else EDGE, sw=3 if rec_hot else 1.6))
            o.append(node(RX(nx, nw), y0 + 272, nw, 58, 'link_monitor', 'timeout 0.5 s'))
            o.append(node(RX(nx, nw), y0 + 385, nw, 58, 'sim_svea', 'or a real SVEA'))
            # gate -> topic, topic -> receiver
            gx = x0 + 82
            o.append(line([(X(gx), y0 + 114), (X(gx), ell_y(gx, False) + 3)],
                          'orange' if gate_hot else 'grey', 3 if gate_hot else 1.6))
            rx_ = x0 + 28
            o.append(line([(X(rx_), ell_y(rx_, False) + 1), (X(rx_), y0 + 223), (X(nx) if not mir else X(nx) , y0 + 223)],
                          'orange' if rec_hot else 'grey', 3 if rec_hot else 1.6))
            # receiver -> link monitor -> car
            o.append(line([(X(nx + nw / 2), y0 + 252), (X(nx + nw / 2), y0 + 270)]))
            o.append(line([(X(nx + nw / 2), y0 + 330), (X(nx + nw / 2), y0 + 383)]))
            o.append(mono_lab(X(nx + nw / 2 + 8), y0 + 368, 'link_ok', A('start')))
            # car -> gate (odometry)
            ox = x0 + 274
            o.append(line([(X(nx + nw), y0 + 414), (X(ox), y0 + 414), (X(ox), y0 + 145), (X(nx + nw) , y0 + 145)]))
            lx, ly = X(ox + 13) if not mir else X(ox + 5), y0 + 280
            o.append(f"<text x='{lx}' y='{ly}' {MONO} font-size='13' fill='{INK2}' text-anchor='middle' "
                     f"transform='rotate(-90 {lx} {ly})'>odometry</text>")
        o.append(text(X(350), 930, more, 14.5, 400, INK2, 'middle'))
        return o

    s += pc(False, 'PC 1', [('/svea_d/', 'follows svea_c'), ('/svea_e/', 'follows svea_d')],
            '+ svea_a … svea_c', 1, 'out')
    s += pc(True, 'PC 2', [('/svea_g/', 'follows svea_f'), ('/svea_f/', 'follows svea_e (on PC 1)')],
            '+ svea_h … svea_j', 1, 'in')
    # central MPC on PC 1
    s.append(node(300, 66, 220, 60, 'ring_mpc_node', 'central MPC', stroke='none', fill=BLUE,
                  col='#ffffff', scol='#ffffff'))
    s.append(line([(410, ell_y(410, True) - 2), (410, 128)], 'blue', 2))
    s.append(mono_lab(418, 160, 'all states', 'start', BLUE))
    s.append(line([(522, 96), (655, 96), (655, 158)], 'blue', 2))
    s.append(mono_lab(530, 88, 'mpc/cmd', 'start', BLUE))
    # bridges (straddling their PC) and FleetMQ
    for x in (620, W - 620 - 140):
        s.append(node(x, 160, 140, 62, 'bridge_node', 'pub + sub', stroke=EDGE, sw=2.2, fill='#eceef2'))
    s.append(f"<circle cx='{W / 2}' cy='{82}' r='62' fill='{TOPIC_BG}' stroke='{BLUE}' stroke-width='2.2' "
             f"stroke-dasharray='7 6'/>")
    s.append(text(W / 2, 80, 'FleetMQ', 21, 700, DARK, 'middle'))
    s.append(text(W / 2, 102, 'WebRTC', 14, 400, INK2, 'middle'))
    # the hot path: PC 1 bridge -> FleetMQ -> PC 2 bridge; grey: the other direction
    s.append(f"<path d='M 705 158 Q 700 80 734 72' fill='none' stroke='{ORANGE}' stroke-width='3' "
             f"marker-end='url(#arro)'/>")
    s.append(f"<path d='M {W - 734} 92 Q {W - 712} 120 {W - 712} 156' fill='none' stroke='{ORANGE}' "
             f"stroke-width='3' marker-end='url(#arro)'/>")
    s.append(f"<path d='M {W - 690} 158 Q {W - 690} 70 {W - 736} 64' fill='none' stroke='{GREY}' "
             f"stroke-width='1.6' marker-end='url(#arrg)'/>")
    s.append(f"<path d='M 742 108 Q 724 124 726 156' fill='none' stroke='{GREY}' stroke-width='1.6' "
             f"marker-end='url(#arrg)'/>")
    extra = (f"<defs><marker id='arrg' viewBox='0 0 10 10' refX='9' refY='5' markerWidth='7' markerHeight='7' "
             f"orient='auto-start-reverse'><path d='M0,0 L10,5 L0,10 z' fill='{GREY}'/></marker></defs>")
    return svg(W, H, extra + '\n'.join(s))


# ----------------------------------------------------------------------------- lab
def car_on_ring(cx, cy, R, ang, color, name, real):
    x, y = cx + R * math.cos(ang), cy - R * math.sin(ang)
    deg = -math.degrees(ang) - 90                    # tangent, counter-clockwise
    s = [f"<g transform='translate({x:.1f},{y:.1f}) rotate({deg:.1f})'>"
         f"<rect x='-21' y='-12' width='42' height='24' rx='5' fill='{color}' stroke='#ffffff' stroke-width='2'/>"
         f"<rect x='{-21 if True else 0}' y='-12' width='9' height='24' rx='3' fill='#ffffff' opacity='0.35'/></g>"]
    lx, ly = cx + (R + 46) * math.cos(ang), cy - (R + 46) * math.sin(ang)
    s.append(text(f'{lx:.1f}', f'{ly + 5:.1f}', name, 14, 700 if real else 600, NAVY if real else INK2, 'middle'))
    return '\n'.join(s)


def lab():
    W, H = 1400, 790
    s = [text(30, 40, 'The lab test (KTH, 2026-12-09)', 24, 700),
         text(30, 62, '8 cars on one ring: 4 simulated on the host PC and 4 real SVEAs. They share the same ring '
                      'coordinates, so every car follows the one ahead, simulated or real.', 13.5, color=INK2)]
    cx, cy, R = 330, 420, 230
    s.append(f"<circle cx='{cx}' cy='{cy}' r='{R + 26}' fill='#e7e6e0'/>")
    s.append(f"<circle cx='{cx}' cy='{cy}' r='{R - 26}' fill='{SURF}'/>")
    s.append(f"<circle cx='{cx}' cy='{cy}' r='{R}' fill='none' stroke='#ffffff' stroke-width='2' stroke-dasharray='10 10'/>")
    s.append(text(cx, cy - 30, 'ring, radius 2.5 m', 15, 700, INK, 'middle'))
    s.append(text(cx, cy - 8, 'length 15.7 m', 13, 400, INK2, 'middle'))
    s.append(text(cx, cy + 22, 'driving counter-clockwise', 13, 400, INK2, 'middle'))
    s.append(f"<path d='M{cx + 46},{cy + 52} A60,60 0 0 1 {cx - 46},{cy + 52}' fill='none' stroke='{MUTED}' "
             f"stroke-width='2' marker-end='url(#arr)'/>")
    # traffic light at 20 deg
    a = math.radians(20)
    p1 = (cx + (R - 26) * math.cos(a), cy - (R - 26) * math.sin(a))
    p2 = (cx + (R + 26) * math.cos(a), cy - (R + 26) * math.sin(a))
    s.append(f"<line x1='{p1[0]:.1f}' y1='{p1[1]:.1f}' x2='{p2[0]:.1f}' y2='{p2[1]:.1f}' stroke='{RED}' stroke-width='5'/>")
    lp = (cx + (R + 52) * math.cos(a), cy - (R + 52) * math.sin(a))
    s.append(f"<circle cx='{lp[0]:.1f}' cy='{lp[1]:.1f}' r='13' fill='{RED}' stroke='#ffffff' stroke-width='2'/>")
    s.append(text(f'{lp[0] - 10:.1f}', f'{lp[1] - 22:.1f}', 'traffic light (virtual)', 13, 600, INK2, 'middle'))
    cars = ['yuhao_a', 'yuhao_b', 'yuhao_c', 'yuhao_d', 'svea7', 'svea1', 'svea2', 'svea4']
    for k, c in enumerate(cars):
        ang = math.radians(100 - k * 45)            # car k right behind car k-1
        real = not c.startswith('yuhao')
        s.append(car_on_ring(cx, cy, R, ang, NAVY if real else GREY_CAR, c, real))
    # legend
    s.append(f"<rect x='60' y='706' width='30' height='16' rx='4' fill='{NAVY}'/>")
    s.append(text(98, 719, 'real SVEA', 13, 600, INK2))
    s.append(f"<rect x='200' y='706' width='30' height='16' rx='4' fill='{GREY_CAR}'/>")
    s.append(text(238, 719, 'simulated on the host PC', 13, 600, INK2))

    # right: machines
    hx, hy, hw = 720, 100, 640
    s.append(box(hx, hy, hw, 250, PANEL, BORDER, 14))
    s.append(text(hx + 20, hy + 32, 'Host PC (Yuhao)', 19, 700))
    s.append(node(hx + 20, hy + 52, 290, 'sim_svea x 4', 'yuhao_a..d, identified actuation'))
    s.append(node(hx + 330, hy + 52, 290, 'ring_mpc_node', 'central MPC for all 8 cars, 10 Hz', accent='blue'))
    s.append(node(hx + 20, hy + 120, 290, 'experiment.py', 'schedule: IDM/MPC phases, brakes, light'))
    s.append(node(hx + 330, hy + 120, 290, 'v2v_batcher + bridge', 'states out, plans out, states in', v2v=True))
    s.append(text(hx + 20, hy + 214, 'records the host bag: every V2V state, /mpc/*, /scenario/event, /light_a/state',
                  12, color=INK2))
    s.append(text(hx + 20, hy + 232, 'MPC: max state age 0.5 s, latency 0.06 s in the model; clock offset of each sender estimated',
                  12, color=INK2))
    s.append(cloud(hx + hw / 2, 430, 470, 70, 'FleetMQ', 'WebRTC, lab network'))
    # real cars
    ry = 540
    for k, c in enumerate(['svea7', 'svea1', 'svea2', 'svea4']):
        x = hx + k * 162
        s.append(box(x, ry, 152, 150, SURF, NAVY, 12, 2))
        s.append(text(x + 14, ry + 28, c, 17, 700, NAVY))
        for j, line in enumerate(['pure pursuit', 'IDM (fallback)', 'v2v_gate', 'mpc_cmd_relay', 'LiDAR localization']):
            col = ORANGE if line in ('v2v_gate',) else INK2
            s.append(f"<text x='{x + 14}' y='{ry + 54 + j * 19}' font-family='DejaVu Sans Mono, monospace' "
                     f"font-size='12' fill='{col}'>{line}</text>")
    # arrows host <-> cloud <-> cars
    s.append(arrow([(hx + 230, hy + 250), (hx + 230, 395)], 'orange', 'V2V states in', hx + 222, 382, 'end', False))
    s.append(arrow([(hx + 410, 395), (hx + 410, hy + 250)], 'blue', 'MPC plans + schedule out', hx + 418, 382, 'start', False))
    for k in range(4):
        x = hx + 76 + k * 162
        s.append(arrow([(x - 14, ry), (x - 14, 465)], 'orange'))
        s.append(arrow([(x + 14, 465), (x + 14, ry)], 'blue'))
    for j, line in enumerate(['Plan: the next 10 MPC commands (1 s) of that car; mpc_cmd_relay plays them',
                              'at 20 Hz, and the IDM takes over if they stop arriving.',
                              'Schedule: go, IDM/MPC switch, speed reference, brakes and the light state,',
                              'applied on every machine at the same time.']):
        s.append(text(hx, 712 + j * 17, line, 12.5, color=INK2))
    return svg(W, H, '\n'.join(s))


# ----------------------------------------------------------------------------- lab, two figures
DARK = '#14213d'


def car_box(cx, cy, R, ang, real, w=46, h=24):
    x, y = cx + R * math.cos(ang), cy - R * math.sin(ang)
    deg = -math.degrees(ang) - 90
    if real:
        r = f"<rect x='{-w / 2}' y='{-h / 2}' width='{w}' height='{h}' rx='5' fill='{BLUE}'/>"
    else:
        r = (f"<rect x='{-w / 2}' y='{-h / 2}' width='{w}' height='{h}' rx='5' fill='{SURF}' stroke='{BLUE}' "
             f"stroke-width='2.2' stroke-dasharray='5 4'/>")
    return f"<g transform='translate({x:.1f},{y:.1f}) rotate({deg:.1f})'>{r}</g>", (x, y)


def lab_ring():
    """The lab ring (who is where, the braking car, the light) and the controller settings."""
    W, H = 1240, 600
    s = [text(40, 48, '8 cars on one ring: 4 real SVEAs, 4 simulated', 26, 700, DARK)]
    cx, cy, R = 300, 330, 190
    s.append(f"<circle cx='{cx}' cy='{cy}' r='{R + 30}' fill='#dfe3ea'/>")
    s.append(f"<circle cx='{cx}' cy='{cy}' r='{R - 30}' fill='{SURF}'/>")
    s.append(f"<circle cx='{cx}' cy='{cy}' r='{R}' fill='none' stroke='#ffffff' stroke-width='2' stroke-dasharray='9 9'/>")
    s.append(text(cx, cy - 18, '15.7 m ring', 19, 700, DARK, 'middle'))
    s.append(text(cx, cy + 6, 'radius 2.5 m', 14, 400, INK2, 'middle'))
    # driving direction: counter-clockwise
    a1, a2 = math.radians(215), math.radians(330)
    rr = 100
    p1 = (cx + rr * math.cos(a1), cy - rr * math.sin(a1))
    p2 = (cx + rr * math.cos(a2), cy - rr * math.sin(a2))
    s.append(f"<path d='M{p1[0]:.1f},{p1[1]:.1f} A{rr},{rr} 0 0 0 {p2[0]:.1f},{p2[1]:.1f}' fill='none' "
             f"stroke='#8d97a8' stroke-width='2.2' marker-end='url(#arr)'/>")
    # light between yuhao_b and yuhao_c
    a = math.radians(20)
    q1 = (cx + (R - 30) * math.cos(a), cy - (R - 30) * math.sin(a))
    q2 = (cx + (R + 30) * math.cos(a), cy - (R + 30) * math.sin(a))
    s.append(f"<line x1='{q1[0]:.1f}' y1='{q1[1]:.1f}' x2='{q2[0]:.1f}' y2='{q2[1]:.1f}' stroke='{DARK}' stroke-width='4'/>")
    lx, ly = cx + 98, cy - 40
    s.append(f"<rect x='{lx - 13}' y='{ly - 30}' width='26' height='48' rx='7' fill='{DARK}'/>")
    s.append(f"<circle cx='{lx}' cy='{ly - 17}' r='7.5' fill='{RED}'/>")
    s.append(f"<circle cx='{lx}' cy='{ly + 4}' r='7.5' fill='{GREEN}'/>")
    s.append(text(lx, ly + 40, 'light', 14, 700, DARK, 'middle'))
    cars = ['yuhao_a', 'yuhao_b', 'yuhao_c', 'yuhao_d', 'svea7', 'svea1', 'svea2', 'svea4']
    for k, c in enumerate(cars):
        ang = math.radians(90 - k * 45)             # car k right behind car k-1 (counter-clockwise)
        real = not c.startswith('yuhao')
        g, (x, y) = car_box(cx, cy, R, ang, real)
        s.append(g)
        if c == 'yuhao_b':
            s.append(f"<circle cx='{x:.1f}' cy='{y:.1f}' r='34' fill='none' stroke='{ORANGE}' stroke-width='2.5'/>")
        d = R + (72 if c == 'yuhao_b' else 58)
        tx, ty = cx + d * math.cos(ang), cy - d * math.sin(ang)
        s.append(text(f'{tx:.1f}', f'{ty + 6:.1f}', c, 17, 700 if real else 500, DARK if real else INK2, 'middle'))

    # right: settings
    x0, y0 = 610, 120
    s.append(text(x0, y0, 'Same settings for both controllers', 21, 700, DARK))
    cols = (x0, x0 + 230, x0 + 410)
    s.append(text(cols[1], y0 + 44, 'IDM', 15, 700, INK2))
    s.append(text(cols[2], y0 + 44, 'MPC', 15, 700, BLUE))
    s.append(f"<line x1='{x0}' y1='{y0 + 58}' x2='{x0 + 590}' y2='{y0 + 58}' stroke='{DARK}' stroke-width='1.6'/>")
    rows = [('max. acceleration', 'a = 0.5 m/s²', 'a_acc = 0.5 m/s²'),
            ('time gap', 'T = 1.0 s', 'h = 1.0 s'),
            ('min. distance', 'g0 = 0.5 m', 'd_min = 0.5 m'),
            ('desired speed', 'v0 = 1.2 m/s', 'v_ref = 1.2 m/s')]
    for j, (lab_, a_, b_) in enumerate(rows):
        y = y0 + 92 + j * 42
        s.append(text(cols[0], y, lab_, 15.5, 400, INK2))
        s.append(text(cols[1], y, a_, 15.5, 700, DARK))
        s.append(text(cols[2], y, b_, 15.5, 700, DARK))
        s.append(f"<line x1='{x0}' y1='{y + 16}' x2='{x0 + 590}' y2='{y + 16}' stroke='{BORDER}' stroke-width='1.2'/>")
    for j, line in enumerate(['One 925 s run, one schedule: IDM and MPC phases one after',
                              'the other, so every comparison is IDM vs MPC on the same cars,',
                              'same ring, same day.']):
        s.append(text(x0, y0 + 300 + j * 24, line, 15.5, 400, INK2))
    ly = y0 + 400
    s.append(f"<rect x='{x0}' y='{ly - 13}' width='34' height='17' rx='4' fill='{BLUE}'/>")
    s.append(text(x0 + 44, ly, 'real SVEA', 15, 400, INK2))
    s.append(f"<rect x='{x0 + 160}' y='{ly - 13}' width='34' height='17' rx='4' fill='{SURF}' stroke='{BLUE}' "
             f"stroke-width='2' stroke-dasharray='5 4'/>")
    s.append(text(x0 + 204, ly, 'simulated car', 15, 400, INK2))
    s.append(f"<circle cx='{x0 + 348}' cy='{ly - 5}' r='10' fill='none' stroke='{ORANGE}' stroke-width='2.5'/>")
    s.append(text(x0 + 366, ly, 'car that brakes', 15, 400, INK2))
    return svg(W, H, '\n'.join(s))


def lab_architecture():
    """Who runs what in the lab: Yuhao's PC, FleetMQ, the 4 real SVEAs and their terminals."""
    W, H = 1240, 500
    s = []
    px, py, pw, ph = 20, 20, 470, 460
    s.append(box(px, py, pw, ph, '#eceef2', 'none', 16, 0))
    s.append(text(px + 24, py + 42, "Yuhao's PC", 22, 700, DARK))
    bx, bw = px + 24, pw - 48
    s.append(box(bx, py + 62, bw, 84, BLUE, 'none', 10, 0))
    s.append(text(bx + 22, py + 98, 'Central MPC', 20, 700, '#ffffff'))
    s.append(text(bx + 22, py + 125, 'plans the speed of all 8 cars every 0.1 s', 14.5, 400, '#ffffff'))
    s.append(box(bx, py + 162, bw, 84, SURF, BLUE, 10, 2, dash=True))
    s.append(text(bx + 22, py + 198, '4 simulated cars', 18, 700, DARK))
    s.append(text(bx + 22, py + 225, 'yuhao_a, yuhao_b, yuhao_c, yuhao_d', 14.5, 400, INK2))
    s.append(box(bx, py + 262, bw, 78, SURF, 'none', 10, 0))
    s.append(text(bx + 22, py + 295, 'Experiment schedule', 18, 700, DARK))
    s.append(text(bx + 22, py + 320, 'IDM/MPC phases, the 3 s brake, GO signal', 14.5, 400, INK2))
    s.append(box(bx, py + 356, bw, 78, SURF, 'none', 10, 0))
    s.append(text(bx + 22, py + 389, 'Traffic light', 18, 700, DARK))
    s.append(text(bx + 22, py + 414, 'red / green for the ring', 14.5, 400, INK2))
    # FleetMQ
    fx, fy, fw, fh = 560, 160, 170, 170
    s.append(box(fx, fy, fw, fh, DARK, 'none', 12, 0))
    s.append(text(fx + fw / 2, fy + 70, 'FleetMQ', 22, 700, '#ffffff', 'middle'))
    s.append(text(fx + fw / 2, fy + 98, 'V2V bridge over', 14, 400, '#c9d2e3', 'middle'))
    s.append(text(fx + fw / 2, fy + 118, 'the lab network', 14, 400, '#c9d2e3', 'middle'))
    mid = fy + fh / 2
    s.append(f"<line x1='{px + pw + 8}' y1='{mid}' x2='{fx - 8}' y2='{mid}' stroke='{DARK}' stroke-width='2' "
             f"marker-start='url(#arrd)' marker-end='url(#arrd)'/>")
    cars = [('svea1', "Nichita's terminal"), ('svea2', "Stefano's terminal"),
            ('svea4', "Clemens's terminal"), ('svea7', "Yuhao's terminal")]
    cx0, cw, ch = 800, 420, 96
    for k, (c, who) in enumerate(cars):
        y = 22 + k * 118
        s.append(box(cx0, y, cw, ch, SURF, BLUE, 12, 2))
        s.append(text(cx0 + 24, y + 40, c, 21, 700, DARK))
        s.append(text(cx0 + 24, y + 70, f'real SVEA · driven from {who}', 14.5, 400, INK2))
        s.append(f"<line x1='{fx + fw + 4}' y1='{mid}' x2='{cx0 - 6}' y2='{y + ch / 2}' stroke='{DARK}' "
                 f"stroke-width='2' marker-start='url(#arrd)' marker-end='url(#arrd)'/>")
    body = '\n'.join(s)
    extra = (f"<defs><marker id='arrd' viewBox='0 0 10 10' refX='9' refY='5' markerWidth='7' markerHeight='7' "
             f"orient='auto-start-reverse'><path d='M0,0 L10,5 L0,10 z' fill='{DARK}'/></marker></defs>")
    return svg(W, H, extra + body)


def main():
    for name, txt in (('v2v_architecture.svg', v2v()), ('lab_setup.svg', lab()),
                      ('lab_ring.svg', lab_ring()), ('lab_architecture.svg', lab_architecture())):
        with open(os.path.join(HERE, name), 'w') as f:
            f.write(txt)
        try:
            import cairosvg
            cairosvg.svg2png(bytestring=txt.encode(), write_to=os.path.join(HERE, name[:-4] + '.png'), scale=1.5)
        except ImportError:
            pass
        print('written', name)


if __name__ == '__main__':
    main()
