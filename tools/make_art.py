"""Draws every picture of this profile page. The exploration in the banner is simulated:
each robot casts lidar rays from its position and only uncovers the cells the rays reach. The two Daymark cards are then saved as PNG.

    python tools/make_art.py --sans InstrumentSans.ttf --mono JetBrainsMono-Regular.ttf --daymark today.jpg
"""
import argparse, base64, math, os
from collections import deque
from fontTools.pens.svgPathPen import SVGPathPen
from fontTools.pens.transformPen import TransformPen
from fontTools.ttLib import TTFont
from fontTools.varLib.instancer import instantiateVariableFont

ap = argparse.ArgumentParser()
for a in ('sans', 'mono', 'daymark'): ap.add_argument('--' + a, required=True)
arg, OUT, FONTS = ap.parse_args(), os.path.join(os.path.dirname(__file__), '..', 'assets'), {}

THEMES = {
    'light': dict(bg='#f3f9f6', panel='#ffffff', ink='#10211b', soft='#4b6159', a='#0c7a5d', b='#c4552f', wall='#28403a', fa='#bfe8d8', fb='#f8d8ca', free='#dff1ea', dots='#cfe0d9', line='#d3e4dc'),
    'dark': dict(bg='#0e1715', panel='#14201d', ink='#eef7f3', soft='#a5bab2', a='#5fe0b7', b='#ff9a76', wall='#c9dcd5', fa='#1b4b3d', fb='#54301f', free='#1d322c', dots='#22332e', line='#263a34'),
}

def font(w):
    if w not in FONTS:
        f = TTFont(arg.mono if w == 'mono' else arg.sans)
        if w != 'mono': f = instantiateVariableFont(f, {a.axisTag: (w if a.axisTag == 'wght' else a.defaultValue) for a in f['fvar'].axes})
        FONTS[w] = f
    return FONTS[w]

def text(t, x, y, size, w, fill, track=0, anchor='start', limit=None):
    """Text as outlines, so it looks the same on every computer."""
    f = font(w); gs, cm, s = f.getGlyphSet(), f.getBestCmap(), size / f['head'].unitsPerEm
    width = sum(gs[cm[ord(c)]].width * s + track for c in t) - track
    if limit and width > limit: raise SystemExit(f'too wide ({width:.0f} > {limit}): {t}')
    x -= {'start': 0, 'middle': width / 2, 'end': width}[anchor]
    p = SVGPathPen(gs, lambda v: f'{v:.1f}'.rstrip('0').rstrip('.'))
    for c in t:
        g = cm[ord(c)]; gs[g].draw(TransformPen(p, (s, 0, 0, -s, x, y))); x += gs[g].width * s + track
    return f'<path fill="{fill}" d="{p.getCommands()}"/>'

# ---------------------------------------------------------------- the building and the two robots
PLAN = [
    '######################################',
    '#..........#.............#...........#',
    '#..........#.............#...........#',
    '#..........#.............#...........#',
    '#........................#...........#',
    '#........................#...........#',
    '#..........#.............#...........#',
    '#..........#.............#...........#',
    '####..######.............######..#####',
    '#...............##...................#',
    '#...............##...................#',
    '#....................................#',
    '#....................................#',
    '#....................##..............#',
    '######..####.........##..#####..######',
    '#..........#.............#...........#',
    '#..........#.............#...........#',
    '#........................#...........#',
    '#........................#...........#',
    '#..........#.............#...........#',
    '#..........#.............#...........#',
    '######################################']
R, K = len(PLAN), len(PLAN[0]); assert all(len(r) == K for r in PLAN)
wall = lambda c, r: PLAN[r][c] == '#'
near = lambda c, r: any(wall(c + i, r + j) for i in (-1, 0, 1) for j in (-1, 0, 1))

def way(a, b):
    """Shortest way between two cells that keeps one cell away from the walls where it can."""
    import heapq
    best, back, q = {a: 0}, {}, [(0, a)]
    while q:
        d, p = heapq.heappop(q)
        if p == b: break
        if d > best[p]: continue
        for i, j in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)):
            n = (p[0] + i, p[1] + j)
            if wall(*n) or wall(p[0] + i, p[1]) or wall(p[0], p[1] + j): continue
            e = d + math.hypot(i, j) * (3 if near(*n) else 1)
            if e < best.get(n, 1e9): best[n] = e; back[n] = p; heapq.heappush(q, (e, n))
    l = [b]
    while l[-1] != a: l.append(back[l[-1]])
    return l[::-1]

def route(stops):
    l = [stops[0]]
    for a, b in zip(stops, stops[1:]): l += way(a, b)[1:]
    for _ in range(3): l = [l[0]] + [((a[0] + 2 * b[0] + c[0]) / 4, (a[1] + 2 * b[1] + c[1]) / 4) for a, b, c in zip(l, l[1:], l[2:])] + [l[-1]]
    return l

def even(l, n):
    d = [0]
    for a, b in zip(l, l[1:]): d.append(d[-1] + math.dist(a, b))
    out, i = [], 0
    for k in range(n + 1):
        t = d[-1] * k / n
        while i < len(l) - 2 and d[i + 1] < t: i += 1
        f = (t - d[i]) / ((d[i + 1] - d[i]) or 1); out.append((l[i][0] + f * (l[i + 1][0] - l[i][0]), l[i][1] + f * (l[i + 1][1] - l[i][1])))
    return out

STEPS, REACH = 46, 7.5
def explore(path):
    seen = {}
    for k, (x, y) in enumerate(path):
        for i in range(240):
            w = math.tau * i / 240
            for d in range(int(REACH * 5) + 1):
                c, r = int(x + .5 + math.cos(w) * d / 5), int(y + .5 + math.sin(w) * d / 5)
                seen.setdefault((c, r), k)
                if wall(c, r): break
    return seen

PA = even(route([(4, 3), (8, 5), (13, 4), (12, 11), (5, 11), (8, 17), (13, 17), (18, 17), (18, 12)]), STEPS)
PB = even(route([(33, 18), (31, 11), (32, 4), (31, 11), (27, 11), (21, 5), (20, 11)]), STEPS)
SA, SB = explore(PA), explore(PB)
first = {}
for s, who in ((SA, 'a'), (SB, 'b')):
    for p, k in s.items():
        if p not in first or k < first[p][0]: first[p] = (k, who)
print('uncovered', len(first), 'of', R * K, 'cells')
for r in range(R):                        # corners no ray can touch
    for c in range(K):
        if wall(c, r): first.setdefault((c, r), (STEPS, 'a'))

def cells(l, ox, oy, cs, gap): return ''.join(f'M{ox + c * cs + gap / 2:g} {oy + r * cs + gap / 2:g}h{cs - gap:g}v{cs - gap:g}h-{cs - gap:g}z' for c, r in l)

# ---------------------------------------------------------------- banner
CYCLE, END = 20, 52        # seconds for one round, and the percentage at which the robots meet
def banner(name, t, W, H, ox, oy, cs, words):
    css, o = [], []
    at = lambda k: 3 + (END - 3) * k / STEPS
    o.append(f'<rect width="{W}" height="{H}" rx="22" fill="{t["bg"]}"/>')
    o.append(f'<path fill="{t["dots"]}" d="' + ''.join(f'M{ox + c * cs + cs / 2 - 1:g} {oy + r * cs + cs / 2 - 1:g}h2v2h-2z' for r in range(R) for c in range(K)) + '"/>')
    for k in range(STEPS + 1):
        g = {w: [p for p, (s, x) in first.items() if s == k and not wall(*p) and x == w] for w in 'ab'}
        ws = [p for p, (s, _) in first.items() if s == k and wall(*p)]
        body = ''.join(f'<path fill="{t["f" + w]}" d="{cells(g[w], ox, oy, cs, 1.5)}"/>' for w in 'ab' if g[w]) + (f'<path fill="{t["wall"]}" d="{cells(ws, ox, oy, cs, 1.5)}"/>' if ws else '')
        if not body: continue
        css.append(f'@keyframes s{k}{{0%,{at(k):.1f}%{{opacity:0}}{at(k) + 1.6:.1f}%,96%{{opacity:1}}100%{{opacity:0}}}}.s{k}{{animation:s{k} {CYCLE}s linear infinite}}')
        o.append(f'<g class="s{k}">{body}</g>')
    # both maps become one
    free = [p for p in first if not wall(*p)]
    css.append(f'@keyframes one{{0%,{END + 1}%{{opacity:0}}{END + 6}%,96%{{opacity:1}}100%{{opacity:0}}}}.one{{animation:one {CYCLE}s linear infinite}}')
    o.append(f'<path class="one" fill="{t["fa"]}" d="{cells(free, ox, oy, cs, 1.5)}"/>')
    xy = lambda p: (ox + (p[0] + .5) * cs, oy + (p[1] + .5) * cs)
    css.append(f'@keyframes way{{0%,3%{{stroke-dashoffset:100}}{END}%,96%{{stroke-dashoffset:0;opacity:1}}100%{{stroke-dashoffset:0;opacity:0}}}}.way{{stroke-dasharray:100;animation:way {CYCLE}s linear infinite}}')
    css.append('@keyframes turn{to{transform:rotate(360deg)}}.turn{animation:turn 2.2s linear infinite}')
    css.append(f'@keyframes lid{{0%,{END}%{{opacity:1}}{END + 4}%,97%{{opacity:0}}100%{{opacity:1}}}}.lid{{animation:lid {CYCLE}s linear infinite}}')
    for w, path in (('a', PA), ('b', PB)):
        pts = [xy(p) for p in path]
        css.append(f'@keyframes r{w}{{0%{{transform:translate({pts[0][0]:.1f}px,{pts[0][1]:.1f}px)}}' + ''.join(f'{at(k):.1f}%{{transform:translate({x:.1f}px,{y:.1f}px)}}' for k, (x, y) in enumerate(pts)) + f'100%{{transform:translate({pts[-1][0]:.1f}px,{pts[-1][1]:.1f}px)}}}}.r{w}{{transform:translate({pts[-1][0]:.1f}px,{pts[-1][1]:.1f}px);animation:r{w} {CYCLE}s linear infinite}}')
        o.append(f'<polyline class="way" pathLength="100" points="{" ".join(f"{x:.1f},{y:.1f}" for x, y in pts)}" fill="none" stroke="{t[w]}" stroke-width="{cs * .17:.1f}" stroke-linecap="round" stroke-linejoin="round" stroke-opacity=".75"/>')
        L = REACH * cs * .8
        o.append(f'<g class="r{w}"><g class="lid"><circle r="{L:.0f}" fill="{t[w]}" fill-opacity=".1"/><g class="turn"><path d="M0 0L{L:.0f} 0A{L:.0f} {L:.0f} 0 0 0 {L * math.cos(-.75):.0f} {L * math.sin(-.75):.0f}z" fill="{t[w]}" fill-opacity=".28"/></g></g><circle r="{cs * .82:.1f}" fill="{t[w]}" stroke="{t["bg"]}" stroke-width="2.5"/><circle r="{cs * .28:.1f}" fill="{t["bg"]}"/></g>')
    mx, my = xy(((PA[-1][0] + PB[-1][0]) / 2, (PA[-1][1] + PB[-1][1]) / 2))
    css.append(f'@keyframes hi{{0%,{END}%{{transform:scale(.1);opacity:0}}{END + .5}%{{transform:scale(.1);opacity:.9}}{END + 8}%,100%{{transform:scale(1);opacity:0}}}}.hi{{opacity:0;animation:hi {CYCLE}s ease-out infinite}}')
    o.append(f'<g transform="translate({mx:.1f} {my:.1f})"><circle class="hi" r="{cs * 9}" fill="none" stroke="{t["a"]}" stroke-width="3"/></g>')
    for s, x, y, z, w, c, lim in words: o.append(text(s, x, y, z, w, t[c], -z * .022 if z > 50 else 0, limit=lim))
    css.append('@media (prefers-reduced-motion:reduce){*{animation:none!important}.lid{display:none}}')
    save(name, W, H, o, 'Vignesh Suresh, mechatronics engineer. Two robots explore a building and join their maps into one.', ''.join(css))

def save(name, W, H, o, label, css=''):
    with open(os.path.join(OUT, name + '.svg'), 'w', encoding='utf8') as f:
        f.write(f'<svg xmlns="http://www.w3.org/2000/svg" xmlns:xlink="http://www.w3.org/1999/xlink" viewBox="0 0 {W} {H}" role="img" aria-label="{label}">' + (f'<style>{css}</style>' if css else '') + '\n' + '\n'.join(o) + '\n</svg>\n')

# ---------------------------------------------------------------- project cards
CW, CH, PIC = 800, 540, 306
def card(name, t, pic, title, lines, tags, label, css=''):
    o = [f'<clipPath id="c"><path d="M24 1H776a23 23 0 0 1 23 23V{PIC}H1V24A23 23 0 0 1 24 1z"/></clipPath>', f'<rect x="1" y="1" width="{CW - 2}" height="{CH - 2}" rx="23" fill="{t["panel"]}" stroke="{t["line"]}" stroke-width="2"/>', f'<g clip-path="url(#c)"><rect width="{CW}" height="{PIC}" fill="{t["bg"]}"/>{pic}</g>',
         text(title, 36, 366, 42, 650, t['ink'], -.6, limit=728)]
    o += [text(l, 36, 412 + 37 * i, 27, 440, t['soft'], limit=728) for i, l in enumerate(lines)] + [text(tags, 36, 506, 24, 560, t['a'], limit=728)]
    save(name, CW, CH, o, label, css + '@media (prefers-reduced-motion:reduce){*{animation:none!important}}' if css else '')

def minimap(t, ox, seen, fill):
    cs, oy = 5.4, 94
    return f'<path fill="{t["dots"]}" d="{cells([(c, r) for r in range(R) for c in range(K)], ox, oy, cs, 3.6)}"/>' + f'<path fill="{t[fill]}" d="{cells([p for p in seen if not wall(*p)], ox, oy, cs, .6)}"/><path fill="{t["wall"]}" d="{cells([p for p in seen if wall(*p)], ox, oy, cs, .6)}"/>'

def maps(t):
    half = STEPS // 2                         # what each robot knows half way, then everything together
    a, b = ({p for p, k in s.items() if k <= half} for s in (SA, SB))
    sign = lambda x, eq: ''.join(f'<rect x="{x - 11}" y="{y - 2.5}" width="22" height="5" rx="2.5" fill="{t["soft"]}"/>' for y in ((146, 160) if eq else (153,))) + ('' if eq else f'<rect x="{x - 2.5}" y="142" width="5" height="22" rx="2.5" fill="{t["soft"]}"/>')
    return minimap(t, 28, a, 'fa') + sign(265, 0) + minimap(t, 297.4, b, 'fb') + sign(535, 1) + minimap(t, 566.8, first, 'fa')

def terminal(t):
    o = [f'<rect x="56" y="38" width="688" height="300" rx="14" fill="{"#10211b" if t is THEMES["light"] else "#080f0d"}"/>'] + [f'<circle cx="{84 + 24 * i}" cy="64" r="7" fill="{c}"/>' for i, c in enumerate(('#ff9a76', '#f3cf7a', '#5fe0b7'))]
    for i, l in enumerate(('docker compose up -d', 'docker exec -it ros2_ws_container bash', 'colcon build', 'ros2 run pubsub_pkg publisher')):
        o += [text('$', 82, 120 + 46 * i, 25, 'mono', '#5fe0b7'), text(l, 112, 120 + 46 * i, 25, 'mono', '#eef7f3', limit=610)]
    return ''.join(o) + f'<rect class="cur" x="562" y="239" width="13" height="25" fill="#5fe0b7"/>'

def maze(t):
    q = 56; P = lambda c, r: (64 + c * q, 41 + r * q)
    line = lambda l: 'M' + 'L'.join(f'{x} {y}' for x, y in (P(*p) for p in l))
    other = [[(0, 0), (3, 0), (3, 1)], [(1, 0), (1, 2)], [(0, 2), (0, 3), (2, 3), (2, 4)], [(2, 1), (5, 1), (5, 0), (7, 0)], [(4, 1), (4, 3)], [(4, 2), (6, 2), (6, 1)], [(5, 4), (8, 4)], [(8, 0), (8, 1)], [(7, 2), (8, 2), (8, 3)], [(9, 1), (11, 1)], [(10, 1), (10, 0), (12, 0)], [(9, 4), (9, 3), (11, 3)], [(11, 2), (12, 2), (12, 1)], [(0, 4), (1, 4), (1, 3)]]
    ok = [(0, 2), (2, 2), (2, 1), (3, 1), (3, 4), (5, 4), (5, 3), (7, 3), (7, 1), (9, 1), (9, 2), (11, 2), (11, 4), (12, 4)]
    n = sum(math.dist(a, b) for a, b in zip(ok, ok[1:])) * q
    x, y = P(*ok[0]); ex, ey = P(*ok[-1]); d = line(ok)
    css = f'@keyframes go{{0%,4%{{stroke-dashoffset:{n:.0f}}}62%,96%{{stroke-dashoffset:0}}100%{{stroke-dashoffset:{n:.0f}}}}}.go{{stroke-dasharray:{n:.0f};animation:go 12s linear infinite}}@keyframes bot{{0%,4%{{offset-distance:0%}}62%,96%{{offset-distance:100%}}100%{{offset-distance:0%}}}}.bot{{offset-path:path("{d}");offset-rotate:0deg;offset-distance:100%;animation:bot 12s linear infinite}}'
    pic = f'<path d="{"".join(map(line, other))}{d}" fill="none" stroke="{t["line"]}" stroke-width="13" stroke-linecap="round" stroke-linejoin="round"/><path class="go" d="{d}" fill="none" stroke="{t["a"]}" stroke-width="13" stroke-linecap="round" stroke-linejoin="round"/><circle cx="{x}" cy="{y}" r="13" fill="{t["bg"]}" stroke="{t["a"]}" stroke-width="6"/><circle cx="{ex}" cy="{ey}" r="19" fill="none" stroke="{t["b"]}" stroke-width="6"/><g class="bot"><circle r="15" fill="{t["b"]}"/><circle r="5" fill="{t["bg"]}"/></g>'
    return pic, css

# ---------------------------------------------------------------- Ayantra: one robot drives through a room to its goal
RW, RH = 900, 600
ROOM = [(0, 0, RW, 26), (0, RH - 26, RW, 26), (0, 0, 26, RH), (RW - 26, 0, 26, RH)]
THINGS = [(26, 200, 200, 74), (330, 26, 74, 190), (300, 400, 190, 96), (560, 190, 120, 120), (700, 440, 174, 60)]
STOPS = [(112, 112), (196, 106), (262, 142), (280, 215), (296, 305), (400, 312), (490, 250), (520, 130), (640, 105), (770, 150), (785, 290), (680, 384), (590, 430), (600, 510)]
def spline(p, n=14):
    q, out = [p[0]] + p + [p[-1]], []
    for a, b, c, d in zip(q, q[1:], q[2:], q[3:]):
        for i in range(n):
            t = i / n
            out.append(tuple(.5 * (2 * b[k] + (c[k] - a[k]) * t + (2 * a[k] - 5 * b[k] + 4 * c[k] - d[k]) * t * t + (3 * b[k] - a[k] - 3 * c[k] + d[k]) * t ** 3) for k in (0, 1)))
    return out + [p[-1]]
gap = lambda x, y: min(math.hypot(max(a - x, 0, x - a - w), max(b - y, 0, y - b - h)) for a, b, w, h in ROOM + THINGS)
N = 60
DRIVE = even(spline(STOPS), N)
assert min(gap(*p) for p in DRIVE) > 44, sorted((round(gap(*p)), p) for p in DRIVE)[:4]
def hits(x, y):
    out = []
    for i in range(100):
        w = math.tau * i / 100; d = 0
        while d < 330:
            g = gap(x + math.cos(w) * d, y + math.sin(w) * d)
            if g < 1.5: out.append((x + math.cos(w) * d, y + math.sin(w) * d)); break
            d += max(g, 1)
    return out

def room(t):
    css, T, at = [], 18, lambda k: 4 + 66 * k / N
    box = lambda l, x='': ''.join(f'<rect x="{a}" y="{b}" width="{w}" height="{h}"{x}/>' for a, b, w, h in l)
    o = [f'<rect width="{RW}" height="{RH}" fill="{t["free"]}"/>', f'<path d="' + ''.join(f'M{x} 0V{RH}' for x in range(50, RW, 50)) + ''.join(f'M0 {y}H{RW}' for y in range(50, RH, 50)) + f'" stroke="{t["bg"]}" stroke-width="2"/>']
    o += [f'<g fill="{t["b"]}" stroke="{t["b"]}" stroke-width="{w}" stroke-linejoin="round" opacity="{a}">{box(ROOM + THINGS)}</g>' for w, a in ((60, .13), (30, .2))]
    o.append(f'<g fill="{t["wall"]}">{box(ROOM)}{box(THINGS, " rx=%s8%s" % (chr(34), chr(34)))}</g>')
    line = ' '.join(f'{x:.1f},{y:.1f}' for x, y in DRIVE); (gx, gy) = DRIVE[-1]
    o.append(f'<polyline points="{line}" fill="none" stroke="{t["a"]}" stroke-width="5" stroke-linecap="round" stroke-dasharray="1 13"/>')
    css.append(f'@keyframes trail{{0%,4%{{stroke-dashoffset:100}}70%,95%{{stroke-dashoffset:0;opacity:1}}98%,100%{{stroke-dashoffset:0;opacity:0}}}}.trail{{stroke-dasharray:100;animation:trail {T}s linear infinite}}')
    o.append(f'<polyline class="trail" pathLength="100" points="{line}" fill="none" stroke="{t["a"]}" stroke-width="7" stroke-linecap="round" stroke-linejoin="round"/>')
    css.append(f'@keyframes goal{{0%,69%{{transform:scale(.3);opacity:0}}70%{{transform:scale(.3);opacity:.9}}80%,100%{{transform:scale(1);opacity:0}}}}.goal{{opacity:0;animation:goal {T}s ease-out infinite}}')
    o.append(f'<g transform="translate({gx} {gy})"><circle r="40" fill="none" stroke="{t["b"]}" stroke-width="5" stroke-dasharray="14 9"/><circle class="goal" r="150" fill="none" stroke="{t["a"]}" stroke-width="6"/></g>')
    # what the lidar measures, two steps at a time
    for k in range(0, N + 1, 2):
        a, b = at(k), at(k + 2) if k < N else 95
        css.append(f'@keyframes l{k}{{' + ('0%' if k == 0 else f'0%,{a - .01:.2f}%{{opacity:0}}{a:.2f}%') + f',{b - .01:.2f}%{{opacity:1}}{b:.2f}%,100%{{opacity:0}}}}.l{k}{{opacity:{1 if k == N else 0};animation:l{k} {T}s linear infinite}}')
        o.append(f'<path class="l{k}" fill="{t["b"]}" d="' + ''.join(f'M{x - 4:.0f} {y - 4:.0f}h8v8h-8z' for x, y in hits(*DRIVE[k])) + '"/>')
    turn, last = [], 0
    for k in range(N + 1):
        a, b = DRIVE[max(k - 1, 0)], DRIVE[min(k + 1, N)]; w = math.degrees(math.atan2(b[1] - a[1], b[0] - a[0]))
        while w - last > 180: w -= 360
        while w - last < -180: w += 360
        turn.append(w); last = w
    pose = lambda k: f'{{transform:translate({DRIVE[k][0]:.1f}px,{DRIVE[k][1]:.1f}px) rotate({turn[k]:.1f}deg)}}'
    css.append('@keyframes drive{0%' + pose(0) + ''.join(f'{at(k):.1f}%{pose(k)}' for k in range(N + 1)) + f'100%{pose(N)}}}.drive{pose(N)[:-1]};animation:drive {T}s linear infinite}}')
    css.append('@keyframes spin{to{transform:rotate(360deg)}}.spin{animation:spin 1.6s linear infinite}')
    dark = '#10211b' if t is THEMES['light'] else '#070d0b'
    wheels = ''.join(f'<rect x="{x - 11}" y="{y}" width="22" height="13" rx="4" fill="{dark}"/>' for x in (-27, 0, 27) for y in (-37, 24))
    o.append(f'<g class="drive">{wheels}<rect x="-42" y="-26" width="84" height="52" rx="11" fill="{t["a"]}" stroke="{t["panel"]}" stroke-width="4"/><path d="M27 -13L35 0L27 13" fill="none" stroke="{t["panel"]}" stroke-width="5" stroke-linecap="round" stroke-linejoin="round"/><circle cx="-6" r="16" fill="{dark}"/><g transform="translate(-6 0)"><path class="spin" d="M0 0L13 -4V4z" fill="{THEMES["dark"]["b"]}"/></g></g>')
    css.append('@media (prefers-reduced-motion:reduce){*{animation:none!important}}')
    return ''.join(o), ''.join(css)

def ayantra(t, n):
    pic, css = room(t); label = 'Ayantra: a six-wheeled robot that maps a room and plans its own way to a goal'
    def words(x, y, lim): 
        chip = f'<rect x="{x}" y="{y}" width="196" height="42" rx="21" fill="{t["fa"]}"/>' + text('In development', x + 98, y + 29, 23, 600, t['ink'], anchor='middle')
        o = [chip, text('Ayantra', x - 3, y + 122, 78, 660, t['ink'], -1.8)]
        o += [text(l, x, y + 180 + 38 * i + (18 if i > 1 else 0), 28, 440, t['soft'], limit=lim) for i, l in enumerate(('A six-wheeled robot that maps a room', 'and plans its own way through it.', 'It reaches its goals in simulation. I am', 'now bringing that to the real robot.'))]
        return o + [text(l, x, y + 372 + 36 * i, 25, 560, t['a'], limit=lim) for i, l in enumerate(('ROS 2  ·  Nav2  ·  SLAM Toolbox  ·  Gazebo', 'Raspberry Pi  ·  ESP32  ·  lidar  ·  Docker'))]
    frame = lambda W, H: f'<rect x="1" y="1" width="{W - 2}" height="{H - 2}" rx="23" fill="{t["panel"]}" stroke="{t["line"]}" stroke-width="2"/>'
    clip = lambda d: f'<clipPath id="c"><path d="{d}"/></clipPath>'
    save(f'card-ayantra-{n}', 1608, 602, [frame(1608, 602), clip('M707 1H1584a23 23 0 0 1 23 23V578a23 23 0 0 1-23 23H707z'), f'<g clip-path="url(#c)"><g transform="translate(707 1)">{pic}</g></g>', *words(56, 84, 620)], label, css)
    save(f'card-ayantra-{n}-phone', 800, 1012, [frame(800, 1012), clip('M24 1H776a23 23 0 0 1 23 23V533H1V24A23 23 0 0 1 24 1z'), f'<g clip-path="url(#c)"><g transform="translate(1 1) scale(.8867)">{pic}</g></g>', *words(36, 566, 728)], label, css)

jpg = base64.b64encode(open(arg.daymark, 'rb').read()).decode()
FIG = [('3', 'first-author papers', 'IEEE and Springer'), ('80', 'people led', 'as robotics team captain'), ('3', 'national competitions', 'with a place for the team')]
def figures(name, t, W, H, row):
    """Side by side on a computer, one below the other on a phone."""
    o = []
    for i, (n, a, b) in enumerate(FIG):
        if row:
            w = W / len(FIG); x = i * w + (36 if i else 4)
            if i: o.append(f'<path d="M{i * w:g} 22v132" stroke="{t["line"]}" stroke-width="2"/>')
            o += [text(n, x, 82, 78, 650, t['a'], -2), text(a, x, 124, 28, 600, t['ink'], limit=w - 40), text(b, x, 156, 22, 440, t['soft'], limit=w - 40)]
        else:
            y = i * H / len(FIG)
            if i: o.append(f'<path d="M4 {y:g}H{W - 4}" stroke="{t["line"]}" stroke-width="2"/>')
            o += [text(n, 4, y + 92, 84, 650, t['a'], -2), text(a, 160, y + 62, 36, 600, t['ink'], limit=W - 170), text(b, 160, y + 102, 28, 440, t['soft'], limit=W - 170)]
    save(name, W, H, o, 'Three first-author papers, 80 people led, placed at three national competitions')

for n, t in THEMES.items():
    banner(f'banner-{n}', t, 1280, 440, 634, 44, 16, [('Vignesh Suresh', 56, 188, 76, 660, 'ink', 550), ('Mechatronics engineer', 58, 246, 33, 560, 'a', 550), ('I build robots that find their own way.', 58, 292, 26, 440, 'soft', 550)])
    banner(f'banner-{n}-phone', t, 720, 700, 37, 292, 17, [('Vignesh Suresh', 38, 118, 84, 660, 'ink', 650), ('Mechatronics engineer', 40, 178, 38, 560, 'a', 650), ('I build robots that find their own way.', 40, 230, 32, 440, 'soft', 650)])
    figures(f'numbers-{n}', t, 1280, 176, True); figures(f'numbers-{n}-phone', t, 720, 396, False)
    card(f'card-slam-{n}', t, maps(t), 'Multi-robot SLAM', ['Two simulated robots explore one building.', 'Their maps are merged into a single one.'], 'ROS 2  ·  SLAM Toolbox  ·  Gazebo  ·  Python', 'Multi-robot SLAM')
    card(f'card-docker-{n}', t, terminal(t), 'ROS 2 Docker template', ['ROS 2 Humble with NVIDIA GPU support,', 'Gazebo, RViz2 and TurtleBot3, ready to use.'], 'Docker  ·  ROS 2 Humble  ·  Python', 'ROS 2 Docker template', '@keyframes cur{50%{opacity:0}}.cur{animation:cur 1.1s steps(1) infinite}')
    card(f'card-daymark-{n}', t, f'<image x="0" y="0" width="800" height="450" xlink:href="data:image/jpeg;base64,{jpg}"/>', 'Daymark', ['A calm desktop calendar for Linux, Windows', 'and macOS. Your data stays with you.'], 'TypeScript  ·  Electron  ·  open source', 'Daymark')
    pic, css = maze(t); card(f'card-zeus-{n}', t, pic, 'Zeus', ['A small robot that follows lines and solves', 'the maze they form.'], 'C++  ·  Arduino  ·  PID control', 'Zeus', css)
    ayantra(t, n)
