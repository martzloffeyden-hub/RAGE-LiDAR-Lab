"""Minimal dependency-free SVG line charts for the NodeBeam report.

Follows the lab's chart rules: one y-axis, 2 px lines, 8 px markers with a 2 px
surface ring, hairline grid, legend for 2+ series plus direct end labels, text in
text inks (never in series colours), light and dark palettes (validated with the
dataviz palette validator: worst adjacent CVD dE 12.6 light), native <title>
tooltips on every marker. Series keys: 'ref' neutral, 'a' blue, 'b' orange, 'c' aqua.
"""
import math

W, H = 760, 440
ML, MR, MT, MB = 70, 150, 92, 56

STYLE = """
<style>
.v{--surface:#ffffff;--ink:#191919;--ink2:#666666;--grid:#e7e7e7;--axis:#c2c2c2;--ref:#666666;--a:#257de0;--b:#f47230;--c:#00b894}
@media (prefers-color-scheme: dark){.v{--surface:#191919;--ink:#efefef;--ink2:#9c9c9c;--grid:#303030;--axis:#474747;--ref:#9c9c9c;--a:#338ced;--b:#e76624;--c:#00a888}}
.v text{font-family:system-ui,-apple-system,"Segoe UI",sans-serif;font-variant-numeric:tabular-nums}
.t{fill:var(--ink);font-size:16px;font-weight:600}.s{fill:var(--ink2);font-size:12px}.l{fill:var(--ink);font-size:12px}
.g{stroke:var(--grid);stroke-width:1}.ax{stroke:var(--axis);stroke-width:1}
.ln{fill:none;stroke-width:2;stroke-linejoin:round;stroke-linecap:round}
.mk{stroke:var(--surface);stroke-width:2}
</style>"""


def _ticks(lo, hi, n=5):
    if hi <= lo:
        hi = lo + 1
    raw = (hi - lo) / n
    mag = 10 ** math.floor(math.log10(raw))
    step = min((m * mag for m in (1, 2, 2.5, 5, 10) if m * mag >= raw), default=10 * mag)
    start = math.floor(lo / step) * step
    t, out = start, []
    while t <= hi + 1e-9:
        out.append(round(t, 10))
        t += step
    if out[-1] < hi - 1e-9:  # the last tick must cover the data maximum
        out.append(round(out[-1] + step, 10))
    return out


def _fmt(v):
    if abs(v) >= 100 or v == int(v):
        return '%d' % round(v)
    return ('%.2f' % v).rstrip('0').rstrip('.')


def lines(path, title, xlabel, ylabel, series, band=None, points=False):
    """series: list of (label, [(x, y), ...], key)."""
    xs = [x for _, pts, _ in series for x, _ in pts]
    ys = [y for _, pts, _ in series for _, y in pts]
    if band:
        ys += [y for _, y in band[0]] + [y for _, y in band[1]]
    if not xs:
        return
    xt, yt = _ticks(min(xs), max(xs)), _ticks(min(0.0, min(ys)), max(ys))
    x0, x1, y0, y1 = xt[0], xt[-1], yt[0], yt[-1]
    pw, ph = W - ML - MR, H - MT - MB

    def X(x):
        return ML + (x - x0) / (x1 - x0) * pw

    def Y(y):
        return MT + ph - (y - y0) / (y1 - y0) * ph

    o = ['<svg xmlns="http://www.w3.org/2000/svg" class="v" viewBox="0 0 %d %d" width="%d" height="%d" role="img" aria-label="%s">' % (W, H, W, H, title), STYLE,
         '<rect width="%d" height="%d" fill="var(--surface)"/>' % (W, H), '<title>%s</title>' % title,
         '<text class="t" x="%d" y="26">%s</text>' % (ML, title)]
    # legend row (2+ series)
    if len(series) > 1:
        lx, ly = ML, 48
        for label, _, key in series:
            wdt = 44 + int(6.6 * len(label))
            if lx + wdt > W - 10:
                lx, ly = ML, ly + 18
            o.append('<line x1="%d" y1="%d" x2="%d" y2="%d" class="ln" stroke="var(--%s)"/>' % (lx, ly, lx + 18, ly, key))
            o.append('<text class="s" x="%d" y="%d">%s</text>' % (lx + 24, ly + 4, label))
            lx += wdt
    for t in yt:
        o.append('<line class="g" x1="%d" x2="%d" y1="%.1f" y2="%.1f"/>' % (ML, ML + pw, Y(t), Y(t)))
        o.append('<text class="s" x="%d" y="%.1f" text-anchor="end">%s</text>' % (ML - 8, Y(t) + 4, _fmt(t)))
    for t in xt:
        o.append('<text class="s" x="%.1f" y="%d" text-anchor="middle">%s</text>' % (X(t), MT + ph + 18, _fmt(t)))
    o.append('<line class="ax" x1="%d" x2="%d" y1="%.1f" y2="%.1f"/>' % (ML, ML + pw, Y(max(y0, 0) if y0 <= 0 <= y1 else y0), Y(max(y0, 0) if y0 <= 0 <= y1 else y0)))
    o.append('<text class="s" x="%d" y="%d" text-anchor="middle">%s</text>' % (ML + pw // 2, H - 14, xlabel))
    o.append('<text class="s" transform="translate(18,%d) rotate(-90)" text-anchor="middle">%s</text>' % (MT + ph // 2, ylabel))
    if band:
        lo, hi = band
        poly = ' '.join('%.1f,%.1f' % (X(x), Y(y)) for x, y in hi) + ' ' + ' '.join('%.1f,%.1f' % (X(x), Y(y)) for x, y in reversed(lo))
        o.append('<polygon points="%s" fill="var(--ref)" fill-opacity="0.10"><title>reference band (+-25 %%)</title></polygon>' % poly)
    ends = []
    for label, pts, key in series:
        if not pts:
            continue
        if len(pts) > 1:
            o.append('<polyline class="ln" stroke="var(--%s)" points="%s"/>' % (key, ' '.join('%.1f,%.1f' % (X(x), Y(y)) for x, y in pts)))
        if points or len(pts) == 1:
            for x, y in pts:
                o.append('<circle class="mk" cx="%.1f" cy="%.1f" r="4.5" fill="var(--%s)"><title>%s: %s, %s</title></circle>' % (X(x), Y(y), key, label, _fmt(x), _fmt(round(y, 3))))
        ends.append((Y(pts[-1][1]), X(pts[-1][0]), label))
    # direct end labels if they do not collide (otherwise the legend carries identity)
    ends.sort()
    if len(series) <= 4 and all(b[0] - a[0] >= 14 for a, b in zip(ends, ends[1:])):
        for y, x, label in ends:
            o.append('<text class="l" x="%.1f" y="%.1f">%s</text>' % (x + 8, y + 4, label))
    o.append('</svg>')
    with open(path, 'w', encoding='utf-8') as f:
        f.write('\n'.join(o))
