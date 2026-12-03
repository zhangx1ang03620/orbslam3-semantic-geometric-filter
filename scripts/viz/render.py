"""A small supersampled point-cloud renderer (numpy + Pillow) used for the README figures."""
import numpy as np
from PIL import Image, ImageDraw, ImageFilter, ImageFont

BG_TOP, BG_BOTTOM = (22, 26, 36), (9, 10, 14)
GRID = (62, 70, 90)
PATH = (255, 205, 64)
KEYFRAME = (74, 162, 255)
CURRENT = (255, 255, 255)
INK, MUTED = (236, 238, 242), (150, 158, 172)
SS = 2                      # supersampling factor
FONTS = ["/System/Library/Fonts/Helvetica.ttc", "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"]


def font(size):
    for f in FONTS:
        try:
            return ImageFont.truetype(f, size)
        except OSError:
            continue
    return ImageFont.load_default()


class View:
    def __init__(self, target, azimuth, elevation, distance, width, height, focal, shift=(0.0, 0.0)):
        a, e = np.radians(azimuth), np.radians(elevation)
        self.pos = target + distance * np.array([np.cos(e) * np.sin(a), -np.cos(e) * np.cos(a), np.sin(e)])
        fwd = target - self.pos
        fwd /= np.linalg.norm(fwd)
        right = np.cross(fwd, [0, 0, 1.0])
        right /= np.linalg.norm(right)
        self.R = np.stack([right, np.cross(fwd, right), fwd])
        self.w, self.h, self.f = width * SS, height * SS, focal * SS
        self.cx = self.w / 2 + shift[0] * SS
        self.cy = self.h / 2 + shift[1] * SS

    def project(self, X):
        c = (np.atleast_2d(X) - self.pos) @ self.R.T
        z = np.maximum(c[:, 2], 1e-6)
        return np.stack([self.cx + self.f * c[:, 0] / z, self.cy + self.f * c[:, 1] / z], 1), c[:, 2]


def fit_view(points, azimuth, elevation, width, height, margin=0.90, azimuths=None):
    """Pick target and focal length so the bulk of the cloud fills the frame."""
    lo, hi = np.percentile(points, [1, 99], axis=0)
    target = (lo + hi) / 2
    radius = np.linalg.norm(hi - lo) / 2
    distance = 3.2 * radius
    focal = None
    for az in (azimuths if azimuths is not None else [azimuth]):
        v = View(target, az, elevation, distance, width, height, 1000)
        uv, _ = v.project(points)
        ulo, uhi = np.percentile(uv, [1, 99], axis=0)
        s = 1000 * margin * min(v.w / (2 * max(abs(ulo[0] - v.cx), abs(uhi[0] - v.cx))),
                                v.h / (2 * max(abs(ulo[1] - v.cy), abs(uhi[1] - v.cy))))
        focal = s if focal is None else min(focal, s)
    return target, distance, focal


def canvas(view):
    t = np.linspace(0, 1, view.h)[:, None]
    column = np.array(BG_TOP) * (1 - t) + np.array(BG_BOTTOM) * t
    return Image.fromarray(np.repeat(column[:, None, :], view.w, axis=1).astype(np.uint8))


def line3d(draw, view, a, b, colour, width):
    uv, z = view.project(np.stack([a, b]))
    if z.min() > 0.03:
        draw.line([tuple(uv[0]), tuple(uv[1])], fill=colour, width=max(1, int(round(width * SS))))


def grid(img, view, lo, hi, step):
    d = ImageDraw.Draw(img, "RGBA")
    xs = np.arange(np.floor(lo[0] / step) * step, hi[0] + step / 2, step)
    ys = np.arange(np.floor(lo[1] / step) * step, hi[1] + step / 2, step)
    centre = (lo[:2] + hi[:2]) / 2
    reach = np.linalg.norm(hi[:2] - lo[:2]) / 2 + 1e-9

    def fade(p):
        return int(150 * max(0.0, 1 - (np.linalg.norm(p - centre) / (1.15 * reach)) ** 2))

    for x in xs:
        for y0, y1 in zip(ys[:-1], ys[1:]):
            line3d(d, view, [x, y0, 0], [x, y1, 0], GRID + (fade(np.array([x, (y0 + y1) / 2])),), 0.8)
    for y in ys:
        for x0, x1 in zip(xs[:-1], xs[1:]):
            line3d(d, view, [x0, y, 0], [x1, y, 0], GRID + (fade(np.array([(x0 + x1) / 2, y])),), 0.8)


def cloud(img, view, X, colours, radius=1.9, glow=True, emphasis=None):
    """Depth-sorted round splats with an optional soft glow. colours: N x 3 in 0..1."""
    if len(X) == 0:
        return img
    uv, z = view.project(X)
    ok = (z > 0.05) & (uv[:, 0] > -20) & (uv[:, 0] < view.w + 20) & (uv[:, 1] > -20) & (uv[:, 1] < view.h + 20)
    order = np.argsort(-z)
    order = order[ok[order]]
    if len(order) == 0:
        return img
    ref = np.median(z[ok])
    size = np.ones(len(X)) if emphasis is None else emphasis
    rgb = (np.asarray(colours) * 255).astype(int)

    def splat(target, scale, alpha):
        d = ImageDraw.Draw(target, "RGBA")
        for i in order:
            r = radius * SS * scale * size[i] * float(np.clip(ref / z[i], 0.6, 1.8))
            u, v = uv[i]
            d.ellipse([u - r, v - r, u + r, v + r], fill=tuple(rgb[i]) + (alpha,))

    if glow:
        layer = Image.new("RGBA", img.size, (0, 0, 0, 0))
        splat(layer, 2.4, 70)
        layer = layer.filter(ImageFilter.GaussianBlur(3 * SS))
        img = Image.alpha_composite(img.convert("RGBA"), layer).convert("RGB")
    splat(img, 1.0, 255)
    return img


def path(img, view, cam, colour=PATH, width=2.0):
    d = ImageDraw.Draw(img, "RGBA")
    for a, b in zip(cam[:-1], cam[1:]):
        line3d(d, view, a, b, colour + (255,), width)


def frustum(img, view, centre, rot, size=0.022, colour=KEYFRAME, width=0.8, alpha=200):
    corners = np.array([[-1, -0.65, 1.4], [1, -0.65, 1.4], [1, 0.65, 1.4], [-1, 0.65, 1.4]]) * size
    w = corners @ rot.T + centre
    d = ImageDraw.Draw(img, "RGBA")
    for i in range(4):
        line3d(d, view, centre, w[i], colour + (alpha,), width)
        line3d(d, view, w[i], w[(i + 1) % 4], colour + (alpha,), width)


def finish(img):
    return img.resize((img.width // SS, img.height // SS), Image.LANCZOS)


def label(img, xy, text, size=18, colour=INK):
    ImageDraw.Draw(img).text(xy, text, font=font(size), fill=colour)
