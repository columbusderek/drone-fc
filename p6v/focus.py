"""Lens focusing aid: sharpness score per eye, peak hold and the live-view composition.

The score is the variance of the Laplacian over a centre region of interest: it rises as edges
get sharper and peaks at best focus.  It also rises with noise and with scene contrast, so only
compare scores of the same scene under the same light and exposure (turn the lens, watch the
score climb, go past the peak, come back to it).
"""
import cv2
import numpy as np


def centre_roi(shape, frac):
    """(x0, y0, x1, y1) of a centred box covering `frac` of the width and height."""
    h, w = shape[:2]
    frac = float(min(max(frac, 0.05), 1.0))
    rw, rh = max(8, int(w * frac)), max(8, int(h * frac))
    x0, y0 = (w - rw) // 2, (h - rh) // 2
    return x0, y0, x0 + rw, y0 + rh


def focus_score(gray, frac=0.33):
    """Variance of the Laplacian inside the centre ROI (higher = sharper)."""
    x0, y0, x1, y1 = centre_roi(gray.shape, frac)
    return float(cv2.Laplacian(gray[y0:y1, x0:x1], cv2.CV_64F, ksize=3).var())


def saturation(gray, level=250):
    """Fraction of pixels at or above `level` (clipped highlights spoil the score)."""
    return float((gray >= level).mean())


class PeakTracker:
    """Smoothed score with a peak hold, per eye."""

    def __init__(self, alpha=0.3):
        self.alpha = alpha
        self.value = None
        self.peak = 0.0

    def update(self, score):
        self.value = score if self.value is None else self.alpha * score + (1 - self.alpha) * self.value
        self.peak = max(self.peak, self.value)
        return self.value

    def fraction(self):
        return 0.0 if not self.peak or self.value is None else self.value / self.peak

    def reset(self):
        self.peak = self.value or 0.0


def _bar(img, x, y, w, h, frac, colour):
    cv2.rectangle(img, (x, y), (x + w, y + h), (90, 90, 90), 1)
    cv2.rectangle(img, (x + 1, y + 1), (x + 1 + int((w - 2) * min(max(frac, 0.0), 1.0)), y + h - 1), colour, -1)


def compose(left, right, stats, roi_frac=0.33, view_w=640, crop=(640, 320)):
    """One BGR image: both eyes scaled to view_w wide (top) and 1:1 centre crops (bottom),
    with the ROI box, score, %-of-peak bar and saturation for each eye.
    stats: {'L': {...}, 'R': {...}} with keys score, peak, frac, sat."""
    rows = []
    for eye, img in (('L', left), ('R', right)):
        h, w = img.shape[:2]
        s = view_w / w
        top = cv2.cvtColor(cv2.resize(img, (view_w, int(round(h * s))), interpolation=cv2.INTER_AREA), cv2.COLOR_GRAY2BGR)
        x0, y0, x1, y1 = centre_roi(img.shape, roi_frac)
        cv2.rectangle(top, (int(x0 * s), int(y0 * s)), (int(x1 * s), int(y1 * s)), (0, 200, 255), 1)
        cw, ch = min(crop[0], w), min(crop[1], h)
        cx0, cy0 = (w - cw) // 2, (h - ch) // 2
        bottom = cv2.cvtColor(img[cy0:cy0 + ch, cx0:cx0 + cw], cv2.COLOR_GRAY2BGR)
        if bottom.shape[1] != view_w:
            bottom = cv2.copyMakeBorder(bottom, 0, 0, 0, view_w - bottom.shape[1], cv2.BORDER_CONSTANT)
        st = stats.get(eye, {})
        frac = st.get('frac', 0.0)
        colour = (0, 200, 0) if frac >= 0.97 else (0, 200, 255) if frac >= 0.85 else (0, 0, 255)
        panel = np.zeros((44, view_w, 3), np.uint8)
        name = 'LEFT' if eye == 'L' else 'RIGHT'
        cv2.putText(panel, f"{name}  focus {st.get('score', 0):8.1f}   peak {st.get('peak', 0):8.1f}   "
                           f"{100 * frac:5.1f}%   sat {100 * st.get('sat', 0):4.1f}%",
                    (6, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1, cv2.LINE_AA)
        _bar(panel, 6, 24, view_w - 12, 14, frac, colour)
        cv2.putText(bottom, '1:1 centre', (6, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 200, 255), 1, cv2.LINE_AA)
        rows.append(np.vstack([top, panel, bottom]))
    gap = np.full((rows[0].shape[0], 4, 3), 40, np.uint8)
    return np.hstack([rows[0], gap, rows[1]])
