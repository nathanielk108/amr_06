"""Gaussian Naive Bayes on LAB chroma with optional hot-pink HSV gate."""
import cv2
import numpy as np


def features(bgr):
    return cv2.cvtColor(bgr, cv2.COLOR_BGR2LAB)[..., 1:3].astype(np.float32)


def fit(pink, background, prior=0.05):
    if not 0 < prior < 1:
        raise ValueError('prior must lie between 0 and 1')
    result = {'calibrated': True, 'pink_prior': float(prior)}
    for name, x in [('pink', pink), ('background', background)]:
        x = np.asarray(x, dtype=np.float64).reshape(-1, 2)
        if len(x) < 100 or not np.isfinite(x).all():
            raise ValueError(f'{name}: need at least 100 finite pixels')
        result[name] = {'mean': x.mean(axis=0).tolist(),
                        'variance': np.maximum(x.var(axis=0), 9.0).tolist()}
    return result


class GaussianColor:
    def __init__(self, model):
        if not (model.get('calibrated', False) or model.get('provisional', False)):
            raise ValueError('Model has not been calibrated')
        prior = float(model['pink_prior'])
        if not 0 < prior < 1:
            raise ValueError('Invalid class prior')
        self.hsv_gate = model.get('hsv_gate', {})
        self.h_min = int(self.hsv_gate.get('h_min', 155))
        self.h_max = int(self.hsv_gate.get('h_max', 172))
        self.s_min = int(self.hsv_gate.get('s_min', 90))
        self.v_min = int(self.hsv_gate.get('v_min', 55))
        if not (0 <= self.h_min <= self.h_max <= 179 and
                0 <= self.s_min <= 255 and 0 <= self.v_min <= 255):
            raise ValueError('Invalid HSV gate')
        self.classes = []
        for name, p in [('pink', prior), ('background', 1-prior)]:
            mean = np.asarray(model[name]['mean'], dtype=np.float32)
            var = np.asarray(model[name]['variance'], dtype=np.float32)
            if mean.shape != (2,) or var.shape != (2,) or not np.isfinite(mean).all() or not np.isfinite(var).all() or np.any(var <= 0):
                raise ValueError('Invalid Gaussian parameters')
            self.classes.append((mean, var, np.log(p)))

    def posterior(self, bgr):
        x = features(bgr)
        scores = []
        for mean, var, prior in self.classes:
            scores.append(prior - 0.5*np.sum(np.log(2*np.pi*var)+(x-mean)**2/var, axis=-1))
        # Stable sigmoid of the log posterior odds.
        posterior = 1/(1+np.exp(-np.clip(scores[0]-scores[1], -60, 60)))
        mean, var, _ = self.classes[0]
        distance_sq = np.sum((x-mean)**2/var, axis=-1)
        accepted = distance_sq <= 11.83
        if self.hsv_gate.get('enabled', True):
            hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
            h, s, v = cv2.split(hsv)
            accepted &= ((h >= self.h_min) & (h <= self.h_max) &
                         (s >= self.s_min) & (v >= self.v_min))
        return np.where(accepted, posterior, 0.0)


def find_rag(probability, threshold=0.90, min_area=250, min_fill=0.45, min_circularity=0.45):
    mask = (probability >= threshold).astype(np.uint8)*255
    kernel = np.ones((5,5), dtype=np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    best = None
    for c in contours:
        area = cv2.contourArea(c)
        if area < min_area or area > 0.85*mask.size:
            continue
        x,y,w,h = cv2.boundingRect(c)
        fill = area/(w*h)
        perimeter = cv2.arcLength(c, True)
        circularity = 4*np.pi*area/(perimeter**2) if perimeter > 0 else 0
        # Loose shape gates to allow folds and irregular boundaries.
        if fill < min_fill and circularity < min_circularity:
            continue
        moments = cv2.moments(c)
        if moments['m00'] <= 0:
            continue
        cx = moments['m10']/moments['m00']; cy = moments['m01']/moments['m00']
        region = np.zeros(mask.shape, np.uint8)
        cv2.drawContours(region, [c], -1, 255, -1)
        confidence = float(probability[region > 0].mean())
        if confidence < threshold-0.1:
            continue
        if best is None or area > best['area']:
            best = dict(box=(x,y,w,h), centroid=(cx,cy), area=area,
                        confidence=confidence, fill=fill, circularity=circularity)
    return best, mask
