#!/usr/bin/env python3
"""Fit the model from folders of tightly cropped, labeled camera images."""
import argparse
from pathlib import Path
import cv2
import numpy as np
import yaml
from gaussian_color import features, fit


def collect(directory):
    rng = np.random.default_rng(42)
    data = []
    for path in sorted(Path(directory).iterdir()):
        if path.suffix.lower() not in {'.png','.jpg','.jpeg','.bmp'}:
            continue
        img = cv2.imread(str(path))
        if img is None:
            raise ValueError(f'Cannot read {path}')
        pixels = features(img).reshape(-1,2)
        data.append(pixels[rng.choice(len(pixels), min(10000,len(pixels)), replace=False)])
    if not data:
        raise ValueError(f'No readable images in {directory}')
    return np.concatenate(data)


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--pink', required=True, help='Directory of crops containing only pink fabric')
    p.add_argument('--background', required=True, help='Directory of non-target crops')
    p.add_argument('--output', required=True)
    p.add_argument('--prior', type=float, default=0.05)
    args = p.parse_args()
    model = fit(collect(args.pink), collect(args.background), args.prior)
    with open(args.output, 'w', encoding='utf-8') as f:
        yaml.safe_dump(model, f, sort_keys=False)
    print(f'Wrote calibrated model to {args.output}')


if __name__ == '__main__':
    main()
