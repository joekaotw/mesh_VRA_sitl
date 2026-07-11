#!/usr/bin/env python3
"""
Generate synthetic test data for the VRA PoC, NDVI-based:

  - ndvi.tif               : simulated NDVI field, 10 m resolution
  - prescription.tif       : spray rate (L/ha) derived INVERSELY from NDVI
                             (greener / higher NDVI -> healthier -> less spray)
  - field_boundary.geojson : ~2 ha field (EPSG:4326)

Mapping:  rate = RATE_MAX - (RATE_MAX-RATE_MIN) * norm(NDVI)

Default location: farmland near Yunlin, Taiwan (23.70N, 120.43E).
"""
import json
import math
import os

import numpy as np
import rasterio
from rasterio.transform import from_origin

OUT_DIR = os.path.normpath(os.path.join(
    os.path.dirname(os.path.abspath(__file__)), "..", "data"))

LAT = 23.7000
LON = 120.4300
FIELD_W_M = 200.0
FIELD_H_M = 100.0
RES_M = 10.0            # 10 m prescription resolution
RATE_MIN = 8.0          # L/ha at highest NDVI
RATE_MAX = 16.0         # L/ha at lowest NDVI

DEG_LAT = 1.0 / 111320.0
DEG_LON = 1.0 / (111320.0 * math.cos(math.radians(LAT)))


def simulate_ndvi(nrows, ncols, seed=42):
    """Smooth NDVI field: healthy base + stressed patches (low NDVI)."""
    rng = np.random.default_rng(seed)
    yy, xx = np.mgrid[0:nrows, 0:ncols].astype(float)
    ndvi = 0.72 + 0.06 * (xx / ncols)              # mild east-west gradient
    for _ in range(3):                              # stress patches
        cy, cx = rng.uniform(0, nrows), rng.uniform(0, ncols)
        ry, rx = rng.uniform(1.5, 3.0), rng.uniform(2.0, 4.5)
        depth = rng.uniform(0.20, 0.35)
        ndvi -= depth * np.exp(-(((yy - cy) / ry) ** 2 + ((xx - cx) / rx) ** 2))
    ndvi += rng.normal(0, 0.01, ndvi.shape)         # sensor noise
    return np.clip(ndvi, 0.25, 0.90).astype(np.float32)


def write_tif(path, arr, transform):
    with rasterio.open(
        path, "w", driver="GTiff",
        height=arr.shape[0], width=arr.shape[1], count=1,
        dtype="float32", crs="EPSG:4326", transform=transform,
        nodata=-9999.0,
    ) as dst:
        dst.write(arr, 1)


def main():
    half_w = FIELD_W_M / 2 * DEG_LON
    half_h = FIELD_H_M / 2 * DEG_LAT
    west, east = LON - half_w, LON + half_w
    south, north = LAT - half_h, LAT + half_h

    boundary = {
        "type": "FeatureCollection",
        "features": [{
            "type": "Feature",
            "properties": {"name": "test_field"},
            "geometry": {"type": "Polygon", "coordinates": [[
                [west, south], [east, south], [east, north],
                [west, north], [west, south]]]},
        }],
    }
    os.makedirs(OUT_DIR, exist_ok=True)
    with open(os.path.join(OUT_DIR, "field_boundary.geojson"), "w") as f:
        json.dump(boundary, f, indent=2)

    nrows = int(FIELD_H_M / RES_M)      # 10
    ncols = int(FIELD_W_M / RES_M)      # 20
    ndvi = simulate_ndvi(nrows, ncols)

    n0, n1 = float(ndvi.min()), float(ndvi.max())
    norm = (ndvi - n0) / (n1 - n0)
    rate = (RATE_MAX - (RATE_MAX - RATE_MIN) * norm).astype(np.float32)

    transform = from_origin(west, north, RES_M * DEG_LON, RES_M * DEG_LAT)
    write_tif(os.path.join(OUT_DIR, "ndvi.tif"), ndvi, transform)
    write_tif(os.path.join(OUT_DIR, "prescription.tif"), rate, transform)

    print(f"field  : {FIELD_W_M:.0f} x {FIELD_H_M:.0f} m centred {LAT}, {LON}")
    print(f"ndvi   : {ncols} x {nrows} @ {RES_M:.0f} m, "
          f"range {n0:.2f} - {n1:.2f}")
    print(f"rate   : NDVI {n1:.2f} -> {RATE_MIN} L/ha (green), "
          f"NDVI {n0:.2f} -> {RATE_MAX} L/ha (red)")


if __name__ == "__main__":
    main()
