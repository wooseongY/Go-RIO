#!/usr/bin/env python3
"""Converts the RTK_GPS.txt of an MSC-RAD4R sequence to a TUM file: local east-north-up position, identity rotation."""
import math
import sys

A, E2 = 6378137.0, 6.69437999014e-3   # WGS84


def ecef(lat, lon, alt):
    n = A / math.sqrt(1 - E2 * math.sin(lat) ** 2)
    return ((n + alt) * math.cos(lat) * math.cos(lon), (n + alt) * math.cos(lat) * math.sin(lon),
            (n * (1 - E2) + alt) * math.sin(lat))


def main(source, target):
    rows = []
    with open(source) as src:
        for line in src:
            _, sec, nsec, lat, lon, alt = line.split()
            rows.append((int(sec) + int(nsec) * 1e-9, math.radians(float(lat)), math.radians(float(lon)), float(alt)))
    lat0, lon0 = rows[0][1:3]
    origin = ecef(*rows[0][1:])
    with open(target, 'w') as dst:
        for stamp, lat, lon, alt in rows:
            x, y, z = (a - b for a, b in zip(ecef(lat, lon, alt), origin))
            east = -math.sin(lon0) * x + math.cos(lon0) * y
            north = -math.sin(lat0) * math.cos(lon0) * x - math.sin(lat0) * math.sin(lon0) * y + math.cos(lat0) * z
            up = math.cos(lat0) * math.cos(lon0) * x + math.cos(lat0) * math.sin(lon0) * y + math.sin(lat0) * z
            dst.write('%.9f %.6f %.6f %.6f 0 0 0 1\n' % (stamp, east, north, up))


if __name__ == '__main__':
    main(*sys.argv[1:3])
