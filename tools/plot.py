"""Turn trajectory.cpp standard output into an SVG, using Python only."""
import csv
import sys

rows = list(csv.DictReader(sys.stdin))
points = [(int(float(r["time_s"])),float(r["error_mm"])) for r in rows]
assert len(points) == 20
print('<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 960 280" width="960" height="280">')
print('<rect width="960" height="280" rx="14" fill="#0c2237"/><g font-family="Arial,sans-serif" fill="#c9ddec" font-size="15">')
print('<text x="56" y="36" font-size="21" fill="white">Position error (mm)</text><text x="904" text-anchor="end" y="35" fill="#53dfc7">SYNTHETIC   /   10 Hz poses + 100 Hz IMU</text>')
for val in range(0, 41, 10):
    y = 220 - 4*val
    print(f'<path d="M70 {y} H900" stroke="#28455d"/><text x="33" y="{y+5}">{val}</text>')
for t in range(0,21,5):
    print(f'<text x="{70+t*41}" y="253" text-anchor="middle">{t} s</text>')
path = " ".join(f"{70+t*41},{220-v*4:.2f}" for t,v in points)
print(f'<polyline points="70,220 {path}" fill="none" stroke="#53dfc7" stroke-width="3"/>')
for t,v in points:
    print(f'<circle cx="{70+t*41}" cy="{220-v*4:.2f}" r="4" fill="#53dfc7"/>')
print('</g></svg>')
