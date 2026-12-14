#!/usr/bin/env python3
"""Download public-domain aerial imagery (USDA NAIP via USGS The National Map, 0.3 m) as XYZ
map tiles for offline use in Lichtblick: data/map_tiles/{z}/{x}/{y}.jpg.

  python3 gui/tools/fetch_tiles.py [--lat 29.6441 --lon -82.3458 --radius 600 --zmin 14 --zmax 19]
Serve them with:  python3 -m http.server 8000 -d data/map_tiles
"""
import argparse
import math
import os
import time
import urllib.request

URL = ('https://imagery.nationalmap.gov/arcgis/rest/services/USGSNAIPImagery/ImageServer/exportImage'
       '?bbox={x0},{y0},{x1},{y1}&bboxSR=3857&imageSR=3857&size=256,256&format=jpg&f=image')
R = 6378137.0


def tile_xy(lat, lon, z):
    n = 2 ** z
    s = math.sin(math.radians(lat))
    return (lon + 180) / 360 * n, (0.5 - math.log((1 + s) / (1 - s)) / (4 * math.pi)) * n


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--lat', type=float, default=29.6441)  # Frazier Rogers Hall parking lot
    ap.add_argument('--lon', type=float, default=-82.3458)
    ap.add_argument('--radius', type=float, default=600, help='metres around the centre')
    ap.add_argument('--zmin', type=int, default=14)
    ap.add_argument('--zmax', type=int, default=19)
    ap.add_argument('--out', default=os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'data', 'map_tiles'))
    a = ap.parse_args()
    dlat = a.radius / 111320
    dlon = a.radius / (111320 * math.cos(math.radians(a.lat)))
    got = skipped = 0
    for z in range(a.zmin, a.zmax + 1):
        xa, ya = tile_xy(a.lat + dlat, a.lon - dlon, z)
        xb, yb = tile_xy(a.lat - dlat, a.lon + dlon, z)
        size = 2 * math.pi * R / 2 ** z
        for x in range(int(xa), int(xb) + 1):
            for y in range(int(ya), int(yb) + 1):
                path = os.path.join(a.out, str(z), str(x), f'{y}.jpg')
                if os.path.exists(path):
                    skipped += 1
                    continue
                x0 = -math.pi * R + x * size
                y1 = math.pi * R - y * size
                req = urllib.request.Request(URL.format(x0=x0, y0=y1 - size, x1=x0 + size, y1=y1),
                                             headers={'User-Agent': 'tile-fetch/1.0'})
                for attempt in range(5):  # the server sometimes answers 502; back off and retry
                    try:
                        data = urllib.request.urlopen(req, timeout=60).read()
                        break
                    except OSError:
                        if attempt == 4:
                            raise
                        time.sleep(2 * (attempt + 1))
                os.makedirs(os.path.dirname(path), exist_ok=True)
                with open(path, 'wb') as f:
                    f.write(data)
                got += 1
                time.sleep(0.1)
        print(f'zoom {z} done')
    print(f'{got} tiles downloaded, {skipped} already present, in {a.out}')


if __name__ == '__main__':
    main()
