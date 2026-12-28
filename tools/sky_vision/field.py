"""Field logs and planar ground calibration. No serial or UI dependencies."""
import csv
import math
from datetime import datetime, timezone
from pathlib import Path

import numpy as np
from PIL import Image
from link import W, H, KEYS

COLUMNS = ["received_utc", "image", "frame", "drops", "gps_delta_us", *KEYS]


class Session:
    def __init__(self, root, images, interval):
        self.folder = root / datetime.now().strftime("run_%Y%m%d_%H%M%S_%f")
        self.folder.mkdir(parents=True)
        self.images, self.interval = images, interval
        self.last_frame = None
        self.count = 0
        with (self.folder/"record.csv").open("x", newline="", encoding="utf8") as file:
            csv.DictWriter(file, COLUMNS).writeheader()

    def append(self, row, raw):
        if self.images and row["frame"] == self.last_frame:
            return False
        row["received_utc"] = datetime.now(timezone.utc).isoformat(timespec="milliseconds")
        if self.images:
            row["image"] = f'{self.count+1:06d}_{row["frame"]}.png'
            Image.frombytes("L", (W,H), raw).save(self.folder/row["image"])
        with (self.folder/"record.csv").open("a", newline="", encoding="utf8") as file:
            csv.DictWriter(file, COLUMNS).writerow(row)
        self.count += 1
        self.last_frame = row.get("frame")
        return True


def load_run(path):
    rows = []
    with path.open(encoding="utf-8-sig", newline="") as file:
        reader = csv.DictReader(file)
        if reader.fieldnames != COLUMNS:
            raise ValueError("请选择外场采集生成的 record.csv")
        for item in reader:
            if item["image"] and (Path(item["image"]).name != item["image"]
                                  or not item["image"].endswith(".png")):
                raise ValueError("图片文件名无效")
            row = {k: (int(v) if v else None) for k,v in item.items() if k in COLUMNS[2:]}
            if row["version"] != 1 or row["flags"] is None:
                raise ValueError("记录格式不匹配")
            if row["flags"] & 1 and (not -900000000 <= row["lat_e7"] <= 900000000
                                    or not -1800000000 <= row["lon_e7"] <= 1800000000):
                raise ValueError("经纬度超出范围")
            rows.append(dict(row, image=item["image"], received_utc=item["received_utc"]))
    if not rows:
        raise ValueError("记录为空")
    return rows


class Track:
    def __init__(self):
        self.origin = self.previous = None
        self.points = []
        self.distance = 0.

    def add(self, row):
        if not row["flags"] & 1:
            self.previous = None
            return
        lat, lon = row["lat_e7"]/1e7, row["lon_e7"]/1e7
        if self.origin is None:
            self.origin = lat, lon
        a, b = self.origin
        north = (lat-a)*111320
        east = ((lon-b+180)%360-180)*111320*math.cos(math.radians(a))
        current = east, north
        if self.previous == current:
            return
        if self.previous is not None:
            self.distance += math.dist(self.previous, current)
        self.points.append((east, north, self.previous is not None))
        self.previous = current


def hull(points):
    def half(seq):
        result = []
        for p in seq:
            while len(result) > 1 and cross(result[-2], result[-1], p) <= 0:
                result.pop()
            result.append(p)
        return result[:-1]
    ordered = sorted(set(tuple(p[:2]) for p in points))
    return half(ordered) + half(reversed(ordered))


def cross(a,b,p):
    return (b[0]-a[0])*(p[1]-a[1])-(b[1]-a[1])*(p[0]-a[0])


class Ground:
    def __init__(self, points):
        if len(points) < 4 or len(set(tuple(p[:2]) for p in points)) != len(points):
            raise ValueError("至少需要 4 个不同像素点，建议左右各取 3 个距离")
        data = np.asarray(points, dtype=float)
        if data.shape != (len(points),4) or not np.isfinite(data).all():
            raise ValueError("标定数据无效")
        self.edge = hull(points)
        def normalize(x):
            mean = x.mean(axis=0)
            s = max(float(x.std(axis=0).max()), 1e-9)
            return (x-mean)/s, np.array([[s,0,mean[0]],[0,s,mean[1]],[0,0,1]])
        src, pixel = normalize(data[:,:2])
        dst, metric = normalize(data[:,2:])
        rows = []
        for (u,v),(x,y) in zip(src,dst):
            rows.extend(([u,v,1,0,0,0,-x*u,-x*v,-x],[0,0,0,u,v,1,-y*u,-y*v,-y]))
        _, values, vt = np.linalg.svd(rows, full_matrices=len(points)==4)
        h = vt[-1].reshape(3,3)
        if values[7] < values[0]*1e-6 or np.linalg.cond(h) > 1e5:
            raise ValueError("标定点共线或分布过窄，请增加横向和纵向跨度")
        self.matrix = metric @ h @ np.linalg.inv(pixel)
        result = np.column_stack((data[:,:2],np.ones(len(data)))) @ self.matrix.T
        if result[:,2].min()*result[:,2].max() <= 1e-10:
            raise ValueError("投影在标定区内出现奇点，请检查坐标对应关系")
        errors = result[:,:2]/result[:,2:] - data[:,2:]
        self.rms = float(np.sqrt(np.mean((errors**2).sum(axis=1))))

    def measure(self, u, v):
        if any(cross(a,b,(u,v)) < 0 for a,b in zip(self.edge, self.edge[1:]+self.edge[:1])):
            return None
        x,y,z = self.matrix @ [u,v,1]
        return x/z,y/z
