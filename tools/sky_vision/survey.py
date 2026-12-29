"""Shared TC377 course survey. Replays have no write path to the board."""
import json
import math
import struct
from datetime import datetime
from collections import deque
from pathlib import Path
from PySide6.QtCore import Qt, QPointF, QTimer
from PySide6.QtGui import QColor, QPainter, QPen
from PySide6.QtWidgets import (QDialog, QWidget, QLabel, QComboBox, QVBoxLayout,
    QHBoxLayout, QListWidget, QMessageBox, QFileDialog, QCheckBox, QSlider, QInputDialog)
from field_ui import line, button

TYPES = ["起点","锥桶","坡道","草坪","颠簸","大桶","绕行","终点"]
STATES = ["待采点","采集中","已记录","定位失效","漂移过大，请重新采点","点位已满",
          "车端等待清空确认","已清空"]
HEADER = struct.Struct("<7I4i5I2iIiI")
MARK = struct.Struct("<Bii")
V2 = struct.Struct("<7I4i3I4i6I")
REGION = struct.Struct("<4i3H2B")
COMMAND = struct.Struct("<BBHI")


def decode(raw):
    if len(raw) < HEADER.size:
        raise ValueError("地图数据不完整")
    fields = HEADER.unpack_from(raw)
    n = fields[-1]
    if (fields[0]!=1 or n>12 or fields[3]>=len(STATES) or fields[5]>=len(TYPES)
            or fields[11]>n or len(raw)!=HEADER.size+n*MARK.size):
        raise ValueError("地图版本或点位数量不匹配")
    marks = list(MARK.iter_unpack(raw[HEADER.size:]))
    if any(t>=len(TYPES) or abs(x)>1000000 or abs(y)>1000000 for t,x,y in marks):
        raise ValueError("项目坐标异常")
    return fields, marks


def decode_regions(raw):
    if len(raw) < V2.size:
        raise ValueError("地图响应不完整")
    h = V2.unpack_from(raw)
    if (h[0] != 2 or h[3] >= len(STATES) or h[5] >= len(TYPES)
            or h[6] > 12 or h[2] & ~63 or len(raw) != V2.size+h[6]*REGION.size
            or abs(h[7]) > 900000000 or abs(h[8]) > 1800000000):
        raise ValueError("项目地图格式不匹配")
    projects = list(REGION.iter_unpack(raw[V2.size:]))
    ids = set()
    for a,b,c,d,num,tolerance,spread,kind,has_exit in projects:
        if (not num or num in ids or kind >= len(TYPES) or has_exit not in (0,1)
                or abs(a) > 900000000 or abs(b) > 1800000000
                or has_exit and (abs(c) > 900000000 or abs(d) > 1800000000)
                or tolerance > 10000 or spread > 3000):
            raise ValueError("项目数据无效")
        ids.add(num)
    return h,projects


def local_mm(origin, point):
    lat,lon = origin
    b = (point[1]-lon+1800000000) % 3600000000-1800000000
    return (round(b*11.1195*math.cos(math.radians(lat/1e7))),
            round((point[0]-lat)*11.1195))


class Plot(QWidget):
    def __init__(self):
        super().__init__()
        self.setMinimumSize(510,365)
        self.marks, self.car = [], None
        self.exits, self.fused, self.yaw, self.residual = [], None, None, None
        self.layer = {"gps":True,"odo":True,"fused":True,"track":True,
                      "route":True,"heading":True,"residual":False}
        self.trails = {k:deque(maxlen=480) for k in ("gps","odo","fused")}
        self.zoom = 1.0

    def clear_trails(self):
        for trail in self.trails.values():
            trail.clear()
        self.update()

    def append(self, key, point):
        trail = self.trails[key]
        if point is not None and (not trail or trail[-1] != point):
            trail.append(point)
        elif point is None and trail and trail[-1] is not None:
            trail.append(None)

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.fillRect(self.rect(),QColor("#09121c"))
        w,h = self.width(), self.height()
        coords = [(x,y) for _,x,y in self.marks]
        if self.layer["route"]:
            coords.extend(p for p in self.exits if p is not None)
        if self.layer["gps"] and self.car is not None:
            coords.append(self.car)
        if self.layer["fused"] and self.fused is not None:
            coords.append(self.fused)
        if self.layer["track"]:
            for k,trail in self.trails.items():
                if self.layer[k]:
                    coords.extend(q for q in trail if q is not None)
        p.setPen(QColor("#a8bfd3"))
        p.drawText(16,25,"北 ↑     东 →       /       现场相对坐标")
        if not coords:
            p.drawText(self.rect(),Qt.AlignCenter,"等待定位或打开踩点记录")
            return
        xs,ys = zip(*coords)
        scale = min((w-120)/max(10000,max(xs)-min(xs)),(h-120)/max(10000,max(ys)-min(ys)))
        scale *= self.zoom
        cx,cy = (max(xs)+min(xs))/2,(max(ys)+min(ys))/2
        def point(x,y):
            return QPointF(w/2+(x-cx)*scale,h/2-(y-cy)*scale)
        step = next((k for k in (1000,2000,5000,10000,20000,50000,100000,200000,500000,1000000) if k*scale>=38),1000000)
        p.setPen(QPen(QColor("#203242"),1))
        for i in range(math.floor((cx-w/2/scale)/step),math.ceil((cx+w/2/scale)/step)+1):
            x = round(point(i*step,0).x())
            p.drawLine(x,38,x,h-38)
        for i in range(math.floor((cy-h/2/scale)/step),math.ceil((cy+h/2/scale)/step)+1):
            y = round(point(0,i*step).y())
            if 38<=y<=h-38:
                p.drawLine(0,y,w,y)
        if self.layer["track"]:
            for k,colour in (("gps","#ffba54"),("odo","#b48cff"),("fused","#69d7ff")):
                if not self.layer[k]:
                    continue
                p.setPen(QPen(QColor(colour),1))
                prev = None
                for q in self.trails[k]:
                    if prev is not None and q is not None:
                        p.drawLine(point(*prev),point(*q))
                    prev = q
        if self.layer["route"]:
            p.setPen(QPen(QColor("#738995"),1,Qt.DashLine))
            last = None
            for (_,x,y),end in zip(self.marks,self.exits):
                start = point(x,y)
                if last is not None:
                    p.drawLine(last,start)
                last = point(*end) if end is not None else start
                if end is not None:
                    p.drawLine(start,last)
                    p.drawRect(round(last.x())-3,round(last.y())-3,6,6)
        p.setPen(QColor("#51dac1"))
        for i,(kind,x,y) in enumerate(self.marks,1):
            q = point(x,y)
            p.setBrush(QColor("#51dac1"))
            p.drawEllipse(q,5,5)
            p.drawText(q+QPointF(-22,-13),f"{i} {TYPES[kind]}")
        if self.layer["gps"] and self.car is not None:
            p.setBrush(Qt.NoBrush)
            p.setPen(QPen(QColor("#ffba54"),3))
            p.drawEllipse(point(*self.car),10,10)
        if self.layer["fused"] and self.fused is not None:
            q = point(*self.fused)
            p.setBrush(Qt.NoBrush)
            p.setPen(QPen(QColor("#69d7ff"),2))
            p.drawEllipse(q,7,7)
            if self.layer["heading"] and self.yaw is not None:
                a = math.radians(self.yaw)
                p.drawLine(q,q+QPointF(24*math.sin(a),-24*math.cos(a)))
            if self.layer["residual"] and self.residual is not None:
                r = self.residual*scale
                p.setPen(QPen(QColor("#69d7ff"),1,Qt.DotLine))
                p.drawEllipse(q,r,r)
        p.setPen(QColor("#a8bfd3"))
        p.drawText(16,h-13,f"每格 {step//1000} m    /    橙圈为 GPS 位置，绿点为项目")


class Survey(QDialog):
    def __init__(self, owner, root):
        super().__init__(owner)
        self.owner, self.folder = owner, root/"captures"
        self.snapshot = None
        self.extended = False
        self.epoch = None
        self.online = True
        self.setWindowTitle("Sky Vision    /    GPS 踩点地图")
        self.setModal(True)
        layout = QVBoxLayout(self)
        self.kind = QComboBox()
        self.kind.addItems(TYPES)
        self.record = button("采集 10 帧",lambda: self.request(1))
        self.record.setObjectName("primary")
        self.clear = button("清空车端点位",self.confirm)
        self.save = button("保存本场",self.archive)
        line(layout,"项目",self.kind,self.record,self.clear,self.save,
             button("打开记录",self.review),button("返回实时",self.resume))
        self.plot = Plot()
        self.edit_ops = QComboBox()
        self.edit_ops.addItems(["新增入口","重采入口","采集出口","删除项目","上移项目","下移项目",
                                "重采地图原点","修改项目类型","设置接近阈值"])
        self.edit_btn = button("执行",self.edit)
        self.upload = button("加载到车载 RAM",self.load_board)
        line(layout,"项目编辑",self.edit_ops,self.edit_btn,self.upload)
        layers = QHBoxLayout()
        for key,title in (("gps","GPS"),("odo","里程"),("fused","融合"),("track","历史轨迹"),
                          ("route","参考路线"),("heading","航向"),("residual","定位残差")):
            box = QCheckBox(title)
            box.setChecked(self.plot.layer[key])
            box.toggled.connect(lambda show,k=key:self.show_layer(k,show))
            layers.addWidget(box)
        zoom = QSlider(Qt.Horizontal)
        zoom.setRange(50,300)
        zoom.setValue(100)
        zoom.valueChanged.connect(self.set_zoom)
        layers.addWidget(zoom)
        layers.addWidget(button("清空轨迹",self.plot.clear_trails))
        layout.addLayout(layers)
        self.listing = QListWidget()
        self.listing.setMinimumWidth(260)
        row = QHBoxLayout()
        row.addWidget(self.plot,3)
        row.addWidget(self.listing,1)
        layout.addLayout(row)
        self.state = QLabel()
        self.odom = QLabel()
        self.note = QLabel("首个点为地图原点。车端点位断电清空，换场前可保存到电脑。")
        for item in (self.state,self.odom,self.note):
            layout.addWidget(item)
        self.timer = QTimer(self,interval=500)
        self.timer.timeout.connect(self.request)
        self.timer.start()
        self.resume()

    def show_layer(self, key, show):
        self.plot.layer[key] = show
        self.plot.update()

    def set_zoom(self, zoom):
        self.plot.zoom = zoom/100
        self.plot.update()

    def resume(self):
        self.online = True
        self.reset("等待读取主控地图")
        self.request()

    def reset(self, message):
        self.snapshot = None
        self.plot.car, self.plot.marks = None,[]
        self.plot.exits, self.plot.fused = [],None
        self.plot.clear_trails()
        self.epoch = None
        self.plot.update()
        self.listing.clear()
        self.state.setText(message)
        self.odom.clear()
        for b in (self.record,self.clear,self.save,self.edit_btn,self.upload):
            b.setEnabled(False)

    def request(self, action=0):
        if not self.online or not self.isVisible():
            return
        if not self.owner.worker:
            self.reset("未连接主控，可离线打开记录")
            return
        if self.owner.busy:
            if action:
                self.note.setText("地图正在刷新，请稍后重试。")
            return
        payload = b""
        if action:
            if self.snapshot is None:
                return
            if self.extended:
                return self.send_edit(action,0,self.kind.currentIndex())
            payload = struct.pack("<BBI",action,self.kind.currentIndex(),decode(self.snapshot)[0][1])
        if action:
            self.record.setEnabled(False)
            self.clear.setEnabled(False)
        self.owner.submit(15 if action else 16,payload)

    def send_edit(self, op, index, value, tail=b""):
        if not self.online or not self.snapshot or not self.extended or self.owner.busy:
            return
        flags = decode_regions(self.snapshot)[0][2]
        if not flags&1:
            return
        revision = decode_regions(self.snapshot)[0][1]
        self.owner.submit(16,COMMAND.pack(op,index,value,revision)+tail)

    def edit(self):
        n = self.edit_ops.currentIndex()
        i = self.listing.currentRow()
        if n == 0:
            return self.request(1)
        if n == 6:
            return self.send_edit(8,0,0)
        if i < 0:
            return
        if n in (1,2):
            return self.send_edit(n+3,i,0)
        if n == 3:
            if QMessageBox.question(self,"删除项目","删除选中的项目及出口？",
                                    QMessageBox.Yes|QMessageBox.No,QMessageBox.No)==QMessageBox.Yes:
                return self.send_edit(6,i,0)
        if n in (4,5):
            target=i+(-1 if n==4 else 1)
            if 0<=target<self.listing.count():
                self.send_edit(7,i,target)
        if n == 7:
            self.send_edit(9,i,self.kind.currentIndex())
        if n == 8:
            mm,ok=QInputDialog.getInt(self,"接近阈值","毫米，0 表示未标定",0,0,10000)
            if ok:
                self.send_edit(10,i,mm)

    def load_board(self):
        name,_=QFileDialog.getOpenFileName(self,"加载采点记录",str(self.folder),"GPS 地图 (survey_*.json)")
        if not name:
            return
        try:
            raw=self.read_archive(name)
            h,rows=decode_regions(raw)
            if not h[2]&4:
                raise ValueError("记录尚无有效原点")
            if QMessageBox.question(self,"覆盖车载 RAM 地图","用存档覆盖车载本次地图？不会写入闪存。",
                                    QMessageBox.Yes|QMessageBox.No,QMessageBox.No)!=QMessageBox.Yes:
                return
            data=struct.pack("<2i",*h[7:9])+b"".join(REGION.pack(*r) for r in rows)
            self.send_edit(11,len(rows),0,data)
        except (OSError,ValueError,KeyError,TypeError) as exc:
            self.note.setText(str(exc))

    @staticmethod
    def read_archive(name):
        if Path(name).stat().st_size>100000:
            raise ValueError("采点存档超出大小限制")
        return bytes.fromhex(json.loads(Path(name).read_text(encoding="utf8"))["snapshot"])

    def receive(self, data):
        if not self.online or not self.isVisible():
            return
        if isinstance(data,str):
            self.reset(data)
            return
        try:
            self.display(data)
        except ValueError as exc:
            self.reset(str(exc))

    def display(self, data):
        if data[:4] == struct.pack("<I",2):
            return self.display_regions(data)
        a,marks = decode(data)
        self.extended = False
        self.edit_btn.setEnabled(False)
        self.upload.setEnabled(False)
        self.snapshot = data
        self.plot.car = a[9:11] if a[6] else None
        self.plot.marks = marks
        self.plot.update()
        self.listing.clear()
        for i,(t,x,y) in enumerate(marks,1):
            self.listing.addItem(f"{i:02}   {TYPES[t]}     东 {x/1000:+.1f}   北 {y/1000:+.1f} m")
        if a[11]:
            self.listing.setCurrentRow(a[11]-1)
        mode = "主控实时" if self.online else "离线快照"
        near = f"最近 {a[11]} {TYPES[marks[a[11]-1][0]]}  {a[12]/1000:.1f} m" if a[11] else ""
        status = f"{TYPES[a[5]]}  {a[4]}/10" if a[3]==1 else STATES[a[3]]
        self.state.setText(f"{mode}   /   {'已定位' if a[6] else '无定位'}   /   {len(marks)} 个点   /   {status}   {near}")
        detail = "传动比待标定" if not a[15] else "等待连续测速和 IMU"
        if a[14]:
            detail = f"前 {a[16]/1000:+.2f} m   右 {a[17]/1000:+.2f} m   段内路程 {a[18]/1000:.2f} m"
        self.odom.setText(f"相对里程  第 {a[13]} 段   /   轴转数 {a[19]/100:+.2f}   /   {detail}")
        self.record.setEnabled(bool(self.online and a[2] and a[6] and a[3] not in (1,6) and len(marks)<12))
        self.clear.setEnabled(bool(self.online and a[2] and (marks or a[3]==1)))
        self.save.setEnabled(bool(marks))

    def display_regions(self, data):
        h,rows=decode_regions(data)
        self.snapshot=data
        self.extended=True
        flags=h[2]
        origin=h[7:9]
        if h[23]!=self.epoch:
            self.epoch=h[23]
            self.plot.clear_trails()
        gps=h[9:11] if flags&6==6 else None
        fused=h[14:16] if flags&8 else None
        odom=h[16:18] if flags&16 else None
        self.plot.car,self.plot.fused=gps,fused
        self.plot.yaw=h[18]/100 if h[18]<=36000 else None
        self.plot.residual=h[20] if flags&32 else None
        self.plot.marks=[(r[7],*local_mm(origin,r[:2])) for r in rows]
        self.plot.exits=[local_mm(origin,r[2:4]) if r[8] else None for r in rows]
        for k,q in (("gps",gps),("odo",odom),("fused",fused)):
            self.plot.append(k,q)
        self.plot.update()
        i=self.listing.currentRow()
        self.listing.clear()
        for r,exit_pt in zip(rows,self.plot.exits):
            length=math.dist(local_mm(origin,r[:2]),exit_pt)/1000 if exit_pt else 0
            self.listing.addItem(f"#{r[4]:02d} {TYPES[r[7]]}  "+(
                f"入口→出口 {length:.1f} m  散布 {r[6]} mm" if exit_pt else "仅入口"))
        if rows and i>=0:
            self.listing.setCurrentRow(min(i,len(rows)-1))
        pose=("未初始化","待标定","相对定位","对准中","融合","惯导预测","降级","失效")
        state=pose[h[11]] if h[11]<len(pose) else "未知"
        self.state.setText(f"{'实时' if self.online else '离线'}   /   地图 v2 · #{h[1]}   /   "+
                           (f"采集 {h[4]}/10" if h[3]==1 else STATES[h[3]])+f"   /   {state}")
        self.odom.setText(f"累计里程 {h[21]/1000:.2f} m   ·   定位原因 {h[12]}   ·   GNSS 拒绝原因 {h[13]}")
        edit=bool(self.online and flags&1 and h[3] not in (1,6))
        self.record.setEnabled(edit and bool(flags&2) and len(rows)<12)
        self.clear.setEnabled(edit and bool(flags&4))
        self.edit_btn.setEnabled(edit)
        self.upload.setEnabled(edit)
        self.save.setEnabled(bool(flags&4))

    def confirm(self):
        if self.owner.busy:
            self.note.setText("数据刷新中，请稍后再清空。")
            return
        before = self.snapshot
        self.timer.stop()
        yes = QMessageBox.question(self,"清空本场","清空主控所有项目和地图原点？电脑存档保留。",
                                   QMessageBox.Yes|QMessageBox.No,QMessageBox.No)
        if yes==QMessageBox.Yes and before==self.snapshot:
            self.request(2)
        self.timer.start()

    def archive(self):
        if not self.snapshot:
            return
        if self.extended:
            a,regions=decode_regions(self.snapshot)
            obj=dict(version=2,origin_e7=a[7:9],regions=regions,snapshot=self.snapshot.hex())
        else:
            a,marks=decode(self.snapshot)
            obj=dict(version=1,origin_e7=a[7:9],points=[
                dict(project=TYPES[t],east_mm=x,north_mm=y) for t,x,y in marks],
                snapshot=self.snapshot.hex())
        path = self.folder/datetime.now().strftime("survey_%Y%m%d_%H%M%S_%f.json")
        try:
            self.folder.mkdir(parents=True,exist_ok=True)
            path.write_text(json.dumps(obj,ensure_ascii=False,indent=2),encoding="utf8")
            self.note.setText("已保存至 captures / "+path.name)
        except OSError as exc:
            self.note.setText(str(exc))

    def review(self):
        name,_ = QFileDialog.getOpenFileName(self,"查看踩点记录",str(self.folder),"GPS 点位 (survey_*.json)")
        if name:
            try:
                raw=self.read_archive(name)
                (decode_regions if raw[:1]==bytes([2]) else decode)(raw)
                self.plot.clear_trails()
                self.epoch=None
                self.online = False
                self.display(raw)
            except (OSError,ValueError,KeyError,TypeError):
                self.note.setText("无法读取此记录，请选择有效的踩点存档。")
