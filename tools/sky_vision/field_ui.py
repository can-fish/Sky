"""Field acquisition, track review and interactive ground measurement."""
import json
from pathlib import Path
from PIL import Image
from PySide6.QtCore import Qt, QPointF, Signal
from PySide6.QtGui import QColor, QImage, QPainter, QPen, QPolygonF
from PySide6.QtWidgets import (QDialog, QWidget, QLabel, QPushButton, QHBoxLayout,
    QVBoxLayout, QSpinBox, QDoubleSpinBox, QComboBox, QFileDialog, QSlider, QListWidget)
from field import Ground, Track, Session, load_run
from link import W,H


def line(parent, *items):
    layout = QHBoxLayout()
    for item in items:
        layout.addWidget(QLabel(item) if isinstance(item,str) else item)
    parent.addLayout(layout)
    return layout


def button(name, func):
    b = QPushButton(name)
    b.setAutoDefault(False)
    b.clicked.connect(func)
    return b


class Camera(QWidget):
    picked = Signal()
    def __init__(self):
        super().__init__()
        self.setFixedSize(W*4,H*4)
        self.points = []
        self.raw = self.selected = self.ground = None

    def show_frame(self, raw):
        self.raw, self.selected = raw, None
        self.update()

    def mousePressEvent(self, event):
        if self.raw:
            self.selected = int(event.position().x()/4), int(event.position().y()/4)
            self.picked.emit()
            self.update()

    def paintEvent(self, event):
        p = QPainter(self)
        p.fillRect(self.rect(),QColor("#09121c"))
        if not self.raw:
            p.drawText(self.rect(), Qt.AlignCenter, "等待原图   /   可离线加载 188 × 80 PNG")
            return
        p.drawImage(self.rect(),QImage(self.raw,W,H,W,QImage.Format_Grayscale8))
        def pixel(a):
            return QPointF(a[0]*4+2,a[1]*4+2)
        p.setPen(QPen(QColor("#51dac1"),2))
        if self.ground:
            p.drawPolygon(QPolygonF([pixel(a) for a in self.ground.edge]))
        for a in self.points:
            p.drawEllipse(pixel(a),4,4)
        if self.selected:
            s = pixel(self.selected)
            p.setPen(QPen(QColor("#ffb641"),2))
            p.drawLine(s-QPointF(10,0),s+QPointF(10,0))
            p.drawLine(s-QPointF(0,10),s+QPointF(0,10))


class Map(QWidget):
    def __init__(self):
        super().__init__()
        self.track = Track()
        self.setMinimumSize(270,240)

    def paintEvent(self,event):
        p = QPainter(self)
        p.fillRect(self.rect(),QColor("#09121c"))
        w,h = self.width(),self.height()
        p.setPen(QColor("#a8bfd3"))
        p.drawText(12,22,"北 ↑    东 →    /    局部轨迹")
        pts = self.track.points
        if not pts:
            p.drawText(self.rect(),Qt.AlignCenter,"等待 TAU1201 有效定位")
            return
        xs,ys,_ = zip(*pts)
        scale = min((w-48)/max(4,max(xs)-min(xs)),(h-86)/max(4,max(ys)-min(ys)))
        cx,cy = (max(xs)+min(xs))/2,(max(ys)+min(ys))/2
        p.setRenderHint(QPainter.Antialiasing)
        for x,y,join in pts:
            pt = QPointF(w/2+(x-cx)*scale,h/2-(y-cy)*scale)
            p.setPen(QPen(QColor("#51dac1"),2))
            if join:
                p.drawLine(last,pt)
            else:
                p.drawEllipse(pt,3,3)
            last = pt
        p.setPen(QPen(QColor("#ffba54"),3))
        p.drawEllipse(last,5,5)
        p.drawText(12,h-12,f"末点  东 {x:+.1f} m   北 {y:+.1f} m")


class FieldDialog(QDialog):
    def __init__(self, owner, root):
        super().__init__(owner)
        self.owner, self.root = owner, root
        self.setWindowTitle("Sky Vision    /    外场采集与地面标定")
        self.setModal(True)
        self.session = None
        self.rows = []
        self.path = root/"datasets"/"ground-v1.json"
        main = QVBoxLayout(self)
        self.mode = QComboBox()
        self.mode.addItems(["原图 + 同步遥测","仅 GPS 与遥测"])
        self.ms = QSpinBox()
        self.ms.setRange(200,60000)
        self.ms.setSingleStep(100)
        self.ms.setValue(500)
        self.ms.setSuffix(" ms")
        self.start = button("开始自动采集",self.toggle)
        self.start.setObjectName("primary")
        self.open = button("回看记录",self.review)
        self.png = button("加载原图",self.open_png)
        self.current = button("取主窗口原图",self.take)
        line(main,self.mode,"最小间隔",self.ms,self.start,self.open,self.png,self.current)
        self.status = QLabel("待机相机页退出回放后可采集。未接 GPS 时仍可保存原图。")
        main.addWidget(self.status)
        self.cam,self.map = Camera(),Map()
        self.cam.picked.connect(self.measure)
        line(main,self.cam,self.map)
        self.seek = QSlider(Qt.Horizontal)
        self.seek.valueChanged.connect(self.seek_to)
        self.seek.hide()
        main.addWidget(self.seek)
        self.gps = QLabel("TAU1201    /    尚无数据")
        self.info = QLabel("点击图中地面接触点，填写相对后轴中心的实测距离。右为正，左为负。")
        main.addWidget(self.gps)
        main.addWidget(self.info)
        self.x,self.y = QDoubleSpinBox(),QDoubleSpinBox()
        for box,low in ((self.x,-50),(self.y,.001)):
            box.setDecimals(3)
            box.setRange(low,100)
            box.setSingleStep(.1)
            box.setValue(0 if low<0 else 1)
        self.add = button("加入标定点",self.add_point)
        self.edit = [self.add,button("删除选中点",self.remove),button("拟合并保存",self.fit),
                     button("重载标定",self.reload)]
        line(main,"横向 m",self.x,"前方 m",self.y,*self.edit)
        self.listing = QListWidget()
        self.listing.setMaximumHeight(82)
        main.addWidget(self.listing)
        self.result = QLabel()
        main.addWidget(self.result)
        self.reload()
        if not owner.is_preview:
            self.take()
        self.controls()

    def controls(self):
        idle = self.session is None
        for item in (self.mode,self.ms,self.open,self.png,self.current,*self.edit,self.cam):
            item.setEnabled(idle)
        self.current.setEnabled(idle and not self.owner.is_preview)
        self.start.setEnabled(not idle or self.owner.capture.isEnabled())
        self.start.setText("开始自动采集" if idle else "停止并保存")

    def standalone(self):
        self.seek.hide()
        self.map.track = Track()
        self.map.update()
        self.gps.setText("单张原图    /    无关联遥测")
        self.info.setText("点击桶底中心，填写相对后轴中心的实测距离。右为正，左为负。")

    def take(self):
        self.standalone()
        self.cam.show_frame(self.owner.raw)
        self.status.setText("主窗口  /  "+self.owner.source.text())
        self.measure()

    def open_png(self):
        name,_ = QFileDialog.getOpenFileName(self,"选择采集原图",str(self.root/"captures"),"PNG (*.png)")
        if name:
            self.standalone()
            self.read_png(Path(name))
            self.status.setText(name)

    def read_png(self,path):
        try:
            with Image.open(path) as img:
                if img.size != (W,H):
                    raise ValueError("仅支持 188×80 原图")
                self.cam.show_frame(img.convert("L").tobytes())
            self.measure()
        except Exception as exc:
            self.cam.show_frame(None)
            self.info.setText("图片不可用  "+str(exc))

    def toggle(self):
        if self.session:
            self.stop("已停止")
            return
        if not self.owner.capture.isEnabled():
            return
        try:
            self.session = Session(self.root/"captures",self.mode.currentIndex()==0,self.ms.value()/1000)
        except OSError as exc:
            self.status.setText(str(exc))
            return
        self.seek.hide()
        self.map.track = Track()
        self.map.update()
        self.cam.show_frame(None)
        self.measure()
        self.info.clear()
        self.gps.setText("等待主控数据…")
        self.status.setText(str(self.session.folder))
        self.owner.worker.record = self.session
        self.controls()

    def stop(self, reason):
        if self.session:
            if self.owner.worker:
                self.owner.worker.record = None
            self.status.setText(f"{reason}    /    {self.session.count} 条    /    {self.session.folder.name}")
            self.session = None
        self.controls()

    def done(self, code):
        self.stop("已停止")
        super().done(code)

    def received(self, session, row, raw):
        if self.session is not session:
            return
        try:
            if not session.append(row,raw):
                return
        except OSError as exc:
            self.stop("写入失败  "+str(exc))
            return
        if raw:
            self.cam.show_frame(raw)
        self.map.track.add(row)
        self.describe(row)
        self.status.setText(f"正在采集    /    {session.count} 条    /    {session.folder}")

    def describe(self,row):
        self.map.update()
        state = {0:"未启用",1:"等待数据",2:"未定位",3:"定位过期",4:"超时",5:"报文错误",6:"串口错误"}
        desc = state.get(row["gps_state"],"未知")
        if row["flags"] & 1:
            desc = f'{row["lat_e7"]/1e7:.7f}°, {row["lon_e7"]/1e7:.7f}°'
        self.gps.setText(f'TAU1201   {desc}    /    卫星 {row["satellites"]}    /    RX {row["rx_bytes"]} B'
                         f'    /    轨迹累计 {self.map.track.distance:.1f} m')
        def value(key,scale):
            return "—" if row.get(key) is None else f"{row[key]/scale:.2f}"
        self.info.setText(f'帧 {row.get("frame") or "—"}   GPS − 相机 {value("gps_delta_us",1000)} ms'
                          f'    地速 {value("speed_mm_s",1000)} m/s    航向 {value("heading_cdeg",100)}°'
                          f'    相对偏航 {value("yaw_cdeg",100)}°    电机 {row["motor_rpm"] if row["motor_rpm"] is not None else "—"} rpm')

    def review(self):
        name,_ = QFileDialog.getOpenFileName(self,"打开外场记录",str(self.root/"captures"),"日志 (*.csv)")
        if name:
            try:
                self.rows = load_run(Path(name))
                self.folder = Path(name).parent
                self.seek.setRange(0,len(self.rows)-1)
                self.seek.show()
                self.seek.setValue(len(self.rows)-1)
                self.seek_to(self.seek.value())
            except Exception as exc:
                self.status.setText(str(exc))

    def seek_to(self,index):
        self.map.track = Track()
        for row in self.rows[:index+1]:
            self.map.track.add(row)
        row = self.rows[index]
        self.describe(row)
        self.status.setText(f'回看    {index+1} / {len(self.rows)}    {row["received_utc"]}    {self.folder.name}')
        if row["image"]:
            self.read_png(self.folder/row["image"])
        else:
            self.cam.show_frame(None)
            self.measure()

    def refresh_points(self):
        self.listing.clear()
        for u,v,x,y in self.cam.points:
            self.listing.addItem(f"像素 ({u}, {v})       横向 {x:+.3f} m       前方 {y:.3f} m")
        self.listing.setCurrentRow(len(self.cam.points)-1)
        self.cam.ground = None
        self.cam.update()
        self.result.setText("至少添加 4 个不共线的点，建议左右各取 3 个以上距离。修改后须重新拟合。")

    def add_point(self):
        if not self.cam.selected:
            self.result.setText("请先在原图点击桶底中心或地面标记")
            return
        self.cam.points.append([*self.cam.selected,self.x.value(),self.y.value()])
        self.refresh_points()

    def remove(self):
        if self.listing.currentRow() >= 0:
            del self.cam.points[self.listing.currentRow()]
            self.refresh_points()

    def reload(self):
        try:
            points = json.loads(self.path.read_text(encoding="utf8"))["points"] if self.path.exists() else []
            ground = Ground(points) if points else None
            self.cam.points = points
            self.refresh_points()
            self.cam.ground = ground
            self.measure()
        except Exception as exc:
            self.result.setText("无法加载标定  "+str(exc))

    def fit(self):
        try:
            g = Ground(self.cam.points)
            self.path.parent.mkdir(parents=True,exist_ok=True)
            tmp = self.path.with_suffix(".tmp")
            tmp.write_text(json.dumps(dict(points=self.cam.points,matrix=g.matrix.tolist(),rms_m=g.rms)),encoding="utf8")
            tmp.replace(self.path)
            self.cam.ground = g
            self.cam.update()
            self.measure()
        except Exception as exc:
            self.result.setText(str(exc))

    def measure(self):
        g,pt = self.cam.ground,self.cam.selected
        text = f"已保存 {len(self.cam.points)} 点   拟合 RMS {g.rms:.3f} m" if g else "待拟合"
        if pt:
            text += f"    /    像素 {pt}"
            if g:
                xy = g.measure(*pt)
                text += f"    横向 {xy[0]:+.3f} m    前方 {xy[1]:.3f} m" if xy else "    超出标定范围"
        self.result.setText(text)
