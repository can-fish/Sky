"""Windows visual tuning console."""
import sys
import time
from pathlib import Path
from queue import Queue, Empty

import serial
from serial.tools import list_ports
from PIL import Image, ImageDraw, ImageOps
from PySide6.QtCore import Qt, QThread, Signal, QTimer
from PySide6.QtGui import QImage, QPixmap
from PySide6.QtWidgets import (
    QApplication, QFrame, QWidget, QVBoxLayout, QHBoxLayout, QLabel, QComboBox,
    QPushButton, QSlider, QSpinBox, QFileDialog, QProgressBar, QMessageBox
)
from studio import Studio, ROOT
from field_ui import FieldDialog
from survey import Survey
from cone import CASCADE, detect
from collections import deque
from link import W, H, Device, DEFAULT, SET, SAVE, CLEAR, DEFAULTS, Rejected, adjusted


def test_card():
    im = Image.new("L", (W, H), 24)
    pen = ImageDraw.Draw(im)
    for x in range(W):
        pen.line((x, 63, x, 79), fill=x*255//(W-1))
    for x, size, white in [(29, 22, 252), (91, 17, 183), (147, 11, 115)]:
        pen.polygon([(x-2, 54-2*size), (x+2, 54-2*size), (x+size, 53), (x-size, 53)], white)
        pen.rectangle((x-size-3, 54, x+size+3, 57), white)
        pen.rectangle((x-size, 53-size, x+size, 55-size), 24)
    pen.rectangle((0, 0, 6, 6), 255)
    return im.tobytes()


def read_image(name):
    with Image.open(name) as im:
        return ImageOps.pad(ImageOps.exif_transpose(im).convert("L"), (W, H),
                            method=Image.Resampling.LANCZOS, color=0).tobytes()


class Worker(QThread):
    sampled = Signal(object, object, object)
    mapped = Signal(object)
    failed = Signal(object, str)
    status = Signal(object)
    message = Signal(str)
    frame = Signal(bytes)
    stats = Signal(str)
    progress = Signal(int)
    done = Signal()
    stop_live = Signal()

    def __init__(self, port, baud):
        super().__init__()
        self.port, self.baud = port, baud
        self.jobs = Queue()
        self.live = False
        self.record = None
        self.preview = (1,128)
        self.latest = deque(maxlen=1)

    def step(self, part):
        if self.isInterruptionRequested():
            raise InterruptedError()
        self.progress.emit(part)

    def run(self):
        try:
            with serial.Serial(self.port, self.baud, timeout=.015, write_timeout=.6) as port:
                dev = Device(port)
                self.status.emit(dev.info())
                self.message.emit("已连接，可发送测试图。按主板 S4 进入视觉调参。")
                last_info = start = time.monotonic()
                count = total = errors = drops = 0
                previous = None
                active, due, misses = None, 0, 0
                while not self.isInterruptionRequested():
                    session = self.record
                    if session is not active:
                        active, due, misses = session, 0, 0
                    if session and time.monotonic() >= due:
                        due = time.monotonic() + session.interval
                        try:
                            row, raw = dev.field(session.images)
                            misses = 0
                            self.sampled.emit(session, row, raw)
                        except (Rejected, ValueError, TimeoutError) as exc:
                            if isinstance(exc, Rejected) and exc.code in (4,5) and misses < 3:
                                misses += 1
                                due = time.monotonic() + .15
                                continue
                            if isinstance(exc, Rejected) and exc.code == 1:
                                self.failed.emit(session, "请更新 TC377 外场采集固件")
                            else:
                                self.failed.emit(session, str(exc))
                        if time.monotonic()-last_info >= .5:
                            self.status.emit(dev.info())
                            last_info = time.monotonic()
                        continue
                    if not self.live:
                        start = time.monotonic()
                        count = total = errors = 0
                        previous = None
                    try:
                        delay = min(.1,max(0,due-time.monotonic())) if session else .1
                        job, data = self.jobs.get(timeout=0 if self.live else delay)
                    except Empty:
                        job, data = ("preview" if self.live else "poll"), None
                    try:
                        if job == "preview":
                            mode, threshold = self.preview
                            try:
                                seq, drops, pixels = dev.frame(mode,threshold)
                            except Rejected as exc:
                                if exc.code not in (4,5):
                                    raise
                                self.message.emit("等待新的相机帧")
                                time.sleep(.04)
                            except (ValueError,TimeoutError) as exc:
                                errors += 1
                                if errors >= 3:
                                    raise
                                self.message.emit(str(exc))
                                self.status.emit(dev.info())
                            else:
                                errors = 0
                                total += len(pixels)+17
                                if seq != previous:
                                    self.latest.append((mode,pixels))
                                    count += 1
                                    previous = seq
                            elapsed = time.monotonic()-start
                            if elapsed >= 1:
                                self.stats.emit(f"{count/elapsed:.1f} FPS    {total/elapsed/1024:.1f} KiB/s    相机丢帧 {drops}")
                                start = time.monotonic()
                                count = total = 0
                        elif job == "send":
                            number = dev.upload(data, self.step)
                            self.message.emit(f"回放 #{number}  ·  主控已完成 LCD 刷新")
                        elif job == "capture":
                            self.frame.emit(dev.frame(0)[2])
                            self.step(32)
                            self.message.emit("已接收摄像头原始灰度帧")
                        elif job in (10,11):
                            try:
                                if job==10:
                                    dev.call(10,data)
                                if dev.call(9)!=data:
                                    raise ValueError("主控参数不同，请先重新下发")
                                if job==11:
                                    dev.call(11,data)
                                self.message.emit("锥桶参数已写入主控" if job==11 else
                                                  "下发并回读一致，识别已开启" if data[0] else "本次运行已关闭识别")
                            except Rejected as err:
                                if err.code!=1:
                                    raise
                                self.message.emit("主控未支持此参数，请确认烧录 P6–P7 配套固件")
                        elif job in (15,16):
                            try:
                                self.mapped.emit(dev.call(job,data))
                            except Rejected as err:
                                if job==16 and not data and err.code==1:
                                    self.mapped.emit(dev.call(15))
                                else:
                                    self.mapped.emit("\u5730\u56fe\u64cd\u4f5c\u88ab\u62d2\u7edd\uff0c\u8bf7\u5237\u65b0\u5e76\u786e\u8ba4\u8f66\u8f86\u5904\u4e8e\u5f85\u673a\u3002")
                        elif job != "poll":
                            dev.call(job, data)
                            self.message.emit({SAVE:"已写入主控", SET:"参数已应用", CLEAR:"已切回摄像头",
                                               DEFAULTS:"已恢复默认参数，尚未保存"}[job])
                    except (Rejected, ValueError, TimeoutError) as exc:
                        if job == 15:
                            self.mapped.emit("地图读取或操作失败，请检查主控版本及待机状态  /  "+str(exc))
                        self.live = False
                        self.stop_live.emit()
                        self.message.emit("请烧录支持整帧传输的 TC377 程序" if isinstance(exc,Rejected) and exc.code==1 and job in ("capture","preview") else str(exc))
                    if job not in ("preview","poll") or time.monotonic()-last_info >= .4:
                        self.status.emit(dev.info())
                        last_info = time.monotonic()
                    if job not in ("poll","preview"):
                        self.done.emit()
        except InterruptedError:
            pass
        except Exception as exc:
            self.message.emit(f"连接已断开  ·  {exc}")


STYLE = """
QWidget {background:#101923;color:#edf3fa;font:10pt 'Microsoft YaHei UI'}
QFrame#card {background:#192635;border:1px solid #2a3b4e;border-radius:12px}
QLabel {background:transparent}
QLabel#title {font: bold 18pt 'Microsoft YaHei UI';color:#61e5cb}
QLabel#sub {color:#a8bfd3}
QLabel#section {font:bold 11pt 'Microsoft YaHei UI'}
QPushButton,QComboBox,QSpinBox {border:1px solid #405367;background:#233549;
 border-radius:6px;padding:7px 12px;min-height:20px}
QPushButton:hover {border-color:#6adecd;background:#30465c}
QPushButton#primary,QPushButton:checked {background:#51dac1;color:#0c2529;font-weight:bold}
QPushButton:disabled,QPushButton#primary:disabled {color:#8297ac;background:#223344;border-color:#324258}
QSlider::groove:horizontal {background:#30475b;height:5px;border-radius:2px}
QSlider::sub-page:horizontal {background:#55d5be}
QSlider::handle:horizontal {width:15px;margin:-5px 0;background:#e3fff9;border-radius:7px}
QProgressBar {border:none;background:#2b4258;max-height:4px}
QProgressBar::chunk {background:#57dfc2}
"""


def row(layout):
    box = QHBoxLayout()
    box.setSpacing(10)
    layout.addLayout(box)
    return box


def card(layout):
    frame = QFrame()
    frame.setObjectName("card")
    layout.addWidget(frame, 1)
    box = QVBoxLayout(frame)
    box.setContentsMargins(16, 14, 16, 14)
    box.setSpacing(10)
    return box


def label(layout, text, name="sub"):
    item = QLabel(text)
    item.setObjectName(name)
    layout.addWidget(item)
    return item


def button(layout, text, func, primary=False):
    b = QPushButton(text)
    if primary:
        b.setObjectName("primary")
    b.clicked.connect(func)
    layout.addWidget(b)
    return b


class Window(QWidget):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("凌空  ·  Sky Vision")
        self.setStyleSheet(STYLE)
        self.resize(1120, 650)
        self.worker = self.state = None
        self.busy = self.syncing = False
        self.pending = {}
        self.files = []
        self.current = 0
        self.raw = test_card()
        self.is_preview = False
        self.timer = QTimer(self, singleShot=True, interval=160)
        self.timer.timeout.connect(self.flush)
        main = QVBoxLayout(self)
        main.setContentsMargins(24, 20, 24, 20)
        main.setSpacing(14)
        top = row(main)
        label(top, "凌空   Sky Vision", "title")
        self.studio=None
        self.field = None
        self.survey = Survey(self, ROOT)
        self.map_btn = button(top,"GPS 地图",self.open_map)
        self.outdoor = button(top,"外场采集与标定",self.open_field)
        button(top,"锥桶训练中心",self.open_studio)
        top.addStretch()
        self.port = QComboBox()
        self.port.setMinimumWidth(135)
        top.addWidget(self.port)
        self.refresh = button(top, "刷新", self.ports)
        self.baud = QComboBox()
        self.baud.addItems(["115200", "230400", "460800", "921600"])
        self.baud.setCurrentText("921600")
        top.addWidget(self.baud)
        self.connect_btn = button(top, "连接主控", self.connect_device, True)
        self.status = label(main, "离线预览    /    选择串口后连接主控，或直接导入本地图片")
        toolbar = row(main)
        label(toolbar, "连续采集")
        self.transport = QComboBox()
        self.transport.addItems(["原图 188×80", "高速预览 94×40", "二值图 188×80"])
        self.transport.setCurrentIndex(1)
        toolbar.addWidget(self.transport)
        self.cones=QPushButton("锥桶识别 · 实验")
        self.cones.setCheckable(True)
        self.cones.setChecked(True)
        self.cones.toggled.connect(self.paint_views)
        toolbar.addWidget(self.cones)
        toolbar.addStretch()
        self.rate = label(toolbar,"— FPS    — KiB/s    相机丢帧 —")
        self.render_timer = QTimer(self,interval=16)
        self.render_timer.timeout.connect(self.paint_latest)
        self.render_timer.start()
        panels = row(main)
        self.views = []
        for title in ("输入图像", "处理预览"):
            box = card(panels)
            head = row(box)
            label(head, title, "section")
            head.addStretch()
            tag = label(head, "内置测试图" if not self.views else "本地计算  ·  188 × 80")
            if not self.views:
                self.source = tag
            else:
                self.output_tag=tag
            image = QLabel()
            image.setAlignment(Qt.AlignCenter)
            image.setMinimumSize(376, 160)
            image.setStyleSheet("background:#0b1119")
            image.setScaledContents(False)
            box.addWidget(image, 1)
            self.views.append(image)
        acts = row(main)
        self.open_btn = button(acts, "导入图片", self.open_image)
        self.next_btn = button(acts, "下一张", self.next_image)
        self.demo = button(acts, "测试图", lambda: self.show_raw(test_card(), "内置测试图"))
        self.save_png = button(acts, "保存原图", self.save_image)
        self.send = button(acts, "发送到 LCD", lambda: self.submit("send", self.raw), True)
        acts.addStretch()
        self.clear = button(acts, "退出回放", lambda: self.submit(CLEAR))
        self.capture = button(acts, "采集一帧", lambda: self.submit("capture"))
        self.stream = QPushButton("连续采集")
        acts.addWidget(self.stream)
        self.stream.toggled.connect(self.toggle)
        self.stream.setCheckable(True)
        tune = card(main)
        head = row(tune)
        label(head, "视觉参数", "section")
        self.where = label(head, "离线试调")
        head.addStretch()
        self.reset = button(head, "恢复默认", self.reset_params)
        self.save = button(head, "保存到主控", self.persist)
        tune.addStretch()
        strip = row(tune)
        label(strip, "模式")
        self.mode = QComboBox()
        self.mode.addItems(["原图", "灰度调整", "二值化"])
        self.mode.currentIndexChanged.connect(lambda n: self.edited(0, n))
        strip.addWidget(self.mode)
        self.spins = []
        self.bars = []
        for i, (name, lo, hi) in enumerate([("亮度",-100,100),("对比度 %",0,200),("阈值",0,255)],1):
            label(strip, name)
            bar = QSlider(Qt.Horizontal)
            self.bars.append(bar)
            spin = QSpinBox()
            for control in (bar, spin):
                control.setRange(lo, hi)
                strip.addWidget(control)
            bar.valueChanged.connect(spin.setValue)
            spin.valueChanged.connect(bar.setValue)
            spin.valueChanged.connect(lambda n, k=i: self.edited(k,n+100 if k==1 else n))
            self.spins.append(spin)
        tune.addStretch()
        label(tune, "相机页显示原图，S4 进入视觉页查看处理效果。原图模式不应用亮度和对比度，阈值仅用于二值化。")
        self.progress = QProgressBar()
        self.progress.setRange(0,32)
        self.progress.setTextVisible(False)
        main.addWidget(self.progress)
        self.note = label(main, "无需摄像头即可测试发送。左上角白点可用于核对图像方向。")
        self.ports()
        self.params(DEFAULT)
        self.controls()

    def open_map(self):
        self.survey.show()
        self.survey.resume()
        self.survey.raise_()

    def open_field(self):
        if self.field is None:
            self.field = FieldDialog(self, ROOT)
        self.field.controls()
        self.field.show()
        self.field.raise_()

    def open_studio(self):
        if self.studio is None:
            self.studio=Studio(self,read_image)
        self.studio.show()
        self.studio.raise_()

    def relay(self,text):
        self.note.setText(text)
        if self.studio and self.studio.isVisible():
            self.studio.feedback.setText(text)

    def ports(self):
        previous = self.port.currentText()
        self.port.clear()
        self.port.addItems(sorted(p.device for p in list_ports.comports()))
        self.port.setPlaceholderText("选择串口")
        if self.port.count():
            self.port.setCurrentIndex(max(0,self.port.findText(previous)))

    def values(self):
        a, b, c = (s.value() for s in self.spins)
        return self.mode.currentIndex(), a+100, b, c

    def params(self, p):
        self.syncing = True
        self.mode.setCurrentIndex(p[0])
        for spin, value in zip(self.spins, (p[1]-100,p[2],p[3])):
            spin.setValue(value)
        self.syncing = False
        self.preview_settings()
        self.paint_views()

    def edited(self, i, value):
        if self.syncing:
            return
        self.preview_settings()
        self.paint_views()
        if self.state and self.state.allowed:
            self.pending[i] = value
            self.timer.start()
            self.save.setEnabled(False)

    def flush(self):
        if not self.worker:
            return
        if self.busy or any(x.isSliderDown() for x in self.bars):
            self.timer.start()
            return
        if self.pending:
            i = next(iter(self.pending))
            self.submit(SET, bytes([i,self.pending.pop(i)]))

    def paint_views(self):
        processed = adjusted(self.raw, self.values())
        if self.cones.isChecked() and not getattr(self,"binary_preview",False):
            boxes=detect(self.raw,CASCADE)
            self.output_tag.setText(f"本地识别 · {len(boxes)} 个候选")
            im=Image.frombytes("L",(W,H),processed).convert("RGB")
            pen=ImageDraw.Draw(im)
            for x,y,w,h in boxes:
                pen.rectangle((x,y,x+w-1,y+h-1),outline=(54,255,120))
            buf=im.tobytes()
            img=QImage(buf,W,H,W*3,QImage.Format_RGB888)
            self.views[1].setPixmap(QPixmap.fromImage(img).scaled(432,184,Qt.KeepAspectRatio))
            views=[(self.views[0],self.raw)]
        else:
            self.output_tag.setText("本地计算 · 188 × 80")
            views=zip(self.views,(self.raw,processed))
        for view, raw in views:
            img = QImage(raw,W,H,W,QImage.Format_Grayscale8)
            view.setPixmap(QPixmap.fromImage(img).scaled(432,184,Qt.KeepAspectRatio))

    def preview_settings(self):
        if self.worker:
            self.worker.preview = (self.transport.currentIndex(),self.spins[2].value())

    def paint_latest(self):
        if not self.worker or not self.stream.isChecked() or not self.worker.latest:
            return
        mode, data = self.worker.latest.pop()
        if mode == 1:
            data = Image.frombytes("L",(94,40),data).resize((W,H),Image.Resampling.NEAREST).tobytes()
        elif mode == 2:
            data = Image.frombytes("1",(W*H,1),data).convert("L").tobytes()
        self.show_raw(data, ("相机原图","高速预览 · 94×40","二值预览 · 188×80")[mode], mode != 0)

    def show_raw(self, raw, source="车载摄像头", preview=False):
        self.binary_preview = preview and self.transport.currentIndex()==2
        self.is_preview = preview
        self.save_png.setEnabled(not preview)
        if self.studio:
            self.studio.add_current.setEnabled(not preview)
        self.raw = raw
        self.source.setText(source)
        self.paint_views()

    def open_image(self):
        paths, _ = QFileDialog.getOpenFileNames(self,"导入图片（可多选）","","图片 (*.png *.jpg *.jpeg *.bmp *.pgm *.webp)")
        if paths:
            self.files = paths
            self.current = -1
            self.next_image()
            self.controls()

    def next_image(self):
        self.current = (self.current+1) % len(self.files)
        path = self.files[self.current]
        try:
            self.show_raw(read_image(path),f"{self.current+1}/{len(self.files)}  {Path(path).name[:21]}")
        except Exception as exc:
            QMessageBox.warning(self,"无法读取图片",str(exc))

    def save_image(self):
        if self.is_preview:
            return
        try:
            folder = ROOT / "captures"
            folder.mkdir(parents=True,exist_ok=True)
            name = folder / (time.strftime("Sky_%Y%m%d_%H%M%S_")+str(time.time_ns()%1000000000)+".png")
            Image.frombytes("L",(W,H),self.raw).save(name,format="PNG")
            self.note.setText("已保存  "+str(name))
        except OSError as exc:
            QMessageBox.warning(self,"保存失败",str(exc))

    def connect_device(self):
        if self.worker:
            self.pending.clear()
            self.timer.stop()
            self.worker.requestInterruption()
            self.connect_btn.setEnabled(False)
            self.note.setText("正在断开串口…")
            return
        if not self.port.currentText():
            self.note.setText("请先选择串口")
            return
        self.worker = w = Worker(self.port.currentText(),int(self.baud.currentText()))
        w.sampled.connect(self.sampled)
        w.mapped.connect(self.survey.receive)
        w.failed.connect(self.field_failed)
        w.stats.connect(self.rate.setText)
        w.status.connect(self.update_state)
        w.message.connect(self.relay)
        w.frame.connect(self.show_raw)
        w.progress.connect(self.progress.setValue)
        w.done.connect(self.completed)
        w.stop_live.connect(lambda: self.stream.setChecked(False))
        w.finished.connect(self.disconnected)
        self.note.setText("正在读取主控参数…")
        self.controls()
        w.start()

    def sampled(self, session, row, raw):
        if self.field:
            self.field.received(session,row,raw)

    def field_failed(self,session,message):
        if self.field and self.field.session is session:
            self.field.stop(message)

    def disconnected(self):
        self.worker.deleteLater()
        self.worker = self.state = None
        if self.field:
            self.field.stop("串口断开")
        self.pending.clear()
        self.timer.stop()
        self.stream.setChecked(False)
        self.busy = False
        self.status.setText("离线预览")
        self.where.setText("离线试调")
        if not self.connect_btn.isEnabled():
            self.note.setText("已断开连接")
        self.connect_btn.setEnabled(True)
        self.controls()

    def completed(self):
        self.busy = False
        if self.pending:
            self.flush()
        elif self.state:
            self.params(self.state.params)
        self.controls()

    def controls(self):
        online = self.worker is not None
        for item in (self.port,self.refresh,self.baud):
            item.setEnabled(not online)
        self.connect_btn.setText("断开连接" if online else "连接主控")
        ready = bool(self.state and self.state.allowed and not self.busy)
        live = self.stream.isChecked()
        for item in (self.open_btn,self.demo):
            item.setEnabled(not live and not self.busy)
        self.next_btn.setEnabled(len(self.files)>1 and not live and not self.busy)
        self.transport.setEnabled(not live)
        self.send.setEnabled(ready and not live and not self.is_preview)
        self.clear.setEnabled(bool(ready and self.state.replay))
        self.stream.setEnabled(bool(live or (ready and not self.state.replay)))
        self.capture.setEnabled(bool(ready and not live and not self.state.replay))
        self.outdoor.setEnabled(not live and not self.busy)
        self.map_btn.setEnabled(not live and not self.busy)
        if self.field:
            self.field.controls()
        self.save.setEnabled(ready and not self.pending and not live and self.state.saved!=1)
        for item in (self.reset,self.mode,*self.spins):
            item.setEnabled(not online or ready)
        for slider in self.bars:
            slider.setEnabled(not online or ready)

    def update_state(self, s):
        self.state = s
        page = {1:"相机预览",5:"视觉调参",8:"GPS 地图"}.get(s.page,"其他页面")
        src = f"电脑回放 #{s.replay}" if s.replay else "相机输入"
        self.status.setText(f"●  已连接    /    TC377    /    {page}    /    {src}    /    "+
                            ("可调参" if s.allowed else "已锁定，请回到待机相机页"))
        self.where.setText(["主控 RAM · 未保存","主控已保存","保存失败"][s.saved])
        if not self.pending and not self.busy and not any(x.isSliderDown() for x in self.bars):
            self.params(s.params)
        self.controls()

    def submit(self, job, data=b""):
        if self.worker and not self.busy:
            if job != SET:
                self.timer.stop()
            self.busy = True
            self.progress.setValue(0)
            self.worker.jobs.put((job,data))
            self.controls()

    def toggle(self, enabled):
        if self.worker:
            self.preview_settings()
            self.worker.latest.clear()
            self.worker.live = enabled
            if enabled:
                self.note.setText("预览不自动保存。暂停后点「采集一帧」获取可保存、可训练的原图。")
        if not enabled:
            self.rate.setText("— FPS    — KiB/s    相机丢帧 —")
        self.controls()

    def reset_params(self):
        if self.worker:
            self.pending.clear()
            self.submit(DEFAULTS)
        else:
            self.params(DEFAULT)

    def persist(self):
        snapshot = bytes(self.values())
        if QMessageBox.question(self,"保存到主控","将当前参数写入主控，重启后保留。最多写入 256 条不同记录，确认保存？") == QMessageBox.Yes:
            self.submit(SAVE,snapshot)

    def closeEvent(self, event):
        if self.studio and self.studio.task:
            event.ignore()
            return
        if self.worker:
            self.worker.requestInterruption()
            if not self.worker.wait(3000):
                event.ignore()
                return
        event.accept()


if __name__ == "__main__":
    app = QApplication(sys.argv)
    window = Window()
    if "--self-test" in sys.argv:
        window.open_map()
        app.processEvents()
        window.survey.close()
        window.open_field()
        from field import Ground
        if abs(Ground([[10,10,-1,3],[90,10,1,3],[10,70,-1,1],[90,70,1,1]]).measure(50,40)[1]-2)>1e-6:
            sys.exit(4)
        window.field.close()
        window.open_studio()
        app.processEvents()
        if getattr(sys, "frozen", False) and Path(sys.executable).parent.name.lower()=="tools":
            if ROOT != Path(sys.executable).resolve().parent/"sky_vision" or not ROOT.is_dir():
                sys.exit(3)
        if window.studio.path != ROOT/"datasets"/"cones-v1.json" or window.baud.currentText()!="921600":
            sys.exit(1)
        if window.studio.path.exists() and not window.studio.data:
            sys.exit(2)
        window.studio.close()
        window.close()
        sys.exit(0)
    window.show()
    sys.exit(app.exec())
