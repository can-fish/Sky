"""Offline annotation, training, held-out validation and deployment."""
import base64
import csv
import hashlib
import json
from pathlib import Path
import sys

from PySide6.QtCore import Qt, QRect, Signal, QThread
from PySide6.QtGui import QImage, QPainter, QPen, QColor
from PySide6.QtWidgets import (QDialog, QVBoxLayout, QHBoxLayout, QLabel, QListWidget,
    QWidget, QPushButton, QFileDialog, QMessageBox, QComboBox, QProgressBar, QPlainTextEdit)
from cone import detect, valid, CASCADE
from training import train, validate
from cone_training_ids import CASCADE_TRAINING

# Resolve relative to the installed project, never the one-file unpack directory.
_app = Path(sys.executable if getattr(sys, "frozen", False) else __file__).resolve()
ROOT = (_app.parent / "sky_vision" if _app.parent.name.lower()=="tools"
        else next((p for p in _app.parents if p.name.lower()=="sky_vision"), _app.parent))


def digest(raw):
    return hashlib.sha256(raw).hexdigest()


class Canvas(QWidget):
    added = Signal(tuple)

    def __init__(self):
        super().__init__()
        self.setFixedSize(752,320)
        self.raw = self.start = self.drag = None
        self.boxes, self.pred = [], []
        self.setCursor(Qt.CrossCursor)

    def paintEvent(self, event):
        p = QPainter(self)
        p.fillRect(self.rect(),QColor("#09121c"))
        if self.raw is None:
            p.setPen(QColor("#bdd1e0"))
            p.drawText(self.rect(), Qt.AlignCenter, "导入照片或加入主窗口当前帧，拖动鼠标框选每只锥桶")
            return
        p.drawImage(self.rect(),QImage(self.raw,188,80,188,QImage.Format_Grayscale8))
        for boxes,color in [(self.pred,"#39fa86"),(self.boxes,"#ffb32c")]:
            p.setPen(QPen(QColor(color),2,Qt.DashLine if boxes is self.boxes else Qt.SolidLine))
            for x,y,w,h in boxes:
                p.drawRect(x*4+1,y*4+1,w*4-2,h*4-2)
        if self.drag:
            p.setPen(QColor("white"))
            p.drawRect(self.drag)

    def mousePressEvent(self,e):
        if self.raw and e.button()==Qt.LeftButton:
            self.start=e.position().toPoint()
            self.drag=None

    def mouseMoveEvent(self,e):
        if self.start is not None:
            self.drag=QRect(self.start,e.position().toPoint()).normalized().intersected(self.rect())
            self.update()

    def mouseReleaseEvent(self,e):
        self.mouseMoveEvent(e)
        if self.drag:
            r=self.drag
            x,y=r.x()//4,r.y()//4
            w,h=r.right()//4+1-x,r.bottom()//4+1-y
            if w>=3 and h>=4:
                self.added.emit((x,y,w,h))
        self.start=self.drag=None
        self.update()


class Fit(QThread):
    progress=Signal(int)
    result=Signal(object)
    failed=Signal(str)

    def __init__(self, samples, model):
        super().__init__()
        self.samples,self.model=samples,model

    def run(self):
        try:
            if self.model is None:
                self.result.emit(train(self.samples,self.progress.emit))
            else:
                self.result.emit(validate(self.samples,self.model,self.progress.emit))
        except Exception as exc:
            self.failed.emit(str(exc))


class Studio(QDialog):
    def __init__(self,host,reader):
        super().__init__(host)
        self.host,self.reader=host,reader
        self.setWindowTitle("Sky Vision   /   锥桶训练中心")
        self.setWindowModality(Qt.WindowModal)
        self.path=(ROOT/"datasets")/"cones-v1.json"
        self.data=[]
        self.model=self.task=None
        self.used=set()
        self.rows=[]
        self.actions=[]
        layout=QVBoxLayout(self)
        layout.setSpacing(10)

        def button(line,title,fn):
            b=QPushButton(title)
            b.clicked.connect(fn)
            line.addWidget(b)
            self.actions.append(b)
            return b

        top=QHBoxLayout()
        layout.addLayout(top)
        title=QLabel("锥桶训练中心")
        title.setObjectName("title")
        top.addWidget(title)
        top.addStretch()
        button(top,"载入锥桶模型",self.load_cascade)
        button(top,"导入照片",self.import_files)
        self.add_current=button(top,"加入当前帧",lambda:self.add([("当前帧",host.raw)]))
        self.add_current.setEnabled(not host.is_preview)
        button(top,"删除样本",self.remove)
        self.summary=QLabel()
        layout.addWidget(self.summary)
        body=QHBoxLayout()
        layout.addLayout(body)
        self.items=QListWidget()
        self.items.setFixedSize(230,320)
        self.items.setStyleSheet("QListWidget{border:1px solid #395166} QListWidget::item{padding:6px} QListWidget::item:selected{background:#235564}")
        self.items.currentRowChanged.connect(self.select)
        body.addWidget(self.items)
        self.canvas=Canvas()
        self.canvas.added.connect(self.mark)
        body.addWidget(self.canvas)
        edit=QHBoxLayout()
        layout.addLayout(edit)
        self.split=QComboBox()
        self.split.addItems(["训练集","验证集"])
        self.split.activated.connect(self.set_split)
        edit.addWidget(self.split)
        button(edit,"撤销末框",self.undo)
        button(edit,"标为无锥桶",self.negative)
        button(edit,"下一张",self.next)
        edit.addStretch()
        edit.addWidget(QLabel("橙色虚线为人工标注   ·   绿色实线为检测结果"))
        actions=QHBoxLayout()
        layout.addLayout(actions)
        button(actions,"自动训练",lambda:self.run(False)).setObjectName("primary")
        button(actions,"批量验证",lambda:self.run(True))
        button(actions,"导出 CSV",self.export)
        actions.addStretch()
        button(actions,"发送本图",self.send_frame)
        button(actions,"下发参数",lambda:self.deploy(10)).setObjectName("primary")
        button(actions,"写入主控",lambda:self.deploy(11))
        button(actions,"关闭识别",lambda:self.deploy(0))
        self.bar=QProgressBar()
        self.bar.setRange(0,100)
        self.bar.setValue(0)
        layout.addWidget(self.bar)
        self.report=QPlainTextEdit()
        self.report.setReadOnly(True)
        self.report.setFixedHeight(108)
        layout.addWidget(self.report)
        self.feedback=QLabel()
        self.feedback.setWordWrap(True)
        layout.addWidget(self.feedback)
        self.report.setPlainText("每张图片框全所有锥桶，空场景点「标为无锥桶」。未标注图不参与训练或验证。\n请把独立拍摄的照片分到验证集。训练成功后点「下发参数」试用，确认效果后再点「写入主控」。")
        self.feedback.setText(f"自动保存到 {self.path}")
        if self.path.exists():
            try:
                obj=json.loads(self.path.read_text(encoding="utf8"))
                model=bytes(obj["model"])
                if model and not valid(model):
                    raise ValueError("模型参数无效")
                data=[]
                for name,encoded,split,boxes in obj["images"]:
                    raw=base64.b64decode(encoded,validate=True)
                    if len(raw)!=15040 or split not in (0,1):
                        raise ValueError("样本无效")
                    data.append([name,raw,split,boxes])
                self.data=data
                self.model=model or None
                self.used=set(obj["used"])
            except Exception as exc:
                self.path=self.path.with_suffix(".recovery.json")
                self.feedback.setText(f"原项目读取失败，已改用恢复文件。{exc}")
        self.rebuild(0)

    def load_cascade(self):
        if self.task:
            return
        self.model=CASCADE
        self.used=set(CASCADE_TRAINING)
        self.save()
        self.rebuild(max(0,self.items.currentRow()))
        self.feedback.setText("已选用实验模型。先在独立图片上验证，再下发给已更新的 TC377。")

    def save(self):
        try:
            self.path.parent.mkdir(parents=True,exist_ok=True)
            tmp=self.path.with_suffix(".tmp")
            images=[[n,base64.b64encode(r).decode(),s,b] for n,r,s,b in self.data]
            tmp.write_text(json.dumps(dict(model=list(self.model or []),used=list(self.used),images=images)),encoding="utf8")
            tmp.replace(self.path)
        except OSError as exc:
            self.feedback.setText(f"保存失败 · {exc}")

    def rebuild(self,index):
        self.items.blockSignals(True)
        self.items.clear()
        for n,r,s,b in self.data:
            mark="待标" if b is None else f"{len(b)} 框" if b else "负样本"
            self.items.addItem(f"{'验' if s else '训'}  {mark}  ·  {n}")
        index=min(index,len(self.data)-1)
        self.items.setCurrentRow(index)
        self.items.blockSignals(False)
        self.select(index)
        counts=[sum(s==i and b is not None for _,_,s,b in self.data) for i in (0,1)]
        model="尚未训练"
        if self.model:
            _,d,t,l,h,a,b,k=self.model
            model=f"{'暗' if d else '亮'}目标   阈值 {t}   高 {l}–{h} px   宽高比 {a}–{b}%   下上比 ≥ {k}%"
            if d==2:
                model=f"锥桶实验模型   分数门限 {t}   高 {l}–{h} px"
        self.summary.setText(f"共 {len(self.data)} 张    训练 {counts[0]}    验证 {counts[1]}    待标 {len(self.data)-sum(counts)}       |       {model}")

    def select(self,index):
        self.canvas.start=self.canvas.drag=None
        self.canvas.raw=None
        if index>=0:
            _,raw,split,boxes=self.data[index]
            self.split.setCurrentIndex(split)
            self.canvas.raw=raw
            self.canvas.boxes=boxes or []
            self.canvas.pred=detect(raw,self.model) if self.model else []
        self.canvas.update()

    def changed(self,index):
        self.rows=[]
        self.rebuild(index)
        self.save()

    def add(self,pairs):
        known={digest(r) for _,r,_,_ in self.data}
        start=len(self.data)
        skipped=0
        for name,raw in pairs:
            if digest(raw) in known:
                skipped+=1
                continue
            known.add(digest(raw))
            self.data.append([name,raw,0,None])
        self.changed(start)
        self.feedback.setText(f"新增 {len(self.data)-start} 张，跳过 {skipped} 张重复图。每个框至少 3 × 4 像素。")

    def import_files(self):
        paths,_=QFileDialog.getOpenFileNames(self,"选择训练和验证照片","","图片 (*.png *.bmp *.jpg *.jpeg *.pgm *.webp)")
        if not paths:
            return
        pairs=[]
        for path in paths:
            try:
                pairs.append((Path(path).name,self.reader(path)))
            except Exception:
                continue
        self.add(pairs)
        if len(paths)>len(pairs):
            self.feedback.setText(self.feedback.text()+f" 读取失败 {len(paths)-len(pairs)} 张。")

    def next(self):
        if self.data:
            self.items.setCurrentRow((self.items.currentRow()+1)%len(self.data))

    def remove(self):
        i=self.items.currentRow()
        if i>=0 and QMessageBox.question(self,"删除样本","从训练中心移除此图片和标注？原始文件会保留。")==QMessageBox.Yes:
            self.data.pop(i)
            self.changed(i)

    def set_split(self,s):
        i=self.items.currentRow()
        if i>=0:
            self.data[i][2]=s
            self.changed(i)

    def mark(self,box):
        i=self.items.currentRow()
        if i>=0:
            self.data[i][3]=(self.data[i][3] or [])+[box]
            self.changed(i)

    def undo(self):
        i=self.items.currentRow()
        if i>=0:
            self.data[i][3]=(self.data[i][3] or [])[:-1] or None
            self.changed(i)

    def negative(self):
        i=self.items.currentRow()
        if i>=0:
            if self.data[i][3] and QMessageBox.question(self,"负样本","清除本张图已有的框并标为无锥桶？")!=QMessageBox.Yes:
                return
            self.data[i][3]=[]
            self.changed(i)

    def run(self,testing):
        samples=[(n,r,b) for n,r,s,b in self.data if s==testing and b is not None]
        if not samples or (testing and not self.model):
            self.feedback.setText("请先训练并标注独立验证集。" if testing else "请先导入训练图并框选锥桶。")
            return
        if testing and any(digest(r) in self.used for _,r,_ in samples):
            self.feedback.setText("验证集含有参与本次训练的图片。请重新训练或替换验证图。")
            return
        self.rows=[]
        self.bar.setValue(0)
        self.feedback.setText("正在批量验证…" if testing else "正在搜索锥桶轮廓与灰度参数…")
        for widget in [*self.actions,self.canvas,self.split]:
            widget.setEnabled(False)
        self.task=Fit(samples,self.model if testing else None)
        self.task.progress.connect(self.bar.setValue)
        self.task.failed.connect(self.feedback.setText)
        self.task.result.connect(self.result)
        self.task.finished.connect(self.fit_finished)
        self.task.start()

    def result(self,pair):
        if self.task.model is None:
            self.model,report=pair
            self.used={digest(r) for _,r,_ in self.task.samples}
            self.rebuild(self.items.currentRow())
            self.save()
        else:
            report,self.rows=pair
        self.report.setPlainText(report)
        self.feedback.setText("完成。选择左侧图片可对照标注框与预测框。")
        self.bar.setValue(100)

    def fit_finished(self):
        self.task.deleteLater()
        self.task=None
        for widget in [*self.actions,self.canvas,self.split]:
            widget.setEnabled(True)

    def export(self):
        if not self.rows:
            self.feedback.setText("请先进行批量验证。")
            return
        path,_=QFileDialog.getSaveFileName(self,"导出逐图验证结果",str(self.path.with_name("cones.csv")),"CSV (*.csv)")
        if path:
            try:
                with open(path,"w",newline="",encoding="utf-8-sig") as f:
                    csv.writer(f).writerows(self.rows)
                self.feedback.setText("已保存 "+path)
            except OSError as exc:
                self.feedback.setText(str(exc))

    def ready(self):
        h=self.host
        if not (h.worker and h.state and h.state.allowed and not h.busy and not h.stream.isChecked()):
            self.feedback.setText("请在主窗口连接待机主控，停留在相机或视觉页，并停止连续采集。")
            return False
        return True

    def send_frame(self):
        if self.canvas.raw and self.ready():
            self.host.show_raw(self.canvas.raw,"训练中心")
            self.feedback.setText("正在发送图片…")
            self.host.submit("send",self.canvas.raw)

    def deploy(self,op):
        if not self.model:
            self.feedback.setText("尚无可下发的训练参数。")
            return
        if not self.ready():
            return
        if op==11 and QMessageBox.question(self,"写入识别参数","请先下发试用。将当前锥桶参数保存到主控，和视觉调参共享 256 条记录，确认写入？")!=QMessageBox.Yes:
            return
        self.feedback.setText("正在与主控核对参数…")
        self.host.submit(op or 10,self.model if op else bytes([0])+self.model[1:])

    def reject(self):
        if self.task is None:
            super().reject()
