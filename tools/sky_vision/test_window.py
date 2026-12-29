"""Exercise the real Qt worker, serial transport and C firmware without a COM device."""
import time
from unittest.mock import patch, MagicMock
from PySide6.QtWidgets import QApplication
from PySide6.QtTest import QTest
from sky_vision import Window
from PySide6.QtCore import Qt, QPoint
from ctypes import c_uint16
from pathlib import Path
from tempfile import TemporaryDirectory
from test_link import SerialMock, board, screen, adjusted

app = QApplication([])
window = Window()
window.show()


def wait(condition):
    end = time.monotonic()+5
    while not condition():
        app.processEvents()
        time.sleep(.01)
        assert time.monotonic() < end, window.note.text()


with patch("sky_vision.serial.Serial",return_value=MagicMock(__enter__=lambda self: SerialMock())):
    try:
        window.port.addItem("SIM")
        window.port.setCurrentText("SIM")
        window.connect_btn.click()
        wait(window.send.isEnabled)
        board.survey_fix(10,0)
        window.open_map()
        survey = window.survey
        wait(lambda: survey.record.isEnabled() and not window.busy)
        survey.kind.setCurrentIndex(1)
        survey.record.click()
        wait(lambda: "0/10" in survey.state.text() and not window.busy)
        for seq in range(11,21):
            board.survey_fix(seq,0)
        wait(lambda: survey.listing.count()==1 and not window.busy)
        assert survey.plot.marks == [(1,0,0)]
        with TemporaryDirectory() as tmp:
            survey.folder = Path(tmp)
            survey.archive()
            path = next(Path(tmp).glob("survey_*.json"))
            with patch("survey.QMessageBox.question",return_value=__import__("survey").QMessageBox.Yes):
                survey.clear.click()
            wait(lambda: survey.listing.count()==0 and not window.busy)
            with patch("survey.QFileDialog.getOpenFileName",return_value=(str(path),"")):
                survey.review()
            assert survey.plot.marks==[(1,0,0)] and not survey.clear.isEnabled()
        survey.close()
        print("PASS: board map, sample, archive, clear and offline review")
        window.send.click()
        wait(lambda: window.state.displayed and not window.busy)
        screen(window.raw)
        with TemporaryDirectory() as tmp, patch("studio.ROOT",Path(tmp)), patch("sky_vision.ROOT",Path(tmp)):
            window.open_studio()
            lab=window.studio
            img=window.raw
            shifted=b"".join(bytes([24])*8+img[k:k+180] for k in range(0,len(img),188))
            lab.add([("training",img),("validation",shifted),("empty",bytes(len(img)))])
            for i in range(2):
                lab.items.setCurrentRow(i)
                lab.set_split(i)
                for left,top,right in [(4,10,54),(71,20,111),(133,32,161)]:
                    left+=i*8
                    right+=i*8
                    QTest.mousePress(lab.canvas,Qt.LeftButton,pos=QPoint(left*4,top*4))
                    QTest.mouseRelease(lab.canvas,Qt.LeftButton,pos=QPoint(right*4+3,231))
            lab.next()
            lab.negative()
            lab.items.setCurrentRow(0)
            lab.run(False)
            wait(lambda:lab.task is None)
            assert lab.model and len(lab.canvas.pred)==3, lab.feedback.text()
            lab.run(True)
            wait(lambda:lab.task is None)
            assert lab.rows[1][3:6]==[3,0,0],lab.rows
            window.save_image()
            assert len(list((Path(tmp)/"captures").glob("*.png")))==1
            assert (Path(tmp)/"datasets"/"cones-v1.json").exists()
            lab.deploy(10)
            wait(lambda:not window.busy)
            assert "回读一致" in lab.feedback.text(),lab.feedback.text()
            pixels=(c_uint16*15040)()
            board.pixels(pixels)
            for x,y,w,h in lab.canvas.pred:
                assert pixels[y*188+x]==pixels[(y+h-1)*188+x+w-1]==0x7e0
            lab.deploy(0)
            wait(lambda:not window.busy)
            screen(img)
            lab.reject()
            print("PASS: label, train, held-out validation, deploy, LCD outlines, disable")
        board.press(4)
        wait(lambda: window.state.page == 5)
        window.mode.setCurrentIndex(1)
        window.spins[0].setValue(24)
        wait(lambda: window.state.params[:2] == (1,124) and not window.busy)
        screen(adjusted(window.raw,window.state.params))
        board.press(4)
        board.press(2)
        wait(lambda: window.values()[1] == 123)
        window.clear.click()
        wait(window.capture.isEnabled)
        assert window.baud.currentText()=="921600"
        for mode in (1,2,0):
            window.transport.setCurrentIndex(mode)
            window.stream.click()
            wait(lambda: window.source.text().startswith(("相机原图","高速预览","二值预览")[mode]))
            wait(lambda: not window.rate.text().startswith("—"))
            assert window.save_png.isEnabled()==(mode==0)
            window.stream.click()
        window.capture.click()
        wait(lambda: window.raw[:4] == bytes(range(4)))
        wait(window.capture.isEnabled)
        with TemporaryDirectory() as tmp, patch("sky_vision.ROOT",Path(tmp)):
            from field import load_run, Ground, Track
            window.open_field()
            field = window.field
            field.ms.setValue(200)
            field.start.click()
            run = field.session
            wait(lambda: run.count >= 2)
            board.simulate_fix(1)
            wait(lambda: len(field.map.track.points)>0)
            field.start.click()
            rows = load_run(run.folder/"record.csv")
            assert rows[0]["lat_e7"] is None and rows[-1]["satellites"] == 8
            track = Track()
            track.add(rows[-1])
            track.add(dict(rows[-1], lat_e7=rows[-1]["lat_e7"]+100))
            assert 1.1 < track.distance < 1.12
            track.add(rows[0])
            track.add(rows[-1])
            assert not track.points[-1][2] and track.distance < 1.12
            with patch("field_ui.QFileDialog.getOpenFileName",return_value=(str(run.folder/"record.csv"),"")):
                field.review()
                field.seek.setValue(0)
                assert field.cam.raw == window.raw and not field.map.track.points
            for u,v,x,y in ((20,10,-1,3),(140,10,1,3),(20,70,-1,1),(140,70,1,1)):
                QTest.mouseClick(field.cam,Qt.LeftButton,pos=QPoint(u*4+2,v*4+2))
                field.x.setValue(x)
                field.y.setValue(y)
                field.add.click()
            field.fit()
            field.reload()
            assert abs(field.cam.ground.measure(80,40)[1]-2)<1e-6
            assert field.cam.ground.measure(0,0) is None
            points = [[u,v,(u-80)/(v+10),80/(v+10)] for u in (20,80,140) for v in (10,40,70)]
            projection = Ground(points)
            assert projection.rms < 1e-8 and abs(projection.measure(100,30)[0]-.5)<1e-8
            try:
                Ground([[i,i,i,i] for i in range(5)])
            except ValueError:
                pass
            else:
                raise AssertionError("collinear points accepted")
            field.mode.setCurrentIndex(1)
            field.start.click()
            run = field.session
            wait(lambda:run.count>0)
            field.close()
            assert window.worker.record is None and not list(run.folder.glob("*.png"))
            print("PASS: record/review, missing GPS, track, calibration, telemetry-only, stop")
            window.open_field()
            field.start.click()
            run = field.session
            wait(lambda: run.count>0)
            with patch("sky_vision.Device.field", side_effect=OSError("serial disconnected")):
                wait(lambda: window.worker is None)
            assert field.session is None and len(load_run(run.folder/"record.csv"))==run.count
            field.close()
        print("PASS: Qt connect, upload, preview, slider, keys, capture and disconnect")
    finally:
        window.close()
