"""Single-flight Qt client. Coalesce updates while the worker is busy."""

import json
import sys
from pathlib import Path

from PySide6.QtCore import QProcess, QTimer


class Rerun:
    def __init__(self, parent):
        self.owner = parent
        self.proc = QProcess(parent)
        self.proc.readyReadStandardOutput.connect(self.receive)
        self.proc.readyReadStandardError.connect(self.proc.readAllStandardError)
        self.proc.finished.connect(self.finished)
        self.proc.errorOccurred.connect(self.failed)
        self.deadline = QTimer(parent)
        self.deadline.setSingleShot(True)
        self.deadline.timeout.connect(self.timeout)
        self.stop()

    def stop(self):
        self.active = False
        self.busy = False
        self.last = -1
        self.frame = None
        self.reason = ""
        self.deadline.stop()
        if self.proc.state() != QProcess.NotRunning:
            self.proc.closeWriteChannel()
            if not self.proc.waitForFinished(250):
                self.proc.kill()
                self.proc.waitForFinished(1500)
        self.proc.readAllStandardOutput()

    def timeout(self):
        self.stop()
        self.reason = "Engine timeout"

    def failed(self, err):
        if self.active:
            self.reason = "Engine unavailable"
            self.active = False
            self.deadline.stop()

    def finished(self, *args):
        if self.active:
            self.failed(None)

    def begin(self, request):
        self.stop()
        if request:
            self.active = True
            self.proc.start(
                sys.executable, ["-B", str(Path(__file__).with_name("engine.py"))]
            )
            self.send(dict(request, stream=True))

    def send(self, data):
        self.proc.write(json.dumps(data, allow_nan=False).encode() + b"\n")

    def submit(self, track, window):
        if not self.active or self.busy:
            return
        if not track.points or 0 <= track.points[-1][0] - self.last < 0.5:
            return
        sample = track.state(window)
        if sample and (sample["t"] - self.last >= 0.5 or sample["t"] < self.last):
            self.busy = True
            self.last = sample["t"]
            self.deadline.start(20000)
            self.sent_window = window
            self.send(sample)

    def receive(self):
        while self.proc.canReadLine():
            line = bytes(self.proc.readLine())
            if b"@@FRAME@@" not in line or not self.active:
                continue
            self.busy = False
            self.deadline.stop()
            try:
                result = json.loads(line.split(b"@@FRAME@@", 1)[1])
                result["window"] = self.sent_window
                self.reason = result.get("error", "")
                self.frame = None if self.reason else result
            except ValueError:
                self.reason = "Invalid worker frame"
                self.frame = None
            if not self.owner.timer.isActive() and self.owner.queue:
                self.owner.redraw()
