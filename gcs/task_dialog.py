"""
The TASK button's window: what a boat will do, picked and put in order (2026-12-31, Baris).

One row a task (usv_core.task_list.TASKS): a tick for a point to go to first (metres ahead and to
the right of the boat as it stands when AUTO starts the run), a tick for the task itself, and the
handle on the left to drag the row up or down. SEND gives the list to the boat, AUTO runs it.
"""

import json
import os

from PySide6 import QtCore, QtGui, QtWidgets
from PySide6.QtCore import Qt
from usv_core.task_list import encode, FAR_M, Item, steps, TASKS

ROW = "QFrame#row { background:#37474f; border:1px solid #546e7a; border-radius:6px; }"
HELD = "QFrame#row { background:#455a64; border:2px solid #00e676; border-radius:6px; }"
LOOK = """
QDialog { background:#263238; }
QLabel, QCheckBox { color:#eceff1; font-size:10pt; }
QCheckBox:disabled, QLabel:disabled { color:#78909c; }
QCheckBox::indicator { width:18px; height:18px; }
QSpinBox { background:#1c262b; color:#eceff1; border:1px solid #546e7a; padding:2px;
           min-width:105px; }
QSpinBox:disabled { color:#607d8b; }
QPushButton { background:#455a64; color:white; border:1px solid #90a4ae; border-radius:4px;
              padding:6px 14px; font-weight:bold; }
QPushButton:hover { background:#546e7a; }
QPushButton#send { background:#00c853; border-color:#69f0ae; }
QPushButton#send:hover { background:#00e676; }
"""


class Way(QtWidgets.QSpinBox):
    """Metres one way or the other, in words: '15 m right', '15 m left'."""

    def __init__(self, plus, minus):
        super().__init__()
        self.plus, self.minus = plus, minus
        self.setRange(-int(FAR_M), int(FAR_M))

    def textFromValue(self, value):
        return f"{abs(value)} m {self.minus if value < 0 else self.plus}"

    def valueFromText(self, text):
        digits = "".join(c for c in text if c.isdigit())
        minus = text.strip().startswith("-") or self.minus in text
        return (-1 if minus else 1) * int(digits or 0)

    def validate(self, text, pos):
        return QtGui.QValidator.Acceptable, text, pos      # '15', '-15' and '15 m left' will do


class Row(QtWidgets.QFrame):
    changed = QtCore.Signal()

    def __init__(self, task, title, why_not, dialog):
        super().__init__(objectName="row")
        self.task, self.written, self.dialog = task, not why_not, dialog
        self.setStyleSheet(ROW)
        line = QtWidgets.QHBoxLayout(self)
        line.setContentsMargins(8, 6, 8, 6)
        self.handle = QtWidgets.QLabel("☰")
        self.handle.setToolTip("Drag up or down")
        self.handle.setCursor(Qt.OpenHandCursor)
        self.handle.setStyleSheet("font-size:16pt; color:#90a4ae;")
        self.number = QtWidgets.QLabel()
        self.number.setFixedWidth(22)
        name = QtWidgets.QLabel(title + (f"  ({why_not})" if why_not else ""))
        name.setEnabled(self.written)
        name.setMinimumWidth(190)
        self.chk_point = QtWidgets.QCheckBox("Go to a point first:")
        self.ahead, self.right = Way("ahead", "behind"), Way("right", "left")
        self.chk_do = QtWidgets.QCheckBox("Do the task")
        self.chk_do.setStyleSheet("font-weight:bold;")
        for w in (self.handle, self.number, name):
            line.addWidget(w)
        line.addStretch()
        for w in (self.chk_point, self.ahead, self.right):
            line.addWidget(w)
        line.addSpacing(16)
        line.addWidget(self.chk_do)
        for w in (self.chk_point, self.chk_do):
            w.toggled.connect(self.show_state)
        for w in (self.ahead, self.right):
            w.valueChanged.connect(self.changed)
        for w in (self.chk_point, self.ahead, self.right, self.chk_do):
            w.setVisible(self.written)
        self.show_state()

    def show_state(self):
        for w in (self.ahead, self.right):
            w.setEnabled(self.chk_point.isChecked())
        self.changed.emit()

    def item(self):
        point = (float(self.ahead.value()), float(self.right.value()))
        return Item(self.task, self.chk_do.isChecked(),
                    point if self.chk_point.isChecked() else None)

    def state(self):
        return {"task": self.task, "do": self.chk_do.isChecked(),
                "point": self.chk_point.isChecked(), "ahead": self.ahead.value(),
                "right": self.right.value()}

    def restore(self, state):
        self.ahead.setValue(int(state.get("ahead", 0)))
        self.right.setValue(int(state.get("right", 0)))
        self.chk_point.setChecked(self.written and bool(state.get("point")))
        self.chk_do.setChecked(self.written and bool(state.get("do")))

    # ---------------------------------------------------------------- dragging by the handle
    def mousePressEvent(self, e):
        if e.button() == Qt.LeftButton and self.handle.geometry().contains(e.position().toPoint()):
            self.setStyleSheet(HELD)
            self.grabMouse(QtGui.QCursor(Qt.ClosedHandCursor))
            self.held = True

    held = False

    def mouseMoveEvent(self, e):
        if self.held:
            self.dialog.drag(self, self.mapToParent(e.position().toPoint()).y())

    def mouseReleaseEvent(self, e):
        if self.held:
            self.held = False
            self.releaseMouse()
            self.setStyleSheet(ROW)


class TaskDialog(QtWidgets.QDialog):
    """send(items) and home() are the GCS's; send returns the text to show."""

    def __init__(self, title, path, send, home, other, parent=None):
        super().__init__(parent)
        self.setWindowTitle(title)
        self.setStyleSheet(LOOK)
        self.path, self.send = path, send
        page = QtWidgets.QVBoxLayout(self)
        page.addWidget(QtWidgets.QLabel(
            "Drag ☰ to change the order. A point is counted from where the boat stands, and the "
            "way it looks, when AUTO is pressed."))
        self.box = QtWidgets.QVBoxLayout()
        self.box.setSpacing(6)
        page.addLayout(self.box)
        for task, name, why_not in TASKS:
            row = Row(task, name, why_not, self)
            row.changed.connect(self.refresh)
            self.box.addWidget(row)
        self.preview = QtWidgets.QLabel()
        self.preview.setWordWrap(True)
        self.preview.setStyleSheet("color:#80d8ff; font-weight:bold;")
        self.note = QtWidgets.QLabel()
        self.note.setWordWrap(True)
        page.addWidget(self.preview)
        page.addWidget(self.note)
        line = QtWidgets.QHBoxLayout()
        for text, call, tip in (
                ("Home now", home, "Leave everything and go back to where the run started (AUTO)"),
                ("Other name...", other, "Type a phase's name, as before")):
            b = QtWidgets.QPushButton(text)
            b.setToolTip(tip)
            b.setAutoDefault(False)
            b.clicked.connect(lambda _=False, c=call: c())
            line.addWidget(b)
        line.addStretch()
        self.btn_send = QtWidgets.QPushButton("🚀 SEND", objectName="send")
        self.btn_send.setAutoDefault(False)
        self.btn_send.clicked.connect(self.on_send)
        line.addWidget(self.btn_send)
        page.addLayout(line)
        self.load()
        self.refresh()

    def rows(self):
        return [self.box.itemAt(i).widget() for i in range(self.box.count())]

    def items(self):
        return [row.item() for row in self.rows() if row.written]

    def drag(self, row, y):
        """Put the row where the hand is: before the first one whose middle is lower."""
        others = [r for r in self.rows() if r is not row]
        to = sum(1 for r in others if r.geometry().center().y() < y)
        if to != self.box.indexOf(row):
            self.box.removeWidget(row)
            self.box.insertWidget(to, row)
            self.box.activate()
            self.refresh()

    def refresh(self):
        n = 0
        for row in self.rows():
            item = row.item()
            wanted = row.written and (item.do or item.approach is not None)
            n += wanted
            row.number.setText(f"{n}." if wanted else "")
        self.preview.setText("The boat will: " + self.words())

    def words(self):
        out = []
        for item in self.items():
            if item.approach is not None:
                ahead, right = item.approach
                out.append(f"go {abs(ahead):.0f} m {'behind' if ahead < 0 else 'ahead'}, "
                           f"{abs(right):.0f} m {'left' if right < 0 else 'right'}")
            if item.do:
                out.append(dict((t, name) for t, name, _ in TASKS)[item.task])
        return " → ".join(out + ["back to the start"]) if out else "nothing is ticked"

    def on_send(self):
        self.save()
        items = self.items()
        if not steps(items):
            self.say("Nothing is ticked: not sent.", False)
            return
        self.say(*self.send(items, encode(items), self.words()))

    def say(self, text, good=None):
        colour = {True: "#00e676", False: "#ff8a65", None: "#cfd8dc"}[good]
        self.note.setText(text)
        self.note.setStyleSheet(f"color:{colour}; font-weight:bold;")

    # ---------------------------------------------------------------- kept between two starts
    def load(self):
        try:
            with open(self.path, encoding="utf-8") as f:
                states = json.load(f)
            states = [s for s in states if s["task"] in [t for t, _, _ in TASKS]]
        except (OSError, ValueError, TypeError, KeyError):
            states = [{"task": t, "do": t in ("task1", "marina", "task2")}
                      for t in ("task1", "marina", "task2", "task4", "task5")]
        rows = {row.task: row for row in self.rows()}
        for i, state in enumerate(states):
            row = rows.pop(state["task"], None)
            if row is not None:
                row.restore(state)
                self.box.removeWidget(row)
                self.box.insertWidget(i, row)

    def save(self):
        try:
            os.makedirs(os.path.dirname(self.path), exist_ok=True)
            with open(self.path, "w", encoding="utf-8") as f:
                json.dump([row.state() for row in self.rows()], f, indent=1)
        except OSError:
            pass
