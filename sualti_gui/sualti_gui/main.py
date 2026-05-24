#!/usr/bin/env python3
"""Su alti araci manuel kontrol arayuzu — MVP-1 profesyonel yeniden tasarim."""

import glob
import math
import os
import subprocess
import sys
import threading
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy,
)
from mavros_msgs.msg import State, VfrHud
from mavros_msgs.srv import CommandBool, SetMode
from sensor_msgs.msg import BatteryState, Image, Imu, Joy
from geometry_msgs.msg import PoseStamped

from PySide6.QtCore import Qt, QTimer, QSize, QRectF, QPointF
from PySide6.QtGui import (
    QColor, QFont, QFontMetrics, QImage, QPainter, QPen, QPixmap,
    QRadialGradient, QConicalGradient, QLinearGradient, QBrush,
)
from PySide6.QtWidgets import (
    QApplication, QComboBox, QFrame, QGroupBox, QHBoxLayout, QLabel,
    QMainWindow, QPushButton, QSizePolicy, QVBoxLayout, QWidget,
)

# ── Renk paleti (havacılık/denizcilik HUD stili) ─────────────────────────────
C_BG        = "#06090f"   # neredeyse siyah lacivert
C_PANEL     = "#0b1220"   # panel arka planı
C_PANEL2    = "#0e1829"   # hafif daha açık panel
C_BORDER    = "#1e4570"   # kenar çizgisi
C_BORDER2   = "#2e5f90"   # daha parlak kenar
C_TEXT      = "#ddeeff"   # soğuk beyaz metin
C_TEXT_DIM  = "#7aaacb"   # soluk metin
C_GREEN     = "#00e676"   # parlak yeşil (armed, bağlı)
C_GREEN_DIM = "#1b5e3b"
C_RED       = "#ff1744"   # parlak kırmızı
C_RED_DIM   = "#4a0000"
C_ORANGE    = "#ff9100"   # amber (uyarı, DISARMED)
C_YELLOW    = "#ffe57f"   # sarı
C_BLUE      = "#00b0ff"   # parlak cyan-mavi (mod butonları)
C_CYAN      = "#00e5ff"   # HUD vurgular
C_PURPLE    = "#b388ff"   # mini ROV
C_ESTOP     = "#b71c1c"
C_ESTOP_HV  = "#e53935"
C_HUD       = "#00e676"   # kamera üstü HUD yazısı

MAVROS_STATE_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)

# MAVROS sensör topicler BEST_EFFORT yayınlar; RELIABLE ile abone olunca mesaj gelmez.
SENSOR_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=10,
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.VOLATILE,
)

CAMERA_TOPIC_DEFAULT = "/model/bluerov2/camera"

CAMERA_OPTIONS: dict[str, str | None] = {
    "/model/bluerov2/camera":
        "/model/bluerov2/camera@sensor_msgs/msg/Image@gz.msgs.Image",
    "/sim_underwater_camera/simulated_image": None,
}

_ROS_PREFIX = (
    "source /opt/ros/jazzy/setup.bash && "
    f"source {os.path.expanduser('~/dave_ws/install/setup.bash')} && "
)


# ── Süreç yöneticisi ─────────────────────────────────────────────────────────
class ProcessManager:
    def __init__(self):
        self._procs: dict[str, subprocess.Popen] = {}

    def start(self, key: str, cmd: str):
        self.stop(key)
        full = f"bash -c '{_ROS_PREFIX}{cmd}'"
        self._procs[key] = subprocess.Popen(
            full, shell=True,
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        )

    def stop(self, key: str):
        proc = self._procs.pop(key, None)
        if proc and proc.poll() is None:
            proc.terminate()
            try:
                proc.wait(timeout=3)
            except subprocess.TimeoutExpired:
                proc.kill()

    def is_running(self, key: str) -> bool:
        proc = self._procs.get(key)
        return proc is not None and proc.poll() is None

    def stop_all(self):
        for key in list(self._procs):
            self.stop(key)


def detect_joysticks() -> list[tuple[int, str]]:
    devices = []
    for path in sorted(glob.glob("/dev/input/js*")):
        try:
            idx = int(path.replace("/dev/input/js", ""))
        except ValueError:
            continue
        name_path = f"/sys/class/input/js{idx}/device/name"
        try:
            name = open(name_path).read().strip()
        except OSError:
            name = f"Joystick {idx}"
        devices.append((idx, name))
    return devices


# ── ROS node ─────────────────────────────────────────────────────────────────
class GuiRosNode(Node):
    def __init__(self):
        super().__init__("sualti_gui")
        self.declare_parameter("camera_topic", CAMERA_TOPIC_DEFAULT)

        self.mavros_state = None
        self.joy_msg      = None
        self.battery      = None
        self.local_pose   = None   # yedek kaynak
        self.vfr_hud      = None   # derinlik + compass heading (birincil)
        self.imu_data     = None   # roll / pitch / yaw (birincil)
        self._last_joy_stamp = 0.0

        self.camera_frames: dict[str, QImage | None] = {t: None for t in CAMERA_OPTIONS}
        self.camera_stamps: dict[str, float] = {t: 0.0 for t in CAMERA_OPTIONS}

        self.create_subscription(State, "/mavros/state", self._cb_state, MAVROS_STATE_QOS)
        self.create_subscription(Joy, "/joy", self._cb_joy, 10)
        for topic in CAMERA_OPTIONS:
            self.create_subscription(
                Image, topic,
                lambda msg, t=topic: self._cb_camera(msg, t), 10,
            )
        # MAVROS sensör topicler BEST_EFFORT → SENSOR_QOS zorunlu
        self.create_subscription(BatteryState, "/mavros/battery",
                                 self._cb_battery, SENSOR_QOS)
        self.create_subscription(VfrHud, "/mavros/vfr_hud",
                                 self._cb_vfr_hud, SENSOR_QOS)
        self.create_subscription(Imu, "/mavros/imu/data",
                                 self._cb_imu, SENSOR_QOS)
        self.create_subscription(PoseStamped, "/mavros/local_position/pose",
                                 self._cb_pose, SENSOR_QOS)

        self._arm_client  = self.create_client(CommandBool, "/mavros/cmd/arming")
        self._mode_client = self.create_client(SetMode,     "/mavros/set_mode")

    def _cb_state(self, msg):    self.mavros_state = msg
    def _cb_joy(self, msg):
        self.joy_msg = msg
        self._last_joy_stamp = time.monotonic()
    def _cb_battery(self, msg):  self.battery   = msg
    def _cb_vfr_hud(self, msg):  self.vfr_hud   = msg
    def _cb_imu(self, msg):      self.imu_data  = msg
    def _cb_pose(self, msg):     self.local_pose = msg

    def _cb_camera(self, msg, topic: str):
        try:
            if msg.encoding in ("rgb8", "bgr8", "mono8"):
                arr = np.frombuffer(msg.data, dtype=np.uint8)
                channels = 1 if msg.encoding == "mono8" else 3
                arr = arr.reshape((msg.height, msg.width, channels))
                if msg.encoding == "bgr8":
                    arr = arr[:, :, ::-1]
                fmt = (QImage.Format.Format_RGB888 if channels == 3
                       else QImage.Format.Format_Grayscale8)
                img = QImage(arr.data, msg.width, msg.height, msg.step, fmt).copy()
                self.camera_frames[topic] = img
                self.camera_stamps[topic] = time.monotonic()
        except Exception as exc:
            self.get_logger().warn(f"Kamera hata [{topic}]: {exc}", throttle_duration_sec=5)

    def call_arm(self, arm: bool):
        if not self._arm_client.service_is_ready():
            return
        req = CommandBool.Request()
        req.value = arm
        self._arm_client.call_async(req)

    def call_set_mode(self, mode: str):
        if not self._mode_client.service_is_ready():
            return
        req = SetMode.Request()
        req.custom_mode = mode
        self._mode_client.call_async(req)


# ── Yapay ufuk (Attitude Indicator) ─────────────────────────────────────────
class AttitudeWidget(QWidget):
    """Roll ve pitch için yapay ufuk göstergesi."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.roll_deg  = 0.0
        self.pitch_deg = 0.0
        self.setMinimumSize(160, 160)
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)

    def sizeHint(self):
        return QSize(180, 180)

    def update_attitude(self, roll_deg: float, pitch_deg: float):
        self.roll_deg  = roll_deg
        self.pitch_deg = pitch_deg
        self.update()

    def paintEvent(self, _):
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)

        w, h = self.width(), self.height()
        cx, cy = w / 2, h / 2
        r = min(w, h) / 2 - 4

        # Kırpma dairesi
        from PySide6.QtGui import QPainterPath
        clip = QPainterPath()
        clip.addEllipse(QRectF(cx - r, cy - r, 2*r, 2*r))
        p.setClipPath(clip)

        # Arka plan — rotasyon
        p.save()
        p.translate(cx, cy)
        p.rotate(self.roll_deg)

        # Pitch öteleme: 1 derece = r/45 piksel
        pitch_px = self.pitch_deg * r / 45.0

        # Gökyüzü (kahverengi → sualtı için lacivert)
        sky_rect = QRectF(-r * 2, -r * 2 - pitch_px, r * 4, r * 4)
        p.fillRect(sky_rect, QColor("#0d2b55"))

        # Zemin
        ground_rect = QRectF(-r * 2, -pitch_px, r * 4, r * 4)
        p.fillRect(ground_rect, QColor("#1a0a00"))

        # Ufuk çizgisi
        p.setPen(QPen(QColor("#ffd700"), 2))
        p.drawLine(QPointF(-r, -pitch_px), QPointF(r, -pitch_px))

        # Pitch çizgileri
        p.setPen(QPen(QColor(C_TEXT_DIM), 1))
        p.setFont(QFont("monospace", 7))
        for deg in range(-30, 31, 10):
            if deg == 0:
                continue
            py = -pitch_px - deg * r / 45.0
            ln = r * 0.4 if deg % 20 == 0 else r * 0.25
            p.drawLine(QPointF(-ln, py), QPointF(ln, py))
            p.drawText(QPointF(ln + 4, py + 4), f"{deg:+d}")

        p.restore()

        # Roll arkı
        p.save()
        p.translate(cx, cy)
        p.setPen(QPen(QColor(C_BORDER2), 1))
        p.drawArc(QRectF(-r + 2, -r + 2, 2*r - 4, 2*r - 4), 30 * 16, 120 * 16)
        for angle in (-60, -30, -20, -10, 0, 10, 20, 30, 60):
            rad = math.radians(angle - 90)
            x1 = math.cos(rad) * (r - 2)
            y1 = math.sin(rad) * (r - 2)
            ln = 8 if angle % 30 == 0 else 5
            x2 = math.cos(rad) * (r - 2 - ln)
            y2 = math.sin(rad) * (r - 2 - ln)
            p.drawLine(QPointF(x1, y1), QPointF(x2, y2))

        # Roll üçgeni (sabit)
        p.setBrush(QColor("#ffd700"))
        p.setPen(Qt.PenStyle.NoPen)
        pts = [QPointF(0, -r + 12), QPointF(-6, -r + 2), QPointF(6, -r + 2)]
        from PySide6.QtGui import QPolygonF
        p.drawPolygon(QPolygonF(pts))

        # Uçak simgesi (sabit, ortada)
        p.setPen(QPen(QColor("#ffd700"), 2))
        p.drawLine(QPointF(-r*0.35, 0), QPointF(-8, 0))
        p.drawLine(QPointF(8, 0), QPointF(r*0.35, 0))
        p.drawLine(QPointF(0, -8), QPointF(0, 8))
        p.drawEllipse(QRectF(-5, -5, 10, 10))
        p.restore()

        # Daire kenarlığı
        p.setClipping(False)
        p.setPen(QPen(QColor(C_BORDER2), 2))
        p.setBrush(Qt.BrushStyle.NoBrush)
        p.drawEllipse(QRectF(cx - r, cy - r, 2*r, 2*r))

        # Başlık
        p.setPen(QColor(C_TEXT_DIM))
        p.setFont(QFont("monospace", 10, QFont.Weight.Bold))
        p.drawText(QRectF(0, h - 18, w, 18),
                   Qt.AlignmentFlag.AlignCenter,
                   f"R {self.roll_deg:+.1f}°   P {self.pitch_deg:+.1f}°")


# ── Pusula widget'ı ──────────────────────────────────────────────────────────
class CompassWidget(QWidget):
    """Dönen pusula gülü."""

    DIRS = [("N", 0), ("NE", 45), ("E", 90), ("SE", 135),
            ("S", 180), ("SW", 225), ("W", 270), ("NW", 315)]

    def __init__(self, parent=None):
        super().__init__(parent)
        self.heading_deg = 0.0
        self.setMinimumSize(140, 140)
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)

    def sizeHint(self):
        return QSize(160, 160)

    def update_heading(self, heading_deg: float):
        self.heading_deg = heading_deg
        self.update()

    def paintEvent(self, _):
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        w, h = self.width(), self.height()
        cx, cy = w / 2, h / 2
        r = min(w, h) / 2 - 6

        # Arka plan
        grad = QRadialGradient(cx, cy, r)
        grad.setColorAt(0, QColor("#0d2040"))
        grad.setColorAt(1, QColor("#06090f"))
        p.setBrush(QBrush(grad))
        p.setPen(QPen(QColor(C_BORDER2), 2))
        p.drawEllipse(QRectF(cx - r, cy - r, 2*r, 2*r))

        # Derece çizgileri (döner)
        p.save()
        p.translate(cx, cy)
        p.rotate(-self.heading_deg)
        for deg in range(0, 360, 5):
            rad = math.radians(deg - 90)
            is_major = (deg % 45 == 0)
            is_med   = (deg % 15 == 0)
            ln = 10 if is_major else (6 if is_med else 3)
            thick = 2 if is_major else 1
            col = QColor(C_CYAN) if is_major else QColor(C_BORDER2)
            p.setPen(QPen(col, thick))
            x1 = math.cos(rad) * (r - 2)
            y1 = math.sin(rad) * (r - 2)
            x2 = math.cos(rad) * (r - 2 - ln)
            y2 = math.sin(rad) * (r - 2 - ln)
            p.drawLine(QPointF(x1, y1), QPointF(x2, y2))

        # Yön etiketleri
        for label, deg in self.DIRS:
            rad = math.radians(deg - 90)
            tx = math.cos(rad) * (r - 20)
            ty = math.sin(rad) * (r - 20)
            color = QColor(C_RED) if label == "N" else QColor(C_TEXT)
            p.setPen(color)
            p.setFont(QFont("monospace", 10 if len(label) == 1 else 8,
                            QFont.Weight.Bold))
            fm = QFontMetrics(p.font())
            bw = fm.horizontalAdvance(label)
            p.drawText(QPointF(tx - bw / 2, ty + 5), label)

        p.restore()

        # Sabit kuzey oku
        p.setPen(Qt.PenStyle.NoPen)
        p.setBrush(QColor(C_RED))
        needle_n = [QPointF(0, -r * 0.5), QPointF(-5, 0), QPointF(5, 0)]
        from PySide6.QtGui import QPolygonF
        p.save()
        p.translate(cx, cy)
        p.drawPolygon(QPolygonF(needle_n))
        p.setBrush(QColor(C_TEXT_DIM))
        needle_s = [QPointF(0, r * 0.5), QPointF(-5, 0), QPointF(5, 0)]
        p.drawPolygon(QPolygonF(needle_s))
        p.restore()

        # Merkez nokta
        p.setBrush(QColor(C_CYAN))
        p.setPen(Qt.PenStyle.NoPen)
        p.drawEllipse(QRectF(cx - 5, cy - 5, 10, 10))

        # Heading değeri
        p.setPen(QColor(C_CYAN))
        p.setFont(QFont("monospace", 13, QFont.Weight.Bold))
        p.drawText(QRectF(0, h - 22, w, 22),
                   Qt.AlignmentFlag.AlignCenter,
                   f"{self.heading_deg:.1f}°")


# ── Joystick widget ───────────────────────────────────────────────────────────
class JoystickWidget(QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.axes: list[float] = []
        self.buttons: list[int] = []
        self.setMinimumSize(240, 120)

    def update_data(self, axes, buttons):
        self.axes = list(axes)
        self.buttons = list(buttons)
        self.update()

    def _axis(self, i) -> float:
        return float(self.axes[i]) if i < len(self.axes) else 0.0

    def paintEvent(self, _):
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        w, h = self.width(), self.height()
        p.fillRect(0, 0, w, h, QColor(C_PANEL))

        r = min(w // 5, h // 3, 44)
        cy = h // 2 - 8
        cx_l = w // 4
        cx_r = 3 * w // 4

        for cx in (cx_l, cx_r):
            grad = QRadialGradient(cx, cy, r)
            grad.setColorAt(0, QColor("#0a1525"))
            grad.setColorAt(1, QColor("#06090f"))
            p.setBrush(QBrush(grad))
            p.setPen(QPen(QColor(C_BORDER2), 1))
            p.drawEllipse(cx - r, cy - r, 2 * r, 2 * r)
            # İç halka
            p.setPen(QPen(QColor(C_BORDER), 1))
            p.setBrush(Qt.BrushStyle.NoBrush)
            p.drawEllipse(cx - r + 6, cy - r + 6, 2*r - 12, 2*r - 12)

        lx =  self._axis(0)
        ly = -self._axis(1)
        self._draw_dot(p, cx_l + int(lx * (r - 10)), cy + int(ly * (r - 10)), 9)

        rx_idx = 3 if len(self.axes) > 3 else 0
        ry_idx = 4 if len(self.axes) > 4 else 1
        rx =  self._axis(rx_idx)
        ry = -self._axis(ry_idx)
        self._draw_dot(p, cx_r + int(rx * (r - 10)), cy + int(ry * (r - 10)), 9)

        p.setPen(QColor(C_TEXT_DIM))
        p.setFont(QFont("monospace", 10))
        p.drawText(cx_l - 28, cy + r + 18, "Sol Stick")
        p.drawText(cx_r - 30, cy + r + 18, "Sağ Stick")

        # Butonlar
        bx0 = 8
        by  = 6
        bsz = 11
        gap = 13
        for i, val in enumerate(self.buttons[:12]):
            color = QColor(C_GREEN) if val else QColor("#1a2a3a")
            p.setBrush(color)
            p.setPen(QPen(QColor(C_BORDER2), 1))
            p.drawRoundedRect(bx0 + i * gap, by, bsz, bsz, 2, 2)

    def _draw_dot(self, p, cx, cy, r):
        grad = QRadialGradient(cx - 2, cy - 2, r)
        grad.setColorAt(0, QColor(C_CYAN))
        grad.setColorAt(1, QColor(C_BLUE))
        p.setBrush(QBrush(grad))
        p.setPen(QPen(QColor("#ffffff"), 1))
        p.drawEllipse(cx - r, cy - r, 2 * r, 2 * r)


# ── Kamera widget (HUD overlay'li) ───────────────────────────────────────────
class CameraWidget(QWidget):
    from PySide6.QtCore import Signal
    clicked      = Signal()
    lock_toggled = Signal()

    def __init__(self, title: str, placeholder: str = "Bağlantı Bekleniyor…"):
        super().__init__()
        self._title = title
        self._placeholder = placeholder
        self._pixmap: QPixmap | None = None
        self._no_signal = True
        self._fps_counter = 0
        self._fps_last_sec = time.monotonic()
        self._fps = 0.0
        self._is_primary = True
        self._is_locked  = False
        self._lock_rect  = None   # piksel konumu, paintEvent'te hesaplanır
        # HUD verileri (sadece primary'de gösterilir)
        self.hud_depth   = None
        self.hud_heading = None
        self.hud_battery = None
        self.hud_mode    = None
        self.hud_armed   = None

        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)
        self.setMinimumSize(160, 90)

    def sizeHint(self):
        return QSize(640, 480)

    def set_primary(self, is_primary: bool):
        self._is_primary = is_primary
        self.setCursor(Qt.CursorShape.ArrowCursor if is_primary
                       else Qt.CursorShape.PointingHandCursor)
        self.setToolTip("" if is_primary else "Tıkla → büyüt")
        self.update()

    def set_locked(self, locked: bool):
        self._is_locked = locked
        self.update()

    def mousePressEvent(self, event):
        if event.button() == Qt.MouseButton.LeftButton:
            pos = event.position().toPoint()
            if self._is_primary and self._lock_rect and self._lock_rect.contains(pos):
                self.lock_toggled.emit()
            else:
                self.clicked.emit()
        super().mousePressEvent(event)

    def set_frame(self, img: QImage | None):
        if img is None:
            self._pixmap = None
            self._no_signal = True
        else:
            self._pixmap = QPixmap.fromImage(img)
            self._no_signal = False
            self._fps_counter += 1
            now = time.monotonic()
            if now - self._fps_last_sec >= 1.0:
                self._fps = self._fps_counter / (now - self._fps_last_sec)
                self._fps_counter = 0
                self._fps_last_sec = now
        self.update()

    def _show_placeholder(self, text: str):
        self._pixmap = None
        self._no_signal = True
        self.update()

    def paintEvent(self, _):
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)

        # Arka plan
        p.fillRect(self.rect(), QColor("#03050a"))

        if self._pixmap is not None:
            scaled = self._pixmap.scaled(
                self.size(),
                Qt.AspectRatioMode.KeepAspectRatio,
                Qt.TransformationMode.SmoothTransformation,
            )
            x = (self.width()  - scaled.width())  // 2
            y = (self.height() - scaled.height()) // 2
            p.drawPixmap(x, y, scaled)

            if self._is_primary:
                self._draw_hud(p, x, y, scaled.width(), scaled.height())
                self._draw_lock_btn(p)
        else:
            # No signal
            p.setPen(QColor(C_TEXT if self._is_primary else C_TEXT_DIM))
            p.setFont(QFont("monospace", 12))
            p.drawText(self.rect(), Qt.AlignmentFlag.AlignCenter,
                       f"{self._title}\nNO SIGNAL")

        # Kenarlık
        border_color = QColor(C_BORDER2) if self._is_primary else QColor(C_BORDER)
        pen = QPen(border_color, 2 if self._is_primary else 1)
        if not self._is_primary:
            pen.setStyle(Qt.PenStyle.DashLine)
        p.setPen(pen)
        p.setBrush(Qt.BrushStyle.NoBrush)
        p.drawRect(1, 1, self.width() - 2, self.height() - 2)

    def _draw_hud(self, p, img_x, img_y, img_w, img_h):
        """Kamera görüntüsü üstüne HUD çizer."""
        # Sol üst: başlık + FPS
        p.setPen(QColor(C_HUD))
        p.setFont(QFont("monospace", 11, QFont.Weight.Bold))
        p.drawText(img_x + 10, img_y + 20, f"{self._title}  {self._fps:.0f} FPS")

        # Sol alt: derinlik
        p.setFont(QFont("monospace", 20, QFont.Weight.Bold))
        depth_str = f"DEPTH  {self.hud_depth:.2f} m" if self.hud_depth is not None else "DEPTH  --"
        p.drawText(img_x + 12, img_y + img_h - 36, depth_str)

        # Sağ alt: batarya
        batt_str = f"{self.hud_battery:.0f}%" if self.hud_battery is not None else "--%"
        p.setFont(QFont("monospace", 20, QFont.Weight.Bold))
        from PySide6.QtCore import QRect
        fm = QFontMetrics(p.font())
        bw = fm.horizontalAdvance(batt_str)
        if self.hud_battery is not None:
            if self.hud_battery < 20:
                p.setPen(QColor(C_RED))
            elif self.hud_battery < 40:
                p.setPen(QColor(C_ORANGE))
        p.drawText(img_x + img_w - bw - 10, img_y + img_h - 40, batt_str)
        p.setPen(QColor(C_HUD))

        # Üst orta: mod + armed
        mode_str = self.hud_mode or "--"
        armed_str = ("■ ARMED" if self.hud_armed else "□ DISARMED") if self.hud_armed is not None else "--"
        header = f"{mode_str}  {armed_str}"
        p.setFont(QFont("monospace", 15, QFont.Weight.Bold))
        fm2 = QFontMetrics(p.font())
        hw = fm2.horizontalAdvance(header)
        px = img_x + (img_w - hw) // 2
        armed_color = QColor(C_GREEN) if self.hud_armed else QColor(C_ORANGE)
        # Yarı saydam arka plan çubuğu
        p.fillRect(img_x + (img_w - hw)//2 - 10, img_y + 5,
                   hw + 20, 26, QColor(0, 0, 0, 160))
        p.setPen(QColor(C_CYAN))
        p.drawText(px, img_y + 25, mode_str)
        p.setPen(armed_color)
        mode_w = QFontMetrics(p.font()).horizontalAdvance(mode_str + "  ")
        p.drawText(px + mode_w, img_y + 25, armed_str)

        # Orta çarpı nişangah
        mid_x = img_x + img_w // 2
        mid_y = img_y + img_h // 2
        p.setPen(QPen(QColor(C_HUD), 2))
        gap = 14
        ln = 22
        p.drawLine(mid_x - gap - ln, mid_y, mid_x - gap, mid_y)
        p.drawLine(mid_x + gap, mid_y, mid_x + gap + ln, mid_y)
        p.drawLine(mid_x, mid_y - gap - ln, mid_x, mid_y - gap)
        p.drawLine(mid_x, mid_y + gap, mid_x, mid_y + gap + ln)
        p.drawRect(mid_x - 5, mid_y - 5, 10, 10)

    def _draw_lock_btn(self, p: QPainter):
        """Sağ üst köşeye kilit butonu çizer; _lock_rect'i günceller."""
        from PySide6.QtCore import QRect
        size = 32
        margin = 8
        bx = self.width() - size - margin
        by = margin
        self._lock_rect = QRect(bx, by, size, size)

        accent = QColor(C_ORANGE) if self._is_locked else QColor(C_TEXT_DIM)

        p.save()
        # Arka plan
        p.setBrush(QColor(0, 0, 0, 210))
        p.setPen(QPen(accent, 1))
        p.drawRoundedRect(QRectF(bx, by, size, size), 6, 6)

        # Koordinat sistemini buton merkezine taşı
        p.translate(bx + size / 2, by + size / 2)

        # Gövde dikdörtgeni
        gw, gh = 13, 9
        gy = 3.0
        p.setBrush(accent)
        p.setPen(Qt.PenStyle.NoPen)
        p.drawRoundedRect(QRectF(-gw / 2, gy, gw, gh), 2, 2)

        # Kilit halkası yayı
        p.setBrush(Qt.BrushStyle.NoBrush)
        p.setPen(QPen(accent, 2.5, Qt.PenStyle.SolidLine,
                      Qt.PenCapStyle.RoundCap))
        arc_r = 5.0
        if self._is_locked:
            # Kapalı: simetrik yay
            p.drawArc(QRectF(-arc_r, gy - arc_r * 2.2, arc_r * 2, arc_r * 2),
                      0, 180 * 16)
        else:
            # Açık: yay sağa kaymış ve biraz yukarıda
            p.drawArc(QRectF(1.5, gy - arc_r * 2.6, arc_r * 2, arc_r * 2),
                      10 * 16, 170 * 16)

        p.restore()


# ── Ana pencere ──────────────────────────────────────────────────────────────
class MainWindow(QMainWindow):
    def __init__(self, ros_node: GuiRosNode):
        super().__init__()
        self._node = ros_node
        self._selected_vehicle = "ANA ROV"
        self._estop_active = False
        self._swap_locked = False
        self._proc = ProcessManager()
        self._active_camera_topic = CAMERA_TOPIC_DEFAULT

        self.setWindowTitle("Sualtı Araç Kontrol Arayüzü")
        self.setStyleSheet(
            f"QWidget {{ background-color: {C_BG}; color: {C_TEXT}; }}"
            f"QGroupBox {{ background: {C_PANEL}; border: 1px solid {C_BORDER};"
            f"  border-radius: 5px; margin-top: 12px;"
            f"  color: {C_TEXT}; font-weight: bold; font-size: 13px; }}"
            f"QGroupBox::title {{ subcontrol-origin: margin; left: 10px;"
            f"  padding: 0 6px; color: {C_CYAN}; font-size: 13px;"
            f"  letter-spacing: 2px; }}"
            f"QToolTip {{ background-color: #0d1e35; color: {C_TEXT};"
            f"  border: 1px solid {C_BORDER2}; border-radius: 4px;"
            f"  padding: 4px 8px; font-size: 12px; font-family: monospace; }}"
        )
        self.resize(1400, 860)

        central = QWidget()
        self.setCentralWidget(central)
        root = QVBoxLayout(central)
        root.setSpacing(4)
        root.setContentsMargins(6, 6, 6, 6)

        root.addWidget(self._build_status_bar())
        root.addLayout(self._build_main_area(), stretch=1)
        root.addWidget(self._build_bottom_bar())

        self._timer = QTimer(self)
        self._timer.setInterval(100)
        self._timer.timeout.connect(self._refresh_ui)
        self._timer.start()

    def closeEvent(self, event):
        self._proc.stop_all()
        super().closeEvent(event)

    # ── Status bar ───────────────────────────────────────────────────────────
    def _build_status_bar(self) -> QWidget:
        bar = QWidget()
        bar.setFixedHeight(52)
        bar.setStyleSheet(
            f"background: qlineargradient(x1:0,y1:0,x2:0,y2:1,"
            f"stop:0 #0e1829, stop:1 #0b1220);"
            f"border-bottom: 1px solid {C_BORDER2};"
        )
        lay = QHBoxLayout(bar)
        lay.setContentsMargins(14, 4, 14, 4)
        lay.setSpacing(0)

        def indicator(text, color=C_TEXT):
            w = QWidget()
            w.setStyleSheet(
                f"background: transparent; border: none;"
            )
            l = QHBoxLayout(w)
            l.setContentsMargins(10, 0, 10, 0)
            lbl = QLabel(text)
            lbl.setStyleSheet(
                f"color: {color}; font-weight: bold; font-size: 14px;"
                f"font-family: monospace; letter-spacing: 1px;"
            )
            l.addWidget(lbl)
            return w, lbl

        # Logo / başlık
        lbl_logo = QLabel("DAVE  AUV")
        lbl_logo.setStyleSheet(
            f"color: {C_CYAN}; font-weight: bold; font-size: 18px;"
            f"font-family: monospace; letter-spacing: 4px;"
        )
        lay.addWidget(lbl_logo)
        lay.addWidget(self._vsep())

        self._w_conn,   self._lbl_conn   = indicator("MAVROS: --")
        self._w_mode,   self._lbl_mode   = indicator("Mode: --")
        self._w_armed,  self._lbl_armed  = indicator("--", C_TEXT_DIM)
        self._w_vehicle,self._lbl_vehicle= indicator(f"● {self._selected_vehicle}", C_BLUE)

        lay.addWidget(self._w_conn)
        lay.addWidget(self._vsep())
        lay.addWidget(self._w_mode)
        lay.addWidget(self._vsep())
        lay.addWidget(self._w_armed)
        lay.addWidget(self._vsep())
        lay.addWidget(self._w_vehicle)
        lay.addStretch()

        self._btn_estop = QPushButton("⛔  E-STOP")
        self._btn_estop.setFixedSize(155, 38)
        self._btn_estop.setStyleSheet(
            f"QPushButton {{ background: {C_ESTOP}; color: #fff;"
            f"font-weight: bold; font-size: 14px; border-radius: 4px;"
            f"letter-spacing: 2px; }}"
            f"QPushButton:hover {{ background: {C_ESTOP_HV}; }}"
        )
        self._btn_estop.clicked.connect(self._on_estop)
        lay.addWidget(self._btn_estop)
        return bar

    # ── Ana alan: kamera (sol) + enstrüman paneli (sağ) ─────────────────────
    def _build_main_area(self) -> QHBoxLayout:
        lay = QHBoxLayout()
        lay.setSpacing(6)

        # Sol: kamera kolonu
        cam_col = QVBoxLayout()
        cam_col.setSpacing(4)

        cam_row = QHBoxLayout()
        cam_row.setSpacing(4)
        self._ana_is_large = True

        self._cam_large = CameraWidget("ANA ROV KAMERA")
        self._cam_small = CameraWidget("MINI ROV KAMERA", "Mini ROV: Not Connected")
        self._cam_large.set_primary(True)
        self._cam_small.set_primary(False)
        self._cam_small.clicked.connect(self._swap_cameras)
        self._cam_large.lock_toggled.connect(self._on_lock_toggle)

        cam_row.addWidget(self._cam_large, stretch=3)
        cam_row.addWidget(self._cam_small, stretch=1)
        cam_col.addLayout(cam_row)
        lay.addLayout(cam_col, stretch=3)

        # Sağ: enstrüman paneli
        instr = QVBoxLayout()
        instr.setSpacing(6)

        # Attitude
        att_box = QGroupBox("YÖNELİM")
        att_lay = QVBoxLayout(att_box)
        att_lay.setContentsMargins(4, 8, 4, 4)
        self._attitude = AttitudeWidget()
        att_lay.addWidget(self._attitude)
        instr.addWidget(att_box)

        # Compass
        comp_box = QGroupBox("PUSULA")
        comp_lay = QVBoxLayout(comp_box)
        comp_lay.setContentsMargins(4, 8, 4, 4)
        self._compass = CompassWidget()
        comp_lay.addWidget(self._compass)
        instr.addWidget(comp_box)

        # Telemetri
        tele_box = QGroupBox("TELEMETRİ")
        tele_lay = QVBoxLayout(tele_box)
        tele_lay.setContentsMargins(8, 10, 8, 6)
        tele_lay.setSpacing(3)
        self._tele_rows = {}
        tele_items = [
            ("Derinlik",   "m"),
            ("Roll",       "°"),
            ("Pitch",      "°"),
            ("Batarya V",  "V"),
            ("Batarya A",  "A"),
            ("Batarya %",  "%"),
            ("Manual Input", ""),
        ]
        for key, unit in tele_items:
            row = QHBoxLayout()
            row.setContentsMargins(0, 0, 0, 0)
            lbl_k = QLabel(f"{key}")
            lbl_k.setStyleSheet(
                f"color: {C_TEXT_DIM}; font-size: 13px; font-family: monospace;")
            lbl_k.setFixedWidth(105)
            lbl_v = QLabel("--")
            lbl_v.setStyleSheet(
                f"color: {C_TEXT}; font-size: 15px; font-weight: bold;"
                f"font-family: monospace;")
            row.addWidget(lbl_k)
            row.addWidget(lbl_v)
            row.addStretch()
            tele_lay.addLayout(row)
            self._tele_rows[key] = lbl_v
        instr.addWidget(tele_box)

        instr.addStretch()
        lay.addLayout(instr, stretch=1)
        return lay

    # ── Alt bar: joystick + kontroller + sistem ───────────────────────────────
    def _build_bottom_bar(self) -> QWidget:
        bar = QWidget()
        bar.setStyleSheet(
            f"background: {C_PANEL}; border-top: 1px solid {C_BORDER2};")
        lay = QHBoxLayout(bar)
        lay.setContentsMargins(8, 6, 8, 6)
        lay.setSpacing(8)

        # Joystick görsel
        joy_box = QGroupBox("JOYSTİCK")
        joy_box_lay = QVBoxLayout(joy_box)
        joy_box_lay.setContentsMargins(4, 8, 4, 4)
        joy_box_lay.setSpacing(2)
        self._joy_widget = JoystickWidget()
        self._joy_widget.setFixedHeight(100)
        self._lbl_joy_status = QLabel("BAĞLI DEĞİL")
        self._lbl_joy_status.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self._lbl_joy_status.setStyleSheet(
            f"color: {C_ORANGE}; font-size: 13px; font-weight: bold; font-family: monospace;")
        joy_box_lay.addWidget(self._joy_widget)
        joy_box_lay.addWidget(self._lbl_joy_status)
        lay.addWidget(joy_box, stretch=2)

        # Kontrol butonları
        ctrl_box = QGroupBox("KONTROL")
        ctrl_lay = QVBoxLayout(ctrl_box)
        ctrl_lay.setContentsMargins(6, 10, 6, 6)
        ctrl_lay.setSpacing(6)

        row1 = QHBoxLayout()
        row1.setSpacing(5)
        self._btn_arm    = self._mk_btn("ARM",       C_GREEN,   self._on_arm,       h=40)
        self._btn_disarm = self._mk_btn("DISARM",    C_RED,     self._on_disarm,     h=40)
        self._btn_arm.setToolTip("Aracı arm et — motorlar aktif hale gelir")
        self._btn_disarm.setToolTip("Aracı disarm et — motorlar durur")
        row1.addWidget(self._btn_arm)
        row1.addWidget(self._btn_disarm)
        ctrl_lay.addLayout(row1)

        row2 = QHBoxLayout()
        row2.setSpacing(5)
        self._btn_stab     = self._mk_btn("STABILIZE", C_BLUE,    self._on_stabilize, h=40)
        self._btn_manuel   = self._mk_btn("MANUEL",    C_ORANGE,  self._on_manuel,    h=40)
        self._btn_alt_hold = self._mk_btn("ALT_HOLD",  "#00b4d8", self._on_alt_hold,  h=40)
        self._btn_stab.setToolTip("STABILIZE modu — jiroskop ile yatay denge sağlar")
        self._btn_manuel.setToolTip("MANUAL mod — doğrudan motor kontrolü, denge yok")
        self._btn_alt_hold.setToolTip("ALT_HOLD modu — derinliği sabit tutar")
        row2.addWidget(self._btn_stab)
        row2.addWidget(self._btn_manuel)
        row2.addWidget(self._btn_alt_hold)
        ctrl_lay.addLayout(row2)

        lay.addWidget(ctrl_box, stretch=2)

        # Araç seçimi
        veh_box = QGroupBox("ARAÇ")
        veh_lay = QVBoxLayout(veh_box)
        veh_lay.setContentsMargins(6, 10, 6, 6)
        veh_lay.setSpacing(6)
        self._btn_ana_rov  = self._mk_btn("ANA ROV",  C_BLUE,    lambda: self._select_vehicle("ANA ROV"),  h=40)
        self._btn_mini_rov = self._mk_btn("MINI ROV", C_PURPLE,  lambda: self._select_vehicle("MINI ROV"), h=40)
        self._btn_ana_rov.setToolTip("Ana ROV'u seç — komutlar ana araca gönderilir")
        self._btn_mini_rov.setToolTip("Mini ROV'u seç — komutlar mini araca gönderilir")
        veh_lay.addWidget(self._btn_ana_rov)
        veh_lay.addWidget(self._btn_mini_rov)
        lay.addWidget(veh_box, stretch=1)

        # Sistem paneli (joystick + kamera)
        sys_box = QGroupBox("SİSTEM")
        sys_lay = QVBoxLayout(sys_box)
        sys_lay.setContentsMargins(6, 10, 6, 6)
        sys_lay.setSpacing(4)

        from PySide6.QtWidgets import QGridLayout

        combo_style = (
            f"QComboBox {{ background: #06090f; color: {C_TEXT};"
            f"  border: 1px solid {C_BORDER}; border-radius: 3px;"
            f"  padding: 3px 8px; font-size: 12px; font-family: monospace; }}"
            f"QComboBox::drop-down {{ border: none; }}"
            f"QComboBox QAbstractItemView {{ background: #06090f; color: {C_TEXT};"
            f"  font-size: 12px; }}"
        )
        lbl_style = f"color: {C_TEXT_DIM}; font-size: 12px; font-family: monospace;"

        # Grid: Col0=etiket  Col1=combo(stretch)  Col2=🔄  Col3=▶  Col4=■  Col5=●
        grid = QGridLayout()
        grid.setSpacing(4)
        grid.setColumnStretch(1, 1)      # sadece combo sütunu genişler
        grid.setColumnMinimumWidth(0, 38)
        grid.setColumnMinimumWidth(2, 34)
        grid.setColumnMinimumWidth(3, 34)
        grid.setColumnMinimumWidth(4, 34)
        grid.setColumnMinimumWidth(5, 20)

        # ── Satır 0: Joystick ──────────────────────────────────────────────
        lbl_js = QLabel("Joy:")
        lbl_js.setStyleSheet(lbl_style)

        self._combo_js = QComboBox()
        self._combo_js.setStyleSheet(combo_style)
        self._combo_js.setFixedHeight(28)
        self._refresh_joystick_list()

        btn_js_r           = self._mk_btn("🔄", C_BORDER, self._refresh_joystick_list, h=28, w=34)
        self._btn_js_start = self._mk_btn("▶",  C_GREEN,  self._on_joy_start,          h=28, w=34)
        self._btn_js_stop  = self._mk_btn("■",  C_RED,    self._on_joy_stop,            h=28, w=34)
        btn_js_r.setToolTip("Bağlı joystick cihazlarını yeniden tara")
        self._btn_js_start.setToolTip("joy_node başlat — seçili joystick'i /joy topic'ine yayınlar")
        self._btn_js_stop.setToolTip("joy_node durdur")
        self._lbl_js_proc  = QLabel("●")
        self._lbl_js_proc.setStyleSheet(f"color: {C_RED}; font-size: 16px;")

        grid.addWidget(lbl_js,              0, 0)
        grid.addWidget(self._combo_js,      0, 1)
        grid.addWidget(btn_js_r,            0, 2)
        grid.addWidget(self._btn_js_start,  0, 3)
        grid.addWidget(self._btn_js_stop,   0, 4)
        grid.addWidget(self._lbl_js_proc,   0, 5)

        # ── Satır 1: Kamera ────────────────────────────────────────────────
        lbl_cam = QLabel("Cam:")
        lbl_cam.setStyleSheet(lbl_style)

        self._combo_cam = QComboBox()
        self._combo_cam.setStyleSheet(combo_style)
        self._combo_cam.setFixedHeight(28)
        for topic in CAMERA_OPTIONS:
            self._combo_cam.addItem(topic)
        self._combo_cam.currentTextChanged.connect(self._on_camera_topic_changed)

        # Col2 boş (🔄 yok) → cam combo joy combo ile hizalı kalır
        self._btn_bridge_start = self._mk_btn("▶", C_GREEN, self._on_bridge_start, h=28, w=34)
        self._btn_bridge_stop  = self._mk_btn("■", C_RED,   self._on_bridge_stop,  h=28, w=34)
        self._btn_bridge_start.setToolTip("ros_gz_bridge başlat — Gazebo kamera görüntüsünü ROS 2'ye köprüler")
        self._btn_bridge_stop.setToolTip("ros_gz_bridge durdur")
        self._lbl_bridge_proc  = QLabel("●")
        self._lbl_bridge_proc.setStyleSheet(f"color: {C_RED}; font-size: 16px;")

        grid.addWidget(lbl_cam,                1, 0)
        grid.addWidget(self._combo_cam,        1, 1)
        # 1,2 boş bırakıldı — ▶ ve ■ joy satırıyla dikey hizalı
        grid.addWidget(self._btn_bridge_start, 1, 3)
        grid.addWidget(self._btn_bridge_stop,  1, 4)
        grid.addWidget(self._lbl_bridge_proc,  1, 5)

        sys_lay.addLayout(grid)
        self._on_camera_topic_changed(self._combo_cam.currentText())
        lay.addWidget(sys_box, stretch=3)

        return bar

    def _mk_btn(self, label, color, slot, h=36, w=None):
        b = QPushButton(label)
        if w:
            b.setFixedSize(w, h)
        else:
            b.setFixedHeight(h)
        b.setStyleSheet(
            f"QPushButton {{ background: {color}; color: #fff;"
            f"  font-weight: bold; font-size: 13px; border-radius: 4px;"
            f"  padding: 0 10px; letter-spacing: 1px; }}"
            f"QPushButton:hover {{ background: {color}cc; }}"
            f"QPushButton:disabled {{ background: #141e2e; color: #2a4060; }}"
        )
        b.clicked.connect(slot)
        return b

    # ── Kamera swap ──────────────────────────────────────────────────────────
    def _on_lock_toggle(self):
        self._swap_locked = not self._swap_locked
        self._cam_large.set_locked(self._swap_locked)
        # Kilitliyken küçük panel tıklanamaz hissettirsin
        self._cam_small.setCursor(
            Qt.CursorShape.ForbiddenCursor if self._swap_locked
            else Qt.CursorShape.PointingHandCursor
        )
        self._cam_small.setToolTip(
            "Swap kilitli" if self._swap_locked else "Tıkla → büyüt"
        )

    def _swap_cameras(self):
        if self._swap_locked:
            return
        self._ana_is_large = not self._ana_is_large
        if self._ana_is_large:
            self._cam_large._title = "ANA ROV KAMERA"
            self._cam_large._placeholder = "Bağlantı Bekleniyor…"
            self._cam_small._title = "MINI ROV KAMERA"
            self._cam_small._placeholder = "Mini ROV: Not Connected"
        else:
            self._cam_large._title = "MINI ROV KAMERA"
            self._cam_large._placeholder = "Mini ROV: Not Connected"
            self._cam_small._title = "ANA ROV KAMERA"
            self._cam_small._placeholder = "Bağlantı Bekleniyor…"
        self._cam_large.set_primary(True)
        self._cam_small.set_primary(False)
        self._cam_large._show_placeholder(self._cam_large._placeholder)
        self._cam_small._show_placeholder(self._cam_small._placeholder)

    # ── Joystick yardımcıları ────────────────────────────────────────────────
    def _refresh_joystick_list(self):
        self._combo_js.clear()
        devices = detect_joysticks()
        if devices:
            for idx, name in devices:
                self._combo_js.addItem(f"{name} (js{idx})", userData=idx)
        else:
            self._combo_js.addItem("Bulunamadı", userData=None)

    def _on_joy_start(self):
        idx = self._combo_js.currentData()
        if idx is None:
            return
        self._proc.start(
            "joy_node",
            f"ros2 run joy joy_node --ros-args "
            f"-p device_id:={idx} -p deadzone:=0.08 -p autorepeat_rate:=20.0",
        )

    def _on_joy_stop(self):
        self._proc.stop("joy_node")

    # ── Kamera bridge yardımcıları ───────────────────────────────────────────
    def _on_camera_topic_changed(self, topic: str):
        self._active_camera_topic = topic
        needs = CAMERA_OPTIONS.get(topic) is not None
        self._btn_bridge_start.setEnabled(needs)
        self._btn_bridge_stop.setEnabled(needs)

    def _on_bridge_start(self):
        topic = self._active_camera_topic
        arg = CAMERA_OPTIONS.get(topic)
        if arg:
            self._proc.start("cam_bridge",
                             f"ros2 run ros_gz_bridge parameter_bridge {arg}")

    def _on_bridge_stop(self):
        self._proc.stop("cam_bridge")

    # ── UI güncelleme ────────────────────────────────────────────────────────
    def _refresh_ui(self):
        now = time.monotonic()
        state = self._node.mavros_state

        if state is not None:
            conn_color = C_GREEN if state.connected else C_RED
            self._lbl_conn.setText(
                "MAVROS  BAĞLI" if state.connected else "MAVROS  KESİK")
            self._lbl_conn.setStyleSheet(
                f"color: {conn_color}; font-weight: bold; font-size: 14px;"
                f"font-family: monospace;")
            self._lbl_mode.setText(f"◈  {state.mode or '--'}")
            self._lbl_mode.setStyleSheet(
                f"color: {C_CYAN}; font-weight: bold; font-size: 14px;"
                f"font-family: monospace;")
            if state.armed:
                self._lbl_armed.setText("■  ARMED")
                self._lbl_armed.setStyleSheet(
                    f"color: {C_GREEN}; font-weight: bold; font-size: 14px;"
                    f"font-family: monospace;")
            else:
                self._lbl_armed.setText("□  DISARMED")
                self._lbl_armed.setStyleSheet(
                    f"color: {C_ORANGE}; font-weight: bold; font-size: 14px;"
                    f"font-family: monospace;")
            mi = "VAR" if state.manual_input else "YOK"
            self._tele_rows["Manual Input"].setText(mi)
            connected = state.connected
            for b in (self._btn_arm, self._btn_disarm,
                      self._btn_stab, self._btn_manuel, self._btn_alt_hold):
                b.setEnabled(connected and not self._estop_active)
            # HUD güncelle
            self._cam_large.hud_mode  = state.mode
            self._cam_large.hud_armed = state.armed
        else:
            self._lbl_conn.setText("MAVROS  --")
            self._lbl_conn.setStyleSheet(
                f"color: {C_TEXT_DIM}; font-weight: bold; font-size: 14px;"
                f"font-family: monospace;")
            self._lbl_mode.setText("Mode: --")
            self._lbl_mode.setStyleSheet(
                f"color: {C_TEXT_DIM}; font-weight: bold; font-size: 14px;"
                f"font-family: monospace;")
            self._lbl_armed.setText("--")
            self._lbl_armed.setStyleSheet(
                f"color: {C_TEXT_DIM}; font-weight: bold; font-size: 14px;"
                f"font-family: monospace;")
            self._tele_rows["Manual Input"].setText("--")
            for b in (self._btn_arm, self._btn_disarm,
                      self._btn_stab, self._btn_manuel, self._btn_alt_hold):
                b.setEnabled(False)

        # Batarya
        batt = self._node.battery
        if batt is not None:
            self._tele_rows["Batarya V"].setText(f"{batt.voltage:.2f} V")
            self._tele_rows["Batarya A"].setText(f"{batt.current:.2f} A")
            pct = batt.percentage * 100 if batt.percentage >= 0 else float("nan")
            self._tele_rows["Batarya %"].setText(f"{pct:.0f} %")
            self._cam_large.hud_battery = pct

        # ── Derinlik + Heading: VFR_HUD birincil kaynak (ArduSub SITL) ─────────
        # VFR_HUD.altitude: ArduSub sualtında negatif raporlar → depth = -altitude
        # VFR_HUD.heading: 0-359 derece pusula yönü
        vfr  = self._node.vfr_hud
        imu  = self._node.imu_data
        pose = self._node.local_pose

        if vfr is not None:
            depth   = -float(vfr.altitude)
            heading = float(vfr.heading)
            self._tele_rows["Derinlik"].setText(f"{depth:.2f} m")
            self._compass.update_heading(heading)
            self._cam_large.hud_depth = depth
        elif pose is not None:
            depth = -pose.pose.position.z
            self._tele_rows["Derinlik"].setText(f"{depth:.2f} m")
            self._cam_large.hud_depth = depth

        # ── Roll / Pitch: IMU birincil, yoksa local_pose ──────────────────────
        if imu is not None:
            q = imu.orientation
            roll, pitch, yaw = self._quat_to_euler(q.x, q.y, q.z, q.w)
            roll_d  = math.degrees(roll)
            pitch_d = math.degrees(pitch)
            self._tele_rows["Roll"].setText(f"{roll_d:.1f}°")
            self._tele_rows["Pitch"].setText(f"{pitch_d:.1f}°")
            self._attitude.update_attitude(roll_d, pitch_d)
            # VFR_HUD yoksa IMU yaw'ından heading türet (manyetik deklinasyon dikkate alınmaz)
            if vfr is None:
                self._compass.update_heading(math.degrees(yaw) % 360)
        elif pose is not None:
            q = pose.pose.orientation
            roll, pitch, yaw = self._quat_to_euler(q.x, q.y, q.z, q.w)
            roll_d  = math.degrees(roll)
            pitch_d = math.degrees(pitch)
            self._tele_rows["Roll"].setText(f"{roll_d:.1f}°")
            self._tele_rows["Pitch"].setText(f"{pitch_d:.1f}°")
            self._attitude.update_attitude(roll_d, pitch_d)
            if vfr is None:
                self._compass.update_heading(math.degrees(yaw) % 360)

        # Joystick
        joy_age = now - self._node._last_joy_stamp
        joy_msg = self._node.joy_msg
        if joy_msg is not None and joy_age < 1.0:
            self._joy_widget.update_data(joy_msg.axes, joy_msg.buttons)
            self._lbl_joy_status.setText("BAĞLI")
            self._lbl_joy_status.setStyleSheet(
                f"color: {C_GREEN}; font-size: 13px; font-weight: bold; font-family: monospace;")
        else:
            self._lbl_joy_status.setText("BAĞLI DEĞİL")
            self._lbl_joy_status.setStyleSheet(
                f"color: {C_ORANGE}; font-size: 13px; font-weight: bold; font-family: monospace;")

        # Süreç göstergeleri
        def _proc_dot(lbl, running):
            lbl.setText("●")
            lbl.setStyleSheet(
                f"color: {C_GREEN if running else C_RED}; font-size: 18px;")
        _proc_dot(self._lbl_js_proc,     self._proc.is_running("joy_node"))
        _proc_dot(self._lbl_bridge_proc, self._proc.is_running("cam_bridge"))

        # Kamera
        topic = self._active_camera_topic
        stamp = self._node.camera_stamps.get(topic, 0.0)
        frame = self._node.camera_frames.get(topic)
        ana_frame = frame if (frame is not None and now - stamp < 2.0) else None
        if self._ana_is_large:
            self._cam_large.set_frame(ana_frame)
            self._cam_small.set_frame(None)
        else:
            self._cam_large.set_frame(None)
            self._cam_small.set_frame(ana_frame)

    # ── Buton işleyicileri ───────────────────────────────────────────────────
    def _on_arm(self):
        if not self._estop_active:
            self._node.call_arm(True)

    def _on_disarm(self):
        self._node.call_arm(False)

    def _on_stabilize(self):
        if not self._estop_active:
            self._node.call_set_mode("STABILIZE")

    def _on_manuel(self):
        if not self._estop_active:
            self._node.call_set_mode("MANUAL")

    def _on_alt_hold(self):
        if not self._estop_active:
            self._node.call_set_mode("ALT_HOLD")

    def _on_estop(self):
        self._estop_active = not self._estop_active
        if self._estop_active:
            self._node.call_arm(False)
            self._btn_estop.setText("⚠  E-STOP AKTİF")
            self._btn_estop.setStyleSheet(
                f"QPushButton {{ background: {C_ORANGE}; color: #000;"
                f"font-weight: bold; font-size: 12px; border-radius: 4px; }}"
            )
            for b in (self._btn_arm, self._btn_stab,
                      self._btn_manuel, self._btn_alt_hold):
                b.setEnabled(False)
        else:
            self._btn_estop.setText("⛔  E-STOP")
            self._btn_estop.setStyleSheet(
                f"QPushButton {{ background: {C_ESTOP}; color: #fff;"
                f"font-weight: bold; font-size: 13px; border-radius: 4px; }}"
                f"QPushButton:hover {{ background: {C_ESTOP_HV}; }}"
            )

    def _select_vehicle(self, vehicle: str):
        self._selected_vehicle = vehicle
        color = C_BLUE if vehicle == "ANA ROV" else C_PURPLE
        self._lbl_vehicle.setText(f"● {vehicle}")
        self._lbl_vehicle.setStyleSheet(
            f"color: {color}; font-weight: bold; font-size: 14px;"
            f"font-family: monospace;")

    # ── Yardımcılar ─────────────────────────────────────────────────────────
    @staticmethod
    def _quat_to_euler(x, y, z, w):
        sinr_cosp = 2 * (w * x + y * z)
        cosr_cosp = 1 - 2 * (x * x + y * y)
        roll = math.atan2(sinr_cosp, cosr_cosp)
        sinp = 2 * (w * y - z * x)
        pitch = math.asin(max(-1.0, min(1.0, sinp)))
        siny_cosp = 2 * (w * z + x * y)
        cosy_cosp = 1 - 2 * (y * y + z * z)
        yaw = math.atan2(siny_cosp, cosy_cosp)
        return roll, pitch, yaw

    @staticmethod
    def _vsep() -> QFrame:
        f = QFrame()
        f.setFrameShape(QFrame.Shape.VLine)
        f.setStyleSheet(f"color: {C_BORDER2};")
        f.setFixedWidth(1)
        return f


# ── Giriş noktası ────────────────────────────────────────────────────────────
def main():
    rclpy.init()
    node = GuiRosNode()

    ros_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    ros_thread.start()

    app = QApplication(sys.argv)
    app.setStyle("Fusion")

    window = MainWindow(node)
    window.show()

    try:
        exit_code = app.exec()
    finally:
        node.destroy_node()
        rclpy.shutdown()

    sys.exit(exit_code)


if __name__ == "__main__":
    main()
