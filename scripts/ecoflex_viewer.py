#!/usr/bin/env python3
"""
ecoflex_viewer.py - EcoFlexAI T120 Bidirectional TCP/IP Telemetry & 128x128 Color Video Viewer

Connects to T120F324 over TCP port 5000 (192.168.1.50:5000):
  - Bidirectional telemetry (STAT, LED, live IMX219 I2C register writes)
  - Live 128x128 RAW8 Bayer video stream debayered to RGB color
  - Supports both GUI mode (PyQt5) and headless CLI diagnostic mode (--cli)
"""

import argparse
import socket
import struct
import sys
import threading
import time
import numpy as np

FPGA_IP   = "192.168.1.50"
FPGA_PORT = 5000
WIDTH     = 128
HEIGHT    = 128
FRAME_LEN = WIDTH * HEIGHT


def recv_exact(sock: socket.socket, n: int) -> bytes:
    buf = bytearray()
    while len(buf) < n:
        if hasattr(socket, "TCP_QUICKACK"):
            try:
                sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_QUICKACK, 1)
            except OSError:
                pass
        chunk = sock.recv(n - len(buf))
        if not chunk:
            raise ConnectionError("TCP connection closed by peer")
        buf.extend(chunk)
    return bytes(buf)


def parse_telemetry(payload: bytes) -> dict:
    # 48-byte little-endian struct matching ecoflex_app.sv
    (
        uptime_ms,
        phy_bmsr, phy_physr,
        phy_flags, phy_addr, cam_i2c_acks, cam_i2c_nacks,
        eth_tx_frames, eth_rx_frames, eth_rx_crc_err,
        cam_frame_cnt,
        cam_fps, cam_last_lines,
        mipi_err_lo, mipi_err_hi, led_ctrl,
        tcp_rtx_cnt, app_flags, cam_init_done,
        tcp_tx_bytes,
        hw_version,
    ) = struct.unpack("<IHHBBBBIIIIHHHB BHBBII".replace(" ", ""), payload)
    speed_code = (phy_flags >> 3) & 0x3
    speed_str = {0: "10M", 1: "100M", 2: "1000M"}.get(speed_code, "?")
    return {
        "uptime_ms": uptime_ms,
        "phy_bmsr": phy_bmsr,
        "phy_physr": phy_physr,
        "phy_link_up": bool(phy_flags & 0x80),
        "phy_init_done": bool(phy_flags & 0x40),
        "phy_duplex": "FD" if (phy_flags & 0x20) else "HD",
        "phy_speed": speed_str,
        "phy_addr": phy_addr,
        "cam_i2c_acks": cam_i2c_acks,
        "cam_i2c_nacks": cam_i2c_nacks,
        "cam_init_done": bool(cam_init_done),
        "eth_tx_frames": eth_tx_frames,
        "eth_rx_frames": eth_rx_frames,
        "eth_rx_crc_err": eth_rx_crc_err,
        "cam_frame_cnt": cam_frame_cnt,
        "cam_fps": cam_fps,
        "cam_last_lines": cam_last_lines,
        "mipi_err_sticky": mipi_err_lo | ((mipi_err_hi & 0x3) << 16),
        "led_ctrl": led_ctrl,
        "tcp_rtx_cnt": tcp_rtx_cnt,
        "stream_en": bool(app_flags & 0x01),
        "test_pattern_en": bool(app_flags & 0x02),
        "tcp_tx_bytes": tcp_tx_bytes,
        "hw_version": hw_version,
    }


def debayer_rggb(raw: np.ndarray, order: str = "RGGB") -> np.ndarray:
    """Fast vectorized bilinear demosaic of 128x128 RAW8 Bayer -> 128x128x3 RGB uint8."""
    img = raw.astype(np.float32)
    h, w = img.shape
    pad = np.pad(img, 1, mode="reflect")

    # 2x2 subgrid indices in padded array (shifted by +1)
    r0 = slice(1, h + 1, 2)
    r1 = slice(2, h + 1, 2)
    c0 = slice(1, w + 1, 2)
    c1 = slice(2, w + 1, 2)

    # Bilinear interpolation helper for 4 Bayer phases
    rgb = np.zeros((h, w, 3), dtype=np.float32)

    # Compute R, G, B planes for RGGB:
    # (even, even) = R, (even, odd) = Gr, (odd, even) = Gb, (odd, odd) = B
    R = np.zeros((h, w), dtype=np.float32)
    G = np.zeros((h, w), dtype=np.float32)
    B = np.zeros((h, w), dtype=np.float32)

    # At R sites (0,0)
    R[0::2, 0::2] = pad[r0, c0]
    G[0::2, 0::2] = 0.25 * (pad[0:h:2, c0] + pad[2:h+2:2, c0] + pad[r0, 0:w:2] + pad[r0, 2:w+2:2])
    B[0::2, 0::2] = 0.25 * (pad[0:h:2, 0:w:2] + pad[0:h:2, 2:w+2:2] + pad[2:h+2:2, 0:w:2] + pad[2:h+2:2, 2:w+2:2])

    # At Gr sites (0,1)
    G[0::2, 1::2] = pad[r0, c1]
    R[0::2, 1::2] = 0.5 * (pad[r0, 1:w+1:2] + pad[r0, 3:w+3:2])
    B[0::2, 1::2] = 0.5 * (pad[0:h:2, c1] + pad[2:h+2:2, c1])

    # At Gb sites (1,0)
    G[1::2, 0::2] = pad[r1, c0]
    R[1::2, 0::2] = 0.5 * (pad[1:h+1:2, c0] + pad[3:h+3:2, c0])
    B[1::2, 0::2] = 0.5 * (pad[r1, 0:w:2] + pad[r1, 2:w+2:2])

    # At B sites (1,1)
    B[1::2, 1::2] = pad[r1, c1]
    G[1::2, 1::2] = 0.25 * (pad[1:h+1:2, c1] + pad[3:h+3:2, c1] + pad[r1, 1:w+1:2] + pad[r1, 3:w+3:2])
    R[1::2, 1::2] = 0.25 * (pad[1:h+1:2, 1:w+1:2] + pad[1:h+1:2, 3:w+3:2] + pad[3:h+3:2, 1:w+1:2] + pad[3:h+3:2, 3:w+3:2])

    if order == "RGGB":
        rgb[:, :, 0], rgb[:, :, 1], rgb[:, :, 2] = R, G, B
    elif order == "BGGR":
        rgb[:, :, 0], rgb[:, :, 1], rgb[:, :, 2] = B, G, R
    elif order == "GRBG":
        rgb[:, :, 0], rgb[:, :, 1], rgb[:, :, 2] = G, R, B
    else:
        rgb[:, :, 0], rgb[:, :, 1], rgb[:, :, 2] = R, G, B

    return np.clip(rgb, 0, 255).astype(np.uint8)


def get_default_bind_ip() -> str:
    """Prefer wired interface on 192.168.1.x if available."""
    return "192.168.1.129"


def run_cli(ip: str, port: int, test_pattern: bool, frames: int, bind_ip: str = ""):
    print(f"[*] Connecting TCP to {ip}:{port}...")
    sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    if bind_ip:
        try:
            sock.bind((bind_ip, 0))
        except OSError:
            pass
    sock.settimeout(5.0)
    sock.connect((ip, port))
    print("[+] TCP Connected!")

    # Request telemetry
    sock.sendall(b"STAT")
    hdr = recv_exact(sock, 8)
    magic, ptype, flags, seq, plen = struct.unpack("<2sBBHH", hdr)
    assert magic == b"EF" and ptype == 0x01 and plen == 48, f"Bad telemetry header: {hdr}"
    t = parse_telemetry(recv_exact(sock, plen))
    print("[+] Telemetry:", t)

    if frames > 0:
        sock.sendall(b"TPONVON!" if test_pattern else b"TPOFVON!")
        t0 = time.time()
        got = 0
        while got < frames:
            if hasattr(socket, "TCP_QUICKACK"):
                sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_QUICKACK, 1)
            hdr = recv_exact(sock, 8)
            magic, ptype, flags, seq, plen = struct.unpack("<2sBBHH", hdr)
            payload = recv_exact(sock, plen)
            if ptype == 0x02 and plen == FRAME_LEN:
                got += 1
        dt = time.time() - t0
        sock.sendall(b"VOFF")
        print(f"[+] Received {got} frames (128x128 RAW8) in {dt:.3f}s => {got/dt:.1f} FPS ({got*FRAME_LEN/dt/1e6:.2f} MB/s)")

    sock.close()


def run_gui_matplotlib(ip: str, port: int, bind_ip: str = ""):
    import matplotlib.pyplot as plt
    from matplotlib.widgets import Button

    state = {
        "running": True,
        "sock": None,
        "rgb": np.zeros((HEIGHT, WIDTH, 3), dtype=np.uint8),
        "seq": 0,
        "fps": 0.0,
        "bayer": "RGGB",
        "status": f"Connecting TCP {ip}:{port}...",
        "tel": "Telemetry: waiting...",
        "dirty": False,
    }
    lock = threading.Lock()

    def send_cmd(cmd: bytes):
        s = state["sock"]
        if s:
            try:
                s.sendall(cmd)
            except Exception as e:
                state["status"] = f"TX err: {e}"

    def tcp_loop():
        while state["running"]:
            try:
                state["status"] = f"Connecting TCP {ip}:{port}..."
                s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                if bind_ip:
                    try:
                        s.bind((bind_ip, 0))
                    except OSError:
                        pass
                s.settimeout(4.0)
                s.connect((ip, port))
                state["sock"] = s
                state["status"] = f"TCP Connected to {ip}:{port}"
                s.sendall(b"STATTPOFVON!")

                fps_cnt = 0
                t_fps = time.time()
                t_stat = time.time()

                while state["running"]:
                    hdr = recv_exact(s, 8)
                    magic, ptype, flags, seq, plen = struct.unpack("<2sBBHH", hdr)
                    if magic != b"EF":
                        raise ValueError(f"Lost framing: {magic!r}")
                    payload = recv_exact(s, plen)

                    if ptype == 0x01 and plen == 48:
                        t = parse_telemetry(payload)
                        state["tel"] = (
                            f"PHY:{t['phy_speed']}/{t['phy_duplex']} Up={int(t['phy_link_up'])} "
                            f"I2C:{t['cam_i2c_acks']}ok/{t['cam_i2c_nacks']}nk "
                            f"CamFPS:{t['cam_fps']} CRC:{t['eth_rx_crc_err']} RTX:{t['tcp_rtx_cnt']}"
                        )
                    elif ptype == 0x02 and plen == FRAME_LEN:
                        raw = np.frombuffer(payload, dtype=np.uint8).reshape((HEIGHT, WIDTH))
                        rgb = debayer_rggb(raw, state["bayer"])
                        fps_cnt += 1
                        now = time.time()
                        if now - t_fps >= 1.0:
                            state["fps"] = fps_cnt / (now - t_fps)
                            fps_cnt = 0
                            t_fps = now
                        with lock:
                            state["rgb"] = rgb
                            state["seq"] = seq
                            state["dirty"] = True

                    if time.time() - t_stat >= 1.5:
                        s.sendall(b"STAT")
                        t_stat = time.time()
            except Exception as e:
                state["status"] = f"Disconnected ({e}), retrying..."
                if state["sock"]:
                    try:
                        state["sock"].close()
                    except Exception:
                        pass
                    state["sock"] = None
                time.sleep(1.0)

    threading.Thread(target=tcp_loop, daemon=True).start()

    fig, ax = plt.subplots(figsize=(6.5, 7.2))
    try:
        fig.canvas.manager.set_window_title("EcoFlexAI T120 — 100M TCP/IP Telemetry & 128x128 Color Video")
    except Exception:
        pass
    plt.subplots_adjust(bottom=0.18, top=0.88)
    im = ax.imshow(state["rgb"], interpolation="nearest")
    ax.set_xticks([])
    ax.set_yticks([])
    title = ax.set_title("Connecting...", fontsize=10, family="monospace")
    tel_txt = fig.text(0.5, 0.11, state["tel"], ha="center", fontsize=8.5, family="monospace", color="darkgreen")

    b_live = Button(fig.add_axes([0.08, 0.03, 0.20, 0.05]), "Live Cam")
    b_tp   = Button(fig.add_axes([0.30, 0.03, 0.22, 0.05]), "Test Pattern")
    b_stop = Button(fig.add_axes([0.54, 0.03, 0.18, 0.05]), "Stop Video")
    b_bay  = Button(fig.add_axes([0.74, 0.03, 0.18, 0.05]), "Bayer: RGGB")

    b_live.on_clicked(lambda _: send_cmd(b"TPOFVON!"))
    b_tp.on_clicked(lambda _: send_cmd(b"TPONVON!"))
    b_stop.on_clicked(lambda _: send_cmd(b"VOFF"))

    bayer_modes = ["RGGB", "BGGR", "GRBG"]
    def toggle_bayer(_):
        idx = (bayer_modes.index(state["bayer"]) + 1) % len(bayer_modes)
        state["bayer"] = bayer_modes[idx]
        b_bay.label.set_text(f"Bayer: {state['bayer']}")
    b_bay.on_clicked(toggle_bayer)

    def on_close(_):
        state["running"] = False
        send_cmd(b"VOFF")
        if state["sock"]:
            try:
                state["sock"].close()
            except Exception:
                pass

    fig.canvas.mpl_connect("close_event", on_close)

    timer = fig.canvas.new_timer(interval=25)
    def update():
        if not state["running"]:
            return
        with lock:
            if state["dirty"]:
                im.set_data(state["rgb"])
                state["dirty"] = False
                title.set_text(f"TCP Live | Frame #{state['seq']} | {state['fps']:.1f} FPS | 128x128 RGB")
            else:
                if state["seq"] == 0:
                    title.set_text(state["status"])
        tel_txt.set_text(state["tel"])
        fig.canvas.draw_idle()

    timer.add_callback(update)
    timer.start()
    plt.show()


def run_gui(ip: str, port: int, bind_ip: str = ""):
    try:
        from PyQt5.QtWidgets import (
            QApplication, QMainWindow, QLabel, QVBoxLayout, QWidget,
            QPushButton, QHBoxLayout, QComboBox
        )
    except ImportError:
        run_gui_matplotlib(ip, port, bind_ip)
        return
    from PyQt5.QtGui import QImage, QPixmap
    from PyQt5.QtCore import Qt, pyqtSignal, QObject

    class TcpWorker(QObject):
        frame_ready = pyqtSignal(np.ndarray, int, float)
        telemetry_ready = pyqtSignal(dict)
        status_msg = pyqtSignal(str)

        def __init__(self):
            super().__init__()
            self.sock = None
            self.running = False
            self.bayer_order = "RGGB"

        def connect_and_run(self):
            self.running = True
            threading.Thread(target=self._loop, daemon=True).start()

        def send_cmd(self, cmd: bytes):
            if self.sock:
                try:
                    self.sock.sendall(cmd)
                except Exception as e:
                    self.status_msg.emit(f"TX err: {e}")

        def stop(self):
            self.running = False
            if self.sock:
                try:
                    self.sock.sendall(b"VOFF")
                    self.sock.close()
                except Exception:
                    pass
                self.sock = None

        def _loop(self):
            while self.running:
                try:
                    self.status_msg.emit(f"Connecting TCP {ip}:{port}...")
                    s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                    s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                    if bind_ip:
                        try:
                            s.bind((bind_ip, 0))
                        except OSError:
                            pass
                    s.settimeout(3.0)
                    s.connect((ip, port))
                    self.sock = s
                    self.status_msg.emit(f"TCP Connected to {ip}:{port}")
                    s.sendall(b"STATVON!")

                    fps_cnt = 0
                    fps = 0.0
                    t_fps = time.time()
                    t_stat = time.time()

                    while self.running:
                        if hasattr(socket, "TCP_QUICKACK"):
                            s.setsockopt(socket.IPPROTO_TCP, socket.TCP_QUICKACK, 1)
                        hdr = recv_exact(s, 8)
                        magic, ptype, flags, seq, plen = struct.unpack("<2sBBHH", hdr)
                        if magic != b"EF":
                            raise ValueError(f"Lost framing: {magic!r}")
                        payload = recv_exact(s, plen)

                        if ptype == 0x01 and plen == 48:
                            self.telemetry_ready.emit(parse_telemetry(payload))
                        elif ptype == 0x02 and plen == FRAME_LEN:
                            raw = np.frombuffer(payload, dtype=np.uint8).reshape((HEIGHT, WIDTH))
                            rgb = debayer_rggb(raw, self.bayer_order)
                            fps_cnt += 1
                            now = time.time()
                            if now - t_fps >= 1.0:
                                fps = fps_cnt / (now - t_fps)
                                fps_cnt = 0
                                t_fps = now
                            self.frame_ready.emit(rgb, seq, fps)

                        if time.time() - t_stat >= 1.0:
                            s.sendall(b"STAT")
                            t_stat = time.time()
                except Exception as e:
                    self.status_msg.emit(f"Disconnected ({e}), retrying...")
                    if self.sock:
                        try:
                            self.sock.close()
                        except Exception:
                            pass
                        self.sock = None
                    time.sleep(1.0)

    class MainWindow(QMainWindow):
        def __init__(self):
            super().__init__()
            self.setWindowTitle("EcoFlexAI T120 — 100M TCP/IP Telemetry & 128x128 Color Video")
            self.resize(620, 680)
            w = QWidget(self)
            self.setCentralWidget(w)
            lay = QVBoxLayout(w)

            self.img_lbl = QLabel("Waiting for TCP video stream...")
            self.img_lbl.setAlignment(Qt.AlignCenter)
            self.img_lbl.setMinimumSize(512, 512)
            self.img_lbl.setStyleSheet("background:#111; color:#aaa; border:2px solid #333;")
            lay.addWidget(self.img_lbl)

            self.stat_lbl = QLabel("Status: Initializing...")
            self.stat_lbl.setStyleSheet("font-family: monospace; font-size: 12px;")
            lay.addWidget(self.stat_lbl)

            self.tel_lbl = QLabel("Telemetry: —")
            self.tel_lbl.setStyleSheet("font-family: monospace; font-size: 11px; color: #2E7D32;")
            lay.addWidget(self.tel_lbl)

            row = QHBoxLayout()
            for label, cmd in [
                ("Live Cam", b"TPOFVON!"),
                ("Test Pattern", b"TPONVON!"),
                ("Stop Video", b"VOFF"),
                ("Poll STAT", b"STAT"),
            ]:
                btn = QPushButton(label)
                btn.clicked.connect(lambda _, c=cmd: self.worker.send_cmd(c))
                row.addWidget(btn)

            self.bayer_cb = QComboBox()
            self.bayer_cb.addItems(["RGGB", "BGGR", "GRBG"])
            self.bayer_cb.currentTextChanged.connect(lambda txt: setattr(self.worker, "bayer_order", txt))
            row.addWidget(self.bayer_cb)
            lay.addLayout(row)

            self.worker = TcpWorker()
            self.worker.frame_ready.connect(self.on_frame)
            self.worker.telemetry_ready.connect(self.on_tel)
            self.worker.status_msg.connect(self.stat_lbl.setText)
            self.worker.connect_and_run()

        def on_frame(self, rgb: np.ndarray, seq: int, fps: float):
            h, w, ch = rgb.shape
            qimg = QImage(rgb.data, w, h, w * ch, QImage.Format_RGB888)
            pix = QPixmap.fromImage(qimg).scaled(512, 512, Qt.KeepAspectRatio, Qt.FastTransformation)
            self.img_lbl.setPixmap(pix)
            self.stat_lbl.setText(f"TCP Live | Frame #{seq} | {fps:.1f} FPS | 128x128 RGB")

        def on_tel(self, t: dict):
            self.tel_lbl.setText(
                f"PHY:{t['phy_speed']}/{t['phy_duplex']} Up={int(t['phy_link_up'])} "
                f"CAM_I2C:{t['cam_i2c_acks']}ok/{t['cam_i2c_nacks']}nack "
                f"CamFPS:{t['cam_fps']} Lines:{t['cam_last_lines']} "
                f"MIPI_ERR:0x{t['mipi_err_sticky']:05X} TCP_RTX:{t['tcp_rtx_cnt']}"
            )

        def closeEvent(self, ev):
            self.worker.stop()
            ev.accept()

    app = QApplication(sys.argv)
    win = MainWindow()
    win.show()
    sys.exit(app.exec_())


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--ip", default=FPGA_IP)
    ap.add_argument("--port", type=int, default=FPGA_PORT)
    ap.add_argument("--bind", default=get_default_bind_ip(), help="Local interface IP to bind (wired enp2s0)")
    ap.add_argument("--cli", action="store_true", help="Headless CLI telemetry + FPS benchmark")
    ap.add_argument("--tp", action="store_true", help="Use synthetic Bayer color test pattern in CLI mode")
    ap.add_argument("--frames", type=int, default=50, help="Number of frames to benchmark in CLI mode")
    args = ap.parse_args()

    if args.cli:
        run_cli(args.ip, args.port, args.tp, args.frames, args.bind)
    else:
        run_gui(args.ip, args.port, args.bind)
