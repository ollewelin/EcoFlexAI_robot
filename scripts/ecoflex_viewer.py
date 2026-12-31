#!/usr/bin/env python3
"""
ecoflex_viewer.py - EcoFlexAI T120 Dual-Camera 100Hz Telemetry & Video Viewer

Architecture:
  - TCP port 5000: Reliable bidirectional control & telemetry (STAT, VON!/VOFF,
    TPON/TPOF, live IMX219 I2C register writes for CAM2 & CAM3).
  - UDP port 5002: High-speed dual 128x128 RAW8 Bayer @ 100 Hz video streams
    with 32-bit hardware microsecond timestamps (ts_us).

Modes:
  python3 scripts/ecoflex_viewer.py                # Dual-camera side-by-side GUI
  python3 scripts/ecoflex_viewer.py --cli          # Headless 100Hz benchmark + telemetry
  python3 scripts/ecoflex_viewer.py --save snap    # Save snap_cam0.png and snap_cam1.png
"""

import argparse
import socket
import struct
import sys
import threading
import time
import numpy as np

FPGA_IP        = "192.168.1.50"
TCP_PORT       = 5000
UDP_VIDEO_PORT = 5002
WIDTH          = 128
HEIGHT         = 128
FRAME_LEN      = WIDTH * HEIGHT
CHUNK_SIZE     = 1024
TOTAL_CHUNKS   = 16


def get_default_bind_ip() -> str:
    return "192.168.1.129"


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
    # 64-byte little-endian dual-cam telemetry struct matching ecoflex_app.sv v2.1
    if len(payload) == 64:
        (
            uptime_ms,
            phy_bmsr, phy_physr,
            phy_flags, phy_addr, cam0_acks, cam0_nacks,
            eth_tx_frames, eth_rx_frames, eth_rx_crc_err,
            cam0_frame_cnt,
            cam0_fps, cam0_last_lines,
            cam0_err_lo, cam0_err_hi, led_ctrl,
            cam1_acks, cam1_nacks, cam1_fps,
            cam1_frame_cnt,
            cam1_last_lines, cam1_err_lo,
            hw_version,
            ts_us,
            tcp_rtx_cnt, app_flags, cam_init_flags,
            tcp_tx_bytes,
        ) = struct.unpack("<IHHBBBBIIIIHHHBB BBHIHHIIHBBI".replace(" ", ""), payload)
        speed_code = (phy_flags >> 3) & 0x3
        return {
            "uptime_ms": uptime_ms,
            "phy_link_up": bool(phy_flags & 0x80),
            "phy_duplex": "FD" if (phy_flags & 0x20) else "HD",
            "phy_speed": {0: "10M", 1: "100M", 2: "1000M"}.get(speed_code, "?"),
            "phy_addr": phy_addr,
            "eth_tx_frames": eth_tx_frames,
            "eth_rx_frames": eth_rx_frames,
            "eth_rx_crc_err": eth_rx_crc_err,
            "cam0_init": bool(cam_init_flags & 0x01),
            "cam0_acks": cam0_acks,
            "cam0_nacks": cam0_nacks,
            "cam0_frame_cnt": cam0_frame_cnt,
            "cam0_fps": cam0_fps,
            "cam0_lines": cam0_last_lines,
            "cam0_mipi_err": cam0_err_lo | ((cam0_err_hi & 0x3) << 16),
            "cam1_init": bool(cam_init_flags & 0x02),
            "cam1_acks": cam1_acks,
            "cam1_nacks": cam1_nacks,
            "cam1_frame_cnt": cam1_frame_cnt,
            "cam1_fps": cam1_fps,
            "cam1_lines": cam1_last_lines,
            "cam1_mipi_err": cam1_err_lo,
            "ts_us": ts_us,
            "hw_version": f"0x{hw_version:08X}",
            "tcp_rtx_cnt": tcp_rtx_cnt,
            "stream_en": bool(app_flags & 0x01),
            "test_pattern_en": bool(app_flags & 0x02),
        }
    raise ValueError(f"Unexpected telemetry payload len={len(payload)}")


def debayer_rggb(raw: np.ndarray, order: str = "RGGB") -> np.ndarray:
    img = raw.astype(np.float32)
    h, w = img.shape
    pad = np.pad(img, 1, mode="reflect")
    r0, r1 = slice(1, h + 1, 2), slice(2, h + 1, 2)
    c0, c1 = slice(1, w + 1, 2), slice(2, w + 1, 2)
    R = np.zeros((h, w), dtype=np.float32)
    G = np.zeros((h, w), dtype=np.float32)
    B = np.zeros((h, w), dtype=np.float32)
    R[0::2, 0::2] = pad[r0, c0]
    G[0::2, 0::2] = 0.25 * (pad[0:h:2, c0] + pad[2:h+2:2, c0] + pad[r0, 0:w:2] + pad[r0, 2:w+2:2])
    B[0::2, 0::2] = 0.25 * (pad[0:h:2, 0:w:2] + pad[0:h:2, 2:w+2:2] + pad[2:h+2:2, 0:w:2] + pad[2:h+2:2, 2:w+2:2])
    G[0::2, 1::2] = pad[r0, c1]
    R[0::2, 1::2] = 0.5 * (pad[r0, 1:w+1:2] + pad[r0, 3:w+3:2])
    B[0::2, 1::2] = 0.5 * (pad[0:h:2, c1] + pad[2:h+2:2, c1])
    G[1::2, 0::2] = pad[r1, c0]
    R[1::2, 0::2] = 0.5 * (pad[1:h+1:2, c0] + pad[3:h+3:2, c0])
    B[1::2, 0::2] = 0.5 * (pad[r1, 0:w:2] + pad[r1, 2:w+2:2])
    B[1::2, 1::2] = pad[r1, c1]
    G[1::2, 1::2] = 0.25 * (pad[1:h+1:2, c1] + pad[3:h+3:2, c1] + pad[r1, 1:w+1:2] + pad[r1, 3:w+3:2])
    R[1::2, 1::2] = 0.25 * (pad[1:h+1:2, 1:w+1:2] + pad[1:h+1:2, 3:w+3:2] + pad[3:h+3:2, 1:w+1:2] + pad[3:h+3:2, 3:w+3:2])
    rgb = np.zeros((h, w, 3), dtype=np.float32)
    if order == "BGGR":
        rgb[:, :, 0], rgb[:, :, 1], rgb[:, :, 2] = B, G, R
    elif order == "GRBG":
        rgb[:, :, 0], rgb[:, :, 1], rgb[:, :, 2] = G, R, B
    else:
        rgb[:, :, 0], rgb[:, :, 1], rgb[:, :, 2] = R, G, B
    return np.clip(rgb, 0, 255).astype(np.uint8)


class DualUdpReceiver:
    """Reassembles 16x1024B UDP chunks per camera into complete 128x128 frames."""
    def __init__(self):
        self.buf = [bytearray(FRAME_LEN), bytearray(FRAME_LEN)]
        self.mask = [0, 0]
        self.seq = [-1, -1]
        self.ts_us = [0, 0]

    def feed(self, pkt: bytes):
        if len(pkt) < 16 or pkt[:2] != b"EV":
            return None
        cam_id, flags, seq, chunk_idx, total_chunks, ts_us, plen, _ = struct.unpack("<BBHBBIHH", pkt[2:16])
        if cam_id not in (0, 1) or total_chunks != TOTAL_CHUNKS or plen != CHUNK_SIZE or len(pkt) < 16 + CHUNK_SIZE:
            return None
        if seq != self.seq[cam_id]:
            self.seq[cam_id] = seq
            self.mask[cam_id] = 0
            self.ts_us[cam_id] = ts_us
        off = chunk_idx * CHUNK_SIZE
        self.buf[cam_id][off:off + CHUNK_SIZE] = pkt[16:16 + CHUNK_SIZE]
        self.mask[cam_id] |= (1 << chunk_idx)
        if self.mask[cam_id] == (1 << TOTAL_CHUNKS) - 1:
            self.mask[cam_id] = 0
            raw = np.frombuffer(bytes(self.buf[cam_id]), dtype=np.uint8).reshape((HEIGHT, WIDTH))
            return cam_id, seq, ts_us, flags, raw
        return None


def make_udp_socket(bind_ip: str = "") -> socket.socket:
    us = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    us.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    us.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4 * 1024 * 1024)
    us.bind((bind_ip or "0.0.0.0", UDP_VIDEO_PORT))
    us.settimeout(0.5)
    return us


def request_telemetry(tsock: socket.socket) -> dict:
    tsock.sendall(b"STAT")
    hdr = recv_exact(tsock, 8)
    magic, ptype, flags, seq, plen = struct.unpack("<2sBBHH", hdr)
    assert magic == b"EF" and ptype == 0x01, f"Bad telemetry header: {hdr!r}"
    return parse_telemetry(recv_exact(tsock, plen))


def run_cli(ip: str, tcp_port: int, bind_ip: str, tp: bool, duration: float, save_prefix: str):
    usock = make_udp_socket("")
    tsock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    tsock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    if bind_ip:
        try:
            tsock.bind((bind_ip, 0))
        except OSError:
            pass
    tsock.settimeout(5.0)
    print(f"[*] Connecting TCP {ip}:{tcp_port} (UDP video port {UDP_VIDEO_PORT})...")
    tsock.connect((ip, tcp_port))
    print("[+] Telemetry:", request_telemetry(tsock))

    tsock.sendall(b"TPONVON!" if tp else b"TPOFVON!")
    rx = DualUdpReceiver()
    counts = [0, 0]
    last_raw = [None, None]
    last_ts = [0, 0]
    t0 = time.time()
    while time.time() - t0 < duration:
        try:
            pkt, _ = usock.recvfrom(2048)
        except socket.timeout:
            continue
        res = rx.feed(pkt)
        if res is not None:
            cid, seq, ts_us, flags, raw = res
            counts[cid] += 1
            last_raw[cid] = raw
            last_ts[cid] = ts_us
    dt = time.time() - t0
    tsock.sendall(b"VOFF")
    tel = request_telemetry(tsock)
    tsock.close()
    usock.close()

    total_bytes = (counts[0] + counts[1]) * FRAME_LEN
    print(f"[+] Duration: {dt:.2f}s | CAM2 (cam0): {counts[0]/dt:.1f} FPS ({counts[0]} frames, ts={last_ts[0]} us)")
    print(f"[+] Duration: {dt:.2f}s | CAM3 (cam1): {counts[1]/dt:.1f} FPS ({counts[1]} frames, ts={last_ts[1]} us)")
    print(f"[+] Combined UDP throughput: {total_bytes/dt/1e6:.2f} MB/s ({total_bytes*8/dt/1e6:.1f} Mbit/s payload)")
    print(f"[+] Final Telemetry: {tel}")

    if save_prefix:
        from PIL import Image
        for cid, name in [(0, "cam0_CAM2"), (1, "cam1_CAM3")]:
            if last_raw[cid] is not None:
                rgb = debayer_rggb(last_raw[cid], "RGGB")
                out_path = f"{save_prefix}_{name}.png"
                Image.fromarray(rgb, "RGB").resize((512, 512), Image.NEAREST).save(out_path)
                print(f"[+] Saved {out_path} (min={last_raw[cid].min()}, max={last_raw[cid].max()}, mean={last_raw[cid].mean():.1f})")


def run_gui(ip: str, tcp_port: int, bind_ip: str):
    import matplotlib.pyplot as plt
    from matplotlib.widgets import Button

    state = {
        "running": True,
        "sock": None,
        "rgb": [np.zeros((HEIGHT, WIDTH, 3), dtype=np.uint8),
                np.zeros((HEIGHT, WIDTH, 3), dtype=np.uint8)],
        "seq": [0, 0],
        "fps": [0.0, 0.0],
        "ts_us": [0, 0],
        "bayer": "RGGB",
        "status": f"Connecting TCP {ip}:{tcp_port}...",
        "tel": "Telemetry: waiting...",
        "dirty": [False, False],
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
                s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                if bind_ip:
                    try:
                        s.bind((bind_ip, 0))
                    except OSError:
                        pass
                s.settimeout(4.0)
                s.connect((ip, tcp_port))
                state["sock"] = s
                state["status"] = f"Connected {ip}:{tcp_port}"
                s.sendall(b"STATTPOFVON!")
                while state["running"]:
                    hdr = recv_exact(s, 8)
                    magic, ptype, flags, seq, plen = struct.unpack("<2sBBHH", hdr)
                    if magic != b"EF":
                        raise ValueError(f"Bad TCP magic: {magic!r}")
                    payload = recv_exact(s, plen)
                    if ptype == 0x01 and plen == 64:
                        t = parse_telemetry(payload)
                        state["tel"] = (
                            f"PHY:{t['phy_speed']}/{t['phy_duplex']} | "
                            f"CAM2 I2C:{t['cam0_acks']}ok/{t['cam0_nacks']}nk ({t['cam0_fps']}Hz) | "
                            f"CAM3 I2C:{t['cam1_acks']}ok/{t['cam1_nacks']}nk ({t['cam1_fps']}Hz) | "
                            f"CRC:{t['eth_rx_crc_err']}"
                        )
                    time.sleep(0.01)
            except Exception as e:
                state["status"] = f"Reconnecting ({e})..."
                if state["sock"]:
                    try:
                        state["sock"].close()
                    except Exception:
                        pass
                    state["sock"] = None
                time.sleep(1.0)

    def stat_poller():
        while state["running"]:
            time.sleep(1.0)
            if state["sock"]:
                send_cmd(b"STAT")

    def udp_loop():
        usock = make_udp_socket("")
        rx = DualUdpReceiver()
        cnt = [0, 0]
        t_fps = time.time()
        while state["running"]:
            try:
                pkt, _ = usock.recvfrom(2048)
            except socket.timeout:
                continue
            except Exception:
                continue
            res = rx.feed(pkt)
            if res is not None:
                cid, seq, ts_us, flags, raw = res
                cnt[cid] += 1
                rgb = debayer_rggb(raw, state["bayer"])
                now = time.time()
                if now - t_fps >= 1.0:
                    dt = now - t_fps
                    state["fps"][0] = cnt[0] / dt
                    state["fps"][1] = cnt[1] / dt
                    cnt = [0, 0]
                    t_fps = now
                with lock:
                    state["rgb"][cid] = rgb
                    state["seq"][cid] = seq
                    state["ts_us"][cid] = ts_us
                    state["dirty"][cid] = True
        usock.close()

    threading.Thread(target=tcp_loop, daemon=True).start()
    threading.Thread(target=stat_poller, daemon=True).start()
    threading.Thread(target=udp_loop, daemon=True).start()

    fig, (ax0, ax1) = plt.subplots(1, 2, figsize=(11.5, 6.2))
    try:
        fig.canvas.manager.set_window_title("EcoFlexAI T120 — Dual 128x128 100Hz Cameras (UDP 5002 + TCP 5000)")
    except Exception:
        pass
    plt.subplots_adjust(bottom=0.20, top=0.86, left=0.04, right=0.96, wspace=0.08)

    im0 = ax0.imshow(state["rgb"][0], interpolation="nearest")
    im1 = ax1.imshow(state["rgb"][1], interpolation="nearest")
    for ax in (ax0, ax1):
        ax.set_xticks([])
        ax.set_yticks([])
    t0 = ax0.set_title("CAM2 (MIPI_RX0) — waiting...", fontsize=10, family="monospace")
    t1 = ax1.set_title("CAM3 (MIPI_RX1) — waiting...", fontsize=10, family="monospace")
    tel_txt = fig.text(0.5, 0.11, state["tel"], ha="center", fontsize=9, family="monospace", color="darkgreen")

    b_live = Button(fig.add_axes([0.16, 0.03, 0.15, 0.05]), "Live Cams")
    b_tp   = Button(fig.add_axes([0.33, 0.03, 0.16, 0.05]), "Test Pattern")
    b_stop = Button(fig.add_axes([0.51, 0.03, 0.14, 0.05]), "Stop Video")
    b_bay  = Button(fig.add_axes([0.67, 0.03, 0.16, 0.05]), "Bayer: RGGB")

    b_live.on_clicked(lambda _: send_cmd(b"TPOFVON!"))
    b_tp.on_clicked(lambda _: send_cmd(b"TPONVON!"))
    b_stop.on_clicked(lambda _: send_cmd(b"VOFF"))
    bayer_modes = ["RGGB", "BGGR", "GRBG"]
    def toggle_bayer(_):
        state["bayer"] = bayer_modes[(bayer_modes.index(state["bayer"]) + 1) % len(bayer_modes)]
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
            if state["dirty"][0]:
                im0.set_data(state["rgb"][0])
                state["dirty"][0] = False
                t0.set_text(f"CAM2 (MIPI0) | #{state['seq'][0]} | {state['fps'][0]:.1f} FPS | ts={state['ts_us'][0]}us")
            if state["dirty"][1]:
                im1.set_data(state["rgb"][1])
                state["dirty"][1] = False
                t1.set_text(f"CAM3 (MIPI1) | #{state['seq'][1]} | {state['fps'][1]:.1f} FPS | ts={state['ts_us'][1]}us")
        tel_txt.set_text(state["tel"])
        fig.canvas.draw_idle()

    timer.add_callback(update)
    timer.start()
    plt.show()


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--ip", default=FPGA_IP)
    ap.add_argument("--port", type=int, default=TCP_PORT)
    ap.add_argument("--bind", default=get_default_bind_ip())
    ap.add_argument("--cli", action="store_true")
    ap.add_argument("--tp", action="store_true")
    ap.add_argument("--duration", type=float, default=3.0)
    ap.add_argument("--save", default="", help="Save snapshot PNG prefix in CLI mode")
    args = ap.parse_args()
    if args.cli:
        run_cli(args.ip, args.port, args.bind, args.tp, args.duration, args.save)
    else:
        run_gui(args.ip, args.port, args.bind)
