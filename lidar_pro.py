"""RPLIDAR C1 native binary scan viewer for Raspberry Pi + Windows.
Install on Windows: py -m pip install numpy paramiko pyqtgraph PyQt6
Run: py lidar_pro.py [--port /dev/ttyUSB0] [--range 6]
The first run builds a small separate native SDK streamer on the Pi.
"""
import argparse
import csv
import hashlib
import math
import shlex
import struct
import threading
import time
from collections import deque
from pathlib import Path

import numpy as np

HOST = 'freakyberry.local'
USERNAME = 'freakyteam'
BAUD = 460800
MAGIC = b'LDR1'
HEADER = struct.Struct('<4sIII')  # magic, point count, sequence, source interval us
NODE = np.dtype([('angle', '<u2'), ('distance', '<u4'), ('quality', 'u1')])

# Original small streamer using the public Slamtec SDK, not the console demo.
CPP = r'''
#include "sl_lidar.h"
#include "sl_lidar_driver.h"
#include <cstdio>
#include <cstdint>
#include <cstdlib>
#include <memory>
#include <vector>
#include <chrono>
#include <csignal>
#include <poll.h>
#include <unistd.h>
using namespace sl;
static volatile sig_atomic_t stopping = 0;
static void stop_signal(int) { stopping = 1; }
static bool stop_requested() {
    if (stopping) return true;
    pollfd p = {STDIN_FILENO, POLLIN, 0};
    if (poll(&p, 1, 0) > 0 && (p.revents & (POLLIN | POLLHUP | POLLERR | POLLNVAL))) return true;
    return false;
}
static void u16(std::vector<uint8_t>& out, uint16_t n) {
    out.push_back(n & 255); out.push_back((n >> 8) & 255);
}
static void u32(std::vector<uint8_t>& out, uint32_t n) {
    for (int i = 0; i < 4; ++i) out.push_back((n >> (8*i)) & 255);
}
int main(int argc, char** argv) {
    if (argc != 3) { std::fprintf(stderr, "Usage: streamer port baud\n"); return 2; }
    std::signal(SIGINT, stop_signal);
    std::signal(SIGTERM, stop_signal);
    std::signal(SIGHUP, stop_signal);
    std::signal(SIGPIPE, SIG_IGN);
    std::unique_ptr<IChannel> channel(*createSerialPortChannel(argv[1], std::strtoul(argv[2], nullptr, 10)));
    std::unique_ptr<ILidarDriver> lidar(*createLidarDriver());
    if (!channel || !lidar || !SL_IS_OK(lidar->connect(channel.get()))) {
        std::fprintf(stderr, "Cannot open %s. Check USB, permissions and other scanning programs.\n", argv[1]); return 3;
    }
    sl_lidar_response_device_info_t info;
    if (!SL_IS_OK(lidar->getDeviceInfo(info))) {
        std::fprintf(stderr, "LiDAR did not respond at selected baud rate.\n"); return 4;
    }
    sl_lidar_response_device_health_t health;
    if (!SL_IS_OK(lidar->getHealth(health)) || health.status == SL_LIDAR_STATUS_ERROR) {
        std::fprintf(stderr, "LiDAR health check failed.\n"); return 5;
    }
    lidar->setMotorSpeed();
    LidarScanMode mode;
    if (!SL_IS_OK(lidar->startScan(false, true, 0, &mode))) {
        std::fprintf(stderr, "Cannot start typical scan mode.\n"); lidar->stop(); lidar->setMotorSpeed(0); return 6;
    }
    std::fprintf(stderr, "Scanning in typical mode: %s\n", mode.scan_mode);
    sl_lidar_response_measurement_node_hq_t nodes[8192];
    std::vector<uint8_t> frame;
    frame.reserve(16 + 8192*7);
    uint32_t sequence = 0;
    unsigned failures = 0;
    auto previous = std::chrono::steady_clock::now();
    while (!stop_requested()) {
        size_t count = sizeof(nodes)/sizeof(nodes[0]);
        if (!SL_IS_OK(lidar->grabScanDataHq(nodes, count, 500))) {
            if (++failures >= 10) { std::fprintf(stderr, "No scan data for several seconds. Check USB/power.\n"); break; }
            continue;
        }
        failures = 0;
        if (count == 0 || count > 8192) continue;
        auto now = std::chrono::steady_clock::now();
        uint32_t interval = static_cast<uint32_t>(std::chrono::duration_cast<std::chrono::microseconds>(now-previous).count());
        previous = now;
        frame.clear();
        frame.insert(frame.end(), {'L','D','R','1'});
        u32(frame, static_cast<uint32_t>(count));
        u32(frame, ++sequence);
        u32(frame, interval);
        for (size_t i = 0; i < count; ++i) {
            u16(frame, nodes[i].angle_z_q14);
            u32(frame, nodes[i].dist_mm_q2);
            frame.push_back(nodes[i].quality);
        }
        if (std::fwrite(frame.data(), 1, frame.size(), stdout) != frame.size() || std::fflush(stdout) != 0) break;
    }
    lidar->stop();
    lidar->setMotorSpeed(0);
    return 0;
}
'''


def frames(chunks):
    """Decode exact complete scan frames regardless of SSH chunk boundaries."""
    buf = bytearray()
    for chunk in chunks:
        buf.extend(chunk)
        while True:
            start = buf.find(MAGIC)
            if start < 0:
                if len(buf) > 3:
                    del buf[:-3]
                break
            if start:
                del buf[:start]
            if len(buf) < HEADER.size:
                break
            _, count, seq, interval = HEADER.unpack_from(buf)
            if not 0 < count <= 8192:
                del buf[:1]
                continue
            size = HEADER.size + count * NODE.itemsize
            if len(buf) < size:
                break
            payload = bytes(buf[HEADER.size:size])
            del buf[:size]
            raw = np.frombuffer(payload, dtype=NODE)
            # Fixed point formats from the SDK. Keep genuine samples only.
            valid = (raw['distance'] > 0) & (raw['quality'] > 0)
            angle = raw['angle'][valid].astype(np.float32) * (2*np.pi/65536)
            radius = raw['distance'][valid].astype(np.float32) / 4000.0
            quality = raw['quality'][valid] >> 2
            yield seq, interval, count, angle, radius, quality


def checked_command(client, command):
    _, out, err = client.exec_command(command, timeout=120)
    # Compiler output is normally small; combine its stderr with stdout in command.
    result = out.read().decode('utf-8', 'replace')
    errors = err.read().decode('utf-8', 'replace')
    code = out.channel.recv_exit_status()
    if code:
        raise RuntimeError(f'Pi command failed ({code}):\n{result}{errors}')
    return result


def prepare(client):
    digest = hashlib.sha256(CPP.encode()).hexdigest()[:16]
    directory = '.cache/lidar_pro/' + digest
    checked_command(client, f'mkdir -p {directory}')
    with client.open_sftp() as sftp:
        try:
            sftp.stat(directory + '/streamer')
            print('Using existing native streamer.')
            return directory + '/streamer'
        except FileNotFoundError:
            pass
        with sftp.open(directory + '/streamer.cpp', 'w') as f:
            f.write(CPP)
    print('Building native C++ streamer on Raspberry Pi (first run only)...', flush=True)
    command = (f'g++ -std=c++11 -O3 -pthread -I"$HOME/rplidar_sdk/sdk/include" '
               f'{directory}/streamer.cpp "$HOME/rplidar_sdk/output/Linux/Release/libsl_lidar_sdk.a" '
               f'-lrt -o {directory}/streamer.tmp 2>&1 && mv {directory}/streamer.tmp {directory}/streamer')
    checked_command(client, command)
    return directory + '/streamer'


def main():
    import paramiko
    import pyqtgraph as pg
    from pyqtgraph.Qt import QtCore, QtWidgets
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host', default=HOST)
    parser.add_argument('--user', default=USERNAME)
    parser.add_argument('--port', default='/dev/ttyUSB0')
    parser.add_argument('--range', type=float, default=6.0, dest='radius')
    args = parser.parse_args()
    if not 0.25 <= args.radius <= 20:
        parser.error('--range must be between 0.25 and 20 meters')
    client = paramiko.SSHClient()
    client.load_system_host_keys()
    client.set_missing_host_key_policy(paramiko.RejectPolicy())
    viewer_key = Path.home() / '.ssh' / 'id_ed25519_lidar'
    channel = None
    thread = None
    stop = threading.Event()
    ended = threading.Event()
    latest = deque(maxlen=1)
    messages = deque(maxlen=1)
    try:
        client.connect(
            args.host,
            username=args.user,
            key_filename=str(viewer_key) if viewer_key.is_file() else None,
            timeout=15,
            banner_timeout=15,
            auth_timeout=15,
        )
        client.get_transport().set_keepalive(10)
        executable = prepare(client)
        channel = client.get_transport().open_session(timeout=15)
        channel.exec_command('exec ' + shlex.quote('./'+executable) + ' ' + shlex.quote(args.port) + f' {BAUD}')
        # No pseudo-terminal: binary data is never transformed into text.
        channel.settimeout(0.25)

        def diagnostics():
            while not stop.is_set():
                try:
                    block = channel.recv_stderr(4096)
                    if not block:
                        break
                    msg = block.decode('utf-8', 'replace').strip()
                    if msg:
                        print(msg, flush=True)
                        messages.append(msg)
                except TimeoutError:
                    continue
                except Exception:
                    break

        def chunks():
            while not stop.is_set():
                try:
                    block = channel.recv(65536)
                    if not block:
                        return
                    yield block
                except TimeoutError:
                    continue

        def reader():
            try:
                intervals = deque(maxlen=20)
                for seq, period, count, angle, radius, quality in frames(chunks()):
                    if 10000 < period < 1000000 and seq > 1:
                        intervals.append(period)
                    hz = 1e6 / (sum(intervals)/len(intervals)) if intervals else 0.0
                    x = radius * np.sin(angle)
                    y = radius * np.cos(angle)
                    latest.append((seq, time.monotonic(), hz, count, angle, radius, quality, x, y))
            except Exception as exc:
                if not stop.is_set():
                    messages.append(str(exc))
                    print('Reader error:', exc)
            finally:
                ended.set()

        threading.Thread(target=diagnostics, daemon=True).start()
        thread = threading.Thread(target=reader, daemon=True)
        thread.start()

        pg.setConfigOptions(antialias=False, background='#171a1e', foreground='#b9c0ca')
        app = pg.mkQApp('C1 Live Scan')
        win = QtWidgets.QWidget()
        win.setWindowTitle('RPLIDAR C1 | Live scan viewer')
        win.resize(1050, 850)
        layout = QtWidgets.QVBoxLayout(win)
        tools = QtWidgets.QHBoxLayout()
        layout.addLayout(tools)
        title = QtWidgets.QLabel('RPLIDAR C1  /  Native SDK')
        title.setStyleSheet('font-weight: bold; font-size: 15px;')
        tools.addWidget(title)
        tools.addStretch()
        tools.addWidget(QtWidgets.QLabel('Range (m)'))
        range_box = QtWidgets.QDoubleSpinBox()
        range_box.setRange(0.25, 20)
        range_box.setSingleStep(0.5)
        range_box.setValue(args.radius)
        tools.addWidget(range_box)
        tools.addWidget(QtWidgets.QLabel('Point size'))
        size_box = QtWidgets.QSpinBox()
        size_box.setRange(1, 10)
        size_box.setValue(3)
        tools.addWidget(size_box)
        reset = QtWidgets.QPushButton('Center')
        pause = QtWidgets.QPushButton('Freeze display')
        pause.setCheckable(True)
        save = QtWidgets.QPushButton('Save scan CSV')
        for widget in (reset, pause, save):
            tools.addWidget(widget)
        plot = pg.PlotWidget()
        layout.addWidget(plot, 1)
        plot.setAspectLocked(True)
        plot.hideAxis('left')
        plot.hideAxis('bottom')
        plot.setMenuEnabled(False)
        plot.enableAutoRange(x=False, y=False)
        status = QtWidgets.QLabel('Waiting for scan data...')
        cursor = QtWidgets.QLabel('Move cursor over scan to read angle and distance.')
        layout.addWidget(status)
        layout.addWidget(cursor)
        grid = []
        a = np.linspace(0, 2*np.pi, 361)
        grid_pen = pg.mkPen('#424950', width=1)
        brush = pg.mkBrush('#ff5151')
        cloud = pg.ScatterPlotItem(size=3, pen=None, brush=brush, pxMode=True)
        cloud.setZValue(5)
        plot.addItem(cloud)
        origin = pg.ScatterPlotItem([0], [0], size=7, pen=None, brush='w')
        origin.setZValue(6)
        plot.addItem(origin)

        def reset_grid():
            for item in grid:
                plot.removeItem(item)
            grid.clear()
            r = range_box.value()
            for i in range(1, 5):
                d = i*r/4
                grid.append(plot.plot(d*np.sin(a), d*np.cos(a), pen=grid_pen))
                label = pg.TextItem(f'{d:g} m', color='#a3aab3', anchor=(0, 1))
                label.setPos(0, d)
                plot.addItem(label)
                grid.append(label)
            for degrees in range(0, 360, 30):
                theta = math.radians(degrees)
                x, y = r*math.sin(theta), r*math.cos(theta)
                grid.append(plot.plot([0, x], [0, y], pen=grid_pen))
                label = pg.TextItem(f'{degrees}\u00b0', color='#a3aab3', anchor=(0.5, 0.5))
                label.setPos(x*1.08, y*1.08)
                plot.addItem(label)
                grid.append(label)
            plot.setRange(xRange=(-r*1.17, r*1.17), yRange=(-r*1.17, r*1.17), padding=0)

        reset_grid()
        range_box.valueChanged.connect(lambda _: reset_grid())
        reset.clicked.connect(reset_grid)
        displayed = None
        last_seq = -1
        last_status = 0.0

        def draw_scan(scan):
            cloud.setData(x=scan[7], y=scan[8], size=size_box.value(), pen=None, brush=brush)

        def update():
            nonlocal displayed, last_seq, last_status
            now = time.monotonic()
            if latest and not pause.isChecked():
                scan = latest[-1]
                if scan[0] != last_seq:
                    draw_scan(scan)
                    displayed, last_seq = scan, scan[0]
            if now-last_status < 0.2:
                return
            last_status = now
            if ended.is_set():
                status.setText('Stream stopped. ' + (messages[-1] if messages else 'Check USB connection and PowerShell.'))
            elif not latest:
                status.setText(messages[-1] if messages else 'Waiting for scan data...')
            else:
                seq, stamp, hz, count, angle, radius, quality, x, y = latest[-1]
                age = (now-stamp)*1000
                state = 'FROZEN' if pause.isChecked() else ('STALE' if age > 1000 else 'LIVE')
                status.setText(f'{state}   |   {hz:.2f} Hz ({hz*60:.0f} RPM)   |   {len(x)}/{count} valid points   |   Latest received {age:.0f} ms ago   |   Frame {seq}')

        def move(pos):
            if plot.sceneBoundingRect().contains(pos):
                p = plot.getViewBox().mapSceneToView(pos)
                deg = math.degrees(math.atan2(p.x(), p.y())) % 360
                cursor.setText(f'Cursor: {deg:.1f}\u00b0   {math.hypot(p.x(), p.y()):.3f} m   |   Scroll to zoom, drag to pan')

        def save_scan():
            if displayed is None:
                return
            path, _ = QtWidgets.QFileDialog.getSaveFileName(win, 'Save displayed scan', 'scan.csv', 'CSV (*.csv)')
            if not path:
                return
            _, _, _, _, angle, radius, quality, x, y = displayed
            try:
                with open(path, 'w', newline='') as f:
                    writer = csv.writer(f)
                    writer.writerow(['angle_deg', 'distance_mm', 'quality', 'x_m', 'y_m'])
                    writer.writerows(zip(np.degrees(angle), radius*1000, quality, x, y))
            except OSError as exc:
                QtWidgets.QMessageBox.warning(win, 'Could not save', str(exc))

        size_box.valueChanged.connect(lambda _: draw_scan(displayed) if displayed is not None else None)
        save.clicked.connect(save_scan)
        plot.scene().sigMouseMoved.connect(move)
        timer = QtCore.QTimer()
        timer.timeout.connect(update)
        timer.start(16)
        win.show()
        pg.exec()
        timer.stop()
    except paramiko.AuthenticationException:
        print(f'SSH key authentication failed for {args.user}@{args.host}.')
        print(f'Install the public key for {viewer_key} on the Raspberry Pi, '
              'or use an authorized key from your SSH agent.')
    except Exception as exc:
        print('Viewer error:', exc)
        print('Check the Pi SSH connection, SDK build, USB port and that other viewers are closed.')
    finally:
        stop.set()
        if channel is not None:
            try:
                channel.send(b'q')
                channel.shutdown_write()
                until = time.monotonic() + 2
                while not channel.exit_status_ready() and time.monotonic() < until:
                    time.sleep(0.05)
            except Exception:
                pass
            channel.close()
        client.close()
        if thread is not None:
            thread.join(timeout=1)


if __name__ == '__main__':
    main()
