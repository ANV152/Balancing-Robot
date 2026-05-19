#!/usr/bin/env python3
import argparse
import sys
import threading
import time
import csv
import queue
import re
from collections import deque

try:
    import serial
    import serial.tools.list_ports
except Exception as e:
    print("Missing pyserial. Install dependencies with: pip install -r scripts/requirements.txt")
    raise

try:
    import matplotlib.pyplot as plt
    import matplotlib.animation as animation
except Exception as e:
    print("Missing matplotlib. Install dependencies with: pip install -r scripts/requirements.txt")
    raise

FLOAT_RE = re.compile(r"[-+]?(?:\d*\.\d+|\d+\.?)(?:[eE][-+]?\d+)?")


def list_ports():
    ports = serial.tools.list_ports.comports()
    for p in ports:
        print(f"{p.device}\t{p.description}")


class SerialReader(threading.Thread):
    def __init__(self, ser, out_queue, stop_event, parse_floats=True):
        super().__init__(daemon=True)
        self.ser = ser
        self.out_queue = out_queue
        self.stop_event = stop_event
        self.parse_floats = parse_floats

    def run(self):
        while not self.stop_event.is_set():
            try:
                raw = self.ser.readline()
            except Exception:
                break
            if not raw:
                continue
            try:
                line = raw.decode(errors='ignore').strip()
            except Exception:
                continue
            if not line:
                continue
            parts = re.split('[,\s]+', line)
            values = []
            for p in parts:
                if p == '':
                    continue
                m = FLOAT_RE.search(p)
                if m:
                    try:
                        values.append(float(m.group(0)))
                    except Exception:
                        pass
            if not values:
                continue
            self.out_queue.put(values)


def main():
    parser = argparse.ArgumentParser(description='Read numeric CSV/space-separated lines from serial and plot live')
    parser.add_argument('--port', '-p', default=None, help='Serial port (e.g., COM3)')
    parser.add_argument('--baud', '-b', type=int, default=115200, help='Baud rate (default 115200)')
    parser.add_argument('--buffer', type=int, default=300, help='Number of samples to keep in the plot')
    parser.add_argument('--save', '-s', default=None, help='Optional CSV path to save incoming data')
    parser.add_argument('--names', default=None, help='Comma-separated column names (optional)')
    parser.add_argument('--list-ports', action='store_true', help='List available serial ports and exit')
    args = parser.parse_args()

    if args.list_ports:
        list_ports()
        return

    if not args.port:
        print('No port given. Use --port COM3 or run with --list-ports to enumerate ports.')
        list_ports()
        return

    try:
        ser = serial.Serial(args.port, args.baud, timeout=1)
    except Exception as e:
        print(f'Failed to open serial port {args.port}: {e}')
        return

    q = queue.Queue()
    stop_event = threading.Event()

    reader = SerialReader(ser, q, stop_event)
    reader.start()

    csv_file = None
    csv_writer = None
    if args.save:
        try:
            csv_file = open(args.save, 'w', newline='')
            csv_writer = csv.writer(csv_file)
        except Exception as e:
            print(f'Could not open save file {args.save}: {e}')
            csv_file = None
            csv_writer = None

    fig, ax = plt.subplots()

    cols = None
    deques = []
    lines = []

    maxlen = args.buffer

    if args.names:
        cols = [n.strip() for n in args.names.split(',') if n.strip()]

    def init_plot(ncols):
        ax.clear()
        ax.set_title(f"Serial live plot ({args.port} @ {args.baud})")
        ax.set_xlabel('samples')
        ax.set_ylabel('value')
        ax.grid(True)
        nonlocal lines
        lines = []
        for i in range(ncols):
            ln, = ax.plot([], [], label=(cols[i] if cols and i < len(cols) else f'col{i}'))
            lines.append(ln)
        ax.legend(loc='upper right')

    def update(frame):
        nonlocal cols, deques, lines
        updated = False
        while True:
            try:
                values = q.get_nowait()
            except queue.Empty:
                break
            if deques == []:
                n = len(values)
                deques = [deque(maxlen=maxlen) for _ in range(n)]
                if not cols:
                    cols = [f'col{i}' for i in range(n)]
                init_plot(n)
                if csv_writer:
                    csv_writer.writerow(cols)
            if csv_writer:
                csv_writer.writerow(values)
                csv_file.flush()
            for i, v in enumerate(values):
                if i < len(deques):
                    deques[i].append(v)
            updated = True

        if not updated:
            return lines

        x = range(-maxlen+1, 1) if maxlen>0 else range(0)
        for i, ln in enumerate(lines):
            y = list(deques[i])
            if len(y) < maxlen:
                x_display = range(-len(y)+1, 1)
            else:
                x_display = x
            ln.set_data(list(x_display), y)
        ax.relim()
        ax.autoscale_view()
        return lines

    ani = animation.FuncAnimation(fig, update, interval=100, blit=False)

    try:
        plt.show()
    except KeyboardInterrupt:
        pass
    finally:
        stop_event.set()
        try:
            ser.close()
        except Exception:
            pass
        if csv_file:
            csv_file.close()


if __name__ == '__main__':
    main()
