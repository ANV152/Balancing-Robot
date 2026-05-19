#!/usr/bin/env python3
"""
Minimal live serial plotter for numeric lines from ESP32.
- No classes, no file saving.
- Reads lines containing one or more numeric values (comma/space separated).
"""
import argparse
import collections
import queue
import re
import threading
import time

try:
    import serial
    import serial.tools.list_ports
except Exception:
    print("Missing pyserial. Install with: pip install pyserial")
    raise

try:
    import matplotlib.pyplot as plt
    import matplotlib.animation as animation
except Exception:
    print("Missing matplotlib. Install with: pip install matplotlib")
    raise

FLOAT_RE = re.compile(r"[-+]?(?:\d*\.\d+|\d+\.?)(?:[eE][-+]?\d+)?")


def list_ports():
    ports = serial.tools.list_ports.comports()
    for p in ports:
        print(f"{p.device}\t{p.description}")


def read_serial(ser, q, stop_event):
    """Background reader: read lines, parse floats, push lists to queue.
    Expects lines with at least two numeric values; extra values are ignored.
    The first value is treated as Angle, the second as PID Output.
    """
    while not stop_event.is_set():
        try:
            line = ser.readline()
        except Exception:
            break
        if not line:
            continue
        try:
            s = line.decode(errors='ignore').strip()
        except Exception:
            continue
        if not s:
            continue
        parts = re.split(' ', s)
        label= []
        values = []
        for p in parts:
            if p == '':
                continue
            p_parts = re.split(':', p)
            label.append(p_parts[0])          
            m = FLOAT_RE.search(p)
            if m:
                try:
                    values.append(float(m.group(0)))
                except Exception:
                    pass
        # Keep only the first two values (Angle, PID Output)
        if len(values) >= 2:
            q.put(values[:2])


def main():
    parser = argparse.ArgumentParser(description='Live plot numeric serial data (simple)')
    parser.add_argument('--port', '-p', default=None, help='Serial port (e.g., COM3)')
    parser.add_argument('--baud', '-b', type=int, default=115200, help='Baud rate')
    parser.add_argument('--buffer', type=int, default=1000, help='Samples to keep in the plot')
    parser.add_argument('--list-ports', action='store_true', help='List available serial ports and exit')
    args = parser.parse_args()

    if args.list_ports:
        list_ports()
        return

    if not args.port:
        print('No --port provided. Run with --list-ports to find a port.')
        list_ports()
        return

    try:
        ser = serial.Serial(args.port, args.baud, timeout=1)
    except Exception as e:
        print(f'Could not open {args.port}: {e}')
        return

    q = queue.Queue()
    stop_event = threading.Event()
    t = threading.Thread(target=read_serial, args=(ser, q, stop_event), daemon=True)
    t.start()

    maxlen = args.buffer
    deques = []

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(10, 8))
    lines = []
    y_abs_max_seen = [1.0, 1.0]  # Track per subplot
    margin_factor = 0.05  # 5% top/bottom headroom

    def init_plot(n):
        ax1.clear()
        ax2.clear()
        ax1.set_title(f'Angle ({args.port} @ {args.baud})')
        ax1.set_xlabel('samples')
        ax1.set_ylabel('Angle')
        ax1.set_ylim(-5, 5)  # Fixed Y-axis range for angle
        ax1.set_xlim(-maxlen + 1, 1)
        ax1.grid(True)
        ax2.set_title(f'PID Output ({args.port} @ {args.baud})')
        ax2.set_xlabel('samples')
        ax2.set_ylabel('PID Output')
        ax2.set_xlim(-maxlen + 1, 1)
        ax2.set_prop_cycle ('color',["red"])
        ax2.grid(True)
        nonlocal lines
        lines = []
        axes = [ax1, ax2]
        labels = ['Angle', 'PID Output']
        for i in range(n):
            ax = axes[i] if i < len(axes) else ax1
            ln, = ax.plot([], [], label=labels[i] if i < len(labels) else f'col{i}')
            lines.append(ln)
            ax.legend(loc='upper right')
            ax.set_xlim(-maxlen + 1, 1)

    def update(frame):
        updated = False
        nonlocal deques, lines, y_abs_max_seen
        # Drain queue
        while True:
            try:
                values = q.get_nowait()
            except queue.Empty:
                break
            if not deques:
                # First packet: create deques and plot lines
                deques = [collections.deque(maxlen=maxlen) for _ in range(2)]
                init_plot(2)
            for i, v in enumerate(values):
                if i < len(deques):
                    deques[i].append(v)
            updated = True

        if not updated:
            return lines

        # Prepare x axis to show newest samples on the right
        axes = [ax1, ax2]
        for i, ln in enumerate(lines):
            y = list(deques[i])
            x = list(range(-len(y) + 1, 1))
            ln.set_data(x, y)
            # Only apply dynamic Y-limits to PID Output (index 1)
            if i == 1:  # PID Output
                current_abs_max = 0.0
                if y:
                    current_abs_max = max(abs(v) for v in y)
                if current_abs_max > y_abs_max_seen[i]:
                    y_abs_max_seen[i] = current_abs_max
                limit = max(1.0, y_abs_max_seen[i] * (1.0 + margin_factor))
                axes[i].set_ylim(-limit, limit)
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


if __name__ == '__main__':
    main()
