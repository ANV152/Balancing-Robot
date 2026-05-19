serial_plot.py

Purpose:
- Read numeric CSV or space-separated lines from an ESP32 over serial and plot values in real time.

Usage examples (PowerShell on Windows):

- List available ports:

```powershell
python .\scripts\serial_plot.py --list-ports
```

- Basic plotting (replace COM3 with your port):

```powershell
python .\scripts\serial_plot.py --port COM3 --baud 115200
```

- If ESP32 sends multiple comma-separated values per line and you want column names:

```powershell
python .\scripts\serial_plot.py --port COM3 --names angle,gyro,accel
```

- Save incoming data to CSV while plotting:

```powershell
python .\scripts\serial_plot.py --port COM3 --save output.csv
```

Expected input format from ESP32:
- Lines containing one or more numeric values, separated by commas or whitespace, e.g.: `123.4`, or `0.12, -0.3, 9.81`.
- Non-numeric lines (e.g., logs) are ignored.

Notes:
- Install dependencies in your Python environment: `pip install -r scripts/requirements.txt`.
- If your ESP32 sends a header row, the script will ignore it unless it contains numeric values.
- If your device sends timestamps, include them as the first column and you can switch to using them later; currently the script treats all incoming numbers as data columns.

If you want the script adapted for a specific message format (JSON, binary, or a different CSV layout), tell me the exact line format and I'll update it.