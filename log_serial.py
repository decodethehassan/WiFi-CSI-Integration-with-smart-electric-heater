import sys
import serial

if len(sys.argv) < 4:
    print("Usage: python log_serial.py COM17 921600 session.log")
    sys.exit(1)

port = sys.argv[1]
baud = int(sys.argv[2])
outfile = sys.argv[3]

ser = serial.Serial(port, baud, timeout=1)

print(f"Logging {port} @ {baud} to {outfile}")

with open(outfile, "a", encoding="utf-8", errors="replace") as f:
    while True:
        try:
            line = ser.readline()
            if line:
                text = line.decode("utf-8", errors="replace")
                print(text, end="")
                f.write(text)
                f.flush()
        except KeyboardInterrupt:
            print("\nStopped.")
            break
