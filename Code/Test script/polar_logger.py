# Polarisation rig logger
# Moves the axis through the Arduino (polar_axis.ino) and reads the power from the Keysight
# N9324C analyser and saves every reading to a CSV file in the "data" folder.
#
# To run:
#   1. Install once:     python -m pip install pyserial pyvisa pyvisa-py
#   2. Set the devices:  edit PORT and VISA below to match the Arduino and the analyser
#   3. Start a run:      python polar_logger.py --label coarse sweep --dir both --repeats 3
#
# Commands:
#   home    home repeatedly and log how far the switch point moves
#   sweep   step through angles and log the power (default -180 to 180 in 4.5 deg steps)
#   hold    stay at one angle and log the power over time (--no-motor: analyser only)
#
# Sweep commands:
#   python polar_logger.py home --count 10 --away 90
#   python polar_logger.py --label null_pos sweep --centre 90 --span 10 --step 0.5625
#   python polar_logger.py --label thru hold --no-motor --count 30
#   python polar_logger.py --label drift hold --angle 90 --count 120 --interval 10
#
import argparse                 # command-line options
import csv                      # CSV files
import datetime as dt           # dates and times
import math                     # maths functions
import os                       # folders and file paths
import sys                      # exit messages and the command used
import time                     # waits and timing

# Bench settings
PORT = "COM4"                   # Arduino serial port
VISA = "USB0::0x0957::0xFFEF::CN16441076::0::INSTR"    # analyser USB address
FREQ_HZ = 2.32e9                # generator and analyser centre frequency (Hz)
TX_LEVEL_DBM = 0.0              # generator output level (dBm)
SEPARATION_M = 1.0              # distance between the patches (m)
# Analyser settings made on the front panel, stored in each CSV file
ANALYSER_NOTE = "span 100 kHz, RBW 1 kHz, VBW 1 kHz, att 10 dB, peak detector (front panel)"

# Axis settings
SWEEP_LIMIT = 180.0             # furthest angle (deg), must match LIMIT_DEG in polar_axis.ino
PULSES_PER_REV = 3200           # must match the driver switches and polar_axis.ino
DEG_PER_PULSE = 360.0 / PULSES_PER_REV    # step size, 0.1125 deg


# Controls the axis through the Arduino
class Rotator:

    # Open the serial port and wait for the Arduino to start
    def __init__(self, port):
        import serial                                           # pyserial, only needed here
        try:
            self.ser = serial.Serial(port, 115200, timeout=0.5)    # open the port
        except serial.SerialException as err:                   # port missing or in use
            sys.exit(f"Could not open {port} ({err}).\nClose the Arduino Serial Monitor (or any "
                     "other program using the port) and check PORT at the top of this file.")
        self.idn = ""                                           # start-up message
        self.home_offset = ""                                   # switch point angle (deg)
        # Opening the port resets the Arduino, which then sends READY
        deadline = time.time() + 6                              # wait up to 6 s
        while time.time() < deadline:
            line = self.ser.readline().decode(errors="ignore").strip()    # read one line
            if line.startswith("READY"):
                self.idn = line                                 # keep the message for the CSV file
                for part in line.split(","):                    # find the offset in the message
                    if part.startswith("HOME_OFFSET_DEG="):
                        self.home_offset = part.split("=", 1)[1]    # value after the equals sign
                break                                           # Arduino is ready
        if not self.idn:                                        # no READY in time
            raise RuntimeError("No READY from the Arduino. Is polar_axis.ino uploaded, and is "
                               "PORT at the top of this file right?")
        print("Arduino:", self.idn)

    # Wait for a reply that starts with the given text
    def _wait(self, prefix, timeout):
        deadline = time.time() + timeout                        # latest time to wait until
        while time.time() < deadline:
            line = self.ser.readline().decode(errors="ignore").strip()    # read one line
            if line.startswith("ERR"):                          # Arduino reported an error
                raise RuntimeError("Arduino: " + line[4:])
            if line.startswith(prefix):                         # the reply we want
                return line
        raise TimeoutError(f"No '{prefix}' reply from the Arduino within {timeout:.0f} s")

    # Home on the switch and return the shift since the last homing (pulses)
    def home(self):
        self.ser.write(b"H\n")                                  # send the home command
        return int(self._wait("HOME,", 120).split(",")[1])      # shift from the reply

    # Move to an angle and return the angle reached (deg) and the position (pulses)
    def goto(self, deg):
        self.ser.write(f"G{deg:.4f}\n".encode())                # send the move command
        f = self._wait("POS,", 30).split(",")                   # split the reply into values
        return float(f[1]), int(f[2])

    # Close the serial port
    def close(self):
        self.ser.close()


# Reads the peak level from the Keysight N9324C
class Analyser:

    # Connect to the analyser and set the frequency
    def __init__(self, resource):
        import pyvisa                                           # only needed with the analyser
        try:
            rm = pyvisa.ResourceManager()                       # use the installed VISA driver
        except Exception:
            rm = pyvisa.ResourceManager("@py")                  # otherwise use pyvisa-py
        try:
            self.inst = rm.open_resource(resource)              # open the analyser
        except Exception as err:                                # not found or in use
            sys.exit(f"Could not open the analyser {resource} ({err}).\n"
                     "Check the USB cable and VISA at the top of this file.")
        self.inst.timeout = 20000                               # wait up to 20 s for a reply (ms)
        self.inst.write_termination = "\n"                      # end of each command
        self.inst.read_termination = "\n"                       # end of each reply
        for attempt in range(1, 4):                             # try three times
            try:
                self.inst.clear()                               # clear any unfinished message
                self.idn = self.inst.query("*IDN?").strip()     # ask for the model and serial number
                break                                           # connected
            except Exception as err:
                if attempt == 3:                                # give up after the third try
                    raise RuntimeError(
                        f"Analyser did not answer *IDN? ({err}). Close Connection Expert and any "
                        "other program using it, unplug and replug its USB, then try again.") from err
                time.sleep(1.0)                                 # wait 1 s before trying again
        print("Analyser:", self.idn)
        self.inst.write("INIT:CONT OFF")                        # sweep only when asked
        self.inst.write(f"FREQ:CENT {FREQ_HZ:.0f}")             # set the centre frequency

    # Take one sweep and return its peak level (dBm)
    def read_once(self):
        self.inst.query("INIT:IMM;*OPC?")                       # sweep once and wait for it to finish
        self.inst.write("CALC:MARK1:MAX")                       # move marker 1 to the peak
        return float(self.inst.query("CALC:MARK1:Y?"))          # read the marker level

    # Return the analyser to normal sweeping and disconnect
    def close(self):
        self.inst.write("INIT:CONT ON")                         # sweep continuously again
        self.inst.close()


# Average levels in mW, not in dB
def mean_dbm(values):
    mw = [10 ** (v / 10) for v in values]                       # dBm to mW
    return 10 * math.log10(sum(mw) / len(mw))                   # mean, back to dBm


# Take n readings and return the mean, lowest and highest (dBm)
def measure(ana, n):
    vals = [ana.read_once() for _ in range(n)]                  # one sweep per reading
    return mean_dbm(vals), min(vals), max(vals)


# List the angles from start to stop, both included
def frange(start, stop, step):
    n = int(round((stop - start) / step))                       # number of steps
    return [start + i * step for i in range(n + 1)]


# Keep an angle within the travel limits
def clamp(deg):
    return max(-SWEEP_LIMIT, min(SWEEP_LIMIT, deg))


# Current date and time, to the millisecond
def now():
    return dt.datetime.now().isoformat(timespec="milliseconds")


# CSV file with the run details at the top and the home check at the bottom
class Log:

    # Create the file and write the run details and column names
    def __init__(self, args, mode, rot, ana, columns):
        os.makedirs(args.outdir, exist_ok=True)                 # make the folder if needed
        stamp = dt.datetime.now().strftime("%Y%m%d_%H%M%S")     # date and time for the file name
        # File name: date_time_mode_label.csv
        name = f"{stamp}_{mode}_{args.label}.csv" if args.label else f"{stamp}_{mode}.csv"
        self.path = os.path.join(args.outdir, name)             # full path of the file
        self.f = open(self.path, "w", newline="")               # open it for writing
        # Run details
        meta = {
            "created": dt.datetime.now().isoformat(timespec="seconds"),    # start time
            "mode": mode,                                       # command used
            "label": args.label,                                # name given to the run
            "freq_hz": f"{FREQ_HZ:.0f}",                        # frequency (Hz)
            "tx_level_dbm": TX_LEVEL_DBM,                       # generator level (dBm)
            "separation_m": SEPARATION_M,                       # patch separation (m)
            "analyser": getattr(ana, "idn", "") if ana else "not used",    # analyser model
            "analyser_settings": ANALYSER_NOTE if ana else "",  # front panel settings
            "arduino": rot.idn if rot else "not used",          # Arduino start-up message
            "home_offset_deg": rot.home_offset if rot else "",  # switch point angle (deg)
            "reads_per_point": args.reads,                      # readings averaged per point
            "settle_s": args.settle,                            # extra wait after a move (s)
            "note": args.note,                                  # user's note
            "command": " ".join(sys.argv),                      # full command typed
        }
        for k, v in meta.items():
            self.f.write(f"# {k}: {v}\n")                       # one detail per line
        self.w = csv.writer(self.f)                             # writer for the rows
        self.w.writerow(columns)                                # column names
        self.t0 = time.time()                                   # start of the run
        print("Logging to", self.path)

    # Write one row and save it straight away
    def row(self, values):
        self.w.writerow(values)
        self.f.flush()                                          # nothing is lost if the run stops

    # Time since the run started (s)
    def elapsed(self):
        return f"{time.time() - self.t0:.2f}"

    # Write one detail at the end of the file
    def footer(self, key, value):
        self.f.write(f"# {key}: {value}\n")
        self.f.flush()                                          # save it straight away

    # Close the file
    def close(self):
        self.f.close()
        print("Saved", self.path)


# Home again after a run: a shift of more than 1 pulse means steps were lost
def home_check(rot, log):
    print("Home check (about 10 s)...")
    try:
        shift = rot.home()                                      # shift since the first homing
    except Exception as err:                                    # homing failed
        print("Home check failed:", err)
        if log:
            log.footer("home_check", f"failed: {err}")          # record the failure
        return None
    deg = shift * DEG_PER_PULSE                                 # shift in degrees
    if log:
        log.footer("home_check_shift_pulses", shift)            # record the shift (pulses)
        log.footer("home_check_shift_deg", f"{deg:.4f}")        # record the shift (deg)
    if abs(shift) <= 1:                                         # within 1 pulse: passed
        print(f"Home check: switch point moved {shift} pulse(s) ({deg:+.4f} deg). No lost steps.")
    else:                                                       # more than 1 pulse: warn the user
        print(f"WARNING: switch point moved {shift} pulses ({deg:+.4f} deg) during this run. "
              "Steps were lost, so the angles in this file may be out by up to that much. "
              "Check the motor current, the mount and the cable, then repeat the run.")
    return shift


# Home command: move away and home again, many times, and log each shift
def run_home(args, rot):
    log = Log(args, "home", rot, None,                          # None: no analyser
              ["timestamp", "elapsed_s", "iteration", "away_deg", "shift_pulses", "shift_deg", "home_s"])
    try:
        for i in range(1, args.count + 1):                      # one loop per homing
            away = args.away if i % 2 else -args.away           # swap sides each time
            rot.goto(away)                                      # move away from the switch
            t = time.time()                                     # start timing
            shift = rot.home()                                  # home and read the shift
            secs = time.time() - t                              # homing time (s)
            log.row([now(), log.elapsed(), i, f"{away:.1f}", shift,    # save the result
                     f"{shift * DEG_PER_PULSE:.4f}", f"{secs:.1f}"])
            print(f"[{i:3d}/{args.count}] from {away:+6.1f} deg: shift {shift:+d} pulse(s) "
                  f"({shift * DEG_PER_PULSE:+.4f} deg), {secs:.1f} s")
    finally:
        log.close()                                             # always close the file


# Sweep command: step through the angles and log the power at each one
def run_sweep(args, rot, ana):
    if args.centre is not None:                                 # sweep around one angle
        lo, hi = clamp(args.centre - args.span), clamp(args.centre + args.span)
    else:                                                       # full sweep
        lo, hi = -SWEEP_LIMIT, SWEEP_LIMIT
    angles = frange(lo, hi, args.step)                          # angles to measure
    dirs = {"up": ["up"], "down": ["down"], "both": ["up", "down"]}[args.dir]    # directions to sweep
    total = len(angles) * len(dirs) * args.repeats              # total number of points
    log = Log(args, "sweep", rot, ana, ["timestamp", "elapsed_s", "pass", "direction", "cmd_deg",
                                        "actual_deg", "pulses", "power_dbm", "min_dbm", "max_dbm"])
    print(f"{total} points")
    done = 0                                                    # points measured so far
    try:
        for rep in range(1, args.repeats + 1):                  # each repeat
            for d in dirs:                                      # each direction
                seq = angles if d == "up" else angles[::-1]     # reverse the order going down
                # Start two steps early, so every point is reached from the same side
                rot.goto(clamp(seq[0] - 2 * args.step if d == "up" else seq[0] + 2 * args.step))
                for a in seq:                                   # each angle
                    actual, pulses = rot.goto(a)                # move and read back the position
                    time.sleep(args.settle)                     # let the ringing stop
                    p, pmin, pmax = measure(ana, args.reads)    # mean, lowest and highest (dBm)
                    log.row([now(), log.elapsed(), rep, d, f"{a:.4f}", f"{actual:.4f}", pulses,
                             f"{p:.2f}", f"{pmin:.2f}", f"{pmax:.2f}"])    # save the point
                    done += 1
                    print(f"[{done:4d}/{total}] pass {rep} {d:4s} {actual:+9.4f} deg  {p:8.2f} dBm")
    finally:
        home_check(rot, log)                                    # check for lost steps
        log.close()                                             # always close the file


# Hold command: stay at one angle and log the power over time
def run_hold(args, rot, ana):
    log = Log(args, "hold", rot, ana, ["timestamp", "elapsed_s", "index", "actual_deg",
                                       "power_dbm", "min_dbm", "max_dbm"])
    actual = ""                                                 # left blank without the motor
    if rot:
        actual = f"{rot.goto(args.angle)[0]:.4f}"               # move to the angle
        time.sleep(args.settle)                                 # let the ringing stop
    try:
        for i in range(1, args.count + 1):                      # one loop per reading
            p, pmin, pmax = measure(ana, args.reads)            # mean, lowest and highest (dBm)
            log.row([now(), log.elapsed(), i, actual, f"{p:.2f}", f"{pmin:.2f}", f"{pmax:.2f}"])
            print(f"[{i:4d}/{args.count}] {log.elapsed():>8s} s  {p:8.2f} dBm")
            if i < args.count:                                  # no wait after the last reading
                time.sleep(args.interval)                       # wait for the next reading
    finally:
        if rot:
            home_check(rot, log)                                # check for lost steps
        log.close()                                             # always close the file


# Read the command line, connect to the hardware and start the chosen command
def main():
    # Options for every command
    ap = argparse.ArgumentParser(description="Polarisation rig logger (limit-switch homing)")
    ap.add_argument("--port", default=PORT, help=f"Arduino serial port (default {PORT})")
    ap.add_argument("--visa", default=VISA, help="analyser VISA resource string")
    ap.add_argument("--reads", type=int, default=3, help="analyser sweeps averaged per point")
    ap.add_argument("--settle", type=float, default=0.2, help="extra wait after each move, on top of the sketch's 0.3 s (s)")
    ap.add_argument("--label", default="", help="short name added to the file name")
    ap.add_argument("--note", default="", help="free text stored in the CSV header")
    ap.add_argument("--outdir", default="data", help="folder for CSV files")
    sub = ap.add_subparsers(dest="mode")                        # one set of options per command

    # Options for home
    h = sub.add_parser("home", help="home repeatedly and log how far the switch point moves")
    h.add_argument("--count", type=int, default=10)             # number of homings
    h.add_argument("--away", type=float, default=90.0, help="move this far, alternately + and -, between homings (deg)")

    # Options for sweep
    s = sub.add_parser("sweep", help="step through angles and log power")
    s.add_argument("--step", type=float, default=4.5, help="degrees; multiples of 0.1125 land exactly")
    s.add_argument("--centre", type=float, help="sweep around this angle instead of -180..180")
    s.add_argument("--span", type=float, default=10.0, help="half-width around --centre (deg)")
    s.add_argument("--dir", choices=["up", "down", "both"], default="both")    # sweep direction
    s.add_argument("--repeats", type=int, default=1)            # number of repeats

    # Options for hold
    o = sub.add_parser("hold", help="stay at one angle and log power over time")
    o.add_argument("--angle", type=float, default=0.0)          # angle to hold (deg)
    o.add_argument("--count", type=int, default=20)             # number of readings
    o.add_argument("--interval", type=float, default=1.0, help="seconds between readings")
    o.add_argument("--no-motor", action="store_true", help="analyser only; no Arduino (thru test)")

    args = ap.parse_args()                                      # read what was typed
    if not args.mode:                                           # no command given
        ap.error("choose a command: home, sweep or hold")

    uses_motor = not (args.mode == "hold" and args.no_motor)    # False for an analyser-only hold
    uses_analyser = args.mode != "home"                         # homing needs no analyser
    rot = ana = None                                            # nothing connected yet
    try:
        if uses_motor:
            rot = Rotator(args.port)                            # connect to the Arduino
        if uses_analyser:
            ana = Analyser(args.visa)                           # connect to the analyser
        if rot:
            print("Homing...")
            rot.home()                                          # first homing sets the zero
            print("Homed: 0 deg is the switch point.")
        {"home": lambda: run_home(args, rot),                   # run the chosen command
         "sweep": lambda: run_sweep(args, rot, ana),
         "hold": lambda: run_hold(args, rot, ana)}[args.mode]()
    except KeyboardInterrupt:                                   # stopped with Ctrl+C
        print("\nStopped. Rows logged so far are saved.")
    except (RuntimeError, TimeoutError) as err:                 # hardware error
        sys.exit(f"Stopped: {err}")
    finally:
        if rot is not None:                                     # close the Arduino
            rot.close()
        if ana is not None:                                     # close the analyser
            ana.close()


# Start the program when this file is run
if __name__ == "__main__":
    main()
