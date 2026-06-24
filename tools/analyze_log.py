#!/usr/bin/env python3
"""
analyze_log.py — Motion-Detection-CSI log analyser
====================================================

PURPOSE
-------
After a test session, run this script on the captured CSV log file to get a
plain-English report of exactly what the detector saw, what decisions it made,
and why detection may have succeeded or failed.

HOW TO CAPTURE A LOG
---------------------
    idf.py monitor --logfile session.csv

Then run this tool:
    python3 tools/analyze_log.py session.csv

Or with live colour output while monitoring:
    python3 tools/analyze_log.py session.csv --live

OPTIONS
-------
    session.csv         Path to the log file (required)
    --live              Re-read the file every 2 s (useful during a live session)
    --from  HH:MM:SS    Only analyse events after this time offset
    --to    HH:MM:SS    Only analyse events before this time offset
    --plot              Show an M(t) and lambda plot (requires matplotlib)
    --save  report.txt  Write the text report to a file as well
    --quiet             Show only state transitions (suppress per-second detail)

WHAT THE REPORT SHOWS
----------------------
  1. Session overview   — duration, total CSI frames, detection events
  2. Calibration status — empty/occupied model parameters actually in use
  3. Per-second timeline — M(t), lambda entry/exit, state, what happened
  4. Detection events    — every OCCUPIED/EMPTY transition with timestamp
  5. Problem diagnosis   — automatic hints if detection failed or was slow
  6. Performance summary — loop time, heap, CSI callback rate

READING THE TIMELINE
---------------------
Each line shows one 1-second window:

  [  14s] M=0.821  Le= 2.34  Lx= 0.00  EMPTY    motionz=0.71 eres=0.93
  [  15s] M=1.204  Le= 4.12* Lx= 0.00  OCCUPIED  *** ENTRY DETECTED ***

  Column  Meaning
  ------  -------
  [NNs]   Seconds since session start
  M=      Hybrid motion score (0≈empty, >1≈motion, >2≈strong motion)
  Le=     SPRT entry accumulator (fires when this reaches B_entry ~3.9)
  Lx=     SPRT exit accumulator  (fires when this reaches B_exit  ~7.8)
  *       This value crossed the decision threshold this second
  State   Current stable occupancy state
  motionz Component scores feeding M(t)

SHARING LOGS WITH YOUR DEVELOPER
---------------------------------
Run the tool and save the report:
    python3 tools/analyze_log.py session.csv --save report.txt

Then share both session.csv and report.txt.
"""

import sys
import os
import re
import time
import argparse
from datetime import datetime, timedelta
from collections import defaultdict

# ── ANSI colours (disabled on Windows or when piped) ─────────────────────────
USE_COLOR = sys.stdout.isatty() and os.name != 'nt'
HD_SPRT_CORR_WIN = 5   # must match HD_SPRT_CORR_WIN in hd_sprt.h

def c(text, code):
    return f"\033[{code}m{text}\033[0m" if USE_COLOR else text

RED    = lambda t: c(t, "91")
GREEN  = lambda t: c(t, "92")
YELLOW = lambda t: c(t, "93")
CYAN   = lambda t: c(t, "96")
BOLD   = lambda t: c(t, "1")
DIM    = lambda t: c(t, "2")
RESET  = lambda t: t

# ── Log line parsers ──────────────────────────────────────────────────────────

def parse_ml(parts):
    """ML,ts,phase,rule,lr,f0..f8,[M,eres,spread,breath,micro,phase,coh,ratio]"""
    if len(parts) < 14: return None
    try:
        d = {
            'ts':    int(parts[1]),
            'lr':    int(parts[4]) / 1000.0,
            'f0':    int(parts[5]) / 1000.0,
        }
        if len(parts) >= 15:
            d['M']      = int(parts[14]) / 1000.0
        if len(parts) >= 16:
            d['eres']   = int(parts[15]) / 1000.0
        if len(parts) >= 17:
            d['spread'] = int(parts[16]) / 1000.0
        if len(parts) >= 18:
            d['breath'] = int(parts[17]) / 1000.0
        if len(parts) >= 19:
            d['micro']  = int(parts[18]) / 1000.0
        if len(parts) >= 21:
            d['ratio']  = int(parts[20]) / 1000.0
        return d
    except (ValueError, IndexError):
        return None

def parse_pres6_dbg(line):
    """PRES6_DBG,ts,stage=N,le=F,lx=F,breath=N,Be=F,Bx=F,mu_e=F,mu_o=F,corr=N,spike=N,allan_D=F"""
    d = {}
    for tok in line.split(','):
        if '=' in tok:
            k, v = tok.strip().split('=', 1)
            try: d[k] = float(v)
            except ValueError: d[k] = v
    return d if 'le' in d else None

def parse_pres6(parts):
    """PRES6,ts,state,reason,M_fused,detail"""
    if len(parts) < 4: return None
    try:
        return {
            'ts':     int(parts[1]),
            'state':  int(parts[2]),
            'reason': parts[3],
            'M':      float(parts[4]) if len(parts) > 4 else 0.0,
        }
    except (ValueError, IndexError):
        return None

def parse_ical(line):
    d = {}
    for tok in line.split(','):
        if '=' in tok:
            k, v = tok.strip().split('=', 1)
            try: d[k] = float(v)
            except ValueError: d[k] = v
    return d

def parse_perf5(parts):
    if len(parts) < 10: return None
    try:
        return {
            'ts':       int(parts[1]),
            'loop_us':  int(parts[2]),
            'loop_max': int(parts[3]),
            'heap':     int(parts[5]),
            'cbps':     int(parts[9]) if len(parts) > 9 else 0,
        }
    except (ValueError, IndexError):
        return None

def parse_csi_rate(parts):
    if len(parts) < 4: return None
    try:
        return {'ts': int(parts[1]), 'cbps': int(parts[2]), 'max': int(parts[3])}
    except (ValueError, IndexError):
        return None

# ── Main analyser ─────────────────────────────────────────────────────────────

class LogAnalyser:

    def __init__(self, args):
        self.args       = args
        self.ml_records = []       # one per second
        self.dbg_records= []
        self.transitions= []       # PRES6 state changes
        self.ical_lines = []
        self.perf5      = []
        self.rate_lines = []
        self.raw_lines  = 0
        self.session_start_us = None
        self.csi_modes  = set()
        self.B_entry    = 3.89     # default Wald thresholds
        self.B_exit     = 7.78
        self.mu_e       = None
        self.mu_o       = None

    def load(self, path):
        self.ml_records.clear()
        self.dbg_records.clear()
        self.transitions.clear()
        self.ical_lines.clear()
        self.perf5.clear()
        self.rate_lines.clear()
        self.raw_lines  = 0
        self.session_start_us = None
        self.csi_modes  = set()

        try:
            with open(path, 'r', errors='replace') as f:
                lines = f.readlines()
        except FileNotFoundError:
            print(RED(f"File not found: {path}"))
            sys.exit(1)

        for line in lines:
            self.raw_lines += 1
            line = line.strip()
            if not line: continue
            parts = line.split(',')
            tag   = parts[0].strip()

            if tag == 'ML':
                rec = parse_ml(parts)
                if rec:
                    if self.session_start_us is None:
                        self.session_start_us = rec['ts']
                    rec['elapsed'] = (rec['ts'] - self.session_start_us) / 1e6
                    self.ml_records.append(rec)

            elif tag == 'PRES6_DBG':
                rec = parse_pres6_dbg(line)
                if rec:
                    if 'Be' in rec: self.B_entry = rec['Be']
                    if 'Bx' in rec: self.B_exit  = rec['Bx']
                    if 'mu_e' in rec: self.mu_e  = rec['mu_e']
                    if 'mu_o' in rec: self.mu_o  = rec['mu_o']
                    self.dbg_records.append(rec)

            elif tag == 'PRES6':
                rec = parse_pres6(parts)
                if rec:
                    if self.session_start_us:
                        rec['elapsed'] = (rec['ts'] - self.session_start_us) / 1e6
                    self.transitions.append(rec)

            elif tag in ('ICAL_EMPTY', 'ICAL_OCC', 'ICAL_PLATT', 'ICAL_NIGHT',
                         'ICAL_STATUS', 'ICAL', 'ICAL_PROG', 'ICAL_STATUS'):
                self.ical_lines.append(line)

            elif tag == 'PERF5':
                rec = parse_perf5(parts)
                if rec: self.perf5.append(rec)

            elif tag == 'CSI_MODE':
                # e.g. CSI_MODE,HT40,len=256,n_sc=116
                mode_str = parts[1] if len(parts) > 1 else 'HT20'
                if not hasattr(self, 'csi_modes'): self.csi_modes = set()
                self.csi_modes.add(mode_str)

            elif tag == 'CSI_RATE':
                rec = parse_csi_rate(parts)
                if rec: self.rate_lines.append(rec)

    # ── Report sections ───────────────────────────────────────────────────────

    def fmt_elapsed(self, s):
        s = int(s)
        return f"{s//60:02d}:{s%60:02d}"

    def section(self, title):
        w = 70
        print()
        print(BOLD("=" * w))
        print(BOLD(f"  {title}"))
        print(BOLD("=" * w))

    def print_session_overview(self):
        self.section("SESSION OVERVIEW")
        if not self.ml_records:
            print(RED("  No ML records found. Is this a valid log file?"))
            print("  Expected lines starting with 'ML,' — check the capture command:")
            print("  " + CYAN("idf.py monitor --logfile session.csv"))
            return

        duration = self.ml_records[-1]['elapsed'] if self.ml_records else 0
        n_occ    = sum(1 for t in self.transitions if t['state'] == 1)
        n_emp    = sum(1 for t in self.transitions if t['state'] == 0)
        avg_cbps = sum(r['cbps'] for r in self.rate_lines) / max(1, len(self.rate_lines))

        print(f"  Duration          : {self.fmt_elapsed(duration)}  ({len(self.ml_records)} 1-second windows)")
        print(f"  Total log lines   : {self.raw_lines}")
        print(f"  Detection events  : {n_occ} OCCUPIED  /  {n_emp} EMPTY")
        print(f"  Avg CSI rate      : {avg_cbps:.1f} callbacks/second")

        # Show HT mode
        modes = getattr(self, 'csi_modes', set())
        if modes:
            mode_str = ' + '.join(sorted(modes))
            if 'HT40' in modes:
                print(f"  CSI mode          : {GREEN(mode_str)}  (HT40 — more subcarriers, better accuracy)")
            else:
                print(f"  CSI mode          : {mode_str}")
        else:
            print(f"  CSI mode          : {DIM('not detected in log (normal on warm sessions)')}")

        if avg_cbps < 3:
            print(RED("  WARNING: CSI rate is very low (<3/s). Check Wi-Fi connection and"))
            print(RED("           CSI config flags (acquire_csi_legacy, acquire_csi_ht20)."))
        elif avg_cbps < 8:
            print(YELLOW("  NOTE: CSI rate is moderate. Adding an ESP-NOW sender device will"))
            print(YELLOW("        improve detection stability (target: 10/s)."))

        if self.mu_e is not None:
            print(f"  SPRT mu_empty     : {self.mu_e:.3f}   (calibrated)")
        else:
            print(f"  SPRT mu_empty     : {YELLOW('not found — using defaults')}")
        if self.mu_o is not None:
            print(f"  SPRT mu_occupied  : {self.mu_o:.3f}   (calibrated)")
        print(f"  SPRT B_entry      : {self.B_entry:.2f}")
        print(f"  SPRT B_exit       : {self.B_exit:.2f}")

    def print_calibration_status(self):
        self.section("CALIBRATION STATUS")
        if not self.ical_lines:
            print(DIM("  No calibration log lines found."))
            print(DIM("  This is normal on a warm reboot — parameters loaded from NVS."))
            return
        for line in self.ical_lines:
            tag = line.split(',')[0]
            if tag == 'ICAL_EMPTY':
                print(GREEN(f"  {line}"))
            elif tag == 'ICAL_OCC':
                print(GREEN(f"  {line}"))
            elif tag == 'ICAL_PLATT':
                print(CYAN(f"  {line}"))
            elif tag == 'ICAL_NIGHT':
                print(CYAN(f"  {line}"))
            elif 'started' in line:
                print(YELLOW(f"  {line}"))
                print(YELLOW("  NOTE: Device is in first-boot calibration."))
                print(YELLOW("        Leave the room empty for 10-20 minutes."))
            elif 'PROG' in line:
                pass  # suppress progress spam
            else:
                print(DIM(f"  {line}"))

    def print_timeline(self):
        self.section("PER-SECOND DETECTION TIMELINE")

        if not self.ml_records:
            print(RED("  No data to display."))
            return

        # Build a lookup of dbg records by rough elapsed time
        dbg_by_sec = {}
        for rec in self.dbg_records:
            if 'stage' in rec:
                pass  # ts not always available in dbg, use index
        # Match dbg records to ml records by order
        dbg_iter = iter(self.dbg_records)
        dbg_cur  = next(dbg_iter, None)

        quiet = self.args.quiet
        prev_state = None
        printed_header = False

        for i, ml in enumerate(self.ml_records):
            # Advance dbg iterator approximately
            while dbg_cur is not None and i > 0 and len(self.dbg_records) > i:
                dbg_cur = self.dbg_records[i] if i < len(self.dbg_records) else None
                break

            dbg = self.dbg_records[i] if i < len(self.dbg_records) else {}

            elapsed  = ml['elapsed']
            M        = ml.get('M', 0.0)
            lr       = ml.get('lr', 0.0)
            le       = float(dbg.get('le', 0.0))
            lx       = float(dbg.get('lx', 0.0))
            breath   = int(dbg.get('breath', 0))
            stage    = int(dbg.get('stage', 0))
            eres     = ml.get('eres', 0.0)
            spread   = ml.get('spread', 0.0)
            ratio    = ml.get('ratio', 0.0)

            state_str = GREEN("OCCUPIED") if stage == 1 else DIM("empty   ")

            # Check if a transition happened around this second
            transition_here = None
            for t in self.transitions:
                if abs(t.get('elapsed', -9999) - elapsed) < 1.5:
                    transition_here = t

            # Flag crossings
            le_flag = '*' if le >= self.B_entry else ' '
            lx_flag = '*' if lx >= self.B_exit  else ' '

            # Skip quiet mode unless interesting
            if quiet:
                if transition_here is None and stage == prev_state and M < 0.3:
                    prev_state = stage
                    continue

            if not printed_header:
                print(f"  {'Time':>6}  {'M':>6}  {'Le':>6}  {'Lx':>6}  {'State':<10}  {'breath':>6}  Detail")
                print(f"  {'-'*6}  {'-'*6}  {'-'*6}  {'-'*6}  {'-'*10}  {'-'*6}  ------")
                printed_header = True

            corr_h  = int(dbg.get('corr',   -1))
            spike_v = int(dbg.get('spike',   0))
            allan_D = float(dbg.get('allan_D', 1.0))
            detail = f"mz={ml.get('f0',0.0):+.2f} eres={eres:.2f} ratio={ratio:.2f} lr={lr:.2f} corr={corr_h}/{HD_SPRT_CORR_WIN} allan={allan_D:.1f}"
            if breath:   detail += YELLOW(" [breath]")
            if spike_v:  detail += RED(" [SPIKE VETO]")
            if corr_h >= 0 and corr_h < 3 and stage == 0:
                detail += DIM(f" [corr {corr_h}/5]")

            line_str = (f"  [{self.fmt_elapsed(elapsed)}]  "
                        f"M={M:5.3f}  "
                        f"Le={le:5.2f}{le_flag} "
                        f"Lx={lx:5.2f}{lx_flag} "
                        f"{state_str}  "
                        f"breath={breath}  "
                        f"{detail}")

            if transition_here is not None:
                if transition_here['state'] == 1:
                    print(GREEN(BOLD(f"\n  *** OCCUPIED DETECTED at {self.fmt_elapsed(elapsed)} ***")))
                    print(GREEN(line_str))
                    print(GREEN(BOLD(f"  *** reason: {transition_here['reason']} ***\n")))
                else:
                    print(CYAN(BOLD(f"\n  *** ROOM DECLARED EMPTY at {self.fmt_elapsed(elapsed)} ***")))
                    print(CYAN(line_str))
                    print(CYAN(BOLD(f"  *** reason: {transition_here['reason']} ***\n")))
            else:
                # Colour code by M value
                if M > 1.5:
                    print(YELLOW(line_str))
                elif M > 0.5:
                    print(line_str)
                else:
                    print(DIM(line_str))

            prev_state = stage

    def print_transitions(self):
        self.section("DETECTION EVENTS")
        if not self.transitions:
            print(DIM("  No state transitions recorded in this session."))
            return

        prev_elapsed = None
        for t in self.transitions:
            elapsed = t.get('elapsed', 0)
            state   = t['state']
            reason  = t['reason']
            M       = t['M']

            if state == 1:
                label = GREEN(BOLD("OCCUPIED"))
                arrow = GREEN("  ──►")
            else:
                label = CYAN(BOLD("EMPTY   "))
                arrow = CYAN("  ◄──")

            lag_str = ""
            if prev_elapsed is not None and state == 1:
                lag = elapsed - prev_elapsed
                lag_str = f"  (entry delay from last exit: {self.fmt_elapsed(lag)})"
            prev_elapsed = elapsed

            print(f"{arrow} [{self.fmt_elapsed(elapsed)}]  {label}  "
                  f"M={M:.3f}  reason={reason}{lag_str}")

    def print_diagnosis(self):
        self.section("AUTOMATIC DIAGNOSIS")

        issues = []
        tips   = []

        if not self.ml_records:
            issues.append("No ML records — log file may be empty or wrong format.")
            tips.append("Capture with: idf.py monitor --logfile session.csv")
        else:
            duration = self.ml_records[-1]['elapsed']

            # Check calibration
            has_calib_complete = any('ICAL_EMPTY' in l and 'done' in l for l in self.ical_lines)
            has_calib_running  = any('started' in l and 'phase=EMPTY' in l for l in self.ical_lines)

            if has_calib_running and not has_calib_complete:
                issues.append("Install calibration is still running (empty phase).")
                tips.append("Leave the room empty for 10-20 minutes on first boot before testing.")

            # Check if M was ever high enough to trigger
            max_M = max((r.get('M', 0.0) for r in self.ml_records), default=0.0)
            avg_M_all = sum(r.get('M', 0.0) for r in self.ml_records) / max(1, len(self.ml_records))

            if max_M < 0.5:
                issues.append(f"M(t) never exceeded 0.5 (max was {max_M:.3f}).")
                tips.append("CSI motion signal is very weak. Check:")
                tips.append("  - ESP-NOW sender is running on the correct channel")
                tips.append("  - Heater is not completely shielding the antenna")
                tips.append("  - BSSID filter is set correctly (check 'BSSID filter' in log)")

            # Check if entry lambda ever got close to threshold
            max_le = max((float(d.get('le', 0.0)) for d in self.dbg_records), default=0.0)
            if max_le < self.B_entry * 0.5 and max_M > 0.3:
                issues.append(f"SPRT entry accumulator only reached {max_le:.2f} (threshold {self.B_entry:.2f}).")
                tips.append("M(t) is present but too weak to accumulate. Possible causes:")
                tips.append("  - SPRT mu_empty may be too high (empty calibration collected motion data)")
                tips.append("  - Add more motion during testing (walk around, not just stand still)")

            if max_le >= self.B_entry * 0.5 and not self.transitions:
                issues.append(f"SPRT entry accumulator reached {max_le:.2f} but never crossed {self.B_entry:.2f}.")
                tips.append("Entry lambda is getting there but the temporal guard may be blocking it.")
                tips.append("  - Check PRES6_DBG lines for 'corr=N/5' — needs corr >= 3 to fire")
                tips.append("  - Try more sustained motion (walk around for 30+ seconds continuously)")
                tips.append("  - Or lower HD_SPRT_ALPHA_ENTRY from 0.02 to 0.05 in hd_sprt.h")

            n_occ = sum(1 for t in self.transitions if t['state'] == 1)
            if n_occ > 0:
                entry_elapsed = [t['elapsed'] for t in self.transitions if t['state'] == 1]
                avg_entry = sum(entry_elapsed) / len(entry_elapsed)
                if avg_entry > 60:
                    issues.append(f"Detection is slow (average {avg_entry:.0f}s entry from session start).")
                    tips.append("Slow entry can indicate:")
                    tips.append("  - PCA warm-up still in progress (wait 5+ minutes after reboot)")
                    tips.append("  - mu_occupied not yet calibrated (needs 200 occupied samples)")

            # Check CSI rate
            if self.rate_lines:
                avg_rate = sum(r['cbps'] for r in self.rate_lines) / len(self.rate_lines)
                if avg_rate < 5:
                    issues.append(f"CSI callback rate is {avg_rate:.1f}/s (should be 10+).")
                    tips.append("Low CSI rate makes detection sluggish. Use the ESP-NOW sender.")

            # Check Allan discriminant in DBG records
            allan_vals = [float(d.get('allan_D', 1.0)) for d in self.dbg_records
                         if d.get('stage', 0) == 1]
            if allan_vals and max_M > 0.5 and not self.transitions:
                avg_allan = sum(allan_vals) / len(allan_vals)
                if avg_allan < 1.3:
                    issues.append(f"Allan discriminant low ({avg_allan:.2f}) — motion looks stationary.")
                    tips.append("Motion signal exists but looks like environmental noise (HVAC, vibration).")
                    tips.append("  - Check for persistent HVAC or fan noise in the room")
                    tips.append("  - Try adding the ESP-NOW sender for more consistent frame timing")

            # Check heap
            if self.perf5:
                min_heap = min(r['heap'] for r in self.perf5)
                if min_heap < 30000:
                    issues.append(f"Free heap dropped to {min_heap} bytes — possible memory pressure.")

        if not issues:
            print(GREEN("  No issues detected. System appears to be working correctly."))
        else:
            for i, issue in enumerate(issues, 1):
                print(RED(f"  Issue {i}: {issue}"))
            print()
            print(BOLD("  Suggested fixes:"))
            for tip in tips:
                print(f"    {CYAN('>')} {tip}")

    def print_performance(self):
        self.section("PERFORMANCE SUMMARY")
        if not self.perf5:
            print(DIM("  No PERF5 records found."))
            return
        loop_times = [r['loop_us'] for r in self.perf5]
        heaps      = [r['heap']    for r in self.perf5]
        avg_loop   = sum(loop_times) / len(loop_times)
        max_loop   = max(loop_times)
        min_heap   = min(heaps)

        loop_ok = GREEN(f"{avg_loop:.0f} µs avg") if avg_loop < 2000 else YELLOW(f"{avg_loop:.0f} µs avg")
        heap_ok  = GREEN(f"{min_heap//1024} KB min") if min_heap > 50000 else YELLOW(f"{min_heap//1024} KB min")

        print(f"  1s window loop time : {loop_ok}  /  {max_loop} µs max")
        print(f"  Free heap           : {heap_ok}")

        if max_loop > 200000:
            print(YELLOW("  NOTE: Some loop iterations exceeded 200ms. This is usually NVS writes."))
            print(YELLOW("        Perfectly normal — happens every 2 minutes."))

    def run(self, path):
        self.load(path)
        self.print_session_overview()
        self.print_calibration_status()
        self.print_transitions()
        self.print_diagnosis()
        if not self.args.quiet:
            self.print_timeline()
        self.print_performance()

        print()
        print(BOLD("=" * 70))
        print(BOLD("  END OF REPORT"))
        print(BOLD("=" * 70))
        print()
        print("  To share this with your developer, run:")
        print(f"  " + CYAN(f"python3 tools/analyze_log.py {path} --save report.txt"))
        print("  Then share both the .csv log file and report.txt")
        print()


# ── Entry point ───────────────────────────────────────────────────────────────

def main():
    p = argparse.ArgumentParser(
        description="Motion-Detection-CSI log analyser",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__,
    )
    p.add_argument("logfile", help="Path to the captured CSV log file")
    p.add_argument("--live",  action="store_true",
                   help="Re-read and re-analyse every 2 seconds (live session)")
    p.add_argument("--quiet", action="store_true",
                   help="Show only state transitions, suppress per-second detail")
    p.add_argument("--save",  metavar="FILE",
                   help="Write the text report to this file as well as stdout")
    p.add_argument("--plot",  action="store_true",
                   help="Show M(t) and lambda plot (requires matplotlib)")
    args = p.parse_args()

    analyser = LogAnalyser(args)

    if args.save:
        import io
        buf = io.StringIO()
        orig_stdout = sys.stdout
        sys.stdout = buf

    if args.live:
        print(BOLD(f"Live mode — watching {args.logfile}  (Ctrl+C to stop)"))
        try:
            while True:
                os.system('clear' if os.name != 'nt' else 'cls')
                analyser.run(args.logfile)
                time.sleep(2)
        except KeyboardInterrupt:
            print("\nStopped.")
    else:
        analyser.run(args.logfile)

    if args.save:
        report = buf.getvalue()
        sys.stdout = orig_stdout
        # Strip ANSI codes for the file
        clean = re.sub(r'\033\[[0-9;]*m', '', report)
        with open(args.save, 'w') as f:
            f.write(clean)
        print(report)
        print(GREEN(f"Report also saved to: {args.save}"))

    if args.plot:
        try:
            import matplotlib.pyplot as plt
            import matplotlib.patches as mpatches

            ml = analyser.ml_records
            if not ml:
                print(RED("No ML data for plot."))
                return

            t   = [r['elapsed'] for r in ml]
            M   = [r.get('M', 0.0) for r in ml]
            Le  = [float(analyser.dbg_records[i].get('le', 0.0))
                   if i < len(analyser.dbg_records) else 0.0
                   for i in range(len(ml))]
            Lx  = [float(analyser.dbg_records[i].get('lx', 0.0))
                   if i < len(analyser.dbg_records) else 0.0
                   for i in range(len(ml))]

            fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(14, 8), sharex=True)
            fig.suptitle(f"Motion-Detection-CSI — {os.path.basename(args.logfile)}", fontsize=13)

            ax1.plot(t, M, color='steelblue', linewidth=1.2, label='M(t) hybrid score')
            ax1.axhline(analyser.mu_e or 0.05, color='green', linestyle='--', alpha=0.5,
                        label=f'µ_empty={analyser.mu_e or 0.05:.3f}')
            ax1.axhline(analyser.mu_o or 1.20, color='red',   linestyle='--', alpha=0.5,
                        label=f'µ_occupied={analyser.mu_o or 1.20:.3f}')
            for tr in analyser.transitions:
                x = tr.get('elapsed', 0)
                color = 'green' if tr['state'] == 1 else 'gray'
                ax1.axvline(x, color=color, alpha=0.7, linewidth=1.5)
                ax1.text(x+0.5, ax1.get_ylim()[1]*0.9,
                         'IN' if tr['state'] == 1 else 'OUT',
                         color=color, fontsize=8)
            ax1.set_ylabel('M(t)')
            ax1.legend(fontsize=8)
            ax1.grid(alpha=0.3)

            ax2.plot(t, Le, color='coral',    linewidth=1.2, label='Λ_entry')
            ax2.plot(t, Lx, color='mediumpurple', linewidth=1.2, label='Λ_exit')
            ax2.axhline(analyser.B_entry, color='coral',       linestyle='--', alpha=0.6,
                        label=f'B_entry={analyser.B_entry:.2f}')
            ax2.axhline(analyser.B_exit,  color='mediumpurple', linestyle='--', alpha=0.6,
                        label=f'B_exit={analyser.B_exit:.2f}')
            ax2.axhline(0, color='black', linewidth=0.5)
            for tr in analyser.transitions:
                ax2.axvline(tr.get('elapsed', 0),
                            color='green' if tr['state'] == 1 else 'gray',
                            alpha=0.5, linewidth=1.5)
            ax2.set_ylabel('SPRT λ')
            ax2.set_xlabel('Elapsed time (seconds)')
            ax2.legend(fontsize=8)
            ax2.grid(alpha=0.3)

            plt.tight_layout()
            plt.show()

        except ImportError:
            print(YELLOW("matplotlib not installed. Run: pip install matplotlib"))


if __name__ == '__main__':
    main()
