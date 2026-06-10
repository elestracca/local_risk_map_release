#!/usr/bin/env python3
"""External CPU/RAM monitor for the risk-aware navigation pipeline.

Samples processes matching configured cmdline patterns at a fixed rate and
writes a per-process CSV. Optionally captures `rostopic hz` / `ros2 topic hz`
rates in background threads for the topics passed via --topic-hz.

Notes:
  - CPU% is per-core (psutil convention): a fully-loaded N-threaded process
    can exceed 100% (up to N_cpu * 100%).
  - Processes are rediscovered periodically, so it is safe to start the monitor
    before the pipeline and let nodes appear later.

Usage:
  python3 perf_monitor.py --out perf_empty_high.csv --rate 2 \
      --topic-hz risk_map="/opt/ros/noetic/bin/rostopic hz /darko/local_weighted_map" \
      --topic-hz tracked="/opt/ros/noetic/bin/rostopic hz /tracked_obstacles" \
      --topic-hz cmd_vel="/opt/ros/noetic/bin/rostopic hz /nominal_cmd_vel"

"""

import argparse
import csv
import re
import shlex
import signal
import subprocess
import sys
import threading
import time
from collections import defaultdict
from pathlib import Path

import psutil


PATTERNS = [
    ("detection_extract",  r"obstacle_extractor_node"),
    ("detection_track",    r"obstacle_tracker_node"),
    ("laser_merger",       r"ira_laser_tools|laserscan_multi_merger"),
    ("risk_local_map",     r"\brisk_local_map\b"),
    ("risk_area_map",      r"risk_area_map\.py"),
    ("merge_mapper",       r"merge_mapper"),
    ("cmd_vel_noiser",     r"cmd_vel_noiser"),
    ("risk_planner",       r"risk_anytime.*\.py|replanning_server"),
    ("mppi",               r"controller_server|nav2_controller"),
    ("nav2_bt",            r"bt_navigator"),
    ("amcl",               r"\bamcl\b"),
    ("move_base",          r"\bmove_base\b"),
    ("gazebo",             r"gzserver|gzclient"),
    ("ros1_bridge",        r"ros1_bridge|parameter_bridge"),
    ("goal_py",            r"goal\.py"),
]


def find_processes(patterns, known):
    """Discover new processes matching patterns, skipping already-tracked PIDs."""
    known_pids = {p.pid for procs in known.values() for p in procs}
    new = defaultdict(list)
    for proc in psutil.process_iter(["pid", "cmdline"]):
        try:
            if proc.pid in known_pids:
                continue
            cmdline = " ".join(proc.info["cmdline"] or [])
        except (psutil.NoSuchProcess, psutil.AccessDenied):
            continue
        if not cmdline:
            continue
        for label, pat in patterns:
            if re.search(pat, cmdline):
                new[label].append(proc)
                try:
                    proc.cpu_percent(interval=None)
                except (psutil.NoSuchProcess, psutil.AccessDenied):
                    pass
                break
    return new


def sample(processes):
    out = {}
    for label, procs in processes.items():
        cpu = 0.0
        rss = 0
        alive = []
        for p in procs:
            try:
                cpu += p.cpu_percent(interval=None)
                rss += p.memory_info().rss
                alive.append(p)
            except (psutil.NoSuchProcess, psutil.AccessDenied):
                continue
        out[label] = (cpu, rss, len(alive))
        processes[label] = alive
    return out


class TopicHzCapture(threading.Thread):
    """Capture average publish rate of a topic by running `rostopic hz` /
    `ros2 topic hz` in a subprocess and parsing its stdout.

    `rostopic hz` uses Python print() which block-buffers stdout when piped, so
    we prefix the command with `stdbuf -oL` to force line buffering — otherwise
    we'd never see a single line until the pipe filled (~4 KB). stderr is
    redirected to a sidecar file so subprocess errors (missing master, unknown
    topic, command not in PATH) are visible.
    """

    HZ_RE = re.compile(r"average rate:\s*([0-9.]+)")

    def __init__(self, label, cmd, stderr_path):
        super().__init__(daemon=True)
        self.label = label
        # prepend stdbuf -oL so the child's stdout is line-buffered
        self.cmd = ["stdbuf", "-oL"] + cmd
        self.stderr_path = stderr_path
        self.last_rate = float("nan")
        self.proc = None
        self._stop = threading.Event()

    def run(self):
        import os
        env = os.environ.copy()
        env["PYTHONUNBUFFERED"] = "1"  # Python's own buffering ignores stdbuf
        try:
            err_f = open(self.stderr_path, "w")
            self.proc = subprocess.Popen(
                self.cmd,
                stdout=subprocess.PIPE,
                stderr=err_f,
                text=True,
                bufsize=1,
                env=env,
            )
        except FileNotFoundError as e:
            print(f"# topic-hz {self.label}: {e}", file=sys.stderr)
            return
        for line in self.proc.stdout:
            if self._stop.is_set():
                break
            m = self.HZ_RE.search(line)
            if m:
                try:
                    self.last_rate = float(m.group(1))
                except ValueError:
                    pass

    def stop(self):
        self._stop.set()
        if self.proc and self.proc.poll() is None:
            self.proc.terminate()
            try:
                self.proc.wait(timeout=1.0)
            except subprocess.TimeoutExpired:
                self.proc.kill()


def main():
    parser = argparse.ArgumentParser(
        description="External CPU/RAM monitor for the risk-aware navigation pipeline.")
    parser.add_argument("--out", type=Path, default=Path("perf_log.csv"),
                        help="Output CSV path")
    parser.add_argument("--rate", type=float, default=2.0,
                        help="Sampling rate in Hz (default 2)")
    parser.add_argument("--rediscover-every", type=float, default=3.0,
                        help="Seconds between process rediscovery (default 3)")
    parser.add_argument("--duration", type=float, default=0.0,
                        help="Stop after N seconds (0 = run until Ctrl-C)")
    parser.add_argument("--topic-hz", action="append", default=[],
                        metavar="LABEL=CMD",
                        help='e.g. --topic-hz risk_map="rostopic hz /darko/local_weighted_map". '
                             "Pass multiple times.")
    parser.add_argument("--system", action="store_true",
                        help="Also log total system CPU%% and RAM%%")
    args = parser.parse_args()

    topics = []
    for spec in args.topic_hz:
        if "=" not in spec:
            print(f"Bad --topic-hz spec: {spec}", file=sys.stderr)
            sys.exit(2)
        label, cmd = spec.split("=", 1)
        label = label.strip()
        stderr_path = args.out.with_suffix(f".{label}.stderr.log")
        topics.append(TopicHzCapture(label, shlex.split(cmd.strip()),
                                     stderr_path=str(stderr_path)))
    for t in topics:
        t.start()

    processes = defaultdict(list)
    discovered = find_processes(PATTERNS, processes)
    for label, procs in discovered.items():
        processes[label].extend(procs)
    time.sleep(0.1)

    n_cpus = psutil.cpu_count(logical=True) or 1
    print(f"# host has {n_cpus} logical CPUs; per-process CPU% is per-core "
          f"(max {n_cpus * 100}%)")
    for label, _ in PATTERNS:
        procs = processes.get(label, [])
        if procs:
            print(f"#   {label}: " + ", ".join(f"pid={p.pid}" for p in procs))
        else:
            print(f"#   {label}: (not running yet)")

    headers = ["t_wall", "t_mono"]
    if args.system:
        headers += ["sys_cpu_pct", "sys_mem_pct"]
    for label, _ in PATTERNS:
        headers += [f"{label}_cpu", f"{label}_rss_mb", f"{label}_n"]
    for t in topics:
        headers.append(f"{t.label}_hz")

    stop_event = threading.Event()
    signal.signal(signal.SIGINT,  lambda *_: stop_event.set())
    signal.signal(signal.SIGTERM, lambda *_: stop_event.set())

    if args.system:
        psutil.cpu_percent(interval=None)

    period = 1.0 / args.rate
    last_rediscover = 0.0
    t_start = time.monotonic()
    t_next = t_start + period

    with args.out.open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(headers)
        while not stop_event.is_set():
            if args.duration > 0 and (time.monotonic() - t_start) >= args.duration:
                break

            now = time.monotonic()
            sleep_s = t_next - now
            if sleep_s > 0:
                if stop_event.wait(timeout=sleep_s):
                    break
            t_next += period

            if (time.monotonic() - last_rediscover) >= args.rediscover_every:
                discovered = find_processes(PATTERNS, processes)
                for label, procs in discovered.items():
                    if procs:
                        processes[label].extend(procs)
                        print(f"# +{label}: " +
                              ", ".join(f"pid={p.pid}" for p in procs))
                last_rediscover = time.monotonic()

            row = [f"{time.time():.3f}", f"{time.monotonic() - t_start:.3f}"]
            if args.system:
                row += [f"{psutil.cpu_percent(interval=None):.2f}",
                        f"{psutil.virtual_memory().percent:.2f}"]
            samples = sample(processes)
            for label, _ in PATTERNS:
                cpu, rss, n = samples.get(label, (0.0, 0, 0))
                row += [f"{cpu:.2f}", f"{rss / (1024 * 1024):.2f}", str(n)]
            for t in topics:
                row.append(f"{t.last_rate:.3f}")
            writer.writerow(row)
            f.flush()

    for t in topics:
        t.stop()
    print(f"# wrote {args.out}")


if __name__ == "__main__":
    main()
