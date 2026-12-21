import csv
import os
from collections import Counter
from pathlib import Path
from time import monotonic as clock


def read(p, scale):
    try:
        return round(float(Path(p).read_text()) / scale, 1)
    except (ValueError, OSError):
        return None


def counters():
    lines = Path("/proc/stat").read_text().splitlines()[:9]
    cores = []
    for line in lines:
        v = list(map(int, line.split()[1:9]))
        cores.append((sum(v), sum(v) - sum(v[3:5])))
    return cores


def tasks():
    output = {}
    for p in Path("/proc").glob("[0-9]*"):
        try:
            if os.readlink(p / "cwd") != os.getcwd():
                continue
            stat = (p / "stat").read_text().split()
            name = stat[1][1:-1]
            if name == "python3":
                args = (p / "cmdline").read_bytes()
                if b"inference.py" in args:
                    name = "vision_rknn"
                elif b"follow_planner" in args:
                    name = "follow_planner"
                elif b"follow_bridge" in args:
                    name = "follow_bridge"
                else:
                    name = (
                        "depth"
                        if b"depth.py" in args
                        else "bridge"
                        if b"bridge.py" in args
                        else "launch"
                    )
            output[p.name] = (
                name,
                (int(stat[13]) + int(stat[14])) / os.sysconf("SC_CLK_TCK"),
                int(stat[23]) * os.sysconf("SC_PAGE_SIZE") / 1048576,
                next(
                    (
                        line.split(":", 1)[1].strip()
                        for line in (p / "status").read_text().splitlines()
                        if line.startswith("Cpus_allowed_list:")
                    ),
                    None,
                ),
            )
        except (OSError, IndexError):
            pass
    return output


class Monitor:
    def __init__(self):
        self.cores = counters()
        self.t = clock()
        self.procs = tasks()
        self.files = {}
        self.fields = None
        self.drops = 0

    def lines(self, file):
        if not Path(file).exists():
            return
        f = self.files.setdefault(file, None)
        if f is None:
            f = self.files[file] = open(file, errors="replace")
        while True:
            offset = f.tell()
            s = f.readline()
            if not s.endswith("\n"):
                f.seek(offset)
                break
            yield s

    def sample(self):
        cores = counters()
        t = clock()
        procs = tasks()
        load = [round(100 * (d - b) / max(1, c - a), 1) for (a, b), (c, d) in zip(self.cores, cores)]
        cpu = Counter()
        rss = Counter()
        affinity = {}
        for pid, (name, total, mem, allowed) in procs.items():
            affinity.setdefault(name, set()).add(allowed)
            if pid in self.procs:
                cpu[name] += round((total - self.procs[pid][1]) * 100 / (t - self.t), 1)
            rss[name] += round(mem)
        self.cores, self.t, self.procs = cores, t, procs
        ram = {
            k.split(":")[0]: int(k.split()[1])
            for k in Path("/proc/meminfo").read_text().splitlines()
            if k.startswith(("MemAvailable:", "MemTotal:"))
        }
        mhz = [
            read("/sys/devices/system/cpu/cpu%d/cpufreq/scaling_cur_freq" % i, 1000) for i in range(8)
        ]
        temp = read("/sys/class/thermal/thermal_zone0/temp", 1000)
        depth = []
        nav = []
        for row in self.lines("depth.log"):
            if row.startswith("depth "):
                a = row.split()
                depth.append([float(a[i]) for i in (2, 4, 5, 6)])
            if row.startswith("discard "):
                self.drops += 1
        for row in self.lines("commands.csv"):
            vals = next(csv.reader([row]))
            if self.fields is None:
                self.fields = vals
                continue
            d = dict(zip(self.fields, vals))
            nav.append(
                [float(d[k]) for k in ("sim_s", "gate_ms", "v_raw", "v_final", "w_final")]
                + [d["reason"], d["guidance"], d["visual_speed_limit_m_s"]]
            )
        try:
            npu_load = Path("/sys/kernel/debug/rknpu/load").read_text().strip()
        except OSError:
            npu_load = None
        return dict(
            npu_load=npu_load,
            vision_frames=sum(1 for _ in self.lines("follow/VISION.jsonl")),
            affinity={name: sorted(str(mask) for mask in masks) for name, masks in affinity.items()},
            load=load,
            mhz=mhz,
            temp=temp,
            used=(ram["MemTotal"] - ram["MemAvailable"]) // 1024,
            total=ram["MemTotal"] // 1024,
            cpu=cpu,
            rss=rss,
            depth=depth,
            nav=nav,
            drops=self.drops,
        )
