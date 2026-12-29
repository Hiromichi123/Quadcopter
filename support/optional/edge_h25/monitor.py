"""One JSON sample every 0.5 s. Linux available memory already includes reclaimable cache."""

import json
import time
from pathlib import Path


def read(p, default=""):
    try:
        return Path(p).read_text().strip()
    except (OSError, TypeError, UnicodeError):
        return default


zones = {
    read(p / "type"): p / "temp"
    for p in Path("/sys/class/thermal").glob("thermal_zone*")
}
rails = sorted(Path("/sys/bus/i2c/drivers/ina3221/1-0040/hwmon").glob("hwmon*"))


def power():
    if not rails:
        return None
    return (
        sum(
            int(read(rails[0] / f"in{n}_input", "0"))
            * int(read(rails[0] / f"curr{n}_input", "0"))
            for n in range(1, 4)
        )
        / 1e6
    )


def sample():
    m = {
        s.split(":")[0]: int(s.split()[1])
        for s in read("/proc/meminfo").splitlines()
        if "kB" in s
    }
    cpu = list(map(int, read("/proc/stat").splitlines()[0].split()[1:9]))
    rss = 0
    for p in Path("/proc").glob("[0-9]*"):
        if read(p / "comm") == "llama-server":
            rss += sum(
                int(x.split()[1])
                for x in read(p / "status").splitlines()
                if x.startswith("VmRSS:")
            )
    temps = [int(read(p, "0")) / 1000 for p in zones.values()]
    return dict(
        t=time.time(),
        watts=power(),
        used=(m["MemTotal"] - m["MemAvailable"]) / 1024,
        available=m["MemAvailable"] / 1024,
        swap=(m["SwapTotal"] - m["SwapFree"]) / 1024,
        cache=m["Cached"] / 1024,
        rss=rss / 1024,
        gpu=int(read("/sys/devices/platform/17000000.gpu/load", "-10")) / 10,
        hot=max(temps),
        busy=sum(cpu) - cpu[3] - cpu[4],
        ticks=sum(cpu),
    )


if __name__ == "__main__":
    while True:
        print(json.dumps(sample()), flush=True)
        time.sleep(0.5)
