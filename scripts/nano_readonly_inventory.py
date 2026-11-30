"""Read candidate runtime evidence on Nano without starting any ROS processes."""
import hashlib
import json
import os
import platform
import shutil
from pathlib import Path


def collect():
    rows = []
    for proc in Path("/proc").glob("[0-9]*"):
        try:
            args = (proc / "cmdline").read_bytes().replace(b"\0", b" ").decode(errors="replace")
            names = ("astrbot_ex", "astrbot-ex", "jetmax_joint_nodes", "jetmax_joints",
                     "joint_nodes", "dual_raw_bridge", "vision_session.py", "orbbec", "nav2_")
            matched = [name for name in names if name in args]
            if not matched or int(proc.name) == os.getpid():
                continue
            env = dict(pair.split(b"=", 1) for pair in (proc / "environ").read_bytes().split(b"\0") if b"=" in pair)
            keys = ("ROS_DOMAIN_ID", "ROS_DISTRO", "RMW_IMPLEMENTATION", "AMENT_PREFIX_PATH", "ASTRBOTEX_DATA_DIR")
            maps = {line.split()[-1] for line in (proc / "maps").read_text().splitlines()
                    if "jetmax_joint_interfaces" in line and ".so" in line}
            libs = {lib: hashlib.sha256(Path(lib).read_bytes()).hexdigest()
                    for lib in maps if Path(lib).is_file()}
            rows.append(dict(pid=int(proc.name), roles=matched, cwd=os.readlink(proc / "cwd"),
                             env={k:env[k.encode()].decode() for k in keys if k.encode() in env},
                             mapped_typesupport=libs))
        except (OSError, UnicodeError):
            continue
    mem = dict(line.split(":", 1) for line in Path("/proc/meminfo").read_text().splitlines())
    return dict(host=platform.node(), arch=platform.machine(), processes=rows,
                memory_available_kib=int(mem["MemAvailable"].split()[0]),
                temp_free_bytes=shutil.disk_usage("/tmp").free)


if __name__ == "__main__":
    print(json.dumps(collect(), indent=2))
