"""Run independent local checks. Optional TCP/UDP tests bind only to localhost."""
import argparse
from datetime import datetime
import os
from pathlib import Path
import platform
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--loopback", action="store_true", help="only run TCP and UDP loopback checks")
    args = parser.parse_args()
    if not __debug__ or sys.prefix == sys.base_prefix:
        raise SystemExit("Use the project venv without -O.")
    env = os.environ.copy()
    for key in ("PYTHONHOME", "PYTHONPATH", "PYTHONOPTIMIZE", "QT_PLUGIN_PATH",
                "QT_QPA_PLATFORM_PLUGIN_PATH", "MUJOCO_GL", "PYOPENGL_PLATFORM"):
        env.pop(key, None)
    env.update(PYTHONUTF8="1", PYTHONUNBUFFERED="1", QT_QPA_PLATFORM="offscreen")
    if sys.platform.startswith("linux"):
        env["MUJOCO_GL"]="egl"
    samples = sorted((ROOT/"windows"/"samples").glob("*.csv"))
    if args.loopback:
        cases = [["-m","tests.motion","--udp"], ["-m","tests.epc","--tcp"], ["-m","tests.bridge"]]
    else:
        cases = [["-m","pip","--disable-pip-version-check","check"],
                 ["-m","pip","--disable-pip-version-check","list","--local"],
                 ["-m","tests.smoke"], ["-m","tests.sidebar"], ["-m","tests.motion"],
                 ["-m","tests.csv_replay", *map(str,samples)], ["-m","tests.scene"],
                 ["-m","tests.cad_dynamics"], ["-m","tests.axes"], ["-m","tests.epc"]]
    group = "loopback" if args.loopback else "local"
    out = ROOT/"output"/"acceptance"
    out.mkdir(parents=True,exist_ok=True)
    path = out/f"{group}_{datetime.now():%Y%m%d_%H%M%S_%f}.log"
    failed = []
    with path.open("x",encoding="utf-8") as log:
        def emit(line):
            print(line,flush=True)
            print(line,file=log,flush=True)
        emit(f"{datetime.now().isoformat()}  {platform.platform()}  {platform.machine()}")
        emit(f"{sys.executable}  {sys.version}")
        emit(f"Report: {path}")
        for case in cases:
            emit(">>> python " + " ".join(case))
            try:
                result = subprocess.run([sys.executable,*case],cwd=ROOT,env=env,
                    stdout=subprocess.PIPE,stderr=subprocess.STDOUT,timeout=360)
                emit(result.stdout.decode("utf-8","replace").rstrip())
                code = result.returncode
            except subprocess.TimeoutExpired as exc:
                emit((exc.stdout or b"").decode("utf-8","replace"))
                code = "timeout"
            if code:
                failed.append(" ".join(case))
            emit(f"exit={code}")
        emit(f"{len(cases)-len(failed)}/{len(cases)} checks passed. Failures: {failed}")
    return int(bool(failed))


if __name__ == "__main__":
    sys.exit(main())
