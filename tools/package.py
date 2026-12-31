"""Build the compact source ZIP or add Windows deployment assets with --windows."""
from argparse import ArgumentParser
from hashlib import sha256
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZIP_STORED, ZipFile

root = Path(__file__).resolve().parents[1]


def files(windows):
    for name in ("VERSION", "CHANGELOG.md", "README.md", "WINDOWS_CODEX.md", "main.py", "run.cmd", "setup_windows.cmd",
                 "run.sh", "env.sh", "test.sh", "requirements.txt", "requirements-linux.lock",
                 "requirements-epc.txt", ".gitignore"):
        yield root/name
    folders = ["config", "docs", "isim", "models", "tests", "tools"]
    if windows:
        for name in ["requirements-win312.lock", "reference/01_i-sim_WBS_终版.xlsx",
                     "reference/hrcsi-0.0.8/html/index.html", "reference/华数Python二次开发接口可用性清单.md"]:
            if not (root/"windows"/name).is_file():
                raise FileNotFoundError(name)
        lock = (root/"windows/requirements-win312.lock").read_text(encoding="ascii").splitlines()
        want = {s.split("--hash=sha256:")[1] for s in lock if s.strip() and not s.startswith("#")}
        found = {sha256(p.read_bytes()).hexdigest() for p in (root/"windows/wheels").glob("*.whl")}
        if not want or want!=found:
            raise ValueError("Windows wheel set differs from the lock file")
        folders.append("windows")
    for folder in folders:
        for path in sorted((root/folder).rglob("*")):
            if (path.is_file() and not path.is_symlink() and path.name!="joint_settings.json"
                    and not {"__pycache__", ".doctrees", ".git"}.intersection(path.parts)
                    and not path.name.startswith(("~$", ".~"))):
                yield path


def build(windows):
    dest = root/("i-Sim-Windows-x64.zip" if windows else "i-Sim-source.zip")
    temp = dest.with_suffix(".tmp.zip")
    seen = set()
    with ZipFile(temp, "w", compression=ZIP_DEFLATED) as archive:
        for path in files(windows):
            name = "i-Sim/" + path.relative_to(root).as_posix()
            if name.casefold() in seen or any(ch in name for ch in '<>:"\\|?*'):
                raise ValueError(name)
            seen.add(name.casefold())
            archive.write(path,name,compress_type=ZIP_STORED if path.suffix==".whl" else ZIP_DEFLATED)
    with ZipFile(temp) as archive:
        broken = archive.testzip()
        if broken:
            raise ValueError(broken)
    temp.replace(dest)
    print(dest,len(seen),"files")
    if windows:
        with dest.open("rb") as f:
            digest = sha256()
            for chunk in iter(lambda:f.read(1024*1024), b""):
                digest.update(chunk)
        dest.with_suffix(".zip.sha256").write_text(f"{digest.hexdigest()}  {dest.name}\n",encoding="ascii")


if __name__ == "__main__":
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--windows",action="store_true")
    build(parser.parse_args().windows)
