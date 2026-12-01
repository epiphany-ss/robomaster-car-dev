"""Fetch the official CUDA wheel with bounded, resumable HTTP range jobs."""
import concurrent.futures
import hashlib
from pathlib import Path
import shutil
import subprocess

ROOT = Path(__file__).resolve().parents[1]
URL = "https://download.pytorch.org/whl/cu128/torch-2.10.0%2Bcu128-cp310-cp310-win_amd64.whl"
SIZE = 2867370185
SHA256 = "14d2831b9292c3a9b0d80116451315a08ffe8db745d403d06000bc47165b1f9e"
TARGET = ROOT / "pip-cache/wheels/torch-2.10.0+cu128-cp310-cp310-win_amd64.whl"
PARTS = ROOT / "pip-cache/torch-segments"
CHUNK = 64 * 1024 * 1024


def digest(path):
    sha = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(4 * 1024 * 1024), b""):
            sha.update(block)
    return sha.hexdigest()


def fetch(index):
    start = index * CHUNK
    end = min(SIZE - 1, start + CHUNK - 1)
    part = PARTS / ("{:03d}.part".format(index))
    if part.exists() and part.stat().st_size == end - start + 1:
        return part
    args = ["curl.exe", "--ipv4", "--location", "--fail", "--silent", "--show-error",
            "--noproxy", "*", "--retry", "6", "--retry-all-errors",
            "--retry-delay", "2", "--connect-timeout", "20", "--max-time", "600",
            "--range", "{}-{}".format(start, end), "--output", str(part), URL]
    subprocess.run(args, check=True)
    if part.stat().st_size != end - start + 1:
        raise RuntimeError("Unexpected HTTP range size: " + part.name)
    print("part {} / {} ready".format(index + 1, (SIZE + CHUNK - 1) // CHUNK), flush=True)
    return part


def main():
    if TARGET.is_file() and TARGET.stat().st_size == SIZE and digest(TARGET) == SHA256:
        print("Official torch wheel already verified", flush=True)
        return
    TARGET.parent.mkdir(parents=True, exist_ok=True)
    PARTS.mkdir(parents=True, exist_ok=True)
    count = (SIZE + CHUNK - 1) // CHUNK
    with concurrent.futures.ThreadPoolExecutor(max_workers=8) as pool:
        parts = list(pool.map(fetch, range(count)))
    temporary = TARGET.with_suffix(".download")
    with temporary.open("wb") as output:
        for part in parts:
            with part.open("rb") as source:
                shutil.copyfileobj(source, output, 4 * 1024 * 1024)
    if temporary.stat().st_size != SIZE or digest(temporary) != SHA256:
        raise RuntimeError("Official torch wheel checksum mismatch")
    temporary.replace(TARGET)
    print("Official CUDA torch wheel SHA256 verified", flush=True)


if __name__ == "__main__":
    main()
