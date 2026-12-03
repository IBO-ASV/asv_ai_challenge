"""Package a participant program for Docker without executing source at build time."""
import argparse
import contextlib
import io
from pathlib import Path
import subprocess
import tarfile
import uuid

from challenge import SIM


def package(code):
    payload = code.encode()
    if not payload or len(payload) > 65536:
        raise ValueError("source must be 1–65536 bytes")
    recipe = (f"FROM {SIM}\nCOPY policy.py /policy.py\n"
              'USER 65534:65534\nENTRYPOINT ["/usr/bin/python3","-I","-B","-u","/policy.py"]\n')
    stream = io.BytesIO()
    with tarfile.open(fileobj=stream, mode="w") as archive:
        for name, data in (("Dockerfile", recipe.encode()), ("policy.py", payload)):
            entry = tarfile.TarInfo(name)
            entry.size = len(data)
            entry.mode = 0o444
            archive.addfile(entry, io.BytesIO(data))
    return stream.getvalue()


@contextlib.contextmanager
def built(code):
    tag = "ibo-submission:" + uuid.uuid4().hex
    try:
        build = subprocess.run(["docker", "build", "--network=none", "-q", "-t", tag, "-"],
                               input=package(code), capture_output=True, timeout=300)
        if build.returncode:
            raise RuntimeError(build.stderr.decode(errors="replace")[-500:])
        yield tag
    finally:
        subprocess.run(["docker", "image", "rm", tag], capture_output=True, timeout=30)


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("policy", type=Path)
    p.add_argument("output", type=Path)
    args = p.parse_args()
    data = package(args.policy.read_text(encoding="utf8"))
    with args.output.open("xb") as out:
        out.write(data)
