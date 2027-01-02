"""Copies the working trees of toolchain and simulator to WSL (LF line ends): sync.py SOURCE DEST"""

import os, subprocess, sys

src, dst, n = sys.argv[1], sys.argv[2], 0
for repo in ("open-sharc-toolchain", "open-sharc-sim"):
    s0, d0 = os.path.join(src, repo), os.path.join(dst, repo)
    files = subprocess.run(
        [
            "git",
            "-c",
            "safe.directory=*",
            "-C",
            s0,
            "ls-files",
            "-co",
            "--exclude-standard",
            "-z",
        ],
        check=True,
        capture_output=True,
    ).stdout.split(b"\0")
    for f in (f.decode() for f in files if f):
        s, d = os.path.join(s0, f), os.path.join(d0, f)
        if not os.path.isfile(s):
            continue
        b = open(s, "rb").read()
        if b"\0" not in b[:8000]:
            b = b.replace(b"\r\n", b"\n")
        if os.path.exists(d) and open(d, "rb").read() == b:
            continue
        os.makedirs(os.path.dirname(d), exist_ok=True)
        open(d, "wb").write(b)
        n += 1
        if b[:2] == b"#!":
            os.chmod(d, 0o755)
print("synced", n, "files")
