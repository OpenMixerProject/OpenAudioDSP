#!/usr/bin/env python3
"""Runs a DSP2 test program in the ADSP-21371 simulator of CCES (Windows, no hardware needed).

  python run_dsp2_sim.py bench_fx [-DNAME=VALUE ...]

The complete effect-DSP is linked with the original app.ldf, only dsp2.cpp (main) is replaced.
Set CCES_HOME if CCES is not installed in C:/Programme2/AnalogDevices/CCES2.
SIM_REPO selects another source tree, e.g. to compare two versions."""

import concurrent.futures, os, subprocess, sys, tempfile
from pathlib import Path

here = Path(__file__).resolve().parent
repo = Path(os.environ.get("SIM_REPO", here.parents[1]))
cces = Path(os.environ.get("CCES_HOME", "C:/Programme2/AnalogDevices/CCES2"))
target = repo / "targets/x32/dsp2"
test, defines = sys.argv[1], sys.argv[2:]
include = [
    "-I" + str(p)
    for p in (target / "system", target / "src", repo / "src/effects", repo / "include")
]
flags = (
    "-proc ADSP-21371 -si-revision 0.0 -O -Ov30 -ipa -DCORE0 -DNDEBUG -structs-do-not-overlap -no-const-strings "
    "-no-multiline -D__PROCESSOR_SPEED__=264000000 -double-size-32 -double-size-any -linear-simd -loop-simd"
).split()
sources = sorted((repo / "src/effects").glob("*.cpp")) + [
    s for s in (target / "src").glob("*.cpp") if s.name != "dsp2.cpp"
]
sources += sorted((target / "src").glob("*.s"))
sources += sorted((target / "system").glob("*.c")) + sorted(
    (target / "system/startup_ldf").glob("*.[cs]")
)
sources.append(here / "dsp2" / (test + ".cpp"))

with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as tmp:

    def compile_file(src):
        obj = src.stem + ".doj"
        if src.suffix == ".s":
            cmd = [
                cces / "easm21k.exe",
                "-proc",
                "ADSP-21371",
                "-si-revision",
                "0.0",
                "-DCORE0",
                "-DNDEBUG",
            ]
        else:
            cmd = [cces / "cc21k.exe", "-c", *flags, *include, *defines]
        return obj, subprocess.run(
            [*map(str, cmd), "-o", obj, str(src)],
            cwd=tmp,
            capture_output=True,
            text=True,
            errors="replace",
        )

    with concurrent.futures.ThreadPoolExecutor(8) as pool:
        results = list(pool.map(compile_file, sources))
    for obj, res in results:
        if res.returncode:
            sys.exit(f"{obj}:\n{res.stdout}{res.stderr}")
    link = subprocess.run(
        [
            str(cces / "cc21k.exe"),
            "-proc",
            "ADSP-21371",
            "-si-revision",
            "0.0",
            "-T",
            str(target / "system/startup_ldf/app.ldf"),
            "-no-mem",
            "-L",
            ".",
            "-flags-link",
            "-MDCORE0,-MDRELEASE,-e",
            "-o",
            "test.dxe",
            *[o for o, _ in results],
        ],
        cwd=tmp,
        capture_output=True,
        text=True,
        errors="replace",
    )
    if link.returncode:
        sys.exit(link.stdout + link.stderr)
    run = subprocess.run(
        [
            str(cces / "CCES_runner.exe"),
            "--target",
            "ADSP-2136x Family Simulator",
            "--platform",
            "ADSP-2136x Simulator",
            "--processor",
            "ADSP-21371",
            "-v2",
            "--timeout",
            "300000",
            str(Path(tmp) / "test.dxe"),
        ],
        cwd=tmp,
        capture_output=True,
        text=True,
        errors="replace",
    )
    out = run.stdout + run.stderr
    body = out.split("Client Request)", 1)[-1].split("State changed", 1)[0].strip()
    print(body or out)
    if (
        "FAILED" in body
        or "___lib_prog_term" not in out.split("Client Request)", 1)[-1]
    ):
        sys.exit("test failed or did not finish")
