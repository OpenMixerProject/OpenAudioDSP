#!/usr/bin/env python3
"""Builds a test program with the complete DSP2 software and runs it in the simulator of CCES.

  python run_sim.py bench_binaural [-DNAME=VALUE ...]

Only dsp2.cpp (main) is replaced, the original app.ldf is used (plus a segment for printf). No hardware is needed.
Set CCES_HOME if CCES is not installed in C:/Programme2/AnalogDevices/CCES2.
SIM_OUT: directory for files (dxe, map); default is a temporary directory."""

import concurrent.futures, os, subprocess, sys, tempfile
from pathlib import Path

here = Path(__file__).resolve().parent
target = here.parent
cces = Path(os.environ.get("CCES_HOME", "C:/Programme2/AnalogDevices/CCES2"))
test, defines = sys.argv[1], sys.argv[2:]
include = ["-I" + str(target / "system"), "-I" + str(target / "src")]
flags = (
    "-proc ADSP-21371 -si-revision 0.0 -O -Ov30 -ipa -DCORE0 -DNDEBUG -structs-do-not-overlap -no-const-strings "
    "-no-multiline -D__PROCESSOR_SPEED__=264000000 -double-size-32 -double-size-any -linear-simd -loop-simd "
    "-section switch=seg_pmda"
).split()
sources = [s for s in sorted((target / "src").glob("*.cpp")) if s.name != "dsp2.cpp"]
sources += sorted((target / "src").glob("*.s"))
sources += sorted((target / "system").glob("*.c")) + sorted(
    (target / "system/startup_ldf").glob("*.[cs]")
)
sources.append(here / (test + ".cpp"))

with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as tmp:
    tmp = os.environ.get("SIM_OUT", tmp)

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
            # functional tests need space for printf(): optimize everything but the signal processing for size
            if test.startswith("test_") and src.stem not in ("binaural", "reverb"):
                cmd.append("-Ov0")
        return obj, subprocess.run(
            [*map(str, cmd), "-o", obj, str(src)],
            cwd=tmp,
            capture_output=True,
            text=True,
            errors="replace",
        )

    with concurrent.futures.ThreadPoolExecutor(6) as pool:
        results = list(pool.map(compile_file, sources))
    for obj, res in results:
        if res.returncode:
            sys.exit(f"{obj}:\n{res.stdout}{res.stderr}")
        if res.stdout + res.stderr and "-v" in os.environ.get("SIM_FLAGS", ""):
            print(obj, res.stdout, res.stderr)
    # printf() of the tests needs more program memory: use the ends of block 2 and 3 for it
    ldf = (target / "system/startup_ldf/app.ldf").read_text(encoding="latin-1")
    if test != "../src/dsp2":
        for old, new in (
            (
                "START(0x000E0000) END(0x000E1FFF) WIDTH(32) }",
                "START(0x000E0000) END(0x000E1CFF) WIDTH(32) }\n"
                "   mem_test_pm48 { TYPE(PM RAM) START(0x000E1356) END(0x000E1554) WIDTH(48) }",
            ),
            (
                "START(0x000C0000) END(0x000C1FFF) WIDTH(32) }",
                "START(0x000C0000) END(0x000C1DFF) WIDTH(32) }\n"
                "   mem_test2_pm48 { TYPE(PM RAM) START(0x000C1400) END(0x000C1554) WIDTH(48) }",
            ),
            (
                "      dxe_block2_pm_data\n",
                "      dxe_test2_code { INPUT_SECTIONS( $OBJS_LIBS(seg_pmco) ) } > mem_test2_pm48\n"
                "      dxe_test_code { INPUT_SECTIONS( $OBJS_LIBS(seg_pmco) ) } > mem_test_pm48\n"  # printf: 481 words in one piece
                "      dxe_block2_pm_data\n",
            ),
        ):
            assert ldf.count(old) == 1, old
            ldf = ldf.replace(old, new)
    (Path(tmp) / "test.ldf").write_text(ldf, encoding="latin-1")
    link = subprocess.run(
        [
            str(cces / "cc21k.exe"),
            "-proc",
            "ADSP-21371",
            "-si-revision",
            "0.0",
            "-T",
            "test.ldf",
            "-no-mem",
            "-L",
            ".",
            "-flags-link",
            "-MDCORE0,-MDRELEASE,-e",
            "-map",
            "test.map.xml",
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
    if test == "../src/dsp2":
        sys.exit("firmware linked")  # link only: the main loop never ends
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
