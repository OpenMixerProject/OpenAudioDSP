"""Runs compare/dsp1/trace.c with the project's own script and the user's CCES licence."""

import os, sys, shutil, tempfile, subprocess

here = os.path.dirname(os.path.abspath(__file__))
repo = os.environ.get("SIM_REPO", r"C:\Claude\CCES\OpenAudioDSP")
with tempfile.TemporaryDirectory() as t:
    shutil.copy(repo + "/tests/cces-sim/run_dsp1_sim.py", t)
    shutil.copytree(here + "/dsp1", t + "/dsp1")
    r = subprocess.run(
        [sys.executable, t + "/run_dsp1_sim.py", sys.argv[1], *sys.argv[2:]],
        env={**os.environ, "SIM_REPO": repo},
        capture_output=True,
        text=True,
    )
    print(r.stdout)
    print(r.stderr, file=sys.stderr)
    sys.exit(r.returncode)
