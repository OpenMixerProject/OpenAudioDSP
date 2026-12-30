# Tests in the ADSP-21371 simulator

CCES 2.12.1 contains an instruction-set simulator (`CCES_runner.exe`). The scripts link a test program with
the complete DSP software and the original `app.ldf` and run it on a Windows PC, no hardware is needed:

    python run_dsp1_sim.py test_mixmatrix      # assembler kernels of the mixing matrix and the peak meters
    python run_dsp1_sim.py test_eq             # biquad kernel compared with biquad_trans() of ADI
    python run_dsp1_sim.py test_dynamics       # dynamics kernel compared with the C reference
    python run_dsp1_sim.py test_engine -DPART=1    # complete engine with all commands (PART=1, 2, 3)
    python run_dsp1_sim.py bench_dsp1          # cycles per block for different configurations

    python run_dsp2_sim.py test_interrupts -DFX_USE_REVERB=0 -DFX_USE_ROOMCAL=0 -DFX_USE_GUITARAMP=0
    python run_dsp2_sim.py bench_fx -DFX_USE_REVERB=0 -DFX_USE_DEFEEDBACK=0 -DFX_USE_ROOMCAL=0
    python run_dsp2_sim.py bench_rta -DFX_USE_REVERB=0 -DFX_USE_DEFEEDBACK=0 -DFX_USE_ROOMCAL=0

printf() needs a lot of memory, so some effects of DSP2 have to be disabled for the tests.
`bench_fx` prints a checksum of the output: compare two versions with the environment variable `SIM_REPO`.

Limits: the simulator does not model the wait states of the SDRAM and hangs when the SPORT-DMA is enabled.
The real load of effects with SDRAM buffers (reverb, room, delay, chorus, RTA) is therefore higher.

`run_sim_tests.sh` and `../host2` are older tests that use the previous directory layout.
