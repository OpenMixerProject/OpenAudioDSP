#!/bin/sh
# builds the PC-testbench for fxDeFeedback v2
g++ -O3 -march=native -ffast-math -Wno-unknown-pragmas -Wno-unused-result -DDFB_PC_TEST \
    -Ipc -I../src dfb_sim.cpp ../src/fxDeFeedback.cpp pc/fxBase.cpp pc/helperFcn.cpp -o dfb_sim
