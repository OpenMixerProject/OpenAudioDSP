# DSP-Project for usage with OpenSource toolchain for the SHARC ADSP21371

At the moment only DSP1 is supported as there is no open source C++ compiler at the moment, but we are working on it

## Preparations
Clone the following repositories:
https://github.com/OpenMixerProject/open-sharc-toolchain
https://github.com/OpenMixerProject/open-sharc-sim

build the DSP-binaries like this

```sh
MSYS_NO_PATHCONV=1 wsl -e bash dsp1-open/tools/dsp1.sh tools    # rebuild the toolchain and simulator
MSYS_NO_PATHCONV=1 wsl -e bash dsp1-open/tools/dsp1.sh          # build DSP1-binary
```
