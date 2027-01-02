// Processes a WAV file with fxRoom on the PC to listen to the effect without a console:
//
//   c++ -std=c++17 -O2 -Wno-unknown-pragmas -Isrc/effects -Itests/host tests/host/room_wav.cpp src/effects/roomKernel.cpp -o room_wav
//   ./room_wav in.wav out.wav preset=stage dry=1 early=-6
//   ./room_wav impulse out.wav          (impulse response of the left input)
//
// Input: 16, 24 or 32 bit PCM or 32 bit float with 48kHz, mono or stereo. Output: 32 bit float, stereo
#include <algorithm>
#include <memory>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <string>
#include <vector>
#include "room_params.h"

static uint32_t read32(const std::vector<uint8_t>& d, size_t i) { return d[i] | d[i + 1] << 8 | d[i + 2] << 16 | (uint32_t)d[i + 3] << 24; }
static uint32_t read16(const std::vector<uint8_t>& d, size_t i) { return d[i] | d[i + 1] << 8; }

static const char* readWav(const char* name, std::vector<float> out[2]) {
	FILE* file = fopen(name, "rb");
	if (!file) return "cannot open input file";
	std::vector<uint8_t> d;
	uint8_t block[65536];
	for (size_t n; (n = fread(block, 1, sizeof(block), file)) > 0;) d.insert(d.end(), block, block + n);
	fclose(file);
	if (d.size() < 12 || memcmp(&d[0], "RIFF", 4) || memcmp(&d[8], "WAVE", 4)) return "not a WAV file";

	uint32_t format = 0, channels = 0, bits = 0;
	for (size_t pos = 12; pos + 8 <= d.size();) {
		size_t size = read32(d, pos + 4), data = pos + 8;
		if (!memcmp(&d[pos], "fmt ", 4) && size >= 16 && data + size <= d.size()) {
			format = read16(d, data);
			channels = read16(d, data + 2);
			bits = read16(d, data + 14);
			if (format == 0xFFFE && size >= 26) format = read16(d, data + 24); // extensible
			if (read32(d, data + 4) != 48000) return "samplerate has to be 48kHz";
		} else if (!memcmp(&d[pos], "data", 4)) {
			bool pcm = format == 1 && (bits == 16 || bits == 24 || bits == 32);
			if ((!pcm && !(format == 3 && bits == 32)) || channels < 1 || channels > 2) return "unsupported format";
			size_t bytes = bits / 8, end = std::min(data + size, d.size());
			for (size_t i = data; i + bytes * channels <= end; i += bytes * channels) {
				for (uint32_t ch = 0; ch < 2; ch++) {
					size_t p = i + (channels == 2 ? ch : 0) * bytes;
					uint32_t raw = 0;
					for (size_t b = 0; b < bytes; b++) raw |= (uint32_t)d[p + b] << (32 - bits + 8 * b);
					float x;
					if (format == 3) {
						memcpy(&x, &raw, 4);
						x *= 2147483648.0f;
					} else
						x = (float)(int32_t)raw;
					out[ch].push_back(x);
				}
			}
			return nullptr;
		}
		pos = data + size + (size & 1);
	}
	return "no audio data";
}

int main(int argc, char* argv[]) {
	RoomSettings s;
	if (argc < 3) {
		printf("room_wav <in.wav|impulse> <out.wav> [preset=club|theater|stage|rehearsal] [size= rt60= bass= high= predelay= diffusion= early= late= width= lowcut= highcut= dry=]\n");
		return 1;
	}
	const struct {
		const char* name;
		float* value;
	} parameters[] = {{"size", &s.size}, {"rt60", &s.rt60}, {"bass", &s.bass}, {"high", &s.high}, {"predelay", &s.predelayMs},
		{"diffusion", &s.diffusion}, {"early", &s.earlyDb}, {"late", &s.lateDb}, {"width", &s.width}, {"lowcut", &s.lowCut}, {"highcut", &s.highCut}, {"dry", &s.dry}};
	for (int i = 3; i < argc; i++) {
		std::string arg = argv[i];
		size_t equal = arg.find('=');
		std::string name = arg.substr(0, equal), value = equal == std::string::npos ? "" : arg.substr(equal + 1);
		bool found = name == "preset" && roomPreset(value.c_str(), s);
		for (const auto& p : parameters)
			if (name == p.name && !value.empty()) {
				*p.value = strtof(value.c_str(), nullptr);
				found = true;
			}
		if (!found) {
			printf("unknown parameter: %s\n", argv[i]);
			return 1;
		}
	}

	std::vector<float> in[2], out;
	if (std::string(argv[1]) == "impulse") {
		in[0].assign(8, 0.0f);
		in[0][0] = 1.0e9f;
		in[1].assign(8, 0.0f);
	} else if (const char* error = readWav(argv[1], in)) {
		printf("%s: %s\n", argv[1], error);
		return 1;
	}
	size_t length = (in[0].size() + 3 * 48000 + ROOM_BLOCK - 1) / ROOM_BLOCK * ROOM_BLOCK; // 3s for the reverb
	in[0].resize(length, 0.0f);
	in[1].resize(length, 0.0f);

	std::vector<float> memory(80000, 0.0f);
	auto kernel = std::make_unique<roomKernel>();
	kernel->init(memory.data());
	float data[ROOM_PARAMS], l[ROOM_BLOCK] = {}, r[ROOM_BLOCK] = {}, silence[ROOM_BLOCK] = {};
	roomCalcParameters(s, data);
	kernel->setParameters(data);
	for (int i = 0; i < 1000; i++) kernel->process(silence, silence, l, r); // wait for the smoothed parameters
	for (size_t i = 0; i < length; i += ROOM_BLOCK) {
		kernel->process(&in[0][i], &in[1][i], l, r);
		for (int n = 0; n < ROOM_BLOCK; n++) {
			out.push_back(l[n] / 2147483648.0f);
			out.push_back(r[n] / 2147483648.0f);
		}
	}

	uint32_t bytes = (uint32_t)(out.size() * 4);
	uint32_t header[11] = {0x46464952, 36 + bytes, 0x45564157, 0x20746D66, 16, 3 | 2 << 16, 48000, 48000 * 8, 8 | 32 << 16, 0x61746164, bytes};
	FILE* file = fopen(argv[2], "wb");
	if (!file) {
		printf("cannot write %s\n", argv[2]);
		return 1;
	}
	bool ok = fwrite(header, 4, 11, file) == 11 && fwrite(out.data(), 4, out.size(), file) == out.size();
	return fclose(file) == 0 && ok ? 0 : 1;
}
