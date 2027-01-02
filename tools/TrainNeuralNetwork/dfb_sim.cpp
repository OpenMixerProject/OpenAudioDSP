/*
  PC-testbench for fxDeFeedback v2 (OpenX32 / OpenAudioDSP)

  Compile (Linux, no external libraries needed):
    sh build.sh   (see there)

  Modes:
    dfb_sim fftcheck
        compares the distributed real-FFT of the plugin with a reference-DFT
    dfb_sim process <in.wav> <out.wav>
        processes a file in open loop (like the old de_feedback_test) and logs all filter-actions
    dfb_sim wavfeatures <dry.wav> <disturbed.wav> <out.csv>
        feature-export for training: your existing pairs (clean audio / same audio with whistling)
    dfb_sim synthfeatures <out.csv> <numScenes> [seedOffset]
        feature-export from synthetic music + simulated acoustic feedback loop
    dfb_sim loop <gainAboveMSG_dB> <seed> [out.wav] [nosupp]
        closed acoustic loop: mic -> plugin -> speaker -> room-impulse-response -> mic
    dfb_sim music <seed> [out.wav]
        open loop with synthetic music only (no feedback) -> counts false triggers
    dfb_sim sweep <numSeeds>
        loop-test for several room-responses and gains above MSG

  All audio is mono float at 48kHz internally.
*/

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <vector>
#include <string>
#include <complex>
#include "fxDeFeedback.h"

sDsp dsp = {48000.0f};

static const double FS = 48000.0;
static const double PI = 3.14159265358979323846;
static const float I32 = 2147483647.0f;

// ---------------------------------------------------------------------------
// random numbers (reproducible)
// ---------------------------------------------------------------------------
struct Rng {
	uint64_t s;
	Rng(uint64_t seed) : s(seed * 6364136223846793005ULL + 1442695040888963407ULL) {
		next();
		next();
	}
	uint64_t next() {
		s ^= s << 13;
		s ^= s >> 7;
		s ^= s << 17;
		return s;
	}
	double uni() { return (double)(next() >> 11) * (1.0 / 9007199254740992.0); }
	double range(double a, double b) { return a + (b - a) * uni(); }
	double gauss() {
		double u1 = uni() + 1e-12, u2 = uni();
		return sqrt(-2.0 * log(u1)) * cos(2.0 * PI * u2);
	}
};

// ---------------------------------------------------------------------------
// minimal WAV-I/O (PCM 16/24/32 bit and float32), returns channel 0 (or mono-sum)
// ---------------------------------------------------------------------------
static bool readWav(const char* fn, std::vector<float>& out, int& fs) {
	FILE* f = fopen(fn, "rb");
	if (!f) {
		printf("cannot open %s\n", fn);
		return false;
	}
	char id[4];
	uint32_t sz;
	if (fread(id, 1, 4, f) != 4 || memcmp(id, "RIFF", 4)) {
		fclose(f);
		return false;
	}
	fread(&sz, 4, 1, f);
	fread(id, 1, 4, f);
	int fmt = 0, ch = 0, bits = 0;
	fs = 0;
	while (fread(id, 1, 4, f) == 4 && fread(&sz, 4, 1, f) == 1) {
		if (!memcmp(id, "fmt ", 4)) {
			std::vector<uint8_t> b(sz);
			fread(b.data(), 1, sz, f);
			fmt = b[0] | (b[1] << 8);
			ch = b[2] | (b[3] << 8);
			fs = b[4] | (b[5] << 8) | (b[6] << 16) | (b[7] << 24);
			bits = b[14] | (b[15] << 8);
			if (fmt == 0xFFFE && sz >= 26) fmt = b[24] | (b[25] << 8);
		} else if (!memcmp(id, "data", 4)) {
			int bps = bits / 8;
			size_t n = sz / (bps * ch);
			std::vector<uint8_t> b(sz);
			size_t rd = fread(b.data(), 1, sz, f);
			n = rd / (bps * ch);
			out.resize(n);
			for (size_t i = 0; i < n; i++) {
				double acc = 0;
				for (int c = 0; c < ch; c++) {
					const uint8_t* p = &b[(i * ch + c) * bps];
					double v = 0;
					if (fmt == 3 && bits == 32) {
						float x;
						memcpy(&x, p, 4);
						v = x;
					} else if (bits == 16)
						v = (int16_t)(p[0] | (p[1] << 8)) / 32768.0;
					else if (bits == 24) {
						int32_t x = (p[0] << 8) | (p[1] << 16) | (p[2] << 24);
						v = x / 2147483648.0;
					} else if (bits == 32) {
						int32_t x;
						memcpy(&x, p, 4);
						v = x / 2147483648.0;
					}
					acc += v;
				}
				out[i] = (float)(acc / ch);
			}
			fclose(f);
			return true;
		} else {
			fseek(f, sz + (sz & 1), SEEK_CUR);
		}
	}
	fclose(f);
	return false;
}

static void writeWav(const char* fn, const std::vector<float>& x, int fs) {
	FILE* f = fopen(fn, "wb");
	if (!f) return;
	uint32_t n = x.size(), dataSz = n * 2, riff = 36 + dataSz, fmtSz = 16, rate = fs, br = fs * 2;
	uint16_t pcm = 1, ch = 1, ba = 2, bits = 16;
	fwrite("RIFF", 1, 4, f);
	fwrite(&riff, 4, 1, f);
	fwrite("WAVEfmt ", 1, 8, f);
	fwrite(&fmtSz, 4, 1, f);
	fwrite(&pcm, 2, 1, f);
	fwrite(&ch, 2, 1, f);
	fwrite(&rate, 4, 1, f);
	fwrite(&br, 4, 1, f);
	fwrite(&ba, 2, 1, f);
	fwrite(&bits, 2, 1, f);
	fwrite("data", 1, 4, f);
	fwrite(&dataSz, 4, 1, f);
	for (uint32_t i = 0; i < n; i++) {
		float v = x[i];
		if (v > 1) v = 1;
		if (v < -1) v = -1;
		int16_t s = (int16_t)lrintf(v * 32767.0f);
		fwrite(&s, 2, 1, f);
	}
	fclose(f);
}

// ---------------------------------------------------------------------------
// plugin wrapper: mono float in [-1,1] -> plugin (int32-scaled floats) -> mono float
// ---------------------------------------------------------------------------
struct Plugin {
	float in[2][SAMPLES_IN_BUFFER], out[2][SAMPLES_IN_BUFFER];
	float* pin[2];
	float* pout[2];
	fxDeFeedback* fx;
	Plugin() {
		pin[0] = in[0];
		pin[1] = in[1];
		pout[0] = out[0];
		pout[1] = out[1];
		fx = new fxDeFeedback(0, pin, pout, 1); // 1 = mono
		// optional overrides for experiments: DFB_SENS (0..1), DFB_DEPTH (dB)
		if (getenv("DFB_SENS") || getenv("DFB_DEPTH") || getenv("DFB_HOLD")) {
			setParams(getenv("DFB_SENS") ? atof(getenv("DFB_SENS")) : 0.5f, getenv("DFB_DEPTH") ? atof(getenv("DFB_DEPTH")) : -18.0f,
				0.1f, 8, 0, getenv("DFB_HOLD") ? atof(getenv("DFB_HOLD")) : 5.0f, 1.0f, 1);
		}
	}
	~Plugin() { delete fx; }
	void block(const float* x, float* y) {
		for (int s = 0; s < SAMPLES_IN_BUFFER; s++) {
			in[0][s] = x[s] * I32;
			in[1][s] = in[0][s];
		}
		fx->process();
		if (y)
			for (int s = 0; s < SAMPLES_IN_BUFFER; s++) y[s] = out[0][s] / I32;
	}
	void setParams(float sens, float maxDepth, float bw, int num, int fixed, float hold, float rel, int safety) {
		float d[8] = {sens, maxDepth, bw, (float)num, (float)fixed, hold, rel, (float)safety};
		fx->rxData(d, 8);
	}
};

// ---------------------------------------------------------------------------
// synthetic "music": voice-like tones with vibrato, sustained harmonic notes,
// pure flute-like sines, percussion and background noise
// ---------------------------------------------------------------------------
static std::vector<float> synthMusic(int seed, double seconds) {
	Rng r(seed * 7919 + 17);
	size_t n = (size_t)(seconds * FS);
	std::vector<double> y(n, 0.0);

	double wVoice = r.range(0.0, 1.0), wSust = r.range(0.0, 1.0), wFlute = r.range(0.0, 0.7);
	double wPerc = r.range(0.0, 0.6), wNoise = r.range(0.02, 0.2);

	// voice: syllables with vibrato and formants
	{
		size_t pos = 0;
		while (pos < n) {
			size_t len = (size_t)(r.range(0.12, 0.6) * FS);
			double f0 = r.range(90, 420), vibF = r.range(4.5, 6.5), vibD = r.range(0.005, 0.03);
			double form1 = r.range(300, 900), form2 = r.range(900, 2800);
			double ph = 0, vph = r.range(0, 2 * PI), glide = r.range(-0.15, 0.15);
			for (size_t i = 0; i < len && pos + i < n; i++) {
				double t = (double)i / len;
				double env = sin(PI * t);
				env = env * env;
				double f = f0 * (1 + glide * t) * (1 + vibD * sin(vph + 2 * PI * vibF * i / FS));
				ph += 2 * PI * f / FS;
				double s = 0;
				for (int h = 1; h * f < 6000; h++) {
					double fh = h * f;
					double a = (1.0 / h) * (1 + 3 * exp(-pow((fh - form1) / 150, 2)) + 2 * exp(-pow((fh - form2) / 250, 2)));
					s += a * sin(h * ph);
				}
				y[pos + i] += wVoice * env * s;
			}
			pos += len + (size_t)(r.range(0.02, 0.4) * FS);
		}
	}
	// sustained harmonic notes (organ / synth / strings without vibrato)
	{
		size_t pos = (size_t)(r.range(0, 1) * FS);
		while (pos < n) {
			size_t len = (size_t)(r.range(0.4, 3.0) * FS);
			int nv = 1 + (int)(r.uni() * 3);
			for (int v = 0; v < nv; v++) {
				double f0 = 65.0 * pow(2.0, (int)(r.uni() * 48) / 12.0);
				double amps[8];
				for (int h = 0; h < 8; h++) amps[h] = r.uni() / (h + 1);
				double ph = r.range(0, 2 * PI);
				for (size_t i = 0; i < len && pos + i < n; i++) {
					double env = fmin(1.0, i / (0.02 * FS)) * fmin(1.0, (len - i) / (0.05 * FS));
					ph += 2 * PI * f0 / FS;
					double s = 0;
					for (int h = 0; h < 8 && (h + 1) * f0 < 10000; h++) s += amps[h] * sin((h + 1) * ph);
					y[pos + i] += wSust * env * s / nv;
				}
			}
			pos += len + (size_t)(r.range(0.0, 1.0) * FS);
		}
	}
	// flute-like nearly pure tones (hardest case for a feedback-detector)
	{
		size_t pos = (size_t)(r.range(0, 2) * FS);
		while (pos < n) {
			size_t len = (size_t)(r.range(0.2, 1.5) * FS);
			double f0 = r.range(400, 2500), vibD = r.range(0.0, 0.006), ph = 0;
			for (size_t i = 0; i < len && pos + i < n; i++) {
				double env = fmin(1.0, i / (0.04 * FS)) * fmin(1.0, (len - i) / (0.06 * FS));
				ph += 2 * PI * f0 * (1 + vibD * sin(2 * PI * 5.2 * i / FS)) / FS;
				y[pos + i] += wFlute * env * (sin(ph) + 0.1 * sin(2 * ph) + 0.03 * sin(3 * ph) + 0.02 * r.gauss());
			}
			pos += len + (size_t)(r.range(0.1, 1.5) * FS);
		}
	}
	// percussion
	{
		size_t pos = 0;
		double bpmT = r.range(0.25, 0.6);
		while (pos < n) {
			double dec = r.range(0.03, 0.25), lp = r.range(0.05, 0.9), st = 0;
			for (size_t i = 0; i < (size_t)(dec * 5 * FS) && pos + i < n; i++) {
				st = st + lp * (r.gauss() - st);
				y[pos + i] += wPerc * 3 * exp(-(double)i / (dec * FS)) * st;
			}
			pos += (size_t)(bpmT * FS);
		}
	}
	// background noise (roughly pink)
	{
		double b0 = 0, b1 = 0, b2 = 0;
		for (size_t i = 0; i < n; i++) {
			double w = r.gauss();
			b0 = 0.99765 * b0 + w * 0.0990460;
			b1 = 0.96300 * b1 + w * 0.2965164;
			b2 = 0.57000 * b2 + w * 1.0526913;
			y[i] += wNoise * 0.3 * (b0 + b1 + b2 + w * 0.1848);
		}
	}
	// normalize to -20dBFS RMS
	double e = 0;
	for (size_t i = 0; i < n; i++) e += y[i] * y[i];
	double g = 0.1 / sqrt(e / n + 1e-20);
	std::vector<float> out(n);
	for (size_t i = 0; i < n; i++) out[i] = (float)(y[i] * g);
	return out;
}

// ---------------------------------------------------------------------------
// room: random impulse-response (speaker -> mic), band-limited
// ---------------------------------------------------------------------------
static const int IRLEN = 4096;

static void biquadFilter(std::vector<double>& x, double b0, double b1, double b2, double a1, double a2) {
	double x1 = 0, x2 = 0, y1 = 0, y2 = 0;
	for (auto& v : x) {
		double y = b0 * v + b1 * x1 + b2 * x2 - a1 * y1 - a2 * y2;
		x2 = x1;
		x1 = v;
		y2 = y1;
		y1 = y;
		v = y;
	}
}
static void hp2(std::vector<double>& x, double fc) {
	double w = 2 * PI * fc / FS, c = cos(w), al = sin(w) / (2 * 0.7071), a0 = 1 + al;
	biquadFilter(x, (1 + c) / 2 / a0, -(1 + c) / a0, (1 + c) / 2 / a0, -2 * c / a0, (1 - al) / a0);
}
static void lp2(std::vector<double>& x, double fc) {
	double w = 2 * PI * fc / FS, c = cos(w), al = sin(w) / (2 * 0.7071), a0 = 1 + al;
	biquadFilter(x, (1 - c) / 2 / a0, (1 - c) / a0, (1 - c) / 2 / a0, -2 * c / a0, (1 - al) / a0);
}

static void fftD(std::vector<std::complex<double>>& a) {
	size_t n = a.size();
	for (size_t i = 1, j = 0; i < n; i++) {
		size_t bit = n >> 1;
		for (; j & bit; bit >>= 1) j ^= bit;
		j ^= bit;
		if (i < j) std::swap(a[i], a[j]);
	}
	for (size_t len = 2; len <= n; len <<= 1) {
		std::complex<double> wl(cos(-2 * PI / len), sin(-2 * PI / len));
		for (size_t i = 0; i < n; i += len) {
			std::complex<double> w(1, 0);
			for (size_t j = 0; j < len / 2; j++) {
				auto u = a[i + j], v = a[i + j + len / 2] * w;
				a[i + j] = u + v;
				a[i + j + len / 2] = u - v;
				w *= wl;
			}
		}
	}
}

struct Room {
	std::vector<float> h;  // impulse-response, scaled so that max |H(f)| = 1 (gain = 1 -> MSG)
	double peakHz;
};

static Room makeRoom(int seed) {
	Rng r(seed * 104729 + 3);
	std::vector<double> h(IRLEN, 0.0);
	int d = (int)r.range(100, 500);            // 2...10ms acoustic delay
	double t60 = r.range(0.25, 0.9);
	double tau = t60 / 6.9078;
	h[d] = 1.0;
	for (int i = d + 1; i < IRLEN; i++) {
		double t = (i - d) / FS;
		h[i] += r.gauss() * 0.25 * exp(-t / tau);
	}
	// some early reflections
	for (int k = 0; k < 6; k++) {
		int p = d + (int)r.range(20, 900);
		if (p < IRLEN) h[p] += r.range(-0.6, 0.6);
	}
	hp2(h, r.range(80, 150));
	hp2(h, 100);      // speaker / mic bandwidth
	lp2(h, r.range(6000, 12000));
	// some speaker-resonance
	{
		double f = r.range(1500, 4000), q = 2, g = pow(10, r.range(0, 6) / 20);
		double A = sqrt(g), w = 2 * PI * f / FS, al = sin(w) / (2 * q), a0 = 1 + al / A;
		biquadFilter(h, (1 + al * A) / a0, -2 * cos(w) / a0, (1 - al * A) / a0, -2 * cos(w) / a0, (1 - al / A) / a0);
	}
	std::vector<std::complex<double>> H(32768);
	for (int i = 0; i < IRLEN; i++) H[i] = h[i];
	fftD(H);
	double mx = 0;
	int mk = 0;
	for (int k = 1; k < 16384; k++) {
		double m = std::abs(H[k]);
		if (m > mx) {
			mx = m;
			mk = k;
		}
	}
	Room room;
	room.h.resize(IRLEN);
	for (int i = 0; i < IRLEN; i++) room.h[i] = (float)(h[i] / mx);
	room.peakHz = mk * FS / 32768;
	return room;
}

static inline float softclip(float x) { return tanhf(x); }

// closed loop: mic = src + g * (h * spk); spk = softclip(plugin(mic))
// returns the speaker-signal; plugin==nullptr -> no suppression
static std::vector<float> runLoop(const std::vector<float>& src, const Room& room, double gainLin,
	Plugin* plug, std::vector<float>* micOut, const std::vector<float>* gate = nullptr) {
	size_t n = src.size();
	std::vector<float> spkHist(n + IRLEN, 0.0f); // spk with IRLEN zeros in front
	std::vector<float> hr(IRLEN);
	for (int i = 0; i < IRLEN; i++) hr[i] = room.h[IRLEN - 1 - i]; // reversed
	std::vector<float> spk(n), mic(n);
	float mb[SAMPLES_IN_BUFFER], ob[SAMPLES_IN_BUFFER];
	for (size_t b = 0; b + SAMPLES_IN_BUFFER <= n; b += SAMPLES_IN_BUFFER) {
		for (int s = 0; s < SAMPLES_IN_BUFFER; s++) {
			size_t i = b + s;
			// sum_k h[k]*spk[i-k], spk[i-k] at spkHist[i-k+IRLEN]; h[k]=0 for k < 100 > block-length
			const float* sp = &spkHist[i + 1];  // spk[i-IRLEN+1 ... i]
			float acc = 0;
			for (int k = 0; k < IRLEN; k++) acc += hr[k] * sp[k];
			float g = (float)gainLin * (gate ? (*gate)[i] : 1.0f);
			mic[i] = src[i] + g * acc;
		}
		if (plug)
			plug->block(&mic[b], ob);
		else
			memcpy(ob, &mic[b], sizeof(ob));
		for (int s = 0; s < SAMPLES_IN_BUFFER; s++) {
			spk[b + s] = softclip(ob[s]);
			spkHist[b + s + IRLEN] = spk[b + s];
		}
		(void)mb;
	}
	if (micOut) *micOut = mic;
	return spk;
}

static double rmsDb(const std::vector<float>& x, size_t a, size_t b) {
	double e = 0;
	for (size_t i = a; i < b && i < x.size(); i++) e += (double)x[i] * x[i];
	return 10 * log10(e / (double)(b - a) + 1e-20);
}

// ---------------------------------------------------------------------------
// feature-logging
// ---------------------------------------------------------------------------
struct FeatCtx {
	FILE* f;
	Plugin* ref;      // analysis of the clean reference (same frame)
	Plugin* self;
	int labelMode;    // 0 = everything is label 0, 1 = label from comparison to ref
	int scene;
	long pos, neg, skip;
	const std::vector<float>* onsetAge; // optional: seconds since onset of the feedback-episode (<0 = loop off)
	int lastFrame;
	std::vector<int> lastBelow;         // per bin: last frame where disturbed <= dry + 10dB
};

static float binMax(const float* p, int k) {
	float m = 0;
	for (int d = -1; d <= 1; d++)
		if (k + d >= 0 && k + d < DFB_NBINS && p[k + d] > m) m = p[k + d];
	return m;
}

static void featHook(void* c, int frame, float freqHz, const float* x, float score) {
	FeatCtx* ctx = (FeatCtx*)c;
	int label = 0;
	if (ctx->labelMode == 1) {
		int k = (int)(freqHz / (dsp.samplerate / DFB_N) + 0.5f);
		float pd = binMax(ctx->self->fx->debugPower(), k);
		float pr = binMax(ctx->ref->fx->debugPower(), k);
		float diff = 10 * log10f((pd + 1e-20f) / (pr + 1e-20f));
		if (frame != ctx->lastFrame) {
			// new frame: update the per-bin "last time below 10dB difference"
			const float* pb = ctx->self->fx->debugPower();
			const float* pa = ctx->ref->fx->debugPower();
			for (int b = 0; b < DFB_NBINS; b++) {
				if (pb[b] <= 10.0f * pa[b] + 1e-20f) ctx->lastBelow[b] = frame;
			}
			ctx->lastFrame = frame;
		}
		if (diff > 10.0f)
			label = 1;
		else if (diff < 4.0f)
			label = 0;
		else {
			ctx->skip++;
			return;
		}
		if (label) {
			// positive examples: the first 1.5s of howling at this frequency (build-up, also slow build-up
			// near the stability-limit). Long saturated or decaying howling is skipped, as a
			// notch-suppressor has to act before (and these examples look like sustained musical tones)
			float since = 1e9f;
			for (int d = -1; d <= 1; d++) {
				if (k + d >= 0 && k + d < DFB_NBINS) since = fminf(since, (float)(frame - ctx->lastBelow[k + d]));
			}
			since *= (DFB_HOP_BLOCKS * SAMPLES_IN_BUFFER) / dsp.samplerate;
			bool loopOn = true;
			if (ctx->onsetAge) {
				size_t smp = (size_t)(frame + 1) * (DFB_HOP_BLOCKS * SAMPLES_IN_BUFFER);
				loopOn = (smp < ctx->onsetAge->size()) && ((*ctx->onsetAge)[smp] >= 0.0f);
			}
			if (!loopOn || (since > 1.5f)) {
				ctx->skip++;
				return;
			}
		}
	}
	if (label)
		ctx->pos++;
	else
		ctx->neg++;
	fprintf(ctx->f, "%d,%d,%.2f", ctx->scene, frame, freqHz);
	for (int i = 0; i < DFB_NUM_FEATURES; i++) fprintf(ctx->f, ",%.4f", x[i]);
	fprintf(ctx->f, ",%.4f,%d\n", score, label);
}

static void csvHeader(FILE* f) {
	fprintf(f, "scene,frame,freq,level,papr,pnpr,phpr,persist8,persist32,slope,fdev,jitter,rise,growth,age,trend,score,label\n");
}

// analyse "dry" and "disturbed" in lockstep; disturbed-tracks are labelled via the dry spectrum,
// dry-tracks are always label 0
static void analysePair(const std::vector<float>& dry, const std::vector<float>& dist, FILE* f, int scene, long* stat, const std::vector<float>* onsetAge = nullptr) {
	Plugin A, B;
	A.fx->debugSuppress = false;
	B.fx->debugSuppress = false;
	FeatCtx ca = {f, nullptr, &A, 0, scene, 0, 0, 0, nullptr, -1, std::vector<int>()};
	FeatCtx cb = {f, &A, &B, 1, scene, 0, 0, 0, onsetAge, -1, std::vector<int>(DFB_NBINS, 0)};
	A.fx->debugHook = featHook;
	A.fx->debugCtx = &ca;
	B.fx->debugHook = featHook;
	B.fx->debugCtx = &cb;
	size_t n = std::min(dry.size(), dist.size());
	for (size_t b = 0; b + SAMPLES_IN_BUFFER <= n; b += SAMPLES_IN_BUFFER) {
		A.block(&dry[b], nullptr);
		B.block(&dist[b], nullptr);
	}
	stat[0] += cb.pos;
	stat[1] += cb.neg + ca.neg;
	stat[2] += cb.skip;
}

// ---------------------------------------------------------------------------
// modes
// ---------------------------------------------------------------------------
static int modeFftCheck() {
	Plugin p;
	Rng r(1);
	std::vector<float> x(DFB_N), pw(DFB_NBINS);
	for (int i = 0; i < DFB_N; i++) x[i] = (float)(0.3 * sin(2 * PI * 1000.3 * i / FS) + 0.05 * r.gauss());
	p.fx->debugFftOnly(x.data(), pw.data());
	double maxErr = 0, maxRef = 0;
	for (int k = 0; k < DFB_NBINS; k++) {
		std::complex<double> acc = 0;
		for (int i = 0; i < DFB_N; i++) {
			double w = 0.5 - 0.5 * cos(2 * PI * i / DFB_N);
			acc += w * x[i] * std::polar(1.0, -2 * PI * k * i / DFB_N);
		}
		double ref = std::norm(acc);
		maxErr = fmax(maxErr, fabs(ref - pw[k]));
		maxRef = fmax(maxRef, ref);
	}
	printf("FFT-check: max. abs. error %.3g, rel. to peak %.3g -> %s\n", maxErr, maxErr / maxRef, (maxErr / maxRef < 1e-4) ? "OK" : "FAIL");
	// full-scale sine -> 0 dBFS?
	for (int i = 0; i < DFB_N; i++) x[i] = (float)sin(2 * PI * 1500.0 * i / FS); // exactly bin 32
	p.fx->debugFftOnly(x.data(), pw.data());
	printf("full-scale sine at bin 32: %.2f dB (expected 48.16 dB)\n", 10 * log10(pw[32]));
	return 0;
}

static int modeProcess(const char* inFn, const char* outFn) {
	std::vector<float> x;
	int fs;
	if (!readWav(inFn, x, fs)) return 1;
	dsp.samplerate = (float)fs;
	Plugin p;
	std::vector<float> y(x.size(), 0.0f);
	int lastN = 0;
	for (size_t b = 0; b + SAMPLES_IN_BUFFER <= x.size(); b += SAMPLES_IN_BUFFER) {
		p.block(&x[b], &y[b]);
		int nn = p.fx->debugActiveNotches();
		if (nn != lastN || (b % (fs / 2)) == 0) {
			if (nn != lastN) {
				printf("t=%7.3fs  active notches: %d ", b / (double)fs, nn);
				for (int i = 0; i < DFB_MAX_NOTCHES; i++)
					if (p.fx->debugNotchFreq(i) > 0) printf(" [%.0fHz %.1fdB]", p.fx->debugNotchFreq(i), p.fx->debugNotchDepth(i));
				printf("\n");
			}
			lastN = nn;
		}
	}
	writeWav(outFn, y, fs);
	printf("final:");
	for (int i = 0; i < DFB_MAX_NOTCHES; i++)
		if (p.fx->debugNotchFreq(i) > 0) printf(" [%.0fHz %.1fdB]", p.fx->debugNotchFreq(i), p.fx->debugNotchDepth(i));
	printf("\nwritten %s\n", outFn);
	return 0;
}

static int modeWavFeatures(const char* dryFn, const char* distFn, const char* csvFn) {
	std::vector<float> dry, dist;
	int fs1, fs2;
	if (!readWav(dryFn, dry, fs1) || !readWav(distFn, dist, fs2)) return 1;
	dsp.samplerate = (float)fs1;
	FILE* f = fopen(csvFn, "a");
	fseek(f, 0, SEEK_END);
	if (ftell(f) == 0) csvHeader(f);
	long st[3] = {0, 0, 0};
	analysePair(dry, dist, f, 1000, st);
	fclose(f);
	printf("%s: positive %ld, negative %ld, ambiguous (skipped) %ld\n", distFn, st[0], st[1], st[2]);
	return 0;
}

static int modeSynthFeatures(const char* csvFn, int scenes, int seedOff) {
	FILE* f = fopen(csvFn, "w");
	csvHeader(f);
	long st[3] = {0, 0, 0};
	for (int sc = 0; sc < scenes; sc++) {
		int seed = sc + seedOff;
		Rng r(seed * 31 + 5);
		std::vector<float> src = synthMusic(seed, 14.0);
		Room room = makeRoom(seed);
		double offs = r.range(1.0, 10.0);
		// feedback-episodes: loop switched on/off -> onsets and decays of howling
		std::vector<float> gate(src.size(), 0.0f), age(src.size(), -1.0f);
		size_t pos = (size_t)(r.range(0.5, 2.0) * FS);
		while (pos < src.size()) {
			size_t on = (size_t)(r.range(1.0, 3.5) * FS), off = (size_t)(r.range(0.8, 2.5) * FS);
			for (size_t i = pos; i < pos + on && i < src.size(); i++) {
				gate[i] = 1.0f;
				age[i] = (float)((i - pos) / FS);
			}
			pos += on + off;
		}
		std::vector<float> mic;
		runLoop(src, room, pow(10, offs / 20), nullptr, &mic, &gate);
		analysePair(src, mic, f, sc, st, &age);
		printf("scene %3d: room peak %.0f Hz, +%.1f dB above MSG  (pos %ld / neg %ld / skip %ld)\n", sc, room.peakHz, offs, st[0], st[1], st[2]);
		fflush(stdout);
	}
	fclose(f);
	return 0;
}

struct LoopResult {
	double srcDb, endDb, maxWinDb, srcMaxWinDb;
	int notches;
	double safety;
};

static LoopResult loopTest(int seed, double offsDb, bool supp, const char* outFn, bool verbose, double seconds = 20.0) {
	std::vector<float> src = synthMusic(seed + 5000, seconds);
	Room room = makeRoom(seed + 5000);
	Plugin p;
	std::vector<float> spk = runLoop(src, room, pow(10, offsDb / 20), supp ? &p : nullptr, nullptr);
	LoopResult res;
	size_t n = src.size();
	res.srcDb = rmsDb(src, 0, n);
	res.endDb = rmsDb(spk, n - (size_t)(5 * FS), n);
	res.maxWinDb = -200;
	res.srcMaxWinDb = -200;
	for (size_t a = (size_t)(5 * FS); a + 4800 < n; a += 2400) {
		res.maxWinDb = fmax(res.maxWinDb, rmsDb(spk, a, a + 4800));
		res.srcMaxWinDb = fmax(res.srcMaxWinDb, rmsDb(src, a, a + 4800));
	}
	res.notches = p.fx->debugActiveNotches();
	res.safety = p.fx->debugSafetyDb();
	if (verbose) {
		printf("room peak %.0f Hz, gain %+.1f dB rel. MSG, suppression %s\n", room.peakHz, offsDb, supp ? "ON" : "OFF");
		printf("  source %.1f dBFS (loudest 100ms %.1f), speaker last 5s %.1f dBFS, loudest 100ms after 5s %.1f dBFS -> %s\n",
			res.srcDb, res.srcMaxWinDb, res.endDb, res.maxWinDb, (res.maxWinDb < res.srcMaxWinDb + 6.0) ? "stable" : "UNSTABLE");
		if (supp) {
			printf("  notches:");
			for (int i = 0; i < DFB_MAX_NOTCHES; i++)
				if (p.fx->debugNotchFreq(i) > 0) printf(" [%.0fHz %.1fdB]", p.fx->debugNotchFreq(i), p.fx->debugNotchDepth(i));
			printf("  safety %.1f dB\n", res.safety);
		}
	}
	if (outFn) writeWav(outFn, spk, 48000);
	return res;
}

// "stable" = no 100ms-window in the last 15s more than 6dB above the loudest 100ms-window of the source
static bool isStable(const LoopResult& r) { return r.maxWinDb < r.srcMaxWinDb + 6.0; }

static int modeSweep(int seeds) {
	const double offs[] = {-2, -1, 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18};
	printf("seed | max. stable gain above MSG: without / with DeFeedback\n");
	double sumGain = 0;
	for (int s = 0; s < seeds; s++) {
		double best0 = -99, best1 = -99;
		for (double o : offs) {
			if (isStable(loopTest(s, o, false, nullptr, false)))
				best0 = o;
			else
				break;
		}
		for (double o : offs) {
			if (isStable(loopTest(s, o, true, nullptr, false)))
				best1 = o;
			else
				break;
		}
		printf("%4d | %+5.0f dB / %+5.0f dB\n", s, best0, best1);
		sumGain += best1 - best0;
		fflush(stdout);
	}
	printf("mean added stable gain (ASG): %.1f dB\n", sumGain / seeds);
	return 0;
}

static int modeMusic(int seed, const char* outFn) {
	std::vector<float> src = synthMusic(seed + 9000, 60.0);
	Plugin p;
	FILE* dbg = getenv("DFB_MUSICCSV") ? fopen(getenv("DFB_MUSICCSV"), seed ? "a" : "w") : nullptr;
	FeatCtx cm = {dbg, nullptr, &p, 0, seed, 0, 0, 0, nullptr, -1, std::vector<int>()};
	if (dbg) {
		if (!seed) csvHeader(dbg);
		p.fx->debugHook = featHook;
		p.fx->debugCtx = &cm;
	}
	std::vector<float> y(src.size());
	int lastN = 0, events = 0;
	double depthSum = 0;
	long cnt = 0;
	for (size_t b = 0; b + SAMPLES_IN_BUFFER <= src.size(); b += SAMPLES_IN_BUFFER) {
		p.block(&src[b], &y[b]);
		int nn = p.fx->debugActiveNotches();
		if (nn > lastN) events++;
		lastN = nn;
		for (int i = 0; i < DFB_MAX_NOTCHES; i++) depthSum += p.fx->debugNotchDepth(i);
		cnt++;
	}
	if (dbg) fclose(dbg);
	printf("music seed %d (60s, no feedback): %d notch-allocations, mean total notch-depth %.2f dB, active at end %d\n",
		seed, events, depthSum / cnt, lastN);
	if (outFn) writeWav(outFn, y, 48000);
	return events;
}

int main(int argc, char** argv) {
	if (argc < 2) {
		printf("see header of dfb_sim.cpp for usage\n");
		return 1;
	}
	std::string m = argv[1];
	if (m == "fftcheck") return modeFftCheck();
	if (m == "process" && argc >= 4) return modeProcess(argv[2], argv[3]);
	if (m == "wavfeatures" && argc >= 5) return modeWavFeatures(argv[2], argv[3], argv[4]);
	if (m == "synthfeatures" && argc >= 4) return modeSynthFeatures(argv[2], atoi(argv[3]), argc >= 5 ? atoi(argv[4]) : 0);
	if (m == "loop" && argc >= 4) {
		bool supp = !(argc >= 6 && std::string(argv[5]) == "nosupp");
		loopTest(atoi(argv[3]), atof(argv[2]), supp, argc >= 5 ? argv[4] : nullptr, true);
		return 0;
	}
	if (m == "music" && argc >= 3) {
		int seeds = atoi(argv[2]), total = 0;
		for (int s = 0; s < seeds; s++) total += modeMusic(s, (argc >= 4 && s == 0) ? argv[3] : nullptr);
		printf("total false allocations: %d in %d minutes of music\n", total, seeds);
		return 0;
	}
	if (m == "sweep" && argc >= 3) return modeSweep(atoi(argv[2]));
	printf("unknown mode / missing arguments\n");
	return 1;
}
