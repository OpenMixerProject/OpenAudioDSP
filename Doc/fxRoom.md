Room (FX_TYPE 13): Raum-Effekt für das FX-Rack
======================================
Bildet mittlere bis große Bühnen nach, damit direkt mikrofonierte Bands natürlicher klingen. Die frühen Reflexionen (Spiegelquellenmodell eines Raums mit 12 x 9 x 6 m) sind wichtiger als die Hallfahne.

- Standard ist der Send-Betrieb: Dry = 0 %. Als Insert Dry auf 100 % stellen.
- Early / Late: Der kleinste Wert (-60 dB) schaltet den Anteil ab.
- Kleine Räume mit langer Nachhallzeit können metallisch klingen. Richtwert: RT60 <= 1,6 s x Größe (bei 0,67 also höchstens 1,05 s).
- Mehrere Instanzen sind möglich, die Last pro Instanz ist aber hoch.
- TrueEQ (FX_TYPE 12) gibt es bisher nur im DSP2. Die ID ist hier reserviert und nicht auswählbar.

Presets
======================================
| Parameter | Club | Theater | Große Bühne | Trockener Probenraum |
|---|---|---|---|---|
| Size | 0,75 | 1,20 | 1,60 | 0,67 |
| RT60 | 600 ms | 1100 ms | 1500 ms | 400 ms |
| Bass | 110 % | 100 % | 120 % | 90 % |
| High | 50 % | 60 % | 45 % | 40 % |
| Predelay | 3 ms | 8 ms | 15 ms | 0 ms |
| Diffusion | 80 % | 80 % | 90 % | 70 % |
| Early | -6 dB | -7 dB | -7 dB | -6 dB |
| Late | -14 dB | -11 dB | -11 dB | -20 dB |
| Width | 90 % | 100 % | 100 % | 80 % |
| Lowcut | 120 Hz | 100 Hz | 100 Hz | 150 Hz |
| Highcut | 8 kHz | 9 kHz | 8 kHz | 7 kHz |
| Dry | 0 % | 0 % | 0 % | 0 % |

Die Presets sind berechnete Startwerte und noch nicht nach Gehör abgestimmt. Am PC anhören: `tests/host/room_wav.cpp` in OpenAudioDSP (`preset=club|theater|stage|rehearsal`).

Paket an den DSP2: 'f', 'c', Slot, 35 Werte (float)
======================================
Berechnet in `FxMath::fxCalcParameters_Room()`, Gegenstück ist `src/effects/fxRoom.h` in OpenAudioDSP. fs = Abtastrate, a(f) = 1 - e^(-2 * pi * f / fs).

| Index | Inhalt | Formel |
|---|---|---|
| 0 | Größenfaktor | Size (0,67 bis 1,67) |
| 1 | Predelay in Samples | ms * fs / 1000 |
| 2 | Allpass-Koeffizient | 0,7 * Diffusion |
| 3 | Dry | linear |
| 4, 5 | Early, Late | 10^(dB / 20), 0 bei -60 dB |
| 6 | Breite | 0 bis 1 |
| 7, 8 | Low-Cut, High-Cut | a(f) |
| 9, 10 | Trennfilter Bass/Mitten, Mitten/Höhen | a(200 Hz), a(5 kHz) |
| 11 bis 18 | Bass-Gain Leitung 0 bis 7 | 10^(-3 * d / (fs * RT60 * Bass)) |
| 19 bis 26 | Mitten-Gain Leitung 0 bis 7 | 10^(-3 * d / (fs * RT60)) |
| 27 bis 34 | Höhen-Gain Leitung 0 bis 7 | 10^(-3 * d / (fs * RT60 * High)) |

RT60 in Sekunden, d = round(Size * {887, 1013, 1151, 1303, 1483, 1669, 1873, 2111}). Der DSP begrenzt alle Werte und ignoriert Pakete mit anderer Länge.
