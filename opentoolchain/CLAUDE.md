# Offene SHARC-Toolchain für den ADSP-21371 (Behringer X32)

Ziel: ein SHARC-Compiler, der unter Linux läuft, damit neue DSP-Programme online erzeugt werden
können (später schreibt ein LLM den Code nach Audio-Wünschen). Zielgerät ist das X32 mit OpenX32:
zwei ADSP-21371, die der i.MX253 per SPI bootet. Der Port für den 21371 soll als Pull-Request an
`labeth/open-sharc-toolchain` gehen.

## Regeln
- Antworten auf Deutsch.
- **Der Nutzer committet selbst.** Nie committen oder pushen.
- **Lizenz:** In die Forks kommt nichts aus CCES: keine Header, LDFs, Laufzeitquellen, Werkzeugausgaben,
  Symbolnamen oder ADI-Firmware. Verhalten nur mit öffentlichen Handbüchern belegen (PDFs hier im Ordner).
  CCES darf nur eigene Quellen übersetzen und ausführen, deren Ergebnis verglichen wird. CCES,
  seine Bibliotheken und Bootkernel nicht disassemblieren oder untersuchen.
- Alles zum CCES-Vergleich bleibt in `dsp1-open`, außerhalb der Forks.
- Vor Änderungen im Toolchain-Fork `CONTRIBUTING.md` dort lesen (Herkunft, Lizenzköpfe, fmt/clippy, TRLC-Links).
- Quellen in `OpenAudioDSP` nur nach Absprache ändern; Diagnosecode nur in Kopien.

## Ordner
| Ordner | Inhalt |
|---|---|
| `open-sharc-toolchain` | Open-SHARC-Toolchain von https://github.com/OpenMixerProject/open-sharc-toolchain, Branch `adsp-2137x`: Compiler, Assembler, Linker, Bootimage-Erzeuger (Rust) |
| `open-sharc-sim` | Open-SHARC-Simulator von https://github.com/OpenMixerProject/open-sharc-sim, Branch `adsp-2137x`. Beide PRs gehören zusammen, sie brauchen einander zum Bauen und Testen |
| `../` | DSP-Firmware; DSP1 = C, `targets/x32/dsp1` und `src/mixer`; DSP2 = C++ |
| `dsp1-open` | eigene Header, Startcode, Speicherplan, Bau- und Prüfskripte, CCES-Vergleich; Ergebnisse in `out/` |

## Bauen und prüfen
In Git Bash (gebaut wird in WSL unter `~/sharc-dev`):
```sh
MSYS_NO_PATHCONV=1 wsl -e bash /mnt/c/Claude/CCES/dsp1-open/tools/dsp1.sh          # DSP1 bauen und prüfen
MSYS_NO_PATHCONV=1 wsl -e bash /mnt/c/Claude/CCES/dsp1-open/tools/dsp1.sh tools    # vorher Toolchain/Simulator neu bauen
```
Ergebnis: `dsp1-open/out/dsp1.ldr`. Erwartet werden `boot: … sections ok`, `glitches 0` und beim Stand
vom 29.12.2026 `output 1d41cfb3`. Diese Prüfsumme ändert sich nur, wenn sich die Audioverarbeitung ändert.

- WSL baut aus der Kopie `~/sharc-dev/w`. Nach Änderungen an den Forks also immer `tools` angeben.
- Rechenvergleich mit CCES: `dsp1-open/README.md` und `dsp1-open/compare`.
- Der Test `slotfill` (sharc-cc-tv) braucht gut eine Stunde, auch ohne unsere Änderungen.
- **Der Simulator kennt keine PLL, keine SPORT-DMA und keine echten Speicherkonflikte.** Timing und
  Takt lassen sich nur auf dem X32 prüfen; der Nutzer lädt dafür `.ldr`-Dateien.

## Stand 29.12.2026
- DSP1 läuft mit der offenen Toolchain auf dem X32: Booten, SPI, Version und Pegel in Ordnung, 264 MHz,
  Glitch-Zähler steht.
- **DSP-Last bei gleicher Konfiguration: offen 47 %, CCES 40 %.** Das genügt für die erste Stufe.
- Im Simulator rechnet DSP1 mit 24-Bit-Samples bitgleich mit CCES.
- Größe der Bootdatei: rund 57 KB, CCES rund 33 KB.
- Alle Testgruppen der Toolchain und des Simulators bestanden. Die Arbeit ist in beiden Forks committet.

## Erkenntnisse von der Hardware
- **PLL:** `systemPllInit()` muss alles in einem Schritt setzen (Hardware Reference S. 16-14, 2. Methode).
  Mit dem früheren eigenen `INDIV`-Schritt blieb der DSP bei 48 MHz, obwohl `PMCTL` richtig aussah; Folge
  waren rund 3000 Glitches pro Sekunde. Warum es mit CCES trotzdem ging, ist ungeklärt.
  Verdacht: VCO im Zwischenschritt nur 96 MHz, erlaubt sind mindestens 200 MHz.
- **Bootkernel:** SPI-Slave-Boot hat keine Flusskontrolle. Nullblöcke müssen schnell und klein sein,
  sonst gehen Wörter verloren.
- **Bootkernel, FINAL_INIT:** Die Schleife, die sich selbst überschreibt, braucht zwei Befehle (Pipeline, EE-345).
- **Last-Anzeige in OpenMixerControl:** Takte je Block / 44.000 (264 MHz, 8 Samples, 48 kHz). Sie zählt DSP-Takte
  und zeigt deshalb nicht, wenn der DSP zu langsam getaktet ist.
- **Takt messen:** `dsp1-open/tools/pll_check.py KOPIE/targets/x32/dsp1/src` baut in eine Kopie der Quellen eine
  Messung am Framesync ein. Der Glitch-Zähler startet dann mit Wiederholungen, MHz am Anfang, MHz am Ende
  (`264264` = sofort richtig).

## Offen
1. **Für den Pull-Request:** Kani-Nachweise erneuern, das ADR steht noch auf „proposed“.
2. **Optimierung:** Der Abstand zu CCES steckt vor allem in `audio.c` und `fader.c`. `-O3` und anderes
   Speicherlayout brachten im Simulator nichts. Kleinerer Code ist auch Voraussetzung für DSP2.
3. **C++ für DSP2:** machbar, noch nicht begonnen.
   - Benötigt: 16 Klassen mit einfacher Vererbung, virtuelle Funktionen, `new`/`delete`. Keine Templates,
     Exceptions oder Standardbibliothek.
   - Weg: das vorhandene C-Frontend (`crates/cfront`) erweitern. Clang passt schlecht, weil es von
     8-Bit-Bytes ausgeht.
   - Risiko: Platz. DSP2 braucht schon mit CCES rund 11.650 Befehlswörter.
   - Außerdem fehlen Ersatzfunktionen für die CCES-Bibliothek (FFT, Vektorfunktionen).
4. **Später:** Effekt-Plugins für DSP2 zur Laufzeit laden (LLM → Faust/C → Compiler → Laufzeitprüfung →
   Simulator → SPI → Plugin-Slot).
