//! Runs the whole DSP1 program with an audio interrupt every PERIOD cycles and noise as input:
//! `live PROGRAM SYMBOLS [period] [blocks]`. SYMBOLS has lines "name address". Prints the cycle
//! counters of the program, its glitch counter and a checksum of the output of every block.
use sharc::{mem::{CoreSide, ExtMem, SharcBus, Width}, Sharc};
use std::collections::HashMap;

thread_local!(static NOW: std::cell::Cell<u64> = const { std::cell::Cell::new(0) });
thread_local!(static EXT: std::cell::Cell<u64> = const { std::cell::Cell::new(0) });

#[derive(Clone, Default)]
struct Sdram(HashMap<u32, u32>);
impl ExtMem for Sdram {
    fn read(&mut self, a: u32, w: Width) -> Option<u64> {
        EXT.with(|e| e.set(e.get() + 1));
        (w == Width::W32).then(|| u64::from(*self.0.get(&a).unwrap_or(&0)))
    }
    fn write(&mut self, a: u32, w: Width, v: u64) -> bool {
        EXT.with(|e| e.set(e.get() + 1));
        w == Width::W32 && { self.0.insert(a, v as u32); true }
    }
    fn box_clone(&self) -> Box<dyn ExtMem> { Box::new(self.clone()) }
}

#[derive(Default)]
struct Regs { v: HashMap<u32, u32>, ring: u32, pos: u32, prof: HashMap<u32, u64>, ext: u64, sync: u64, plls: u32, odd: std::collections::HashSet<u32> }
impl SharcBus for Regs {
    fn iop_read(&mut self, a: u32, _: &mut CoreSide) -> u32 {
        // LOCK=n: the frame sync of the DAI latch comes every 1000 cycles (48 MHz) until the PLL
        // left bypass n times, then every 5500 (264 MHz)
        if a == 0x2488 {
            let Some(n) = std::env::var("LOCK").ok().map(|n| n.parse::<u32>().unwrap()) else { return 0 };
            let frame = NOW.with(std::cell::Cell::get) / if self.plls >= n { 5500 } else { 1000 };
            return if std::mem::replace(&mut self.sync, frame) == frame { 0 } else { 1 << 28 };
        }
        *self.v.get(&a).unwrap_or(&0)
    }
    fn iop_write(&mut self, a: u32, v: u32, _: &mut CoreSide) {
        // SPISTAT: write 1 to clear, no errors here
        if a != 0x1002 { self.v.insert(a, v); }
        if a == 0x2000 && v & 0x83FF == 0x121 { self.plls += 1; }
        if a == 0x1080 { self.ring = v; self.pos = 0; }
    }
}

/// The transfer blocks of the audio DMA, addresses relative to their arrays.
fn tcbs(s: &Sharc, sym: &dyn Fn(&str) -> u32) -> String {
    let mut o = String::new();
    for (tcb, buf) in [("_audioRx_tcb", "_audioRxBuf"), ("_audioTx_tcb", "_audioTxBuf")] {
        for k in 0..16 {
            let w: Vec<u32> = (0..4).map(|j| s.read_dm32(sym(tcb) + k * 4 + j).unwrap()).collect();
            o += &format!("{tcb}[{k}] next {} count {} modify {} index {}\n", w[0] as i64 - i64::from(sym(tcb)), w[1] as i32, w[2] as i32, w[3] as i64 - i64::from(sym(buf)));
        }
    }
    o
}

/// The commands of a busy mixer: every channel routed and heard, EQ, dynamics, then faders.
fn commands() -> Vec<Vec<u32>> {
    let mut seed = 12345u32;
    let mut lvl = move || { seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223); ((((seed as i32) >> 9) & 63) as f32) / 64.0 };
    let mut o = Vec::new();
    let mut cmd = |class: char, ch: u32, ix: u32, v: &[f32]| {
        let mut m = vec![0x2A, (v.len() as u32) << 24 | ix << 16 | ch << 8 | class as u32];
        m.extend(v.iter().map(|f| f.to_bits())); m.push(0x23); o.push(m);
    };
    let word = f32::from_bits;
    for ch in 0..64 { let v: Vec<f32> = (0..5).map(|_| lvl()).collect(); cmd('v', ch, 0, &v); if ch < 40 { cmd('r', ch, 0, &[word(ch + 1), word(0)]); } }
    for ch in 0..40 { cmd('r', ch, 1, &[word(41 + ch % 3), word(POST)]); }
    cmd('v', 0, 3, &[0.75, 0.5, 1.0]);
    for ch in 0..16 { let v: Vec<f32> = (0..16).map(|_| lvl()).collect(); cmd('s', ch, 0, &v); }
    let sec = |pairs: usize| { let mut q = vec![0f32; pairs * 10]; for p in 0..pairs { for s in 0..2 { let n = (p * 2 + s) as f32; for (k, x) in [1.0 + 0.03 * n, -1.2 + 0.1 * n, 0.5 - 0.04 * n, 1.5 - 0.1 * n, -0.8 + 0.03 * n].into_iter().enumerate() { q[p * 10 + k * 2 + s] = x; } } } q.push(1.0); q };
    for ch in 0..40 { cmd('e', ch, 'e' as u32, &sec(2)); cmd('e', ch, 'l' as u32, &sec(1)); }
    for b in 0..25 { cmd('e', b, 'b' as u32, &sec(3)); }
    for ch in 0..32 {
        cmd('g', ch, 0, &[-20.0 - ch as f32, -30.0, 0.2, 2.0, 0.05, (ch & 1) as f32, 1.5]);
        cmd('c', ch, 0, &[-40.0, 0.5 + 0.01 * ch as f32, 1.25, 0.1, 1.0, 0.02, 1.0, 1.0, 0.0]);
    }
    if std::env::var("DELAY").is_ok() { for ch in 0..40 { cmd('d', ch, 'i' as u32, &[word(ch * 7)]); cmd('d', ch, 'o' as u32, &[word(ch * 3 + 1)]); } }
    for k in 0..200 { let v: Vec<f32> = (0..5).map(|_| lvl()).collect(); cmd('v', k % 40, 0, &v); }
    o
}
const POST: u32 = 4;
/// Where the profile starts (PROF=file: "address cycles" a line): all commands are in.
const PROF_FROM: u64 = 3_000_000 + 340 * 44_000;

fn main() {
    let a: Vec<String> = std::env::args().collect();
    let period: u64 = a.get(3).map_or(44_000, |n| n.parse().unwrap());
    let blocks: u32 = a.get(4).map_or(700, |n| n.parse().unwrap());
    let syms: HashMap<String, u32> = std::fs::read_to_string(&a[2]).unwrap().lines().filter_map(|l| { let (n, v) = l.split_once(' ')?; Some((n.to_string(), u32::from_str_radix(v, 16).ok()?)) }).collect();
    let sym = |n: &str| *syms.get(n).unwrap_or_else(|| panic!("{n}"));
    let mut s = Sharc::new(264_000_000);
    s.set_cpu(sharc_isa::target::Cpu::Adsp2137x);
    s.side.ext = Some(Box::new(Sdram::default()));
    // DIRTY=1: what no section fills holds what was there before, as after power-up
    let dirty = std::env::var("DIRTY").is_ok();
    if dirty {
        let mut g = 99u32;
        for a in [0x98000..0x9A000u32, 0xB8000..0xBA000, 0xC0000..0xC2000, 0xE0000..0xE2000].into_iter().flatten() {
            g = g.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            s.side.mem.write(a, Width::W32, u64::from(g >> 4 | 0x4000_0000)).unwrap();
        }
    }
    if a[1].ends_with(".txt") {
        // one word a line: address, width (32 or 48), value
        for l in std::fs::read_to_string(&a[1]).unwrap().lines() {
            let f: Vec<u64> = l.split(' ').enumerate().map(|(k, x)| u64::from_str_radix(x, if k == 1 { 10 } else { 16 }).unwrap()).collect();
            let w = if f[1] == 48 { Width::W48 } else { Width::W32 };
            if f[0] < 0x200000 { s.side.mem.write(f[0] as u32, w, f[2]).unwrap(); } else { s.side.dma_write(f[0] as u32, w, f[2]); }
        }
        s.core.sysctl |= sharc::regs::sysctl::IIVT;
    } else {
        let exe = sharc_obj::Object::parse(&std::fs::read(&a[1]).unwrap()).unwrap();
        sharc::elf::load_object(&mut s, &exe).unwrap();
        for c in exe.sections.iter().filter(|c| c.flags.alloc && c.flags.nobits) {
            for k in 0..c.size { if c.addr < 0x20_0000 { s.side.mem.write(c.addr + k, Width::W32, 0).unwrap(); } }
        }
    }
    s.core.pc = 0x90005;
    let mut bus = Regs::default();
    let (rx, tx, map) = (sym("_audioRxBuf"), sym("_audioTxBuf"), sym("_cyclemap"));
    let run = |s: &mut Sharc, bus: &mut Regs, until: u64| while s.core.emuclk < until {
        let (pc, c) = (s.core.pc, s.core.emuclk);
        NOW.with(|n| n.set(c));
        if let Err(e) = s.step(bus) { panic!("{e:?} at {:#x}", s.core.pc); }
        let e = EXT.with(|e| e.replace(0));
        if e > 0 { bus.ext += e; if e > 1 && bus.odd.insert(pc) { println!("SIMD access to the SDRAM at {pc:#x}"); } }
        if until > PROF_FROM { *bus.prof.entry(pc).or_default() += s.core.emuclk - c; }
    };
    run(&mut s, &mut bus, 3_000_000);
    let first = tcbs(&s, &sym);
    println!("{first}");
    s.core.raise(11); // P0I: first frame sync
    let mut t = s.core.emuclk + 20_000;
    run(&mut s, &mut bus, t);
    let mut x = 1u32;
    let msgs = commands();
    let irqs: u64 = std::env::var("IRQS").map_or(0, |n| n.parse().unwrap());
    let mut x2 = 7u32;
    let mut hurt = false;
    let second: u64 = std::env::var("SECOND").map_or(0, |n| n.parse().unwrap());
    let (mut sent, mut isr) = (false, 0);
    // DUMP=file: the output buffer after every block
    let mut dump = std::env::var("DUMP").ok().map(|f| std::io::BufWriter::new(std::fs::File::create(f).unwrap()));
    let mut max = [0u32; 33];
    for b in 0..blocks {
        // both halves get the same new block, so the half in use does not matter
        for k in 0..64 * 8 {
            x = x.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            let v = ((x as i32) >> 4) as u32 & 0xFFFF_FF00;
            let (tdm, n) = (k / 64, k % 64);
            // the last three lines come from DSP2 and carry floats
            let v = if tdm >= 5 { (v as i32 as f32).to_bits() } else { v };
            for h in 0..2 { s.side.mem.write(rx + tdm * 128 + h * 64 + n, Width::W32, u64::from(v)).unwrap(); }
        }
        // SECOND=n: channel B of SPORT7 reports the end of its DMA n cycles after channel A
        s.core.raise(22); // P11I: SPORT7
        let at = s.core.emuclk;
        while !s.core.in_service(22) {
            // the program may clear the latch while it restarts the ports
            if !s.core.latched(22) { s.core.raise(22); }
            let c = s.core.emuclk + 1; run(&mut s, &mut bus, c); }
        while s.core.in_service(22) {
            let c = s.core.emuclk + 1;
            run(&mut s, &mut bus, c);
            if second > 0 && s.core.emuclk >= at + second && !sent { s.core.raise(22); sent = true; }
        }
        isr = isr.max(s.core.emuclk - at);
        if second > 0 && !sent { run(&mut s, &mut bus, at + second); s.core.raise(22); }
        sent = false;
        t += period + u64::from(x >> 27);
        // IRQS=n: an SPI interrupt every n cycles or so, in the middle of the processing
        while irqs > 0 && s.core.emuclk + irqs * 2 < t {
            x2 = x2.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            let u = s.core.emuclk + irqs / 2 + u64::from(x2 >> 8) % irqs;
            run(&mut s, &mut bus, u);
            s.core.raise(12);
        }
        // the next command arrives when both programs are done with the block
        run(&mut s, &mut bus, t.saturating_sub(6000));
        if let Some(m) = msgs.get(b as usize) {
            for w in m { s.side.mem.write(bus.ring + bus.pos, Width::W32, u64::from(*w)).unwrap(); bus.pos = (bus.pos + 1) & 255; }
            let at = bus.ring + bus.pos; bus.v.insert(0x1080, at);
        }
        run(&mut s, &mut bus, t);
        let mut h = 0xCBF2_9CE4_8422_2325u64;
        let mut peak = 0u32;
        for k in 0..1024 { let v = s.read_dm32(tx + k).unwrap(); if k < 640 { peak = peak.max((v as i32).unsigned_abs()); } h = (h ^ u64::from(v)).wrapping_mul(0x100_0000_01B3); }
        if let Some(f) = dump.as_mut() { use std::io::Write; for k in 0..1024 { writeln!(f, "{:x}", s.read_dm32(tx + k).unwrap()).unwrap(); } }
        if !hurt && tcbs(&s, &sym) != first { hurt = true; println!("TCB changed in block {b}:\n{}", tcbs(&s, &sym)); }
        for k in 0..33 { max[k as usize] = max[k as usize].max(s.read_dm32(map + k).unwrap()); }
        if b % 50 == 49 { println!("block {b}: spi {} out {h:016x} peak {peak:08x} audio {} glitches {}", s.read_dm32(map + 24).unwrap(), s.read_dm32(map).unwrap(), s.read_dm32(map + 26).unwrap()); }
    }
    if let Ok(f) = std::env::var("PROF") {
        let l: Vec<String> = bus.prof.iter().map(|(a, c)| format!("{a:x} {c}")).collect();
        std::fs::write(f, l.join("\n")).unwrap();
    }
    println!("isr {isr} cycles, external words {} max {max:?}", bus.ext);
}
