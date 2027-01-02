//! Prints every write to a peripheral register that a program makes in its first instructions,
//! then the system registers: `iop ELF [instructions]`. Registers read back what was written.
use sharc::{mem::{CoreSide, ExtMem, SharcBus, Width}, Sharc};
use std::collections::HashMap;

#[derive(Clone, Default)]
struct Sdram(HashMap<u32, u32>);
impl ExtMem for Sdram {
    fn read(&mut self, a: u32, w: Width) -> Option<u64> {
        (w == Width::W32).then(|| u64::from(*self.0.get(&a).unwrap_or(&0)))
    }
    fn write(&mut self, a: u32, w: Width, v: u64) -> bool {
        w == Width::W32 && { self.0.insert(a, v as u32); true }
    }
    fn box_clone(&self) -> Box<dyn ExtMem> { Box::new(self.clone()) }
}

#[derive(Default)]
struct Regs { v: HashMap<u32, u32>, log: Vec<(u32, u32, u64)>, now: u64 }
impl SharcBus for Regs {
    fn iop_read(&mut self, a: u32, _: &mut CoreSide) -> u32 { *self.v.get(&a).unwrap_or(&0) }
    fn iop_write(&mut self, a: u32, v: u32, _: &mut CoreSide) { self.v.insert(a, v); self.log.push((a, v, self.now)); }
}

fn main() {
    let a: Vec<String> = std::env::args().collect();
    let max: u64 = a.get(2).map_or(20_000_000, |n| n.parse().unwrap());
    let mut s = Sharc::new(264_000_000);
    s.set_cpu(sharc_isa::target::Cpu::Adsp2137x);
    s.side.ext = Some(Box::new(Sdram::default()));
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
    }
    // As after booting: the vectors in internal memory, the reset vector's jump.
    s.core.pc = 0x90005;
    let mut bus = Regs::default();
    let mut n = 0;
    while n < max {
        bus.now = s.core.emuclk;
        if let Err(e) = s.step(&mut bus) { println!("stopped: {e:?} at {:#x}", s.core.pc); break; }
        n += 1;
        // P0I=1: the first frame sync comes after three quarters of the run, and once more
        if std::env::var("P0I").is_ok() && (n == max / 4 * 3 || n == max / 8 * 7) { bus.log.push((0xFFFFF, n as u32, s.core.emuclk)); s.core.raise(11); }
        if s.core.idle { println!("idle"); break; }
    }
    let mut last = 0;
    for (a, v, c) in &bus.log {
        // TIME=1: cycles since the write before
        if std::env::var("TIME").is_ok() { println!("w {a:05x} {v:08x} +{}", c - last); } else { println!("w {a:05x} {v:08x}"); }
        last = *c;
    }
    println!("sysctl {:08x}", s.core.sysctl);
    for r in 0x60..0x80u8 { println!("ureg {:?} {:x}", sharc::Ureg(r), s.reg(sharc::Ureg(r))); }
    println!("pc {:#x} after {n}", s.core.pc);
}
