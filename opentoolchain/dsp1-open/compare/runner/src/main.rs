//! Runs an ADSP-21371 image of open-sharc-toolchain in open-sharc-sim until it idles and prints
//! the words of `_trace_words`. The simulator has the core and the internal memory of the
//! ADSP-21469; the ADSP-21371's internal memory lies inside it. The SDRAM is a plain map here.
use sharc::{mem::{ExtMem, Width}, NullBus, Sharc};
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

fn main() {
    let path = std::env::args().nth(1).expect("ELF file");
    let exe = sharc_obj::Object::parse(&std::fs::read(path).unwrap()).unwrap();
    let sym = |n: &str| exe.symbols.iter().find(|s| s.name == n).unwrap_or_else(|| panic!("{n}")).value;
    let mut s = Sharc::new(264_000_000);
    s.set_cpu(sharc::elf::cpu_of(&exe).unwrap());
    s.side.ext = Some(Box::new(Sdram::default()));
    sharc::elf::load_object(&mut s, &exe).unwrap();
    s.core.sysctl |= sharc::regs::sysctl::IIVT;
    s.core.pc = sym("_start");
    let mut bus = NullBus;
    let mut n = 0u64;
    while !s.core.idle {
        if let Err(e) = s.step(&mut bus) { panic!("{e:?} at {:#x}", s.core.pc); }
        n += 1;
        assert!(n < 2_000_000_000, "timeout at {:#x}", s.core.pc);
    }
    let count = s.read_dm32(sym("_trace_count")).unwrap();
    let ext = s.side.ext.as_mut().unwrap();
    for k in 0..count { println!("{:08x}", ext.read(sym("_trace_words") + k, Width::W32).unwrap()); }
    eprintln!("{n} instructions");
}
