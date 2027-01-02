
#[test]
fn hw_dsp1() {
    let dir = std::env::var("DSP1").unwrap();
    let exe = Object::parse(&std::fs::read(format!("{dir}/dsp1.elf")).unwrap()).unwrap();
    let raw = std::fs::read(format!("{dir}/dsp1.ldr")).unwrap();
    let words: Vec<u32> = raw.chunks(4).map(|c| u32::from_le_bytes(c.try_into().unwrap())).collect();
    let ps: u64 = std::env::var("PS").unwrap().parse().unwrap();
    WORD_PS.store(ps, std::sync::atomic::Ordering::Relaxed);
    let (mut core, mut bus) = boot_stream_on(Cpu::Adsp2137x, &words, &[]);
    let sym = |n: &str| exe.symbols.iter().find(|s| s.name == n).unwrap().value;
    core.breakpoints.insert(sym("_start"));
    println!("word pc after stream {:#x}", core.core.pc);
    let s = sharc_ldr::stream::walk(&words, sharc_ldr::stream::KERNEL_WORDS).unwrap();
    let e = core.run(&mut bus, 1_000_000, None);
    let mut seen = 0;
    for b in &s.blocks { println!("word block {:?} n {} at {:#x}", b.tag, b.count, b.addr); }
    for sec in exe.sections.iter().filter(|s| s.flags.alloc && !s.flags.nobits) {
        let bad = (0..sec.size).find(|&k| loaded((&core, &bus), sec.width, sec.addr + k) & sec.width.mask() != sec.data[k as usize]);
        if let Some(k) = bad { seen += 1; if seen < 7 { println!("word BAD {} {:#x}+{k}", sec.name, sec.addr); } }
    }
    for r in 0..16 { print!("{:x} ", core.reg(sharc::Ureg(r))); }
    println!();
    for l in bus.0.take_log().iter().rev().take(6) { println!("word log {}", format!("{l:?}").chars().take(150).collect::<String>()); }
    assert_eq!(e.reason, sharc::Stop::Breakpoint(sym("_start")), "pc {:#x}", core.core.pc);
    check_sections(&exe, (&core, &bus), true);
    core.breakpoints.insert(sym("_main"));
    let e = core.run(&mut bus, 5_000_000, None);
    println!("word {} ns: sections ok; then {:?} pc {:#x} main {:#x}", ps / 1000, e.reason, core.core.pc, sym("_main"));
}
static WORD_PS: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(1_600_000);
