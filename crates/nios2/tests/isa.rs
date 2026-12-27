use nios2::{Bus, Cpu, Fault};
struct Ram([u8; 256]);
impl Bus for Ram {
    fn read(&mut self, a: u32, n: u8) -> Result<u32, Fault> {
        let s = self.0.get(a as usize..a as usize + n as usize).ok_or(Fault::Bus(a))?;
        Ok(s.iter().enumerate().fold(0, |v, (i, b)| v | (u32::from(*b) << (8 * i))))
    }
    fn write(&mut self, a: u32, n: u8, v: u32) -> Result<(), Fault> {
        let s = self.0.get_mut(a as usize..a as usize + n as usize).ok_or(Fault::Bus(a))?;
        s.copy_from_slice(&v.to_le_bytes()[..n as usize]); Ok(())
    }
}
fn i(op: u32, a: u32, b: u32, imm: u16) -> u32 { (a << 27) | (b << 22) | (u32::from(imm) << 6) | op }
fn r(opx: u32, a: u32, b: u32, c: u32, k: u32) -> u32 { (a << 27) | (b << 22) | (c << 17) | (opx << 11) | (k << 6) | 0x3a }
fn run(words: &[u32]) -> (Cpu, Ram) {
    let mut ram = Ram([0; 256]);
    for (a, &w) in words.iter().enumerate() { ram.write(a as u32 * 4, 4, w).unwrap(); }
    let mut cpu = Cpu::new(0, 128);
    for _ in words { cpu.step(&mut ram).unwrap(); }
    (cpu, ram)
}
#[test] fn immediates_zero_and_wrapping() {
    let (c, _) = run(&[i(4, 0, 1, 65535), i(4, 1, 2, 1), i(0x14, 0, 3, 65535), i(4, 1, 0, 4)]);
    assert_eq!((c.r[0], c.r[1], c.r[2], c.r[3]), (0, u32::MAX, 0, 65535));
}
#[test] fn signed_loads_and_io_lanes() {
    let (c, m) = run(&[i(4, 0, 1, 0xff80), i(0x25, 0, 1, 160), i(0x27, 0, 2, 160), i(0x23, 0, 3, 160), i(0x2d, 0, 1, 162), i(0x2f, 0, 4, 162)]);
    assert_eq!((c.r[2], c.r[3], c.r[4]), (0xffffff80, 128, 0xffffff80));
    assert_eq!(&m.0[160..164], &[128, 0, 128, 255]);
}
#[test] fn shifts_products_and_signed_comparisons() {
    let (c, _) = run(&[i(4, 0, 1, 65534), i(4, 0, 2, 3), r(0x17, 1, 2, 3, 0), r(0x1f, 1, 2, 4, 0), r(0x3a, 1, 0, 5, 31), r(0x10, 1, 2, 6, 0)]);
    assert_eq!((c.r[3], c.r[4], c.r[5], c.r[6]), (u32::MAX, u32::MAX, u32::MAX, 1));
}
#[test] fn branch_call_return_and_nextpc() {
    let mut m = Ram([0; 256]);
    for (a, w) in [(0, i(6, 0, 0, 4)), (8, (4 << 6)), (16, r(5, 31, 0, 0, 0))] { m.write(a, 4, w).unwrap(); }
    let mut c = Cpu::new(0, 128);
    c.step(&mut m).unwrap(); assert_eq!(c.pc, 8);
    c.step(&mut m).unwrap(); assert_eq!((c.pc, c.r[31]), (16, 12));
    c.step(&mut m).unwrap(); assert_eq!(c.pc, 12);
}
#[test] fn faults_are_sticky_and_do_not_retire() {
    let (mut c, mut m) = run(&[]);
    m.write(0, 4, i(0x17, 0, 1, 3)).unwrap();
    assert_eq!(c.step(&mut m), Err(Fault::Alignment(3)));
    assert_eq!((c.pc, c.instructions), (0, 0));
    m.write(0, 4, i(4, 0, 1, 8)).unwrap();
    assert_eq!(c.step(&mut m), Err(Fault::Alignment(3)));
}
#[test] fn interrupt_saves_next_address_and_eret_restores_status() {
    struct Irq(Ram);
    impl Bus for Irq {
        fn read(&mut self, a: u32, n: u8) -> Result<u32, Fault> { self.0.read(a,n) }
        fn write(&mut self, a: u32,n:u8,v:u32)->Result<(),Fault>{self.0.write(a,n,v)}
        fn pending(&self)->u32 { 2 }
    }
    let mut m=Irq(Ram([0;256]));
    m.write(128,4,r(1,29,0,0,0)).unwrap();
    let mut c=Cpu::new(12,128); c.ctl[0]=1; c.ctl[3]=2;
    c.step(&mut m).unwrap(); assert_eq!((c.pc,c.ctl[0],c.ctl[1]),(16,1,1));
}
