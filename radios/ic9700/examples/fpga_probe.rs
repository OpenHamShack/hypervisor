//! Address/type inventory only: no firmware, coefficients or RAM dump output.
use ic9700::fpga::Fpga;
fn main() {
    let mut f = Fpga::new("327");
    f.set_rf_tuned([Some(145_000_000),Some(435_000_000)]);
    for (sequence, case, passband) in [(1,12,0x80270000),(2,0,0x01480070),(3,1,0x01480070),(4,10,0x800a0000)] {
        for rx in 0..2 {
            f.write(0x440+rx*0x100,passband);
            f.write(0x444+rx*0x100,case<<8);
            f.write(0x420+rx*0x100,37);
        }
        f.write(0x73c,sequence);
        println!("commit {sequence} ack={} healthy={} steps={} demod={}/{}",f.real.ack(), f.real.healthy(), f.real.system.cpu.instructions, f.real.system.hw.receive[0].demod, f.real.system.hw.receive[1].demod);
    }
    f.write(0x800,0x28); f.write(0x804,145_000_000); f.write(0x808,200); f.write(0x80c,0x403);
    for n in 1..200 { f.step(n*10_000_000); }
    println!("DSP status={:x} pc={:x} fault={:?}",f.read(0x810,4),f.real.dsp.cpu.pc,f.real.dsp.cpu.fault);
    for (name,h) in [("system",&f.real.system.hw),("dsp",&f.real.dsp.hw)] {
        h.visit_writes(|a,r| println!("register {name} {a:08x} {r:?}"));
    }
}
