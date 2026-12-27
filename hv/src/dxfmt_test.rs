//! QEMU-only original receive PCM fixtures at the RF audio boundary.
//! Running a full IQ FIR on the emulated Main CPU disturbs its 1 ms UART;
//! IQ -> Chain -> Board integration is covered by the host firmware suite.
//! No characters, decoder results, TX requests or radio traffic are injected.
use ic9700::{audio::FpgaAudio, fpga::Fpga};
use parts::audio::sin_q15;
const RATE:u64=12_000;
#[derive(Clone,Copy)]
enum Kind { Ctcss, WrongCtcss, Dtcs, WrongDtcs, Rtty, Rttyr, Silence }
pub struct Source {
    kind:Kind,
    active:bool,
    origin:u64,
    samples:u64,
    phase:u32,
    stalls:u32,
    rtd_last:u64,
    rtd_count:u64,
    rtd_total:u64,
    rtd_max:u64,
    rtd_slow:u64,
    rtd_work_max:u64,
}
impl Source {
    pub const fn new()->Self {
        Self { kind:Kind::Silence,active:false,origin:0,samples:0,phase:0,stalls:0,
            rtd_last:0,rtd_count:0,rtd_total:0,rtd_max:0,rtd_slow:0,rtd_work_max:0 }
    }
    pub fn status(&self)->(bool,u64,u32) { (self.active,self.samples,self.stalls) }
    pub fn rtd_timing(&self)->(u64,u64,u64,u64,u64) {
        (self.rtd_count,self.rtd_total/self.rtd_count.max(1),self.rtd_max,self.rtd_slow,self.rtd_work_max)
    }
    pub fn rtd_sample(&mut self,pc:u32,now:u64,work_ns:u64) {
        // Only the MAIN UART input instruction, not other CPLD readers.
        if !self.active || !(0x200fbf3c..0x200fbf80).contains(&pc) {return;}
        self.rtd_work_max=self.rtd_work_max.max(work_ns);
        if self.rtd_last!=0 {
            let delta=now.saturating_sub(self.rtd_last);
            self.rtd_count+=1;self.rtd_total+=delta;
            self.rtd_max=self.rtd_max.max(delta);
            self.rtd_slow+=u64::from(delta>1_500_000);
        }
        self.rtd_last=now;
    }
    pub fn start(&mut self,name:&[u8],now:u64,audio:&mut FpgaAudio,fpga:&mut Fpga)->bool {
        let kind=match name {
            b"off"=>{self.active=false;audio.rf_off();fpga.rf_off();return true;}
            b"ctcss"=>Kind::Ctcss,b"wrong-ctcss"=>Kind::WrongCtcss,
            b"dtcs"=>Kind::Dtcs,b"wrong-dtcs"=>Kind::WrongDtcs,
            b"rtty"=>Kind::Rtty,b"rtty-r"=>Kind::Rttyr,b"silence"=>Kind::Silence,
            _=>return false,
        };
        *self=Self::new();self.kind=kind;self.active=true;self.origin=now;
        audio.rf_off();
        true
    }
    pub fn step(&mut self,now:u64,audio:&mut FpgaAudio,fpga:&mut Fpga) {
        if !self.active {return;}
        let end=(now.saturating_sub(self.origin) as u128*RATE as u128/1_000_000_000) as u64+4000;
        if end.saturating_sub(self.samples)>RATE {
            self.active=false;self.stalls+=1;audio.rf_off();fpga.rf_off();return;
        }
        let mut pcm=[0i16;64];let mut count=0;
        while self.samples<end {
            let n=self.samples;
            let (frequency,amplitude)=match self.kind {
                Kind::Rtty|Kind::Rttyr=>{
                    // Public ITA2: LTRS,C,Q,space,FIGS,7,3,CR,LF.
                    const WORDS:[u8;9]=[31,14,23,4,27,7,1,8,2];
                    let t=(n%(4*RATE)).saturating_sub(3*RATE/5);
                    let word=t/1980;let bit=t%1980/264;
                    let mark=n%(4*RATE)<3*RATE/5 || word>=WORDS.len() as u64 || bit>=6
                        || bit>0 && WORDS[word as usize]&(1<<(bit-1))!=0;
                    let reverse=matches!(self.kind,Kind::Rttyr);
                    (if mark^reverse {2125} else {2295},10_000)
                }
                Kind::Ctcss|Kind::WrongCtcss=>{
                    let hz10=if matches!(self.kind,Kind::Ctcss){1000u128}else{1109};
                    let phase=(n as u128*hz10*(1u128<<32)/(RATE as u128*10)) as u32;
                    pcm[count]=(sin_q15(phase)*3500/32768) as i16;
                    (0,0)
                }
                Kind::Dtcs|Kind::WrongDtcs=>{
                    let code=if matches!(self.kind,Kind::Dtcs){0o23}else{0o25};
                    pcm[count]=if golay(code)&(1<<((n*1344/(RATE*10))%23))!=0 {6000}else{-6000};
                    (0,0)
                }
                Kind::Silence=>{pcm[count]=0;(0,0)}
            };
            if amplitude!=0 {
                self.phase=self.phase.wrapping_add((frequency as u64*(1u64<<32)/RATE) as u32);
                pcm[count]=(sin_q15(self.phase)*amplitude/32768) as i16;
            }
            count+=1;self.samples+=1;
            if count==pcm.len() {audio.rf_audio_for(0,RATE as u32,&pcm);count=0;}
        }
        if count!=0 {audio.rf_audio_for(0,RATE as u32,&pcm[..count]);}
        // A declared synthetic relative level, like the RF wire's L frame.
        fpga.set_level(0,if matches!(self.kind,Kind::Silence){-1400}else{-600});
    }
}
fn golay(code:u32)->u32 {
    let message=(code&511)|0x800;let mut remainder=message;
    for _ in 0..12 {remainder=(remainder ^ if remainder&0x800!=0 {0xc75}else{0})<<1;}
    message|((remainder&4095)<<11)
}
