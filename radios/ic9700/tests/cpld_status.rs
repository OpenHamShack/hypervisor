use ic9700::cpld::{Cpld, DSP_REQUEST, REQUEST_STATIC};

#[test]
fn speaker_jack_inputs_survive_status_writes_and_configuration_reset() {
    let mut c = Cpld::new();
    assert_eq!(c.read(8, false) & 6, 6, "model default: both absent");
    for a in [false, true] {
        for b in [false, true] {
            c.set_speaker_inputs(a, b);
            let jacks = (u8::from(a) << 1) | (u8::from(b) << 2);
            for config in [1, 0, 1] {
                c.write(8, 0xff);
                c.write(2, config);
                c.write(12, 0x40);
                let expected = jacks | if config == 1 { 0x38 } else { 0 };
                assert_eq!(c.read(8, false), expected);
            }
        }
    }
}

#[test]
fn external_input_banks_are_not_output_latches_or_pll_acknowledgements() {
    let mut c = Cpld::new();
    for control in [0, 0x10, 0x20, 0x30, 0xff, 0] {
        c.write(0, control);
        for value in [0, 0xff] {
            for off in [4, 6] {
                c.write(off, value);
                for request in [false, true] {
                    assert_eq!(c.read(off, request), 0);
                }
            }
        }
        assert_eq!(c.ctrl(), control);
    }
}

#[test]
fn dv_unavailable_input_is_independent_of_the_live_dsp_request() {
    let mut c = Cpld::new();
    for output in [0, 0xff, 1, 2, 3] {
        c.write(10, output);
        for request in [true, false, true, false] {
            let status = c.read(10, request);
            assert_eq!(status & 1, 0, "no valid decoded DV source");
            assert_eq!(status, REQUEST_STATIC | if request { DSP_REQUEST } else { 0 });
        }
    }
}

#[test]
fn serial_select_readback_is_the_latch_not_a_device_ready_status() {
    let mut c = Cpld::new();
    for select in [2, 1, 4, 8, 0xff, 0] {
        c.write(14, select);
        assert_eq!(c.read(14, false), select);
        assert_eq!(c.read(10, false), REQUEST_STATIC);
        assert_eq!(c.read(4, false), 0);
        assert_eq!(c.read(6, false), 0);
    }
    assert_eq!(c.serial.control8, 0);
    assert_eq!(c.serial.control16, 0);
    assert_eq!(c.serial.levels, [0; 12]);
}
