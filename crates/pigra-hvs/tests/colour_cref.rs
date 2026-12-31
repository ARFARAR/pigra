// SPDX-License-Identifier: GPL-2.0-only
//! CRTC colour management (GAMMA_LUT, CTM) against Linux 7.4 vc4, compiled in
//! `crates/pigra-cref/cref/hvs_colour.c`.
//!
//! One test each:
//! - the registers written, their values and their order equal
//!   `vc4_hvs_update_colour` for every gamma table and matrix of the domain,
//!   both steppings, three channels, over non-zero register contents;
//! - with no gamma table and no matrix the same holds: only upstream's writes;
//! - the part that runs without the register lock never touches a register
//!   another channel or the interrupt handler shares;
//! - every other `DISPX_CTRL1` writer keeps `CSC_EN`;
//! - the same states are refused as by `vc4_hvs_atomic_check`;
//! - the same property sizes as `__vc4_crtc_init`;
//! - the `gamma` debugfs text is upstream's, byte for byte.

use std::collections::HashMap;

use pigra_cref::{
    CREF_HVS_COLOUR_REG_WORDS, CREF_VC4_GEN_6_C, CREF_VC4_GEN_6_D, CrefColourProps,
    CrefColourState, PigraCrefMmioWrite, pigra_cref_crtc_colour_props, pigra_cref_hvs_colour_check,
    pigra_cref_hvs_debugfs_gamma, pigra_cref_hvs_update_colour,
};
use pigra_hvs::colour::{
    ColorLut, Colour, Ctm, check, enable_colour, gamma_size, load_colour, write_gamma_text,
};
use pigra_hvs::{ChannelInitParams, Stepping, handle_eof_irq};
use pigra_regs::hvs::colour::{GAMMA_LUT_SIZE, SCALER6D_DITHERGAMMA};
use pigra_regs::hvs::{dispx_ctrl1, scaler6_dispx_ctrl1_c0, scaler6_dispx_ctrl1_d0};
use pigra_test_bank::StatefulBank;

const STEPPINGS: [Stepping; 2] = [Stepping::C0, Stepping::D0];
const CHANNELS: usize = 3;
const ONE: u64 = 1 << 32;
const NEG: u64 = 1 << 63;

type Lut = [ColorLut; GAMMA_LUT_SIZE];

fn cref_gen(stepping: Stepping) -> i32 {
    match stepping {
        Stepping::C0 => CREF_VC4_GEN_6_C,
        Stepping::D0 => CREF_VC4_GEN_6_D,
    }
}

/// xorshift64: a fixed sequence, so a failure repeats.
struct Rng(u64);
impl Rng {
    fn next(&mut self) -> u64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        self.0
    }
}

fn lut(f: impl Fn(usize) -> (u16, u16, u16)) -> Lut {
    core::array::from_fn(|i| {
        let (red, green, blue) = f(i);
        ColorLut {
            red,
            green,
            blue,
            reserved: 0,
        }
    })
}

fn luts() -> Vec<(String, Lut)> {
    let lin = |i: usize| (i * 0x101) as u16;
    let pow = |i: usize, g: f64| ((i as f64 / 255.0).powf(g) * 65535.0).round() as u16;
    let mut v = vec![
        ("linear".into(), lut(|i| (lin(i), lin(i), lin(i)))),
        (
            "gamma 2.2".into(),
            lut(|i| (pow(i, 2.2), pow(i, 1.0 / 2.2), pow(i, 1.8))),
        ),
        (
            "inverted".into(),
            lut(|i| (lin(255 - i), lin(i), lin(255 - i))),
        ),
        ("constant".into(), lut(|_| (0x1234, 0xffff, 0))),
        (
            // The jump inside one segment gives a gradient of 13 bits.
            "step".into(),
            lut(|i| {
                let hi = |at: usize| if i >= at { 0xffff } else { 0 };
                (hi(128), hi(135), hi(1))
            }),
        ),
    ];
    let mut rng = Rng(0x9e37_79b9_7f4a_7c15);
    for n in 0..200 {
        let raw: Vec<u64> = (0..GAMMA_LUT_SIZE).map(|_| rng.next()).collect();
        v.push((
            format!("random {n}"),
            lut(|i| (raw[i] as u16, (raw[i] >> 16) as u16, (raw[i] >> 32) as u16)),
        ));
    }
    v
}

fn ctms() -> Vec<(String, Ctm)> {
    let mut v = vec![
        ("identity".into(), [ONE, 0, 0, 0, ONE, 0, 0, 0, ONE]),
        ("swap R-B".into(), [0, 0, ONE, 0, ONE, 0, ONE, 0, 0]),
        (
            "negative".into(),
            [
                NEG | ONE,
                NEG | (ONE / 3),
                ONE / 7,
                NEG,
                ONE,
                NEG | 1,
                2 * ONE,
                NEG | (3 * ONE),
                ONE / 2,
            ],
        ),
        // The largest the check accepts (two integer bits).
        ("largest".into(), [(1 << 34) - 1; 9]),
        ("largest negative".into(), [NEG | ((1 << 34) - 1); 9]),
        // The check refuses these; the conversion saturates all the same.
        ("past the limit".into(), [1 << 34; 9]),
        ("past the limit, negative".into(), [NEG | (1 << 40); 9]),
        (
            "field edge".into(),
            [
                4 * ONE - 1,
                4 * ONE - (1 << 19),
                4 * ONE - (1 << 10),
                NEG | (4 * ONE - (1 << 19)),
                NEG | (4 * ONE - (1 << 10)),
                (1 << 19) - 1,
                1 << 19,
                1 << 10,
                (1 << 10) - 1,
            ],
        ),
    ];
    let mut rng = Rng(0x2545_f491_4f6c_dd1d);
    for n in 0..200 {
        v.push((
            format!("random {n}"),
            core::array::from_fn(|_| rng.next() & (NEG | ((1 << 34) - 1))),
        ));
    }
    v
}

/// The register contents before a write: all ones, zeros and two mixed ones,
/// so a lost or an extra bit of a shared register shows.
fn fills() -> [fn(usize) -> u32; 4] {
    [
        |_| 0,
        |_| u32::MAX,
        |o| (o as u32).wrapping_mul(0x9e37_79b1),
        |o| !(o as u32).wrapping_mul(0x9e37_79b1),
    ]
}

fn window(fill: fn(usize) -> u32) -> Vec<u32> {
    (0..CREF_HVS_COLOUR_REG_WORDS)
        .map(|w| fill(w * 4))
        .collect()
}

/// A bank whose unwritten registers read as `fill` gives them.
fn bank(fill: fn(usize) -> u32) -> StatefulBank {
    StatefulBank::new(HashMap::new(), move |state, off, _, _| {
        *state.get(&off).unwrap_or(&fill(off))
    })
}

fn cref_state(stepping: Stepping, lut: Option<&Lut>, ctm: Option<&Ctm>) -> CrefColourState {
    CrefColourState {
        gamma_lut: lut.map_or(core::ptr::null(), |l| l.as_ptr().cast()),
        ctm: ctm.map_or(core::ptr::null(), core::ptr::from_ref),
        gamma_lut_len: lut.map_or(0, |l| l.len() as u32),
        r#gen: cref_gen(stepping),
    }
}

fn cref_writes(
    stepping: Stepping,
    chan: usize,
    lut: Option<&Lut>,
    ctm: Option<&Ctm>,
    fill: fn(usize) -> u32,
) -> Vec<(usize, u32)> {
    let mut regs = window(fill);
    let mut out = vec![
        PigraCrefMmioWrite {
            offset: 0,
            value: 0
        };
        256
    ];
    let state = cref_state(stepping, lut, ctm);
    // SAFETY: every pointer is to a live local of the stated size.
    let n = unsafe {
        pigra_cref_hvs_update_colour(
            &state,
            chan as u32,
            regs.as_mut_ptr(),
            regs.len() as u32,
            out.as_mut_ptr(),
            out.len() as u32,
        )
    };
    assert_ne!(n, 0, "the reference overflowed its window or trace");
    out[..n as usize]
        .iter()
        .map(|w| (w.offset as usize, w.value))
        .collect()
}

fn our_writes(
    stepping: Stepping,
    chan: usize,
    lut: Option<&Lut>,
    ctm: Option<&Ctm>,
    fill: fn(usize) -> u32,
) -> Vec<(usize, u32)> {
    let bank = bank(fill);
    let colour = Colour {
        gamma_lut: lut,
        ctm,
    };
    load_colour(&bank, stepping, chan, &colour).expect("channel in range");
    enable_colour(&bank, stepping, chan, &colour).expect("channel in range");
    bank.writes.borrow().clone()
}

/// The states the check admits on `stepping`, and the matrices of [`ctms`] past
/// its limit.
fn for_each_state(stepping: Stepping, mut f: impl FnMut(&str, Option<&Lut>, Option<&Ctm>)) {
    f("off", None, None);
    for (name, ctm) in ctms() {
        f(&format!("ctm {name}"), None, Some(&ctm));
    }
    if stepping == Stepping::D0 {
        for (name, lut) in luts() {
            f(&format!("lut {name}"), Some(&lut), None);
        }
    }
}

#[test]
fn writes_equal_vc4_hvs_update_colour() {
    let mut cells = 0u32;
    for stepping in STEPPINGS {
        for_each_state(stepping, |name, lut, ctm| {
            for chan in 0..CHANNELS {
                for (i, fill) in fills().into_iter().enumerate() {
                    assert_eq!(
                        our_writes(stepping, chan, lut, ctm, fill),
                        cref_writes(stepping, chan, lut, ctm, fill),
                        "{stepping:?} ch{chan} {name} fill {i}"
                    );
                    cells += 1;
                }
            }
        });
    }
    // (1 off + 208 matrices) twice, 205 tables once; 3 channels, 4 fills.
    assert_eq!(cells, (2 * 209 + 205) * 3 * 4);
}

#[test]
fn colour_off_writes_only_the_enables() {
    let ctrl1 = |s, ch| match s {
        Stepping::C0 => scaler6_dispx_ctrl1_c0(ch),
        Stepping::D0 => scaler6_dispx_ctrl1_d0(ch),
    };
    for chan in 0..CHANNELS {
        let fill = fills()[1];
        // C0: NL_CSC_CTRL = 0, then CTRL1 (vc4_hvs.c:998-1005).
        assert_eq!(
            our_writes(Stepping::C0, chan, None, None, fill),
            [
                (0x8000 + chan * 0x200, 0),
                (ctrl1(Stepping::C0, chan), !dispx_ctrl1::CSC_EN)
            ]
        );
        // D0: DITHERGAMMA, then CTRL1 (vc4_hvs.c:933-948).
        assert_eq!(
            our_writes(Stepping::D0, chan, None, None, fill),
            [
                (SCALER6D_DITHERGAMMA, !(0b11 << (6 + chan * 8))),
                (ctrl1(Stepping::D0, chan), !dispx_ctrl1::CSC_EN)
            ]
        );
    }
}

#[test]
fn the_unlocked_part_leaves_the_shared_registers_alone() {
    for stepping in STEPPINGS {
        for_each_state(stepping, |name, lut, ctm| {
            for chan in 0..CHANNELS {
                let bank = bank(fills()[2]);
                let colour = Colour {
                    gamma_lut: lut,
                    ctm,
                };
                load_colour(&bank, stepping, chan, &colour).expect("channel in range");
                let hit = bank.writes.borrow().iter().any(|(off, _)| {
                    *off == SCALER6D_DITHERGAMMA
                        || (0..CHANNELS).any(|c| {
                            *off == scaler6_dispx_ctrl1_c0(c) || *off == scaler6_dispx_ctrl1_d0(c)
                        })
                });
                assert!(!hit, "{stepping:?} ch{chan} {name}");
                assert_eq!(
                    bank.read_count(),
                    0,
                    "{stepping:?} ch{chan} {name}: upstream reads nothing here"
                );
            }
        });
    }
}

#[test]
fn a_channel_out_of_range_is_refused_without_a_write() {
    for stepping in STEPPINGS {
        let bank = bank(fills()[0]);
        let colour = Colour {
            gamma_lut: None,
            ctm: Some(&[ONE; 9]),
        };
        assert!(load_colour(&bank, stepping, CHANNELS, &colour).is_err());
        assert!(enable_colour(&bank, stepping, CHANNELS, &colour).is_err());
        assert!(bank.writes.borrow().is_empty());
    }
}

/// `CTRL1.CSC_EN` survives the two other read-modify-writes of the register:
/// the end-of-frame handler's `BGENB` and the channel init's `INTLACE`.
#[test]
fn the_other_ctrl1_writers_keep_csc_en() {
    for stepping in STEPPINGS {
        for chan in 0..CHANNELS {
            let ctrl1 = match stepping {
                Stepping::C0 => scaler6_dispx_ctrl1_c0(chan),
                Stepping::D0 => scaler6_dispx_ctrl1_d0(chan),
            };
            for csc_en in [0, dispx_ctrl1::CSC_EN] {
                let last = |bank: &StatefulBank| {
                    bank.writes
                        .borrow()
                        .iter()
                        .rev()
                        .find(|(off, _)| *off == ctrl1)
                        .map(|(_, v)| v & dispx_ctrl1::CSC_EN)
                };
                for on in [false, true] {
                    let bank = StatefulBank::new([(ctrl1, csc_en)].into(), |_, _, cur, _| cur);
                    handle_eof_irq(&bank, stepping, chan, on);
                    assert_eq!(last(&bank), Some(csc_en), "{stepping:?} ch{chan} EOF {on}");

                    let bank = StatefulBank::new([(ctrl1, csc_en)].into(), |_, _, cur, _| cur);
                    pigra_hvs::channel::init_channel(
                        &bank,
                        stepping,
                        chan,
                        ChannelInitParams {
                            hdisplay: 1920,
                            vdisplay: 1080,
                            interlace: on,
                            oneshot: false,
                        },
                    )
                    .expect("channel in range");
                    assert_eq!(last(&bank), Some(csc_en), "{stepping:?} ch{chan} init {on}");
                }
            }
        }
    }
}

#[test]
fn refusals_equal_vc4_hvs_atomic_check() {
    let lens: [Option<u32>; 8] = [
        None,
        Some(0),
        Some(1),
        Some(16),
        Some(255),
        Some(256),
        Some(257),
        Some(512),
    ];
    let mut matrices: Vec<Option<Ctm>> = vec![None, Some([ONE; 9])];
    for i in 0..9 {
        for v in [
            (1u64 << 34) - 1,
            1 << 34,
            NEG | ((1 << 34) - 1),
            NEG | (1 << 34),
            u64::MAX,
        ] {
            let mut m = [0; 9];
            m[i] = v;
            matrices.push(Some(m));
        }
    }
    let dummy = [ColorLut::default(); GAMMA_LUT_SIZE];
    let (mut accepted, mut refused) = (0, 0);
    for stepping in STEPPINGS {
        for len in lens {
            for ctm in &matrices {
                let mut state = cref_state(stepping, len.map(|_| &dummy), ctm.as_ref());
                state.gamma_lut_len = len.unwrap_or(0);
                // SAFETY: `state` and its matrix are live; the table is not read.
                let want = unsafe { pigra_cref_hvs_colour_check(&state) };
                let got = check(
                    stepping,
                    len.map(|l| l as usize),
                    gamma_size(stepping),
                    ctm.as_ref(),
                );
                assert_eq!(got.is_err(), want != 0, "{stepping:?} {len:?} {ctm:?}");
                if want == 0 {
                    accepted += 1;
                } else {
                    refused += 1;
                }
            }
        }
    }
    assert!(accepted > 0 && refused > 0, "{accepted} / {refused}");
}

#[test]
fn property_sizes_equal_vc4_crtc_init() {
    for stepping in STEPPINGS {
        let mut want = CrefColourProps::default();
        // SAFETY: `want` is live.
        unsafe { pigra_cref_crtc_colour_props(cref_gen(stepping), &mut want) };
        let size = gamma_size(stepping) as u32;
        assert_eq!(
            want,
            CrefColourProps {
                gamma_size: size,
                degamma_lut_size: 0,
                has_ctm: 1,
                gamma_lut_size: size,
            },
            "{stepping:?}"
        );
    }
}

#[test]
fn debugfs_text_equals_vc6_hvs_debugfs_gamma() {
    let status = |ch: usize| 0x118 + ch * 0x40;
    let mut texts = std::collections::HashSet::new();
    for fill in fills() {
        for modes in 0..(4u32.pow(CHANNELS as u32)) {
            for enables in 0..8u32 {
                let mut regs = window(fill);
                let mut dither = regs[SCALER6D_DITHERGAMMA / 4] & !0x0080_8080;
                for ch in 0..CHANNELS {
                    let mode = (modes >> (2 * ch)) & 3;
                    let w = &mut regs[status(ch) / 4];
                    *w = (*w & !(3 << 13)) | (mode << 13);
                    dither |= ((enables >> ch) & 1) << (7 + 8 * ch);
                }
                regs[SCALER6D_DITHERGAMMA / 4] = dither;

                let copy = regs.clone();
                let bank = StatefulBank::new(HashMap::new(), move |_, off, _, _| copy[off / 4]);
                let mut ours = String::new();
                write_gamma_text(&bank, &mut ours).expect("a String never fails");

                let mut buf = vec![0u8; 1 << 15];
                // SAFETY: `regs` and `buf` are live and of the stated sizes.
                let n = unsafe {
                    pigra_cref_hvs_debugfs_gamma(
                        CREF_VC4_GEN_6_D,
                        regs.as_mut_ptr(),
                        regs.len() as u32,
                        buf.as_mut_ptr().cast(),
                        buf.len(),
                    )
                };
                assert!(n > 0 && n < buf.len());
                assert_eq!(
                    ours.as_bytes(),
                    &buf[..n],
                    "modes {modes} enables {enables}"
                );
                texts.insert(ours);
            }
        }
    }
    assert!(texts.len() > 8, "the domain reaches the curve lines");
}
