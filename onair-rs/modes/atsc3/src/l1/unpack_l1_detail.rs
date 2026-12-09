// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

pub fn unpack_l1_detail(b: &L1Basic, bits: &[u8]) -> Option<L1Detail> {
    if bits.len() < 200 || !bits.len().is_multiple_of(8) {
        return None;
    }
    let limit = bits.len() - 32;
    let mut r = BitReader::new(bits);
    let mut d = L1Detail::default();
    macro_rules! need {
        ($n:expr) => {
            if r.pos + $n > limit {
                return None;
            }
        };
    }
    need!(7);
    d.version = r.get(4);
    let num_rf = r.get(3);
    for _ in 0..num_rf {
        need!(19);
        d.bonded_bsid.push(r.get(16));
        r.get(3);
    }
    if b.time_info_flag != 0 {
        need!(42);
        d.time_sec = r.get(32);
        d.time_msec = r.get(10);
        if b.time_info_flag != 1 {
            need!(10);
            d.time_usec = r.get(10);
            if b.time_info_flag != 2 {
                need!(10);
                d.time_nsec = r.get(10);
            }
        }
    }
    for i in 0..=b.num_subframes as usize {
        let mut sf = L1DetailSubframe::default();
        if i > 0 {
            need!(33);
            sf.mimo = r.get(1);
            sf.miso = r.get(2);
            sf.fft_size = r.get(2);
            sf.reduced_carriers = r.get(3);
            sf.guard_interval = r.get(4);
            sf.num_ofdm_symbols = r.get(11);
            sf.sp_pattern = r.get(5);
            sf.sp_boost = r.get(3);
            sf.sbs_first = r.get(1);
            sf.sbs_last = r.get(1);
        }
        need!(2);
        if b.num_subframes > 0 {
            sf.subframe_multiplex = r.get(1);
        }
        sf.frequency_interleaver = r.get(1);
        let sbs = if i == 0 {
            b.first_sub_sbs_first != 0 || b.first_sub_sbs_last != 0
        } else {
            sf.sbs_first != 0 || sf.sbs_last != 0
        };
        if sbs {
            need!(13);
            sf.sbs_null_cells = r.get(13);
        }
        need!(6);
        let nplp = r.get(6) + 1;
        let mimo = if i == 0 { b.first_sub_mimo } else { sf.mimo } != 0;
        for _ in 0..nplp {
            let mut q = L1DetailPlp::default();
            need!(63);
            q.id = r.get(6);
            q.lls_flag = r.get(1);
            q.layer = r.get(2);
            q.start = r.get(24);
            q.size = r.get(24);
            q.scrambler_type = r.get(2);
            q.fec_type = r.get(4);
            if q.fec_type <= 5 {
                need!(8);
                q.modulation = r.get(4);
                q.cod = r.get(4);
            }
            need!(2);
            q.ti_mode = r.get(2);
            if q.ti_mode == 0 {
                need!(15);
                q.fec_block_start = r.get(15);
            } else if q.ti_mode == 1 {
                need!(22);
                q.cti_fec_block_start = r.get(22);
            }
            if num_rf > 0 {
                need!(3);
                q.num_channel_bonded = r.get(3);
                if q.num_channel_bonded > 0 {
                    need!(2 + 3 * (q.num_channel_bonded as usize + 1));
                    q.channel_bonding_format = r.get(2);
                    for _ in 0..=q.num_channel_bonded {
                        q.bonded_rf_id.push(r.get(3));
                    }
                }
            }
            if mimo {
                need!(3);
                q.mimo_stream_combining = r.get(1);
                q.mimo_iq_interleaving = r.get(1);
                q.mimo_ph = r.get(1);
            }
            if q.layer == 0 {
                need!(1);
                q.plp_type = r.get(1);
                if q.plp_type == 1 {
                    need!(38);
                    q.num_subslices = r.get(14);
                    q.subslice_interval = r.get(24);
                }
                if (q.ti_mode == 1 || q.ti_mode == 2) && q.modulation == 0 {
                    need!(1);
                    q.ti_extended_interleaving = r.get(1);
                }
                if q.ti_mode == 1 {
                    need!(14);
                    q.cti_depth = r.get(3);
                    q.cti_start_row = r.get(11);
                } else if q.ti_mode == 2 {
                    need!(17);
                    q.hti_inter_subframe = r.get(1);
                    q.hti_num_ti_blocks = r.get(4);
                    q.hti_num_fec_blocks_max = r.get(12);
                    let cnt = if q.hti_inter_subframe == 0 {
                        1
                    } else {
                        q.hti_num_ti_blocks as usize + 1
                    };
                    need!(12 * cnt + 1);
                    for _ in 0..cnt {
                        q.hti_num_fec_blocks.push(r.get(12));
                    }
                    q.hti_cell_interleaver = r.get(1);
                }
            } else {
                need!(5);
                q.ldm_injection_level = r.get(5);
            }
            sf.plps.push(q);
        }
        d.subframes.push(sf);
    }
    if d.version >= 1 {
        need!(16);
        d.bsid = r.get(16);
    }
    let want = l1_crc32(&bits[..limit]);
    let got = bits[limit..].iter().fold(0u32, |a, &v| (a << 1) | v as u32);
    (want == got).then_some(d)
}
