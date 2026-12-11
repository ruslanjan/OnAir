// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn packets_groups_and_recovery() {
    let p = Profile::new(0, false);
    for fec in [0usize, 1, 5] {
        let mut pk = Packetiser::new(&p, fec);
        let sent: Vec<AvPacket> = (0..40u16)
            .map(|i| AvPacket {
                kind: TYPE_DATA,
                stream: 1,
                seq: i,
                payload: vec![i as u8; 50 + 13 * usize::from(i)],
            })
            .collect();
        for s in &sent {
            assert!(pk.push(s));
        }
        let frames = pk.take_frames(true);
        let mut dep = Depacketiser::new(&p);
        let (g, par) = fec_profile(fec);
        let per_group = (g + par) / BLOCKS_PER_FRAME;
        for (i, fr) in frames.iter().enumerate() {
            let mut cells: Vec<Vec<u8>> = fr
                .chunks(p.block_payload_bytes)
                .map(|c| c.to_vec())
                .collect();
            // with parity: lose one cell of every group
            if par > 0 && i % per_group == 0 {
                cells[1].clear();
            }
            dep.push_cells(i, fec, &cells);
        }
        dep.flush();
        assert_eq!(dep.take_packets(), sent, "fec {fec}");
    }
}
