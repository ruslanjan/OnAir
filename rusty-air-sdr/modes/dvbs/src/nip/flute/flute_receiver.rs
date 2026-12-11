// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl FluteReceiver {
    pub fn new(tsi: Option<u64>) -> Self {
        FluteReceiver {
            tsi,
            pending: HashMap::new(),
            done: HashMap::new(),
            done_order: VecDeque::new(),
            entries: BTreeMap::new(),
            data: HashMap::new(),
            data_order: VecDeque::new(),
            data_bytes: 0,
            by_location: HashMap::new(),
            md5s: HashMap::new(),
            stats: FluteStats::default(),
            pending_bytes: 0,
            tick: 0,
            out: Vec::new(),
        }
    }

    pub fn stats(&self) -> &FluteStats {
        &self.stats
    }

    /// Files completed (after gunzip when the FDT says gzip, MD5 checked) since the last call, once per object.
    pub fn take_files(&mut self) -> Vec<FluteFile> {
        std::mem::take(&mut self.out)
    }

    pub(super) fn valid_symbol(o: &Obj, sbn: u32, esi: u32, len: usize) -> bool {
        let Some((p, l, e, _)) = o.plan else {
            return false;
        };
        if sbn as u64 >= p.n || esi as u64 >= p.symbols(sbn as u64) {
            return false;
        }
        let idx = p.first_symbol(sbn as u64) + esi as u64;
        let start = idx * e as u64;
        if start >= l {
            return false;
        }
        let want = (e as u64).min(l - start);
        // a last symbol may be padded to the symbol length
        len as u64 == want || (idx + 1 == p.t && len as u64 > want && len as u64 <= e as u64)
    }

    pub(super) fn set_params(&mut self, k: &Key, l: u64, e: u32, b: u32) {
        let Some(o) = self.pending.get_mut(k) else {
            return;
        };
        if l > MAX_OBJECT_BYTES {
            return;
        }
        let Some(p) = BlockPlan::new(l, b, e) else {
            return;
        };
        o.plan = Some((p, l, e, b));
        // rescan
        o.got = 0;
        let keys: Vec<u32> = o.syms.keys().copied().collect();
        for key in keys {
            let len = o.syms[&key].len();
            if Self::valid_symbol(o, key >> 16, key & 0xFFFF, len) {
                o.got += 1;
            } else {
                o.syms.remove(&key);
                o.bytes -= len;
                self.pending_bytes -= len;
                self.stats.bad += 1;
            }
        }
    }

    pub(super) fn try_complete(&mut self, k: &Key) -> bool {
        let Some(o) = self.pending.get(k) else {
            return false;
        };
        let Some((p, l, e, _)) = o.plan else {
            return false;
        };
        if o.got < p.t {
            return false;
        }
        let mut data = vec![0u8; l as usize];
        for sbn in 0..p.n {
            for esi in 0..p.symbols(sbn) {
                let Some(s) = o.syms.get(&((sbn << 16 | esi) as u32)) else {
                    return false;
                };
                let start = ((p.first_symbol(sbn) + esi) * e as u64) as usize;
                let n = s.len().min(l as usize - start);
                data[start..start + n].copy_from_slice(&s[..n]);
            }
        }
        if let Some(o) = self.pending.remove(k) {
            self.pending_bytes -= o.bytes;
        }
        self.completed(*k, data);
        true
    }

    pub(super) fn completed(&mut self, k: Key, data: Vec<u8>) {
        if k.1 == 0 {
            // an FDT instance is read again whenever a carousel cycle completes it
            self.fdt_done(k.0, &data);
            return;
        }
        if !self.done.contains_key(&k) {
            self.done_order.push_back(k);
            while self.done_order.len() > 8192 {
                if let Some(old) = self.done_order.pop_front() {
                    self.done.remove(&old);
                }
            }
        }
        self.done.insert(k, Some(data));
        self.deliver(&k);
        // complete objects still waiting for their FDT entry: bounded too
        let mut waiting: usize = self
            .done
            .values()
            .map(|d| d.as_ref().map_or(0, |v| v.len()))
            .sum();
        let mut i = 0;
        while waiting > MAX_PENDING_BYTES && i < self.done_order.len() {
            let key = self.done_order[i];
            if let Some(Some(v)) = self.done.get(&key) {
                waiting -= v.len();
                self.done.remove(&key);
                self.stats.dropped += 1;
            }
            i += 1;
        }
    }

    pub(super) fn fdt_done(&mut self, tsi: u64, data: &[u8]) {
        let n = data.iter().rposition(|&b| b != 0).map_or(0, |i| i + 1);
        let Some(f) = std::str::from_utf8(&data[..n]).ok().and_then(parse_fdt) else {
            self.stats.bad += 1;
            return;
        };
        self.stats.fdt_instances += 1;
        for x in f.files {
            if x.toi == 0 {
                continue;
            }
            let ek = (tsi, x.toi);
            if !self.entries.contains_key(&ek) && self.entries.len() >= MAX_ENTRIES {
                continue;
            }
            let e = self.entries.entry(ek).or_default();
            let fresh = e.f.location.is_empty() && e.f.ty.is_empty() && e.f.transfer_length == 0;
            e.f = x.clone();
            if !x.location.is_empty() && self.by_location.len() < 4 * MAX_ENTRIES {
                self.by_location.insert(x.location.clone(), ek);
            }
            let k = (tsi, x.toi, 0);
            if x.fec_id != 0 {
                if fresh {
                    self.stats.unsupported_fec += 1;
                }
                e.unsupported = true;
                if let Some(o) = self.pending.remove(&k) {
                    self.pending_bytes -= o.bytes;
                }
                continue;
            }
            e.unsupported = false;
            if let Some(o) = self.pending.get(&k) {
                let fti = o.fti.unwrap_or((0, 0, 0));
                let l = if x.transfer_length > 0 {
                    x.transfer_length
                } else {
                    fti.0
                };
                let ee = if x.e > 0 { x.e } else { fti.1 };
                let bb = if x.b > 0 { x.b } else { fti.2 };
                self.set_params(&k, l, ee, bb);
                self.try_complete(&k);
            } else if self.done.contains_key(&k) {
                self.deliver(&k);
            }
        }
    }

    pub(super) fn deliver(&mut self, k: &Key) {
        let id = (k.0, k.1);
        let Some(e) = self.entries.get(&id) else {
            return;
        };
        let Some(Some(raw)) = self.done.get(k) else {
            return;
        };
        let f = &e.f;
        let mut out = raw.clone();
        if f.encoding.eq_ignore_ascii_case("gzip")
            && let Some(g) = gunzip(&out, MAX_OBJECT_BYTES as usize)
        {
            out = g;
        }
        let mut md5 = None;
        if !f.md5.is_empty() {
            let ok = md5_base64(raw) == f.md5 || md5_base64(&out) == f.md5;
            if !ok {
                // damaged in transit: the carousel sends it again
                self.stats.md5_bad += 1;
                self.done.remove(k);
                return;
            }
            md5 = Some(true);
        }
        if self.md5s.len() < 4 * MAX_ENTRIES || self.md5s.contains_key(&id) {
            self.md5s.insert(id, md5);
        }
        self.done.insert(*k, None);
        // keep the file (bounded)
        if let Some(old) = self.data.insert(id, out.clone()) {
            self.data_bytes -= old.len();
        } else {
            self.data_order.push_back(id);
        }
        self.data_bytes += out.len();
        while self.data_bytes > MAX_KEPT_BYTES && self.data_order.len() > 1 {
            if let Some(old) = self.data_order.pop_front()
                && let Some(d) = self.data.remove(&old)
            {
                self.data_bytes -= d.len();
            }
        }
        self.stats.files_complete += 1;
        let info = self.file_info(id);
        if self.out.len() < 256 {
            self.out.push(FluteFile { info, data: out });
        }
    }

    pub(super) fn trim(&mut self) {
        while self.pending_bytes > MAX_PENDING_BYTES && !self.pending.is_empty() {
            let Some(victim) = self
                .pending
                .iter()
                .min_by_key(|(_, o)| o.seen)
                .map(|(k, _)| *k)
            else {
                break;
            };
            if let Some(o) = self.pending.remove(&victim) {
                self.pending_bytes -= o.bytes;
            }
            self.stats.dropped += 1;
        }
    }

    /// One UDP payload. True when it was an ALC packet of this session.
    pub fn push(&mut self, udp: &[u8]) -> bool {
        let Some(h) = parse_lct(udp) else {
            return false;
        };
        if self.tsi.is_some_and(|t| t != h.tsi) {
            self.stats.ignored += 1;
            return false;
        }
        if udp.len() < h.header_len + 5 {
            self.stats.bad += 1;
            return true;
        }
        let p = &udp[h.header_len..];
        let sbn = u16::from_be_bytes([p[0], p[1]]) as u32;
        let esi = u16::from_be_bytes([p[2], p[3]]) as u32;
        let pay = &p[4..];
        self.stats.packets += 1;
        let fdt = h.toi == 0;
        let k: Key = (
            h.tsi,
            h.toi,
            if fdt { h.fdt_instance.unwrap_or(0) } else { 0 },
        );
        if self.done.contains_key(&k) {
            self.stats.duplicates += 1;
            return true;
        }
        let ent = self.entries.get(&(h.tsi, h.toi));
        if !fdt && ent.is_some_and(|e| e.unsupported) {
            self.stats.ignored += 1;
            return true;
        }
        let ent_params = ent.map(|e| (e.f.transfer_length, e.f.e, e.f.b));
        if !self.pending.contains_key(&k) && self.pending.len() >= 4 * MAX_ENTRIES {
            self.stats.dropped += 1;
            return true;
        }
        self.tick += 1;
        let tick = self.tick;
        let o = self.pending.entry(k).or_default();
        o.seen = tick;
        if o.fti.is_none() {
            o.fti = h.fti;
        }
        if o.plan.is_none() {
            let fti = o.fti.unwrap_or((0, 0, 0));
            let params = if let (false, Some((l, e, b))) = (fdt, ent_params) {
                Some((
                    if l > 0 { l } else { fti.0 },
                    if e > 0 { e } else { fti.1 },
                    if b > 0 { b } else { fti.2 },
                ))
            } else if o.fti.is_some() {
                Some(fti)
            } else if fdt && h.close_object && sbn == 0 && esi == 0 {
                // one packet, no FTI
                Some((pay.len() as u64, pay.len() as u32, 1))
            } else {
                None
            };
            if let Some((l, e, b)) = params {
                self.set_params(&k, l, e, b);
            }
        }
        let Some(o) = self.pending.get_mut(&k) else {
            return true;
        };
        let key = sbn << 16 | esi;
        if o.syms.contains_key(&key) {
            self.stats.duplicates += 1;
            return true;
        }
        if o.plan.is_some() && !Self::valid_symbol(o, sbn, esi, pay.len()) {
            self.stats.bad += 1;
            return true;
        }
        if pay.len() > 65536 {
            self.stats.bad += 1;
            return true;
        }
        o.syms.insert(key, pay.to_vec());
        o.bytes += pay.len();
        self.pending_bytes += pay.len();
        if o.plan.is_some() {
            o.got += 1;
        }
        if self.pending_bytes > MAX_PENDING_BYTES {
            self.trim();
        }
        self.try_complete(&k);
        true
    }

    pub(super) fn file_info(&self, id: (u64, u64)) -> FluteFileInfo {
        let mut i = FluteFileInfo {
            tsi: id.0,
            toi: id.1,
            ..Default::default()
        };
        if let Some(e) = self.entries.get(&id) {
            let f = &e.f;
            i.location = f.location.clone();
            i.ty = f.ty.clone();
            i.length = f.transfer_length;
            i.known = true;
            i.e = f.e;
            i.b = f.b;
            i.unsupported_fec = e.unsupported;
        }
        if let Some(m) = self.md5s.get(&id) {
            i.md5 = *m;
        }
        if let Some(d) = self.data.get(&id) {
            i.complete = true;
            i.symbols_total = if i.e > 0 {
                (d.len() as u64).div_ceil(i.e as u64)
            } else {
                0
            };
            i.symbols_have = i.symbols_total;
            if i.length == 0 {
                i.length = d.len() as u64;
            }
        } else if self.done.get(&(id.0, id.1, 0)).is_some_and(|d| d.is_none()) {
            i.complete = true;
        } else if let Some(o) = self.pending.get(&(id.0, id.1, 0))
            && let Some((p, l, e, b)) = o.plan
        {
            i.symbols_have = o.got;
            i.symbols_total = p.t;
            i.length = l;
            i.e = e;
            i.b = b;
        }
        i
    }

    /// Every file this session knows of, by TOI.
    pub fn files(&self) -> Vec<FluteFileInfo> {
        let mut ids: Vec<(u64, u64)> = self.entries.keys().copied().collect();
        for k in self.pending.keys() {
            if k.1 != 0 && !self.entries.contains_key(&(k.0, k.1)) {
                ids.push((k.0, k.1));
            }
        }
        ids.sort();
        ids.dedup();
        ids.into_iter().map(|id| self.file_info(id)).collect()
    }

    /// The latest complete file of that Content-Location.
    pub fn file_data(&self, location: &str) -> Option<&[u8]> {
        let id = self.by_location.get(location)?;
        self.data.get(id).map(|v| v.as_slice())
    }
}
