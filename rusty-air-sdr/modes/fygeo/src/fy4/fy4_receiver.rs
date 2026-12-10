// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// FengYun-4 LRIT (FY-4A: DVB-S2 QPSK 2/5 at 90 ksym/s; FY-4B: QPSK 8/9 at 120 ksym/s) and FY-4A
// HRIT-II/III (QPSK 5/6 at 1 Msym/s): port of the FY-4 parts of core/src/fygeo (fygeo_proto.cpp,
// fygeo_rx.cpp, fygeo_gen.cpp; the layouts follow SatDump, GPL-3.0, see THIRD_PARTY.md).

use super::*;

impl Fy4Receiver {
    pub fn new(link: Link) -> Self {
        let mut asmb = Assembler::new(ZONE, crate::xrit::proto::Dialect::Goes);
        asmb.set_raw(true, false);
        let rate = link.rate();
        let mut r = Fy4Receiver {
            link,
            rate,
            sym_override: None,
            dem: Demod::new(rate),
            chain: Chain {
                ts: TsCadus::default(),
                asmb,
                cadus: Vec::new(),
            },
            products: VecDeque::new(),
            next_id: 1,
            image_segments: 0,
            images_done: 0,
            encrypted: 0,
            header_errors: 0,
            n_in: 0,
            next_pub: 0,
            pending: Vec::new(),
            texts: Vec::new(),
        };
        r.setup_demod();
        r
    }

    pub(super) fn setup_demod(&mut self) {
        self.dem = Demod::new(self.rate);
        self.dem.set_standard(Standard::DvbS2);
        self.dem
            .set_symbol_rate(Some(self.sym_override.unwrap_or(self.link.symbol_rate())));
        self.dem.set_roll_off(Some(0.25));
    }

    pub fn products(&self) -> impl Iterator<Item = &Product> {
        self.products.iter()
    }

    pub(super) fn add_product(&mut self, mut p: Product) -> u64 {
        p.id = self.next_id;
        self.next_id += 1;
        let id = p.id;
        self.products.push_front(p);
        self.products.truncate(MAX_PRODUCTS);
        let mut total = 0;
        let mut cut = self.products.len();
        for (i, q) in self.products.iter().enumerate() {
            total += q.pix.len();
            if total > PIXEL_BUDGET && i > 0 {
                cut = i;
                break;
            }
        }
        self.products.truncate(cut);
        id
    }

    pub(super) fn files(&mut self) {
        for f in std::mem::take(&mut self.chain.asmb.raw_files) {
            self.file(&f.file, f.vcid, f.apid, f.errors);
        }
    }

    pub(super) fn file(&mut self, f: &[u8], vcid: usize, apid: u16, errors: bool) {
        let Some(h) = parse_headers(f) else {
            self.header_errors += 1;
            return;
        };
        let hl = h.header_length as usize;
        let len = (f.len() - hl).min(h.data_bits.div_ceil(8).min(usize::MAX as u64) as usize);
        let body = &f[hl..hl + len];
        let fname = parse_name(&h.annotation);
        let blank = |name: String, kind: &'static str| Product {
            id: 0,
            name,
            kind,
            vcid,
            apid,
            w: 0,
            h: 0,
            pix: Vec::new(),
            row_done: Vec::new(),
            rows_done: 0,
            segs_done: 1,
            segs_total: 1,
            data: body.to_vec(),
            text: String::new(),
            note: String::new(),
            bytes: f.len() as u64,
            complete: true,
            errors,
            dirty: true,
            group: String::new(),
        };
        if h.has_key && h.key != 0 {
            self.encrypted += 1;
            let mut p = blank(
                if h.annotation.is_empty() {
                    "encrypted file".into()
                } else {
                    h.annotation.clone()
                },
                "Encrypted",
            );
            p.errors = true;
            p.note = format!(
                "Encrypted file (key {}): kept as it came, it can not be decoded here.",
                h.key
            );
            let id = self.add_product(p);
            self.report(id);
            return;
        }
        if h.file_type == 0 && h.has_image {
            self.image_segment(&h, fname.as_ref(), body, vcid, apid, f.len(), errors);
            return;
        }
        let pr = printable(body);
        let mut p = blank(
            if h.annotation.is_empty() {
                "file".into()
            } else {
                h.annotation.clone()
            },
            if pr { "Text" } else { "Other" },
        );
        if pr {
            p.text = String::from_utf8_lossy(body).into_owned();
        }
        let id = self.add_product(p);
        self.report(id);
    }

    pub(super) fn seg_line0(h: &Fy4Headers, seg_h: i32, total_h: i32) -> i32 {
        if h.seg_line > 0 && h.seg_line + seg_h <= total_h + 1 {
            h.seg_line
        } else if h.seg_pos >= 1 {
            (h.seg_pos - 1) * seg_h
        } else {
            ((h.seg_no - 1) * seg_h).max(0)
        }
    }

    #[allow(clippy::too_many_arguments)]
    pub(super) fn image_segment(
        &mut self,
        h: &Fy4Headers,
        fname: Option<&Fy4Name>,
        body: &[u8],
        vcid: usize,
        apid: u16,
        bytes: usize,
        errors: bool,
    ) {
        self.image_segments += 1;
        let mut im = crate::j2k::decode(body);
        if im.is_none()
            && crate::j2k::find_codestream(body).is_none()
            && h.bpp == 8
            && h.columns > 0
            && h.lines > 0
            && body.len() >= (h.columns * h.lines) as usize
        {
            let n = (h.columns * h.lines) as usize;
            im = Some(crate::j2k::Picture {
                width: h.columns as usize,
                height: h.lines as usize,
                precision: 8,
                pix: body[..n].iter().map(|&v| v as u16).collect(),
            });
        }
        let segs = h.total_seg.max(1);
        let group = format!(
            "{}#{}#{}",
            fname.map_or(format!("{}/{}", h.sat_name, h.inst_name), |f| f
                .group
                .clone()),
            h.channel,
            segs
        );
        let (seg_w, seg_h) = match &im {
            Some(p) => (p.width as i32, p.height as i32),
            None => (h.columns, h.lines),
        };
        // the picture this segment belongs to (a segment that is already in starts the next picture)
        let existing = self.products.iter().position(|p| {
            p.group == group && !p.complete && p.w as i32 == seg_w && {
                let y0 = Self::seg_line0(h, seg_h, p.h as i32);
                !(y0 >= 0 && (y0 as usize) < p.h && p.row_done[y0 as usize])
            }
        });
        let idx = match existing {
            Some(i) => i,
            None => {
                let t = fname.map(|f| f.start_sec).or_else(|| header_time(h));
                let region = fname.and_then(|f| region_name(&f.region));
                let name = format!(
                    "{} {} C{:02}{}{}",
                    if h.sat_name.is_empty() {
                        "FY-4"
                    } else {
                        &h.sat_name
                    },
                    if h.inst_name.is_empty() {
                        "AGRI"
                    } else {
                        &h.inst_name
                    },
                    h.channel,
                    region.map_or(String::new(), |r| format!(" {r}")),
                    t.map_or(String::new(), |t| format!(" {}", utc_text(t)))
                );
                let kind = match fname.map(|f| f.region.as_str()) {
                    Some("DISK") => "Full disk",
                    Some("REGC") | Some("REGE") => "Region",
                    _ => "Image",
                };
                let (w, hh) = (
                    seg_w.max(0) as usize,
                    (seg_h.max(0) as usize) * segs as usize,
                );
                let ok = w > 0 && hh > 0 && w * hh <= 64_000_000;
                let p = Product {
                    id: 0,
                    name,
                    kind,
                    vcid,
                    apid,
                    w: if ok { w } else { 0 },
                    h: if ok { hh } else { 0 },
                    pix: if ok { vec![0; w * hh] } else { Vec::new() },
                    row_done: if ok { vec![false; hh] } else { Vec::new() },
                    rows_done: 0,
                    segs_done: 0,
                    segs_total: segs,
                    data: Vec::new(),
                    text: String::new(),
                    note: String::new(),
                    bytes: 0,
                    complete: false,
                    errors: false,
                    dirty: true,
                    group: group.clone(),
                };
                self.add_product(p);
                0
            }
        };
        let p = &mut self.products[idx];
        p.bytes += bytes as u64;
        p.segs_done += 1;
        p.errors |= errors;
        p.dirty = true;
        match &im {
            None => {
                p.errors = true;
                p.note = format!("a picture segment could not be decoded ({})", h.annotation);
            }
            Some(im) if p.w > 0 => {
                let y0 = Self::seg_line0(h, seg_h, p.h as i32).max(0) as usize;
                let shift = im.precision.saturating_sub(8);
                for r in 0..im.height {
                    let y = y0 + r;
                    if y >= p.h {
                        break;
                    }
                    for x in 0..p.w.min(im.width) {
                        p.pix[y * p.w + x] = (im.pix[r * im.width + x] >> shift).min(255) as u8;
                    }
                    if !p.row_done[y] {
                        p.row_done[y] = true;
                        p.rows_done += 1;
                    }
                }
            }
            Some(_) => {}
        }
        if p.segs_done >= p.segs_total {
            p.complete = true;
            self.images_done += 1;
            let id = p.id;
            self.report(id);
        }
    }

    pub(super) fn report(&mut self, id: u64) {
        let Some(p) = self.products.iter().find(|p| p.id == id) else {
            return;
        };
        let mut d = Decode::new(self.link.id(), format!("{}: {}", p.kind, p.name))
            .field("link", self.link.name())
            .field("kind", p.kind)
            .field("name", &p.name)
            .field("vcid", p.vcid)
            .field("apid", p.apid)
            .field("bytes", p.bytes)
            .field("errors", p.errors);
        if p.w > 0 {
            d = d
                .field("size", format!("{} x {}", p.w, p.h))
                .field("segments", p.segs_done);
        }
        if !p.note.is_empty() {
            d = d.field("note", &p.note);
        }
        if !p.text.is_empty() {
            let t: String = p.text.chars().take(300).collect();
            d = d.field("text", t.trim());
            self.texts.push(TextOut {
                channel: self.link.id().0.into(),
                text: format!("--- {}\n{}\n", p.name, p.text.trim_end()),
            });
        }
        self.pending.push(d);
    }

    pub(super) fn publish(&mut self, out: &mut RxOutput, all: bool) {
        out.decodes.append(&mut self.pending);
        out.text.append(&mut self.texts);
        let id = self.link.id();
        for p in self.products.iter_mut() {
            if p.w == 0 || !(p.dirty || all) {
                continue;
            }
            p.dirty = false;
            let step = p.w.max(p.h).div_ceil(MAX_SIDE).max(1);
            let (w, h) = (p.w.div_ceil(step), p.h.div_ceil(step));
            let mut rgba = Vec::with_capacity(w * h * 4);
            for y in 0..h {
                for x in 0..w {
                    let v = p.pix[y * step * p.w + x * step];
                    rgba.extend_from_slice(&[v, v, v, 255]);
                }
            }
            out.images.push(ImageOut {
                key: format!("{}_{}", id.0, p.id),
                title: format!("{}: {}", p.kind, p.name),
                width: w as u32,
                height: h as u32,
                rgba,
                partial: !p.complete,
            });
        }
        let st = self.dem.status();
        let mut rows = vec![
            vec!["link".into(), self.link.name().into()],
            vec!["state".into(), st.state.into()],
            vec!["MODCOD".into(), st.modcod.clone()],
            vec![
                "symbol rate".into(),
                format!("{:.1} ksym/s", st.symbol_rate / 1e3),
            ],
            vec![
                "LDPC frames".into(),
                format!("{} ok, {} bad", st.frames_ok, st.frames_bad),
            ],
            vec![
                "TS packets".into(),
                format!(
                    "{} ({} errors)",
                    self.chain.ts.packets, self.chain.ts.ts_errors
                ),
            ],
            vec!["CADUs".into(), self.chain.ts.cadus.to_string()],
            vec![
                "VCDUs".into(),
                format!(
                    "{} ({} fill, {} gaps)",
                    self.chain.asmb.vcdus, self.chain.asmb.fill_vcdus, self.chain.asmb.vcdu_gaps
                ),
            ],
            vec![
                "files".into(),
                format!(
                    "{} ({} with errors, {} encrypted)",
                    self.chain.asmb.files_done, self.chain.asmb.file_errors, self.encrypted
                ),
            ],
            vec![
                "picture segments".into(),
                format!(
                    "{} ({} pictures done)",
                    self.image_segments, self.images_done
                ),
            ],
        ];
        let pids: Vec<String> = self
            .chain
            .ts
            .pid_list()
            .iter()
            .take(6)
            .map(|(p, n)| format!("{p}: {n}"))
            .collect();
        rows.push(vec!["PIDs".into(), pids.join(", ")]);
        out.tables.push(TableOut {
            key: format!("{}_link", id.0),
            title: format!("{} link", self.link.name()),
            columns: vec!["item".into(), "value".into()],
            rows,
        });
    }

    pub(super) fn hint(&self) -> &'static str {
        let st = self.dem.status();
        if self.rate < 1.4 * self.link.symbol_rate() {
            return "the sample rate is too low for this link";
        }
        if st.state == "searching" {
            return "no carrier yet: point a dish (about 1 m or more) at the satellite, check the LNA / filter power and the 1.7 GHz band";
        }
        if st.frames_ok == 0 {
            return "carrier found but no DVB-S2 frames: wrong symbol rate for this link, or the signal is too weak";
        }
        if self.chain.ts.cadus == 0 {
            return "DVB-S2 frames decode, but no LRIT / HRIT data units are in the transport stream";
        }
        if self.products.is_empty() {
            return "data units arrive; waiting for the first complete file";
        }
        ""
    }

    pub fn flush(&mut self, out: &mut RxOutput) {
        self.dem.flush(&mut self.chain);
        self.files();
        self.publish(out, true);
    }
}
