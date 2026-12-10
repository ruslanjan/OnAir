// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! `ham_guide`: a guide to the ham pages (the text of `hamGuideTab` of the
//! C++ app, changed where the Rust port works in a different way).

use super::operate::shortcuts_ui;
use super::*;

/// The sections of the guide: (title, text). The first is open.
pub(super) const GUIDE: &[(&str, &str)] = &[
    (
        "Getting started",
        "1. Station setup (Setup in the header): callsign, grid, licence class and where the transmissions go.\n\
         2. Receive: choose the radio source in the toolbar and start the receiver, then a mode and a band in the header. \
         The decodes appear on the Operate page after the first slot.\n\
         3. Answer a CQ: double click it, press Call on the picked station, or Answer best CQ (F7). Calling CQ yourself: CQ or F6.\n\
         4. Arm TX. Nothing is sent before that. Auto-seq answers the replies (report, R-report, RR73, 73) and logs the QSO.",
    ),
    (
        "Safety",
        "Every transmission needs Arm TX (never saved, cleared by Halt and by the watchdog). The transmissions go to the dummy \
         load by default; an IQ file and a radio are the other outputs. A radio transmits only with the radio output on, a \
         licence class, a valid callsign, and a signal (dial + audio frequency + bandwidth) inside a band of that class; the \
         TX path adds the time limit and the CW identification. Halt TX (Esc) stops at once. The watchdog halts after 6 \
         minutes without an operator action; a call is given up after 4 transmissions without an answer. The bands of the \
         licence classes are examples: your national rules and your licence are yours to follow.",
    ),
    (
        "The decode list",
        "Colours: red, a message to you; green, a CQ; grey, a station already worked on this band and mode. The Info column \
         says why a station is of interest: NEW DXCC, new band, new grid, B4 (worked before on this band), DUPE in contest \
         mode. Click picks a station, double click calls it.",
    ),
    (
        "Auto-sequence and the timeline",
        "The steps Tx1 (grid) .. Tx5 (73), or CQ, are shown above the messages with the current one lit, and the message of \
         the next slot. TX slot even or odd is the parity you transmit in; calling a station takes the other one by itself. \
         Hold keeps your TX audio frequency when you call someone. The timeline shows the last and next slots: blue received, \
         red sent, orange not sent, outlined your next transmissions. Tx1 .. Tx6 (Ctrl+1 .. Ctrl+6) sends one of the six \
         messages in the next slot instead of the automatic one; a free text is cut to 13 characters.",
    ),
    (
        "Logbook",
        "Every finished QSO goes into the logbook of the Log page. Open or make a log file there, or the QSOs are lost when the \
         app closes. Search by any word, or field:value (band:20m mode:FT8). Import reads the ADIF of any program and skips \
         dupes; export writes the QSOs shown. Export Cabrillo writes the whole log. Import QSL confirmations reads a LoTW, \
         eQSL or card list ADIF file and marks the QSOs confirmed. LoTW: export and sign the file with TQSL.",
    ),
    (
        "Country file",
        "The callsign lookup uses a built-in table written from the public prefix allocations. For all entities, load a \
         cty.dat file you have (Log page > Country file); this program never downloads it.",
    ),
    (
        "Contest mode",
        "Contest page: choose the contest and your exchange; every logged QSO gets the contest id, the sent exchange and the \
         serial number. The dupe sheet lists the calls per band, the decode list marks dupes, the claimed score counts the \
         multipliers, and Export Cabrillo writes the log for the contest robot.",
    ),
    (
        "Spots and Cluster",
        "Spots lists every station heard in the last hour by your own decoders; nothing is fetched from the network. Pick puts \
         the station in the QSO box of the Operate page. Cluster is the DX cluster connection: it is off until you connect.",
    ),
    (
        "Activations (POTA, SOTA, WWFF, IOTA)",
        "Activate page: your reference goes into every QSO logged while the activation runs, with the count against the \
         minimum of the program and the POTA file / SOTA CSV for you to upload.",
    ),
    (
        "Contests on FT8 / FT4",
        "Operate: choose ARRL Field Day or RTTY Roundup and your exchange. The sequence sends the exchange instead of grid and \
         report, and the log keeps it for the Cabrillo export.",
    ),
    (
        "Macros",
        "The Messages box keeps your own texts. {MYCALL} {MYGRID} {CALL} {GRID} {RST} {SNR} {SERIAL} {EXCH} {NAME} {QTH} are \
         filled in. Send next sends one in the next slot (FT8 free text: 13 characters).",
    ),
];

#[derive(Default)]
pub(super) struct GuidePanel;

impl Panel for GuidePanel {
    fn id(&self) -> &'static str {
        "ham_guide"
    }
    fn title(&self) -> &str {
        "Ham guide"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Ham
    }
    fn ui(&mut self, ui: &mut Ui, _cx: &mut PanelCtx<'_>) {
        for (i, (title, body)) in GUIDE.iter().enumerate() {
            egui::CollapsingHeader::new(*title)
                .id_salt(("ham_guide", i))
                .default_open(i == 0)
                .show(ui, |ui| {
                    ui.label(*body);
                });
        }
        egui::CollapsingHeader::new("Keyboard shortcuts")
            .id_salt("ham_guide_keys")
            .default_open(true)
            .show(ui, shortcuts_ui);
    }
}
