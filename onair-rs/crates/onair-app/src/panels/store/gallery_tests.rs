// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tests of the Images window.

use super::gallery::GalleryPanel;
use super::gallery_io::Done;
use super::*;
use onair_core::ImageOut;
use onair_store::gallery::Keep;

fn panel(tag: &str) -> (GalleryPanel, PathBuf) {
    let dir = std::env::temp_dir().join(format!(
        "rustyairsdr-gallery-test-{tag}-{}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&dir);
    let sh: Sh = Rc::default();
    sh.borrow_mut().root = Some(dir.clone());
    (GalleryPanel::new(sh), dir)
}

fn picture(key: &str, w: u32, h: u32, v: u8) -> Arc<ImageOut> {
    Arc::new(ImageOut {
        key: key.into(),
        title: format!("Picture {key}"),
        width: w,
        height: h,
        rgba: vec![v; (w * h * 4) as usize],
        partial: false,
    })
}

/// Wait for the thread to finish one job that has an answer.
fn settle(p: &mut GalleryPanel) {
    let d = p.worker.wait().expect("the gallery thread answers");
    p.take(d);
}

#[test]
fn a_finished_picture_goes_to_the_folder() {
    let (mut p, dir) = panel("keep");
    let img = picture("sstv-1", 320, 256, 90);
    p.keep(&img, Keep::New, "sstv", 1_796_860_800_000);
    settle(&mut p);
    let it = p.index().items[0].clone();
    assert!(it.bytes > 0 && it.id.ends_with("-sstv"), "{it:?}");
    assert_eq!(
        (it.width, it.height, it.title.as_str()),
        (320, 256, "Picture sstv-1")
    );
    let images = dir.join("images");
    assert!(images.join(it.file()).is_file() && images.join(it.thumb_file()).is_file());

    // the same picture again keeps its id; another picture gets a new one
    p.keep(
        &picture("sstv-1", 320, 300, 91),
        Keep::Replace(it.id.clone()),
        "sstv",
        1_796_860_900_000,
    );
    settle(&mut p);
    assert_eq!((p.index().items.len(), p.index().items[0].height), (1, 300));
    p.keep(
        &picture("sstv-2", 64, 64, 5),
        Keep::New,
        "sstv",
        1_796_860_800_000,
    );
    settle(&mut p);
    assert_eq!(p.index().items.len(), 2);
    assert_ne!(p.index().items[0].id, it.id);

    // the thumbnail and the picture come back from the files
    let item = p.index().items[1].clone();
    p.worker.send(gallery_io::Job::Thumb {
        dir: images.clone(),
        item: item.clone(),
    });
    assert!(matches!(p.worker.wait(), Some(Done::Thumb(id, px)) if id == item.id && px.w == 160));
    p.worker.send(gallery_io::Job::View {
        dir: images.clone(),
        item: item.clone(),
        max_side: 100,
    });
    assert!(matches!(p.worker.wait(), Some(Done::View(_, px)) if px.w == 80 && px.h == 75));
    let _ = std::fs::remove_dir_all(dir);
}

#[test]
fn delete_waits_for_undo() {
    let (mut p, dir) = panel("undo");
    for (n, key) in ["a", "b"].iter().enumerate() {
        p.keep(
            &picture(key, 40, 40, 1),
            Keep::New,
            "fax",
            1_796_860_800_000 + n as i64 * 1000,
        );
        settle(&mut p);
    }
    let (newest, oldest) = (p.index().items[0].clone(), p.index().items[1].clone());
    let images = dir.join("images");
    p.delete(&newest.id);
    assert_eq!(p.index().items.len(), 1);
    assert!(
        images.join(newest.file()).is_file(),
        "the file stays while Undo is possible"
    );
    p.undo_delete();
    assert_eq!(p.index().items[0].id, newest.id);
    assert_eq!(p.selected.as_deref(), Some(newest.id.as_str()));

    p.delete(&oldest.id);
    p.finish_undo();
    // the delete has no answer; the next job with an answer comes after it
    p.keep(
        &picture("c", 40, 40, 2),
        Keep::New,
        "fax",
        1_796_860_900_000,
    );
    settle(&mut p);
    assert!(!images.join(oldest.file()).exists() && !images.join(oldest.thumb_file()).exists());
    assert_eq!(p.index().items.len(), 2);
    let _ = std::fs::remove_dir_all(dir);
}

#[test]
fn small_and_live_pictures_are_not_kept() {
    let (mut p, dir) = panel("skip");
    p.saved.collect = true;
    let small = picture("sstv-9", 8, 8, 1);
    let live = picture("constellation", 200, 200, 1);
    // seen two times, far enough apart for a stable picture
    for now in [0, 60_000] {
        p.check(&[small.clone(), live.clone()], "sstv", now);
    }
    assert!(p.index().items.is_empty());
    let good = picture("sstv-3", 200, 200, 1);
    for now in [0, 60_000] {
        p.check(std::slice::from_ref(&good), "sstv", now);
    }
    assert_eq!(p.index().items.len(), 1);
    settle(&mut p);
    let saved = p.save().unwrap();
    p.load("garbage");
    p.load(&saved);
    assert!(p.saved.collect);
    let _ = std::fs::remove_dir_all(dir);
}
