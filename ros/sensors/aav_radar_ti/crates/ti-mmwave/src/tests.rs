//! The Python's test cases (test_ti_read.py), and the rules ported from TI.py.

use super::*;

fn header(num_points: u32, num_tlvs: u32) -> Vec<u8> {
    let mut f = MAGIC.to_vec();
    f.extend([0u8; 20]);
    for w in [num_points, num_tlvs, 0] {
        f.extend(w.to_le_bytes());
    }
    f
}

fn words(f: &mut Vec<u8>, ws: &[u32]) {
    ws.iter().for_each(|w| f.extend(w.to_le_bytes()));
}

fn floats(f: &mut Vec<u8>, vs: &[f32]) {
    vs.iter().for_each(|v| f.extend(v.to_le_bytes()));
}

/// One out-of-box point (TI's x, y, z, velocity) and its SNR.
fn one_point_frame() -> Vec<u8> {
    let mut f = header(1, 3);
    words(&mut f, &[1, 16]);
    floats(&mut f, &[1.0, 5.0, 0.5, -2.0]);
    words(&mut f, &[7, 4]);
    f.extend(120u16.to_le_bytes());
    f.extend(0u16.to_le_bytes());
    f
}

#[test]
fn a_short_frame_is_an_error_and_splitting_goes_on() {
    // test_a_short_frame_is_skipped_and_reading_goes_on: two frames too short for their
    // header, each between two magic words.
    let mut s = FrameSplitter::default();
    for chunk in [
        [MAGIC.as_slice(), &[0; 4], &MAGIC].concat(),
        [MAGIC.as_slice(), &[0; 2], &MAGIC].concat(),
    ] {
        s.push(&chunk, ());
    }
    let first = s
        .next_frame()
        .map(|(f, ())| parse_frame(&f, Mode::OutOfBox, None));
    assert_eq!(first, Some(Err(Error::Short)));
    let second = s
        .next_frame()
        .map(|(f, ())| parse_frame(&f, Mode::OutOfBox, None));
    assert_eq!(second, Some(Err(Error::Short)));
}

#[test]
fn a_broken_heat_map_keeps_the_frames_points() {
    // test_a_broken_heat_map_keeps_the_frames_points: one point, its SNR, then a heat
    // map (TLV 5) cut short. Published as x forward, y left: (5, -1, 0.5, 12, -2).
    let mut f = one_point_frame();
    words(&mut f, &[5, 0]);
    f.extend([0, 0]);
    let frame = parse_frame(&f, Mode::OutOfBox, None);
    let points = frame.map(|f| f.points);
    let expected = Point {
        x: 5.0,
        y: -1.0,
        z: 0.5,
        intensity: 12.0,
        velocity: -2.0,
    };
    assert_eq!(points, Ok(vec![expected]));
}

#[test]
fn the_point_count_must_match_the_tlv() {
    let mut f = header(2, 2);
    words(&mut f, &[1, 16]);
    assert!(matches!(
        parse_frame(&f, Mode::OutOfBox, None),
        Err(Error::PointCount { header: 2, .. })
    ));
}

#[test]
fn the_snr_tlv_must_come_next() {
    let mut f = header(1, 2);
    words(&mut f, &[1, 16]);
    floats(&mut f, &[1.0, 5.0, 0.5, -2.0]);
    words(&mut f, &[6, 4]);
    f.extend([0; 4]);
    let err = parse_frame(&f, Mode::OutOfBox, None);
    assert_eq!(
        err,
        Err(Error::Tlv {
            expected: 7,
            found: 6
        })
    );
}

#[test]
fn an_empty_frame_is_an_empty_cloud() {
    let f = header(0, 0);
    let frame = parse_frame(&f, Mode::OutOfBox, None);
    assert_eq!(frame.map(|f| f.points.len()), Ok(0));
}

#[test]
fn the_roi_keeps_points_in_the_published_axes() {
    // The Python compared TI's y with the x bounds and -x with the y bounds: the same
    // as the published x and y.
    let f = one_point_frame();
    let keep = Roi::parse("4_6;-2_0;0_1").ok().flatten();
    let drop = Roi::parse("4_6;0_2;0_1").ok().flatten();
    let n =
        |roi: Option<Roi>| parse_frame(&f, Mode::OutOfBox, roi.as_ref()).map(|f| f.points.len());
    assert_eq!(n(keep), Ok(1));
    assert_eq!(n(drop), Ok(0));
}

#[test]
fn roi_text() {
    assert_eq!(Roi::parse(""), Ok(None));
    let roi = Roi::parse("0_5; -1_1 ;-0.5_2");
    assert_eq!(
        roi,
        Ok(Some(Roi {
            x: (0.0, 5.0),
            y: (-1.0, 1.0),
            z: (-0.5, 2.0)
        }))
    );
    assert!(Roi::parse("0_5;1_2").is_err());
    assert!(Roi::parse("0_5;1_x;0_1").is_err());
}

#[test]
fn tracking_points_and_targets() {
    // Two compressed points and two targets, 112 bytes each.
    let mut f = header(2, 2);
    words(&mut f, &[1020, 20 + 2 * 8]);
    let units: [f32; 5] = [0.1, 0.1, 0.5, 0.01, 2.0]; // elevation, azimuth, vel, range, snr
    floats(&mut f, &units);
    // Point 1: straight ahead, 3 m. Point 2: elevation -1, azimuth +2 (as i8), vel -2.
    f.extend([0u8, 0]);
    for w in [4u16, 300, 50] {
        f.extend(w.to_le_bytes());
    }
    f.extend([255u8, 2]);
    for w in [(-2i16) as u16, 200, 10] {
        f.extend(w.to_le_bytes());
    }
    words(&mut f, &[1010, 224]);
    for t in 0..2u8 {
        words(&mut f, &[u32::from(t)]);
        let state: Vec<f32> = (0..9).map(|k| f32::from(t) * 10.0 + k as f32).collect();
        floats(&mut f, &state);
        f.extend([0u8; 112 - 4 - 36]);
    }
    let frame = parse_frame(&f, Mode::Tracking, None);
    let Ok(frame) = frame else {
        panic!("{frame:?}");
    };
    let p = frame.points[0];
    assert!((p.y - 3.0).abs() < 1e-6 && p.x.abs() < 1e-9 && p.z.abs() < 1e-9);
    assert!((p.intensity - 10.0).abs() < 1e-6 && (p.velocity - 2.0).abs() < 1e-6);
    let q = frame.points[1];
    let el = -f64::from(0.1f32);
    let az = 2.0 * f64::from(0.1f32);
    let d = 200.0 * f64::from(0.01f32);
    assert!((q.x - d * el.cos() * az.sin()).abs() < 1e-9);
    assert!((q.z - d * el.sin()).abs() < 1e-9);
    assert!((q.velocity + 2.0 * 0.5).abs() < 1e-6);
    assert_eq!(frame.targets.len(), 2);
    assert_eq!(frame.targets[1][0], 10.0);
    assert_eq!(frame.targets[1][8], 18.0);
}

#[test]
fn tracking_without_targets_keeps_the_points() {
    let mut f = header(0, 1);
    words(&mut f, &[1020, 20]);
    floats(&mut f, &[0.1; 5]);
    let frame = parse_frame(&f, Mode::Tracking, None);
    assert_eq!(frame.map(|f| (f.points.len(), f.targets.len())), Ok((0, 0)));
}

#[test]
fn the_splitter_keeps_the_next_frame() {
    let mut s = FrameSplitter::default();
    let frame = one_point_frame();
    s.push(
        &[b"noise".as_slice(), &frame, &frame, &frame[..10]].concat(),
        1,
    );
    assert_eq!(s.next_frame(), Some((frame.clone(), 1)));
    assert_eq!(s.next_frame(), Some((frame.clone(), 1)));
    assert_eq!(s.next_frame(), None);
    // Its first bytes came with the first push.
    s.push(&frame[10..], 2);
    s.push(&MAGIC, 3);
    assert_eq!(s.next_frame(), Some((frame, 1)));
}

/// `one_point_frame`, its header's length filled in and padded as TI's are.
fn with_length() -> Vec<u8> {
    let mut f = one_point_frame();
    f.resize(f.len().next_multiple_of(32), 0);
    let length = u32::try_from(f.len()).expect("short").to_le_bytes();
    f[12..16].copy_from_slice(&length);
    f
}

#[test]
fn a_frame_goes_out_when_its_last_byte_is_in() {
    // Audit 23 Dec: it waited for the next frame's magic word, 100 ms on.
    let mut s = FrameSplitter::default();
    let frame = with_length();
    let (head, tail) = frame.split_at(20);
    s.push(head, 10);
    assert_eq!(s.next_frame(), None);
    s.push(&tail[..tail.len() - 1], 20);
    assert_eq!(s.next_frame(), None);
    s.push(&tail[tail.len() - 1..], 30);
    assert_eq!(s.next_frame(), Some((frame.clone(), 10)));
    // The next one's time is its own.
    s.push(&frame, 40);
    assert_eq!(s.next_frame(), Some((frame, 40)));
    assert_eq!(s.next_frame(), None);
}

#[test]
fn a_frame_that_lost_bytes_doesnt_take_the_next_one_with_it() {
    let mut s = FrameSplitter::default();
    let frame = with_length();
    s.push(&frame[..frame.len() - 9], 1);
    s.push(&frame, 2);
    assert_eq!(s.next_frame(), Some((frame[..frame.len() - 9].to_vec(), 1)));
    assert_eq!(s.next_frame(), Some((frame, 2)));
}

#[test]
fn a_length_that_cant_be_one_falls_back_to_the_magic_words() {
    let mut s = FrameSplitter::default();
    let mut frame = with_length();
    frame[12..16].copy_from_slice(&u32::MAX.to_le_bytes());
    s.push(&frame, 1);
    assert_eq!(s.next_frame(), None);
    s.push(&MAGIC, 2);
    assert_eq!(s.next_frame(), Some((frame, 1)));
}

#[test]
fn the_cfg_gives_its_lines_mode_and_period() {
    let text =
        "% a comment\nsensorStop\r\nprofileCfg 0 60 7\n\nframeCfg 0 2 27 0 100 1 0\nsensorStart\n";
    let cfg = RadarCfg::parse("/x/base.cfg", text);
    let Ok(cfg) = cfg else {
        panic!("{cfg:?}");
    };
    assert_eq!(
        cfg.lines,
        [
            "sensorStop",
            "profileCfg 0 60 7",
            "",
            "frameCfg 0 2 27 0 100 1 0",
            "sensorStart"
        ]
    );
    assert_eq!(cfg.mode, Mode::OutOfBox);
    assert_eq!(cfg.ms_per_frame, 100.0);
    assert_eq!(
        RadarCfg::parse("a.cfg", "frameCfg 0 2 27 0 100\n"),
        Err(Error::CfgMissing("profileCfg"))
    );
}

#[test]
fn the_installed_cfgs_all_parse() {
    let dir = concat!(env!("CARGO_MANIFEST_DIR"), "/../../cfg");
    let mut n = 0;
    for entry in std::fs::read_dir(dir).into_iter().flatten().flatten() {
        let path = entry.path();
        if path.extension().is_some_and(|e| e == "cfg") {
            let text = std::fs::read_to_string(&path).unwrap_or_default();
            let name = path.to_string_lossy();
            assert!(RadarCfg::parse(&name, &text).is_ok(), "{name}");
            n += 1;
        }
    }
    assert!(n >= 10, "found {n} cfgs");
}

#[test]
fn mode_from_the_path_as_the_python() {
    assert_eq!(
        Mode::from_path("cfg/3d_tracking_indoor.cfg"),
        Mode::Tracking
    );
    assert_eq!(
        Mode::from_path("cfg/AOP_6m_tracking_default.cfg"),
        Mode::Tracking
    );
    assert_eq!(Mode::from_path("cfg/base.cfg"), Mode::OutOfBox);
    // A '.' in a folder cuts the path short, as before.
    assert_eq!(Mode::from_path("/a.b/3d_tracking.cfg"), Mode::OutOfBox);
}

#[test]
fn cloud_bytes_are_little_endian_f32() {
    let p = Point {
        x: 1.0,
        y: 2.0,
        z: 3.0,
        intensity: 4.0,
        velocity: 5.0,
    };
    let bytes = points_bytes(&[p]);
    assert_eq!(bytes.len(), 20);
    assert_eq!(bytes[16..20], 5.0f32.to_le_bytes());
    assert_eq!(targets_bytes(&[[1.0; 9]]).len(), 36);
}

#[test]
fn mock_points_as_the_python() {
    // The Python's static clusters: 36 points; the first at (2.2 + 0.15 * 0.55, 1.2).
    let points = mock_points(MockMode::Static, 0.0);
    assert_eq!(points.len(), 36);
    assert!((points[0].x - (2.2 + 0.15 * 0.55)).abs() < 1e-12);
    assert!((points[0].y - 1.2).abs() < 1e-12);
    assert_eq!(points[3].intensity, 1.6);
    let moving = mock_points(MockMode::from_name("moving"), 1.0);
    assert!((moving[0].x - (2.0 + 0.6 * 0.6f64.sin() + 0.14 * 0.55)).abs() < 1e-12);
    assert_eq!(moving[0].velocity, 0.8);
}
