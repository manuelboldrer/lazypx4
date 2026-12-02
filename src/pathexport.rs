//! Flown-path export ([p] on the mission map, [p] in the fleet view): one
//! satellite image (Esri World Imagery, as [`crate::satellite`]) framing
//! every vehicle's recorded GPS track, annotated with the paths (one colour
//! per vehicle), start / end / home markers, the loaded KML / .plan overlay,
//! a legend with per-vehicle stats and a scale bar. Written next to it:
//!
//! - `<base>.png`      the annotated image
//! - `<base>_raw.png`  the unannotated image (the KML's ground overlay)
//! - `<base>.kml`      one folder per vehicle: the track (absolute AMSL
//!   altitude, split at gaps), start / end / home placemarks and an info
//!   balloon; the overlay's waypoints and fence; the image as a ground
//!   overlay (hidden by default)
//! - `<base>.json`     the same info plus pixel positions
//!
//! Blocking (network) - run it on a thread.

use std::fmt::Write as _;
use std::path::Path;

use image::{Rgb, RgbImage};

use crate::config::*;
use crate::geo;
use crate::satellite::{self, SatImage, line, ring, text_scaled, web_mercator};
use crate::state::TrackPoint;

/// One vehicle's path to export.
pub struct PathTrack {
    /// "UAV 1", shown in the legend and the KML.
    pub label: String,
    pub points: Vec<TrackPoint>,
    pub home: Option<(f64, f64)>,
    /// Path colour ([`color`] of the vehicle's slot, as the fleet map).
    pub color: [u8; 3],
}

pub struct Exported {
    pub png: String,
    pub kml: String,
    pub image: SatImage,
}

/// Distinct on satellite imagery and from the overlay's magenta waypoints /
/// yellow fence.
const PALETTE: &[[u8; 3]] = &[
    [0, 200, 255],
    [255, 140, 0],
    [60, 230, 60],
    [255, 80, 80],
    [180, 130, 255],
    [255, 255, 255],
    [0, 255, 190],
    [255, 200, 130],
];

pub fn color(i: usize) -> [u8; 3] {
    PALETTE[i % PALETTE.len()]
}

/// Track split wherever samples are more than PATH_TRACK_GAP_S apart.
fn segments(points: &[TrackPoint]) -> Vec<&[TrackPoint]> {
    let mut out = Vec::new();
    let mut start = 0;
    for i in 1..points.len() {
        if points[i].t - points[i - 1].t > PATH_TRACK_GAP_S {
            out.push(&points[start..i]);
            start = i;
        }
    }
    if start < points.len() {
        out.push(&points[start..]);
    }
    out
}

struct Stats {
    length_m: f64,
    duration_s: f64,
    alt_min: f64,
    alt_max: f64,
    segments: usize,
}

fn stats(points: &[TrackPoint]) -> Stats {
    let segs = segments(points);
    let length_m = segs
        .iter()
        .flat_map(|s| s.windows(2))
        .map(|w| geo::distance_m(w[0].lat, w[0].lon, w[1].lat, w[1].lon))
        .sum();
    let duration_s = match (points.first(), points.last()) {
        (Some(a), Some(b)) => b.t - a.t,
        _ => 0.0,
    };
    let alt_min = points.iter().map(|p| p.alt).fold(f64::INFINITY, f64::min);
    let alt_max = points.iter().map(|p| p.alt).fold(f64::NEG_INFINITY, f64::max);
    Stats { length_m, duration_s, alt_min, alt_max, segments: segs.len() }
}

fn fmt_len(m: f64) -> String {
    if m >= 1000.0 { format!("{:.2} km", m / 1000.0) } else { format!("{m:.0} m") }
}

fn fmt_dur(s: f64) -> String {
    let s = s.max(0.0) as u64;
    if s >= 3600 { format!("{}:{:02}:{:02}", s / 3600, s / 60 % 60, s % 60) } else { format!("{}:{:02}", s / 60, s % 60) }
}

fn utc(t: f64) -> String {
    chrono::DateTime::from_timestamp(t as i64, ((t.fract()) * 1e9) as u32)
        .map(|d| d.to_rfc3339_opts(chrono::SecondsFormat::Secs, true))
        .unwrap_or_default()
}

fn local_hms(t: f64) -> String {
    chrono::DateTime::from_timestamp(t as i64, 0)
        .map(|d| d.with_timezone(&chrono::Local).format("%H:%M:%S").to_string())
        .unwrap_or_default()
}

fn inverse_mercator(x: f64, y: f64) -> (f64, f64) {
    let r = geo::EARTH_RADIUS_M;
    ((2.0 * (y / r).exp().atan() - std::f64::consts::FRAC_PI_2).to_degrees(), (x / r).to_degrees())
}

fn xml(s: &str) -> String {
    s.replace('&', "&amp;").replace('<', "&lt;").replace('>', "&gt;").replace('"', "&quot;")
}

/// KML colour: aabbggrr.
fn kml_color([r, g, b]: [u8; 3]) -> String {
    format!("ff{b:02x}{g:02x}{r:02x}")
}

pub fn export(tracks: &[PathTrack], overlay: Option<&geo::Kml>, map_dir: &str, prefix: &str) -> Result<Exported, String> {
    let tracks: Vec<&PathTrack> = tracks.iter().filter(|t| !t.points.is_empty()).collect();
    if tracks.is_empty() {
        return Err("no recorded GPS path yet".into());
    }
    std::fs::create_dir_all(map_dir).map_err(|e| e.to_string())?;

    // Frame the paths and homes; then the overlay where it's near them.
    let mut pts: Vec<(f64, f64)> = tracks
        .iter()
        .flat_map(|t| t.points.iter().map(|p| web_mercator(p.lat, p.lon)).chain(t.home.map(|h| web_mercator(h.0, h.1))))
        .collect();
    let ([x0, y0, x1, y1], _) = satellite::frame(&pts);
    let (cx, cy) = ((x0 + x1) / 2.0, (y0 + y1) / 2.0);
    let near = |p: &(f64, f64)| (p.0 - cx).hypot(p.1 - cy) <= MAP_RANGE_MAX_M;
    if let Some(k) = overlay {
        pts.extend(k.waypoints.iter().map(|w| web_mercator(w.lat, w.lon)).filter(near));
        pts.extend(k.fence_rings.iter().flatten().map(|&(la, lo)| web_mercator(la, lo)).filter(near));
    }
    let (bbox, span) = satellite::frame(&pts);
    let [bx0, by0, bx1, by1] = bbox;
    let size = PATH_IMAGE_SIZE;
    let data = satellite::fetch(bbox, size)?;
    let raw = image::load_from_memory(&data).map_err(|e| format!("bad image: {e}"))?.to_rgb8();

    let to_px = |lat: f64, lon: f64| {
        let (x, y) = web_mercator(lat, lon);
        ((x - bx0) / (bx1 - bx0) * size as f64, (by1 - y) / (by1 - by0) * size as f64)
    };
    let lat_c = inverse_mercator(cx, cy).0;
    let merc = lat_c.to_radians().cos().max(0.05);
    let metres_per_px = span / size as f64 * merc;
    let all_stats: Vec<Stats> = tracks.iter().map(|t| stats(&t.points)).collect();

    let mut img = raw.clone();
    annotate(&mut img, &tracks, &all_stats, overlay, &to_px, metres_per_px, span * merc);

    let stamp = chrono::Local::now().format("%Y%m%d_%H%M%S");
    let base = Path::new(map_dir).join(format!("{prefix}_{stamp}"));
    let png_path = base.with_extension("png");
    let raw_name = format!("{prefix}_{stamp}_raw.png");
    img.save(&png_path).map_err(|e| e.to_string())?;
    raw.save(Path::new(map_dir).join(&raw_name)).map_err(|e| e.to_string())?;

    let (north, west) = inverse_mercator(bx0, by1);
    let (south, east) = inverse_mercator(bx1, by0);
    let kml_path = base.with_extension("kml");
    let kml = kml_document(&tracks, &all_stats, overlay, &raw_name, [north, south, east, west]);
    std::fs::write(&kml_path, kml).map_err(|e| e.to_string())?;

    let r1 = |v: f64| (v * 10.0).round() / 10.0;
    let px = |lat: f64, lon: f64| {
        let p = to_px(lat, lon);
        [r1(p.0), r1(p.1)]
    };
    let sidecar = serde_json::json!({
        "captured_utc": chrono::Utc::now().to_rfc3339(),
        "source": "Esri World Imagery (server.arcgisonline.com)",
        "image": png_path.file_name().unwrap().to_string_lossy(),
        "image_raw": raw_name,
        "kml": kml_path.file_name().unwrap().to_string_lossy(),
        "image_size_px": [size, size],
        "bbox_epsg3857": bbox,
        "bbox_latlon": {"north": north, "south": south, "east": east, "west": west},
        "ground_resolution_m_per_px": (metres_per_px * 1000.0).round() / 1000.0,
        "vehicles": tracks.iter().zip(&all_stats).map(|(t, s)| {
            let (a, b) = (t.points.first().unwrap(), t.points.last().unwrap());
            serde_json::json!({
                "label": t.label,
                "samples": t.points.len(),
                "segments": s.segments,
                "length_m": r1(s.length_m),
                "duration_s": r1(s.duration_s),
                "alt_amsl_min_m": r1(s.alt_min),
                "alt_amsl_max_m": r1(s.alt_max),
                "start": {"utc": utc(a.t), "lat": a.lat, "lon": a.lon, "alt": a.alt, "pixel": px(a.lat, a.lon)},
                "end": {"utc": utc(b.t), "lat": b.lat, "lon": b.lon, "alt": b.alt, "pixel": px(b.lat, b.lon)},
                "home": t.home.map(|h| serde_json::json!({"lat": h.0, "lon": h.1, "pixel": px(h.0, h.1)})),
            })
        }).collect::<Vec<_>>(),
    });
    std::fs::write(base.with_extension("json"), serde_json::to_string_pretty(&sidecar).unwrap()).map_err(|e| e.to_string())?;

    Ok(Exported {
        png: png_path.display().to_string(),
        kml: kml_path.display().to_string(),
        image: SatImage::new(raw, bbox),
    })
}

/// The mission map's [p]: this vehicle's path, through the same status
/// fields (and map background) as the [i] snapshot.
pub fn start_mission(shared: &crate::state::Shared, map_dir: &str) -> bool {
    use crate::state::{self, now};
    let job = {
        let mut st = state::lock(shared);
        if st.map_download_active {
            st.warn("A satellite-image download is already running");
            return false;
        }
        if st.global_track.is_empty() {
            st.map_download_status = "ERROR".into();
            st.map_download_error = "no GPS path recorded yet (needs GLOBAL_POSITION_INT)".into();
            st.map_download_path.clear();
            st.error("Path export: no GPS path recorded yet");
            return false;
        }
        let label = if st.target_system != 0 { format!("UAV {}", st.target_system) } else { "UAV".into() };
        let track = PathTrack { label, points: st.global_track.iter().copied().collect(), home: st.home_set.then_some((st.home_lat, st.home_lon)), color: color(0) };
        st.map_download_active = true;
        st.map_download_status = "PATH EXPORT".into();
        st.map_download_error.clear();
        st.map_download_path.clear();
        st.map_download_started_at = now();
        st.command(format!("Path export requested: {} GPS samples", track.points.len()));
        (track, st.kml.clone())
    };
    let (shared, map_dir) = (shared.clone(), map_dir.to_string());
    std::thread::spawn(move || {
        let (track, kml) = job;
        let result = export(&[track], kml.as_ref(), &map_dir, "px4_path");
        let mut st = state::lock(&shared);
        st.map_download_active = false;
        match result {
            Ok(e) => {
                st.map_download_status = "COMPLETE".into();
                st.map_satellite = Some(std::sync::Arc::new(e.image));
                st.info(format!("Path export saved: {} + {}", e.png, e.kml));
                st.map_download_path = format!("{} (+ .kml)", e.png);
            }
            Err(e) => {
                st.map_download_status = "ERROR".into();
                st.error(format!("Path export failed: {e}"));
                st.map_download_error = e;
            }
        }
    });
    true
}

fn annotate(
    img: &mut RgbImage,
    tracks: &[&PathTrack],
    all_stats: &[Stats],
    overlay: Option<&geo::Kml>,
    to_px: &dyn Fn(f64, f64) -> (f64, f64),
    metres_per_px: f64,
    ground_span: f64,
) {
    let size = img.height() as f64;
    let k = ((size / 1024.0).round() as i64).max(1);
    let kf = k as f64;

    if let Some(kml) = overlay {
        let fence = Rgb([255, 220, 0]);
        for r in &kml.fence_rings {
            let pts: Vec<(f64, f64)> = r.iter().map(|&(la, lo)| to_px(la, lo)).collect();
            for (a, b) in pts.iter().zip(pts.iter().cycle().skip(1)).take(pts.len()) {
                line(img, *a, *b, fence, 2 * k);
            }
        }
        let wp = Rgb([230, 60, 220]);
        for (i, w) in kml.waypoints.iter().enumerate() {
            let p = to_px(w.lat, w.lon);
            ring(img, p, 6.0 * kf, wp, 2.0 * kf);
            text_scaled(img, p.0 + 9.0 * kf, p.1 - 10.0 * kf, &format!("{}", i + 1), wp, k);
        }
    }

    for t in tracks.iter() {
        let c = Rgb(t.color);
        for seg in segments(&t.points) {
            let px: Vec<(f64, f64)> = seg.iter().map(|p| to_px(p.lat, p.lon)).collect();
            for w in px.windows(2) {
                line(img, w[0], w[1], c, 2 * k + 1);
            }
        }
        if let Some(h) = t.home {
            let (x, y) = to_px(h.0, h.1);
            let r = 8.0 * kf;
            line(img, (x - r, y - r), (x + r, y + r), c, k + 1);
            line(img, (x - r, y + r), (x + r, y - r), c, k + 1);
            text_scaled(img, x + r + 3.0 * kf, y + 2.0 * kf, &format!("H {}", t.label), c, k);
        }
        let (a, b) = (t.points.first().unwrap(), t.points.last().unwrap());
        let s = to_px(a.lat, a.lon);
        ring(img, s, 5.0 * kf, c, 2.0 * kf);
        let e = to_px(b.lat, b.lon);
        ring(img, e, 10.0 * kf, c, 3.0 * kf);
        ring(img, e, 3.0 * kf, c, 3.0 * kf);
        text_scaled(img, e.0 + 13.0 * kf, e.1 - 14.0 * kf, &t.label, c, k);
    }

    // Legend, top left, on a darkened box.
    let mut rows: Vec<(Option<Rgb<u8>>, String)> = vec![(
        None,
        format!("lazypx4 flight path  {}  (Esri World Imagery)", chrono::Local::now().format("%Y-%m-%d %H:%M")),
    )];
    for (t, s) in tracks.iter().zip(all_stats) {
        let (a, b) = (t.points.first().unwrap(), t.points.last().unwrap());
        rows.push((
            Some(Rgb(t.color)),
            format!(
                "{}  {}  {}  {}-{}  alt {:.0}-{:.0} m",
                t.label,
                fmt_len(s.length_m),
                fmt_dur(s.duration_s),
                local_hms(a.t),
                local_hms(b.t),
                s.alt_min,
                s.alt_max
            ),
        ));
    }
    let line_h = 14.0 * kf;
    let swatch = 22.0 * kf;
    let width = rows.iter().map(|(_, s)| s.len()).max().unwrap_or(0) as f64 * 8.0 * kf + swatch + 20.0 * kf;
    let height = rows.len() as f64 * line_h + 12.0 * kf;
    for y in 0..(height as u32).min(img.height()) {
        for x in 0..(width as u32).min(img.width()) {
            let p = img.get_pixel_mut(x, y);
            p.0 = p.0.map(|v| (v as f64 * 0.3) as u8);
        }
    }
    for (row, (c, s)) in rows.iter().enumerate() {
        let y = 6.0 * kf + row as f64 * line_h;
        let x = match c {
            Some(c) => {
                line(img, (8.0 * kf, y + 4.0 * kf), (8.0 * kf + swatch - 6.0 * kf, y + 4.0 * kf), *c, 2 * k + 1);
                8.0 * kf + swatch
            }
            None => 8.0 * kf,
        };
        text_scaled(img, x, y, s, c.unwrap_or(Rgb([230, 230, 230])), k);
    }

    // Scale bar: 25 m doubled until it's at least 90 px (x k).
    let mut bar_m = 25.0;
    while bar_m / metres_per_px < 90.0 * kf && bar_m < ground_span {
        bar_m *= 2.0;
    }
    let yellow = Rgb([255, 235, 0]);
    let y_bar = size - 28.0 * kf;
    line(img, (20.0 * kf, y_bar), (20.0 * kf + bar_m / metres_per_px, y_bar), yellow, 4 * k);
    text_scaled(img, 20.0 * kf, y_bar - 16.0 * kf, &fmt_len(bar_m), yellow, k);
}

fn kml_document(tracks: &[&PathTrack], all_stats: &[Stats], overlay: Option<&geo::Kml>, raw_image: &str, [n, s, e, w]: [f64; 4]) -> String {
    let mut out = String::new();
    let now = chrono::Local::now();
    let _ = writeln!(out, r#"<?xml version="1.0" encoding="UTF-8"?>"#);
    let _ = writeln!(out, r#"<kml xmlns="http://www.opengis.net/kml/2.2">"#);
    let _ = writeln!(out, "<Document>");
    let _ = writeln!(out, "  <name>lazypx4 flight path {}</name>", now.format("%Y-%m-%d %H:%M:%S"));
    let _ = writeln!(
        out,
        "  <description>{}</description>",
        xml(&format!("Exported by lazypx4 at {}. {} vehicle(s). Altitudes are AMSL (GLOBAL_POSITION_INT).", now.to_rfc3339(), tracks.len()))
    );
    for (i, t) in tracks.iter().enumerate() {
        let c = kml_color(t.color);
        let _ = writeln!(
            out,
            "  <Style id=\"uav{i}\"><LineStyle><color>{c}</color><width>3</width></LineStyle>\
             <IconStyle><color>{c}</color><Icon><href>http://maps.google.com/mapfiles/kml/shapes/placemark_circle.png</href></Icon></IconStyle></Style>"
        );
    }
    let _ = writeln!(
        out,
        "  <Style id=\"wp\"><IconStyle><color>ffdc3ce6</color><Icon><href>http://maps.google.com/mapfiles/kml/paddle/wht-blank.png</href></Icon></IconStyle></Style>"
    );
    let _ = writeln!(out, "  <Style id=\"fence\"><LineStyle><color>ff00dcff</color><width>2</width></LineStyle><PolyStyle><fill>0</fill></PolyStyle></Style>");

    for (i, (t, st)) in tracks.iter().zip(all_stats).enumerate() {
        let (a, b) = (t.points.first().unwrap(), t.points.last().unwrap());
        let info = format!(
            "{label}\nLength: {len}\nDuration: {dur} ({start} - {end} UTC)\nAltitude AMSL: {amin:.1} - {amax:.1} m\nSamples: {n} in {segs} segment(s)\nStart: {alat:.7}, {alon:.7}\nEnd: {blat:.7}, {blon:.7}{home}",
            label = t.label,
            len = fmt_len(st.length_m),
            dur = fmt_dur(st.duration_s),
            start = utc(a.t),
            end = utc(b.t),
            amin = st.alt_min,
            amax = st.alt_max,
            n = t.points.len(),
            segs = st.segments,
            alat = a.lat,
            alon = a.lon,
            blat = b.lat,
            blon = b.lon,
            home = t.home.map(|h| format!("\nHome: {:.7}, {:.7}", h.0, h.1)).unwrap_or_default(),
        );
        let _ = writeln!(out, "  <Folder>\n    <name>{}</name>\n    <description>{}</description>", xml(&t.label), xml(&info));
        let _ = writeln!(out, "    <Placemark>\n      <name>{} path</name>\n      <description>{}</description>", xml(&t.label), xml(&info));
        let _ = writeln!(out, "      <TimeSpan><begin>{}</begin><end>{}</end></TimeSpan>", utc(a.t), utc(b.t));
        let _ = writeln!(out, "      <styleUrl>#uav{i}</styleUrl>\n      <MultiGeometry>");
        for seg in segments(&t.points) {
            let _ = write!(out, "        <LineString><altitudeMode>absolute</altitudeMode><coordinates>");
            for p in seg {
                let _ = write!(out, "{:.7},{:.7},{:.2} ", p.lon, p.lat, p.alt);
            }
            let _ = writeln!(out, "</coordinates></LineString>");
        }
        let _ = writeln!(out, "      </MultiGeometry>\n    </Placemark>");
        let point = |out: &mut String, name: &str, when: Option<f64>, lat: f64, lon: f64, alt: Option<f64>| {
            let _ = writeln!(out, "    <Placemark>\n      <name>{}</name>\n      <styleUrl>#uav{i}</styleUrl>", xml(name));
            if let Some(t) = when {
                let _ = writeln!(out, "      <TimeStamp><when>{}</when></TimeStamp>", utc(t));
            }
            let (mode, alt) = match alt {
                Some(a) => ("absolute", a),
                None => ("clampToGround", 0.0),
            };
            let _ = writeln!(out, "      <Point><altitudeMode>{mode}</altitudeMode><coordinates>{lon:.7},{lat:.7},{alt:.2}</coordinates></Point>\n    </Placemark>");
        };
        point(&mut out, &format!("{} start", t.label), Some(a.t), a.lat, a.lon, Some(a.alt));
        point(&mut out, &format!("{} end", t.label), Some(b.t), b.lat, b.lon, Some(b.alt));
        if let Some(h) = t.home {
            point(&mut out, &format!("{} home", t.label), None, h.0, h.1, None);
        }
        let _ = writeln!(out, "  </Folder>");
    }

    if let Some(k) = overlay.filter(|k| !k.waypoints.is_empty() || !k.fence_rings.is_empty()) {
        let _ = writeln!(out, "  <Folder>\n    <name>Plan overlay</name>");
        for (i, wp) in k.waypoints.iter().enumerate() {
            let name = if wp.name.is_empty() { format!("WP{}", i + 1) } else { format!("{}:{}", i + 1, wp.name) };
            let _ = writeln!(
                out,
                "    <Placemark><name>{}</name><styleUrl>#wp</styleUrl><Point><coordinates>{:.7},{:.7},{:.2}</coordinates></Point></Placemark>",
                xml(&name),
                wp.lon,
                wp.lat,
                wp.alt
            );
        }
        for (i, r) in k.fence_rings.iter().enumerate() {
            let mut coords: Vec<String> = r.iter().map(|(la, lo)| format!("{lo:.7},{la:.7},0")).collect();
            if r.first() != r.last()
                && let Some(f) = coords.first().cloned()
            {
                coords.push(f);
            }
            let _ = writeln!(
                out,
                "    <Placemark><name>Fence {}</name><styleUrl>#fence</styleUrl><Polygon><tessellate>1</tessellate><outerBoundaryIs><LinearRing><coordinates>{}</coordinates></LinearRing></outerBoundaryIs></Polygon></Placemark>",
                i + 1,
                coords.join(" ")
            );
        }
        let _ = writeln!(out, "  </Folder>");
    }

    let _ = writeln!(
        out,
        "  <GroundOverlay>\n    <name>Satellite image (Esri World Imagery)</name>\n    <visibility>0</visibility>\n    \
         <Icon><href>{}</href></Icon>\n    <LatLonBox><north>{n:.8}</north><south>{s:.8}</south><east>{e:.8}</east><west>{w:.8}</west></LatLonBox>\n  </GroundOverlay>",
        xml(raw_image)
    );
    let _ = writeln!(out, "</Document>\n</kml>");
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tp(t: f64, lat: f64, lon: f64) -> TrackPoint {
        TrackPoint { t, lat, lon, alt: 100.0 + t }
    }

    #[test]
    fn splits_at_gaps() {
        let pts = vec![tp(0.0, 45.0, 11.0), tp(1.0, 45.0001, 11.0), tp(100.0, 45.0002, 11.0), tp(101.0, 45.0003, 11.0)];
        assert_eq!(segments(&pts).len(), 2);
        let s = stats(&pts);
        // Two ~11 m legs; the gap isn't counted.
        assert!((s.length_m - 22.2).abs() < 0.5, "{}", s.length_m);
        assert_eq!(s.duration_s, 101.0);
    }

    #[test]
    fn kml_has_tracks_and_overlay() {
        let t = PathTrack { label: "UAV 1 <a&b>".into(), points: vec![tp(0.0, 45.0, 11.0), tp(1.0, 45.0001, 11.0)], home: Some((45.0, 11.0)), color: color(0) };
        let k = geo::Kml { waypoints: vec![geo::Waypoint { lat: 45.0, lon: 11.0, alt: 5.0, name: "A".into() }], fence_rings: vec![vec![(45.0, 11.0), (45.1, 11.0), (45.1, 11.1)]], ..Default::default() };
        let s = vec![stats(&t.points)];
        let doc = kml_document(&[&t], &s, Some(&k), "x_raw.png", [1.0, 0.0, 1.0, 0.0]);
        assert!(doc.contains("UAV 1 &lt;a&amp;b&gt;"));
        assert!(doc.contains("<LineString><altitudeMode>absolute</altitudeMode><coordinates>11.0000000,45.0000000,100.00 "));
        assert!(doc.contains("1:A"));
        assert!(doc.contains("Fence 1"));
        assert!(roxmltree::Document::parse(&doc).is_ok());
    }

    #[test]
    fn mercator_round_trip() {
        let (x, y) = web_mercator(45.5, 11.25);
        let (la, lo) = inverse_mercator(x, y);
        assert!((la - 45.5).abs() < 1e-9 && (lo - 11.25).abs() < 1e-9);
    }
}
