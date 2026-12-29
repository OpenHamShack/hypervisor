//! Where a user and a receiver are: Maidenhead locators, great-circle
//! distance, and a continent for grouping a worldwide list.
//!
//! Everything is computed from coordinates the user typed or the receiver
//! published. Nothing asks a geolocation service where the user is: the
//! emulator ships worldwide and should not guess (or leak) a location.

/// Degrees north and east.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LatLon {
    pub lat: f64,
    pub lon: f64,
}

/// The centre of a 2, 4, 6 or 8 character Maidenhead locator ("IO", "IO75",
/// "IO75qx", "IO75qx12"), any case.
pub fn locator(s: &str) -> Option<LatLon> {
    let b: Vec<u8> = s.trim().bytes().collect();
    if b.is_empty() || !b.len().is_multiple_of(2) || b.len() > 8 {
        return None;
    }
    let up = |c: u8| c.to_ascii_uppercase();
    let (mut lon, mut lat) = (-180.0, -90.0);
    let (mut wlon, mut wlat) = (20.0, 10.0);
    for (pair, p) in b.chunks(2).enumerate() {
        let (x, y) = match pair {
            0 | 2 => {
                // The field runs A-R, the subsquare A-X.
                let top = if pair == 0 { b'R' } else { b'X' };
                let (x, y) = (up(p[0]), up(p[1]));
                if !(b'A'..=top).contains(&x) || !(b'A'..=top).contains(&y) {
                    return None;
                }
                ((x - b'A') as f64, (y - b'A') as f64)
            }
            _ => {
                if !p[0].is_ascii_digit() || !p[1].is_ascii_digit() {
                    return None;
                }
                ((p[0] - b'0') as f64, (p[1] - b'0') as f64)
            }
        };
        if pair > 0 {
            let div = if pair % 2 == 1 { 10.0 } else { 24.0 };
            wlon /= div;
            wlat /= div;
        }
        lon += x * wlon;
        lat += y * wlat;
    }
    Some(LatLon { lat: lat + wlat / 2.0, lon: lon + wlon / 2.0 })
}

/// "55.5, -4.6", "(55.5,-4.6)" or a locator.
pub fn place(s: &str) -> Option<LatLon> {
    let t = s.trim().trim_start_matches('(').trim_end_matches(')');
    if let Some((a, b)) = t.split_once(',') {
        let lat: f64 = a.trim().parse().ok()?;
        let lon: f64 = b.trim().parse().ok()?;
        return ((-90.0..=90.0).contains(&lat) && (-180.0..=180.0).contains(&lon)).then_some(LatLon { lat, lon });
    }
    locator(t)
}

/// Great-circle distance, km.
pub fn distance_km(a: LatLon, b: LatLon) -> f64 {
    let r = |d: f64| d.to_radians();
    let (la1, la2) = (r(a.lat), r(b.lat));
    let h = (r(b.lat - a.lat) / 2.0).sin().powi(2) + la1.cos() * la2.cos() * (r(b.lon - a.lon) / 2.0).sin().powi(2);
    2.0 * 6371.0 * h.sqrt().min(1.0).asin()
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum Region {
    Europe,
    Africa,
    Asia,
    NorthAmerica,
    SouthAmerica,
    Oceania,
    Antarctica,
}

impl Region {
    pub const ALL: [Region; 7] = [
        Region::Europe,
        Region::Africa,
        Region::Asia,
        Region::NorthAmerica,
        Region::SouthAmerica,
        Region::Oceania,
        Region::Antarctica,
    ];
    pub fn name(self) -> &'static str {
        match self {
            Region::Europe => "Europe",
            Region::Africa => "Africa",
            Region::Asia => "Asia",
            Region::NorthAmerica => "North America",
            Region::SouthAmerica => "South America",
            Region::Oceania => "Oceania",
            Region::Antarctica => "Antarctica",
        }
    }
}

/// The continent a point is on, by a few boxes. Good enough to narrow a
/// list of receivers; borders (the Caucasus, Panama, Sinai) may land on
/// either side, which only moves a receiver to the neighbouring group.
pub fn region(p: LatLon) -> Region {
    let LatLon { lat, lon } = p;
    if lat < -60.0 {
        return Region::Antarctica;
    }
    // Greenland (north of Iceland its coast reaches -11); Alaska's far west.
    let greenland = lat > 59.0 && (-75.0..-30.0).contains(&lon) || lat > 67.0 && (-75.0..-10.0).contains(&lon);
    if greenland || lat > 50.0 && lon < -168.0 {
        return Region::NorthAmerica;
    }
    // The Americas; the Azores (east of -31) count as Europe.
    if (-170.0..-31.0).contains(&lon) {
        if (-170.0..-140.0).contains(&lon) && lat < 30.0 {
            return Region::Oceania; // Hawaii and the eastern Pacific islands
        }
        let central = lat > 7.2 || (lon < -77.0 && lat > 6.0);
        let caribbean_coast = lat > 8.0 && lon > -77.0 && lon < -59.0 && lat < 12.5;
        if central && !caribbean_coast {
            return Region::NorthAmerica;
        }
        return Region::SouthAmerica;
    }
    if lon >= 110.0 && lat < -10.0 || (lon >= 165.0 || lon < -140.0) && lat < 30.0 {
        return Region::Oceania;
    }
    if lat >= 35.0 && (-32.0..60.0).contains(&lon) && !(lat < 42.0 && lon > 36.0) {
        return Region::Europe;
    }
    if (-26.0..52.0).contains(&lon) && (-36.0..37.5).contains(&lat) && !(lon > 34.0 && lat > 12.0) {
        return Region::Africa;
    }
    Region::Asia
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn locators_land_in_their_squares() {
        let p = locator("IO75").unwrap();
        assert_eq!((p.lat, p.lon), (55.5, -5.0));
        let q = locator("jo01ab").unwrap();
        assert!((q.lat - 51.0625).abs() < 1e-9 && (q.lon - 0.0417).abs() < 1e-3, "{q:?}");
        assert!(locator("IO7").is_none() && locator("ZZ00").is_none() && locator("IO7x").is_none());
        let r = locator("IO75qx12").unwrap();
        assert!((r.lat - locator("IO75qx").unwrap().lat).abs() < 1.0 / 24.0);
    }

    #[test]
    fn places_parse_coordinates_or_locators() {
        assert_eq!(place("(59.546000, 12.526000)"), Some(LatLon { lat: 59.546, lon: 12.526 }));
        assert_eq!(place(" -33.9, 151.2 "), Some(LatLon { lat: -33.9, lon: 151.2 }));
        assert_eq!(place("IO75"), locator("IO75"));
        assert_eq!(place("91, 0"), None);
    }

    #[test]
    fn distances_are_great_circle_kilometres() {
        let london = LatLon { lat: 51.5074, lon: -0.1278 };
        let paris = LatLon { lat: 48.8566, lon: 2.3522 };
        assert!((distance_km(london, paris) - 343.5).abs() < 2.0);
        let anti = LatLon { lat: -51.5074, lon: 179.8722 };
        assert!((distance_km(london, anti) - 20_015.0).abs() < 5.0);
    }

    #[test]
    fn cities_fall_on_their_continents() {
        let at = |lat, lon| region(LatLon { lat, lon });
        for (lat, lon, want) in [
            (55.9, -3.2, Region::Europe),       // Edinburgh
            (64.1, -21.9, Region::Europe),      // Reykjavik
            (59.5, 12.5, Region::Europe),       // Arvika
            (55.75, 37.6, Region::Europe),      // Moscow
            (55.0, 82.9, Region::Asia),         // Novosibirsk
            (35.7, 139.7, Region::Asia),        // Tokyo
            (31.8, 35.2, Region::Asia),         // Jerusalem
            (24.7, 46.7, Region::Asia),         // Riyadh
            (30.0, 31.2, Region::Africa),       // Cairo
            (-33.9, 18.4, Region::Africa),      // Cape Town
            (28.1, -15.4, Region::Africa),      // Las Palmas
            (40.7, -74.0, Region::NorthAmerica),
            (19.4, -99.1, Region::NorthAmerica), // Mexico City
            (64.2, -51.7, Region::NorthAmerica), // Nuuk
            (8.98, -79.5, Region::NorthAmerica), // Panama City
            (10.5, -66.9, Region::SouthAmerica), // Caracas
            (-23.5, -46.6, Region::SouthAmerica),
            (-34.6, -58.4, Region::SouthAmerica),
            (-33.9, 151.2, Region::Oceania),
            (-41.3, 174.8, Region::Oceania),
            (21.3, -157.9, Region::Oceania),     // Honolulu
            (-77.8, 166.7, Region::Antarctica),
        ] {
            assert_eq!(at(lat, lon), want, "{lat},{lon}");
        }
    }
}
