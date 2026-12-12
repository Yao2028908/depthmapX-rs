//! Metric lengths.
//!
//! Every coordinate in a depthmapX map is in *drawing units*, whatever the CAD
//! file used: metres in a clean model, millimetres in an OS grid extract, feet
//! in an imperial survey. Analysis parameters, on the other hand, belong to the
//! person doing the work, who thinks in metres. This module is the one place
//! where the two meet, so nothing in the UI or the CLI ever has to talk about
//! pixels or bare drawing units.

use std::fmt;

/// A length unit that can be named on the command line or picked in the UI.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Unit {
    Millimetre,
    Centimetre,
    Metre,
    Kilometre,
    Inch,
    Foot,
}

impl Unit {
    /// Every unit, in menu order.
    pub const ALL: [Unit; 6] = [
        Unit::Millimetre,
        Unit::Centimetre,
        Unit::Metre,
        Unit::Kilometre,
        Unit::Inch,
        Unit::Foot,
    ];

    /// How many metres one of these units is.
    pub fn metres(self) -> f64 {
        match self {
            Unit::Millimetre => 0.001,
            Unit::Centimetre => 0.01,
            Unit::Metre => 1.0,
            Unit::Kilometre => 1000.0,
            Unit::Inch => 0.0254,
            Unit::Foot => 0.3048,
        }
    }

    /// Short label used in the UI and in printed output.
    pub fn label(self) -> &'static str {
        match self {
            Unit::Millimetre => "mm",
            Unit::Centimetre => "cm",
            Unit::Metre => "m",
            Unit::Kilometre => "km",
            Unit::Inch => "in",
            Unit::Foot => "ft",
        }
    }

    /// Parse a unit name: `mm`, `millimetre`, `m`, `metre`, `ft`, `feet`...
    pub fn parse(text: &str) -> Option<Unit> {
        match text.trim().to_ascii_lowercase().as_str() {
            "mm" | "millimetre" | "millimeter" | "millimetres" | "millimeters" => Some(Unit::Millimetre),
            "cm" | "centimetre" | "centimeter" | "centimetres" | "centimeters" => Some(Unit::Centimetre),
            "m" | "metre" | "meter" | "metres" | "meters" => Some(Unit::Metre),
            "km" | "kilometre" | "kilometer" | "kilometres" | "kilometers" => Some(Unit::Kilometre),
            "in" | "inch" | "inches" => Some(Unit::Inch),
            "ft" | "foot" | "feet" => Some(Unit::Foot),
            _ => None,
        }
    }
}

impl fmt::Display for Unit {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.label())
    }
}

/// What one drawing unit means, in metres.
///
/// `Scale::metre()` (the default) says the file is already in metres, which is
/// the common case for a well prepared model.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Scale {
    pub unit: Unit,
}

impl Default for Scale {
    fn default() -> Self {
        Scale::metre()
    }
}

impl Scale {
    pub const fn new(unit: Unit) -> Self {
        Scale { unit }
    }

    pub const fn metre() -> Self {
        Scale { unit: Unit::Metre }
    }

    pub fn metres_per_unit(self) -> f64 {
        self.unit.metres()
    }

    /// Drawing units to metres.
    pub fn to_metres(self, drawing: f64) -> f64 {
        drawing * self.metres_per_unit()
    }

    /// Metres to drawing units.
    pub fn from_metres(self, metres: f64) -> f64 {
        metres / self.metres_per_unit()
    }

    /// Parse a human written length and return it in drawing units.
    ///
    /// `12` is twelve metres, `12mm` twelve millimetres, `1.5ft` eighteen
    /// inches, and `12u` twelve drawing units for anyone who wants the raw
    /// numbers of the file back.
    pub fn parse_length(self, text: &str) -> Result<f64, String> {
        Ok(self.from_metres(self.parse_metres(text)?))
    }

    /// Parse a human written length and return it in metres.
    pub fn parse_metres(self, text: &str) -> Result<f64, String> {
        let t = text.trim();
        if t.is_empty() {
            return Err("empty length".to_string());
        }
        // A plain number is already metres; this also covers 1.5e3 style input.
        if let Ok(v) = t.parse::<f64>() {
            return Ok(v);
        }
        let cut = t
            .char_indices()
            .find(|(_, c)| c.is_alphabetic())
            .map(|(i, _)| i)
            .ok_or_else(|| format!("bad length: {}", t))?;
        let number: f64 = t[..cut].trim().parse().map_err(|_| format!("bad length: {}", t))?;
        let slug = t[cut..].trim().to_ascii_lowercase();
        match slug.as_str() {
            "u" | "du" | "unit" | "units" => Ok(number * self.metres_per_unit()),
            other => match Unit::parse(other) {
                Some(u) => Ok(number * u.metres()),
                None => Err(format!("unknown length unit: {}", other)),
            },
        }
    }
}

/// Guess what one drawing unit is, from the extent of the drawing and a
/// typical line length.
///
/// Both must land in a plausible range once converted: a site is between ten
/// metres and thirty kilometres across, and a line is between half a metre and
/// five hundred metres long. Metres win any tie, millimetres the next, because
/// those are the two units drawings actually arrive in.
pub fn guess_unit(extent: f64, typical: f64) -> Unit {
    if !(extent > 0.0) || !extent.is_finite() {
        return Unit::Metre;
    }
    let typical = if typical > 0.0 && typical.is_finite() { typical } else { extent / 10.0 };
    let mut best = Unit::Metre;
    let mut best_err = f64::INFINITY;
    for unit in [Unit::Metre, Unit::Millimetre, Unit::Centimetre] {
        let site = extent * unit.metres();
        let line = typical * unit.metres();
        let mut err = 0.0;
        if !(10.0..=30_000.0).contains(&site) {
            err += 1.0;
        }
        if !(0.5..=500.0).contains(&line) {
            err += 1.0;
        }
        if err < best_err - 1e-9 {
            best_err = err;
            best = unit;
        }
    }
    best
}
/// The length at the given quantile (0..1), ignoring non positive values.
///
/// The 90th percentile is a better "typical wall" than the median: a plan is
/// full of short jamb and door segments that drag the median down.
pub fn percentile_length(lengths: &[f64], quantile: f64) -> f64 {
    let mut v: Vec<f64> = lengths.iter().copied().filter(|l| *l > 0.0 && l.is_finite()).collect();
    if v.is_empty() {
        return 0.0;
    }
    v.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    let q = quantile.clamp(0.0, 1.0);
    let at = ((v.len() - 1) as f64 * q).round() as usize;
    v[at]
}

/// The median of a set of lengths, ignoring non positive values.
pub fn median_length(lengths: &[f64]) -> f64 {
    let mut v: Vec<f64> = lengths.iter().copied().filter(|l| *l > 0.0 && l.is_finite()).collect();
    if v.is_empty() {
        return 0.0;
    }
    v.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    let mid = v.len() / 2;
    if v.len() % 2 == 0 {
        (v[mid - 1] + v[mid]) * 0.5
    } else {
        v[mid]
    }
}

/// Format a length given in metres with the unit that keeps the number readable.
pub fn format_length(metres: f64) -> String {
    let mag = metres.abs();
    if !metres.is_finite() {
        return format!("{:.2} m", metres);
    }
    if mag >= 1000.0 {
        format!("{:.2} km", metres / 1000.0)
    } else if mag >= 1.0 || mag == 0.0 {
        format!("{:.2} m", metres)
    } else if mag >= 0.01 {
        format!("{:.1} cm", metres * 100.0)
    } else {
        format!("{:.1} mm", metres * 1000.0)
    }
}

/// Format an area given in square metres.
pub fn format_area(square_metres: f64) -> String {
    let mag = square_metres.abs();
    if !square_metres.is_finite() {
        return format!("{:.2} m²", square_metres);
    }
    if mag >= 10000.0 {
        format!("{:.2} ha", square_metres / 10000.0)
    } else if mag >= 1.0 || mag == 0.0 {
        format!("{:.2} m²", square_metres)
    } else if mag >= 0.0001 {
        format!("{:.1} cm²", square_metres * 10000.0)
    } else {
        format!("{:.1} mm²", square_metres * 1e6)
    }
}

/// Shorten a length to the most readable metric unit for a scale bar.
///
/// Returns the distance in metres and the label, picking a round number (1, 2
/// or 5 times a power of ten) that is at least `min_metres` wide.
pub fn round_length_at_least(min_metres: f64) -> f64 {
    if !(min_metres > 0.0) || !min_metres.is_finite() {
        return 0.0;
    }
    let pow = 10f64.powf(min_metres.log10().floor());
    for step in [1.0, 2.0, 5.0, 10.0] {
        let candidate = step * pow;
        if candidate >= min_metres {
            return candidate;
        }
    }
    10.0 * pow
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn unit_lengths_are_metric() {
        assert!((Unit::Millimetre.metres() - 0.001).abs() < 1e-12);
        assert!((Unit::Centimetre.metres() - 0.01).abs() < 1e-12);
        assert!((Unit::Metre.metres() - 1.0).abs() < 1e-12);
        assert!((Unit::Kilometre.metres() - 1000.0).abs() < 1e-9);
        assert!((Unit::Foot.metres() - 0.3048).abs() < 1e-12);
    }

    #[test]
    fn unit_names_parse() {
        assert_eq!(Unit::parse("mm"), Some(Unit::Millimetre));
        assert_eq!(Unit::parse("Metre"), Some(Unit::Metre));
        assert_eq!(Unit::parse("feet"), Some(Unit::Foot));
        assert_eq!(Unit::parse("furlong"), None);
    }

    #[test]
    fn bare_numbers_are_metres() {
        let s = Scale::metre();
        assert!((s.parse_metres("12").unwrap() - 12.0).abs() < 1e-12);
        assert!((s.parse_metres("1.5e3").unwrap() - 1500.0).abs() < 1e-9);
    }

    #[test]
    fn suffixes_convert_to_metres() {
        let s = Scale::metre();
        assert!((s.parse_metres("500mm").unwrap() - 0.5).abs() < 1e-12);
        assert!((s.parse_metres("2 km").unwrap() - 2000.0).abs() < 1e-9);
        assert!((s.parse_metres("1.5ft").unwrap() - 0.4572).abs() < 1e-12);
    }

    #[test]
    fn millimetre_drawing_converts_both_ways() {
        let s = Scale::new(Unit::Millimetre);
        // 1000 mm drawing units are one metre
        assert!((s.to_metres(1000.0) - 1.0).abs() < 1e-12);
        assert!((s.from_metres(0.5) - 500.0).abs() < 1e-9);
        // a bare number is metres, so 1.0 means one metre on the ground
        assert!((s.parse_length("1").unwrap() - 1000.0).abs() < 1e-9);
        // and the u suffix reaches the raw drawing units
        assert!((s.parse_length("1u").unwrap() - 1.0).abs() < 1e-12);
    }

    #[test]
    fn unknown_suffix_is_reported() {
        let s = Scale::metre();
        assert!(s.parse_metres("12px").is_err());
    }

    #[test]
    fn lengths_format_with_readable_units() {
        assert_eq!(format_length(12.0), "12.00 m");
        assert_eq!(format_length(0.5), "50.0 cm");
        assert_eq!(format_length(0.004), "4.0 mm");
        assert_eq!(format_length(2500.0), "2.50 km");
        assert_eq!(format_area(12.0), "12.00 m²");
    }

    #[test]
    fn unit_is_guessed_from_the_extent_and_the_typical_line() {
        // a street network: 2 km across with 150 unit lines is metres
        assert_eq!(guess_unit(2000.0, 150.0), Unit::Metre);
        // the same plan in millimetres is 40000 across
        assert_eq!(guess_unit(40000.0, 3000.0), Unit::Millimetre);
        // a single building in metres
        assert_eq!(guess_unit(40.0, 3.0), Unit::Metre);
        // a single building in millimetres
        assert_eq!(guess_unit(40000.0, 3000.0), Unit::Millimetre);
        // nonsense falls back to metres
        assert_eq!(guess_unit(0.0, 0.0), Unit::Metre);
    }

    #[test]
    fn percentiles_pick_typical_walls() {
        // a handful of short jambs must not drag the 90th percentile down
        let lengths = [0.2, 0.3, 0.4, 3.0, 4.0, 5.0];
        assert!((percentile_length(&lengths, 0.9) - 5.0).abs() < 1e-12);
        assert_eq!(percentile_length(&[], 0.9), 0.0);
    }

    #[test]
    fn median_ignores_empty_values() {
        assert_eq!(median_length(&[]), 0.0);
        assert_eq!(median_length(&[5.0]), 5.0);
        assert!((median_length(&[1.0, 3.0, 0.0, 2.0]) - 2.0).abs() < 1e-12);
    }

    #[test]
    fn scale_bar_picks_round_numbers() {
        assert!((round_length_at_least(0.7) - 1.0).abs() < 1e-12);
        assert!((round_length_at_least(1.4) - 2.0).abs() < 1e-12);
        assert!((round_length_at_least(3.0) - 5.0).abs() < 1e-12);
        assert!((round_length_at_least(7.0) - 10.0).abs() < 1e-12);
    }
}
