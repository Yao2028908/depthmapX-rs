//! Colour ramps used to paint attribute values on the canvas.

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Ramp {
    Heat,
    Viridis,
    Magma,
    Turbo,
    Grayscale,
    Diverging,
}

type Stops = &'static [(f32, [u8; 3])];

const HEAT: Stops = &[
    (0.0, [20, 40, 140]),
    (0.25, [0, 170, 200]),
    (0.5, [40, 180, 80]),
    (0.75, [240, 210, 40]),
    (1.0, [200, 40, 30]),
];
const VIRIDIS: Stops = &[
    (0.0, [68, 1, 84]),
    (0.15, [72, 35, 116]),
    (0.3, [56, 89, 140]),
    (0.45, [33, 145, 140]),
    (0.6, [53, 183, 121]),
    (0.75, [145, 213, 66]),
    (0.9, [233, 226, 41]),
    (1.0, [253, 231, 37]),
];
const MAGMA: Stops = &[
    (0.0, [0, 0, 4]),
    (0.15, [50, 16, 96]),
    (0.3, [120, 28, 109]),
    (0.45, [180, 54, 87]),
    (0.6, [237, 105, 37]),
    (0.75, [251, 154, 6]),
    (0.9, [246, 209, 61]),
    (1.0, [252, 253, 191]),
];
const TURBO: Stops = &[
    (0.0, [48, 18, 59]),
    (0.1, [65, 69, 171]),
    (0.2, [70, 117, 237]),
    (0.3, [57, 162, 252]),
    (0.4, [27, 207, 212]),
    (0.5, [36, 236, 166]),
    (0.6, [97, 252, 108]),
    (0.7, [164, 252, 59]),
    (0.8, [209, 232, 52]),
    (0.9, [243, 198, 58]),
    (1.0, [122, 4, 3]),
];
const GRAYSCALE: Stops = &[(0.0, [18, 18, 18]), (1.0, [242, 242, 242])];
const DIVERGING: Stops = &[
    (0.0, [33, 102, 172]),
    (0.5, [247, 247, 247]),
    (1.0, [178, 24, 43]),
];

impl Ramp {
    pub const ALL: [Ramp; 6] = [
        Ramp::Heat,
        Ramp::Viridis,
        Ramp::Magma,
        Ramp::Turbo,
        Ramp::Grayscale,
        Ramp::Diverging,
    ];

    pub fn label(self) -> &'static str {
        match self {
            Ramp::Heat => "Heat",
            Ramp::Viridis => "Viridis",
            Ramp::Magma => "Magma",
            Ramp::Turbo => "Turbo",
            Ramp::Grayscale => "Greyscale",
            Ramp::Diverging => "Blue-Red",
        }
    }

    fn stops(self) -> Stops {
        match self {
            Ramp::Heat => HEAT,
            Ramp::Viridis => VIRIDIS,
            Ramp::Magma => MAGMA,
            Ramp::Turbo => TURBO,
            Ramp::Grayscale => GRAYSCALE,
            Ramp::Diverging => DIVERGING,
        }
    }

    /// Interpolate the ramp at `t`, clamped to 0..1.
    pub fn color(self, t: f32) -> [u8; 3] {
        let t = if t.is_finite() { t.clamp(0.0, 1.0) } else { 0.0 };
        let stops = self.stops();
        for pair in stops.windows(2) {
            let (a, ca) = pair[0];
            let (b, cb) = pair[1];
            if t <= b {
                let f = if b > a { (t - a) / (b - a) } else { 0.0 };
                return [
                    (ca[0] as f32 + (cb[0] as f32 - ca[0] as f32) * f).round().clamp(0.0, 255.0) as u8,
                    (ca[1] as f32 + (cb[1] as f32 - ca[1] as f32) * f).round().clamp(0.0, 255.0) as u8,
                    (ca[2] as f32 + (cb[2] as f32 - ca[2] as f32) * f).round().clamp(0.0, 255.0) as u8,
                ];
            }
        }
        *stops.last().map(|(_, c)| c).unwrap_or(&[0, 0, 0])
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ramps_run_from_end_to_end() {
        for ramp in Ramp::ALL {
            let low = ramp.color(0.0);
            let high = ramp.color(1.0);
            assert_ne!(low, high, "{} has no range", ramp.label());
        }
    }

    #[test]
    fn out_of_range_values_are_clamped() {
        assert_eq!(Ramp::Viridis.color(-5.0), Ramp::Viridis.color(0.0));
        assert_eq!(Ramp::Viridis.color(5.0), Ramp::Viridis.color(1.0));
        assert_eq!(Ramp::Turbo.color(f32::NAN), Ramp::Turbo.color(0.0));
    }

    #[test]
    fn the_middle_of_a_ramp_is_between_its_ends() {
        let ramp = Ramp::Grayscale;
        let low = ramp.color(0.0)[0];
        let mid = ramp.color(0.5)[0];
        let high = ramp.color(1.0)[0];
        assert!(low < mid && mid < high);
    }
}
