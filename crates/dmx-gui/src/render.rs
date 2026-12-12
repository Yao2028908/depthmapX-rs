//! A minimal RGBA raster, used for the clipboard screenshot and PNG export.
//!
//! The canvas is painted with egui, but a screenshot has to be rendered at a
//! chosen resolution (300 dpi is 3.1x the screen pixel density), so the few
//! primitives the map needs - lines, dots and rectangles - are drawn here.

pub struct Raster {
    pub width: usize,
    pub height: usize,
    /// Straight RGBA, one byte per channel, row major from the top left.
    pub pixels: Vec<u8>,
}

impl Raster {
    pub fn new(width: usize, height: usize, background: [u8; 3]) -> Raster {
        let width = width.max(1);
        let height = height.max(1);
        let mut pixels = vec![0u8; width * height * 4];
        for chunk in pixels.chunks_exact_mut(4) {
            chunk[0] = background[0];
            chunk[1] = background[1];
            chunk[2] = background[2];
            chunk[3] = 255;
        }
        Raster { width, height, pixels }
    }

    /// Source-over blend of one pixel.
    pub fn blend(&mut self, x: i64, y: i64, colour: [u8; 3], alpha: f32) {
        if x < 0 || y < 0 || x as usize >= self.width || y as usize >= self.height {
            return;
        }
        let a = alpha.clamp(0.0, 1.0);
        let at = (y as usize * self.width + x as usize) * 4;
        for channel in 0..3 {
            let under = self.pixels[at + channel] as f32;
            self.pixels[at + channel] =
                (under * (1.0 - a) + colour[channel] as f32 * a).round().clamp(0.0, 255.0) as u8;
        }
        self.pixels[at + 3] = 255;
    }

    /// A filled disc, anti-aliased at its rim.
    pub fn dot(&mut self, x: f32, y: f32, radius: f32, colour: [u8; 3]) {
        let r = radius.max(0.5);
        let x0 = (x - r - 1.0).floor() as i64;
        let x1 = (x + r + 1.0).ceil() as i64;
        let y0 = (y - r - 1.0).floor() as i64;
        let y1 = (y + r + 1.0).ceil() as i64;
        for py in y0..=y1 {
            for px in x0..=x1 {
                let (cx, cy) = (px as f32 + 0.5, py as f32 + 0.5);
                let d = ((cx - x) * (cx - x) + (cy - y) * (cy - y)).sqrt();
                if d <= r - 0.5 {
                    self.blend(px, py, colour, 1.0);
                } else if d < r + 0.5 {
                    self.blend(px, py, colour, (r + 0.5 - d).clamp(0.0, 1.0));
                }
            }
        }
    }

    /// A line of the given width, stamped from dots so every angle looks solid.
    pub fn line(&mut self, a: (f32, f32), b: (f32, f32), colour: [u8; 3], width: f32) {
        let (dx, dy) = (b.0 - a.0, b.1 - a.1);
        let length = (dx * dx + dy * dy).sqrt();
        let steps = (length * 2.0).ceil().max(1.0) as usize;
        let radius = (width * 0.5).max(0.5);
        for step in 0..=steps {
            let t = step as f32 / steps as f32;
            self.dot(a.0 + dx * t, a.1 + dy * t, radius, colour);
        }
    }

    /// A filled rectangle with rounded corners, anti-aliased at the edge.
    pub fn fill_rounded(&mut self, x0: f32, y0: f32, x1: f32, y1: f32, radius: f32, colour: [u8; 3]) {
        let (xa, xb) = (x0.min(x1), x0.max(x1));
        let (ya, yb) = (y0.min(y1), y0.max(y1));
        let r = radius.max(0.0).min((xb - xa) * 0.5).min((yb - ya) * 0.5);
        for py in (ya.floor() as i64)..=(yb.ceil() as i64) {
            for px in (xa.floor() as i64)..=(xb.ceil() as i64) {
                let cx = px as f32 + 0.5;
                let cy = py as f32 + 0.5;
                let dx = (xa + r - cx).max(0.0).max(cx - (xb - r));
                let dy = (ya + r - cy).max(0.0).max(cy - (yb - r));
                let distance = (dx * dx + dy * dy).sqrt();
                if distance <= r - 0.5 {
                    self.blend(px, py, colour, 1.0);
                } else if distance < r + 0.5 {
                    self.blend(px, py, colour, (r + 0.5 - distance).clamp(0.0, 1.0));
                }
            }
        }
    }

    /// The rounded rectangle border of a filled shape.
    pub fn rounded_outline(
        &mut self,
        x0: f32,
        y0: f32,
        x1: f32,
        y1: f32,
        radius: f32,
        colour: [u8; 3],
        width: f32,
    ) {
        let (xa, xb) = (x0.min(x1), x0.max(x1));
        let (ya, yb) = (y0.min(y1), y0.max(y1));
        let r = radius.max(0.0);
        self.line((xa + r, ya), (xb - r, ya), colour, width);
        self.line((xa + r, yb), (xb - r, yb), colour, width);
        self.line((xa, ya + r), (xa, yb - r), colour, width);
        self.line((xb, ya + r), (xb, yb - r), colour, width);
        // the four corners, as quarter arcs
        let steps = ((r * 2.0) as i64).max(8);
        let quarter = std::f32::consts::FRAC_PI_2;
        for (cx, cy, start) in [
            (xa + r, ya + r, std::f32::consts::PI),
            (xb - r, ya + r, std::f32::consts::PI * 1.5),
            (xb - r, yb - r, 0.0),
            (xa + r, yb - r, quarter),
        ] {
            let mut previous = (cx + r * start.cos(), cy + r * start.sin());
            for step in 1..=steps {
                let angle = start + quarter * step as f32 / steps as f32;
                let next = (cx + r * angle.cos(), cy + r * angle.sin());
                self.line(previous, next, colour, width);
                previous = next;
            }
        }
    }

    /// An axis aligned rectangle outline.
    pub fn rect_outline(&mut self, a: (f32, f32), b: (f32, f32), colour: [u8; 3], width: f32) {
        let (x0, x1) = (a.0.min(b.0), a.0.max(b.0));
        let (y0, y1) = (a.1.min(b.1), a.1.max(b.1));
        self.line((x0, y0), (x1, y0), colour, width);
        self.line((x1, y0), (x1, y1), colour, width);
        self.line((x1, y1), (x0, y1), colour, width);
        self.line((x0, y1), (x0, y0), colour, width);
    }

    /// Encode as PNG, tagging the physical resolution so a print lands at the
    /// requested dots per inch.
    pub fn png(&self, dpi: u32) -> Result<Vec<u8>, String> {
        let mut out = Vec::new();
        {
            let mut encoder = png::Encoder::new(&mut out, self.width as u32, self.height as u32);
            encoder.set_color(png::ColorType::Rgba);
            encoder.set_depth(png::BitDepth::Eight);
            // the pHYs chunk is in pixels per metre
            let per_metre = (dpi as f64 / 0.0254).round().clamp(1.0, 1_000_000.0) as u32;
            encoder.set_pixel_dims(Some(png::PixelDimensions {
                xppu: per_metre,
                yppu: per_metre,
                unit: png::Unit::Meter,
            }));
            let mut writer = encoder.write_header().map_err(|e| e.to_string())?;
            writer.write_image_data(&self.pixels).map_err(|e| e.to_string())?;
        }
        Ok(out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_new_raster_is_filled_with_the_background() {
        let raster = Raster::new(4, 3, [10, 20, 30]);
        assert_eq!(raster.pixels.len(), 4 * 3 * 4);
        assert_eq!(&raster.pixels[0..4], &[10, 20, 30, 255]);
    }

    #[test]
    fn drawing_stays_inside_the_image() {
        let mut raster = Raster::new(8, 8, [0, 0, 0]);
        // far outside: must not panic
        raster.dot(-100.0, -100.0, 4.0, [255, 0, 0]);
        raster.line((-50.0, 4.0), (-10.0, 4.0), [255, 0, 0], 1.0);
        assert_eq!(raster.pixels[3], 255);
    }

    #[test]
    fn a_png_carries_the_300_dpi_tag() {
        let raster = Raster::new(4, 4, [0, 0, 0]);
        let png = raster.png(300).unwrap();
        // 300 dpi is 11811 pixels per metre, stored big endian in pHYs
        let needle = 11811u32.to_be_bytes();
        assert!(png.windows(4).any(|w| w == needle), "no pHYs chunk for 300 dpi");
        assert_eq!(&png[1..4], b"PNG");
    }
}
