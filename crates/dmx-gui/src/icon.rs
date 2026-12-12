//! The application icon, drawn in code so there is no binary asset to keep in
//! sync and no image decoder to carry.

use crate::ramp::Ramp;
use crate::render::Raster;

/// Icons are rendered at this size and left to the window system to scale.
pub const SIZE: usize = 256;

/// The mark: a deep blue rounded tile with a small axial network on it, drawn
/// in the heat ramp so it reads as this tool rather than as a letter.
pub fn draw() -> Raster {
    let mut raster = Raster::new(SIZE, SIZE, [0, 0, 0]);

    // transparent outside the tile
    for pixel in raster.pixels.chunks_exact_mut(4) {
        pixel[3] = 0;
    }

    let inset = SIZE as f32 * 0.04;
    let corner = SIZE as f32 * 0.22;
    raster.fill_rounded(
        inset,
        inset,
        SIZE as f32 - inset,
        SIZE as f32 - inset,
        corner,
        [18, 22, 34],
    );

    // a faint grid, like the VGA raster the analysis runs on
    let cells = 8;
    let step = (SIZE as f32 - 2.0 * inset) / cells as f32;
    for i in 1..cells {
        let at = inset + step * i as f32;
        raster.line((at, inset + corner * 0.5), (at, SIZE as f32 - inset - corner * 0.5), [34, 41, 60], 1.0);
        raster.line((inset + corner * 0.5, at), (SIZE as f32 - inset - corner * 0.5, at), [34, 41, 60], 1.0);
    }

    // the axial network: a handful of streets, warm where they are central
    let streets: [(f32, f32, f32, f32, f32); 11] = [
        (0.10, 0.30, 0.90, 0.24, 0.15),
        (0.08, 0.52, 0.92, 0.48, 0.35),
        (0.12, 0.76, 0.88, 0.82, 0.20),
        (0.22, 0.08, 0.28, 0.92, 0.55),
        (0.48, 0.06, 0.44, 0.94, 0.95),
        (0.74, 0.10, 0.78, 0.90, 0.60),
        (0.15, 0.15, 0.45, 0.45, 0.45),
        (0.55, 0.55, 0.85, 0.85, 0.80),
        (0.85, 0.20, 0.55, 0.42, 0.30),
        (0.18, 0.82, 0.50, 0.60, 0.70),
        (0.40, 0.20, 0.66, 0.70, 0.90),
    ];
    for (x0, y0, x1, y1, heat) in streets {
        let colour = Ramp::Heat.color(heat);
        raster.line(
            (inset + x0 * (SIZE as f32 - 2.0 * inset), inset + y0 * (SIZE as f32 - 2.0 * inset)),
            (inset + x1 * (SIZE as f32 - 2.0 * inset), inset + y1 * (SIZE as f32 - 2.0 * inset)),
            colour,
            SIZE as f32 * 0.022,
        );
    }

    // junctions read as nodes of the graph
    for (x, y) in [(0.44, 0.46), (0.28, 0.28), (0.78, 0.52), (0.50, 0.84)] {
        raster.dot(
            inset + x * (SIZE as f32 - 2.0 * inset),
            inset + y * (SIZE as f32 - 2.0 * inset),
            SIZE as f32 * 0.028,
            [250, 250, 245],
        );
    }

    // a soft rim so the tile reads on a light and a dark desktop
    raster.rounded_outline(inset, inset, SIZE as f32 - inset, SIZE as f32 - inset, corner, [58, 72, 104], 2.0);
    raster
}

/// Wrap a PNG in a single image .ico, the form Windows wants for an exe icon.
pub fn ico(png: &[u8]) -> Vec<u8> {
    let mut out = Vec::with_capacity(png.len() + 32);
    out.extend_from_slice(&0u16.to_le_bytes()); // reserved
    out.extend_from_slice(&1u16.to_le_bytes()); // 1 = icon
    out.extend_from_slice(&1u16.to_le_bytes()); // one image
    out.push(0); // 0 means 256 pixels wide
    out.push(0); // 0 means 256 pixels tall
    out.push(0); // palette size
    out.push(0); // reserved
    out.extend_from_slice(&1u16.to_le_bytes()); // colour planes
    out.extend_from_slice(&32u16.to_le_bytes()); // bits per pixel
    out.extend_from_slice(&(png.len() as u32).to_le_bytes());
    out.extend_from_slice(&22u32.to_le_bytes()); // offset of the image data
    out.extend_from_slice(png);
    out
}

/// The same mark in the shape egui wants for a window icon.
pub fn egui_icon() -> eframe::egui::IconData {
    let raster = draw();
    eframe::egui::IconData { rgba: raster.pixels, width: raster.width as u32, height: raster.height as u32 }
}
