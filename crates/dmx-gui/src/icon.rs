//! The application icon, drawn in code so there is no binary asset to keep in
//! sync and no image decoder to carry.

use crate::ramp::Ramp;
use crate::render::Raster;

/// The size the window icon and the repository PNG are drawn at.
pub const SIZE: usize = 256;

/// The sizes a Windows icon file should carry: 16 for the title bar and the
/// task bar, 32 for Alt+Tab, 48 for the desktop and 256 for the large view.
/// Every size is drawn from the geometry rather than downscaled from the
/// largest, which is what keeps the streets a whole pixel wide at 16.
pub const LADDER: [usize; 7] = [16, 24, 32, 48, 64, 128, 256];

/// The mark: a deep blue rounded tile with a small axial network on it, drawn
/// in the heat ramp so it reads as this tool rather than as a letter.
pub fn draw() -> Raster {
    draw_at(SIZE)
}

/// The same mark, drawn for a canvas of exactly `size` pixels.
pub fn draw_at(size: usize) -> Raster {
    let size = size.max(8);
    let s = size as f32;
    // every length was designed against the 256 pixel original
    let k = s / SIZE as f32;

    let mut raster = Raster::new(size, size, [0, 0, 0]);

    // transparent outside the tile
    for pixel in raster.pixels.chunks_exact_mut(4) {
        pixel[3] = 0;
    }

    let inset = s * 0.04;
    let corner = s * 0.22;
    raster.fill_rounded(inset, inset, s - inset, s - inset, corner, [18, 22, 34]);

    // a faint grid, like the VGA raster the analysis runs on; below 48 pixels
    // the nine lines would be more moire than grid, so it is left out
    let cells = 8;
    if s >= 48.0 {
        let step = (s - 2.0 * inset) / cells as f32;
        for i in 1..cells {
            let at = inset + step * i as f32;
            raster.line(
                (at, inset + corner * 0.5),
                (at, s - inset - corner * 0.5),
                [34, 41, 60],
                1.0_f32.max(k),
            );
            raster.line(
                (inset + corner * 0.5, at),
                (s - inset - corner * 0.5, at),
                [34, 41, 60],
                1.0_f32.max(k),
            );
        }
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
    let stroke = (s * 0.022).max(1.0);
    let span = s - 2.0 * inset;
    for (x0, y0, x1, y1, heat) in streets {
        raster.line(
            (inset + x0 * span, inset + y0 * span),
            (inset + x1 * span, inset + y1 * span),
            Ramp::Heat.color(heat),
            stroke,
        );
    }

    // junctions read as nodes of the graph
    let node = (s * 0.028).max(0.6);
    for (x, y) in [(0.44, 0.46), (0.28, 0.28), (0.78, 0.52), (0.50, 0.84)] {
        raster.dot(inset + x * span, inset + y * span, node, [250, 250, 245]);
    }

    // a soft rim so the tile reads on a light and a dark desktop
    raster.rounded_outline(
        inset,
        inset,
        s - inset,
        s - inset,
        corner,
        [58, 72, 104],
        (2.0 * k).max(1.0),
    );
    raster
}

/// The whole icon as a multi image .ico: the form Windows wants for an exe.
///
/// Sizes up to 64 are stored as uncompressed 32 bit bitmaps, which is what the
/// shell draws from; 128 and 256 are PNG compressed, which is what keeps the
/// file small enough to sit inside the executable.
pub fn ico() -> Vec<u8> {
    let mut images: Vec<(usize, Vec<u8>)> = Vec::with_capacity(LADDER.len());
    for size in LADDER {
        let raster = draw_at(size);
        let data = if size >= 128 {
            raster.png(300).expect("the icon raster always encodes as PNG")
        } else {
            bmp_entry(&raster)
        };
        images.push((size, data));
    }

    let mut out = Vec::with_capacity(1024 + images.iter().map(|(_, data)| data.len()).sum::<usize>());
    out.extend_from_slice(&0u16.to_le_bytes()); // reserved
    out.extend_from_slice(&1u16.to_le_bytes()); // 1 = icon
    out.extend_from_slice(&(images.len() as u16).to_le_bytes());
    let mut offset = 6 + 16 * images.len();
    for (size, data) in &images {
        // 0 means 256, the largest size an icon directory can name
        let dim = if *size >= 256 { 0 } else { *size as u8 };
        out.push(dim);
        out.push(dim);
        out.push(0); // palette size
        out.push(0); // reserved
        out.extend_from_slice(&1u16.to_le_bytes()); // colour planes
        out.extend_from_slice(&32u16.to_le_bytes()); // bits per pixel
        out.extend_from_slice(&(data.len() as u32).to_le_bytes());
        out.extend_from_slice(&(offset as u32).to_le_bytes());
        offset += data.len();
    }
    for (_, data) in &images {
        out.extend_from_slice(data);
    }
    out
}

/// One image in the uncompressed icon form: a DIB header, the pixels bottom up
/// as BGRA, and the 1 bit transparency mask that comes with it.
fn bmp_entry(raster: &Raster) -> Vec<u8> {
    let n = raster.width.min(raster.height);
    let mask_row = ((n + 31) / 32) * 4;
    let mut out = Vec::with_capacity(40 + n * n * 4 + mask_row * n);

    out.extend_from_slice(&40u32.to_le_bytes()); // header size
    out.extend_from_slice(&(n as i32).to_le_bytes()); // width
    out.extend_from_slice(&((n * 2) as i32).to_le_bytes()); // height, twice: pixels and mask
    out.extend_from_slice(&1u16.to_le_bytes()); // planes
    out.extend_from_slice(&32u16.to_le_bytes()); // bits per pixel
    out.extend_from_slice(&0u32.to_le_bytes()); // BI_RGB
    out.extend_from_slice(&((n * n * 4) as u32).to_le_bytes()); // size of the pixels
    out.extend_from_slice(&0u32.to_le_bytes()); // horizontal resolution
    out.extend_from_slice(&0u32.to_le_bytes()); // vertical resolution
    out.extend_from_slice(&0u32.to_le_bytes()); // colours in the palette
    out.extend_from_slice(&0u32.to_le_bytes()); // important colours

    for y in (0..n).rev() {
        for x in 0..n {
            let at = (y * raster.width + x) * 4;
            out.push(raster.pixels[at + 2]);
            out.push(raster.pixels[at + 1]);
            out.push(raster.pixels[at]);
            out.push(raster.pixels[at + 3]);
        }
    }

    // the mask is unused for 32 bit images, but the field has to be there
    out.resize(out.len() + mask_row * n, 0);
    out
}

/// The same mark in the shape egui wants for a window icon.
pub fn egui_icon() -> eframe::egui::IconData {
    let raster = draw();
    eframe::egui::IconData { rgba: raster.pixels, width: raster.width as u32, height: raster.height as u32 }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_icon_file_carries_every_size_the_shell_asks_for() {
        let ico = ico();
        assert_eq!(&ico[0..4], &[0, 0, 1, 0], "an icon directory header");
        let count = u16::from_le_bytes([ico[4], ico[5]]) as usize;
        assert_eq!(count, LADDER.len());
        let total = ico.len();
        for (index, size) in LADDER.iter().enumerate() {
            let at = 6 + index * 16;
            let dim = if *size >= 256 { 0 } else { *size as u8 };
            assert_eq!(ico[at], dim, "width of the {size} pixel entry");
            assert_eq!(ico[at + 1], dim, "height of the {size} pixel entry");
            let length = u32::from_le_bytes([ico[at + 8], ico[at + 9], ico[at + 10], ico[at + 11]]) as usize;
            let offset = u32::from_le_bytes([ico[at + 12], ico[at + 13], ico[at + 14], ico[at + 15]]) as usize;
            assert!(length > 0, "the {size} pixel entry has no data");
            assert!(offset + length <= total, "the {size} pixel entry runs past the file");
            if *size >= 128 {
                assert_eq!(&ico[offset..offset + 4], &[0x89, b'P', b'N', b'G'], "PNG at {size}");
            } else {
                assert_eq!(
                    u32::from_le_bytes([ico[offset], ico[offset + 1], ico[offset + 2], ico[offset + 3]]),
                    40,
                    "a DIB header at {size}"
                );
            }
        }
    }

    #[test]
    fn a_small_icon_still_paints_the_middle_and_stays_transparent_at_the_corner() {
        let raster = draw_at(16);
        assert_eq!(raster.width, 16);
        let middle = (8 * 16 + 8) * 4;
        assert_eq!(raster.pixels[middle + 3], 255, "the tile is opaque in the middle");
        let corner = 0;
        assert_eq!(raster.pixels[corner + 3], 0, "the corner stays transparent");
    }
}
