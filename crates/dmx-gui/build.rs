//! Link the icon and the version block into dmx-gui.exe.

#[path = "../../scripts/winres.rs"]
mod winres;

fn main() {
    winres::embed("dmx-gui.rc");
}
