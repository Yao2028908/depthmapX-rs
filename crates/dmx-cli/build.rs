//! Link the icon and the version block into dmx.exe.

#[path = "../../scripts/winres.rs"]
mod winres;

fn main() {
    winres::embed("dmx-cli.rc");
}
