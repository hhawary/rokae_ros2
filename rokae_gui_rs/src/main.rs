//! Rokae control panel (Rust version). Start and stop the mirror, the Isaac relay, MoveIt control and
//! "set manual mode", with a guided Fast DDS setup. Same behaviour and settings file as rokae_gui (Python).
mod app;
mod net;
mod process;
mod settings;
mod state;
mod tasks;
mod util;
#[cfg(test)]
mod tests;

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;

pub static SIGNALLED: AtomicBool = AtomicBool::new(false);
extern "C" fn on_signal(_: libc::c_int) {
    SIGNALLED.store(true, Ordering::SeqCst);
}

pub const APP_ID: &str = "rokae-control-panel"; // matches the launcher file written by install_launcher.sh

fn main() -> eframe::Result<()> {
    unsafe {
        libc::signal(libc::SIGINT, on_signal as extern "C" fn(libc::c_int) as usize);
        libc::signal(libc::SIGTERM, on_signal as extern "C" fn(libc::c_int) as usize);
    }
    let icon = image::load_from_memory(app::ICON_PNG).map(|i| {
        let rgba = i.to_rgba8();
        egui_icon(rgba.width(), rgba.height(), rgba.into_raw())
    });
    let mut viewport = eframe::egui::ViewportBuilder::default()
        .with_inner_size([980.0, 760.0])
        .with_min_inner_size([720.0, 520.0])
        .with_title("Rokae control panel")
        .with_app_id(APP_ID);
    if let Ok(icon) = icon {
        viewport = viewport.with_icon(Arc::new(icon));
    }
    eframe::run_native(
        "Rokae control panel",
        eframe::NativeOptions { viewport, ..Default::default() },
        Box::new(|cc| Ok(Box::new(app::App::new(cc)))),
    )
}

fn egui_icon(width: u32, height: u32, rgba: Vec<u8>) -> eframe::egui::IconData {
    eframe::egui::IconData { rgba, width, height }
}
