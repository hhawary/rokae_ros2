# Rokae control panel, Rust version

The same panel as `rokae_gui` (Python/PyQt5), written in Rust with [egui](https://github.com/emilk/egui). It is one
self-contained program: no Python, Qt or GTK is needed on the PC, only ROS 2 for the commands it starts.

It keeps the behaviour and the files of the Python panel, so you can use either one:

- the same settings file, `~/.config/rokae_gui/settings.json` (`ROKAE_GUI_CONFIG` changes the folder);
- the same per-run logs (`logs/`, last 10 per task) and the same leftover-process file (`running.json`);
- the same four tasks, safety questions, start rules and the **MoveIt on fake hardware** box (on by default);
- the same Fast DDS tab (profile for this PC and for the Isaac machine, checks) and Settings tab.

Differences: file choosers are plain path boxes (no dialog), and the Fast DDS profile is checked for balanced tags
by the program itself instead of an XML library.

## Build and run

    cargo build --release          # needs Rust 1.88 or newer and the X11 or Wayland libraries of a normal desktop
    ./target/release/rokae_gui_rs

The window icon and the header logo come from `../rokae_gui/assets/` and are built into the program, so build it from
inside this repository. To add it to the application menu, use the launcher script of the Python panel and point `Exec` at
the binary (the program registers itself as `rokae-control-panel`, the name that launcher entry matches).

## Tests

    cargo test                     # 25 tests: settings, rules, commands, processes, task life cycle

They use dummy shell commands and never contact the robot.

## Layout

| File | Content |
|---|---|
| `src/settings.rs` | settings file, tolerant of damage and wrong types |
| `src/net.rs` | addresses, Fast DDS profile, ping, topic checks |
| `src/process.rs` | a child in its own process group, stopped SIGINT, SIGTERM, SIGKILL |
| `src/tasks.rs` | the four tasks, ready patterns, hints, start rules |
| `src/state.rs` | leftovers from an earlier run |
| `src/app.rs` | the window |
