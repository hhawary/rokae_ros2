//! Leftovers from an earlier run of the panel: process groups recorded in running.json that are still alive.
use crate::process::{group_alive, proc_start_ticks};
use crate::settings::config_dir;
use serde_json::{json, Map, Value};
use std::collections::BTreeMap;
use std::path::PathBuf;
use std::sync::Mutex;

static LOCK: Mutex<()> = Mutex::new(());

pub fn state_file() -> PathBuf {
    config_dir().join("running.json")
}

fn read_state() -> Map<String, Value> {
    std::fs::read_to_string(state_file())
        .ok()
        .and_then(|t| serde_json::from_str::<Value>(&t).ok())
        .and_then(|v| v.as_object().cloned())
        .unwrap_or_default()
}

fn write_all(data: &Map<String, Value>) {
    let _ = std::fs::create_dir_all(config_dir());
    let _ = std::fs::write(state_file(), Value::Object(data.clone()).to_string());
}

pub fn write_state(key: &str, pgid: i32, start_ticks: Option<u64>, argv: &[String]) {
    let _g = LOCK.lock().unwrap();
    let mut data = read_state();
    let cmd: String = argv.iter().skip(6).cloned().collect::<Vec<_>>().join(" ").chars().take(200).collect();
    data.insert(key.to_string(), json!({"pgid": pgid, "start": start_ticks, "cmd": cmd}));
    write_all(&data);
}

pub fn clear_state(key: &str) {
    let _g = LOCK.lock().unwrap();
    let mut data = read_state();
    if data.remove(key).is_some() {
        write_all(&data);
    }
}

/// {key: pgid} of groups an earlier panel left running.
pub fn find_leftovers() -> BTreeMap<String, i32> {
    let mut left = BTreeMap::new();
    for (key, info) in read_state() {
        let Some(pgid) = info.get("pgid").and_then(Value::as_i64).map(|p| p as i32) else { continue };
        if pgid > 1 && group_alive(pgid) {
            let now = proc_start_ticks(pgid);
            // the leader may be gone while a child lives on; then only the group id is known.
            // A reused pid has a different start time.
            if now.is_none() || now == info.get("start").and_then(Value::as_u64) {
                left.insert(key, pgid);
            }
        }
    }
    left
}
