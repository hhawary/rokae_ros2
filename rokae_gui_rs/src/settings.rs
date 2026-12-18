//! Saved settings. Same file and field names as the Python panel (`~/.config/rokae_gui/settings.json`).
//! A missing or damaged file gives defaults; a value of the wrong type falls back field by field.
use serde_json::{json, Value};
use std::path::{Path, PathBuf};

pub const ROBOT_TYPES: [&str; 14] = [
    "CR7", "CR12", "CR18", "CR20", "CR35", "ER3", "ER7", "SR3", "SR4", "SR5", "Pro3", "Pro7", "AR5L", "AR5R",
];

pub fn home() -> PathBuf {
    PathBuf::from(std::env::var("HOME").unwrap_or_else(|_| "/tmp".into()))
}

pub fn config_dir() -> PathBuf {
    match std::env::var("ROKAE_GUI_CONFIG") {
        Ok(p) if !p.is_empty() => PathBuf::from(p),
        _ => home().join(".config").join("rokae_gui"),
    }
}

pub fn settings_file() -> PathBuf {
    config_dir().join("settings.json")
}

pub fn expanduser(p: &str) -> PathBuf {
    if let Some(rest) = p.strip_prefix("~/") {
        home().join(rest)
    } else if p == "~" {
        home()
    } else {
        PathBuf::from(p)
    }
}

/// `<ws>/install/setup.bash`: looked for above the current directory and the program, or `ROKAE_WS_SETUP`.
pub fn default_ws_setup() -> String {
    if let Ok(p) = std::env::var("ROKAE_WS_SETUP") {
        return p;
    }
    let mut starts: Vec<PathBuf> = Vec::new();
    if let Ok(c) = std::env::current_dir() {
        starts.push(c);
    }
    if let Ok(e) = std::env::current_exe() {
        starts.push(e);
    }
    for start in starts {
        for dir in start.ancestors().take(8) {
            let cand = dir.join("install").join("setup.bash");
            if cand.is_file() {
                return cand.to_string_lossy().into_owned();
            }
        }
    }
    home().join("ros2_ws").join("install").join("setup.bash").to_string_lossy().into_owned()
}

#[derive(Clone, Debug, PartialEq)]
pub struct Settings {
    pub robot_ip: String,
    pub local_ip: String,
    pub robot_type: String,
    pub dof: i64,
    pub rviz: bool,
    pub fake_hardware: bool, // MoveIt on simulated hardware (default); off = MoveIt drives the real arm
    pub ros_domain_id: i64,
    pub dds_mode: String, // "multicast" or "unicast"
    pub peer_ips: String, // comma separated, used when dds_mode == "unicast"
    pub profile_path: String,
    pub ros_setup: String,
    pub ws_setup: String,
    pub skip_preflight: bool,
}

impl Default for Settings {
    fn default() -> Self {
        Settings {
            robot_ip: "192.168.2.160".into(),
            local_ip: "192.168.2.100".into(),
            robot_type: "CR12".into(),
            dof: 6,
            rviz: true,
            fake_hardware: true,
            ros_domain_id: 0,
            dds_mode: "multicast".into(),
            peer_ips: String::new(),
            profile_path: home().join("fastdds_peers.xml").to_string_lossy().into_owned(),
            ros_setup: "/opt/ros/humble/setup.bash".into(),
            ws_setup: default_ws_setup(),
            skip_preflight: false,
        }
    }
}

impl Settings {
    pub fn peers(&self) -> Vec<String> {
        self.peer_ips
            .split(|c: char| c == ',' || c == ';' || c.is_whitespace())
            .map(|p| p.trim().to_string())
            .filter(|p| !p.is_empty())
            .collect()
    }

    pub fn to_json(&self) -> Value {
        json!({
            "robot_ip": self.robot_ip, "local_ip": self.local_ip, "robot_type": self.robot_type,
            "dof": self.dof, "rviz": self.rviz, "fake_hardware": self.fake_hardware,
            "ros_domain_id": self.ros_domain_id, "dds_mode": self.dds_mode, "peer_ips": self.peer_ips,
            "profile_path": self.profile_path, "ros_setup": self.ros_setup, "ws_setup": self.ws_setup,
            "skip_preflight": self.skip_preflight,
        })
    }

    pub fn from_json(data: &Value) -> Settings {
        let mut s = Settings::default();
        let Some(map) = data.as_object() else { return s };
        macro_rules! text {
            ($f:ident) => {
                if let Some(v) = map.get(stringify!($f)).and_then(Value::as_str) {
                    s.$f = v.to_string();
                }
            };
        }
        macro_rules! flag {
            ($f:ident) => {
                if let Some(v) = map.get(stringify!($f)).and_then(Value::as_bool) {
                    s.$f = v;
                }
            };
        }
        macro_rules! int {
            ($f:ident) => {
                if let Some(v) = map.get(stringify!($f)).and_then(Value::as_i64) {
                    s.$f = v;
                }
            };
        }
        text!(robot_ip);
        text!(local_ip);
        text!(robot_type);
        int!(dof);
        flag!(rviz);
        flag!(fake_hardware);
        int!(ros_domain_id);
        text!(dds_mode);
        text!(peer_ips);
        text!(profile_path);
        text!(ros_setup);
        text!(ws_setup);
        flag!(skip_preflight);
        if s.dds_mode != "multicast" && s.dds_mode != "unicast" {
            s.dds_mode = "multicast".into();
        }
        if s.dof != 6 && s.dof != 7 {
            s.dof = 6;
        }
        if !(0..=232).contains(&s.ros_domain_id) {
            s.ros_domain_id = 0;
        }
        s
    }
}

pub fn load_settings(path: &Path) -> Settings {
    match std::fs::read_to_string(path).ok().and_then(|t| serde_json::from_str::<Value>(&t).ok()) {
        Some(v) => Settings::from_json(&v),
        None => Settings::default(),
    }
}

pub fn save_settings(settings: &Settings, path: &Path) -> std::io::Result<()> {
    if let Some(dir) = path.parent() {
        std::fs::create_dir_all(dir)?;
    }
    let tmp = path.with_extension("tmp");
    std::fs::write(&tmp, serde_json::to_string_pretty(&settings.to_json()).unwrap_or_default())?;
    std::fs::rename(tmp, path) // a crash mid-write cannot leave a half file
}
