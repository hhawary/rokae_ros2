//! Logic tests with dummy shell commands. The robot is never touched.
use crate::net::*;
use crate::process::*;
use crate::settings::*;
use crate::tasks::*;
use std::collections::BTreeSet;
use std::sync::mpsc::channel;
use std::sync::{Arc, Mutex, Once};
use std::time::{Duration, Instant};

fn init() {
    static ONCE: Once = Once::new();
    ONCE.call_once(|| {
        let dir = std::env::temp_dir().join(format!("rokae_gui_rs_test_{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        std::env::set_var("ROKAE_GUI_CONFIG", dir);
    });
}

fn setup_file() -> String {
    init();
    let p = std::env::temp_dir().join(format!("rokae_gui_rs_setup_{}.bash", std::process::id()));
    std::fs::write(&p, "true\n").unwrap();
    p.to_string_lossy().into_owned()
}

fn wait_for(mut cond: impl FnMut() -> bool, secs: f64) -> bool {
    let end = Instant::now() + Duration::from_secs_f64(secs);
    while Instant::now() < end {
        if cond() {
            return true;
        }
        std::thread::sleep(Duration::from_millis(50));
    }
    cond()
}

fn set(keys: &[&str]) -> BTreeSet<String> {
    keys.iter().map(|k| k.to_string()).collect()
}

// ---------------------------------------------------------------- settings
#[test]
fn fake_hardware_is_the_default() {
    init();
    assert!(Settings::default().fake_hardware);
    assert!(load_settings(&std::env::temp_dir().join("rokae_none.json")).fake_hardware);
}

#[test]
fn settings_round_trip_and_tolerate_damage() {
    init();
    let dir = std::env::temp_dir().join(format!("rokae_set_{}", std::process::id()));
    let path = dir.join("settings.json");
    let mut s = Settings::default();
    s.robot_ip = "1.2.3.4".into();
    s.dof = 7;
    s.rviz = false;
    s.dds_mode = "unicast".into();
    s.peer_ips = "5.6.7.8".into();
    s.fake_hardware = false;
    save_settings(&s, &path).unwrap();
    assert_eq!(load_settings(&path), s);
    std::fs::write(&path, "{not json").unwrap();
    assert_eq!(load_settings(&path), Settings::default());
    std::fs::write(&path, "[1,2]").unwrap();
    assert_eq!(load_settings(&path), Settings::default());
    std::fs::write(&path, r#"{"robot_ip": 5, "dof": "x", "dds_mode": "weird", "rviz": false}"#).unwrap();
    let t = load_settings(&path);
    assert_eq!(t.robot_ip, Settings::default().robot_ip); // wrong type: default
    assert_eq!(t.dof, 6);
    assert_eq!(t.dds_mode, "multicast");
    assert!(!t.rviz); // the valid field is kept
}

#[test]
fn the_python_settings_file_can_be_read() {
    // the Python panel writes exactly these keys
    let v: serde_json::Value = serde_json::from_str(
        r#"{"robot_ip":"10.0.0.2","local_ip":"10.0.0.3","robot_type":"CR12","dof":6,"rviz":true,"ros_domain_id":3,
            "dds_mode":"unicast","peer_ips":"1.1.1.1, 2.2.2.2","profile_path":"/x.xml","ros_setup":"/a","ws_setup":"/b","skip_preflight":true}"#,
    ).unwrap();
    let s = Settings::from_json(&v);
    assert_eq!(s.ros_domain_id, 3);
    assert_eq!(s.peers(), vec!["1.1.1.1", "2.2.2.2"]);
    assert!(s.skip_preflight && s.fake_hardware); // missing key: default
}

// ---------------------------------------------------------------- addresses and Fast DDS
#[test]
fn ipv4_validation() {
    assert!(valid_ipv4(" 192.168.2.160 "));
    for bad in ["", "1.2.3", "1.2.3.256", "a.b.c.d", "1.2.3.4.5"] {
        assert!(!valid_ipv4(bad), "{bad}");
    }
}

#[test]
fn local_addresses_exclude_loopback() {
    for (_, ip) in local_ipv4_addresses() {
        assert!(valid_ipv4(&ip) && !ip.starts_with("127."));
    }
}

#[test]
fn best_address_is_the_one_on_the_peers_network() {
    let a = vec![("eth0".to_string(), "10.20.73.5".to_string()), ("wlan0".to_string(), "192.168.2.100".to_string())];
    assert_eq!(best_local_address("10.20.73.164", &a).unwrap().1, "10.20.73.5");
    assert_eq!(best_local_address("192.168.2.160", &a).unwrap().1, "192.168.2.100");
    assert!(best_local_address("nope", &a).is_none());
}

#[test]
fn profile_lists_the_peers_and_rejects_bad_ones() {
    let t = render_profile(&["10.0.0.9".to_string()], "note").unwrap();
    assert!(t.contains("<address>10.0.0.9</address>") && t.contains("239.255.0.1") && t.contains("<!-- note -->"));
    assert!(render_profile(&["bad".to_string()], "").is_err());
    assert!(write_profile("/tmp/never_written.xml", "<a><b></a>").is_err());
}

#[test]
fn profile_is_written_atomically_and_only_in_unicast() {
    init();
    let dir = std::env::temp_dir().join(format!("rokae_prof_{}", std::process::id()));
    let mut s = Settings::default();
    s.profile_path = dir.join("p.xml").to_string_lossy().into_owned();
    s.peer_ips = "10.0.0.9".into();
    assert_eq!(ensure_profile(&s).unwrap(), None);
    s.dds_mode = "unicast".into();
    let p = ensure_profile(&s).unwrap().unwrap();
    assert!(std::fs::read_to_string(&p).unwrap().contains("10.0.0.9"));
    assert!(!dir.join("p.xml.tmp").exists());
}

#[test]
fn child_env_follows_the_settings() {
    let mut s = Settings::default();
    s.ros_domain_id = 7;
    s.dds_mode = "unicast".into();
    s.profile_path = "/tmp/p.xml".into();
    let mut base = std::collections::HashMap::new();
    base.insert("FASTRTPS_DEFAULT_PROFILES_FILE".to_string(), "/old".to_string());
    let e = child_env(&s, Some(base));
    assert_eq!(e["ROS_DOMAIN_ID"], "7");
    assert_eq!(e["FASTRTPS_DEFAULT_PROFILES_FILE"], "/tmp/p.xml");
    s.dds_mode = "multicast".into();
    assert!(!child_env(&s, Some(e)).contains_key("FASTRTPS_DEFAULT_PROFILES_FILE"));
}

#[test]
fn ros_command_skips_a_missing_workspace() {
    let mut s = Settings::default();
    s.ros_setup = "/a/b".into();
    s.ws_setup = "/does/not/exist".into();
    let c = ros_command(&s, &["x".to_string()]);
    assert_eq!(&c[c.len() - 3..], ["/a/b", "", "x"]);
}

// ---------------------------------------------------------------- commands and rules
#[test]
fn commands_match_the_ros_interface() {
    let mut s = Settings::default();
    s.rviz = false;
    s.fake_hardware = false;
    assert_eq!(
        (spec("mirror").build)(&s),
        ["ros2", "launch", "rokae_hardware", "real_robot_mirror.launch.py", "robot_ip:=192.168.2.160", "robot_type:=CR12", "dof:=6", "rviz:=false"]
    );
    assert_eq!((spec("relay").build)(&s), ["ros2", "run", "rokae_isaac_sim", "real_to_isaac_relay.py"]);
    assert_eq!((spec("manual").build)(&s), ["ros2", "run", "rokae_hardware", "robot_set_manual", "192.168.2.160", "192.168.2.100", "--yes"]);
    let m = (spec("moveit").build)(&s);
    for part in ["use_fake_hardware:=false", "robot_ip:=192.168.2.160", "local_ip:=192.168.2.100"] {
        assert!(m.iter().any(|x| x == part), "{part}");
    }
    s.fake_hardware = true;
    let m = (spec("moveit").build)(&s);
    assert!(m.iter().any(|x| x == "use_fake_hardware:=true"));
    assert!(!m.iter().any(|x| x.starts_with("robot_ip") || x.starts_with("local_ip")));
}

fn real() -> Settings {
    let f = setup_file();
    let mut s = Settings::default();
    s.ros_setup = f.clone();
    s.ws_setup = f;
    s.fake_hardware = false;
    s
}

#[test]
fn moveit_and_mirror_exclude_each_other() {
    let s = real();
    assert!(!check_start("moveit", &set(&["mirror"]), &s).0.is_empty());
    assert!(!check_start("mirror", &set(&["moveit"]), &s).0.is_empty());
    assert!(!check_start("manual", &set(&["moveit"]), &s).0.is_empty());
    assert!(!check_start("moveit", &set(&["moveit"]), &s).0.is_empty());
}

#[test]
fn relay_without_the_mirror_only_warns() {
    let s = real();
    let (e, w) = check_start("relay", &set(&[]), &s);
    assert!(e.is_empty() && !w.is_empty());
}

#[test]
fn bad_addresses_and_missing_files_are_errors() {
    let mut s = real();
    s.robot_ip = "nope".into();
    assert!(!check_start("mirror", &set(&[]), &s).0.is_empty());
    let mut s = real();
    s.local_ip = "nope".into();
    assert!(!check_start("moveit", &set(&[]), &s).0.is_empty());
    let mut s = real();
    s.ros_setup = "/missing/setup.bash".into();
    assert!(!check_start("mirror", &set(&[]), &s).0.is_empty());
    let mut s = real();
    s.dds_mode = "unicast".into();
    assert!(!check_start("mirror", &set(&[]), &s).0.is_empty()); // no peer entered
}

#[test]
fn fake_moveit_ignores_the_robot_rules() {
    let mut s = real();
    s.fake_hardware = true;
    s.robot_ip = "bad".into();
    s.local_ip = "bad".into();
    assert_eq!(check_start("moveit", &set(&["mirror"]), &s), (vec![], vec![]));
    assert_eq!(preflight_network("moveit", &s), (vec![], vec![]));
    assert!(!check_start("mirror", &set(&[]), &s).0.is_empty());
    let mut s = real();
    s.fake_hardware = true;
    assert!(check_start("mirror", &set(&["moveit"]), &s).0.is_empty());
    assert!(check_start("manual", &set(&["moveit"]), &s).0.is_empty());
}

#[test]
fn robot_status_line_is_parsed() {
    let st = parse_robot_status("[INFO] [1.0] [m]: power=on mode=auto state=rt-controlling | joints(rad)=[1]").unwrap();
    assert_eq!((st.power.as_str(), st.mode.as_str(), st.state.as_str()), ("on", "auto", "rt-controlling"));
    assert!(parse_robot_status("nothing here").is_none());
    assert_eq!(parse_robot_status("power=E-STOP mode=manual state=idle").unwrap().power, "E-STOP");
}

// ---------------------------------------------------------------- processes
fn sh(script: &str) -> Vec<String> {
    vec!["bash".into(), "-c".into(), script.into()]
}

fn run_process(script: &str, grace: Grace, stop_after: Option<f64>) -> (Vec<String>, i32, Option<i32>) {
    let lines = Arc::new(Mutex::new(Vec::new()));
    let (tx, rx) = channel();
    let l2 = lines.clone();
    let mp = ManagedProcess::start(
        &sh(script),
        std::env::vars().collect(),
        Arc::new(move |l| l2.lock().unwrap().push(l)),
        Arc::new(move |rc, lvl| {
            let _ = tx.send((rc, lvl));
        }),
        grace,
    )
    .unwrap();
    if let Some(t) = stop_after {
        std::thread::sleep(Duration::from_secs_f64(t));
        mp.stop();
    }
    let (rc, lvl) = rx.recv_timeout(Duration::from_secs(30)).expect("process never reported its end");
    let out = lines.lock().unwrap().clone();
    (out, rc, lvl)
}

#[test]
fn output_lines_and_exit_code_arrive_with_stderr_merged() {
    let (lines, rc, lvl) = run_process("echo out; echo err 1>&2; printf '\\033[31mred\\033[0m\\n'; exit 3", (1.0, 1.0, 1.0), None);
    assert_eq!(rc, 3);
    assert_eq!(lvl, None);
    assert_eq!(lines, ["out", "err", "red"]); // colour codes stripped
}

#[test]
fn a_polite_process_stops_on_sigint() {
    let (_, _, lvl) = run_process("exec sleep 60", (5.0, 2.0, 2.0), Some(0.3));
    assert_eq!(lvl, Some(0));
}

#[test]
fn a_stubborn_process_gets_sigterm_then_sigkill() {
    let (_, _, lvl) = run_process("trap '' INT; exec sleep 60", (0.5, 2.0, 2.0), Some(0.3));
    assert_eq!(lvl, Some(1));
    let (_, _, lvl) = run_process("trap '' INT TERM; while true; do sleep 1; done", (0.5, 0.5, 2.0), Some(0.3));
    assert_eq!(lvl, Some(2));
}

#[test]
fn children_that_outlive_the_leader_are_cleaned_up() {
    let (_, _, _) = run_process("sleep 120 & echo started; exit 0", (1.0, 1.0, 1.0), None);
    std::thread::sleep(Duration::from_millis(200));
    let out = std::process::Command::new("pgrep").args(["-f", "^sleep 120$"]).output().unwrap();
    assert!(out.stdout.is_empty(), "a child survived its group");
}

// ---------------------------------------------------------------- task life cycle
fn dummy_ready(_: &Settings) -> Vec<String> {
    sh("echo 'Before: power=on mode=auto'; echo 'After : power=off mode=manual'; exit 0")
}
fn dummy_service(_: &Settings) -> Vec<String> {
    sh("echo ready-now; exec sleep 60")
}
fn dummy_dies(_: &Settings) -> Vec<String> {
    sh("echo ready-now; exit 0")
}

macro_rules! dummy_spec {
    ($name:ident, $build:ident, $oneshot:expr, $hints:expr) => {
        static $name: TaskSpec = TaskSpec {
            key: "mirror", title: "t", description: "d", build: $build, ready_re: "Before:|ready-now", ready_timeout: 0.3,
            not_ready_text: "slow", grace: (2.0, 1.0, 1.0), oneshot: $oneshot, hints: $hints,
        };
    };
}
dummy_spec!(ONESHOT, dummy_ready, true, &[]);
dummy_spec!(SERVICE, dummy_service, false, &[("ready", "hint seen")]);
dummy_spec!(DIES, dummy_dies, false, &[]);

fn make(spec: &'static TaskSpec) -> (Arc<Task>, Arc<Mutex<Vec<String>>>) {
    let log = Arc::new(Mutex::new(Vec::new()));
    let l = log.clone();
    let t = Task::new(spec, Arc::new(move |e: TaskEvent| {
        if let Kind::State(s) = e.kind {
            l.lock().unwrap().push(s.text().to_string());
        }
    }));
    (t, log)
}

#[test]
fn a_oneshot_task_runs_to_completion() {
    let mut s = Settings::default();
    s.ros_setup = setup_file();
    let (t, log) = make(&ONESHOT);
    t.start(&s).unwrap();
    assert!(wait_for(|| t.state() == State::Stopped, 15.0), "{:?}", log.lock().unwrap());
    assert!(t.notes().3.iter().any(|l| l.contains("power=off")));
}

#[test]
fn a_service_becomes_running_and_stops_on_request() {
    let mut s = Settings::default();
    s.ros_setup = setup_file();
    let (t, _) = make(&SERVICE);
    t.start(&s).unwrap();
    assert!(wait_for(|| t.state() == State::Running, 15.0));
    assert_eq!(t.notes().0, "hint seen");
    assert!(t.start(&s).is_err(), "cannot start twice");
    t.stop();
    assert!(wait_for(|| t.state() == State::Stopped, 15.0));
}

#[test]
fn a_service_that_ends_by_itself_has_failed() {
    let mut s = Settings::default();
    s.ros_setup = setup_file();
    let (t, _) = make(&DIES);
    t.start(&s).unwrap();
    assert!(wait_for(|| t.state() == State::Failed, 15.0));
    assert!(t.notes().0.contains("Ended unexpectedly"));
}

#[test]
fn a_missing_ros_setup_fails_the_start() {
    let mut s = Settings::default();
    s.ros_setup = "/missing/setup.bash".into();
    let (t, _) = make(&SERVICE);
    t.start(&s).unwrap();
    assert!(wait_for(|| t.state() == State::Failed, 15.0));
}

#[test]
fn leftovers_are_found_only_while_alive_and_not_reused() {
    init();
    assert!(crate::state::find_leftovers().is_empty());
    use std::os::unix::process::CommandExt;
    let mut cmd = std::process::Command::new("sleep");
    cmd.arg("30").process_group(0);
    let mut child = cmd.spawn().unwrap();
    let pgid = child.id() as i32;
    crate::state::write_state("relay", pgid, proc_start_ticks(pgid), &[]);
    assert_eq!(crate::state::find_leftovers().get("relay"), Some(&pgid));
    crate::state::write_state("relay", pgid, Some(1), &[]); // a different start time: a reused pid
    assert!(crate::state::find_leftovers().is_empty());
    child.kill().unwrap();
    child.wait().unwrap();
    crate::state::clear_state("relay");
}
