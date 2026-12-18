//! Tasks: what each button runs, when it counts as ready, what its log lines mean, and the rules
//! that stop conflicting tasks being started together.
use crate::net::{local_ipv4_addresses, ping_host, ros_command, child_env, valid_ipv4};
use crate::process::{Grace, ManagedProcess};
use crate::settings::{expanduser, Settings};
use crate::state;
use regex::Regex;
use std::collections::{BTreeSet, VecDeque};
use std::path::Path;
use std::sync::{Arc, Mutex};
use std::time::Instant;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    Stopped,
    Starting,
    Running,
    Stopping,
    Failed,
}

impl State {
    pub fn text(self) -> &'static str {
        match self {
            State::Stopped => "Stopped",
            State::Starting => "Starting...",
            State::Running => "Running",
            State::Stopping => "Stopping...",
            State::Failed => "Failed",
        }
    }
    pub fn active(self) -> bool {
        matches!(self, State::Starting | State::Running | State::Stopping)
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct RobotStatus {
    pub power: String,
    pub mode: String,
    pub state: String,
}

pub fn parse_robot_status(line: &str) -> Option<RobotStatus> {
    let re = Regex::new(r"power=(\S+) mode=(\S+) state=(\S+)").unwrap();
    let c = re.captures(line)?;
    Some(RobotStatus { power: c[1].into(), mode: c[2].into(), state: c[3].into() })
}

pub enum Kind {
    Line(String),
    State(State),
    Status(RobotStatus),
}
pub struct TaskEvent {
    pub key: &'static str,
    pub kind: Kind,
}

pub struct TaskSpec {
    pub key: &'static str,
    pub title: &'static str,
    pub description: &'static str,
    pub build: fn(&Settings) -> Vec<String>,
    pub ready_re: &'static str,
    pub ready_timeout: f64,
    pub not_ready_text: &'static str,
    pub grace: Grace,
    pub oneshot: bool,
    pub hints: &'static [(&'static str, &'static str)],
}

fn s(v: &[&str]) -> Vec<String> {
    v.iter().map(|x| x.to_string()).collect()
}
fn flag(b: bool) -> &'static str {
    if b { "true" } else { "false" }
}

fn mirror(c: &Settings) -> Vec<String> {
    let mut v = s(&["ros2", "launch", "rokae_hardware", "real_robot_mirror.launch.py"]);
    v.push(format!("robot_ip:={}", c.robot_ip));
    v.push(format!("robot_type:={}", c.robot_type));
    v.push(format!("dof:={}", c.dof));
    v.push(format!("rviz:={}", flag(c.rviz)));
    v
}

fn moveit(c: &Settings) -> Vec<String> {
    let mut v = s(&["ros2", "launch", "rokae_hardware", "rokae_moveit_launch.py"]);
    v.push(format!("robot_type:={}", c.robot_type));
    if c.fake_hardware {
        // simulated arm: nothing connects to the robot
        v.push("use_fake_hardware:=true".into());
    } else {
        v.push("use_fake_hardware:=false".into());
        v.push(format!("robot_ip:={}", c.robot_ip));
        v.push(format!("local_ip:={}", c.local_ip));
    }
    v.push(format!("rviz:={}", flag(c.rviz)));
    v
}

fn relay(_: &Settings) -> Vec<String> {
    s(&["ros2", "run", "rokae_isaac_sim", "real_to_isaac_relay.py"])
}

fn manual(c: &Settings) -> Vec<String> {
    let mut v = s(&["ros2", "run", "rokae_hardware", "robot_set_manual"]);
    v.push(c.robot_ip.clone());
    v.push(c.local_ip.clone());
    v.push("--yes".into());
    v
}

const NETWORK_HINT: (&str, &str) = (
    r"Robot instantiation failed|network connection|could not connect",
    "Cannot connect to the robot: check the cable, robot_ip and that local_ip is this PC's address on the robot network.",
);
const ESTOP_HINT: (&str, &str) = (
    r"EStop|E-STOP|estop",
    "The robot is in emergency stop. Release it and clear it on the pendant, then start again.",
);

pub const TASK_KEYS: [&str; 4] = ["mirror", "relay", "moveit", "manual"];

pub static SPECS: [TaskSpec; 4] = [
    TaskSpec {
        key: "mirror", title: "Mirror (read-only)",
        description: "Shows the real arm in RViz and publishes /real_joint_states. Sends no commands.",
        build: mirror, ready_re: r"Connected: model=", ready_timeout: 20.0,
        not_ready_text: "No answer from the robot. Check the cable and robot IP.",
        grace: (10.0, 5.0, 3.0), oneshot: false, hints: &[NETWORK_HINT, ESTOP_HINT],
    },
    TaskSpec {
        key: "relay", title: "Relay to Isaac Sim",
        description: "Copies /real_joint_states to /isaac_joint_commands for the simulator.",
        build: relay, ready_re: r"relaying", ready_timeout: 15.0,
        not_ready_text: "No joint states yet. Start the mirror and check the Fast DDS tab.",
        grace: (5.0, 3.0, 2.0), oneshot: false, hints: &[],
    },
    TaskSpec {
        key: "moveit", title: "MoveIt control (moves the arm)",
        description: "Starts MoveIt and RViz. With fake hardware (default) the arm is simulated. With it off, CONTROLS the real arm: powers it on; on stop selects manual mode, then powers it off.",
        build: moveit, ready_re: r"You can start planning now", ready_timeout: 90.0,
        not_ready_text: "Still starting. If the log shows a network error, check the robot IP and local IP.",
        grace: (25.0, 8.0, 3.0), oneshot: false, hints: &[NETWORK_HINT, ESTOP_HINT],
    },
    TaskSpec {
        key: "manual", title: "Set manual mode and power off",
        description: "Stops motion control, selects manual mode, then powers the drives off.",
        build: manual, ready_re: r"Before:", ready_timeout: 30.0,
        not_ready_text: "No answer from the robot yet...",
        grace: (10.0, 5.0, 3.0), oneshot: true, hints: &[NETWORK_HINT],
    },
];

pub fn spec(key: &str) -> &'static TaskSpec {
    SPECS.iter().find(|x| x.key == key).expect("unknown task key")
}

// ------------------------------------------------------------------------------------------
pub struct Inner {
    pub state: State,
    pub mp: Option<Arc<ManagedProcess>>,
    pub started_at: Instant,
    pub warning: String,
    pub hint: String,
    pub last_result: String,
    pub tail: VecDeque<String>,
}

/// State of one button. Thread safe: lines and exits arrive from reader threads.
pub struct Task {
    pub spec: &'static TaskSpec,
    pub inner: Mutex<Inner>,
    on_event: Arc<dyn Fn(TaskEvent) + Send + Sync>,
    ready: Regex,
    hints: Vec<(Regex, &'static str)>,
}

impl Task {
    pub fn new(spec: &'static TaskSpec, on_event: Arc<dyn Fn(TaskEvent) + Send + Sync>) -> Arc<Task> {
        Arc::new(Task {
            spec,
            inner: Mutex::new(Inner {
                state: State::Stopped, mp: None, started_at: Instant::now(), warning: String::new(),
                hint: String::new(), last_result: String::new(), tail: VecDeque::new(),
            }),
            on_event,
            ready: Regex::new(spec.ready_re).unwrap(),
            hints: spec.hints.iter().map(|(rx, msg)| (Regex::new(&format!("(?i){}", rx)).unwrap(), *msg)).collect(),
        })
    }

    pub fn state(&self) -> State {
        self.inner.lock().unwrap().state
    }
    pub fn active(&self) -> bool {
        self.state().active()
    }
    pub fn pgid(&self) -> Option<i32> {
        self.inner.lock().unwrap().mp.as_ref().map(|m| m.pgid)
    }
    pub fn notes(&self) -> (String, String, String, Vec<String>) {
        let g = self.inner.lock().unwrap();
        (g.hint.clone(), g.warning.clone(), g.last_result.clone(), g.tail.iter().cloned().collect())
    }

    fn set(&self, state: State) {
        self.inner.lock().unwrap().state = state;
        (self.on_event)(TaskEvent { key: self.spec.key, kind: Kind::State(state) });
    }

    pub fn start(self: &Arc<Self>, settings: &Settings) -> Result<(), String> {
        {
            let mut g = self.inner.lock().unwrap();
            if g.state.active() {
                return Err(format!("{} is already running", self.spec.key));
            }
            g.warning.clear();
            g.hint.clear();
            g.last_result.clear();
            g.tail.clear();
            g.started_at = Instant::now();
        }
        let argv = ros_command(settings, &(self.spec.build)(settings));
        self.set(State::Starting);
        let (a, b) = (self.clone(), self.clone());
        let started = ManagedProcess::start(
            &argv,
            child_env(settings, None),
            Arc::new(move |line| a.on_line(line)),
            Arc::new(move |rc, level| b.on_exit(rc, level)),
            self.spec.grace,
        );
        match started {
            Ok(mp) => {
                state::write_state(self.spec.key, mp.pgid, mp.start_ticks, &argv);
                self.inner.lock().unwrap().mp = Some(mp);
                Ok(())
            }
            Err(e) => {
                self.inner.lock().unwrap().hint = format!("Could not start: {}", e);
                self.set(State::Failed);
                Ok(())
            }
        }
    }

    pub fn stop(&self) {
        let mp = {
            let g = self.inner.lock().unwrap();
            if !g.state.active() { return; }
            g.mp.clone()
        };
        let Some(mp) = mp else { return };
        self.set(State::Stopping);
        mp.stop();
    }

    fn on_line(&self, line: String) {
        (self.on_event)(TaskEvent { key: self.spec.key, kind: Kind::Line(line.clone()) });
        let mut became_ready = false;
        {
            let mut g = self.inner.lock().unwrap();
            if !line.trim().is_empty() {
                if g.tail.len() == 6 { g.tail.pop_front(); }
                g.tail.push_back(line.clone());
            }
            if g.state == State::Starting && self.ready.is_match(&line) {
                g.warning.clear();
                became_ready = true;
            }
            if let Some((_, msg)) = self.hints.iter().find(|(rx, _)| rx.is_match(&line)) {
                g.hint = (*msg).to_string();
            }
        }
        if became_ready {
            self.set(State::Running);
        }
        if let Some(st) = parse_robot_status(&line) {
            (self.on_event)(TaskEvent { key: self.spec.key, kind: Kind::Status(st) });
        }
    }

    fn on_exit(&self, rc: i32, kill_level: Option<i32>) {
        state::clear_state(self.spec.key);
        let requested = self.state() == State::Stopping;
        let result = self.result_text(rc, kill_level);
        let ok = if kill_level == Some(-1) {
            false // something survived SIGKILL
        } else if requested {
            true // we asked for it, however it ended
        } else if self.spec.oneshot {
            rc == 0
        } else {
            false // a service must not end by itself
        };
        {
            let mut g = self.inner.lock().unwrap();
            g.last_result = result;
            if !ok && g.hint.is_empty() {
                g.hint = format!("Ended unexpectedly (exit code {}).", rc);
            }
            g.mp = None;
        }
        self.set(if ok { State::Stopped } else { State::Failed });
    }

    fn result_text(&self, rc: i32, kill_level: Option<i32>) -> String {
        match kill_level {
            Some(l @ (1 | 2)) => {
                let word = if l == 1 { "SIGTERM" } else { "SIGKILL" };
                let extra = if self.spec.key == "moveit" { " The arm may still be powered: use Set manual mode." } else { "" };
                format!("Did not stop on its own, ended with {}.{}", word, extra)
            }
            Some(-1) => "Processes are still alive after SIGKILL.".into(),
            _ => format!("Exit code {}.", rc),
        }
    }

    /// Called about once a second from the GUI: flags a start that is taking too long.
    pub fn poll_health(&self) {
        let changed = {
            let mut g = self.inner.lock().unwrap();
            if g.state == State::Starting && g.started_at.elapsed().as_secs_f64() > self.spec.ready_timeout && g.warning.is_empty() {
                g.warning = self.spec.not_ready_text.to_string();
                true
            } else {
                false
            }
        };
        if changed {
            self.set(State::Starting);
        }
    }
}

// ------------------------------------------------------------------------------------------
// Rules before starting
// ------------------------------------------------------------------------------------------
/// (errors, warnings) for starting `key` while the tasks in `running` are active. Pure, no network.
pub fn check_start(key: &str, running: &BTreeSet<String>, c: &Settings) -> (Vec<String>, Vec<String>) {
    let (mut errors, mut warnings): (Vec<String>, Vec<String>) = (vec![], vec![]);
    let fake = key == "moveit" && c.fake_hardware; // simulated MoveIt never touches the robot
    let needs_robot = matches!(key, "mirror" | "moveit" | "manual") && !fake;
    if needs_robot && !valid_ipv4(&c.robot_ip) {
        errors.push(format!("Robot IP {:?} is not a valid IPv4 address.", c.robot_ip));
    }
    if matches!(key, "moveit" | "manual") && !fake && !valid_ipv4(&c.local_ip) {
        errors.push(format!("Local IP {:?} is not a valid IPv4 address.", c.local_ip));
    }
    let has = |k: &str| running.contains(k);
    if has(key) {
        errors.push(format!("{} is already running.", spec(key).title));
    }
    if key == "moveit" && !fake && has("mirror") {
        errors.push("Stop the mirror first: two programs would hold connections to the arm.".into());
    }
    if key == "mirror" && has("moveit") && !c.fake_hardware {
        errors.push("Stop MoveIt first: two programs would hold connections to the arm.".into());
    }
    if key == "manual" && has("moveit") && !c.fake_hardware {
        errors.push("Stop MoveIt first. It holds the real-time connection and would fight this.".into());
    }
    if key == "relay" && !has("mirror") {
        warnings.push("The mirror is not running, so /real_joint_states may have no publisher.".into());
    }
    if key == "moveit" && has("relay") && !fake {
        warnings.push("The relay is running but MoveIt does not publish /real_joint_states.".into());
    }
    if c.dds_mode == "unicast" {
        if c.peers().is_empty() {
            errors.push("Fast DDS is set to unicast but no peer IP is entered (Fast DDS tab).".into());
        } else if !expanduser(&c.profile_path).is_file() {
            errors.push("The Fast DDS profile file does not exist yet: press Apply on the Fast DDS tab.".into());
        }
    }
    if !Path::new(&c.ros_setup).is_file() {
        errors.push(format!("ROS setup file not found: {}", c.ros_setup));
    }
    if !Path::new(&c.ws_setup).is_file() {
        warnings.push(format!("Workspace setup not found ({}): rokae packages may not be found.", c.ws_setup));
    }
    (errors, warnings)
}

/// (errors, warnings) from quick network checks: this PC has local_ip, the robot answers a ping.
pub fn preflight_network(key: &str, c: &Settings) -> (Vec<String>, Vec<String>) {
    let (mut errors, mut warnings): (Vec<String>, Vec<String>) = (vec![], vec![]);
    if key == "moveit" && c.fake_hardware {
        return (errors, warnings); // nothing to reach
    }
    if matches!(key, "moveit" | "manual") {
        let mine: Vec<String> = local_ipv4_addresses().into_iter().map(|(_, ip)| ip).collect();
        if !mine.contains(&c.local_ip) {
            errors.push(format!(
                "Local IP {} is not an address of this PC (found: {}). This is the usual reason the robot connection fails. Fix the cable or the Local IP setting.",
                c.local_ip, if mine.is_empty() { "none".to_string() } else { mine.join(", ") }
            ));
        }
    }
    if matches!(key, "mirror" | "moveit" | "manual") && !ping_host(&c.robot_ip, 2) {
        warnings.push(format!("The robot at {} does not answer a ping. It may be off, unplugged, or on another network.", c.robot_ip));
    }
    (errors, warnings)
}
