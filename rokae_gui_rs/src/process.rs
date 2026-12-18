//! One child process in its own process group, stopped SIGINT -> SIGTERM -> SIGKILL.
use regex::Regex;
use std::collections::HashMap;
use std::io::{BufRead, BufReader};
use std::os::unix::process::CommandExt;
use std::process::{Command, Stdio};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc;
use std::sync::{Arc, Mutex, OnceLock};
use std::time::{Duration, Instant};

pub type Grace = (f64, f64, f64);

fn ansi() -> &'static Regex {
    static RE: OnceLock<Regex> = OnceLock::new();
    RE.get_or_init(|| Regex::new(r"\x1b\[[0-9;]*[A-Za-z]").unwrap())
}

pub fn group_alive(pgid: i32) -> bool {
    unsafe {
        if libc::killpg(pgid, 0) == 0 {
            return true;
        }
        std::io::Error::last_os_error().raw_os_error() == Some(libc::EPERM)
    }
}

pub fn wait_group_gone(pgid: i32, timeout: f64) -> bool {
    let end = Instant::now() + Duration::from_secs_f64(timeout);
    while Instant::now() < end {
        if !group_alive(pgid) {
            return true;
        }
        std::thread::sleep(Duration::from_millis(100));
    }
    !group_alive(pgid)
}

/// Start time of a process in clock ticks since boot, to tell it from a later process with the same id.
pub fn proc_start_ticks(pid: i32) -> Option<u64> {
    let stat = std::fs::read_to_string(format!("/proc/{}/stat", pid)).ok()?;
    let after = &stat[stat.rfind(')')? + 2..];
    after.split_whitespace().nth(19)?.parse().ok()
}

/// SIGINT, then SIGTERM, then SIGKILL on a whole process group. Returns the level used (0, 1 or 2)
/// or -1 if something is still alive afterwards.
pub fn stop_group(pgid: i32, grace_int: f64, grace_term: f64, grace_kill: f64) -> i32 {
    for (level, sig, wait) in [(0, libc::SIGINT, grace_int), (1, libc::SIGTERM, grace_term), (2, libc::SIGKILL, grace_kill)] {
        unsafe {
            if libc::killpg(pgid, sig) != 0 && std::io::Error::last_os_error().raw_os_error() == Some(libc::ESRCH) {
                return level;
            }
        }
        if wait_group_gone(pgid, wait) {
            return level;
        }
    }
    -1
}

type LineFn = Arc<dyn Fn(String) + Send + Sync>;
type ExitFn = Arc<dyn Fn(i32, Option<i32>) + Send + Sync>;

pub struct ManagedProcess {
    pub pgid: i32,
    pub start_ticks: Option<u64>,
    grace: Grace,
    stopping: AtomicBool,
    kill_level: Arc<Mutex<Option<i32>>>,
    stopper_done: Mutex<Option<mpsc::Sender<()>>>,
}

impl ManagedProcess {
    /// Output lines (stdout and stderr merged) go to on_line, the end to on_exit(returncode, kill_level).
    pub fn start(argv: &[String], env: HashMap<String, String>, on_line: LineFn, on_exit: ExitFn, grace: Grace) -> std::io::Result<Arc<ManagedProcess>> {
        let (reader, writer) = std::io::pipe()?;
        let mut cmd = Command::new(&argv[0]);
        cmd.args(&argv[1..])
            .env_clear()
            .envs(env)
            .stdin(Stdio::null())
            .stdout(writer.try_clone()?)
            .stderr(writer)
            .process_group(0); // own group, so the whole tree can be signalled
        let mut child = cmd.spawn()?;
        drop(cmd); // closes our copy of the write end: the reader sees EOF when the children are gone
        let pgid = child.id() as i32;
        let (done_tx, done_rx) = mpsc::channel::<()>();
        let mp = Arc::new(ManagedProcess {
            pgid,
            start_ticks: proc_start_ticks(pgid),
            grace,
            stopping: AtomicBool::new(false),
            kill_level: Arc::new(Mutex::new(None)),
            stopper_done: Mutex::new(Some(done_tx)),
        });

        let (reader_done_tx, reader_done_rx) = mpsc::channel::<()>();
        std::thread::spawn(move || {
            let mut r = BufReader::new(reader);
            let mut buf = Vec::new();
            while let Ok(n) = r.read_until(b'\n', &mut buf) {
                if n == 0 {
                    break;
                }
                let line = String::from_utf8_lossy(&buf).trim_end_matches(['\n', '\r']).to_string();
                on_line(ansi().replace_all(&line, "").into_owned());
                buf.clear();
            }
            let _ = reader_done_tx.send(());
        });

        let mp2 = mp.clone();
        let (stopper_rx_timeout, g) = (grace.0 + grace.1 + grace.2 + 5.0, grace);
        std::thread::spawn(move || {
            // Waits for the leader, not for the pipe: a child that outlives it keeps the pipe open.
            let rc = match child.wait() {
                Ok(st) => st.code().unwrap_or_else(|| 128 + std::os::unix::process::ExitStatusExt::signal(&st).unwrap_or(0)),
                Err(_) => -1,
            };
            if mp2.stopping.load(Ordering::SeqCst) {
                let _ = done_rx.recv_timeout(Duration::from_secs_f64(stopper_rx_timeout)); // the stopper owns the group
            } else {
                *mp2.kill_level.lock().unwrap() = None;
                stop_group(pgid, 1.0, 1.0, 1.0); // the leader died on its own: clean up its group
            }
            let _ = reader_done_rx.recv_timeout(Duration::from_secs(3)); // let the last lines through
            let _ = g;
            let level = *mp2.kill_level.lock().unwrap();
            on_exit(rc, level);
        });
        Ok(mp)
    }

    /// Ask the group to stop and return at once; on_exit reports when it is gone.
    pub fn stop(self: &Arc<Self>) {
        if self.stopping.swap(true, Ordering::SeqCst) {
            return;
        }
        let me = self.clone();
        std::thread::spawn(move || {
            let level = stop_group(me.pgid, me.grace.0, me.grace.1, me.grace.2);
            *me.kill_level.lock().unwrap() = Some(level);
            if let Some(tx) = me.stopper_done.lock().unwrap().take() {
                let _ = tx.send(());
            }
        });
    }
}
