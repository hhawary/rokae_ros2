//! Addresses and Fast DDS helpers: this PC's addresses, the unicast profile, ping and topic checks.
use crate::settings::{expanduser, Settings};
use std::collections::HashMap;
use std::net::Ipv4Addr;
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};

pub fn valid_ipv4(text: &str) -> bool {
    text.trim().parse::<Ipv4Addr>().is_ok()
}

/// [(interface, address)] for this machine, loopback left out.
pub fn local_ipv4_addresses() -> Vec<(String, String)> {
    let mut found: Vec<(String, String)> = Vec::new();
    unsafe {
        let mut ifap: *mut libc::ifaddrs = std::ptr::null_mut();
        if libc::getifaddrs(&mut ifap) != 0 {
            return found;
        }
        let mut cur = ifap;
        while !cur.is_null() {
            let ifa = &*cur;
            if !ifa.ifa_addr.is_null() && (*ifa.ifa_addr).sa_family as i32 == libc::AF_INET {
                let sin = &*(ifa.ifa_addr as *const libc::sockaddr_in);
                let ip = Ipv4Addr::from(u32::from_be(sin.sin_addr.s_addr));
                let name = std::ffi::CStr::from_ptr(ifa.ifa_name).to_string_lossy().into_owned();
                if !ip.is_loopback() && !found.iter().any(|(n, a)| *n == name && *a == ip.to_string()) {
                    found.push((name, ip.to_string()));
                }
            }
            cur = ifa.ifa_next;
        }
        libc::freeifaddrs(ifap);
    }
    found
}

/// The local address that shares the longest prefix with the peer (the one on its network).
pub fn best_local_address(peer: &str, addresses: &[(String, String)]) -> Option<(String, String)> {
    let peer: Ipv4Addr = peer.trim().parse().ok()?;
    let peer_int = u32::from(peer);
    let mut best: Option<(String, String)> = None;
    let mut best_bits = -1i32;
    for (name, ip) in addresses {
        let Ok(a) = ip.parse::<Ipv4Addr>() else { continue };
        let bits = (peer_int ^ u32::from(a)).leading_zeros() as i32;
        if bits > best_bits {
            best_bits = bits;
            best = Some((name.clone(), ip.clone()));
        }
    }
    best
}

/// Fast DDS unicast profile, same layout as rokae_isaac_sim's template.
pub fn render_profile(peers: &[String], comment: &str) -> Result<String, String> {
    for p in peers {
        if !valid_ipv4(p) {
            return Err(format!("not an IPv4 address: {:?}", p));
        }
    }
    let lines: Vec<String> = peers
        .iter()
        .map(|p| format!("          <locator><udpv4><address>{}</address></udpv4></locator>", p.trim()))
        .collect();
    let note = if comment.is_empty() { String::new() } else { format!("<!-- {} -->\n", comment) };
    Ok(format!(
        "<?xml version=\"1.0\" encoding=\"UTF-8\" ?>\n{note}\
<profiles xmlns=\"http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles\">\n\
  <participant profile_name=\"unicast_peers\" is_default_profile=\"true\">\n\
    <rtps>\n      <builtin>\n        <initialPeersList>\n\
          <!-- multicast and loopback keep processes on this machine finding each other -->\n\
          <locator><udpv4><address>239.255.0.1</address></udpv4></locator>\n\
          <locator><udpv4><address>127.0.0.1</address></udpv4></locator>\n\
{lines}\n\
        </initialPeersList>\n      </builtin>\n    </rtps>\n  </participant>\n</profiles>\n",
        lines = lines.join("\n")
    ))
}

/// Tags must open and close in order: a cheap check that we never write a file Fast DDS cannot read.
fn well_formed(xml: &str) -> bool {
    let mut stack: Vec<String> = Vec::new();
    let mut rest = xml;
    while let Some(i) = rest.find('<') {
        rest = &rest[i..];
        if rest.starts_with("<!--") {
            match rest.find("-->") {
                Some(j) => rest = &rest[j + 3..],
                None => return false,
            }
            continue;
        }
        let Some(j) = rest.find('>') else { return false };
        let tag = &rest[1..j];
        rest = &rest[j + 1..];
        if tag.starts_with('?') || tag.ends_with('/') {
            continue;
        }
        if let Some(name) = tag.strip_prefix('/') {
            if stack.pop().as_deref() != Some(name.trim()) {
                return false;
            }
        } else {
            stack.push(tag.split_whitespace().next().unwrap_or("").to_string());
        }
    }
    stack.is_empty()
}

pub fn write_profile(path: &str, text: &str) -> Result<PathBuf, String> {
    if !well_formed(text) {
        return Err("refusing to write a profile that is not well-formed XML".into());
    }
    let path = expanduser(path);
    if let Some(dir) = path.parent() {
        std::fs::create_dir_all(dir).map_err(|e| e.to_string())?;
    }
    let tmp = path.with_file_name(format!("{}.tmp", path.file_name().and_then(|n| n.to_str()).unwrap_or("profile")));
    std::fs::write(&tmp, text).map_err(|e| e.to_string())?;
    std::fs::rename(&tmp, &path).map_err(|e| e.to_string())?;
    Ok(path)
}

/// In unicast mode, (re)write the profile from the settings so file and settings always agree.
pub fn ensure_profile(s: &Settings) -> Result<Option<PathBuf>, String> {
    if s.dds_mode != "unicast" {
        return Ok(None);
    }
    let text = render_profile(&s.peers(), "")?;
    write_profile(&s.profile_path, &text).map(Some)
}

/// Environment for every ROS child: domain and Fast DDS profile follow the settings exactly.
pub fn child_env(s: &Settings, base: Option<HashMap<String, String>>) -> HashMap<String, String> {
    let mut env: HashMap<String, String> = base.unwrap_or_else(|| std::env::vars().collect());
    env.insert("ROS_DOMAIN_ID".into(), s.ros_domain_id.to_string());
    env.insert("PYTHONUNBUFFERED".into(), "1".into());
    env.insert("RCUTILS_LOGGING_BUFFERED_STREAM".into(), "0".into());
    env.insert("RCUTILS_COLORIZED_OUTPUT".into(), "0".into());
    for var in ["FASTRTPS_DEFAULT_PROFILES_FILE", "FASTDDS_DEFAULT_PROFILES_FILE"] {
        env.remove(var);
        if s.dds_mode == "unicast" {
            env.insert(var.into(), expanduser(&s.profile_path).to_string_lossy().into_owned());
        }
    }
    env
}

/// Wrap a ROS command so it runs with ROS and the workspace sourced.
pub fn ros_command(s: &Settings, argv: &[String]) -> Vec<String> {
    let script = "source \"$1\" || exit 90; if [ -n \"$2\" ]; then source \"$2\" || exit 91; fi; shift 2; exec \"$@\"";
    let ws = if Path::new(&s.ws_setup).is_file() { s.ws_setup.clone() } else { String::new() };
    let mut v: Vec<String> = ["bash", "-c", script, "_"].iter().map(|x| x.to_string()).collect();
    v.push(s.ros_setup.clone());
    v.push(ws);
    v.extend(argv.iter().cloned());
    v
}

pub fn ping_host(ip: &str, timeout: u32) -> bool {
    Command::new("ping")
        .args(["-c", "1", "-W", &timeout.to_string(), ip])
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .status()
        .map(|s| s.success())
        .unwrap_or(false)
}

fn run_ros(s: &Settings, argv: &[&str], timeout: u32) -> Result<(i32, String, String), String> {
    let inner: Vec<String> = argv.iter().map(|x| x.to_string()).collect();
    let mut cmd_line = vec!["timeout".to_string(), timeout.to_string()];
    cmd_line.extend(ros_command(s, &inner));
    let out = Command::new(&cmd_line[0])
        .args(&cmd_line[1..])
        .env_clear()
        .envs(child_env(s, None))
        .stdin(Stdio::null())
        .output()
        .map_err(|e| e.to_string())?;
    let rc = out.status.code().unwrap_or(-1);
    if rc == 124 {
        return Err("timed out".into());
    }
    Ok((rc, String::from_utf8_lossy(&out.stdout).into_owned(), String::from_utf8_lossy(&out.stderr).into_owned()))
}

/// Topics this PC can see with the current DDS settings. Skips the ros2 daemon, which caches the graph.
pub fn discover_topics(s: &Settings, spin_time: u32) -> Result<Vec<String>, String> {
    let st = spin_time.to_string();
    let (rc, out, err) = run_ros(s, &["ros2", "topic", "list", "--no-daemon", "--spin-time", &st], spin_time + 25)?;
    if rc != 0 {
        let text = if err.trim().is_empty() { out } else { err };
        let t = text.trim();
        return Err(t.chars().rev().take(300).collect::<Vec<_>>().into_iter().rev().collect());
    }
    Ok(out.split_whitespace().filter(|t| t.starts_with('/')).map(String::from).collect())
}

/// Stop the ros2 daemon so the next ros2 command starts one with the new settings.
pub fn restart_daemon(s: &Settings) {
    let _ = run_ros(s, &["ros2", "daemon", "stop"], 20);
}
