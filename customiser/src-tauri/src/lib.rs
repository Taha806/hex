// Hex Customiser: talks to a physical Hex over his USB-C serial port (115200 baud, one command per line; see
// firmware/main/link.h and wallclock.h). One background thread finds him, says hello, then reads his lines:
// answers ("@hex ...") go to the page as "hex" events, everything else (his log shares the port) as "log".
// The page sends commands with link_send.

use std::io::{Read, Write};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

use serialport::{SerialPort, SerialPortType};
use tauri::{AppHandle, Emitter, Manager, State};

const ESPRESSIF_VID: u16 = 0x303a;

/// HEX_TRACE=1: every line to and from him, on stderr.
fn trace(dir: &str, line: &str) {
    if std::env::var_os("HEX_TRACE").is_some() {
        eprintln!("{dir} {line}");
    }
}

#[derive(Clone, Default, serde::Serialize)]
struct Status {
    connected: bool,
    port: Option<String>,
    /// Why he isn't connected, if there's something to say (e.g. another app has the port).
    problem: Option<String>,
}

#[derive(Default)]
struct Link {
    writer: Mutex<Option<Box<dyn SerialPort>>>,
    status: Mutex<Status>,
}

type Shared = Arc<Link>;

fn set_status(app: &AppHandle, link: &Shared, s: Status) {
    *link.status.lock().unwrap() = s.clone();
    let _ = app.emit("link", s);
}

/// Ports that could be Hex: Espressif's USB (the ESP32-S3's own USB serial), best first.
fn candidates() -> Vec<String> {
    let mut out = Vec::new();
    for p in serialport::available_ports().unwrap_or_default() {
        let name = p.port_name;
        if cfg!(target_os = "macos") && name.starts_with("/dev/tty.") {
            continue; // (the cu.* twin is the one to use)
        }
        let ok = match &p.port_type {
            SerialPortType::UsbPort(u) => u.vid == ESPRESSIF_VID,
            _ => name.contains("usbmodem") || name.contains("ttyACM"),
        };
        if ok {
            out.push(name);
        }
    }
    out.sort();
    out
}

/// Opens the port without resetting the board: RTS asserted while DTR isn't is what resets the ESP32-S3,
/// so let go of RTS first (like `idf.py monitor --no-reset`).
fn open(path: &str) -> serialport::Result<Box<dyn SerialPort>> {
    let mut p = serialport::new(path, 115200).timeout(Duration::from_millis(100)).open()?;
    let _ = p.write_request_to_send(false);
    let _ = p.write_data_terminal_ready(false);
    Ok(p)
}

/// Splits what comes in into lines, without colour codes or carriage returns.
#[derive(Default)]
struct Lines(Vec<u8>);
impl Lines {
    fn push(&mut self, bytes: &[u8], mut each: impl FnMut(String)) {
        for &b in bytes {
            if b == b'\n' {
                let raw = String::from_utf8_lossy(&self.0).into_owned();
                self.0.clear();
                let line = strip_ansi(&raw).trim_end_matches('\r').to_string();
                if !line.is_empty() {
                    each(line);
                }
            } else if self.0.len() < 4096 {
                self.0.push(b);
            }
        }
    }
}

fn strip_ansi(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    let mut it = s.chars().peekable();
    while let Some(c) = it.next() {
        if c == '\x1b' {
            if it.peek() == Some(&'[') {
                it.next();
                for d in it.by_ref() {
                    if d.is_ascii_alphabetic() {
                        break;
                    }
                }
            }
            continue;
        }
        out.push(c);
    }
    out
}

/// Says hello and waits for "@hex hello" (asks again now and then: he may be restarting).
fn handshake(port: &mut Box<dyn SerialPort>) -> bool {
    let _ = port.clear(serialport::ClearBuffer::Input);
    let start = Instant::now();
    let mut asked = Instant::now() - Duration::from_secs(10);
    let mut lines = Lines::default();
    let mut buf = [0u8; 512];
    let mut found = false;
    while !found && start.elapsed() < Duration::from_millis(3500) {
        if asked.elapsed() > Duration::from_millis(700) {
            if port.write_all(b"\nhello\n").is_err() {
                return false;
            }
            asked = Instant::now();
        }
        match port.read(&mut buf) {
            Ok(n) => lines.push(&buf[..n], |l| found |= l.contains("@hex hello")),
            Err(e) if e.kind() == std::io::ErrorKind::TimedOut => {}
            Err(_) => return false,
        }
    }
    found
}

fn run_link(app: AppHandle, link: Shared) {
    loop {
        let ports = candidates();
        if ports.is_empty() {
            let had_problem = link.status.lock().unwrap().problem.is_some();
            if had_problem || link.status.lock().unwrap().connected {
                set_status(&app, &link, Status::default());
            }
        }
        for path in ports {
            let mut port = match open(&path) {
                Ok(p) => p,
                Err(e) => {
                    let d = e.description.to_lowercase();
                    let busy = d.contains("busy") || d.contains("denied") || d.contains("in use");
                    let problem = if busy {
                        format!("{path} is busy: quit the Hex Mac app (or any serial monitor) and he'll connect")
                    } else {
                        format!("couldn't open {path}: {}", e.description)
                    };
                    set_status(&app, &link, Status { connected: false, port: None, problem: Some(problem) });
                    continue;
                }
            };
            if !handshake(&mut port) {
                continue;
            }
            *link.writer.lock().unwrap() = port.try_clone().ok();
            set_status(&app, &link, Status { connected: true, port: Some(path.clone()), problem: None });
            read_until_gone(&app, &mut port, &path);
            *link.writer.lock().unwrap() = None;
            set_status(&app, &link, Status::default());
            break;
        }
        thread::sleep(Duration::from_millis(1200));
    }
}

fn read_until_gone(app: &AppHandle, port: &mut Box<dyn SerialPort>, path: &str) {
    let mut lines = Lines::default();
    let mut buf = [0u8; 1024];
    let mut checked = Instant::now();
    loop {
        match port.read(&mut buf) {
            Ok(0) => thread::sleep(Duration::from_millis(20)),
            Ok(n) => lines.push(&buf[..n], |l| match { trace("<", &l); l.find("@hex ") } {
                Some(i) => {
                    let _ = app.emit("hex", l[i + 5..].to_string());
                }
                None => {
                    let _ = app.emit("log", l);
                }
            }),
            Err(e) if e.kind() == std::io::ErrorKind::TimedOut => {}
            Err(_) => return,
        }
        if checked.elapsed() > Duration::from_secs(2) {
            checked = Instant::now();
            if !candidates().iter().any(|p| p == path) {
                return; // unplugged
            }
        }
    }
}

#[tauri::command]
fn link_status(link: State<Shared>) -> Status {
    link.status.lock().unwrap().clone()
}

#[tauri::command]
fn link_send(link: State<Shared>, line: String) -> Result<(), String> {
    let line: String = line.chars().filter(|c| *c != '\n' && *c != '\r').collect();
    trace(">", &line);
    let mut w = link.writer.lock().unwrap();
    let port = w.as_mut().ok_or("Hex isn't connected")?;
    port.write_all(format!("{line}\n").as_bytes()).map_err(|e| e.to_string())?;
    port.flush().map_err(|e| e.to_string())
}

#[derive(serde::Serialize)]
struct LocalClock {
    /// This computer's POSIX TZ rule, if it can tell (the page works one out otherwise).
    tz: Option<String>,
    /// The 24-hour choice in the system settings, if there's one (the page uses the locale otherwise).
    h24: Option<bool>,
}

/// The last line of a TZif v2+ zone file is its POSIX TZ rule, e.g. GMT0BST,M3.5.0/1,M10.5.0.
fn tz_rule() -> Option<String> {
    if cfg!(windows) {
        return None;
    }
    let data = std::fs::read("/etc/localtime").ok()?;
    if data.len() < 5 || &data[..4] != b"TZif" || data[4] < b'2' {
        return None;
    }
    let text = String::from_utf8_lossy(&data);
    let rule = text.trim_end_matches('\n').rsplit('\n').next()?.to_string();
    (!rule.is_empty() && !rule.contains(' ') && rule.is_ascii()).then_some(rule)
}

fn h24_setting() -> Option<bool> {
    #[cfg(target_os = "macos")]
    {
        let read = |key: &str| {
            std::process::Command::new("defaults")
                .args(["read", "-g", key])
                .output()
                .ok()
                .map(|o| String::from_utf8_lossy(&o.stdout).trim() == "1")
                .unwrap_or(false)
        };
        if read("AppleICUForce24HourTime") {
            return Some(true);
        }
        if read("AppleICUForce12HourTime") {
            return Some(false);
        }
    }
    #[cfg(windows)]
    {
        let out = std::process::Command::new("reg")
            .args(["query", r"HKCU\Control Panel\International", "/v", "sShortTime"])
            .output()
            .ok()?;
        let text = String::from_utf8_lossy(&out.stdout);
        let fmt = text.lines().find(|l| l.contains("sShortTime"))?.split_whitespace().last()?.to_string();
        return Some(fmt.contains('H'));
    }
    #[allow(unreachable_code)]
    None
}

#[tauri::command]
fn local_clock() -> LocalClock {
    LocalClock { tz: tz_rule(), h24: h24_setting() }
}

/// Saves an exported file into the Downloads folder (a webview can't download), not over one that's there:
/// gives back where it went.
#[tauri::command]
fn save_download(name: String, text: String) -> Result<String, String> {
    let home = std::env::var_os("HOME").or_else(|| std::env::var_os("USERPROFILE")).ok_or("no home folder")?;
    let dir = std::path::Path::new(&home).join("Downloads");
    std::fs::create_dir_all(&dir).map_err(|e| e.to_string())?;
    let clean: String = name.chars().map(|c| if c.is_alphanumeric() || "-_. ".contains(c) { c } else { '-' }).collect();
    let (stem, ext) = clean.rsplit_once('.').unwrap_or((clean.as_str(), "hexpack"));
    let mut path = dir.join(format!("{stem}.{ext}"));
    for i in 2..1000 {
        if !path.exists() {
            break;
        }
        path = dir.join(format!("{stem} {i}.{ext}"));
    }
    std::fs::write(&path, text).map_err(|e| e.to_string())?;
    Ok(path.display().to_string())
}

/// A page's errors, to the terminal the app was started from.
#[tauri::command]
fn log(text: String) {
    eprintln!("[page] {text}");
}

/// Updates: a newer release on GitHub, signed with the project's updater key (tauri.conf.json's pubkey). The page
/// asks at launch and every 4 hours; it offers the update, and installs it itself once the app is left alone.
#[tauri::command]
async fn update_check(app: AppHandle) -> Result<Option<String>, String> {
    use tauri_plugin_updater::UpdaterExt;
    let found = app.updater().map_err(|e| e.to_string())?.check().await.map_err(|e| e.to_string())?;
    Ok(found.map(|u| u.version))
}

/// Download and install the update, then start again as the new version.
#[tauri::command]
async fn update_install(app: AppHandle) -> Result<(), String> {
    use tauri_plugin_updater::UpdaterExt;
    let Some(update) = app.updater().map_err(|e| e.to_string())?.check().await.map_err(|e| e.to_string())? else {
        return Ok(());
    };
    update.download_and_install(|_, _| {}, || {}).await.map_err(|e| e.to_string())?;
    app.restart();
}

#[cfg_attr(mobile, tauri::mobile_entry_point)]
pub fn run() {
    let link: Shared = Arc::new(Link::default());
    tauri::Builder::default()
        .plugin(tauri_plugin_updater::Builder::new().build())
        .manage(link.clone())
        .invoke_handler(tauri::generate_handler![link_status, link_send, local_clock, log, save_download, update_check, update_install])
        .setup(move |app| {
            let handle = app.handle().clone();
            thread::spawn(move || run_link(handle, link));
            // (the page shows the window once it's drawn; this makes sure it comes up anyway)
            let handle = app.handle().clone();
            thread::spawn(move || {
                thread::sleep(Duration::from_millis(1500));
                if let Some(w) = handle.get_webview_window("main") {
                    if !w.is_visible().unwrap_or(false) {
                        eprintln!("showing the window from Rust");
                    }
                    let _ = w.show();
                    let _ = w.unminimize();
                    let _ = w.set_focus();
                }
            });
            Ok(())
        })
        .run(tauri::generate_context!())
        .expect("error while running Hex Customiser");
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn exports_go_to_downloads_without_overwriting() {
        let home = std::env::temp_dir().join(format!("hex-save-test-{}", std::process::id()));
        std::env::set_var("HOME", &home);
        let a = save_download("my-hex.hexpack".into(), "one".into()).unwrap();
        let b = save_download("my-hex.hexpack".into(), "two".into()).unwrap();
        assert_ne!(a, b);
        let (a, b) = (std::path::Path::new(&a), std::path::Path::new(&b));  // (as paths: Windows uses backslashes)
        assert!(a.ends_with(std::path::Path::new("Downloads").join("my-hex.hexpack")) && b.ends_with("my-hex 2.hexpack"));
        assert_eq!(std::fs::read_to_string(&b).unwrap(), "two");
        let _ = std::fs::remove_dir_all(&home);
    }

    #[test]
    fn lines_strip_colour_and_split() {
        let mut got = Vec::new();
        let mut l = Lines::default();
        l.push(b"\x1b[0;32mI (12) clock: clock set\x1b[0m\r\n@hex ok ", |s| got.push(s));
        l.push(b"mute 1\r\n", |s| got.push(s));
        assert_eq!(got, vec!["I (12) clock: clock set", "@hex ok mute 1"]);
    }
}
