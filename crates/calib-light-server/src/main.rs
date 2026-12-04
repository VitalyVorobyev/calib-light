use std::net::SocketAddr;
use std::path::PathBuf;

use calib_light_server::build_router;
use clap::Parser;
use tracing_subscriber::EnvFilter;

#[derive(Parser, Debug)]
#[command(
    name = "calib-light-server",
    version,
    about = "Local HTTP/JSON simulation server & standalone Studio host for CalibLight"
)]
struct Args {
    /// Host interface to bind.
    #[arg(long, default_value = "127.0.0.1")]
    host: String,
    /// Port to listen on.
    #[arg(long, default_value_t = 3030)]
    port: u16,
    /// Optional path to compiled frontend static assets (`web/dist`), overriding embedded UI.
    #[arg(long)]
    static_dir: Option<PathBuf>,
    /// Open CalibLight Studio automatically in the default browser after startup.
    #[arg(long)]
    open: bool,
}

fn open_browser(url: &str) {
    let url = url.to_string();
    std::thread::spawn(move || {
        #[cfg(target_os = "macos")]
        let _ = std::process::Command::new("open").arg(&url).status();
        #[cfg(target_os = "linux")]
        let _ = std::process::Command::new("xdg-open").arg(&url).status();
        #[cfg(target_os = "windows")]
        let _ = std::process::Command::new("cmd")
            .args(["/C", "start", "", &url])
            .status();
    });
}

#[tokio::main]
async fn main() -> Result<(), Box<dyn std::error::Error>> {
    tracing_subscriber::fmt()
        .with_env_filter(EnvFilter::try_from_default_env().unwrap_or_else(|_| "info".into()))
        .init();

    let args = Args::parse();
    let addr: SocketAddr = format!("{}:{}", args.host, args.port).parse()?;
    let router = build_router(args.static_dir.clone());
    let browser_host = if args.host == "0.0.0.0" {
        "127.0.0.1"
    } else {
        args.host.as_str()
    };
    let url = format!("http://{browser_host}:{}", args.port);
    let listener = tokio::net::TcpListener::bind(addr).await?;
    tracing::info!(
        "CalibLight Studio listening on {url} (embedded_ui={}, static_dir={:?})",
        cfg!(feature = "embed-web"),
        args.static_dir
    );
    println!("CalibLight Studio ready -> {url}");
    if args.open {
        open_browser(&url);
    }
    axum::serve(listener, router).await?;
    Ok(())
}
