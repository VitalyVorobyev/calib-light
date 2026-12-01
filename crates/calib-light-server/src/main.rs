use std::net::SocketAddr;
use std::path::PathBuf;

use calib_light_server::build_router;
use clap::Parser;
use tracing_subscriber::EnvFilter;

#[derive(Parser, Debug)]
#[command(
    name = "calib-light-server",
    about = "Local HTTP/JSON simulation server for CalibLight"
)]
struct Args {
    /// Host interface to bind.
    #[arg(long, default_value = "127.0.0.1")]
    host: String,
    /// Port to listen on.
    #[arg(long, default_value_t = 3030)]
    port: u16,
    /// Optional path to compiled frontend static assets (`web/dist`).
    #[arg(long)]
    static_dir: Option<PathBuf>,
}

#[tokio::main]
async fn main() -> Result<(), Box<dyn std::error::Error>> {
    tracing_subscriber::fmt()
        .with_env_filter(EnvFilter::try_from_default_env().unwrap_or_else(|_| "info".into()))
        .init();

    let args = Args::parse();
    let addr: SocketAddr = format!("{}:{}", args.host, args.port).parse()?;
    let router = build_router(args.static_dir.clone());
    tracing::info!(
        "CalibLight server listening on http://{addr} (static_dir={:?})",
        args.static_dir
    );
    let listener = tokio::net::TcpListener::bind(addr).await?;
    axum::serve(listener, router).await?;
    Ok(())
}
