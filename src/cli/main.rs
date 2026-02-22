mod macroquad;
mod map_grid;


pub fn init_logger(verbose_level: i32) {
    use tracing_subscriber::filter;
    use tracing_subscriber::prelude::*;

    let filter_layer = filter::EnvFilter::builder()
        .with_default_directive((match verbose_level {
            ..=-2 => filter::LevelFilter::ERROR,
            -1 => filter::LevelFilter::WARN,
            0 => filter::LevelFilter::INFO,
            1 => filter::LevelFilter::DEBUG,
            2.. => filter::LevelFilter::TRACE,
        }).into())
        .from_env_lossy();

    tracing_subscriber::registry()
        .with(filter_layer)
        .with(tracing_subscriber::fmt::layer())
        .init();
}

fn main() {
    init_logger(1);

    self::macroquad::main();
}
