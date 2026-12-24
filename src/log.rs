#[cfg(feature = "defmt")]
#[allow(unused_macros)]
macro_rules! log_debug {
    ($($arg:tt)*) => { defmt::debug!($($arg)*) };
}
#[cfg(not(feature = "defmt"))]
#[allow(unused_macros)]
macro_rules! log_debug {
    ($($arg:tt)*) => {{}};
}

#[cfg(feature = "defmt")]
#[allow(unused_macros)]
macro_rules! log_info {
    ($($arg:tt)*) => { defmt::info!($($arg)*) };
}
#[cfg(not(feature = "defmt"))]
#[allow(unused_macros)]
macro_rules! log_info {
    ($($arg:tt)*) => {{}};
}

#[cfg(feature = "defmt")]
#[allow(unused_macros)]
macro_rules! log_warn {
    ($($arg:tt)*) => { defmt::warn!($($arg)*) };
}
#[cfg(not(feature = "defmt"))]
#[allow(unused_macros)]
macro_rules! log_warn {
    ($($arg:tt)*) => {{}};
}

#[cfg(feature = "defmt")]
#[allow(unused_macros)]
macro_rules! log_error {
    ($($arg:tt)*) => { defmt::error!($($arg)*) };
}
#[cfg(not(feature = "defmt"))]
#[allow(unused_macros)]
macro_rules! log_error {
    ($($arg:tt)*) => {{}};
}
