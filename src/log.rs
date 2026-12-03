//! Logging.  With feature `defmt` these macros are `defmt::trace!` .. `defmt::error!` (deferred formatting, the
//! application supplies the global logger, e.g. `defmt-rtt`, and the `timestamp!`); without it they compile to nothing but
//! still type-check their arguments, so a log line costs no code and cannot rot.
//!
//! With feature `log-text` the lines are also kept in a RAM ring (`logring.rs`) shown by the shell's `dmesg`.
//!
//! Only `{}` placeholders and primitive or `&str` arguments are used, which both defmt (`Format`) and `core::fmt` accept.
//! Public types that appear in messages derive `defmt::Format` under the feature (`NvmeStatus`, `Status`, `Op`, ...).
//!
//! Levels: `error` = the controller is in a failed state (failed NOR flush, boot fallback to another image);
//! `warn` = a command or event the host will notice (failed admin command, temperature warning, boot revert);
//! `info` = lifecycle (reset, power cycle, firmware activation, sanitize, shell); `debug` = per admin command;
//! `trace` = unused, available for new code.

#[allow(unused_macros)] // `trace!` is kept for new code; nothing uses it yet
macro_rules! trace {
    ($($t:tt)*) => {{
        #[cfg(feature = "defmt")]
        defmt::trace!($($t)*);
        #[cfg(feature = "log-text")]
        $crate::logring::push($crate::logring::TRACE, core::format_args!($($t)*));
        #[cfg(not(any(feature = "defmt", feature = "log-text")))]
        {
            let _ = core::format_args!($($t)*);
        }
    }};
}

macro_rules! debug {
    ($($t:tt)*) => {{
        #[cfg(feature = "defmt")]
        defmt::debug!($($t)*);
        #[cfg(feature = "log-text")]
        $crate::logring::push($crate::logring::DEBUG, core::format_args!($($t)*));
        #[cfg(not(any(feature = "defmt", feature = "log-text")))]
        {
            let _ = core::format_args!($($t)*);
        }
    }};
}

macro_rules! info {
    ($($t:tt)*) => {{
        #[cfg(feature = "defmt")]
        defmt::info!($($t)*);
        #[cfg(feature = "log-text")]
        $crate::logring::push($crate::logring::INFO, core::format_args!($($t)*));
        #[cfg(not(any(feature = "defmt", feature = "log-text")))]
        {
            let _ = core::format_args!($($t)*);
        }
    }};
}

macro_rules! warn {
    ($($t:tt)*) => {{
        #[cfg(feature = "defmt")]
        defmt::warn!($($t)*);
        #[cfg(feature = "log-text")]
        $crate::logring::push($crate::logring::WARN, core::format_args!($($t)*));
        #[cfg(not(any(feature = "defmt", feature = "log-text")))]
        {
            let _ = core::format_args!($($t)*);
        }
    }};
}

macro_rules! error {
    ($($t:tt)*) => {{
        #[cfg(feature = "defmt")]
        defmt::error!($($t)*);
        #[cfg(feature = "log-text")]
        $crate::logring::push($crate::logring::ERROR, core::format_args!($($t)*));
        #[cfg(not(any(feature = "defmt", feature = "log-text")))]
        {
            let _ = core::format_args!($($t)*);
        }
    }};
}
