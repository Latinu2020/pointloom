//! Two interface languages. English is the default; Romanian is one click away.
use std::sync::atomic::{AtomicBool, Ordering};

static ENGLISH: AtomicBool = AtomicBool::new(true);

pub fn english() -> bool {
    ENGLISH.load(Ordering::Relaxed)
}

pub fn set_english(on: bool) {
    ENGLISH.store(on, Ordering::Relaxed);
}

/// The language the system is set to; `POINTLOOM_LANG=ro|en` overrides it.
pub fn detect() {
    let pick = std::env::var("POINTLOOM_LANG").or_else(|_| std::env::var("LANG")).unwrap_or_default().to_lowercase();
    set_english(!pick.starts_with("ro"));
}

/// `tr!(romanian, english)`: both are expressions of the same type (a literal or a `format!`).
#[macro_export]
macro_rules! tr {
    ($ro:expr, $en:expr) => {
        if $crate::i18n::english() { $en } else { $ro }
    };
}
