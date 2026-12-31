//! MeshForge — key bindings | v1.0.0 | Thursday 31 December 2026
//!
//! Every action the user can call, with its binding or none. A binding is one
//! of two kinds, held in the user's [`Keymap`] and saved with the settings:
//!
//! * a **tap** of a right-hand modifier, for the two global actions in
//!   [`BINDABLE`]: **View Pie** (Right Alt by default) opens the view pie, and
//!   **Open / Hide Panel** (Right Ctrl) opens the last panel or hides it;
//! * a **[`Chord`]** — a modifier combination with a main key, e.g.
//!   `Ctrl+Shift+D` — for ordinary commands. A chord needs at least one
//!   modifier (so it never fires while typing or clashes with a bare
//!   Enter/Escape) and may not be a reserved shortcut (Undo / Redo).
//!
//! egui does not tell left from right modifiers, so taps are read from the
//! window events (`app.rs`) by [`TapDetector`]. A tap is the key pressed and
//! released with no other key, click or wheel turn between; held with
//! anything else it does nothing. Chords are matched from egui key events by
//! the shell. Preset keymap files ship in `assets/keymaps` (see [`presets`]).

use std::collections::BTreeMap;

use serde::{Deserialize, Serialize};

use crate::commands;

/// A key whose lone tap can be bound.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub enum TapKey {
    /// The right Alt key (AltGr on some layouts).
    RightAlt,
    /// The right Ctrl key.
    RightCtrl,
}

impl TapKey {
    /// The key's name as shown to the user.
    pub fn label(self) -> &'static str {
        match self {
            TapKey::RightAlt => "Right Alt",
            TapKey::RightCtrl => "Right Ctrl",
        }
    }

    /// Every tap key, for the Preferences chooser.
    pub const ALL: [TapKey; 2] = [TapKey::RightAlt, TapKey::RightCtrl];
}

/// The view pie action.
pub const VIEW_PIE: &str = "View Pie";
/// The panel open / hide action.
pub const PANEL: &str = "Open / Hide Panel";

/// The actions that can carry a key, in the order the editor shows them. The
/// only taps [`Shell::key_tap`] acts on, so the only ones worth binding.
pub const BINDABLE: &[&str] = &[VIEW_PIE, PANEL];

/// Shell actions that are not panel tools; the ones after [`BINDABLE`] have no
/// key and are listed for reference only.
const SHELL_ACTIONS: &[&str] = &[
    VIEW_PIE,
    PANEL,
    "Perspective / Parallel",
    "Orbit",
    "Pan",
    "Zoom",
];

/// Every action, in order: the shell's, then each panel tool as the catalog
/// lists it. For the Preferences list, paired with the live [`Keymap`].
pub fn actions() -> Vec<&'static str> {
    let tools = std::iter::once(&commands::SELECT)
        .chain(commands::TABS.iter().flat_map(|t| t.groups))
        .flat_map(|g| g.tools)
        .map(|s| s.name);
    SHELL_ACTIONS.iter().copied().chain(tools).collect()
}

/// A key chord: a modifier combination with a main key. The key is an egui
/// key *name* (see `egui::Key::name`), kept as a string so this module stays
/// independent of egui; the shell maps it back with `egui::Key::from_name`.
/// `ctrl` means the platform command key (Ctrl, or Cmd on macOS).
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct Chord {
    #[serde(default)]
    pub ctrl: bool,
    #[serde(default)]
    pub shift: bool,
    #[serde(default)]
    pub alt: bool,
    pub key: String,
}

impl Chord {
    /// Whether this chord may be bound: at least one modifier, a key the
    /// editor offers, and not a reserved shortcut.
    pub fn is_bindable(&self) -> bool {
        (self.ctrl || self.shift || self.alt)
            && chord_keys().iter().any(|k| k == &self.key)
            && !self.is_reserved()
    }

    /// Ctrl+Z and Ctrl+Y drive Undo and Redo and cannot be rebound here.
    pub fn is_reserved(&self) -> bool {
        self.ctrl && !self.shift && !self.alt && (self.key == "Z" || self.key == "Y")
    }

    /// The chord as shown to the user, e.g. `Ctrl+Shift+D`.
    pub fn label(&self) -> String {
        let mut s = String::new();
        for (on, name) in [
            (self.ctrl, "Ctrl"),
            (self.shift, "Shift"),
            (self.alt, "Alt"),
        ] {
            if on {
                s.push_str(name);
                s.push('+');
            }
        }
        s.push_str(&self.key);
        s
    }
}

/// The keys a chord may use: A–Z, 0–9 and F1–F12, by their egui names.
pub fn chord_keys() -> Vec<String> {
    ('A'..='Z')
        .map(|c| c.to_string())
        .chain(('0'..='9').map(|c| c.to_string()))
        .chain((1..=12).map(|n| format!("F{n}")))
        .collect()
}

/// What an action is bound to: a lone right-modifier tap (the two global
/// actions) or a key chord (ordinary commands).
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum Binding {
    /// A lone right-modifier tap.
    Tap(TapKey),
    /// A modifier + key chord.
    Chord(Chord),
}

/// The user's bindings: each bound action to its [`Binding`]. A tap key and a
/// chord are each held by at most one action, enforced by the setters.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(transparent)]
pub struct Keymap {
    by_action: BTreeMap<String, Binding>,
}

impl Default for Keymap {
    /// The factory pairing: View Pie → Right Alt, Open / Hide Panel →
    /// Right Ctrl. No command chords by default.
    fn default() -> Self {
        let mut by_action = BTreeMap::new();
        by_action.insert(VIEW_PIE.to_string(), Binding::Tap(TapKey::RightAlt));
        by_action.insert(PANEL.to_string(), Binding::Tap(TapKey::RightCtrl));
        Keymap { by_action }
    }
}

impl Keymap {
    /// The tap key bound to `action`, if it is bound to a tap.
    pub fn key_for(&self, action: &str) -> Option<TapKey> {
        match self.by_action.get(action) {
            Some(Binding::Tap(k)) => Some(*k),
            _ => None,
        }
    }

    /// The action bound to the tap `key`, if any.
    pub fn action(&self, key: TapKey) -> Option<&str> {
        self.by_action
            .iter()
            .find(|(_, b)| matches!(b, Binding::Tap(k) if *k == key))
            .map(|(a, _)| a.as_str())
    }

    /// The chord bound to `action`, if it is bound to a chord.
    pub fn chord_for(&self, action: &str) -> Option<&Chord> {
        match self.by_action.get(action) {
            Some(Binding::Chord(c)) => Some(c),
            _ => None,
        }
    }

    /// Every chord binding as (action, chord) pairs, for dispatch.
    pub fn chords(&self) -> impl Iterator<Item = (&str, &Chord)> {
        self.by_action.iter().filter_map(|(a, b)| match b {
            Binding::Chord(c) => Some((a.as_str(), c)),
            _ => None,
        })
    }

    /// Binds `action` to the tap `key`, or clears its tap binding with `None`.
    /// A tap key is unique, so assigning one first frees any other action that
    /// held it.
    pub fn set(&mut self, action: &str, key: Option<TapKey>) {
        match key {
            Some(k) => {
                self.by_action
                    .retain(|_, b| !matches!(b, Binding::Tap(h) if *h == k));
                self.by_action.insert(action.to_string(), Binding::Tap(k));
            }
            None => {
                if matches!(self.by_action.get(action), Some(Binding::Tap(_))) {
                    self.by_action.remove(action);
                }
            }
        }
    }

    /// Binds `action` to `chord`, or clears its chord binding with `None`. A
    /// chord is unique, so assigning one first frees any other action that
    /// held it. A chord that is not [`Chord::is_bindable`] is ignored.
    pub fn set_chord(&mut self, action: &str, chord: Option<Chord>) {
        match chord {
            Some(c) if c.is_bindable() => {
                self.by_action
                    .retain(|_, b| !matches!(b, Binding::Chord(h) if *h == c));
                self.by_action.insert(action.to_string(), Binding::Chord(c));
            }
            Some(_) => {}
            None => {
                if matches!(self.by_action.get(action), Some(Binding::Chord(_))) {
                    self.by_action.remove(action);
                }
            }
        }
    }

    /// Drops any chord binding that is no longer valid (unknown key, no
    /// modifier, or reserved), e.g. after loading a hand-edited file or an
    /// older preset. Tap bindings are left untouched.
    pub fn sanitize(&mut self) {
        self.by_action
            .retain(|_, b| !matches!(b, Binding::Chord(c) if !c.is_bindable()));
    }
}

/// The preset keymaps shipped in `assets/keymaps`, each a name and its embedded
/// TOML. Add a line here to ship another.
const PRESET_FILES: &[(&str, &str)] = &[(
    "Common",
    include_str!("../../../assets/keymaps/common.toml"),
)];

/// The named keymaps the user can apply from Preferences: the factory pairing
/// first, then each preset in `PRESET_FILES`, sanitized on load.
pub fn presets() -> Vec<(&'static str, Keymap)> {
    let mut list = vec![("Factory", Keymap::default())];
    for (name, text) in PRESET_FILES {
        if let Ok(mut map) = toml::from_str::<Keymap>(text) {
            map.sanitize();
            list.push((*name, map));
        }
    }
    list
}

/// Finds lone taps in the stream of key and pointer events.
#[derive(Debug, Default)]
pub struct TapDetector {
    /// The tap key held down with nothing else since, if any.
    down: Option<TapKey>,
}

impl TapDetector {
    /// Takes a key event: `key` is the tap key it is, or `None` for any
    /// other key. Returns the tap completed by this release, if any.
    pub fn key(&mut self, key: Option<TapKey>, pressed: bool, repeat: bool) -> Option<TapKey> {
        if repeat {
            return None;
        }
        if pressed {
            // Another key pressed while one is held spoils the tap.
            self.down = if self.down.is_none() { key } else { None };
            return None;
        }
        match key {
            Some(k) if self.down == Some(k) => self.down.take(),
            _ => {
                self.down = None;
                None
            }
        }
    }

    /// A click or wheel turn: whatever is held is no longer a tap.
    pub fn interrupt(&mut self) {
        self.down = None;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_clean_tap_counts() {
        let mut t = TapDetector::default();
        assert_eq!(t.key(Some(TapKey::RightAlt), true, false), None);
        assert_eq!(t.key(Some(TapKey::RightAlt), true, true), None, "repeat");
        assert_eq!(
            t.key(Some(TapKey::RightAlt), false, false),
            Some(TapKey::RightAlt)
        );
    }

    #[test]
    fn another_key_or_a_click_spoils_it() {
        let mut t = TapDetector::default();
        t.key(Some(TapKey::RightCtrl), true, false);
        t.key(None, true, false);
        t.key(None, false, false);
        assert_eq!(t.key(Some(TapKey::RightCtrl), false, false), None);

        t.key(Some(TapKey::RightCtrl), true, false);
        t.interrupt();
        assert_eq!(t.key(Some(TapKey::RightCtrl), false, false), None);

        // Both tap keys together: neither counts.
        t.key(Some(TapKey::RightCtrl), true, false);
        t.key(Some(TapKey::RightAlt), true, false);
        assert_eq!(t.key(Some(TapKey::RightAlt), false, false), None);
        assert_eq!(t.key(Some(TapKey::RightCtrl), false, false), None);
    }

    #[test]
    fn actions_list_every_action_once() {
        let actions = actions();
        for name in ["Delete", "Merge", "Remesh", "Undo", VIEW_PIE, PANEL] {
            assert!(actions.contains(&name), "{name}");
        }
        let mut names = actions.clone();
        let len = names.len();
        names.sort_unstable();
        names.dedup();
        assert_eq!(names.len(), len, "each action once");
    }

    #[test]
    fn the_default_keymap_pairs_the_two_global_actions() {
        let m = Keymap::default();
        assert_eq!(m.key_for(VIEW_PIE), Some(TapKey::RightAlt));
        assert_eq!(m.key_for(PANEL), Some(TapKey::RightCtrl));
        assert_eq!(m.action(TapKey::RightAlt), Some(VIEW_PIE));
        assert_eq!(m.action(TapKey::RightCtrl), Some(PANEL));
    }

    #[test]
    fn setting_a_key_steals_it_from_its_prior_owner() {
        let mut m = Keymap::default();
        // Give Right Alt to the panel; View Pie loses it, and nothing else
        // holds Right Alt.
        m.set(PANEL, Some(TapKey::RightAlt));
        assert_eq!(m.key_for(PANEL), Some(TapKey::RightAlt));
        assert_eq!(m.key_for(VIEW_PIE), None);
        assert_eq!(m.action(TapKey::RightAlt), Some(PANEL));
        // Right Ctrl is now free; nothing holds it.
        assert_eq!(m.action(TapKey::RightCtrl), None);

        // Clearing removes the binding.
        m.set(PANEL, None);
        assert_eq!(m.key_for(PANEL), None);
        assert_eq!(m.action(TapKey::RightAlt), None);
    }

    #[test]
    fn a_remapped_keymap_survives_a_toml_round_trip() {
        let mut m = Keymap::default();
        m.set(PANEL, Some(TapKey::RightAlt));
        m.set_chord(
            "Duplicate",
            Some(Chord {
                ctrl: true,
                shift: true,
                alt: false,
                key: "D".to_string(),
            }),
        );
        let text = toml::to_string(&m).unwrap();
        let back: Keymap = toml::from_str(&text).unwrap();
        assert_eq!(back, m);
    }

    fn chord(ctrl: bool, shift: bool, alt: bool, key: &str) -> Chord {
        Chord {
            ctrl,
            shift,
            alt,
            key: key.to_string(),
        }
    }

    #[test]
    fn a_chord_is_bindable_only_with_a_modifier_a_known_key_and_not_reserved() {
        assert!(chord(true, false, false, "D").is_bindable());
        assert!(chord(false, true, true, "F5").is_bindable());
        // No modifier.
        assert!(!chord(false, false, false, "D").is_bindable());
        // Unknown key.
        assert!(!chord(true, false, false, "Enter").is_bindable());
        // Reserved Undo / Redo.
        assert!(chord(true, false, false, "Z").is_reserved());
        assert!(!chord(true, false, false, "Z").is_bindable());
        assert!(!chord(true, false, false, "Y").is_bindable());
        // Ctrl+Shift+Z is not reserved (only bare Ctrl+Z is).
        assert!(chord(true, true, false, "Z").is_bindable());
    }

    #[test]
    fn setting_a_chord_steals_it_and_ignores_an_unbindable_one() {
        let mut m = Keymap::default();
        m.set_chord("Duplicate", Some(chord(true, true, false, "D")));
        assert_eq!(
            m.chord_for("Duplicate"),
            Some(&chord(true, true, false, "D"))
        );
        // The same chord on another action moves it.
        m.set_chord("Select All", Some(chord(true, true, false, "D")));
        assert_eq!(m.chord_for("Duplicate"), None);
        assert_eq!(
            m.chord_for("Select All"),
            Some(&chord(true, true, false, "D"))
        );
        // An unbindable chord (no modifier) is ignored, leaving the binding.
        m.set_chord("Select All", Some(chord(false, false, false, "D")));
        assert_eq!(
            m.chord_for("Select All"),
            Some(&chord(true, true, false, "D"))
        );
        // Clearing removes it.
        m.set_chord("Select All", None);
        assert_eq!(m.chord_for("Select All"), None);
        // A tap and a chord coexist on different actions.
        assert_eq!(m.key_for(VIEW_PIE), Some(TapKey::RightAlt));
    }

    #[test]
    fn chord_label_reads_left_to_right() {
        assert_eq!(chord(true, true, false, "D").label(), "Ctrl+Shift+D");
        assert_eq!(chord(false, false, true, "F1").label(), "Alt+F1");
    }

    #[test]
    fn presets_start_with_factory_and_a_valid_common() {
        let presets = presets();
        assert_eq!(presets[0].0, "Factory");
        assert_eq!(presets[0].1, Keymap::default());
        let common = &presets
            .iter()
            .find(|(n, _)| *n == "Common")
            .expect("a Common preset")
            .1;
        for (key, action) in [
            ("D", "Duplicate"),
            ("H", "Hide"),
            ("U", "Show"),
            ("A", "Select All"),
            ("I", "Inspect"),
            ("R", "Remesh"),
        ] {
            assert_eq!(
                common.chord_for(action),
                Some(&chord(true, true, false, key)),
                "{action}"
            );
        }
        // The two global taps match the factory keymap.
        assert_eq!(common.key_for(VIEW_PIE), Some(TapKey::RightAlt));
        assert_eq!(common.key_for(PANEL), Some(TapKey::RightCtrl));
        // Every preset binds only bindable chords.
        for (_, m) in presets {
            for (_, c) in m.chords() {
                assert!(c.is_bindable(), "{}", c.label());
            }
        }
    }

    #[test]
    fn sanitize_drops_an_unbindable_chord() {
        // A chord with no modifier is not bindable.
        let mut m: Keymap = toml::from_str("[Duplicate.Chord]\nkey = \"D\"\n").unwrap();
        assert!(m.chord_for("Duplicate").is_some());
        m.sanitize();
        assert_eq!(m.chord_for("Duplicate"), None);
    }
}
