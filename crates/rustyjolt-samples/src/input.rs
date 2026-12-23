// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

/// A key that a sample looks at.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[allow(missing_docs)]
pub enum Key {
    Up,
    Down,
    Left,
    Right,
    RControl,
    RShift,
    Z,
    X,
    C,
    Return,
}

/// The names in `keys.txt`.
const NAMES: [(&str, Key); 10] = [
    ("Up", Key::Up),
    ("Down", Key::Down),
    ("Left", Key::Left),
    ("Right", Key::Right),
    ("RControl", Key::RControl),
    ("RShift", Key::RShift),
    ("Z", Key::Z),
    ("X", Key::X),
    ("C", Key::C),
    ("Return", Key::Return),
];

/// The keys that are down in a frame.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Keyboard(u32);

impl Keyboard {
    /// Marks a key as down.
    pub fn press(&mut self, key: Key) {
        self.0 |= 1 << key as u32;
    }

    /// If a key is down.
    pub fn is_key_pressed(&self, key: Key) -> bool {
        self.0 & (1 << key as u32) != 0
    }

    /// If a key is down that was not down at the last call with this `previous`.
    pub fn is_key_pressed_and_triggered(&self, key: Key, previous: &mut bool) -> bool {
        let was_pressed = std::mem::replace(previous, self.is_key_pressed(key));
        *previous && !was_pressed
    }
}

/// The keys for each frame, see `oracle/samples/keys.txt`.
#[derive(Clone, Debug, Default)]
pub struct KeyScript(Vec<(u32, u32, Key)>);

impl KeyScript {
    /// Reads lines with the first frame, the last frame and the key. The error has the wrong line.
    pub fn parse(text: &str) -> Result<Self, String> {
        let lines = text.lines().filter(|line| !line.is_empty() && !line.starts_with('#'));
        let entry = |line: &str| {
            let mut words = line.split_whitespace();
            let (first, last) = (words.next()?.parse().ok()?, words.next()?.parse().ok()?);
            let name = words.next()?;
            let key = NAMES.iter().find(|known| known.0 == name)?.1;
            words.next().is_none().then_some((first, last, key))
        };
        lines.map(|line| entry(line).ok_or_else(|| format!("Bad line: {line}"))).collect::<Result<_, _>>().map(Self)
    }

    /// The keys that are down in a frame.
    pub fn at(&self, frame: u32) -> Keyboard {
        let mut keyboard = Keyboard::default();
        self.0.iter().filter(|e| (e.0..=e.1).contains(&frame)).for_each(|e| keyboard.press(e.2));
        keyboard
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn names_are_those_of_the_keys() {
        NAMES.iter().for_each(|(name, key)| assert_eq!(*name, format!("{key:?}")));
    }

    #[test]
    fn script_and_trigger() {
        let script = KeyScript::parse("# comment\n\n1 2 Up\n2 2 Z\n4 4 Up").unwrap();
        let mut previous = false;
        let triggered = (0..6).map(|frame| script.at(frame).is_key_pressed_and_triggered(Key::Up, &mut previous));
        assert_eq!(triggered.collect::<Vec<_>>(), [false, true, false, false, true, false]);
        assert!(script.at(2).is_key_pressed(Key::Z) && !script.at(3).is_key_pressed(Key::Z));
        for bad in ["1 2", "1 2 Up Up", "x 2 Up", "1 -2 Up", "1 2 Q"] {
            assert_eq!(KeyScript::parse(bad).unwrap_err(), format!("Bad line: {bad}"));
        }
    }
}
