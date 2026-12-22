// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

/// `std::mt19937`, the generator of the C++ tests, with the `uniform_real_distribution` of libc++.
pub struct Random {
    state: [u32; 624],
    index: usize,
}

impl Default for Random {
    fn default() -> Self {
        Self::new(5489)
    }
}

impl Random {
    /// Starts the sequence of `seed`. C++ uses 5489 when no seed is given.
    pub fn new(seed: u32) -> Self {
        let mut state = [seed; 624];
        for i in 1..624 {
            let previous = state[i - 1];
            state[i] = 1_812_433_253_u32.wrapping_mul(previous ^ (previous >> 30)).wrapping_add(i as u32);
        }
        Self { state, index: 624 }
    }

    /// The next 32 random bits.
    pub fn bits(&mut self) -> u32 {
        if self.index == 624 {
            for i in 0..624 {
                let y = (self.state[i] & 0x8000_0000) | (self.state[(i + 1) % 624] & 0x7fff_ffff);
                let twist = if y & 1 == 0 { 0 } else { 0x9908_b0df };
                self.state[i] = self.state[(i + 397) % 624] ^ (y >> 1) ^ twist;
            }
            self.index = 0;
        }
        let mut y = self.state[self.index];
        self.index += 1;
        y ^= y >> 11;
        y ^= (y << 7) & 0x9d2c_5680;
        y ^= (y << 15) & 0xefc6_0000;
        y ^ (y >> 18)
    }

    /// A float from `min` up to `max`.
    pub fn range(&mut self, min: f32, max: f32) -> f32 {
        (max - min) * (self.bits() as f32 / 4_294_967_296.0) + min
    }

    /// An integer from `min` to `max`, both included.
    pub fn int(&mut self, min: u32, max: u32) -> u32 {
        min + self.bits() % (max - min + 1)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn matches_the_c_plus_plus_standard() {
        // [rand.predef]: the 10000th value of a default constructed mt19937
        let mut random = Random::default();
        assert_eq!((0..10000).map(|_| random.bits()).last(), Some(4_123_659_995));
    }
}
