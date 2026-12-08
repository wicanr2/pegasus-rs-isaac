//! 與 numpy 舊式全域亂數（`np.random.seed`、`np.random.randn`、`np.random.rand`）逐位元相同的亂數源。
//!
//! Pegasus 的感測器都用 numpy 全域 RandomState。這裡照 numpy 2.3 的 C 實作重寫：
//! - MT19937：`mt19937_seed`（Knuth 初始化）、`mt19937_gen`、tempering。
//! - `rand()`：`(a >> 5) * 67108864 + (b >> 6)` 再除以 2⁵³（`mt19937_next_double`）。
//! - `randn()`：`legacy_gauss`，極座標 Box–Muller，一次產生兩個值，第二個留到下次呼叫。
//!
//! 同一種子、同一抽樣次序下，Rust 與 Python 版的雜訊序列相同，雜訊開啟時也能逐步對拍。

const N: usize = 624;
const M: usize = 397;
const MATRIX_A: u32 = 0x9908_b0df;
const UPPER_MASK: u32 = 0x8000_0000;
const LOWER_MASK: u32 = 0x7fff_ffff;

/// numpy 的 MT19937 位元產生器。
#[derive(Clone)]
pub struct Mt19937 {
    key: [u32; N],
    pos: usize,
}

impl Mt19937 {
    /// `np.random.seed(seed)`（seed 為 0 到 2³²−1 的整數）。
    pub fn new(seed: u32) -> Self {
        let mut key = [0u32; N];
        let mut s = seed;
        for (pos, k) in key.iter_mut().enumerate() {
            *k = s;
            s = 1_812_433_253u32
                .wrapping_mul(s ^ (s >> 30))
                .wrapping_add(pos as u32 + 1);
        }
        Self { key, pos: N }
    }

    fn generate(&mut self) {
        let k = &mut self.key;
        let mut i = 0;
        while i < N - M {
            let y = (k[i] & UPPER_MASK) | (k[i + 1] & LOWER_MASK);
            k[i] = k[i + M] ^ (y >> 1) ^ ((y & 1).wrapping_neg() & MATRIX_A);
            i += 1;
        }
        while i < N - 1 {
            let y = (k[i] & UPPER_MASK) | (k[i + 1] & LOWER_MASK);
            k[i] = k[i + M - N] ^ (y >> 1) ^ ((y & 1).wrapping_neg() & MATRIX_A);
            i += 1;
        }
        let y = (k[N - 1] & UPPER_MASK) | (k[0] & LOWER_MASK);
        k[N - 1] = k[M - 1] ^ (y >> 1) ^ ((y & 1).wrapping_neg() & MATRIX_A);
        self.pos = 0;
    }

    #[inline]
    pub fn next_u32(&mut self) -> u32 {
        if self.pos == N {
            self.generate();
        }
        let mut y = self.key[self.pos];
        self.pos += 1;
        y ^= y >> 11;
        y ^= (y << 7) & 0x9d2c_5680;
        y ^= (y << 15) & 0xefc6_0000;
        y ^= y >> 18;
        y
    }

    /// [0, 1) 的 53 位元均勻亂數。
    #[inline]
    pub fn next_double(&mut self) -> f64 {
        let a = self.next_u32() >> 5;
        let b = self.next_u32() >> 6;
        (a as f64 * 67_108_864.0 + b as f64) / 9_007_199_254_740_992.0
    }
}

/// numpy RandomState 的對應：MT19937 加上 legacy_gauss 的快取。
#[derive(Clone)]
pub struct NpRandom {
    mt: Mt19937,
    has_gauss: bool,
    gauss: f64,
}

impl NpRandom {
    pub fn new(seed: u32) -> Self {
        Self { mt: Mt19937::new(seed), has_gauss: false, gauss: 0.0 }
    }

    /// `np.random.rand()`。
    #[inline]
    pub fn rand(&mut self) -> f64 {
        self.mt.next_double()
    }

    /// `np.random.randn()`（legacy_gauss）。
    #[inline]
    pub fn randn(&mut self) -> f64 {
        if self.has_gauss {
            let t = self.gauss;
            self.has_gauss = false;
            self.gauss = 0.0;
            return t;
        }
        let (mut x1, mut x2, mut r2);
        loop {
            x1 = 2.0 * self.mt.next_double() - 1.0;
            x2 = 2.0 * self.mt.next_double() - 1.0;
            r2 = x1 * x1 + x2 * x2;
            if r2 < 1.0 && r2 != 0.0 {
                break;
            }
        }
        let f = (-2.0 * r2.ln() / r2).sqrt();
        self.gauss = f * x1;
        self.has_gauss = true;
        f * x2
    }
}

/// 感測器共用的雜訊源。`noise = False` 時不抽樣，所有抽樣值為 0，雜訊與偏差都是 0。
#[derive(Clone)]
pub struct Noise {
    rng: Option<NpRandom>,
}

impl Noise {
    pub fn new(enabled: bool, seed: u32) -> Self {
        Self { rng: enabled.then(|| NpRandom::new(seed)) }
    }

    #[inline]
    pub fn enabled(&self) -> bool {
        self.rng.is_some()
    }

    #[inline]
    pub fn randn(&mut self) -> f64 {
        match &mut self.rng {
            Some(r) => r.randn(),
            None => 0.0,
        }
    }

    #[inline]
    pub fn rand(&mut self) -> f64 {
        match &mut self.rng {
            Some(r) => r.rand(),
            None => 0.0,
        }
    }
}

/// 沒有指定種子時，比照 numpy 匯入時以作業系統熵初始化。
pub fn os_seed() -> u32 {
    let mut b = [0u8; 4];
    // SAFETY: b 是 4 位元組的有效緩衝區
    let n = unsafe { libc::getrandom(b.as_mut_ptr().cast(), b.len(), 0) };
    if n == 4 {
        u32::from_ne_bytes(b)
    } else {
        let t = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map(|d| d.as_nanos() as u64)
            .unwrap_or(0);
        (t ^ (t >> 32)) as u32
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn matches_numpy_seed0() {
        // numpy 2.3.1：np.random.seed(0); rand(), randn(), randn(), randn()
        let mut r = NpRandom::new(0);
        assert_eq!(r.rand(), 0.5488135039273248);
        assert_eq!(r.randn(), 0.7415917408091613);
        assert_eq!(r.randn(), 1.5529137219128164);
        assert_eq!(r.randn(), -2.268328201180374);
    }

    #[test]
    fn matches_numpy_seed12345() {
        // numpy 2.3.1：np.random.seed(12345); randn() 三次後 rand()
        let mut r = NpRandom::new(12345);
        assert_eq!(r.randn(), -0.20470765948471295);
        assert_eq!(r.randn(), 0.47894333805754824);
        assert_eq!(r.randn(), -0.5194387150567381);
        assert_eq!(r.rand(), 0.5677250290816866);
    }

    #[test]
    fn disabled_noise_is_zero() {
        let mut n = Noise::new(false, 1);
        assert_eq!(n.randn(), 0.0);
        assert_eq!(n.rand(), 0.0);
    }
}
