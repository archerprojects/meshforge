//! MeshForge — sparse voxel distance grid | v1.0.0 | Thursday 31 December 2026
//!
//! Adapted from SculptWerks 2c9798e, crates/werks-volume/src/grid.rs.
//! Fixed bounds for rebuilding. Only bricks near the surface need samples.
//! Uniform interior and exterior slots carry the sign at the band limit.
//!
//! SculptWerks builder note: set_brick must route saturated replacements
//! through set_side. Direct put_slot loses the old brick from the free list
//! and inflates brick_count. See saturated_replacements_reuse_storage.

use forge_geom::DVec3;

// Limit the dense directory to 128 MiB. Match Hollow's sample count budget
// for actual stored distances, independent of the volume of empty space.
const MAX_SLOTS: usize = (128 << 20) / size_of::<Slot>();
const MAX_BRICKS: usize = crate::hollow::MAX_GRID_POINTS / BRICK_SAMPLES;
const TOO_LARGE: &str = "Voxel grid too large. Increase voxel size.";
const ALLOCATION: &str = "Unable to allocate voxel grid.";

/// Samples per brick side.
pub const BRICK: usize = 8;
/// Samples per brick.
pub const BRICK_SAMPLES: usize = BRICK * BRICK * BRICK;
/// The band's half-width, in voxels.
pub const BAND: f64 = 3.0;

/// What a brick slot holds.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Slot {
    /// No brick: wholly outside.
    Outside,
    /// No brick: wholly inside.
    Inside,
    /// A brick, by its place.
    Brick(u32),
}

/// The sparse grid.
#[derive(Debug)]
pub struct Grid {
    /// The spacing, mm.
    voxel: f64,
    /// Sample (0, 0, 0)'s position.
    origin: DVec3,
    /// The slots' first brick coordinates.
    base: [i64; 3],
    /// Slots along each axis.
    dims: [usize; 3],
    slots: Vec<Slot>,
    bricks: Vec<[f32; BRICK_SAMPLES]>,
    /// Bricks let go, to be used again.
    free: Vec<u32>,
}

/// A brick's coordinates: its first sample divided by [`BRICK`].
pub type BrickKey = [i64; 3];

impl Grid {
    /// Include one extra sample beyond the band for central differences.
    pub fn new(voxel: f64, lo: DVec3, hi: DVec3) -> Result<Self, &'static str> {
        let band = (voxel * BAND) as f32;
        if !band.is_normal()
            || voxel <= 0.
            || !lo.is_finite()
            || !hi.is_finite()
            || !lo.cmple(hi).all()
        {
            return Err("Invalid voxel size or bounds.");
        }
        let mut grid = Self {
            voxel,
            origin: DVec3::ZERO,
            base: [0; 3],
            dims: [0; 3],
            slots: Vec::new(),
            bricks: Vec::new(),
            free: Vec::new(),
        };
        // Leave room for neighbouring samples and sub-voxel interpolation.
        if (lo.abs().max(hi.abs()) / voxel).max_element() >= (1u64 << 50) as f64 {
            return Err(TOO_LARGE);
        }
        let margin = DVec3::splat((BAND + 1.) * voxel);
        grid.base = Self::brick_key(grid.sample_below(lo - margin));
        let last = Self::brick_key(grid.sample_below(hi + margin));
        let mut count = 1usize;
        for (k, end) in last.into_iter().enumerate() {
            let dim = usize::try_from(end - grid.base[k] + 1).map_err(|_| TOO_LARGE)?;
            count = count
                .checked_mul(dim)
                .filter(|&n| n <= MAX_SLOTS)
                .ok_or(TOO_LARGE)?;
            grid.dims[k] = dim;
        }
        grid.slots
            .try_reserve_exact(count)
            .map_err(|_| ALLOCATION)?;
        grid.slots.resize(count, Slot::Outside);
        Ok(grid)
    }

    /// Millimetres per sample.
    pub fn voxel(&self) -> f64 {
        self.voxel
    }

    /// The band's half-width, mm.
    pub fn band(&self) -> f64 {
        BAND * self.voxel
    }

    /// Sample `g`'s position.
    pub fn position(&self, g: [i64; 3]) -> DVec3 {
        self.origin + DVec3::new(g[0] as f64, g[1] as f64, g[2] as f64) * self.voxel
    }

    /// The sample at or just below position `p` on each axis.
    pub fn sample_below(&self, p: DVec3) -> [i64; 3] {
        let q = (p - self.origin) / self.voxel;
        [q.x.floor() as i64, q.y.floor() as i64, q.z.floor() as i64]
    }

    /// The brick holding sample `g`.
    pub fn brick_key(g: [i64; 3]) -> BrickKey {
        g.map(|x| x.div_euclid(BRICK as i64))
    }

    /// Slot index of brick `b`, if inside the slots.
    fn slot_index(&self, b: BrickKey) -> Option<usize> {
        let mut idx = 0usize;
        let mut stride = 1usize;
        for (k, &bk) in b.iter().enumerate() {
            let x = bk.checked_sub(self.base[k])?;
            if x < 0 || x as usize >= self.dims[k] {
                return None;
            }
            idx += x as usize * stride;
            stride *= self.dims[k];
        }
        Some(idx)
    }

    /// Brick `b`'s slot (outside past the slots).
    pub fn slot(&self, b: BrickKey) -> Slot {
        self.slot_index(b).map_or(Slot::Outside, |i| self.slots[i])
    }

    /// Occupied brick keys in grid order without allocating a second directory.
    pub fn bricks(&self) -> impl Iterator<Item = BrickKey> + '_ {
        let [nx, ny, _] = self.dims;
        self.slots
            .iter()
            .enumerate()
            .filter(|(_, slot)| matches!(slot, Slot::Brick(_)))
            .map(move |(i, _)| {
                let xyz = [i % nx, (i / nx) % ny, i / nx / ny];
                [0, 1, 2].map(|k| self.base[k] + xyz[k] as i64)
            })
    }
    /// How many bricks exist.
    pub fn brick_count(&self) -> usize {
        self.bricks.len() - self.free.len()
    }

    /// The slots' box of bricks: first and one past the last, per axis.
    pub fn brick_range(&self) -> ([i64; 3], [i64; 3]) {
        let end = [0, 1, 2].map(|k| self.base[k] + self.dims[k] as i64);
        (self.base, end)
    }

    /// Sample `g`'s value, mm.
    pub fn value(&self, g: [i64; 3]) -> f32 {
        let b = Self::brick_key(g);
        match self.slot(b) {
            Slot::Outside => self.band() as f32,
            Slot::Inside => -self.band() as f32,
            Slot::Brick(i) => {
                let l = g.map(|x| x.rem_euclid(BRICK as i64) as usize);
                self.bricks[i as usize][l[0] + BRICK * (l[1] + BRICK * l[2])]
            }
        }
    }
    /// Whether sample `g` is inside (negative).
    pub fn inside(&self, g: [i64; 3]) -> bool {
        self.value(g) < 0.0
    }

    /// The field's gradient at sample `g` by central differences, unit
    /// (zero where flat).
    pub fn gradient(&self, g: [i64; 3]) -> DVec3 {
        let d = |k: usize| {
            let (mut a, mut b) = (g, g);
            a[k] = a[k].saturating_add(1);
            b[k] = b[k].saturating_sub(1);
            f64::from(self.value(a)) - f64::from(self.value(b))
        };
        DVec3::new(d(0), d(1), d(2)).normalize_or_zero()
    }

    /// Brick `b`'s values, if it exists.
    pub fn brick(&self, b: BrickKey) -> Option<&[f32; BRICK_SAMPLES]> {
        match self.slot(b) {
            Slot::Brick(i) => Some(&self.bricks[i as usize]),
            _ => None,
        }
    }

    /// Trilinear distance in mm, positive outside the grid.
    pub fn sample(&self, p: DVec3) -> f64 {
        if !p.is_finite() {
            return f64::NAN;
        }
        if ((p - self.origin) / self.voxel).abs().max_element() >= (1u64 << 51) as f64 {
            return f64::from(self.band() as f32);
        }
        let q = (p - self.origin) / self.voxel;
        let g = [q.x.floor(), q.y.floor(), q.z.floor()];
        let t = DVec3::new(q.x - g[0], q.y - g[1], q.z - g[2]);
        let g = g.map(|x| x as i64);
        let v =
            |dx: i64, dy: i64, dz: i64| f64::from(self.value([g[0] + dx, g[1] + dy, g[2] + dz]));
        let x00 = v(0, 0, 0) + (v(1, 0, 0) - v(0, 0, 0)) * t.x;
        let x10 = v(0, 1, 0) + (v(1, 1, 0) - v(0, 1, 0)) * t.x;
        let x01 = v(0, 0, 1) + (v(1, 0, 1) - v(0, 0, 1)) * t.x;
        let x11 = v(0, 1, 1) + (v(1, 1, 1) - v(0, 1, 1)) * t.x;
        let y0 = x00 + (x10 - x00) * t.y;
        let y1 = x01 + (x11 - x01) * t.y;
        y0 + (y1 - y0) * t.z
    }

    /// Release any previous samples when a brick becomes uniform.
    pub fn set_side(&mut self, b: BrickKey, inside: bool) -> Result<(), &'static str> {
        let slot = self.slot_index(b).ok_or("Brick outside voxel grid.")?;
        if let Slot::Brick(i) = self.slots[slot] {
            self.free.try_reserve(1).map_err(|_| ALLOCATION)?;
            self.free.push(i);
        }
        self.slots[slot] = if inside { Slot::Inside } else { Slot::Outside };
        Ok(())
    }

    /// Store a finite, band-limited brick, x varying fastest.
    pub fn set_brick(
        &mut self,
        b: BrickKey,
        vals: &[f32; BRICK_SAMPLES],
    ) -> Result<(), &'static str> {
        let slot = self.slot_index(b).ok_or("Brick outside voxel grid.")?;
        if !vals.iter().all(|v| v.is_finite()) {
            return Err("Nonfinite voxel distance.");
        }
        let band = self.band() as f32;
        if vals.iter().all(|&v| v >= band) {
            return self.set_side(b, false);
        }
        if vals.iter().all(|&v| v <= -band) {
            return self.set_side(b, true);
        }
        let i = match self.slots[slot] {
            Slot::Brick(i) => i,
            _ => {
                if let Some(i) = self.free.pop() {
                    i
                } else {
                    let n = self.bricks.len();
                    if n >= MAX_BRICKS {
                        return Err(TOO_LARGE);
                    }
                    if n == self.bricks.capacity() {
                        self.bricks
                            .try_reserve_exact(n.max(1).min(MAX_BRICKS - n))
                            .map_err(|_| ALLOCATION)?;
                    }
                    self.bricks.push([0.; BRICK_SAMPLES]);
                    n as u32
                }
            }
        };
        self.bricks[i as usize] = vals.map(|v| v.clamp(-band, band));
        self.slots[slot] = Slot::Brick(i);
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_invalid_or_excessive_grids() {
        for v in [0., -1., f64::NAN, f64::INFINITY, 1e-40, 1e-9] {
            assert!(Grid::new(v, DVec3::ZERO, DVec3::ONE).is_err());
        }
        assert!(Grid::new(1., DVec3::ONE, DVec3::ZERO).is_err());
        assert!(Grid::new(1., DVec3::ZERO, DVec3::NAN).is_err());
        assert!(Grid::new(1., DVec3::ZERO, DVec3::splat(1e25)).is_err());
    }

    #[test]
    fn saturated_replacements_reuse_storage() {
        let mut g = Grid::new(0.5, DVec3::ZERO, DVec3::ONE).unwrap();
        let b = [0; 3];
        assert_eq!(g.brick_count(), 0);
        for side in [-9., 9.] {
            g.set_brick(b, &[0.; BRICK_SAMPLES]).unwrap();
            assert_eq!(g.bricks().collect::<Vec<_>>(), [b]);
            g.set_brick(b, &[side; BRICK_SAMPLES]).unwrap();
            assert_eq!(g.inside(b), side < 0.);
            assert_eq!(g.value(b).abs(), 1.5);
            assert_eq!(g.brick_count(), 0);
            assert_eq!(g.bricks.len(), 1);
            assert!(g.brick(b).is_none());
        }
        assert_eq!(g.value([i64::MIN; 3]), 1.5);
        assert!(g.set_side([i64::MAX; 3], true).is_err());
    }

    #[test]
    fn interpolates_across_negative_and_positive_brick_seams() {
        let mut g = Grid::new(0.25, DVec3::splat(-3.), DVec3::splat(3.)).unwrap();
        for axis in 0..3 {
            for seam in [-8, 0, 8] {
                for x in [seam - 1, seam] {
                    let mut key = [0; 3];
                    key[axis] = x;
                    let b = Grid::brick_key(key);
                    let vals = std::array::from_fn(|i| {
                        let local = (i / BRICK.pow(axis as u32)) % BRICK;
                        (b[axis] * 8 + local as i64 - seam) as f32 * 0.25
                    });
                    g.set_brick(b, &vals).unwrap();
                }
                let mut index = [3; 3];
                index[axis] = seam;
                let p = g.position(index);
                assert_eq!(g.sample_below(p), index);
                let dir = [DVec3::X, DVec3::Y, DVec3::Z][axis];
                assert_eq!(g.gradient(index), dir);
                assert_eq!(g.sample(p - dir * 0.125), -0.125);
                assert_eq!(g.sample(p + dir * 0.125), 0.125);
            }
        }
    }

    #[test]
    fn invalid_update_keeps_existing_clamped_samples() {
        let mut g = Grid::new(1., DVec3::ZERO, DVec3::ONE).unwrap();
        let mut v = [10.; BRICK_SAMPLES];
        v[0] = -10.;
        g.set_brick([0; 3], &v).unwrap();
        v[0] = f32::NAN;
        assert!(g.set_brick([0; 3], &v).is_err());
        assert_eq!(g.value([0; 3]), -3.);
        assert_eq!(g.value([1, 0, 0]), 3.);
    }
}
