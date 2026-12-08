//! geo_mag_utils.py：經緯度投影與 WMM2018 地磁表查表。

#[allow(clippy::all)]
#[rustfmt::skip]
mod tables {
    include!("geo_tables.rs");
}
pub use tables::{DECLINATION_TABLE, INCLINATION_TABLE, STRENGTH_TABLE};

pub const SAMPLING_RES: f64 = 10.0;
pub const SAMPLING_MIN_LAT: f64 = -60.0;
pub const SAMPLING_MAX_LAT: f64 = 60.0;
pub const SAMPLING_MIN_LON: f64 = -180.0;
pub const SAMPLING_MAX_LON: f64 = 180.0;
pub const EARTH_RADIUS: f64 = 6_353_000.0;
/// ENU 的重力向量（m/s²）。
pub const GRAVITY_VECTOR: [f64; 3] = [0.0, 0.0, -9.80665];
/// `np.linalg.norm(GRAVITY_VECTOR)`；sqrt(x²) 在 IEEE 754 下恆等於 |x|。
pub const GRAVITY_NORM: f64 = 9.80665;

type Table = [[f64; 37]; 13];

/// `get_lookup_table_index`：`np.clip(val, min, max - 10)` 後取 `int((-min + val) / 10)`。
#[inline]
fn lookup_index(val: f64, min: f64, max: f64) -> usize {
    let v = val.max(min).min(max - SAMPLING_RES);
    ((-min + v) / SAMPLING_RES).trunc() as usize
}

/// `get_table_data`：雙線性內插。原版以 `int(x / 10) * 10` 取格點，對負值是向 0 截斷，照抄。
pub fn table_data(lat: f64, lon: f64, table: &Table) -> f64 {
    if lat < -90.0 || lat > 90.0 || lon < -180.0 || lon > 180.0 {
        return 0.0;
    }
    let min_lat = (lat / SAMPLING_RES).trunc() * SAMPLING_RES;
    let min_lon = (lon / SAMPLING_RES).trunc() * SAMPLING_RES;
    let i = lookup_index(min_lat, SAMPLING_MIN_LAT, SAMPLING_MAX_LAT);
    let j = lookup_index(min_lon, SAMPLING_MIN_LON, SAMPLING_MAX_LON);
    let sw = table[i][j];
    let se = table[i][j + 1];
    let ne = table[i + 1][j + 1];
    let nw = table[i + 1][j];
    let lat_scale = ((lat - min_lat) / SAMPLING_RES).clamp(0.0, 1.0);
    let lon_scale = ((lon - min_lon) / SAMPLING_RES).clamp(0.0, 1.0);
    let data_min = lon_scale * (se - sw) + sw;
    let data_max = lon_scale * (ne - nw) + nw;
    lat_scale * (data_max - data_min) + data_min
}

pub fn mag_declination(lat: f64, lon: f64) -> f64 {
    table_data(lat, lon, &DECLINATION_TABLE)
}

pub fn mag_inclination(lat: f64, lon: f64) -> f64 {
    table_data(lat, lon, &INCLINATION_TABLE)
}

pub fn mag_strength(lat: f64, lon: f64) -> f64 {
    table_data(lat, lon, &STRENGTH_TABLE)
}

/// `reprojection`：ENU 局部位置（m）投影成經緯度（rad），原點經緯度單位為 rad。
pub fn reprojection(position: [f64; 3], origin_lat: f64, origin_lon: f64) -> (f64, f64) {
    let x_rad = position[1] / EARTH_RADIUS; // 北
    let y_rad = position[0] / EARTH_RADIUS; // 東
    let c = (x_rad * x_rad + y_rad * y_rad).sqrt();
    let sin_c = c.sin();
    let cos_c = c.cos();
    if c != 0.0 {
        let lat = (cos_c * origin_lat.sin() + (x_rad * sin_c * origin_lat.cos()) / c).asin();
        let lon = origin_lon
            + (y_rad * sin_c).atan2(c * origin_lat.cos() * cos_c - x_rad * origin_lat.sin() * sin_c);
        (lat, lon)
    } else {
        (origin_lat, origin_lon)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn origin_maps_to_itself() {
        let (la, lo) = reprojection([0.0, 0.0, 5.0], 0.5, -0.1);
        assert_eq!((la, lo), (0.5, -0.1));
    }

    #[test]
    fn negative_longitude_truncates_toward_zero() {
        // 原版 int(-0.91) = 0，所以 -9.1 度落在 0 到 10 度那格，lon_scale 夾到 0
        let a = mag_declination(38.7, -9.1);
        let b = mag_declination(38.7, 0.0);
        assert_eq!(a, b);
    }
}
