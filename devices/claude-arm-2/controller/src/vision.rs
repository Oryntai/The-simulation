//! Зрение кронштейна: камера глубины D405 на ладони.
//!
//! Рука встаёт над столом камерой вниз и копит несколько кадров. Каждый пиксель — луч из оптического
//! центра; поза камеры — прямая кинематика по энкодерам и номинальное крепление на ладони. Ошибка
//! крепления экземпляра контроллеру неизвестна, смещение глубины — тоже: его снимает стол, высота
//! которого известна (z = 0). Ось бутылки подгоняется по боковой дуге этикетки и проверяется
//! по сужению плечиков. Центр и радиусы кружки даёт окружность по точкам её края.

use serde::Deserialize;

use crate::geometry::{Mat, V3, add, apply, scale, sub, transpose};

/// Внутренние параметры и крепление камеры, как их знает контроллер (номинал, не экземпляр).
#[derive(Deserialize, Clone, Copy)]
#[serde(deny_unknown_fields)]
pub struct Camera {
    pub width: usize,
    pub height: usize,
    pub fx: f64,
    pub fy: f64,
    pub cx: f64,
    pub cy: f64,
    /// Оптический центр в осях ладони относительно центра захвата, м. Оси кадра — оси ладони.
    pub mount: V3,
    /// Дальняя граница поиска предметов по измеренной глубине, м.
    pub max_m: f64,
}

/// Известная геометрия предметов над столом, в метрах.
#[derive(Deserialize, Clone, Copy)]
#[serde(deny_unknown_fields)]
pub struct Expect {
    pub label_z: [f64; 2],
    pub label_radius: f64,
    /// Пары [высота, радиус] внизу и вверху плечиков.
    pub shoulder: [[f64; 2]; 2],
    pub mug_top: [f64; 2],
}

#[cfg(test)]
#[derive(Clone, Copy, Debug)]
pub struct Found {
    /// Ось бутылки на столе.
    pub bottle: [f64; 2],
    pub mug_center: [f64; 2],
    pub mug_rim: f64,
    /// Внутренний радиус кружки по краю.
    pub mug_radius: f64,

}

/// Несколько кадров глубины для отбора согласованных отсчётов по каждому пикселю.
pub struct Stack {
    pixels: usize,
    samples: Vec<Vec<u16>>,
    pub frames: usize,
    pub last_captured: u64,
}

impl Stack {
    pub fn new(cam: &Camera) -> Self {
        Self { pixels: cam.width * cam.height, samples: Vec::new(), frames: 0, last_captured: 0 }
    }

    /// Добавить кадр DepthMm16 (u16 little-endian, мм; ноль — дыра).
    pub fn add(&mut self, data: &[u8], captured: u64) -> Result<(), String> {
        if data.len() != 2 * self.pixels {
            return Err(format!("кадр {} байт, ожидалось {}", data.len(), 2 * self.pixels));
        }
        self.samples.push(data.as_chunks::<2>().0.iter().map(|&px| u16::from_le_bytes(px)).collect());
        self.frames += 1;
        self.last_captured = captured;
        Ok(())
    }

    /// Сводная глубина как картинка PGM: ближе — светлее, дыры чёрные. Для отладки.
    pub fn pgm(&self, cam: &Camera) -> Vec<u8> {
        let mut out = format!("P5\n{} {}\n255\n", cam.width, cam.height).into_bytes();
        out.extend(self.depths().map(|d| {
            d.map_or(0, |d| (255.0 * (1.0 - (d - 0.1) / 0.5)).clamp(1.0, 255.0) as u8)
        }));
        out
    }

    fn depths(&self) -> impl Iterator<Item = Option<f64>> + '_ {
        let mut sorted = Vec::with_capacity(self.frames);
        (0..self.pixels).map(move |i| {
            sorted.clear();
            sorted.extend(self.samples.iter().map(|frame| frame[i]).filter(|&mm| mm != 0));
            sorted.sort_unstable();
            consensus_depth(&sorted, self.frames)
        })
    }
}

fn consensus_depth(sorted: &[u16], frames: usize) -> Option<f64> {
    // Группа должна укладываться в 5 мм и содержать хотя бы половину всех кадров.
    // При равной поддержке двух раздельных поверхностей пиксель остаётся дырой.
    let (mut lo, mut best_lo, mut best_hi) = (0, 0, 0);
    let mut ambiguous = false;
    for hi in 1..=sorted.len() {
        while sorted[hi - 1] - sorted[lo] > 5 {
            lo += 1;
        }
        if hi - lo > best_hi - best_lo {
            (best_lo, best_hi) = (lo, hi);
            ambiguous = false;
        } else if hi - lo == best_hi - best_lo && lo >= best_hi {
            ambiguous = true;
        }
    }
    let group = &sorted[best_lo..best_hi];
    if ambiguous || group.is_empty() || group.len() < frames.div_ceil(2) {
        return None;
    }
    let sum: f64 = group.iter().map(|&mm| f64::from(mm)).sum();
    Some(sum / group.len() as f64 / 1000.0)
}

fn percentile(values: &mut [f64], q: f64) -> f64 {
    values.sort_by(f64::total_cmp);
    let i = ((values.len() - 1) as f64 * q).round() as usize;
    values[i]
}

/// Окружность по точкам (алгебраическая, Каса): центр и радиус.
fn circle(points: &[[f64; 2]]) -> Option<([f64; 2], f64)> {
    // Центрирование для устойчивости.
    let n = points.len() as f64;
    let (mx, my) = points.iter().fold((0.0, 0.0), |(a, b), p| (a + p[0] / n, b + p[1] / n));
    let mut m = [[0.0; 3]; 3];
    let mut v = [0.0; 3];
    for p in points {
        let (x, y) = (p[0] - mx, p[1] - my);
        let row = [x, y, 1.0];
        let rhs = -(x * x + y * y);
        for i in 0..3 {
            for j in 0..3 {
                m[i][j] += row[i] * row[j];
            }
            v[i] += row[i] * rhs;
        }
    }
    let s = solve3(m, v)?;
    let (cx, cy) = (-s[0] / 2.0, -s[1] / 2.0);
    let r2 = cx * cx + cy * cy - s[2];
    (r2 > 0.0).then(|| ([cx + mx, cy + my], r2.sqrt()))
}

fn solve3(mut a: [[f64; 3]; 3], mut b: [f64; 3]) -> Option<[f64; 3]> {
    for c in 0..3 {
        let p = (c..3).max_by(|&i, &j| a[i][c].abs().total_cmp(&a[j][c].abs()))?;
        if a[p][c].abs() < 1e-18 {
            return None;
        }
        a.swap(c, p);
        b.swap(c, p);
        for r in c + 1..3 {
            let k = a[r][c] / a[c][c];
            for j in c..3 {
                a[r][j] -= k * a[c][j];
            }
            b[r] -= k * b[c];
        }
    }
    let mut x = [0.0; 3];
    for r in (0..3).rev() {
        x[r] = (b[r] - (r + 1..3).map(|j| a[r][j] * x[j]).sum::<f64>()) / a[r][r];
    }
    Some(x)
}

fn bottle_axis(points: &[Option<V3>], origin: V3, expect: &Expect) -> Result<([f64; 2], f64), String> {
    let [z0, z1] = expect.label_z;
    let radius = expect.label_radius;
    // Верхние две трети пояса дают запас по высоте над краем кружки.
    let label: Vec<V3> = points.iter().flatten().copied()
        .filter(|p| ((z0 + (z1 - z0) / 3.0)..=(z1 - 0.002)).contains(&p[2]))
        .collect();
    let sample: Vec<_> = label.iter().step_by(label.len().div_ceil(48).max(1)).collect();
    let mut best = None;
    let mut best_count = 0;
    for (i, a) in sample.iter().enumerate() {
        for b in &sample[..i] {
            let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
            let chord = dx.hypot(dy);
            if !(0.025..2.0 * radius).contains(&chord) {
                continue;
            }
            // Концы хорды дают два центра известного радиуса. Берём дальний от камеры.
            let mid = [(a[0] + b[0]) / 2.0, (a[1] + b[1]) / 2.0];
            let mut offset = (radius * radius - chord * chord / 4.0).sqrt() / chord;
            if -dy * (origin[0] - mid[0]) + dx * (origin[1] - mid[1]) > 0.0 {
                offset = -offset;
            }
            let center = [mid[0] - dy * offset, mid[1] + dx * offset];
            let count = label_inliers(&label, center, origin, radius).count();
            if count > best_count {
                best = Some(center);
                best_count = count;
            }
        }
    }
    let mut center = best.ok_or("бутылка не найдена: не видна дуга этикетки")?;
    // Уточняем ось по радиальным остаткам всех согласованных точек, радиус фиксирован.
    for _ in 0..3 {
        let (mut xx, mut xy, mut yy, mut ex, mut ey) = (0.0, 0.0, 0.0, 0.0, 0.0);
        for (p, distance) in label_inliers(&label, center, origin, radius) {
            let x = (p[0] - center[0]) / distance;
            let y = (p[1] - center[1]) / distance;
            let e = distance - radius;
            xx += x * x;
            xy += x * y;
            yy += y * y;
            ex += x * e;
            ey += y * e;
        }
        let det = xx * yy - xy * xy;
        if det <= 1e-9 {
            return Err("бутылка не найдена: вырожденная дуга этикетки".into());
        }
        center[0] += (yy * ex - xy * ey) / det;
        center[1] += (xx * ey - xy * ex) / det;
    }
    let view = sub(origin, [center[0], center[1], 0.0]);
    let horizontal = view[0].hypot(view[1]);
    if horizontal <= 0.004 {
        return Err("бутылка не найдена: камера над осью пояса".into());
    }
    let mut across = Vec::new();
    let mut heights = Vec::new();
    for (p, _) in label_inliers(&label, center, origin, radius) {
        across.push((view[0] * (p[1] - center[1]) - view[1] * (p[0] - center[0])) / horizontal);
        heights.push(p[2]);
    }
    if across.len() < 40
        || percentile(&mut across, 0.95) - percentile(&mut across, 0.05) < 0.026
        || percentile(&mut heights, 0.90) - percentile(&mut heights, 0.10) < 0.012
    {
        return Err("бутылка не найдена: недостаточное покрытие пояса".into());
    }

    // Проверка той же оси по плечикам: радиус должен уменьшаться с высотой.
    let [[z0, r0], [z1, r1]] = expect.shoulder;
    heights.clear();
    heights.extend(points.iter().flatten().filter_map(|p| {
        let z = p[2];
        let expected_radius = r0 + (r1 - r0) * (z - z0) / (z1 - z0);
        let distance = (p[0] - center[0]).hypot(p[1] - center[1]);
        ((z0 + 0.003..=z1 - 0.003).contains(&z) && (distance - expected_radius).abs() <= 0.0035).then_some(z)
    }));
    if heights.len() < 20 || percentile(&mut heights, 0.90) - percentile(&mut heights, 0.10) < 0.012 {
        return Err("бутылка не найдена: плечики не подтверждают ось этикетки".into());
    }
    Ok((center, percentile(&mut heights, 0.95)))
}

fn label_inliers(
    points: &[V3], center: [f64; 2], origin: V3, radius: f64,
) -> impl Iterator<Item = (&V3, f64)> {
    let (vx, vy) = (origin[0] - center[0], origin[1] - center[1]);
    let limit = -0.004 * vx.hypot(vy);
    points.iter().filter_map(move |p| {
        let (x, y) = (p[0] - center[0], p[1] - center[1]);
        let distance = x.hypot(y);
        ((distance - radius).abs() <= 0.002 && x * vx + y * vy >= limit).then_some((p, distance))
    })
}

/// Бутылка, кружка и калибровка кадра обрабатываются независимо.
pub struct Scene {
    origin: V3,
    points: Vec<Option<V3>>,
    depth: Vec<f64>,
    pub bias: f64,
    pub table_points: usize,
}

pub fn scene(stack: &Stack, cam: &Camera, tcp: V3, r: &Mat) -> Result<Scene, String> {
    let origin = add(tcp, apply(r, cam.mount));
    let (w, h) = (cam.width, cam.height);
    let ray = |i: usize| -> V3 {
        let (u, v) = ((i % w) as f64 + 0.5, (i / w) as f64 + 0.5);
        apply(r, [(u - cam.cx) / cam.fx, (v - cam.cy) / cam.fy, 1.0])
    };
    // Смещение глубины по столу: на луче стола глубина известна, медиана разниц — смещение.
    let stacked: Vec<_> = stack.depths().collect();
    let mut residuals = Vec::new();
    for (i, &sample) in stacked.iter().enumerate() {
        let Some(d) = sample else { continue };
        let dir = ray(i);
        if dir[2] < -0.05 {
            let table = -origin[2] / dir[2];
            let e = d - table;
            if e.abs() < 0.012 {
                residuals.push(e);
            }
        }
    }
    if residuals.len() < 2000 {
        return Err(format!("стол не виден: {} точек", residuals.len()));
    }
    let table_points = residuals.len();
    let bias = percentile(&mut residuals, 0.5);
    // Точки над столом и в пределах поиска, без самой руки (губы под камерой).
    let rt = transpose(r);
    let mut points: Vec<Option<V3>> = vec![None; w * h];
    let mut depth = vec![0.0; w * h];
    for (i, sample) in stacked.into_iter().enumerate() {
        let Some(d) = sample else { continue };
        if d > cam.max_m {
            continue;
        }
        let d = d - bias;
        let p = add(origin, scale(ray(i), d));
        let q = apply(&rt, sub(p, tcp));
        let own = q[2] < 0.05 && q[0].abs() < 0.12 && q[1].abs() < 0.10;
        if !own && p[2] > 0.012 {
            points[i] = Some(p);
            depth[i] = d;
        }
    }
    Ok(Scene { origin, points, depth, bias, table_points })
}

impl Scene {
    pub fn bottle(&self, expect: &Expect) -> Result<([f64; 2], f64), String> {
        bottle_axis(&self.points, self.origin, expect)
    }

    /// Наклон оси по изменению радиальных остатков этикетки с высотой.
    pub fn bottle_lean(&self, center: [f64; 2], expect: &Expect) -> Option<f64> {
        let [low, high] = expect.label_z;
        let radius = expect.label_radius;
        let mut normal = [[0.0; 3]; 3];
        let mut rhs = [0.0; 3];
        let points: Vec<_> = self.points.iter().flatten().copied().collect();
        for (p, d) in label_inliers(&points, center, self.origin, radius) {
            if p[2] < low + 0.003 || p[2] > high - 0.003 {
                continue;
            }
            let h = (p[2] - 0.5 * (low + high)) / (high - low);
            let row = [1.0, h * (p[0] - center[0]) / d, h * (p[1] - center[1]) / d];
            for i in 0..3 {
                rhs[i] += row[i] * (d - radius);
                for j in 0..3 {
                    normal[i][j] += row[i] * row[j];
                }
            }
        }
        let fit = solve3(normal, rhs)?;
        Some((fit[1].hypot(fit[2]) / (high - low)).atan())
    }

    pub fn mug(mut self, cam: &Camera, expect: &Expect, exclude: Option<[f64; 2]>) -> Result<crate::Mug, String> {
        let (w, h) = (cam.width, cam.height);
        let points = &mut self.points;
        let depth = &self.depth;
        if let Some(center) = exclude {
            // Осколки бутылки могут иметь высоту края кружки.
            for point in points.iter_mut() {
                if point.is_some_and(|p| (p[0] - center[0]).hypot(p[1] - center[1]) < expect.label_radius + 0.018) {
                    *point = None;
                }
            }
        }
        // Связные куски кружки: соседи по кадру с глубиной ближе 15 мм.
        let mut label = vec![usize::MAX; w * h];
        let mut pieces: Vec<Vec<usize>> = Vec::new();
        for start in 0..w * h {
            if points[start].is_none() || label[start] != usize::MAX {
                continue;
            }
            let id = pieces.len();
            let mut piece = vec![start];
            label[start] = id;
            let mut k = 0;
            while k < piece.len() {
                let i = piece[k];
                k += 1;
                let (x, y) = (i % w, i / w);
                let mut near = Vec::with_capacity(4);
                if x > 0 { near.push(i - 1) }
                if x + 1 < w { near.push(i + 1) }
                if y > 0 { near.push(i - w) }
                if y + 1 < h { near.push(i + w) }
                for j in near {
                    if points[j].is_some() && label[j] == usize::MAX && (depth[j] - depth[i]).abs() < 0.015 {
                        label[j] = id;
                        piece.push(j);
                    }
                }
            }
            pieces.push(piece);
        }
        let top = |piece: &[usize]| {
            let mut z: Vec<f64> = piece.iter().map(|&i| points[i].expect("точка куска")[2]).collect();
            percentile(&mut z, 0.99)
        };
        let mut mug: Option<(usize, f64)> = None;
        for (id, piece) in pieces.iter().enumerate() {
            if piece.len() < 40 {
                continue;
            }
            let t = top(piece);
            if (expect.mug_top[0]..=expect.mug_top[1]).contains(&t) && mug.is_none_or(|(m, _)| pieces[m].len() < piece.len()) {
                mug = Some((id, t));
            }
        }
        let (m, mug_rim) = mug.ok_or("кружка не найдена: нет куска с краем на нужной высоте")?;
        // Край кружки: точки в 4 мм от верха, окружность.
        let rim: Vec<[f64; 2]> = pieces[m]
            .iter()
            .filter_map(|&i| points[i].filter(|p| p[2] > mug_rim - 0.004).map(|p| [p[0], p[1]]))
            .collect();
        if rim.len() < 30 {
            return Err(format!("мало точек края кружки: {}", rim.len()));
        }
        let (mug_center, _) = circle(&rim).ok_or("окружность края кружки не сошлась")?;
        let mut radii: Vec<f64> = rim.iter().map(|p| (p[0] - mug_center[0]).hypot(p[1] - mug_center[1])).collect();
        let mug_radius = percentile(&mut radii, 0.05);
        let mug_outer = percentile(&mut radii, 0.95);
        if !(0.022..=0.051).contains(&mug_radius) || mug_outer > 0.058 {
            return Err("край кружки покрыт не полностью или не круглый".into());
        }
        Ok(crate::Mug { center: mug_center, rim_z: mug_rim, radius: mug_radius, outer: mug_outer })
    }
}

/// Край в свежем кадре верхней камеры. Наклон и глубина камеры здесь постоянны.
pub fn track_rim(data: &[u8], cam: &Camera, origin: V3, bias: f64, mug: crate::Mug) -> Option<crate::Mug> {
    let depth = origin[2] - mug.rim_z;
    let span = 2.5 * mug.outer;
    let bound = |value: f64, extent: usize| value.clamp(0.0, extent as f64) as usize;
    let limit = |axis, sign| {
        if axis == 0 {
            bound(cam.cx + cam.fx * (mug.center[1] - origin[1] + sign * span) / depth, cam.width)
        } else {
            bound(cam.cy + cam.fy * (mug.center[0] - origin[0] + sign * span) / depth, cam.height)
        }
    };
    let mut ring = Vec::new();
    for row in limit(1, -1.0)..limit(1, 1.0) {
        for col in limit(0, -1.0)..limit(0, 1.0) {
            let i = 2 * (row * cam.width + col);
            let [a, b]: [u8; 2] = data.get(i..i + 2)?.try_into().ok()?;
            let d = f64::from(u16::from_le_bytes([a, b])) * 0.001 - bias;
            if (d - depth).abs() <= 0.006 {
                ring.push([origin[0] + (row as f64 + 0.5 - cam.cy) * d / cam.fy,
                           origin[1] + (col as f64 + 0.5 - cam.cx) * d / cam.fx]);
            }
        }
    }
    if ring.len() < 30 {
        return None;
    }
    // Части бутылки на той же высоте дают посторонние точки. Ищем поддержку
    // кольца известного радиуса около прошлой позиции, затем уточняем окружность.
    let radius = 0.5 * (mug.outer + mug.radius);
    let band = 0.005;
    let plausible = |p: &[f64; 2], c: [f64; 2]| {
        let d2 = (p[0] - c[0]).powi(2) + (p[1] - c[1]).powi(2);
        ((radius - band).powi(2)..=(radius + band).powi(2)).contains(&d2)
    };
    let mut best = (mug.center, 0);
    let step = 0.005;
    let reach = (1.5 * mug.outer / step).ceil() as i32;
    let stride = ring.len().div_ceil(300);
    for dx in -reach..=reach {
        for dy in -reach..=reach {
            let center = [mug.center[0] + f64::from(dx) * step, mug.center[1] + f64::from(dy) * step];
            let support = ring.iter().step_by(stride).filter(|p| plausible(p, center)).count();
            if support > best.1 {
                best = (center, support);
            }
        }
    }
    let points: Vec<_> = ring.into_iter().filter(|p| plausible(p, best.0)).collect();
    if points.len() < 30 {
        return None;
    }
    let (center, radius) = circle(&points)?;
    let mut sectors = [false; 12];
    for p in points {
        let angle = (p[1] - center[1]).atan2(p[0] - center[0]);
        let sector = ((angle + std::f64::consts::PI) * 12.0 / std::f64::consts::TAU) as usize % 12;
        sectors[sector] = true;
    }
    if sectors.into_iter().filter(|&seen| seen).count() < 6 || (radius - mug.outer).abs() > 0.009 {
        return None;
    }
    Some(crate::Mug { center, ..mug })
}

#[cfg(test)]
fn find(stack: &Stack, cam: &Camera, expect: &Expect, tcp: V3, r: &Mat) -> Result<Found, String> {
    let scene = scene(stack, cam, tcp, r)?;
    let (bottle, _) = scene.bottle(expect)?;
    let mug = scene.mug(cam, expect, Some(bottle))?;
    Ok(Found { bottle, mug_center: mug.center, mug_rim: mug.rim_z, mug_radius: mug.radius })
}

#[cfg(test)]
mod tests {
    use super::*;

    const EXPECT: Expect = Expect {
        label_z: [0.080, 0.140],
        label_radius: 0.0405,
        shoulder: [[0.195, 0.040], [0.235, 0.0135]],
        mug_top: [0.060, 0.150],
    };
    const CAMERA: Camera = Camera {
        width: 424, height: 240, fx: 223.4, fy: 223.4, cx: 212.0, cy: 120.0,
        mount: [0.0; 3], max_m: 0.8,
    };
    const ORIGIN: V3 = [0.45, 0.0, 0.48];

    // Пересечение луча с боком цилиндра или конуса. Радиус линейно меняется по высоте.
    fn side(ray: V3, axis: [f64; 2], [[z0, r0], [z1, r1]]: [[f64; 2]; 2]) -> Option<f64> {
        let (x, y) = (ORIGIN[0] - axis[0], ORIGIN[1] - axis[1]);
        let slope = (r1 - r0) / (z1 - z0);
        let r = r0 + (ORIGIN[2] - z0) * slope;
        let rd = ray[2] * slope;
        let a = ray[0] * ray[0] + ray[1] * ray[1] - rd * rd;
        let b = x * ray[0] + y * ray[1] - r * rd;
        let c = x * x + y * y - r * r;
        let disc = b * b - a * c;
        if disc < 0.0 {
            return None;
        }
        [(-b - disc.sqrt()) / a, (-b + disc.sqrt()) / a].into_iter()
            .filter(|&d| d > 0.0 && (z0..=z1).contains(&(ORIGIN[2] + d * ray[2])))
            .min_by(f64::total_cmp)
    }

    fn depth_maps(
        bottle: [f64; 2], mug: [f64; 2], shoulders: bool, corrupt: bool,
    ) -> (Stack, Mat) {
        let rotation = crate::geometry::frame([0.0, 0.0, -1.0], [0.0, 1.0, 0.0]);
        let mut truth = Vec::new();
        for v in 0..CAMERA.height {
            for u in 0..CAMERA.width {
                let ray = apply(&rotation, [
                    (u as f64 + 0.5 - CAMERA.cx) / CAMERA.fx,
                    (v as f64 + 0.5 - CAMERA.cy) / CAMERA.fy, 1.0,
                ]);
                let table = -ORIGIN[2] / ray[2];
                let mut hit = (table, 0);
                let mut overlay = |d: Option<f64>, surface| {
                    if let Some(d) = d && d < hit.0 {
                        hit = (d, surface);
                    }
                };
                let [z0, z1] = EXPECT.label_z;
                let r = EXPECT.label_radius;
                overlay(side(ray, bottle, [[z0, r], [z1, r]]), 1);
                if shoulders {
                    overlay(side(ray, bottle, EXPECT.shoulder), 2);
                } else {
                    // Выраженное горло есть только в отрицательном тесте.
                    let d = (0.270 - ORIGIN[2]) / ray[2];
                    let p = add(ORIGIN, scale(ray, d));
                    overlay(((p[0] - bottle[0]).hypot(p[1] - bottle[1]) < 0.016).then_some(d), 0);
                }
                for r in [0.037, 0.041] {
                    overlay(side(ray, mug, [[0.0, r], [0.095, r]]), 0);
                }
                let d = (0.095 - ORIGIN[2]) / ray[2];
                let p = add(ORIGIN, scale(ray, d));
                let r = (p[0] - mug[0]).hypot(p[1] - mug[1]);
                let rim = if p[0] < mug[0] - 0.030 { 4 } else { 3 };
                overlay((0.037..=0.041).contains(&r).then_some(d), rim);
                truth.push((hit.0, hit.1, table));
            }
        }
        let mut stack = Stack::new(&CAMERA);
        for frame in 0..8 {
            let mut data = Vec::new();
            for (i, &(d, surface, table)) in truth.iter().enumerate() {
                let phase = (i * 5 + i / CAMERA.width * 3 + frame) % 8;
                let d = match (corrupt, surface, phase) {
                    (true, 4, _) if i % 7 == 0 => d - 0.020,
                    (true, 4, _) if i % 5 == 0 => 0.0,
                    (true, 1, 0) | (true, 2, 0..=1) | (true, 3 | 4, 0..=1) => 0.0,
                    (true, 1, 1) | (true, 2, 2..=3) => table,
                    (true, 3 | 4, 2) => d - 0.020,
                    _ => d,
                };
                let mm = if d > 0.0 { (d * 1000.0 + 2.0).round() as u16 } else { 0 };
                data.extend(mm.to_le_bytes());
            }
            stack.add(&data, frame as u64).unwrap();
        }
        (stack, rotation)
    }

    #[test]
    fn находит_сдвинутый_край_с_перекрытой_дугой() {
        let origin = [0.68, 0.04, 0.68];
        let mug = crate::Mug { center: [0.45, 0.1], rim_z: 0.095, radius: 0.037, outer: 0.041 };
        let center = [0.479, 0.105];
        let depth = origin[2] - mug.rim_z;
        let bias = 0.002;
        let make = |with_mug: bool| {
            let mut data = Vec::new();
            for row in 0..CAMERA.height {
                for col in 0..CAMERA.width {
                    let x = origin[0] + (row as f64 + 0.5 - CAMERA.cy) * depth / CAMERA.fy;
                    let y = origin[1] + (col as f64 + 0.5 - CAMERA.cx) * depth / CAMERA.fx;
                    let radius = (x - center[0]).hypot(y - center[1]);
                    let rim = with_mug && (mug.radius..=mug.outer).contains(&radius) && x < center[0] + 0.020;
                    let noise = (x - 0.42).hypot(y - 0.135) < 0.014;
                    let d = if rim || noise { depth } else { origin[2] };
                    data.extend((((d + bias) * 1000.0).round() as u16).to_le_bytes());
                }
            }
            data
        };
        let found = track_rim(&make(true), &CAMERA, origin, bias, mug).unwrap();
        assert!((found.center[0] - center[0]).hypot(found.center[1] - center[1]) < 0.003);
        assert!(track_rim(&make(false), &CAMERA, origin, bias, mug).is_none());
    }

    #[test]
    fn набор_кадров_не_рисует_поверхность_между_отсчётами() {
        assert_eq!(consensus_depth(&[249, 250, 250, 251, 399, 400], 8), Some(0.250));
        assert_eq!(consensus_depth(&[249, 250, 250, 251, 399, 400, 400, 401], 8), None);
        assert_eq!(consensus_depth(&[249, 250, 251, 399], 8), None);
    }

    #[test]
    fn находит_этикетку_и_плечики_без_горла_и_край_кружки_с_бликами() {
        for (bottle, mug) in [
            ([0.45, -0.10], [0.45, 0.10]),
            ([0.40, -0.06], [0.50, 0.15]),
            ([0.50, -0.14], [0.41, 0.06]),
        ] {
            let (clean, rotation) = depth_maps(bottle, mug, true, false);
            let clean = find(&clean, &CAMERA, &EXPECT, ORIGIN, &rotation).unwrap();
            let (damaged, rotation) = depth_maps(bottle, mug, true, true);
            let found = find(&damaged, &CAMERA, &EXPECT, ORIGIN, &rotation).unwrap();
            let error = |a: [f64; 2], b: [f64; 2]| (a[0] - b[0]).hypot(a[1] - b[1]);
            assert!(error(found.bottle, bottle) < 0.002, "{found:?}");
            assert!(error(found.mug_center, mug) < 0.002, "{found:?}");
            assert!(error(found.mug_center, clean.mug_center) < 0.001, "{found:?}");
            assert!((found.mug_rim - 0.095).abs() < 0.002, "{found:?}");
            assert!((found.mug_radius - 0.037).abs() < 0.002, "{found:?}");
        }
    }

    #[test]
    fn отклоняет_пояс_без_плечиков_при_видимом_горле() {
        let (stack, rotation) = depth_maps([0.45, -0.1], [0.45, 0.1], false, true);
        let err = find(&stack, &CAMERA, &EXPECT, ORIGIN, &rotation).unwrap_err();
        assert!(err.contains("плечики"), "{err}");
    }

    #[test]
    fn окружность_по_точкам_края() {
        let points: Vec<[f64; 2]> = (0..40)
            .map(|k| {
                let a = k as f64 * 0.157;
                [0.45 + 0.039 * a.cos(), 0.1 + 0.039 * a.sin()]
            })
            .collect();
        let (c, r) = circle(&points).expect("окружность");
        assert!((c[0] - 0.45).abs() < 1e-9 && (c[1] - 0.1).abs() < 1e-9 && (r - 0.039).abs() < 1e-9);
    }
}
