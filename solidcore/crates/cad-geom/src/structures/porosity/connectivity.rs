//! Face-connected islands in the endpoint-inclusive, non-wrapped print grid.

use super::volume::{Shape, address, at, distance_transform, point};

fn neighbours(shape: Shape, i: usize, mut visit: impl FnMut(usize)) {
    let [_, y, z] = shape;
    for ((q, n), stride) in point(shape, i).into_iter().zip(shape).zip([y * z, z, 1]) {
        if q > 0 {
            visit(i - stride);
        }
        if q + 1 < n {
            visit(i + stride);
        }
    }
}

// Labels follow C order. Ties go to the first island encountered. A component
// on the build plate always wins over a larger floating component.
fn components(data: &[bool], shape: Shape, dir: u16) -> (Vec<u32>, u32, u32) {
    let axis = usize::from(dir / 2);
    let plate = if dir % 2 == 1 {
        at(&shape, axis).saturating_sub(1)
    } else {
        0
    };
    let mut labels = vec![0; data.len()];
    let mut count = 0;
    let mut anchor = 0;
    let mut best = (false, 0);
    let mut queue = Vec::new();
    for (start, &solid) in data.iter().enumerate() {
        if !solid || at(&labels, start) != 0 {
            continue;
        }
        count += 1;
        let mut touch = false;
        if let Some(label) = labels.get_mut(start) {
            *label = count;
        }
        queue.clear();
        queue.push(start);
        let mut head = 0;
        while let Some(&i) = queue.get(head) {
            head += 1;
            touch |= at(&point(shape, i), axis) == plate;
            neighbours(shape, i, |j| {
                if at(data, j)
                    && let Some(label) = labels.get_mut(j)
                    && *label == 0
                {
                    *label = count;
                    queue.push(j);
                }
            });
        }
        let rank = (touch, queue.len());
        if rank > best {
            best = rank;
            anchor = count;
        }
    }
    (labels, count, anchor)
}

pub(super) fn enforce(data: &mut [bool], shape: Shape, method: u16, dir: u16) {
    let (labels, count, anchor) = components(data, shape, dir);
    if count <= 1 {
        return;
    }
    if method == 2 {
        for (cell, id) in data.iter_mut().zip(labels) {
            *cell = id == anchor;
        }
        return;
    }

    // Run the nearest-site transform in x,y,z order so ties prefer lower
    // z, then y, then x. The stored site ID stays in the original layout.
    let [x, y, z] = shape;
    let transposed = [z, y, x];
    let reverse = |i| {
        let [x, y, z] = point(shape, i);
        address(transposed, [z, y, x])
    };
    let mut distances = vec![1e6; data.len()];
    let mut ids = vec![0; data.len()];
    for (i, &id) in labels.iter().enumerate() {
        if id == anchor {
            let j = reverse(i);
            if let Some(v) = distances.get_mut(j) {
                *v = 0.;
            }
            if let Some(v) = ids.get_mut(j) {
                *v = i as u32;
            }
        }
    }
    distance_transform(&mut distances, transposed, Some(&mut ids));
    let mut starts = vec![(f64::INFINITY, 0); count as usize + 1];
    for (i, id) in labels.into_iter().enumerate() {
        if id == 0 || id == anchor {
            continue;
        }
        let d = at(&distances, reverse(i));
        if let Some(best) = starts.get_mut(id as usize)
            && d < best.0
        {
            *best = (d, i);
        }
    }
    for (d, i) in starts {
        if d.is_finite() {
            bridge(data, shape, i, at(&ids, reverse(i)) as usize);
        }
    }
}

fn bridge(data: &mut [bool], shape: Shape, start: usize, end: usize) {
    let a = point(shape, start);
    let b = point(shape, end);
    let n = a
        .into_iter()
        .zip(b)
        .map(|(x, y)| x.abs_diff(y))
        .max()
        .unwrap_or(1)
        .max(1);
    let mut fill = |i| {
        if let Some(v) = data.get_mut(i) {
            *v = true;
        }
    };
    for j in 0..=n {
        let p = [0, 1, 2].map(|axis| {
            let x = at(&a, axis) as f64;
            let step = (at(&b, axis) as f64 - x) / n as f64;
            (x + step * j as f64).round_ties_even() as usize
        });
        let i = address(shape, p);
        fill(i);
        neighbours(shape, i, &mut fill);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn build_direction_selects_touching_island_and_bridges_extend_one_cell() {
        let shape = [8, 7, 6];
        let mut data = vec![false; 8 * 7 * 6];
        for p in [
            [0, 1, 4],
            [5, 3, 0],
            [5, 3, 1],
            [6, 3, 0],
            [7, 3, 0],
            [4, 0, 5],
        ] {
            data[address(shape, p)] = true;
        }
        for (dir, n) in [(0, 1), (1, 4), (2, 1), (3, 4), (4, 4), (5, 1)] {
            let mut kept = data.clone();
            enforce(&mut kept, shape, 2, dir);
            assert_eq!(kept.iter().filter(|&&on| on).count(), n);
            assert_eq!(components(&kept, shape, dir).1, 1);
        }
        let original = data.clone();
        enforce(&mut data, shape, 1, 0);
        assert_eq!(components(&data, shape, 0).1, 1);
        assert!(data[address(shape, [0, 2, 4])]);
        assert!(!data[address(shape, [0, 3, 4])]);
        assert!(
            data.iter()
                .zip(original)
                .all(|(&after, before)| !before || after)
        );
    }
}
