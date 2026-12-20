//! What the cell model needs of a binary glTF mesh: its triangles' area and, per connected piece,
//! its bounding box. Node transforms are not applied (the meshes etendue writes for a cell's kit
//! carry their vertices in the part's frame).

use std::collections::HashMap;
use std::path::Path;

use crate::error::CoreError;

/// One connected piece of a mesh.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MeshPiece {
    /// Its surface area (m²).
    pub area_m2: f64,
    pub min: [f64; 3],
    pub max: [f64; 3],
}

fn err(path: &Path, what: &str) -> CoreError {
    CoreError::ImportError(format!("{}: {what}", path.display()))
}

fn u32_at(b: &[u8], at: usize) -> Option<u32> {
    b.get(at..at + 4)
        .map(|s| u32::from_le_bytes([s[0], s[1], s[2], s[3]]))
}

/// The connected pieces of every mesh in the GLB file at `path`.
///
/// # Errors
/// An unreadable file or one that is not a GLB with float positions.
pub fn mesh_pieces(path: &Path) -> Result<Vec<MeshPiece>, CoreError> {
    let bytes = std::fs::read(path).map_err(|e| err(path, &e.to_string()))?;
    if bytes.get(0..4) != Some(b"glTF") {
        return Err(err(path, "not a binary glTF"));
    }
    let (mut json, mut bin): (Option<serde_json::Value>, Option<&[u8]>) = (None, None);
    let mut at = 12;
    while at + 8 <= bytes.len() {
        let len = u32_at(&bytes, at).ok_or_else(|| err(path, "truncated"))? as usize;
        let kind = u32_at(&bytes, at + 4).ok_or_else(|| err(path, "truncated"))?;
        let chunk = bytes
            .get(at + 8..at + 8 + len)
            .ok_or_else(|| err(path, "truncated chunk"))?;
        match kind {
            0x4E4F_534A => {
                json = Some(serde_json::from_slice(chunk).map_err(|e| err(path, &e.to_string()))?);
            }
            0x004E_4942 => bin = Some(chunk),
            _ => {}
        }
        at += 8 + len;
    }
    let (json, bin) = (
        json.ok_or_else(|| err(path, "no JSON chunk"))?,
        bin.unwrap_or(&[]),
    );
    let accessor = |index: u64| -> Option<(Vec<u8>, usize, u64, usize)> {
        let acc = json["accessors"].get(index as usize)?;
        let view = json["bufferViews"].get(acc["bufferView"].as_u64()? as usize)?;
        let offset = view["byteOffset"].as_u64().unwrap_or(0) as usize
            + acc["byteOffset"].as_u64().unwrap_or(0) as usize;
        let count = acc["count"].as_u64()? as usize;
        let component = acc["componentType"].as_u64()?;
        let stride = view["byteStride"].as_u64().unwrap_or(0) as usize;
        let len = view["byteLength"].as_u64()? as usize;
        let data = bin.get(offset..(offset + len).min(bin.len()))?.to_vec();
        Some((data, count, component, stride))
    };
    let mut pieces = Vec::new();
    for mesh in json["meshes"].as_array().into_iter().flatten() {
        for prim in mesh["primitives"].as_array().into_iter().flatten() {
            let pos_index = prim["attributes"]["POSITION"]
                .as_u64()
                .ok_or_else(|| err(path, "a primitive without positions"))?;
            let (data, count, component, stride) =
                accessor(pos_index).ok_or_else(|| err(path, "bad position accessor"))?;
            if component != 5126 {
                return Err(err(path, "positions are not 32-bit floats"));
            }
            let stride = if stride == 0 { 12 } else { stride };
            let f = |at: usize| {
                data.get(at..at + 4)
                    .map(|s| f64::from(f32::from_le_bytes([s[0], s[1], s[2], s[3]])))
            };
            let positions: Vec<[f64; 3]> = (0..count)
                .map(|i| Some([f(i * stride)?, f(i * stride + 4)?, f(i * stride + 8)?]))
                .collect::<Option<_>>()
                .ok_or_else(|| err(path, "positions run past the buffer"))?;
            let indices: Vec<usize> = match prim["indices"].as_u64() {
                None => (0..count).collect(),
                Some(i) => {
                    let (d, n, c, _) =
                        accessor(i).ok_or_else(|| err(path, "bad index accessor"))?;
                    let size = match c {
                        5121 => 1,
                        5123 => 2,
                        5125 => 4,
                        _ => return Err(err(path, "unknown index type")),
                    };
                    (0..n)
                        .map(|k| {
                            let s = d.get(k * size..k * size + size)?;
                            Some(match size {
                                1 => usize::from(s[0]),
                                2 => usize::from(u16::from_le_bytes([s[0], s[1]])),
                                _ => u32::from_le_bytes([s[0], s[1], s[2], s[3]]) as usize,
                            })
                        })
                        .collect::<Option<_>>()
                        .ok_or_else(|| err(path, "indices run past the buffer"))?
                }
            };
            pieces.extend(connected(&positions, &indices));
        }
    }
    Ok(pieces)
}

fn connected(positions: &[[f64; 3]], indices: &[usize]) -> Vec<MeshPiece> {
    // Vertices that share a position are one vertex (meshes split them for flat normals).
    let key = |p: &[f64; 3]| p.map(|v| (v * 1e6).round() as i64);
    let mut canonical: HashMap<[i64; 3], usize> = HashMap::new();
    let ids: Vec<usize> = positions
        .iter()
        .enumerate()
        .map(|(i, p)| *canonical.entry(key(p)).or_insert(i))
        .collect();
    let mut parent: Vec<usize> = (0..positions.len()).collect();
    fn find(parent: &mut [usize], mut i: usize) -> usize {
        while parent[i] != i {
            parent[i] = parent[parent[i]];
            i = parent[i];
        }
        i
    }
    let triangles: Vec<[usize; 3]> = indices
        .as_chunks::<3>()
        .0
        .iter()
        .filter(|t| t.iter().all(|&i| i < positions.len()))
        .map(|t| [ids[t[0]], ids[t[1]], ids[t[2]]])
        .collect();
    for t in &triangles {
        let a = find(&mut parent, t[0]);
        for &v in &t[1..] {
            let b = find(&mut parent, v);
            parent[b] = a;
        }
    }
    let mut by_root: HashMap<usize, MeshPiece> = HashMap::new();
    for t in &triangles {
        let root = find(&mut parent, t[0]);
        let [a, b, c] = t.map(|i| nalgebra::Vector3::from(positions[i]));
        let area = 0.5 * (b - a).cross(&(c - a)).norm();
        let piece = by_root.entry(root).or_insert(MeshPiece {
            area_m2: 0.0,
            min: [f64::MAX; 3],
            max: [f64::MIN; 3],
        });
        piece.area_m2 += area;
        for v in [a, b, c] {
            for k in 0..3 {
                piece.min[k] = piece.min[k].min(v[k]);
                piece.max[k] = piece.max[k].max(v[k]);
            }
        }
    }
    let mut out: Vec<MeshPiece> = by_root.into_values().collect();
    out.sort_by(|a, b| {
        a.min
            .partial_cmp(&b.min)
            .unwrap_or(std::cmp::Ordering::Equal)
    });
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn two_separate_triangles_are_two_pieces_and_shared_positions_join() {
        let p = [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [5.0, 0.0, 0.0],
            [6.0, 0.0, 0.0],
            [5.0, 1.0, 0.0],
            // A copy of vertex 1, joined to the first triangle by position.
            [1.0, 0.0, 0.0],
            [1.0, 1.0, 0.0],
        ];
        let pieces = connected(&p, &[0, 1, 2, 3, 4, 5, 6, 7, 2]);
        assert_eq!(pieces.len(), 2);
        assert!((pieces[0].area_m2 - 1.0).abs() < 1e-12);
        assert!((pieces[1].area_m2 - 0.5).abs() < 1e-12);
    }
}
