//! Private bounded scheduling experiment; all geometry remains in mesh_body.
//! Output quotas are logical payload limits, not an allocator/RSS boundary.
#![forbid(unsafe_code)]
use super::*;

pub(super) const MAX_JOBS: usize = 16;
pub(super) const MIN_JOBS: usize = 8;
const MIN_PART_BODIES: usize = 16;
const MIN_PART_RECORDS: usize = 8192;
const MAX_BODY_FACES: usize = 16;
const MAX_BODY_RECORDS: usize = 1024;
const MAX_BODY_RAW_BYTES: usize = 256 * 1024;
const MAX_BATCH_RECORDS: usize = 16384;
const MAX_BATCH_RAW_BYTES: usize = 4 * 1024 * 1024;
const MAX_LANE_VERTICES: usize = 65536;
const MAX_LANE_TRIANGLES: usize = 131072;
const MAX_PENDING_PAYLOAD: usize = 16 * 1024 * 1024;

pub(super) fn workers(part: &Part, requested: usize) -> usize {
    // Do not query the host or allocate batches for default/small conversions.
    if requested < 2 || part.bodies.len() < MIN_PART_BODIES {
        return 1;
    }
    let records = part.bodies.values().try_fold(0usize, |n, body| {
        n.checked_add(body.closure.len())
    });
    if records.is_none_or(|n| n < MIN_PART_RECORDS) {
        return 1;
    }
    requested.min(4).min(std::thread::available_parallelism().map_or(1, |n| n.get()))
}

#[derive(Clone, Copy)]
pub(super) struct Footprint {
    records: usize,
    bytes: usize,
}
impl Footprint {
    pub(super) fn checked_add(self, next: Self) -> Option<Self> {
        let sum = Self {
            records: self.records.checked_add(next.records)?,
            bytes: self.bytes.checked_add(next.bytes)?,
        };
        (sum.records <= MAX_BATCH_RECORDS && sum.bytes <= MAX_BATCH_RAW_BYTES).then_some(sum)
    }
}

pub(super) fn footprint(file: &StepFile<'_>, body: &Body) -> Option<Footprint> {
    if body.faces.is_empty() || body.faces.len() > MAX_BODY_FACES || body.closure.len() > MAX_BODY_RECORDS {
        return None;
    }
    let mut bytes = 0usize;
    for &id in &body.closure {
        bytes = bytes.checked_add(file.entity(id)?.raw().len())?;
        if bytes > MAX_BODY_RAW_BYTES {
            return None;
        }
    }
    Some(Footprint { records: body.closure.len(), bytes })
}

#[derive(Clone, Copy, Debug)]
struct Quota {
    vertices: usize,
    triangles: usize,
}
fn quotas(workers: usize, remaining_vertices: usize, remaining_triangles: usize) -> Option<[Quota; 4]> {
    if !(2..=4).contains(&workers) {
        return None;
    }
    let mut result = [Quota { vertices: 0, triangles: 0 }; 4];
    let mut vertices = 0usize;
    let mut triangles = 0usize;
    for (i, quota) in result[..workers].iter_mut().enumerate() {
        quota.vertices = (remaining_vertices / workers + usize::from(i < remaining_vertices % workers))
            .min(MAX_LANE_VERTICES);
        quota.triangles = (remaining_triangles / workers + usize::from(i < remaining_triangles % workers))
            .min(MAX_LANE_TRIANGLES);
        if quota.vertices == 0 || quota.triangles == 0 {
            return None;
        }
        vertices = vertices.checked_add(quota.vertices)?;
        triangles = triangles.checked_add(quota.triangles)?;
    }
    let payload = vertices.checked_mul(std::mem::size_of::<crate::mesh::Vertex>())?
        .checked_add(triangles.checked_mul(3)?.checked_mul(std::mem::size_of::<u32>())?)?;
    (vertices <= remaining_vertices && triangles <= remaining_triangles && payload <= MAX_PENDING_PAYLOAD)
        .then_some(result)
}

fn lane<const BORROWED: bool>(
    file: &StepFile<'_>, id: u64, part: &Part, jobs: &[LeafJob<'_>],
    config: Config, mut quota: Quota,
) -> Result<Vec<FastMesh>, FastPathError> {
    let mut results = Vec::with_capacity(jobs.len());
    for job in jobs {
        let limited = Config { max_vertices: quota.vertices, max_triangles: quota.triangles, ..config };
        let mesh = mesh_body::<BORROWED>(file, id, part, job.solid, job.body, job.colored, limited)?;
        // Counts are subtracted before keeping another output in this lane.
        // These internal errors are discarded and replayed with original caps.
        quota.vertices = quota.vertices.checked_sub(mesh.mesh.vertices.len())
            .ok_or_else(|| limit("speculative leaf vertex quota"))?;
        quota.triangles = quota.triangles.checked_sub(mesh.mesh.indices.len() / 3)
            .ok_or_else(|| limit("speculative leaf triangle quota"))?;
        results.push(mesh);
    }
    Ok(results)
}

/// Some contains one successful mesh per input job in the original order.
/// None means every started worker is joined and all outputs dropped: caller
/// must replay the whole batch serially with its original Config and fold.
pub(super) fn run<const BORROWED: bool>(
    file: &StepFile<'_>, id: u64, part: &Part, jobs: &[LeafJob<'_>],
    config: Config, workers: usize, remaining_vertices: usize, remaining_triangles: usize,
) -> Option<Vec<FastMesh>> {
    if jobs.len() < MIN_JOBS || jobs.len() > MAX_JOBS || workers > jobs.len() {
        return None;
    }
    let quotas = quotas(workers, remaining_vertices, remaining_triangles)?;
    std::thread::scope(|scope| {
        let mut handles = Vec::with_capacity(workers - 1);
        let mut spawn_failed = false;
        for worker in 0..workers - 1 {
            let start = jobs.len() * worker / workers;
            let end = jobs.len() * (worker + 1) / workers;
            let selected = &jobs[start..end];
            let quota = quotas[worker];
            match std::thread::Builder::new().stack_size(2 * 1024 * 1024)
                .spawn_scoped(scope, move || lane::<BORROWED>(file, id, part, selected, config, quota))
            {
                Ok(handle) => handles.push(handle),
                Err(_) => { spawn_failed = true; break; }
            }
        }
        let caller = if spawn_failed {
            Ok(Ok(Vec::new()))
        } else {
            let start = jobs.len() * (workers - 1) / workers;
            std::panic::catch_unwind(|| {
                lane::<BORROWED>(file, id, part, &jobs[start..], config, quotas[workers - 1])
            })
        };
        let mut failed = spawn_failed;
        let mut first_panic = None;
        let mut results = Vec::with_capacity(jobs.len());
        // Lanes are contiguous and joined in source order; geometry and floats
        // are never folded across threads. The caller does the original fold.
        for outcome in handles.into_iter().map(|handle| handle.join()).chain(std::iter::once(caller)) {
            match outcome {
                Ok(Ok(mut meshes)) => results.append(&mut meshes),
                Ok(Err(_)) => failed = true,
                Err(payload) => {
                    if first_panic.is_none() { first_panic = Some(payload); }
                }
            }
        }
        if let Some(payload) = first_panic {
            drop(results);
            std::panic::resume_unwind(payload);
        }
        if failed || results.len() != jobs.len() {
            drop(results);
            None
        } else {
            Some(results)
        }
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn positive_quotas_partition_remaining_counts_and_logical_payload() {
        for workers in [2, 3, 4] {
            for (vertices, triangles) in [(8000000, 12000000), (100003, 200007), (4096, 8192)] {
                let quotas = quotas(workers, vertices, triangles).unwrap();
                let total_vertices: usize = quotas.iter().map(|q| q.vertices).sum();
                let total_triangles: usize = quotas.iter().map(|q| q.triangles).sum();
                assert!(total_vertices <= vertices);
                assert!(total_triangles <= triangles);
                let payload = total_vertices * std::mem::size_of::<crate::mesh::Vertex>()
                    + total_triangles * 3 * std::mem::size_of::<u32>();
                assert!(payload <= 16 * 1024 * 1024);
                assert!(quotas[..workers].iter().all(|q| q.vertices > 0 && q.triangles > 0));
            }
        }
    }
}
