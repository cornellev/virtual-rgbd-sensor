# Minecraft Cartographer

## Occupancy Grid Compression
**Combination of Minecraft chunking, adaptive multi-resolution compression, submap organization, and temporal/spatial caching*. 

We have a local occupancy grid at each update frame that is uncompressed and at it's original resolution. 

Then, we have a global submap manag_er, that splits the map spatially indexed submaps. Within these submaps are chunks. These submaps may be cached in RAM or on disk. 
1) _Submap_: locally constructed map with its own  coordinate frame and pose. Can contain multiple chunks. We store this in local frame in case need to update pose to global occupancy grid projection.
2) _Chunk_: spatially indexed region in the global coordinate system.
Use of submap system allows for global pose corrections. We would correct the submap pose, identify corresponding global chunks and update their representations accordingly.

RAM contains active and decompressed chunks that have been recently accessed or are spatially near the vehicle. Persistent storage contains compressed chunks and fine-resolution backing data. In the case of compressed representations, the global map manager does not store these, but knows what submap and chunk they belong to. 

Within the fixed-size chunks, we independently determine how much detail each chunk requires with palette. 

Chunk complexity is determined by:
1) Occupancy-state diversity: meaning how many distinct occupied states occur.
2) Spatial variation: how frequently neighboring cells have different occupancy values. 
3) Boundary density: count transitions between neighboring free and occupied cells. 
The score is $C_i = \alpha V_i + \beta B_i + \gamma U_i$, where $V_i$ is spatial variation, $B_i$ is boundary density, $U_i$ is uncertainty. 

Suppose the vehicle revisits a previously explored chunk:
1) Local occupancy grid is mapped into global coordinates, then we identify intersecting chunk IDs.
2) Retrieve chunk from RAM cache or persistent storage.
3) Decompress the chunk.
4) Apply occupancy updates (probabilistic log-odds?).
5) Recalculate complexity of the updated chunk.
6) Store updated chunk.

We will have three storage states:
1) Uncompressed chunks that are surrounding the vehicle, have been recently observed, or needed in immediate planning. Stored in RAM.
2) Compressed chunks that were recently explored but inactive, or just waiting decompression. In RAM.
3) Distant historical regions that are unlikely to be accessed soon. These are compressed and stored in disk.
Do this via LRU with a spatial component.
    
```rust
pub struct GlobalMap {
    grid: Costmap2D,
    /// Where the lidar sits in the local map's own coordinates.
    sensor_x: f32,
    sensor_y: f32,
    pending: Vec<Diff>
}
```

```rust
pub struct GlobalMap {
    submaps: HashMap<SubmapId, Submap>,
    chunks: HashMap<ChunkId, ChunkMetadata>,
    cache: ChunkCache,
    pending: Vec<Diff>
}

struct Submap {
    pose: Transform,
    chunk_ids: Vec<ChunkId>
}

// some sort of heirarchical grouping of chunks into regions
// lazy loading and caching
enum Chunk {
    Dense(CostMap),
    Quadtree(QuadTree),
    Compressed (u8)// packed bit depicting quantized flattened occpancy values
}

struct ChunkMetadata {
    resolution: f32,
    complexity: f32,
    storage_location: StorageLocation,
    chunk: Chunk,
    last_access: Instant,
    verion: u64
}

enum StorageLocation {
    Ram,
    Disk(PathBuf),
}

impl Submap {
    pub fn chunk_idx(&self, idx: usize) -> u8 {
        floor(idx / (self.chunk_size as usize)) 
    }

    pub fn chunk() {

    }

    pub fn dechunk() {

    }
}

```

So:
1) Fixed-size sparse chunks: Keep your existing Costmap2D as the dense chunk representation.
2) Uniform-node optimization: Represent completely unknown or homogeneous regions using a single node.
3) Quadtree AMR: Subdivide chunks where occupancy boundaries and spatial variation require more detail.
4) LZ4 compression: Compress inactive chunk payloads for disk storage.
5) Multi-resolution planning: Use coarse representations for global route planning and fine representations for local obstacle avoidance.

## Submap Joining of Local and Global Occupancy Frames
How to update the global frame with the local frame, even with noisy pose: https://ieeexplore.ieee.org/document/10802536