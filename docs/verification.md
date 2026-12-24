# What is checked, and how

No part of RustyJolt is proved as a whole. This page says for each part which of these checks it has:

| Check | What it shows | What it does not show |
|---|---|---|
| Compared with C++ | Equal bits for the recorded inputs, in single and double precision. The files are in `golden/`; CI also makes 5,000 new records per function | Other inputs |
| Lean | A theorem about a model of the algorithm, for all inputs of the model | That the Rust code is the model: test vectors compare them |
| Kani | A property of the Rust code itself, for all inputs in the limits of the proof | Anything outside of these limits |
| loom | No wrong result in the orders of threads that it tries, for a few threads and a limited number of preemptions | More threads or more preemptions |
| Tests | The result for the inputs of the test | Other inputs |

The compiler forbids `unsafe` in all crates of this repository. `wide` and the standard library contain `unsafe`, and nobody checks them here.

## By part

| Part | Compared with C++ | Proved or model checked | Not covered by a proof |
|---|---|---|---|
| Vectors, matrices, trigonometry | `math.*` | Kani: half floats, compressed unit vectors, `sort4` | Most functions, square roots |
| Sorts, binary heap | `core.sort` | Lean: ordered, nothing lost | The Rust code itself |
| Hash table | `core.hash_table` | Lean: behaves as a simple map | The Rust code itself |
| Free list, lock-free hash map | `core.lock_free` | Lean: free list with one thread. loom: both | Lean covers no threads |
| Job system | | loom: sleep and wake-up | More than a few jobs |
| Streams, ObjectStream | `core.stream`, `core.object_stream` | Kani: a short list from any bytes | Strings, ObjectStream, `StateRecorder` |
| GJK | `geom.gjk`, `geom.closest_point` | Kani: one step of `intersects` and `get_closest_points` ends or gets nearer, also with NaN; the first 5 steps of all 4 loops | Later steps of the two casts: only an argument, and a fixed limit of steps |
| EPA, convex hull builder | `geom.epa`, `geom.convex_hull` | | Everything: only tests, also with random hulls |
| Triangle tree of a mesh | `geom.triangle_tree`, `phys.mesh` | Kani: packing of nodes and triangles, any bytes in a leaf | The builder and the walk over the nodes |
| Height field | `phys.height_field*` | Kani: packing, places in the buffer, sub shape IDs of small fields | Sub shape IDs above 256 samples |
| Body and sub shape IDs | `physics.body_ids` | Kani: packing | |
| Broad phase quad tree | `physics.quad_tree*`, `physics.broad_phase` | Lean: boxes contain what is below, box queries miss nothing. loom: changes and queries together | Rays; Lean covers no threads, rounding or NaN |
| Islands | `physics.islands` | Lean: same island exactly when connected. loom: links | |
| Batches of a large island | `physics.island_splitter` | Lean: each item once, no body twice in a batch. loom: taking batches | |
| Constraints | `phys.constraint*`, `physics.contact_solver` | Lean, with exact fractions: number of steps, axis part, point part, spring | Rounding, position steps, limits of swing and twist, all other parts, whether the solver converges |
| Contact cache, lists of pairs and active bodies, query locks | `physics.manifold_cache` | loom | |
| Soft bodies | `phys.soft_body*` | loom: states of the update | The solver |
| Characters | `phys.character*` | loom: the lock of the shared state | The solver |
| Vehicles, ragdolls, hair, all other shapes | `phys.*` | | Everything |
| CPU backend for compute shaders | `compute.math` | loom: its locks | The shaders: `phys.hair_shaders*` compares them |

Whole simulations are compared too: the state after each step of the scenes in `oracle/scenes`, and 144 samples of Jolt for 600 frames.

## Where to look

- Lean: [`proofs/coverage.toml`](../proofs/coverage.toml) lists each theorem with its assumptions and what it leaves out.
- Kani: the functions with `#[kani::proof]` beside the code. The comment of each says its limits.
- loom: the files `tests/loom*.rs` of `rustyjolt-core`, `rustyjolt-compute` and `rustyjolt-physics`.
- Damaged input: the tests `hostile*.rs`.
- The oldest supported compiler is only checked for errors; the tests use the version in `rust-toolchain.toml`.
