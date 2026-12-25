# What is checked, and how

No part of RustyJolt is proved as a whole. This page says which of these checks the parts have:

| Check | What it shows | What it does not show |
|---|---|---|
| Compared with C++ | Equal bits for the recorded inputs, in single and double precision. The files are in `golden/`; CI also makes 5,000 new records per function | Other inputs |
| Lean | A theorem about a model of the algorithm, for all inputs of the model | That the Rust code is the model: test vectors compare them |
| Kani | A property of the Rust code, for all inputs in the limits of the proof | Anything outside of these limits. Some proofs replace a function: by one that gives any allowed value, or vector instructions by the plain function |
| loom | No wrong result in the orders of threads that it tries, for a few threads and a limited number of preemptions | More threads or more preemptions |
| Tests | The result for the inputs of the test | Other inputs |

The compiler forbids `unsafe` in all crates of this repository. One exception is not our code: the macros of UniFFI write `unsafe` into `rustyjolt-ffi`, see [its README](../crates/rustyjolt-ffi/README.md). `wide` and the standard library contain `unsafe`, and nobody checks them here.

## By part

| Part | Compared with C++ | Proved or model checked | Not covered by a proof |
|---|---|---|---|
| Vectors, matrices, trigonometry | `math.*` | Kani: half floats, compressed unit vectors, `sort4`, `center_angle_around_zero` up to 7π | Most functions, square roots |
| Sorts, binary heap | `core.sort` | Lean, for an order without NaN: the sorts order and lose nothing, one push and one pop of the heap are right | The Rust code itself, repeated pops |
| Hash table | `core.hash_table` | Lean, with a fixed number of buckets: behaves as a simple map | The Rust code itself, growing and rehash, the order of iteration |
| Free list, lock-free hash map | `core.lock_free` | Lean: free list with one thread. loom: both | Lean covers no threads |
| Job system | | loom: sleep and wake-up | More than a few jobs |
| Streams, ObjectStream | `core.stream`, `core.object_stream` | Kani: a short list from any bytes | Strings, ObjectStream, `StateRecorder` |
| GJK | `geom.gjk`, `geom.closest_point` | Kani, with any values for the float results: one step of `intersects` and `get_closest_points` ends or gets nearer, and the first 5 steps of all 4 loops stay in their arrays. The closest point of a line, triangle or tetrahedron names only points that exist | Whether the answer is right. Later steps of the two casts: only an argument, and a fixed limit of steps |
| EPA, convex hull builder | `geom.epa`, `geom.convex_hull` | | Everything: only tests, also with random hulls |
| Triangle tree of a mesh | `geom.triangle_tree`, `phys.mesh` | Lean, for a new mesh and any split: each triangle in one leaf, boxes contain what is below, the stack of 128 is enough, a box query misses no leaf. Kani: packing of nodes and triangles, any bytes in a leaf, the order of the children by their distance | How the split is chosen, trees from saved bytes, rounded vertices in a leaf, float tests of rays and casts |
| Height field | `phys.height_field*` | Kani: packing, places in the buffer, sub shape IDs of fields up to 256 x 256 samples | Sub shape IDs of larger fields |
| Body and sub shape IDs | `physics.body_ids` | Kani: packing | |
| Broad phase quad tree | `physics.quad_tree*`, `physics.broad_phase` | Lean: boxes contain what is below, box queries miss nothing. loom: changes and queries together | Rays, casts and `find_colliding_pairs`. loom: a query while a box changes only in a tree of one node. Lean covers no threads, rounding or NaN |
| Islands | `physics.islands` | Lean: same island exactly when connected. loom: links | Lean covers one thread, and not `finalize` |
| Batches of a large island | `physics.island_splitter` | Lean: each item once, no dynamic body twice in a batch, except in the last split. loom: taking batches, and the constraints in them | Lean covers no threads, not which islands are large, and not the batch numbers |
| Constraints | `phys.constraint*`, `physics.contact_solver` | Lean, with exact fractions: number of steps, axis part, point part, spring. Position steps of 7 parts lower a linear error by the Baumgarte factor. Limits of swing and twist: no change inside; clamped rotations are inside, but for the cone only within 0.000001, if its loop ends before 100 steps | Rounding, real rotations in position steps, the pyramid limits, velocity steps of all other parts, whether the solver converges |
| Contact cache | `physics.manifold_cache` | loom: a reader while a step ends | The memory orderings: the locks of loom hide them |
| List of pairs, job numbers of the find-collision jobs, list of active bodies, locks of several bodies, query locks | | loom | That a waiting writer can stop new readers of a `std` lock: loom does not model it |
| Soft bodies | `phys.soft_body*` | loom: states of the update | The solver |
| Characters | `phys.character*` | loom: the lock of the shared state | The solver |
| Vehicles, ragdolls, hair, all other shapes | `phys.*` | | Everything |
| Ray, box, plane and triangle tests, Morton codes | `geom.*` | Kani: the bits of one coordinate in a Morton code | Everything else |
| Bodies, motion, filters, collision dispatch, manifolds | `physics.*`, `phys.manifold` | | Everything |
| Debug renderer and recorder | `debug.*`, `phys.draw_*` | | Everything |
| CPU backend for compute shaders | `compute.math` | loom: its locks | The shaders: `phys.hair_shaders*` compares them |
| GPU backend for compute shaders | | | Everything. Its results are not equal bits: the tests compare them with a tolerance, and only on the GPUs of CI |

This list is not complete: a part that is not here has no proof.

Whole simulations are compared too: the state after each step of the scenes in `oracle/scenes`, and 144 samples of Jolt for 600 frames.

## Where to look

- Lean: [`proofs/coverage.toml`](../proofs/coverage.toml) lists each theorem with its assumptions and what it leaves out.
- Kani: the functions with `#[kani::proof]` beside the code. Their comments and `kani::assume` give the limits, `kani::stub` the replaced functions.
- loom: the files `tests/loom*.rs` of `rustyjolt-core`, `rustyjolt-compute` and `rustyjolt-physics`.
- Damaged input: the tests `hostile*.rs` and `damaged.rs`.
- The oldest supported compiler is only checked for errors; the tests use the version in `rust-toolchain.toml`.
