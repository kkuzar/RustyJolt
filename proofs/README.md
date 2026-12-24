# Proofs

Lean proves here that a **model** of an algorithm is correct. It does not prove the Rust code: a person wrote the model after the code, and both can differ. To find differences, the model writes test vectors to `vectors/`, and a Rust test compares them with the real functions. This is a test of some inputs, not a proof.

- `coverage.toml`: what is proved, on which model, with which assumptions, and what is not proved.
- `lean/`: the models and proofs. They use only the library that comes with Lean, not Mathlib.
- `rejected/`: wrong proofs that the check must reject.
- `check.sh`: builds the proofs, looks for `sorry` and other axioms, checks all again with the kernel, tries the wrong proofs and compares the vectors. After a change of a model, `check.sh --bless` writes the vectors again.

When you change a modelled Rust function, change the model too. The proofs of Kani are about the Rust code itself and are in the crates.
