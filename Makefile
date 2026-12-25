# RustyJolt (https://github.com/kkuzar/RustyJolt)
# SPDX-FileCopyrightText: 2026 kuzar
# SPDX-License-Identifier: MIT

# Short names for the commands of README.md. `make` lists them.
.PHONY: help test test-single test-double test-quick test-loom test-swift test-kotlin swift-package test-cpp lint window viewer site

SCENE ?= Pyramid
DOUBLE = --features double-precision
ENGINE = -p rustyjolt-math -p rustyjolt-core -p rustyjolt-geometry -p rustyjolt-physics
CPP_GOLDEN = $(CURDIR)/target/golden-new

help: ## Lists the commands
	@sed -n 's/^\([a-z-]*\):.*## /\1|/p' Makefile | awk -F'|' '{ printf "make %-14s %s\n", $$1, $$2 }'

test: test-single test-double ## All tests, in both precisions

test-single: ## All tests, in single precision
	cargo test --workspace

test-double: ## All tests, in double precision
	cargo test --workspace $(DOUBLE)

test-quick: ## Only the physics engine, in single precision. Needs no graphics adapter
	cargo test $(ENGINE)

test-loom: ## Tries the orders of the threads in the lock-free code
	RUSTFLAGS="--cfg loom" cargo test --profile loom -p rustyjolt-core -p rustyjolt-compute -p rustyjolt-physics --test 'loom*'

test-swift: ## The interface for Swift, in both precisions. Needs macOS with Xcode
	crates/rustyjolt-ffi/swift/test.sh
	crates/rustyjolt-ffi/swift/test.sh $(DOUBLE)

test-kotlin: ## The interface for Kotlin, in both precisions. Needs kotlinc and Java, and loads the jar of JNA
	crates/rustyjolt-ffi/kotlin/test.sh
	crates/rustyjolt-ffi/kotlin/test.sh $(DOUBLE)

swift-package: ## The Swift packages in target/swift-package. Needs macOS with Xcode
	crates/rustyjolt-ffi/swift/package.sh

test-cpp: ## Builds the C++ Jolt and compares new inputs with it. Needs cmake 3.23, ninja and clang
	PRECISION=f oracle/golden.sh "$(CPP_GOLDEN)" 1000 2
	RUSTYJOLT_GOLDEN="$(CPP_GOLDEN)" cargo test --release --tests $(ENGINE) \
		-p rustyjolt-stream -p rustyjolt-debug -p rustyjolt-compute --features rustyjolt-physics/debug-renderer

lint: ## Format, clippy, the list of the ported C++ tests, and the rules of the interface for other languages
	cargo fmt --all --check
	cargo clippy --workspace --all-targets -- -D warnings
	cargo clippy --workspace --all-targets $(DOUBLE) -- -D warnings
	cargo xtask manifest --check
	cargo xtask ffi

window: ## Shows a sample in a window: make window SCENE=TankTest
	cargo run --release -p rustyjolt-testbed -- $(SCENE)

viewer: ## Plays a recording of the debug renderer: make viewer FILE=stack.jor
	cargo run --release -p rustyjolt-testbed -- view "$(FILE)"

site: ## The site in target/site: landing page, guide and API. Needs mdbook
	site/build.sh
