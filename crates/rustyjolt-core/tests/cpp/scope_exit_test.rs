// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `ScopeExit` is a value with a `Drop` implementation in Rust.

use std::cell::Cell;

struct Exit<F: Fn()>(F);

impl<F: Fn()> Drop for Exit<F> {
    fn drop(&mut self) {
        (self.0)();
    }
}

// CPP: ScopeExitTest::TestScopeExitOrder
#[test]
fn test_scope_exit_order() {
    let value = Cell::new(0);
    {
        // Last created should be first destroyed
        let _first = Exit(|| assert_eq!(value.replace(2), 1));
        let _second = Exit(|| assert_eq!(value.replace(1), 0));
        assert_eq!(value.get(), 0);
    }
    assert_eq!(value.get(), 2);
}

// CPP: ScopeExitTest::TestScopeExitRelease
#[test]
fn test_scope_exit_release() {
    let value = Cell::new(0);
    {
        let scope_exit = Exit(|| value.set(value.get() + 1));
        assert_eq!(value.get(), 0);
        // Don't call the exit function anymore
        std::mem::forget(scope_exit);
    }
    assert_eq!(value.get(), 0);
}

// CPP: ScopeExitTest::TestScopeExitInvoke
#[test]
fn test_scope_exit_invoke() {
    let value = Cell::new(0);
    {
        let scope_exit = Exit(|| value.set(value.get() + 1));
        assert_eq!(value.get(), 0);
        drop(scope_exit);
        assert_eq!(value.get(), 1);
        // Should not call again on exit
    }
    assert_eq!(value.get(), 1);
}
