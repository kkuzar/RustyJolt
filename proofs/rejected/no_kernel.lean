-- RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
-- SPDX-FileCopyrightText: 2021 Jorrit Rouwe
-- SPDX-FileCopyrightText: 2026 kuzar
-- SPDX-License-Identifier: MIT

-- expect: leanchecker found a problem in no_kernel
-- Lean accepts this file: only the second check with the kernel sees the wrong proof.
import Lean

set_option debug.skipKernelTC true in
theorem one_is_two : 1 = 2 := by
  run_tac do (← Lean.Elab.Tactic.getMainGoal).assign (Lean.mkConst ``True.intro)
