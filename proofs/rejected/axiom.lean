-- expect: uses the axiom cheat
import Audit

axiom cheat : 1 = 2

theorem one_is_two : 1 = 2 := cheat

#audit
