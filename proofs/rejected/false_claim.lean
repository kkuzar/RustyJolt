-- expect: is false
-- The last split is an exception: here its batch has body 0 twice. The same claim without the exception must fail.
import LargeIslandSplitter
open LargeIslandSplitter

theorem no_exception :
    ((iteration [⟨0, some 0, none, true⟩, ⟨1, some 0, none, true⟩] [] 16 0 0).flatMap fun b =>
      b.items.flatMap fun i => (i.map Item.bodies).getD []).Nodup := by
  decide
