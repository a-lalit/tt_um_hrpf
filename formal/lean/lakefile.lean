import Lake
open Lake DSL

package hrpf_formal where
  leanOptions := #[
    ⟨`autoImplicit, false⟩
  ]

lean_lib Hrpf where
  roots := #[`Hrpf.NCO, `Hrpf.BitStuff, `Hrpf.CRC, `Hrpf.EfpgaDag, `Hrpf.TokenMailbox, `Hrpf.SramArbiter]

@[default_target]
lean_exe «hrpf-verify» where
  root := `Main
