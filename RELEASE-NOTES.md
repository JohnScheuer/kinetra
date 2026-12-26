# KINETRA Profile B Release Candidate

This unversioned candidate selectively distributes KINETRA's supported robotics, control, planning, simulation, runtime and visualization capabilities. It includes the C++ control and simulation project, selected runtime assets, bilingual documentation, licensing notices, and historical experimental assets as a separate archive.

R4 Release reproduction completed successfully: 46/46 test cases and 89,184/89,184 assertions. R4-R1 Debug ASan/UBSan completed the doctest body with the same case/assertion totals and no ASan/UBSan diagnostic observed, but CTest returned status 8 after a fatal LeakSanitizer runtime diagnostic with a ptrace-related hint. Leak detection completion and the cause of the tracing condition remain unestablished. These are recorded reproductions, not new R5 execution.

All experiments are simulation-derived. The historical record includes 64 PASS, 8 DEGRADED and 0 FAIL among 72 multi-seed outcomes, and preserves the unfavorable adaptive result under 4 N disturbance. No physical-robot or sim-to-real validation, hard-real-time or WCET guarantee, industrial certification, or unrestricted experimental claim is established.

First-party material is licensed under the owner-adopted Apache-2.0 scope; third-party components retain their notices and qualifications. CosmosPro terms remain unresolved. Showcase V3 is a separate proposed release asset accepted with documentary qualifications; its bilingual provenance notice records owner declarations and unresolved component linkage. This candidate has not been adopted or published.
