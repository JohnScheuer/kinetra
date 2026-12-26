# Reproducing the project

Run commands from the project root. The test target's required working directory is the project root. These commands are documented from authenticated R4 and R4-R1 evidence; they were not executed in the R5 assembly.

## Environment and dependencies

Observed environment: Ubuntu 22.04.5 LTS under WSL2 x86_64; CMake 3.22.1; Ninja 1.13.2; GNU C/C++ 11.4.0. The selected distribution includes Eigen 3.4.0, MuJoCo 4.2.0 and doctest 2.5.3. No dependency installation or network access was needed for the observed R4 builds. Do not invoke `scripts/fetch_deps.sh` for an offline reproduction. The configured MuJoCo library is `third_party/mujoco-4.2.0/lib/libmujoco.so.4.2.0`.

## Release

```sh
cmake -S . -B build/release -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build/release --parallel 2
ctest --test-dir build/release --output-on-failure --verbose
```

R4 configured and built successfully. CTest completed successfully: 46/46 cases and 89,184/89,184 assertions passed.

## Debug with ASan and UBSan

```sh
cmake -S . -B build/debug-asan-ubsan -G Ninja -DCMAKE_BUILD_TYPE=Debug '-DKINETRA_SANITIZE=address;undefined'
cmake --build build/debug-asan-ubsan --parallel 2
ctest --test-dir build/debug-asan-ubsan --output-on-failure --verbose
```

R4-R1 completed the test body: doctest reported 46/46 cases and 89,184/89,184 assertions passed. Sanitizer instrumentation was recorded across 27 translation units. No ASan or UBSan diagnostic was observed. CTest returned status 8 after LeakSanitizer emitted a fatal runtime diagnostic with a ptrace-related hint. The cause of the tracing condition is not established; leak-detection completion is not established. This is not an unconditional sanitizer pass and does not establish absence of memory leaks. The earlier bounded timeout is preserved; its root cause was not established.

## Historical experimental context

The historical Phase 5.2-C evidence remains distinct from current R4 reproduction. It records 72 multi-seed outcomes (64 PASS, 8 DEGRADED, 0 FAIL), 24/24 adaptive outcomes as PASS, and 34 CSV files with 482,472 rows. The documented non-timing comparison found zero unexpected differences within its stated scope. Historical benchmark values retain their original environment context and were not reproduced during R4. The unfavorable adaptive result under the 4 N disturbance condition remains disclosed. These historical observations are not new R4 or R5 results.

## Local viewer

From the project root, the viewer can be served on loopback:

```sh
python3 -m http.server 8000 --bind 127.0.0.1
```

Then open `http://localhost:8000/web/` and stop the server with Ctrl-C. This command was not executed during R5.

## Limits

Results are simulation-derived. No hard-real-time or WCET guarantee, physical-robot validation, sim-to-real validation, industrial certification, or unsupported embodied-AI/reinforcement-learning claim is established. Screenshot-to-frame cryptographic linkage, temporary dashboard dataset availability, recovered replay provenance and historical byte identity, and exact attribution of historical QPOS warnings retain qualifications. The 4 N adaptive outcome is unfavorable as described above.
