# PROPOSED third-party licensing index

The adopted KINETRA first-party license is Apache-2.0 only for material over which the owner has licensing authority. Third-party materials retain their independent terms. This index is a proposal and is not a blanket relicensing statement.

- **Eigen 3.4.0:** keep the selected `third_party/eigen-3.4.0/COPYING.README` and all selected `COPYING.*` texts unchanged, together with source-header notices. The archived README describes MPL-2.0 as primary and notes some third-party BSD/LGPL code. Preserve the selected license suite; this is not a legal certification of per-file mapping.
- **MuJoCo 4.2.0:** retain `third_party/mujoco-4.2.0/LICENSE` and the complete `THIRD_PARTY_NOTICES` verbatim with the selected headers and binary.
- **doctest 2.5.3:** the selected header exactly matches the owner-retrieved v2.5.3 reference. Include the verbatim MIT text at `third_party/doctest/LICENSE.txt`; preserve the header attribution to Viktor Kirilov.
- **Three.js revision 160:** the selected module exactly matches the owner-retrieved r160 reference. Include the verbatim MIT text at `web/vendor/THREEJS-LICENSE.txt` and preserve the Three.js authors copyright notice.
- **OrbitControls r160:** selected bytes exactly match the owner-retrieved official r160 reference. The same r160 MIT license file is proposed for this matching module; retain its source and attribution content unchanged.

The source matches establish content identity with the owner-retrieved references, not independent network transport verification or immutable commit identity. No generic root `NOTICE` is proposed.
