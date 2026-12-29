# Vendored OpenVINS
Upstream: https://github.com/rpng/open_vins
Pinned revision: 69488123ed9362dd44b6f28e7f4680abbff1442b
License: GNU GPL v3 or later; see LICENSE and original code headers.
The upstream estimator, feature tracker, initialization and simulation source files
were imported unmodified in P28, as were the two Euroc configuration templates.
P28-A patches exactly six imported files (VioManager and two updater .h/.cpp pairs)
for mixed-camera lifecycle and diagnostics; the native equations remain unchanged.
P28A_PATCHED_BLOBS.txt records the original and patched hashes;
ov_msckf/src/core/RaviroAsyncCamera.h is a new RAVIRO GPLv3+ policy header.
UPSTREAM_BLOBS.txt records the original Git blob hashes (verified at import).
The rest of upstream (ROS wrappers, evaluation, datasets, docs) is not vendored.
RAVIRO builds this source via cmake/openvins.cmake; ROS integration and calibration
are maintained outside the vendored directory. The original OpenVINS authors
and contributors retain copyright; RAVIRO additions are GPL-3.0-or-later.

P28-E: opt-in virtual initialization hook, per-sample white-noise covariance metadata in native and fast propagation, and immutable prepared KLT image/pyramid support. See P28E_PATCHED_BLOBS.txt, docs/reviews/P28E_20261229.md. Original license and historical blob manifests are retained.
