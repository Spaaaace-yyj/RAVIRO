# Vendored OpenVINS
Upstream: https://github.com/rpng/open_vins
Pinned revision: 69488123ed9362dd44b6f28e7f4680abbff1442b
License: GNU GPL v3 or later; see LICENSE and original code headers.
The upstream estimator, feature tracker, initialization and simulation source files
included here are unmodified, as are the two Euroc configuration templates.
UPSTREAM_BLOBS.txt records the original Git blob hashes (verified at import).
The rest of upstream (ROS wrappers, evaluation, datasets, docs) is not vendored.
RAVIRO builds this source via cmake/openvins.cmake; ROS integration and calibration
are maintained outside the vendored directory. The original OpenVINS authors
and contributors retain copyright; RAVIRO additions are GPL-3.0-or-later.
