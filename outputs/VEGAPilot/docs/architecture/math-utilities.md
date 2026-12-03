# Portable math utilities

Phase 7 provides finite-value checking, validated scalar clamping and angle wrapping, 3D vector arithmetic/norm/normalization, and scalar-first quaternion multiply/conjugate/dot/normalization/vector rotation/sign alignment. The checked normalization functions take an explicit minimum norm so the caller owns near-zero thresholds. Vector rotation normalizes the quaternion and applies `q * (0, v) * conjugate(q)`.

Quaternion operations do not assign a navigation frame by themselves. A call site must document the source and destination frames; the project conventions are body FRD and local navigation NED. The quaternion must be normalized before operations that assume it represents a rotation; `vp_quatf_rotate_vector` handles normalization itself. `vp_quatf_align_sign` preserves the candidate or negates all components to keep its dot product with the reference nonnegative.

This module is general-purpose support, not a complete EKF math backend. It does not implement covariance matrices, coordinate-frame policy, estimator initialization, or flight-control decisions. Those belong to Phase 8 and later and need dedicated numerical review and tests.
