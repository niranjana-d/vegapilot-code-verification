# Local NED to geodetic conversion

`vp_navigation_ned_to_geodetic()` is the bounded inverse of the navigation module's home-relative WGS-84 local tangent conversion. It validates finite NED input, the captured home datum, and configured maximum horizontal local radius. The returned altitude uses the same absolute datum as home and is computed as home altitude minus NED down. It rejects ellipsoid-singular/polar horizontal cases and leaves the output untouched on rejection.

The conversion reconstructs horizontal ECEF position from the home tangent basis and obtains geodetic latitude/longitude with an iterative WGS-84 ECEF inverse. The configured local radius bounds the approximation inherent in using a local tangent plane. Regression source covers a forward/reverse/forward coordinate round trip and out-of-radius rejection. It has not been built or run in this environment.
