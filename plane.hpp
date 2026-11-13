#pragma once
#include <optional>
#include <random>

#include <Eigen/Dense>

#include "image.hpp"

struct Plane {
    float nx, ny, nz, d;   // n·p + d = 0, n unit length, nz > 0 (points up)

    float distance(const Eigen::Vector3f& p) const {   // signed: + above, - below
        return nx * p.x() + ny * p.y() + nz * p.z() + d;
    }
};

// Region of interest, inclusive bounds. Defaults to the whole grid.
struct Roi {
    int ring_min = 0, ring_max = -1;   // -1 = last ring
    int col_min = 0, col_max = -1;     // -1 = last column
};

struct RansacParams {
    int iterations = 150;
    float inlier_threshold = 0.03f;      // m: max |distance| to count as road
    float min_sample_spacing = 0.5f;     // m: sample points closer than this are rejected
    float max_tilt_deg = 15.0f;          // reject planes steeper than this from horizontal
    int min_inliers = 50;                // absolute floor
    float min_inlier_fraction = 0.3f;    // of valid points in the ROI
    int max_draw_attempts = 20;          // per sample, to skip NaN cells
    unsigned seed = 42;
};

inline Eigen::Vector3f to_vec(const Point& p) { return {p.x, p.y, p.z}; }

// Fits the dominant road plane in the ROI. Returns std::nullopt when no
// trustworthy plane exists (too few valid points, degenerate samples,
// tilted fit, insufficient inlier support).
std::optional<Plane> fit_plane(const Image& img, const Roi& roi = {},
                               const RansacParams& params = {});
