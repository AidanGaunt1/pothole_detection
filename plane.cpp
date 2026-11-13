#include "plane.hpp"

#include <algorithm>
#include <cmath>

namespace {

struct Bounds { int r0, r1, c0, c1; };

bool resolve(const Image& img, const Roi& roi, Bounds& b) {
    b.r0 = std::max(0, roi.ring_min);
    b.r1 = std::min(img.rings() - 1, roi.ring_max < 0 ? img.rings() - 1 : roi.ring_max);
    b.c0 = std::max(0, roi.col_min);
    b.c1 = std::min(img.cols() - 1, roi.col_max < 0 ? img.cols() - 1 : roi.col_max);
    return b.r0 <= b.r1 && b.c0 <= b.c1;
}


std::optional<Plane> plane_from_three(const Eigen::Vector3f& a, const Eigen::Vector3f& b,
                                      const Eigen::Vector3f& c, const RansacParams& p) {
    const float s2 = p.min_sample_spacing * p.min_sample_spacing;
    if ((b - a).squaredNorm() < s2 || (c - a).squaredNorm() < s2 || (c - b).squaredNorm() < s2)
        return std::nullopt;

    Eigen::Vector3f n = (b - a).cross(c - a);
    const float len = n.norm();
    if (len < 1e-6f) return std::nullopt;
    n /= len;
    if (n.z() < 0.0f) n = -n;

    const float min_nz = std::cos(p.max_tilt_deg * static_cast<float>(M_PI) / 180.0f);
    if (n.z() < min_nz) return std::nullopt;

    return Plane{n.x(), n.y(), n.z(), -n.dot(a)};
}

}

std::optional<Plane> fit_plane(const Image& img, const Roi& roi, const RansacParams& params) {
    Bounds b;
    if (!resolve(img, roi, b)) return std::nullopt;


    std::vector<Eigen::Vector3f> pts;
    pts.reserve(static_cast<std::size_t>(b.r1 - b.r0 + 1) * (b.c1 - b.c0 + 1));
    for (int r = b.r0; r <= b.r1; ++r)
        for (int c = b.c0; c <= b.c1; ++c)
            if (img.valid(r, c)) pts.push_back(to_vec(img.at(r, c)));

    const int n = static_cast<int>(pts.size());
    const int required =
        std::max(params.min_inliers, static_cast<int>(params.min_inlier_fraction * n));
    if (n < 3 || n < params.min_inliers) return std::nullopt;

    std::mt19937 gen(params.seed);
    std::uniform_int_distribution<int> idx(0, n - 1);

    std::optional<Plane> best;
    int best_count = 0;

    for (int iter = 0; iter < params.iterations; ++iter) {
        auto cand = plane_from_three(pts[idx(gen)], pts[idx(gen)], pts[idx(gen)], params);
        if (!cand) continue;

        int count = 0;
        for (const auto& p : pts)
            if (std::fabs(cand->distance(p)) < params.inlier_threshold) ++count;

        if (count > best_count) { best_count = count; best = cand; }
    }

    if (!best || best_count < required) return std::nullopt;


    Eigen::Vector3f centroid = Eigen::Vector3f::Zero();
    int m = 0;
    for (const auto& p : pts)
        if (std::fabs(best->distance(p)) < params.inlier_threshold) { centroid += p; ++m; }
    centroid /= static_cast<float>(m);

    Eigen::Matrix3f cov = Eigen::Matrix3f::Zero();
    for (const auto& p : pts)
        if (std::fabs(best->distance(p)) < params.inlier_threshold) {
            Eigen::Vector3f q = p - centroid;
            cov += q * q.transpose();
        }

    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3f> eig(cov);
    if (eig.info() != Eigen::Success) return best;
    Eigen::Vector3f nrm = eig.eigenvectors().col(0);
    if (nrm.z() < 0.0f) nrm = -nrm;
    return Plane{nrm.x(), nrm.y(), nrm.z(), -nrm.dot(centroid)};
}
