
#include <cmath>
#include <cstdio>
#include <random>

#include "image.hpp"
#include "plane.hpp"

int main() {
    const int rings = 32, cols = 256;
    Image img(rings, cols);


    std::mt19937 gen(7);
    std::normal_distribution<float> noise(0.0f, 0.01f);
    std::uniform_real_distribution<float> u(0.0f, 1.0f);

    for (int r = 0; r < rings; ++r)
        for (int c = 0; c < cols; ++c) {
            if (u(gen) < 0.05f) continue;
            float x = 4.0f + 0.4f * r;
            float y = -6.0f + 12.0f * c / (cols - 1);
            float z = 0.02f * x - 1.5f + noise(gen);
            if (std::hypot(x - 10.0f, y - 1.0f) < 0.4f) z -= 0.08f;
            if (y > 5.0f) z += 1.0f + 0.5f * u(gen);
            img.set(r, c, Point{x, y, z, 0.0f, static_cast<std::uint16_t>(r), 0.0});
        }

    auto plane = fit_plane(img);
    if (!plane) { std::puts("FAIL: no plane found"); return 1; }


    const float k = 1.0f / std::sqrt(1.0f + 0.0004f);
    std::printf("normal  = (%.4f, %.4f, %.4f)   expected (%.4f, 0, %.4f)\n",
                plane->nx, plane->ny, plane->nz, -0.02f * k, k);
    std::printf("d       = %.4f              expected %.4f\n", plane->d, 1.5f * k);

    Eigen::Vector3f hole(10.0f, 1.0f, 0.02f * 10.0f - 1.5f - 0.08f);
    std::printf("pothole bottom distance = %.3f m (expected about -0.08)\n",
                plane->distance(hole));

    Image empty(4, 4);
    std::printf("empty image -> %s\n", fit_plane(empty) ? "plane (WRONG)" : "nullopt (correct)");
    return 0;
}
