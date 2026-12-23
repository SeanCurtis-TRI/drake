#include "drake/geometry/render_gl/internal_pbr.h"

#include <cmath>
#include <vector>

#include <gtest/gtest.h>

#include "drake/common/test_utilities/eigen_matrix_compare.h"

namespace drake {
namespace geometry {
namespace render_gl {
namespace internal {
namespace {

using Eigen::Vector2d;
using Eigen::Vector2f;
using Eigen::Vector3d;
using Eigen::Vector3f;

GTEST_TEST(PbrTest, SrgbConversion) {
  EXPECT_FLOAT_EQ(SrgbToLinear(0.0f), 0.0f);
  EXPECT_FLOAT_EQ(SrgbToLinear(1.0f), 1.0f);
  // Reference values from the sRGB definition (IEC 61966-2-1).
  EXPECT_NEAR(SrgbToLinear(0.5f), 0.214041f, 1e-6);
  EXPECT_NEAR(SrgbToLinear(0.04f), 0.04f / 12.92f, 1e-7);
  for (int i = 0; i <= 255; ++i) {
    const float encoded = i / 255.0f;
    EXPECT_NEAR(LinearToSrgb(SrgbToLinear(encoded)), encoded, 1e-6);
  }
}

GTEST_TEST(PbrTest, EquirectangularMapping) {
  constexpr double kEps = 1e-14;
  // The documented landmarks.
  EXPECT_TRUE(CompareMatrices(EquirectangularDirection(0.5, 0.5),
                              Vector3d(1, 0, 0), kEps));
  EXPECT_TRUE(CompareMatrices(EquirectangularDirection(0.25, 0.5),
                              Vector3d(0, 1, 0), kEps));
  EXPECT_TRUE(CompareMatrices(EquirectangularDirection(0.75, 0.5),
                              Vector3d(0, -1, 0), kEps));
  EXPECT_TRUE(CompareMatrices(EquirectangularDirection(0.0, 0.5),
                              Vector3d(-1, 0, 0), kEps));
  EXPECT_NEAR(EquirectangularDirection(0.3, 0.0).z(), 1.0, kEps);
  EXPECT_NEAR(EquirectangularDirection(0.3, 1.0).z(), -1.0, kEps);

  // Round trip away from the poles and the seam.
  for (double u : {0.01, 0.2, 0.5, 0.77, 0.99}) {
    for (double v : {0.05, 0.3, 0.5, 0.81, 0.95}) {
      const Vector3d dir = EquirectangularDirection(u, v);
      EXPECT_NEAR(dir.norm(), 1.0, kEps);
      EXPECT_TRUE(
          CompareMatrices(EquirectangularUv(3 * dir), Vector2d(u, v), 1e-12));
    }
  }
}

// Creates an image whose radiance is given by the function of direction.
template <typename Func>
EquirectangularImage MakeImage(int width, int height, Func radiance) {
  EquirectangularImage image{width, height, {}};
  image.rgb.resize(3 * width * height);
  for (int r = 0; r < height; ++r) {
    for (int c = 0; c < width; ++c) {
      const Vector3d dir =
          EquirectangularDirection((c + 0.5) / width, (r + 0.5) / height);
      const Vector3f value = radiance(dir);
      float* p = &image.rgb[3 * (r * width + c)];
      p[0] = value.x();
      p[1] = value.y();
      p[2] = value.z();
    }
  }
  return image;
}

// A uniform environment reflects its radiance from a white Lambertian surface
// in every direction (the "furnace test").
GTEST_TEST(PbrTest, IrradianceShUniform) {
  const EquirectangularImage image = MakeImage(128, 64, [](const Vector3d&) {
    return Vector3f(1.0, 0.5, 2.0);
  });
  const IrradianceSh sh = ComputeIrradianceSh(image);
  for (const Vector3f& n : {Vector3f(1, 0, 0), Vector3f(0, -1, 0),
                            Vector3f(0, 0, 1), Vector3f(1, 1, 1).normalized(),
                            Vector3f(-0.2, 0.3, -0.9).normalized()}) {
    EXPECT_TRUE(CompareMatrices(EvalIrradianceSh(sh, n),
                                Vector3f(1.0, 0.5, 2.0), 2e-3));
  }
}

// A white "sky" over the upper hemisphere (with a black lower hemisphere). The
// exact values of E/π are 1 (facing up), 0.5 (horizontal), and 0 (facing
// down). The l <= 2 representation happens to reproduce these exactly; the
// tolerance accounts for the discretization of the image.
GTEST_TEST(PbrTest, IrradianceShHemisphere) {
  const EquirectangularImage image =
      MakeImage(256, 128, [](const Vector3d& dir) {
        return dir.z() > 0 ? Vector3f(1, 1, 1) : Vector3f(0, 0, 0);
      });
  const IrradianceSh sh = ComputeIrradianceSh(image);
  constexpr float kTol = 2e-3;
  EXPECT_NEAR(EvalIrradianceSh(sh, Vector3f(0, 0, 1)).x(), 1.0, kTol);
  EXPECT_NEAR(EvalIrradianceSh(sh, Vector3f(1, 0, 0)).y(), 0.5, kTol);
  EXPECT_NEAR(EvalIrradianceSh(sh, Vector3f(0, -1, 0)).z(), 0.5, kTol);
  EXPECT_NEAR(EvalIrradianceSh(sh, Vector3f(0, 0, -1)).x(), 0.0, kTol);
}

// The orientation of the image matters: a single bright region in the +Wy
// direction (and nothing else) illuminates normals facing +Wy and not -Wy (up
// to the ringing inherent in the band-limited representation).
GTEST_TEST(PbrTest, IrradianceShDirection) {
  const EquirectangularImage image =
      MakeImage(256, 128, [](const Vector3d& dir) {
        return dir.y() > 0.9 ? Vector3f(1, 1, 1) : Vector3f(0, 0, 0);
      });
  const IrradianceSh sh = ComputeIrradianceSh(image);
  const float facing = EvalIrradianceSh(sh, Vector3f(0, 1, 0)).x();
  const float opposite = EvalIrradianceSh(sh, Vector3f(0, -1, 0)).x();
  EXPECT_GT(facing, 0.05);
  EXPECT_LT(opposite, 0.1 * facing);
}

// Independently computes the DFG terms by brute-force quadrature over the
// hemisphere of light directions.
Vector2d BruteForceDfg(double NoV, double roughness) {
  const double alpha = roughness * roughness;
  const double a2 = alpha * alpha;
  const Vector3d V(std::sqrt(1 - NoV * NoV), 0, NoV);
  const int kTheta = 800;
  const int kPhi = 800;
  Vector2d result(0, 0);
  for (int t = 0; t < kTheta; ++t) {
    const double theta = (t + 0.5) * (M_PI / 2) / kTheta;
    for (int p = 0; p < kPhi; ++p) {
      const double phi = (p + 0.5) * 2 * M_PI / kPhi;
      const Vector3d L(std::sin(theta) * std::cos(phi),
                       std::sin(theta) * std::sin(phi), std::cos(theta));
      const double d_omega =
          std::sin(theta) * (M_PI / 2 / kTheta) * (2 * M_PI / kPhi);
      const Vector3d H = (V + L).normalized();
      const double NoL = L.z();
      const double NoH = H.z();
      const double VoH = V.dot(H);
      const double f = NoH * NoH * (a2 - 1) + 1;
      const double D = a2 / (M_PI * f * f);
      const double Vis = 0.5 / (NoL * std::sqrt(NoV * NoV * (1 - a2) + a2) +
                                NoV * std::sqrt(NoL * NoL * (1 - a2) + a2));
      const double Fc = std::pow(1 - VoH, 5);
      result += Vector2d(1 - Fc, Fc) * (D * Vis * NoL * d_omega);
    }
  }
  return result;
}

GTEST_TEST(PbrTest, DfgTable) {
  const int kSize = 8;
  const std::vector<Vector2f> table = ComputeDfgTable(kSize, 4096);
  ASSERT_EQ(ssize(table), kSize * kSize);
  for (const Vector2f& entry : table) {
    // Energy can't be created.
    EXPECT_GE(entry.x(), 0);
    EXPECT_GE(entry.y(), 0);
    EXPECT_LE(entry.x() + entry.y(), 1.0 + 1e-3);
  }
  // Compare a few moderate-roughness entries (where the brute-force quadrature
  // converges) with the importance-sampled estimates.
  for (int j : {3, 5, 7}) {
    for (int i : {2, 5, 7}) {
      const double NoV = (i + 0.5) / kSize;
      const double roughness = (j + 0.5) / kSize;
      const Vector2d expected = BruteForceDfg(NoV, roughness);
      EXPECT_TRUE(
          CompareMatrices(table[j * kSize + i].cast<double>(), expected, 1e-2))
          << "NoV = " << NoV << ", roughness = " << roughness;
    }
  }
  // At normal incidence for a nearly smooth surface, all energy is reflected
  // according to F₀ (a ≈ 1, b ≈ 0).
  const std::vector<Vector2f> fine = ComputeDfgTable(64, 1024);
  const Vector2f smooth = fine[0 * 64 + 63];
  EXPECT_NEAR(smooth.x(), 1.0, 1e-2);
  EXPECT_NEAR(smooth.y(), 0.0, 1e-2);
}

}  // namespace
}  // namespace internal
}  // namespace render_gl
}  // namespace geometry
}  // namespace drake
