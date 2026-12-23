#include "drake/geometry/render_gl/internal_pbr.h"

#include <algorithm>
#include <cmath>

#include "drake/common/drake_assert.h"

namespace drake {
namespace geometry {
namespace render_gl {
namespace internal {

using Eigen::Vector2d;
using Eigen::Vector2f;
using Eigen::Vector3d;
using Eigen::Vector3f;

float SrgbToLinear(float encoded) {
  if (encoded <= 0.04045f) return encoded / 12.92f;
  return std::pow((encoded + 0.055f) / 1.055f, 2.4f);
}

float LinearToSrgb(float linear) {
  if (linear <= 0.0031308f) return linear * 12.92f;
  return 1.055f * std::pow(linear, 1.0f / 2.4f) - 0.055f;
}

Vector3d EquirectangularDirection(double u, double v) {
  // Longitude φ, measured from +Wx toward +Wy, and latitude θ, measured from
  // the xy-plane toward +Wz.
  const double phi = (0.5 - u) * 2 * M_PI;
  const double theta = (0.5 - v) * M_PI;
  const double cos_theta = std::cos(theta);
  return Vector3d(cos_theta * std::cos(phi), cos_theta * std::sin(phi),
                  std::sin(theta));
}

Vector2d EquirectangularUv(const Vector3d& dir_W) {
  DRAKE_DEMAND(dir_W.squaredNorm() > 0);
  const Vector3d d = dir_W.normalized();
  const double phi = std::atan2(d.y(), d.x());
  const double theta = std::asin(std::clamp(d.z(), -1.0, 1.0));
  return Vector2d(0.5 - phi / (2 * M_PI), 0.5 - theta / M_PI);
}

namespace {

// The real spherical harmonic basis functions for l <= 2, in the order
// documented for IrradianceSh, evaluated for the unit vector n.
std::array<double, 9> ShBasis(const Vector3d& n) {
  const double x = n.x();
  const double y = n.y();
  const double z = n.z();
  return {0.282095,
          0.488603 * y,
          0.488603 * z,
          0.488603 * x,
          1.092548 * x * y,
          1.092548 * y * z,
          0.315392 * (3 * z * z - 1),
          1.092548 * x * z,
          0.546274 * (x * x - y * y)};
}

}  // namespace

IrradianceSh ComputeIrradianceSh(const EquirectangularImage& image) {
  DRAKE_DEMAND(image.width > 0 && image.height > 0);
  DRAKE_DEMAND(ssize(image.rgb) == 3 * image.width * image.height);
  // Project the radiance onto the basis: L_lm = ∫ L(ω) Y_lm(ω) dω. Each pixel
  // subtends dω = cos(θ) dθ dφ, where dθ = π / height and dφ = 2π / width.
  std::array<Vector3d, 9> L;
  for (auto& l : L) l.setZero();
  const double d_theta = M_PI / image.height;
  const double d_phi = 2 * M_PI / image.width;
  for (int r = 0; r < image.height; ++r) {
    const double v = (r + 0.5) / image.height;
    const double theta = (0.5 - v) * M_PI;
    const double d_omega = std::cos(theta) * d_theta * d_phi;
    for (int c = 0; c < image.width; ++c) {
      const double u = (c + 0.5) / image.width;
      const std::array<double, 9> Y = ShBasis(EquirectangularDirection(u, v));
      const float* p = image.at(c, r);
      const Vector3d radiance(p[0], p[1], p[2]);
      for (int i = 0; i < 9; ++i) {
        L[i] += radiance * (Y[i] * d_omega);
      }
    }
  }
  // Convolve with the clamped cosine lobe (Âₗ) and scale by 1/π.
  // Â₀ = π, Â₁ = 2π/3, Â₂ = π/4.
  constexpr std::array<double, 9> kAOverPi = {
      1.0, 2.0 / 3, 2.0 / 3, 2.0 / 3, 0.25, 0.25, 0.25, 0.25, 0.25};
  IrradianceSh result;
  for (int i = 0; i < 9; ++i) {
    result[i] = (L[i] * kAOverPi[i]).cast<float>();
  }
  return result;
}

Vector3f EvalIrradianceSh(const IrradianceSh& sh, const Vector3f& nhat) {
  const std::array<double, 9> Y = ShBasis(nhat.cast<double>());
  Vector3f result = Vector3f::Zero();
  for (int i = 0; i < 9; ++i) {
    result += sh[i] * static_cast<float>(Y[i]);
  }
  return result.cwiseMax(0.0f);
}

namespace {

// The i-th point of an N-point Hammersley sequence (in [0, 1)²).
Vector2d Hammersley(uint32_t i, uint32_t N) {
  uint32_t bits = i;
  bits = (bits << 16u) | (bits >> 16u);
  bits = ((bits & 0x55555555u) << 1u) | ((bits & 0xAAAAAAAAu) >> 1u);
  bits = ((bits & 0x33333333u) << 2u) | ((bits & 0xCCCCCCCCu) >> 2u);
  bits = ((bits & 0x0F0F0F0Fu) << 4u) | ((bits & 0xF0F0F0F0u) >> 4u);
  bits = ((bits & 0x00FF00FFu) << 8u) | ((bits & 0xFF00FF00u) >> 8u);
  return Vector2d(static_cast<double>(i) / N, bits * 2.3283064365386963e-10);
}

// Height-correlated Smith visibility V = G / (4 n⋅l n⋅v) for GGX, where α is
// the (squared) roughness.
double SmithGgxCorrelated(double NoV, double NoL, double alpha) {
  const double a2 = alpha * alpha;
  const double ggx_l = NoV * std::sqrt(NoL * NoL * (1 - a2) + a2);
  const double ggx_v = NoL * std::sqrt(NoV * NoV * (1 - a2) + a2);
  return 0.5 / (ggx_v + ggx_l);
}

}  // namespace

std::vector<Vector2f> ComputeDfgTable(int size, int sample_count) {
  DRAKE_DEMAND(size > 0 && sample_count > 0);
  std::vector<Vector2f> table(size * size);
  for (int j = 0; j < size; ++j) {
    const double roughness = (j + 0.5) / size;
    const double alpha = roughness * roughness;
    for (int i = 0; i < size; ++i) {
      const double NoV = (i + 0.5) / size;
      // The normal is +z; V lies in the xz-plane.
      const Vector3d V(std::sqrt(1 - NoV * NoV), 0, NoV);
      double a = 0;
      double b = 0;
      for (int s = 0; s < sample_count; ++s) {
        const Vector2d xi = Hammersley(s, sample_count);
        // Importance sample the GGX distribution of half vectors.
        const double phi = 2 * M_PI * xi.x();
        const double cos_theta =
            std::sqrt((1 - xi.y()) / (1 + (alpha * alpha - 1) * xi.y()));
        const double sin_theta = std::sqrt(1 - cos_theta * cos_theta);
        const Vector3d H(sin_theta * std::cos(phi), sin_theta * std::sin(phi),
                         cos_theta);
        const double VoH = V.dot(H);
        const Vector3d L = 2 * VoH * H - V;
        const double NoL = L.z();
        const double NoH = H.z();
        if (NoL <= 0 || VoH <= 0) continue;
        // With pdf = D⋅(n⋅h) / (4 v⋅h), the estimator of
        // ∫ D⋅V⋅(n⋅l) dl reduces to V⋅(n⋅l)⋅4⋅(v⋅h) / (n⋅h).
        const double Gv =
            SmithGgxCorrelated(NoV, NoL, alpha) * NoL * 4 * VoH / NoH;
        const double Fc = std::pow(1 - VoH, 5);
        a += Gv * (1 - Fc);
        b += Gv * Fc;
      }
      table[j * size + i] = Vector2f(a / sample_count, b / sample_count);
    }
  }
  return table;
}

}  // namespace internal
}  // namespace render_gl
}  // namespace geometry
}  // namespace drake
