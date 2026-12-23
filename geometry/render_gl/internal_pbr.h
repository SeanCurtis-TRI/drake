#pragma once

#include <array>
#include <vector>

#include "drake/common/eigen_types.h"

/* This file contains the CPU-side mathematics in support of RenderEngineGl's
 physically based rendering (PBR): color space conversions, the mapping between
 world directions and equirectangular environment map images, the spherical
 harmonic representation of an environment map's irradiance, and the
 precomputed (split-sum) specular BRDF table. None of it requires OpenGL.

 Wherever these quantities are mirrored in GLSL (in RenderEngineGl's shaders),
 the GLSL must remain consistent with the definitions here. */

namespace drake {
namespace geometry {
namespace render_gl {
namespace internal {

/* Decodes a single sRGB-encoded channel value in [0, 1] to linear. */
float SrgbToLinear(float encoded);

/* Encodes a single linear channel value in [0, 1] to sRGB. */
float LinearToSrgb(float linear);

/* Returns the unit direction (expressed in the world frame, whose +z axis is
 "up") associated with the equirectangular texture coordinates (u, v). Both u
 and v lie in [0, 1]; u = 0 is the left edge of the image and v = 0 is the
 *top* edge of the image.

 The mapping matches RenderEngineVtk's interpretation of equirectangular maps:
 the image's center column (u = 0.5) faces +Wx, the column at u = 0.25 faces
 +Wy, the top row faces +Wz and the bottom row faces -Wz. */
Eigen::Vector3d EquirectangularDirection(double u, double v);

/* The inverse of EquirectangularDirection(): returns (u, v) for the given
 direction. `dir_W` need not be unit length but must be non-zero. */
Eigen::Vector2d EquirectangularUv(const Eigen::Vector3d& dir_W);

/* A linear-radiance RGB image in an equirectangular projection. Pixels are
 stored row by row, with the *top* row first, three floats per pixel. */
struct EquirectangularImage {
  const float* at(int column, int row) const {
    return &rgb[3 * (static_cast<size_t>(row) * width + column)];
  }

  int width{};
  int height{};
  std::vector<float> rgb;
};

/* The nine coefficients of a band-limited (l <= 2) spherical harmonic
 representation of irradiance. They have been scaled such that
 EvalIrradianceSh(coefficients, n̂) produces E(n̂) / π, where E(n̂) is the
 irradiance on a surface with normal n̂ (Ramamoorthi and Hanrahan 2001, "An
 Efficient Representation for Irradiance Environment Maps"). Scaling by 1/π
 means that the radiance reflected by a Lambertian surface with albedo ρ is
 simply ρ⋅EvalIrradianceSh(coefficients, n̂). For example, a uniform environment
 with radiance L produces L for every n̂.

 The coefficients are ordered: (l, m) = (0, 0), (1, -1), (1, 0), (1, 1),
 (2, -2), (2, -1), (2, 0), (2, 1), (2, 2). */
using IrradianceSh = std::array<Eigen::Vector3f, 9>;

/* Computes the spherical harmonic irradiance coefficients for the given
 environment map image.
 @pre image.width and image.height are positive and image.rgb has
      3 * width * height values. */
IrradianceSh ComputeIrradianceSh(const EquirectangularImage& image);

/* Evaluates E(n̂)/π for the given coefficients. Negative values (a ringing
 artifact of the band-limited representation) are clamped to zero. */
Eigen::Vector3f EvalIrradianceSh(const IrradianceSh& sh,
                                 const Eigen::Vector3f& nhat);

/* Computes the table of the split-sum approximation's specular BRDF scale and
 bias terms (often called the "DFG" or "BRDF" lookup table) for the GGX normal
 distribution and height-correlated Smith visibility, by importance sampling.

 The table is `size` x `size`; entry [j * size + i] corresponds to
 n̂⋅v = (i + 0.5) / size and perceptual roughness r = (j + 0.5) / size. For an
 entry (a, b), the pre-integrated specular reflectance of a material with
 Fresnel reflectance at normal incidence F₀ is F₀⋅a + b.
 @pre size > 0 and sample_count > 0. */
std::vector<Eigen::Vector2f> ComputeDfgTable(int size, int sample_count);

}  // namespace internal
}  // namespace render_gl
}  // namespace geometry
}  // namespace drake
