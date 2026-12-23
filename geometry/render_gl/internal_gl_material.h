#pragma once

#include "drake/common/eigen_types.h"
#include "drake/geometry/render/render_material.h"

namespace drake {
namespace geometry {
namespace render_gl {
namespace internal {

/* A reference to a texture used by a GlMaterial (other than the base color
 texture, which is defined by RenderMaterial). */
struct GlTexture {
  /* The source of the texture image; empty implies no texture. */
  geometry::internal::TextureSource source;

  /* See RenderMaterial::flip_y. */
  bool flip_y{false};
};

/* RenderEngineGl's physically based (metallic-roughness) material.

 It extends RenderMaterial (whose `diffuse` and `diffuse_map` define the
 material's *base color*) with the remaining quantities of the glTF
 metallic-roughness material model:
 https://registry.khronos.org/glTF/specs/2.0/glTF-2.0.html#materials

 As with RenderMaterial, the base color (both `diffuse` and the base color
 texture) is interpreted as sRGB-encoded. */
struct GlMaterial : public geometry::internal::RenderMaterial {
  /* Metalness in [0, 1]. Multiplied with the metallic-roughness texture's
   blue channel (if defined). */
  double metallic{0.0};

  /* Perceptual roughness in [0, 1]. Multiplied with the metallic-roughness
   texture's green channel (if defined). */
  double roughness{1.0};

  /* The material's emitted (linear) radiance. Multiplied with the emissive
   texture (if defined). */
  Vector3<double> emissive{0, 0, 0};

  /* The metallic-roughness texture (linear): green channel is roughness and
   blue channel is metalness. */
  GlTexture metallic_roughness_map;

  /* The tangent-space normal texture (linear). */
  GlTexture normal_map;

  /* The scale applied to the x and y components of the normal texture's
   normals. */
  double normal_scale{1.0};

  /* The ambient occlusion texture (linear, red channel). It only attenuates
   the illumination from the environment map. */
  GlTexture occlusion_map;

  /* The strength of the occlusion texture: 0 means no occlusion, 1 means full
   occlusion as defined by the texture. */
  double occlusion_strength{1.0};

  /* The emissive texture (sRGB-encoded). */
  GlTexture emissive_map;
};

}  // namespace internal
}  // namespace render_gl
}  // namespace geometry
}  // namespace drake
