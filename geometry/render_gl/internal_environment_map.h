#pragma once

#include <string>

#include "drake/geometry/render_gl/internal_opengl_includes.h"
#include "drake/geometry/render_gl/internal_pbr.h"

namespace drake {
namespace geometry {
namespace render_gl {
namespace internal {

/* Reads the equirectangular environment map image at the given path. High
 dynamic range images (.hdr) are interpreted as linear radiance; low dynamic
 range images (.png, .jpg, .jpeg) are interpreted as sRGB-encoded and are
 converted to linear values. Single-channel (grey) images are expanded to RGB;
 any alpha channel is ignored.
 @throws std::exception if the file doesn't exist, has an unsupported
         extension, or can't be read. */
EquirectangularImage LoadEquirectangularImage(const std::string& path);

/* The OpenGl resources (and spherical harmonic coefficients) which represent a
 processed environment map for image-based lighting. The textures live in the
 GPU memory shared by an OpenGl context and all of its clones. They are never
 explicitly deleted; they are released when the last context sharing them is
 destroyed (as with the textures in TextureLibrary).

 Directions used to look up values in the cube maps are expressed in the world
 frame (i.e., no further rotation is required). */
struct EnvironmentMapTextures {
  /* The environment's radiance as a cube map (RGB16F), with a full mipmap
   chain. */
  GLuint radiance_cube{};
  int radiance_size{};

  /* The radiance pre-convolved with the GGX distribution (RGB16F). Mip level
   l contains the convolution for perceptual roughness
   l / (specular_levels - 1). */
  GLuint specular_cube{};
  int specular_levels{};

  /* The split-sum DFG table (RG32F); see ComputeDfgTable(). Texture
   coordinates (n̂⋅v, roughness) map directly to the table. */
  GLuint dfg_table{};

  /* The environment's irradiance. */
  IrradianceSh irradiance;
};

/* Processes the given environment map image into the textures for image-based
 lighting.
 @param image          The environment map image.
 @param vertex_array   The name of a vertex array object (any, including an
                       empty one) in the bound context, required for drawing.
 @pre An OpenGl context is bound.
 @post Depth testing, face culling, and blending are disabled and the default
       framebuffer is bound. */
EnvironmentMapTextures MakeEnvironmentMapTextures(
    const EquirectangularImage& image, GLuint vertex_array);

}  // namespace internal
}  // namespace render_gl
}  // namespace geometry
}  // namespace drake
