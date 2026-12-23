#pragma once

#include <optional>
#include <string>
#include <vector>

#include "drake/common/name_value.h"
#include "drake/geometry/render/environment_map.h"
#include "drake/geometry/render/light_parameter.h"
#include "drake/geometry/render/render_label.h"
#include "drake/geometry/rgba.h"

namespace drake {
namespace geometry {

/** Construction parameters for RenderEngineGl.

 <h3>Physically based rendering</h3>

 RenderEngineGl shades every geometry in color images with a physically based
 (metallic-roughness) material model. All lighting computations are performed
 in linear color space: material colors, textures used as base color, and light
 colors are all interpreted as sRGB-encoded values and are converted to linear
 before lighting. The lit result is accumulated in a high dynamic range buffer
 and then mapped to the output image by applying `exposure`, the `tone_mapping`
 operator, and, finally, sRGB encoding.

 The light model has been calibrated so that, with the default exposure and no
 tone mapping, a white light with unit intensity shining directly on a surface
 (light direction parallel to the surface normal) with no attenuation reproduces
 the surface's diffuse color (plus a small specular contribution which depends
 on the material's metallic and roughness values).

 Materials are specified with the ("phong", "diffuse") and
 ("phong", "diffuse_map") properties (see @ref geometry_materials), which define
 the material's *base color*, and the following additional properties:

 | Group | Name      | Type   | Default | Description                         |
 | :---: | :-------: | :----: | :-----: | :---------------------------------- |
 | pbr   | metallic  | double | 0       | Metalness in the range [0, 1].      |
 | pbr   | roughness | double | 1       | Perceptual roughness in [0, 1].     |

 Meshes which define their own materials (e.g., glTF files) use the materials'
 metallic-roughness definitions instead, including the glTF base color,
 metallic-roughness, normal, occlusion, and emissive textures.  */
struct RenderEngineGlParams {
  /** Passes this object to an Archive.
  Refer to @ref yaml_serialization "YAML Serialization" for background. */
  template <typename Archive>
  void Serialize(Archive* a) {
    a->Visit(DRAKE_NVP(default_diffuse));
    a->Visit(DRAKE_NVP(default_clear_color));
    a->Visit(DRAKE_NVP(lights));
    a->Visit(DRAKE_NVP(environment_map));
    a->Visit(DRAKE_NVP(environment_intensity));
    a->Visit(DRAKE_NVP(exposure));
    a->Visit(DRAKE_NVP(tone_mapping));
    a->Visit(DRAKE_NVP(cast_shadows));
    a->Visit(DRAKE_NVP(shadow_map_size));
  }

  /** Default diffuse color to apply to a geometry when none is otherwise
   specified in the (phong, diffuse) property.  */
  Rgba default_diffuse{0.9, 0.7, 0.2, 1.0};

  /** The default background color for color images.  */
  Rgba default_clear_color{204 / 255., 229 / 255., 255 / 255., 1.0};

  /** Lights in the scene. If no lights are defined, a single directional
   light, fixed to the camera frame, is used.

   Note: RenderEngineGl does not have a hard-coded limit on the number of
         lights, but more lights increases rendering cost. */
  std::vector<render::LightParameter> lights;

  /** An optional environment map. The map illuminates the scene (image-based
   lighting) and, if requested, is drawn in the background in place of
   `default_clear_color`.

   If an environment map is specified, it *replaces* the default lighting; the
   default camera "head lamp" will not be present. Lights *can* be explicitly
   added to combine with the environment map.

   The map's image is processed (on the GPU) when the engine is constructed,
   which adds to the construction time. Clones of the engine share the
   processed map.

   @see EquirectangularMap for the definition of the map's orientation. */
  std::optional<EnvironmentMap> environment_map;

  /** A non-negative scale factor applied to the radiance of the environment
   map (both its illumination and its appearance in the skybox). It has no
   effect if there is no environment map.

   @pre environment_intensity >= 0. */
  double environment_intensity{1.0};

  /** The camera exposure, applied as a scale factor to the scene's (linear)
   radiance before tone mapping. Larger values brighten the image; smaller
   values darken it. Exposure is applied whether or not a tone mapping operator
   is used. It does not affect `default_clear_color`, which always appears
   in the image as specified.

   @pre exposure > 0. */
  double exposure{1.0};

  /** The tone mapping operator used to map the scene's high dynamic range
   radiance to displayable values. Valid values are:

   - "none": no tone mapping; values are simply clamped to the displayable
     range. This preserves the calibration of light intensity described above.
   - "reinhard": the simple Reinhard operator, x / (1 + x), applied per
     channel.
   - "aces": Krzysztof Narkowicz's fit to the ACES filmic curve.
   - "khronos_pbr_neutral": the Khronos PBR Neutral operator, which preserves
     base colors under neutral lighting as faithfully as possible while still
     compressing highlights.
   - "agx": an approximation of the AgX operator (in its default "base" look).

   When combining bright environment maps with lights, a tone mapping
   operator other than "none" (and adjusting `exposure`) will typically
   produce better images.

   @pre tone_mapping is one of the values listed above. */
  std::string tone_mapping{"none"};

  /** If `true`, *all* lights that are *able* to cast shadows will do so.

  Several important notes when designing your lighting:

  - Point lights do not cast shadows.
  - Spot lights will not cast shadows if the spot light angle is 90 degrees
    or more. At 90 degrees, the spot light is now a half-point light.
    Even though 89.9 degrees _would_ enable shadows, it is still an
    impractical value. To actually see shadows, the `shadow_map_size` value
    would have to be absurdly large to support such a wide extent.
  - Directional lights will create a shadow map that spans the whole scene.
    If your scene includes a geometry that is significantly larger than
    the locale you're rendering, this will significantly reduce the
    efficacy of the directional light's shadows. Consider truncating that
    larger geometry. A common case would be to use a HalfSpace to define
    a ground. A half space has infinite extent, so any reasonable
    approximation would be quite large. Better to use a box targeted to
    where you need it.
  - Shadows may have unexpected behavior with transparent objects.
    - Transparent objects will receive shadows.
    - If the object is rendered transparent in the diffuse color's alpha
      channel (i.e., any alpha value less than 1.0), the object will not
      cast shadows.
    - If the object has full diffuse color alpha, but it has a diffuse map
      with non opaque texels, the object *will* cast shadows and the
      shadows will completely ignore the texel transparency (the whole mesh
      will be treated as fully opaque).
  - If you only plan to render depth or label images, leave this as false.
    Setting it as true will increase start up time and GPU memory usage to
    support shadows that will never be used.

  Currently, there is no way to enable/disable shadows on a per-light basis.

  <!-- TODO(SeanCurtis-TRI): We want to enable per-light shadow configuration.
   We need to do it in lock step with RenderEngineVtk. --> */
  bool cast_shadows{false};

  /** The size of texture map (in pixels) to use for shadow maps. Note: this is
   a *global* setting. All shadow casting lights will use a map of the same
   size. Larger map sizes increase GPU memory usage and rendering times but
   improve shadow fidelity (less obvious pixelation).

   See the note on `cast_shadows` for the warning on directional lights and
   shadow maps.

   @pre shadow_map_size is positive and does not exceed the OpenGL
   implementation's maximum allowable texture size. Powers of two are best. */
  int shadow_map_size{256};
};

}  // namespace geometry
}  // namespace drake
