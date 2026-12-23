#include "drake/geometry/render_gl/internal_environment_map.h"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <stdexcept>
#include <vector>

#include <fmt/format.h>

// To ease build system upkeep, we annotate VTK includes with their deps.
#include <vtkHDRReader.h>            // vtkIOImage
#include <vtkImageData.h>            // vtkCommonDataModel
#include <vtkImageReader2.h>         // vtkIOImage
#include <vtkImageReader2Factory.h>  // vtkIOImage
#include <vtkNew.h>                  // vtkCommonCore
#include <vtkSmartPointer.h>         // vtkCommonCore

#include "drake/common/drake_assert.h"
#include "drake/common/never_destroyed.h"
#include "drake/geometry/render_gl/internal_screen_pass.h"

namespace drake {
namespace geometry {
namespace render_gl {
namespace internal {

namespace fs = std::filesystem;

namespace {

// Converts the VTK image (with lower-left origin) into an equirectangular
// image of linear radiance (with the top row first).
EquirectangularImage ConvertVtkImage(vtkImageData* data, bool srgb,
                                     const std::string& path) {
  int dims[3];
  data->GetDimensions(dims);
  const int width = dims[0];
  const int height = dims[1];
  const int channels = data->GetNumberOfScalarComponents();
  if (width <= 0 || height <= 0 || channels <= 0) {
    throw std::runtime_error(fmt::format(
        "RenderEngineGl: the environment map image '{}' is empty.", path));
  }
  const int scalar_type = data->GetScalarType();
  double scale = 1.0;
  switch (scalar_type) {
    case VTK_FLOAT:
      break;
    case VTK_UNSIGNED_CHAR:
      scale = 1.0 / 255;
      break;
    case VTK_UNSIGNED_SHORT:
      scale = 1.0 / 65535;
      break;
    default:
      throw std::runtime_error(fmt::format(
          "RenderEngineGl: the environment map image '{}' has an unsupported "
          "pixel type ({}).",
          path, data->GetScalarTypeAsString()));
  }
  const void* pixels = data->GetScalarPointer();
  auto read = [scalar_type, pixels](size_t index) -> double {
    switch (scalar_type) {
      case VTK_FLOAT:
        return static_cast<const float*>(pixels)[index];
      case VTK_UNSIGNED_CHAR:
        return static_cast<const uint8_t*>(pixels)[index];
      default:
        return static_cast<const uint16_t*>(pixels)[index];
    }
  };
  // Single-channel and two-channel (grey + alpha) images replicate the grey
  // value into all three color channels.
  const bool grey = channels < 3;

  EquirectangularImage image{width, height, {}};
  image.rgb.resize(3 * static_cast<size_t>(width) * height);
  for (int r = 0; r < height; ++r) {
    // VTK's row zero is the *bottom* row.
    const int vtk_row = height - 1 - r;
    for (int c = 0; c < width; ++c) {
      const size_t src = (static_cast<size_t>(vtk_row) * width + c) * channels;
      float* dst = &image.rgb[3 * (static_cast<size_t>(r) * width + c)];
      for (int k = 0; k < 3; ++k) {
        const float value =
            static_cast<float>(read(src + (grey ? 0 : k)) * scale);
        dst[k] = srgb ? SrgbToLinear(std::clamp(value, 0.0f, 1.0f))
                      : std::max(value, 0.0f);
      }
    }
  }
  return image;
}

}  // namespace

EquirectangularImage LoadEquirectangularImage(const std::string& path) {
  if (!fs::exists(path) || fs::is_directory(path)) {
    throw std::runtime_error(fmt::format(
        "RenderEngineGl: the environment map image '{}' doesn't exist.", path));
  }
  std::string extension = fs::path(path).extension().string();
  std::transform(extension.begin(), extension.end(), extension.begin(),
                 [](unsigned char c) {
                   return std::tolower(c);
                 });
  if (extension == ".hdr") {
    vtkNew<vtkHDRReader> reader;
    if (!reader->CanReadFile(path.c_str())) {
      throw std::runtime_error(fmt::format(
          "RenderEngineGl: unable to read the environment map image '{}'.",
          path));
    }
    reader->SetFileName(path.c_str());
    reader->Update();
    return ConvertVtkImage(reader->GetOutput(), /* srgb = */ false, path);
  }
  if (extension == ".png" || extension == ".jpg" || extension == ".jpeg") {
    vtkNew<vtkImageReader2Factory> factory;
    vtkSmartPointer<vtkImageReader2> reader;
    reader.TakeReference(factory->CreateImageReader2(path.c_str()));
    if (reader == nullptr) {
      throw std::runtime_error(fmt::format(
          "RenderEngineGl: unable to read the environment map image '{}'.",
          path));
    }
    reader->SetFileName(path.c_str());
    reader->Update();
    return ConvertVtkImage(reader->GetOutput(), /* srgb = */ true, path);
  }
  throw std::runtime_error(fmt::format(
      "RenderEngineGl: the environment map image '{}' has an unsupported "
      "extension; only .hdr, .png, .jpg, and .jpeg are supported.",
      path));
}

namespace {

constexpr char kCommonGlsl[] = R"""(
#version 330
const float PI = 3.14159265358979;

// Reports the (non-normalized) direction associated with the fragment at
// frag_coord when rendering into the given face (0 - 5 for +X, -X, +Y, -Y, +Z,
// -Z) of a cube map whose faces are size x size pixels. The mapping follows
// the OpenGl specification's cube map texture selection table; in a cube map
// face, the image row with index zero has texture coordinate t = 0.
vec3 CubeFaceDirection(int face, vec2 frag_coord, float size) {
  float sc = 2.0 * frag_coord.x / size - 1.0;
  float tc = 2.0 * frag_coord.y / size - 1.0;
  if (face == 0) return vec3(1.0, -tc, -sc);
  if (face == 1) return vec3(-1.0, -tc, sc);
  if (face == 2) return vec3(sc, 1.0, tc);
  if (face == 3) return vec3(sc, -1.0, -tc);
  if (face == 4) return vec3(sc, -tc, 1.0);
  return vec3(-sc, -tc, -1.0);
}
)""";

// Must be kept consistent with EquirectangularUv() in internal_pbr.cc.
constexpr char kEquirectangularToCubeGlsl[] = R"""(
uniform sampler2D equirectangular;
uniform int face;
uniform float size;
out vec4 color;

vec2 EquirectangularUv(vec3 dir) {
  dir = normalize(dir);
  float phi = atan(dir.y, dir.x);
  float theta = asin(clamp(dir.z, -1.0, 1.0));
  return vec2(0.5 - phi / (2.0 * PI), 0.5 - theta / PI);
}

void main() {
  vec3 dir = CubeFaceDirection(face, gl_FragCoord.xy, size);
  color = vec4(textureLod(equirectangular, EquirectangularUv(dir), 0.0).rgb,
               1.0);
}
)""";

// Pre-convolves the radiance cube map with the GGX distribution, assuming
// n = v = r (Karis 2013, "Real Shading in Unreal Engine 4"). To reduce the
// noise from a modest number of samples, each sample reads from the radiance
// cube's mipmap level whose texel solid angle matches the sample's share of
// the distribution (Colbert and Krivanek 2007, "GPU-Based Importance Sampling",
// GPU Gems 3).
constexpr char kPrefilterGlsl[] = R"""(
uniform samplerCube radiance;
uniform float radiance_size;
uniform float roughness;
uniform int face;
uniform float size;
out vec4 color;

const uint SAMPLE_COUNT = 256u;

vec2 Hammersley(uint i, uint N) {
  uint bits = i;
  bits = (bits << 16u) | (bits >> 16u);
  bits = ((bits & 0x55555555u) << 1u) | ((bits & 0xAAAAAAAAu) >> 1u);
  bits = ((bits & 0x33333333u) << 2u) | ((bits & 0xCCCCCCCCu) >> 2u);
  bits = ((bits & 0x0F0F0F0Fu) << 4u) | ((bits & 0xF0F0F0F0u) >> 4u);
  bits = ((bits & 0x00FF00FFu) << 8u) | ((bits & 0xFF00FF00u) >> 8u);
  return vec2(float(i) / float(N), float(bits) * 2.3283064365386963e-10);
}

void main() {
  vec3 N = normalize(CubeFaceDirection(face, gl_FragCoord.xy, size));
  vec3 up = abs(N.z) < 0.999 ? vec3(0.0, 0.0, 1.0) : vec3(1.0, 0.0, 0.0);
  vec3 tangent_x = normalize(cross(up, N));
  vec3 tangent_y = cross(N, tangent_x);
  float alpha = roughness * roughness;
  float a2 = alpha * alpha;
  float texel_solid_angle = 4.0 * PI / (6.0 * radiance_size * radiance_size);

  vec3 sum = vec3(0.0);
  float weight = 0.0;
  for (uint i = 0u; i < SAMPLE_COUNT; ++i) {
    vec2 xi = Hammersley(i, SAMPLE_COUNT);
    float phi = 2.0 * PI * xi.x;
    float cos_theta = sqrt((1.0 - xi.y) / (1.0 + (a2 - 1.0) * xi.y));
    float sin_theta = sqrt(1.0 - cos_theta * cos_theta);
    vec3 H = normalize(tangent_x * (sin_theta * cos(phi)) +
                       tangent_y * (sin_theta * sin(phi)) + N * cos_theta);
    vec3 L = 2.0 * dot(N, H) * H - N;
    float NoL = dot(N, L);
    if (NoL > 0.0) {
      // With n = v, the pdf of L is D(h) / 4.
      float NoH = cos_theta;
      float f = NoH * NoH * (a2 - 1.0) + 1.0;
      float D = a2 / (PI * f * f);
      float pdf = max(D * 0.25, 1e-6);
      float sample_solid_angle = 1.0 / (float(SAMPLE_COUNT) * pdf);
      float lod =
          max(0.5 * log2(sample_solid_angle / texel_solid_angle) + 1.0, 0.0);
      sum += textureLod(radiance, L, lod).rgb * NoL;
      weight += NoL;
    }
  }
  color = vec4(sum / max(weight, 1e-6), 1.0);
}
)""";

// Draws all six faces of the given mip `level` of the bound cube map texture
// `cube` (whose faces at that level are `size` x `size`) with the given
// program. The program must declare the uniforms `face` and `size`.
void RenderCubeLevel(const ScreenPassProgram& program, GLuint frame_buffer,
                     GLuint cube, int level, int size) {
  const GLint face_loc = program.GetUniformLocation("face");
  const GLint size_loc = program.GetUniformLocation("size");
  glBindFramebuffer(GL_FRAMEBUFFER, frame_buffer);
  glViewport(0, 0, size, size);
  glUniform1f(size_loc, static_cast<float>(size));
  for (int face = 0; face < 6; ++face) {
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0,
                           GL_TEXTURE_CUBE_MAP_POSITIVE_X + face, cube, level);
    if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE) {
      throw std::runtime_error(
          "RenderEngineGl: failed to create the framebuffer for processing "
          "the environment map.");
    }
    glUniform1i(face_loc, face);
    program.Draw();
  }
}

// Allocates an RGB16F cube map with the given face size and number of mip
// levels, and the given minification filter.
GLuint AllocateCube(int size, int levels) {
  GLuint cube{};
  glCreateTextures(GL_TEXTURE_CUBE_MAP, 1, &cube);
  glTextureStorage2D(cube, levels, GL_RGB16F, size, size);
  glTextureParameteri(cube, GL_TEXTURE_MIN_FILTER,
                      levels > 1 ? GL_LINEAR_MIPMAP_LINEAR : GL_LINEAR);
  glTextureParameteri(cube, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
  glTextureParameteri(cube, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
  glTextureParameteri(cube, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
  glTextureParameteri(cube, GL_TEXTURE_WRAP_R, GL_CLAMP_TO_EDGE);
  glTextureParameteri(cube, GL_TEXTURE_BASE_LEVEL, 0);
  glTextureParameteri(cube, GL_TEXTURE_MAX_LEVEL, levels - 1);
  return cube;
}

int FloorLog2(int value) {
  int result = 0;
  while (value > 1) {
    value >>= 1;
    ++result;
  }
  return result;
}

// The DFG table is independent of the environment map; we compute it once.
const std::vector<Eigen::Vector2f>& GetDfgTable(int size) {
  static const never_destroyed<std::vector<Eigen::Vector2f>> table(
      ComputeDfgTable(size, 512));
  return table.access();
}

}  // namespace

EnvironmentMapTextures MakeEnvironmentMapTextures(
    const EquirectangularImage& image, GLuint vertex_array) {
  DRAKE_DEMAND(image.width > 0 && image.height > 0);
  // Maximum cube map face dimension (in pixels) for the radiance cube map.
  constexpr int kMaxRadianceSize = 1024;
  // Maximum dimension for the base level of the specular (pre-convolved) cube.
  constexpr int kMaxSpecularSize = 256;
  // The number of roughness levels in the specular cube map.
  constexpr int kMaxSpecularLevels = 6;
  constexpr int kDfgSize = 64;

  glDisable(GL_DEPTH_TEST);
  glDisable(GL_CULL_FACE);
  glDisable(GL_BLEND);
  glEnable(GL_TEXTURE_CUBE_MAP_SEAMLESS);
  glBindVertexArray(vertex_array);

  EnvironmentMapTextures result;
  result.irradiance = ComputeIrradianceSh(image);

  // The equirectangular source image.
  GLuint equirectangular{};
  glCreateTextures(GL_TEXTURE_2D, 1, &equirectangular);
  glTextureStorage2D(equirectangular, 1, GL_RGB32F, image.width, image.height);
  glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
  glPixelStorei(GL_UNPACK_ROW_LENGTH, 0);
  glTextureSubImage2D(equirectangular, 0, 0, 0, image.width, image.height,
                      GL_RGB, GL_FLOAT, image.rgb.data());
  glTextureParameteri(equirectangular, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
  glTextureParameteri(equirectangular, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
  glTextureParameteri(equirectangular, GL_TEXTURE_WRAP_S, GL_REPEAT);
  glTextureParameteri(equirectangular, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);

  // A cube face spans a quarter of the image's width; we pick the power of
  // two nearest that size (within limits).
  result.radiance_size = std::clamp(
      1 << static_cast<int>(std::lround(std::log2(image.width / 4.0))), 16,
      kMaxRadianceSize);
  const int radiance_levels = FloorLog2(result.radiance_size) + 1;
  result.radiance_cube = AllocateCube(result.radiance_size, radiance_levels);

  GLuint frame_buffer{};
  glGenFramebuffers(1, &frame_buffer);

  {
    ScreenPassProgram program(std::string(kCommonGlsl) +
                              kEquirectangularToCubeGlsl);
    program.Use();
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, equirectangular);
    glUniform1i(program.GetUniformLocation("equirectangular"), 0);
    RenderCubeLevel(program, frame_buffer, result.radiance_cube, 0,
                    result.radiance_size);
    program.Unuse();
    program.Free();
    glBindTexture(GL_TEXTURE_2D, 0);
  }
  glGenerateTextureMipmap(result.radiance_cube);

  const int specular_size = std::min(result.radiance_size, kMaxSpecularSize);
  result.specular_levels =
      std::min(kMaxSpecularLevels, FloorLog2(specular_size) + 1);
  result.specular_cube = AllocateCube(specular_size, result.specular_levels);
  {
    ScreenPassProgram program(std::string(kCommonGlsl) + kPrefilterGlsl);
    program.Use();
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_CUBE_MAP, result.radiance_cube);
    glUniform1i(program.GetUniformLocation("radiance"), 0);
    glUniform1f(program.GetUniformLocation("radiance_size"),
                static_cast<float>(result.radiance_size));
    const GLint roughness_loc = program.GetUniformLocation("roughness");
    for (int level = 0; level < result.specular_levels; ++level) {
      const float roughness =
          result.specular_levels > 1
              ? static_cast<float>(level) / (result.specular_levels - 1)
              : 0.0f;
      glUniform1f(roughness_loc, roughness);
      RenderCubeLevel(program, frame_buffer, result.specular_cube, level,
                      specular_size >> level);
    }
    program.Unuse();
    program.Free();
    glBindTexture(GL_TEXTURE_CUBE_MAP, 0);
  }

  // The DFG table.
  const std::vector<Eigen::Vector2f>& table = GetDfgTable(kDfgSize);
  glCreateTextures(GL_TEXTURE_2D, 1, &result.dfg_table);
  glTextureStorage2D(result.dfg_table, 1, GL_RG32F, kDfgSize, kDfgSize);
  glTextureSubImage2D(result.dfg_table, 0, 0, 0, kDfgSize, kDfgSize, GL_RG,
                      GL_FLOAT, table.data());
  glTextureParameteri(result.dfg_table, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
  glTextureParameteri(result.dfg_table, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
  glTextureParameteri(result.dfg_table, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
  glTextureParameteri(result.dfg_table, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);

  glBindFramebuffer(GL_FRAMEBUFFER, 0);
  glDeleteFramebuffers(1, &frame_buffer);
  glDeleteTextures(1, &equirectangular);
  glBindVertexArray(0);
  // Make sure all of the work is complete before the textures are used by any
  // other (shared) context.
  glFinish();
  return result;
}

}  // namespace internal
}  // namespace render_gl
}  // namespace geometry
}  // namespace drake
