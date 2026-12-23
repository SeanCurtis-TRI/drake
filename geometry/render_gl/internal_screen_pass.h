#pragma once

#include <string>

#include "drake/common/drake_copyable.h"
#include "drake/geometry/render_gl/internal_opengl_includes.h"

namespace drake {
namespace geometry {
namespace render_gl {
namespace internal {

/* A GLSL program which shades every pixel of the bound render target by
 drawing a single triangle which covers the whole viewport. The triangle's
 vertices are generated in the vertex shader (from gl_VertexID), so no vertex
 data is required. However, OpenGl's core profile requires *a* vertex array
 object to be bound when drawing; any (e.g., an empty) vertex array object
 serves.

 The fragment shader is provided by the user. It has no inputs other than the
 built-in variables; typically, it uses gl_FragCoord to identify the pixel. Note
 that gl_FragCoord is measured in the render target's *memory* layout (row
 zero is the first row in memory), independent of the glClipControl() origin.

 Like ShaderProgram, a %ScreenPassProgram copied into a cloned RenderEngineGl
 must be Relink()ed with the clone's context bound so that uniform values set
 in one engine do not leak into the other. */
class ScreenPassProgram {
 public:
  DRAKE_DEFAULT_COPY_AND_MOVE_AND_ASSIGN(ScreenPassProgram);

  /* Compiles and links the program from the given fragment shader source
   (which must include the #version directive).
   @throws std::exception if the shader doesn't compile or link.
   @pre An OpenGl context is bound. */
  explicit ScreenPassProgram(const std::string& fragment_shader_source);

  /* Provides the location of the named uniform, or -1 if the uniform isn't
   part of the program. */
  GLint GetUniformLocation(const std::string& uniform_name) const;

  /* Binds the program for usage. */
  void Use() const;

  /* Unbinds the program (if it is the current program). */
  void Unuse() const;

  /* Draws the screen-filling triangle. Face culling and depth testing should
   typically be disabled by the caller.
   @pre Use() has been called and a vertex array object is bound. */
  void Draw() const;

  /* Creates a new OpenGl program from the already compiled shaders. See
   ShaderProgram::Relink().
   @pre The OpenGl context that possesses the compiled shaders is bound. */
  void Relink();

  /* Deletes the OpenGl program from the currently bound context. */
  void Free();

 private:
  GLuint vertex_id_{0};
  GLuint fragment_id_{0};
  GLuint gl_id_{0};
};

}  // namespace internal
}  // namespace render_gl
}  // namespace geometry
}  // namespace drake
