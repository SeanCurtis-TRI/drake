#include "drake/geometry/render_gl/internal_screen_pass.h"

#include "drake/common/drake_assert.h"
#include "drake/geometry/render_gl/internal_shader_program.h"

namespace drake {
namespace geometry {
namespace render_gl {
namespace internal {

namespace {

// Produces the clip-space vertices (-1, -1), (3, -1), and (-1, 3); the
// resulting triangle covers the whole viewport.
constexpr char kVertexShader[] = R"""(
#version 330
void main() {
  vec2 p = vec2((gl_VertexID << 1) & 2, gl_VertexID & 2);
  gl_Position = vec4(p * 2.0 - 1.0, 0.0, 1.0);
})""";

}  // namespace

ScreenPassProgram::ScreenPassProgram(
    const std::string& fragment_shader_source) {
  vertex_id_ = CompileShader(GL_VERTEX_SHADER, kVertexShader);
  fragment_id_ = CompileShader(GL_FRAGMENT_SHADER, fragment_shader_source);
  gl_id_ = LinkProgram(vertex_id_, fragment_id_);
}

GLint ScreenPassProgram::GetUniformLocation(
    const std::string& uniform_name) const {
  return glGetUniformLocation(gl_id_, uniform_name.c_str());
}

void ScreenPassProgram::Use() const {
  glUseProgram(gl_id_);
}

void ScreenPassProgram::Unuse() const {
  GLint current_program;
  glGetIntegerv(GL_CURRENT_PROGRAM, &current_program);
  if (current_program == static_cast<GLint>(gl_id_)) {
    glUseProgram(0);
  }
}

void ScreenPassProgram::Draw() const {
  glDrawArrays(GL_TRIANGLES, 0, 3);
}

void ScreenPassProgram::Relink() {
  DRAKE_ASSERT(glIsShader(vertex_id_));
  gl_id_ = LinkProgram(vertex_id_, fragment_id_);
}

void ScreenPassProgram::Free() {
  DRAKE_ASSERT(glIsProgram(gl_id_));
  glDeleteProgram(gl_id_);
}

}  // namespace internal
}  // namespace render_gl
}  // namespace geometry
}  // namespace drake
