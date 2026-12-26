#version 450

// the depth of a mesh's instances on a face of the cube about a lamp
// (lamp_shadow.h): the meshes' vertices and instances as mesh.vert takes
// them
layout(location = 0) in vec3 in_position;
layout(location = 3) in vec4 in_model_0;
layout(location = 4) in vec4 in_model_1;
layout(location = 5) in vec4 in_model_2;
layout(location = 6) in vec4 in_model_3;

layout(std140, binding = 0) uniform Face {
  mat4 clip; // LampShadow::Clip
} face;

void main() {
  mat4 model = mat4(in_model_0, in_model_1, in_model_2, in_model_3);
  gl_Position = face.clip * (model * vec4(in_position, 1.0));
}
