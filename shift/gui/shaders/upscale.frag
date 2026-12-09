#version 450

// The ray traced image into the window: at the window's size, as it is; at
// a smaller output size (Viewport::set_output_scale), scaled up with the
// Catmull-Rom cubic, which keeps edges sharper than bilinear filtering.
// Nine bilinear samples make up the cubic's sixteen taps (the bilinear
// filter weighs each pair of the middle taps); at the same size, the
// weights of the outer taps are 0 and the image is copied as it is.

layout(location = 0) in vec2 uv;
layout(location = 0) out vec4 out_color;
layout(binding = 0) uniform sampler2D image; // bilinear filtered

void main() {
  vec2 size = vec2(textureSize(image, 0));
  vec2 p = uv * size;
  vec2 center = floor(p - 0.5) + 0.5;
  vec2 f = p - center;
  vec2 w0 = f * (-0.5 + f * (1.0 - 0.5 * f));
  vec2 w1 = 1.0 + f * f * (-2.5 + 1.5 * f);
  vec2 w2 = f * (0.5 + f * (2.0 - 1.5 * f));
  vec2 w3 = f * f * (-0.5 + 0.5 * f);
  vec2 w12 = w1 + w2;
  vec2 t0 = (center - 1.0) / size;
  vec2 t12 = (center + w2 / w12) / size;
  vec2 t3 = (center + 2.0) / size;
  vec4 c = vec4(0.0);
  c += texture(image, vec2(t0.x, t0.y)) * w0.x * w0.y;
  c += texture(image, vec2(t12.x, t0.y)) * w12.x * w0.y;
  c += texture(image, vec2(t3.x, t0.y)) * w3.x * w0.y;
  c += texture(image, vec2(t0.x, t12.y)) * w0.x * w12.y;
  c += texture(image, vec2(t12.x, t12.y)) * w12.x * w12.y;
  c += texture(image, vec2(t3.x, t12.y)) * w3.x * w12.y;
  c += texture(image, vec2(t0.x, t3.y)) * w0.x * w3.y;
  c += texture(image, vec2(t12.x, t3.y)) * w12.x * w3.y;
  c += texture(image, vec2(t3.x, t3.y)) * w3.x * w3.y;
  out_color = vec4(clamp(c.rgb, 0.0, 1.0), 1.0);
}
