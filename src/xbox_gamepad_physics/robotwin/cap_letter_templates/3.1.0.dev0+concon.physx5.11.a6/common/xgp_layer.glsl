#include "./xgp_asset.glsl"

bool xgpGlyphVertex(int key, vec2 uv) {
  if (key < 0)
    return false;
  vec4 bounds = xgpDarkUV[key];
  return any(lessThan(uv, bounds.xy)) || any(greaterThan(uv, bounds.zw));
}

vec2 r7PlaneUV(int i, vec3 hit, vec3 direction) {
  float denominator = dot(direction, r7Axis[i]);
  if (denominator > -1e-4)
    return vec2(-1);
  float t = (r7Height[i] - dot(hit, r7Axis[i])) / denominator;
  if (t <= 0.0)
    return vec2(-1);
  vec3 projected = hit + t * direction;
  return (vec2(dot(projected, r7U[i]), dot(projected, r7V[i])) - r7Lo[i]) / r7Span[i];
}

bool r7ValidUV(vec2 uv) {
  return all(greaterThanEqual(uv, vec2(0))) && all(lessThanEqual(uv, vec2(1)));
}

float r7Fresnel(float cosine, float ior) {
  float r = (ior - 1.0) / (ior + 1.0);
  float f0 = r * r;
  return f0 + (1.0 - f0)*pow(1.0-clamp(cosine,0.0,1.0),5.0);
}
