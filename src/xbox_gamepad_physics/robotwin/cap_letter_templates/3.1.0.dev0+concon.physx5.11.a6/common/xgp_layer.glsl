#include "./xgp_asset.glsl"

bool xgpGlyphVertex(int key, vec2 uv) {
  if (key < 0)
    return false;
  vec4 bounds = xgpDarkUV[key];
  return any(lessThan(uv, bounds.xy)) || any(greaterThan(uv, bounds.zw));
}

float r7Fresnel(float cosine, float ior) {
  float r = (ior - 1.0) / (ior + 1.0);
  float f0 = r * r;
  return f0 + (1.0 - f0)*pow(1.0-clamp(cosine,0.0,1.0),5.0);
}
