layout(constant_id = 20) const int xgpCapA = 0;
layout(constant_id = 21) const int xgpCapB = 0;
layout(constant_id = 22) const int xgpCapX = 0;
layout(constant_id = 23) const int xgpCapY = 0;
layout(constant_id = 24) const int xgpOpaqueA = 0;
layout(constant_id = 25) const int xgpOpaqueB = 0;
layout(constant_id = 26) const int xgpOpaqueX = 0;
layout(constant_id = 27) const int xgpOpaqueY = 0;
int xgpCapKey(uint id) {
  if (id == 0u) return -1;
  if (id == uint(xgpCapA)) return 0;
  if (id == uint(xgpCapB)) return 1;
  if (id == uint(xgpCapX)) return 2;
  if (id == uint(xgpCapY)) return 3;
  return -1;
}

int xgpOpaqueKey(uint id) {
  if (id == 0u) return -1;
  if (id == uint(xgpOpaqueA)) return 0;
  if (id == uint(xgpOpaqueB)) return 1;
  if (id == uint(xgpOpaqueX)) return 2;
  if (id == uint(xgpOpaqueY)) return 3;
  return -1;
}

#include "../common/xgp_layer.glsl"
