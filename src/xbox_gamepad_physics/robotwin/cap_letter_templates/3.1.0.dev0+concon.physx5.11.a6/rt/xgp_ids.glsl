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
