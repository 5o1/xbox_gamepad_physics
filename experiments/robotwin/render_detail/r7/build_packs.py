"""Build opt-in shader directories from the installed a5 shader sources."""

import argparse
from pathlib import Path
import shutil

import sapien

from probe_runtime import replace


def build_b(stock, out):
    b=out/"B_rt"
    shutil.copytree(stock/"rt",b,dirs_exist_ok=True)
    replace(b/"camera.rgen","                  tMin,",
            "                  first ? tMin : 0.00001f, // R-7 B: secondary rays only")


def build_a(stock,out,include):
    raster=out/"A_raster"
    rt=out/"A_rt"
    shutil.copytree(stock/"default",raster,dirs_exist_ok=True)
    shutil.copytree(stock/"rt",rt,dirs_exist_ok=True)
    for pack in (raster,rt):
        shutil.copyfile(include,pack/"r7_layer.glsl")
    frag=raster/"gbuffer1.frag"
    replace(frag,"void main() {",'#include "./r7_layer.glsl"\n\nvoid main() {')
    replace(frag,"  outLighting = vec4(color, albedo.a);","""  outLighting = vec4(color, albedo.a);
  int key = r7Key(materialBuffer.emission.a);
  if (key >= 0) {
    mat4 modelView = cameraBuffer.viewMatrix * objectTransformBuffer.modelMatrix;
    vec3 localEye = (inverse(modelView) * vec4(0, 0, 0, 1)).xyz;
    vec3 localRay = normalize(objectCoord - localEye);
    vec2 layerUV = r7PlaneUV(key, objectCoord, localRay);
    if (r7ValidUV(layerUV)) {
      vec4 layer = texture(transmissionTexture, layerUV);
      vec3 layerNormal = normalize(mat3(objectTransformBuffer.modelMatrix) * r7Axis[key]);
      vec3 matte = diffuseIBL(layer.rgb, layerNormal) + sceneBuffer.ambientLight.rgb * layer.rgb;
      float passage = (1.0 - albedo.a) * (1.0 - r7Fresnel(dot(normal, camDir), materialBuffer.ior));
      float layerOpacity = passage * layer.a;
      float combined = albedo.a + layerOpacity;
      outLighting = vec4((color*albedo.a + matte*layerOpacity) / max(combined, 1e-6), combined);
    }
  }""")
    hit=rt/"camera.rchit"
    replace(hit,"void main() {",'#include "./r7_layer.glsl"\n\nvoid main() {')
    replace(hit,"  float transmission = mat.transmission;",
            "  int r7Index = r7Key(mat.emission.a);\n  float transmission = mat.transmission;")
    replace(hit,"  if (ti.transmission >= 0) {","  if (ti.transmission >= 0 && r7Index < 0) {")
    replace(hit,"  ray.segmentation = obj.segmentation;\n}",
            """  ray.segmentation = obj.segmentation;
  if (r7Index >= 0 && ray.depth == 0 && !isInside && ti.transmission >= 0) {
    vec3 local = p0*b0 + p1*b1 + p2*b2;
    vec2 layerUV = r7PlaneUV(r7Index, local, normalize(gl_ObjectRayDirectionEXT));
    if (r7ValidUV(layerUV)) {
      vec4 layer = textureLod(textures[nonuniformEXT(ti.transmission)], layerUV, 0);
      vec3 normal = normalize(mat3(gl_ObjectToWorldEXT) * r7Axis[r7Index]);
      vec3 incoming = envmap != 0 ? textureLod(samplerEnvironment, normal.xzy, 4).rgb : ambientLight;
      float passage = transmission * (1.0 - r7Fresnel(dot(worldShadingNormal, V), ior));
      ray.radiance += layer.rgb * incoming * (passage * layer.a);
      if (rand > diffuseProb + specularProb && dot(L, worldShadingNormal) < 0.0)
        ray.attenuation *= 1.0 - layer.a;
      ray.albedo = mix(baseColor, layer.rgb, layer.a * passage);
    }
  }
}""")


def main():
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("output",type=Path)
    cli.add_argument("--layer-include",type=Path)
    args=cli.parse_args()
    out=args.output
    out.mkdir(parents=True,exist_ok=True)
    stock=Path(sapien.__file__).parent/"vulkan_shader"
    shutil.copytree(stock/"common",out/"common",dirs_exist_ok=True)
    build_b(stock,out)
    if args.layer_include:
        build_a(stock,out,args.layer_include)


if __name__=="__main__":
    main()
