#include "./relief_data.glsl"

struct ReliefHit {
  vec3 normal;
  bool top;
};

vec3 reliefCoordinates(int key, vec3 v) {
  return vec3(dot(v,r7U[key]),dot(v,r7V[key]),dot(v,r7Axis[key]));
}

vec2 reliefUV(int key, vec2 p) {
  return (p-r7Lo[key])/r7Span[key];
}

uint reliefLookup(int key, ivec2 cell) {
  if (any(lessThan(cell,ivec2(0))) || any(greaterThanEqual(cell,ivec2(reliefN)))) return 0u;
  vec2 uv=(vec2(cell)+0.5)/float(reliefN);
  vec2 xy=uv*r7Span[key]+r7Lo[key];
  vec3 coord=vec3(uv,1.0);
  ivec3 range=reliefRanges[key];
  int node=range.x;
  int column=0;
  float z=-1.0;
  while (node<range.y) {
    vec4 b=reliefNodeBounds[node];
    ivec2 leaf=reliefNodes[node];
    if (any(lessThan(uv,b.xy-1e-8)) || any(greaterThan(uv,b.zw+1e-8))) {
      node=leaf.x;
      continue;
    }
    if (leaf.y>0) {
      int at=range.z+leaf.y-1;
      float u=dot(reliefLeafU[at],coord);
      float v=dot(reliefLeafV[at],coord);
      if (min(u,v)>=-1e-8 && u+v<=1.0+1e-8) {
        float h=dot(reliefTopPlanes[at],vec3(xy,1.0));
        if (h>z) {
          z=h;
          column=leaf.y;
        }
      }
    }
    ++node;
  }
  return uint(column);
}

uint reliefColumn(int key, vec2 p) {
  return reliefLookup(key, ivec2(floor(reliefUV(key,p)*float(reliefN))));
}

float reliefTop(int key, uint column, vec2 uv) {
  return dot(reliefTopPlanes[reliefTopOffset[key]+int(column)-1],vec3(uv,1.0));
}

bool reliefOccupied(int key, vec3 p, float thickness) {
  uint column=reliefColumn(key,p.xy);
  if (column==0u) return false;
  float height=reliefTop(key,column,p.xy);
  return p.z<=height && p.z>=height-thickness;
}

bool reliefBox(vec3 p, vec3 d, vec3 lo, vec3 hi, inout float first, inout float last) {
  for (int i=0;i<3;++i) {
    if (abs(d[i])<1e-8) {
      if (p[i]<lo[i] || p[i]>hi[i]) return false;
    } else {
      float a=(lo[i]-p[i])/d[i];
      float b=(hi[i]-p[i])/d[i];
      first=max(first,min(a,b));
      last=min(last,max(a,b));
    }
  }
  return last>=first;
}

float reliefClipToBase(int key, vec3 origin, vec3 direction, float last) {
  for (int i=0;i<14;++i) {
    int at=42*key+3*i;
    vec3 a=reliefFloorVertices[at];
    vec3 e=reliefFloorVertices[at+1]-a;
    vec3 f=reliefFloorVertices[at+2]-a;
    vec3 p=cross(direction,f);
    float det=dot(e,p);
    if (det<=1e-10) continue;
    vec3 t=origin-a;
    float u=dot(t,p)/det;
    if (u<0.0 || u>1.0) continue;
    vec3 q=cross(t,e);
    float v=dot(direction,q)/det;
    if (v<0.0 || u+v>1.0) continue;
    float z=dot(f,q)/det;
    if (z>1e-6) last=min(last,z);
  }
  return last;
}

float reliefMask(int key, ivec2 p) {
  return reliefLookup(key,p)!=0u ? 1.0 : 0.0;
}

vec3 reliefWallNormal(int key, vec2 uv, vec3 dir) {
  ivec2 p=ivec2(floor(uv*float(reliefN)));
  vec2 g=vec2(0);
  for (int j=-1;j<=1;++j) {
    float w=j==0 ? 2.0 : 1.0;
    g.x+=w*(reliefMask(key,p+ivec2(-1,j))-reliefMask(key,p+ivec2(1,j)));
    g.y+=w*(reliefMask(key,p+ivec2(j,-1))-reliefMask(key,p+ivec2(j,1)));
  }
  g/=r7Span[key];
  if (dot(g,g)<1e-10) g=-dir.xy;
  return normalize(g.x*r7U[key]+g.y*r7V[key]);
}

bool reliefIntersect(int key, vec3 local, vec3 direction, out ReliefHit hit) {
  vec3 p=reliefCoordinates(key,local);
  vec3 d=reliefCoordinates(key,direction);
  if (d.z>=-1e-4) return false;
  vec2 cell=r7Span[key]/float(reliefN);
  float depthCell=min(cell.x,cell.y);
  float thick=reliefThicknessMM/reliefMMPerUnit[key];
  float first=0.0;
  float last=100.0;
  vec3 lo=vec3(r7Lo[key],reliefZBounds[key].x-thick-depthCell);
  vec3 hi=vec3(r7Lo[key]+r7Span[key],reliefZBounds[key].y+depthCell);
  if (!reliefBox(p,d,lo,hi,first,last)) return false;
  last=reliefClipToBase(key,p,d,last);
  if (last<first) return false;
  vec3 moved=abs(d)*(last-first)/vec3(cell,depthCell);
  int count=clamp(int(ceil(2.0*max(max(moved.x,moved.y),moved.z))),1,1024);
  float prev=first;
  for (int i=0;i<=count;++i) {
    float t=mix(first,last,float(i)/float(count));
    if (reliefOccupied(key,p+t*d,thick)) {
      float a=prev;
      float b=t;
      for (int j=0;j<6;++j) {
        float m=(a+b)*0.5;
        if (reliefOccupied(key,p+m*d,thick)) b=m;
        else a=m;
      }
      vec3 entry=p+b*d;
      vec3 before=p+a*d;
      uint column=reliefColumn(key,before.xy);
      hit.top=column!=0u && before.z>=reliefTop(key,column,before.xy);
      vec2 uv=reliefUV(key,entry.xy);
      hit.normal=hit.top ? r7Axis[key] : reliefWallNormal(key,uv,d);
      return true;
    }
    prev=t;
  }
  return false;
}

float reliefCapFresnelAverage(float ior) {
  float f=(ior-1.0)/(ior+1.0);
  float f0=f*f;
  return f0+(1.0-f0)/21.0;
}
