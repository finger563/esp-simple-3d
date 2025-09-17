#include "rasterization.hpp"
#include "polygon.hpp"
#include "render_layout.hpp"
#include <algorithm>
#include <cmath>
#include <vector>

// Helper to rasterize a single triangle via legacy Poly pipeline.
void RasterizeTriangle(const Vertex &a, const Vertex &b, const Vertex &c, RenderType rt,
                       const unsigned short *texture, int texwidth, int texheight, float cr,
                       float cg, float cb) {
  Poly p;
  p.numVertices = 3;
  p.v[0] = a;
  p.v[1] = b;
  p.v[2] = c;
  p.SetRenderType(rt);
  if (rt == TEXTURED || rt == TEXTURED_SMOOTH) {
    p.SetTexture(texture ? texture : defaulttexture, texture ? texwidth : defaulttexture_width,
                 texture ? texheight : defaulttexture_height);
  }
  if (rt == FLAT) {
    p.SetColor(cr, cg, cb);
  } else if (rt == COLORED) {
    // Set per-vertex colors from passed mesh color if vertices lack color (quick heuristic)
    for (int i = 0; i < p.numVertices; ++i) {
      if (p.v[i].r == 0.0f && p.v[i].g == 0.0f && p.v[i].b == 0.0f) {
        p.v[i].r = cr;
        p.v[i].g = cg;
        p.v[i].b = cb;
      }
    }
  }

  p.SetupRasterization();
  p.RasterizeFull();
}
