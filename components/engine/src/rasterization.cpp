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
  } // (a COLORED one has the colors of its vertices)

  p.SetupRasterization();
  p.RasterizeFull();
}
