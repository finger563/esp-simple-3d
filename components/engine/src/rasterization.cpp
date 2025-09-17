#include "rasterization.hpp"
#include "polygon.hpp"
#include "render_layout.hpp"
#include <algorithm>
#include <cmath>
#include <vector>

// Helper to rasterize a single triangle via legacy Poly pipeline with near-plane clipping and
// degeneracy guards to avoid bad divisions and out-of-bounds spans.
void RasterizeTriangle(const Vertex &a, const Vertex &b, const Vertex &c, RenderType rt,
                       const unsigned short *texture, int texwidth, int texheight, float cr,
                       float cg, float cb) {
  auto zcam = [](const Vertex &v) {
    // Reconstruct camera-space z using ez and hw (1/w'). Guard against tiny/invalid hw.
    float inv_wprime = v.hw;
    if (!std::isfinite(inv_wprime) || std::fabs(inv_wprime) < 1e-6f)
      inv_wprime = (inv_wprime >= 0.0f ? 1.0f : -1.0f) * 1e-6f;
    const float wprime = 1.0f / inv_wprime;
    return v.ez * wprime;
  };
  const float nearZ = 0.01f;

  // Early reject fully behind near plane (all three)
  const bool a_in = zcam(a) >= nearZ, b_in = zcam(b) >= nearZ, c_in = zcam(c) >= nearZ;
  if (!a_in && !b_in && !c_in)
    return;

  auto interp_on_near = [&](const Vertex &S, const Vertex &E, float t) -> Vertex {
    float zS = zcam(S), zE = zcam(E);
    if (!std::isfinite(zS))
      zS = 0.0f;
    if (!std::isfinite(zE))
      zE = 0.0f;
    float wA = zS, wB = zE, wN = nearZ;
    float oneMinusT = 1.0f - t;
    Vertex X;
    // Projective interpolate in NDC for position, then convert back to pixels
    const float sx = SIZE_X * 0.5f, sy = SIZE_Y * 0.5f;
    (void)sy;
    const float cx = sx, cy = sy;
    float s_ndcx = (S.x - cx) / sx;
    float s_ndcy = (S.y - cy) / sy;
    float e_ndcx = (E.x - cx) / sx;
    float e_ndcy = (E.y - cy) / sy;
    float ndcx = (oneMinusT * s_ndcx * wA + t * e_ndcx * wB) / wN;
    float ndcy = (oneMinusT * s_ndcy * wA + t * e_ndcy * wB) / wN;
    X.x = ndcx * sx + cx;
    X.y = ndcy * sy + cy;
    X.ex = (oneMinusT * S.ex * wA + t * E.ex * wB) / wN;
    X.ey = (oneMinusT * S.ey * wA + t * E.ey * wB) / wN;
    X.ez = (oneMinusT * S.ez * wA + t * E.ez * wB) / wN;
    X.u = (oneMinusT * S.u * wA + t * E.u * wB) / wN;
    X.v = (oneMinusT * S.v * wA + t * E.v * wB) / wN;
    X.r = (oneMinusT * S.r * wA + t * E.r * wB) / wN;
    X.g = (oneMinusT * S.g * wA + t * E.g * wB) / wN;
    X.b = (oneMinusT * S.b * wA + t * E.b * wB) / wN;
    X.hw = 1.0f / wN;
    return X;
  };

  auto clip_near = [&](const std::vector<Vertex> &in) -> std::vector<Vertex> {
    std::vector<Vertex> out;
    if (in.empty())
      return out;
    Vertex S = in.back();
    float zS = zcam(S);
    bool S_in = (zS >= nearZ);
    for (const Vertex &E : in) {
      float zE = zcam(E);
      bool E_in = (zE >= nearZ);
      if (E_in) {
        if (S_in) {
          out.push_back(E);
        } else {
          const float denom = (zE - zS);
          const float t =
              std::clamp((nearZ - zS) / (std::fabs(denom) > 1e-12f ? denom : 1.0f), 0.0f, 1.0f);
          out.push_back(interp_on_near(S, E, t));
          out.push_back(E);
        }
      } else {
        if (S_in) {
          const float denom = (zE - zS);
          const float t =
              std::clamp((nearZ - zS) / (std::fabs(denom) > 1e-12f ? denom : 1.0f), 0.0f, 1.0f);
          out.push_back(interp_on_near(S, E, t));
        }
      }
      S = E;
      zS = zE;
      S_in = E_in;
    }
    return out;
  };

  std::vector<Vertex> poly = {a, b, c};
  if (!(a_in && b_in && c_in)) {
    poly = clip_near(poly);
  }
  if (poly.size() < 3)
    return;
  if (poly.size() > 4)
    poly.resize(4);

  // Note: do not perform additional screen-rect clipping here to avoid over-clipping. The
  // polygon rasterizer clamps spans to the framebuffer bounds per scanline.

  auto area2 = [](const Vertex &p0, const Vertex &p1, const Vertex &p2) {
    return (p1.x - p0.x) * (p2.y - p0.y) - (p1.y - p0.y) * (p2.x - p0.x);
  };
  if (poly.size() == 3) {
    if (std::fabs(area2(poly[0], poly[1], poly[2])) < 1e-6f)
      return;
  } else {
    // If quad is thin/degenerate, try to drop a near-duplicate vertex and recheck
    auto nearly_equal = [](const Vertex &p, const Vertex &q) {
      return std::fabs(p.x - q.x) < 1e-4f && std::fabs(p.y - q.y) < 1e-4f;
    };
    if (nearly_equal(poly[1], poly[2])) {
      poly.erase(poly.begin() + 2);
    } else if (nearly_equal(poly[0], poly[1])) {
      poly.erase(poly.begin() + 1);
    } else if (nearly_equal(poly[2], poly[3])) {
      poly.erase(poly.begin() + 3);
    }
    if (poly.size() == 3) {
      if (std::fabs(area2(poly[0], poly[1], poly[2])) < 1e-6f)
        return;
    } else {
      if (std::fabs(area2(poly[0], poly[1], poly[2])) < 1e-6f &&
          std::fabs(area2(poly[0], poly[2], poly[3])) < 1e-6f)
        return;
    }
  }

  Poly p;
  p.numVertices = static_cast<int>(poly.size());
  for (int i = 0; i < p.numVertices; ++i)
    p.v[i] = poly[(size_t)i];
  p.SetRenderType(rt);
  p.SetTexture(texture ? texture : defaulttexture, texture ? texwidth : defaulttexture_width,
               texture ? texheight : defaulttexture_height);
  p.SetColor(cr, cg, cb);

  p.SetupRasterization();
  p.RasterizeFull();
}
