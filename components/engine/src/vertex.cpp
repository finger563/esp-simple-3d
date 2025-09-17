#include "vertex.hpp"

// General Transformation Methods, only operate on x,y,z,w
void Vertex::Transform(const Matrix &_m) {
  Vector3D v = Vector3D(x, y, z, w);
  v = _m * v;
  x = v.x;
  y = v.y;
  z = v.z;
  w = v.w;

  // Transform normal as a direction (w=0) to avoid translation
  Vector3D n = Vector3D(nx, ny, nz, 0);
  n = _m * n;
  nx = n.x;
  ny = n.y;
  nz = n.z;
}

void Vertex::Translate(const Vector3D &_v) {
  x += _v.x;
  y += _v.y;
  z += _v.z;
}

void Vertex::Translate(const float _x, const float _y, const float _z) {
  x += _x;
  y += _y;
  z += _z;
}

// Pipeline Transformation Methods
void Vertex::TransformToCamera(const Matrix &_m) {
  Transform(_m);

  ex = x;
  ey = y;
  ez = z;

  hw = 1;
}

void Vertex::TransformToPerspective(const Matrix &_m) {
  Vector3D v = Vector3D(x, y, z, w);
  v = _m * v;
  x = v.x;
  y = v.y;
  z = v.z;
  w = v.w;
}

void Vertex::HomogeneousDivide() {
  // Guard against division by zero or non-finite w
  float denom = w;
  if (!std::isfinite(denom) || std::fabs(denom) < 1e-6f) {
    // Keep sign for correct side of the plane; clamp magnitude
    denom = (denom >= 0.0f ? 1.0f : -1.0f) * 1e-6f;
  }
  const float inv = 1.0f / denom;
  for (int i = 0; i < NUM_VERTEX_DATA; i++)
    data[i] = data[i] * inv;
}

Vertex Vertex::operator-(const Vertex &rhs) const {
  Vertex v;
  for (int i = 0; i < NUM_VERTEX_DATA; i++)
    v[i] = data[i] - rhs[i];
  return v;
}

Vertex Vertex::operator+(const Vertex &rhs) const {
  Vertex v;
  for (int i = 0; i < NUM_VERTEX_DATA; i++)
    v[i] = data[i] + rhs[i];
  return v;
}

Vertex Vertex::operator*(const float rhs) const {
  Vertex v;
  for (int i = 0; i < NUM_VERTEX_DATA; i++)
    v[i] = data[i] * rhs;
  return v;
}

Vertex Vertex::operator/(const float rhs) const {
  Vertex v;
  float tmp = 1.0f / rhs;
  for (int i = 0; i < NUM_VERTEX_DATA; i++)
    v[i] = data[i] * tmp;
  return v;
}
