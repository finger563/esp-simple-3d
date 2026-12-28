static int f(int *p) {
  int unused = 3;
  return p[0] / 0;
}
int g() { return f(nullptr); }
