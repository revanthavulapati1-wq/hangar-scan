// Fast BVH ray caster for triangle meshes (truth side of the simulator).
// Build:  gcc -O3 -march=native -fopenmp -shared -fPIC raycast.c -o libraycast.so
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <float.h>

typedef struct { float bmin[3], bmax[3]; int left, count; } Node; // count>0: leaf, left=first prim
typedef struct { Node *nodes; int nnodes; int *idx; float *v0, *e1, *e2; int ntri; } BVH;

static void tri_bounds(const float *t, float *mn, float *mx) {
  for (int k = 0; k < 3; k++) {
    float a = t[k], b = t[3 + k], c = t[6 + k];
    mn[k] = fminf(a, fminf(b, c)); mx[k] = fmaxf(a, fmaxf(b, c));
  }
}

static int build_rec(BVH *b, const float *tris, float *cent, int start, int end, int *cap, int depth) {
  if (b->nnodes >= *cap) { *cap *= 2; b->nodes = realloc(b->nodes, sizeof(Node) * (*cap)); }
  int ni = b->nnodes++;
  Node *n = &b->nodes[ni];
  float mn[3] = {FLT_MAX, FLT_MAX, FLT_MAX}, mx[3] = {-FLT_MAX, -FLT_MAX, -FLT_MAX};
  float cmn[3] = {FLT_MAX, FLT_MAX, FLT_MAX}, cmx[3] = {-FLT_MAX, -FLT_MAX, -FLT_MAX};
  for (int i = start; i < end; i++) {
    float a[3], c[3]; tri_bounds(tris + 9 * b->idx[i], a, c);
    for (int k = 0; k < 3; k++) {
      mn[k] = fminf(mn[k], a[k]); mx[k] = fmaxf(mx[k], c[k]);
      float ce = cent[3 * b->idx[i] + k]; cmn[k] = fminf(cmn[k], ce); cmx[k] = fmaxf(cmx[k], ce);
    }
  }
  memcpy(n->bmin, mn, 12); memcpy(n->bmax, mx, 12);
  int cnt = end - start;
  if (cnt <= 4 || depth > 200) { n->left = start; n->count = cnt; return ni; }
  int ax = 0; float ext = cmx[0] - cmn[0];
  for (int k = 1; k < 3; k++) if (cmx[k] - cmn[k] > ext) { ext = cmx[k] - cmn[k]; ax = k; }
  if (ext <= 0) { n->left = start; n->count = cnt; return ni; }
  // binned SAH
  enum { NB = 16 };
  int bc[NB] = {0}; float bmn[NB][3], bmx[NB][3];
  for (int i = 0; i < NB; i++) for (int k = 0; k < 3; k++) { bmn[i][k] = FLT_MAX; bmx[i][k] = -FLT_MAX; }
  float sc = NB / ext * 0.99999f;
  for (int i = start; i < end; i++) {
    int bi = (int)((cent[3 * b->idx[i] + ax] - cmn[ax]) * sc);
    float a[3], c[3]; tri_bounds(tris + 9 * b->idx[i], a, c); bc[bi]++;
    for (int k = 0; k < 3; k++) { bmn[bi][k] = fminf(bmn[bi][k], a[k]); bmx[bi][k] = fmaxf(bmx[bi][k], c[k]); }
  }
  float best = FLT_MAX; int bs = -1;
  for (int s = 1; s < NB; s++) {
    float lmn[3] = {FLT_MAX, FLT_MAX, FLT_MAX}, lmx[3] = {-FLT_MAX, -FLT_MAX, -FLT_MAX};
    float rmn[3] = {FLT_MAX, FLT_MAX, FLT_MAX}, rmx[3] = {-FLT_MAX, -FLT_MAX, -FLT_MAX};
    int lc = 0, rc = 0;
    for (int i = 0; i < s; i++) if (bc[i]) { lc += bc[i]; for (int k = 0; k < 3; k++) { lmn[k] = fminf(lmn[k], bmn[i][k]); lmx[k] = fmaxf(lmx[k], bmx[i][k]); } }
    for (int i = s; i < NB; i++) if (bc[i]) { rc += bc[i]; for (int k = 0; k < 3; k++) { rmn[k] = fminf(rmn[k], bmn[i][k]); rmx[k] = fmaxf(rmx[k], bmx[i][k]); } }
    if (!lc || !rc) continue;
    float dl[3], dr[3]; for (int k = 0; k < 3; k++) { dl[k] = lmx[k] - lmn[k]; dr[k] = rmx[k] - rmn[k]; }
    float cost = lc * (dl[0] * dl[1] + dl[1] * dl[2] + dl[0] * dl[2]) + rc * (dr[0] * dr[1] + dr[1] * dr[2] + dr[0] * dr[2]);
    if (cost < best) { best = cost; bs = s; }
  }
  int mid;
  if (bs < 0) mid = (start + end) / 2;
  else {
    int i = start, j = end - 1;
    while (i <= j) {
      int bi = (int)((cent[3 * b->idx[i] + ax] - cmn[ax]) * sc);
      if (bi < bs) i++; else { int t = b->idx[i]; b->idx[i] = b->idx[j]; b->idx[j] = t; j--; }
    }
    mid = i;
    if (mid == start || mid == end) mid = (start + end) / 2;
  }
  int l = build_rec(b, tris, cent, start, mid, cap, depth + 1);
  build_rec(b, tris, cent, mid, end, cap, depth + 1);
  b->nodes[ni].left = l; b->nodes[ni].count = 0; // right child = l's subtree end; store via sibling index
  return ni;
}

// We need right child index: store it in a parallel array.
static int *g_right_dummy;

void *bvh_build(const float *tris, int ntri) {
  BVH *b = calloc(1, sizeof(BVH));
  b->ntri = ntri;
  b->idx = malloc(sizeof(int) * ntri);
  float *cent = malloc(sizeof(float) * 3 * ntri);
  for (int i = 0; i < ntri; i++) {
    b->idx[i] = i;
    for (int k = 0; k < 3; k++) cent[3 * i + k] = (tris[9 * i + k] + tris[9 * i + 3 + k] + tris[9 * i + 6 + k]) / 3.0f;
  }
  int cap = 2 * ntri + 16; b->nodes = malloc(sizeof(Node) * cap);
  build_rec(b, tris, cent, 0, ntri, &cap, 0);
  free(cent);
  b->v0 = malloc(sizeof(float) * 3 * ntri); b->e1 = malloc(sizeof(float) * 3 * ntri); b->e2 = malloc(sizeof(float) * 3 * ntri);
  for (int i = 0; i < ntri; i++) for (int k = 0; k < 3; k++) {
    b->v0[3 * i + k] = tris[9 * i + k];
    b->e1[3 * i + k] = tris[9 * i + 3 + k] - tris[9 * i + k];
    b->e2[3 * i + k] = tris[9 * i + 6 + k] - tris[9 * i + k];
  }
  (void)g_right_dummy;
  return b;
}

void bvh_free(void *p) { BVH *b = p; free(b->nodes); free(b->idx); free(b->v0); free(b->e1); free(b->e2); free(b); }

static inline int box_hit(const Node *n, const float *o, const float *inv, float tmax, float *tn) {
  float t0 = 0, t1 = tmax;
  for (int k = 0; k < 3; k++) {
    float a = (n->bmin[k] - o[k]) * inv[k], c = (n->bmax[k] - o[k]) * inv[k];
    if (a > c) { float t = a; a = c; c = t; }
    t0 = a > t0 ? a : t0; t1 = c < t1 ? c : t1;
    if (t0 > t1) return 0;
  }
  *tn = t0; return 1;
}

// Right child of internal node i is the node right after the whole left subtree.
// We compute subtree sizes lazily: since build is depth-first, right = left + size(left).
// Store sizes once.
static int subtree_size(Node *nodes, int i, int *sz) {
  if (sz[i]) return sz[i];
  if (nodes[i].count > 0) return sz[i] = 1;
  int l = nodes[i].left; int s = 1 + subtree_size(nodes, l, sz);
  s += subtree_size(nodes, l + subtree_size(nodes, l, sz), sz);
  return sz[i] = s;
}

int *bvh_right(void *p) {
  BVH *b = p; int *sz = calloc(b->nnodes, sizeof(int));
  subtree_size(b->nodes, 0, sz);
  int *right = calloc(b->nnodes, sizeof(int));
  for (int i = 0; i < b->nnodes; i++) if (b->nodes[i].count == 0) right[i] = b->nodes[i].left + sz[b->nodes[i].left];
  free(sz); return right;
}

// Cast n rays. orig/dir: n*3 floats (dir need not be unit; t is in units of |dir|).
// out_t: hit distance (or -1), out_tri: triangle id (or -1).
void bvh_cast(void *p, const int *right, int n, const float *orig, const float *dir, float tmax,
              float *out_t, int *out_tri) {
  BVH *b = p;
  #pragma omp parallel for schedule(dynamic, 1024)
  for (int r = 0; r < n; r++) {
    const float *o = orig + 3 * r, *d = dir + 3 * r;
    float inv[3] = {1.0f / d[0], 1.0f / d[1], 1.0f / d[2]};
    float best = tmax; int bt = -1;
    int stack[512]; int sp = 0; stack[sp++] = 0;
    while (sp) {
      int ni = stack[--sp]; const Node *nd = &b->nodes[ni]; float tn;
      if (!box_hit(nd, o, inv, best, &tn)) continue;
      if (nd->count > 0) {
        for (int j = nd->left; j < nd->left + nd->count; j++) {
          int ti = b->idx[j];
          const float *v0 = b->v0 + 3 * ti, *e1 = b->e1 + 3 * ti, *e2 = b->e2 + 3 * ti;
          float pv[3] = {d[1] * e2[2] - d[2] * e2[1], d[2] * e2[0] - d[0] * e2[2], d[0] * e2[1] - d[1] * e2[0]};
          float det = e1[0] * pv[0] + e1[1] * pv[1] + e1[2] * pv[2];
          if (fabsf(det) < 1e-12f) continue;
          float id = 1.0f / det;
          float tv[3] = {o[0] - v0[0], o[1] - v0[1], o[2] - v0[2]};
          float u = (tv[0] * pv[0] + tv[1] * pv[1] + tv[2] * pv[2]) * id;
          if (u < 0 || u > 1) continue;
          float qv[3] = {tv[1] * e1[2] - tv[2] * e1[1], tv[2] * e1[0] - tv[0] * e1[2], tv[0] * e1[1] - tv[1] * e1[0]};
          float v = (d[0] * qv[0] + d[1] * qv[1] + d[2] * qv[2]) * id;
          if (v < 0 || u + v > 1) continue;
          float t = (e2[0] * qv[0] + e2[1] * qv[1] + e2[2] * qv[2]) * id;
          if (t > 1e-6f && t < best) { best = t; bt = ti; }
        }
      } else {
        int l = nd->left, rr = right[ni];
        float tl, tr; int hl = box_hit(&b->nodes[l], o, inv, best, &tl), hr = box_hit(&b->nodes[rr], o, inv, best, &tr);
        if (sp > 508) continue;   /* safety: never overflow */
        if (hl && hr) { if (tl < tr) { stack[sp++] = rr; stack[sp++] = l; } else { stack[sp++] = l; stack[sp++] = rr; } }
        else if (hl) stack[sp++] = l; else if (hr) stack[sp++] = rr;
      }
    }
    out_t[r] = bt >= 0 ? best : -1.0f; out_tri[r] = bt;
  }
}

// Unsigned distance from points to mesh is not needed here; segment-vs-mesh test for collisions:
// returns 1 if any of the m segments (a->b) intersects the mesh.
int bvh_any_segment(void *p, const int *right, int m, const float *a, const float *bb) {
  float *dir = malloc(sizeof(float) * 3 * m), *t = malloc(sizeof(float) * m); int *tri = malloc(sizeof(int) * m);
  for (int i = 0; i < 3 * m; i++) dir[i] = bb[i] - a[i];
  bvh_cast(p, right, m, a, dir, 1.0f, t, tri);
  int hit = 0; for (int i = 0; i < m; i++) if (tri[i] >= 0) { hit = 1; break; }
  free(dir); free(t); free(tri); return hit;
}

void bvh_free_right(int *r) { free(r); }
