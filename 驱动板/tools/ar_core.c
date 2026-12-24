/* Autorouter core: grid A* with bend penalty and vias, plus an exact Euclidean
   distance transform. Built as a DLL and called from ar_route.py via ctypes.
   gcc -O2 -shared -o ar_core.dll ar_core.c */
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#define INF 0x3fffffff

/* ---------- squared Euclidean distance transform (Felzenszwalb & Huttenlocher) ---------- */
static void edt1d(const float *f, float *d, int *v, float *z, int n) {
    int k = 0; v[0] = 0; z[0] = -1e20f; z[1] = 1e20f;
    for (int q = 1; q < n; q++) {
        int p = v[k];
        float s = ((f[q] + (float)q * q) - (f[p] + (float)p * p)) / (2.0f * q - 2.0f * p);
        while (s <= z[k]) {                        /* z[0] = -inf stops the loop */
            k--; p = v[k];
            s = ((f[q] + (float)q * q) - (f[p] + (float)p * p)) / (2.0f * q - 2.0f * p);
        }
        k++; v[k] = q; z[k] = s; z[k + 1] = 1e20f;
    }
    k = 0;
    for (int q = 0; q < n; q++) {
        while (z[k + 1] < q) k++;
        float dq = (float)(q - v[k]);
        d[q] = dq * dq + f[v[k]];
    }
}

/* obst: NX*NY uint8 (1 = obstacle). out: squared distance in cells to the nearest obstacle. */
__declspec(dllexport) void edt(int NX, int NY, const uint8_t *obst, float *out) {
    int n = NX > NY ? NX : NY;
    float *f = malloc(sizeof(float) * n), *d = malloc(sizeof(float) * n), *z = malloc(sizeof(float) * (n + 1));
    int *v = malloc(sizeof(int) * n);
    for (int i = 0; i < NX * NY; i++) out[i] = obst[i] ? 0.0f : 1e20f;
    for (int x = 0; x < NX; x++) {               /* columns */
        for (int y = 0; y < NY; y++) f[y] = out[y * NX + x];
        edt1d(f, d, v, z, NY);
        for (int y = 0; y < NY; y++) out[y * NX + x] = d[y];
    }
    for (int y = 0; y < NY; y++) {               /* rows */
        memcpy(f, out + y * NX, sizeof(float) * NX);
        edt1d(f, d, v, z, NX);
        memcpy(out + y * NX, d, sizeof(float) * NX);
    }
    free(f); free(d); free(z); free(v);
}

/* ---------- binary heap ---------- */
typedef struct { int key; int s; } HE;
static HE *heap; static int hn, hcap;
static void hpush(int key, int s) {
    if (hn == hcap) { hcap = hcap ? hcap * 2 : 1 << 16; heap = realloc(heap, sizeof(HE) * hcap); }
    int i = hn++;
    while (i > 0) { int p = (i - 1) / 2; if (heap[p].key <= key) break; heap[i] = heap[p]; i = p; }
    heap[i].key = key; heap[i].s = s;
}
static HE hpop(void) {
    HE top = heap[0], last = heap[--hn];
    int i = 0;
    for (;;) {
        int c = 2 * i + 1; if (c >= hn) break;
        if (c + 1 < hn && heap[c + 1].key < heap[c].key) c++;
        if (heap[c].key >= last.key) break;
        heap[i] = heap[c]; i = c;
    }
    if (hn > 0) heap[i] = last;
    return top;
}

static const int DX[8] = {1, 1, 0, -1, -1, -1, 0, 1};
static const int DY[8] = {0, 1, 1, 1, 0, -1, -1, -1};

/* State = (layer, cell, dir) with dir 0..7 = last move, 8 = none (start / after via).
   free_:  NL*NX*NY  1 = track centre allowed
   viaok:  NX*NY     1 = via allowed
   cost:   NL*NX*NY  extra cost per cell (congestion / layer preference), may be NULL
   src:    NL*NX*NY  1 = start
   dst:    NL*NX*NY  1 = goal; if via_goal, any viaok cell is a goal too
   tx,ty,nt: target points for the heuristic (cells)
   path_out: cells as l*NX*NY + idx, goal first. Returns length, -1 if no path, -2 if path too long. */
__declspec(dllexport) int astar(int NX, int NY, int NL, const uint8_t *free_, const uint8_t *viaok,
                                const uint16_t *cost, const uint16_t *vcost, const uint8_t *src, const uint8_t *dst, int via_goal,
                                const int *tx, const int *ty, int nt, int via_cost, int bend45, int bend90,
                                int maxexp, int *path_out, int max_path, int *via_end) {
    const int N = NX * NY, S = NL * N * 9;
    int *g = malloc(sizeof(int) * S), *par = malloc(sizeof(int) * S);
    uint8_t *closed = calloc(S, 1);
    for (int i = 0; i < S; i++) g[i] = INF;
    hn = 0;
#define H(x, y) ({ int _b = INF; for (int _t = 0; _t < nt; _t++) { int ax = abs((x) - tx[_t]), ay = abs((y) - ty[_t]); \
        int hh = ax > ay ? 10 * (ax - ay) + 14 * ay : 10 * (ay - ax) + 14 * ax; if (hh < _b) _b = hh; } (nt ? _b : 0); })
    for (int l = 0; l < NL; l++)
        for (int i = 0; i < N; i++)
            if (src[l * N + i]) {
                int s = (l * N + i) * 9 + 8;
                g[s] = 0; par[s] = -1;
                hpush(H(i % NX, i / NX), s);
            }
    int goal = -1, exp = 0, vend = 0;
    while (hn) {
        HE e = hpop();
        int s = e.s;
        if (closed[s]) continue;
        closed[s] = 1;
        int dir = s % 9, li = s / 9, l = li / N, i = li % N, x = i % NX, y = i / NX;
        if (!src[li] && dst[li]) { goal = s; break; }
        if (via_goal && !src[li] && viaok[i]) { goal = s; vend = 1; break; }
        if (++exp > maxexp) break;
        int gs = g[s];
        for (int d = 0; d < 8; d++) {
            if (dir < 8) {
                int t = abs(d - dir); if (t > 4) t = 8 - t;
                if (t > 2) continue;                       /* no turns sharper than 90 deg */
            }
            int nx = x + DX[d], ny = y + DY[d];
            if (nx < 0 || ny < 0 || nx >= NX || ny >= NY) continue;
            int ni = ny * NX + nx, nli = l * N + ni;
            if (!free_[nli]) continue;
            if (d & 1) { if (!free_[l * N + y * NX + nx] || !free_[l * N + ny * NX + x]) continue; }
            int c = (d & 1) ? 14 : 10;
            if (dir < 8 && d != dir) { int t = abs(d - dir); if (t > 4) t = 8 - t; c += t == 1 ? bend45 : bend90; }
            if (cost) c += cost[nli];
            int ns = nli * 9 + d;
            if (closed[ns] || gs + c >= g[ns]) continue;
            g[ns] = gs + c; par[ns] = s;
            hpush(g[ns] + H(nx, ny), ns);
        }
        if (viaok[i])                                      /* via to every other layer */
            for (int l2 = 0; l2 < NL; l2++) {
                if (l2 == l) continue;
                int nli = l2 * N + i;
                if (!free_[nli]) continue;
                int ns = nli * 9 + 8;
                int vc = via_cost + (vcost ? vcost[i] : 0);
                if (closed[ns] || gs + vc >= g[ns]) continue;
                g[ns] = gs + vc; par[ns] = s;
                hpush(g[ns] + H(x, y), ns);
            }
    }
    int n = 0;
    if (goal >= 0) {
        int last = -1;
        for (int s = goal; s >= 0; s = par[s]) {
            int li = s / 9;
            if (li != last) { if (n >= max_path) { n = -2; break; } path_out[n++] = li; last = li; }
        }
    } else n = -1;
    *via_end = vend;
    free(g); free(par); free(closed);
    return n;
}
