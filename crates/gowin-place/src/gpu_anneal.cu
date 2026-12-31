// 焼きなましの LC の移動を並列に試す CUDA のカーネル（gpu.rs が NVRTC で実行時にコンパイルする）。
//
// 1 ステップ = propose → apply。propose は凍結した配置に対して、スレッドごとに 1 つの移動を選び、費用の変化を求めて
// 受理を決める。受理した移動は、変えるスライスと小さいネットに自分の番号を書く（atomicMax）。apply は、全部を取れた移動だけを
// 実行する。同じネットやタイルに触る移動が 1 ステップに 2 つ入らないので、小さいネットの費用の変化は正確。
// 全シードの移動を 1 回の起動にまとめる: ブロックごとに担当のシードを表（map）から引く。
// 乱数は (シード, ステップ, スレッド) だけで決まり、競合の勝ち負けも番号だけで決まるので、結果は実行の順番によらない。
typedef unsigned int u32;
typedef unsigned long long u64;

struct Params {
    // 配置（書き換える）
    u32 *pos;      // 単位 → x | y << 16
    u32 *lcsite;   // LC → サイト（タイル * 8 + z）
    int *occ;      // サイト → LC、-1 空き、-2 置けない
    u32 *hx, *hy;  // 大きいネットの、列・行ごとの端点の数
    u32 *span;     // 大きいネットの x0, x1, y0, y1
    // 変わらないもの
    u32 *skey;     // LC 以外が占めるサイトの、FF の制御信号の組
    u32 *lckey;    // LC の FF の制御信号の組（0 は FF なし）
    u32 *netstart; u32 *term;  // ネット → 端点（単位 | dx << 24）
    u32 *lnstart; u32 *lnet;   // LC → 小さいネット
    u32 *lbstart; u32 *lbig;   // LC → 大きいネット
    u32 *lcstart; u32 *cto; float *ccrit;  // LC → 接続の相手（単位 | dx << 24）と重要度（0 に近いものは除く）
    float *table;  // 遅延の表
    // 作業用
    u32 *cslice, *cnet;  // 最後に取った移動の番号（スライス = LUT 2 個。FF の組の制約がこの中で閉じている）
    int *prop;          // 受理した移動: LC、元のサイト、行き先、入れ替わる LC（-3 は受理していない）
    int *pdc;           // その費用の変化（1/256 単位）
    int *stat;          // ステップごとの 費用の変化・実行・評価・競合・試行（8 個おき）
    u32 *box;           // 小さいネットの外接矩形（x0 | x1 << 8 | y0 << 16 | y1 << 24）
    u32 *picks;         // GPU で動かす LC
    u32 *ffmask;        // タイル → FF を置けない z のビット（z 6・7 と、GSR の入力のあるスライス）
    u32 nlc, nprop, nbig, cols, rows, step, nsteps, first, range, tries, loose;
    u64 seed;
    float wwire, wtime, temp, pmedian, pcrit;
};

// 起動に加わるシードごとの引数（定数メモリは 64 KB まで）
__constant__ Params PS[MAX_REPS];
// 1 ステップの移動の番号の幅
#define ID_SPAN 16384u

static __device__ u64 mix(u64 z) {
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
    return z ^ (z >> 31);
}
struct Rng {
    u64 s;
    __device__ u32 next() { s += 0x9E3779B97F4A7C15ull; return (u32)(mix(s) >> 32); }
    __device__ u32 below(u32 n) { return (u32)(((u64)next() * n) >> 32); }
    __device__ float unit() { return (next() >> 8) * (1.0f / 16777216.0f); }
};

// 移動 a: s0 → s1、b（あれば）: s1 → s0
struct Move { int a, b; u32 pa, pb; };

static __device__ int iabs(int v) { return v < 0 ? -v : v; }
static __device__ u32 umin(u32 a, u32 b) { return a < b ? a : b; }
static __device__ u32 umax(u32 a, u32 b) { return a > b ? a : b; }

struct Box { u32 x0, x1, y0, y1;
    __device__ void clear() { x0 = y0 = 0xffffffffu; x1 = y1 = 0; }
    __device__ void add(u32 q, u32 dx) { u32 x = (q & 0xffff) + dx, y = q >> 16; x0 = umin(x0, x); x1 = umax(x1, x); y0 = umin(y0, y); y1 = umax(y1, y); }
    __device__ int half() const { return (int)(x1 - x0) + (int)(y1 - y0); }
};

static __device__ u32 pack(const Box &b) { return b.x0 | b.x1 << 8 | b.y0 << 16 | b.y1 << 24; }
static __device__ Box unpack(u32 v) { Box b; b.x0 = v & 255; b.x1 = v >> 8 & 255; b.y0 = v >> 16 & 255; b.y1 = v >> 24; return b; }

// 端点が from から to へ動いたあとの範囲。from がただ 1 つの端かもしれず、範囲が縮むかもしれないなら false
static __device__ bool shift_span(u32 &lo, u32 &hi, u32 from, u32 to) {
    if (from == to) return true;
    if ((from == lo && to > lo) || (from == hi && to < hi)) return false;
    lo = umin(lo, to); hi = umax(hi, to);
    return true;
}
// LC u だけが from から to へ動いたあとの、小さいネット n の外接矩形（LC の端点にずれはない）
static __device__ Box new_box(const Params &p, u32 n, Box b, int u, u32 from, u32 to) {
    if (shift_span(b.x0, b.x1, from & 0xffff, to & 0xffff) && shift_span(b.y0, b.y1, from >> 16, to >> 16)) return b;
    b.clear();
    // 8 個ずつ読み出しを重ねる（1 個ずつ待つと、端点の多いネットが 1 ステップ全体を待たせる）
    u32 e = p.netstart[n + 1];
    for (u32 k = p.netstart[n]; k < e; k += 8) {
        u32 t[8], q[8];
        #pragma unroll
        for (u32 j = 0; j < 8; j++) t[j] = p.term[umin(k + j, e - 1)];
        #pragma unroll
        for (u32 j = 0; j < 8; j++) q[j] = p.pos[t[j] & 0xffffff];
        #pragma unroll
        for (u32 j = 0; j < 8; j++) b.add((int)(t[j] & 0xffffff) == u ? to : q[j], t[j] >> 24);
    }
    return b;
}
static __device__ bool has_net(const Params &p, int lc, u32 n) {
    if (lc < 0) return false;
    for (u32 k = p.lnstart[lc]; k < p.lnstart[lc + 1]; k++) if (p.lnet[k] == n) return true;
    return false;
}
// LC u の小さいネットの費用の変化。入れ替わる相手 other もつながるネットは、外接矩形が変わらない
static __device__ int nets_delta(const Params &p, int u, int other, u32 from, u32 to) {
    int d = 0;
    for (u32 k = p.lnstart[u]; k < p.lnstart[u + 1]; k++) {
        u32 n = p.lnet[k];
        if (has_net(p, other, n)) continue;
        Box o = unpack(p.box[n]);
        d += new_box(p, n, o, u, from, to).half() - o.half();
    }
    return d;
}

static __device__ int axis_delta(const u32 *h, u32 lo, u32 hi, u32 from, u32 to) {
    if (from == to) return 0;
    u32 a = lo, b = hi;
    if (from == lo && h[lo] <= 1) { do a++; while (a < hi && h[a] == 0); if (a > hi) a = to; }
    if (from == hi && h[hi] <= 1) { while (b > lo) { b--; if (h[b]) break; } }
    if (a > b) { a = b = to; }
    a = umin(a, to); b = umax(b, to);
    return (int)(b - a) - (int)(hi - lo);
}
static __device__ int big_delta(const Params &p, u32 b, u32 from, u32 to) {
    const u32 *s = p.span + 4 * b;
    return axis_delta(p.hx + b * p.cols, s[0], s[1], from & 0xffff, to & 0xffff) + axis_delta(p.hy + b * p.rows, s[2], s[3], from >> 16, to >> 16);
}
static __device__ bool has_big(const Params &p, int lc, u32 b) {
    if (lc < 0) return false;
    for (u32 k = p.lbstart[lc]; k < p.lbstart[lc + 1]; k++) if (p.lbig[k] == b) return true;
    return false;
}
static __device__ float table_at(const Params &p, u32 a, u32 b) {
    int dx = iabs((int)(a & 0xffff) - (int)(b & 0xffff)), dy = iabs((int)(a >> 16) - (int)(b >> 16));
    return p.table[dy * p.cols + dx];
}
// LC u の接続の遅延（× 重要度）の変化。入れ替わる相手 other との接続は、skip なら数えない（もう数えてある）。
// 記録は LC ごとに連続していて、4 本ずつ読み出しを重ねる（1 本ずつ待つと、接続の多い LC が 1 ステップ全体を待たせる）
static __device__ float conns_delta(const Params &p, const Move &m, int u, int other, bool skip, u32 from, u32 to) {
    float d = 0;
    u32 e = p.lcstart[u + 1];
    for (u32 k = p.lcstart[u]; k < e; k += 4) {
        u32 n = umin(4, e - k), c[4], o[4], w[4];
        float r[4], a[4], b[4];
        #pragma unroll
        for (u32 j = 0; j < 4; j++) { u32 i = k + (j < n ? j : 0); c[j] = p.cto[i]; r[j] = p.ccrit[i]; }
        #pragma unroll
        for (u32 j = 0; j < 4; j++) o[j] = p.pos[c[j] & 0xffffff];
        #pragma unroll
        for (u32 j = 0; j < 4; j++) {
            w[j] = (int)(c[j] & 0xffffff) == other ? from : o[j];
            o[j] += c[j] >> 24; w[j] += c[j] >> 24;
            a[j] = table_at(p, from, o[j]);
            b[j] = table_at(p, to, w[j]);
        }
        #pragma unroll
        for (u32 j = 0; j < 4; j++) if (j < n && !(skip && (int)(c[j] & 0xffffff) == other)) d += r[j] * (b[j] - a[j]);
    }
    return d;
}

// 移動後のサイト s の FF の組
static __device__ u32 key_at(const Params &p, const Move &m, u32 s0, u32 s1, u32 s) {
    int o = s == s0 ? m.b : s == s1 ? m.a : p.occ[s];
    return o >= 0 ? p.lckey[o] : o == -2 ? p.skey[s] : 0;
}
static __device__ bool slice_ok(const Params &p, const Move &m, u32 s0, u32 s1, u32 s) {
    u32 a = key_at(p, m, s0, s1, s & ~1u), b = key_at(p, m, s0, s1, s | 1u);
    return a == 0 || b == 0 || a == b;
}

static __device__ int median(u32 *v, int n) {
    for (int i = 1; i < n; i++) {
        u32 x = v[i]; int j = i;
        while (j > 0 && v[j - 1] > x) { v[j] = v[j - 1]; j--; }
        v[j] = x;
    }
    return (int)v[n / 2];
}

static __device__ int jitter(Rng &r, int v, int range, int max) {
    v += (int)r.below(2 * range + 1) - range;
    return v < 0 ? 0 : v >= max ? max - 1 : v;
}

// 移動を 1 つ選ぶ。置けないなら false
static __device__ bool pick_move(const Params &p, Rng &r, Move &m, u32 &s0, u32 &s1) {
    int a = (int)p.picks[r.below(p.nlc)];
    s0 = p.lcsite[a];
    u32 pa = p.pos[a];
    int cx = pa & 0xffff, cy = pa >> 16, range = p.range;
    // 行き先: つながる相手の中央・重要な接続の相手・いまの位置のどれかのまわり（CPU の try_move と同じ割合）
    if (p.pmedian > 0.0f && r.unit() < p.pmedian) {
        u32 xs[24], ys[24]; int n = 0;
        for (u32 k = p.lnstart[a]; k < p.lnstart[a + 1] && n < 24; k++) {
            Box b = unpack(p.box[p.lnet[k]]);
            xs[n] = b.x0; ys[n++] = b.y0; xs[n] = b.x1; ys[n++] = b.y1;
        }
        if (n) { cx = median(xs, n); cy = median(ys, n); if (range > 3) range = 3; }
    } else if (p.pcrit > 0.0f && r.unit() < p.pcrit) {
        float sum = 0;
        for (u32 k = p.lcstart[a]; k < p.lcstart[a + 1]; k++) sum += p.ccrit[k];
        if (sum >= 0.05f) {
            float x = r.unit() * sum;
            for (u32 k = p.lcstart[a]; k < p.lcstart[a + 1]; k++) {
                x -= p.ccrit[k];
                if (x <= 0.0f) {
                    u32 o = p.cto[k];
                    u32 q = p.pos[o & 0xffffff];
                    cx = (q & 0xffff) + (o >> 24); cy = q >> 16;
                    if (range > 3) range = 3;
                    break;
                }
            }
        }
    }
    u32 nx = jitter(r, cx, range, p.cols), ny = jitter(r, cy, range, p.rows), nz = r.below(8);
    s1 = (ny * p.cols + nx) * 8 + nz;
    if (s1 == s0) return false;
    if (p.lckey[a] && (p.ffmask[s1 >> 3] >> nz & 1)) return false;
    int b = p.occ[s1];
    if (b == -2) return false;
    if (b >= 0 && p.lckey[b] && (p.ffmask[s0 >> 3] >> (s0 & 7) & 1)) return false;
    m.a = a; m.b = b; m.pa = pa; m.pb = nx | ny << 16;
    if (!slice_ok(p, m, s0, s1, s0) || !slice_ok(p, m, s0, s1, s1)) return false;
    return true;
}
// 費用の変化
static __device__ float move_cost(const Params &p, const Move &m) {
    int a = m.a, b = m.b;
    int dw = 0; float dt = 0;
    dw += nets_delta(p, a, b, m.pa, m.pb);
    for (u32 k = p.lbstart[a]; k < p.lbstart[a + 1]; k++) if (!has_big(p, b, p.lbig[k])) dw += big_delta(p, p.lbig[k], m.pa, m.pb);
    dt += conns_delta(p, m, a, b, false, m.pa, m.pb);
    if (b >= 0) {
        dw += nets_delta(p, b, a, m.pb, m.pa);
        for (u32 k = p.lbstart[b]; k < p.lbstart[b + 1]; k++) if (!has_big(p, a, p.lbig[k])) dw += big_delta(p, p.lbig[k], m.pb, m.pa);
        dt += conns_delta(p, m, b, a, true, m.pb, m.pa);
    }
    return dw * p.wwire + dt * p.wtime;
}

// 受理されるまで、凍結した配置のまま最大 p.tries 回試す。棄却した試行は何も変えないので、順に試したのと同じことになる。
// 遅い LC に当たったスレッドを待つ時間が、何回分かでならされる
static __device__ void propose_one(const Params &p, u32 step, u32 i) {
    int *out = p.prop + 4 * i;
    out[0] = -3;
    Rng r; r.s = mix(p.seed ^ mix(((u64)(p.first + step) << 32) | i));
    Move m; u32 s0, s1, n = 0, evals = 0; float dc = 0; bool acc = false;
    while (!acc) {
        bool ok = false;
        while (!ok && n < p.tries) { n++; ok = pick_move(p, r, m, s0, s1); }
        if (!ok) break;
        evals++;
        dc = move_cost(p, m);
        acc = dc <= 0.0f || (p.temp > 0.0f && r.unit() < expf(-dc / p.temp));
    }
    int *stat = p.stat + 8 * step;
    atomicAdd(stat + 2, (int)evals);
    atomicAdd(stat + 4, (int)n);
    if (!acc) return;
    int a = m.a, b = m.b;
    u32 id = (p.first + step) * ID_SPAN + i + 1;
    out[0] = a; out[1] = s0; out[2] = s1; out[3] = b;
    p.pdc[i] = (int)rintf(dc * 256.0f);
    atomicMax(p.cslice + s0 / 2, id);
    atomicMax(p.cslice + s1 / 2, id);
    if (p.loose) return;
    for (u32 k = p.lnstart[a]; k < p.lnstart[a + 1]; k++) atomicMax(p.cnet + p.lnet[k], id);
    if (b >= 0) for (u32 k = p.lnstart[b]; k < p.lnstart[b + 1]; k++) atomicMax(p.cnet + p.lnet[k], id);
}

// 実行した移動のネットは自分だけが触るので、外接矩形をそのまま書ける
static __device__ void set_boxes(const Params &p, int u, int other, u32 from, u32 to) {
    for (u32 k = p.lnstart[u]; k < p.lnstart[u + 1]; k++) {
        u32 n = p.lnet[k];
        if (!has_net(p, other, n)) p.box[n] = pack(new_box(p, n, unpack(p.box[n]), u, from, to));
    }
}
static __device__ void shift_big(const Params &p, int lc, int other, u32 from, u32 to) {
    for (u32 k = p.lbstart[lc]; k < p.lbstart[lc + 1]; k++) {
        u32 b = p.lbig[k];
        if (has_big(p, other, b)) continue;
        atomicAdd(p.hx + b * p.cols + (from & 0xffff), 0xffffffffu);
        atomicAdd(p.hx + b * p.cols + (to & 0xffff), 1u);
        atomicAdd(p.hy + b * p.rows + (from >> 16), 0xffffffffu);
        atomicAdd(p.hy + b * p.rows + (to >> 16), 1u);
    }
}

static __device__ void apply_one(const Params &p, u32 step, u32 i) {
    const int *q = p.prop + 4 * i;
    int a = q[0];
    if (a < 0) return;
    u32 s0 = q[1], s1 = q[2]; int b = q[3];
    u32 id = (p.first + step) * ID_SPAN + i + 1;
    int *stat = p.stat + 8 * step;
    bool own = p.cslice[s0 / 2] == id && p.cslice[s1 / 2] == id;
    if (!p.loose) {
    for (u32 k = p.lnstart[a]; own && k < p.lnstart[a + 1]; k++) own = p.cnet[p.lnet[k]] == id;
    if (b >= 0) for (u32 k = p.lnstart[b]; own && k < p.lnstart[b + 1]; k++) own = p.cnet[p.lnet[k]] == id;
    }
    if (!own) { p.prop[4 * i] = -3; atomicAdd(stat + 3, 1); return; }
    u32 pa = (s0 / 8) % p.cols | ((s0 / 8) / p.cols) << 16, pb = (s1 / 8) % p.cols | ((s1 / 8) / p.cols) << 16;
    if (!p.loose) {
        set_boxes(p, a, b, pa, pb);
        if (b >= 0) set_boxes(p, b, a, pb, pa);
    }
    p.occ[s1] = a; p.occ[s0] = b;
    p.lcsite[a] = s1; p.pos[a] = pb;
    shift_big(p, a, b, pa, pb);
    if (b >= 0) { p.lcsite[b] = s0; p.pos[b] = pa; shift_big(p, b, a, pb, pa); }
    atomicAdd(stat + 0, p.pdc[i]);
    atomicAdd(stat + 1, 1);
}

// 同じネットに触る移動を許すとき: 実行した移動のネットの外接矩形を、動かし終えた配置から求め直す（何人で書いても同じ値）
static __device__ void rebox_one(const Params &p, u32 i) {
    const int *q = p.prop + 4 * i;
    if (!p.loose || q[0] < 0) return;
    for (int e = 0; e < 2; e++) {
        int u = e ? q[3] : q[0];
        if (u < 0) continue;
        for (u32 k = p.lnstart[u]; k < p.lnstart[u + 1]; k++) {
            u32 n = p.lnet[k];
            Box b; b.clear();
            u32 end = p.netstart[n + 1];
            for (u32 t = p.netstart[n]; t < end; t += 8) {
                u32 w[8], v[8];
                #pragma unroll
                for (u32 j = 0; j < 8; j++) w[j] = p.term[umin(t + j, end - 1)];
                #pragma unroll
                for (u32 j = 0; j < 8; j++) v[j] = p.pos[w[j] & 0xffffff];
                #pragma unroll
                for (u32 j = 0; j < 8; j++) b.add(v[j], w[j] >> 24);
            }
            p.box[n] = pack(b);
        }
    }
}

// 大きいネットの外接矩形を数の表から求め直す
static __device__ void spans_one(const Params &p, u32 b) {
    u32 v[4] = {0, 0, 0, 0};
    for (int ax = 0; ax < 2; ax++) {
        u32 n = ax ? p.rows : p.cols;
        const u32 *h = ax ? p.hy + b * p.rows : p.hx + b * p.cols;
        u32 lo = 0, hi = n - 1;
        while (lo < n - 1 && !h[lo]) lo++;
        while (hi > lo && !h[hi]) hi--;
        v[2 * ax] = lo; v[2 * ax + 1] = hi;
    }
    for (int k = 0; k < 4; k++) p.span[4 * b + k] = v[k];
}

// map[ブロック] = シードの番号 << 16 | そのシードの中でのブロックの番号。tick はこの起動のまとまりの中でのステップ
#define KERNEL(name, count, call) \
extern "C" __global__ void name(const u32 *map, u32 tick) { \
    u32 m = map[blockIdx.x], i = (m & 0xffff) * blockDim.x + threadIdx.x; \
    const Params &p = PS[m >> 16]; \
    u32 step = p.step + tick; \
    if (step >= p.nsteps || i >= p.count) return; \
    call; \
}
KERNEL(propose, nprop, propose_one(p, step, i))
KERNEL(apply, nprop, apply_one(p, step, i))
KERNEL(rebox, nprop, rebox_one(p, i))
KERNEL(spans, nbig, if (step % SPAN_EVERY == 0) spans_one(p, i))
