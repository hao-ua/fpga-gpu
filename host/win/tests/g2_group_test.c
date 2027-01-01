/* g2_group_test — uploads sent ahead of the draws (g2_hold, GPU2_GROUP_DRAWS) and where images are placed, with no board: the same
 * random frames through g2_render into two recordings, one with every upload right before its draw, one grouped. Both are replayed on a
 * model of the board's buffers: every command but the buffer writes must come in the same order with the same bytes, and every DRAW
 * must read the same indices and vertices.   g2_group_test [SCRATCH.dgram] */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "g2_env.h"
#include "g2_render.h"

#define NBUF 1024
#define FAIL(...) do { printf("FAIL: " __VA_ARGS__); printf("\n"); g_bad++; } while (0)
static int g_bad;

/* ---------------------------------------------------------------- the scene */
static uint32_t g_rng;
static uint32_t rnd(uint32_t n) { g_rng = g_rng * 1664525u + 1013904223u; return (g_rng >> 8) % n; }

static void scene(const char *path, const char *group)
{
    static uint64_t vsw[4][8], fsw[4][8];
    static float vtx[4096];
    static g2r_kept keep[4];
    static uint8_t kept_mem[4][3000];
    static const double k0[1][4] = { { 1, 2, 3, 4 } };
    static uint32_t px[64 * 64];
    g2_options o;
    g2_board *bd;
    g2r *r;
    g2r_prog *prog[4];
    g2r_target t;
    uint16_t color, ds, tex;
    uint32_t cb, db, tb, i, f, vu[8] = { 0 }, fu[4] = { 0 };
    char env[64];
    memset(&o, 0, sizeof o);
    memset(keep, 0, sizeof keep);
    memset(px, 0, sizeof px);
    memset(vtx, 0, sizeof vtx);
    o.b_sub_index = 1;
    o.record_path = path;
    snprintf(env, sizeof env, "GPU2_GROUP_DRAWS=%s", group);
    _putenv(env);
    g_rng = 12345;
    if (!(bd = g2_open(NULL, 0, &o)) || !(r = g2r_create(bd))) { FAIL("open"); return; }
    for (i = 0; i < 4; i++) {
        for (f = 0; f < 8; f++) { vsw[i][f] = i * 1000 + f; fsw[i][f] = i * 2000 + f; }
        prog[i] = i < 3 ? g2r_prog_create(r, vsw[i], 8, k0, 1, 2, fsw[i], 8, k0, 1, 1, 1) : NULL;
    }
    for (i = 0; i < 4; i++) for (f = 0; f < sizeof kept_mem[0]; f++) kept_mem[i][f] = (uint8_t)(rnd(256));
    g2r_image_create(r, &color, &cb, 640, 480, G2_FMT_RGBA8, 1, 1, 1, G2_USE_RT | G2_USE_SCANOUT);
    g2r_image_create(r, &ds, &db, 640, 480, G2_FMT_D24S8, 1, 1, 1, G2_USE_RT);
    g2r_image_create_tight(r, &tex, &tb, 64, 64, G2_FMT_RGBA8, 1, 1, 1, G2_USE_SAMPLED | G2_USE_TRANSFER);
    if ((cb ^ db) & 0x4000 ? (cb ^ db) & 0x3FFF : 1) FAIL("colour at %08X, depth at %08X: not half the banks apart", cb, db);
    memset(&t, 0, sizeof t);
    t.color = color; t.ds = ds; t.width = 640; t.height = 480; t.bits_r = t.bits_g = t.bits_b = t.bits_a = 8;
    for (f = 0; f < 12; f++) {
        uint32_t nd = 20 + rnd(120), d, p = 0;
        double rgba[4] = { 0, 0, 0, 1 };
        g2r_set_target(r, &t);
        g2r_clear(r, G2_FL_CLEAR_COLOR | G2_FL_CLEAR_DEPTH | G2_FL_CMASK(0xF), rgba, 0xFFFFFF, 0, 0xFF, NULL);
        for (d = 0; d < nd; d++) {
            g2r_state s;
            g2r_vsrc v[2];
            uint16_t ib[600];
            uint32_t nv = 3 + rnd(rnd(8) ? 40 : 330), ni = 3 * (1 + rnd(rnd(8) ? 20 : 190)), io;
            int kb = rnd(4) == 0 ? (int)rnd(4) : -1;
            if (!rnd(3)) p = rnd(4);
            if (!prog[p]) prog[p] = g2r_prog_create(r, vsw[p], 8, k0, 1, 2, fsw[p], 8, k0, 1, 1, 1);    /* a program made inside a pass */
            for (i = 0; i < nv * 8; i++) vtx[i] = (float)rnd(100000);
            for (i = 0; i < ni; i++) ib[i] = (uint16_t)rnd(nv);
            memset(&s, 0, sizeof s);
            v[0].base = (const uint8_t *)vtx; v[0].stride = 32; v[0].bytes = 12; v[0].off = 0;
            v[1].base = (const uint8_t *)vtx + 12; v[1].stride = 32; v[1].bytes = 16; v[1].off = 0;
            for (i = 0; i < 16; i++) { s.attr[i].size = 4; s.attr[i].type = G2_AT_FP24; }
            for (i = 0; i < 2; i++) { s.attr[i].enabled = 1; s.attr[i].size = i ? 4 : 3; s.attr[i].type = G2_AT_FLOAT; s.attr[i].stride = 32; s.attr[i].handle = g2r_stream_handle(r); }
            if (kb >= 0 && !rnd(12)) { kept_mem[kb][rnd(3000)] ^= 0x55; g2r_keep_changed(r, &keep[kb]); }
            if (kb >= 0 && g2r_keep(r, &keep[kb], kept_mem[kb], 3000)) {
                s.attr[2].enabled = 1; s.attr[2].size = 1; s.attr[2].type = G2_AT_FLOAT; s.attr[2].stride = 4;
                s.attr[2].handle = g2r_kept_handle(r); s.attr[2].offset = keep[kb].off;
            }
            g2r_gather(r, v, 2, 0, nv);
            s.attr[0].offset = v[0].off; s.attr[1].offset = v[1].off;
            io = g2r_stream(r, ib, ni * 2, 2);
            s.prog = prog[p];
            s.vp_w = 640; s.vp_h = 480; s.depth_far = 1.0; s.line_width = 1.0;
            s.h[0] = 0xF0000 | rnd(4);
            s.h[15] = G2R_SAMPLER(tex, 0, 0, 0, 0);
            vu[0] = rnd(5); fu[0] = rnd(3);
            s.vs_uniforms = vu; s.fs_uniforms = fu;
            g2r_draw(r, &s, 0, ni, 0, 1, g2r_stream_handle(r), io, 0);
            if (!rnd(25)) {                                     /* a texture changed between two draws that sample it */
                px[rnd(4096)] = rnd(1 << 20);
                if (g2r_image_rename(r, &tex, &tb, 64, 64, G2_FMT_RGBA8, 1, 1, 1, G2_USE_SAMPLED | G2_USE_TRANSFER, 1, 0) == 0)
                    g2_write_image(bd, tex, px, sizeof px, G2_TF_RGBA8888, 0, 0, 64, 64, 0, 0, 0, G2_FMT_RGBA8);
            }
            if (!rnd(40)) {                                     /* a clear in the middle: a quad of the library's own */
                uint32_t sc[4] = { 10, 10, 50, 60 };
                g2r_clear(r, G2_FL_CLEAR_DEPTH | G2_FL_CLEAR_SCISSOR, rgba, 0xFFFFFF, 0, 0xFF, sc);
            }
        }
        g2r_present(r, color, 0);
    }
    g2r_present_idle(r);
    g2r_destroy(r);
    g2_close(bd);
}

/* ---------------------------------------------------------------- the replay */
typedef struct buf { uint8_t *mem; uint32_t size; } buf;
typedef struct replay { uint64_t *item; uint8_t *type; uint32_t n, cap; uint32_t draws, programs, uploads, waits; } replay;   /* waits: uploads that find a draw begun since the last idle moment */

static uint32_t r16(const uint8_t *p) { return p[0] | (uint32_t)p[1] << 8; }
static uint32_t r32(const uint8_t *p) { return r16(p) | r16(p + 2) << 16; }
static uint64_t fnv(uint64_t h, const void *p, size_t n) { const uint8_t *b = (const uint8_t *)p; while (n--) { h ^= *b++; h *= 0x100000001B3ull; } return h; }

static void replay_cmd(replay *o, buf *bufs, uint8_t attr[16][32], int *busy, uint8_t type, const uint8_t *p, uint32_t len)
{
    uint64_t h = fnv(fnv(0xCBF29CE484222325ull, &type, 1), p, len);
    if (type == G2_T_WRITE_BUFFER) {
        buf *b = &bufs[r16(p) & (NBUF - 1)];
        o->uploads++;
        if (r16(p) & 0x8000) return;
        if (*busy) { o->waits++; *busy = 0; }
        if (!b->mem || r32(p + 4) + len - 8 > b->size) { FAIL("a write outside its buffer"); return; }
        memcpy(b->mem + r32(p + 4), p + 8, len - 8);
        return;
    }
    if (type == G2_T_CREATE_BUFFER && !(r16(p) & 0x8000)) {
        buf *b = &bufs[r16(p) & (NBUF - 1)];
        b->size = r32(p + 8);
        b->mem = (uint8_t *)calloc(1, b->size);
        if (!b->mem) FAIL("no memory for a buffer of %u bytes", b->size);
    }
    if (type == G2_T_VERTEX_ATTR) memcpy(attr[p[0] & 15], p, 32);
    if (type == G2_T_VS_PROGRAM) { o->programs++; *busy = 0; }
    if (type == G2_T_DRAW) {
        const buf *ix = &bufs[r16(p + 4) & (NBUF - 1)];
        uint32_t i, a, n = r32(p + 16);
        o->draws++;
        *busy = 1;
        for (i = 0; i < n; i++) {
            uint32_t v = p[1] ? r16(ix->mem + r32(p + 8) + 2 * i) : i;
            h = fnv(h, &v, 4);
            for (a = 0; a < 16; a++) {
                const uint8_t *d = attr[a];
                static const uint32_t bytes[7] = { 1, 1, 2, 2, 4, 4, 4 };
                if (!(d[1] & 1)) continue;
                h = fnv(h, bufs[r16(d + 4) & (NBUF - 1)].mem + r32(d + 12) + v * r32(d + 8), (d[2] & 7) * bytes[d[2] >> 4 & 7]);
            }
        }
    }
    if (o->n == o->cap) {
        o->cap = o->cap ? 2 * o->cap : 4096;
        o->item = (uint64_t *)realloc(o->item, o->cap * sizeof *o->item);
        o->type = (uint8_t *)realloc(o->type, o->cap);
    }
    o->type[o->n] = type;
    o->item[o->n++] = h;
}

static void replay_file(const char *path, replay *o)
{
    static buf bufs[NBUF];
    static uint8_t attr[16][32];
    uint8_t d[2048];
    uint32_t len, i;
    int busy = 0;
    FILE *f = fopen(path, "rb");
    memset(o, 0, sizeof *o);
    memset(attr, 0, sizeof attr);
    if (!f) { FAIL("no recording %s", path); return; }
    while (fread(&len, 4, 1, f) == 1) {
        if (len < 8 || len > sizeof d || fread(d, 1, len, f) != len) { FAIL("a torn recording"); break; }
        if (d[3] == G2_T_BATCH) {
            uint32_t at = 8;
            while (at + 4 <= len) {
                uint32_t n = r16(d + at + 2);
                if (at + 4 + n > len) { FAIL("a sub-message longer than its datagram"); break; }
                replay_cmd(o, bufs, attr, &busy, d[at], d + at + 4, n);
                at += 4 + ((n + 3) & ~3u);
            }
        } else if (r32(d + 4)) replay_cmd(o, bufs, attr, &busy, d[3], d + 8, len - 8);
    }
    fclose(f);
    for (i = 0; i < NBUF; i++) { free(bufs[i].mem); bufs[i].mem = NULL; }
}

static void heap_test(void)
{
    g2_heap *h = g2_heap_create(0x18000020u, 0x19000000u);
    uint32_t a[200], n = 0, i, whole = g2_heap_free_bytes(h);
    g_rng = 7;
    while (n < 200) {
        uint32_t al = 32u << rnd(11), ph = rnd(2) ? al / 2 & ~31u : 0, sz = 32 + rnd(60000);
        if (!(a[n] = g2_heap_alloc_at(h, sz, al, ph))) { FAIL("heap: no room for %u bytes", sz); break; }
        if ((a[n] & (al - 1)) != ph) FAIL("heap: %08X is not %u modulo %u", a[n], ph, al);
        for (i = 0; i < n; i++) if (a[i] == a[n]) FAIL("heap: %08X given twice", a[n]);
        n++;
    }
    while (n) g2_heap_free(h, a[--n]);
    if (g2_heap_free_bytes(h) != whole || g2_heap_alloc(h, whole, 32) != 0x18000020u) FAIL("heap: the free blocks did not join again");
    g2_heap_destroy(h);
}

int main(int argc, char **argv)
{
    const char *path = argc > 1 ? argv[1] : "g2_group_test.dgram";
    static const char *const groups[] = { "2", "16", "1000" };
    replay one, many;
    uint32_t g, i;
    setvbuf(stdout, NULL, _IONBF, 0);
    heap_test();
    scene(path, "1");
    replay_file(path, &one);
    printf("one by one   : %u draws, %u programs, %u uploads, %u of them wait for a draw\n", one.draws, one.programs, one.uploads, one.waits);
    for (g = 0; g < 3; g++) {
        scene(path, groups[g]);
        replay_file(path, &many);
        printf("groups of %-4s: %u draws, %u programs, %u uploads, %u of them wait for a draw\n", groups[g], many.draws, many.programs, many.uploads, many.waits);
        if (many.n != one.n) FAIL("%u commands, one by one %u", many.n, one.n);
        for (i = 0; i < many.n && i < one.n; i++) if (many.item[i] != one.item[i]) { FAIL("command %u is %02X, one by one %02X; the same type: other bytes, or a draw that reads others", i, many.type[i], one.type[i]); break; }
        if (many.uploads != one.uploads) FAIL("%u uploads, one by one %u", many.uploads, one.uploads);
        if (many.waits >= one.waits) FAIL("grouping saves no wait");
        free(many.item); free(many.type);
    }
    free(one.item); free(one.type);
    remove(path);
    printf(g_bad ? "%d FAILED\n" : "OK\n", g_bad);
    return g_bad != 0;
}
