/* vcd_step.c - checks a Wokwi recording. D0=L_STEP D1=L_DIR D2=R_STEP D3=R_DIR D5=ESTOP */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef struct { int val, seen; long long rise, fall, dir_at, min_high, min_low, setup, hold, first, last; unsigned long pulses; } ch_t;

static void low(long long *m, long long v) { if (*m < 0 || v < *m) *m = v; }
static void show(const char *label, long long ns)
{
    if (ns < 0) printf("  %s=n/a", label); else printf("  %s=%.2fus", label, (double)ns / 1000.0);
}

int main(int argc, char **argv)
{
    static ch_t c[2];
    char sym[128] = {0}, line[256], s, name[16];
    int val[8];
    long long t = 0, estop = -1, after_last = 0;
    unsigned long estops = 0, after_count = 0;
    FILE *f = (argc > 1) ? fopen(argv[1], "r") : NULL;

    if (!f) { fprintf(stderr, "usage: vcd_step file.vcd\n"); return 1; }
    for (int i = 0; i < 8; i++) val[i] = -1;
    for (int i = 0; i < 2; i++)
        c[i].min_high = c[i].min_low = c[i].setup = c[i].hold = c[i].rise = c[i].fall = c[i].dir_at = c[i].first = -1;
    while (fgets(line, sizeof line, f)) {
        if (sscanf(line, "$var wire 1 %c %15s", &s, name) == 2 && name[0] == 'D') {
            sym[(unsigned char)s & 127] = (char)(atoi(name + 1) + 1);
        } else if (line[0] == '#') {
            t = atoll(line + 1);
        } else if ((line[0] == '0' || line[0] == '1') && sym[(unsigned char)line[1] & 127]) {
            int d = sym[(unsigned char)line[1] & 127] - 1, v = line[0] - '0';
            int old = val[d];
            val[d] = v;
            if (old == v || old < 0) continue;
            if (d == 0 || d == 2) {                       /* STEP */
                ch_t *k = &c[d / 2];
                if (v) {
                    if (k->fall >= 0) low(&k->min_low, t - k->fall);
                    if (k->dir_at >= 0) { low(&k->setup, t - k->dir_at); k->dir_at = -1; }
                    if (k->first < 0) k->first = t;
                    k->rise = k->last = t; k->pulses++;
                    if (estop >= 0 && t - estop < 1000000000LL) { after_count++; after_last = t - estop; }
                } else {
                    if (k->rise >= 0) low(&k->min_high, t - k->rise);
                    k->fall = t;
                }
            } else if (d == 1 || d == 3) {                /* DIR */
                ch_t *k = &c[d / 2];
                if (k->fall >= 0) low(&k->hold, t - k->fall);
                if (val[d - 1] == 1) printf("VIOLATION: DIR changed while STEP high at %lld ns\n", t);
                k->dir_at = t;
            } else if (d == 5 && !v) {                    /* E-stop pressed */
                if (estop >= 0 && t - estop < 1000000000LL) continue;
                estop = t; estops++; after_count = 0; after_last = 0;
            }
            if (d == 5 && !v) printf("ESTOP edge at %.3f ms\n", (double)t / 1e6);
        }
    }
    fclose(f);
    for (int i = 0; i < 2; i++) {
        printf("%s pulses=%lu", i ? "R" : "L", c[i].pulses);
        show("min_high", c[i].min_high); show("min_low", c[i].min_low);
        show("dir_setup", c[i].setup); show("dir_hold", c[i].hold);
        if (c[i].pulses > 1) printf("  avg=%.1f steps/s", (double)(c[i].pulses - 1) * 1e9 / (double)(c[i].last - c[i].first));
        printf("\n");
    }
    if (estops) printf("after last E-stop: step edges=%lu, latest +%.2fus\n", after_count, (double)after_last / 1000.0);
    return 0;
}
