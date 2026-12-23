/* ctxsw.c - build 182: the game's task switch (8C0B6A6C saves a register set like setjmp, 8C0B6898 loads one like longjmp)
   done as real context switches.

   Before: a guest longjmp loaded the registers and returned to its C caller, which then carried on with the loaded registers.
   That only works when the saved context's C frame is the caller's own frame or above it on the same C stack. The game's task
   scheduler (8C19A434, run from the Maple-end interrupt for the memory-card library) resumes task contexts that live on other
   stacks, and creates tasks by copying a saved context and giving it a new stack and start address (8C19A32A). With the old
   model the wrong code continued (the Memory Card screen loop ended up running inside the interrupt: deadlock).

   Now:
   - every call site of 8C0B6A6C (patched by crowd/ctxhook.py) records a host continuation (__builtin_setjmp in the caller's
     frame) for that guest buffer, with the guest stack pointer and return address it saved and the host stack (fiber) it ran on;
   - 8C0B6898 (patched) ends in sh4_ctx_jump: if the buffer still holds what was saved there (same R15 and PR words), the
     continuation is resumed - directly with __builtin_longjmp when it is on the current fiber, otherwise by handing control to
     that fiber, which then does the longjmp on its own stack. A buffer with no matching continuation is a new task: a new
     fiber starts it at the PR the buffer holds, with the registers the longjmp loaded;
   - fibers are host threads of which exactly one runs at a time (a hand-off with a mutex and condition variable per fiber), so
     the shared SH4 state and the rest of the runtime see one guest CPU, as before.
   CTXSW_OFF=1 (PC) / ux0:data/wpd/ctxsw_off.txt (Vita) restores the old behaviour. */
#include "sh4rt.h"
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
void sh4_dispatch(SH4 *c, uint32_t addr);
void sh4_fiber_thread_init(void) __attribute__((weak));   /* Vita: run new fibers on the game's core */
#define CTX_SLOTS 128
#define CTX_FIBERS 24
#ifndef CTX_STACK
#define CTX_STACK (1u << 20)
#endif
typedef struct { uint32_t buf, sp, pr; int fib, used; void *jb[5]; } CtxSlot;
typedef struct { pthread_t th; pthread_mutex_t m; pthread_cond_t cv; int go, inited, alive; void **pending; void *top[5]; } Fiber;
static CtxSlot slots[CTX_SLOTS];
static Fiber fibs[CTX_FIBERS];
static int nfib = 1, cur;                  /* fiber 0 = the thread that runs the game */
static SH4 *gcpu;
int g_ctxsw_on = -1; unsigned long g_ctxsw_restart, g_ctxsw_saves, g_ctxsw_local, g_ctxsw_switch, g_ctxsw_new, g_ctxsw_none;
static int ctx_on(void) {
    if (g_ctxsw_on < 0) {
        g_ctxsw_on = getenv("CTXSW_OFF") == NULL;
#ifdef __vita__
        { FILE *f = fopen("ux0:data/wpd/ctxsw_off.txt", "r"); if (f) { g_ctxsw_on = 0; fclose(f); } }
#endif
        fprintf(stderr, "  task switch: %s\n", g_ctxsw_on ? "real context switches (build 227)" : "old model");
    }
    return g_ctxsw_on;
}
static void fib_init(int f) { if (!fibs[f].inited) { pthread_mutex_init(&fibs[f].m, NULL); pthread_cond_init(&fibs[f].cv, NULL); fibs[f].inited = 1; fibs[f].alive = 1; } }
static void fib_wake(int f) { pthread_mutex_lock(&fibs[f].m); fibs[f].go = 1; pthread_cond_signal(&fibs[f].cv); pthread_mutex_unlock(&fibs[f].m); }
static void fib_wait(int f) { pthread_mutex_lock(&fibs[f].m); while (!fibs[f].go) pthread_cond_wait(&fibs[f].cv, &fibs[f].m); fibs[f].go = 0; pthread_mutex_unlock(&fibs[f].m); }
/* hand the guest CPU to fiber f; returns when some fiber hands it back to this one (then a pending continuation is resumed) */
static void fib_switch(int f) {
    int me = cur;
    fib_init(me); fib_init(f);
    cur = f; fib_wake(f); fib_wait(me); cur = me;
    void **p = fibs[me].pending;
    if (p) { fibs[me].pending = NULL; __builtin_longjmp(p, 1); }
}
static void *fib_main(void *arg) {
    int me = (int)(intptr_t)arg;
    if (sh4_fiber_thread_init) sh4_fiber_thread_init();
    for (;;) {                                                       /* each round: one task, started by sh4_ctx_jump */
        fib_wait(me); cur = me;
        if (__builtin_setjmp(fibs[me].top)) cur = me;             /* restart: an abandoned task's fiber takes a new task */
        void **p = fibs[me].pending;
        if (p) { fibs[me].pending = NULL; __builtin_longjmp(p, 1); }   /* (not expected here) */
        uint32_t entry = gcpu->pr;
        sh4_dispatch(gcpu, entry);                                   /* the task: from the PR its context holds */
        fprintf(stderr, "  task switch: task started at %08X returned (fiber %d); the fiber is free again\n", entry, me);
        fibs[me].alive = 0;
    }
    return NULL;
}
static CtxSlot *slot_find(uint32_t buf, int make) {
    buf &= 0x1FFFFFFFu;
    CtxSlot *fr = NULL;
    for (int i = 0; i < CTX_SLOTS; i++) { if (slots[i].used && slots[i].buf == buf) return &slots[i]; if (!slots[i].used && !fr) fr = &slots[i]; }
    if (!make) return NULL;
    if (!fr) { static int w; if (!w++) fprintf(stderr, "  task switch: context table full\n"); fr = &slots[0]; }
    memset(fr, 0, sizeof *fr); fr->buf = buf; fr->used = 1;
    return fr;
}
/* called at a call site of 8C0B6A6C right before it runs: the host continuation is the caller's __builtin_setjmp */
void *sh4_ctx_slot(SH4 *c) {
    static void *dummy[5];
    if (!ctx_on()) return dummy;
    gcpu = c; g_ctxsw_saves++;
    CtxSlot *s = slot_find(c->r[4], 1);
    s->sp = c->r[15]; s->pr = c->pr; s->fib = cur;
    { static int lg = -1; static unsigned n; if (lg < 0) lg = getenv("CTXSW_LOG") != NULL; if (lg && n++ < 200) fprintf(stderr, "  ctx save buf %08X sp %08X pr %08X fiber %d\n", c->r[4], c->r[15], c->pr, cur); }
    return s->jb;
}
/* end of 8C0B6898 (the registers are already in *c): resume the continuation saved for this buffer, or start a new task */
void sh4_ctx_jump(SH4 *c, uint32_t buf) {
    if (!ctx_on()) return;
    gcpu = c;
    uint32_t sp = rd32(buf), pr = rd32(buf + 8u);
    CtxSlot *s = slot_find(buf, 0);
    { static int lg = -1; static unsigned n; if (lg < 0) lg = getenv("CTXSW_LOG") != NULL; if (lg && n++ < 200) fprintf(stderr, "  ctx jump buf %08X sp %08X pr %08X (slot %s sp %08X pr %08X fiber %d) from fiber %d, caller pr? r0 %08X\n", buf, sp, pr, s ? "yes" : "no", s ? s->sp : 0, s ? s->pr : 0, s ? s->fib : -1, cur, c->r[0]); }
    if (s && s->sp == sp && s->pr == pr) {
        if (s->fib == cur) { g_ctxsw_local++; __builtin_longjmp(s->jb, 1); }
        g_ctxsw_switch++;
        fibs[s->fib].pending = s->jb;
        fib_switch(s->fib);
        return;                                                      /* (only if handed back without a continuation) */
    }
    /* no continuation for this buffer: a task start (a copied context with its own stack and start address) */
    int f = -1;
    if (s && s->fib > 0 && s->fib < nfib) {
        /* this buffer's task was set up again: its old continuation (and whatever that fiber was in) is abandoned, so its fiber runs the new task */
        int x = s->fib;
        for (int i = 0; i < CTX_SLOTS; i++) if (slots[i].used && slots[i].fib == x) slots[i].used = 0;
        g_ctxsw_restart++;
        { static int n; if (n++ < 64) fprintf(stderr, "  task switch: task restarted at %08X (stack %08X, buffer %08X) on its fiber %d\n", pr, sp, buf, x); }
        fibs[x].alive = 1;
        if (x == cur) __builtin_longjmp(fibs[x].top, 1);
        fibs[x].pending = fibs[x].top;
        fib_switch(x);
        return;
    }
    for (int i = 1; i < nfib; i++) if (fibs[i].inited && !fibs[i].alive) { f = i; break; }
    if (f < 0) {
        if (nfib >= CTX_FIBERS) { g_ctxsw_none++; static int w; if (!w++) fprintf(stderr, "  task switch: out of fibers\n"); return; }
        f = nfib++;
        fib_init(f);
        pthread_attr_t at; pthread_attr_init(&at); pthread_attr_setstacksize(&at, CTX_STACK);
        if (pthread_create(&fibs[f].th, &at, fib_main, (void *)(intptr_t)f)) { nfib--; g_ctxsw_none++; fprintf(stderr, "  task switch: fiber thread %d not started\n", f); return; }
    } else fibs[f].alive = 1;
    g_ctxsw_new++;
    { static int n; if (n++ < 64) fprintf(stderr, "  task switch: new task at %08X (stack %08X, buffer %08X) on fiber %d\n", pr, sp, buf, f); }
    fib_switch(f);
}
