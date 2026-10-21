#ifndef __LMB_CORE_H__
#define __LMB_CORE_H__

typedef int (*lmb_fn_t)(int argc, char **argv);

int lmb_run_pinned(lmb_fn_t fn, int argc, char **argv);

#endif /* __LMB_CORE_H__ */
