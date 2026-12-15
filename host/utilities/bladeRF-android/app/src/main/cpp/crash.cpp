// Native crash record: on a fatal signal or an uncaught C++ exception, writes
// what happened and a backtrace (library + offset, symbol when exported) to a
// file the app shows at its next start, then lets the crash proceed as usual
// (debuggerd, tombstone). The phone's USB port is taken by the bladeRF, so
// adb logcat is often out of reach when it matters.
#include "jni_common.h"

#include <dlfcn.h>
#include <exception>
#include <fcntl.h>
#include <signal.h>
#include <stdio.h>
#include <string.h>
#include <typeinfo>
#include <ucontext.h>
#include <unistd.h>
#include <unwind.h>

#include <cxxabi.h>

namespace {

char path[512];
const int SIGS[] = {SIGSEGV, SIGABRT, SIGBUS, SIGFPE, SIGILL, SIGTRAP};
struct sigaction old_act[sizeof SIGS / sizeof SIGS[0]];
char abort_msg[512];

int open_out() { return path[0] ? open(path, O_WRONLY | O_CREAT | O_APPEND, 0600) : -1; }

void put(int fd, const char *s) {
    if (fd >= 0) (void)!write(fd, s, strlen(s));
}

void frame(int fd, int i, uintptr_t pc) {
    char line[600];
    Dl_info info{};
    if (dladdr((void *)pc, &info) && info.dli_fname) {
        const char *lib = strrchr(info.dli_fname, '/');
        lib = lib ? lib + 1 : info.dli_fname;
        if (info.dli_sname)
            snprintf(line, sizeof line, "  #%02d pc %08lx  %s (%s+%lu)\n", i,
                     (unsigned long)(pc - (uintptr_t)info.dli_fbase), lib, info.dli_sname,
                     (unsigned long)(pc - (uintptr_t)info.dli_saddr));
        else
            snprintf(line, sizeof line, "  #%02d pc %08lx  %s\n", i, (unsigned long)(pc - (uintptr_t)info.dli_fbase),
                     lib);
    } else {
        snprintf(line, sizeof line, "  #%02d pc %016lx  ?\n", i, (unsigned long)pc);
    }
    put(fd, line);
}

struct Walk {
    int fd, n;
};

_Unwind_Reason_Code step(_Unwind_Context *ctx, void *arg) {
    auto *w = (Walk *)arg;
    uintptr_t pc = _Unwind_GetIP(ctx);
    if (pc) frame(w->fd, w->n++, pc);
    return w->n < 48 ? _URC_NO_REASON : _URC_END_OF_STACK;
}

void backtrace(int fd) {
    Walk w{fd, 0};
    _Unwind_Backtrace(step, &w);
}

void handler(int sig, siginfo_t *si, void *uc) {
    int fd = open_out();
    char line[300];
    snprintf(line, sizeof line, "native crash: signal %d (%s), code %d, fault address %p, thread %d\n", sig,
             strsignal(sig), si ? si->si_code : 0, si ? si->si_addr : nullptr, gettid());
    put(fd, line);
    if (abort_msg[0]) {
        put(fd, abort_msg);
        put(fd, "\n");
    }
#if defined(__aarch64__)
    if (uc) {
        auto *mc = &((ucontext_t *)uc)->uc_mcontext;
        put(fd, "crash point (pc, lr):\n");
        frame(fd, 0, mc->pc);
        frame(fd, 1, mc->regs[30]);
    }
#endif
    put(fd, "backtrace (from the signal handler):\n");
    backtrace(fd);
    if (fd >= 0) close(fd);
    // back to the previous handler (debuggerd's) and crash for real
    for (size_t k = 0; k < sizeof SIGS / sizeof SIGS[0]; k++)
        if (SIGS[k] == sig) sigaction(sig, &old_act[k], nullptr);
    raise(sig);
}

void terminate() {
    // an uncaught C++ exception: keep its message for the abort that follows
    std::exception_ptr e = std::current_exception();
    const char *type = nullptr;
    if (auto *t = abi::__cxa_current_exception_type()) type = t->name();
    try {
        if (e) std::rethrow_exception(e);
        snprintf(abort_msg, sizeof abort_msg, "std::terminate without an exception");
    } catch (const std::exception &x) {
        snprintf(abort_msg, sizeof abort_msg, "uncaught C++ exception %s: %s", type ? type : "?", x.what());
    } catch (...) {
        snprintf(abort_msg, sizeof abort_msg, "uncaught C++ exception %s", type ? type : "?");
    }
    abort();
}

}  // namespace

FN(void, crashFile)(JNIEnv *env, jobject, jstring p) {
    std::string s = bv::str(env, p);
    snprintf(path, sizeof path, "%s", s.c_str());
    struct sigaction sa{};
    sa.sa_sigaction = handler;
    sa.sa_flags = SA_SIGINFO | SA_ONSTACK;
    sigemptyset(&sa.sa_mask);
    for (size_t k = 0; k < sizeof SIGS / sizeof SIGS[0]; k++) sigaction(SIGS[k], &sa, &old_act[k]);
    std::set_terminate(terminate);
}
