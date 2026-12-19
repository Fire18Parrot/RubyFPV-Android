// Ruby "processes" as in-process components.
//
// Each Ruby executable (ruby_central, ruby_rt_station, ...) is built as its own
// shared library whose main() is renamed to ruby_component_main(). Starting a
// component loads a private copy of its library and runs ruby_component_main
// on a new thread, so every run starts with freshly initialised globals -
// exactly what a new process had on Linux.
//
// Every start is a separate Run. A Run owns its library copy, its quit
// handler and the count of threads it created. Threads carry their Run in a
// thread-local pointer that ruby_compat_pthread_create passes on, so signal()
// registrations and exit() calls are attributed to the right run. When the
// component's main returns it gets a short grace period for its threads;
// after that the component counts as stopped (on Linux exit() would have
// killed them) and a new start can proceed with a new copy. The old copy is
// unloaded when its last thread ends, never while code from it may run.

#define RUBY_COMPAT_IMPL
#include "android_compat.h"
#include "ruby_android_runtime.h"

#include <android/log.h>
#include <dlfcn.h>
#include <errno.h>
#include <fcntl.h>
#include <limits.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#define LOG_TAG "RubyComponents"
#define LOGI(...) __android_log_print(ANDROID_LOG_INFO, LOG_TAG, __VA_ARGS__)
#define LOGW(...) __android_log_print(ANDROID_LOG_WARN, LOG_TAG, __VA_ARGS__)

namespace {

typedef int (*component_main_t)(int, char**);

const int kThreadGraceMs = 2000;      // after main returns, before "stopped"
const int kWaitForStoppingMs = 8000;  // a start waits this long for a stopping run

struct Component;

struct Run
{
   Component* pComponent = nullptr;
   int iRunId = 0;
   void* pLibHandle = nullptr;
   int iLiveThreads = 0;              // main + created threads; guarded by g_Mutex
   bool bMainDone = false;
   bool bStopRequested = false;
   bool bDetached = false;            // no longer the component's current run
   ruby_compat_sighandler_t pQuitHandler = nullptr;
   int iExitCode = 0;
};

struct Component
{
   std::string sName;
   std::string sLibrary;
   int iPseudoPid = 0;
   Run* pCurrent = nullptr;           // the running instance, if any
   int iRunCount = 0;
};

std::mutex g_Mutex;
std::condition_variable g_Cond;
std::map<std::string, std::unique_ptr<Component>> g_Components;
int g_iNextPseudoPid = 20000;
int g_iNextRunId = 1;

thread_local Run* tl_pRun = nullptr;

Component* find_by_name_locked(const char* szName)
{
   if ( NULL == szName )
      return nullptr;
   // Accept a path ("./ruby_rt_station") as the Linux code sometimes passes one.
   const char* szBase = strrchr(szName, '/');
   szBase = (NULL != szBase) ? szBase + 1 : szName;
   auto it = g_Components.find(szBase);
   return (it == g_Components.end()) ? nullptr : it->second.get();
}

bool is_running_locked(Component* pComponent)
{
   return (NULL != pComponent) && (NULL != pComponent->pCurrent);
}

// Called with g_Mutex held whenever a thread of `pRun` ends.
void run_thread_ended_locked(Run* pRun)
{
   pRun->iLiveThreads--;
   if ( pRun->iLiveThreads <= 0 && pRun->bMainDone )
   {
      // Nothing of this run executes component code any more.
      if ( NULL != pRun->pLibHandle )
         dlclose(pRun->pLibHandle);
      if ( pRun->bDetached )
         LOGI("Late threads of %s run %d finished; its library copy is unloaded.", pRun->pComponent->sName.c_str(), pRun->iRunId);
      delete pRun;
   }
   g_Cond.notify_all();
}

// ------------------------------------------------------------ library copies

std::string g_sLibDir;       // where the APK's native libraries are extracted
std::string g_sCopyDir;      // per-run copies (cleared at app start)
bool g_bLibDirResolved = false;

void resolve_lib_dirs_locked()
{
   if ( g_bLibDirResolved )
      return;
   g_bLibDirResolved = true;
   Dl_info info;
   if ( dladdr((void*)&resolve_lib_dirs_locked, &info) && (NULL != info.dli_fname) )
   {
      std::string sSelf = info.dli_fname;
      size_t pos = sSelf.rfind('/');
      if ( pos != std::string::npos && pos > 0 )
      {
         std::string sDir = sSelf.substr(0, pos);
         // Libraries inside the APK ("base.apk!/lib/...") cannot be copied.
         if ( sDir.find(".apk!") == std::string::npos && access(sDir.c_str(), R_OK) == 0 )
            g_sLibDir = sDir;
      }
   }
   char szCwd[PATH_MAX];
   if ( NULL != getcwd(szCwd, sizeof(szCwd)) )
   {
      g_sCopyDir = std::string(szCwd) + "/systmp/libs";
      mkdir(g_sCopyDir.c_str(), 0700);
   }
   if ( g_sLibDir.empty() || g_sCopyDir.empty() )
      LOGW("Native libraries are not extracted; component restarts reuse loaded libraries.");
   else
      LOGI("Component libraries: %s, run copies in %s", g_sLibDir.c_str(), g_sCopyDir.c_str());
}

bool copy_file(const std::string& sFrom, const std::string& sTo)
{
   int fdIn = open(sFrom.c_str(), O_RDONLY | O_CLOEXEC);
   if ( fdIn < 0 )
      return false;
   int fdOut = open(sTo.c_str(), O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0700);
   if ( fdOut < 0 )
   {
      close(fdIn);
      return false;
   }
   bool bOk = true;
   char buffer[64 * 1024];
   for( ;; )
   {
      ssize_t n = read(fdIn, buffer, sizeof(buffer));
      if ( n == 0 )
         break;
      if ( n < 0 )
      {
         if ( errno == EINTR )
            continue;
         bOk = false;
         break;
      }
      for( ssize_t off = 0; off < n; )
      {
         ssize_t w = write(fdOut, buffer + off, n - off);
         if ( w < 0 && errno == EINTR )
            continue;
         if ( w <= 0 )
         {
            bOk = false;
            break;
         }
         off += w;
      }
      if ( !bOk )
         break;
   }
   close(fdIn);
   if ( close(fdOut) != 0 )
      bOk = false;
   if ( bOk )
      chmod(sTo.c_str(), 0500);  // loaded code must not be writable
   else
      unlink(sTo.c_str());
   return bOk;
}

// Loads a private instance of the component library for one run. A library
// opened by full path from a different file is always a new instance, even
// while an older instance of the same library is still mapped.
void* load_private_copy_locked(Component* pComponent, int iRunId)
{
   resolve_lib_dirs_locked();
   if ( g_sLibDir.empty() || g_sCopyDir.empty() )
      return dlopen(pComponent->sLibrary.c_str(), RTLD_NOW | RTLD_LOCAL);

   std::string sSource = g_sLibDir + "/" + pComponent->sLibrary;
   std::string sCopy = g_sCopyDir + "/" + pComponent->sName + ".run" + std::to_string(iRunId) + ".so";
   if ( !copy_file(sSource, sCopy) )
   {
      LOGW("Could not copy %s to %s (%s); loading it directly.", sSource.c_str(), sCopy.c_str(), strerror(errno));
      return dlopen(pComponent->sLibrary.c_str(), RTLD_NOW | RTLD_LOCAL);
   }
   void* pHandle = dlopen(sCopy.c_str(), RTLD_NOW | RTLD_LOCAL);
   if ( NULL == pHandle )
      LOGW("Failed to load %s: %s", sCopy.c_str(), dlerror());
   unlink(sCopy.c_str());  // the mapping stays valid
   return pHandle;
}

// ------------------------------------------------------------------ threads

struct ThreadStart
{
   Run* pRun;
   void* (*pFunc)(void*);
   void* pArg;
};

void cleanup_thread(void* pArg)
{
   std::lock_guard<std::mutex> lock(g_Mutex);
   run_thread_ended_locked((Run*)pArg);
}

void* thread_trampoline(void* pArg)
{
   ThreadStart start = *(ThreadStart*)pArg;
   delete (ThreadStart*)pArg;
   tl_pRun = start.pRun;
   void* pResult = nullptr;
   pthread_cleanup_push(cleanup_thread, start.pRun);
   pResult = start.pFunc(start.pArg);
   pthread_cleanup_pop(1);
   return pResult;
}

std::vector<std::string> split_args(const char* szParams)
{
   std::vector<std::string> args;
   if ( NULL == szParams )
      return args;
   std::string cur;
   bool bQuoted = false;
   for( const char* p = szParams; *p; p++ )
   {
      if ( *p == '"' )
      {
         bQuoted = !bQuoted;
         continue;
      }
      if ( !bQuoted && (*p == ' ' || *p == '\t' || *p == '\n') )
      {
         if ( !cur.empty() )
            args.push_back(cur);
         cur.clear();
         continue;
      }
      cur += *p;
   }
   if ( !cur.empty() )
      args.push_back(cur);
   // A trailing "&" means "run in background" to the shell; drop it.
   if ( !args.empty() && args.back() == "&" )
      args.pop_back();
   return args;
}

struct MainStart
{
   Run* pRun;
   component_main_t pMain;
   std::vector<std::string> args;
};

void component_main_finished(void* pArg)
{
   Run* pRun = (Run*)pArg;
   Component* pComponent = pRun->pComponent;
   std::unique_lock<std::mutex> lock(g_Mutex);
   pRun->bMainDone = true;
   pRun->pQuitHandler = nullptr;  // never call into a finished run
   int iRunId = pRun->iRunId;
   int iExitCode = pRun->iExitCode;

   // Give the run's own threads a moment to notice the quit flag. This thread
   // still counts as live, so the run cannot be freed while we wait.
   bool bAllDone = g_Cond.wait_for(lock, std::chrono::milliseconds(kThreadGraceMs),
      [pRun] { return pRun->iLiveThreads <= 1; });
   if ( !bAllDone )
      LOGW("Component %s run %d ended with %d thread(s) still running; they keep its library copy loaded.",
         pComponent->sName.c_str(), iRunId, pRun->iLiveThreads - 1);
   if ( pComponent->pCurrent == pRun )
      pComponent->pCurrent = nullptr;
   if ( !bAllDone )
      pRun->bDetached = true;  // logged when its last thread ends
   LOGI("Component %s run %d finished (exit code %d).", pComponent->sName.c_str(), iRunId, iExitCode);
   run_thread_ended_locked(pRun);  // may free pRun
}

void* component_main_thread(void* pArg)
{
   std::unique_ptr<MainStart> start((MainStart*)pArg);
   Run* pRun = start->pRun;
   tl_pRun = pRun;
   Component* pComponent = pRun->pComponent;

   std::vector<char*> argv;
   argv.push_back(const_cast<char*>(pComponent->sName.c_str()));
   for( auto& s : start->args )
      argv.push_back(const_cast<char*>(s.c_str()));
   argv.push_back(nullptr);

   pthread_setname_np(pthread_self(), pComponent->sName.substr(0, 15).c_str());
   LOGI("Component %s starting (run %d).", pComponent->sName.c_str(), pRun->iRunId);

   pthread_cleanup_push(component_main_finished, pRun);
   pRun->iExitCode = start->pMain((int)argv.size() - 1, argv.data());
   pthread_cleanup_pop(1);
   return nullptr;
}

// Asks a run to quit, like `kill <pid>` did: calls its own SIGTERM handler.
// Called with g_Mutex held, so the run's library cannot be unloaded meanwhile
// (the handlers only set flags and log).
void request_stop_locked(Run* pRun)
{
   pRun->bStopRequested = true;
   ruby_compat_sighandler_t pHandler = pRun->pQuitHandler;
   if ( NULL != pHandler && SIG_IGN != pHandler && SIG_DFL != pHandler )
      pHandler(SIGTERM);
   else
      LOGW("Component %s run %d has no quit handler yet; it will stop when it registers one.",
         pRun->pComponent->sName.c_str(), pRun->iRunId);
}

}  // namespace

extern "C" {

void ruby_android_component_define(const char* szName, const char* szLibrary)
{
   std::lock_guard<std::mutex> lock(g_Mutex);
   auto& slot = g_Components[szName];
   if ( !slot )
   {
      slot.reset(new Component());
      slot->sName = szName;
      slot->iPseudoPid = g_iNextPseudoPid;
      g_iNextPseudoPid += 10;
   }
   slot->sLibrary = szLibrary;
}

int ruby_android_component_is_running(const char* szName)
{
   std::lock_guard<std::mutex> lock(g_Mutex);
   Component* pComponent = find_by_name_locked(szName);
   return is_running_locked(pComponent) ? pComponent->iPseudoPid : 0;
}

const char* ruby_android_component_name_for_pid(int iPid)
{
   std::lock_guard<std::mutex> lock(g_Mutex);
   for( auto& it : g_Components )
      if ( it.second->iPseudoPid == iPid )
         return it.second->sName.c_str();
   return nullptr;
}

int ruby_android_component_start(const char* szName, const char* szParams, int iWait, char* szOutput, int iMaxOutput)
{
   if ( (NULL != szOutput) && (iMaxOutput > 0) )
      szOutput[0] = 0;

   std::unique_lock<std::mutex> lock(g_Mutex);
   Component* pComponent = find_by_name_locked(szName);
   if ( NULL == pComponent )
   {
      LOGW("Not starting %s: no such component in the Android build.", szName);
      return 0;
   }
   if ( is_running_locked(pComponent) )
   {
      Run* pOld = pComponent->pCurrent;
      if ( !pOld->bStopRequested )
      {
         // One instance per component, as Ruby's own "already running" checks expect.
         LOGW("Component %s is already running; ignoring start request [%s].", pComponent->sName.c_str(), (NULL != szParams) ? szParams : "");
         return pComponent->iPseudoPid;
      }
      // A restart (search, pairing changes): let the stopping run finish first,
      // otherwise the new parameters would be dropped.
      LOGI("Component %s is still stopping; waiting before starting it again.", pComponent->sName.c_str());
      bool bStopped = g_Cond.wait_for(lock, std::chrono::milliseconds(kWaitForStoppingMs),
         [pComponent] { return !is_running_locked(pComponent); });
      if ( !bStopped )
      {
         LOGW("Component %s run %d did not stop in %d ms; starting a new instance beside it.",
            pComponent->sName.c_str(), pComponent->pCurrent->iRunId, kWaitForStoppingMs);
         pComponent->pCurrent->bDetached = true;
         pComponent->pCurrent = nullptr;
      }
   }

   Run* pRun = new Run();
   pRun->pComponent = pComponent;
   pRun->iRunId = g_iNextRunId++;

   void* pHandle = load_private_copy_locked(pComponent, pRun->iRunId);
   if ( NULL == pHandle )
   {
      LOGW("Failed to load %s: %s", pComponent->sLibrary.c_str(), dlerror());
      delete pRun;
      return 0;
   }
   component_main_t pMain = (component_main_t)dlsym(pHandle, "ruby_component_main");
   if ( NULL == pMain )
   {
      LOGW("%s has no ruby_component_main.", pComponent->sLibrary.c_str());
      dlclose(pHandle);
      delete pRun;
      return 0;
   }

   pRun->pLibHandle = pHandle;
   pRun->iLiveThreads = 1;
   pComponent->pCurrent = pRun;
   pComponent->iRunCount++;
   MainStart* pStart = new MainStart{pRun, pMain, split_args(szParams)};

   pthread_attr_t attr;
   pthread_attr_init(&attr);
   pthread_attr_setstacksize(&attr, 8 * 1024 * 1024);  // Linux default main-thread stack
   pthread_attr_setdetachstate(&attr, PTHREAD_CREATE_DETACHED);
   pthread_t thread;
   int iRes = pthread_create(&thread, &attr, component_main_thread, pStart);
   pthread_attr_destroy(&attr);
   if ( 0 != iRes )
   {
      LOGW("Failed to create thread for %s: %d", pComponent->sName.c_str(), iRes);
      delete pStart;
      dlclose(pHandle);
      pComponent->pCurrent = nullptr;
      delete pRun;
      return 0;
   }

   if ( iWait )
      g_Cond.wait_for(lock, std::chrono::seconds(10), [pComponent, pRun] { return pComponent->pCurrent != pRun; });
   return pComponent->iPseudoPid;
}

int ruby_android_component_stop(const char* szName, int iTimeoutMs)
{
   std::unique_lock<std::mutex> lock(g_Mutex);
   Component* pComponent = find_by_name_locked(szName);
   if ( !is_running_locked(pComponent) )
      return 1;
   Run* pRun = pComponent->pCurrent;
   if ( !pRun->bStopRequested )
      LOGI("Stopping component %s (run %d)...", pComponent->sName.c_str(), pRun->iRunId);
   request_stop_locked(pRun);

   bool bStopped = g_Cond.wait_for(lock, std::chrono::milliseconds(iTimeoutMs > 0 ? iTimeoutMs : 1),
      [pComponent, pRun] { return pComponent->pCurrent != pRun; });
   if ( !bStopped && iTimeoutMs > 100 )
      LOGW("Component %s did not stop within %d ms.", pComponent->sName.c_str(), iTimeoutMs);
   return bStopped ? 1 : 0;
}

void ruby_android_component_stop_all(int iTimeoutMs)
{
   std::vector<std::string> names;
   {
      std::lock_guard<std::mutex> lock(g_Mutex);
      for( auto& it : g_Components )
         if ( is_running_locked(it.second.get()) )
            names.push_back(it.first);
   }
   for( auto& n : names )
      ruby_android_component_stop(n.c_str(), iTimeoutMs);
}

int ruby_android_component_stop_requested()
{
   Run* pRun = tl_pRun;
   if ( NULL == pRun )
      return 0;
   std::lock_guard<std::mutex> lock(g_Mutex);
   return pRun->bStopRequested ? 1 : 0;
}

ruby_compat_sighandler_t ruby_compat_signal(int iSignal, ruby_compat_sighandler_t pHandler)
{
   Run* pRun = tl_pRun;
   switch ( iSignal )
   {
      case SIGINT:
      case SIGTERM:
      case SIGQUIT:
      case SIGHUP:
      {
         // Never install these process-wide: the components would overwrite
         // each other's handlers, and SIGQUIT belongs to the Android runtime.
         if ( NULL == pRun )
            return SIG_DFL;
         std::lock_guard<std::mutex> lock(g_Mutex);
         ruby_compat_sighandler_t pOld = pRun->pQuitHandler;
         if ( pHandler != SIG_DFL && pHandler != SIG_IGN && !pRun->bMainDone )
         {
            pRun->pQuitHandler = pHandler;
            // A stop that arrived before the handler existed is delivered now.
            if ( pRun->bStopRequested )
               pHandler(SIGTERM);
         }
         return (NULL != pOld) ? pOld : SIG_DFL;
      }
      case SIGPIPE:
         // Ignoring SIGPIPE is harmless (and desirable) for the whole app.
         return signal(iSignal, pHandler);
      default:
         // Anything else (SIGSEGV handlers for crash logging, SIGUSR...) would
         // fight with the Android runtime's own handlers; record nothing.
         return SIG_DFL;
   }
}

int ruby_compat_pthread_create(pthread_t* pThread, const pthread_attr_t* pAttr, void* (*pFunc)(void*), void* pArg)
{
   Run* pRun = tl_pRun;
   if ( NULL == pRun )
      return pthread_create(pThread, pAttr, pFunc, pArg);
   ThreadStart* pStart = new ThreadStart{pRun, pFunc, pArg};
   {
      std::lock_guard<std::mutex> lock(g_Mutex);
      pRun->iLiveThreads++;
   }
   int iRes = pthread_create(pThread, pAttr, thread_trampoline, pStart);
   if ( 0 != iRes )
   {
      delete pStart;
      std::lock_guard<std::mutex> lock(g_Mutex);
      run_thread_ended_locked(pRun);
   }
   return iRes;
}

int ruby_compat_pthread_cancel(pthread_t thread)
{
   (void)thread;
   Run* pRun = tl_pRun;
   LOGW("pthread_cancel requested by %s: not available on Android, thread left running.",
      (NULL != pRun) ? pRun->pComponent->sName.c_str() : "app");
   return 0;
}

int ruby_compat_pthread_getaffinity_np(pthread_t thread, size_t uSize, cpu_set_t* pSet)
{
   if ( !pthread_equal(thread, pthread_self()) )
   {
      // Report "all CPUs" for other threads; bionic cannot query them.
      CPU_ZERO(pSet);
      long lCount = sysconf(_SC_NPROCESSORS_CONF);
      for( long i=0; i<lCount && i<CPU_SETSIZE; i++ )
         CPU_SET(i, pSet);
      return 0;
   }
   return (0 == sched_getaffinity(gettid(), uSize, pSet)) ? 0 : errno;
}

int ruby_compat_pthread_setaffinity_np(pthread_t thread, size_t uSize, const cpu_set_t* pSet)
{
   if ( !pthread_equal(thread, pthread_self()) )
      return 0;
   return (0 == sched_setaffinity(gettid(), uSize, pSet)) ? 0 : errno;
}

int ruby_compat_pthread_attr_setaffinity_np(pthread_attr_t* pAttr, size_t uSize, const cpu_set_t* pSet)
{
   (void)pAttr; (void)uSize; (void)pSet;
   return 0;
}

void ruby_compat_exit(int iCode)
{
   Run* pRun = tl_pRun;
   if ( NULL == pRun )
   {
      // Not a component thread: behave like the real exit().
      exit(iCode);
   }
   LOGI("Component %s called exit(%d); ending its thread.", pRun->pComponent->sName.c_str(), iCode);
   pRun->iExitCode = iCode;
   pthread_exit(nullptr);
}

}  // extern "C"
