#include "kvdb_service.h"

#include "cmsis_os2.h"
#include <cstring>

namespace {

struct fdb_kvdb g_kvdb_inst{};
fdb_kvdb_t g_kvdb = nullptr;
osMutexId_t g_kvdb_mutex = nullptr;

extern "C" void kvdb_lock(fdb_db_t)
{
    if (g_kvdb_mutex != nullptr) {
        osMutexAcquire(g_kvdb_mutex, osWaitForever);
    }
}

extern "C" void kvdb_unlock(fdb_db_t)
{
    if (g_kvdb_mutex != nullptr) {
        osMutexRelease(g_kvdb_mutex);
    }
}

} // namespace

extern "C" fdb_err_t kvdb_service_init(void)
{
    if (g_kvdb != nullptr && g_kvdb->parent.init_ok) {
        return FDB_NO_ERR;
    }

    std::memset(&g_kvdb_inst, 0, sizeof(g_kvdb_inst));
    g_kvdb = &g_kvdb_inst;

    if (g_kvdb_mutex == nullptr) {
        g_kvdb_mutex = osMutexNew(nullptr);
        if (g_kvdb_mutex == nullptr) {
            g_kvdb = nullptr;
            return FDB_INIT_FAILED;
        }
    }

    const fdb_err_t err = fdb_kvdb_init(g_kvdb, "kvdb", "fdb_kv", nullptr, nullptr);
    if (err != FDB_NO_ERR) {
        g_kvdb = nullptr;
        return err;
    }

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wpedantic"
    fdb_kvdb_control(g_kvdb, FDB_KVDB_CTRL_SET_LOCK,   (void*)kvdb_lock);
    fdb_kvdb_control(g_kvdb, FDB_KVDB_CTRL_SET_UNLOCK, (void*)kvdb_unlock);
#pragma GCC diagnostic pop

    return FDB_NO_ERR;
}

extern "C" fdb_kvdb_t kvdb_service_get(void) { return g_kvdb; }

extern "C" bool kvdb_service_is_ready(void)
{
    return g_kvdb != nullptr && g_kvdb->parent.init_ok;
}
